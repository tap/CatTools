/// @file host.h
/// @brief `cattools::host<Stage>`: what a host holds for a stage or a generator written here that has a spec.
///
/// The object a Max wrapper holds around one of CatTools' own stages: the stage's spec (the
/// object's attributes, in the host's units, and the rate, `rate_hz`) given first to `prepare()` and
/// then set on one control thread, and the stage run a buffer at a time on one audio thread. A spec is made into a
/// design on the control thread (`Stage::design_type::from_spec(spec)`) and crosses to the audio thread through a
/// catenae `mailbox`, newest winning, with a count of clears, so a clear posted before a later change is carried by it.
/// Before the next frame the audio thread clears, where one was asked for, then applies the design, which the stage
/// ramps to or jumps to as its header says.
///
/// A stage that takes catenae's controls is given them after its buffers, a value a frame for each
/// in the host's units, which the host turns into the stage's a chunk at a time: a frequency in Hz
/// to a fraction of Nyquist, octaves as a MIDI note to octaves about Nyquist, a time in milliseconds
/// to frames, a level or a phase as it is; with none, the stage runs held. A stage with catenae's
/// key (`key_port`) is given it after its output and before its controls, interleaved as the input
/// is and passed as it is; with none, the held run reads it silent. A generator
/// (`catenae::is_generator`) has no input, and `process()` takes its output and its controls alone.
/// The rate the conversions use crosses with the design, so the audio thread reads nothing the
/// control thread writes. A stage's workspace is the host's, kept beside its state.
///
/// A stage whose state views storage the caller supplies (a catenae backing) is prepared with that
/// storage, at least `backing_size(spec)` values, which the host binds and the stage's reset
/// empties; a clear empties it again. Its size is the first spec's, so a later spec whose design
/// would need another (a longer history, a new rate) is refused: the caller prepares again, with
/// the audio stopped, with storage of the new size.
///
/// | Contract |                                                                                   |
/// |----------|-----------------------------------------------------------------------------------|
/// | Threads  | `prepare()` with the audio stopped; `set()` and `clear()` on one control thread;    |
/// |          | `process()` on one audio thread                                                     |
/// | Controls | Hz for a frequency, a MIDI note for octaves, otherwise the stage's own unit          |
/// | Key      | the stage's `key_port`, after the output and before the controls; silent if none    |
/// | Backing  | the caller's, given to `prepare()`, at least `backing_size(spec)` values            |
/// | Refused  | what the stage's designer refuses, and nothing is posted; a spec needing another    |
/// |          | backing size (`status::size_mismatch`)                                              |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_HOST_H
#define CATTOOLS_HOST_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>

#include "catenae/expected.h"
#include "catenae/generator_traits.h"
#include "catenae/mailbox.h"
#include "catenae/span.h"
#include "catenae/stage_traits.h"
#include "catenae/table_view.h"
#include "catenae/unit.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"

CATTOOLS_BEGIN_NAMESPACE


/// What crosses from the control thread: a design, the count of clears and the rate.
template <typename Design>
struct host_setting {
    Design        design;  ///< the stage's numbers
    std::uint32_t cleared; ///< clears asked for
    double        rate_hz; ///< the rate, frames per second
};


namespace detail {

    /// What a host's stage runs, kept beside it where the stage views its design
    /// (`catenae::holds_view`); nothing where it holds its own.
    template <typename Design, bool Viewed>
    struct kept_design {
        explicit kept_design(const Design&) noexcept {}

        /// The design to give the stage: `next` itself.
        const Design& keep(const Design& next) noexcept {
            return next;
        }
    };

    template <typename Design>
    struct kept_design<Design, true> {
        explicit kept_design(const Design& first) noexcept
        : design(first) {}

        /// The design to give the stage: `next`, copied where the stage can view it.
        const Design& keep(const Design& next) noexcept {
            design = next;
            return design;
        }

        Design design; ///< what the stage views
    };


    /// A stage's control ports, or a generator's, as a list; none where it takes none.
    template <typename Stage, bool Generator = catenae::is_generator<Stage>::value, typename = void>
    struct host_controls {
        using type = catenae::control_list<>;
    };

    template <typename Stage>
    struct host_controls<Stage, false, std::void_t<typename Stage::controls>> {
        using type = typename Stage::controls;
    };

    template <typename Stage>
    struct host_controls<Stage, true, void> {
        using type = typename catenae::generator_traits<Stage>::controls;
    };


    /// A stage's workspace, which the host keeps beside its state; none for a generator.
    template <typename Stage, bool Generator = catenae::is_generator<Stage>::value>
    struct host_workspace {
        using type = typename Stage::workspace;
    };

    template <typename Stage>
    struct host_workspace<Stage, true> {
        using type = catenae::no_workspace;
    };


    /// A stage's backing value, where it takes a backing of its own; `void` where it takes none.
    template <typename Stage, typename = void>
    struct host_backing {
        using type = void;
    };

    template <typename Stage>
    struct host_backing<Stage, std::void_t<typename Stage::backing_value>> {
        using type = typename Stage::backing_value;
    };


    /// The channels of a stage's key, 0 where it has none.
    template <typename Stage, typename = void>
    struct host_key {
        static constexpr std::size_t k_channels = 0; ///< none
    };

    template <typename Stage>
    struct host_key<Stage, std::void_t<typename Stage::key_port>> {
        static constexpr std::size_t k_channels = Stage::key_port::channels; ///< its own count
    };


    /// The units of a list's ports, and whether the host converts any.
    template <typename List>
    struct control_units;

    template <typename... Ports>
    struct control_units<catenae::control_list<Ports...>> {
        static constexpr std::size_t k_size = sizeof...(Ports); ///< how many
        using units                         = std::tuple<typename Ports::unit_type...>;

        /// Whether a host's value is converted on its way to the stage: a frequency's, octaves' or
        /// frames'.
        static constexpr bool k_converts = ((std::is_same<typename Ports::unit_type, catenae::unit::frequency>::value
                                             || std::is_same<typename Ports::unit_type, catenae::unit::octaves>::value
                                             || std::is_same<typename Ports::unit_type, catenae::unit::frames>::value)
                                            || ... || false);
    };


    /// The frames each call to a stage is given at most where a host converts its controls.
    inline constexpr std::size_t k_control_chunk = 64;


    /// What a host's control values are converted by, at one rate.
    template <typename V>
    struct host_conversion {
        V to_frequency;  ///< Hz to a fraction of Nyquist, 2 / rate
        V octave_offset; ///< octaves about Nyquist of the A at 440 Hz, log2(880 / rate)
        V to_frames;     ///< milliseconds to frames, rate / 1000
    };


    /// A host's control value in the stage's `Unit`: Hz to a fraction of Nyquist, a MIDI note to
    /// octaves about Nyquist, milliseconds to frames, any other unit as it is.
    template <typename Unit, typename V>
    V control_from_host(V value, const host_conversion<V>& by) noexcept {
        if constexpr (std::is_same<Unit, catenae::unit::frequency>::value) {
            return value * by.to_frequency;
        }
        else if constexpr (std::is_same<Unit, catenae::unit::frames>::value) {
            return value * by.to_frames;
        }
        else if constexpr (std::is_same<Unit, catenae::unit::octaves>::value) {
            return (value - V(69)) / V(12) + by.octave_offset;
        }
        else {
            return value;
        }
    }

} // namespace detail


/// One of CatTools' stages or generators as a host holds it.
template <typename Stage>
class host {
    static constexpr bool k_generator = catenae::is_generator<Stage>::value;
    using control_list_type           = typename detail::host_controls<Stage>::type;
    using units                       = detail::control_units<control_list_type>;

  public:
    using stage_type  = Stage;                       ///< what runs
    using spec_type   = typename Stage::spec_type;   ///< what the host sets
    using design_type = typename Stage::design_type; ///< what the stage runs
    using value_type  = typename Stage::sample_type; ///< a sample
    using status      = catenae::status;             ///< why a spec was refused

    /// Interleaved samples a frame in: none for a generator.
    static constexpr std::size_t channels = [] {
        if constexpr (k_generator) {
            return std::size_t{0};
        }
        else {
            return Stage::input_port::channels;
        }
    }();
    static constexpr std::size_t out_channels = Stage::output_port::channels; ///< interleaved, out

    /// The controls the stage takes, each a value a frame in the host's units.
    static constexpr std::size_t control_count = units::k_size;

    /// Whether the stage takes a control.
    static constexpr bool takes_control = control_count != 0;

    /// Interleaved samples a frame of the stage's key: none where it has none.
    static constexpr std::size_t key_channels = detail::host_key<Stage>::k_channels;

    /// Whether the stage takes a key.
    static constexpr bool takes_key = key_channels != 0;

    /// What the caller's storage holds, where the stage takes a backing; `void` where it takes none.
    using backing_value = typename detail::host_backing<Stage>::type;

    /// Whether the stage's state views storage the caller supplies.
    static constexpr bool takes_backing = !std::is_void<backing_value>::value;

    /// The values of storage `spec`'s design needs, or 0 where the designer refuses it.
    template <bool B = takes_backing, typename = std::enable_if_t<B>>
    static std::size_t backing_size(const spec_type& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        return design ? Stage(*design).backing_size() : 0;
    }

    /// Not prepared: `process()` writes silence until `prepare()`.
    host() noexcept = default;

    host(const host&)            = delete;
    host& operator=(const host&) = delete;

    /// The first spec, its rate with it, at rest; the spec, or why it was refused, in which case
    /// the object is not prepared. With the audio stopped.
    template <bool B = takes_backing, typename = std::enable_if_t<!B>>
    catenae::expected<spec_type, status> prepare(const spec_type& first = {}) noexcept {
        return prepared(first, {});
    }

    /// The same for a stage that takes a backing, bound to `storage`, at least
    /// `backing_size(first)` values, which the host's stage views until the next `prepare()`; too
    /// little is refused (`status::size_mismatch`).
    template <typename V, bool B = takes_backing,
              typename = std::enable_if_t<B && std::is_same<V, backing_value>::value>>
    catenae::expected<spec_type, status> prepare(const spec_type& first, catenae::span<V> storage) noexcept {
        return prepared(first, storage);
    }

    /// A new spec, from the next buffer; the spec, or why it was refused, in which case
    /// nothing changes. A new rate is a fresh start, as a clear is. On the control thread, after
    /// `prepare()`.
    catenae::expected<spec_type, status> set(const spec_type& next) noexcept {
        if (!m_engine) {
            return catenae::unexpected<status>(status::unsupported);
        }
        const auto design = design_type::from_spec(next);
        if (!design) {
            return catenae::unexpected<status>(design.error());
        }
        if constexpr (takes_backing) {
            if (Stage(*design).backing_size() != m_backing.size()) {
                return catenae::unexpected<status>(status::size_mismatch);
            }
        }
        if (detail::differs(next.rate_hz, m_spec.rate_hz)) {
            ++m_cleared;
        }
        m_spec   = next;
        m_design = *design;
        post();
        return next;
    }

    /// The spec last set.
    const spec_type& spec() const noexcept {
        return m_spec;
    }

    /// The rate of the spec last set.
    double sample_rate() const noexcept {
        return m_spec.rate_hz;
    }

    /// At rest from the next buffer. On the control thread, after `prepare()`.
    void clear() noexcept {
        if (!m_engine) {
            return;
        }
        ++m_cleared;
        post();
    }

    /// `in` into `out`, `channels` interleaved samples a frame in and `out_channels` out; the
    /// frames written. A stage that takes a control runs it held: at the last frame's value, or at
    /// its rest; a stage that takes a key, the key silent. Silence before `prepare()`. On the audio
    /// thread.
    template <bool G = k_generator, typename = std::enable_if_t<!G>>
    std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
        const std::size_t frames = std::min(in.size() / channels, out.size() / out_channels);
        if (!ready(frames, out)) {
            return frames;
        }
        return m_engine->run_held(in.first(frames * channels), out.first(frames * out_channels));
    }

    /// The same for a stage that takes controls, a value a frame for each in `control`, in the
    /// host's units: a frequency in Hz, octaves as a MIDI note (69 the A at 440 Hz), any other
    /// unit as the stage takes it. The frames written, at most each control's count. On the audio
    /// thread.
    template <typename... C, bool G = k_generator,
              typename = std::enable_if_t<!G && !takes_key && sizeof...(C) == control_count && control_count != 0>>
    std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out,
                        const C&... control) noexcept {
        return controlled(in, out, {}, catenae::span<const value_type>(control)...);
    }

    /// The same for a stage that takes a key, `key_channels` interleaved samples a frame in `key`,
    /// then its controls, if any, as above. The frames written, at most the key's.
    template <typename... C, bool K = takes_key, typename = std::enable_if_t<K && sizeof...(C) == control_count>>
    std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out,
                        catenae::span<const value_type> key, const C&... control) noexcept {
        return controlled(in, out, key, catenae::span<const value_type>(control)...);
    }

    /// A generator's next frames into `out`, `out_channels` interleaved samples a frame, its
    /// controls held: the last frame's values, or their rest. Silence before `prepare()`. On the
    /// audio thread.
    template <bool G = k_generator, typename = std::enable_if_t<G>>
    std::size_t process(catenae::span<value_type> out) noexcept {
        const std::size_t frames = out.size() / out_channels;
        if (!ready(frames, out)) {
            return frames;
        }
        return m_engine->run_held({}, out.first(frames * out_channels));
    }

    /// The same with each control a value a frame, in the host's units as above.
    template <typename... C, bool G = k_generator,
              typename = std::enable_if_t<G && sizeof...(C) == control_count && control_count != 0>>
    std::size_t process(catenae::span<value_type> out, const C&... control) noexcept {
        return controlled({}, out, {}, catenae::span<const value_type>(control)...);
    }

  private:
    using bound_type = catenae::span<std::conditional_t<takes_backing, backing_value, value_type>>;

    catenae::expected<spec_type, status> prepared(const spec_type& first, bound_type storage) noexcept {
        m_engine.reset();
        m_box.reset();
        const auto design = design_type::from_spec(first);
        if (!design) {
            return catenae::unexpected<status>(design.error());
        }
        if constexpr (takes_backing) {
            const std::size_t size = Stage(*design).backing_size();
            if (storage.size() < size) {
                return catenae::unexpected<status>(status::size_mismatch);
            }
            m_backing = storage.first(size);
        }
        m_engine.emplace(*design, first.rate_hz, m_backing);
        m_spec    = first;
        m_design  = *design;
        m_cleared = 0;
        return first;
    }

    // The frames every buffer holds, run with the controls.
    template <typename... V>
    std::size_t controlled(catenae::span<const value_type> in, catenae::span<value_type> out,
                           catenae::span<const value_type> key, V... control) noexcept {
        std::size_t frames = out.size() / out_channels;
        if constexpr (!k_generator) {
            frames = std::min(frames, in.size() / channels);
        }
        if constexpr (takes_key) {
            frames = std::min(frames, key.size() / key_channels);
        }
        ((frames = std::min(frames, control.size())), ...);
        if (!ready(frames, out)) {
            return frames;
        }
        return m_engine->run(k_generator ? in : in.first(frames * channels), out.first(frames * out_channels),
                             key.first(frames * key_channels), control.first(frames)...);
    }

    /// The audio thread's side: the stage, its memory and the clears it has seen.
    struct engine {
        engine(const design_type& design, double rate_hz, bound_type storage) noexcept
        : kept(design)
        , stage(kept.keep(design))
        , backing(storage) {
            rest();
            at_rate(rate_hz);
        }

        // The stage at rest, its backing emptied where it takes one.
        void rest() noexcept {
            if constexpr (takes_backing) {
                stage.reset(st, backing);
            }
            else {
                stage.reset(st);
            }
        }

        void apply(const host_setting<design_type>& s) noexcept {
            if (detail::differs(s.rate_hz, rate)) {
                at_rate(s.rate_hz);
            }
            if (s.cleared != cleared) {
                cleared = s.cleared;
                stage.set_design(kept.keep(s.design));
                rest();
                return;
            }
            stage.set_design(kept.keep(s.design));
        }

        // The conversions' numbers at `rate_hz`, between calls.
        void at_rate(double rate_hz) noexcept {
            rate = rate_hz;
            by   = {static_cast<value_type>(2.0 / rate_hz), static_cast<value_type>(std::log2(880.0 / rate_hz)),
                    static_cast<value_type>(rate_hz / 1000.0)};
        }

        std::size_t run_held(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
            if constexpr (k_generator) {
                (void)in;
                if constexpr (takes_control) {
                    stage.generate_held(st, out);
                }
                else {
                    stage.generate(st, out);
                }
                return out.size() / out_channels;
            }
            else if constexpr (takes_control || takes_key) {
                return stage.run_held(st, ws, in, out);
            }
            else {
                return stage.run(st, ws, in, out);
            }
        }

        template <typename... C>
        std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out,
                        catenae::span<const value_type> key, catenae::span<const C>... control) noexcept {
            if constexpr (units::k_converts) {
                return converted(in, out, key, std::make_index_sequence<control_count>{}, control...);
            }
            else {
                return direct(in, out, key, control...);
            }
        }

        template <typename... C>
        std::size_t direct(catenae::span<const value_type> in, catenae::span<value_type> out,
                           catenae::span<const value_type> key, catenae::span<const C>... control) noexcept {
            if constexpr (k_generator) {
                (void)in;
                (void)key;
                stage.generate(st, out, control...);
                return out.size() / out_channels;
            }
            else if constexpr (takes_key) {
                return stage.run(st, ws, in, out, key, control...);
            }
            else {
                (void)key;
                return stage.run(st, ws, in, out, control...);
            }
        }

        // The controls converted from the host's units a chunk at a time.
        template <std::size_t... I, typename... C>
        std::size_t converted(catenae::span<const value_type> in, catenae::span<value_type> out,
                              catenae::span<const value_type> key, std::index_sequence<I...>,
                              catenae::span<const C>... control) noexcept {
            constexpr std::size_t                                    chunk  = detail::k_control_chunk;
            const std::size_t                                        frames = out.size() / out_channels;
            std::array<std::array<value_type, chunk>, control_count> c{};
            std::size_t                                              done = 0;
            while (done < frames) {
                const std::size_t n = std::min(chunk, frames - done);
                (convert<std::tuple_element_t<I, typename units::units>>(control.subspan(done, n), c[I]), ...);
                direct(k_generator ? in : in.subspan(done * channels, n * channels),
                       out.subspan(done * out_channels, n * out_channels),
                       takes_key ? key.subspan(done * key_channels, n * key_channels) : key,
                       catenae::span<const value_type>(c[I].data(), n)...);
                done += n;
            }
            return done;
        }

        template <typename Unit, typename C>
        void convert(catenae::span<const C> from, std::array<value_type, detail::k_control_chunk>& to) noexcept {
            for (std::size_t i = 0; i < from.size(); ++i) {
                to[i] = detail::control_from_host<Unit>(static_cast<value_type>(from[i]), by);
            }
        }

        detail::kept_design<design_type, catenae::holds_view<Stage>::value> kept;
        Stage                                                               stage;
        typename Stage::state                                               st{};
        bound_type                                                          backing;
        std::uint32_t                                                       cleared = 0;
        double                                                              rate    = 0.0;
        typename detail::host_workspace<Stage>::type                        ws{};
        detail::host_conversion<value_type>                                 by{};
    };

    // Whether the engine runs: silence for `frames` frames before `prepare()`, and the newest
    // setting applied.
    bool ready(std::size_t frames, catenae::span<value_type> out) noexcept {
        if (!m_engine) {
            std::fill(out.data(), out.data() + frames * out_channels, value_type(0));
            return false;
        }
        m_box.take([this](const host_setting<design_type>& s) { m_engine->apply(s); });
        return true;
    }

    void post() noexcept {
        m_box.post(host_setting<design_type>{m_design, m_cleared, m_spec.rate_hz});
    }

    std::optional<engine>                       m_engine;
    catenae::mailbox<host_setting<design_type>> m_box;
    spec_type                                   m_spec{};
    design_type                                 m_design{};
    bound_type                                  m_backing{};
    std::uint32_t                               m_cleared = 0;
};


CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_HOST_H
