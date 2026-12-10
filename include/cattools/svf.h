/// @file svf.h
/// @brief `cattools::svf`: tap.svf~'s clean circuit on catenae's state-variable filter.
///
/// The object a host holds for tap.svf~: a sample rate given once, parameters in the host's own
/// units (Hz, a resonance from 0 to 1, a morph position, a gain in dB, a smoothing time in ms), a
/// mode and an order, and a block of audio at a time. The filter is catenae's `svf` (Simper's
/// trapezoidal state-variable filter), of one, two or four sections; this header adds only what
/// TapTools' kernel (`taptools/svf.h` at a2b2260) put between the host and that filter: the
/// mapping from the host's units to a design, an order that is chosen at run time, and the thread
/// that sets a parameter being another than the one that runs the audio.
///
/// A parameter is set on the control thread (`set()`, or the setters), where the design is made
/// with catenae's `make()`; the design crosses to the audio thread through a catenae `mailbox`,
/// newest winning, and `process()` applies it before its first frame. A change of frequency,
/// resonance, morph or gain is ramped over the smoothing time by catenae's `svf`, which moves the
/// filter's own numbers (`g`, `k` and the mixes) linearly; a change of mode or order applies at
/// once, as TapTools' does. `clear()` is a count carried with the design, so a clear is never lost
/// behind a later change.
///
/// What it maps, from TapTools' kernel: order 2, 4 or 8 is one, two or four sections (any other
/// order snaps down, as there); the bell and the shelves run one section at any order; at one
/// section the resonance is a Q, `1 / max(sqrt(2) (1 - r), 1/100)`, and at two or four it is
/// catenae's `resonance`, which scales the last section's 1/Q by `1 - r` down to 1/100, the same
/// law; the bell's and the shelves' Q is `sqrt(1/2) / max(1 - r, 1e-4)` as there, held to 100,
/// catenae's largest. Frequencies are held to 1 Hz to 20 kHz, then to 0.49 of the rate and to
/// catenae's range for S (in `float`, 1e-4 of the rate: 4.8 Hz at 48 kHz).
///
/// | Contract   |                                                                                         |
/// |------------|-----------------------------------------------------------------------------------------|
/// | Formats    | `float` and `double` (a Max host's is `double`)                                         |
/// | Channels   | `Ch`, interleaved, a compile-time count; a Max object runs one, and `mc.` the rest       |
/// | Threads    | `prepare()` with the audio stopped; `set()`, the setters and `clear()` on one control   |
/// |            | thread; `process()` on one audio thread                                                  |
/// | Ramps      | frequency, resonance, morph and gain over `smooth` ms, linear in `g`, `k` and the mixes |
/// | Jumps      | a change of mode or order; a clear, which also ends a ramp                               |
/// | Refused    | a parameter that is not finite: `invalid_argument`, and nothing is posted               |
/// | Not ported | a cutoff at signal rate; the driven circuit is `svf_driven.h`'s                         |
///
/// The driven circuit (a tanh in the band node, oversampled) is a nonlinear stage catenae does not
/// have, written here (`svf_driven.h`); a host that offers both circuits holds both. Not ported
/// yet: a cutoff at signal rate, which waits on catenae's control input (its trial's T2). In TapTools a ramp moves the
/// frequency in Hz and recomputes `tan` every frame; here it moves `g` linearly, so a sweep's path differs while it
/// ramps and its ends are the same filter. The host flushes subnormals to zero, as catenae assumes.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SVF_H
#define CATTOOLS_SVF_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/mailbox.h"
#include "catenae/span.h"
#include "catenae/svf.h"
#include "catenae/svf_design.h"

namespace cattools {

    /// tap.svf~'s modes, in its order (the Max attribute's indices).
    enum class svf_mode : std::uint8_t {
        lowpass,    ///< low-pass
        highpass,   ///< high-pass
        bandpass,   ///< band-pass, its peak Q
        notch,      ///< notch
        peak,       ///< high-pass less low-pass
        allpass,    ///< all-pass
        morph,      ///< low-pass, band-pass, high-pass, notch and back, by `morph`
        bell,       ///< peaking EQ, one section
        low_shelf,  ///< low shelf, one section
        high_shelf, ///< high shelf, one section
    };


    /// What the host sets, in its own units. TapTools' defaults.
    struct svf_params {
        svf_mode mode      = svf_mode::lowpass; ///< the response
        int      order     = 2;                 ///< 2, 4 or 8 (12, 24 or 48 dB an octave)
        double   frequency = 1000.0;            ///< the cutoff or centre, Hz
        double   resonance = 0.0;               ///< 0, maximally flat, to 1
        double   morph     = 0.0;               ///< 0 to 1, in `morph` mode
        double   gain      = 0.0;               ///< dB, -24 to 24, for the bell and the shelves
        double   smooth    = 20.0;              ///< ms a change of a parameter takes
    };


    /// The modes that run one section at any order.
    constexpr bool is_eq(svf_mode mode) noexcept {
        return mode == svf_mode::bell || mode == svf_mode::low_shelf || mode == svf_mode::high_shelf;
    }


    /// The order an `order` snaps to: 8, 4 or 2, as TapTools' does.
    constexpr int snapped_order(int order) noexcept {
        return order >= 8 ? 8 : (order >= 4 ? 4 : 2);
    }


    /// The sections `params` run: 1, 2 or 4.
    constexpr std::size_t sections_for(const svf_params& params) noexcept {
        if (is_eq(params.mode)) {
            return 1;
        }
        const int order = snapped_order(params.order);
        return order == 8 ? 4 : (order == 4 ? 2 : 1);
    }


    /// Whether every number of `params` is finite.
    inline bool finite(const svf_params& params) noexcept {
        return std::isfinite(params.frequency) && std::isfinite(params.resonance) && std::isfinite(params.morph)
               && std::isfinite(params.gain) && std::isfinite(params.smooth);
    }


    /// `params` held to tap.svf~'s ranges, as TapTools' `clamp_param` holds them; a value that is
    /// not finite is left as it is, for the designer to refuse.
    inline svf_params clamped(const svf_params& params) noexcept {
        svf_params out  = params;
        const auto hold = [](double x, double lo, double hi) { return std::isfinite(x) ? std::clamp(x, lo, hi) : x; };
        out.order       = snapped_order(params.order);
        out.frequency   = hold(params.frequency, 1.0, 20000.0);
        out.resonance   = hold(params.resonance, 0.0, 1.0);
        out.morph       = hold(params.morph, 0.0, 1.0);
        out.gain        = hold(params.gain, -24.0, 24.0);
        out.smooth      = hold(params.smooth, 0.0, 10000.0);
        return out;
    }


    /// The spec of catenae's filter for `params` at `sample_rate`, `ramp_frames` its ramp. The
    /// parameters are held first (`clamped`).
    template <typename S>
    catenae::svf_spec<S> svf_spec_for(const svf_params& params, double sample_rate,
                                      std::uint32_t ramp_frames) noexcept {
        using real                    = typename catenae::svf_spec<S>::real;
        constexpr double k_root_half  = 0.70710678118654752; // the Butterworth Q of one section
        constexpr double k_least_damp = 0.01;                // TapTools' clean floor, catenae's 1/100
        constexpr double k_largest_q  = 100.0;               // catenae's largest Q
        const svf_params p            = clamped(params);
        const double     hz           = std::min(p.frequency, 0.49 * sample_rate);
        const double     cycles       = hz / sample_rate;
        const double     lo           = static_cast<double>(catenae::svf_min_frequency<S>);
        const double     hi           = static_cast<double>(catenae::svf_max_frequency<S>);
        const double     frequency    = std::isfinite(cycles) ? std::clamp(cycles, lo, hi) : cycles;

        double q = k_root_half;
        if (is_eq(p.mode)) {
            q = std::min(k_root_half / std::max(1.0 - p.resonance, 1e-4), k_largest_q);
        }
        else if (sections_for(p) == 1) {
            q = 1.0 / std::max((1.0 / k_root_half) * (1.0 - p.resonance), k_least_damp);
        }

        static constexpr catenae::svf_response k_response[] = {
            catenae::svf_response::lowpass,    catenae::svf_response::highpass, catenae::svf_response::bandpass,
            catenae::svf_response::notch,      catenae::svf_response::peak,     catenae::svf_response::allpass,
            catenae::svf_response::morph,      catenae::svf_response::bell,     catenae::svf_response::low_shelf,
            catenae::svf_response::high_shelf,
        };
        return catenae::svf_spec<S>{k_response[static_cast<std::size_t>(p.mode)],
                                    static_cast<real>(frequency),
                                    static_cast<real>(q),
                                    static_cast<real>(p.resonance),
                                    static_cast<real>(p.morph),
                                    static_cast<real>(p.gain),
                                    ramp_frames};
    }


    /// The frames `smooth_ms` is at `sample_rate`, held to catenae's longest ramp, 2^24.
    inline std::uint32_t ramp_frames_for(double smooth_ms, double sample_rate) noexcept {
        const double frames = std::round(smooth_ms * 0.001 * sample_rate);
        if (!(frames > 0.0)) {
            return 0;
        }
        return static_cast<std::uint32_t>(std::min(frames, 16777216.0));
    }


    /// One design of one, two or four sections, and the count of clears so far: what crosses from
    /// the control thread to the audio thread. Trivially copyable, so a mailbox carries it.
    template <typename S>
    class svf_setting {
      public:
        using one_design  = catenae::svf_design<S, 1>; ///< order 2, and the bell and the shelves
        using two_design  = catenae::svf_design<S, 2>; ///< order 4
        using four_design = catenae::svf_design<S, 4>; ///< order 8

        /// One section's design, after `clears` clears.
        constexpr svf_setting(const one_design& design, std::uint32_t clears) noexcept
        : m_sections(1)
        , m_clears(clears)
        , m_one(design) {}

        /// Two sections' design, after `clears` clears.
        constexpr svf_setting(const two_design& design, std::uint32_t clears) noexcept
        : m_sections(2)
        , m_clears(clears)
        , m_two(design) {}

        /// Four sections' design, after `clears` clears.
        constexpr svf_setting(const four_design& design, std::uint32_t clears) noexcept
        : m_sections(4)
        , m_clears(clears)
        , m_four(design) {}

        /// 1, 2 or 4.
        constexpr std::size_t sections() const noexcept {
            return m_sections;
        }

        /// How many clears the host has asked for.
        constexpr std::uint32_t clears() const noexcept {
            return m_clears;
        }

        /// The design, where `sections()` is 1.
        constexpr const one_design& one() const noexcept {
            return m_one;
        }

        /// The design, where `sections()` is 2.
        constexpr const two_design& two() const noexcept {
            return m_two;
        }

        /// The design, where `sections()` is 4.
        constexpr const four_design& four() const noexcept {
            return m_four;
        }

      private:
        std::uint8_t  m_sections;
        std::uint32_t m_clears;
        union {
            one_design  m_one;
            two_design  m_two;
            four_design m_four;
        };
    };


    /// The audio thread's side: catenae's filter at one, two and four sections, each with its
    /// state, one of them running. Made on the control thread, then used on the audio thread alone.
    template <typename S, std::size_t Ch>
    class svf_engine {
      public:
        using one_stage  = catenae::svf<S, Ch, 1>; ///< order 2, and the bell and the shelves
        using two_stage  = catenae::svf<S, Ch, 2>; ///< order 4
        using four_stage = catenae::svf<S, Ch, 4>; ///< order 8
        using value_type = catenae::storage_t<S>;  ///< a sample

        /// The three filters at their designs, `sections` of them running, at rest.
        svf_engine(const typename one_stage::design_type& one, const typename two_stage::design_type& two,
                   const typename four_stage::design_type& four, std::size_t sections) noexcept
        : m_one(one)
        , m_two(two)
        , m_four(four)
        , m_sections(sections) {
            m_one.reset(m_one_state);
            m_two.reset(m_two_state);
            m_four.reset(m_four_state);
        }

        /// A setting from the control thread. A design for the filter running is ramped to; one for
        /// another filter makes that filter the one running, at rest at its design. A new count of
        /// clears puts the running filter at rest.
        void apply(const svf_setting<S>& setting) noexcept {
            const bool switched = setting.sections() != m_sections;
            m_sections          = setting.sections();
            if (m_sections == 1) {
                m_one.set_design(setting.one());
            }
            else if (m_sections == 2) {
                m_two.set_design(setting.two());
            }
            else {
                m_four.set_design(setting.four());
            }
            if (switched || setting.clears() != m_clears) {
                m_clears = setting.clears();
                rest();
            }
        }

        /// `in`'s frames through the running filter into `out`; the frames run.
        std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
            catenae::no_workspace none{};
            if (m_sections == 1) {
                return m_one.run(m_one_state, none, in, out);
            }
            if (m_sections == 2) {
                return m_two.run(m_two_state, none, in, out);
            }
            return m_four.run(m_four_state, none, in, out);
        }

        /// 1, 2 or 4.
        std::size_t sections() const noexcept {
            return m_sections;
        }

      private:
        /// The running filter at rest at its design.
        void rest() noexcept {
            if (m_sections == 1) {
                m_one.reset(m_one_state);
            }
            else if (m_sections == 2) {
                m_two.reset(m_two_state);
            }
            else {
                m_four.reset(m_four_state);
            }
        }

        one_stage                  m_one;
        two_stage                  m_two;
        four_stage                 m_four;
        typename one_stage::state  m_one_state{};
        typename two_stage::state  m_two_state{};
        typename four_stage::state m_four_state{};
        std::size_t                m_sections;
        std::uint32_t              m_clears = 0;
    };


    /// tap.svf~'s clean circuit over `Ch` interleaved channels of S: what a host holds.
    template <typename S, std::size_t Ch = 1>
    class svf {
        static_assert(std::is_same<S, float>::value || std::is_same<S, double>::value,
                      "cattools: svf is float or double; fixed point is not ported yet");

      public:
        using value_type = catenae::storage_t<S>; ///< a sample
        using params     = svf_params;            ///< what the host sets
        using status     = catenae::status;       ///< why a setting was refused

        /// Not prepared: `process()` writes silence until `prepare()`.
        svf() noexcept = default;

        svf(const svf&)            = delete;
        svf& operator=(const svf&) = delete;

        /// The rate and the first parameters, at rest; the parameters held, or why they were
        /// refused, in which case the object is not prepared. With the audio stopped.
        catenae::expected<params, status> prepare(double sample_rate, const params& first = {}) noexcept {
            m_engine.reset();
            m_box.reset();
            if (!(sample_rate > 0.0) || !std::isfinite(sample_rate)) {
                return catenae::unexpected<status>(status::out_of_range);
            }
            if (!finite(first)) {
                return catenae::unexpected<status>(status::invalid_argument);
            }
            m_rate                      = sample_rate;
            const params        held    = clamped(first);
            const std::uint32_t no_ramp = 0;
            // Each filter's design for these parameters, or for a low-pass at their frequency where
            // a bell or a shelf has no design of two or four sections. Only the running one is heard.
            svf_params lowpass     = held;
            lowpass.mode           = svf_mode::lowpass;
            const svf_params& many = is_eq(held.mode) ? lowpass : held;
            const auto        one  = one_design::make(svf_spec_for<S>(held, m_rate, no_ramp));
            const auto        two  = two_design::make(svf_spec_for<S>(with_order(many, 4), m_rate, no_ramp));
            const auto        four = four_design::make(svf_spec_for<S>(with_order(many, 8), m_rate, no_ramp));
            if (!one) {
                return catenae::unexpected<status>(one.error());
            }
            if (!two) {
                return catenae::unexpected<status>(two.error());
            }
            if (!four) {
                return catenae::unexpected<status>(four.error());
            }
            const std::size_t sections = sections_for(held);
            m_engine.emplace(*one, *two, *four, sections);
            m_params   = held;
            m_mode     = held.mode;
            m_sections = sections;
            m_clears   = 0;
            return held;
        }

        /// New parameters, ramped to over their `smooth`, or at once where the mode or the order
        /// changed; the parameters held, or why they were refused, in which case nothing changes.
        /// On the control thread, after `prepare()`.
        catenae::expected<params, status> set(const params& next) noexcept {
            if (!m_engine) {
                return catenae::unexpected<status>(status::unsupported);
            }
            if (!finite(next)) {
                return catenae::unexpected<status>(status::invalid_argument);
            }
            const params        held     = clamped(next);
            const std::size_t   sections = sections_for(held);
            const bool          jump     = held.mode != m_mode || sections != m_sections;
            const std::uint32_t ramp     = jump ? 0 : ramp_frames_for(held.smooth, m_rate);
            const auto          spec     = svf_spec_for<S>(held, m_rate, ramp);
            if (sections == 1) {
                const auto design = one_design::make(spec);
                if (!design) {
                    return catenae::unexpected<status>(design.error());
                }
                m_box.post(svf_setting<S>(*design, m_clears));
            }
            else if (sections == 2) {
                const auto design = two_design::make(spec);
                if (!design) {
                    return catenae::unexpected<status>(design.error());
                }
                m_box.post(svf_setting<S>(*design, m_clears));
            }
            else {
                const auto design = four_design::make(spec);
                if (!design) {
                    return catenae::unexpected<status>(design.error());
                }
                m_box.post(svf_setting<S>(*design, m_clears));
            }
            m_params   = held;
            m_mode     = held.mode;
            m_sections = sections;
            m_last     = spec;
            m_posted   = true;
            return held;
        }

        /// The parameters last held.
        const params& parameters() const noexcept {
            return m_params;
        }

        /// The rate `prepare()` was given.
        double sample_rate() const noexcept {
            return m_rate;
        }

        /// The mode, at once.
        catenae::expected<params, status> set_mode(svf_mode mode) noexcept {
            params p = m_params;
            p.mode   = mode;
            return set(p);
        }

        /// The order, 2, 4 or 8, at once.
        catenae::expected<params, status> set_order(int order) noexcept {
            params p = m_params;
            p.order  = order;
            return set(p);
        }

        /// The cutoff or centre in Hz, ramped.
        catenae::expected<params, status> set_frequency(double hz) noexcept {
            params p    = m_params;
            p.frequency = hz;
            return set(p);
        }

        /// The resonance, 0 to 1, ramped.
        catenae::expected<params, status> set_resonance(double resonance) noexcept {
            params p    = m_params;
            p.resonance = resonance;
            return set(p);
        }

        /// The morph position, 0 to 1, ramped.
        catenae::expected<params, status> set_morph(double morph) noexcept {
            params p = m_params;
            p.morph  = morph;
            return set(p);
        }

        /// The bell's or a shelf's gain in dB, ramped.
        catenae::expected<params, status> set_gain(double db) noexcept {
            params p = m_params;
            p.gain   = db;
            return set(p);
        }

        /// The time later changes take, in ms. Changes nothing now.
        void set_smooth(double ms) noexcept {
            if (std::isfinite(ms)) {
                m_params.smooth = std::clamp(ms, 0.0, 10000.0);
            }
        }

        /// Silence in the filter from the next `process()`, its parameters unchanged and any ramp
        /// ended. On the control thread, after `prepare()`.
        void clear() noexcept {
            if (!m_engine) {
                return;
            }
            ++m_clears;
            // A clear is carried with a design: the last one posted, or this one with no ramp.
            auto spec = m_posted ? m_last : svf_spec_for<S>(m_params, m_rate, 0);
            if (m_sections == 1) {
                post_made<one_design>(spec);
            }
            else if (m_sections == 2) {
                post_made<two_design>(spec);
            }
            else {
                post_made<four_design>(spec);
            }
        }

        /// `in`'s frames, `Ch` interleaved samples each, through the filter into `out`, which may be
        /// `in`; the frames written. Silence before `prepare()`. On the audio thread.
        std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            if (!m_engine) {
                std::fill(out.data(), out.data() + frames * Ch, value_type(0));
                return frames;
            }
            m_box.take([this](const svf_setting<S>& setting) { m_engine->apply(setting); });
            return m_engine->run(in.first(frames * Ch), out.first(frames * Ch));
        }

      private:
        using one_design  = catenae::svf_design<S, 1>;
        using two_design  = catenae::svf_design<S, 2>;
        using four_design = catenae::svf_design<S, 4>;

        static params with_order(params p, int order) noexcept {
            p.order = order;
            return p;
        }

        template <typename Design>
        void post_made(const catenae::svf_spec<S>& spec) noexcept {
            const auto design = Design::make(spec);
            if (design) {
                m_box.post(svf_setting<S>(*design, m_clears));
            }
        }

        std::optional<svf_engine<S, Ch>> m_engine;
        catenae::mailbox<svf_setting<S>> m_box;
        params                           m_params{};
        svf_mode                         m_mode     = svf_mode::lowpass;
        std::size_t                      m_sections = 1;
        std::uint32_t                    m_clears   = 0;
        double                           m_rate     = 0.0;
        catenae::svf_spec<S>             m_last{};
        bool                             m_posted = false;
    };

} // namespace cattools

#endif // CATTOOLS_SVF_H
