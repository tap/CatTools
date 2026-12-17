/// @file stammer.h
/// @brief `cattools::stammer_stage`: tap.stammer~, a live buffer stutter whose history is storage
/// the caller supplies.
///
/// tap.stammer~, after TapTools' `stammer.h` at a2b2260, a brassage in the tradition Roads' *Microsound*
/// (2001) sets out: the input is recorded without a break into a history of `max_history` seconds,
/// and on a grid of `step` ms the stage rolls dice and re-fires a slice of what just went past.
/// At an idle grid point it fires with the probability `density`; a slice is the step divided by k,
/// k drawn from 1 to `divisions`, at least 16 frames; it repeats n times, n drawn from 1 to
/// `repeats`; it reaches back a further `jump` ms times a draw; each repeat runs backward with the
/// probability `reverse`, drawn for each; and each repeat rises and falls over `fade` ms of a
/// quarter sine, at most half the slice. A slice in flight is never cut short, so a grid point only
/// fires while nothing plays. The draws are TapTools' seeded xorshift64*, in its order (fire,
/// division, repeats, jump, way round), so a seed is a performance that replays; at a density of 0
/// no die is rolled and the seed cannot matter. While nothing plays the input passes through
/// untouched at any mix; while a slice plays, `mix` balances the input and the slice at equal power,
/// 0 the input and 100 the slice exactly. `input` scales what is recorded. Its channels share one
/// slicer, so a slice falls on every channel at once.
///
/// The history is a catenae backing: `backing_size()` values, the history's frames (at least 8)
/// times the channels, which the caller supplies and the reset empties (a host takes them at
/// `prepare()`). A design whose history or rate needs another size is a new reset with storage of
/// its size. A repeat train that outlasts the history reads what the write head has laid since.
///
/// Where it differs from TapTools: a slice's frame is read as it was written, where TapTools reads
/// it through its Hermite read at a fraction of 0, the same value for finite input other than -0;
/// `input` and `mix` ramp over `smooth` ms of the design, as TapTools' do; and in `float` the dice
/// are the top 24 bits of the same stream, so a `float` performance is a `double` one's to within a
/// draw that falls on a threshold. A frame calls `sin` in a fade and `cos` and `sin` where the mix
/// moved while a slice plays.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, in place                                                  |
/// | Backing    | the history: frames times channels of `S`, frame-interleaved, emptied at a reset    |
/// | Spec       | step 1 ms and up; density 0 to 1; divisions 1 to 8; repeats 1 to 16; reverse 0 to 1; |
/// |            | jump and fade 0 ms and up; seed; input, linear; mix 0 to 100; smoothing; history     |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none: the input itself while nothing plays                                          |
/// | Tail       | the history's frames, after which every read is of silence                          |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, or a history past 2^31 |
/// |            | frames, `out_of_range`                                                              |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_STAMMER_H
#define CATTOOLS_STAMMER_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.stammer~'s attributes, in their units: TapTools' defaults.
struct stammer_spec {
    double        step        = 250.0;   ///< ms between grid points, 1 and up
    double        density     = 0.5;     ///< the chance an idle grid point fires, 0 to 1
    int           divisions   = 4;       ///< a slice is the step over 1 to this, 1 to 8
    int           repeats     = 4;       ///< a slice repeats 1 to this many times, 1 to 16
    double        reverse     = 0.25;    ///< the chance a repeat runs backward, 0 to 1
    double        jump        = 0.0;     ///< ms a slice may reach back past the newest, 0 and up
    double        fade        = 3.0;     ///< ms of each repeat's flanks, 0 and up
    std::uint64_t seed        = 1;       ///< the performance's
    double        input       = 1.0;     ///< what is recorded, linear
    double        mix         = 100.0;   ///< the slice against the input while one plays, 0 to 100
    double        smooth      = 20.0;    ///< ms a change of input or mix takes
    double        max_history = 4.0;     ///< seconds recorded, at least 0.001
    double        rate_hz     = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr stammer_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &stammer_spec::rate_hz, value);
    }
};


/// The stutter's numbers at one rate, in S.
template <typename S>
struct stammer_design {
    S             density;     ///< 0 to 1
    S             reverse;     ///< 0 to 1
    S             jump;        ///< ms
    S             rate;        ///< frames per second
    S             input;       ///< linear
    S             mix;         ///< 0 to 100
    std::int64_t  step;        ///< frames between grid points, at least 1
    std::int64_t  fade;        ///< frames of a flank, before the slice's half
    std::uint64_t seed;        ///< the stream's
    std::uint32_t capacity;    ///< the history's frames
    std::uint32_t ramp_frames; ///< frames a change of input or mix takes
    int           divisions;   ///< 1 to 8
    int           repeats;     ///< 1 to 16

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0 or the history passes 2^31 frames. Values are
    /// held to their ranges.
    static catenae::expected<stammer_design, catenae::status> from_spec(const stammer_spec& spec) noexcept;
};


namespace detail {

    /// TapTools' seeded xorshift64*: 0 stands for its constant.
    constexpr std::uint64_t stammer_seeded(std::uint64_t seed) noexcept {
        return seed != 0u ? seed : 0x9e3779b97f4a7c15ULL;
    }

    /// The stream's next word.
    inline std::uint64_t stammer_next(std::uint64_t& state) noexcept {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state * 0x2545f4914f6cdd1dULL;
    }

    /// The frames of a history of `seconds` at `rate`, as TapTools buys it (at least a millisecond
    /// and 8 frames), or 0 where it passes 2^31.
    inline std::uint32_t history_frames(double seconds, double rate) noexcept {
        const double frames = std::ceil(std::max(1.0, seconds * 1000.0) * 0.001 * rate);
        if (!(frames <= 2147483648.0)) {
            return 0;
        }
        return static_cast<std::uint32_t>(std::max(8.0, frames));
    }

    /// A draw on [0, 1): TapTools' in `double`, the top 24 bits in `float`.
    template <typename S>
    S stammer_uniform(std::uint64_t& state) noexcept {
        const std::uint64_t r = stammer_next(state);
        if constexpr (std::is_same<S, double>::value) {
            return 0.5 * ((static_cast<double>(r >> 11) * (2.0 / 9007199254740992.0) - 1.0) + 1.0);
        }
        else {
            return static_cast<S>(r >> 40) * S(5.9604644775390625e-8);
        }
    }

} // namespace detail


/// tap.stammer~: the input, or a slice of its history while one plays, on `Ch` channels.
template <typename S, std::size_t Ch = 1>
class stammer_stage : public catenae::one_to_one {
    static_assert(std::is_floating_point<S>::value, "cattools: tap.stammer~ is float or double");
    static_assert(Ch >= 1, "cattools: tap.stammer~ has at least one channel");

  public:
    using input_port    = catenae::port<S, Ch>;  ///< the audio
    using output_port   = catenae::port<S, Ch>;  ///< the input or the slice
    using workspace     = catenae::no_workspace; ///< nothing
    using backing_value = S;                     ///< the history's values
    using sample_type   = S;                     ///< its type
    using design_type   = stammer_design<S>;     ///< what it runs
    using spec_type     = stammer_spec;          ///< what a design is made from

    static constexpr bool is_in_place       = true;
    static constexpr bool has_exact_latency = false; ///< a slice is no delay

    /// The stage's memory: the history's view, the slicer and the two ramps.
    struct state {
        S*                     tape;      ///< the backing, frame-interleaved; null until reset
        std::uint32_t          capacity;  ///< the frames it was bound with
        std::uint32_t          write;     ///< the frame recorded next
        std::uint64_t          rng;       ///< the stream
        std::uint64_t          seed;      ///< the seed it started from
        coefficient_ramp<S, 1> input;     ///< what is recorded
        coefficient_ramp<S, 1> mix;       ///< the balance
        S                      mix_for;   ///< the mix the two gains are for
        S                      dry;       ///< its cosine
        S                      wet;       ///< its sine
        std::int64_t           countdown; ///< frames to the next grid point
        std::int64_t           origin;    ///< the slice's first frame, absolute
        std::int64_t           length;    ///< its frames
        std::int64_t           fade;      ///< its flanks'
        std::int64_t           pos;       ///< the frame of the repeat next played
        std::int64_t           left;      ///< repeats left, this one among them
        std::uint32_t          playing;   ///< whether a slice plays
        std::uint32_t          backward;  ///< whether this repeat runs backward
    };

    /// A stutter of `design`.
    explicit stammer_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The stutter of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<stammer_stage, catenae::status> from_spec(const stammer_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return stammer_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: input and mix ramped to, the rest at the next grid point
    /// or slice, and a new seed restarting the stream.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// None: the input itself while nothing plays.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// The history's frames: after them every read is of silence.
    std::size_t tail_frames() const noexcept {
        return m_design.capacity;
    }

    /// The same.
    std::size_t practical_tail_frames() const noexcept {
        return m_design.capacity;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The history's values: its frames times the channels.
    std::size_t backing_size() const noexcept {
        return static_cast<std::size_t>(m_design.capacity) * Ch;
    }

    /// Binds `tape`, empties it, and rests: nothing plays, the grid at its point, the stream at its seed.
    void reset(state& st, catenae::span<S> tape) const noexcept {
        const std::size_t size = backing_size();
        for (std::size_t i = 0; i < size; ++i) {
            tape[i] = S(0);
        }
        st          = state{};
        st.tape     = tape.data();
        st.capacity = m_design.capacity;
        st.seed     = m_design.seed;
        st.rng      = detail::stammer_seeded(m_design.seed);
        st.input.snap({m_design.input});
        st.mix.snap({m_design.mix});
        st.mix_for = S(-1);
    }

    /// Each frame recorded, then the input, or the slice that plays, balanced by the mix.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        if (st.seed != m_design.seed) {
            st.seed = m_design.seed;
            st.rng  = detail::stammer_seeded(m_design.seed);
        }
        st.input.follow({m_design.input}, m_design.ramp_frames);
        st.mix.follow({m_design.mix}, m_design.ramp_frames);
        const std::size_t frames = in.size() / Ch;
        for (std::size_t f = 0; f < frames; ++f) {
            frame(st, in.data() + f * Ch, out.data() + f * Ch);
        }
        return frames;
    }

  private:
    static std::int64_t wrap(std::int64_t i, std::int64_t n) noexcept {
        return ((i % n) + n) % n;
    }

    // A repeat's flanks, a quarter sine each, exactly 0 at both ends and 1 between.
    static S envelope(std::int64_t i, std::int64_t length, std::int64_t fade) noexcept {
        if (fade <= 0) {
            return S(1);
        }
        const S half_pi = static_cast<S>(detail::k_pi) * S(0.5);
        S       g       = S(1);
        if (i < fade) {
            g = std::sin(half_pi * static_cast<S>(i) / static_cast<S>(fade));
        }
        const std::int64_t from_end = length - 1 - i;
        if (from_end < fade) {
            g = std::min(g, std::sin(half_pi * static_cast<S>(from_end) / static_cast<S>(fade)));
        }
        return g;
    }

    // The dice at an idle grid point, in TapTools' order: fire, division, repeats, jump, way round.
    void maybe_fire(state& st) const noexcept {
        const design_type& d = m_design;
        if (d.density <= S(0)) {
            return;
        }
        if (detail::stammer_uniform<S>(st.rng) >= d.density) {
            return;
        }
        const int          k = 1 + static_cast<int>(detail::stammer_uniform<S>(st.rng) * static_cast<S>(d.divisions));
        const std::int64_t divisor = std::clamp<std::int64_t>(k, 1, d.divisions);
        std::int64_t       length  = std::max<std::int64_t>(16, d.step / divisor);
        const int          n = 1 + static_cast<int>(detail::stammer_uniform<S>(st.rng) * static_cast<S>(d.repeats));
        const auto jump = static_cast<std::int64_t>(detail::stammer_uniform<S>(st.rng) * d.jump * S(0.001) * d.rate);

        // The slice fits the history, its origin and its reach together.
        const std::int64_t room = static_cast<std::int64_t>(st.capacity) - jump - 2;
        length                  = std::clamp<std::int64_t>(length, 16, std::max<std::int64_t>(16, room));

        st.origin   = static_cast<std::int64_t>(st.write) - length - jump;
        st.length   = length;
        st.fade     = std::min(d.fade, length / 2);
        st.left     = std::clamp(n, 1, d.repeats);
        st.pos      = 0;
        st.backward = detail::stammer_uniform<S>(st.rng) < d.reverse ? 1u : 0u;
        st.playing  = 1u;
    }

    void frame(state& st, const S* in, S* out) const noexcept {
        st.input.tick();
        st.mix.tick();
        const S send = st.input.current[0];
        const S mix  = st.mix.current[0];

        const std::size_t w = st.write;
        for (std::size_t c = 0; c < Ch; ++c) {
            st.tape[(w * Ch) + c] = send * in[c];
        }
        st.write = st.write + 1u == st.capacity ? 0u : st.write + 1u;

        if (--st.countdown <= 0) {
            st.countdown = m_design.step;
            if (st.playing == 0u) {
                maybe_fire(st);
            }
        }
        if (st.playing == 0u) {
            for (std::size_t c = 0; c < Ch; ++c) {
                out[c] = in[c];
            }
            return;
        }

        const std::int64_t at   = st.backward != 0u ? (st.origin + st.length - 1 - st.pos) : (st.origin + st.pos);
        const auto         r    = static_cast<std::size_t>(wrap(at, st.capacity));
        const S            gain = envelope(st.pos, st.length, st.fade);
        if (++st.pos >= st.length) {
            st.pos = 0;
            if (--st.left <= 0) {
                st.playing = 0u;
            }
            else {
                st.backward = detail::stammer_uniform<S>(st.rng) < m_design.reverse ? 1u : 0u;
            }
        }

        if (mix <= S(0)) {
            for (std::size_t c = 0; c < Ch; ++c) {
                out[c] = in[c];
            }
            return;
        }
        if (mix >= S(100)) {
            for (std::size_t c = 0; c < Ch; ++c) {
                out[c] = st.tape[(r * Ch) + c] * gain;
            }
            return;
        }
        if (detail::differs(mix, st.mix_for)) {
            const S theta = mix * S(0.01) * (static_cast<S>(detail::k_pi) * S(0.5));
            st.mix_for    = mix;
            st.dry        = std::cos(theta);
            st.wet        = std::sin(theta);
        }
        for (std::size_t c = 0; c < Ch; ++c) {
            out[c] = st.dry * in[c] + st.wet * (st.tape[(r * Ch) + c] * gain);
        }
    }

    design_type m_design;
};


template <typename S>
catenae::expected<stammer_design<S>, catenae::status> stammer_design<S>::from_spec(const stammer_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.step) && std::isfinite(spec.density) && std::isfinite(spec.reverse)
          && std::isfinite(spec.jump) && std::isfinite(spec.fade) && std::isfinite(spec.input)
          && std::isfinite(spec.mix) && std::isfinite(spec.smooth) && std::isfinite(spec.max_history)
          && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    const std::uint32_t capacity = detail::history_frames(spec.max_history, rate);
    if (capacity == 0u) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    // Held so that every count is an integer's: a step or a fade past an hour is an hour.
    constexpr double hour_ms = 3600000.0;
    const double     step_ms = std::clamp(spec.step, 1.0, hour_ms);
    const double     fade_ms = std::clamp(spec.fade, 0.0, hour_ms);

    stammer_design d{};
    d.density     = static_cast<S>(std::clamp(spec.density, 0.0, 1.0));
    d.reverse     = static_cast<S>(std::clamp(spec.reverse, 0.0, 1.0));
    d.jump        = static_cast<S>(std::clamp(spec.jump, 0.0, hour_ms));
    d.rate        = static_cast<S>(rate);
    d.input       = static_cast<S>(spec.input);
    d.mix         = static_cast<S>(std::clamp(spec.mix, 0.0, 100.0));
    d.step        = std::max<std::int64_t>(1, static_cast<std::int64_t>(step_ms * 0.001 * rate));
    d.fade        = static_cast<std::int64_t>(fade_ms * 0.001 * rate);
    d.seed        = spec.seed;
    d.capacity    = capacity;
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    d.divisions   = std::clamp(spec.divisions, 1, 8);
    d.repeats     = std::clamp(spec.repeats, 1, 16);
    return d;
}


/// tap.stammer~ as a host holds it, prepared with its history's storage.
template <typename S, std::size_t Ch = 1>
using stammer = host<stammer_stage<S, Ch>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::stammer_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_STAMMER_H
