/// @file scrub.h
/// @brief `cattools::scrub_stage`: tap.scrub~, a granular playhead over a live history whose
/// storage the caller supplies.
///
/// tap.scrub~, after TapTools' `scrub.h` at a2b2260, granular synthesis as Roads' *Microsound*
/// (2001) sets it out over the history tap.stammer~ records: the input is recorded without a break
/// into `max_history` seconds, and a playhead `position` ms behind the newest frame reads it in
/// Hann-windowed grains of `size` ms, `overlap` of them at once (a hop of the size over the
/// overlap), each read at the rate `pitch` semitones gives and locked to it from its birth. The
/// read advances at that rate across grains too: each grain starts where a head running at the
/// rate stands, wrapped back to the position when it wanders 1.5 grains either way, so a steady
/// tone is transposed and costs a splice at each wrap. `spray` scatters each grain's start up to
/// that many ms further back, by TapTools' seeded draws, and at 0 no die is rolled; `drift` moves
/// the playhead through the history by itself, in units of the rate, looping round it; `freeze`
/// stops the recording, so the playhead reads a fixed history. The windows overlap-add to a
/// constant from an overlap of 2, the sum scaled by 2 over the overlap. `mix` balances the input
/// and the grains at equal power, 0 the input and 100 the grains exactly, and `level` scales the
/// output. A full pool of six grains drops a birth. Its channels share the grains, each reading
/// its own history.
///
/// The history is a catenae backing, as tap.stammer~'s is: `backing_size()` values, its frames
/// times the channels, which the caller supplies and the reset empties (a host takes them at
/// `prepare()`); a design whose history or rate needs another size is a new reset with storage of
/// its size.
///
/// Where it differs from TapTools: in `double` its expressions are TapTools', in their order; in
/// `float` a position in the history is a 32.32 fixed-point frame, the grains', the drift's and the
/// wandering head's, where `float` would hold a frame of a four-second history to a 64th and round
/// a slow drift away, and the spray's draws are the top 24 bits of the same stream. The position,
/// the pitch, the drift, the mix and the level ramp over `smooth` ms of the design, as TapTools'
/// do. A frame calls `cos` for each grain's window, `exp2` where the pitch moved, and `cos` and
/// `sin` where the mix moved.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, in place                                                  |
/// | Backing    | the history: frames times channels of `S`, frame-interleaved, emptied at a reset    |
/// | Spec       | position 0 ms to the history; pitch -24 to 24 semitones; drift -8 to 8; freeze;      |
/// |            | size 1 to 500 ms; overlap 1 to 4; spray 0 ms and up; seed; mix 0 to 100; level;     |
/// |            | smoothing; history                                                                   |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | the position, nominal: at a pitch of 0 and an overlap of 2 or more, a delay of it   |
/// | Tail       | the history's frames; none while frozen, whose history plays on                     |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, or a history past 2^31 |
/// |            | frames, `out_of_range`                                                              |
/// | Not ported | the position and the pitch as signals: catenae has no unit for a time behind the    |
/// |            | input yet (its accepted `unit::frames`) nor for a transposition (tap/catenae#133)   |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SCRUB_H
#define CATTOOLS_SCRUB_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/shift.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/stammer.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.scrub~'s attributes, in their units: TapTools' defaults.
struct scrub_spec {
    double        position    = 0.0;     ///< ms behind the newest frame, 0 to the history
    double        pitch       = 0.0;     ///< semitones, -24 to 24
    double        drift       = 0.0;     ///< the playhead's own motion, units of the rate, -8 to 8
    bool          freeze      = false;   ///< whether the recording stops
    double        size        = 80.0;    ///< ms a grain, 1 to 500
    int           overlap     = 2;       ///< grains at once, 1 to 4
    double        spray       = 0.0;     ///< ms a grain's start may scatter back, 0 and up
    std::uint64_t seed        = 1;       ///< the spray's
    double        mix         = 100.0;   ///< the grains against the input, 0 to 100
    double        level       = 1.0;     ///< the output's, linear
    double        smooth      = 20.0;    ///< ms a change of position, pitch, drift, mix or level takes
    double        max_history = 4.0;     ///< seconds recorded, at least 0.001
    double        rate_hz     = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr scrub_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &scrub_spec::rate_hz, value);
    }
};


/// The playhead's numbers at one rate, in S.
template <typename S>
struct scrub_design {
    S             position;    ///< ms
    S             pitch;       ///< semitones
    S             drift;       ///< units of the rate
    S             spray;       ///< ms
    S             mix;         ///< 0 to 100
    S             level;       ///< linear
    S             rate;        ///< frames per second
    S             size;        ///< ms
    std::uint64_t seed;        ///< the spray's stream
    std::uint32_t capacity;    ///< the history's frames
    std::uint32_t ramp_frames; ///< frames a change takes
    int           overlap;     ///< 1 to 4
    bool          freeze;      ///< whether the recording stops

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0 or the history passes 2^31 frames. Values are
    /// held to their ranges.
    static catenae::expected<scrub_design, catenae::status> from_spec(const scrub_spec& spec) noexcept;
};


/// tap.scrub~: grains of the history at a position and a pitch, on `Ch` channels.
template <typename S, std::size_t Ch = 1>
class scrub_stage : public catenae::one_to_one {
    static_assert(std::is_floating_point<S>::value, "cattools: tap.scrub~ is float or double");
    static_assert(Ch >= 1, "cattools: tap.scrub~ has at least one channel");

    static constexpr bool        k_double = std::is_same<S, double>::value;
    static constexpr std::size_t k_grains = 6; // two deeper than the largest overlap

    /// A position in the history: TapTools' `double`, or a 32.32 fixed-point frame in `float`.
    using address = std::conditional_t<k_double, double, std::int64_t>;

    static constexpr std::int64_t k_one = std::int64_t{1} << 32;

  public:
    using input_port    = catenae::port<S, Ch>;  ///< the audio
    using output_port   = catenae::port<S, Ch>;  ///< the grains, balanced against it
    using workspace     = catenae::no_workspace; ///< nothing
    using backing_value = S;                     ///< the history's values
    using sample_type   = S;                     ///< its type
    using design_type   = scrub_design<S>;       ///< what it runs
    using spec_type     = scrub_spec;            ///< what a design is made from

    static constexpr bool is_in_place       = true;
    static constexpr bool has_exact_latency = false; ///< the position's, nominal

    /// One grain: where it reads, how fast, how long and how far in.
    struct grain {
        address       origin; ///< `double`: where it started; `float`: where it reads next
        address       step;   ///< its rate: a frame's advance
        std::int64_t  length; ///< frames
        std::int64_t  age;    ///< frames read
        std::uint32_t alive;  ///< whether it sounds
    };

    /// The stage's memory: the history's view, the grains, the playhead and the ramps.
    struct state {
        S*                          tape;      ///< the backing, frame-interleaved; null until reset
        std::uint32_t               capacity;  ///< the frames it was bound with
        std::uint32_t               write;     ///< the frame recorded next
        std::uint64_t               rng;       ///< the spray's stream
        std::uint64_t               seed;      ///< the seed it started from
        std::int64_t                countdown; ///< frames to the next birth
        address                     error;     ///< the wandering head's distance from the position
        address                     drifted;   ///< the drift's distance, wrapped round the history
        std::array<grain, k_grains> grains;    ///< the pool
        coefficient_ramp<S, 1>      position;  ///< ms
        coefficient_ramp<S, 1>      pitch;     ///< semitones
        coefficient_ramp<S, 1>      drift;     ///< units of the rate
        coefficient_ramp<S, 1>      mix;       ///< 0 to 100
        coefficient_ramp<S, 1>      level;     ///< linear
        S                           pitch_for; ///< the pitch the rate is for
        S                           ratio;     ///< 2^(pitch / 12)
        S                           mix_for;   ///< the mix the two gains are for
        S                           dry;       ///< its cosine
        S                           wet;       ///< its sine
    };

    /// A playhead of `design`.
    explicit scrub_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The playhead of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<scrub_stage, catenae::status> from_spec(const scrub_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return scrub_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: position, pitch, drift, mix and level ramped to, a grain's
    /// size, overlap and spray at its birth, and a new seed restarting the stream.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The position, nominal.
    catenae::stage_latency latency() const noexcept {
        return {static_cast<float>(m_design.position * S(0.001) * m_design.rate), 0.0f};
    }

    /// The history's frames, after which every read is of silence; none while frozen.
    std::size_t tail_frames() const noexcept {
        return m_design.freeze ? SIZE_MAX : m_design.capacity;
    }

    /// The same.
    std::size_t practical_tail_frames() const noexcept {
        return tail_frames();
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The history's values: its frames times the channels.
    std::size_t backing_size() const noexcept {
        return static_cast<std::size_t>(m_design.capacity) * Ch;
    }

    /// Binds `tape`, empties it, and rests: no grain, the clock at a birth, the stream at its seed.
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
        st.position.snap({m_design.position});
        st.pitch.snap({m_design.pitch});
        st.drift.snap({m_design.drift});
        st.mix.snap({m_design.mix});
        st.level.snap({m_design.level});
        st.pitch_for = S(0);
        st.ratio     = S(1);
        st.mix_for   = S(-1);
    }

    /// Each frame recorded, unless frozen, then the grains, balanced against the input.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        if (st.seed != m_design.seed) {
            st.seed = m_design.seed;
            st.rng  = detail::stammer_seeded(m_design.seed);
        }
        const std::uint32_t r = m_design.ramp_frames;
        st.position.follow({m_design.position}, r);
        st.pitch.follow({m_design.pitch}, r);
        st.drift.follow({m_design.drift}, r);
        st.mix.follow({m_design.mix}, r);
        st.level.follow({m_design.level}, r);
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

    // A count of frames as an address.
    static address frames_of(S v) noexcept {
        if constexpr (k_double) {
            return v;
        }
        else {
            return static_cast<std::int64_t>(v * S(4294967296.0)); // exact: a power of two
        }
    }

    // `a` wrapped onto [0, the history), TapTools' fmod and its correction in `double`.
    static address around(address a, std::uint32_t capacity) noexcept {
        if constexpr (k_double) {
            const double cap = static_cast<double>(capacity);
            a                = std::fmod(a, cap);
            return a < 0.0 ? a + cap : a;
        }
        else {
            return wrap(a, static_cast<std::int64_t>(capacity) * k_one);
        }
    }

    // TapTools' Hermite at `pos`, channel `c`: four frames about it, wrapped round the history.
    static S read(const state& st, address pos, std::size_t c) noexcept {
        std::int64_t base = 0;
        S            frac = S(0);
        if constexpr (k_double) {
            const double fpos = std::floor(pos);
            frac              = pos - fpos;
            base              = static_cast<std::int64_t>(fpos);
        }
        else {
            base = catenae::shift_right(pos, 32);
            frac = static_cast<S>(static_cast<std::uint32_t>(pos - base * k_one)) * S(2.3283064365386963e-10);
        }
        const auto n   = static_cast<std::int64_t>(st.capacity);
        const S    xm1 = st.tape[static_cast<std::size_t>(wrap(base - 1, n)) * Ch + c];
        const S    x0  = st.tape[static_cast<std::size_t>(wrap(base, n)) * Ch + c];
        const S    x1  = st.tape[static_cast<std::size_t>(wrap(base + 1, n)) * Ch + c];
        const S    x2  = st.tape[static_cast<std::size_t>(wrap(base + 2, n)) * Ch + c];
        const S    cc  = (x1 - xm1) * S(0.5);
        const S    v   = x0 - x1;
        const S    w   = cc + v;
        const S    a   = w + v + (x2 - x0) * S(0.5);
        const S    b   = w + a;
        return (((a * frac - b) * frac + cc) * frac + x0);
    }

    // A grain at the head that runs at `ratio`, `lag` frames behind the newest, if one is free.
    void birth(state& st, address lag, S ratio, std::int64_t length, std::int64_t hop) const noexcept {
        grain* g = nullptr;
        for (auto& c : st.grains) {
            if (c.alive == 0u) {
                g = &c;
                break;
            }
        }
        if (g == nullptr) {
            return;
        }
        // The dice only where the spray is armed, so the seed cannot matter at 0.
        const S    spray_frames = m_design.spray > S(0)
                                      ? detail::stammer_uniform<S>(st.rng) * m_design.spray * S(0.001) * m_design.rate
                                      : S(0);
        const auto newest       = static_cast<std::int64_t>(st.write);
        if constexpr (k_double) {
            // The head running at the rate, wrapped into 1.5 grains either side of the position.
            if (!detail::differs(ratio, 1.0)) {
                st.error = 0.0;
            }
            else {
                st.error += static_cast<double>(hop) * (ratio - 1.0);
                const double span = static_cast<double>(length) * 3.0;
                st.error -= span * std::floor(st.error / span + 0.5);
            }
            g->origin = static_cast<double>(newest) - 1.0 - lag + st.error - spray_frames;
            g->step   = ratio;
        }
        else {
            const std::int64_t step = frames_of(ratio);
            if (step == k_one) {
                st.error = 0;
            }
            else {
                st.error += hop * (step - k_one);
                const std::int64_t span = length * 3 * k_one;
                const std::int64_t half = span / 2;
                const std::int64_t k =
                    (st.error + half) >= 0 ? (st.error + half) / span : -((-(st.error + half) + span - 1) / span);
                st.error -= k * span;
            }
            g->origin = newest * k_one - k_one - lag + st.error - frames_of(spray_frames);
            g->step   = step;
        }
        g->length = length;
        g->age    = 0;
        g->alive  = 1u;
    }

    void frame(state& st, const S* in, S* out) const noexcept {
        st.position.tick();
        st.pitch.tick();
        st.drift.tick();
        st.mix.tick();
        st.level.tick();
        const design_type& d = m_design;

        if (!d.freeze) {
            const std::size_t w = st.write;
            for (std::size_t c = 0; c < Ch; ++c) {
                st.tape[(w * Ch) + c] = in[c];
            }
            st.write = st.write + 1u == st.capacity ? 0u : st.write + 1u;
        }

        // The playhead's own motion, wrapped round the history so a drift loops it.
        st.drifted = around(st.drifted - frames_of(st.drift.current[0]), st.capacity);
        address lag{};
        if constexpr (k_double) {
            lag = around(st.position.current[0] * 0.001 * d.rate + st.drifted, st.capacity);
        }
        else {
            lag = around(frames_of(st.position.current[0] * S(0.001) * d.rate) + st.drifted, st.capacity);
        }
        if (detail::differs(st.pitch.current[0], st.pitch_for)) {
            st.pitch_for = st.pitch.current[0];
            st.ratio     = std::exp2(st.pitch_for / S(12));
        }

        const std::int64_t length = std::max<std::int64_t>(16, static_cast<std::int64_t>(d.size * S(0.001) * d.rate));
        const std::int64_t hop    = std::max<std::int64_t>(1, length / d.overlap);
        if (--st.countdown <= 0) {
            st.countdown = hop;
            birth(st, lag, st.ratio, length, hop);
        }

        std::array<S, Ch> sum{};
        for (auto& g : st.grains) {
            if (g.alive == 0u) {
                continue;
            }
            const S phase = static_cast<S>(g.age) / static_cast<S>(g.length);
            const S win   = S(0.5) - S(0.5) * std::cos(S(2) * static_cast<S>(detail::k_pi) * phase);
            address at{};
            if constexpr (k_double) {
                at = g.origin + static_cast<double>(g.age) * g.step;
            }
            else {
                at = g.origin;
                g.origin += g.step;
            }
            for (std::size_t c = 0; c < Ch; ++c) {
                sum[c] += win * read(st, at, c);
            }
            if (++g.age >= g.length) {
                g.alive = 0u;
            }
        }
        const S norm = d.overlap >= 2 ? S(2) / static_cast<S>(d.overlap) : S(1);
        for (std::size_t c = 0; c < Ch; ++c) {
            sum[c] = sum[c] * norm;
        }
        blend(st, in, sum, out);
    }

    /// The grains, `wet`, against the input by the mix's equal-power law, at the level.
    static void blend(state& st, const S* in, const std::array<S, Ch>& wet, S* out) noexcept {
        const S pct = st.mix.current[0];
        const S lin = st.level.current[0];
        if (pct >= S(100)) {
            for (std::size_t c = 0; c < Ch; ++c) {
                out[c] = wet[c] * lin;
            }
            return;
        }
        if (pct <= S(0)) {
            for (std::size_t c = 0; c < Ch; ++c) {
                out[c] = in[c] * lin;
            }
            return;
        }
        if (detail::differs(pct, st.mix_for)) {
            const S theta = pct * S(0.01) * (static_cast<S>(detail::k_pi) * S(0.5));
            st.mix_for    = pct;
            st.dry        = std::cos(theta);
            st.wet        = std::sin(theta);
        }
        for (std::size_t c = 0; c < Ch; ++c) {
            out[c] = (st.dry * in[c] + st.wet * wet[c]) * lin;
        }
    }

    design_type m_design;
};


template <typename S>
catenae::expected<scrub_design<S>, catenae::status> scrub_design<S>::from_spec(const scrub_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.position) && std::isfinite(spec.pitch) && std::isfinite(spec.drift)
          && std::isfinite(spec.size) && std::isfinite(spec.spray) && std::isfinite(spec.mix)
          && std::isfinite(spec.level) && std::isfinite(spec.smooth) && std::isfinite(spec.max_history)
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
    const double history_ms = static_cast<double>(capacity) * 1000.0 / rate;

    scrub_design d{};
    d.position    = static_cast<S>(std::clamp(spec.position, 0.0, history_ms));
    d.pitch       = static_cast<S>(std::clamp(spec.pitch, -24.0, 24.0));
    d.drift       = static_cast<S>(std::clamp(spec.drift, -8.0, 8.0));
    d.spray       = static_cast<S>(std::clamp(spec.spray, 0.0, history_ms));
    d.mix         = static_cast<S>(std::clamp(spec.mix, 0.0, 100.0));
    d.level       = static_cast<S>(spec.level);
    d.rate        = static_cast<S>(rate);
    d.size        = static_cast<S>(std::clamp(spec.size, 1.0, 500.0));
    d.seed        = spec.seed;
    d.capacity    = capacity;
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    d.overlap     = std::clamp(spec.overlap, 1, 4);
    d.freeze      = spec.freeze;
    return d;
}


/// tap.scrub~ as a host holds it, prepared with its history's storage.
template <typename S, std::size_t Ch = 1>
using scrub = host<scrub_stage<S, Ch>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::scrub_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SCRUB_H
