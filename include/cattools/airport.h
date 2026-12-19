/// @file airport.h
/// @brief `cattools::airport_stage` and `cattools::reel_stage`: tap.airport~ and tap.reel~, free-running
/// tape loops whose tape is storage the caller supplies.
///
/// After TapTools' `airport.h` and `tape_loop.h` at a2b2260, a recreation of the tape system behind
/// "2/1" on Eno's *Music for Airports* (1978) as his published accounts describe it (the album's
/// notes; *A Year with Swollen Appendices*, 1996): loops of unequal lengths, each holding one
/// phrase, all running free, so the phrases drift in and out of coincidence. A lane is one loop: a
/// head that plays and records at a whole frame, its playback shaded by a one-pole low-pass and a
/// DC blocker below `darken` Hz (none at 20 kHz, where the lane's sound is its tape's exactly), set
/// by `level` and placed by an equal-power `pan` with exact ends. `record` punches the input onto
/// the tape where the head is, read before it is written, so the pass before is what is heard;
/// off, the tape holds. tap.airport~ is up to eight lanes, `loops` of them heard, summed; tap.reel~
/// is one. Nothing but a reset moves a head: a new `length` is a splice, the head kept modulo the
/// new length, and the tape kept.
///
/// The tape is a catenae backing: a lane's frames (`max_loop` seconds, at least 8) times the lanes,
/// which the caller supplies and a reset empties. A design whose `max_loop` or rate needs another
/// size is a new reset with storage of its size.
///
/// Where it differs from TapTools: a frame is read as it was written, where TapTools reads it
/// through its Hermite read at a fraction of 0, the same value for finite tape other than -0; and
/// in `float` the shading's coefficient ramps with `darken`, linearly between the two filters'
/// coefficients, where TapTools computes it from the ramped Hz each frame, as the `double` stage
/// does. A frame calls `cos` and `sin` where a pan moves.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 1>` in; `port<S, 2>` out, left and right                                   |
/// | Backing    | the tape: a lane's frames times the lanes of `S`, a lane after another, emptied at   |
/// |            | a reset                                                                             |
/// | Spec       | per lane, length 0.5 s and up, level, pan -1 to 1, darken 20 Hz to 20 kHz, record;  |
/// |            | the loops heard, 0 to 8 (tap.airport~); smoothing; `max_loop` seconds                |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none: a lane plays its tape, the input reaching it a length later where it records |
/// | Tail       | endless: a tape plays on (`endless_tail`)                                           |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, or tape past 2^31      |
/// |            | values, `out_of_range`                                                              |
/// | Not ported | the `phase` report, a value the audio thread would post to the control thread,      |
/// |            | which the host does not carry                                                       |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_AIRPORT_H
#define CATTOOLS_AIRPORT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// One lane's attributes, in their units.
struct tape_lane {
    double length = 1.0;     ///< seconds, 0.5 and up, at most `max_loop`
    double level  = 1.0;     ///< linear, any sign
    double pan    = 0.0;     ///< -1 left to 1 right, equal power
    double darken = 20000.0; ///< Hz, 20 to 20000; 20000 leaves the tape as it is
    bool   record = false;   ///< whether the input is punched onto the tape
};


/// tap.reel~'s attributes: one lane, the Max object's defaults.
struct reel_spec {
    static constexpr std::size_t lanes = 1; ///< one loop

    tape_lane lane{};             ///< the loop
    double    smooth   = 20.0;    ///< ms a change of level, pan or darken takes
    double    max_loop = 30.0;    ///< seconds of tape, at least 0.5
    double    rate_hz  = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr reel_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &reel_spec::rate_hz, value);
    }
};


/// tap.airport~'s attributes: eight lanes, `loops` of them heard. The Max object's defaults: one
/// loop of a second, the other lanes at the least length until set.
struct airport_spec {
    static constexpr std::size_t lanes = 8; ///< the loops it holds

    int                          loops = 1; ///< the lanes heard, the first ones, 0 to 8
    std::array<tape_lane, lanes> lane{{{1.0}, {0.5}, {0.5}, {0.5}, {0.5}, {0.5}, {0.5}, {0.5}}}; ///< each loop
    double                       smooth   = 20.0;    ///< ms a change of level, pan or darken takes
    double                       max_loop = 30.0;    ///< seconds of tape a lane, at least 0.5
    double                       rate_hz  = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr airport_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &airport_spec::rate_hz, value);
    }
};


namespace detail {

    inline std::size_t tape_loops(const reel_spec&) noexcept {
        return 1;
    }

    inline std::size_t tape_loops(const airport_spec& spec) noexcept {
        return static_cast<std::size_t>(std::clamp(spec.loops, 0, 8));
    }

    inline const tape_lane& tape_lane_of(const reel_spec& spec, std::size_t) noexcept {
        return spec.lane;
    }

    inline const tape_lane& tape_lane_of(const airport_spec& spec, std::size_t i) noexcept {
        return spec.lane[i];
    }

    constexpr double k_darken_floor_hz = 20.0;                       // TapTools' band for the shading's corner
    constexpr double k_darken_ceil_hz  = 20000.0;                    // and its top, where the shading is bypassed
    constexpr double k_dc_block_r      = 0.999;                      // the shading's DC blocker's pole
    constexpr double k_dc_block_norm   = (1.0 + k_dc_block_r) * 0.5; // its gain at Nyquist, 1

    /// A lane's frames for `seconds`, as TapTools counts them (at least half a second), held to
    /// [8, `capacity`].
    inline std::uint32_t tape_frames(double seconds, double rate, std::uint32_t capacity) noexcept {
        const double frames = std::ceil(std::max(0.5, seconds) * rate);
        return static_cast<std::uint32_t>(std::clamp(frames, 8.0, static_cast<double>(capacity)));
    }

} // namespace detail


/// The loops' numbers at one rate, in S.
template <typename S, typename Spec>
struct tape_loops_design {
    static constexpr std::size_t lanes = Spec::lanes; ///< the lanes it holds

    std::array<S, lanes>             level;       ///< linear
    std::array<S, lanes>             pan;         ///< -1 to 1
    std::array<S, lanes>             darken;      ///< Hz, 20 to 20000
    std::array<S, lanes>             pole;        ///< the shading's coefficient at `darken`
    std::array<std::uint32_t, lanes> frames;      ///< each loop's length
    std::array<std::uint8_t, lanes>  record;      ///< whether each records
    S                                rate;        ///< frames per second
    std::uint32_t                    capacity;    ///< a lane's frames of tape
    std::uint32_t                    ramp_frames; ///< frames a change takes
    std::uint32_t                    loops;       ///< the lanes heard

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0 or the tape passes 2^31 values. Values are
    /// held to their ranges.
    static catenae::expected<tape_loops_design, catenae::status> from_spec(const Spec& spec) noexcept;
};


/// Free-running tape loops of `Spec::lanes` lanes, mono in and stereo out.
template <typename S, typename Spec>
class tape_loops_stage : public catenae::one_to_one {
    static_assert(std::is_floating_point<S>::value, "cattools: tap.airport~ is float or double");
    static constexpr bool        k_double = std::is_same<S, double>::value;
    static constexpr std::size_t k_lanes  = Spec::lanes;

  public:
    using input_port    = catenae::port<S, 1>;        ///< what is recorded
    using output_port   = catenae::port<S, 2>;        ///< left and right
    using workspace     = catenae::no_workspace;      ///< nothing
    using backing_value = S;                          ///< the tape's values
    using sample_type   = S;                          ///< its type
    using design_type   = tape_loops_design<S, Spec>; ///< what it runs
    using spec_type     = Spec;                       ///< what a design is made from

    static constexpr bool is_in_place       = false;
    static constexpr bool has_exact_latency = false; ///< a loop is no delay

    /// One lane's memory: its head, its ramps and its shading.
    struct lane {
        std::uint32_t          head;      ///< the frame played next
        std::uint32_t          frames;    ///< the length it wraps at
        coefficient_ramp<S, 1> level;     ///< linear
        coefficient_ramp<S, 1> pan;       ///< -1 to 1
        coefficient_ramp<S, 1> darken;    ///< Hz
        coefficient_ramp<S, 1> pole;      ///< the coefficient, in `float`
        S                      shade_for; ///< the Hz `a` is for, in `double`
        S                      a;         ///< the low-pass's coefficient, in `double`
        S                      low;       ///< the low-pass's
        S                      dc_in;     ///< the blocker's input before
        S                      dc_out;    ///< and its output
        S                      pan_for;   ///< the pan the two gains are for
        S                      left;      ///< its cosine
        S                      right;     ///< its sine
    };

    /// The stage's memory: the tape's view and the lanes.
    struct state {
        S*                        tape;     ///< the backing, a lane after another; null until reset
        std::uint32_t             capacity; ///< a lane's frames it was bound with
        std::array<lane, k_lanes> lanes;    ///< each loop
    };

    /// Loops of `design`.
    explicit tape_loops_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The loops of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<tape_loops_stage, catenae::status> from_spec(const Spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return tape_loops_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: level, pan and darken ramped to, a length spliced and the
    /// record gates and the loops heard at once.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// None: a lane plays its tape.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: a tape plays on.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The tape's values: a lane's frames times the lanes.
    std::size_t backing_size() const noexcept {
        return static_cast<std::size_t>(m_design.capacity) * k_lanes;
    }

    /// Binds `tape`, empties it, and rests: every head at its start, every number at the design's.
    void reset(state& st, catenae::span<S> tape) const noexcept {
        const std::size_t size = backing_size();
        for (std::size_t i = 0; i < size; ++i) {
            tape[i] = S(0);
        }
        st          = state{};
        st.tape     = tape.data();
        st.capacity = m_design.capacity;
        for (std::size_t j = 0; j < k_lanes; ++j) {
            lane& l  = st.lanes[j];
            l.frames = m_design.frames[j];
            l.level.snap({m_design.level[j]});
            l.pan.snap({m_design.pan[j]});
            l.darken.snap({m_design.darken[j]});
            l.pole.snap({m_design.pole[j]});
            l.shade_for = m_design.darken[j];
            l.a         = m_design.pole[j];
            l.pan_for   = S(-2);
        }
    }

    /// Each heard lane played onto the two outputs, the input punched onto any that records.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        for (std::size_t j = 0; j < k_lanes; ++j) {
            lane& l = st.lanes[j];
            l.level.follow({m_design.level[j]}, m_design.ramp_frames);
            l.pan.follow({m_design.pan[j]}, m_design.ramp_frames);
            l.darken.follow({m_design.darken[j]}, m_design.ramp_frames);
            l.pole.follow({m_design.pole[j]}, m_design.ramp_frames);
            if (l.frames != m_design.frames[j]) { // a splice: the head kept modulo the new length
                l.frames = m_design.frames[j];
                l.head %= l.frames;
            }
        }
        const std::size_t frames = std::min(in.size(), out.size() / 2);
        const std::size_t heard  = std::min<std::size_t>(m_design.loops, k_lanes);
        for (std::size_t f = 0; f < frames; ++f) {
            S left  = S(0);
            S right = S(0);
            for (std::size_t j = 0; j < heard; ++j) {
                play(st, j, in[f], left, right);
            }
            out[2 * f]     = left;
            out[2 * f + 1] = right;
        }
        return frames;
    }

  private:
    // The shading: a one-pole low-pass and the normalized DC blocker, TapTools' wear at no drive.
    static S shade(lane& l, S a, S x) noexcept {
        l.low += a * (x - l.low);
        const S sat = l.low;
        const S y =
            static_cast<S>(detail::k_dc_block_norm) * (sat - l.dc_in) + static_cast<S>(detail::k_dc_block_r) * l.dc_out;
        l.dc_in  = sat;
        l.dc_out = std::abs(y) < S(1e-15) ? S(0) : y;
        return l.dc_out;
    }

    // One lane's frame onto the outputs, in TapTools' order; then the record head and the advance.
    void play(state& st, std::size_t j, S x, S& left, S& right) const noexcept {
        lane&   l      = st.lanes[j];
        S*      tape   = st.tape + (j * st.capacity);
        const S played = tape[l.head];
        l.darken.tick();
        l.pole.tick();
        const S hz    = l.darken.current[0];
        S       toned = played;
        if (hz < static_cast<S>(detail::k_darken_ceil_hz)) { // the ceiling bypasses it
            if constexpr (k_double) {
                if (detail::differs(hz, l.shade_for)) {
                    l.shade_for = hz;
                    l.a         = 1.0 - std::exp(-2.0 * detail::k_pi * hz / m_design.rate);
                }
                toned = shade(l, l.a, played);
            }
            else {
                toned = shade(l, l.pole.current[0], played);
            }
        }
        l.level.tick();
        l.pan.tick();
        const S g   = l.level.current[0] * toned;
        const S pan = l.pan.current[0];
        if (pan <= S(-1)) {
            left += g;
        }
        else if (pan >= S(1)) {
            right += g;
        }
        else {
            if (detail::differs(pan, l.pan_for)) {
                const S theta = (pan + S(1)) * S(0.25) * static_cast<S>(detail::k_pi);
                l.pan_for     = pan;
                l.left        = std::cos(theta);
                l.right       = std::sin(theta);
            }
            left += l.left * g;
            right += l.right * g;
        }
        if (m_design.record[j] != 0u) { // read before written: the pass before is heard
            tape[l.head] = x;
        }
        l.head = l.head + 1u == l.frames ? 0u : l.head + 1u;
    }

    design_type m_design;
};


template <typename S, typename Spec>
catenae::expected<tape_loops_design<S, Spec>, catenae::status>
tape_loops_design<S, Spec>::from_spec(const Spec& spec) noexcept {
    const double rate   = spec.rate_hz;
    bool         finite = std::isfinite(spec.smooth) && std::isfinite(spec.max_loop) && std::isfinite(rate);
    for (std::size_t j = 0; j < lanes; ++j) {
        const tape_lane& l = detail::tape_lane_of(spec, j);
        finite             = finite && std::isfinite(l.length) && std::isfinite(l.level) && std::isfinite(l.pan)
                 && std::isfinite(l.darken);
    }
    if (!finite) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    const double frames = std::max(8.0, std::ceil(std::max(0.5, spec.max_loop) * rate));
    if (!(frames * static_cast<double>(lanes) <= 2147483648.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }

    tape_loops_design d{};
    d.rate        = static_cast<S>(rate);
    d.capacity    = static_cast<std::uint32_t>(frames);
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    d.loops       = static_cast<std::uint32_t>(detail::tape_loops(spec));
    for (std::size_t j = 0; j < lanes; ++j) {
        const tape_lane& l  = detail::tape_lane_of(spec, j);
        const double     hz = std::clamp(l.darken, detail::k_darken_floor_hz, detail::k_darken_ceil_hz);
        d.level[j]          = static_cast<S>(l.level);
        d.pan[j]            = static_cast<S>(std::clamp(l.pan, -1.0, 1.0));
        d.darken[j]         = static_cast<S>(hz);
        d.pole[j]           = static_cast<S>(1.0 - std::exp(-2.0 * detail::k_pi * hz / rate));
        d.frames[j]         = detail::tape_frames(l.length, rate, d.capacity);
        d.record[j]         = l.record ? 1u : 0u;
    }
    return d;
}


/// How long a bank of free-running loops of `spec` takes to realign, in seconds: the least common
/// multiple of the heard lanes' frames over the rate, +inf where it passes 2^63 frames, and 0 where
/// no lane is heard or the spec is refused. TapTools' `composite_period_seconds()`.
inline double composite_period_seconds(const airport_spec& spec) noexcept {
    const auto design = tape_loops_design<double, airport_spec>::from_spec(spec);
    if (!design || design->loops == 0u) {
        return 0.0;
    }
    long long acc = 1;
    for (std::size_t j = 0; j < design->loops; ++j) {
        const long long n = design->frames[j];
        long long       a = acc;
        long long       b = n;
        while (b != 0) {
            const long long t = a % b;
            a                 = b;
            b                 = t;
        }
        if (acc / a > std::numeric_limits<long long>::max() / n) {
            return std::numeric_limits<double>::infinity();
        }
        acc = acc / a * n;
    }
    return static_cast<double>(acc) / spec.rate_hz;
}


/// tap.airport~'s stage: eight lanes, `loops` heard.
template <typename S>
using airport_stage = tape_loops_stage<S, airport_spec>;

/// tap.reel~'s stage: one lane.
template <typename S>
using reel_stage = tape_loops_stage<S, reel_spec>;

/// tap.airport~ as a host holds it, prepared with its tape's storage.
template <typename S>
using airport = host<airport_stage<S>>;

/// tap.reel~ as a host holds it, prepared with its tape's storage.
template <typename S>
using reel = host<reel_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, typename Spec>
    struct is_stage<cattools::tape_loops_stage<S, Spec>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_AIRPORT_H
