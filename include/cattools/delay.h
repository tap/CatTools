/// @file delay.h
/// @brief `cattools::delay_stage`: tap.delay~ on catenae's feedback delay, its line storage the
/// caller supplies.
///
/// tap.delay~, after TapTools' `delay::line` at a2b2260: one feedback delay, its read fractional by
/// default (4-point Hermite, Laakso, Valimaki, Karjalainen and Laine, 1996) or truncated to whole
/// frames, its repeats passed through a DC blocker normalized to unity gain at Nyquist and scaled by
/// `feedback`, at most 0.99, and its output the input and the read mixed at equal power, `mix` 0 the
/// input and 100 the read. The stage is catenae's `feedback_delay` over its default loop stage,
/// `dc_blocker`, the same filter, in a chunk of one frame; this header adds only the host's units (a
/// time in ms, a mix in percent, a smoothing time, a buffer in ms, the rate) and TapTools' ranges.
///
/// The line is a catenae backing, `buffersize` ms of frames (at least 8) and the read's reach,
/// times the channels, which the caller supplies and the reset empties (a host takes them at
/// `prepare()`); a design whose buffer or rate needs another size is a new reset with storage of
/// its size. The time is held to 2.5 frames and the buffer for the Hermite read, as TapTools holds
/// it, and to a frame for a truncated one. With `Signal`, as a Max object whose time inlet has a
/// signal, the time is catenae's control of `unit::frames`, a time in ms a frame that the host makes
/// frames: the read point itself, held to catenae's least (2 frames for Hermite, 1 truncated) and
/// the buffer, and `process()` without one holds the last frame's.
///
/// Where it differs from TapTools: a new time is glided to, a critically damped step that comes
/// within 1 % of its jump in `smooth` ms and bends the pitch as a tape does, where TapTools ramps the
/// time linearly over `smooth` ms; the equal-power mix is catenae's fit of the sine law, within
/// 3.6e-7 in `float`, where TapTools calls `cos` and `sin`; and the read is chosen at compile time,
/// so a host that offers both of TapTools' `interp` modes holds both. At a time that does not move it
/// is TapTools' delay within 1e-11 of the output's peak in `double` (`compare/delays.cpp`).
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, in place; with `Signal`, the time a control of frames     |
/// | Backing    | the line: catenae's `backing_size()`, the buffer's frames and the read's reach,      |
/// |            | times the channels, emptied at a reset                                              |
/// | Spec       | time ms, held to 2.5 frames (1 truncated) and the buffer; feedback 0 to 0.99; mix 0 |
/// |            | to 100; smoothing ms; buffersize ms, at least 8 frames                              |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none: the input itself is mixed in, nominal                                         |
/// | Tail       | catenae's bound: the periods a repeat takes to 1e-6                                 |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, or a buffer past        |
/// |            | catenae's longest, `out_of_range`                                                   |
/// | Not ported | `interp` at run time: the read is the stage's type                                  |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_DELAY_H
#define CATTOOLS_DELAY_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/dc_blocker.h"
#include "catenae/delay_line.h"
#include "catenae/expected.h"
#include "catenae/feedback_delay.h"
#include "catenae/stage.h"
#include "catenae/unit.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/ramp.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.delay~'s attributes, the Max object's defaults.
struct delay_spec {
    double time_ms    = 0.0;     ///< the delay, held to 2.5 frames (1 truncated) and the buffer
    double feedback   = 0.0;     ///< the repeats' gain, 0 to 0.99
    double mix        = 100.0;   ///< 0 the input to 100 the read, at equal power
    double smooth     = 20.0;    ///< ms a new time, feedback or mix takes
    double buffersize = 1000.0;  ///< ms of line, at least 8 frames
    double rate_hz    = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr delay_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &delay_spec::rate_hz, value);
    }
};


namespace detail {

    constexpr double k_delay_feedback_max = 0.99; // TapTools' cap: the loop strictly contractive
    constexpr double k_delay_hermite_min  = 2.5;  // TapTools' least Hermite time, in frames
    constexpr double k_delay_min_frames   = 8.0;  // TapTools' least buffer

} // namespace detail


/// tap.delay~'s numbers at one rate: catenae's design of the line.
template <typename S, catenae::delay_read Read>
struct delay_design {
    using line_type = catenae::feedback_delay_design<S, Read, 1>; ///< catenae's, in a chunk of one frame

    line_type line = rest(); ///< the line's time, feedback, mix, glide and ramps

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0 or the buffer passes catenae's longest. Values
    /// are held to their ranges.
    static catenae::expected<delay_design, catenae::status> from_spec(const delay_spec& spec) noexcept {
        const double rate = spec.rate_hz;
        if (!(std::isfinite(spec.time_ms) && std::isfinite(spec.feedback) && std::isfinite(spec.mix)
              && std::isfinite(spec.smooth) && std::isfinite(spec.buffersize) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const double longest =
            std::max(detail::k_delay_min_frames, std::ceil(std::max(0.0, spec.buffersize) * 0.001 * rate));
        if (!(longest <= static_cast<double>(line_type::most_frames))) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const auto    most  = static_cast<std::uint32_t>(longest);
        const auto    ramp  = std::min(ramp_frames_of(std::max(0.0, spec.smooth), rate), line_type::most_ramp_frames);
        const double  d     = std::max(0.0, spec.time_ms) * 0.001 * rate;
        std::uint32_t whole = 0;
        S             part  = S(0);
        if constexpr (Read == catenae::delay_read::truncated) {
            whole = static_cast<std::uint32_t>(std::clamp(std::floor(d), 1.0, longest));
        }
        else {
            const double least = Read == catenae::delay_read::hermite ? detail::k_delay_hermite_min : 1.0;
            const double at    = std::clamp(d, least, longest);
            whole              = static_cast<std::uint32_t>(std::floor(at));
            part               = static_cast<S>(at - std::floor(at));
            if (!(part < S(1))) { // a fraction that rounds up in S is the next frame
                whole += 1u;
                part = S(0);
            }
            if (whole >= most) {
                whole = most;
                part  = S(0);
            }
        }
        const auto made = line_type::from_spec(
            catenae::feedback_delay_spec<S>{}
                .with_frames(whole)
                .with_fraction(part)
                .with_longest_frames(most)
                .with_glide_frames(ramp)
                .with_feedback(static_cast<S>(std::clamp(spec.feedback, 0.0, detail::k_delay_feedback_max)))
                .with_mix(static_cast<S>(std::clamp(spec.mix, 0.0, 100.0) * 0.01))
                .with_ramp_frames(ramp));
        if (!made) {
            return catenae::unexpected<catenae::status>(made.error());
        }
        delay_design out;
        out.line = *made;
        return out;
    }

  private:
    // The line a design holds before any spec: the least time over the least buffer.
    static line_type rest() noexcept {
        constexpr std::uint32_t least = std::max<std::uint32_t>(line_type::least_frames, 3u);
        return *line_type::from_spec(catenae::feedback_delay_spec<S>{}.with_frames(least).with_longest_frames(8u));
    }
};


/// catenae's feedback delay that tap.delay~ runs.
template <typename S, std::size_t Ch, catenae::delay_read Read, bool Signal>
using delay_line_stage =
    catenae::feedback_delay<S, Ch, Read, catenae::dc_blocker<S, Ch>, 1,
                            Signal ? catenae::feedback_delay_control::frames : catenae::feedback_delay_control::none>;


/// tap.delay~: one feedback delay of `Ch` channels, its read `Read`, its time a control with
/// `Signal`. It is catenae's stage, its ports, state, workspace, backing, tails, reset and runs
/// catenae's; only its design and spec are tap.delay~'s.
template <typename S, std::size_t Ch = 1, catenae::delay_read Read = catenae::delay_read::hermite, bool Signal = false>
class delay_stage : public delay_line_stage<S, Ch, Read, Signal> {
    static_assert(std::is_floating_point<S>::value, "cattools: tap.delay~ is float or double");
    using line_stage = delay_line_stage<S, Ch, Read, Signal>;

  public:
    using sample_type = S;                     ///< its type
    using design_type = delay_design<S, Read>; ///< what it runs
    using spec_type   = delay_spec;            ///< what a design is made from

    /// The delay of `design`.
    explicit delay_stage(const design_type& design) noexcept
    : line_stage(design.line) {}

    /// The delay of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<delay_stage, catenae::status> from_spec(const delay_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return delay_stage(*design);
    }

    /// The design it runs.
    design_type design() const noexcept {
        design_type d;
        d.line = line_stage::design();
        return d;
    }

    /// A new design from the next call: its time glided to, its feedback and mix ramped to.
    void set_design(const design_type& design) noexcept {
        line_stage::set_design(design.line);
    }
};


/// tap.delay~ as a host holds it, prepared with its line's storage.
template <typename S, std::size_t Ch = 1, catenae::delay_read Read = catenae::delay_read::hermite, bool Signal = false>
using delay = host<delay_stage<S, Ch, Read, Signal>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch, delay_read Read, bool Signal>
    struct is_stage<cattools::delay_stage<S, Ch, Read, Signal>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_DELAY_H
