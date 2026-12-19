/// @file radians.h
/// @brief `cattools::radians_stage`: tap.radians~, a signal converted between Hz, radians and degrees.
///
/// The Max object's own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools': each frame
/// (v a) / b, its two numbers made between calls so that in `double` each conversion is the Max
/// object's expression: Hz to radians a frame, v (pi / (rate / 2)); radians a frame to Hz,
/// (v rate) / 2 pi; degrees to radians, (v pi) / 180; and radians to degrees, (v 180) / pi. A
/// value given as a message is the host's to convert, by the same numbers (`convert()`).
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, 1>` in and out, in place                                                     |
/// | Spec     | the conversion                                                                        |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | none, exact                                                                           |
/// | Tail     | none                                                                                  |
/// | Refused  | a rate not finite, `invalid_argument`, or not above 0, `out_of_range`                 |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_RADIANS_H
#define CATTOOLS_RADIANS_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.radians~'s conversions, in the Max object's order.
enum class radians_mode : int {
    hz_to_radians,      ///< Hz to radians a frame
    radians_to_hz,      ///< radians a frame to Hz
    degrees_to_radians, ///< degrees to radians
    radians_to_degrees, ///< radians to degrees
};


/// tap.radians~'s attributes.
struct radians_spec {
    radians_mode mode    = radians_mode::hz_to_radians; ///< the conversion
    double       rate_hz = 48000.0;                     ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr radians_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &radians_spec::rate_hz, value);
    }
};


/// The conversion's two numbers: a frame is (v `times`) / `over`.
template <typename S>
struct radians_design {
    S times; ///< the multiplier
    S over;  ///< the divisor

    /// The design of `spec`, or `invalid_argument` where the rate is not finite and `out_of_range`
    /// where it is not above 0.
    static catenae::expected<radians_design, catenae::status> from_spec(const radians_spec& spec) noexcept {
        const double rate = spec.rate_hz;
        if (!std::isfinite(rate)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi     = 3.14159265358979323846;
        constexpr double two_pi = 6.28318530717958647692;
        if (spec.mode == radians_mode::radians_to_hz) {
            return radians_design{static_cast<S>(rate), static_cast<S>(two_pi)};
        }
        if (spec.mode == radians_mode::degrees_to_radians) {
            return radians_design{static_cast<S>(pi), S(180)};
        }
        if (spec.mode == radians_mode::radians_to_degrees) {
            return radians_design{S(180), static_cast<S>(pi)};
        }
        return radians_design{static_cast<S>(pi / (rate * 0.5)), S(1)}; // hertz to radians
    }


    /// `v` converted.
    S convert(S v) const noexcept {
        return (v * times) / over;
    }
};


/// tap.radians~: each frame converted.
template <typename S>
class radians_stage : public catenae::one_to_one_immediate {
  public:
    using input_port                    = catenae::port<S, 1>;   ///< the values
    using output_port                   = catenae::port<S, 1>;   ///< converted
    using workspace                     = catenae::no_workspace; ///< nothing
    using sample_type                   = S;                     ///< its type
    using design_type                   = radians_design<S>;     ///< what it runs
    using spec_type                     = radians_spec;          ///< what a design is made from
    static constexpr bool is_in_place   = true;
    static constexpr bool rests_at_zero = true; ///< it remembers nothing

    /// Nothing.
    struct state {};

    /// A conversion of `design`.
    explicit radians_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The conversion of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<radians_stage, catenae::status> from_spec(const radians_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return radians_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Each frame of `in` converted into `out`.
    std::size_t run(state&, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            out[n] = m_design.convert(in[n]);
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// tap.radians~ as a host holds it.
template <typename S>
using radians = host<radians_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::radians_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_RADIANS_H
