/// @file sift.h
/// @brief `cattools::sift_stage`: tap.sift~ in its signal mode, a hold that skips one value.
///
/// The Max object's own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools: in its signal
/// mode (its creation argument 1) a frame equal to the sifted value is replaced by the last frame
/// that was not, 0 before any; every other passes. The comparison is IEEE's, so a frame that is not
/// a number is never equal to the value and passes, and a value that is not a number sifts nothing.
///
/// A new value applies from the next call, the held frame kept.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 1>` in and out                                                             |
/// | Spec       | the value sifted                                                                    |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none, exact                                                                         |
/// | Tail       | endless: a run of the value holds the last other frame (`endless_tail`)             |
/// | Refused    | a rate not finite, `invalid_argument`, or not above 0, `out_of_range`               |
/// | Not ported | the float mode, the values the audio thread would post back as messages, which the  |
/// |            | host does not carry                                                                 |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SIFT_H
#define CATTOOLS_SIFT_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.sift~'s attribute.
struct sift_spec {
    double value   = 0.0;     ///< the value sifted out
    double rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr sift_spec with_rate_hz(double value_hz) const noexcept {
        return catenae::with(*this, &sift_spec::rate_hz, value_hz);
    }
};


/// The value sifted.
template <typename S>
struct sift_design {
    S value; ///< sifted out

    /// The design of `spec`, or the rate's refusal.
    static catenae::expected<sift_design, catenae::status> from_spec(const sift_spec& spec) noexcept {
        if (!std::isfinite(spec.rate_hz)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(spec.rate_hz > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        return sift_design{static_cast<S>(spec.value)};
    }
};


/// tap.sift~ in its signal mode: each frame equal to the value replaced by the last that was not.
template <typename S>
class sift_stage : public catenae::one_to_one_immediate {
  public:
    using input_port                    = catenae::port<S, 1>;   ///< the signal
    using output_port                   = catenae::port<S, 1>;   ///< sifted
    using workspace                     = catenae::no_workspace; ///< nothing
    using sample_type                   = S;                     ///< its type
    using design_type                   = sift_design<S>;        ///< what it runs
    using spec_type                     = sift_spec;             ///< what a design is made from
    static constexpr bool is_in_place   = true;
    static constexpr bool rests_at_zero = true; ///< 0 held

    /// The frame held.
    struct state {
        S hold; ///< the last frame not sifted
    };

    /// A sift of `design`.
    explicit sift_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The sift of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<sift_stage, catenae::status> from_spec(const sift_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return sift_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, the held frame kept.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Endless: a run of the value holds the last other frame.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// Each frame of `in` sifted into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            const S v = in[n];
            if (detail::differs(v, m_design.value)) {
                st.hold = v;
            }
            out[n] = st.hold;
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// tap.sift~ as a host holds it.
template <typename S>
using sift = host<sift_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::sift_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SIFT_H
