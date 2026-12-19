/// @file fourpole.h
/// @brief `cattools::fourpole_stage`: tap.fourpole~, a four-pole resonant low-pass on two channels.
///
/// The Max object's own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools: its
/// expressions in their order, which the battery pins. The wrapper says it is a reimplementation,
/// the jamoma2 source it replaced being lost: four one-pole sections, each y = x + 0.3 x[n - 1] +
/// (1 - f) y[n - 1], after the feedback x - fb y4 and the gain 0.35013 f^4, with f = 1.16 fc /
/// (rate / 2) held to 0 to 0.999 and fb = 4 q (1 - 0.15 f^2), as Stilson and Smith's ladder is
/// commonly approximated. Each channel is its own ladder.
///
/// The frequency and q are the design's; a new design applies from the next call, the ladders'
/// memory kept, as the Max object's setter does, and the `clear` message is a count of clears in
/// the spec, taken up at the next call. In `double` a frame is the Max object's to the bit; in
/// `float` its numbers are made in `double` and run in `float`.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 2>` in and out, each channel its own ladder                                |
/// | Spec       | the frequency in Hz; q, 0 to 1; the clears                                          |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none stated: a recursion delays each frequency its own way                          |
/// | Tail       | endless: near a q of 1 it rings on (`endless_tail`)                                 |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_FOURPOLE_H
#define CATTOOLS_FOURPOLE_H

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
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.fourpole~'s attributes, and its `clear` message as a count of clears.
struct fourpole_spec {
    double        frequency = 1000.0;  ///< the cutoff, Hz
    double        q         = 0.0;     ///< the resonance, 0 to 1
    std::uint32_t clears    = 0;       ///< a change clears the ladders
    double        rate_hz   = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr fourpole_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &fourpole_spec::rate_hz, value);
    }
};


/// The ladder's numbers.
template <typename S>
struct fourpole_design {
    S             f;      ///< the normalized cutoff, 0 to 0.999
    S             fb;     ///< the feedback
    S             input;  ///< 0.35013 f^4, the input's gain
    S             keep;   ///< 1 - f
    std::uint32_t clears; ///< the clears asked for

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0.
    static catenae::expected<fourpole_design, catenae::status> from_spec(const fourpole_spec& spec) noexcept {
        if (!(std::isfinite(spec.frequency) && std::isfinite(spec.q) && std::isfinite(spec.rate_hz))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(spec.rate_hz > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const double q  = std::clamp(spec.q, 0.0, 1.0);
        const double f  = std::clamp((spec.frequency / (spec.rate_hz * 0.5)) * 1.16, 0.0, 0.999);
        const double fb = q * 4.0 * (1.0 - 0.15 * f * f);
        return fourpole_design{static_cast<S>(f), static_cast<S>(fb), static_cast<S>(0.35013 * (f * f) * (f * f)),
                               static_cast<S>(1.0 - f), spec.clears};
    }
};


/// tap.fourpole~: a four-pole resonant low-pass on each of two channels.
template <typename S>
class fourpole_stage : public catenae::one_to_one {
  public:
    using input_port                        = catenae::port<S, 2>;   ///< left, right
    using output_port                       = catenae::port<S, 2>;   ///< filtered
    using workspace                         = catenae::no_workspace; ///< nothing
    using sample_type                       = S;                     ///< its type
    using design_type                       = fourpole_design<S>;    ///< what it runs
    using spec_type                         = fourpole_spec;         ///< what a design is made from
    static constexpr bool is_in_place       = true;
    static constexpr bool has_exact_latency = false; ///< a recursion delays each frequency its own way

    /// One channel's ladder.
    struct ladder {
        std::array<S, 4> in;  ///< each section's input, the frame before
        std::array<S, 4> out; ///< each section's output, the frame before
    };

    /// The two ladders and the clears taken up.
    struct state {
        std::array<ladder, 2> channel; ///< left, right
        std::uint32_t         clears;  ///< the clears taken up
    };

    /// A filter of `design`.
    explicit fourpole_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The filter of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<fourpole_stage, catenae::status> from_spec(const fourpole_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return fourpole_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, the ladders' memory kept.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Both ladders cleared.
    void reset(state& st) const noexcept {
        st        = state{};
        st.clears = m_design.clears;
    }

    /// None stated.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: near a q of 1 it rings on.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None stated.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The two ladders over `in` into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        if (st.clears != m_design.clears) {
            st.channel = {};
            st.clears  = m_design.clears;
        }
        const std::size_t frames = std::min(in.size(), out.size()) / 2;
        for (std::size_t n = 0; n < frames; ++n) {
            out[2 * n]     = tick(st.channel[0], in[2 * n]);
            out[2 * n + 1] = tick(st.channel[1], in[2 * n + 1]);
        }
        return frames;
    }

  private:
    // The Max object's tick, its expressions in their order.
    S tick(ladder& s, S x) const noexcept {
        x -= s.out[3] * m_design.fb;
        x *= m_design.input;
        s.out[0] = x + S(0.3) * s.in[0] + m_design.keep * s.out[0];
        s.in[0]  = x;
        s.out[1] = s.out[0] + S(0.3) * s.in[1] + m_design.keep * s.out[1];
        s.in[1]  = s.out[0];
        s.out[2] = s.out[1] + S(0.3) * s.in[2] + m_design.keep * s.out[2];
        s.in[2]  = s.out[1];
        s.out[3] = s.out[2] + S(0.3) * s.in[3] + m_design.keep * s.out[3];
        s.in[3]  = s.out[2];
        return s.out[3];
    }

    design_type m_design;
};


/// tap.fourpole~ as a host holds it.
template <typename S>
using fourpole = host<fourpole_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::fourpole_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_FOURPOLE_H
