/// @file nr.h
/// @brief `cattools::nr`: tap.nr~'s spectral noise reduction on catenae's STFT.
///
/// tap.nr~'s gate, carried from TapTools' `nr.h` at a2b2260: a downward expander bin by bin.
/// Each bin's magnitude, scaled by 2/N (under the Hann window half the amplitude of a sine at the
/// bin's centre, and its neighbours' half that), is compared with a threshold: a bin at or above it passes, one below
/// it is multiplied by
/// `(magnitude / threshold)^slope`, a soft knee that a slope of 0 opens and a large one makes a
/// hard gate. A threshold of 0 passes every bin. It runs between catenae's `stft` and `istft`
/// (`spectral.h`), N frames late, as TapTools' does. A new threshold or slope applies from the
/// next frame of the spectrum, as there. In `double` the gate's expressions are TapTools'; the
/// transforms are catenae's. On the audio path a bin below the threshold calls `pow` once a frame
/// of the spectrum, and every bin `sqrt`.
///
/// | Contract   |                                                                                   |
/// |------------|-----------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                    |
/// | Spec       | threshold, a linear amplitude, 0 to 1; slope 0 to 64                               |
/// | Geometry   | `spectral.h`'s: N from 16 to 8192, a hop of N/4, the periodic Hann window           |
/// | Latency    | exactly N frames                                                                   |
/// | Formats    | `float` and `double`                                                               |
/// | Refused    | a number not finite, `invalid_argument`                                            |
/// | Not ported | sizes above 8192 and below 16, which catenae's Hann constant does not reach         |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_NR_H
#define CATTOOLS_NR_H

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/spectral.h"

namespace cattools {

    /// tap.nr~'s attributes, at its defaults.
    struct nr_spec {
        double threshold = 0.01; ///< a bin below this amplitude is attenuated: 0 to 1, 0 passes all
        double slope     = 2.0;  ///< the knee: 0 passes all, higher toward a hard gate; 0 to 64
    };


    /// The gate's numbers, in S.
    template <typename S>
    struct nr_design {
        using spec_type = nr_spec; ///< what it is made from

        S threshold; ///< the amplitude below which a bin is attenuated
        S slope;     ///< the exponent of its attenuation

        /// The design of `spec`, its numbers held to tap.nr~'s ranges; `invalid_argument` where one
        /// is not finite. The rate is not read.
        static catenae::expected<nr_design, catenae::status> make(const nr_spec& spec, double) noexcept {
            if (!(std::isfinite(spec.threshold) && std::isfinite(spec.slope))) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            return nr_design{static_cast<S>(std::clamp(spec.threshold, 0.0, 1.0)),
                             static_cast<S>(std::clamp(spec.slope, 0.0, 64.0))};
        }
    };


    /// The gate over a spectrum of `Bins` bins a channel, `Ch` channels.
    template <typename S, std::size_t Bins, std::size_t Ch>
    class nr_gate : public catenae::one_to_one_immediate {
      public:
        using bin                           = catenae::complex<S>;            ///< what the ports hold
        using input_port                    = catenae::spectrum<S, Ch, Bins>; ///< the spectrum
        using output_port                   = catenae::spectrum<S, Ch, Bins>; ///< gated
        using workspace                     = catenae::no_workspace;          ///< nothing
        using design_type                   = nr_design<S>;                   ///< what it runs
        static constexpr bool is_in_place   = true;
        static constexpr bool rests_at_zero = true;

        /// Nothing remembered.
        struct state {};

        /// A gate of `design`.
        explicit constexpr nr_gate(const design_type& design) noexcept
        : m_design(design) {}

        /// The design it runs.
        constexpr const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design, from the next frame.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// Each bin of each frame gated.
        std::size_t run(state&, workspace&, catenae::span<const bin> in, catenae::span<bin> out) const noexcept {
            constexpr std::size_t width  = Ch * Bins;
            constexpr int         size   = static_cast<int>(2 * (Bins - 1));
            const S               scale  = static_cast<S>(2.0 / size);
            const std::size_t     frames = in.size() / width;
            const S               thr    = m_design.threshold;
            for (std::size_t i = 0; i < frames * width; ++i) {
                const bin x    = in[i];
                const S   mag  = std::sqrt(x.re * x.re + x.im * x.im) * scale;
                S         gain = S(1);
                if (thr > S(0) && mag < thr) {
                    gain = m_design.slope <= S(0) ? S(1) : std::pow(mag / thr, m_design.slope);
                }
                out[i] = bin{x.re * gain, x.im * gain};
            }
            return frames;
        }

      private:
        design_type m_design;
    };


    /// tap.nr~'s stage: the gate between an STFT of N and its inverse.
    template <typename S, std::size_t N = 1024, std::size_t Ch = 1>
    using nr_stage = spectral_stage<S, N, nr_gate, Ch>;

    /// tap.nr~ as a host holds it, of size N.
    template <typename S, std::size_t N = 1024, std::size_t Ch = 1>
    using nr = host<nr_stage<S, N, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Bins, std::size_t Ch>
    struct is_stage<cattools::nr_gate<S, Bins, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_NR_H
