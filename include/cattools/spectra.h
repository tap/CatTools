/// @file spectra.h
/// @brief `cattools::spectra`: tap.spectra~'s remapping of bins on catenae's STFT.
///
/// tap.spectra~'s remap, carried from TapTools' `spectra.h` at a2b2260: each output bin k takes
/// the complex value of input bin round(k remap), half away from zero, or nothing where that bin is
/// past Nyquist; DC and Nyquist are kept real. A remap of 1 is the input; above 1 the spectrum is
/// drawn down, its partials falling, and below 1 spread up, each in steps of a bin, so the result is
/// not harmonic. It runs between catenae's `stft` and `istft` (`spectral.h`), N frames late, as
/// TapTools' does. A new remap applies from the next frame of the spectrum, as there. The index is
/// computed in `double` in both formats, so `float` and `double` read the same bins.
///
/// | Contract   |                                                                                   |
/// |------------|-----------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                    |
/// | Spec       | remap 0 to 16                                                                      |
/// | Geometry   | `spectral.h`'s: N from 16 to 8192, a hop of N/4, the periodic Hann window           |
/// | Latency    | exactly N frames                                                                   |
/// | Formats    | `float` and `double`                                                               |
/// | Refused    | a number not finite, `invalid_argument`                                            |
/// | Not ported | sizes above 8192 and below 16, which catenae's Hann constant does not reach         |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SPECTRA_H
#define CATTOOLS_SPECTRA_H

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/spectral.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.spectra~'s attribute, at its default.
struct spectra_spec {
    double remap   = 1.0;     ///< output bin k takes input bin round(k remap): 0 to 16
    double rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr spectra_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &spectra_spec::rate_hz, value);
    }
};


/// The remap's number.
struct spectra_design {
    using spec_type = spectra_spec; ///< what it is made from

    double remap; ///< the ratio of the bin read to the bin written

    /// The design of `spec`, held to tap.spectra~'s range; `invalid_argument` where it is not
    /// finite. The rate is not read.
    static catenae::expected<spectra_design, catenae::status> from_spec(const spectra_spec& spec) noexcept {
        if (!std::isfinite(spec.remap)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        return spectra_design{std::clamp(spec.remap, 0.0, 16.0)};
    }
};


/// The remap over a spectrum of `Bins` bins a channel, `Ch` channels.
template <typename S, std::size_t Bins, std::size_t Ch>
class spectra_remap : public catenae::one_to_one_immediate {
  public:
    using bin                           = catenae::complex<S>;            ///< what the ports hold
    using input_port                    = catenae::spectrum<S, Ch, Bins>; ///< the spectrum
    using output_port                   = catenae::spectrum<S, Ch, Bins>; ///< remapped
    using workspace                     = catenae::no_workspace;          ///< nothing
    using design_type                   = spectra_design;                 ///< what it runs
    static constexpr bool is_in_place   = false;                          ///< a bin is read after others are written
    static constexpr bool rests_at_zero = true;

    /// Nothing remembered.
    struct state {};

    /// A remap of `design`.
    explicit constexpr spectra_remap(const design_type& design) noexcept
    : m_design(design) {}

    /// The design it runs.
    constexpr const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design, from the next frame.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Each channel of each frame remapped.
    std::size_t run(state&, workspace&, catenae::span<const bin> in, catenae::span<bin> out) const noexcept {
        constexpr std::size_t half   = Bins - 1;
        const std::size_t     frames = in.size() / (Ch * Bins);
        for (std::size_t f = 0; f < frames * Ch; ++f) {
            const bin* from = in.data() + f * Bins;
            bin*       to   = out.data() + f * Bins;
            for (std::size_t k = 0; k <= half; ++k) {
                const long src = std::lround(static_cast<double>(k) * m_design.remap);
                to[k]          = src >= 0 && static_cast<std::size_t>(src) <= half ? from[src] : bin{S(0), S(0)};
            }
            to[0].im    = S(0); // DC is real
            to[half].im = S(0); // and Nyquist
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// tap.spectra~'s stage: the remap between an STFT of N and its inverse.
template <typename S, std::size_t N = 1024, std::size_t Ch = 1>
using spectra_stage = spectral_stage<S, N, spectra_remap, Ch>;

/// tap.spectra~ as a host holds it, of size N.
template <typename S, std::size_t N = 1024, std::size_t Ch = 1>
using spectra = host<spectra_stage<S, N, Ch>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Bins, std::size_t Ch>
    struct is_stage<cattools::spectra_remap<S, Bins, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SPECTRA_H
