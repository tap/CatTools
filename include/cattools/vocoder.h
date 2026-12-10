/// @file vocoder.h
/// @brief `cattools::vocoder_stage`: tap.vocoder~'s 24-band channel vocoder, a stage.
///
/// tap.vocoder~'s bank, carried from TapTools' `vocoder.h` at a2b2260: a channel vocoder (Dudley,
/// "Remaking Speech", JASA 11(2), 1939). Twenty-four band-passes, their centres spaced evenly in
/// log frequency from 50 Hz to 12 kHz (held to 0.45 of the rate) at one Q, split the modulator,
/// and a one-pole follower of each band's rectified output takes its envelope; an identical bank
/// splits the carrier, each carrier band is multiplied by its modulator band's envelope, and the
/// bands are summed and given the makeup gain. The band-passes are catenae's `biquad`, the
/// cookbook's band-pass of 0 dB at its peak, where TapTools writes the same formula out. Seeded
/// white noise can be added to the carrier of the bands above 4 kHz (`sibilance`), the unvoiced
/// excitation of Dudley's design, heard only while the modulator has energy there; the output is
/// crossfaded at equal power against the dry carrier (`mix`). Its input is two signals, the
/// modulator then the carrier, interleaved; its output one.
///
/// A new design applies at the next call, as TapTools' setters do: the bands' coefficients jump
/// under their memories, nothing ramps. catenae's sections hold transposed direct form II's memory
/// where TapTools' hold direct form I's, so what rings on after a change of Q, or of the rate's
/// bands, differs from TapTools' while the filters are the same. A new seed restarts the noise
/// from it at once, as there; `clear()` restarts it too. In `double` the follower, the noise, the
/// sum and the mix are TapTools' expressions in their order, and the band-passes stand from
/// TapTools' by a rounding. The work is done in pieces
/// of 64 frames, a band at a time; on the audio path nothing of the maths library is called but
/// `fabs`.
///
/// | Contract |                                                                                         |
/// |----------|-----------------------------------------------------------------------------------------|
/// | Ports    | `port<S, 2>` in, the modulator and the carrier; `port<S, 1>` out                         |
/// | Spec     | Q 0.5 to 200; response 0.1 to 1000 ms; gain 0 to 100; sibilance 0 to 1; mix 0 to 100 %; |
/// |          | seed                                                                                     |
/// | Formats  | `float` and `double`                                                                    |
/// | Latency  | not exact: the band-passes delay each frequency their own way                           |
/// | Tail     | the slowest band's and its follower's, to 1e-15 and to 1e-6                              |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`; what the   |
/// |          | cookbook refuses                                                                         |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_VOCODER_H
#define CATTOOLS_VOCODER_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

#include "catenae/biquad.h"
#include "catenae/biquad_design.h"
#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/design_view.h"
#include "cattools/support/eq.h"

namespace cattools {

    /// tap.vocoder~'s attributes, in its units, at its defaults.
    struct vocoder_spec {
        double        q         = 20.0;  ///< every band's Q: 0.5 to 200, higher narrower
        double        response  = 20.0;  ///< the followers' time constant, ms: 0.1 to 1000
        double        gain      = 1.0;   ///< the makeup gain, linear: 0 to 100
        double        sibilance = 0.0;   ///< noise in the top bands' carrier: 0 to 1
        double        mix       = 100.0; ///< 0, the dry carrier, to 100, vocoded, at equal power
        std::uint32_t seed      = 1;     ///< the noise's seed; 0 is 1
    };


    /// The vocoder's numbers at one rate, in S.
    template <typename S>
    struct vocoder_design {
        static constexpr std::size_t bands = 24; ///< tap.vocoder~'s

        using band_design = catenae::biquad_design<S, 1>; ///< a band-pass

        std::array<section_setting<S>, bands> band;      ///< each band's band-pass
        std::array<bool, bands>               sibilant;  ///< whether its carrier takes the noise
        S                                     env_coef;  ///< the followers' pole
        S                                     gain;      ///< the makeup gain
        S                                     sibilance; ///< the noise's level
        S                                     dry;       ///< the dry carrier's share
        S                                     wet;       ///< the vocoded share
        std::uint32_t                         seed;      ///< the noise's seed, not 0
        double                                slowest;   ///< the largest pole of any band or follower

        /// The design of `spec` at `rate`, values held to tap.vocoder~'s ranges, or
        /// `invalid_argument` where a number is not finite, `out_of_range` where the rate is not
        /// above 0, or the cookbook's status.
        static catenae::expected<vocoder_design, catenae::status> make(const vocoder_spec& spec, double rate) noexcept;

        /// Band `i`'s centre, Hz: even in log frequency from 50 Hz to 12 kHz.
        static double centre(std::size_t i) noexcept {
            const double t = static_cast<double>(i) / static_cast<double>(bands - 1);
            return 50.0 * std::pow(12000.0 / 50.0, t);
        }

      private:
        static catenae::expected<band_design, catenae::status> band_of(std::size_t i, double q, double rate) noexcept {
            const double fc = std::min(centre(i), 0.45 * rate); // well below Nyquist
            return band_design::make(catenae::biquad_spec{catenae::biquad_response::bandpass_peak, fc / rate, q, 0.0});
        }

        template <std::size_t... I>
        static std::array<section_setting<S>, bands> bands_of(double q, double rate,
                                                              std::index_sequence<I...>) noexcept {
            return {{section_setting<S>(*band_of(I, q, rate))...}};
        }
    };


    /// tap.vocoder~'s bank, mono.
    template <typename S>
    class vocoder_stage : public catenae::one_to_one {
      public:
        using input_port                               = catenae::port<S, 2>;      ///< the modulator and the carrier
        using output_port                              = catenae::port<S, 1>;      ///< the vocoded carrier
        using workspace                                = catenae::no_workspace;    ///< nothing
        using sample_type                              = S;                        ///< its type
        using design_type                              = vocoder_design<S>;        ///< what it runs
        using spec_type                                = vocoder_spec;             ///< what a design is made from
        using band_type                                = catenae::biquad<S, 1, 1>; ///< a band-pass
        static constexpr std::size_t bands             = design_type::bands;
        static constexpr std::size_t piece             = 64;    ///< frames done a band at a time
        static constexpr bool        is_in_place       = false; ///< two signals in, one out
        static constexpr bool        has_exact_latency = false; ///< its band-passes delay each frequency their own way

        /// The stage's memory.
        struct state {
            std::array<typename band_type::state, bands> modulator; ///< each band's, splitting the modulator
            std::array<typename band_type::state, bands> carrier;   ///< and the carrier
            std::array<S, bands>                         env;       ///< each follower's
            std::uint32_t                                rng;       ///< the noise's
            std::uint32_t                                seed;      ///< the seed it was started from
        };

        /// A vocoder of `design`, which the caller keeps: the stage views it.
        explicit vocoder_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// A temporary design: refused, the view would outlive it.
        explicit vocoder_stage(const design_type&&) = delete;

        /// The vocoder of `spec` at `rate`, its design written into `storage`, which the stage
        /// views; or the designer's status. Outside the audio path.
        static catenae::expected<vocoder_stage, catenae::status> make(const vocoder_spec& spec, double rate,
                                                                      design_type& storage) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            storage = *design;
            return vocoder_stage(storage);
        }

        /// The design it runs.
        const design_type& design() const noexcept {
            return m_design.get();
        }

        /// A new design from the next call: the bands jump to it; a new seed restarts the noise.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// A temporary design: refused.
        void set_design(const design_type&&) = delete;

        /// At rest, the noise at its seed.
        void reset(state& st) const noexcept {
            st = state{};
            for (std::size_t i = 0; i < bands; ++i) {
                const band_type band(m_design.get().band[i].get());
                catenae::stage_traits<band_type>::reset(band, st.modulator[i]);
                catenae::stage_traits<band_type>::reset(band, st.carrier[i]);
            }
            st.seed = m_design.get().seed;
            st.rng  = m_design.get().seed;
        }

        /// The band-passes' delay at low frequencies: none stated.
        catenae::stage_latency latency() const noexcept {
            return {0.0f, 0.0f};
        }

        /// The frames until the slowest band and its follower have let go of their input.
        std::size_t tail_frames() const noexcept {
            return frames_to(1e-15);
        }

        /// The same to a millionth.
        std::size_t practical_tail_frames() const noexcept {
            return frames_to(1e-6);
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The modulator's envelopes imposed on the carrier, over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size() / 2, out.size());
            if (st.seed != m_design.get().seed) {
                st.seed = m_design.get().seed;
                st.rng  = m_design.get().seed;
            }
            catenae::no_workspace none{};
            std::array<S, piece>  mod{};
            std::array<S, piece>  car{};
            std::array<S, piece>  sib{};
            std::array<S, piece>  band_in{};
            std::array<S, piece>  m{};
            std::array<S, piece>  c{};
            std::array<S, piece>  sum{};
            const bool            sib_on = m_design.get().sibilance > S(0);
            const S               a      = m_design.get().env_coef;
            for (std::size_t from = 0; from < frames; from += piece) {
                const std::size_t n = std::min(piece, frames - from);
                for (std::size_t j = 0; j < n; ++j) {
                    mod[j] = in[2 * (from + j)];
                    car[j] = in[2 * (from + j) + 1];
                    // The noise advances every frame whatever its level, so a level never moves it.
                    sib[j] = m_design.get().sibilance * uniform(st.rng);
                    sum[j] = S(0);
                }
                for (std::size_t i = 0; i < bands; ++i) {
                    const band_type band(m_design.get().band[i].get());
                    static_cast<void>(band.run(st.modulator[i], none, catenae::span<const S>(mod.data(), n),
                                               catenae::span<S>(m.data(), n)));
                    const S* carrier = car.data();
                    if (sib_on && m_design.get().sibilant[i]) {
                        for (std::size_t j = 0; j < n; ++j) {
                            band_in[j] = car[j] + sib[j];
                        }
                        carrier = band_in.data();
                    }
                    static_cast<void>(band.run(st.carrier[i], none, catenae::span<const S>(carrier, n),
                                               catenae::span<S>(c.data(), n)));
                    S env = st.env[i];
                    for (std::size_t j = 0; j < n; ++j) {
                        env = a * env + (S(1) - a) * std::fabs(m[j]);
                        sum[j] += c[j] * env;
                    }
                    st.env[i] = env;
                }
                for (std::size_t j = 0; j < n; ++j) {
                    const S y     = sum[j] * m_design.get().gain;
                    out[from + j] = m_design.get().dry > S(0) ? m_design.get().dry * car[j] + m_design.get().wet * y
                                                              : m_design.get().wet * y;
                }
            }
            return frames;
        }

      private:
        // White noise in [-1, 1): an LCG, as TapTools' vco.h.
        static S uniform(std::uint32_t& rng) noexcept {
            rng = rng * 1664525u + 1013904223u;
            return static_cast<S>(rng / 2147483648.0 - 1.0);
        }

        std::size_t frames_to(double floor) const noexcept {
            const double r = m_design.get().slowest;
            return r > 0.0 && r < 1.0 ? static_cast<std::size_t>(std::ceil(std::log(floor) / std::log(r))) + 1 : 1;
        }

        design_view<design_type> m_design;
    };


    template <typename S>
    catenae::expected<vocoder_design<S>, catenae::status> vocoder_design<S>::make(const vocoder_spec& spec,
                                                                                  double              rate) noexcept {
        if (!(std::isfinite(spec.q) && std::isfinite(spec.response) && std::isfinite(spec.gain)
              && std::isfinite(spec.sibilance) && std::isfinite(spec.mix) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi_s = 3.14159265358979323846;
        const double     q    = std::clamp(spec.q, 0.5, 200.0);
        for (std::size_t i = 0; i < bands; ++i) {
            const auto band = band_of(i, q, rate);
            if (!band) {
                return catenae::unexpected<catenae::status>(band.error());
            }
        }
        vocoder_design d{bands_of(q, rate, std::make_index_sequence<bands>{}),
                         {},
                         S(0),
                         S(0),
                         S(0),
                         S(0),
                         S(0),
                         spec.seed == 0 ? 1u : spec.seed,
                         0.0};
        for (std::size_t i = 0; i < bands; ++i) {
            d.sibilant[i] = centre(i) > 4000.0; // the bands above 4 kHz take the noise
            // The poles' radius is the square root of a2 = (1 - alpha) / (1 + alpha).
            const double fc    = std::min(centre(i), 0.45 * rate);
            const double alpha = std::sin(2.0 * pi_s * fc / rate) / (2.0 * q);
            d.slowest          = std::max(d.slowest, std::sqrt((1.0 - alpha) / (1.0 + alpha)));
        }
        const double tau  = std::clamp(spec.response, 0.1, 1000.0) * 0.001;
        const double coef = std::exp(-1.0 / (tau * rate));
        d.env_coef        = static_cast<S>(coef);
        d.slowest         = std::max(d.slowest, coef);
        d.gain            = static_cast<S>(std::clamp(spec.gain, 0.0, 100.0));
        d.sibilance       = static_cast<S>(std::clamp(spec.sibilance, 0.0, 1.0));
        const double wet  = std::clamp(spec.mix, 0.0, 100.0) / 100.0;
        if (wet <= 0.0) {
            d.dry = S(1);
            d.wet = S(0);
        }
        else if (wet >= 1.0) {
            d.dry = S(0);
            d.wet = S(1);
        }
        else {
            d.dry = static_cast<S>(std::cos(wet * (pi_s / 2.0)));
            d.wet = static_cast<S>(std::sin(wet * (pi_s / 2.0)));
        }
        return d;
    }


    /// tap.vocoder~ as a host holds it.
    template <typename S>
    using vocoder = host<vocoder_stage<S>>;

} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::vocoder_stage<S>> : std::true_type {};

    template <typename S>
    struct holds_view<cattools::vocoder_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_VOCODER_H
