/// @file snare.h
/// @brief `cattools::tr808::snare`: the TR-808 snare drum.
///
/// tap.808.snare~'s voice, carried from TapTools' `tr808_snare.h` at a2b2260: two bridged-T
/// resonators (the fundamental, R196/R197/C58/C59, about 173 Hz, and the harmonic,
/// R195/R198/C60/C61, about 336 Hz, at the later revision's arm capacitors) excited through the
/// R189/C57/R190 divider, balanced by the tone knob, and the snappy path: seeded white noise
/// through two 4 kHz high-passes and two 4.7 kHz low-passes, enveloped (34 ms, TapTools'
/// calibration against a real unit) by a swing VCA whose drive is a bend. The noise is
/// deterministic by its seed.
///
/// The design holds every coefficient and the snappy knob's taper, made between calls; on the
/// audio path the voice calls `tanh` only where the drive is above 0.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | tone, snappy, level (0 to 1); tuning (1/4 to 4); drive (0 and above); seed         |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the fundamental's ring                                        |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_SNARE_H
#define CATTOOLS_TR808_SNARE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/tr808/circuit.h"
#include "cattools/tr808/voice_stage.h"

namespace cattools {
    namespace tr808 {

        /// The snare's panel and its bends, TapTools' ranges, tap.808.snare~'s defaults.
        struct snare_spec {
            double        tone   = 0.5; ///< resonator balance, 0 (fundamental) to 1 (harmonic) (VR8)
            double        snappy = 0.5; ///< the noise path's depth, 0 to 1 (VR9)
            double        level  = 1.0; ///< output level, 0 to 1 (VR7)
            double        tuning = 1.0; ///< bend: pitch as a ratio of the stock, 1/4 to 4
            double        drive  = 0.0; ///< bend: the snappy VCA's saturation, 0 (linear) and above
            std::uint64_t seed   = 1;   ///< the noise's seed
        };


        /// The snare's numbers at one rate, in S.
        template <typename S>
        struct snare_design {
            bridged_t<S>   fundamental;           ///< R196, R197, C58, C59
            bridged_t<S>   harmonic;              ///< R195, R198, C60, C61
            first_order<S> shaper;                ///< R189, C57, R190
            first_order<S> noise_hp;              ///< 4 kHz, twice
            first_order<S> noise_lp;              ///< 4.7 kHz, twice
            decay_env<S>   envelope;              ///< the snappy envelope
            S              tone;                  ///< VR8
            S              snappy;                ///< VR9 through its taper
            S              level;                 ///< VR7
            S              drive;                 ///< the swing VCA's
            std::int32_t   pulse_frames;          ///< the 1 ms trigger pulse
            std::uint64_t  seed;                  ///< the noise's
            std::size_t    practical_tail_frames; ///< 120 dB of the fundamental

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<snare_design, catenae::status> make(const snare_spec& spec, double rate) noexcept;
        };


        /// The TR-808 snare drum: a trigger in, the drum out.
        template <typename S>
        class snare : public voice_stage<snare<S>, S, 1> {
            friend class voice_stage<snare<S>, S, 1>;

          public:
            using design_type = snare_design<S>; ///< what it runs
            using spec_type   = snare_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>   edge;        ///< the trigger's last sample
                bridged_t_state<S> fundamental; ///< the resonators
                bridged_t_state<S> harmonic;    ///< ..
                S                  shaper;      ///< each section's memory
                std::array<S, 4>   noise;       ///< the two high-passes and the two low-passes
                decay_env_state<S> envelope;    ///< the snappy envelope
                std::uint64_t      word;        ///< the noise generator's
                S                  vtrig;       ///< the pulse's voltage
                std::int32_t       pulse;       ///< frames of pulse left
            };

            /// A drum of `design`.
            explicit constexpr snare(const design_type& design) noexcept
            : m_design(design) {}

            /// The drum of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<snare, catenae::status> make(const snare_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return snare(*design);
            }

            /// The design it runs.
            constexpr const design_type& design() const noexcept {
                return m_design;
            }

            /// A new design from the next frame; the circuit's memory is kept. A new seed takes
            /// effect at the next reset.
            constexpr void set_design(const design_type& design) noexcept {
                m_design = design;
            }

            /// Silent, the noise at its seed.
            void reset(state& st) const noexcept {
                st      = state{};
                st.word = white_noise::start(m_design.seed);
            }

          private:
            static constexpr S k_out = S(1) / S(17);

            void fire(state& st, S accent, std::size_t) const noexcept {
                st.vtrig = bus_volts(accent, S(4), S(14));
                st.pulse = m_design.pulse_frames;
                decay_env<S>::trigger(st.envelope, st.vtrig / S(14));
            }

            S tick(state& st) const noexcept {
                const design_type& d       = m_design;
                S                  v_pulse = S(0);
                if (st.pulse > 0) {
                    v_pulse = st.vtrig;
                    --st.pulse;
                }
                const S v_plus = d.shaper.process(st.shaper, v_pulse);
                const S f      = d.fundamental.process(st.fundamental, v_plus);
                const S h      = d.harmonic.process(st.harmonic, v_plus);
                const S w      = white_noise::process<S>(st.word);
                const S n      = d.noise_lp.process(
                    st.noise[3], d.noise_lp.process(
                                     st.noise[2], d.noise_hp.process(st.noise[1], d.noise_hp.process(st.noise[0], w))));
                const S snap = swing_vca(n, d.envelope.process(st.envelope), d.drive) * d.snappy * S(42.0);
                const S mix  = f * (S(1) - d.tone) + h * d.tone + snap;
                return mix * d.level * k_out;
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<snare_design<S>, catenae::status> snare_design<S>::make(const snare_spec& spec,
                                                                                  double            rate) noexcept {
            if (!all_finite(spec.tone, spec.snappy, spec.level, spec.tuning, spec.drive, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            constexpr S r196 = S(680.0), r197 = S(820e3), c58 = S(56e-9), c59 = S(27e-9), r195 = S(2.2e3),
                        r198 = S(1e6), c60 = S(6.8e-9), c61 = S(15e-9), r189 = S(100e3), r190 = S(680.0),
                        c57 = S(6.8e-9);
            const S fs      = static_cast<S>(rate);
            const S tuning  = std::clamp(static_cast<S>(spec.tuning), S(0.25), S(4));
            const S scale   = S(1) / tuning;

            snare_design d{};
            d.fundamental           = bridged_t<S>::make(c58, c59, r197, S(0), S(0), r196, fs, scale);
            d.harmonic              = bridged_t<S>::make(c60, c61, r198, S(0), S(0), r195, fs, scale);
            d.shaper                = first_order<S>::make(r189 * r190 * c57, r190, r189 * r190 * c57, r189 + r190, fs);
            d.noise_hp              = first_order<S>::highpass(S(4000.0), fs);
            d.noise_lp              = first_order<S>::lowpass(S(4700.0), fs);
            d.envelope              = decay_env<S>::make(S(0.2e-3), S(34e-3), fs);
            d.tone                  = std::clamp(static_cast<S>(spec.tone), S(0), S(1));
            d.snappy                = std::pow(std::clamp(static_cast<S>(spec.snappy), S(0), S(1)), S(1.5));
            d.level                 = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.drive                 = std::max(S(0), static_cast<S>(spec.drive));
            d.pulse_frames          = std::max(std::int32_t{1}, static_cast<std::int32_t>(S(1.0) * S(0.001) * fs));
            d.seed                  = spec.seed;
            const S tau             = std::max(ring_tau(r197, c58, c59), ring_tau(r198, c60, c61)) * scale;
            d.practical_tail_frames = tail_frames_for(tau, fs, S(4)) + static_cast<std::size_t>(d.pulse_frames);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::snare<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_SNARE_H
