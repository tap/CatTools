/// @file tom.h
/// @brief `cattools::tr808::tom`: the TR-808 tom and conga channels.
///
/// tap.808.tom~'s voice, carried from TapTools' `tr808_tom.h` at a2b2260: one bridged-T
/// resonator voiced from the Service Notes' p.14 chart (low, mid and high toms at 80 to 220 Hz,
/// congas at 165 to 455 Hz, the tuning knob sweeping each one's span), its leg shunted on big
/// swings by D80/D81 (the pitch falling from the attack), and for the toms the "artificial
/// reverberation": seeded white noise pinked by Kellet's three poles, low-passed at 1.8 kHz and
/// enveloped by a swing VCA whose drive is a bend. Each of the six channels is balanced to a
/// full-accent peak near 0.9, as the hardware's summing resistors balance them.
///
/// The design holds the voicing and every coefficient, made between calls; on the audio path the
/// voice calls `tanh` only where the drive is above 0. TapTools re-prepares the resonator, and so
/// silences it, when the size or the model changes; here a design never touches the state, so a
/// change of size or model under a ringing tail rings on at the new voicing.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | size (low, mid, high); model (tom, conga); tuning, level (0 to 1); drive; seed     |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the ring and of the noise layer                               |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_TOM_H
#define CATTOOLS_TR808_TOM_H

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

        /// Which of the three channels.
        enum class tom_size : std::uint8_t { low, mid, high };

        /// Which voicing: a tom, with its noise layer, or a conga, without.
        enum class tom_model : std::uint8_t { tom, conga };


        /// The tom's panel and its bends, TapTools' ranges, tap.808.tom~'s defaults.
        struct tom_spec {
            tom_size      size   = tom_size::low;  ///< the channel
            tom_model     model  = tom_model::tom; ///< the voicing
            double        tuning = 0.5;            ///< the tuning knob, 0 to 1, across the chart's span
            double        level  = 1.0;            ///< output level, 0 to 1
            double        drive  = 0.0;            ///< bend: the noise layer's saturation, 0 and above
            std::uint64_t seed   = 1;              ///< the noise's seed
        };


        /// The tom's numbers at one rate, in S.
        template <typename S>
        struct tom_design {
            bridged_t<S>   bt;                    ///< the resonator, voiced
            first_order<S> noise_lp;              ///< 1.8 kHz
            decay_env<S>   envelope;              ///< the noise layer's
            S              level;                 ///< the level knob
            S              mix;                   ///< the channel's summing balance
            S              drive;                 ///< the swing VCA's
            bool           noise;                 ///< a tom's noise layer
            std::int32_t   pulse_frames;          ///< the 1 ms trigger pulse
            std::uint64_t  seed;                  ///< the noise's
            std::size_t    practical_tail_frames; ///< 120 dB of the ring and the noise

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<tom_design, catenae::status> make(const tom_spec& spec, double rate) noexcept;
        };


        /// The TR-808 tom or conga: a trigger in, the drum out.
        template <typename S>
        class tom : public voice_stage<tom<S>, S, 1> {
            friend class voice_stage<tom<S>, S, 1>;

          public:
            using design_type = tom_design<S>; ///< what it runs
            using spec_type   = tom_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>   edge;     ///< the trigger's last sample
                bridged_t_state<S> bt;       ///< the resonator
                S                  noise_lp; ///< the low-pass's memory
                std::array<S, 3>   pink;     ///< Kellet's three poles
                decay_env_state<S> envelope; ///< the noise layer's
                std::uint64_t      word;     ///< the noise generator's
                S                  vtrig;    ///< the pulse's voltage
                std::int32_t       pulse;    ///< frames of pulse left
            };

            /// A drum of `design`.
            explicit constexpr tom(const design_type& design) noexcept
            : m_design(design) {}

            /// The drum of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<tom, catenae::status> make(const tom_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return tom(*design);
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
                // D80/D81: big centre-node swings shunt the leg, fc higher at the attack.
                const S vc    = std::abs(st.bt.v_comm);
                const S g     = std::clamp((vc - S(0.55)) / S(0.6), S(0), S(1));
                const S leg   = d.bt.r_leg / (S(1) + S(0.45) * g);
                const S ring  = d.bt.process(st.bt, v_pulse * S(0.1), S(0), S(0), leg);
                S       noise = S(0);
                if (d.noise) {
                    const S w  = white_noise::process<S>(st.word);
                    st.pink[0] = S(0.99765) * st.pink[0] + w * S(0.0990460);
                    st.pink[1] = S(0.96300) * st.pink[1] + w * S(0.2965164);
                    st.pink[2] = S(0.57000) * st.pink[2] + w * S(1.0526913);
                    const S p  = st.pink[0] + st.pink[1] + st.pink[2] + w * S(0.1848);
                    noise      = swing_vca(d.noise_lp.process(st.noise_lp, p), d.envelope.process(st.envelope), d.drive)
                            * S(0.16) * S(14);
                }
                else {
                    d.envelope.process(st.envelope); // the envelope moves on, for a change of model
                }
                return (ring + noise) * d.level * d.mix * (S(1) / S(30));
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<tom_design<S>, catenae::status> tom_design<S>::make(const tom_spec& spec,
                                                                              double          rate) noexcept {
            if (!all_finite(spec.tuning, spec.level, spec.drive, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            // The p.14 chart's spans (Hz) and decay classes (s to -40 dB), and the balance of each
            // channel at the mix bus.
            constexpr S k_hz[2][3][2] = {{{S(80.0), S(100.0)}, {S(120.0), S(160.0)}, {S(165.0), S(220.0)}},
                                         {{S(165.0), S(220.0)}, {S(250.0), S(310.0)}, {S(370.0), S(455.0)}}};
            constexpr S k_decay[2][3] = {{S(0.360), S(0.250), S(0.200)}, {S(0.350), S(0.170), S(0.145)}};
            constexpr S k_mix[2][3]   = {{S(0.48), S(0.29), S(0.20)}, {S(0.11), S(0.13), S(0.09)}};
            constexpr S r_bridge      = S(2.2e6);
            const auto  m             = static_cast<std::size_t>(spec.model == tom_model::conga ? 1 : 0);
            const auto  z             = std::min(static_cast<std::size_t>(spec.size), std::size_t{2});
            const S     fs            = static_cast<S>(rate);
            const S     tuning        = std::clamp(static_cast<S>(spec.tuning), S(0), S(1));
            const S     fc            = k_hz[m][z][0] * std::pow(k_hz[m][z][1] / k_hz[m][z][0], tuning);
            const auto  v             = voicing<S>::make(fc, k_decay[m][z], r_bridge);
            const S     tau           = k_decay[m][z] / S(4.6);

            tom_design d{};
            d.bt           = bridged_t<S>::make(v.c_arm, v.c_arm, r_bridge, S(0), S(0), v.r_leg, fs);
            d.noise_lp     = first_order<S>::lowpass(S(1800.0), fs);
            d.envelope     = decay_env<S>::make(S(0.3e-3), tau * S(1.4), fs);
            d.level        = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.mix          = k_mix[m][z];
            d.drive        = std::max(S(0), static_cast<S>(spec.drive));
            d.noise        = m == 0;
            d.pulse_frames = std::max(std::int32_t{1}, static_cast<std::int32_t>(S(1.0) * S(0.001) * fs));
            d.seed         = spec.seed;
            d.practical_tail_frames =
                tail_frames_for(tau * S(1.4), fs, S(4)) + static_cast<std::size_t>(d.pulse_frames);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::tom<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_TOM_H
