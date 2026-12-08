/// @file kick.h
/// @brief `cattools::tr808::kick`: the TR-808 bass drum, after Werner, Abel and Smith.
///
/// tap.808.kick~'s voice, carried from TapTools' `tr808_kick.h` at a2b2260: the trigger logic, the
/// pulse shaper (a low shelf and D53's clamp), the bridged-T resonator with the feedback buffer
/// closing a regeneration loop around it through a unit delay, the envelope generator that shorts
/// R165 for the attack's frequency jump and kicks the centre node again (the retriggering pulse),
/// the pitch sigh (the paper's Eqn. 8, Q43's leakage shrinking the leg), then tone, level and
/// output coupling. Component values are the Service Notes' (first edition, June 1981) as the
/// paper's Fig. 1 reproduces them; TapTools' header has each one's designator and its calibration
/// against a real unit. The accent is the trigger's voltage, 4 to 14 V, not a gain after it, and a
/// trigger into a ringing tail does not reset it.
///
/// The design holds every coefficient, made between calls in the stage's type; on the audio path
/// the voice calls `exp` for the two diode clamps and `exp` and `log1p` for the sigh's softplus,
/// the circuit's own nonlinearities, each frame. The sigh reads the centre node a frame late, as
/// TapTools' does.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | decay, tone, level (0 to 1); tuning (1/4 to 4); pulse (0.05 to 50 ms); sigh, attack |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the ring, a bound, 38 s at decay 1 and tuning 1/4             |
/// | Maths     | `exp` and `log1p` a frame, for the circuit's nonlinearities                        |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_KICK_H
#define CATTOOLS_TR808_KICK_H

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

        /// The bass drum's panel and its circuit bends, TapTools' ranges, tap.808.kick~'s
        /// defaults.
        struct kick_spec {
            double decay  = 0.5; ///< note length, 0 to 1 (VR6): about 70 ms to 2.4 s to -40 dB
            double tone   = 0.5; ///< attack brightness, 0 to 1 (VR5)
            double level  = 1.0; ///< output level, 0 to 1 (VR4)
            double tuning = 1.0; ///< bend: pitch as a ratio of the stock ~49 Hz, 1/4 to 4
            double pulse  = 1.0; ///< bend: trigger pulse width in ms, 0.05 to 50
            double sigh   = 1.0; ///< bend: pitch-sigh depth, 0 to 1
            double attack = 1.0; ///< bend: depth of the attack's frequency jump, 0 to 1
        };


        /// The bass drum's numbers at one rate, in S.
        template <typename S>
        struct kick_design {
            bridged_t<S>   bt;                    ///< C41, C42, R167, R161, R170, R165 + R166
            first_order<S> shaper;                ///< the pulse shaper's low shelf
            first_order<S> retrig;                ///< C39 into R161
            first_order<S> feedback;              ///< the feedback buffer's shelf, with VR6
            first_order<S> tone;                  ///< the tone low-pass, with VR5
            first_order<S> coupling;              ///< the output coupling
            S              env_rise;              ///< the envelope's coefficient during the pulse
            S              env_fall;              ///< and after it
            S              level;                 ///< VR4
            S              sigh;                  ///< the leakage's scale
            S              attack;                ///< the jump's depth
            std::int32_t   pulse_frames;          ///< the trigger pulse
            std::size_t    practical_tail_frames; ///< 120 dB of the slowest decay

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<kick_design, catenae::status> make(const kick_spec& spec, double rate) noexcept;
        };


        /// The TR-808 bass drum: a trigger in, the drum out.
        template <typename S>
        class kick : public voice_stage<kick<S>, S, 1> {
            friend class voice_stage<kick<S>, S, 1>;

          public:
            using design_type = kick_design<S>; ///< what it runs
            using spec_type   = kick_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>   edge;     ///< the trigger's last sample
                bridged_t_state<S> bt;       ///< the resonator
                S                  shaper;   ///< each section's memory
                S                  retrig;   ///< ..
                S                  feedback; ///< ..
                S                  tone;     ///< ..
                S                  coupling; ///< ..
                S                  env;      ///< the envelope generator
                S                  fb_z;     ///< the feedback buffer, a frame late
                S                  vtrig;    ///< the pulse's voltage
                std::int32_t       pulse;    ///< frames of pulse left
            };

            /// A drum of `design`.
            explicit constexpr kick(const design_type& design) noexcept
            : m_design(design) {}

            /// The drum of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<kick, catenae::status> make(const kick_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return kick(*design);
            }

            /// The design it runs.
            constexpr const design_type& design() const noexcept {
                return m_design;
            }

            /// A new design from the next frame; the circuit's memory is kept, as a knob turned.
            constexpr void set_design(const design_type& design) noexcept {
                m_design = design;
            }

            /// Silent, nothing ringing.
            void reset(state& st) const noexcept {
                st = state{};
            }

          private:
            // R165, R166: the leg; the diode drop; Q43's saturation; Eqn. 8's fit; volts to samples.
            static constexpr S k_r165    = S(47e3);
            static constexpr S k_r166    = S(6.8e3);
            static constexpr S k_diode_v = S(0.71);
            static constexpr S k_q43_sat = S(0.6);
            static constexpr S k_alpha   = S(14.3150);
            static constexpr S k_v0      = S(-0.5560);
            static constexpr S k_m       = S(1.4765e-5);
            static constexpr S k_out     = S(1) / S(12);

            /// The paper's Eqn. 4: positive voltages pass, negative ones swing about a diode drop.
            static S diode_clamp(S v) noexcept {
                return v >= S(0) ? v : k_diode_v * (std::exp(v) - S(1));
            }

            /// The paper's Eqn. 8: the centre node's voltage to Q43's collector current (at most 0).
            static S sigh_current(S v_comm) noexcept {
                const S x        = -k_alpha * (v_comm - k_v0);
                const S softplus = x > S(30) ? x : std::log1p(std::exp(x));
                return -(k_m / k_alpha) * softplus;
            }

            void fire(state& st, S accent, std::size_t) const noexcept {
                st.vtrig = bus_volts(accent, S(4), S(14));
                st.pulse = m_design.pulse_frames;
            }

            S tick(state& st) const noexcept {
                const design_type& d       = m_design;
                S                  v_pulse = S(0);
                if (st.pulse > 0) {
                    v_pulse = st.vtrig;
                    --st.pulse;
                }
                const S v_plus = diode_clamp(d.shaper.process(st.shaper, v_pulse));
                const S a      = st.pulse > 0 ? d.env_rise : d.env_fall;
                st.env += a * ((st.pulse > 0 ? st.vtrig : S(0)) - st.env);
                const S v_rp = diode_clamp(d.retrig.process(st.retrig, st.env));

                const S v_comm = st.bt.v_comm;
                const S ic     = d.sigh * sigh_current(v_comm);
                S       r_sigh = k_r165 + k_r166;
                const S denom  = v_comm + k_r165 * ic;
                if (v_comm < S(0) && denom < S(0)) {
                    r_sigh = std::clamp(v_comm * (k_r165 + k_r166) / denom, k_r166, k_r165 + k_r166);
                }
                const S sat = std::min(st.env / k_q43_sat, S(1)) * d.attack;
                const S leg = k_r166 + (r_sigh - k_r166) * (S(1) - sat);

                const S v_bt = d.bt.process(st.bt, v_plus, v_rp, st.fb_z, leg);
                st.fb_z      = d.feedback.process(st.feedback, v_bt);
                const S v    = d.coupling.process(st.coupling, d.tone.process(st.tone, v_bt)) * d.level;
                return v * k_out;
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<kick_design<S>, catenae::status> kick_design<S>::make(const kick_spec& spec,
                                                                                double           rate) noexcept {
            if (!all_finite(spec.decay, spec.tone, spec.level, spec.tuning, spec.pulse, spec.sigh, spec.attack, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            // The Service Notes' parts.
            constexpr S r161 = S(1e6), r162 = S(4.7e3), r163 = S(100e3), r164 = S(47e3), r165 = S(47e3),
                        r166 = S(6.8e3), r167 = S(1e6), r169 = S(47e3), r170 = S(470e3), r171 = S(220.0),
                        r172 = S(10e3), r176 = S(100e3), r177 = S(82e3), c39 = S(33e-9), c40 = S(15e-9), c41 = S(15e-9),
                        c42 = S(15e-9), c43 = S(33e-6), c45 = S(100e-9), c49 = S(470e-9), vr5 = S(10e3), vr6 = S(500e3);
            const S fs     = static_cast<S>(rate);
            const S decay  = std::clamp(static_cast<S>(spec.decay), S(0), S(1));
            const S tone   = std::clamp(static_cast<S>(spec.tone), S(0), S(1));
            const S tuning = std::clamp(static_cast<S>(spec.tuning), S(0.25), S(4));
            const S pulse  = std::clamp(static_cast<S>(spec.pulse), S(0.05), S(50));

            kick_design d{};
            d.bt           = bridged_t<S>::make(c41, c42, r167, r161, r170, r165 + r166, fs, S(1) / tuning);
            d.shaper       = first_order<S>::make(r162 * r163 * c40, r162, r162 * r163 * c40, r162 + r163, fs);
            d.retrig       = first_order<S>::make(r161 * c39, S(0), r161 * c39, S(1), fs);
            d.coupling     = first_order<S>::make(r177 * c49, S(0), r176 * c49, S(1), fs);
            const S vr6k   = decay * vr6;
            d.feedback     = first_order<S>::make(-r169 * vr6k * c43, -r169, r164 * (r169 + vr6k) * c43, r164, fs);
            const S l      = S(1) - tone;
            const S vr5t   = l * vr5;
            const S req    = r171 + (r172 * vr5t) / (r172 + vr5t);
            d.tone         = first_order<S>::make(S(0), S(1), req * c45, S(1), fs);
            d.env_rise     = S(1) - std::exp(S(-1) / (S(50e-6) * fs));
            d.env_fall     = S(1) - std::exp(S(-1) / (S(1.1e-3) * fs));
            d.level        = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.sigh         = std::clamp(static_cast<S>(spec.sigh), S(0), S(1));
            d.attack       = std::clamp(static_cast<S>(spec.attack), S(0), S(1));
            d.pulse_frames = std::max(std::int32_t{1}, static_cast<std::int32_t>(pulse * S(0.001) * fs));
            // The ring's amplitude time constant, a bound: about 0.53 s at decay 1 by TapTools'
            // calibration (2.42 s to -40 dB), 27 ms at 0 as measured, longer by the tuning's
            // reciprocal; the battery holds the output under -120 dBFS after it.
            const S tau             = (S(0.03) + S(0.6) * decay * decay) / tuning;
            d.practical_tail_frames = tail_frames_for(tau, fs, S(4)) + static_cast<std::size_t>(d.pulse_frames);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::kick<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_KICK_H
