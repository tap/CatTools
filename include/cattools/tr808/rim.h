/// @file rim.h
/// @brief `cattools::tr808::rim`: the TR-808 rimshot and claves channel.
///
/// tap.808.rim~'s voice, carried from TapTools' `tr808_rim.h` at a2b2260: one channel, a switch
/// choosing the voice. The claves is one high-Q bridged-T at about 2.5 kHz; the rimshot is that
/// network re-voiced to about 1.67 kHz and IC21's at about 455 Hz, summed low-dominant and cut
/// short by the Q62 swing VCA, whose harmonics (a tanh, drive 2.2) are the rimshot's crack. Decay
/// classes are TapTools' calibration against a real unit (14 ms and 62 ms to -40 dB). There is no
/// noise source in this channel.
///
/// The design holds the voicings and every coefficient; on the audio path the voice calls `tanh`
/// where the drive is above 0, which for the rimshot it is by default. TapTools re-prepares the
/// resonators when the model changes; here a design never touches the state.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | model (rimshot, claves); level (0 to 1); drive (below 0: each model's own)          |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the ring                                                      |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_RIM_H
#define CATTOOLS_TR808_RIM_H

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

        /// The channel's switch.
        enum class rim_model : std::uint8_t { rimshot, claves };


        /// The rim's panel and its bend, TapTools' ranges, tap.808.rim~'s defaults.
        struct rim_spec {
            rim_model model = rim_model::rimshot; ///< the switch, SW11
            double    level = 1.0;                ///< output level, 0 to 1 (VR16)
            double    drive = -1.0; ///< bend: the VCA's drive; below 0, the rimshot's 2.2 and the claves' none
        };


        /// The rim's numbers at one rate, in S.
        template <typename S>
        struct rim_design {
            bridged_t<S> hi;                    ///< IC20's network, voiced for the model
            bridged_t<S> lo;                    ///< IC21's, the rimshot's
            decay_env<S> envelope;              ///< the Q62 VCA's
            S            level;                 ///< VR16
            S            drive;                 ///< the VCA's, resolved for the model
            bool         rimshot;               ///< the switch
            std::int32_t pulse_frames;          ///< the 1 ms trigger pulse
            std::size_t  practical_tail_frames; ///< 120 dB of the ring

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<rim_design, catenae::status> make(const rim_spec& spec, double rate) noexcept;
        };


        /// The TR-808 rimshot or claves: a trigger in, the voice out.
        template <typename S>
        class rim : public voice_stage<rim<S>, S, 1> {
            friend class voice_stage<rim<S>, S, 1>;

          public:
            using design_type = rim_design<S>; ///< what it runs
            using spec_type   = rim_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>   edge;     ///< the trigger's last sample
                bridged_t_state<S> hi;       ///< the resonators
                bridged_t_state<S> lo;       ///< ..
                decay_env_state<S> envelope; ///< the VCA's
                S                  vtrig;    ///< the pulse's voltage
                std::int32_t       pulse;    ///< frames of pulse left
            };

            /// A voice of `design`.
            explicit constexpr rim(const design_type& design) noexcept
            : m_design(design) {}

            /// The voice of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<rim, catenae::status> make(const rim_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return rim(*design);
            }

            /// The design it runs.
            constexpr const design_type& design() const noexcept {
                return m_design;
            }

            /// A new design from the next frame; the circuit's memory is kept.
            constexpr void set_design(const design_type& design) noexcept {
                m_design = design;
            }

            /// Silent.
            void reset(state& st) const noexcept {
                st = state{};
            }

          private:
            static constexpr S k_out = S(1) / S(16);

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
                const S exc  = v_pulse * S(0.02);
                S       ring = d.hi.process(st.hi, exc);
                if (d.rimshot) {
                    ring = ring * S(0.08) + d.lo.process(st.lo, exc);
                }
                const S env = d.envelope.process(st.envelope);
                if (d.rimshot) {
                    return swing_vca(ring, env, d.drive) * d.level * k_out * S(14);
                }
                return swing_vca(ring, env, d.drive) * S(0.095) * d.level * k_out;
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<rim_design<S>, catenae::status> rim_design<S>::make(const rim_spec& spec,
                                                                              double          rate) noexcept {
            if (!all_finite(spec.level, spec.drive, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            constexpr S r_bridge = S(820e3);
            const S     fs       = static_cast<S>(rate);
            const bool  rimshot  = spec.model == rim_model::rimshot;
            const S     decay    = rimshot ? S(0.014) : S(0.062);
            const auto  hi       = voicing<S>::make(rimshot ? S(1667.0) : S(2500.0), decay, r_bridge);
            const auto  lo       = voicing<S>::make(S(455.0), S(0.014), r_bridge);
            const S     drive    = static_cast<S>(spec.drive);

            rim_design d{};
            d.hi           = bridged_t<S>::make(hi.c_arm, hi.c_arm, r_bridge, S(0), S(0), hi.r_leg, fs);
            d.lo           = bridged_t<S>::make(lo.c_arm, lo.c_arm, r_bridge, S(0), S(0), lo.r_leg, fs);
            d.envelope     = decay_env<S>::make(S(0.1e-3), decay / S(4.6), fs);
            d.level        = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.drive        = drive < S(0) ? (rimshot ? S(2.2) : S(0)) : drive;
            d.rimshot      = rimshot;
            d.pulse_frames = std::max(std::int32_t{1}, static_cast<std::int32_t>(S(1.0) * S(0.001) * fs));
            d.practical_tail_frames =
                tail_frames_for(decay / S(4.6), fs, S(4)) + static_cast<std::size_t>(d.pulse_frames);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::rim<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_RIM_H
