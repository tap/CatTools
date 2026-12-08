/// @file hat.h
/// @brief `cattools::tr808::hat`: the TR-808 hi-hat, closed and open, with the hardware's choke.
///
/// tap.808.hat~'s voice, carried from TapTools' `tr808_hat.h` and `metal_bank.h` at a2b2260: the
/// six-oscillator bank's sum through the shared 7.1 kHz band-pass, then two paths, each with its
/// own brightening high-pass (12 kHz closed, 8.8 kHz open), its blend of the bank's raw upper
/// harmonics (the sizzle above 13 kHz) and its swing VCA: the closed hat's envelope fixed (16 ms),
/// the open hat's set by the decay knob (20 to 130 ms). A closed hit chokes a sounding open hat
/// (Q23 and R173), its fall becoming 1.5 ms until it is silent or opened again. Two triggers: the
/// input's first channel is the closed hat's, its second the open hat's, in that order within a
/// frame.
///
/// The design holds every coefficient and the bank's increments, the open path's fall both at the
/// knob and choked; the voice calls no maths function on the audio path.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 2>` in, the closed and open triggers; `port<S, 1>` out                    |
/// | Spec      | decay, closed level, open level (0 to 1); tuning (1/4 to 4); tolerance; seed        |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the open hat at its decay                                     |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_HAT_H
#define CATTOOLS_TR808_HAT_H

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

        /// The hi-hat's triggers.
        enum hat_trigger : std::size_t {
            hat_closed = 0, ///< the closed hat, which chokes the open one
            hat_open   = 1, ///< the open hat
        };


        /// The hi-hat's panel and its bends, TapTools' ranges, tap.808.hat~'s defaults.
        struct hat_spec {
            double        decay        = 0.5; ///< the open hat's length, 0 to 1 (VR3)
            double        closed_level = 1.0; ///< the closed hat's level, 0 to 1
            double        open_level   = 1.0; ///< the open hat's level, 0 to 1
            double        tuning       = 1.0; ///< bend: the bank's pitch, 1/4 to 4
            double        tolerance    = 0.0; ///< bend: the bank's per-unit spread, 0 to 1
            std::uint64_t seed         = 1;   ///< which unit
        };


        /// The hi-hat's numbers at one rate, in S.
        template <typename S>
        struct hat_design {
            metal_bank<S>  bank;                  ///< the six oscillators
            bandpass<S>    band;                  ///< 7.1 kHz, Q 1.5
            first_order<S> hp_closed;             ///< 12 kHz
            first_order<S> hp_open;               ///< 8.8 kHz
            first_order<S> hp_sizzle;             ///< 13 kHz
            decay_env<S>   closed;                ///< the closed hat's envelope
            decay_env<S>   open;                  ///< the open hat's, at the knob
            S              choke_fall;            ///< the open hat's fall, choked
            S              closed_level;          ///< the closed hat's level
            S              open_level;            ///< the open hat's
            std::size_t    practical_tail_frames; ///< 120 dB of the open hat

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<hat_design, catenae::status> make(const hat_spec& spec, double rate) noexcept;
        };


        /// The TR-808 hi-hat: the closed and open triggers in, the hat out.
        template <typename S>
        class hat : public voice_stage<hat<S>, S, 2> {
            friend class voice_stage<hat<S>, S, 2>;

          public:
            using design_type = hat_design<S>; ///< what it runs
            using spec_type   = hat_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 2>    edge;   ///< each trigger's last sample
                metal_bank_state<S> bank;   ///< the oscillators
                std::array<S, 2>    band;   ///< the band-pass's memory
                std::array<S, 3>    hp;     ///< the closed, open and sizzle high-passes'
                decay_env_state<S>  closed; ///< the envelopes
                decay_env_state<S>  open;   ///< ..
                bool                choked; ///< the open hat falling at the choke
            };

            /// A hat of `design`.
            explicit constexpr hat(const design_type& design) noexcept
            : m_design(design) {}

            /// The hat of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<hat, catenae::status> make(const hat_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return hat(*design);
            }

            /// The design it runs.
            constexpr const design_type& design() const noexcept {
                return m_design;
            }

            /// A new design from the next frame; the circuit's memory is kept.
            constexpr void set_design(const design_type& design) noexcept {
                m_design = design;
            }

            /// Silent, the oscillators at phase 0.
            void reset(state& st) const noexcept {
                st = state{};
            }

          private:
            void fire(state& st, S accent, std::size_t which) const noexcept {
                const S v = bus_volts(accent, S(4), S(14)) / S(14);
                if (which == hat_closed) {
                    decay_env<S>::trigger(st.closed, v);
                    if (st.open.env > S(1e-6)) {
                        st.choked = true;
                    }
                }
                else {
                    st.choked = false;
                    decay_env<S>::trigger(st.open, v);
                }
            }

            S tick(state& st) const noexcept {
                const design_type& d = m_design;
                d.bank.process(st.bank);
                const S band = d.band.process(st.band, metal_bank<S>::sum(st.bank));
                if (st.choked && st.open.env <= S(1e-6)) {
                    st.choked = false;
                }
                const S sizzle = d.hp_sizzle.process(st.hp[2], metal_bank<S>::sum(st.bank));
                const S closed =
                    swing_vca(d.hp_closed.process(st.hp[0], band) + S(2.2) * sizzle, d.closed.process(st.closed), S(0))
                    * S(0.15) * d.closed_level;
                const S open = swing_vca(d.hp_open.process(st.hp[1], band) + S(0.35) * sizzle,
                                         d.open.process(st.open, st.choked ? d.choke_fall : d.open.decay_a), S(0))
                               * S(0.76) * d.open_level;
                return (closed + open) * S(2.6);
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<hat_design<S>, catenae::status> hat_design<S>::make(const hat_spec& spec,
                                                                              double          rate) noexcept {
            if (!all_finite(spec.decay, spec.closed_level, spec.open_level, spec.tuning, spec.tolerance, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            const S    fs    = static_cast<S>(rate);
            const S    decay = std::clamp(static_cast<S>(spec.decay), S(0), S(1));
            const S    tau   = S(0.020) + decay * (S(0.130) - S(0.020));
            hat_design d{};
            d.bank = metal_bank<S>::make(static_cast<S>(spec.tuning), static_cast<S>(spec.tolerance), spec.seed, fs);
            d.band = bandpass<S>::make(fs, S(7100.0), S(1.5));
            d.hp_closed             = first_order<S>::highpass(S(12000.0), fs);
            d.hp_open               = first_order<S>::highpass(S(8800.0), fs);
            d.hp_sizzle             = first_order<S>::highpass(S(13000.0), fs);
            d.closed                = decay_env<S>::make(S(0.3e-3), S(0.016), fs);
            d.open                  = decay_env<S>::make(S(0.3e-3), tau, fs);
            d.choke_fall            = decay_env<S>::make(S(0.3e-3), S(0.0015), fs).decay_a;
            d.closed_level          = std::clamp(static_cast<S>(spec.closed_level), S(0), S(1));
            d.open_level            = std::clamp(static_cast<S>(spec.open_level), S(0), S(1));
            d.practical_tail_frames = tail_frames_for(tau, fs, S(4));
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::hat<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_HAT_H
