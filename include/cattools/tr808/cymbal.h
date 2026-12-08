/// @file cymbal.h
/// @brief `cattools::tr808::cymbal`: the TR-808 cymbal.
///
/// tap.808.cymbal~'s voice, carried from TapTools' `tr808_cymbal.h` and `metal_bank.h` at
/// a2b2260: the six-oscillator bank's sum into two band-passes (7.1 kHz with a 9 kHz pre-emphasis
/// high-pass, the strike's, and 3.44 kHz, the body's), three swing VCAs on three envelopes (the
/// strike's, fixed; the ring's, set by the decay knob from 130 to 600 ms; the body's, fixed), and
/// the tone knob balancing strike against body. Its trigger bus is narrowed to 7 to 14 V.
///
/// The design holds every coefficient and the bank's increments; the voice calls no maths
/// function on the audio path.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | tone, decay, level (0 to 1); tuning (1/4 to 4); tolerance (0 to 1); seed           |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the ring at its decay                                         |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_CYMBAL_H
#define CATTOOLS_TR808_CYMBAL_H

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

        /// The cymbal's panel and its bends, TapTools' ranges, tap.808.cymbal~'s defaults.
        struct cymbal_spec {
            double        tone      = 0.5; ///< strike against body, 0 (body) to 1 (strike) (VR4)
            double        decay     = 0.5; ///< the ring's length, 0 to 1 (VR2)
            double        level     = 1.0; ///< output level, 0 to 1
            double        tuning    = 1.0; ///< bend: the bank's pitch, 1/4 to 4
            double        tolerance = 0.0; ///< bend: the bank's per-unit spread, 0 to 1
            std::uint64_t seed      = 1;   ///< which unit
        };


        /// The cymbal's numbers at one rate, in S.
        template <typename S>
        struct cymbal_design {
            metal_bank<S>  bank;                  ///< the six oscillators
            bandpass<S>    band_hi;               ///< 7.1 kHz, Q 1.5
            bandpass<S>    band_lo;               ///< 3.44 kHz, Q 1.5
            first_order<S> hp_hi;                 ///< 9 kHz
            decay_env<S>   strike;                ///< the envelopes
            decay_env<S>   ring;                  ///< ..
            decay_env<S>   body;                  ///< ..
            S              tone;                  ///< VR4
            S              level;                 ///< the level knob
            std::size_t    practical_tail_frames; ///< 120 dB of the ring

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<cymbal_design, catenae::status> make(const cymbal_spec& spec,
                                                                          double             rate) noexcept;
        };


        /// The TR-808 cymbal: a trigger in, the cymbal out.
        template <typename S>
        class cymbal : public voice_stage<cymbal<S>, S, 1> {
            friend class voice_stage<cymbal<S>, S, 1>;

          public:
            using design_type = cymbal_design<S>; ///< what it runs
            using spec_type   = cymbal_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>    edge;    ///< the trigger's last sample
                metal_bank_state<S> bank;    ///< the oscillators
                std::array<S, 2>    band_hi; ///< the band-passes' memory
                std::array<S, 2>    band_lo; ///< ..
                S                   hp_hi;   ///< the pre-emphasis's
                decay_env_state<S>  strike;  ///< the envelopes
                decay_env_state<S>  ring;    ///< ..
                decay_env_state<S>  body;    ///< ..
            };

            /// A cymbal of `design`.
            explicit constexpr cymbal(const design_type& design) noexcept
            : m_design(design) {}

            /// The cymbal of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<cymbal, catenae::status> make(const cymbal_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return cymbal(*design);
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
            void fire(state& st, S accent, std::size_t) const noexcept {
                const S v = bus_volts(accent, S(7), S(14)) / S(14);
                decay_env<S>::trigger(st.strike, v);
                decay_env<S>::trigger(st.ring, v);
                decay_env<S>::trigger(st.body, v * S(0.8));
            }

            S tick(state& st) const noexcept {
                const design_type& d = m_design;
                d.bank.process(st.bank);
                const S s      = metal_bank<S>::sum(st.bank);
                const S hi     = d.hp_hi.process(st.hp_hi, d.band_hi.process(st.band_hi, s));
                const S lo     = d.band_lo.process(st.band_lo, s);
                const S strike = swing_vca(hi, d.strike.process(st.strike), S(0));
                const S ring   = swing_vca(hi, d.ring.process(st.ring), S(0));
                const S body   = swing_vca(lo, d.body.process(st.body), S(0));
                const S mix    = d.tone * (strike + S(0.6) * ring) + (S(1) - d.tone) * (S(0.45) * body + ring);
                return mix * d.level * S(3.7);
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<cymbal_design<S>, catenae::status> cymbal_design<S>::make(const cymbal_spec& spec,
                                                                                    double             rate) noexcept {
            if (!all_finite(spec.tone, spec.decay, spec.level, spec.tuning, spec.tolerance, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            const S       fs    = static_cast<S>(rate);
            const S       decay = std::clamp(static_cast<S>(spec.decay), S(0), S(1));
            const S       tau   = S(0.13) + decay * (S(0.60) - S(0.13));
            cymbal_design d{};
            d.bank    = metal_bank<S>::make(static_cast<S>(spec.tuning), static_cast<S>(spec.tolerance), spec.seed, fs);
            d.band_hi = bandpass<S>::make(fs, S(7100.0), S(1.5));
            d.band_lo = bandpass<S>::make(fs, S(3440.0), S(1.5));
            d.hp_hi   = first_order<S>::highpass(S(9000.0), fs);
            d.strike  = decay_env<S>::make(S(0.4e-3), S(0.15), fs);
            d.ring    = decay_env<S>::make(S(0.4e-3), tau, fs);
            d.body    = decay_env<S>::make(S(0.4e-3), S(0.15), fs);
            d.tone    = std::clamp(static_cast<S>(spec.tone), S(0), S(1));
            d.level   = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.practical_tail_frames = tail_frames_for(std::max(tau, S(0.15)), fs, S(4));
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::cymbal<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_CYMBAL_H
