/// @file cowbell.h
/// @brief `cattools::tr808::cowbell`: the TR-808 cowbell.
///
/// tap.808.cowbell~'s voice, carried from TapTools' `tr808_cowbell.h` and `metal_bank.h` at
/// a2b2260: the metallic voices' six-oscillator bank, of which the gates pass the trimmed pair
/// (oscillators 5 and 6, 800 and 540 Hz), through a swing VCA on a two-slope envelope (a fast
/// 4.5 ms part and an 88 ms tail at 0.35 of it), then IC2's voicing band-pass (860 Hz, Q 1.2).
/// The bank's tuning, its per-unit spread (the tolerance) and that spread's seed are bends: each
/// seed is a different 808 off the line.
///
/// The design holds every coefficient and the bank's increments; on the audio path the voice
/// calls `tanh` only where the drive is above 0.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | level (0 to 1); tuning (1/4 to 4); tolerance (0 to 1); seed; drive (0 and above)    |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: 120 dB of the envelope's tail                                           |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_COWBELL_H
#define CATTOOLS_TR808_COWBELL_H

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

        /// The cowbell's panel and its bends, TapTools' ranges, tap.808.cowbell~'s defaults.
        struct cowbell_spec {
            double        level     = 1.0; ///< output level, 0 to 1 (VR5)
            double        tuning    = 1.0; ///< bend: the bank's pitch, 1/4 to 4
            double        tolerance = 0.0; ///< bend: the bank's per-unit spread, 0 to 1
            std::uint64_t seed      = 1;   ///< which unit
            double        drive     = 0.0; ///< bend: the VCA's saturation, 0 and above
        };


        /// The cowbell's numbers at one rate, in S.
        template <typename S>
        struct cowbell_design {
            metal_bank<S> bank;                  ///< the six oscillators
            bandpass<S>   band;                  ///< IC2, 860 Hz, Q 1.2
            decay_env<S>  fast;                  ///< the envelope's fast part
            decay_env<S>  slow;                  ///< and its tail
            S             level;                 ///< VR5
            S             drive;                 ///< the swing VCA's
            std::size_t   practical_tail_frames; ///< 120 dB of the tail

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<cowbell_design, catenae::status> make(const cowbell_spec& spec,
                                                                           double              rate) noexcept;
        };


        /// The TR-808 cowbell: a trigger in, the bell out.
        template <typename S>
        class cowbell : public voice_stage<cowbell<S>, S, 1> {
            friend class voice_stage<cowbell<S>, S, 1>;

          public:
            using design_type = cowbell_design<S>; ///< what it runs
            using spec_type   = cowbell_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>    edge; ///< the trigger's last sample
                metal_bank_state<S> bank; ///< the oscillators
                std::array<S, 2>    band; ///< the band-pass's memory
                decay_env_state<S>  fast; ///< the envelope's parts
                decay_env_state<S>  slow; ///< ..
            };

            /// A bell of `design`.
            explicit constexpr cowbell(const design_type& design) noexcept
            : m_design(design) {}

            /// The bell of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<cowbell, catenae::status> make(const cowbell_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return cowbell(*design);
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
                const S v = bus_volts(accent, S(4), S(14)) / S(14);
                decay_env<S>::trigger(st.fast, v);
                decay_env<S>::trigger(st.slow, v * S(0.35));
            }

            S tick(state& st) const noexcept {
                const design_type& d = m_design;
                d.bank.process(st.bank);
                // The gates pass the trimmed pair, oscillators 5 and 6.
                const S pair = S(0.5) * (st.bank.out[4] + st.bank.out[5]);
                const S env  = d.fast.process(st.fast) + d.slow.process(st.slow);
                return d.band.process(st.band, swing_vca(pair, env, d.drive)) * d.level * S(0.86);
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<cowbell_design<S>, catenae::status> cowbell_design<S>::make(const cowbell_spec& spec,
                                                                                      double rate) noexcept {
            if (!all_finite(spec.level, spec.tuning, spec.tolerance, spec.drive, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            const S        fs = static_cast<S>(rate);
            cowbell_design d{};
            d.bank  = metal_bank<S>::make(static_cast<S>(spec.tuning), static_cast<S>(spec.tolerance), spec.seed, fs);
            d.band  = bandpass<S>::make(fs, S(860.0), S(1.2));
            d.fast  = decay_env<S>::make(S(0.2e-3), S(0.0045), fs);
            d.slow  = decay_env<S>::make(S(0.2e-3), S(0.088), fs);
            d.level = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.drive = std::max(S(0), static_cast<S>(spec.drive));
            d.practical_tail_frames = tail_frames_for(S(0.088), fs);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::cowbell<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_COWBELL_H
