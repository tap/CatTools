/// @file clap.h
/// @brief `cattools::tr808::clap`: the TR-808 handclap and maracas channel.
///
/// tap.808.clap~'s voice, carried from TapTools' `tr808_clap.h` at a2b2260: one channel, a switch
/// choosing the voice. The handclap is seeded white noise through IC21's band-pass (2.06 kHz, Q 1,
/// two sections), enveloped by three sawtooth teeth 10 ms apart (the Service Notes' Fig. 13) and a
/// 100 ms reverberation tail whose level is a bend; the maracas is the same noise through two
/// 5.5 kHz high-passes and a 15 kHz low-pass, enveloped by a 7 ms burst. Both pass a swing VCA
/// whose drive is a bend. The accent scales the envelopes, 0.3 to 1.
///
/// The design holds every coefficient and the teeth's spacing, made between calls; on the audio
/// path the voice calls `tanh` only where the drive is above 0.
///
/// | Contract  |                                                                                   |
/// |-----------|-----------------------------------------------------------------------------------|
/// | Ports     | `port<S, 1>` in, the trigger; `port<S, 1>` out; in place                           |
/// | Spec      | model (clap, maracas); level (0 to 1); tail (0 to 2); drive (0 and above); seed    |
/// | Formats   | `float` and `double`                                                               |
/// | Tail      | practical: the teeth and 120 dB of the reverberation; the maracas' burst's 120 dB   |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_CLAP_H
#define CATTOOLS_TR808_CLAP_H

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
        enum class clap_model : std::uint8_t { clap, maracas };


        /// The clap's panel and its bends, TapTools' ranges, tap.808.clap~'s defaults.
        struct clap_spec {
            clap_model    model = clap_model::clap; ///< the switch, CP/MA
            double        level = 1.0;              ///< output level, 0 to 1 (VR17)
            double        tail  = 1.0;              ///< bend: the reverberation's level, 0 to 2
            double        drive = 0.0;              ///< bend: the VCA's saturation, 0 and above
            std::uint64_t seed  = 1;                ///< the noise's seed
        };


        /// The clap's numbers at one rate, in S.
        template <typename S>
        struct clap_design {
            bandpass<S>    band;                  ///< IC21, 2.06 kHz, Q 1, twice
            first_order<S> ma_hp;                 ///< the maracas' 5.5 kHz, twice
            first_order<S> ma_lp;                 ///< the maracas' 15 kHz
            decay_env<S>   ma_envelope;           ///< the maracas' burst
            S              tooth_fall;            ///< a tooth's decay a frame
            S              tail_fall;             ///< the reverberation's
            S              level;                 ///< VR17
            S              tail;                  ///< the reverberation's level
            S              drive;                 ///< the swing VCA's
            bool           maracas;               ///< the switch
            std::int32_t   tooth_frames;          ///< 10 ms
            std::uint64_t  seed;                  ///< the noise's
            std::size_t    practical_tail_frames; ///< 120 dB of the slowest part

            /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
            /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
            static catenae::expected<clap_design, catenae::status> make(const clap_spec& spec, double rate) noexcept;
        };


        /// The TR-808 handclap or maracas: a trigger in, the voice out.
        template <typename S>
        class clap : public voice_stage<clap<S>, S, 1> {
            friend class voice_stage<clap<S>, S, 1>;

          public:
            using design_type = clap_design<S>; ///< what it runs
            using spec_type   = clap_spec;      ///< what a design is made from

            /// The circuit's memory.
            struct state {
                std::array<S, 1>   edge;        ///< the trigger's last sample
                std::array<S, 2>   band1;       ///< the band-pass's sections
                std::array<S, 2>   band2;       ///< ..
                std::array<S, 3>   maracas;     ///< the maracas' filters
                decay_env_state<S> ma_envelope; ///< the maracas' burst
                S                  tooth;       ///< the teeth's envelope
                S                  tail;        ///< the reverberation's
                S                  accent;      ///< the last trigger's, 0.3 to 1
                std::int32_t       teeth;       ///< teeth left
                std::int32_t       timer;       ///< frames to the next tooth
                std::uint64_t      word;        ///< the noise generator's
            };

            /// A voice of `design`.
            explicit constexpr clap(const design_type& design) noexcept
            : m_design(design) {}

            /// The voice of `spec` at `rate`, or the designer's status. Outside the audio path.
            static catenae::expected<clap, catenae::status> make(const clap_spec& spec, double rate) noexcept {
                const auto design = design_type::make(spec, rate);
                if (!design) {
                    return catenae::unexpected<catenae::status>(design.error());
                }
                return clap(*design);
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
                st        = state{};
                st.accent = S(1);
                st.word   = white_noise::start(m_design.seed);
            }

          private:
            void fire(state& st, S accent, std::size_t) const noexcept {
                st.accent = S(0.3) + S(0.7) * accent;
                if (!m_design.maracas) {
                    st.teeth = 3;
                    st.timer = 0; // the first tooth at once
                    st.tail  = st.accent;
                }
                else {
                    decay_env<S>::trigger(st.ma_envelope, st.accent);
                }
            }

            S tick(state& st) const noexcept {
                const design_type& d = m_design;
                const S            n = white_noise::process<S>(st.word);
                if (d.maracas) {
                    const S y =
                        swing_vca(d.ma_lp.process(st.maracas[2],
                                                  d.ma_hp.process(st.maracas[1], d.ma_hp.process(st.maracas[0], n))),
                                  d.ma_envelope.process(st.ma_envelope), d.drive);
                    return y * d.level * S(0.85);
                }
                // The sawtooth teeth (Fig. 13): each an abrupt charge of C144.
                if (st.teeth > 0) {
                    if (st.timer <= 0) {
                        st.tooth = st.accent;
                        --st.teeth;
                        st.timer = d.tooth_frames;
                    }
                    --st.timer;
                }
                st.tooth *= d.tooth_fall;
                st.tail *= d.tail_fall;
                if (st.tooth < S(1e-12)) {
                    st.tooth = S(0);
                }
                if (st.tail < S(1e-12)) {
                    st.tail = S(0);
                }
                const S b1  = d.band.process(st.band1, n);
                const S bp  = d.band.process(st.band2, b1);
                const S env = st.tooth + S(0.4) * d.tail * st.tail;
                return swing_vca(bp, env, d.drive) * d.level * S(2.4);
            }

            design_type m_design;
        };


        template <typename S>
        catenae::expected<clap_design<S>, catenae::status> clap_design<S>::make(const clap_spec& spec,
                                                                                double           rate) noexcept {
            if (!all_finite(spec.level, spec.tail, spec.drive, rate)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
            if (!(rate > 0.0)) {
                return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
            }
            const S     fs = static_cast<S>(rate);
            clap_design d{};
            d.band         = bandpass<S>::make(fs, S(2060.0), S(1.0));
            d.ma_hp        = first_order<S>::highpass(S(5500.0), fs);
            d.ma_lp        = first_order<S>::lowpass(S(15000.0), fs);
            d.ma_envelope  = decay_env<S>::make(S(0.4e-3), S(7e-3), fs);
            d.tooth_fall   = std::exp(S(-1) / (S(4e-3) * fs));
            d.tail_fall    = std::exp(S(-1) / (S(100e-3) * fs));
            d.level        = std::clamp(static_cast<S>(spec.level), S(0), S(1));
            d.tail         = std::clamp(static_cast<S>(spec.tail), S(0), S(2));
            d.drive        = std::max(S(0), static_cast<S>(spec.drive));
            d.maracas      = spec.model == clap_model::maracas;
            d.tooth_frames = static_cast<std::int32_t>(S(10.0) * S(0.001) * fs);
            d.seed         = spec.seed;
            d.practical_tail_frames =
                d.maracas ? tail_frames_for(S(7e-3), fs, S(4))
                          : tail_frames_for(S(100e-3), fs, S(4)) + static_cast<std::size_t>(3 * d.tooth_frames);
            return d;
        }

    } // namespace tr808
} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tr808::clap<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TR808_CLAP_H
