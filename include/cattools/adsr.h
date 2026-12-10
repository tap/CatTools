/// @file adsr.h
/// @brief `cattools::adsr_stage`: tap.adsr~'s virtual-analog envelope, a stage of gates in, envelopes out.
///
/// tap.adsr~'s envelope, carried from TapTools' `adsr.h` at a2b2260. The default curve, `analog`,
/// is the analog envelope generator of the CEM 3310's datasheet and Electronotes' practice: the
/// attack an RC charge toward 1.4 times the peak, cut off at the peak, so it reaches full scale at
/// exactly the attack time with its midpoint near 0.65; the decay and the release RC discharges
/// that close 95 % of their gap at the knob's time and go on closing, the release ending at exactly
/// 0 once it falls below 1e-6. Jamoma's TTAdsr of 2003 is kept as three more curves, `hybrid`,
/// `linear` and `exponential`: straight lines in amplitude or in dB, with hard stops and a floor at
/// -120 dB, its constants and all. A retrigger rises from where the envelope is.
///
/// Each channel is a gate in and an envelope out. A gate opens above the threshold, and its
/// amplitude is the velocity: with a sensitivity s the peak and the sustain are scaled by
/// 1 + s (a - 1), a the largest gate seen during the attack, so a 303's accent of 2 lands; s = 0,
/// the default, ignores the amplitude. A change of the times, the sustain, the curve, the threshold
/// or the sensitivity applies from the next frame, as TapTools' setters do: the envelope moves on
/// from where it is under the new numbers, and nothing ramps.
///
/// The design holds the coefficients and steps a frame reads, computed in `double` by TapTools'
/// expressions. In `double` a frame is TapTools' frame, expression for expression. In `float` two
/// things differ. The analog decay carries its distance to the sustain and decays that, where
/// TapTools adds a step to the level: in `float` such a step falls under half the level's last bit
/// a 2^-25 / coefficient short of the sustain, 4.8e-5 at 100 ms and 48 kHz, and the decay would
/// stop there. And the dB curves take a level from dB by `exp2` of the dB times log2(10) / 20,
/// where TapTools calls `pow(10, dB / 20)`. A `float` envelope can end a stage a frame apart from
/// the `double` one, where its sum of steps reaches the stage's limit a rounding apart. The analog curve calls
/// nothing of the maths library on the audio path; the dB curves call `exp2` (`pow` in `double`)
/// and, in the hybrid attack, `log10`, once a frame and channel.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, Ch>` in, each channel a gate; `port<S, Ch>` out, its envelope; in place      |
/// | Spec     | attack, decay and release 1 to 60,000 ms; sustain in dB; the curve; the threshold 0 to |
/// |          | 1; the sensitivity 0 to 1                                                              |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | exactly 0: a gate's frame is the envelope's first                                     |
/// | Tail     | the release's from the largest level a gate of up to 2 reaches, to exactly 0          |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_ADSR_H
#define CATTOOLS_ADSR_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"

namespace cattools {

    /// The envelope's curves.
    enum class adsr_curve : int {
        analog,     ///< the RC circuit: an overshooting attack, asymptotic decay and release
        hybrid,     ///< TTAdsr's: a straight attack in amplitude, decay and release straight in dB
        linear,     ///< TTAdsr's: straight in amplitude throughout
        exponential ///< TTAdsr's: straight in dB throughout
    };


    /// tap.adsr~'s attributes, in its units, at its defaults.
    struct adsr_spec {
        double     attack    = 50.0;  ///< ms, 1 to 60,000
        double     decay     = 100.0; ///< ms, 1 to 60,000
        double     sustain   = -6.0;  ///< dB, not held to a range, as TapTools has it
        double     release   = 500.0; ///< ms, 1 to 60,000
        adsr_curve curve     = adsr_curve::analog;
        double     threshold = 0.005; ///< the gate opens above it, 0 to 1
        double     velocity  = 0.0;   ///< how much the gate's amplitude scales the peak, 0 to 1
    };


    /// The envelope's numbers at one rate, in S.
    template <typename S>
    struct adsr_design {
        static constexpr double attack_target = 1.4;    ///< the CEM 3310's charge, over its peak
        static constexpr double floor_db      = -120.0; ///< TTAdsr's floor
        static constexpr double end_level     = 1e-6;   ///< the analog release ends below it

        S           attack_coeff;    ///< the analog attack's RC step
        S           decay_coeff;     ///< the analog decay's
        S           release_coeff;   ///< the analog release's
        S           attack_step;     ///< TTAdsr's attack, a frame, in amplitude
        S           decay_step;      ///< its decay
        S           release_step;    ///< its release
        S           attack_step_db;  ///< TTAdsr's attack, a frame, in dB
        S           decay_step_db;   ///< its decay
        S           release_step_db; ///< its release
        S           sustain_amp;     ///< the sustain, a level
        S           threshold;       ///< where a gate opens
        S           velocity;        ///< the sensitivity
        adsr_curve  curve;           ///< which curve runs
        std::size_t tail;            ///< frames to exactly 0 from the largest level, in any curve

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite and
        /// `out_of_range` where the rate is not above 0. Times, threshold and sensitivity are held
        /// to their ranges.
        static catenae::expected<adsr_design, catenae::status> make(const adsr_spec& spec, double rate) noexcept;
    };


    /// tap.adsr~'s envelope over `Ch` channels, each its own gate and envelope.
    template <typename S, std::size_t Ch>
    class adsr_stage : public catenae::one_to_one {
      public:
        using input_port                                  = catenae::port<S, Ch>;  ///< the gates
        using output_port                                 = catenae::port<S, Ch>;  ///< the envelopes
        using workspace                                   = catenae::no_workspace; ///< nothing
        using sample_type                                 = S;                     ///< its type
        using design_type                                 = adsr_design<S>;        ///< what it runs
        using spec_type                                   = adsr_spec;             ///< what a design is made from
        static constexpr bool           is_in_place       = true;
        static constexpr bool           has_exact_latency = true; ///< a gate's frame is the envelope's first
        static constexpr catenae::ratio exact_latency{0, 1};      ///< none

        /// Where an envelope is.
        enum class phase : int { inactive, attack, decay, sustain, release };

        /// One channel's memory.
        struct channel {
            S     output;    ///< the envelope
            S     output_db; ///< the same in dB, which the dB curves step
            S     amp;       ///< the gate's amplitude, the velocity
            S     target;    ///< in `float`, the level the analog decay falls to
            S     gap;       ///< and its distance from it
            phase at;        ///< where it is
        };

        /// The stage's memory.
        struct state {
            std::array<channel, Ch> ch; ///< each channel's
        };

        /// An envelope of `design`.
        explicit adsr_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The envelope of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<adsr_stage, catenae::status> make(const adsr_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return adsr_stage(*design);
        }

        /// The design it runs.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next frame.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// Silent and idle, as TapTools' `clear()`.
        void reset(state& st) const noexcept {
            for (channel& c : st.ch) {
                c = channel{S(0), S(design_type::floor_db), S(1), S(0), S(0), phase::inactive};
            }
        }

        /// None.
        static constexpr catenae::stage_latency latency() noexcept {
            return {0.0f, 0.0f};
        }

        /// The frames a closed gate takes to bring the largest level to exactly 0.
        std::size_t tail_frames() const noexcept {
            return m_design.tail;
        }

        /// The same: the release ends at exactly 0.
        std::size_t practical_tail_frames() const noexcept {
            return m_design.tail;
        }

        /// None.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The envelopes of the gates in `in`, into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            for (std::size_t n = 0; n < frames; ++n) {
                for (std::size_t c = 0; c < Ch; ++c) {
                    out[n * Ch + c] = tick(st.ch[c], in[n * Ch + c]);
                }
            }
            return frames;
        }

      private:
        static constexpr bool k_float = std::is_same<S, float>::value;

        S tick(channel& c, S gate) const noexcept {
            if (gate > m_design.threshold) {
                if (c.at == phase::inactive || c.at == phase::release) {
                    c.at  = phase::attack;
                    c.amp = std::max(S(0), gate);
                }
                else if (c.at == phase::attack) {
                    c.amp = std::max(c.amp, gate);
                }
            }
            else if (c.at != phase::inactive && c.at != phase::release) {
                c.at = phase::release;
            }
            switch (m_design.curve) {
            case adsr_curve::analog:
                analog(c);
                break;
            case adsr_curve::linear:
                linear(c);
                break;
            case adsr_curve::exponential:
                exponential(c);
                break;
            case adsr_curve::hybrid:
            default:
                hybrid(c);
                break;
            }
            return c.output;
        }

        static S db_to_amp(S db) noexcept {
            if constexpr (k_float) {
                return std::exp2(db * S(0.16609640474436813)); // log2(10) / 20
            }
            else {
                return std::pow(S(10), db * S(0.05));
            }
        }

        static S amp_to_db(S amp) noexcept {
            return (amp <= S(0)) ? S(design_type::floor_db) : S(20) * std::log10(amp);
        }

        void analog(channel& c) const noexcept {
            const S sc = std::max(S(0), S(1) + m_design.velocity * (c.amp - S(1)));
            switch (c.at) {
            case phase::attack:
                c.output += m_design.attack_coeff * (S(design_type::attack_target) * sc - c.output);
                if (c.output >= sc) {
                    c.output = sc;
                    c.at     = phase::decay;
                }
                break;
            case phase::decay:
            case phase::sustain:
                if constexpr (k_float) {
                    // The distance to the sustain, decayed: a sum at the level stalls where a
                    // step is under half its last bit. Rebased where the target or the level
                    // moved by anything but this.
                    const S target = m_design.sustain_amp * sc;
                    if (target != c.target || c.output != target + c.gap) {
                        c.target = target;
                        c.gap    = c.output - target;
                    }
                    c.gap -= m_design.decay_coeff * c.gap;
                    c.output = target + c.gap;
                }
                else {
                    c.output += m_design.decay_coeff * (m_design.sustain_amp * sc - c.output);
                }
                break;
            case phase::release:
                c.output += m_design.release_coeff * (S(0) - c.output);
                if (c.output < S(design_type::end_level)) {
                    c.output = S(0);
                    c.at     = phase::inactive;
                }
                break;
            case phase::inactive:
            default:
                break;
            }
        }

        void linear(channel& c) const noexcept {
            switch (c.at) {
            case phase::attack:
                c.output += m_design.attack_step;
                if (c.output >= S(1)) {
                    c.output = S(1);
                    c.at     = phase::decay;
                }
                break;
            case phase::decay:
                c.output -= m_design.decay_step;
                if (c.output <= m_design.sustain_amp) {
                    c.at     = phase::sustain;
                    c.output = m_design.sustain_amp;
                }
                break;
            case phase::release:
                c.output -= m_design.release_step;
                if (c.output <= S(0)) {
                    c.at     = phase::inactive;
                    c.output = S(0);
                }
                break;
            case phase::sustain:
            case phase::inactive:
            default:
                break;
            }
        }

        // The decay and the release in dB, which the exponential and the hybrid curves share.
        void decay_and_release_db(channel& c) const noexcept {
            switch (c.at) {
            case phase::decay:
                c.output_db -= m_design.decay_step_db;
                c.output = db_to_amp(c.output_db);
                if (c.output <= m_design.sustain_amp) {
                    c.at     = phase::sustain;
                    c.output = m_design.sustain_amp;
                }
                break;
            case phase::release:
                c.output_db -= m_design.release_step_db;
                if (c.output_db <= S(design_type::floor_db)) {
                    c.at     = phase::inactive;
                    c.output = S(0);
                }
                else {
                    c.output = db_to_amp(c.output_db);
                }
                break;
            default:
                break;
            }
        }

        void exponential(channel& c) const noexcept {
            if (c.at == phase::attack) {
                c.output_db += m_design.attack_step_db;
                if (c.output_db >= S(0)) {
                    c.at     = phase::decay;
                    c.output = S(1);
                }
                else {
                    c.output = db_to_amp(c.output_db);
                }
                return;
            }
            decay_and_release_db(c);
        }

        void hybrid(channel& c) const noexcept {
            if (c.at == phase::attack) {
                c.output += m_design.attack_step;
                if (c.output >= S(1)) {
                    c.output    = S(1);
                    c.output_db = S(0);
                    c.at        = phase::decay;
                }
                else {
                    c.output_db = amp_to_db(c.output);
                }
                return;
            }
            decay_and_release_db(c);
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<adsr_design<S>, catenae::status> adsr_design<S>::make(const adsr_spec& spec,
                                                                            double           rate) noexcept {
        const double numbers[] = {spec.attack,    spec.decay,    spec.sustain, spec.release,
                                  spec.threshold, spec.velocity, rate};
        for (const double x : numbers) {
            if (!std::isfinite(x)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const double attack_ms  = std::clamp(spec.attack, 1.0, 60000.0);
        const double decay_ms   = std::clamp(spec.decay, 1.0, 60000.0);
        const double release_ms = std::clamp(spec.release, 1.0, 60000.0);

        // TapTools' update_coeffs(), expression for expression.
        const double attack_samples  = std::max(1.0, attack_ms * 0.001 * rate);
        const double decay_samples   = std::max(1.0, decay_ms * 0.001 * rate);
        const double release_samples = std::max(1.0, release_ms * 0.001 * rate);
        const double attack_tau      = attack_samples / std::log(attack_target / (attack_target - 1.0));
        const double settle_logs     = -std::log(1.0 - 0.95);
        const double attack_coeff    = 1.0 - std::exp(-1.0 / attack_tau);
        const double decay_coeff     = 1.0 - std::exp(-settle_logs / decay_samples);
        const double release_coeff   = 1.0 - std::exp(-settle_logs / release_samples);
        const double sustain_amp     = std::pow(10.0, spec.sustain * 0.05);

        adsr_design d{};
        d.attack_coeff    = static_cast<S>(attack_coeff);
        d.decay_coeff     = static_cast<S>(decay_coeff);
        d.release_coeff   = static_cast<S>(release_coeff);
        d.attack_step     = static_cast<S>(1.0 / attack_samples);
        d.decay_step      = static_cast<S>(1.0 / decay_samples);
        d.release_step    = static_cast<S>(1.0 / release_samples);
        d.attack_step_db  = static_cast<S>(-(floor_db / attack_samples));
        d.decay_step_db   = static_cast<S>(-(floor_db / decay_samples));
        d.release_step_db = static_cast<S>(-(floor_db / release_samples));
        d.sustain_amp     = static_cast<S>(sustain_amp);
        d.threshold       = static_cast<S>(std::clamp(spec.threshold, 0.0, 1.0));
        d.velocity        = static_cast<S>(std::clamp(spec.velocity, 0.0, 1.0));
        d.curve           = spec.curve;

        // The release from the largest level a gate of up to 2 leaves, in each curve, the largest
        // of the four: a curve changed during a release finishes it under the new one.
        const double top      = 2.0 * std::max(1.0, sustain_amp);
        const double analog   = std::ceil(std::log(end_level / top) / std::log(1.0 - release_coeff));
        const double straight = std::ceil(top / (1.0 / release_samples));
        const double in_db =
            std::ceil((std::max(0.0, 20.0 * std::log10(top)) - floor_db) / -(floor_db / release_samples));
        d.tail = static_cast<std::size_t>(std::max({analog, straight, in_db})) + 2;
        return d;
    }


    /// tap.adsr~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using adsr = host<adsr_stage<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::adsr_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_ADSR_H
