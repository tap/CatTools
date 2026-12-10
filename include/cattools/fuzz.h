/// @file fuzz.h
/// @brief `cattools::fuzz_stage`: tap.fuzz~'s two-stage, tone-stacked distortion, a stage.
///
/// tap.fuzz~'s pedal, carried from TapTools' `fuzz.h` at a2b2260: the class of the early-90s
/// British two-stage distortion, by the simplified cascade of Yeh, Abel and Smith ("Simplified,
/// Physically-Informed Models of Distortion and Overdrive Guitar Effects Pedals", DAFx-07):
/// conditioning high-pass, gain, a memoryless curve, equalising low-pass, twice. The curve is
/// tanh(k x) / tanh(k), its knee k soft in the first stage (1.6, the op-amp's, with the gain and
/// a bias for even harmonics, taken out again at its output) and set by `edge` in the second (2 to
/// 12, the shunt diodes', toward a corner). The pair runs at 1, 2, 4 or 8 times the rate by
/// doublings, each between catenae's order-8 Butterworth low-passes at 0.225 of its own rate
/// (`support/oversampling.h`: TapTools measured a single step by the factor to alias more as the
/// factor rose). Around it: a DC blocker (R = 0.9997), a low shelf at 180 Hz and a high shelf at
/// 2.6 kHz of +-12 dB, a mid scoop at 620 Hz of up to 14 dB set by `contrast` (the cookbook's,
/// `support/eq.h`), and the level. The voicing constants are TapTools', chosen by design; they
/// claim no unit, as there.
///
/// The design holds the numbers a frame reads, which a change ramps over the smoothing time
/// (`support/ramp.h`), and the three sections, which catenae's `ramped_biquad` ramps over the same
/// time. TapTools ramps the seven controls and computes those every frame: a ramp's path differs
/// here and its ends are the same. A change of factor clears the pedal, as there. In `double` every
/// expression is TapTools' but the sections' coefficients, which catenae's cookbook computes by
/// expressions of its own, a rounding apart; in `float` they run in `float`. On the audio path a frame calls `tanh`
/// twice at each step of the factor, and nothing else of the maths library. The curve is static: the real limiter's
/// pole moving with its voltage is the paper's simplification, kept; hard `edge` settings alias, so raise the factor
/// first.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Spec       | gain, edge, asymmetry, contrast 0 to 1; bass, treble -1 to 1; level -24 to 24 dB;      |
/// |            | factor 1, 2, 4 or 8; smoothing ms                                                     |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the low-passes' and the sections' delay at low frequencies                 |
/// | Tail       | the stages' one-poles, the DC blocker and the sections to 1e-15, with the low-passes'  |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`; what the |
/// |            | cookbook refuses, at a rate whose Nyquist is below 2.6 kHz                            |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_FUZZ_H
#define CATTOOLS_FUZZ_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/eq.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"

namespace cattools {

    /// tap.fuzz~'s attributes, in its units, at its defaults.
    struct fuzz_spec {
        double gain       = 0.5;  ///< the first stage's drive, 0 (-12 dB) to 1 (36 dB)
        double edge       = 0.5;  ///< the second stage's knee, 0 (soft) to 1 (near a corner)
        double asymmetry  = 0.0;  ///< 0 (odd harmonics alone) to 1
        double bass       = 0.0;  ///< -1 to 1, the low shelf's +-12 dB
        double treble     = 0.0;  ///< -1 to 1, the high shelf's +-12 dB
        double contrast   = 0.35; ///< 0 (flat) to 1 (the full 14 dB scoop)
        double level      = 0.0;  ///< output, dB: -24 to 24
        int    oversample = 4;    ///< 1, 2, 4 or 8
        double smooth     = 20.0; ///< ms a change takes, 0 and above
    };


    /// The fuzz's numbers at one rate, in S.
    template <typename S>
    struct fuzz_design {
        /// The numbers a frame reads, which a change ramps.
        enum number : std::size_t {
            drive,      ///< into the first stage
            bias,       ///< inside its curve
            offset,     ///< its curve at the bias, taken out
            knee2,      ///< the second stage's knee
            tanh_knee2, ///< and its curve's scale, tanh of it
            level,      ///< the output, after the sections
            count
        };

        std::array<S, count>    numbers;     ///< what a change ramps
        S                       a_hp1;       ///< the first stage's high-pass at the factor's rate
        S                       a_lp1;       ///< and its low-pass
        S                       a_hp2;       ///< the second's
        S                       a_lp2;       ///< and its low-pass
        S                       tanh_knee1;  ///< the first stage's curve's scale
        eq_setting<S>           low;         ///< the bass
        eq_setting<S>           mid;         ///< the contrast
        eq_setting<S>           high;        ///< the treble
        cascade_oversampling<S> oversampler; ///< the factor and its doublings
        std::uint32_t           ramp_frames; ///< frames a change of the numbers takes

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
        /// `out_of_range` where the rate is not above 0, or the cookbook's status. Values are held
        /// to their ranges.
        static catenae::expected<fuzz_design, catenae::status> make(const fuzz_spec& spec, double rate) noexcept;
    };


    /// tap.fuzz~'s pedal over `Ch` interleaved channels.
    template <typename S, std::size_t Ch>
    class fuzz_stage : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the input
        using output_port                       = catenae::port<S, Ch>;  ///< the fuzz
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = fuzz_design<S>;        ///< what it runs
        using spec_type                         = fuzz_spec;             ///< what a design is made from
        using section_type                      = eq_section<S, Ch>;     ///< a tone section
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< its filters delay each frequency their own way

        /// One channel's memory.
        struct channel {
            S                hp1;   ///< the first stage's high-pass's low-pass
            S                lp1;   ///< its low-pass
            S                hp2;   ///< the second's
            S                lp2;   ///< and its low-pass
            S                dc_x1; ///< the DC blocker's last input
            S                dc_y1; ///< and output
            cascade_state<S> os;    ///< the doublings' low-passes
        };

        /// The stage's memory.
        struct state {
            coefficient_ramp<S, design_type::count> ramp;   ///< the numbers it runs
            typename section_type::state            low;    ///< the bass's
            typename section_type::state            mid;    ///< the contrast's
            typename section_type::state            high;   ///< the treble's
            coefficient_ramp<S, 1>                  level;  ///< the output, after the sections
            std::array<channel, Ch>                 ch;     ///< each channel's
            int                                     factor; ///< the factor it runs at
        };

        /// A fuzz of `design`.
        explicit fuzz_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The fuzz of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<fuzz_stage, catenae::status> make(const fuzz_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return fuzz_stage(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: ramped to, or the pedal cleared where its factor
        /// differs.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest at the design.
        void reset(state& st) const noexcept {
            st        = state{};
            st.factor = m_design.oversampler.factor();
            st.ramp.snap(m_design.numbers);
            st.level.snap({m_design.numbers[design_type::level]});
            section(m_design.low).reset(st.low);
            section(m_design.mid).reset(st.mid);
            section(m_design.high).reset(st.high);
        }

        /// The low-passes' and the sections' delay at low frequencies, in frames.
        catenae::stage_latency latency() const noexcept {
            catenae::stage_latency l{0.0f, 0.0f};
            for (const eq_setting<S>* e : {&m_design.low, &m_design.mid, &m_design.high}) {
                l.nominal += section(*e).latency().nominal;
                l.deviation += section(*e).latency().deviation;
            }
            // Each doubling's two low-passes, at its own rate.
            const auto one  = m_design.oversampler.filter().latency();
            float      rate = 1.0f;
            for (int i = 0; i < m_design.oversampler.doublings(); ++i) {
                rate *= 2.0f;
                l.nominal += 2.0f * one.nominal / rate;
                l.deviation += 2.0f * one.deviation / rate;
            }
            return l;
        }

        /// The frames until the stages, the DC blocker, the low-passes and the sections have let go
        /// of their input.
        std::size_t tail_frames() const noexcept {
            return frames_to(1e-15) + section(m_design.low).tail_frames() + section(m_design.mid).tail_frames()
                   + section(m_design.high).tail_frames();
        }

        /// The same to a millionth.
        std::size_t practical_tail_frames() const noexcept {
            return frames_to(1e-6) + section(m_design.low).practical_tail_frames()
                   + section(m_design.mid).practical_tail_frames() + section(m_design.high).practical_tail_frames();
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The fuzz over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            if (st.factor != m_design.oversampler.factor()) {
                reset(st);
            }
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
            constexpr S k_dc_r = S(0.9997);
            for (std::size_t n = 0; n < frames; ++n) {
                st.ramp.tick();
                const auto& v = st.ramp.current;
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel& ch = st.ch[c];
                    const S  y  = m_design.oversampler.run(ch.os, in[n * Ch + c], [&](S x) { return core(ch, v, x); });
                    const S  d  = y - ch.dc_x1 + k_dc_r * ch.dc_y1;
                    ch.dc_x1    = y;
                    ch.dc_y1    = anti_denormal(d);
                    out[n * Ch + c] = ch.dc_y1;
                }
            }
            catenae::no_workspace  none{};
            const catenae::span<S> block = out.first(frames * Ch);
            static_cast<void>(section(m_design.low).run(st.low, none, catenae::span<const S>(block), block));
            static_cast<void>(section(m_design.mid).run(st.mid, none, catenae::span<const S>(block), block));
            static_cast<void>(section(m_design.high).run(st.high, none, catenae::span<const S>(block), block));
            // The level rides the same ramp as the numbers, ticked again over the block.
            coefficient_ramp<S, 1> level = st.level;
            level.follow({m_design.numbers[design_type::level]}, m_design.ramp_frames);
            for (std::size_t n = 0; n < frames; ++n) {
                level.tick();
                for (std::size_t c = 0; c < Ch; ++c) {
                    out[n * Ch + c] *= level.current[0];
                }
            }
            st.level = level;
            return frames;
        }

      private:
        static S anti_denormal(S x) noexcept {
            return std::abs(x) < S(1e-15) ? S(0) : x;
        }

        // The two stages at the factor's rate: high-pass, gain, curve, low-pass, twice.
        S core(channel& ch, const std::array<S, design_type::count>& v, S x) const noexcept {
            constexpr S k_knee1 = S(1.6);
            ch.hp1 += m_design.a_hp1 * (x - ch.hp1);
            const S u = (x - ch.hp1) * v[design_type::drive];
            const S y = std::tanh(k_knee1 * (u + v[design_type::bias])) / m_design.tanh_knee1 - v[design_type::offset];
            ch.lp1 += m_design.a_lp1 * (y - ch.lp1);
            const S a = ch.lp1;
            ch.hp2 += m_design.a_hp2 * (a - ch.hp2);
            const S u2 = (a - ch.hp2) * S(0.5);
            const S y2 = std::tanh(v[design_type::knee2] * (u2 + S(0))) / v[design_type::tanh_knee2] - S(0);
            ch.lp2 += m_design.a_lp2 * (y2 - ch.lp2);
            return ch.lp2;
        }

        static double one_pole_frames(double keep, double floor) noexcept {
            return keep > 0.0 && keep < 1.0 ? std::ceil(std::log(floor) / std::log(keep)) : 0.0;
        }

        std::size_t frames_to(double floor) const noexcept {
            const double f      = static_cast<double>(m_design.oversampler.factor());
            double       frames = one_pole_frames(0.9997, floor);
            for (const S a : {m_design.a_hp1, m_design.a_lp1, m_design.a_hp2, m_design.a_lp2}) {
                frames += std::ceil(one_pole_frames(1.0 - static_cast<double>(a), floor) / f);
            }
            const double os = static_cast<double>(m_design.oversampler.filter().tail_frames());
            double       at = 1.0;
            for (int i = 0; i < m_design.oversampler.doublings(); ++i) {
                at *= 2.0;
                frames += 2.0 * std::ceil(os / at);
            }
            return static_cast<std::size_t>(frames) + 1;
        }

        // A tone section of `setting`: its configuration is its design, so it is made where it runs
        // and the stage holds the design once.
        static section_type section(const eq_setting<S>& setting) noexcept {
            return section_type(setting.get().filter, setting.get().ramp_frames);
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<fuzz_design<S>, catenae::status> fuzz_design<S>::make(const fuzz_spec& spec,
                                                                            double           rate) noexcept {
        if (!(std::isfinite(spec.gain) && std::isfinite(spec.edge) && std::isfinite(spec.asymmetry)
              && std::isfinite(spec.bass) && std::isfinite(spec.treble) && std::isfinite(spec.contrast)
              && std::isfinite(spec.level) && std::isfinite(spec.smooth) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi_s = 3.14159265358979323846;
        const double     g    = std::clamp(spec.gain, 0.0, 1.0);
        const double     e    = std::clamp(spec.edge, 0.0, 1.0);
        const double     asym = std::clamp(spec.asymmetry, 0.0, 1.0);

        fuzz_design d{};
        d.oversampler    = cascade_oversampling<S>::make(spec.oversample);
        d.ramp_frames    = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        const double osr = rate * static_cast<double>(d.oversampler.factor());
        const auto   a   = [osr](double hz) { return static_cast<S>(1.0 - std::exp(-2.0 * pi_s * hz / osr)); };
        d.a_hp1          = a(90.0);
        d.a_lp1          = a(7500.0);
        d.a_hp2          = a(150.0);
        d.a_lp2          = a(5200.0);
        d.tanh_knee1     = static_cast<S>(std::tanh(1.6));

        const double b        = asym * 0.7;
        const double k2       = 2.0 + e * (12.0 - 2.0);
        d.numbers[drive]      = static_cast<S>(std::pow(10.0, (-12.0 + g * (36.0 - -12.0)) / 20.0));
        d.numbers[bias]       = static_cast<S>(b);
        d.numbers[offset]     = static_cast<S>(std::tanh(1.6 * b) / std::tanh(1.6));
        d.numbers[knee2]      = static_cast<S>(k2);
        d.numbers[tanh_knee2] = static_cast<S>(std::tanh(k2));
        d.numbers[level]      = static_cast<S>(std::pow(10.0, std::clamp(spec.level, -24.0, 24.0) / 20.0));

        const double shelf_q = 1.0 / std::sqrt(2.0);
        const auto   low_eq  = eq_design<S>(catenae::biquad_response::low_shelf, 180.0, shelf_q,
                                            std::clamp(spec.bass, -1.0, 1.0) * 12.0, rate, d.ramp_frames);
        const auto   mid_eq  = eq_design<S>(catenae::biquad_response::peaking, 620.0, 0.85,
                                            -std::clamp(spec.contrast, 0.0, 1.0) * 14.0, rate, d.ramp_frames);
        const auto   high_eq = eq_design<S>(catenae::biquad_response::high_shelf, 2600.0, shelf_q,
                                            std::clamp(spec.treble, -1.0, 1.0) * 12.0, rate, d.ramp_frames);
        for (const auto* eq : {&low_eq, &mid_eq, &high_eq}) {
            if (!*eq) {
                return catenae::unexpected<catenae::status>(eq->error());
            }
        }
        d.low  = *low_eq;
        d.mid  = *mid_eq;
        d.high = *high_eq;
        return d;
    }


    /// tap.fuzz~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using fuzz = host<fuzz_stage<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::fuzz_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_FUZZ_H
