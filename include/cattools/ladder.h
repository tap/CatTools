/// @file ladder.h
/// @brief `cattools::ladder_filter`: tap.ladder~'s transistor ladder, a stage of its own.
///
/// tap.ladder~'s filter, carried from TapTools' `ladder.h` at a2b2260: four trapezoidal one-pole
/// stages, g = tan(pi fc / fs) and G = g / (1 + g) (Zavalishin, "The Art of VA Filter Design",
/// 2012), each behind a tanh, in a loop of gain k = 4 resonance, which oscillates at the tuned
/// frequency from a resonance of 1 and is bounded by the tanh stages (Huovilainen, "Non-linear
/// digital implementation of the Moog ladder filter", DAFx-04). The loop is solved without a
/// delay: the fast solver predicts its output by the linear closed form and runs one pass through
/// the tanh stages; the exact one iterates Newton's method on the nonlinear loop, from that
/// prediction, to convergence. A bias in every tanh (`asym`) stands for the transistors' mismatch
/// and adds even harmonics; `drive` is the gain into the nonlinearity and `comp` the passband's
/// compensation, 1 + comp k. Six responses are mixed from the input to the loop and the four
/// stages' outputs, as the Oberheim Xpander mixes its poles. The core runs at 1, 2 or 4 times the
/// rate between order-4 Butterworth low-passes, catenae's (`support/oversampling.h`).
///
/// The design holds the core's six numbers (G, k, the gains in and out, the bias and its tanh);
/// the stage follows them, linearly over the smoothing time (`support/ramp.h`): TapTools ramps
/// the frequency in Hz and the levels in dB and computes the numbers every frame, so a ramp's
/// path differs here and its ends are the same filter. A change of response or solver applies at
/// once, as there; a change of factor clears the core and the low-passes, as there, and jumps to
/// the new numbers. In `double` every expression is TapTools', in its order. In `float` the same
/// expressions run in `float`, and the exact solver's difference quotient takes a step of 3e-4
/// and stops below 1e-6, where `double`'s are 1e-7 and 1e-12; on the audio path the stage calls
/// `tanh` (four or five a pass) and nothing else of the maths library.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Spec       | response, factor, solver; gain dB; frequency 10 Hz to 20 kHz; resonance 0 to 1.1;     |
/// |            | drive -24 to 24 dB; comp, asym 0 to 1; smoothing ms                                   |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the two low-passes' delay at low frequencies, at the factor's rate         |
/// | Tail       | endless: from a resonance of 1 it oscillates on (`endless_tail`)                      |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the preset slots and their morph, and a cutoff at signal rate                        |
///
/// Not ported: TapTools' sixteen preset slots and the morph between them, which are the host's
/// (a spec is the slot, and a host that sets one with a smoothing time morphs to it), and the
/// cutoff at signal rate, which waits on catenae's control input (its trial's T2).
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_LADDER_H
#define CATTOOLS_LADDER_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

namespace cattools {

    /// The ladder's responses, its poles mixed.
    enum class ladder_mode : std::uint8_t { lp24, lp12, bp12, bp24, hp12, hp24 };

    /// How the ladder's loop is solved.
    enum class ladder_solver : std::uint8_t {
        fast, ///< the linear prediction and one pass through the tanh stages
        exact ///< Newton's method on the nonlinear loop
    };


    /// tap.ladder~'s attributes, in its units, at its defaults.
    struct ladder_spec {
        ladder_mode   mode       = ladder_mode::lp24;   ///< the response
        int           oversample = 2;                   ///< 1, 2 or 4
        ladder_solver solver     = ladder_solver::fast; ///< the loop's solver
        double        gain       = 0.0;                 ///< output gain, dB
        double        frequency  = 1000.0;              ///< cutoff, Hz: 10 to 20,000
        double        resonance  = 0.0;                 ///< 0 to 1.1; 1 is the edge of oscillation
        double        drive      = 0.0;                 ///< gain into the nonlinearity, dB: -24 to 24
        double        comp       = 0.0;                 ///< passband compensation, 0 to 1
        double        asym       = 0.0;                 ///< the tanh stages' bias, 0 to 1
        double        smooth     = 20.0;                ///< ms a change takes, 0 and above
    };


    /// The ladder's numbers at one rate, in S.
    template <typename S>
    struct ladder_design {
        /// The numbers the core runs, which a change ramps.
        enum number : std::size_t { g_cap, k, in_gain, out_gain, bias, bias_tanh, count };

        std::array<S, count> numbers;     ///< the core's
        ladder_mode          mode;        ///< the response
        ladder_solver        solver;      ///< the loop's solver
        oversampling<S>      oversampler; ///< the factor and its low-passes
        std::uint32_t        ramp_frames; ///< frames a change of the numbers takes

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
        /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
        static catenae::expected<ladder_design, catenae::status> make(const ladder_spec& spec, double rate) noexcept;
    };


    /// tap.ladder~'s transistor ladder over `Ch` interleaved channels.
    template <typename S, std::size_t Ch>
    class ladder_filter : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the input
        using output_port                       = catenae::port<S, Ch>;  ///< the filter
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = ladder_design<S>;      ///< what it runs
        using spec_type                         = ladder_spec;           ///< what a design is made from
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< a recursion delays each frequency its own way

        /// One channel's memory.
        struct channel {
            std::array<S, 4>      s;  ///< the four integrators
            oversampling_state<S> os; ///< the low-passes'
        };

        /// The stage's memory.
        struct state {
            coefficient_ramp<S, design_type::count> ramp;   ///< the numbers it runs
            std::array<channel, Ch>                 ch;     ///< each channel's
            int                                     factor; ///< the factor it runs at
        };

        /// A ladder of `design`.
        explicit ladder_filter(const design_type& design) noexcept
        : m_design(design) {}

        /// The ladder of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<ladder_filter, catenae::status> make(const ladder_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return ladder_filter(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: ramped to, or jumped to where its factor differs.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest at the design's numbers.
        void reset(state& st) const noexcept {
            st        = state{};
            st.factor = m_design.oversampler.factor();
            st.ramp.snap(m_design.numbers);
        }

        /// The low-passes' delay at low frequencies, in frames.
        catenae::stage_latency latency() const noexcept {
            const int f = m_design.oversampler.factor();
            if (f == 1) {
                return {0.0f, 0.0f};
            }
            const auto one = m_design.oversampler.filter().latency();
            return {2.0f * one.nominal / static_cast<float>(f), 2.0f * one.deviation / static_cast<float>(f)};
        }

        /// Endless: it can oscillate.
        std::size_t tail_frames() const noexcept {
            return endless_tail;
        }

        /// Endless: it can oscillate.
        std::size_t practical_tail_frames() const noexcept {
            return endless_tail;
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The ladder over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            follow(st);
            for (std::size_t n = 0; n < frames; ++n) {
                st.ramp.tick();
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel&    ch = st.ch[c];
                    const auto& v  = st.ramp.current;
                    const S y = m_design.oversampler.run(ch.os, in[n * Ch + c], [&](S x) { return core(ch, v, x); });
                    out[n * Ch + c] = y * v[design_type::out_gain];
                }
            }
            return frames;
        }

      private:
        static constexpr S k_eps   = sizeof(S) >= 8 ? S(1e-7) : S(3e-4);
        static constexpr S k_close = sizeof(S) >= 8 ? S(1e-12) : S(1e-6);
        static constexpr S k_flat  = sizeof(S) >= 8 ? S(1e-9) : S(1e-6);

        void follow(state& st) const noexcept {
            if (st.factor != m_design.oversampler.factor()) {
                st.ch     = {};
                st.factor = m_design.oversampler.factor();
                st.ramp.snap(m_design.numbers);
                return;
            }
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
        }

        static S anti_denormal(S x) noexcept {
            return std::abs(x) < S(1e-15) ? S(0) : x;
        }

        static S sat(const std::array<S, design_type::count>& v, S x) noexcept {
            return std::tanh(x + v[design_type::bias]) - v[design_type::bias_tanh];
        }

        static S tpt(S& s, S x, S g) noexcept {
            const S v = (x - s) * g;
            const S y = v + s;
            s         = anti_denormal(y + v);
            return y;
        }

        static S predict_linear(const channel& ch, const std::array<S, design_type::count>& v, S l) noexcept {
            const S g  = v[design_type::g_cap];
            const S g2 = g * g;
            const S b  = S(1) - g;
            const S s  = g2 * g * b * ch.s[0] + g2 * b * ch.s[1] + g * b * ch.s[2] + b * ch.s[3];
            return (g2 * g2 * l + s) / (S(1) + v[design_type::k] * g2 * g2);
        }

        static S y4_trial(const channel& ch, const std::array<S, design_type::count>& v, S l, S guess) noexcept {
            const S g  = v[design_type::g_cap];
            const S b  = S(1) - g;
            const S u  = sat(v, l - v[design_type::k] * guess);
            const S y1 = g * u + b * ch.s[0];
            const S y2 = g * sat(v, y1) + b * ch.s[1];
            const S y3 = g * sat(v, y2) + b * ch.s[2];
            return g * sat(v, y3) + b * ch.s[3];
        }

        static S solve_exact(const channel& ch, const std::array<S, design_type::count>& v, S l) noexcept {
            const S seed = predict_linear(ch, v, l);
            S       g    = std::clamp(seed, S(-3), S(3));
            for (int it = 0; it < 12; ++it) {
                const S f = y4_trial(ch, v, l, g) - g;
                if (std::abs(f) < k_close) {
                    break;
                }
                const S d_f = ((y4_trial(ch, v, l, g + k_eps) - (g + k_eps)) - f) / k_eps;
                if (std::abs(d_f) < k_flat) {
                    return seed;
                }
                g = std::clamp(g - f / d_f, S(-3), S(3));
            }
            return g;
        }

        S core(channel& ch, const std::array<S, design_type::count>& v, S x) const noexcept {
            const S g      = v[design_type::g_cap];
            const S l      = v[design_type::in_gain] * x;
            const S y4_est = m_design.solver == ladder_solver::exact ? solve_exact(ch, v, l) : predict_linear(ch, v, l);
            const S t0     = sat(v, l - v[design_type::k] * y4_est);
            const S y1     = tpt(ch.s[0], t0, g);
            const S y2     = tpt(ch.s[1], sat(v, y1), g);
            const S y3     = tpt(ch.s[2], sat(v, y2), g);
            const S y4     = tpt(ch.s[3], sat(v, y3), g);
            // The Xpander's pole mixes over [t0, y1, y2, y3, y4].
            static constexpr S k_mix[6][5] = {
                {S(0), S(0), S(0), S(0), S(1)},   // lp24
                {S(0), S(0), S(1), S(0), S(0)},   // lp12
                {S(0), S(2), S(-2), S(0), S(0)},  // bp12
                {S(0), S(0), S(4), S(-8), S(4)},  // bp24
                {S(1), S(-2), S(1), S(0), S(0)},  // hp12
                {S(1), S(-4), S(6), S(-4), S(1)}, // hp24
            };
            const S* m = k_mix[static_cast<std::size_t>(m_design.mode)];
            return m[0] * t0 + m[1] * y1 + m[2] * y2 + m[3] * y3 + m[4] * y4;
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<ladder_design<S>, catenae::status> ladder_design<S>::make(const ladder_spec& spec,
                                                                                double             rate) noexcept {
        if (!(std::isfinite(spec.gain) && std::isfinite(spec.frequency) && std::isfinite(spec.resonance)
              && std::isfinite(spec.drive) && std::isfinite(spec.comp) && std::isfinite(spec.asym)
              && std::isfinite(spec.smooth) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr S   pi_s = S(3.14159265358979323846);
        ladder_design d{};
        d.mode               = spec.mode <= ladder_mode::hp24 ? spec.mode : ladder_mode::lp24;
        d.solver             = spec.solver == ladder_solver::exact ? ladder_solver::exact : ladder_solver::fast;
        d.oversampler        = oversampling<S>::make(spec.oversample);
        d.ramp_frames        = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        const S frequency    = static_cast<S>(std::clamp(spec.frequency, 10.0, 20000.0));
        const S resonance    = static_cast<S>(std::clamp(spec.resonance, 0.0, 1.1));
        const S drive        = static_cast<S>(std::clamp(spec.drive, -24.0, 24.0));
        const S comp         = static_cast<S>(std::clamp(spec.comp, 0.0, 1.0));
        const S asym         = static_cast<S>(std::clamp(spec.asym, 0.0, 1.0));
        const S fs_os        = static_cast<S>(rate) * static_cast<S>(d.oversampler.factor());
        const S fc           = std::min(frequency, S(0.49) * fs_os);
        const S g            = std::tan(pi_s * fc / fs_os);
        d.numbers[g_cap]     = g / (S(1) + g);
        d.numbers[k]         = S(4) * resonance;
        d.numbers[in_gain]   = std::pow(S(10), drive * S(0.05)) * (S(1) + comp * d.numbers[k]);
        d.numbers[out_gain]  = std::pow(S(10), static_cast<S>(spec.gain) * S(0.05));
        d.numbers[bias]      = S(0.3) * asym;
        d.numbers[bias_tanh] = std::tanh(d.numbers[bias]);
        return d;
    }


    /// tap.ladder~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using ladder = host<ladder_filter<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::ladder_filter<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_LADDER_H
