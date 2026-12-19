/// @file diode.h
/// @brief `cattools::diode_filter`: tap.diode~'s diode ladder, the TB-303's filter, a stage of its own.
///
/// tap.diode~'s filter, carried from TapTools' `diode_ladder.h` at a2b2260: four capacitors joined
/// by diode pairs that each feed the next and load the one before, so the poles spread apart
/// (-0.13, -1.04, -2.33 and -3.24 at unit frequency) rather than pile up as a buffered ladder's
/// do; the linearised chain, the top capacitor halved, is Stinchcombe's TB-303 response, 1 /
/// (s^4 + 6.727 s^3 + 14.142 s^2 + 9.514 s + 1) (Stinchcombe, "Analysis of the Moog transistor
/// ladder and derivative filters" and his TB-303 pages). Its feedback, k = 17 resonance, reaches
/// the ideal chain's threshold (Routh-Hurwitz) at a resonance of 1, through a one-pole high-pass
/// at 150 Hz by default (Open303's), which holds the loop's gain at DC to 1 and keeps it, as the
/// hardware, just short of oscillating; past about 1.1 it sings at high cutoffs, a Devil Fish
/// bend. The tuning is the oscillation's: each stage's g is tan(pi fc / fs) / sqrt(2), the top
/// stage's twice that. Every diode pair is a tanh. The loop is solved without a delay: the linear
/// system with each pair's secant gain is solved exactly, the gains taken at the solution and the
/// system solved again (fast), or until the nodes settle (exact). The core runs at 1, 2 or 4
/// times the rate between order-4 Butterworth low-passes, catenae's (`support/oversampling.h`).
///
/// The design holds the core's five numbers (g, k, the high-pass's 1 - G, the gains in and out);
/// the stage follows them linearly over the smoothing time (`support/ramp.h`): TapTools ramps the
/// frequency in Hz and computes g every frame, so a ramp's path differs here and its ends are the
/// same filter. A change of solver applies at once, as there; a change of factor clears the core
/// and the low-passes, as there, and jumps to the new numbers. In `double` every expression is
/// TapTools', in its order; in `float` they run in `float`, and the exact solver stops below
/// 1e-6 where `double`'s stops below 1e-12. On the audio path the stage calls `tanh`, eight to
/// a pass, and nothing else of the maths library. `diode_core` is the same core for a stage
/// whose cutoff moves every frame, as the TB-303 voice's does.
///
/// Where `Signal` is set the cutoff is a control of catenae's `unit::frequency`, a fraction of
/// Nyquist, read every frame, as tap.diode~'s right inlet is (TapTools' `process(x, cutoff_hz)`): a
/// value is held to 0 to 1, 0 for not a number, then in Hz to 10 to 20,000 and to 0.49 of the
/// factor's rate, and each stage's g made from it as the design makes it, `tan` called where the
/// value moved; that path does not ramp the cutoff, as TapTools' signal does not. `run_held`
/// carries on at the last frame's cutoff, or the design's before any frame, and a new design's
/// cutoff takes over from the control's. A host is given the cutoff in Hz; the round trip to a
/// fraction of Nyquist and back puts the `double` filter within 2.6e-13 of TapTools' (`compare/`).
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Controls   | where `Signal`, the cutoff, `unit::frequency`; held, the last frame's or the design's |
/// | Spec       | factor, solver; gain dB; frequency 10 Hz to 20 kHz; resonance 0 to 1.5;               |
/// |            | drive -24 to 24 dB; feedback high-pass 0 to 2 kHz; smoothing ms                       |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the two low-passes' delay at low frequencies, at the factor's rate         |
/// | Tail       | endless: past a resonance of about 1.1 it can sing on (`endless_tail`)                |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the preset slots and their morph                                                     |
///
/// Not ported: TapTools' sixteen preset slots and the morph between them, which are the host's.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_DIODE_H
#define CATTOOLS_DIODE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/cutoff.h"
#include "cattools/support/numbers.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// How the diode ladder's loop is solved.
enum class diode_solver : std::uint8_t {
    fast, ///< the secant gains carried from the frame before, and one solve again
    exact ///< solved again until the nodes settle
};


/// The diode ladder's memory, one channel.
template <typename S>
struct diode_core_state {
    std::array<S, 4> s;     ///< the four capacitors
    S                sh;    ///< the feedback high-pass's low-pass
    std::array<S, 4> gamma; ///< each pair's secant gain at the last solution
};


/// The diode ladder's core at one rate: the loop solved and the capacitors advanced.
template <typename S>
struct diode_core {
    S            g;       ///< each stage's integrator gain, tan(pi fc / fs) / sqrt(2)
    S            k;       ///< the loop's gain, 17 resonance
    S            gh;      ///< the feedback high-pass's instantaneous gain, 1 - G
    S            in_gain; ///< the drive
    diode_solver solver;  ///< how the loop is solved

    /// Each stage's g for `fc` Hz at `fs_os`, the core's rate: fc held below 0.49 of it.
    static S stage_gain(S fc, S fs_os) noexcept {
        constexpr S pi_s = S(3.14159265358979323846);
        return std::tan(pi_s * std::min(fc, S(0.49) * fs_os) / fs_os) * (S(1) / S(1.41421356237309515));
    }

    /// The feedback high-pass's 1 - G for a corner of `hz` at `fs_os`; 0 Hz is no high-pass.
    static S high_pass_gain(S hz, S fs_os) noexcept {
        constexpr S pi_s = S(3.14159265358979323846);
        if (hz <= S(0)) {
            return S(1) - S(0);
        }
        const S gh = std::tan(pi_s * std::min(hz, S(0.45) * fs_os) / fs_os);
        return S(1) - gh / (S(1) + gh);
    }

    /// At rest: the capacitors empty, the secant gains 1.
    static void reset(diode_core_state<S>& st) noexcept {
        st       = diode_core_state<S>{};
        st.gamma = {S(1), S(1), S(1), S(1)};
    }

    /// One frame at the core's rate: `x` in, the top capacitor's voltage out.
    S run(diode_core_state<S>& st, S x) const noexcept {
        const S  drive_in = in_gain * x;
        solution sol      = solve_linear(st, drive_in, st.gamma);
        refresh_gamma(sol, st.gamma);
        if (solver == diode_solver::fast) {
            sol = solve_linear(st, drive_in, st.gamma);
            refresh_gamma(sol, st.gamma);
        }
        else {
            for (int it = 0; it < 32; ++it) {
                const solution next = solve_linear(st, drive_in, st.gamma);
                const S step = std::abs(next.v1 - sol.v1) + std::abs(next.v2 - sol.v2) + std::abs(next.v3 - sol.v3)
                               + std::abs(next.v4 - sol.v4);
                sol = next;
                refresh_gamma(sol, st.gamma);
                if (step < k_settled) {
                    break;
                }
            }
        }
        // The capacitors advance trapezoidally by the diodes' true currents at the solution.
        const S f0  = std::tanh(sol.u - sol.v1);
        const S f1  = std::tanh(sol.v1 - sol.v2);
        const S f2  = std::tanh(sol.v2 - sol.v3);
        const S f3  = std::tanh(sol.v3 - sol.v4);
        st.s[0]     = anti_denormal(sol.v1 + g * (f0 - f1));
        st.s[1]     = anti_denormal(sol.v2 + g * (f1 - f2));
        st.s[2]     = anti_denormal(sol.v3 + g * (f2 - f3));
        st.s[3]     = anti_denormal(sol.v4 + S(2) * g * f3);
        const S ylp = sol.v4 - gh * (sol.v4 - st.sh);
        st.sh       = anti_denormal(S(2) * ylp - st.sh);
        return sol.v4;
    }

  private:
    static constexpr S k_settled = sizeof(S) >= 8 ? S(1e-12) : S(1e-6);

    struct solution {
        S v1, v2, v3, v4, u;
    };

    static S anti_denormal(S x) noexcept {
        return std::abs(x) < S(1e-15) ? S(0) : x;
    }

    // The secant gain tanh(e) / e, by its series near 0.
    static S secant_gain(S e) noexcept {
        if (std::abs(e) < S(1e-6)) {
            return S(1) - e * e * (S(1) / S(3));
        }
        return std::tanh(e) / e;
    }

    static void refresh_gamma(const solution& s, std::array<S, 4>& gamma) noexcept {
        gamma[0] = secant_gain(s.u - s.v1);
        gamma[1] = secant_gain(s.v1 - s.v2);
        gamma[2] = secant_gain(s.v2 - s.v3);
        gamma[3] = secant_gain(s.v3 - s.v4);
    }

    // The linear system with the pairs' gains `gamma`, eliminated from the top down to a
    // closed form; every divisor is at least 1 for g above 0 and gamma in (0, 1].
    solution solve_linear(const diode_core_state<S>& st, S drive_in, const std::array<S, 4>& gamma) const noexcept {
        const S g0  = g * gamma[0];
        const S g1  = g * gamma[1];
        const S g2  = g * gamma[2];
        const S g3  = g * gamma[3];
        const S amp = k * gh;
        const S l2  = drive_in + amp * st.sh;

        const S c4d = S(1) + S(2) * g3;
        const S c43 = S(2) * g3 / c4d;
        const S c40 = st.s[3] / c4d;

        const S p3d = S(1) + g2 + g3 - g3 * c43;
        const S p30 = (st.s[2] + g3 * c40) / p3d;
        const S p32 = g2 / p3d;

        const S q2d = S(1) + g1 + g2 - g2 * p32;
        const S q20 = (st.s[1] + g2 * p30) / q2d;
        const S q21 = g1 / q2d;

        const S r30 = p30 + p32 * q20;
        const S r31 = p32 * q21;
        const S w40 = c40 + c43 * r30;
        const S w41 = c43 * r31;

        const S den = S(1) + g0 + g1 - g1 * q21 + g0 * amp * w41;
        const S num = st.s[0] + g0 * l2 + g1 * q20 - g0 * amp * w40;

        solution s{};
        s.v1 = num / den;
        s.v2 = q20 + q21 * s.v1;
        s.v3 = r30 + r31 * s.v1;
        s.v4 = w40 + w41 * s.v1;
        s.u  = l2 - amp * s.v4;
        return s;
    }
};


/// tap.diode~'s attributes, in its units, at its defaults.
struct diode_spec {
    int          oversample = 2;                  ///< 1, 2 or 4
    diode_solver solver     = diode_solver::fast; ///< the loop's solver
    double       gain       = 0.0;                ///< output gain, dB
    double       frequency  = 1000.0;             ///< the resonance's frequency, Hz: 10 to 20,000
    double       resonance  = 0.0;                ///< 0 to 1.5; 1 is the ideal chain's threshold
    double       drive      = 0.0;                ///< gain into the diodes, dB: -24 to 24
    double       fbhp       = 150.0;              ///< the feedback high-pass, Hz: 0 (none) to 2,000
    double       smooth     = 20.0;               ///< ms a change takes, 0 and above
    double       rate_hz    = 48000.0;            ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr diode_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &diode_spec::rate_hz, value);
    }
};


/// The diode ladder's numbers at one rate, in S.
template <typename S>
struct diode_design {
    /// The numbers the core runs, which a change ramps.
    enum number : std::size_t { g, k, gh, in_gain, out_gain, count };

    std::array<S, count> numbers;     ///< the core's
    S                    half_rate;   ///< Nyquist, Hz: a cutoff control's 1
    S                    fs_os;       ///< the factor's rate, Hz
    S                    rest_cutoff; ///< the cutoff in fractions of Nyquist: a control's rest
    diode_solver         solver;      ///< the loop's solver
    oversampling<S>      oversampler; ///< the factor and its low-passes
    std::uint32_t        ramp_frames; ///< frames a change of the numbers takes

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite,
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<diode_design, catenae::status> from_spec(const diode_spec& spec) noexcept;
};


/// tap.diode~'s diode ladder over `Ch` interleaved channels; with `Signal`, its cutoff a control
/// of `unit::frequency`.
template <typename S, std::size_t Ch, bool Signal = false>
class diode_filter : public catenae::one_to_one, public detail::cutoff_controls<S, Signal> {
  public:
    using input_port                        = catenae::port<S, Ch>;  ///< the input
    using output_port                       = catenae::port<S, Ch>;  ///< the filter
    using workspace                         = catenae::no_workspace; ///< nothing
    using sample_type                       = S;                     ///< its type
    using design_type                       = diode_design<S>;       ///< what it runs
    using spec_type                         = diode_spec;            ///< what a design is made from
    static constexpr bool is_in_place       = true;
    static constexpr bool has_exact_latency = false; ///< a recursion delays each frequency its own way

    /// One channel's memory.
    struct channel {
        diode_core_state<S>   core; ///< the ladder's
        oversampling_state<S> os;   ///< the low-passes'
    };

    /// The stage's memory.
    struct state {
        coefficient_ramp<S, design_type::count> ramp;   ///< the numbers it runs
        std::array<channel, Ch>                 ch;     ///< each channel's
        int                                     factor; ///< the factor it runs at
        S                                       rest;   ///< the design's cutoff it last took up
        S                                       cutoff; ///< a control's last value, at rest the design's
        S                                       g;      ///< the g it gives
    };

    /// A diode ladder of `design`.
    explicit diode_filter(const design_type& design) noexcept
    : m_design(design) {}

    /// The diode ladder of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<diode_filter, catenae::status> from_spec(const diode_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return diode_filter(*design);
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
        st = state{};
        clear_channels(st);
        st.factor = m_design.oversampler.factor();
        st.ramp.snap(m_design.numbers);
        st.rest   = m_design.rest_cutoff;
        st.cutoff = m_design.rest_cutoff;
        st.g      = g_of(m_design.rest_cutoff);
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

    /// Endless: it can sing.
    std::size_t tail_frames() const noexcept {
        return endless_tail;
    }

    /// Endless: it can sing.
    std::size_t practical_tail_frames() const noexcept {
        return endless_tail;
    }

    /// None stated.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The diode ladder over `in` into `out`.
    template <bool B = Signal, std::enable_if_t<!B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        return run_frames(st, in, out, nullptr);
    }

    /// The same, the cutoff each frame's value in `cutoff`, a fraction of Nyquist.
    template <bool B = Signal, std::enable_if_t<B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> cutoff) const noexcept {
        return run_frames(st, in, out, cutoff.data());
    }

    /// The same with the cutoff held: the last frame's, or the design's.
    template <bool B = Signal, std::enable_if_t<B, int> = 0>
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        return run_frames(st, in, out, nullptr);
    }

    /// Each stage's g a cutoff control's value gives: the value held to [0, 1], 0 for not a
    /// number, in Hz held to 10 to 20,000, as the design holds its frequency.
    S g_of(S cutoff) const noexcept {
        const S hz = std::clamp(detail::held_cutoff(cutoff) * m_design.half_rate, S(10), S(20000));
        return diode_core<S>::stage_gain(hz, m_design.fs_os);
    }

  private:
    // The frames of `in` into `out`, the cutoff each frame's in `cutoff` where there is one.
    std::size_t run_frames(state& st, catenae::span<const S> in, catenae::span<S> out, const S* cutoff) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size()) / Ch;
        if (st.factor != m_design.oversampler.factor()) {
            clear_channels(st);
            st.factor = m_design.oversampler.factor();
            st.ramp.snap(m_design.numbers);
        }
        else {
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
        }
        if constexpr (Signal) {
            // A new design's cutoff takes over from the control's last value.
            if (detail::differs(m_design.rest_cutoff, st.rest)) {
                st.rest   = m_design.rest_cutoff;
                st.cutoff = st.rest;
                st.g      = g_of(st.rest);
            }
        }
        for (std::size_t n = 0; n < frames; ++n) {
            st.ramp.tick();
            const auto& v = st.ramp.current;
            S           g = v[design_type::g];
            if constexpr (Signal) {
                if (cutoff != nullptr && detail::differs(cutoff[n], st.cutoff)) {
                    st.cutoff = cutoff[n];
                    st.g      = g_of(cutoff[n]);
                }
                g = st.g;
            }
            const diode_core<S> core{g, v[design_type::k], v[design_type::gh], v[design_type::in_gain],
                                     m_design.solver};
            for (std::size_t c = 0; c < Ch; ++c) {
                channel& ch = st.ch[c];
                const S  y = m_design.oversampler.run(ch.os, in[n * Ch + c], [&](S x) { return core.run(ch.core, x); });
                out[n * Ch + c] = y * v[design_type::out_gain];
            }
        }
        return frames;
    }

    static void clear_channels(state& st) noexcept {
        for (channel& ch : st.ch) {
            ch.os = {};
            diode_core<S>::reset(ch.core);
        }
    }

    design_type m_design;
};


template <typename S>
catenae::expected<diode_design<S>, catenae::status> diode_design<S>::from_spec(const diode_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.gain) && std::isfinite(spec.frequency) && std::isfinite(spec.resonance)
          && std::isfinite(spec.drive) && std::isfinite(spec.fbhp) && std::isfinite(spec.smooth)
          && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    diode_design d{};
    d.solver            = spec.solver == diode_solver::exact ? diode_solver::exact : diode_solver::fast;
    d.oversampler       = oversampling<S>::build(spec.oversample);
    d.ramp_frames       = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    const S fs_os       = static_cast<S>(rate) * static_cast<S>(d.oversampler.factor());
    d.half_rate         = static_cast<S>(rate * 0.5);
    d.fs_os             = fs_os;
    d.rest_cutoff       = static_cast<S>(std::clamp(spec.frequency, 10.0, 20000.0) * (2.0 / rate));
    d.numbers[g]        = diode_core<S>::stage_gain(static_cast<S>(std::clamp(spec.frequency, 10.0, 20000.0)), fs_os);
    d.numbers[k]        = S(17) * static_cast<S>(std::clamp(spec.resonance, 0.0, 1.5));
    d.numbers[gh]       = diode_core<S>::high_pass_gain(static_cast<S>(std::clamp(spec.fbhp, 0.0, 2000.0)), fs_os);
    d.numbers[in_gain]  = std::pow(S(10), static_cast<S>(std::clamp(spec.drive, -24.0, 24.0)) * S(0.05));
    d.numbers[out_gain] = std::pow(S(10), static_cast<S>(spec.gain) * S(0.05));
    return d;
}


/// tap.diode~ as a host holds it.
template <typename S, std::size_t Ch = 1>
using diode = host<diode_filter<S, Ch>>;

/// tap.diode~ with its cutoff at signal rate, as a host holds it.
template <typename S, std::size_t Ch = 1>
using diode_signal = host<diode_filter<S, Ch, true>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch, bool Signal>
    struct is_stage<cattools::diode_filter<S, Ch, Signal>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_DIODE_H
