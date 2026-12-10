/// @file svf_driven.h
/// @brief `cattools::svf_driven_stage`: tap.svf~'s driven circuit, a stage of its own.
///
/// tap.svf~'s second circuit, carried from TapTools' `svf.h` at a2b2260: Simper's trapezoidal
/// state-variable filter ("Solving the continuous SVF equations using trapezoidal integration and
/// equivalent currents", Cytomic, 2013, its optimised form), of one, two or four sections, with
/// a gain into it (`drive`) and a tanh on each section's band node, the OTA's limit in the path
/// that damps it. The nonlinear step is one pass: the band node predicted by the linear solve,
/// then saturated and committed to the states. The last section's damping is
/// `k (1 - 1.05 resonance)`, so from a resonance of 1/1.05 the filter oscillates at its cutoff
/// once something starts it, the tanh bounding the amplitude (silence is a fixed point). The core
/// runs at 1, 2 or 4 times the rate between catenae's order-4 Butterworth low-passes
/// (`support/oversampling.h`). The clean circuit is `svf.h`'s, on catenae's `svf`; a host that
/// offers both holds both and runs the one its circuit names.
///
/// The responses, the orders, the sections' Butterworth Qs, the morph and the bell's and the
/// shelves' tables are `svf.h`'s; the design holds the numbers a frame reads (the gain in, and
/// each section's `g`, `a1`, `a2` and three mixes), which a change ramps over the smoothing time
/// (`support/ramp.h`). TapTools ramps the parameters in their units and computes the numbers
/// from them, so a ramp's path differs here and its ends are the same filter. A change of mode,
/// order or factor applies at once, as there, a section that starts to run starting from zero; a
/// change of factor clears the low-passes, as there. In `double` every expression is TapTools',
/// in its order. In `float` the same expressions run in `float`, the design made in `double`; on
/// the audio path a frame calls `tanh` once a section at each step of the factor, and nothing
/// else of the maths library.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Spec       | mode, order 2, 4 or 8, factor 1, 2 or 4; frequency 1 Hz to 20 kHz, then to 0.49 of   |
/// |            | the factor's rate; resonance, morph 0 to 1; gain, drive -24 to 24 dB; smoothing ms     |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the low-passes' and the sections' delay at low frequencies                 |
/// | Tail       | the sections' to 1e-15 where the tanh is a line, with the low-passes'; endless where   |
/// |            | the last section's damping is not above 0 (`endless_tail`)                             |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | a cutoff at signal rate                                                               |
///
/// Not ported: a cutoff at signal rate, which waits on catenae's control input (its trial's T2).
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SVF_DRIVEN_H
#define CATTOOLS_SVF_DRIVEN_H

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"
#include "cattools/svf.h"

namespace cattools {

    /// tap.svf~'s attributes for the driven circuit, in its units, at its defaults.
    struct svf_driven_spec {
        svf_mode mode       = svf_mode::lowpass; ///< the response
        int      order      = 2;                 ///< 2, 4 or 8 (12, 24 or 48 dB an octave)
        double   frequency  = 1000.0;            ///< the cutoff or centre, Hz
        double   resonance  = 0.0;               ///< 0, maximally flat, to 1, past oscillation
        double   morph      = 0.0;               ///< 0 to 1, in `morph` mode
        double   gain       = 0.0;               ///< dB, -24 to 24, for the bell and the shelves
        double   drive      = 0.0;               ///< dB, -24 to 24, into the filter
        int      oversample = 2;                 ///< 1, 2 or 4
        double   smooth     = 20.0;              ///< ms a change of a parameter takes
    };


    /// The driven filter's numbers at one rate, in S.
    template <typename S>
    struct svf_driven_design {
        static constexpr std::size_t max_sections = 4; ///< order 8

        /// A section's numbers, at `1 + per_section * i`.
        enum section_number : std::size_t {
            g,           ///< the integrators' gain, tan(pi f / fs)
            a1,          ///< 1 / (1 + g (g + k))
            a2,          ///< g a1
            m0,          ///< the input's mix
            m1,          ///< the band node's
            m2,          ///< the low node's
            per_section, ///< numbers a section holds
        };

        static constexpr std::size_t in_gain = 0;                              ///< the drive
        static constexpr std::size_t count   = 1 + per_section * max_sections; ///< every number

        std::array<S, count>             numbers;     ///< what a change ramps; sections not running are 0
        std::array<double, max_sections> damping;     ///< each section's k, for the tail
        oversampling<S>                  oversampler; ///< the factor and its low-passes
        std::uint32_t                    ramp_frames; ///< frames a change of the numbers takes
        std::uint32_t                    sections;    ///< 1, 2 or 4
        std::uint32_t                    structure;   ///< the mode, the sections and the factor: a change jumps

        /// The index of section `i`'s number `n`.
        static constexpr std::size_t at(std::size_t i, section_number n) noexcept {
            return 1 + per_section * i + n;
        }

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
        /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
        static catenae::expected<svf_driven_design, catenae::status> make(const svf_driven_spec& spec,
                                                                          double                 rate) noexcept;
    };


    /// tap.svf~'s driven circuit over `Ch` interleaved channels.
    template <typename S, std::size_t Ch>
    class svf_driven_stage : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the input
        using output_port                       = catenae::port<S, Ch>;  ///< the filter's output
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = svf_driven_design<S>;  ///< what it runs
        using spec_type                         = svf_driven_spec;       ///< what a design is made from
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< its filters delay each frequency their own way

        /// One section's memory: the integrators' equivalent currents.
        struct section {
            S ic1; ///< the band integrator's
            S ic2; ///< the low one's
        };

        /// One channel's memory.
        struct channel {
            std::array<section, design_type::max_sections> s;  ///< each section's
            oversampling_state<S>                          os; ///< the low-passes'
        };

        /// The stage's memory.
        struct state {
            coefficient_ramp<S, design_type::count> ramp;      ///< the numbers it runs
            std::array<channel, Ch>                 ch;        ///< each channel's
            std::uint32_t                           structure; ///< the structure it runs
            std::uint32_t                           sections;  ///< the sections it runs
            int                                     factor;    ///< the factor it runs at
        };

        /// A driven filter of `design`.
        explicit svf_driven_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The driven filter of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<svf_driven_stage, catenae::status> make(const svf_driven_spec& spec,
                                                                         double                 rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return svf_driven_stage(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: ramped to, or jumped to where its mode, order or
        /// factor differs.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest at the design.
        void reset(state& st) const noexcept {
            st           = state{};
            st.structure = m_design.structure;
            st.sections  = m_design.sections;
            st.factor    = m_design.oversampler.factor();
            st.ramp.snap(m_design.numbers);
        }

        /// The low-passes' delay at low frequencies and the sections' group delay at DC, at the
        /// factor's rate, in frames.
        catenae::stage_latency latency() const noexcept {
            const int f     = m_design.oversampler.factor();
            double    delay = 0.0;
            for (std::size_t i = 0; i < m_design.sections; ++i) {
                const double gi = static_cast<double>(m_design.numbers[design_type::at(i, design_type::g)]);
                delay += gi > 0.0 ? m_design.damping[i] / (2.0 * gi) : 0.0;
            }
            catenae::stage_latency l{static_cast<float>(delay / f), static_cast<float>(delay / f)};
            if (f > 1) {
                const auto one = m_design.oversampler.filter().latency();
                l.nominal += 2.0f * one.nominal / static_cast<float>(f);
                l.deviation += 2.0f * one.deviation / static_cast<float>(f);
            }
            return l;
        }

        /// The frames until the sections, where the tanh is a line, and the low-passes have let go
        /// of their input; `endless_tail` where the last section can oscillate.
        std::size_t tail_frames() const noexcept {
            return frames_to(1e-15);
        }

        /// The same to a millionth.
        std::size_t practical_tail_frames() const noexcept {
            return frames_to(1e-6);
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The filter over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            follow(st);
            for (std::size_t n = 0; n < frames; ++n) {
                st.ramp.tick();
                const auto&       v        = st.ramp.current;
                const std::size_t sections = st.sections;
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel& ch = st.ch[c];
                    out[n * Ch + c] =
                        m_design.oversampler.run(ch.os, in[n * Ch + c], [&](S u) { return core(ch, v, sections, u); });
                }
            }
            return frames;
        }

      private:
        // A change of structure jumps to the new numbers, a section that starts to run starting
        // from zero; a change of factor clears the low-passes too.
        void follow(state& st) const noexcept {
            if (st.structure != m_design.structure) {
                if (st.factor != m_design.oversampler.factor()) {
                    for (channel& ch : st.ch) {
                        ch.os = {};
                    }
                    st.factor = m_design.oversampler.factor();
                }
                if (m_design.sections > st.sections) {
                    for (channel& ch : st.ch) {
                        for (std::size_t i = st.sections; i < m_design.sections; ++i) {
                            ch.s[i] = {};
                        }
                    }
                }
                st.sections  = m_design.sections;
                st.structure = m_design.structure;
                st.ramp.snap(m_design.numbers);
                return;
            }
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
        }

        static S anti_denormal(S x) noexcept {
            return std::abs(x) < S(1e-15) ? S(0) : x;
        }

        // The cascade at the factor's rate: per section, the linear prediction of the band node,
        // its tanh committed, the trapezoidal advance and the section's mix.
        static S core(channel& ch, const std::array<S, design_type::count>& v, std::size_t sections, S x) noexcept {
            S v0 = v[design_type::in_gain] * x;
            for (std::size_t i = 0; i < sections; ++i) {
                section& s  = ch.s[i];
                const S  v3 = v0 - s.ic2;
                S v1 = v[design_type::at(i, design_type::a1)] * s.ic1 + v[design_type::at(i, design_type::a2)] * v3;
                v1   = std::tanh(v1);
                const S v2 = s.ic2 + v[design_type::at(i, design_type::g)] * v1;
                s.ic1      = anti_denormal(S(2) * v1 - s.ic1);
                s.ic2      = anti_denormal(S(2) * v2 - s.ic2);
                v0         = v[design_type::at(i, design_type::m0)] * v0 + v[design_type::at(i, design_type::m1)] * v1
                     + v[design_type::at(i, design_type::m2)] * v2;
            }
            return v0;
        }

        // The sections' decay to `floor` where the tanh is a line, at the original rate, with the
        // low-passes'.
        std::size_t frames_to(double floor) const noexcept {
            double    frames = 0.0;
            const int f      = m_design.oversampler.factor();
            for (std::size_t i = 0; i < m_design.sections; ++i) {
                const double k  = m_design.damping[i];
                const double gi = static_cast<double>(m_design.numbers[design_type::at(i, design_type::g)]);
                if (!(k > 0.0)) {
                    return endless_tail;
                }
                // The poles of s^2 + k s + 1 through z = (1 + g s) / (1 - g s).
                const std::complex<double> root = std::sqrt(std::complex<double>(k * k - 4.0, 0.0));
                double                     r    = 0.0;
                for (const std::complex<double> s : {(-k + root) / 2.0, (-k - root) / 2.0}) {
                    r = std::max(r, std::abs((1.0 + gi * s) / (1.0 - gi * s)));
                }
                if (!(r < 1.0)) {
                    return endless_tail;
                }
                frames += r > 0.0 ? std::ceil(std::log(floor) / std::log(r)) : 1.0;
            }
            frames = std::ceil(frames / static_cast<double>(f));
            if (f > 1) {
                const double os = static_cast<double>(m_design.oversampler.filter().tail_frames());
                frames += 2.0 * std::ceil(os / static_cast<double>(f));
            }
            return static_cast<std::size_t>(frames) + 1;
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<svf_driven_design<S>, catenae::status> svf_driven_design<S>::make(const svf_driven_spec& spec,
                                                                                        double rate) noexcept {
        if (!(std::isfinite(spec.frequency) && std::isfinite(spec.resonance) && std::isfinite(spec.morph)
              && std::isfinite(spec.gain) && std::isfinite(spec.drive) && std::isfinite(spec.smooth)
              && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi_s = 3.14159265358979323846;
        // The Butterworth Qs of each order's sections, ascending; the last is the resonant one.
        constexpr double q2[1] = {0.70710678118654752};
        constexpr double q4[2] = {0.54119610014619698, 1.30656296487637653};
        constexpr double q8[4] = {0.50979557910415918, 0.60134488693504529, 0.89997622313641570, 2.56291544774150610};

        const svf_mode mode      = spec.mode;
        const int      order     = snapped_order(spec.order);
        const double   frequency = std::clamp(spec.frequency, 1.0, 20000.0);
        const double   res       = std::clamp(spec.resonance, 0.0, 1.0);
        const double   morph     = std::clamp(spec.morph, 0.0, 1.0);
        const double   gain_db   = std::clamp(spec.gain, -24.0, 24.0);
        const double   drive_db  = std::clamp(spec.drive, -24.0, 24.0);
        const double*  qt        = order == 8 ? q8 : order == 4 ? q4 : q2;
        const bool     eq        = is_eq(mode);

        svf_driven_design d{};
        d.oversampler = oversampling<S>::make(spec.oversample);
        d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        d.sections    = eq ? 1u : order == 8 ? 4u : order == 4 ? 2u : 1u;
        d.structure   = static_cast<std::uint32_t>(mode) * 64u + d.sections * 8u
                      + static_cast<std::uint32_t>(d.oversampler.factor());

        const double A       = std::pow(10.0, gain_db / 40.0); // Simper's EQ amplitude
        d.numbers[in_gain]   = static_cast<S>(std::pow(10.0, drive_db / 20.0));
        const double g_scale = mode == svf_mode::low_shelf    ? 1.0 / std::sqrt(A)
                               : mode == svf_mode::high_shelf ? std::sqrt(A)
                                                              : 1.0;
        const double fs      = rate * d.oversampler.factor();
        const double f       = std::min(std::max(frequency, 1.0), 0.49 * fs);
        const double gv      = std::tan(pi_s * f / fs) * g_scale;

        for (std::size_t i = 0; i < d.sections; ++i) {
            double k;
            if (eq) {
                const double q = q2[0] / std::max(1.0 - res, 1e-4);
                k              = mode == svf_mode::bell ? 1.0 / (q * A) : 1.0 / q;
            }
            else {
                k = 1.0 / qt[i];
                if (i == d.sections - 1) {
                    k *= 1.0 - 1.05 * res;
                }
            }
            double c0 = 0.0;
            double c1 = 0.0;
            double c2 = 1.0;
            switch (mode) {
            case svf_mode::lowpass:
                break;
            case svf_mode::highpass:
                c0 = 1.0;
                c1 = -k;
                c2 = -1.0;
                break;
            case svf_mode::bandpass:
                c1 = 1.0;
                c2 = 0.0;
                break;
            case svf_mode::notch:
                c0 = 1.0;
                c1 = -k;
                c2 = 0.0;
                break;
            case svf_mode::peak:
                c0 = 1.0;
                c1 = -k;
                c2 = -2.0;
                break;
            case svf_mode::allpass:
                c0 = 1.0;
                c1 = -2.0 * k;
                c2 = 0.0;
                break;
            case svf_mode::bell:
                c0 = 1.0;
                c1 = k * (A * A - 1.0);
                c2 = 0.0;
                break;
            case svf_mode::low_shelf:
                c0 = 1.0;
                c1 = k * (A - 1.0);
                c2 = A * A - 1.0;
                break;
            case svf_mode::high_shelf:
                c0 = A * A;
                c1 = k * (1.0 - A) * A;
                c2 = 1.0 - A * A;
                break;
            case svf_mode::morph:
            default: {
                // Around the circle LP, BP, HP, notch and back; the corners are the modes' mixes.
                const double corner[5][3] = {
                    {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, {1.0, -k, -1.0}, {1.0, -k, 0.0}, {0.0, 0.0, 1.0},
                };
                const double p = morph * 4.0;
                const int    j = std::min(static_cast<int>(p), 3);
                const double t = p - j;
                c0             = corner[j][0] + t * (corner[j + 1][0] - corner[j][0]);
                c1             = corner[j][1] + t * (corner[j + 1][1] - corner[j][1]);
                c2             = corner[j][2] + t * (corner[j + 1][2] - corner[j][2]);
                break;
            }
            }
            const double s1      = 1.0 / (1.0 + gv * (gv + k));
            d.damping[i]         = k;
            d.numbers[at(i, g)]  = static_cast<S>(gv);
            d.numbers[at(i, a1)] = static_cast<S>(s1);
            d.numbers[at(i, a2)] = static_cast<S>(gv * s1);
            d.numbers[at(i, m0)] = static_cast<S>(c0);
            d.numbers[at(i, m1)] = static_cast<S>(c1);
            d.numbers[at(i, m2)] = static_cast<S>(c2);
        }
        return d;
    }


    /// tap.svf~'s driven circuit as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using svf_driven = host<svf_driven_stage<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::svf_driven_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SVF_DRIVEN_H
