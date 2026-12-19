/// @file tb303.cpp
/// @brief The TB-303 voice against TapTools' own kernel, sample for sample.
///
/// Each scenario plays one pattern, two seconds of eight steps a bar at 120 beats a minute
/// (notes, accents at gates of 1.5 and 2, slides where a gate is held into the next step), into
/// the voice and into TapTools' kernel driven as tap.303~ drives it, at 44.1, 48 and 96 kHz,
/// each factor, solver and VCA, at tolerance 0 and 0.7 of seed 7, with a change of the panel at
/// the second bar. A change is set before a buffer in both, at once (smoothing 0). It prints the
/// largest distance of the `double` voice and of the `float` one from TapTools' `double` kernel,
/// and fails a scenario whose `double` distance passes the bound. The `float` voice's oscillator
/// keeps its phase in `float`, so the saw's edge lands a little away from TapTools' and the
/// distance there is large; the battery measures the `float` voice's pitch.
//
// Copyright 2026 Timothy Place

#include "cattools/tb303.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/tb303_voice.h>

#include "compare.h"

namespace cattools_compare {
    namespace {

        struct pattern {
            std::vector<double> pitch;
            std::vector<double> gate;
        };


        pattern pattern_at(double rate) {
            const auto   frames   = static_cast<std::size_t>(2.0 * rate);
            const auto   step     = static_cast<std::size_t>(rate * 0.125);
            const double notes[]  = {36, 48, 39, 51, 36, 43, 46, 41};
            const double gates[]  = {1, 2, 1, 1.5, 1, 2, 2, 1};
            const bool   slides[] = {false, false, true, false, false, true, false, false};
            pattern      p{std::vector<double>(frames), std::vector<double>(frames)};
            for (std::size_t i = 0; i < frames; ++i) {
                const std::size_t s  = (i / step) % 8;
                const std::size_t at = i % step;
                p.pitch[i]           = notes[s];
                const bool held      = slides[(s + 1) % 8] || at < step * 3 / 5;
                p.gate[i]            = held ? gates[s] : 0.0;
            }
            return p;
        }


        struct scenario {
            int    factor;
            int    solver;
            int    vca;
            double tolerance;
        };


        cattools::tb303_spec spec_of(const scenario& s, bool second) {
            cattools::tb303_spec p{};
            p.oversample = s.factor;
            p.solver     = static_cast<cattools::diode_solver>(s.solver);
            p.vca        = static_cast<cattools::tb303_vca>(s.vca);
            p.seed       = 7;
            p.tolerance  = s.tolerance;
            p.smooth     = 0.0;
            p.cutoff     = second ? 900.0 : 500.0;
            p.resonance  = second ? 1.3 : 0.9;
            p.envmod     = second ? 0.4 : 0.7;
            p.decay      = second ? 800.0 : 300.0;
            p.accent     = second ? 1.0 : 0.8;
            p.waveform   = second ? 1.0 : 0.3;
            p.slide      = second ? 120.0 : 60.0;
            p.attack     = second ? 10.0 : 3.0;
            p.accdecay   = second ? 400.0 : 200.0;
            p.drive      = second ? 9.0 : 0.0;
            p.gain       = second ? -3.0 : 0.0;
            p.tuning     = second ? 25.0 : 0.0;
            return p;
        }


        template <typename S>
        std::vector<double> cattools_output(const scenario& s, double rate, const pattern& pat) {
            auto                voice  = std::make_unique<cattools::tb303_voice<S>>();
            const std::size_t   frames = pat.pitch.size();
            const std::size_t   bar    = frames / 2;
            std::vector<S>      in(2 * frames);
            std::vector<S>      out(frames);
            std::vector<double> y(frames);
            for (std::size_t i = 0; i < frames; ++i) {
                in[2 * i]     = static_cast<S>(pat.pitch[i]);
                in[2 * i + 1] = static_cast<S>(pat.gate[i]);
            }
            static_cast<void>(voice->prepare((spec_of(s, false)).with_rate_hz(rate)));
            bool changed = false;
            for (std::size_t at = 0; at < frames; at += k_block) {
                if (!changed && at >= bar) {
                    static_cast<void>(voice->set(spec_of(s, true).with_rate_hz(rate)));
                    changed = true;
                }
                const std::size_t n = std::min(k_block, frames - at);
                voice->process(catenae::span<const S>(in.data() + 2 * at, 2 * n), catenae::span<S>(out.data() + at, n));
            }
            std::copy(out.begin(), out.end(), y.begin());
            return y;
        }


        void set_panel(tap::tools::tb303::voice& v, const cattools::tb303_spec& p) {
            v.set_cutoff(p.cutoff);
            v.set_resonance(p.resonance);
            v.set_envmod(p.envmod);
            v.set_decay(p.decay);
            v.set_accent(p.accent);
            v.set_wave_blend(p.waveform);
            v.set_slide(p.slide);
            v.set_attack(p.attack);
            v.set_accdecay(p.accdecay);
            v.set_drive(p.drive);
            v.set_gain(p.gain);
            v.set_tuning(p.tuning);
        }


        // TapTools' voice, driven as tap.303~'s perform loop drives it from two signals.
        std::vector<double> taptools_output(const scenario& s, double rate, const pattern& pat) {
            auto              v      = std::make_unique<tap::tools::tb303::voice>();
            const std::size_t frames = pat.pitch.size();
            const std::size_t bar    = frames / 2;
            v->set_smooth_ms(0.0);
            v->prepare(rate);
            v->set_oversample(s.factor);
            v->set_solver(s.solver);
            v->set_vca(s.vca);
            v->set_seed(7);
            v->set_tolerance(s.tolerance);
            set_panel(*v, spec_of(s, false));
            std::vector<double> y(frames);
            double              prev    = 0.0;
            bool                changed = false;
            for (std::size_t at = 0; at < frames; at += k_block) {
                if (!changed && at >= bar) {
                    set_panel(*v, spec_of(s, true));
                    changed = true;
                }
                const std::size_t n = std::min(k_block, frames - at);
                for (std::size_t i = at; i < at + n; ++i) {
                    const double g = pat.gate[i];
                    if (prev < 0.001 && g >= 0.001) {
                        v->note_on(pat.pitch[i], std::clamp(g - 1.0, 0.0, 1.0));
                    }
                    else if (prev >= 0.001 && g < 0.001) {
                        v->note_off();
                    }
                    prev = g;
                    if (v->gate()) {
                        v->set_pitch(pat.pitch[i]);
                    }
                    y[i] = v->process();
                }
            }
            return y;
        }

    } // namespace


    int compare_tb303() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        std::printf("%-6s %6s %2s %6s %5s %4s %12s %12s %8s\n", "voice", "rate", "os", "solver", "vca", "tol", "double",
                    "float", "peak");
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const pattern pat = pattern_at(rate);
            for (const int factor : {1, 2, 4}) {
                for (const int solver : {0, 1}) {
                    for (const int vca : {0, 1}) {
                        for (const double tolerance : {0.0, 0.7}) {
                            const scenario            s{factor, solver, vca, tolerance};
                            const std::vector<double> ref = taptools_output(s, rate, pat);
                            const double              d  = largest_distance(cattools_output<double>(s, rate, pat), ref);
                            const double              f  = largest_distance(cattools_output<float>(s, rate, pat), ref);
                            double                    pk = 0.0;
                            for (const double r : ref) {
                                pk = std::max(pk, std::abs(r));
                            }
                            const bool ok = d <= k_double_bound;
                            std::printf("%-6s %6.0f %2d %6s %5s %4.1f %12.3e %12.3e %8.3f%s\n", "tb303", rate, factor,
                                        solver == 0 ? "fast" : "exact", vca == 0 ? "clean" : "warm", tolerance, d, f,
                                        pk, ok ? "" : "  FAIL");
                            failing += ok ? 0 : 1;
                            ++count;
                            worst_d = std::max(worst_d, d);
                            worst_f = std::max(worst_f, f);
                        }
                    }
                }
            }
        }
        std::printf("tb303 scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
