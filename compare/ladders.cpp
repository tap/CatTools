/// @file ladders.cpp
/// @brief The ladder and the diode ladder against TapTools' own kernels, sample for sample.
///
/// Each scenario runs one object and the kernel it replaces over the same input, 7,680 frames of
/// noise in buffers of 64, with three changes of parameters on the way, at 44.1, 48 and 96 kHz,
/// each factor and each solver (and for the ladder each mode). A change is set before a buffer in
/// both, at once (smoothing 0): TapTools ramps its parameters and CatTools the numbers made of
/// them, so a ramp is compared by the battery, not here. It prints, for each scenario, the largest
/// distance of the `double` object and of the `float` one from TapTools' `double` kernel, and
/// fails a scenario whose `double` distance passes the bound.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/diode_ladder.h>
#include <taptools/ladder.h>

#include "cattools/diode.h"
#include "cattools/ladder.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr std::size_t k_frames = 7680;


        struct changes {
            double frequency, resonance, drive, gain, extra;
        };

        // The ladder's extra is its compensation (its asymmetry half of it); the diode's, its
        // feedback high-pass in Hz.
        constexpr std::array<changes, 4> k_ladder_changes = {{
            {800.0, 1.05, 12.0, -3.0, 0.5},
            {250.0, 0.4, 0.0, 6.0, 0.0},
            {6000.0, 0.9, 18.0, -6.0, 1.0},
            {2000.0, 1.1, -6.0, 0.0, 0.3},
        }};

        constexpr std::array<changes, 4> k_diode_changes = {{
            {1200.0, 1.3, 9.0, -2.0, 150.0},
            {300.0, 0.6, 0.0, 6.0, 0.0},
            {7000.0, 1.0, 18.0, -6.0, 900.0},
            {2500.0, 1.5, -6.0, 0.0, 150.0},
        }};


        cattools::ladder_spec ladder_spec_of(const changes& c, int factor, int solver, int mode) {
            cattools::ladder_spec p{};
            p.mode       = static_cast<cattools::ladder_mode>(mode);
            p.oversample = factor;
            p.solver     = static_cast<cattools::ladder_solver>(solver);
            p.frequency  = c.frequency;
            p.resonance  = c.resonance;
            p.drive      = c.drive;
            p.gain       = c.gain;
            p.comp       = c.extra;
            p.asym       = 0.5 * c.extra;
            p.smooth     = 0.0;
            return p;
        }


        cattools::diode_spec diode_spec_of(const changes& c, int factor, int solver) {
            cattools::diode_spec p{};
            p.oversample = factor;
            p.solver     = static_cast<cattools::diode_solver>(solver);
            p.frequency  = c.frequency;
            p.resonance  = c.resonance;
            p.drive      = c.drive;
            p.gain       = c.gain;
            p.fbhp       = c.extra;
            p.smooth     = 0.0;
            return p;
        }


        /// A CatTools host `Object` of S over `x`, the spec `spec_at(change)` before blocks 0, 30,
        /// 60 and 90.
        template <typename Object, typename SpecAt>
        std::vector<double> cattools_output(double rate, const std::vector<double>& x, SpecAt spec_at) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            std::vector<sample> out(x.size());
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < 4) {
                    const auto p = spec_at(b / 30);
                    if (b == 0) {
                        static_cast<void>(object->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(p.with_rate_hz(rate)));
                    }
                }
                object->process(catenae::span<const sample>(in.data() + b * k_block, k_block),
                                catenae::span<sample>(out.data() + b * k_block, k_block));
            }
            std::copy(out.begin(), out.end(), y.begin());
            return y;
        }


        std::vector<double> taptools_ladder(int factor, int solver, int mode, double rate,
                                            const std::vector<double>& x) {
            namespace tl = tap::tools::ladder;
            auto filter  = std::make_unique<tl::ladder_filter>();
            filter->set_smooth_ms(0.0);
            filter->set_oversample(factor);
            filter->set_solver(solver);
            filter->set_mode(mode);
            filter->prepare(rate);
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_ladder_changes.size()) {
                    const changes& c = k_ladder_changes[b / 30];
                    filter->set_frequency(c.frequency);
                    filter->set_resonance(c.resonance);
                    filter->set_drive(c.drive);
                    filter->set_gain(c.gain);
                    filter->set_comp(c.extra);
                    filter->set_asym(0.5 * c.extra);
                }
                filter->process(x.data() + b * k_block, y.data() + b * k_block, k_block);
            }
            return y;
        }


        std::vector<double> taptools_diode(int factor, int solver, double rate, const std::vector<double>& x) {
            namespace td = tap::tools::diode;
            auto filter  = std::make_unique<td::diode_filter>();
            filter->set_smooth_ms(0.0);
            filter->set_oversample(factor);
            filter->set_solver(solver);
            filter->prepare(rate);
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_diode_changes.size()) {
                    const changes& c = k_diode_changes[b / 30];
                    filter->set_frequency(c.frequency);
                    filter->set_resonance(c.resonance);
                    filter->set_drive(c.drive);
                    filter->set_gain(c.gain);
                    filter->set_fbhp(c.extra);
                }
                filter->process(x.data() + b * k_block, y.data() + b * k_block, k_block);
            }
            return y;
        }


        struct tally {
            int    failing = 0;
            int    count   = 0;
            double worst_d = 0.0;
            double worst_f = 0.0;

            void add(const char* name, double rate, int factor, int solver, double d, double f) {
                const bool ok = d <= k_double_bound;
                std::printf("%-8s %6.0f %2d %6s %12.3e %12.3e%s\n", name, rate, factor, solver == 0 ? "fast" : "exact",
                            d, f, ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        };


        constexpr const char* k_ladder_modes[] = {"lp24", "lp12", "bp12", "bp24", "hp12", "hp24"};

    } // namespace


    int compare_ladders() {
        const std::vector<double> x = noise(k_frames);
        tally                     ladder;
        tally                     diode;
        std::printf("%-8s %6s %2s %6s %12s %12s\n", "filter", "rate", "os", "solver", "double", "float");
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            for (const int factor : {1, 2, 4}) {
                for (const int solver : {0, 1}) {
                    for (int mode = 0; mode < 6; ++mode) {
                        const auto spec_at = [&](std::size_t i) {
                            return ladder_spec_of(k_ladder_changes[i], factor, solver, mode);
                        };
                        const std::vector<double> ref = taptools_ladder(factor, solver, mode, rate, x);
                        const double              d =
                            largest_distance(cattools_output<cattools::ladder<double>>(rate, x, spec_at), ref);
                        const double f =
                            largest_distance(cattools_output<cattools::ladder<float>>(rate, x, spec_at), ref);
                        ladder.add(k_ladder_modes[mode], rate, factor, solver, d, f);
                    }
                    const auto spec_at = [&](std::size_t i) {
                        return diode_spec_of(k_diode_changes[i], factor, solver);
                    };
                    const std::vector<double> ref = taptools_diode(factor, solver, rate, x);
                    const double d = largest_distance(cattools_output<cattools::diode<double>>(rate, x, spec_at), ref);
                    const double f = largest_distance(cattools_output<cattools::diode<float>>(rate, x, spec_at), ref);
                    diode.add("diode", rate, factor, solver, d, f);
                }
            }
        }
        std::printf("ladder scenarios=%d largest double=%.3e largest float=%.3e\n", ladder.count, ladder.worst_d,
                    ladder.worst_f);
        std::printf("diode scenarios=%d largest double=%.3e largest float=%.3e\n", diode.count, diode.worst_d,
                    diode.worst_f);
        return ladder.failing + diode.failing;
    }

} // namespace cattools_compare
