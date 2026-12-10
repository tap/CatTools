/// @file ondes.cpp
/// @brief The Ondes Martenot's objects against TapTools' own kernels.
///
/// tap.touche~: noise scaled by the key, 9,600 frames in blocks of 64 at 44.1, 48 and 96 kHz, its
/// position set before blocks 0, 30, 60, 90 and 120 (through the silent zone, the floor, the band
/// and full press) with the smoothing at 20 ms, each column; and the position as a signal, a slow
/// sine over the travel. The key's ramp is TapTools' law, so it is compared ramping. Each prints the
/// largest distance of the `double` object and of the `float` one from TapTools' `double` kernel,
/// and fails a scenario whose `double` distance passes the bound.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/touche.h>

#include "cattools/touche.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        struct tally {
            const char* name;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;

            void add(double rate, int variant, double d, double f) {
                const bool ok = d <= k_double_bound;
                if (!ok) {
                    std::printf("%-10s %6.0f %3d %12.3e %12.3e  FAIL\n", name, rate, variant, d, f);
                }
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }

            int report() const {
                std::printf("%s scenarios=%d largest double=%.3e largest float=%.3e\n", name, count, worst_d, worst_f);
                return failing;
            }
        };


        // ---- tap.touche~ -------------------------------------------------------------------

        constexpr std::size_t           k_touche_frames = 9600;
        constexpr std::array<double, 5> k_positions     = {{0.2, 0.4527, 0.75, 1.0, 0.6}};

        /// A CatTools key over `in`, `in_ch` samples a frame, its spec `spec_at(change)` before blocks
        /// 0, 30, 60, 90 and 120.
        template <typename Object, typename SpecAt>
        std::vector<double> touche_output(double rate, const std::vector<double>& x, std::size_t in_ch,
                                          SpecAt spec_at) {
            using S               = typename Object::value_type;
            auto           object = std::make_unique<Object>();
            std::vector<S> in(x.begin(), x.end());
            std::vector<S> out(x.size() / in_ch);
            for (std::size_t b = 0; b * k_block < out.size(); ++b) {
                if (b % 30 == 0) {
                    const auto p = spec_at(b / 30);
                    if (b == 0) {
                        static_cast<void>(object->prepare(rate, p));
                    }
                    else {
                        static_cast<void>(object->set(p));
                    }
                }
                object->process(catenae::span<const S>(in.data() + b * k_block * in_ch, k_block * in_ch),
                                catenae::span<S>(out.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }

        int compare_touche() {
            tally t{"touche"};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                const std::vector<double> x = noise(k_touche_frames);
                for (int variant = 0; variant < 3; ++variant) {
                    const auto mode = variant == 1 ? cattools::touche_mode::force : cattools::touche_mode::displacement;
                    const auto spec_at = [&](std::size_t change) {
                        cattools::touche_spec s{};
                        s.mode     = mode;
                        s.position = k_positions[change % k_positions.size()];
                        return s;
                    };
                    tap::tools::touche::key kernel;
                    kernel.set_mode(variant == 1 ? tap::tools::touche::mode_force
                                                 : tap::tools::touche::mode_displacement);
                    std::vector<double> reference(k_touche_frames);

                    if (variant < 2) {
                        for (std::size_t n = 0; n < k_touche_frames; ++n) {
                            const std::size_t b = n / k_block;
                            if (n % k_block == 0 && b % 30 == 0) {
                                kernel.set_position(spec_at(b / 30).position);
                                if (b == 0) {
                                    kernel.prepare(rate);
                                }
                            }
                            reference[n] = kernel.process(x[n]);
                        }
                        const double d =
                            largest_distance(touche_output<cattools::touche<double>>(rate, x, 1, spec_at), reference);
                        const double f =
                            largest_distance(touche_output<cattools::touche<float>>(rate, x, 1, spec_at), reference);
                        t.add(rate, variant, d, f);
                    }
                    else {
                        // The position a signal: a sine from below the floor to past full press.
                        std::vector<double> in(2 * k_touche_frames);
                        kernel.prepare(rate);
                        for (std::size_t n = 0; n < k_touche_frames; ++n) {
                            const double p =
                                0.55
                                + 0.55 * std::sin(2.0 * 3.14159265358979323846 * 3.0 * static_cast<double>(n) / rate);
                            in[2 * n]     = x[n];
                            in[2 * n + 1] = p;
                            reference[n]  = kernel.process(x[n], p);
                        }
                        const auto   at = [](std::size_t) { return cattools::touche_spec{}; };
                        const double d  = largest_distance(
                            touche_output<cattools::touche<double, 1, true>>(rate, in, 2, at), reference);
                        const double f = largest_distance(
                            touche_output<cattools::touche<float, 1, true>>(rate, in, 2, at), reference);
                        t.add(rate, variant, d, f);
                    }
                }
            }
            return t.report();
        }

    } // namespace


    int compare_ondes() {
        return compare_touche();
    }

} // namespace cattools_compare
