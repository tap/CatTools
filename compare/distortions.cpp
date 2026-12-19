/// @file distortions.cpp
/// @brief The overdrive, the fuzz and the svf's driven circuit against TapTools' own kernels.
///
/// Each scenario runs one object and the kernel it replaces over the same input, 7,680 frames of
/// noise in buffers of 64, with three changes of parameters on the way, at 44.1, 48 and 96 kHz and
/// each factor (and for the overdrive each body, for the fuzz each edge, for the svf each mode and
/// order). A change is set before a buffer in both, at once (smoothing 0): TapTools ramps its
/// parameters and CatTools the numbers made of them, so a ramp is compared by the battery, not
/// here. It prints, for each kind, the largest distance of the `double` object and of the `float`
/// one from TapTools' `double` kernel, and fails a scenario whose `double` distance passes the
/// bound. The svf's driven circuit runs again with its cutoff a signal, a sweep of 120 Hz to 11 kHz
/// with a stretch below 1 Hz and one above 20 kHz, TapTools' `process(x, cutoff_hz)` against the
/// object whose cutoff is catenae's control, given in Hz: the host's Hz to a fraction of Nyquist
/// and the stage's way back are two roundings, so its `double` distance has a bound of its own.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <type_traits>
#include <vector>

#include <taptools/fuzz.h>
#include <taptools/overdrive.h>
#include <taptools/svf.h>

#include "cattools/fuzz.h"
#include "cattools/overdrive.h"
#include "cattools/svf_driven.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr std::size_t k_frames = 7680;


        /// A CatTools host `Object` over `x`, the spec `spec_at(change)` before blocks 0, 30, 60
        /// and 90.
        template <typename Object, typename SpecAt>
        std::vector<double> cattools_output(double rate, const std::vector<double>& x, SpecAt spec_at,
                                            const std::vector<double>& hz = {}) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            std::vector<sample> cutoff(hz.begin(), hz.end());
            std::vector<sample> out(x.size());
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
                const catenae::span<const sample> from(in.data() + b * k_block, k_block);
                const catenae::span<sample>       to(out.data() + b * k_block, k_block);
                if constexpr (Object::takes_control) {
                    object->process(from, to, catenae::span<const sample>(cutoff.data() + b * k_block, k_block));
                }
                else {
                    object->process(from, to);
                }
            }
            return std::vector<double>(out.begin(), out.end());
        }


        /// TapTools' kernel `kernel` over `x`, `set(kernel, change)` before blocks 0, 30, 60 and 90.
        template <typename Kernel, typename Set>
        std::vector<double> taptools_output(Kernel& kernel, const std::vector<double>& x, Set set,
                                            const std::vector<double>& hz = {}) {
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < 4) {
                    set(kernel, b / 30);
                }
                if constexpr (std::is_same<Kernel, tap::tools::svf::svf_filter>::value) {
                    if (!hz.empty()) {
                        for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                            y[n] = kernel.process(x[n], hz[n]);
                        }
                        continue;
                    }
                }
                kernel.process(x.data() + b * k_block, y.data() + b * k_block, k_block);
            }
            return y;
        }


        /// The bound on a `double` distance where the cutoff is a signal.
        constexpr double k_signal_bound = 1e-9;


        /// A cutoff that sweeps 120 Hz to 11 kHz twice, below 1 Hz for a stretch and above 20 kHz
        /// for another.
        std::vector<double> cutoff_signal(std::size_t frames) {
            std::vector<double> hz(frames);
            for (std::size_t n = 0; n < frames; ++n) {
                const double ph = static_cast<double>(n) / static_cast<double>(frames);
                hz[n]           = 120.0 * std::exp2(3.25 - 3.25 * std::cos(2.0 * 3.141592653589793 * 2.0 * ph));
                if (ph > 0.20 && ph < 0.22) {
                    hz[n] = 0.25;
                }
                if (ph > 0.70 && ph < 0.72) {
                    hz[n] = 30000.0;
                }
            }
            return hz;
        }


        struct tally {
            const char* name;
            double      bound   = k_double_bound;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;

            void add(double rate, int factor, int variant, double d, double f) {
                const bool ok = d <= bound;
                if (!ok) {
                    std::printf("%-10s %6.0f %d %2d %12.3e %12.3e  FAIL\n", name, rate, factor, variant, d, f);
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


        struct overdrive_change {
            double drive, asymmetry, preamp, output;
        };

        constexpr std::array<overdrive_change, 4> k_overdrive_changes = {{
            {0.7, 0.5, 3.0, -2.0},
            {0.2, 0.0, 0.0, 0.0},
            {1.0, 1.0, 12.0, -6.0},
            {0.45, 0.25, -6.0, 3.0},
        }};


        int compare_overdrive(const std::vector<double>& x) {
            tally t{"overdrive"};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                for (const int factor : {1, 2, 4, 8}) {
                    for (int b = 0; b < 3; ++b) {
                        const double body    = b == 0 ? -1.0 : b == 1 ? 0.0 : 0.6;
                        const auto   spec_at = [&](std::size_t i) {
                            const overdrive_change&  c = k_overdrive_changes[i];
                            cattools::overdrive_spec p{};
                            p.drive      = c.drive;
                            p.body       = body;
                            p.asymmetry  = c.asymmetry;
                            p.preamp     = c.preamp;
                            p.output     = c.output;
                            p.oversample = factor;
                            p.smooth     = 0.0;
                            return p;
                        };
                        auto kernel = std::make_unique<tap::tools::od::overdrive>();
                        kernel->set_smooth_ms(0.0);
                        kernel->set_oversample(factor);
                        kernel->set_body(body);
                        kernel->prepare(rate);
                        const std::vector<double> ref =
                            taptools_output(*kernel, x, [](tap::tools::od::overdrive& k, std::size_t i) {
                                const overdrive_change& c = k_overdrive_changes[i];
                                k.set_drive(c.drive);
                                k.set_asymmetry(c.asymmetry);
                                k.set_preamp(c.preamp);
                                k.set_output(c.output);
                            });
                        t.add(rate, factor, b,
                              largest_distance(cattools_output<cattools::overdrive<double>>(rate, x, spec_at), ref),
                              largest_distance(cattools_output<cattools::overdrive<float>>(rate, x, spec_at), ref));
                    }
                }
            }
            return t.report();
        }


        struct fuzz_change {
            double gain, asymmetry, bass, treble, contrast, level;
        };

        constexpr std::array<fuzz_change, 4> k_fuzz_changes = {{
            {0.8, 0.4, 0.5, -0.3, 0.6, -4.0},
            {0.3, 0.0, 0.0, 0.0, 0.35, 0.0},
            {1.0, 1.0, -1.0, 1.0, 1.0, -12.0},
            {0.55, 0.2, 0.25, 0.4, 0.0, 6.0},
        }};


        int compare_fuzz(const std::vector<double>& x) {
            tally t{"fuzz"};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                for (const int factor : {1, 2, 4, 8}) {
                    for (int e = 0; e < 3; ++e) {
                        const double edge    = 0.4 * e;
                        const auto   spec_at = [&](std::size_t i) {
                            const fuzz_change&  c = k_fuzz_changes[i];
                            cattools::fuzz_spec p{};
                            p.gain       = c.gain;
                            p.edge       = edge;
                            p.asymmetry  = c.asymmetry;
                            p.bass       = c.bass;
                            p.treble     = c.treble;
                            p.contrast   = c.contrast;
                            p.level      = c.level;
                            p.oversample = factor;
                            p.smooth     = 0.0;
                            return p;
                        };
                        auto kernel = std::make_unique<tap::tools::fuzz::pedal>();
                        kernel->set_smooth_ms(0.0);
                        kernel->set_oversample(factor);
                        kernel->set_edge(edge);
                        kernel->prepare(rate);
                        const std::vector<double> ref =
                            taptools_output(*kernel, x, [](tap::tools::fuzz::pedal& k, std::size_t i) {
                                const fuzz_change& c = k_fuzz_changes[i];
                                k.set_gain(c.gain);
                                k.set_asymmetry(c.asymmetry);
                                k.set_bass(c.bass);
                                k.set_treble(c.treble);
                                k.set_contrast(c.contrast);
                                k.set_level_db(c.level);
                            });
                        t.add(rate, factor, e,
                              largest_distance(cattools_output<cattools::fuzz<double>>(rate, x, spec_at), ref),
                              largest_distance(cattools_output<cattools::fuzz<float>>(rate, x, spec_at), ref));
                    }
                }
            }
            return t.report();
        }


        struct svf_change {
            double frequency, resonance, morph, gain, drive;
        };

        constexpr std::array<svf_change, 4> k_svf_changes = {{
            {800.0, 0.9, 0.3, 6.0, 12.0},
            {250.0, 0.4, 0.6, -6.0, 0.0},
            {6000.0, 1.0, 0.8, 3.0, 18.0},
            {2000.0, 0.97, 0.1, 0.0, -6.0},
        }};


        int compare_svf_driven(const std::vector<double>& x, bool signal) {
            namespace ts = tap::tools::svf;
            tally t{signal ? "svf driven signal" : "svf driven", signal ? k_signal_bound : k_double_bound};
            const std::vector<double> hz = signal ? cutoff_signal(x.size()) : std::vector<double>{};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                for (const int factor : {1, 2, 4}) {
                    for (const int order : {2, 4, 8}) {
                        for (int mode = 0; mode < 10; ++mode) {
                            const auto spec_at = [&](std::size_t i) {
                                const svf_change&         c = k_svf_changes[i];
                                cattools::svf_driven_spec p{};
                                p.mode       = static_cast<cattools::svf_mode>(mode);
                                p.order      = order;
                                p.frequency  = c.frequency;
                                p.resonance  = c.resonance;
                                p.morph      = c.morph;
                                p.gain       = c.gain;
                                p.drive      = c.drive;
                                p.oversample = factor;
                                p.smooth     = 0.0;
                                return p;
                            };
                            auto kernel = std::make_unique<ts::svf_filter>();
                            kernel->set_smooth_ms(0.0);
                            kernel->set_circuit(ts::circuit_driven);
                            kernel->set_oversample(factor);
                            kernel->set_mode(mode);
                            kernel->set_order(order);
                            kernel->prepare(rate);
                            const std::vector<double> ref = taptools_output(
                                *kernel, x,
                                [](ts::svf_filter& k, std::size_t i) {
                                    const svf_change& c = k_svf_changes[i];
                                    k.set_frequency(c.frequency);
                                    k.set_resonance(c.resonance);
                                    k.set_morph(c.morph);
                                    k.set_gain(c.gain);
                                    k.set_drive(c.drive);
                                },
                                hz);
                            if (signal) {
                                t.add(rate, factor, mode,
                                      largest_distance(
                                          cattools_output<cattools::svf_driven_signal<double>>(rate, x, spec_at, hz),
                                          ref),
                                      largest_distance(
                                          cattools_output<cattools::svf_driven_signal<float>>(rate, x, spec_at, hz),
                                          ref));
                            }
                            else {
                                t.add(rate, factor, mode,
                                      largest_distance(cattools_output<cattools::svf_driven<double>>(rate, x, spec_at),
                                                       ref),
                                      largest_distance(cattools_output<cattools::svf_driven<float>>(rate, x, spec_at),
                                                       ref));
                            }
                        }
                    }
                }
            }
            return t.report();
        }

    } // namespace


    int compare_distortions() {
        const std::vector<double> x = noise(k_frames);
        return compare_overdrive(x) + compare_fuzz(x) + compare_svf_driven(x, false) + compare_svf_driven(x, true);
    }

} // namespace cattools_compare
