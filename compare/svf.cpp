/// @file svf.cpp
/// @brief The svf against TapTools' own kernel, sample for sample.
///
/// Each scenario runs one object and the kernel it replaces over the same input, 7,680 frames of
/// noise in buffers of 64, with three changes of parameters on the way, at 44.1, 48 and 96 kHz. A
/// change is set before a buffer in both, at once (smoothing 0): TapTools' ramps and catenae's do
/// not follow one law, so a ramp is compared by the battery, not here. It prints, for each
/// scenario, the largest distance of the `double` object and of the `float` one from TapTools'
/// `double` kernel, and fails a scenario whose `double` distance passes the bound below. Then the
/// same with the cutoff a signal, TapTools' `process(x, cutoff_hz)`, swept and past both ends of
/// its range: in `float` the cutoff stops at catenae's lowest corner, 1e-4 of the rate, where
/// TapTools' reaches 1 Hz, which is most of the `float` distance there.
//
// Copyright 2026 Timothy Place

#include "cattools/svf.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/svf.h>

#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr std::size_t k_frames = 7680;

        /// The `double` bound with the cutoff a signal. catenae's `g` is a fit of the control, not
        /// TapTools' tan, and is within 2e-7 of it here (the sweep without its stretch below 1 Hz);
        /// at 96 kHz catenae narrows a shelf's range, a low shelf that boosts or a high shelf that
        /// cuts reaching 1.1 to 1.9 Hz and not 1 Hz, which the stretch below 1 Hz finds: 4.1e-5.
        constexpr double k_signal_bound = 1e-4;


        struct changes {
            double frequency, resonance, morph, gain;
        };

        constexpr std::array<changes, 4> k_changes = {{
            {1000.0, 0.2, 0.1, 6.0},
            {250.0, 0.7, 0.6, -9.0},
            {8000.0, 0.0, 0.9, 18.0},
            {3000.0, 0.5, 0.35, -3.0},
        }};


        /// CatTools' object of S over `x`, the changes before blocks 0, 30, 60 and 90.
        template <typename S>
        std::vector<double> cattools_output(cattools::svf_mode mode, int order, double rate,
                                            const std::vector<double>& x) {
            auto                 filter = std::make_unique<cattools::svf<S>>();
            cattools::svf_params p{mode, order};
            p.smooth = 0.0;
            std::vector<S>      in(x.begin(), x.end());
            std::vector<S>      out(x.size());
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_changes.size()) {
                    const changes& c = k_changes[b / 30];
                    p.frequency      = c.frequency;
                    p.resonance      = c.resonance;
                    p.morph          = c.morph;
                    p.gain           = c.gain;
                    if (b == 0) {
                        static_cast<void>(filter->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(filter->set(p.with_rate_hz(rate)));
                    }
                }
                filter->process(catenae::span<const S>(in.data() + b * k_block, k_block),
                                catenae::span<S>(out.data() + b * k_block, k_block));
            }
            std::copy(out.begin(), out.end(), y.begin());
            return y;
        }


        /// A cutoff signal in Hz: a sweep of three octaves and a half up and down, twice, past
        /// the ends of TapTools' range for a stretch at each end.
        std::vector<double> cutoff_signal(std::size_t frames) {
            std::vector<double> hz(frames);
            for (std::size_t n = 0; n < frames; ++n) {
                const double ph = static_cast<double>(n) / static_cast<double>(frames);
                hz[n]           = 120.0 * std::exp2(3.5 - 3.5 * std::cos(2.0 * 3.141592653589793 * 2.0 * ph));
                if (ph > 0.20 && ph < 0.22) {
                    hz[n] = 0.25; // below 1 Hz
                }
                if (ph > 0.70 && ph < 0.72) {
                    hz[n] = 30000.0; // above 20 kHz
                }
            }
            return hz;
        }


        /// CatTools' object of S with its cutoff the signal `hz`, the other changes as above.
        template <typename S>
        std::vector<double> cattools_signal_output(cattools::svf_mode mode, int order, double rate,
                                                   const std::vector<double>& x, const std::vector<double>& hz) {
            auto                 filter = std::make_unique<cattools::svf<S>>();
            cattools::svf_params p{mode, order};
            p.smooth = 0.0;
            p.cutoff = cattools::svf_cutoff::signal;
            std::vector<S> in(x.begin(), x.end());
            std::vector<S> cut(hz.begin(), hz.end());
            std::vector<S> out(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_changes.size()) {
                    const changes& c = k_changes[b / 30];
                    p.frequency      = c.frequency;
                    p.resonance      = c.resonance;
                    p.morph          = c.morph;
                    p.gain           = c.gain;
                    if (b == 0) {
                        static_cast<void>(filter->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(filter->set(p.with_rate_hz(rate)));
                    }
                }
                filter->process(catenae::span<const S>(in.data() + b * k_block, k_block),
                                catenae::span<S>(out.data() + b * k_block, k_block),
                                catenae::span<const S>(cut.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }


        /// TapTools' kernel over `x`, its cutoff the signal `hz`, the other changes as above.
        std::vector<double> taptools_signal_output(int mode, int order, double rate, const std::vector<double>& x,
                                                   const std::vector<double>& hz) {
            namespace tt = tap::tools::svf;
            tt::svf_filter filter;
            filter.set_smooth_ms(0.0);
            filter.set_mode(mode);
            filter.set_order(order);
            filter.set_circuit(tt::circuit_clean);
            filter.prepare(rate, 1);
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_changes.size()) {
                    const changes& c = k_changes[b / 30];
                    filter.set_frequency(c.frequency);
                    filter.set_resonance(c.resonance);
                    filter.set_morph(c.morph);
                    filter.set_gain(c.gain);
                }
                for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                    y[n] = filter.process(x[n], hz[n]);
                }
            }
            return y;
        }


        /// TapTools' kernel over `x`, the same changes.
        std::vector<double> taptools_output(int mode, int order, double rate, const std::vector<double>& x) {
            namespace tt = tap::tools::svf;
            tt::svf_filter filter;
            filter.set_smooth_ms(0.0);
            filter.set_mode(mode);
            filter.set_order(order);
            filter.set_circuit(tt::circuit_clean);
            filter.prepare(rate, 1);
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 30 == 0 && b / 30 < k_changes.size()) {
                    const changes& c = k_changes[b / 30];
                    filter.set_frequency(c.frequency);
                    filter.set_resonance(c.resonance);
                    filter.set_morph(c.morph);
                    filter.set_gain(c.gain);
                }
                filter.process(x.data() + b * k_block, y.data() + b * k_block, k_block);
            }
            return y;
        }


        constexpr const char* k_mode_names[] = {"lowpass", "highpass", "bandpass", "notch",     "peak",
                                                "allpass", "morph",    "bell",     "low_shelf", "high_shelf"};

    } // namespace


    int compare_svf() {
        const std::vector<double> x       = noise(k_frames);
        int                       failing = 0;
        int                       count   = 0;
        double                    worst_d = 0.0;
        double                    worst_f = 0.0;
        std::printf("%-10s %5s %6s %12s %12s\n", "mode", "order", "rate", "double", "float");
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            for (int mode = 0; mode < 10; ++mode) {
                const auto m = static_cast<cattools::svf_mode>(mode);
                for (const int order : {2, 4, 8}) {
                    if (cattools::is_eq(m) && order != 2) {
                        continue; // one section at any order
                    }
                    const std::vector<double> ref = taptools_output(mode, order, rate, x);
                    const double              d   = largest_distance(cattools_output<double>(m, order, rate, x), ref);
                    const double              f   = largest_distance(cattools_output<float>(m, order, rate, x), ref);
                    const bool                ok  = d <= k_double_bound;
                    std::printf("%-10s %5d %6.0f %12.3e %12.3e%s\n", k_mode_names[mode], order, rate, d, f,
                                ok ? "" : "  FAIL");
                    failing += ok ? 0 : 1;
                    ++count;
                    worst_d = std::max(worst_d, d);
                    worst_f = std::max(worst_f, f);
                }
            }
        }
        std::printf("svf scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);

        // The cutoff a signal: catenae's controlled filter, its g the fit of the control and not
        // TapTools' tan, so the distance is the fit's and is gated by its own bound.
        const std::vector<double> hz       = cutoff_signal(k_frames);
        int                       count_s  = 0;
        double                    worst_ds = 0.0;
        double                    worst_fs = 0.0;
        std::printf("%-10s %5s %6s %12s %12s  (cutoff a signal)\n", "mode", "order", "rate", "double", "float");
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            for (int mode = 0; mode < 10; ++mode) {
                const auto m = static_cast<cattools::svf_mode>(mode);
                for (const int order : {2, 4, 8}) {
                    if (cattools::is_eq(m) && order != 2) {
                        continue;
                    }
                    const std::vector<double> ref = taptools_signal_output(mode, order, rate, x, hz);
                    const double d  = largest_distance(cattools_signal_output<double>(m, order, rate, x, hz), ref);
                    const double f  = largest_distance(cattools_signal_output<float>(m, order, rate, x, hz), ref);
                    const bool   ok = d <= k_signal_bound;
                    std::printf("%-10s %5d %6.0f %12.3e %12.3e%s\n", k_mode_names[mode], order, rate, d, f,
                                ok ? "" : "  FAIL");
                    failing += ok ? 0 : 1;
                    ++count_s;
                    worst_ds = std::max(worst_ds, d);
                    worst_fs = std::max(worst_fs, f);
                }
            }
        }
        std::printf("svf signal scenarios=%d largest double=%.3e largest float=%.3e\n", count_s, worst_ds, worst_fs);
        return failing;
    }

} // namespace cattools_compare
