/// @file compare_with_taptools.cpp
/// @brief CatTools' objects against TapTools' own kernels, sample for sample.
///
/// Each scenario runs one object and the kernel it replaces over the same input, 7,680 frames of
/// noise in blocks of 64, with three changes of parameters on the way, at 44.1, 48 and 96 kHz. A
/// change is set before a block in both, at once (smoothing 0): TapTools' ramps and catenae's do
/// not follow one law, so a ramp is compared by the battery, not here. It prints, for each
/// scenario, the largest distance of the `double` object and of the `float` one from TapTools'
/// `double` kernel, and fails a scenario whose `double` distance passes the bound below.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/svf.h>

#include "cattools/svf.h"

namespace {

    constexpr std::size_t k_frames = 7680;
    constexpr std::size_t k_block  = 64;

    /// The largest distance a `double` object may stand from TapTools' `double` kernel. They are
    /// the same filter by the same equations; the distance is the roundings of `tan`, `a1` and the
    /// mixes, which each computes in its own order.
    constexpr double k_double_bound = 1e-12;


    /// Deterministic noise in [-0.5, 0.5): xorshift64*.
    std::vector<double> noise(std::size_t frames) {
        std::vector<double> out(frames);
        std::uint64_t       s = 0x9e3779b97f4a7c15ull;
        for (double& x : out) {
            s ^= s >> 12u;
            s ^= s << 25u;
            s ^= s >> 27u;
            x = static_cast<double>((s * 0x2545f4914f6cdd1dull) >> 11u) / 9007199254740992.0 - 0.5;
        }
        return out;
    }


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
    std::vector<double> cattools_output(cattools::svf_mode mode, int order, double rate, const std::vector<double>& x) {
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
                    static_cast<void>(filter->prepare(rate, p));
                }
                else {
                    static_cast<void>(filter->set(p));
                }
            }
            filter->process(catenae::span<const S>(in.data() + b * k_block, k_block),
                            catenae::span<S>(out.data() + b * k_block, k_block));
        }
        std::copy(out.begin(), out.end(), y.begin());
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


    double largest_distance(const std::vector<double>& a, const std::vector<double>& b) {
        double d = 0.0;
        for (std::size_t n = 0; n < a.size(); ++n) {
            d = std::max(d, std::abs(a[n] - b[n]));
        }
        return d;
    }

    constexpr const char* k_mode_names[] = {"lowpass", "highpass", "bandpass", "notch",     "peak",
                                            "allpass", "morph",    "bell",     "low_shelf", "high_shelf"};

} // namespace


int main() {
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
    std::printf("scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);
    std::printf("CATTOOLS_COMPARE scenarios_failing=%d\n", failing);
    return failing == 0 ? 0 : 1;
}
