/// @file test_fourpole.cpp
/// @brief tap.fourpole~'s promises: in `double` each frame is the Max object's ladder, written
/// again here from its source, to the bit, through a new design; `float` stands near it; it passes
/// a low tone and cuts a high one; and a clear empties the ladders.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/fourpole.h"

namespace {

    constexpr double k_rate = 48000.0;
    constexpr double k_pi   = 3.14159265358979323846;


    /// The Max object's ladder, as its source writes it.
    struct wrapper {
        double in1 = 0, in2 = 0, in3 = 0, in4 = 0;
        double out1 = 0, out2 = 0, out3 = 0, out4 = 0;
        double f = 0, fb = 0;

        void set(double frequency, double q) {
            double ff = (frequency / (k_rate * 0.5)) * 1.16;
            ff        = std::clamp(ff, 0.0, 0.999);
            f         = ff;
            fb        = std::clamp(q, 0.0, 1.0) * 4.0 * (1.0 - 0.15 * ff * ff);
        }

        double tick(double x) {
            x -= out4 * fb;
            x *= 0.35013 * (f * f) * (f * f);
            out1 = x + 0.3 * in1 + (1.0 - f) * out1;
            in1  = x;
            out2 = out1 + 0.3 * in2 + (1.0 - f) * out2;
            in2  = out1;
            out3 = out2 + 0.3 * in3 + (1.0 - f) * out3;
            in3  = out2;
            out4 = out3 + 0.3 * in4 + (1.0 - f) * out4;
            in4  = out3;
            return out4;
        }
    };


    /// Stereo noise.
    std::vector<double> noise(std::size_t frames) {
        std::vector<double> x(2 * frames);
        std::uint64_t       s = 0x2545f4914f6cdd1dull;
        for (double& v : x) {
            s ^= s >> 12u;
            s ^= s << 25u;
            s ^= s >> 27u;
            v = static_cast<double>((s * 0x2545f4914f6cdd1dull) >> 11u) / 9007199254740992.0 - 0.5;
        }
        return x;
    }


    template <typename S>
    std::vector<S> filtered(const std::vector<double>& x, double hz, double q, double later_hz, double later_q) {
        using stage_type                 = cattools::fourpole_stage<S>;
        auto                       stage = *stage_type::from_spec({hz, q, 0, k_rate});
        typename stage_type::state st{};
        catenae::no_workspace      none{};
        stage.reset(st);
        std::vector<S> in(x.size());
        for (std::size_t i = 0; i < x.size(); ++i) {
            in[i] = static_cast<S>(x[i]);
        }
        std::vector<S>    y(in.size());
        const std::size_t half = in.size() / 2;
        stage.run(st, none, catenae::span<const S>(in.data(), half), catenae::span<S>(y.data(), half));
        stage.set_design(*stage_type::design_type::from_spec({later_hz, later_q, 0, k_rate}));
        stage.run(st, none, catenae::span<const S>(in.data() + half, half), catenae::span<S>(y.data() + half, half));
        return y;
    }

} // namespace


TEST(fourpole, InDoubleEachFrameIsTheMaxObjectsLadder) {
    const auto x = noise(4000);
    const auto y = filtered<double>(x, 1200.0, 0.85, 5000.0, 0.3);
    wrapper    left;
    wrapper    right;
    left.set(1200.0, 0.85);
    right.set(1200.0, 0.85);
    for (std::size_t n = 0; n < 4000; ++n) {
        if (n == 2000) {
            left.set(5000.0, 0.3);
            right.set(5000.0, 0.3);
        }
        ASSERT_EQ(y[2 * n], left.tick(x[2 * n])) << n;
        ASSERT_EQ(y[2 * n + 1], right.tick(x[2 * n + 1])) << n;
    }
    const auto f       = filtered<float>(x, 1200.0, 0.85, 5000.0, 0.3);
    double     largest = 0.0;
    for (std::size_t n = 0; n < y.size(); ++n) {
        largest = std::max(largest, std::abs(static_cast<double>(f[n]) - y[n]));
    }
    EXPECT_LT(largest, 1e-5);
}


TEST(fourpole, ItPassesALowToneAndCutsAHighOne) {
    const auto level = [](double hz) {
        std::vector<double> x(2 * 24000);
        for (std::size_t n = 0; n < 24000; ++n) {
            x[2 * n]     = std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate);
            x[2 * n + 1] = x[2 * n];
        }
        const auto y    = filtered<double>(x, 1000.0, 0.0, 1000.0, 0.0);
        double     peak = 0.0;
        for (std::size_t n = 12000; n < 24000; ++n) {
            peak = std::max(peak, std::abs(y[2 * n]));
        }
        return peak;
    };
    EXPECT_GT(level(100.0), 0.3);
    EXPECT_LT(level(10000.0), 0.01);
}


TEST(fourpole, AClearEmptiesTheLadders) {
    using stage_type = cattools::fourpole_stage<double>;
    cattools::fourpole_spec spec{1000.0, 0.5, 0, k_rate};
    auto                    stage = *stage_type::from_spec(spec);
    stage_type::state       st{};
    catenae::no_workspace   none{};
    stage.reset(st);
    const std::vector<double> loud(256, 0.9);
    std::vector<double>       y(256);
    stage.run(st, none, catenae::span<const double>(loud), catenae::span<double>(y));
    spec.clears = 1;
    stage.set_design(*stage_type::design_type::from_spec(spec));
    const std::vector<double> quiet(2, 0.0);
    stage.run(st, none, catenae::span<const double>(quiet), catenae::span<double>(y.data(), 2));
    EXPECT_EQ(y[0], 0.0);
    EXPECT_EQ(y[1], 0.0);
}


TEST(fourpole, TheDesignerRefusesANumberNotFiniteAndARateNotAboveZero) {
    EXPECT_EQ(
        cattools::fourpole_stage<float>::from_spec({std::numeric_limits<double>::infinity(), 0.0, 0, k_rate}).error(),
        catenae::status::invalid_argument);
    EXPECT_EQ(cattools::fourpole_stage<float>::from_spec({1000.0, 0.0, 0, 0.0}).error(), catenae::status::out_of_range);
}
