/// @file test_noise.cpp
/// @brief tap.noise~'s promises: in `double` white, pink, brown and blue are the Max object's,
/// written again here from its source, to the bit, at any seed, seed 1 Jamoma's sequence; `float`
/// stands near them; the gaussian has its mean and deviation; a new seed restarts the sources and
/// a clear empties the filters.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/noise.h"

namespace {

    using cattools::noise_color;


    /// The Max object's noise, as its source writes it.
    struct wrapper {
        int    color = 0;
        double gain  = 1.0;
        long   accum = 0;
        double b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
        double last = 0;

        double frame() {
            accum    = (accum * 3877 + 29573) % 139968;
            double s = 1.0 - (2.0 * static_cast<double>(accum) / 139968.0);
            switch (color) {
            case 1:
                b0 = 0.99886 * b0 + s * 0.0555179;
                b1 = 0.99332 * b1 + s * 0.0750759;
                b2 = 0.96900 * b2 + s * 0.1538520;
                b3 = 0.86650 * b3 + s * 0.3104856;
                b4 = 0.55000 * b4 + s * 0.5329522;
                b5 = -0.7616 * b5 - s * 0.0168980;
                b6 = s * 0.115926;
                return (b0 + b1 + b2 + b3 + b4 + b5 + b6 + s * 0.5362) * gain;
            case 2:
                s *= 0.1;
                s    = last + s;
                s    = std::clamp(s, -1.0, 1.0);
                last = s;
                return s * 0.25 * gain;
            case 3:
                s -= last;
                s    = std::clamp(s, -1.0, 1.0);
                last = s;
                return s * gain;
            default:
                return s * gain;
            }
        }
    };


    template <typename S>
    std::vector<S> drawn(const cattools::noise_spec& spec, std::size_t frames) {
        const auto                               voice = *cattools::noise_voice<S>::from_spec(spec);
        typename cattools::noise_voice<S>::state st{};
        voice.reset(st);
        std::vector<S> y(frames);
        voice.generate(st, catenae::span<S>(y));
        return y;
    }


    cattools::noise_spec spec_of(noise_color color, int seed, double gain_db) {
        cattools::noise_spec spec{};
        spec.color   = color;
        spec.seed    = seed;
        spec.gain_db = gain_db;
        return spec;
    }

} // namespace


TEST(noise, InDoubleEachColourIsTheMaxObjectsAtAnySeed) {
    for (const auto color : {noise_color::white, noise_color::pink, noise_color::brown, noise_color::blue}) {
        for (const int seed : {1, 2, 9000}) {
            const auto spec = spec_of(color, seed, -3.0);
            const auto y    = drawn<double>(spec, 20000);
            wrapper    w;
            w.color = static_cast<int>(color);
            w.gain  = std::pow(10.0, -3.0 * 0.05);
            w.accum = seed - 1;
            for (std::size_t n = 0; n < y.size(); ++n) {
                ASSERT_EQ(y[n], w.frame()) << static_cast<int>(color) << ' ' << seed << ' ' << n;
            }
            const auto f       = drawn<float>(spec, 20000);
            double     largest = 0.0;
            for (std::size_t n = 0; n < y.size(); ++n) {
                largest = std::max(largest, std::abs(static_cast<double>(f[n]) - y[n]));
            }
            EXPECT_LT(largest, 1e-5) << static_cast<int>(color);
        }
    }
}


TEST(noise, TheGaussianHasItsMeanAndDeviation) {
    auto spec      = spec_of(noise_color::gauss, 5, 12.0); // the gain is not applied
    spec.mean      = 0.25;
    spec.deviation = 0.5;
    for (const bool single : {false, true}) {
        std::vector<double> y;
        if (single) {
            const auto f = drawn<float>(spec, 200000);
            y.assign(f.begin(), f.end());
        }
        else {
            y = drawn<double>(spec, 200000);
        }
        double sum = 0.0;
        double sq  = 0.0;
        for (const double v : y) {
            sum += v;
            sq += v * v;
        }
        const double mean = sum / static_cast<double>(y.size());
        const double sd   = std::sqrt(sq / static_cast<double>(y.size()) - mean * mean);
        EXPECT_NEAR(mean, 0.25, 0.005);
        EXPECT_NEAR(sd, 0.5, 0.005);
    }
    EXPECT_EQ(drawn<double>(spec, 1000), drawn<double>(spec, 1000)); // one stream a seed
}


TEST(noise, ANewSeedRestartsTheSourcesAndAClearEmptiesTheFilters) {
    using voice_type        = cattools::noise_voice<double>;
    auto              spec  = spec_of(noise_color::pink, 3, 0.0);
    auto              voice = *voice_type::from_spec(spec);
    voice_type::state st{};
    voice.reset(st);
    wrapper w;
    w.color             = 1;
    w.accum             = 2;
    const auto compared = [&] {
        std::vector<double> y(500);
        voice.generate(st, catenae::span<double>(y));
        for (std::size_t n = 0; n < y.size(); ++n) {
            ASSERT_EQ(y[n], w.frame()) << n;
        }
    };
    compared();
    spec.seed = 4; // the source restarts, the filters kept
    voice.set_design(*voice_type::design_type::from_spec(spec));
    w.accum = 3;
    compared();
    spec.clears = 1; // the filters empty, the source runs on
    voice.set_design(*voice_type::design_type::from_spec(spec));
    w.b0 = w.b1 = w.b2 = w.b3 = w.b4 = w.b5 = w.b6 = 0.0;
    compared();
}


TEST(noise, TheDesignerHoldsTheSeedAndDeviationAndRefuses) {
    auto spec      = spec_of(noise_color::white, -5, 0.0);
    spec.deviation = 3.0;
    const auto d   = *cattools::noise_voice<float>::design_type::from_spec(spec);
    EXPECT_EQ(d.seed, 1);
    EXPECT_EQ(d.deviation, 1.0f);
    spec.gain_db = std::numeric_limits<double>::infinity();
    EXPECT_EQ(cattools::noise_voice<float>::from_spec(spec).error(), catenae::status::invalid_argument);
    EXPECT_EQ(cattools::noise_voice<float>::from_spec(cattools::noise_spec{}.with_rate_hz(0.0)).error(),
              catenae::status::out_of_range);
}
