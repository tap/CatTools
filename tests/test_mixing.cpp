/// @file test_mixing.cpp
/// @brief tap.crossfade~'s, tap.pan~'s and tap.split~'s promises: the Max objects' expressions for
/// each shape, a position held to its range and 0 for not a number, the held form at the last
/// frame's value until a new design's takes over, and the split's limits both included.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/mixing.h"

namespace {

    constexpr double k_half_pi = 1.57079632679489661923;


    template <typename T>
    class mixing_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(mixing_formats, formats, ); // the empty name generator: Clang asks for the third argument


    /// The crossfade of `shape` over A = 0.75 and B = -0.5 at each of `positions`.
    template <typename S>
    std::vector<S> crossfaded(cattools::crossfade_shape shape, const std::vector<S>& positions) {
        auto                                         stage = *cattools::crossfade_stage<S>::from_spec({shape, 0.5});
        typename cattools::crossfade_stage<S>::state st{};
        catenae::no_workspace                        none{};
        stage.reset(st);
        std::vector<S> in;
        for (std::size_t n = 0; n < positions.size(); ++n) {
            in.push_back(S(0.75));
            in.push_back(S(-0.5));
        }
        std::vector<S> out(positions.size());
        stage.run(st, none, catenae::span<const S>(in), catenae::span<S>(out), catenae::span<const S>(positions));
        return out;
    }

} // namespace


TYPED_TEST(mixing_formats, ACrossfadeIsTheMaxObjectsExpression) {
    using sample = TypeParam;
    const std::vector<sample> p{sample(0), sample(0.25), sample(0.5), sample(0.9), sample(1)};
    const auto                power  = crossfaded(cattools::crossfade_shape::equal_power, p);
    const auto                linear = crossfaded(cattools::crossfade_shape::linear, p);
    for (std::size_t n = 0; n < p.size(); ++n) {
        const sample rad = p[n] * static_cast<sample>(k_half_pi);
        EXPECT_EQ(power[n], sample(0.75) * std::cos(rad) + sample(-0.5) * std::sin(rad)) << n;
        EXPECT_EQ(linear[n], sample(0.75) * (sample(1) - p[n]) + sample(-0.5) * p[n]) << n;
    }
    EXPECT_EQ(power.front(), sample(0.75));
    EXPECT_EQ(linear.back(), sample(-0.5));
}


TYPED_TEST(mixing_formats, ACrossfadesPositionIsHeldToItsRangeAndNotANumberIsA) {
    using sample = TypeParam;
    const std::vector<sample> p{sample(-3), sample(2), std::numeric_limits<sample>::quiet_NaN()};
    const auto                y = crossfaded(cattools::crossfade_shape::linear, p);
    EXPECT_EQ(y[0], sample(0.75));
    EXPECT_EQ(y[1], sample(-0.5));
    EXPECT_EQ(y[2], sample(0.75));
}


TYPED_TEST(mixing_formats, HeldCarriesTheLastFramesPositionUntilANewDesignsTakesOver) {
    using sample                     = TypeParam;
    using stage_type                 = cattools::crossfade_stage<sample>;
    auto                       stage = *stage_type::from_spec({cattools::crossfade_shape::linear, 0.5});
    typename stage_type::state st{};
    catenae::no_workspace      none{};
    stage.reset(st);
    const std::vector<sample> in{sample(1), sample(0), sample(1), sample(0)};
    std::vector<sample>       out(2);
    stage.run_held(st, none, catenae::span<const sample>(in), catenae::span<sample>(out));
    EXPECT_EQ(out[0], sample(0.5)); // the design's before any frame
    const std::vector<sample> p{sample(0.25), sample(0.125)};
    stage.run(st, none, catenae::span<const sample>(in), catenae::span<sample>(out), catenae::span<const sample>(p));
    stage.run_held(st, none, catenae::span<const sample>(in), catenae::span<sample>(out));
    EXPECT_EQ(out[0], sample(0.875)); // the last frame's
    EXPECT_EQ(out[1], sample(0.875));
    stage.set_design(*stage_type::design_type::from_spec({cattools::crossfade_shape::linear, 1.0}));
    stage.run_held(st, none, catenae::span<const sample>(in), catenae::span<sample>(out));
    EXPECT_EQ(out[0], sample(0)); // the new design's
}


TYPED_TEST(mixing_formats, APanIsTheMaxObjectsExpressionForEachShape) {
    using sample     = TypeParam;
    using stage_type = cattools::pan_stage<sample>;
    const std::vector<sample> p{sample(-1), sample(-0.5), sample(0), sample(0.3), sample(1)};
    const std::vector<sample> in(p.size(), sample(0.5));
    for (const auto shape :
         {cattools::pan_shape::linear, cattools::pan_shape::square_root, cattools::pan_shape::equal_power}) {
        auto                       stage = *stage_type::from_spec({shape, 0.0});
        typename stage_type::state st{};
        catenae::no_workspace      none{};
        stage.reset(st);
        std::vector<sample> out(2 * p.size());
        stage.run(st, none, catenae::span<const sample>(in), catenae::span<sample>(out),
                  catenae::span<const sample>(p));
        for (std::size_t n = 0; n < p.size(); ++n) {
            const sample s = sample(0.5) * (p[n] + sample(1));
            sample       l = sample(1) - s;
            sample       r = s;
            if (shape == cattools::pan_shape::square_root) {
                l = std::sqrt(sample(1) - s);
                r = std::sqrt(s);
            }
            else if (shape == cattools::pan_shape::equal_power) {
                l = std::cos(s * static_cast<sample>(k_half_pi));
                r = std::sin(s * static_cast<sample>(k_half_pi));
                EXPECT_NEAR(static_cast<double>(l * l + r * r), 1.0, 1e-6);
            }
            EXPECT_EQ(out[2 * n], sample(0.5) * l) << n;
            EXPECT_EQ(out[2 * n + 1], sample(0.5) * r) << n;
        }
        EXPECT_EQ(out[0], sample(0.5)); // hard left
        EXPECT_EQ(out[1], sample(0));
    }
}


TYPED_TEST(mixing_formats, ASplitSendsItsRangeBothLimitsIncludedToItsFirstOutput) {
    using sample                     = TypeParam;
    using stage_type                 = cattools::split_stage<sample>;
    auto                       stage = *stage_type::from_spec({-0.5, 0.25});
    typename stage_type::state st{};
    catenae::no_workspace      none{};
    const std::vector<sample>  in{sample(-0.5), sample(0.25), sample(0),
                                 sample(0.3),  sample(-0.6), std::numeric_limits<sample>::quiet_NaN()};
    std::vector<sample>        out(3 * in.size());
    stage.run(st, none, catenae::span<const sample>(in), catenae::span<sample>(out));
    for (std::size_t n = 0; n < 3; ++n) {
        EXPECT_EQ(out[3 * n], in[n]) << n;
        EXPECT_EQ(out[3 * n + 1], sample(0)) << n;
        EXPECT_EQ(out[3 * n + 2], sample(1)) << n;
    }
    for (std::size_t n = 3; n < 5; ++n) {
        EXPECT_EQ(out[3 * n], sample(0)) << n;
        EXPECT_EQ(out[3 * n + 1], in[n]) << n;
        EXPECT_EQ(out[3 * n + 2], sample(0)) << n;
    }
    EXPECT_TRUE(std::isnan(out[16])); // not a number is outside
    EXPECT_EQ(out[17], sample(0));
}


TEST(mixing, TheDesignersRefuseANumberNotFiniteAndARateNotAboveZero) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(cattools::crossfade_stage<float>::from_spec({cattools::crossfade_shape::linear, nan}).error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(cattools::pan_stage<float>::from_spec(cattools::pan_spec{}.with_rate_hz(0.0)).error(),
              catenae::status::out_of_range);
    EXPECT_EQ(cattools::split_stage<double>::from_spec({0.0, nan}).error(), catenae::status::invalid_argument);
    EXPECT_TRUE(cattools::crossfade_stage<double>::from_spec({cattools::crossfade_shape::linear, 4.0}));
}
