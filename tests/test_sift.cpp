/// @file test_sift.cpp
/// @brief tap.sift~'s promises in its signal mode: a frame equal to the value is the last other
/// frame, 0 before any, every other passes, and a new value keeps the frame held.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/sift.h"

namespace {

    template <typename T>
    class sift_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(sift_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(sift_formats, AFrameEqualToTheValueIsTheLastOtherFrame) {
    using sample                     = TypeParam;
    using stage_type                 = cattools::sift_stage<sample>;
    auto                       stage = *stage_type::from_spec({0.5});
    typename stage_type::state st{};
    catenae::no_workspace      none{};
    const sample               nan = std::numeric_limits<sample>::quiet_NaN();
    const std::vector<sample>  in{sample(0.5), sample(0.25), sample(0.5), sample(0.5), sample(-1), nan, sample(0.5)};
    std::vector<sample>        y(in.size());
    stage.run(st, none, catenae::span<const sample>(in), catenae::span<sample>(y));
    EXPECT_EQ(y[0], sample(0)); // none yet
    EXPECT_EQ(y[1], sample(0.25));
    EXPECT_EQ(y[2], sample(0.25));
    EXPECT_EQ(y[3], sample(0.25));
    EXPECT_EQ(y[4], sample(-1));
    EXPECT_TRUE(std::isnan(y[5])); // never equal: it passes
    EXPECT_TRUE(std::isnan(y[6]));
    stage.set_design(*stage_type::design_type::from_spec({-1.0}));
    const std::vector<sample> more{sample(-1), sample(0.5)};
    stage.run(st, none, catenae::span<const sample>(more), catenae::span<sample>(y.data(), 2));
    EXPECT_TRUE(std::isnan(y[0])); // the held frame kept
    EXPECT_EQ(y[1], sample(0.5));
}


TEST(sift, TheRateIsRefusedWhereItIsNotFiniteOrNotAboveZero) {
    EXPECT_EQ(cattools::sift_stage<float>::from_spec({0.0, std::numeric_limits<double>::quiet_NaN()}).error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(cattools::sift_stage<float>::from_spec({0.0, 0.0}).error(), catenae::status::out_of_range);
}
