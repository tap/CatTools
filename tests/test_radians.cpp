/// @file test_radians.cpp
/// @brief tap.radians~'s promises: each mode is the Max object's (v times) / over, and the rate is
/// refused where it is not finite or not above 0.
//
// Copyright 2026 Timothy Place

#include <cstddef>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/radians.h"

namespace {

    constexpr double k_pi = 3.14159265358979323846;


    template <typename T>
    class radians_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(radians_formats, formats, ); // the empty name generator: Clang asks for the third argument


    template <typename S>
    S converted(cattools::radians_mode mode, S v) {
        auto                                       stage = *cattools::radians_stage<S>::from_spec({mode, 48000.0});
        typename cattools::radians_stage<S>::state st{};
        catenae::no_workspace                      none{};
        S                                          y{};
        stage.run(st, none, catenae::span<const S>(&v, 1), catenae::span<S>(&y, 1));
        return y;
    }

} // namespace


TYPED_TEST(radians_formats, EachModeIsTheMaxObjectsExpression) {
    using sample  = TypeParam;
    using mode    = cattools::radians_mode;
    const auto pi = static_cast<sample>(k_pi);
    EXPECT_EQ(converted(mode::hz_to_radians, sample(1000)),
              (sample(1000) * static_cast<sample>(k_pi / 24000.0)) / sample(1));
    EXPECT_EQ(converted(mode::radians_to_hz, sample(1)), (sample(1) * sample(48000)) / static_cast<sample>(2.0 * k_pi));
    EXPECT_EQ(converted(mode::degrees_to_radians, sample(90)), (sample(90) * pi) / sample(180));
    EXPECT_EQ(converted(mode::radians_to_degrees, sample(1)), (sample(1) * sample(180)) / pi);
    EXPECT_NEAR(static_cast<double>(converted(mode::hz_to_radians, sample(12000))), k_pi / 2.0, 1e-6);
    EXPECT_NEAR(static_cast<double>(converted(mode::radians_to_degrees, pi)), 180.0, 1e-4);
}


TEST(radians, TheRateIsRefusedWhereItIsNotFiniteOrNotAboveZero) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(cattools::radians_stage<float>::from_spec({cattools::radians_mode::hz_to_radians, nan}).error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(cattools::radians_stage<float>::from_spec({cattools::radians_mode::hz_to_radians, -1.0}).error(),
              catenae::status::out_of_range);
}
