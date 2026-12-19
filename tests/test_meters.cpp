/// @file test_meters.cpp
/// @brief tap.width~'s and tap.zerox~'s promises: a pulse's width in milliseconds, held until the
/// next, the Max object's expression in `double`; and the crossings over the last window with a
/// mark on each.
//
// Copyright 2026 Timothy Place

#include <array>
#include <cstddef>
#include <limits>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/meters.h"

namespace {

    template <typename T>
    class meter_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(meter_formats, formats, ); // the empty name generator: Clang asks for the third argument


    /// A pulse of 441 frames above 0 and one of 100, each followed by 10 frames at -1.
    template <typename S>
    std::array<S, 561> pulses() {
        std::array<S, 561> x{};
        for (std::size_t n = 0; n < x.size(); ++n) {
            x[n] = n < 441 || (n >= 451 && n < 551) ? S(0.5) : S(-1);
        }
        return x;
    }

} // namespace


TYPED_TEST(meter_formats, AWidthIsItsPulsesMillisecondsHeldUntilTheNext) {
    using sample                     = TypeParam;
    using stage_type                 = cattools::width_stage<sample>;
    auto                       stage = *stage_type::from_spec(cattools::width_spec{}.with_rate_hz(44100.0));
    typename stage_type::state st{};
    catenae::no_workspace      none{};
    const auto                 x = pulses<sample>();
    std::array<sample, 561>    y{};
    stage.run(st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
    const double before = static_cast<double>(y[440]);
    const double first  = static_cast<double>(y[441]);
    const double during = static_cast<double>(y[550]);
    const double second = static_cast<double>(y[560]);
    EXPECT_EQ(before, 0.0); // none measured yet
    EXPECT_NEAR(first, 10.0, 1e-5);
    EXPECT_EQ(first, during); // held through the next pulse
    EXPECT_NEAR(second, 100000.0 / 44100.0, 1e-5);
    if constexpr (std::is_same<sample, double>::value) {
        EXPECT_EQ(first, (1000.0 * 441.0) / 44100.0); // the Max object's expression
        EXPECT_EQ(second, (1000.0 * 100.0) / 44100.0);
    }
}


TYPED_TEST(meter_formats, ZeroxCountsTheLastWindowsCrossingsAndMarksEach) {
    using sample                     = TypeParam;
    using stage_type                 = cattools::zerox_stage<sample>;
    auto                       stage = *stage_type::from_spec({1000});
    typename stage_type::state st{};
    catenae::no_workspace      none{};
    std::vector<sample>        x(2500);
    for (std::size_t n = 0; n < x.size(); ++n) {
        x[n] = (n / 50) % 2 == 0 ? sample(0.5) : sample(-0.5); // a crossing each 50 frames
    }
    std::vector<sample> y(2 * x.size());
    stage.run(st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
    EXPECT_EQ(y[2 * 998], sample(0)); // the first window not yet done
    EXPECT_EQ(y[2 * 999], static_cast<sample>(20) * static_cast<sample>(1.0 / 1000.0));
    EXPECT_EQ(y[2 * 2499], y[2 * 1999]);
    std::size_t marks = 0;
    for (std::size_t n = 0; n < x.size(); ++n) {
        const bool crossing = n == 0 || (n % 50 == 0);
        EXPECT_EQ(y[2 * n + 1], crossing ? sample(1) : sample(0)) << n;
        marks += crossing ? 1u : 0u;
    }
    EXPECT_EQ(marks, 50u);
    EXPECT_EQ(stage.tail_frames(), 2000u);
    EXPECT_EQ(stage_type::from_spec({0})->design().size, 1); // a window is at least a frame
}


TEST(meters, TheRateIsRefusedWhereItIsNotFiniteOrNotAboveZero) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(cattools::width_stage<float>::from_spec({nan}).error(), catenae::status::invalid_argument);
    EXPECT_EQ(cattools::zerox_stage<float>::from_spec({100, 0.0}).error(), catenae::status::out_of_range);
}
