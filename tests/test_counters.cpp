/// @file test_counters.cpp
/// @brief tap.count~'s, tap.counter~'s and tap.random~'s promises: a gate's count from `low`,
/// stopping or holding at `high`, a restart and a change of `active` taken over; a count stepped
/// on each edge from 0 and wrapping either way; and a draw within its bounds held between edges,
/// one stream a seed, restarted where the seed changes.
//
// Copyright 2026 Timothy Place

#include <cstddef>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/counters.h"

namespace {

    template <typename T>
    class counter_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(counter_formats, formats, ); // the empty name generator: Clang asks for the third argument


    /// A stage and its state, run a buffer at a time.
    template <typename Stage>
    struct running {
        using sample = typename Stage::sample_type;

        Stage                 stage;
        typename Stage::state st{};
        catenae::no_workspace none{};

        explicit running(const typename Stage::spec_type& spec)
        : stage(*Stage::from_spec(spec)) {
            stage.reset(st);
        }

        std::vector<sample> operator()(const std::vector<sample>& x) {
            std::vector<sample> y(x.size());
            stage.run(st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
            return y;
        }
    };


    template <typename S>
    std::vector<S> values(std::initializer_list<int> v) {
        std::vector<S> x;
        for (const int i : v) {
            x.push_back(static_cast<S>(i));
        }
        return x;
    }

} // namespace


TYPED_TEST(counter_formats, ACountRunsFromLowWhileItsGateIsOpenAndStopsAtHigh) {
    using sample = TypeParam;
    cattools::count_spec spec{};
    spec.low  = 10;
    spec.high = 13;
    running<cattools::count_stage<sample>> count(spec);
    EXPECT_EQ(count(values<sample>({0, 1, 1, 1, 1, 1, 0, 0, 1, 1})),
              values<sample>({0, 11, 12, 13, 11, 12, 12, 12, 11, 12}));
    spec.loop = false;
    running<cattools::count_stage<sample>> held(spec);
    EXPECT_EQ(held(values<sample>({0, 1, 1, 1, 1, 1})), values<sample>({0, 11, 12, 13, 13, 13}));
    running<cattools::count_stage<sample>> open(spec);
    EXPECT_EQ(open(values<sample>({1, 1})), values<sample>({1, 2})); // open from the start: from 0, as the Max object
}


TYPED_TEST(counter_formats, ACountsResetRestartsAndActiveAreTakenOver) {
    using sample = TypeParam;
    cattools::count_spec spec{};
    spec.low       = 5;
    spec.autoreset = true;
    running<cattools::count_stage<sample>> count(spec);
    EXPECT_EQ(count(values<sample>({0, 0})), values<sample>({5, 5})); // autoreset starts at low
    EXPECT_EQ(count(values<sample>({1, 1})), values<sample>({6, 7}));
    spec.restarts = 1;
    count.stage.set_design(*cattools::count_stage<sample>::design_type::from_spec(spec));
    EXPECT_EQ(count(values<sample>({0, 0})), values<sample>({5, 5})); // a restart at low
    EXPECT_EQ(count(values<sample>({1, 1})), values<sample>({6, 7}));
    spec.active = false;
    count.stage.set_design(*cattools::count_stage<sample>::design_type::from_spec(spec));
    EXPECT_EQ(count(values<sample>({1, 1})), values<sample>({6, 7})); // inactive: the open gate starts again
}


TYPED_TEST(counter_formats, ACounterStepsOnEachEdgeFromZeroAndWraps) {
    using sample = TypeParam;
    cattools::counter_spec spec{};
    spec.low   = 1;
    spec.high  = 3;
    spec.start = 2;
    running<cattools::counter_stage<sample>> up(spec);
    EXPECT_EQ(up(values<sample>({0, 1, 1, 0, 5, -1, 0, 1})), values<sample>({2, 3, 3, 3, 1, 1, 1, 2}));
    spec.up = false;
    running<cattools::counter_stage<sample>> down(spec);
    EXPECT_EQ(down(values<sample>({1, 0, 1, 0, 1})), values<sample>({1, 1, 3, 3, 2}));
    spec.restarts = 4;
    down.stage.set_design(*cattools::counter_stage<sample>::design_type::from_spec(spec));
    EXPECT_EQ(down(values<sample>({0})), values<sample>({2})); // a restart puts it at start
}


TYPED_TEST(counter_formats, ADrawIsWithinItsBoundsHeldBetweenEdgesAndItsSeedsStream) {
    using sample = TypeParam;
    cattools::random_spec spec{};
    spec.low  = 2.0;
    spec.high = 5.0;
    spec.seed = 7;
    running<cattools::random_stage<sample>> a(spec);
    running<cattools::random_stage<sample>> b(spec);
    std::vector<sample>                     x(4000);
    for (std::size_t n = 0; n < x.size(); ++n) {
        x[n] = n % 4 < 2 ? sample(1) : sample(0); // an edge each 4 frames
    }
    const auto ya = a(x);
    EXPECT_EQ(ya, b(x));
    for (std::size_t n = 0; n < x.size(); ++n) {
        EXPECT_GE(ya[n], sample(2));
        EXPECT_LT(ya[n], sample(5));
        if (n % 4 != 0) {
            EXPECT_EQ(ya[n], ya[n - 1]) << n;
        }
    }
    EXPECT_NE(ya[0], ya[4]);
    spec.seed = 8;
    running<cattools::random_stage<sample>> c(spec);
    const auto                              yc = c(x);
    EXPECT_NE(ya, yc);
    a.stage.set_design(*cattools::random_stage<sample>::design_type::from_spec(spec));
    running<cattools::random_stage<sample>> fresh(spec);
    const auto                              again = a(x); // a new seed restarts the stream
    const auto                              yf    = fresh(x);
    running<cattools::random_stage<sample>> held(spec);
    EXPECT_EQ(again[0], held(std::vector<sample>(1, sample(0)))[0]); // its first draw
    for (std::size_t n = 0; n + 4 < x.size(); ++n) {
        EXPECT_EQ(again[n + 4], yf[n]) << n;
    }
}


TEST(counters, TheRateAndARandomBoundAreRefused) {
    EXPECT_EQ(cattools::count_stage<float>::from_spec(cattools::count_spec{}.with_rate_hz(0.0)).error(),
              catenae::status::out_of_range);
    cattools::random_spec spec{};
    spec.high = std::numeric_limits<double>::infinity();
    EXPECT_EQ(cattools::random_stage<float>::from_spec(spec).error(), catenae::status::invalid_argument);
}
