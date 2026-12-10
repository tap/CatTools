/// @file test_ondes.cpp
/// @brief The Ondes Martenot's objects: their stages and their hosts.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/touche.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// `x` through a stage of `spec`, from rest, in blocks of `block` frames.
    template <typename Stage>
    std::vector<typename Stage::sample_type> run_in_blocks(const typename Stage::spec_type&                spec,
                                                           const std::vector<typename Stage::sample_type>& x,
                                                           std::size_t                                     block = 64) {
        using T                     = typename Stage::sample_type;
        constexpr std::size_t In    = Stage::input_port::channels;
        constexpr std::size_t Out   = Stage::output_port::channels;
        const auto            stage = Stage::make(spec, k_rate);
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        const std::size_t     frames = x.size() / In;
        std::vector<T>        y(frames * Out);
        for (std::size_t at = 0; at < frames; at += block) {
            const std::size_t n = std::min(block, frames - at);
            stage->run(*st, none, catenae::span<const T>(x.data() + at * In, n * In),
                       catenae::span<T>(y.data() + at * Out, n * Out));
        }
        return y;
    }


    template <typename T>
    class ToucheTest : public ::testing::Test {};

    using Formats = ::testing::Types<float, double>;
    /// Each case named for its format.
    struct format_names {
        template <typename T>
        static std::string GetName(int) {
            return std::is_same<T, float>::value ? "float" : "double";
        }
    };

    TYPED_TEST_SUITE(ToucheTest, Formats, format_names);

} // namespace


TYPED_TEST(ToucheTest, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage = cattools::touche_stage<TypeParam, 1>;
    cattools::touche_spec s{};
    s.position = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(stage::make(s, k_rate).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::make({}, -1.0).error(), catenae::status::out_of_range);
    EXPECT_TRUE(stage::make({}, k_rate).has_value());
}


TYPED_TEST(ToucheTest, TheCurvePassesThroughEachPublishedPoint) {
    // A linear read between the table's points stands off the cubic where it bends: on the travel
    // by 5.7e-5 dB in `double` and 8.1e-4 dB in `float`, whose position rounds on the steep curve;
    // on the force by 1.1e-2 dB in either, its band (0.39 to 9.6 N) putting its first segments,
    // 0.08 N wide, across nine of the table's steps. TapTools' battery allows 0.05 and 0.2 dB.
    using m = cattools::touche_measurement;
    for (const auto mode : {cattools::touche_mode::displacement, cattools::touche_mode::force}) {
        const double bound  = mode == cattools::touche_mode::force ? 1.2e-2 : 9e-4;
        const auto&  curve  = cattools::touche_curve<TypeParam>::of(mode);
        const auto&  column = mode == cattools::touche_mode::force ? m::newtons : m::mm;
        const double travel = mode == cattools::touche_mode::force ? m::travel_n : m::travel_mm;
        for (std::size_t i = 0; i < m::points; ++i) {
            const double g = static_cast<double>(curve.at(static_cast<TypeParam>(column[i] / travel)));
            EXPECT_NEAR(20.0 * std::log10(g), m::db[i] - m::db.back(), bound) << i;
        }
        // 50 dB from the floor to full press, and full press exactly 1.
        EXPECT_EQ(curve.at(TypeParam(1)), TypeParam(1));
    }
}


TYPED_TEST(ToucheTest, BelowTheFloorTheKeyIsSilentAndTheCurveNeverFallsAsItIsPressed) {
    const auto& curve = cattools::touche_curve<TypeParam>::of(cattools::touche_mode::displacement);
    EXPECT_EQ(curve.at(TypeParam(0)), TypeParam(0));
    EXPECT_EQ(curve.at(TypeParam(0.45)), TypeParam(0));
    EXPECT_GT(curve.at(TypeParam(0.4527)), TypeParam(0));
    TypeParam last = TypeParam(0);
    for (int i = 0; i <= 10000; ++i) {
        const TypeParam g = curve.at(static_cast<TypeParam>(i / 10000.0));
        ASSERT_GE(g, last) << i;
        last = g;
    }
    EXPECT_EQ(curve.at(TypeParam(-3)), TypeParam(0));
    EXPECT_EQ(curve.at(TypeParam(7)), TypeParam(1));
}


TYPED_TEST(ToucheTest, AChangeOfPositionRampsOverTheSmoothingAndLandsOnIt) {
    using stage = cattools::touche_stage<TypeParam, 2>;
    cattools::touche_spec a{};
    a.position = 1.0;
    auto s     = *stage::make(a, k_rate);
    auto st    = std::make_unique<typename stage::state>();
    s.reset(*st);
    catenae::no_workspace  none{};
    std::vector<TypeParam> x(2 * 64, TypeParam(1));
    std::vector<TypeParam> y(2 * 64);
    s.run(*st, none, x, y);
    EXPECT_EQ(y.front(), TypeParam(1));

    cattools::touche_spec b = a;
    b.position              = 0.0;
    s.set_design(*stage::design_type::make(b, k_rate));
    s.run(*st, none, x, y);
    EXPECT_GT(y.back(), TypeParam(0.1)); // 64 of 960 frames down the ramp
    for (int i = 0; i < 15; ++i) {
        s.run(*st, none, x, y);
    }
    EXPECT_EQ(y.back(), TypeParam(0)); // 1,024 frames on: at rest, silent
    EXPECT_EQ(st->ramp.current[0], TypeParam(0));
}


TYPED_TEST(ToucheTest, APositionSignalIsReadEachFrameAndHeldToTheTravel) {
    using stage                  = cattools::touche_stage<TypeParam, 2, true>;
    const auto&            curve = cattools::touche_curve<TypeParam>::of(cattools::touche_mode::displacement);
    std::vector<TypeParam> in;
    for (const TypeParam p : {TypeParam(-1), TypeParam(0.3), TypeParam(0.6), TypeParam(0.8), TypeParam(2)}) {
        in.insert(in.end(), {TypeParam(0.5), TypeParam(-0.25), p});
    }
    const auto y = run_in_blocks<stage>({}, in, 2);
    for (std::size_t n = 0; n < 5; ++n) {
        const TypeParam g = curve.at(in[3 * n + 2]);
        EXPECT_EQ(y[2 * n], TypeParam(0.5) * g);
        EXPECT_EQ(y[2 * n + 1], TypeParam(-0.25) * g);
    }
    EXPECT_EQ(y[0], TypeParam(0));
    EXPECT_EQ(y[8], TypeParam(0.5));
}


TYPED_TEST(ToucheTest, TheForceColumnHasItsOwnFloor) {
    using stage = cattools::touche_stage<TypeParam, 1>;
    cattools::touche_spec s{};
    s.mode       = cattools::touche_mode::force;
    s.smooth     = 0.0;
    s.position   = cattools::touche_position_of_newtons(0.39);
    const auto y = run_in_blocks<stage>(s, std::vector<TypeParam>(64, TypeParam(1)));
    EXPECT_NEAR(20.0 * std::log10(static_cast<double>(y.back())), -50.0, 1e-4);
    s.position = cattools::touche_position_of_newtons(0.38);
    EXPECT_EQ(run_in_blocks<stage>(s, std::vector<TypeParam>(64, TypeParam(1))).back(), TypeParam(0));
    EXPECT_DOUBLE_EQ(cattools::touche_position_of_mm(9.5), 1.0);
}


TYPED_TEST(ToucheTest, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host              = cattools::touche<TypeParam>;
    auto                  a = std::make_unique<host>();
    auto                  b = std::make_unique<host>();
    cattools::touche_spec s{};
    s.position = 0.8;
    ASSERT_TRUE(a->prepare(k_rate, s).has_value());
    ASSERT_TRUE(b->prepare(k_rate, s).has_value());
    std::vector<TypeParam> x(1024, TypeParam(0.5));
    std::vector<TypeParam> ya(1024);
    std::vector<TypeParam> yb(1024);
    a->process(x, ya);
    a->clear();
    a->process(x, ya);
    b->process(x, yb);
    EXPECT_EQ(ya, yb);

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            cattools::touche_spec t{};
            t.position = (i % 11) / 10.0;
            t.mode     = static_cast<cattools::touche_mode>(i % 2);
            static_cast<void>(a->set(t));
            if (i % 50 == 0) {
                a->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> w(64);
    bool                   bounded = true;
    while (!done) {
        a->process(catenae::span<const TypeParam>(x.data(), 64), catenae::span<TypeParam>(w));
        bounded = bounded && std::all_of(w.begin(), w.end(), [](TypeParam v) { return v >= 0 && v <= 0.5; });
    }
    control.join();
    EXPECT_TRUE(bounded);
}
