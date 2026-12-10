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
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/ondes.h"
#include "cattools/touche.h"
#include "cattools/triode.h"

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


    constexpr double k_pi = 3.14159265358979323846;


    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, double level = 1.0) {
        std::vector<T> x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            x[n] = static_cast<T>(level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return x;
    }


    /// The magnitude of `y`'s component at `hz` over `y`'s frames from `from`, through a Hann window.
    template <typename T>
    double magnitude(const std::vector<T>& y, double hz, std::size_t from = 0) {
        double       re  = 0.0;
        double       im  = 0.0;
        const double len = static_cast<double>(y.size() - from);
        for (std::size_t n = from; n < y.size(); ++n) {
            const double w    = 2.0 * k_pi * hz * static_cast<double>(n) / k_rate;
            const double hann = 1.0 - std::cos(2.0 * k_pi * static_cast<double>(n - from) / len);
            re += hann * static_cast<double>(y[n]) * std::cos(w);
            im -= hann * static_cast<double>(y[n]) * std::sin(w);
        }
        return 2.0 * std::hypot(re, im) / len;
    }


    template <typename T>
    class ToucheTest : public ::testing::Test {};

    template <typename T>
    class TriodeTest : public ::testing::Test {};

    template <typename T>
    class OndesTest : public ::testing::Test {};

    using Formats = ::testing::Types<float, double>;
    /// Each case named for its format.
    struct format_names {
        template <typename T>
        static std::string GetName(int) {
            return std::is_same<T, float>::value ? "float" : "double";
        }
    };

    TYPED_TEST_SUITE(ToucheTest, Formats, format_names);
    TYPED_TEST_SUITE(TriodeTest, Formats, format_names);
    TYPED_TEST_SUITE(OndesTest, Formats, format_names);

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


TYPED_TEST(TriodeTest, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage = cattools::triode_stage<TypeParam, 1>;
    cattools::triode_spec s{};
    s.lowpass = std::numeric_limits<double>::infinity();
    EXPECT_EQ(stage::make(s, k_rate).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::make({}, 0.0).error(), catenae::status::out_of_range);
    EXPECT_TRUE(stage::make({}, k_rate).has_value());
}


TYPED_TEST(TriodeTest, ThePublishedOperatingPointsBiasTheirTubesIntoConduction) {
    using cattools::triode_point;
    using cattools::triode_tube;
    for (const auto& [tube, point] :
         {std::pair<triode_tube, triode_point>{triode_tube::t6c5, triode_point::demodulator},
          {triode_tube::t6c5, triode_point::preamplifier},
          {triode_tube::t2a3, triode_point::power}}) {
        const auto& c  = cattools::triode_curve<TypeParam>::of(tube, point);
        const auto  op = cattools::triode_op(point);
        EXPECT_GT(c.bias_v, 0.0);
        EXPECT_GT(c.plate_v, 0.0);
        EXPECT_LT(c.plate_v, op.vbias);
        EXPECT_GT(c.current_a, 0.0);
        // The cathode's bias is its resistor's drop at the quiescent current.
        EXPECT_NEAR(c.bias_v, c.current_a * op.rk, 1e-6 * op.rk);
        EXPECT_GT(c.gain, TypeParam(1));
        // At rest the swing is exactly 0.
        EXPECT_EQ(c.at(TypeParam(0)), TypeParam(0));
    }
}


TYPED_TEST(TriodeTest, SilenceIsSilenceAndASmallSignalComesOutInvertedAtItsOwnLevel) {
    using stage      = cattools::triode_stage<TypeParam, 1>;
    const auto quiet = run_in_blocks<stage>({}, std::vector<TypeParam>(4800, TypeParam(0)));
    EXPECT_TRUE(std::all_of(quiet.begin(), quiet.end(), [](TypeParam v) { return v == TypeParam(0); }));

    const auto x = sine<TypeParam>(1000.0, 9600, 0.01);
    const auto y = run_in_blocks<stage>({}, x);
    // Normalized by its small-signal gain: the level is kept, the 12 kHz pole taking 0.03 dB.
    EXPECT_NEAR(magnitude(y, 1000.0, 4800), 0.01, 0.01 * 0.01);
    double dot = 0.0;
    for (std::size_t n = 4800; n < x.size(); ++n) {
        dot += static_cast<double>(x[n]) * static_cast<double>(y[n]);
    }
    EXPECT_LT(dot, 0.0);
}


TYPED_TEST(TriodeTest, TheDriveRaisesTheHarmonicsAndNotTheLevelOfASmallSignal) {
    using stage = cattools::triode_stage<TypeParam, 1>;
    cattools::triode_spec lo{};
    cattools::triode_spec hi{};
    lo.drive         = 0.5;
    hi.drive         = 12.0;
    const auto   x   = sine<TypeParam>(500.0, 9600, 0.8);
    const auto   a   = run_in_blocks<stage>(lo, x);
    const auto   b   = run_in_blocks<stage>(hi, x);
    const double h2a = magnitude(a, 1000.0, 4800) / magnitude(a, 500.0, 4800);
    const double h2b = magnitude(b, 1000.0, 4800) / magnitude(b, 500.0, 4800);
    EXPECT_GT(h2b, 5.0 * h2a);
    EXPECT_NEAR(magnitude(a, 500.0, 4800), 0.8, 0.8 * 0.02);
}


TYPED_TEST(TriodeTest, AfterItsTailTheStageHasLetGo) {
    using stage            = cattools::triode_stage<TypeParam, 2>;
    const auto        made = stage::make({}, k_rate);
    const std::size_t tail = made->tail_frames();
    ASSERT_GT(tail, 0u);
    ASSERT_LT(tail, 100000u);
    std::vector<TypeParam> x(2 * (4800 + tail), TypeParam(0));
    for (std::size_t n = 0; n < 4800; ++n) {
        x[2 * n]     = TypeParam(0.8) * std::sin(TypeParam(0.07) * static_cast<TypeParam>(n));
        x[2 * n + 1] = -x[2 * n];
    }
    const auto y    = run_in_blocks<stage>({}, x);
    TypeParam  last = TypeParam(0);
    for (std::size_t n = 2 * (4800 + tail - 64); n < y.size(); ++n) {
        last = std::max(last, std::abs(y[n]));
    }
    EXPECT_LT(last, TypeParam(1e-12));
}


TYPED_TEST(OndesTest, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage = cattools::ondes_stage<TypeParam>;
    cattools::ondes_spec s{};
    s.depth = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(stage::make(s, k_rate).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::make({}, 0.0).error(), catenae::status::out_of_range);
    EXPECT_TRUE(stage::make({}, k_rate).has_value());
}


TYPED_TEST(OndesTest, TheRibbonIsLinearInSemitonesAboveA1) {
    using stage = cattools::ondes_stage<TypeParam>;
    for (const double semis : {24.0, 36.0, 43.0}) {
        const std::vector<TypeParam> ribbon(24000, static_cast<TypeParam>(semis));
        const auto                   y  = run_in_blocks<stage>({}, ribbon);
        const double                 hz = 55.0 * std::exp2(semis / 12.0);
        // The fundamental stands far above its neighbours a semitone either side.
        const double f = magnitude(y, hz, 4800);
        EXPECT_GT(f, 100.0 * magnitude(y, hz * std::exp2(1.0 / 12.0), 4800)) << semis;
        EXPECT_GT(f, 100.0 * magnitude(y, hz * std::exp2(-1.0 / 12.0), 4800)) << semis;
        EXPECT_GT(f, 1e-3) << semis;
    }
}


TYPED_TEST(OndesTest, TheEnvelopeCarriesAHarmonicSeriesBeforeAnyTube) {
    // At depth 1 the envelope is 2 |cos(pi f t)|: its second harmonic stands 14 dB under the
    // fundamental before the triodes, which change it by a few dB at the nominal drive.
    using stage = cattools::ondes_stage<TypeParam>;
    const std::vector<TypeParam> ribbon(24000, TypeParam(24));
    const auto                   y  = run_in_blocks<stage>({}, ribbon);
    const double                 h2 = 20.0 * std::log10(magnitude(y, 440.0, 4800) / magnitude(y, 220.0, 4800));
    EXPECT_GT(h2, -24.0);
    EXPECT_LT(h2, -6.0);
}


TYPED_TEST(OndesTest, AKeyAtRestIsSilenceOnEitherSideOfTheTriodes) {
    using stage = cattools::ondes_stage<TypeParam>;
    for (const auto place : {cattools::ondes_key_place::after, cattools::ondes_key_place::before}) {
        cattools::ondes_spec s{};
        s.key        = 0.3;
        s.key_place  = place;
        const auto y = run_in_blocks<stage>(s, std::vector<TypeParam>(4800, TypeParam(30)));
        EXPECT_TRUE(std::all_of(y.begin(), y.end(), [](TypeParam v) { return v == TypeParam(0); }));
    }
}


TYPED_TEST(OndesTest, AKeySignalIsReadEachFrame) {
    using stage = cattools::ondes_stage<TypeParam, true>;
    std::vector<TypeParam> in(2 * 9600);
    for (std::size_t n = 0; n < 9600; ++n) {
        in[2 * n]     = TypeParam(30);
        in[2 * n + 1] = n < 4800 ? TypeParam(0) : TypeParam(1);
    }
    const auto y = run_in_blocks<stage>({}, in);
    for (std::size_t n = 0; n < 4800; ++n) {
        ASSERT_EQ(y[n], TypeParam(0)) << n;
    }
    TypeParam loud = TypeParam(0);
    for (std::size_t n = 4800; n < 9600; ++n) {
        loud = std::max(loud, std::abs(y[n]));
    }
    EXPECT_GT(loud, TypeParam(0.01));
}


TYPED_TEST(OndesTest, ANewFactorStartsFromRestAndTheVoiceStaysBounded) {
    using stage = cattools::ondes_stage<TypeParam>;
    auto s      = *stage::make({}, k_rate);
    auto st     = std::make_unique<typename stage::state>();
    s.reset(*st);
    catenae::no_workspace        none{};
    const std::vector<TypeParam> ribbon(256, TypeParam(40));
    std::vector<TypeParam>       y(256);
    s.run(*st, none, ribbon, y);
    EXPECT_GT(st->env, TypeParam(0));
    cattools::ondes_spec two{};
    two.oversample = 2;
    two.drive      = 8.0;
    two.power      = true;
    two.level      = 1.0;
    s.set_design(*stage::design_type::make(two, k_rate));
    s.run(*st, none, catenae::span<const TypeParam>(ribbon.data(), 1), catenae::span<TypeParam>(y.data(), 1));
    EXPECT_EQ(st->factor, 2);
    for (int i = 0; i < 100; ++i) {
        s.run(*st, none, ribbon, y);
        ASSERT_TRUE(std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::isfinite(v) && std::abs(v) < 20; }));
    }
}


TEST(OndesFormats, FloatStandsNearDouble) {
    std::vector<double> ribbon(9600);
    for (std::size_t n = 0; n < ribbon.size(); ++n) {
        ribbon[n] = 20.0 + 20.0 * static_cast<double>(n) / 9600.0;
    }
    const std::vector<float> rf(ribbon.begin(), ribbon.end());
    const auto               d     = run_in_blocks<cattools::ondes_stage<double>>({}, ribbon);
    const auto               f     = run_in_blocks<cattools::ondes_stage<float>>({}, rf);
    double                   worst = 0.0;
    for (std::size_t n = 0; n < d.size(); ++n) {
        worst = std::max(worst, std::abs(d[n] - static_cast<double>(f[n])));
    }
    EXPECT_LT(worst, 1e-3);
}


TYPED_TEST(OndesTest, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host = cattools::ondes<TypeParam>;
    auto a     = std::make_unique<host>();
    auto b     = std::make_unique<host>();
    ASSERT_TRUE(a->prepare(k_rate, {}).has_value());
    ASSERT_TRUE(b->prepare(k_rate, {}).has_value());
    const std::vector<TypeParam> ribbon(1024, TypeParam(30));
    std::vector<TypeParam>       ya(1024);
    std::vector<TypeParam>       yb(1024);
    a->process(ribbon, ya);
    a->clear();
    a->process(ribbon, ya);
    b->process(ribbon, yb);
    EXPECT_EQ(ya, yb);

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 200; ++i) {
            cattools::ondes_spec t{};
            t.key        = (i % 11) / 10.0;
            t.drive      = (i % 9);
            t.oversample = 1 << (i % 4);
            t.power      = i % 2 == 0;
            static_cast<void>(a->set(t));
            if (i % 50 == 0) {
                a->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> w(64);
    bool                   finite = true;
    while (!done) {
        a->process(catenae::span<const TypeParam>(ribbon.data(), 64), catenae::span<TypeParam>(w));
        finite = finite && std::all_of(w.begin(), w.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}
