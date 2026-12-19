/// @file test_ladders.cpp
/// @brief `cattools::ladder` and `cattools::diode`: the two ladders, their stages and their hosts.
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

#include "cattools/diode.h"
#include "cattools/ladder.h"

namespace {

    constexpr double k_pi   = 3.14159265358979323846;
    constexpr double k_rate = 48000.0;


    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, double level = 0.25) {
        std::vector<T> out(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            out[n] = static_cast<T>(level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return out;
    }


    template <typename T>
    double rms_of_last(const std::vector<T>& x, std::size_t frames) {
        double sum = 0.0;
        for (std::size_t n = x.size() - frames; n < x.size(); ++n) {
            sum += static_cast<double>(x[n]) * static_cast<double>(x[n]);
        }
        return std::sqrt(sum / static_cast<double>(frames));
    }


    /// What a test of either ladder reads: its stage, its spec and a spec of a given setting.
    template <typename T, bool Diode>
    struct ladder_kind {
        using stage = std::conditional_t<Diode, cattools::diode_filter<T, 1>, cattools::ladder_filter<T, 1>>;
        using spec  = typename stage::spec_type;

        static spec at(double frequency, double resonance, double smooth = 0.0, int factor = 2) {
            spec s{};
            s.frequency  = frequency;
            s.resonance  = resonance;
            s.smooth     = smooth;
            s.oversample = factor;
            return s;
        }
    };


    /// `x` through a stage of `spec`, from rest, in buffers of `buffer`.
    template <typename Stage>
    std::vector<typename Stage::sample_type> run_in_blocks(const typename Stage::spec_type&                spec,
                                                           const std::vector<typename Stage::sample_type>& x,
                                                           std::size_t                                     buffer) {
        using sample     = typename Stage::sample_type;
        const auto stage = Stage::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        std::vector<sample>   y(x.size());
        for (std::size_t at = 0; at < x.size(); at += buffer) {
            const std::size_t n = std::min(buffer, x.size() - at);
            stage->run(*st, none, catenae::span<const sample>(x.data() + at, n),
                       catenae::span<sample>(y.data() + at, n));
        }
        return y;
    }


    template <typename P>
    class ladder_kinds : public ::testing::Test {};

    struct ladder_float {
        using type                  = float;
        static constexpr bool diode = false;
    };
    struct ladder_double {
        using type                  = double;
        static constexpr bool diode = false;
    };
    struct diode_float {
        using type                  = float;
        static constexpr bool diode = true;
    };
    struct diode_double {
        using type                  = double;
        static constexpr bool diode = true;
    };

    using kinds = ::testing::Types<ladder_float, ladder_double, diode_float, diode_double>;


    TYPED_TEST_SUITE(ladder_kinds, kinds, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(ladder_kinds, IsAStageWhoseConfigurationIsPlainNumbers) {
    using kind  = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using stage = typename kind::stage;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_trivially_copyable<typename stage::design_type>::value, "so is a design");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
    const auto s = stage::from_spec((kind::at(1000.0, 0.5)).with_rate_hz(k_rate));
    ASSERT_TRUE(s.has_value());
    EXPECT_EQ(s->tail_frames(), cattools::endless_tail); // it can sing
    EXPECT_GT(s->latency().nominal, 0.0f);               // the factor's two low-passes
    const auto plain = stage::from_spec((kind::at(1000.0, 0.5, 0.0, 1)).with_rate_hz(k_rate));
    EXPECT_EQ(plain->latency().nominal, 0.0f);
}


TYPED_TEST(ladder_kinds, RefusesANumberNotFiniteAndARateNotAboveZero) {
    using kind  = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using stage = typename kind::stage;
    auto spec   = kind::at(1000.0, 0.5);
    spec.drive  = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(stage::from_spec(spec.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec((kind::at(1000.0, 0.5)).with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    EXPECT_EQ(stage::from_spec((kind::at(1000.0, 0.5)).with_rate_hz(std::numeric_limits<double>::infinity())).error(),
              catenae::status::invalid_argument);
}


TYPED_TEST(ladder_kinds, HoldsItsNumbersToTapToolsRanges) {
    using kind   = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using stage  = typename kind::stage;
    const auto a = stage::from_spec((kind::at(20000.0, TypeParam::diode ? 1.5 : 1.1)).with_rate_hz(k_rate));
    const auto b = stage::from_spec((kind::at(1e9, 99.0)).with_rate_hz(k_rate));
    EXPECT_EQ(a->design().numbers, b->design().numbers);
    auto odd       = kind::at(1000.0, 0.5);
    odd.oversample = 3; // not a factor: TapTools' 2
    EXPECT_EQ(stage::from_spec(odd.with_rate_hz(k_rate))->design().oversampler.factor(), 2);
}


TYPED_TEST(ladder_kinds, AnyBlockingGivesTheSameSamples) {
    using kind   = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample = typename TypeParam::type;
    auto spec    = kind::at(900.0, 1.0, 5.0);
    spec.drive   = 12.0;
    const auto x = sine<sample>(220.0, 4000, 0.5);
    const auto a = run_in_blocks<typename kind::stage>(spec, x, 1);
    const auto b = run_in_blocks<typename kind::stage>(spec, x, 64);
    const auto c = run_in_blocks<typename kind::stage>(spec, x, 4000);
    EXPECT_EQ(a, b);
    EXPECT_EQ(a, c);
}


TYPED_TEST(ladder_kinds, ALowPassPassesItsBandAndStopsAboveIt) {
    using kind      = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample    = typename TypeParam::type;
    const auto spec = kind::at(1000.0, 0.0);
    // A level small enough that the diodes and transistors are lines: louder, they compress. The
    // diode ladder's lowest pole stands at 0.13 of its stage frequency, fc / sqrt(2): about 92 Hz
    // here, so its pass band is read an octave and more below.
    const double pass = TypeParam::diode ? 20.0 : 100.0;
    const auto   low  = run_in_blocks<typename kind::stage>(spec, sine<sample>(pass, 9600, 0.01), 64);
    const auto   high = run_in_blocks<typename kind::stage>(spec, sine<sample>(12000.0, 9600, 0.01), 64);
    const double in   = 0.01 / std::sqrt(2.0);
    EXPECT_NEAR(20.0 * std::log10(rms_of_last(low, 4800) / in), 0.0, 0.5);
    EXPECT_LT(20.0 * std::log10(rms_of_last(high, 4800) / in), -50.0);
}


TYPED_TEST(ladder_kinds, PastItsThresholdItSingsWithNoInput) {
    using kind   = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample = typename TypeParam::type;
    // The ladder past k = 4; the diode ladder at 1.5, where it sings at a high cutoff.
    const auto          spec = kind::at(TypeParam::diode ? 5000.0 : 1000.0, TypeParam::diode ? 1.5 : 1.1);
    std::vector<sample> x(48000, sample(0));
    x[0]         = sample(0.5);
    const auto y = run_in_blocks<typename kind::stage>(spec, x, 64);
    EXPECT_GT(rms_of_last(y, 4800), 0.05);
    for (const sample v : y) {
        ASSERT_TRUE(std::isfinite(v));
    }
}


TYPED_TEST(ladder_kinds, AChangeRampsItsNumbersOverTheSmoothingTime) {
    using kind       = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample     = typename TypeParam::type;
    using stage      = typename kind::stage;
    auto       s     = stage::from_spec((kind::at(500.0, 0.3, 10.0)).with_rate_hz(k_rate));
    const auto goal  = stage::from_spec((kind::at(4000.0, 0.9, 10.0)).with_rate_hz(k_rate))->design();
    const auto start = s->design().numbers;
    auto       st    = std::make_unique<typename stage::state>();
    s->reset(*st);
    s->set_design(goal);
    const std::size_t frames = goal.ramp_frames;
    ASSERT_EQ(frames, 480u);
    std::vector<sample>   x(frames - 1, sample(0));
    std::vector<sample>   y(frames - 1);
    catenae::no_workspace none{};
    s->run(*st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
    EXPECT_NE(st->ramp.current, goal.numbers); // a frame to go
    EXPECT_NE(st->ramp.current, start);
    s->run(*st, none, catenae::span<const sample>(x.data(), 1), catenae::span<sample>(y.data(), 1));
    EXPECT_EQ(st->ramp.current, goal.numbers); // there, exactly
}


TYPED_TEST(ladder_kinds, ANewFactorStartsFromRest) {
    using kind                 = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample               = typename TypeParam::type;
    using stage                = typename kind::stage;
    auto                  s    = stage::from_spec((kind::at(800.0, 0.9, 20.0, 2)).with_rate_hz(k_rate));
    const auto            four = stage::from_spec((kind::at(1600.0, 0.5, 20.0, 4)).with_rate_hz(k_rate));
    const auto            x    = sine<sample>(330.0, 2000, 0.5);
    auto                  st   = std::make_unique<typename stage::state>();
    catenae::no_workspace none{};
    s->reset(*st);
    std::vector<sample> y(1000);
    s->run(*st, none, catenae::span<const sample>(x.data(), 1000), catenae::span<sample>(y));
    s->set_design(four->design());
    s->run(*st, none, catenae::span<const sample>(x.data() + 1000, 1000), catenae::span<sample>(y));
    // As a stage of the new design from rest: no ramp, nothing remembered.
    auto fresh = std::make_unique<typename stage::state>();
    four->reset(*fresh);
    std::vector<sample> z(1000);
    four->run(*fresh, none, catenae::span<const sample>(x.data() + 1000, 1000), catenae::span<sample>(z));
    EXPECT_EQ(y, z);
}


TYPED_TEST(ladder_kinds, TheHostsClearIsAFreshStart) {
    using kind      = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample    = typename TypeParam::type;
    using host      = cattools::host<typename kind::stage>;
    const auto spec = kind::at(1500.0, 1.0);
    auto       a    = std::make_unique<host>();
    auto       b    = std::make_unique<host>();
    ASSERT_TRUE(a->prepare(spec.with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(spec.with_rate_hz(k_rate)).has_value());
    const auto          x = sine<sample>(440.0, 2048, 0.5);
    std::vector<sample> ya(1024);
    std::vector<sample> yb(1024);
    a->process(catenae::span<const sample>(x.data(), 1024), catenae::span<sample>(ya));
    a->clear();
    a->process(catenae::span<const sample>(x.data() + 1024, 1024), catenae::span<sample>(ya));
    b->process(catenae::span<const sample>(x.data() + 1024, 1024), catenae::span<sample>(yb));
    EXPECT_EQ(ya, yb);
}


TYPED_TEST(ladder_kinds, AControlThreadSetsWhileTheAudioThreadRuns) {
    using kind   = ladder_kind<typename TypeParam::type, TypeParam::diode>;
    using sample = typename TypeParam::type;
    using host   = cattools::host<typename kind::stage>;
    auto object  = std::make_unique<host>();
    ASSERT_TRUE(object->prepare((kind::at(1000.0, 0.5, 5.0)).with_rate_hz(k_rate)).has_value());
    std::atomic<bool>   done{false};
    std::thread         control([&] {
        for (int i = 0; i < 400; ++i) {
            static_cast<void>(object->set(kind::at(200.0 + 40.0 * i, 0.002 * i, 5.0, 1 + (i / 100) % 2)));
            if (i % 50 == 0) {
                object->clear();
            }
        }
        done = true;
    });
    const auto          x = sine<sample>(110.0, 64, 0.5);
    std::vector<sample> y(64);
    bool                finite = true;
    while (!done) {
        object->process(catenae::span<const sample>(x), catenae::span<sample>(y));
        finite = finite && std::all_of(y.begin(), y.end(), [](sample v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}


TEST(Ladder, ItsModesAreTheXpandersMixes) {
    // At no resonance and a cutoff far above, each mode's pass band: the low-passes pass DC-ish
    // tones, the high-passes stop them.
    const auto   x  = sine<double>(60.0, 9600, 0.01);
    const double in = 0.01 / std::sqrt(2.0);
    for (const auto mode : {cattools::ladder_mode::lp24, cattools::ladder_mode::lp12}) {
        auto spec = ladder_kind<double, false>::at(4000.0, 0.0);
        spec.mode = mode;
        EXPECT_NEAR(rms_of_last(run_in_blocks<cattools::ladder_filter<double, 1>>(spec, x, 64), 4800) / in, 1.0, 0.01);
    }
    for (const auto mode : {cattools::ladder_mode::hp12, cattools::ladder_mode::hp24}) {
        auto spec = ladder_kind<double, false>::at(4000.0, 0.0);
        spec.mode = mode;
        EXPECT_LT(rms_of_last(run_in_blocks<cattools::ladder_filter<double, 1>>(spec, x, 64), 4800) / in, 0.01);
    }
}


TEST(Ladder, ItsChannelsAreIndependent) {
    auto s =
        cattools::ladder_filter<float, 2>::from_spec(ladder_kind<float, false>::at(700.0, 1.0).with_rate_hz(k_rate));
    auto               st = std::make_unique<cattools::ladder_filter<float, 2>::state>();
    const auto         l  = sine<float>(200.0, 1000, 0.5);
    std::vector<float> x(2000);
    for (std::size_t n = 0; n < 1000; ++n) {
        x[2 * n] = l[n];
    }
    std::vector<float>    y(2000);
    catenae::no_workspace none{};
    s->reset(*st);
    s->run(*st, none, catenae::span<const float>(x), catenae::span<float>(y));
    const auto mono =
        run_in_blocks<cattools::ladder_filter<float, 1>>(ladder_kind<float, false>::at(700.0, 1.0), l, 1000);
    for (std::size_t n = 0; n < 1000; ++n) {
        ASSERT_EQ(y[2 * n], mono[n]);
        ASSERT_EQ(y[2 * n + 1], 0.0f);
    }
}
