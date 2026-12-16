/// @file test_distortions.cpp
/// @brief `cattools::overdrive`, `cattools::fuzz` and `cattools::svf_driven`: their stages and
/// their hosts.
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

#include "cattools/fuzz.h"
#include "cattools/overdrive.h"
#include "cattools/svf_driven.h"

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


    /// The overdrive: a spec at a setting `i` of a few, and one with a number not finite.
    template <typename T>
    struct overdrive_kind {
        template <std::size_t Ch>
        using stage_of                    = cattools::overdrive_stage<T, Ch>;
        using stage                       = stage_of<1>;
        using spec                        = cattools::overdrive_spec;
        static constexpr const char* name = "overdrive";

        static spec at(int i, double smooth = 0.0, int factor = 4) {
            spec s{};
            s.drive      = 0.2 + 0.2 * i;
            s.body       = -0.8 + 0.4 * i;
            s.asymmetry  = 0.1 * i;
            s.preamp     = 2.0 * i;
            s.output     = -1.0 * i;
            s.oversample = factor;
            s.smooth     = smooth;
            return s;
        }

        static spec not_finite() {
            spec s  = at(0);
            s.drive = std::numeric_limits<double>::quiet_NaN();
            return s;
        }
    };


    /// The fuzz, the same.
    template <typename T>
    struct fuzz_kind {
        template <std::size_t Ch>
        using stage_of                    = cattools::fuzz_stage<T, Ch>;
        using stage                       = stage_of<1>;
        using spec                        = cattools::fuzz_spec;
        static constexpr const char* name = "fuzz";

        static spec at(int i, double smooth = 0.0, int factor = 4) {
            spec s{};
            s.gain       = 0.2 + 0.2 * i;
            s.edge       = 0.25 * i;
            s.asymmetry  = 0.15 * i;
            s.bass       = -0.5 + 0.3 * i;
            s.treble     = 0.5 - 0.3 * i;
            s.contrast   = 0.2 * i;
            s.level      = -2.0 * i;
            s.oversample = factor;
            s.smooth     = smooth;
            return s;
        }

        static spec not_finite() {
            spec s = at(0);
            s.edge = std::numeric_limits<double>::infinity();
            return s;
        }
    };


    /// The svf's driven circuit, the same.
    template <typename T>
    struct svf_kind {
        template <std::size_t Ch>
        using stage_of                    = cattools::svf_driven_stage<T, Ch>;
        using stage                       = stage_of<1>;
        using spec                        = cattools::svf_driven_spec;
        static constexpr const char* name = "svf_driven";

        static spec at(int i, double smooth = 0.0, int factor = 2) {
            spec s{};
            s.order      = 4;
            s.frequency  = 300.0 + 900.0 * i;
            s.resonance  = 0.2 * i;
            s.drive      = 3.0 * i;
            s.oversample = factor;
            s.smooth     = smooth;
            return s;
        }

        static spec not_finite() {
            spec s      = at(0);
            s.frequency = std::numeric_limits<double>::quiet_NaN();
            return s;
        }
    };


    template <typename K>
    class distortion_kinds : public ::testing::Test {};

    using kinds = ::testing::Types<overdrive_kind<float>, overdrive_kind<double>, fuzz_kind<float>, fuzz_kind<double>,
                                   svf_kind<float>, svf_kind<double>>;


    TYPED_TEST_SUITE(distortion_kinds, kinds, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(distortion_kinds, IsAStageWhoseConfigurationIsPlainNumbers) {
    using stage = typename TypeParam::stage;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_trivially_copyable<typename stage::design_type>::value, "so is a design");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
    const auto s = stage::from_spec(TypeParam::at(1).with_rate_hz(k_rate));
    ASSERT_TRUE(s.has_value());
    EXPECT_GT(s->latency().nominal, 0.0f);
    EXPECT_GT(s->tail_frames(), s->practical_tail_frames());
    EXPECT_GT(s->practical_tail_frames(), 0u);
    EXPECT_LT(s->tail_frames(), static_cast<std::size_t>(10 * k_rate));
}


TYPED_TEST(distortion_kinds, RefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage = typename TypeParam::stage;
    EXPECT_EQ(stage::from_spec(TypeParam::not_finite().with_rate_hz(k_rate)).error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(TypeParam::at(1).with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    EXPECT_EQ(stage::from_spec(TypeParam::at(1).with_rate_hz(std::numeric_limits<double>::quiet_NaN())).error(),
              catenae::status::invalid_argument);
}


TYPED_TEST(distortion_kinds, AnyBlockingGivesTheSameSamples) {
    using stage  = typename TypeParam::stage;
    using sample = typename stage::sample_type;
    const auto x = sine<sample>(220.0, 4000, 0.5);
    const auto a = run_in_blocks<stage>(TypeParam::at(2, 5.0), x, 1);
    const auto b = run_in_blocks<stage>(TypeParam::at(2, 5.0), x, 64);
    const auto c = run_in_blocks<stage>(TypeParam::at(2, 5.0), x, 4000);
    EXPECT_EQ(a, b);
    EXPECT_EQ(a, c);
}


TYPED_TEST(distortion_kinds, SilenceInIsSilenceOut) {
    // The shapers' biases are taken out again at their outputs, and the DC blockers take what a
    // rounding leaves: nothing comes out of nothing at any setting.
    using stage  = typename TypeParam::stage;
    using sample = typename stage::sample_type;
    for (int i = 0; i < 3; ++i) {
        const auto y = run_in_blocks<stage>(TypeParam::at(i), std::vector<sample>(48000, sample(0)), 64);
        EXPECT_LT(rms_of_last(y, 4800), 1e-6) << "setting " << i;
    }
}


TYPED_TEST(distortion_kinds, AChangeRampsItsNumbersOverTheSmoothingTime) {
    using stage      = typename TypeParam::stage;
    using sample     = typename stage::sample_type;
    auto       s     = stage::from_spec((TypeParam::at(0, 10.0)).with_rate_hz(k_rate));
    const auto goal  = stage::from_spec((TypeParam::at(2, 10.0)).with_rate_hz(k_rate))->design();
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


TYPED_TEST(distortion_kinds, EveryFactorRunsAndANewOneKeepsItFinite) {
    using stage  = typename TypeParam::stage;
    using sample = typename stage::sample_type;
    const auto x = sine<sample>(330.0, 4000, 0.8);
    for (const int factor : {1, 2, 4, 8}) {
        auto s  = stage::from_spec((TypeParam::at(2, 5.0, 2)).with_rate_hz(k_rate));
        auto st = std::make_unique<typename stage::state>();
        s->reset(*st);
        catenae::no_workspace none{};
        std::vector<sample>   y(2000);
        s->run(*st, none, catenae::span<const sample>(x.data(), 2000), catenae::span<sample>(y));
        s->set_design(stage::from_spec((TypeParam::at(2, 5.0, factor)).with_rate_hz(k_rate))->design());
        s->run(*st, none, catenae::span<const sample>(x.data() + 2000, 2000), catenae::span<sample>(y));
        EXPECT_TRUE(std::all_of(y.begin(), y.end(), [](sample v) { return std::isfinite(v); })) << factor;
        EXPECT_GT(rms_of_last(y, 1000), 1e-3) << factor;
    }
}


TYPED_TEST(distortion_kinds, TheHostsClearIsAFreshStart) {
    using stage  = typename TypeParam::stage;
    using sample = typename stage::sample_type;
    using host   = cattools::host<stage>;
    auto a       = std::make_unique<host>();
    auto b       = std::make_unique<host>();
    ASSERT_TRUE(a->prepare(TypeParam::at(2).with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(TypeParam::at(2).with_rate_hz(k_rate)).has_value());
    const auto          x = sine<sample>(440.0, 2048, 0.5);
    std::vector<sample> ya(1024);
    std::vector<sample> yb(1024);
    a->process(catenae::span<const sample>(x.data(), 1024), catenae::span<sample>(ya));
    a->clear();
    a->process(catenae::span<const sample>(x.data() + 1024, 1024), catenae::span<sample>(ya));
    b->process(catenae::span<const sample>(x.data() + 1024, 1024), catenae::span<sample>(yb));
    EXPECT_EQ(ya, yb);
}


TYPED_TEST(distortion_kinds, AControlThreadSetsWhileTheAudioThreadRuns) {
    using stage  = typename TypeParam::stage;
    using sample = typename stage::sample_type;
    using host   = cattools::host<stage>;
    auto object  = std::make_unique<host>();
    ASSERT_TRUE(object->prepare((TypeParam::at(0, 5.0)).with_rate_hz(k_rate)).has_value());
    std::atomic<bool>   done{false};
    std::thread         control([&] {
        for (int i = 0; i < 400; ++i) {
            static_cast<void>(object->set(TypeParam::at(i % 3, 5.0, 1 << ((i / 100) % 3))));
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


TYPED_TEST(distortion_kinds, ItsChannelsAreIndependent) {
    using sample           = typename TypeParam::stage::sample_type;
    using two              = typename TypeParam::template stage_of<2>;
    auto                s  = two::from_spec(TypeParam::at(1).with_rate_hz(k_rate));
    auto                st = std::make_unique<typename two::state>();
    const auto          l  = sine<sample>(200.0, 1000, 0.5);
    std::vector<sample> x(2000);
    for (std::size_t n = 0; n < 1000; ++n) {
        x[2 * n] = l[n];
    }
    std::vector<sample>   y(2000);
    catenae::no_workspace none{};
    s->reset(*st);
    s->run(*st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
    // In `float` a shaper's bias and the value taken out for it are each rounded, so silence
    // leaves a step of an ulp or so for the DC blocker: the silent channel is a mono stage's
    // silence, not zero.
    const auto mono = run_in_blocks<typename TypeParam::stage>(TypeParam::at(1), l, 1000);
    const auto quiet =
        run_in_blocks<typename TypeParam::stage>(TypeParam::at(1), std::vector<sample>(1000, sample(0)), 1000);
    for (std::size_t n = 0; n < 1000; ++n) {
        ASSERT_EQ(y[2 * n], mono[n]);
        ASSERT_EQ(y[2 * n + 1], quiet[n]);
    }
}


TYPED_TEST(distortion_kinds, MoreDriveIsMoreSaturated) {
    // A louder input comes out less than as much louder: the ratio of two levels' outputs, 16
    // apart, falls below 15.
    using stage      = typename TypeParam::stage;
    using sample     = typename stage::sample_type;
    const auto spec  = TypeParam::at(2);
    const auto quiet = run_in_blocks<stage>(spec, sine<sample>(500.0, 9600, 0.05), 64);
    const auto loud  = run_in_blocks<stage>(spec, sine<sample>(500.0, 9600, 0.8), 64);
    EXPECT_LT(rms_of_last(loud, 4800) / rms_of_last(quiet, 4800), 15.0);
}


TEST(SvfDriven, ALowPassPassesItsBandAndStopsAboveIt) {
    // A level small enough that the tanh is a line.
    cattools::svf_driven_spec spec{};
    spec.order        = 8;
    spec.frequency    = 1000.0;
    spec.smooth       = 0.0;
    using stage       = cattools::svf_driven_stage<double, 1>;
    const auto   low  = run_in_blocks<stage>(spec, sine<double>(100.0, 9600, 0.01), 64);
    const auto   high = run_in_blocks<stage>(spec, sine<double>(8000.0, 9600, 0.01), 64);
    const double in   = 0.01 / std::sqrt(2.0);
    EXPECT_NEAR(20.0 * std::log10(rms_of_last(low, 4800) / in), 0.0, 0.1);
    EXPECT_LT(20.0 * std::log10(rms_of_last(high, 4800) / in), -60.0);
}


TEST(SvfDriven, PastItsThresholdItSingsWithNoInputAndItsTailIsEndless) {
    cattools::svf_driven_spec spec{};
    spec.frequency = 1000.0;
    spec.resonance = 1.0;
    spec.smooth    = 0.0;
    using stage    = cattools::svf_driven_stage<float, 1>;
    EXPECT_EQ(stage::from_spec(spec.with_rate_hz(k_rate))->tail_frames(), cattools::endless_tail);
    std::vector<float> x(48000, 0.0f);
    x[0]         = 0.5f;
    const auto y = run_in_blocks<stage>(spec, x, 64);
    EXPECT_GT(rms_of_last(y, 4800), 0.05);
    EXPECT_TRUE(std::all_of(y.begin(), y.end(), [](float v) { return std::isfinite(v); }));
    // Silence is a fixed point: nothing starts it.
    const auto quiet = run_in_blocks<stage>(spec, std::vector<float>(4800, 0.0f), 64);
    EXPECT_EQ(rms_of_last(quiet, 4800), 0.0);
}


TEST(SvfDriven, AChangeOfOrderJumpsAndItsNewSectionsStartFromZero) {
    using stage = cattools::svf_driven_stage<double, 1>;
    auto spec   = svf_kind<double>::at(1, 20.0);
    spec.order  = 2;
    auto s      = stage::from_spec(spec.with_rate_hz(k_rate));
    auto st     = std::make_unique<stage::state>();
    s->reset(*st);
    const auto            x = sine<double>(250.0, 1000, 0.5);
    std::vector<double>   y(1000);
    catenae::no_workspace none{};
    s->run(*st, none, catenae::span<const double>(x), catenae::span<double>(y));
    spec.order = 8;
    s->set_design(stage::from_spec(spec.with_rate_hz(k_rate))->design());
    s->run(*st, none, catenae::span<const double>(x.data(), 1), catenae::span<double>(y.data(), 1));
    EXPECT_EQ(st->ramp.current, s->design().numbers); // no ramp
    EXPECT_EQ(st->sections, 4u);
}
