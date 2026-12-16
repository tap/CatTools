/// @file test_autowah.cpp
/// @brief `cattools::autowah`: its stage and its host.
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

#include "cattools/autowah.h"

namespace {

    constexpr double k_pi   = 3.14159265358979323846;
    constexpr double k_rate = 48000.0;


    /// `x` through a stage of `spec`, from rest, in buffers of `buffer` frames.
    template <typename Stage>
    std::vector<typename Stage::sample_type>
    run_in_blocks(const typename Stage::spec_type& spec, const std::vector<typename Stage::sample_type>& x,
                  std::size_t buffer = 64, const std::vector<typename Stage::sample_type>& key = {}) {
        using sample                = typename Stage::sample_type;
        constexpr std::size_t In    = Stage::input_port::channels;
        constexpr std::size_t Out   = Stage::output_port::channels;
        const auto            stage = Stage::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        const std::size_t     frames = x.size() / In;
        std::vector<sample>   y(frames * Out);
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t                 n = std::min(buffer, frames - at);
            const catenae::span<const sample> in(x.data() + at * In, n * In);
            const catenae::span<sample>       out(y.data() + at * Out, n * Out);
            if constexpr (catenae::stage_traits<Stage>::has_key) {
                stage->run(*st, none, in, out, catenae::span<const sample>(key.data() + at * In, n * In));
            }
            else {
                stage->run(*st, none, in, out);
            }
        }
        return y;
    }


    /// A sawtooth of `hz` at `level` for `on` frames, then silence, `frames` long.
    template <typename T>
    std::vector<T> pluck(std::size_t frames, std::size_t on, double hz = 110.0, double level = 0.8) {
        std::vector<T> x(frames, T(0));
        for (std::size_t n = 0; n < std::min(on, frames); ++n) {
            const double ph = std::fmod(static_cast<double>(n) * hz / k_rate, 1.0);
            x[n]            = static_cast<T>(level * (2.0 * ph - 1.0));
        }
        return x;
    }


    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, double level = 1.0) {
        std::vector<T> x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            x[n] = static_cast<T>(level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return x;
    }


    /// Every `Width`-th sample of `y` from `offset`.
    template <typename T>
    std::vector<T> lane(const std::vector<T>& y, std::size_t width, std::size_t offset) {
        std::vector<T> out;
        for (std::size_t n = offset; n < y.size(); n += width) {
            out.push_back(y[n]);
        }
        return out;
    }


    template <typename T>
    T largest(const std::vector<T>& y, std::size_t from = 0, std::size_t to = std::numeric_limits<std::size_t>::max()) {
        T m = T(0);
        for (std::size_t n = from; n < std::min(to, y.size()); ++n) {
            m = std::max(m, std::abs(y[n]));
        }
        return m;
    }


    cattools::autowah_spec still() {
        cattools::autowah_spec s{};
        s.smooth = 0.0;
        return s;
    }


    template <typename T>
    class autowah_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;


    TYPED_TEST_SUITE(autowah_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(autowah_formats, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage              = cattools::autowah_stage<TypeParam, 1>;
    cattools::autowah_spec s = still();
    s.bias                   = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(stage::from_spec(s.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    s      = still();
    s.gain = std::numeric_limits<double>::infinity();
    EXPECT_EQ(stage::from_spec(s.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(still().with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    EXPECT_TRUE(stage::from_spec(still().with_rate_hz(k_rate)).has_value());
}


TYPED_TEST(autowah_formats, SilenceIsSilenceAndTheSweepRestsAtZero) {
    using stage  = cattools::autowah_stage<TypeParam, 2, false, true>;
    const auto y = run_in_blocks<stage>(still(), std::vector<TypeParam>(2 * 4800, TypeParam(0)));
    EXPECT_EQ(largest(y), TypeParam(0));
}


TYPED_TEST(autowah_formats, APluckSweepsTheCutoffUpWithinOneAndItFallsBackWhenTheInputStops) {
    using stage           = cattools::autowah_stage<TypeParam, 1, false, true>;
    const std::size_t on  = 9600;
    const auto        y   = run_in_blocks<stage>(still(), pluck<TypeParam>(48000, on));
    const auto        swp = lane(y, 2, 1);
    const TypeParam   top = largest(swp);
    EXPECT_GT(top, TypeParam(0.3));
    EXPECT_LT(top, TypeParam(1));
    EXPECT_TRUE(std::all_of(swp.begin(), swp.end(), [](TypeParam v) { return v >= TypeParam(0); }));
    // The follower falls by e every 12,000 frames (250 ms), so 38,400 frames after the input
    // stops it is under 5 % of its top; the sweep, its tanh, which compresses the top, under 10 %.
    EXPECT_LT(swp.back(), top * TypeParam(0.1));
    EXPECT_GT(swp[on + 100], swp.back());
}


TYPED_TEST(autowah_formats, AShorterAttackReachesItsTopSooner) {
    using stage                 = cattools::autowah_stage<TypeParam, 1, false, true>;
    cattools::autowah_spec fast = still();
    cattools::autowah_spec slow = still();
    fast.attack                 = 0.5;
    slow.attack                 = 40.0;
    const auto x                = pluck<TypeParam>(4800, 4800);
    const auto f                = lane(run_in_blocks<stage>(fast, x), 2, 1);
    const auto s                = lane(run_in_blocks<stage>(slow, x), 2, 1);
    EXPECT_GT(f[240], s[240] * TypeParam(3));
}


TYPED_TEST(autowah_formats, WithTheSensitivityOffTheSweepStaysAtZeroAndTheFilterRestsAtTheBias) {
    using stage                = cattools::autowah_stage<TypeParam, 1, false, true>;
    cattools::autowah_spec off = still();
    off.sensitivity            = -60.0;
    off.bias                   = 400.0;
    off.resonance              = 0.0;
    // A low-pass at 400 Hz passes 50 Hz and holds 6 kHz far down.
    const auto low  = run_in_blocks<stage>(off, sine<TypeParam>(50.0, 19200));
    const auto high = run_in_blocks<stage>(off, sine<TypeParam>(6000.0, 19200));
    EXPECT_EQ(largest(lane(low, 2, 1)), TypeParam(0));
    EXPECT_NEAR(largest(lane(low, 2, 0), 9600), TypeParam(1), TypeParam(0.02));
    EXPECT_LT(largest(lane(high, 2, 0), 9600), TypeParam(0.01));
}


TYPED_TEST(autowah_formats, TheLowPassPassesAConstantAndTheBandPassHoldsItOut) {
    using stage               = cattools::autowah_stage<TypeParam, 1>;
    cattools::autowah_spec lp = still();
    lp.sensitivity            = -60.0;
    cattools::autowah_spec bp = lp;
    bp.response               = cattools::autowah_response::bandpass;
    const std::vector<TypeParam> one(9600, TypeParam(0.5));
    const auto                   l = run_in_blocks<stage>(lp, one);
    const auto                   b = run_in_blocks<stage>(bp, one);
    EXPECT_NEAR(l.back(), TypeParam(0.5), TypeParam(1e-5));
    EXPECT_LT(std::abs(b.back()), TypeParam(1e-5));
}


TYPED_TEST(autowah_formats, AMixOfNoneIsTheInputTimesTheGain) {
    using stage                = cattools::autowah_stage<TypeParam, 2>;
    cattools::autowah_spec dry = still();
    dry.mix                    = 0.0;
    dry.gain                   = -6.0;
    const auto      x          = pluck<TypeParam>(2 * 2400, 2 * 2400);
    const auto      y          = run_in_blocks<stage>(dry, x);
    const TypeParam g          = static_cast<TypeParam>(std::pow(10.0, -6.0 * 0.05));
    for (std::size_t n = 0; n < x.size(); ++n) {
        ASSERT_EQ(y[n], x[n] * g) << n;
    }
}


TYPED_TEST(autowah_formats, TheKeyDrivesTheSweepAndNotTheAudio) {
    using stage = cattools::autowah_stage<TypeParam, 1, true, true>;
    static_assert(catenae::stage_traits<stage>::has_key, "the key is catenae's");
    // The audio silent and the key loud: the sweep rises and the output stays silent.
    const auto                   key = pluck<TypeParam>(4800, 4800);
    const std::vector<TypeParam> silent(4800, TypeParam(0));
    const auto                   y = run_in_blocks<stage>(still(), silent, 64, key);
    EXPECT_EQ(largest(lane(y, 2, 0)), TypeParam(0));
    EXPECT_GT(largest(lane(y, 2, 1)), TypeParam(0.3));

    // The key the audio itself: the stage without a key.
    const auto keyed = run_in_blocks<stage>(still(), key, 64, key);
    const auto plain = run_in_blocks<cattools::autowah_stage<TypeParam, 1, false, true>>(still(), key);
    EXPECT_EQ(keyed, plain);
}


TYPED_TEST(autowah_formats, TheHostPassesTheKeyAndWithoutOneTheKeyIsSilent) {
    using host = cattools::autowah<TypeParam, 1, true, true>;
    static_assert(host::takes_key && host::key_channels == 1, "a key a channel");
    const auto                   x = pluck<TypeParam>(4800, 4800);
    const std::vector<TypeParam> silent(4800, TypeParam(0));
    const auto                   key     = pluck<TypeParam>(4800, 2400, 220.0);
    const auto                   through = [&](const std::vector<TypeParam>* k) {
        auto object = std::make_unique<host>();
        EXPECT_TRUE(object->prepare(still().with_rate_hz(k_rate)).has_value());
        std::vector<TypeParam> y(2 * 4800);
        for (std::size_t at = 0; at < 4800; at += 64) {
            const catenae::span<const TypeParam> in(x.data() + at, 64);
            const catenae::span<TypeParam>       out(y.data() + 2 * at, 2 * 64);
            if (k == nullptr) {
                object->process(in, out);
            }
            else {
                object->process(in, out, catenae::span<const TypeParam>(k->data() + at, 64));
            }
        }
        return y;
    };
    EXPECT_EQ(through(&key), (run_in_blocks<cattools::autowah_stage<TypeParam, 1, true, true>>(still(), x, 64, key)));
    EXPECT_EQ(through(nullptr), through(&silent));
    EXPECT_EQ(largest(lane(through(nullptr), 2, 1)), TypeParam(0));
}


TYPED_TEST(autowah_formats, ChannelsAreIndependentAndTheBlockDoesNotMatter) {
    using stereo             = cattools::autowah_stage<TypeParam, 2>;
    using mono               = cattools::autowah_stage<TypeParam, 1>;
    const auto             a = pluck<TypeParam>(4800, 3000, 110.0);
    const auto             b = pluck<TypeParam>(4800, 1000, 220.0, 0.3);
    std::vector<TypeParam> both(2 * 4800);
    for (std::size_t n = 0; n < 4800; ++n) {
        both[2 * n]     = a[n];
        both[2 * n + 1] = b[n];
    }
    const auto y = run_in_blocks<stereo>(still(), both, 37);
    EXPECT_EQ(lane(y, 2, 0), run_in_blocks<mono>(still(), a, 64));
    EXPECT_EQ(lane(y, 2, 1), run_in_blocks<mono>(still(), b, 1));
}


TYPED_TEST(autowah_formats, TheDrivenCircuitStaysBoundedAndADriveOfNoneIsClean) {
    using stage                   = cattools::autowah_stage<TypeParam, 1>;
    cattools::autowah_spec driven = still();
    driven.drive                  = 24.0;
    driven.resonance              = 0.9;
    const auto x                  = pluck<TypeParam>(9600, 9600, 110.0, 4.0);
    const auto y                  = run_in_blocks<stage>(driven, x);
    EXPECT_TRUE(std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::isfinite(v); }));
    // The tanh holds the band node; the low node follows the driven input, 24 dB over a level of
    // 4, and stands within a fifth of it.
    EXPECT_LT(largest(y), TypeParam(4.0 * std::pow(10.0, 24.0 / 20.0) * 1.2));
    EXPECT_FALSE(stage::from_spec(still().with_rate_hz(k_rate))->design().driven);
    EXPECT_TRUE(stage::from_spec(driven.with_rate_hz(k_rate))->design().driven);
    EXPECT_EQ(stage::from_spec(driven.with_rate_hz(k_rate))->design().oversampler.factor(), 2);
}


TYPED_TEST(autowah_formats, AfterItsTailTheOutputAndTheSweepHaveLetGo) {
    using stage = cattools::autowah_stage<TypeParam, 1, false, true>;
    for (const double res : {0.0, 0.55, 0.95}) {
        cattools::autowah_spec s = still();
        s.resonance              = res;
        s.decay                  = 40.0;
        const auto        made   = stage::from_spec(s.with_rate_hz(k_rate));
        const std::size_t tail   = made->practical_tail_frames();
        ASSERT_GT(tail, 0u);
        ASSERT_LT(tail, 200000u);
        EXPECT_GE(made->tail_frames(), tail);
        const std::size_t on = 4800;
        const auto        y  = run_in_blocks<stage>(s, pluck<TypeParam>(on + tail + 64, on));
        EXPECT_LT(largest(y, 2 * (on + tail)), TypeParam(1e-5)) << res;
    }
}


TYPED_TEST(autowah_formats, ADrivenSectionThatCanOscillateReportsAnEndlessTail) {
    using stage              = cattools::autowah_stage<TypeParam, 1>;
    cattools::autowah_spec s = still();
    s.drive                  = 6.0;
    s.resonance              = 1.0;
    EXPECT_EQ(stage::from_spec(s.with_rate_hz(k_rate))->tail_frames(), cattools::endless_tail);
    s.drive = 0.0; // the clean circuit floors its damping
    EXPECT_LT(stage::from_spec(s.with_rate_hz(k_rate))->tail_frames(), cattools::endless_tail);
}


TYPED_TEST(autowah_formats, TheLatencyIsTheSectionsDelayAtTheBiasAndGrowsWhenDriven) {
    using stage                  = cattools::autowah_stage<TypeParam, 1>;
    const auto             clean = stage::from_spec(still().with_rate_hz(k_rate))->latency();
    cattools::autowah_spec d     = still();
    d.drive                      = 3.0;
    const auto driven            = stage::from_spec(d.with_rate_hz(k_rate))->latency();
    EXPECT_GT(clean.nominal, 0.0f);
    EXPECT_TRUE(std::isfinite(clean.nominal));
    EXPECT_GT(driven.nominal, 0.0f);
    EXPECT_GT(driven.deviation, 0.0f);
}


TYPED_TEST(autowah_formats, AChangeRampsTheNumbersToTheNewDesignAndAChangeOfCircuitJumps) {
    using stage              = cattools::autowah_stage<TypeParam, 1>;
    cattools::autowah_spec a = cattools::autowah_spec{};
    cattools::autowah_spec b = a;
    b.bias                   = 600.0;
    b.resonance              = 0.2;
    auto s                   = *stage::from_spec(a.with_rate_hz(k_rate));
    auto st                  = std::make_unique<typename stage::state>();
    s.reset(*st);
    catenae::no_workspace  none{};
    std::vector<TypeParam> x(64, TypeParam(0.1));
    std::vector<TypeParam> y(64);
    s.set_design(*stage::design_type::from_spec(b.with_rate_hz(k_rate)));
    const std::uint32_t frames = s.design().ramp_frames;
    EXPECT_EQ(frames, 960u);
    s.run(*st, none, x, y);
    EXPECT_NE(st->ramp.current, s.design().numbers);
    for (std::size_t n = 64; n < frames; n += 64) {
        s.run(*st, none, x, y);
    }
    EXPECT_EQ(st->ramp.current, s.design().numbers);

    cattools::autowah_spec c = b;
    c.drive                  = 6.0;
    s.set_design(*stage::design_type::from_spec(c.with_rate_hz(k_rate)));
    s.run(*st, none, catenae::span<const TypeParam>(x.data(), 1), catenae::span<TypeParam>(y.data(), 1));
    EXPECT_TRUE(st->driven);
    EXPECT_EQ(st->ramp.current, s.design().numbers);
}


TYPED_TEST(autowah_formats, TheFactoryVoicingsAreMadeAndTheFixedFilterHasItsSensitivityOff) {
    using stage = cattools::autowah_stage<TypeParam, 1>;
    for (const auto& v : cattools::autowah_factory) {
        EXPECT_TRUE(stage::from_spec(v.with_rate_hz(k_rate)).has_value());
    }
    EXPECT_EQ(stage::from_spec(cattools::autowah_factory[3].with_rate_hz(k_rate))
                  ->design()
                  .numbers[stage::design_type::sensitivity],
              TypeParam(0));
    EXPECT_EQ(cattools::autowah_factory[1].bias, 120.0);
}


TEST(AutowahFormats, FloatStandsNearDouble) {
    const auto x     = pluck<double>(24000, 12000);
    const auto xf    = pluck<float>(24000, 12000);
    const auto d     = run_in_blocks<cattools::autowah_stage<double, 1, false, true>>(still(), x);
    const auto f     = run_in_blocks<cattools::autowah_stage<float, 1, false, true>>(still(), xf);
    double     worst = 0.0;
    for (std::size_t n = 0; n < d.size(); ++n) {
        worst = std::max(worst, std::abs(d[n] - static_cast<double>(f[n])));
    }
    EXPECT_LT(worst, 1e-4);
}


TYPED_TEST(autowah_formats, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host   = cattools::autowah<TypeParam>;
    auto       a = std::make_unique<host>();
    auto       b = std::make_unique<host>();
    const auto x = pluck<TypeParam>(2048, 2048);
    ASSERT_TRUE(a->prepare((cattools::autowah_spec{}).with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare((cattools::autowah_spec{}).with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> ya(1024);
    std::vector<TypeParam> yb(1024);
    a->process(catenae::span<const TypeParam>(x.data(), 1024), catenae::span<TypeParam>(ya));
    a->clear();
    a->process(catenae::span<const TypeParam>(x.data() + 1024, 1024), catenae::span<TypeParam>(ya));
    b->process(catenae::span<const TypeParam>(x.data() + 1024, 1024), catenae::span<TypeParam>(yb));
    EXPECT_EQ(ya, yb);

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            cattools::autowah_spec s = cattools::autowah_factory[static_cast<std::size_t>(i % 4)];
            s.drive                  = (i % 3) * 6.0;
            s.range                  = -3.0 + (i % 7);
            static_cast<void>(a->set(s));
            if (i % 50 == 0) {
                a->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> w(64);
    bool                   finite = true;
    while (!done) {
        a->process(catenae::span<const TypeParam>(x.data(), 64), catenae::span<TypeParam>(w));
        finite = finite && std::all_of(w.begin(), w.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}
