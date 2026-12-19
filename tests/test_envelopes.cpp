/// @file test_envelopes.cpp
/// @brief `cattools::adsr` and `cattools::vca`: their stages and their hosts.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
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

#include "cattools/adsr.h"
#include "cattools/vca.h"

namespace {

    constexpr double k_pi   = 3.14159265358979323846;
    constexpr double k_rate = 48000.0;


    /// `x` (`In` samples a frame) through a stage of `spec`, from rest, in buffers of `buffer` frames;
    /// `Out` samples a frame out.
    template <typename Stage, std::size_t In = Stage::input_port::channels,
              std::size_t Out = Stage::output_port::channels>
    std::vector<typename Stage::sample_type> run_in_blocks(const typename Stage::spec_type&                spec,
                                                           const std::vector<typename Stage::sample_type>& x,
                                                           std::size_t                                     buffer) {
        using sample     = typename Stage::sample_type;
        const auto stage = Stage::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        const std::size_t     frames = x.size() / In;
        std::vector<sample>   y(frames * Out);
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t n = std::min(buffer, frames - at);
            stage->run(*st, none, catenae::span<const sample>(x.data() + at * In, n * In),
                       catenae::span<sample>(y.data() + at * Out, n * Out));
        }
        return y;
    }


    /// A gate of `level` from frame `on` to `off`, `frames` long.
    template <typename T>
    std::vector<T> gate(std::size_t frames, std::size_t on, std::size_t off, double level = 1.0) {
        std::vector<T> g(frames, T(0));
        for (std::size_t n = on; n < std::min(off, frames); ++n) {
            g[n] = static_cast<T>(level);
        }
        return g;
    }


    template <typename T>
    std::vector<T> noise(std::size_t frames, double level) {
        std::vector<T> out(frames);
        unsigned       s = 12345u;
        for (T& x : out) {
            s = s * 1664525u + 1013904223u;
            x = static_cast<T>(level * (static_cast<double>(s) / 2147483648.0 - 1.0));
        }
        return out;
    }


    template <typename T>
    class adsr_formats : public ::testing::Test {};

    template <typename T>
    class vca_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;


    TYPED_TEST_SUITE(adsr_formats, formats, ); // the empty name generator: Clang asks for the third argument
    TYPED_TEST_SUITE(vca_formats, formats, );

    constexpr std::array<cattools::adsr_curve, 4> k_curves = {
        cattools::adsr_curve::analog, cattools::adsr_curve::hybrid, cattools::adsr_curve::linear,
        cattools::adsr_curve::exponential};

} // namespace


// ---- tap.adsr~ -----------------------------------------------------------------------------

TYPED_TEST(adsr_formats, IsAStageOfGatesInAndEnvelopesOutWithNoLatency) {
    using stage = cattools::adsr_stage<TypeParam, 2>;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(stage::input_port::channels == 2 && stage::output_port::channels == 2, "a gate a channel");
    static_assert(stage::is_in_place, "in place");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
    static_assert(stage::exact_latency == catenae::ratio{0, 1}, "a gate's frame is the envelope's first");
    const auto g = gate<TypeParam>(4, 0, 4);
    const auto y = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>({}, g, 64);
    EXPECT_GT(y[0], TypeParam(0));
}


TYPED_TEST(adsr_formats, RefusesANumberNotFiniteAndHoldsItsRanges) {
    using stage             = cattools::adsr_stage<TypeParam, 1>;
    const double        nan = std::numeric_limits<double>::quiet_NaN();
    cattools::adsr_spec bad{};
    bad.sustain = nan;
    EXPECT_EQ(stage::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(typename stage::spec_type{}.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    cattools::adsr_spec wide{};
    wide.attack    = 0.01;
    wide.release   = 1e9;
    wide.threshold = 4.0;
    wide.velocity  = -1.0;
    const auto s   = stage::from_spec(wide.with_rate_hz(k_rate));
    ASSERT_TRUE(s.has_value());
    EXPECT_EQ(s->design().attack_step, static_cast<TypeParam>(1.0 / 48.0)); // 1 ms
    EXPECT_EQ(s->design().release_step, static_cast<TypeParam>(1.0 / (60.0 * k_rate)));
    EXPECT_EQ(s->design().threshold, TypeParam(1));
    EXPECT_EQ(s->design().velocity, TypeParam(0));
}


TYPED_TEST(adsr_formats, TheAnalogAttackReachesThePeakAtTheAttackTimeItsMidpointNear065) {
    cattools::adsr_spec spec{};
    spec.attack     = 10.0; // 480 frames
    const auto g    = gate<TypeParam>(2000, 0, 2000);
    const auto y    = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 64);
    const auto peak = std::find(y.begin(), y.end(), TypeParam(1));
    const auto at   = static_cast<std::size_t>(peak - y.begin());
    EXPECT_GE(at, 478u);
    EXPECT_LE(at, 480u);
    // Half the time: 1.4 (1 - 1 / sqrt(3.5)).
    EXPECT_NEAR(static_cast<double>(y[239]), 1.4 * (1.0 - 1.0 / std::sqrt(3.5)), 2e-3);
}


TYPED_TEST(adsr_formats, TheAnalogDecayClosesNinetyFivePercentOfItsGapAtTheDecayTime) {
    cattools::adsr_spec spec{};
    spec.attack       = 1.0;
    spec.decay        = 100.0; // 4,800 frames
    spec.sustain      = -6.0;
    const auto   g    = gate<TypeParam>(48000, 0, 48000);
    const auto   y    = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 64);
    const auto   peak = static_cast<std::size_t>(std::find(y.begin(), y.end(), TypeParam(1)) - y.begin());
    const double sus  = std::pow(10.0, -6.0 / 20.0);
    const double left = (static_cast<double>(y[peak + 4800]) - sus) / (1.0 - sus);
    EXPECT_NEAR(left, 0.05, 1e-3);
    EXPECT_NEAR(static_cast<double>(y.back()), sus, 1e-6);
}


TYPED_TEST(adsr_formats, EveryCurveReleasesToExactlyZeroWithinItsTail) {
    for (const cattools::adsr_curve curve : k_curves) {
        cattools::adsr_spec spec{};
        spec.attack      = 5.0;
        spec.decay       = 20.0;
        spec.sustain     = 6.0; // above full scale
        spec.release     = 300.0;
        spec.velocity    = 1.0;
        spec.curve       = curve;
        const auto stage = cattools::adsr_stage<TypeParam, 1>::from_spec(spec.with_rate_hz(k_rate));
        ASSERT_TRUE(stage.has_value());
        const std::size_t tail = stage->tail_frames();
        const auto        g    = gate<TypeParam>(4800 + tail + 10, 0, 4800, 2.0);
        const auto        y    = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 64);
        EXPECT_GT(y[4799], TypeParam(1.9)) << static_cast<int>(curve);
        EXPECT_EQ(y[4800 + tail - 1], TypeParam(0)) << static_cast<int>(curve);
        EXPECT_EQ(stage->practical_tail_frames(), tail);
    }
}


TYPED_TEST(adsr_formats, TheGatesAmplitudeIsTheVelocityUnderTheSensitivity) {
    const auto peak_of = [](double velocity, double level) {
        cattools::adsr_spec spec{};
        spec.attack   = 2.0;
        spec.velocity = velocity;
        const auto g  = gate<TypeParam>(400, 0, 400, level);
        const auto y  = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 64);
        return static_cast<double>(*std::max_element(y.begin(), y.end()));
    };
    EXPECT_EQ(peak_of(0.0, 2.0), 1.0);
    EXPECT_EQ(peak_of(1.0, 2.0), 2.0);
    EXPECT_NEAR(peak_of(0.5, 2.0), 1.5, 1e-7);
    EXPECT_NEAR(peak_of(1.0, 0.5), 0.5, 1e-7);
}


TYPED_TEST(adsr_formats, AGateOpensAboveTheThresholdAlone) {
    const auto quiet = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>({}, gate<TypeParam>(200, 0, 200, 0.004), 64);
    const auto plain = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>({}, gate<TypeParam>(200, 0, 200, 0.01), 64);
    EXPECT_TRUE(std::all_of(quiet.begin(), quiet.end(), [](TypeParam v) { return std::fpclassify(v) == FP_ZERO; }));
    EXPECT_GT(plain.back(), TypeParam(0));
}


TYPED_TEST(adsr_formats, ARetriggerRisesFromWhereTheEnvelopeIs) {
    for (const cattools::adsr_curve curve : k_curves) {
        cattools::adsr_spec spec{};
        spec.attack  = 5.0;
        spec.release = 200.0;
        spec.curve   = curve;
        auto g       = gate<TypeParam>(3000, 0, 1000);
        for (std::size_t n = 1500; n < 3000; ++n) {
            g[n] = TypeParam(1);
        }
        const auto y = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 64);
        EXPECT_GT(y[1499], TypeParam(0)) << static_cast<int>(curve); // still releasing
        EXPECT_GT(y[1500], y[1499]) << static_cast<int>(curve);
        if (curve != cattools::adsr_curve::exponential) {
            // The straight and RC attacks climb from where the release left them, by a step.
            EXPECT_LT(y[1500] - y[1499], TypeParam(0.1)) << static_cast<int>(curve);
        }
    }
}


TYPED_TEST(adsr_formats, TheLinearCurvesAttackIsAStraightLineOfAFrameAStep) {
    cattools::adsr_spec spec{};
    spec.attack  = 10.0;
    spec.curve   = cattools::adsr_curve::linear;
    const auto y = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, gate<TypeParam>(600, 0, 600), 64);
    for (std::size_t n = 0; n < 470; ++n) {
        EXPECT_NEAR(static_cast<double>(y[n]), static_cast<double>(n + 1) / 480.0, 1e-5);
    }
}


TYPED_TEST(adsr_formats, AnyBlockingGivesTheSameSamplesAndChannelsAreIndependent) {
    std::vector<TypeParam> g(6000, TypeParam(0));
    std::vector<TypeParam> pair(12000, TypeParam(0));
    for (std::size_t n = 0; n < 6000; ++n) {
        g[n]            = (n % 1700) < 900 ? TypeParam(1.5) : TypeParam(0);
        pair[2 * n]     = g[n];
        pair[2 * n + 1] = (n % 900) < 300 ? TypeParam(1) : TypeParam(0);
    }
    for (const cattools::adsr_curve curve : k_curves) {
        cattools::adsr_spec spec{};
        spec.attack      = 3.0;
        spec.decay       = 10.0;
        spec.release     = 20.0;
        spec.velocity    = 0.5;
        spec.curve       = curve;
        const auto whole = run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 6000);
        EXPECT_EQ((run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 1)), whole);
        EXPECT_EQ((run_in_blocks<cattools::adsr_stage<TypeParam, 1>>(spec, g, 37)), whole);
        const auto two = run_in_blocks<cattools::adsr_stage<TypeParam, 2>>(spec, pair, 64);
        for (std::size_t n = 0; n < 6000; ++n) {
            ASSERT_EQ(two[2 * n], whole[n]);
        }
    }
}


TYPED_TEST(adsr_formats, TheHostsClearIsSilenceAndAControlThreadSetsWhileAudioRuns) {
    using host = cattools::adsr<TypeParam>;
    auto a     = std::make_unique<host>();
    ASSERT_TRUE(a->prepare(cattools::adsr_spec{}.with_rate_hz(k_rate)).has_value());
    const auto             g = gate<TypeParam>(256, 0, 256);
    std::vector<TypeParam> y(256);
    a->process(catenae::span<const TypeParam>(g), catenae::span<TypeParam>(y));
    EXPECT_GT(y.back(), TypeParam(0));
    a->clear();
    const std::vector<TypeParam> closed(64, TypeParam(0));
    std::vector<TypeParam>       z(64);
    a->process(catenae::span<const TypeParam>(closed), catenae::span<TypeParam>(z));
    EXPECT_TRUE(std::all_of(z.begin(), z.end(), [](TypeParam v) { return std::fpclassify(v) == FP_ZERO; }));

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            cattools::adsr_spec s{};
            s.attack  = 1.0 + i % 7;
            s.sustain = -3.0 * (i % 5);
            s.curve   = k_curves[static_cast<std::size_t>(i % 4)];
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
        a->process(catenae::span<const TypeParam>(g.data(), 64), catenae::span<TypeParam>(w));
        finite = finite && std::all_of(w.begin(), w.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}


// ---- tap.vca~ ------------------------------------------------------------------------------

namespace {

    /// `x` (`Ch` channels interleaved) through an amplifier of `spec`, from rest, its gain `g` a
    /// frame, in buffers of `buffer` frames.
    template <typename Stage>
    std::vector<typename Stage::sample_type>
    amplified(const cattools::vca_spec& spec, const std::vector<typename Stage::sample_type>& x,
              const std::vector<typename Stage::sample_type>& g, std::size_t buffer) {
        using sample                = typename Stage::sample_type;
        constexpr std::size_t ch    = Stage::input_port::channels;
        const auto            stage = Stage::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        const std::size_t     frames = x.size() / ch;
        std::vector<sample>   y(frames * ch);
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t n = std::min(buffer, frames - at);
            stage->run(*st, none, catenae::span<const sample>(x.data() + at * ch, n * ch),
                       catenae::span<sample>(y.data() + at * ch, n * ch),
                       catenae::span<const sample>(g.data() + at, n));
        }
        return y;
    }


    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, double level) {
        std::vector<T> out(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            out[n] = static_cast<T>(level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return out;
    }


    template <typename T>
    cattools::vca_spec circuit(cattools::vca_circuit c, bool dc_block = true) {
        cattools::vca_spec s{};
        s.circuit  = c;
        s.dc_block = dc_block;
        return s;
    }

} // namespace


TYPED_TEST(vca_formats, IsAStageOfTheAudioWhoseGainIsAControlOfLevel) {
    using stage = cattools::vca_stage<TypeParam, 2>;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(stage::input_port::channels == 2 && stage::output_port::channels == 2, "the audio in and out");
    static_assert(
        std::is_same<typename catenae::stage_traits<stage>::controls,
                     catenae::control_list<
                         catenae::control_at<stage, catenae::control_port<TypeParam, catenae::unit::level>>>>::value,
        "the gain, a control of level");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
}


TYPED_TEST(vca_formats, RefusesANumberNotFiniteAndHoldsItsRanges) {
    using stage = cattools::vca_stage<TypeParam, 1>;
    cattools::vca_spec bad{};
    bad.drive = std::numeric_limits<double>::infinity();
    EXPECT_EQ(stage::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(typename stage::spec_type{}.with_rate_hz(-1.0)).error(), catenae::status::out_of_range);
    cattools::vca_spec wide{};
    wide.drive = 100.0;
    wide.bias  = -9.0;
    EXPECT_EQ(stage::from_spec(wide.with_rate_hz(k_rate))->design().drive, TypeParam(12));
    EXPECT_EQ(stage::from_spec(wide.with_rate_hz(k_rate))->design().bias, TypeParam(-2));
}


TYPED_TEST(vca_formats, TheCleanCircuitIsTheProductBitForBit) {
    const auto x = noise<TypeParam>(2048, 1.0);
    const auto g = sine<TypeParam>(3.0, 2048, 2.0);
    const auto y =
        amplified<cattools::vca_stage<TypeParam, 1>>(circuit<TypeParam>(cattools::vca_circuit::clean), x, g, 64);
    for (std::size_t n = 0; n < x.size(); ++n) {
        ASSERT_EQ(y[n], x[n] * g[n]);
    }
}


TYPED_TEST(vca_formats, TheWarmStageIsUnityAtZeroAndExactlyZeroAtRest) {
    using stage      = cattools::vca_stage<TypeParam, 1>;
    const auto s     = stage::from_spec(circuit<TypeParam>(cattools::vca_circuit::warm).with_rate_hz(k_rate));
    const auto slope = static_cast<double>(s->shape(TypeParam(1e-4))) / 1e-4;
    EXPECT_NEAR(slope, 1.0, 1e-3);
    EXPECT_EQ(s->shape(TypeParam(0)), TypeParam(0));
    // Hot signals compress: a full-scale level comes out smaller.
    EXPECT_LT(s->shape(TypeParam(1)), TypeParam(0.9));
    // An odd swing gives an asymmetric output: even harmonics.
    EXPECT_GT(std::abs(s->shape(TypeParam(0.8)) + s->shape(TypeParam(-0.8))), TypeParam(0.01));
}


TYPED_TEST(vca_formats, TheWarmCouplingTakesOutTheDcTheBiasLeaves) {
    const std::size_t            frames = 96000;
    const auto                   x      = sine<TypeParam>(220.0, frames, 0.9);
    const std::vector<TypeParam> g(frames, TypeParam(1));
    const auto                   mean_of_last = [&](const std::vector<TypeParam>& y) {
        double sum = 0.0;
        for (std::size_t n = frames - 48000; n < frames; ++n) {
            sum += static_cast<double>(y[n]);
        }
        return sum / 48000.0;
    };
    const auto coupled =
        amplified<cattools::vca_stage<TypeParam, 1>>(circuit<TypeParam>(cattools::vca_circuit::warm), x, g, 64);
    const auto bare =
        amplified<cattools::vca_stage<TypeParam, 1>>(circuit<TypeParam>(cattools::vca_circuit::warm, false), x, g, 64);
    EXPECT_GT(std::abs(mean_of_last(bare)), 0.01);
    EXPECT_LT(std::abs(mean_of_last(coupled)), 1e-4);
}


TYPED_TEST(vca_formats, TheSwingStageIsOddAndCompresses) {
    const auto s = cattools::vca_stage<TypeParam, 1>::from_spec(
        circuit<TypeParam>(cattools::vca_circuit::swing).with_rate_hz(k_rate));
    for (const double v : {0.1, 0.5, 1.0, 3.0}) {
        EXPECT_EQ(s->shape(TypeParam(-v)), -s->shape(TypeParam(v)));
    }
    EXPECT_NEAR(static_cast<double>(s->shape(TypeParam(1e-4))) / 1e-4, 1.0, 1e-6);
    EXPECT_LT(s->shape(TypeParam(1)), TypeParam(0.5)); // tanh(2) / 2
}


TYPED_TEST(vca_formats, TheWarmCouplingFallsToExactlyZeroWithinItsTail) {
    const auto stage = cattools::vca_stage<TypeParam, 1>::from_spec(
        circuit<TypeParam>(cattools::vca_circuit::warm).with_rate_hz(k_rate));
    const std::size_t      tail = stage->tail_frames();
    const std::size_t      loud = 4800;
    std::vector<TypeParam> x(loud + tail + 8, TypeParam(0));
    std::vector<TypeParam> g(x.size(), TypeParam(0));
    for (std::size_t n = 0; n < loud; ++n) {
        x[n] = TypeParam(1);
        g[n] = TypeParam(12); // the largest positive output, held
    }
    const auto y =
        amplified<cattools::vca_stage<TypeParam, 1>>(circuit<TypeParam>(cattools::vca_circuit::warm), x, g, 64);
    EXPECT_NE(y[loud], TypeParam(0));
    EXPECT_EQ(y[loud + tail - 1], TypeParam(0));
    EXPECT_EQ((cattools::vca_stage<TypeParam, 1>::from_spec(cattools::vca_spec{}.with_rate_hz(k_rate))->tail_frames()),
              0u); // clean
}


TYPED_TEST(vca_formats, OneGainDrivesEveryChannelAndAnySplitGivesTheSameSamples) {
    const std::size_t      frames = 4096;
    const auto             a      = noise<TypeParam>(frames, 0.8);
    const auto             b      = sine<TypeParam>(440.0, frames, 0.7);
    const auto             g      = sine<TypeParam>(5.0, frames, 2.5);
    std::vector<TypeParam> two(2 * frames);
    for (std::size_t n = 0; n < frames; ++n) {
        two[2 * n]     = a[n];
        two[2 * n + 1] = b[n];
    }
    for (int c = 0; c < 3; ++c) {
        const auto spec  = circuit<TypeParam>(static_cast<cattools::vca_circuit>(c));
        const auto left  = amplified<cattools::vca_stage<TypeParam, 1>>(spec, a, g, 64);
        const auto right = amplified<cattools::vca_stage<TypeParam, 1>>(spec, b, g, 64);
        const auto both  = amplified<cattools::vca_stage<TypeParam, 2>>(spec, two, g, 64);
        for (std::size_t n = 0; n < frames; ++n) {
            ASSERT_EQ(both[2 * n], left[n]);
            ASSERT_EQ(both[2 * n + 1], right[n]);
        }
        EXPECT_EQ((amplified<cattools::vca_stage<TypeParam, 1>>(spec, a, g, 1)), left);
        EXPECT_EQ((amplified<cattools::vca_stage<TypeParam, 1>>(spec, a, g, 333)), left);
    }
}


TYPED_TEST(vca_formats, TheFloatWarmCurveIsTheDoubleOneWithinItsRounding) {
    const auto f =
        cattools::vca_stage<float, 1>::from_spec(circuit<float>(cattools::vca_circuit::warm).with_rate_hz(k_rate));
    const auto d =
        cattools::vca_stage<double, 1>::from_spec(circuit<double>(cattools::vca_circuit::warm).with_rate_hz(k_rate));
    double worst = 0.0;
    for (int i = -3000; i <= 3000; ++i) {
        const double v = i / 1000.0;
        worst          = std::max(worst, std::abs(static_cast<double>(f->shape(static_cast<float>(v))) - d->shape(v)));
    }
    EXPECT_LT(worst, 1e-6);
}


TYPED_TEST(vca_formats, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host      = cattools::vca<TypeParam>;
    auto       a    = std::make_unique<host>();
    auto       b    = std::make_unique<host>();
    const auto x    = noise<TypeParam>(2048, 0.9);
    const auto g    = sine<TypeParam>(2.0, 2048, 3.0);
    const auto warm = circuit<TypeParam>(cattools::vca_circuit::warm);
    ASSERT_TRUE(a->prepare(warm.with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(warm.with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> ya(1024);
    std::vector<TypeParam> yb(1024);
    const auto first  = [&](const std::vector<TypeParam>& v) { return catenae::span<const TypeParam>(v.data(), 1024); };
    const auto second = [&](const std::vector<TypeParam>& v) {
        return catenae::span<const TypeParam>(v.data() + 1024, 1024);
    };
    a->process(first(x), catenae::span<TypeParam>(ya), first(g));
    a->clear();
    a->process(second(x), catenae::span<TypeParam>(ya), second(g));
    b->process(second(x), catenae::span<TypeParam>(yb), second(g));
    EXPECT_EQ(ya, yb);

    // With no gain signal, the gain is held: 1 from rest, as a clean multiply by 1 gives.
    auto c = std::make_unique<host>();
    ASSERT_TRUE(c->prepare(cattools::vca_spec{}.with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> yc(1024);
    c->process(first(x), catenae::span<TypeParam>(yc));
    EXPECT_TRUE(std::equal(yc.begin(), yc.end(), x.begin()));

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            cattools::vca_spec s{};
            s.circuit = static_cast<cattools::vca_circuit>(i % 3);
            s.drive   = 0.5 + i % 11;
            s.bias    = -1.0 + 0.2 * (i % 10);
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
        a->process(catenae::span<const TypeParam>(x.data(), 64), catenae::span<TypeParam>(w),
                   catenae::span<const TypeParam>(g.data(), 64));
        finite = finite && std::all_of(w.begin(), w.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}
