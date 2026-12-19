/// @file test_tb303.cpp
/// @brief `cattools::tb303`: the TB-303 voice, its stage and its host.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/tb303.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// A voice's stage, its state and the frames it has run.
    template <typename T>
    struct rig {
        explicit rig(const cattools::tb303_spec& spec)
        : stage(*cattools::tb303<T>::from_spec(spec.with_rate_hz(k_rate)))
        , st(std::make_unique<typename cattools::tb303<T>::state>()) {
            stage.reset(*st);
        }

        /// `frames` of the voice at `pitch` with the gate at `gate`.
        std::vector<T> play(double pitch, double gate, std::size_t frames) {
            std::vector<T> in(2 * frames);
            for (std::size_t n = 0; n < frames; ++n) {
                in[2 * n]     = static_cast<T>(pitch);
                in[2 * n + 1] = static_cast<T>(gate);
            }
            std::vector<T>        out(frames);
            catenae::no_workspace none{};
            stage.run(*st, none, catenae::span<const T>(in), catenae::span<T>(out));
            return out;
        }

        cattools::tb303<T>                                  stage;
        std::unique_ptr<typename cattools::tb303<T>::state> st;
    };


    /// A plain voice: the filter open, no envelope on it, the decay long.
    cattools::tb303_spec open_voice() {
        cattools::tb303_spec s{};
        s.cutoff    = 5000.0;
        s.resonance = 0.0;
        s.envmod    = 0.0;
        s.decay     = 2000.0;
        s.smooth    = 0.0;
        return s;
    }


    /// The frequency of `x` by its rising zero crossings, interpolated, over its last `frames`.
    template <typename T>
    double frequency_of(const std::vector<T>& x, std::size_t frames) {
        double first = -1.0;
        double last  = -1.0;
        int    count = 0;
        for (std::size_t n = x.size() - frames; n < x.size(); ++n) {
            const double a = static_cast<double>(x[n - 1]);
            const double b = static_cast<double>(x[n]);
            if (a < 0.0 && b >= 0.0) {
                const double at = static_cast<double>(n - 1) + a / (a - b);
                if (first < 0.0) {
                    first = at;
                }
                else {
                    ++count;
                }
                last = at;
            }
        }
        return count > 0 ? k_rate * static_cast<double>(count) / (last - first) : 0.0;
    }


    template <typename T>
    double peak_of(const std::vector<T>& x) {
        double p = 0.0;
        for (const T v : x) {
            p = std::max(p, std::abs(static_cast<double>(v)));
        }
        return p;
    }


    template <typename T>
    class tb303_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;


    TYPED_TEST_SUITE(tb303_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(tb303_formats, IsAStageWhoseConfigurationIsPlainNumbers) {
    using stage = cattools::tb303<TypeParam>;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(stage::input_port::channels == 2, "pitch and gate");
    static_assert(stage::output_port::channels == 1, "one voice");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_trivially_copyable<typename stage::design_type>::value, "so is a design");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
    EXPECT_GT(stage::from_spec(typename stage::spec_type{}.with_rate_hz(k_rate))->latency().nominal, 0.0f);
}


TYPED_TEST(tb303_formats, RefusesANumberNotFiniteAndARateNotAboveZero) {
    using stage = cattools::tb303<TypeParam>;
    cattools::tb303_spec s{};
    s.envmod = std::numeric_limits<double>::infinity();
    EXPECT_EQ(stage::from_spec(s.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(typename stage::spec_type{}.with_rate_hz(-1.0)).error(), catenae::status::out_of_range);
    EXPECT_EQ(
        stage::from_spec(typename stage::spec_type{}.with_rate_hz(std::numeric_limits<double>::quiet_NaN())).error(),
        catenae::status::invalid_argument);
}


TYPED_TEST(tb303_formats, IsSilentUntilTheGateRises) {
    rig<TypeParam> v(open_voice());
    const auto     y = v.play(45.0, 0.0, 4800);
    EXPECT_EQ(peak_of(y), 0.0);
}


TYPED_TEST(tb303_formats, PlaysThePitchItIsGiven) {
    for (const double tuning : {0.0, 100.0, -350.0}) {
        auto spec   = open_voice();
        spec.tuning = tuning;
        rig<TypeParam> v(spec);
        const auto     y    = v.play(57.0, 1.0, 48000);
        const double   want = 220.0 * std::exp2(tuning / 1200.0);
        EXPECT_NEAR(frequency_of(y, 24000) / want, 1.0, 1e-4) << "tuning " << tuning;
    }
}


TYPED_TEST(tb303_formats, APitchMovedWhileTheGateIsHeldSlides) {
    rig<TypeParam> v(open_voice());
    v.play(48.0, 1.0, 4800);
    const TypeParam vca = v.st->vca;
    v.play(60.0, 1.0, 1);
    EXPECT_EQ(v.st->target, TypeParam(60));
    EXPECT_GT(v.st->pitch, TypeParam(48));
    EXPECT_LT(v.st->pitch, TypeParam(48.5)); // the RC has begun
    EXPECT_FALSE(v.st->vca_rising);          // and nothing fired again
    EXPECT_LT(v.st->vca, vca);
    const auto y = v.play(60.0, 1.0, 48000); // 16 time constants of the 60 ms RC
    EXPECT_NEAR(static_cast<double>(v.st->pitch), 60.0, 1e-4);
    EXPECT_NEAR(frequency_of(y, 24000) / 261.6255653005986, 1.0, 1e-4);
}


TYPED_TEST(tb303_formats, ANewNoteAfterTheGateFallsJumps) {
    rig<TypeParam> v(open_voice());
    v.play(48.0, 1.0, 4800);
    v.play(48.0, 0.0, 10);
    v.play(60.0, 1.0, 1);
    EXPECT_EQ(v.st->pitch, TypeParam(60));
    EXPECT_TRUE(v.st->vca_rising);
}


TYPED_TEST(tb303_formats, TheGatesAmplitudeAboveOneAccents) {
    auto spec   = open_voice();
    spec.accent = 1.0;
    rig<TypeParam> plain(spec);
    rig<TypeParam> accented(spec);
    const double   a = peak_of(plain.play(45.0, 1.0, 4800));
    const double   b = peak_of(accented.play(45.0, 2.0, 4800));
    EXPECT_EQ(accented.st->note_accent, TypeParam(1));
    EXPECT_GT(b / a, 1.6); // twice the VCA's level, less what the filter and its diodes take
}


TYPED_TEST(tb303_formats, AccentsCloseTogetherChargeTheSweepHigher) {
    auto spec      = open_voice();
    spec.cutoff    = 300.0;
    spec.envmod    = 0.5;
    spec.accent    = 1.0;
    spec.resonance = 1.0;
    rig<TypeParam> v(spec);
    TypeParam      first = 0;
    for (int note = 0; note < 4; ++note) {
        v.play(45.0, 2.0, 3000);
        if (note == 0) {
            first = v.st->c13;
        }
        v.play(45.0, 0.0, 3000);
    }
    EXPECT_GT(v.st->c13, TypeParam(0));
    EXPECT_GT(first, TypeParam(0));
    v.play(45.0, 2.0, 3000);
    EXPECT_GT(v.st->c13, first); // the capacitor's memory across notes
}


TYPED_TEST(tb303_formats, AfterTheGateFallsItIsSilentWithinItsTail) {
    for (const auto vca : {cattools::tb303_vca::clean, cattools::tb303_vca::warm}) {
        auto spec      = open_voice();
        spec.vca       = vca;
        spec.resonance = 1.2;
        spec.attack    = 30.0;
        rig<TypeParam> v(spec);
        v.play(40.0, 2.0, 200); // falls while the VCA still rises
        const std::size_t tail = v.stage.tail_frames();
        const auto        y    = v.play(40.0, 0.0, tail + 4800);
        EXPECT_GT(peak_of(std::vector<TypeParam>(y.begin(), y.begin() + 100)), 0.0);
        EXPECT_EQ(peak_of(std::vector<TypeParam>(y.begin() + static_cast<std::ptrdiff_t>(tail), y.end())), 0.0)
            << "tail " << tail;
        EXPECT_LT(v.stage.practical_tail_frames(), tail);
    }
}


TYPED_TEST(tb303_formats, AnyBlockingGivesTheSameSamples) {
    auto spec      = open_voice();
    spec.cutoff    = 400.0;
    spec.envmod    = 0.8;
    spec.resonance = 1.2;
    spec.waveform  = 0.5;
    spec.smooth    = 5.0;
    spec.tolerance = 0.5;
    std::vector<TypeParam> in(2 * 12000);
    for (std::size_t n = 0; n < 12000; ++n) {
        in[2 * n]     = (n / 1500) % 2 == 0 ? TypeParam(36) : TypeParam(48);
        in[2 * n + 1] = static_cast<TypeParam>((n % 3000) < 2500 ? ((n / 3000) % 2 == 0 ? 1.0 : 1.5) : 0.0);
    }
    const auto run = [&](std::size_t buffer) {
        rig<TypeParam>         v(spec);
        std::vector<TypeParam> out(12000);
        catenae::no_workspace  none{};
        for (std::size_t at = 0; at < 12000; at += buffer) {
            const std::size_t n = std::min(buffer, 12000 - at);
            v.stage.run(*v.st, none, catenae::span<const TypeParam>(in.data() + 2 * at, 2 * n),
                        catenae::span<TypeParam>(out.data() + at, n));
        }
        return out;
    };
    const auto a = run(1);
    EXPECT_EQ(a, run(64));
    EXPECT_EQ(a, run(12000));
}


TYPED_TEST(tb303_formats, AChangeRampsItsNumbersOverTheSmoothingTime) {
    auto spec   = open_voice();
    spec.smooth = 10.0;
    rig<TypeParam> v(spec);
    auto           next = spec;
    next.cutoff         = 300.0;
    next.envmod         = 1.0;
    next.gain           = -12.0;
    const auto goal     = *cattools::tb303_design<TypeParam>::from_spec(next.with_rate_hz(k_rate));
    ASSERT_EQ(goal.ramp_frames, 480u);
    v.stage.set_design(goal);
    v.play(45.0, 1.0, 479);
    EXPECT_NE(v.st->ramp.current, goal.numbers);
    v.play(45.0, 1.0, 1);
    EXPECT_EQ(v.st->ramp.current, goal.numbers);
}


TYPED_TEST(tb303_formats, AtToleranceZeroEverySeedIsTheSameUnit) {
    auto a = open_voice();
    auto b = open_voice();
    a.seed = 3;
    b.seed = 41;
    rig<TypeParam> x(a);
    rig<TypeParam> y(b);
    EXPECT_EQ(x.play(45.0, 1.0, 4800), y.play(45.0, 1.0, 4800));
    a.tolerance = 1.0;
    b.tolerance = 1.0;
    rig<TypeParam> u(a);
    rig<TypeParam> w(b);
    EXPECT_NE(u.play(45.0, 1.0, 4800), w.play(45.0, 1.0, 4800));
}


TYPED_TEST(tb303_formats, TheHostsMessagesArriveInTheirOrder) {
    using voice = cattools::tb303_voice<TypeParam>;
    auto spec   = open_voice();
    auto host   = std::make_unique<voice>();
    ASSERT_TRUE(host->prepare(spec.with_rate_hz(k_rate)).has_value());
    rig<TypeParam> ref(spec);

    std::vector<TypeParam> got(1000);
    host->note(50.0, 1.0);
    host->release();
    host->note(52.0, 0.25);
    host->pitch(55.0);
    host->note(57.0, 0.0, true); // a slide: the gate is held
    host->process(catenae::span<TypeParam>(got));
    using event = cattools::tb303_event;
    for (const event e : {event{event::note, 50.0, 1.0, false}, event{event::release, 0.0, 0.0, false},
                          event{event::note, 52.0, 0.25, false}, event{event::pitch, 55.0, 0.0, false},
                          event{event::note, 57.0, 0.0, true}}) {
        ref.stage.event(*ref.st, e);
    }
    EXPECT_EQ(ref.st->note_accent, TypeParam(0.25));
    EXPECT_EQ(got, ref.play(57.0, 0.0, 1000));

    host->release();
    host->bang();
    host->process(catenae::span<TypeParam>(got));
    ref.stage.event(*ref.st, {event::release, 0.0, 0.0, false});
    ref.stage.event(*ref.st, {event::bang, 0.0, 0.0, false});
    EXPECT_EQ(ref.st->pitch, TypeParam(57));
    EXPECT_EQ(got, ref.play(57.0, 0.0, 1000));

    host->clear();
    host->process(catenae::span<TypeParam>(got));
    EXPECT_EQ(peak_of(got), 0.0);
}


TYPED_TEST(tb303_formats, PastSixteenMessagesBetweenBlocksTheOldestAreLost) {
    using voice = cattools::tb303_voice<TypeParam>;
    auto a      = std::make_unique<voice>();
    auto b      = std::make_unique<voice>();
    ASSERT_TRUE(a->prepare(open_voice().with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(open_voice().with_rate_hz(k_rate)).has_value());
    a->note(40.0); // lost
    for (int i = 0; i < 30; ++i) {
        a->pitch(30.0 + i);
    }
    a->bang();
    b->pitch(59.0);
    b->bang();
    std::vector<TypeParam> ya(2000);
    std::vector<TypeParam> yb(2000);
    a->process(catenae::span<TypeParam>(ya));
    b->process(catenae::span<TypeParam>(yb));
    EXPECT_EQ(ya, yb);
}


TYPED_TEST(tb303_formats, TheHostRunsFromItsSignalsAsTheStageDoes) {
    using voice = cattools::tb303_voice<TypeParam>;
    auto host   = std::make_unique<voice>();
    ASSERT_TRUE(host->prepare(open_voice().with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> in(2 * 2000);
    for (std::size_t n = 0; n < 2000; ++n) {
        in[2 * n]     = TypeParam(43);
        in[2 * n + 1] = n < 1500 ? TypeParam(1.5) : TypeParam(0);
    }
    std::vector<TypeParam> got(2000);
    EXPECT_EQ(host->process(catenae::span<const TypeParam>(in), catenae::span<TypeParam>(got)), 2000u);
    rig<TypeParam>         ref(open_voice());
    std::vector<TypeParam> want(2000);
    catenae::no_workspace  none{};
    ref.stage.run(*ref.st, none, catenae::span<const TypeParam>(in), catenae::span<TypeParam>(want));
    EXPECT_EQ(got, want);
}


TYPED_TEST(tb303_formats, AControlThreadPlaysWhileTheAudioThreadRuns) {
    using voice = cattools::tb303_voice<TypeParam>;
    auto host   = std::make_unique<voice>();
    ASSERT_TRUE(host->prepare(open_voice().with_rate_hz(k_rate)).has_value());
    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            auto s      = open_voice();
            s.cutoff    = 200.0 + 10.0 * i;
            s.resonance = 0.003 * i;
            s.vca       = i % 2 == 0 ? cattools::tb303_vca::clean : cattools::tb303_vca::warm;
            static_cast<void>(host->set(s));
            host->note(36.0 + i % 24, (i % 3) * 0.5, i % 5 == 0);
            if (i % 7 == 0) {
                host->release();
            }
            if (i % 50 == 0) {
                host->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> y(64);
    bool                   finite = true;
    while (!done) {
        host->process(catenae::span<TypeParam>(y));
        finite = finite && std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}
