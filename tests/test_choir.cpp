/// @file test_choir.cpp
/// @brief The choir's promises: silent with the gate closed; one steady singer sings the note;
/// the singers enter within the stagger and leave on the release; a seed is a choir, another seed
/// another; a wander's deviation is a third of its depth; a new vowel moves the formants without a
/// step; and the designer holds its ranges.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/choir.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// The choir of `spec` for `frames` frames in blocks of 64, Ch interleaved; `later` from frame
    /// `at`, a multiple of 64.
    template <typename S, std::size_t Ch = 2>
    std::vector<S> sung(const cattools::choir_spec& spec, std::size_t frames,
                        const cattools::choir_spec* later = nullptr, std::size_t at = 0) {
        using voice_type = cattools::choir_voice<S, Ch>;
        auto voice       = *voice_type::from_spec(spec.with_rate_hz(k_rate));
        auto st          = std::make_unique<typename voice_type::state>();
        voice.reset(*st);
        std::vector<S> y(Ch * frames);
        for (std::size_t n = 0; n < frames; n += 64) {
            if (later != nullptr && n == at) {
                voice.set_design(*voice_type::design_type::from_spec(later->with_rate_hz(k_rate)));
            }
            const std::size_t k = std::min<std::size_t>(64, frames - n);
            voice.generate(*st, catenae::span<S>(y.data() + Ch * n, Ch * k));
        }
        return y;
    }


    /// One singer, steady: no scatter, drift, vibrato, jitter, shimmer or breath.
    cattools::choir_spec steady() {
        cattools::choir_spec spec;
        spec.singers       = 1;
        spec.stagger       = 0.0;
        spec.scatter_cents = 0.0;
        spec.drift_cents   = 0.0;
        spec.vibrato_cents = 0.0;
        spec.jitter_cents  = 0.0;
        spec.shimmer_db    = 0.0;
        spec.breath        = 0.0;
        return spec;
    }


    /// The period of mono `y` over frames [from, from + span), by the autocorrelation's highest
    /// peak between `shortest` and `longest` frames, refined by a parabola.
    template <typename S>
    double period(const std::vector<S>& y, std::size_t from, std::size_t span, std::size_t shortest,
                  std::size_t longest) {
        const auto r = [&](std::size_t lag) {
            double s = 0.0;
            for (std::size_t n = from; n < from + span; ++n) {
                s += static_cast<double>(y[n]) * static_cast<double>(y[n + lag]);
            }
            return s;
        };
        std::size_t best = shortest;
        double      top  = r(shortest);
        for (std::size_t lag = shortest + 1; lag <= longest; ++lag) {
            const double v = r(lag);
            if (v > top) {
                top  = v;
                best = lag;
            }
        }
        const double a = r(best - 1);
        const double c = r(best + 1);
        return static_cast<double>(best) + 0.5 * (a - c) / (a - 2.0 * top + c);
    }


    template <typename T>
    class choir_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(choir_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(choir_formats, WithTheGateClosedItIsSilent) {
    using sample = TypeParam;
    auto spec    = cattools::choir_spec{};
    spec.gate    = false;
    for (const sample v : sung<sample>(spec, 9600)) {
        ASSERT_FALSE(cattools::detail::differs(v, sample(0)));
    }
}


TYPED_TEST(choir_formats, OneSteadySingerSingsTheNote) {
    using sample = TypeParam;
    for (const double hz : {110.0, 220.0, 330.0}) {
        auto spec         = steady();
        spec.frequency_hz = hz;
        const auto   y    = sung<sample, 1>(spec, 48000);
        const double p    = period(y, 24000, 9600, static_cast<std::size_t>(0.8 * k_rate / hz),
                                   static_cast<std::size_t>(1.25 * k_rate / hz));
        EXPECT_NEAR(k_rate / p, hz, 1e-3 * hz) << hz;
    }
}


TYPED_TEST(choir_formats, TheScatterTunesASingerOff) {
    using sample       = TypeParam;
    auto spec          = steady();
    spec.scatter_cents = 50.0;
    const auto   y     = sung<sample, 1>(spec, 48000);
    const double p     = period(y, 24000, 9600, 170, 270);
    const double cents = 1200.0 * std::log2(k_rate / p / 220.0);
    EXPECT_GT(std::fabs(cents), 1.0);
    EXPECT_LT(std::fabs(cents), 3.0 * 50.0);
}


TYPED_TEST(choir_formats, TheSingersEnterWithinTheStaggerAndLeaveOnTheRelease) {
    using sample  = TypeParam;
    auto spec     = cattools::choir_spec{};
    spec.stagger  = 0.5;
    spec.attack   = 0.01;
    spec.release  = 0.2;
    auto closed   = spec;
    closed.gate   = false;
    const auto y  = sung<sample>(spec, 96000, &closed, 48000);
    const auto at = [&](std::size_t from, std::size_t to) {
        double e = 0.0;
        for (std::size_t n = 2 * from; n < 2 * to; ++n) {
            e += static_cast<double>(y[n]) * static_cast<double>(y[n]);
        }
        return e / static_cast<double>(to - from);
    };
    const double sung_part = at(26400, 48000);
    EXPECT_GT(sung_part, 1e-4);
    EXPECT_GT(at(26400, 48000), 1.5 * at(0, 12000));               // not all have entered in the first quarter second
    EXPECT_LT(at(48000 + 14400, 48000 + 19200), 1e-3 * sung_part); // 0.3 s after: past the release's 5 %
}


TYPED_TEST(choir_formats, ASeedIsAChoirAndAnotherSeedAnother) {
    using sample = TypeParam;
    auto spec    = cattools::choir_spec{};
    auto other   = spec;
    other.seed   = 2;
    const auto a = sung<sample>(spec, 9600);
    const auto b = sung<sample>(spec, 9600);
    const auto c = sung<sample>(other, 9600);
    EXPECT_EQ(a, b);
    EXPECT_NE(a, c);
}


TYPED_TEST(choir_formats, ANewVowelMovesTheFormantsWithoutAStep) {
    using sample    = TypeParam;
    auto spec       = steady();
    spec.vowel      = cattools::choir_vowel::a;
    auto later      = spec;
    later.vowel     = cattools::choir_vowel::i;
    const auto y    = sung<sample, 1>(spec, 48000, &later, 24000);
    const auto jump = [&](std::size_t from, std::size_t to) {
        double j = 0.0;
        for (std::size_t n = from + 1; n < to; ++n) {
            j = std::fmax(j, std::fabs(static_cast<double>(y[n]) - static_cast<double>(y[n - 1])));
        }
        return j;
    };
    const double before = std::fmax(jump(12000, 24000), jump(36000, 48000));
    EXPECT_LT(jump(24000, 26400), 1.5 * before);
}


TEST(choir, AWandersDeviationIsAThirdOfItsDepth) {
    const auto d = *cattools::choir_design<double>::from_spec(cattools::choir_spec{}.with_rate_hz(k_rate));
    for (std::size_t which = 0; which < 5; ++which) {
        cattools::detail::choir_wander<double> w{};
        w.count                  = 1;
        std::uint64_t     rng    = 0x2545f4914f6cdd1dULL;
        const std::size_t frames = static_cast<std::size_t>(k_rate) * (which < 3 ? 2000u : 100u);
        double            sum    = 0.0;
        double            square = 0.0;
        for (std::size_t n = 0; n < frames; ++n) { // the stage's `wandered`, its expressions
            if (--w.count == 0) {
                w.held  = cattools::detail::choir_draw(rng);
                w.count = d.wander_period[which];
            }
            w.one += d.wander_pole[which] * (w.held - w.one);
            w.two += d.wander_pole[which] * (w.one - w.two);
            const double v = cattools::detail::k_wander_gain * w.two;
            sum += v;
            square += v * v;
        }
        const double mean = sum / static_cast<double>(frames);
        EXPECT_NEAR(std::sqrt(square / static_cast<double>(frames) - mean * mean), 1.0 / 3.0, 0.02) << which;
    }
}


TEST(choir, TheDesignerHoldsItsRangesAndRefusesWhatIsNotANumber) {
    using design = cattools::choir_design<float>;
    cattools::choir_spec bad;
    bad.drift_cents = std::nan("");
    EXPECT_EQ(design::from_spec(bad).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::choir_spec{}.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    cattools::choir_spec wild;
    wild.singers       = 40;
    wild.frequency_hz  = 1e6;
    wild.vibrato_cents = 500.0;
    const auto d       = *design::from_spec(wild);
    EXPECT_EQ(d.singers, 8u);
    EXPECT_EQ(d.frequency, 2000.0f);
    EXPECT_EQ(d.vibrato_cents, 100.0f);
    wild.singers = 0;
    EXPECT_EQ(design::from_spec(wild)->singers, 1u);
}
