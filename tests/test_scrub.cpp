/// @file test_scrub.cpp
/// @brief tap.scrub~'s promises: at a pitch of 0 the grains overlap-add to the input delayed by
/// the position; a pitch puts a tone's energy at the transposed frequency; the spray's seed matters only where it is
/// armed; a frozen history plays on and one that records falls silent after it; and a slow drift in `float` moves the
/// playhead as it does in `double`.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/scrub.h"

namespace {

    constexpr double k_rate = 48000.0;
    constexpr double k_pi   = 3.14159265358979323846;


    template <typename S>
    std::vector<S> tone(double hz, std::size_t frames) {
        std::vector<S> x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            x[n] = static_cast<S>(0.5 * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return x;
    }


    /// The stage of `spec` over `x` in blocks of 64, from its reset; `later` from frame `at` on.
    template <typename S>
    std::vector<S> scrubbed(const cattools::scrub_spec& spec, const std::vector<S>& x,
                            const cattools::scrub_spec* later = nullptr, std::size_t at = 0) {
        using stage_type            = cattools::scrub_stage<S>;
        auto                  stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename stage_type::state>();
        std::vector<S>        tape(stage.backing_size());
        catenae::no_workspace none{};
        stage.reset(*st, catenae::span<S>(tape));
        std::vector<S> y(x.size());
        for (std::size_t n = 0; n < x.size(); n += 64) {
            if (later != nullptr && n == at) {
                stage.set_design(*stage_type::design_type::from_spec(later->with_rate_hz(k_rate)));
            }
            const std::size_t k = std::min<std::size_t>(64, x.size() - n);
            stage.run(*st, none, catenae::span<const S>(x.data() + n, k), catenae::span<S>(y.data() + n, k));
        }
        return y;
    }


    /// The share of `x`'s energy over the second from frame `from` that lies within 15 Hz of
    /// `hz`, by its DFT at a resolution of 1 Hz (Parseval: the bins' sum is the frames' times N).
    template <typename S>
    double share_near(const std::vector<S>& x, std::size_t from, double hz) {
        const auto n     = static_cast<std::size_t>(k_rate);
        double     total = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            total += static_cast<double>(x[from + i]) * static_cast<double>(x[from + i]);
        }
        double band = 0.0;
        for (double f = hz - 15.0; f <= hz + 15.0; f += 1.0) {
            double re = 0.0;
            double im = 0.0;
            for (std::size_t i = 0; i < n; ++i) {
                const double w = 2.0 * k_pi * f * static_cast<double>(i) / k_rate;
                re += static_cast<double>(x[from + i]) * std::cos(w);
                im -= static_cast<double>(x[from + i]) * std::sin(w);
            }
            band += re * re + im * im;
        }
        return 2.0 * band / (static_cast<double>(n) * total);
    }


    template <typename T>
    class scrub_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(scrub_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(scrub_formats, MakeRefusesANumberNotFiniteARateNotAboveZeroAndAHistoryPast2To31Frames) {
    using design = cattools::scrub_design<TypeParam>;
    cattools::scrub_spec bad;
    bad.pitch = std::nan("");
    EXPECT_EQ(design::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::scrub_spec{}.with_rate_hz(-1.0)).error(), catenae::status::out_of_range);
    cattools::scrub_spec huge;
    huge.max_history = 50000.0;
    EXPECT_EQ(design::from_spec(huge.with_rate_hz(k_rate)).error(), catenae::status::out_of_range);
    cattools::scrub_spec far;
    far.position = 1e9;
    EXPECT_EQ(design::from_spec(far.with_rate_hz(k_rate))->position, TypeParam(4000));
}


TYPED_TEST(scrub_formats, AtPitchZeroTheGrainsOverlapAddToTheInputDelayedByThePosition) {
    using sample           = TypeParam;
    const auto           x = tone<sample>(317.0, 24000);
    cattools::scrub_spec s;
    s.position              = 10.0; // 480 frames
    s.overlap               = 4;
    const auto        y     = scrubbed<sample>(s, x);
    const std::size_t delay = 480;
    double            d     = 0.0;
    for (std::size_t n = 8000; n < x.size(); ++n) {
        d = std::max(d, std::abs(static_cast<double>(y[n]) - static_cast<double>(x[n - delay])));
    }
    EXPECT_LT(d, (std::is_same<sample, double>::value ? 1e-12 : 1e-5));
}


TYPED_TEST(scrub_formats, APitchOfAnOctaveUpOrDownPutsMostOfATonesEnergyAtTwiceOrHalfItsFrequency) {
    using sample           = TypeParam;
    const auto           x = tone<sample>(220.0, 96000);
    cattools::scrub_spec up;
    up.pitch    = 12.0;
    up.position = 100.0; // a grain of 80 ms at twice the rate stays behind the edge
    cattools::scrub_spec down;
    down.pitch = -12.0;
    EXPECT_GT(share_near(scrubbed<sample>(up, x), 24000, 440.0), 0.9);
    EXPECT_GT(share_near(scrubbed<sample>(down, x), 24000, 110.0), 0.9);
}


TYPED_TEST(scrub_formats, TheSpraysSeedMattersOnlyWhereTheSprayIsArmed) {
    using sample           = TypeParam;
    const auto           x = tone<sample>(260.0, 24000);
    cattools::scrub_spec a;
    a.position             = 30.0;
    a.pitch                = 4.0;
    cattools::scrub_spec b = a;
    b.seed                 = 77;
    EXPECT_EQ(scrubbed<sample>(a, x), scrubbed<sample>(b, x));
    a.spray = 25.0;
    b.spray = 25.0;
    EXPECT_EQ(scrubbed<sample>(a, x), scrubbed<sample>(a, x));
    EXPECT_NE(scrubbed<sample>(a, x), scrubbed<sample>(b, x));
}


TYPED_TEST(scrub_formats, AFrozenHistoryPlaysOnAndARecordingOneFallsSilentAfterIt) {
    using sample = TypeParam;
    auto x       = tone<sample>(300.0, 48000);
    x.resize(48000 + 30000, sample(0)); // then silence, longer than the history
    cattools::scrub_spec s;
    s.max_history          = 0.5;
    s.position             = 100.0;
    cattools::scrub_spec f = s;
    f.freeze               = true;
    const auto recording   = scrubbed<sample>(s, x);
    const auto frozen      = scrubbed<sample>(s, x, &f, 48000);
    double     loud        = 0.0;
    double     quiet       = 0.0;
    for (std::size_t n = 48000 + 24000 + 4000; n < x.size(); ++n) {
        quiet = std::max(quiet, std::abs(static_cast<double>(recording[n])));
        loud  = std::max(loud, std::abs(static_cast<double>(frozen[n])));
    }
    EXPECT_EQ(quiet, 0.0);
    EXPECT_GT(loud, 0.4);
    const auto stage = *cattools::scrub_stage<sample>::from_spec(f.with_rate_hz(k_rate));
    EXPECT_EQ(stage.tail_frames(), SIZE_MAX);
}


TEST(scrub, AFloatPlayheadKeepsASlowDriftAsTheDoubleOneDoes) {
    // A drift of 0.01 frames a frame, round a four-second history: a float position of 192,000
    // frames holds a 64th of a frame, so a drift added to it would round; the 32.32 address keeps it.
    std::vector<double> xd(96000);
    for (std::size_t n = 0; n < xd.size(); ++n) {
        xd[n] = 0.5 * std::sin(2.0 * k_pi * 211.0 * static_cast<double>(n) / k_rate);
    }
    std::vector<float> xf(xd.size());
    std::transform(xd.begin(), xd.end(), xf.begin(), [](double v) { return static_cast<float>(v); });
    cattools::scrub_spec s;
    s.drift          = -0.01;
    s.position       = 50.0;
    const auto yd    = scrubbed<double>(s, xd);
    const auto yf    = scrubbed<float>(s, xf);
    double     drift = 0.0;
    for (std::size_t n = 10000; n < yd.size(); ++n) {
        drift = std::max(drift, std::abs(static_cast<double>(yf[n]) - yd[n]));
    }
    EXPECT_LT(drift, 1e-3);
}
