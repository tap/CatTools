/// @file test_svf.cpp
/// @brief `cattools::svf`: the mapping from tap.svf~'s parameters, and the object a host holds.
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

#include "cattools/svf.h"

namespace {

    constexpr double k_pi   = 3.14159265358979323846;
    constexpr double k_rate = 48000.0;


    /// `frames` of a sine at `hz`, amplitude `level`, over `Ch` interleaved channels.
    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, std::size_t channels = 1, double level = 0.5) {
        std::vector<T> out(frames * channels);
        for (std::size_t n = 0; n < frames; ++n) {
            const double x = level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate);
            for (std::size_t c = 0; c < channels; ++c) {
                out[n * channels + c] = static_cast<T>(x);
            }
        }
        return out;
    }


    /// The RMS of `x`'s last `frames` samples.
    template <typename T>
    double rms_of_last(const std::vector<T>& x, std::size_t frames) {
        double sum = 0.0;
        for (std::size_t n = x.size() - frames; n < x.size(); ++n) {
            sum += static_cast<double>(x[n]) * static_cast<double>(x[n]);
        }
        return std::sqrt(sum / static_cast<double>(frames));
    }


    /// A prepared object on the heap: it holds a mailbox, which does not move.
    template <typename T, std::size_t Ch = 1>
    std::unique_ptr<cattools::svf<T, Ch>> prepared(const cattools::svf_params& params = {}) {
        auto filter = std::make_unique<cattools::svf<T, Ch>>();
        EXPECT_TRUE(filter->prepare(params.with_rate_hz(k_rate)).has_value());
        return filter;
    }


    template <typename T>
    class svf_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;


    TYPED_TEST_SUITE(svf_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TEST(SvfMapping, SectionsFollowTheOrderAndTheEqModesRunOne) {
    using cattools::svf_mode;
    using cattools::svf_params;
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::lowpass, 2}), 1u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::lowpass, 4}), 2u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::highpass, 8}), 4u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::lowpass, 7}), 2u);  // snaps down, as TapTools'
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::lowpass, 99}), 4u); // and holds at 8
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::lowpass, -3}), 1u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::bell, 8}), 1u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::low_shelf, 4}), 1u);
    EXPECT_EQ(cattools::sections_for(svf_params{svf_mode::high_shelf, 8}), 1u);
}


TEST(SvfMapping, OneSectionsResonanceIsTapToolsQ) {
    using cattools::svf_mode;
    cattools::svf_params p{svf_mode::lowpass, 2};
    p.resonance = 0.0;
    EXPECT_NEAR(cattools::svf_spec_for<double>(p, k_rate, 0).q, std::sqrt(0.5), 1e-15);
    p.resonance = 0.5;
    EXPECT_NEAR(cattools::svf_spec_for<double>(p, k_rate, 0).q, 2.0 * std::sqrt(0.5), 1e-14);
    p.resonance = 1.0; // TapTools' clean floor, k = 1/100
    EXPECT_NEAR(cattools::svf_spec_for<double>(p, k_rate, 0).q, 100.0, 1e-12);
    p.mode      = svf_mode::bell;
    p.resonance = 0.0;
    EXPECT_NEAR(cattools::svf_spec_for<double>(p, k_rate, 0).q, std::sqrt(0.5), 1e-15);
    p.resonance = 0.9999; // TapTools' 7071, held to catenae's largest
    EXPECT_EQ(cattools::svf_spec_for<double>(p, k_rate, 0).q, 100.0);
}


TEST(SvfMapping, TwoOrFourSectionsPassTheResonance) {
    cattools::svf_params p{cattools::svf_mode::lowpass, 8};
    p.resonance = 0.25;
    EXPECT_EQ(cattools::svf_spec_for<double>(p, k_rate, 0).resonance, 0.25);
    p.resonance = 3.0;
    EXPECT_EQ(cattools::svf_spec_for<double>(p, k_rate, 0).resonance, 1.0);
}


TEST(SvfMapping, FrequenciesAreHeldToTapToolsRangeAndCatenaes) {
    cattools::svf_params p{};
    p.frequency = 30000.0;
    EXPECT_DOUBLE_EQ(cattools::svf_spec_for<double>(p, k_rate, 0).frequency, 20000.0 / k_rate);
    p.frequency = 30000.0; // 0.49 of a rate of 32 kHz
    EXPECT_DOUBLE_EQ(cattools::svf_spec_for<double>(p, 32000.0, 0).frequency, 0.49);
    p.frequency = 0.25; // 1 Hz, TapTools' lowest
    EXPECT_DOUBLE_EQ(cattools::svf_spec_for<double>(p, k_rate, 0).frequency, 1.0 / k_rate);
    // catenae's float designer goes down to 1e-4 of the rate, 4.8 Hz here.
    EXPECT_FLOAT_EQ(cattools::svf_spec_for<float>(p, k_rate, 0).frequency, 1e-4f);
}


TEST(SvfMapping, TheSmoothingTimeIsFramesHeldToCatenaesLongestRamp) {
    EXPECT_EQ(cattools::ramp_frames_for(20.0, k_rate), 960u);
    EXPECT_EQ(cattools::ramp_frames_for(0.0, k_rate), 0u);
    EXPECT_EQ(cattools::ramp_frames_for(-5.0, k_rate), 0u);
    EXPECT_EQ(cattools::ramp_frames_for(1e9, k_rate), 16777216u);
}


TYPED_TEST(svf_formats, AnUnpreparedObjectWritesSilence) {
    cattools::svf<TypeParam> filter;
    std::vector<TypeParam>   in = sine<TypeParam>(1000.0, 64);
    std::vector<TypeParam>   out(64, TypeParam(1));
    EXPECT_EQ(filter.process(in, out), 64u);
    for (const TypeParam x : out) {
        EXPECT_EQ(x, TypeParam(0));
    }
    EXPECT_FALSE(filter.set_frequency(500.0).has_value());
}


TYPED_TEST(svf_formats, ALowPassIsThreeDecibelsDownAtItsCutoffAtEveryOrder) {
    for (const int order : {2, 4, 8}) {
        cattools::svf_params p{};
        p.order                       = order;
        p.frequency                   = 1000.0;
        auto                   filter = prepared<TypeParam>(p);
        std::vector<TypeParam> x      = sine<TypeParam>(1000.0, 48000);
        std::vector<TypeParam> y(x.size());
        filter->process(x, y);
        const double db = 20.0 * std::log10(rms_of_last(y, 24000) / rms_of_last(x, 24000));
        EXPECT_NEAR(db, -3.0103, 0.01) << "order " << order;
    }
}


TYPED_TEST(svf_formats, ABellBoostsItsCentreByItsGain) {
    cattools::svf_params p{cattools::svf_mode::bell};
    p.frequency                   = 2000.0;
    p.gain                        = 12.0;
    auto                   filter = prepared<TypeParam>(p);
    std::vector<TypeParam> x      = sine<TypeParam>(2000.0, 48000, 1, 0.1);
    std::vector<TypeParam> y(x.size());
    filter->process(x, y);
    EXPECT_NEAR(20.0 * std::log10(rms_of_last(y, 24000) / rms_of_last(x, 24000)), 12.0, 0.01);
}


TYPED_TEST(svf_formats, HowTheBlocksAreCutDoesNotChangeTheOutput) {
    cattools::svf_params p{cattools::svf_mode::bandpass, 8};
    p.frequency                    = 700.0;
    p.resonance                    = 0.6;
    auto                   whole   = prepared<TypeParam, 2>(p);
    auto                   chunked = prepared<TypeParam, 2>(p);
    std::vector<TypeParam> x       = sine<TypeParam>(650.0, 4096, 2);
    std::vector<TypeParam> a(x.size());
    std::vector<TypeParam> b(x.size());
    whole->process(x, a);
    std::size_t       at     = 0;
    const std::size_t cuts[] = {1, 63, 64, 7, 500, 1024, 3};
    for (std::size_t i = 0; at < 4096; ++i) {
        const std::size_t frames = std::min(cuts[i % 7], 4096 - at);
        chunked->process(catenae::span<const TypeParam>(x.data() + 2 * at, 2 * frames),
                         catenae::span<TypeParam>(b.data() + 2 * at, 2 * frames));
        at += frames;
    }
    EXPECT_EQ(a, b);
}


TYPED_TEST(svf_formats, AChangeOfFrequencyIsRampedOverTheSmoothingTime) {
    cattools::svf_params p{};
    p.frequency                   = 200.0;
    p.smooth                      = 50.0; // 2,400 frames
    auto                   ramped = prepared<TypeParam>(p);
    auto                   jumped = prepared<TypeParam>(p);
    std::vector<TypeParam> x      = sine<TypeParam>(3000.0, 9600);
    std::vector<TypeParam> a(x.size());
    std::vector<TypeParam> b(x.size());
    ASSERT_TRUE(ramped->set_frequency(5000.0).has_value());
    jumped->set_smooth(0.0);
    ASSERT_TRUE(jumped->set_frequency(5000.0).has_value());
    ramped->process(x, a);
    jumped->process(x, b);
    // Part way the ramped filter is still closing on 5 kHz: a 3 kHz tone is quieter through it.
    std::vector<TypeParam> a_early(a.begin(), a.begin() + 1200);
    std::vector<TypeParam> b_early(b.begin(), b.begin() + 1200);
    EXPECT_LT(rms_of_last(a_early, 600), 0.8 * rms_of_last(b_early, 600));
    // Once ramped, the two are the same filter.
    EXPECT_NEAR(rms_of_last(a, 2400), rms_of_last(b, 2400), 1e-4);
}


TYPED_TEST(svf_formats, AChangeOfModeIsAtOnce) {
    cattools::svf_params p{};
    p.smooth                      = 1000.0; // a ramp would take a second
    auto                   filter = prepared<TypeParam>(p);
    std::vector<TypeParam> dc(48000, TypeParam(0.5));
    std::vector<TypeParam> y(dc.size());
    filter->process(catenae::span<const TypeParam>(dc.data(), 4800), catenae::span<TypeParam>(y.data(), 4800));
    EXPECT_NEAR(static_cast<double>(y[4799]), 0.5, 1e-4); // a low-pass passes DC
    ASSERT_TRUE(filter->set_mode(cattools::svf_mode::highpass).has_value());
    filter->process(catenae::span<const TypeParam>(dc.data(), 4800), catenae::span<TypeParam>(y.data(), 4800));
    EXPECT_NEAR(static_cast<double>(y[4799]), 0.0, 1e-4); // and a high-pass, within 0.1 s, does not
}


TYPED_TEST(svf_formats, AChangeOfOrderIsAtOnceAndStartsAtRest) {
    auto                   filter = prepared<TypeParam>();
    std::vector<TypeParam> x      = sine<TypeParam>(1000.0, 4800);
    std::vector<TypeParam> y(x.size());
    filter->process(x, y);
    ASSERT_TRUE(filter->set_order(8).has_value());
    auto                   fresh = prepared<TypeParam>(cattools::svf_params{cattools::svf_mode::lowpass, 8});
    std::vector<TypeParam> a(x.size());
    std::vector<TypeParam> b(x.size());
    filter->process(x, a);
    fresh->process(x, b);
    EXPECT_EQ(a, b);
}


TYPED_TEST(svf_formats, AClearLeavesSilence) {
    cattools::svf_params p{cattools::svf_mode::lowpass, 8};
    p.resonance                   = 0.95;
    auto                   filter = prepared<TypeParam>(p);
    std::vector<TypeParam> x      = sine<TypeParam>(1000.0, 4800);
    std::vector<TypeParam> y(x.size());
    filter->process(x, y);
    filter->clear();
    std::vector<TypeParam> zeros(64, TypeParam(0));
    std::vector<TypeParam> out(64, TypeParam(1));
    filter->process(zeros, out);
    for (const TypeParam v : out) {
        EXPECT_EQ(v, TypeParam(0));
    }
}


TYPED_TEST(svf_formats, AClearIsNotLostBehindALaterChange) {
    auto                   filter = prepared<TypeParam>();
    std::vector<TypeParam> x      = sine<TypeParam>(500.0, 4800);
    std::vector<TypeParam> y(x.size());
    filter->process(x, y);
    filter->clear();
    filter->set_smooth(0.0);
    ASSERT_TRUE(filter->set_resonance(0.3).has_value()); // posted after the clear, before a take
    std::vector<TypeParam> zeros(64, TypeParam(0));
    std::vector<TypeParam> out(64, TypeParam(1));
    filter->process(zeros, out);
    for (const TypeParam v : out) {
        EXPECT_EQ(v, TypeParam(0));
    }
}


TYPED_TEST(svf_formats, ANonFiniteParameterIsRefusedAndChangesNothing) {
    auto filter = prepared<TypeParam>();
    EXPECT_FALSE(filter->set_frequency(std::nan("")).has_value());
    EXPECT_FALSE(filter->set_resonance(std::numeric_limits<double>::infinity()).has_value());
    EXPECT_EQ(filter->parameters().frequency, 1000.0);
    EXPECT_EQ(filter->parameters().resonance, 0.0);
    cattools::svf<TypeParam> other;
    EXPECT_FALSE(other.prepare(cattools::svf_params{}.with_rate_hz(0.0)).has_value());
    EXPECT_FALSE(
        other.prepare((cattools::svf_params{cattools::svf_mode::lowpass, 2, std::nan("")}).with_rate_hz(k_rate))
            .has_value());
}


TYPED_TEST(svf_formats, TheHeldParametersAreReturned) {
    auto       filter = prepared<TypeParam>();
    const auto held   = filter->set_frequency(99999.0);
    ASSERT_TRUE(held.has_value());
    EXPECT_EQ(held->frequency, 20000.0);
    EXPECT_EQ(filter->parameters().frequency, 20000.0);
}


TYPED_TEST(svf_formats, AControlThreadSetsWhileTheAudioThreadRuns) {
    auto                   filter = prepared<TypeParam>(cattools::svf_params{cattools::svf_mode::morph, 4});
    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 2000; ++i) {
            static_cast<void>(filter->set_frequency(200.0 + 10.0 * i));
            static_cast<void>(filter->set_morph(static_cast<double>(i % 100) / 100.0));
            if (i % 97 == 0) {
                filter->clear();
            }
        }
        done.store(true);
    });
    std::vector<TypeParam> x = sine<TypeParam>(440.0, 64);
    std::vector<TypeParam> y(x.size());
    bool                   finite = true;
    while (!done.load()) {
        filter->process(x, y);
        for (const TypeParam v : y) {
            finite = finite && std::isfinite(static_cast<double>(v));
        }
    }
    control.join();
    EXPECT_TRUE(finite);
}


// ---- the cutoff a signal --------------------------------------------------------------------

namespace {

    /// `x` through a prepared object in buffers of `buffer` frames, its cutoff `hz` a frame, or
    /// held where `hz` is empty.
    template <typename T, std::size_t Ch = 1>
    std::vector<T> filtered(cattools::svf<T, Ch>& filter, const std::vector<T>& x, const std::vector<T>& hz,
                            std::size_t buffer) {
        std::vector<T>    y(x.size());
        const std::size_t frames = x.size() / Ch;
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t n   = std::min(buffer, frames - at);
            const auto        in  = catenae::span<const T>(x.data() + at * Ch, n * Ch);
            const auto        out = catenae::span<T>(y.data() + at * Ch, n * Ch);
            if (hz.empty()) {
                filter.process(in, out);
            }
            else {
                filter.process(in, out, catenae::span<const T>(hz.data() + at, n));
            }
        }
        return y;
    }


    /// A cutoff in Hz that sweeps from 100 Hz to 6.4 kHz and back, `frames` long.
    template <typename T>
    std::vector<T> sweep(std::size_t frames) {
        std::vector<T> hz(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            const double ph = static_cast<double>(n) / static_cast<double>(frames);
            hz[n]           = static_cast<T>(100.0 * std::exp2(3.0 - 3.0 * std::cos(2.0 * k_pi * ph)));
        }
        return hz;
    }


    cattools::svf_params signal_params(cattools::svf_mode mode, int order, double hz) {
        cattools::svf_params p{mode, order, hz, 0.4};
        return p.with_cutoff(cattools::svf_cutoff::signal);
    }

} // namespace


TYPED_TEST(svf_formats, ACutoffSignalThatDoesNotMoveIsTheAttributesFilter) {
    // catenae's g is the fit of the control, not tan: the same filter within the fit's error.
    const auto x = sine<TypeParam>(700.0, 4800);
    for (const int order : {2, 4, 8}) {
        auto sig = prepared<TypeParam>(signal_params(cattools::svf_mode::lowpass, order, 1500.0));
        auto att = prepared<TypeParam>(cattools::svf_params{cattools::svf_mode::lowpass, order, 1500.0, 0.4});
        const std::vector<TypeParam> hz(x.size(), TypeParam(1500));
        const auto                   a     = filtered(*sig, x, hz, 64);
        const auto                   b     = filtered(*att, x, {}, 64);
        double                       worst = 0.0;
        for (std::size_t n = 0; n < x.size(); ++n) {
            worst = std::max(worst, std::abs(static_cast<double>(a[n]) - static_cast<double>(b[n])));
        }
        const double bound = std::is_same<TypeParam, float>::value ? 1e-4 : 1e-9;
        EXPECT_LT(worst, bound) << order;
    }
}


TYPED_TEST(svf_formats, WithNoSignalTheCutoffRestsAtItsFrequencyAndThenHoldsTheLast) {
    const auto x = sine<TypeParam>(900.0, 2048);
    // From rest: held at `frequency`, as a signal at that frequency is, within an ulp of the corner.
    auto       held  = prepared<TypeParam>(signal_params(cattools::svf_mode::bandpass, 4, 2000.0));
    auto       given = prepared<TypeParam>(signal_params(cattools::svf_mode::bandpass, 4, 2000.0));
    const auto a     = filtered(*held, x, {}, 64);
    const auto b     = filtered(*given, x, std::vector<TypeParam>(x.size(), TypeParam(2000)), 64);
    for (std::size_t n = 0; n < x.size(); ++n) {
        ASSERT_NEAR(static_cast<double>(a[n]), static_cast<double>(b[n]), 1e-5);
    }
    // After a signal: the last frame's cutoff, bit for bit.
    auto                   c  = prepared<TypeParam>(signal_params(cattools::svf_mode::bandpass, 4, 2000.0));
    auto                   d  = prepared<TypeParam>(signal_params(cattools::svf_mode::bandpass, 4, 2000.0));
    const auto             hz = sweep<TypeParam>(1024);
    std::vector<TypeParam> both(hz);
    both.resize(2048, hz.back());
    std::vector<TypeParam> first(x.begin(), x.begin() + 1024);
    std::vector<TypeParam> second(x.begin() + 1024, x.end());
    auto                   y = filtered(*c, first, hz, 64);
    const auto             z = filtered(*c, second, {}, 64);
    y.insert(y.end(), z.begin(), z.end());
    EXPECT_EQ(y, filtered(*d, x, both, 64));
}


TYPED_TEST(svf_formats, ACutoffPastItsRangeIsHeldThereAndOneNotANumberIsTheLowest) {
    const auto x   = sine<TypeParam>(300.0, 1024, 1, 0.9);
    const auto run = [&](double hz) {
        auto f = prepared<TypeParam>(signal_params(cattools::svf_mode::lowpass, 2, 1000.0));
        return filtered(*f, x, std::vector<TypeParam>(x.size(), static_cast<TypeParam>(hz)), 64);
    };
    EXPECT_EQ(run(30000.0), run(25000.0)); // both past 20 kHz
    EXPECT_EQ(run(0.25), run(-100.0));     // both below 1 Hz
    EXPECT_EQ(run(std::numeric_limits<double>::quiet_NaN()), run(0.25));
    const auto wild = run(std::numeric_limits<double>::infinity());
    EXPECT_TRUE(std::all_of(wild.begin(), wild.end(), [](TypeParam v) { return std::isfinite(v); }));
}


TYPED_TEST(svf_formats, AnySplitOfACutoffSignalGivesTheSameSamples) {
    const auto x  = sine<TypeParam>(440.0, 3000, 2);
    const auto hz = sweep<TypeParam>(3000);
    for (const int order : {2, 8}) {
        auto       a = prepared<TypeParam, 2>(signal_params(cattools::svf_mode::morph, order, 500.0));
        auto       b = prepared<TypeParam, 2>(signal_params(cattools::svf_mode::morph, order, 500.0));
        auto       c = prepared<TypeParam, 2>(signal_params(cattools::svf_mode::morph, order, 500.0));
        const auto y = filtered(*a, x, hz, 64);
        EXPECT_EQ(filtered(*b, x, hz, 1), y);
        EXPECT_EQ(filtered(*c, x, hz, 777), y);
    }
}


TYPED_TEST(svf_formats, AShelfsRangeIsNarrowedWhereItsFactorAsksAndNotRefused) {
    for (const double rate : {44100.0, 48000.0, 96000.0}) {
        for (const auto mode :
             {cattools::svf_mode::low_shelf, cattools::svf_mode::high_shelf, cattools::svf_mode::bell}) {
            for (const double db : {-24.0, 24.0}) {
                cattools::svf_params p = signal_params(mode, 2, 1000.0);
                p.gain                 = db;
                auto filter            = std::make_unique<cattools::svf<TypeParam>>();
                EXPECT_TRUE(filter->prepare(p.with_rate_hz(rate)).has_value()) << rate << " " << db;
                EXPECT_TRUE(filter->set(p.with_rate_hz(rate)).has_value());
            }
        }
    }
}


TYPED_TEST(svf_formats, AnAttributesFilterDoesNotReadACutoffSignal) {
    const auto x = sine<TypeParam>(700.0, 1024);
    auto       a = prepared<TypeParam>();
    auto       b = prepared<TypeParam>();
    EXPECT_EQ(filtered(*a, x, sweep<TypeParam>(1024), 64), filtered(*b, x, {}, 64));
}


TYPED_TEST(svf_formats, ACutoffSignalRunsWhileAControlThreadSetsAndClears) {
    auto              filter = prepared<TypeParam>(signal_params(cattools::svf_mode::lowpass, 4, 1000.0));
    const auto        x      = sine<TypeParam>(440.0, 256);
    const auto        hz     = sweep<TypeParam>(256);
    std::atomic<bool> done{false};
    std::thread       control([&] {
        for (int i = 0; i < 300; ++i) {
            cattools::svf_params p = signal_params(static_cast<cattools::svf_mode>(i % 10), 2 << (i % 3), 200.0 + i);
            p.gain   = -12.0 + i % 25;
            p.smooth = i % 4;
            static_cast<void>(filter->set(p.with_rate_hz(k_rate)));
            if (i % 40 == 0) {
                filter->clear();
            }
        }
        done = true;
    });
    bool              finite = true;
    while (!done) {
        const auto y = filtered(*filter, x, hz, 64);
        finite       = finite && std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}


TYPED_TEST(svf_formats, ANewRateOrCutoffSourceIsAFreshStart) {
    const auto x = sine<TypeParam>(500.0, 1024);
    // Set to a new rate, the filter starts again from rest: as one prepared at that rate.
    auto a = prepared<TypeParam>();
    filtered(*a, x, {}, 64);
    ASSERT_TRUE(a->set(cattools::svf_params{}.with_rate_hz(96000.0)).has_value());
    auto b = std::make_unique<cattools::svf<TypeParam>>();
    ASSERT_TRUE(b->prepare(cattools::svf_params{}.with_rate_hz(96000.0)).has_value());
    EXPECT_EQ(filtered(*a, x, {}, 64), filtered(*b, x, {}, 64));
    EXPECT_EQ(a->sample_rate(), 96000.0);
    // Set to take its cutoff from a signal, the same.
    auto c = prepared<TypeParam>();
    filtered(*c, x, {}, 64);
    ASSERT_TRUE(c->set(signal_params(cattools::svf_mode::lowpass, 2, 1000.0).with_rate_hz(k_rate)).has_value());
    auto       d  = prepared<TypeParam>(signal_params(cattools::svf_mode::lowpass, 2, 1000.0));
    const auto hz = sweep<TypeParam>(1024);
    EXPECT_EQ(filtered(*c, x, hz, 64), filtered(*d, x, hz, 64));
}
