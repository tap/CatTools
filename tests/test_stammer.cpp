/// @file test_stammer.cpp
/// @brief tap.stammer~'s promises: a slice is what went past, forward or backward; idle is the
/// input; a seed replays; density 0 rolls no die; the channels share the slicer; and the host binds
/// the history the caller supplies and refuses a spec that needs another.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/stammer.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// A ramp that never repeats a value, so a frame read names the frame it was.
    template <typename S>
    std::vector<S> counting(std::size_t frames, std::size_t channels = 1) {
        std::vector<S> x(frames * channels);
        for (std::size_t n = 0; n < frames; ++n) {
            for (std::size_t c = 0; c < channels; ++c) {
                x[n * channels + c] = static_cast<S>(n + 1) * S(0.0001) + static_cast<S>(c);
            }
        }
        return x;
    }


    /// The stage of `spec` run over `x` in blocks of 64, from its reset.
    template <typename S, std::size_t Ch = 1>
    std::vector<S> stuttered(const cattools::stammer_spec& spec, const std::vector<S>& x) {
        using stage_type            = cattools::stammer_stage<S, Ch>;
        const auto            stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename stage_type::state>();
        std::vector<S>        tape(stage.backing_size());
        catenae::no_workspace none{};
        stage.reset(*st, catenae::span<S>(tape));
        std::vector<S> y(x.size());
        for (std::size_t at = 0; at < x.size(); at += 64 * Ch) {
            const std::size_t n = std::min<std::size_t>(64 * Ch, x.size() - at);
            stage.run(*st, none, catenae::span<const S>(x.data() + at, n), catenae::span<S>(y.data() + at, n));
        }
        return y;
    }


    /// One slice of `frames` frames a step, played once, at once, whole, forward or backward.
    cattools::stammer_spec one_slice(double step_ms, bool backward) {
        cattools::stammer_spec s;
        s.step      = step_ms;
        s.density   = 1.0;
        s.divisions = 1;
        s.repeats   = 1;
        s.reverse   = backward ? 1.0 : 0.0;
        s.fade      = 0.0;
        s.mix       = 100.0;
        return s;
    }


    template <typename T>
    class stammer_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(stammer_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(stammer_formats, MakeRefusesANumberNotFiniteARateNotAboveZeroAndAHistoryPast2To31Frames) {
    using design = cattools::stammer_design<TypeParam>;
    cattools::stammer_spec bad;
    bad.mix = std::nan("");
    EXPECT_EQ(design::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::stammer_spec{}.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    cattools::stammer_spec huge;
    huge.max_history = 50000.0;
    EXPECT_EQ(design::from_spec(huge.with_rate_hz(k_rate)).error(), catenae::status::out_of_range);
    EXPECT_EQ(design::from_spec(cattools::stammer_spec{}.with_rate_hz(k_rate))->capacity, 192000u);
}


TYPED_TEST(stammer_formats, AForwardSliceIsWhatWentPastItsLengthLessAFrameAgo) {
    using sample   = TypeParam;
    const auto x   = counting<sample>(4800);
    const auto y   = stuttered<sample>(one_slice(10.0, false), x); // 480 frames a step, a slice of 480
    const auto len = std::size_t{480};
    // The first grid point is frame 0; each slice starts on a grid point and fills its step.
    for (std::size_t n = len; n < x.size(); ++n) {
        ASSERT_EQ(y[n], x[n - (len - 1)]) << n;
    }
}


TYPED_TEST(stammer_formats, ABackwardSliceIsTheSameFramesInReverse) {
    using sample   = TypeParam;
    const auto x   = counting<sample>(4800);
    const auto y   = stuttered<sample>(one_slice(10.0, true), x);
    const auto len = std::size_t{480};
    for (std::size_t start = len; start + len <= x.size(); start += len) {
        for (std::size_t k = 0; k < len; ++k) {
            ASSERT_EQ(y[start + k], x[start - k]) << start << " " << k;
        }
    }
}


TYPED_TEST(stammer_formats, AtDensityZeroTheOutputIsTheInputAndTheSeedCannotMatter) {
    using sample             = TypeParam;
    const auto             x = counting<sample>(20000);
    cattools::stammer_spec a;
    a.density                = 0.0;
    a.mix                    = 40.0;
    cattools::stammer_spec b = a;
    b.seed                   = 1234;
    EXPECT_EQ(stuttered<sample>(a, x), x);
    EXPECT_EQ(stuttered<sample>(b, x), x);
}


TYPED_TEST(stammer_formats, ASeedIsAPerformanceThatReplaysAndAnotherSeedIsAnother) {
    using sample             = TypeParam;
    const auto             x = counting<sample>(40000);
    cattools::stammer_spec a;
    a.step                   = 60.0;
    a.density                = 0.7;
    a.reverse                = 0.5;
    cattools::stammer_spec b = a;
    b.seed                   = 2;
    const auto first         = stuttered<sample>(a, x);
    EXPECT_EQ(stuttered<sample>(a, x), first);
    EXPECT_NE(stuttered<sample>(b, x), first);
}


TYPED_TEST(stammer_formats, WhileNothingPlaysTheInputPassesUntouchedAtAnyMix) {
    using sample             = TypeParam;
    const auto             x = counting<sample>(20000);
    cattools::stammer_spec s;
    s.step                        = 40.0;
    s.density                     = 0.4;
    s.mix                         = 37.0;
    cattools::stammer_spec silent = s; // the same dice over a history of silence, all slice
    silent.input                  = 0.0;
    silent.mix                    = 100.0;
    const auto  y                 = stuttered<sample>(s, x);
    const auto  marks             = stuttered<sample>(silent, x);
    std::size_t idle              = 0;
    for (std::size_t n = 0; n < x.size(); ++n) {
        if (!cattools::detail::differs(marks[n], x[n])) { // nothing played this frame
            ASSERT_EQ(y[n], x[n]) << n;
            ++idle;
        }
        else {
            ASSERT_EQ(marks[n], sample(0)) << n;
            ASSERT_NE(y[n], x[n]) << n;
        }
    }
    EXPECT_GT(idle, x.size() / 10);
    EXPECT_LT(idle, x.size() - x.size() / 10);
}


TYPED_TEST(stammer_formats, TheChannelsShareTheSlicerEachReadingItsOwnHistory) {
    using sample = TypeParam;
    const auto x = counting<sample>(4800, 2);
    const auto y = stuttered<sample, 2>(one_slice(10.0, false), x);
    for (std::size_t n = 480; n < 4800; ++n) {
        ASSERT_EQ(y[n * 2], x[(n - 479) * 2]) << n;
        ASSERT_EQ(y[n * 2 + 1], x[(n - 479) * 2 + 1]) << n;
    }
}


TYPED_TEST(stammer_formats, TheHostBindsTheHistoryTheCallerSuppliesAndRefusesASpecNeedingAnother) {
    using sample    = TypeParam;
    using host_type = cattools::stammer<sample>;
    auto       h    = std::make_unique<host_type>();
    const auto spec = one_slice(10.0, false).with_rate_hz(k_rate);
    const auto size = host_type::backing_size(spec);
    EXPECT_EQ(size, std::size_t{192000});

    std::vector<sample> small(size - 1);
    EXPECT_EQ(h->prepare(spec, catenae::span<sample>(small)).error(), catenae::status::size_mismatch);

    std::vector<sample> tape(size, sample(7));
    ASSERT_TRUE(h->prepare(spec, catenae::span<sample>(tape)).has_value());
    EXPECT_EQ(tape[0], sample(0)); // emptied at the reset
    const auto          x = counting<sample>(960);
    std::vector<sample> y(960);
    h->process(catenae::span<const sample>(x), catenae::span<sample>(y));
    EXPECT_EQ(y, stuttered<sample>(one_slice(10.0, false), x));

    cattools::stammer_spec longer = spec;
    longer.max_history            = 5.0;
    EXPECT_EQ(h->set(longer).error(), catenae::status::size_mismatch);
    EXPECT_EQ(h->set(spec.with_rate_hz(96000.0)).error(), catenae::status::size_mismatch);
    cattools::stammer_spec busier = spec;
    busier.repeats                = 3;
    EXPECT_TRUE(h->set(busier).has_value());
}
