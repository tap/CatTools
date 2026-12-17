/// @file test_airport.cpp
/// @brief tap.airport~'s and tap.reel~'s promises: a loop records what is heard a length later and,
/// held, repeats it exactly; a splice keeps the head; the pan has exact ends and equal power; the
/// shading darkens; the bank is the sum of its lanes; the composite period; and the host binds
/// the tape and refuses a spec that needs another.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/airport.h"

namespace {

    constexpr double k_rate = 48000.0;
    constexpr double k_pi   = 3.14159265358979323846;


    template <typename S>
    std::vector<S> noise(std::size_t frames) {
        std::vector<S> x(frames);
        std::uint64_t  s = 0x2545f4914f6cdd1dull;
        for (S& v : x) {
            s ^= s >> 12u;
            s ^= s << 25u;
            s ^= s >> 27u;
            v = static_cast<S>(static_cast<double>((s * 0x2545f4914f6cdd1dull) >> 11u) / 9007199254740992.0 - 0.5);
        }
        return x;
    }


    template <typename S>
    std::vector<S> tone(double hz, std::size_t frames) {
        std::vector<S> x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            x[n] = static_cast<S>(0.5 * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return x;
    }


    /// The stage of `spec` over `x` in blocks of 64, from its reset, interleaved left and right;
    /// `later` from frame `at` on, which is a multiple of 64.
    template <typename Stage>
    std::vector<typename Stage::sample_type>
    looped(const typename Stage::spec_type& spec, const std::vector<typename Stage::sample_type>& x,
           const typename Stage::spec_type* later = nullptr, std::size_t at = 0) {
        using sample                = typename Stage::sample_type;
        auto                  stage = *Stage::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename Stage::state>();
        std::vector<sample>   tape(stage.backing_size());
        catenae::no_workspace none{};
        stage.reset(*st, catenae::span<sample>(tape));
        std::vector<sample> y(2 * x.size());
        for (std::size_t n = 0; n < x.size(); n += 64) {
            if (later != nullptr && n == at) {
                stage.set_design(*Stage::design_type::from_spec(later->with_rate_hz(k_rate)));
            }
            const std::size_t k = std::min<std::size_t>(64, x.size() - n);
            stage.run(*st, none, catenae::span<const sample>(x.data() + n, k),
                      catenae::span<sample>(y.data() + 2 * n, 2 * k));
        }
        return y;
    }


    template <typename T>
    class tape_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(tape_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(tape_formats, MakeRefusesANumberNotFiniteARateNotAboveZeroAndTapePast2To31Values) {
    using design = cattools::tape_loops_design<TypeParam, cattools::airport_spec>;
    cattools::airport_spec bad;
    bad.lane[3].level = std::nan("");
    EXPECT_EQ(design::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::airport_spec{}.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    cattools::airport_spec huge;
    huge.max_loop = 6000.0; // 288,000,000 frames a lane, eight lanes
    EXPECT_EQ(design::from_spec(huge.with_rate_hz(k_rate)).error(), catenae::status::out_of_range);
    cattools::airport_spec held;
    held.max_loop       = 1.0;
    held.loops          = 12;
    held.lane[0].length = 3.0;
    held.lane[1].length = 0.1;
    held.lane[2].pan    = 4.0;
    held.lane[3].darken = 5.0;
    const auto d        = *design::from_spec(held.with_rate_hz(k_rate));
    EXPECT_EQ(d.loops, 8u);
    EXPECT_EQ(d.frames[0], 48000u);
    EXPECT_EQ(d.frames[1], 24000u);
    EXPECT_EQ(d.pan[2], TypeParam(1));
    EXPECT_EQ(d.darken[3], TypeParam(20));
}


TYPED_TEST(tape_formats, ALoopRecordsWhatIsHeardALengthLaterAndHeldRepeatsItExactly) {
    using sample          = TypeParam;
    const auto          x = noise<sample>(96000);
    cattools::reel_spec rec;
    rec.max_loop        = 1.0;
    rec.lane            = {0.5, 1.0, -1.0, 20000.0, true}; // 24,000 frames, hard left, unshaded
    auto held           = rec;
    held.lane.record    = false;
    const auto        y = looped<cattools::reel_stage<sample>>(rec, x, &held, 48000);
    const std::size_t l = 24000;
    for (std::size_t n = 0; n < x.size(); ++n) {
        ASSERT_EQ(y[2 * n + 1], sample(0)) << n; // hard left: nothing on the right
    }
    for (std::size_t n = 0; n < l; ++n) {
        ASSERT_EQ(y[2 * n], sample(0)) << n; // the first pass plays the empty tape
    }
    for (std::size_t n = l; n < 48000 + l; ++n) {
        ASSERT_EQ(y[2 * n], x[n - l]) << n; // read before written: the pass before
    }
    for (std::size_t n = 48000 + l; n < x.size(); ++n) {
        ASSERT_EQ(y[2 * n], y[2 * (n - l)]) << n; // held: the same tape again
    }
}


TYPED_TEST(tape_formats, ASpliceKeepsTheHeadAndTheTape) {
    using sample          = TypeParam;
    const auto          x = noise<sample>(24000);
    std::vector<sample> in(96000, sample(0));
    std::copy(x.begin(), x.end(), in.begin());
    cattools::reel_spec rec;
    rec.max_loop         = 1.0;
    rec.lane             = {0.5, 1.0, -1.0, 20000.0, true};
    auto spliced         = rec;
    spliced.lane.record  = false;
    spliced.lane.length  = 0.6;          // 28,800 frames: the head kept, the 4,800 frames past the take silent
    const std::size_t at = 24000 + 6400; // the head at 6,400
    // The first 24,000 frames are recorded; the next pass records silence until `at`, so the tape
    // holds silence below 6,400 and the take above it.
    const auto y = looped<cattools::reel_stage<sample>>(rec, in, &spliced, at);
    for (std::size_t n = at; n < in.size(); ++n) {
        const std::size_t head = (6400 + (n - at)) % 28800;
        const sample      want = head < 6400 || head >= 24000 ? sample(0) : x[head];
        ASSERT_EQ(y[2 * n], want) << n;
    }
}


TYPED_TEST(tape_formats, ThePanHasExactEndsAndEqualPower) {
    using sample          = TypeParam;
    const auto          x = noise<sample>(48000);
    cattools::reel_spec rec;
    rec.max_loop     = 0.5;
    rec.lane         = {0.5, 1.0, 1.0, 20000.0, true};
    const auto right = looped<cattools::reel_stage<sample>>(rec, x);
    rec.lane.pan     = 0.3;
    const auto mid   = looped<cattools::reel_stage<sample>>(rec, x);
    for (std::size_t n = 24000; n < x.size(); ++n) {
        ASSERT_EQ(right[2 * n], sample(0));
        ASSERT_EQ(right[2 * n + 1], x[n - 24000]);
        const double l = static_cast<double>(mid[2 * n]);
        const double r = static_cast<double>(mid[2 * n + 1]);
        const double g = static_cast<double>(x[n - 24000]);
        ASSERT_NEAR(l * l + r * r, g * g, 1e-6);
    }
}


TYPED_TEST(tape_formats, TheShadingDarkensAToneAboveItsCorner) {
    using sample          = TypeParam;
    const auto          x = tone<sample>(8000.0, 48000);
    cattools::reel_spec rec;
    rec.max_loop    = 0.5;
    rec.lane        = {0.5, 1.0, -1.0, 1000.0, true};
    const auto dark = looped<cattools::reel_stage<sample>>(rec, x);
    double     sum  = 0.0;
    double     ref  = 0.0;
    for (std::size_t n = 24000; n < x.size(); ++n) {
        sum += static_cast<double>(dark[2 * n]) * static_cast<double>(dark[2 * n]);
        ref += static_cast<double>(x[n - 24000]) * static_cast<double>(x[n - 24000]);
    }
    EXPECT_LT(std::sqrt(sum / ref), 0.15); // a one-pole at 1 kHz, an octave and three above it
}


TYPED_TEST(tape_formats, TheBankIsTheSumOfItsLanes) {
    using sample             = TypeParam;
    const auto             x = noise<sample>(72000);
    cattools::airport_spec bank;
    bank.loops                 = 3;
    bank.max_loop              = 1.0;
    bank.lane[0]               = {0.5, 0.9, -0.2, 20000.0, true};
    bank.lane[1]               = {0.61, 0.7, 0.3, 900.0, true};
    bank.lane[2]               = {0.73, -0.5, 1.0, 3000.0, true};
    bank.lane[5]               = {0.8, 1.0, 0.0, 20000.0, true}; // not heard, so silent
    const auto          summed = looped<cattools::airport_stage<sample>>(bank, x);
    std::vector<sample> lanes(summed.size(), sample(0));
    for (std::size_t j = 0; j < 3; ++j) {
        cattools::reel_spec one;
        one.max_loop    = 1.0;
        one.lane        = bank.lane[j];
        const auto part = looped<cattools::reel_stage<sample>>(one, x);
        for (std::size_t i = 0; i < part.size(); ++i) {
            lanes[i] += part[i];
        }
    }
    EXPECT_EQ(summed, lanes);
}


TEST(airport, TheCompositePeriodIsTheLeastCommonMultipleOfTheHeardLoops) {
    cattools::airport_spec spec;
    spec.loops          = 2;
    spec.lane[0].length = 0.5;
    spec.lane[1].length = 0.75;
    EXPECT_DOUBLE_EQ(cattools::composite_period_seconds(spec.with_rate_hz(k_rate)), 1.5);
    spec.loops = 0;
    EXPECT_EQ(cattools::composite_period_seconds(spec.with_rate_hz(k_rate)), 0.0);
    spec.loops = 8;
    for (std::size_t j = 0; j < 8; ++j) {
        spec.lane[j].length = 0.5 + (2.0 * static_cast<double>(j) + 1.0) / k_rate; // odd frames apart
    }
    EXPECT_TRUE(std::isinf(cattools::composite_period_seconds(spec.with_rate_hz(k_rate))));
}


TEST(airport, TheHostBindsTheTapeAndRefusesASpecThatNeedsAnother) {
    using host_type = cattools::airport<float>;
    cattools::airport_spec spec;
    spec.max_loop = 1.0;
    const auto s  = spec.with_rate_hz(k_rate);
    EXPECT_EQ(host_type::backing_size(s), 8u * 48000u);
    auto               h = std::make_unique<host_type>();
    std::vector<float> small(1000);
    EXPECT_EQ(h->prepare(s, catenae::span<float>(small)).error(), catenae::status::size_mismatch);
    std::vector<float> tape(host_type::backing_size(s));
    ASSERT_TRUE(h->prepare(s, catenae::span<float>(tape)));
    auto longer     = spec;
    longer.max_loop = 2.0;
    EXPECT_EQ(h->set(longer.with_rate_hz(k_rate)).error(), catenae::status::size_mismatch);
    auto louder           = spec;
    louder.lane[0].level  = 0.5;
    louder.lane[0].record = true;
    EXPECT_TRUE(h->set(louder.with_rate_hz(k_rate)));
}
