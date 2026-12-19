/// @file test_delay.cpp
/// @brief tap.delay~'s promises: an impulse returns after its time and again after each period,
/// scaled by the feedback; the mix's ends are the input and the read exactly; the time is held to
/// TapTools' range; a new time is glided to; the host binds the line the caller supplies, refuses a
/// spec that needs another, and with `Signal` makes a time in ms a frame the line's frames; and the
/// designer refuses what is not a number.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "catenae_test/harness.h"
#include "cattools/delay.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// The stage of `spec` run over `x` from its reset, in buffers of 64.
    template <typename Stage>
    std::vector<typename Stage::sample_type> delayed(const cattools::delay_spec&                     spec,
                                                     const std::vector<typename Stage::sample_type>& x) {
        using sample              = typename Stage::sample_type;
        const auto          stage = *Stage::from_spec(spec.with_rate_hz(k_rate));
        auto                st    = std::make_unique<typename Stage::state>();
        auto                ws    = std::make_unique<typename Stage::workspace>();
        std::vector<sample> line(stage.backing_size());
        stage.reset(*st, catenae::span<sample>(line));
        std::vector<sample> y(x.size());
        for (std::size_t at = 0; at < x.size(); at += 64) {
            const std::size_t n = std::min<std::size_t>(64, x.size() - at);
            stage.run(*st, *ws, catenae::span<const sample>(x.data() + at, n), catenae::span<sample>(y.data() + at, n));
        }
        return y;
    }


    template <typename S>
    std::vector<S> impulse(std::size_t frames) {
        std::vector<S> x(frames, S(0));
        x[0] = S(1);
        return x;
    }


    template <typename S>
    std::vector<S> noise(std::size_t frames) {
        std::vector<S> x(frames);
        std::uint64_t  s = 0x9e3779b97f4a7c15ull;
        for (S& v : x) {
            s ^= s >> 12u;
            s ^= s << 25u;
            s ^= s >> 27u;
            v = static_cast<S>(static_cast<double>((s * 0x2545f4914f6cdd1dull) >> 11u) / 9007199254740992.0 - 0.5);
        }
        return x;
    }


    /// The first frame of `y` at or past `from` whose magnitude passes `floor`.
    template <typename S>
    std::size_t onset(const std::vector<S>& y, std::size_t from, double floor) {
        for (std::size_t n = from; n < y.size(); ++n) {
            if (std::abs(static_cast<double>(y[n])) > floor) {
                return n;
            }
        }
        return y.size();
    }


    template <typename T>
    class delay_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(delay_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(delay_formats, AnImpulseReturnsAfterItsTimeAndAgainEachPeriodScaledByTheFeedback) {
    using sample = TypeParam;
    cattools::delay_spec spec;
    spec.time_ms                     = 10.0; // 480 frames
    spec.feedback                    = 0.5;
    const std::vector<sample> y      = delayed<cattools::delay_stage<sample>>(spec, impulse<sample>(2000));
    const std::size_t         first  = onset(y, 0, 1e-6);
    const std::size_t         second = onset(y, first + 1, 0.1);
    const std::size_t         third  = onset(y, second + 1, 0.1);
    EXPECT_EQ(first, 480u);
    EXPECT_EQ(second, 960u);
    EXPECT_EQ(third, 1440u);
    EXPECT_NEAR(static_cast<double>(y[480]), 1.0, 1e-6);
    // Through the DC blocker, (1 + R)/2 at the step: 0.9995 of the feedback.
    EXPECT_NEAR(static_cast<double>(y[960]), 0.5 * 0.9995, 1e-5);
    // The third also carries the blocker's memory of the second, falling by 0.999 a frame.
    EXPECT_NEAR(static_cast<double>(y[1440]), 0.25, 1e-3);
}


TYPED_TEST(delay_formats, AtMixZeroItIsTheInputAndAtOneHundredTheReadAlone) {
    using sample = TypeParam;
    cattools::delay_spec spec;
    spec.time_ms                = 5.0;
    spec.feedback               = 0.7;
    spec.mix                    = 0.0;
    const std::vector<sample> x = noise<sample>(1500);
    EXPECT_EQ(delayed<cattools::delay_stage<sample>>(spec, x), x);
    spec.mix                    = 100.0;
    const std::vector<sample> y = delayed<cattools::delay_stage<sample>>(spec, x);
    for (std::size_t n = 0; n < 240; ++n) {
        ASSERT_EQ(y[n], sample(0)) << n; // nothing of the input before the time
    }
    EXPECT_EQ(y[240], x[0]);
}


TYPED_TEST(delay_formats, TheTimeIsHeldToTapToolsRangeAndTheBuffer) {
    using sample  = TypeParam;
    using hermite = cattools::delay_design<sample, catenae::delay_read::hermite>;
    using whole   = cattools::delay_design<sample, catenae::delay_read::truncated>;
    cattools::delay_spec spec;
    spec.time_ms = 0.0;
    auto at_zero = hermite::from_spec(spec.with_rate_hz(k_rate));
    ASSERT_TRUE(at_zero.has_value());
    EXPECT_EQ(at_zero->line.read().frames, 2u);
    EXPECT_EQ(at_zero->line.read().fraction, sample(0.5)); // 2.5 frames
    auto truncated = whole::from_spec(spec.with_rate_hz(k_rate));
    ASSERT_TRUE(truncated.has_value());
    EXPECT_EQ(truncated->line.read().frames, 1u);
    spec.time_ms    = 5000.0;
    spec.buffersize = 100.0;
    auto past       = hermite::from_spec(spec.with_rate_hz(k_rate));
    ASSERT_TRUE(past.has_value());
    EXPECT_EQ(past->line.read().frames, 4800u);
    EXPECT_EQ(past->line.read().fraction, sample(0));
    EXPECT_EQ(past->line.longest_frames(), 4800u);
    spec.feedback = 3.0;
    EXPECT_EQ(hermite::from_spec(spec.with_rate_hz(k_rate))->line.feedback(), static_cast<sample>(0.99));
    spec.buffersize = 0.0; // the least buffer: 8 frames
    EXPECT_EQ(hermite::from_spec(spec.with_rate_hz(k_rate))->line.longest_frames(), 8u);
}


TYPED_TEST(delay_formats, ANewTimeIsGlidedToAndArrives) {
    using sample     = TypeParam;
    using stage_type = cattools::delay_stage<sample>;
    cattools::delay_spec spec;
    spec.time_ms              = 10.0;
    spec.mix                  = 100.0;
    spec.smooth               = 5.0; // 240 frames
    auto                stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
    auto                st    = std::make_unique<typename stage_type::state>();
    auto                ws    = std::make_unique<typename stage_type::workspace>();
    std::vector<sample> line(stage.backing_size());
    stage.reset(*st, catenae::span<sample>(line));
    spec.time_ms = 12.0; // 576 frames
    stage.set_design(*stage_type::design_type::from_spec(spec.with_rate_hz(k_rate)));
    const std::vector<sample> x = noise<sample>(6000);
    std::vector<sample>       y(x.size());
    stage.run(*st, *ws, catenae::span<const sample>(x), catenae::span<sample>(y));
    // Long after the glide the read is 576 frames behind, the input's own frames.
    for (std::size_t n = 4000; n < 6000; ++n) {
        ASSERT_NEAR(static_cast<double>(y[n]), static_cast<double>(x[n - 576]), 1e-5) << n;
    }
}


TYPED_TEST(delay_formats, TheHostBindsTheLineAndRefusesASpecNeedingAnother) {
    using sample           = TypeParam;
    using host_type        = cattools::delay<sample>;
    auto                 h = std::make_unique<host_type>();
    cattools::delay_spec spec;
    spec.time_ms           = 3.0;
    spec.feedback          = 0.4;
    spec.mix               = 60.0;
    const auto        s    = spec.with_rate_hz(k_rate);
    const std::size_t size = host_type::backing_size(s);
    EXPECT_EQ(size, std::size_t{48002}); // a second's frames and the Hermite read's two
    std::vector<sample> small(size - 1);
    EXPECT_EQ(h->prepare(s, catenae::span<sample>(small)).error(), catenae::status::size_mismatch);
    std::vector<sample> line(size, sample(7));
    ASSERT_TRUE(h->prepare(s, catenae::span<sample>(line)).has_value());
    EXPECT_EQ(line[0], sample(0)); // emptied at the reset
    const std::vector<sample> x = noise<sample>(1000);
    std::vector<sample>       y(x.size());
    h->process(catenae::span<const sample>(x), catenae::span<sample>(y));
    EXPECT_EQ(y, delayed<cattools::delay_stage<sample>>(spec, x));
    cattools::delay_spec longer = s;
    longer.buffersize           = 2000.0;
    EXPECT_EQ(h->set(longer).error(), catenae::status::size_mismatch);
    cattools::delay_spec later = s;
    later.time_ms              = 7.0;
    EXPECT_TRUE(h->set(later).has_value());
}


TYPED_TEST(delay_formats, WithSignalTheHostMakesATimeInMillisecondsTheLinesFrames) {
    using sample = TypeParam;
    cattools::delay_spec spec;
    spec.time_ms          = 10.0;
    spec.feedback         = 0.6;
    spec.mix              = 50.0;
    auto                h = std::make_unique<cattools::delay<sample, 1, catenae::delay_read::hermite, true>>();
    const auto          s = spec.with_rate_hz(k_rate);
    std::vector<sample> line(cattools::delay<sample, 1, catenae::delay_read::hermite, true>::backing_size(s));
    ASSERT_TRUE(h->prepare(s, catenae::span<sample>(line)).has_value());
    const std::vector<sample> x = noise<sample>(2000);
    const std::vector<sample> ms(x.size(), sample(10)); // 480 frames, the design's
    std::vector<sample>       y(x.size());
    h->process(catenae::span<const sample>(x), catenae::span<sample>(y), catenae::span<const sample>(ms));
    EXPECT_EQ(y, delayed<cattools::delay_stage<sample>>(spec, x));
}


TYPED_TEST(delay_formats, TheDesignerRefusesWhatIsNotANumberAndALineTooLong) {
    using sample             = TypeParam;
    using design             = cattools::delay_design<sample, catenae::delay_read::hermite>;
    const double         nan = std::numeric_limits<double>::quiet_NaN();
    cattools::delay_spec spec;
    for (double cattools::delay_spec::*m :
         {&cattools::delay_spec::time_ms, &cattools::delay_spec::feedback, &cattools::delay_spec::mix,
          &cattools::delay_spec::smooth, &cattools::delay_spec::buffersize}) {
        cattools::delay_spec bad = spec.with_rate_hz(k_rate);
        bad.*m                   = nan;
        EXPECT_EQ(design::from_spec(bad).error(), catenae::status::invalid_argument);
    }
    EXPECT_EQ(design::from_spec(spec.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
    cattools::delay_spec huge = spec.with_rate_hz(k_rate);
    huge.buffersize           = 1e12;
    EXPECT_EQ(design::from_spec(huge).error(), catenae::status::out_of_range);
}


namespace {

    /// A time that sweeps 2 to 40 ms and back, in frames at the battery's rate.
    template <typename S>
    S moving_time(std::size_t i) {
        return static_cast<S>((21.0 - 19.0 * std::cos(0.003 * static_cast<double>(i))) * 0.001 * k_rate);
    }


    /// A time past its range or not a number, every fifth frame of each kind.
    template <typename S>
    S wild_time(std::size_t i) {
        switch (i % 5) {
        case 0:
            return S(-40);
        case 1:
            return S(1e9);
        case 2:
            return std::numeric_limits<S>::quiet_NaN();
        case 3:
            return std::numeric_limits<S>::infinity();
        default:
            return moving_time<S>(i);
        }
    }


    /// The time as catenae holds it: its least, 2 frames, for a value below it or not a number, and
    /// the battery's buffer, 2400 frames, above.
    template <typename S>
    S held_time(S t) {
        return t >= S(2) ? (t <= S(2400) ? t : S(2400)) : S(2);
    }


    template <typename S>
    void the_controlled_delay_meets_the_contract() {
        using stage_type = cattools::delay_stage<S, 2, catenae::delay_read::hermite, true>;
        cattools::delay_spec spec;
        spec.time_ms     = 10.0;
        spec.feedback    = 0.6;
        spec.mix         = 40.0;
        spec.buffersize  = 50.0;
        const auto stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        const auto sig   = catenae_test::signals(&moving_time<S>);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, false, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
        const S rest = stage.design().line.time();
        EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                        catenae_test::signals([rest](std::size_t) { return rest; })));
        EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage, catenae_test::signals(&wild_time<S>),
                                                          std::make_tuple(&held_time<S>)));
        // At the design's time it is the delay whose time is its design's, bit for bit.
        const auto designed = *cattools::delay_stage<S, 2>::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(catenae_test::steady_control_is_its_design(
            stage, catenae_test::signals([rest](std::size_t) { return rest; }), designed, 0.0));
    }

} // namespace


TEST(delay, TheDelayWhoseTimeIsAControlMeetsCatenaesContract) {
    the_controlled_delay_meets_the_contract<float>();
    the_controlled_delay_meets_the_contract<double>();
}
