/// @file test_tapecho.cpp
/// @brief tap.tapecho~'s promises: each head returns the input at its place along the span; a
/// head's pan places it with exact ends; a muted head is silent; the mix's ends are the input and
/// the heads; a regeneration past 1 is bounded by the saturator and held to 1 without it; and the
/// host binds the tape the caller supplies and refuses a spec that needs another.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/tapecho.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// A still transport, no regeneration, the heads alone: the echo laid bare.
    cattools::tapecho_spec bare() {
        cattools::tapecho_spec s;
        s.span_ms    = 10.0; // 480 frames
        s.regen      = 0.0;
        s.darken     = 20000.0;
        s.drive      = 0.0;
        s.mix        = 100.0;
        s.wow_ms     = 0.0;
        s.flutter_ms = 0.0;
        s.max_span   = 0.5;
        return s;
    }


    /// The stage of `spec` run over `x` from its reset, in buffers of 64; left and right.
    template <typename S>
    std::vector<S> echoed(const cattools::tapecho_spec& spec, const std::vector<S>& x) {
        using stage_type            = cattools::tapecho_stage<S>;
        const auto            stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename stage_type::state>();
        catenae::no_workspace none{};
        std::vector<S>        tape(stage.backing_size());
        stage.reset(*st, catenae::span<S>(tape));
        std::vector<S> y(2 * x.size());
        for (std::size_t at = 0; at < x.size(); at += 64) {
            const std::size_t n = std::min<std::size_t>(64, x.size() - at);
            stage.run(*st, none, catenae::span<const S>(x.data() + at, n), catenae::span<S>(y.data() + 2 * at, 2 * n));
        }
        return y;
    }


    template <typename S>
    std::vector<S> impulse(std::size_t frames) {
        std::vector<S> x(frames, S(0));
        x[0] = S(1);
        return x;
    }


    template <typename T>
    class tapecho_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(tapecho_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(tapecho_formats, EachHeadReturnsTheInputAtItsPlaceAlongTheSpan) {
    using sample                = TypeParam;
    const std::vector<sample> y = echoed<sample>(bare(), impulse<sample>(1000));
    const sample              g = static_cast<sample>(std::cos(0.25 * 3.14159265358979323846)); // a centred pan
    // In float a place such as 0.75 x 480 is 360.00003 frames, which Hermite reads with a ripple.
    const double near = std::is_same<sample, float>::value ? 1e-4 : 1e-12;
    for (std::size_t n = 0; n < 1000; ++n) {
        const bool at_a_head = n == 120 || n == 240 || n == 360 || n == 480;
        ASSERT_NEAR(static_cast<double>(y[2 * n]), at_a_head ? static_cast<double>(g) : 0.0, near) << n;
        ASSERT_NEAR(static_cast<double>(y[2 * n]), static_cast<double>(y[2 * n + 1]), 1e-7) << n; // cos and sin of pi/4
    }
}


TYPED_TEST(tapecho_formats, APanPlacesAHeadWithExactEndsAndAMutedHeadIsSilent) {
    using sample                = TypeParam;
    cattools::tapecho_spec s    = bare();
    s.heads                     = 2;
    s.head[0].pan               = -1.0;
    s.head[1].pan               = 1.0;
    const std::vector<sample> y = echoed<sample>(s, impulse<sample>(1000));
    EXPECT_EQ(y[2 * 120], sample(1));
    EXPECT_EQ(y[2 * 120 + 1], sample(0));
    EXPECT_EQ(y[2 * 240], sample(0));
    EXPECT_EQ(y[2 * 240 + 1], sample(1));
    EXPECT_EQ(y[2 * 360], sample(0)); // the third and fourth heads are not heard
    EXPECT_EQ(y[2 * 480 + 1], sample(0));
}


TYPED_TEST(tapecho_formats, AtMixZeroItIsTheInputOnBothSides) {
    using sample             = TypeParam;
    cattools::tapecho_spec s = bare();
    s.mix                    = 0.0;
    s.regen                  = 0.8;
    std::vector<sample> x(900);
    for (std::size_t n = 0; n < x.size(); ++n) {
        x[n] = static_cast<sample>(std::sin(0.05 * static_cast<double>(n)));
    }
    const std::vector<sample> y = echoed<sample>(s, x);
    for (std::size_t n = 0; n < x.size(); ++n) {
        ASSERT_EQ(y[2 * n], x[n]) << n;
        ASSERT_EQ(y[2 * n + 1], x[n]) << n;
    }
}


TYPED_TEST(tapecho_formats, ARegenerationPastOneIsBoundedByTheSaturatorAndHeldToOneWithoutIt) {
    using sample               = TypeParam;
    cattools::tapecho_spec s   = bare();
    s.heads                    = 1;
    s.head[0].ratio            = 1.0;
    s.regen                    = 1.5;
    s.drive                    = 2.0;
    const auto          frames = static_cast<std::size_t>(k_rate);
    std::vector<sample> x(frames, sample(0));
    for (std::size_t n = 0; n < 480; ++n) {
        x[n] = static_cast<sample>(0.5 * std::sin(0.1 * static_cast<double>(n)));
    }
    const std::vector<sample> howl = echoed<sample>(s, x);
    double                    most = 0.0;
    for (const sample v : howl) {
        ASSERT_TRUE(std::isfinite(static_cast<double>(v)));
        most = std::max(most, std::abs(static_cast<double>(v)));
    }
    // The tape is bounded by the input and regen / drive: the head at its level of 1, panned centre.
    EXPECT_LE(most, (0.5 + 1.5 / 2.0) * std::cos(0.25 * 3.14159265358979323846) + 1e-6);
    EXPECT_GT(std::abs(static_cast<double>(howl[2 * (frames - 100)])), 1e-3); // still sounding

    s.drive                          = 0.0; // linear: held to 1, the loop's gain at most 1 at every frequency
    const std::vector<sample> held   = echoed<sample>(s, x);
    const auto                energy = [&held](std::size_t from) {
        double e = 0.0;
        for (std::size_t n = from; n < from + 480; ++n) {
            e += static_cast<double>(held[2 * n]) * static_cast<double>(held[2 * n]);
        }
        return e;
    };
    // The peak may grow as the wear's filters move the phases; the energy a period holds cannot.
    EXPECT_LE(energy(frames - 480), energy(480) * 1.0001);
    EXPECT_GT(energy(frames - 480), energy(480) * 0.1); // and it sustains
}


TYPED_TEST(tapecho_formats, TheHostBindsTheTapeAndRefusesASpecNeedingAnother) {
    using sample    = TypeParam;
    using host_type = cattools::tapecho<sample>;
    auto       h    = std::make_unique<host_type>();
    const auto spec = bare().with_rate_hz(k_rate);
    const auto size = host_type::backing_size(spec);
    EXPECT_EQ(size, std::size_t{24000});
    std::vector<sample> small(size - 1);
    EXPECT_EQ(h->prepare(spec, catenae::span<sample>(small)).error(), catenae::status::size_mismatch);
    std::vector<sample> tape(size, sample(7));
    ASSERT_TRUE(h->prepare(spec, catenae::span<sample>(tape)).has_value());
    EXPECT_EQ(tape[0], sample(0)); // emptied at the reset
    const auto          x = impulse<sample>(1000);
    std::vector<sample> y(2000);
    h->process(catenae::span<const sample>(x), catenae::span<sample>(y));
    EXPECT_EQ(y, echoed<sample>(bare(), x));
    cattools::tapecho_spec longer = spec;
    longer.max_span               = 1.0;
    EXPECT_EQ(h->set(longer).error(), catenae::status::size_mismatch);
    cattools::tapecho_spec faster = spec;
    faster.span_ms                = 200.0;
    EXPECT_TRUE(h->set(faster).has_value());
}


TYPED_TEST(tapecho_formats, TheDesignerHoldsItsRangesAndRefusesWhatIsNotANumber) {
    using sample    = TypeParam;
    using design    = cattools::tapecho_design<sample>;
    auto s          = bare().with_rate_hz(k_rate);
    s.span_ms       = 9000.0; // past the tape: its 500 ms
    s.regen         = 4.0;
    s.heads         = 9;
    s.head[2].ratio = 0.0;
    const auto d    = design::from_spec(s);
    ASSERT_TRUE(d.has_value());
    EXPECT_EQ(d->span_ms, sample(500));
    EXPECT_EQ(d->regen, sample(1.5));
    EXPECT_EQ(d->heads, 4u);
    EXPECT_EQ(d->ratio[2], static_cast<sample>(0.001));
    auto bad          = s;
    bad.head[1].level = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(design::from_spec(bad).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(s.with_rate_hz(-1.0)).error(), catenae::status::out_of_range);
    auto huge     = s;
    huge.max_span = 1e9;
    EXPECT_EQ(design::from_spec(huge).error(), catenae::status::out_of_range);
}
