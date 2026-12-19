/// @file test_plate_reverb.cpp
/// @brief The plate's promises: an impulse rings on every output; a
/// longer decay rings longer and more damping darkens the tail; the outputs are their own views of
/// one tank; at a decay of 1 the tank holds its energy; the predelay delays the onset; a design
/// ramps to its numbers from where they stand; a reset empties the lines; and the host binds them.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/plate_reverb.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// The plate of `spec` over `x` (In interleaved channels) in blocks of 64, Out interleaved out;
    /// `later`, where given, from frame `at`, a multiple of 64.
    template <typename S, std::size_t In, std::size_t Out>
    std::vector<S> played(const cattools::plate_reverb_spec& spec, const std::vector<S>& x,
                          const cattools::plate_reverb_spec* later = nullptr, std::size_t at = 0) {
        using stage_type            = cattools::plate_reverb_stage<S, In, Out>;
        auto                  stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename stage_type::state>();
        std::vector<S>        lines(stage.backing_size());
        catenae::no_workspace none{};
        stage.reset(*st, catenae::span<S>(lines));
        const std::size_t frames = x.size() / In;
        std::vector<S>    y(Out * frames);
        for (std::size_t n = 0; n < frames; n += 64) {
            if (later != nullptr && n == at) {
                stage.set_design(*stage_type::design_type::from_spec(later->with_rate_hz(k_rate)));
            }
            const std::size_t k = std::min<std::size_t>(64, frames - n);
            stage.run(*st, none, catenae::span<const S>(x.data() + In * n, In * k),
                      catenae::span<S>(y.data() + Out * n, Out * k));
        }
        return y;
    }


    /// A unit impulse on one input channel, then silence.
    template <typename S>
    std::vector<S> impulse(std::size_t frames) {
        std::vector<S> x(frames);
        x[0] = S(1);
        return x;
    }


    /// The energy of channel `c` of `y` (`channels` interleaved) over frames [from, to).
    template <typename S>
    double energy(const std::vector<S>& y, std::size_t channels, std::size_t c, std::size_t from, std::size_t to) {
        double e = 0.0;
        for (std::size_t n = from; n < to; ++n) {
            const auto v = static_cast<double>(y[channels * n + c]);
            e += v * v;
        }
        return e;
    }


    /// The energy of channel `c`'s first difference, its high band, over frames [from, to).
    template <typename S>
    double edge(const std::vector<S>& y, std::size_t channels, std::size_t c, std::size_t from, std::size_t to) {
        double e = 0.0;
        for (std::size_t n = from + 1; n < to; ++n) {
            const auto v = static_cast<double>(y[channels * n + c]) - static_cast<double>(y[channels * (n - 1) + c]);
            e += v * v;
        }
        return e;
    }


    template <typename T>
    class plate_reverb_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(plate_reverb_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(plate_reverb_formats, AnImpulseRingsOnEveryOutput) {
    using sample           = TypeParam;
    const std::size_t secs = 48000;
    const auto        y    = played<sample, 1, 4>(cattools::plate_reverb_spec{}, impulse<sample>(secs));
    for (std::size_t c = 0; c < 4; ++c) {
        EXPECT_GT(energy(y, 4, c, 0, secs), 1e-3) << "output " << c;
        EXPECT_GT(energy(y, 4, c, secs / 4, secs / 2), 1e-9) << "output " << c << " still rings";
    }
}


TYPED_TEST(plate_reverb_formats, EveryInputReachesEveryOutput) {
    using sample           = TypeParam;
    const std::size_t secs = 24000;
    for (std::size_t in = 0; in < 4; ++in) {
        std::vector<sample> x(4 * secs);
        x[in]        = sample(1);
        const auto y = played<sample, 4, 4>(cattools::plate_reverb_spec{}, x);
        for (std::size_t c = 0; c < 4; ++c) {
            EXPECT_GT(energy(y, 4, c, 0, secs), 1e-4) << "input " << in << ", output " << c;
        }
    }
}


TYPED_TEST(plate_reverb_formats, ALongerDecayRingsLonger) {
    using sample                     = TypeParam;
    const std::size_t           secs = 96000;
    cattools::plate_reverb_spec long_one;
    long_one.decay        = 0.85;
    const auto short_tail = played<sample, 1, 2>(cattools::plate_reverb_spec{}, impulse<sample>(secs));
    const auto long_tail  = played<sample, 1, 2>(long_one, impulse<sample>(secs));
    EXPECT_GT(energy(long_tail, 2, 0, secs / 2, secs), 100.0 * energy(short_tail, 2, 0, secs / 2, secs));
}


TYPED_TEST(plate_reverb_formats, MoreDampingDarkensTheTail) {
    using sample                     = TypeParam;
    const std::size_t           secs = 48000;
    cattools::plate_reverb_spec bright;
    bright.decay              = 0.8;
    auto dark                 = bright;
    dark.damping              = 0.6;
    const auto   b            = played<sample, 1, 2>(bright, impulse<sample>(secs));
    const auto   d            = played<sample, 1, 2>(dark, impulse<sample>(secs));
    const double bright_share = edge(b, 2, 0, secs / 4, secs) / energy(b, 2, 0, secs / 4, secs);
    const double dark_share   = edge(d, 2, 0, secs / 4, secs) / energy(d, 2, 0, secs / 4, secs);
    EXPECT_LT(dark_share, 0.5 * bright_share);
}


TYPED_TEST(plate_reverb_formats, TheOutputsAreTheirOwnViewsOfOneTank) {
    using sample           = TypeParam;
    const std::size_t secs = 48000;
    const auto y = played<sample, 1, 4>(cattools::plate_reverb_spec{}.with_rate_hz(k_rate), impulse<sample>(secs));
    for (std::size_t a = 0; a < 4; ++a) {
        for (std::size_t b = a + 1; b < 4; ++b) {
            double ab = 0.0;
            for (std::size_t n = 0; n < secs; ++n) {
                ab += static_cast<double>(y[4 * n + a]) * static_cast<double>(y[4 * n + b]);
            }
            const double r = ab / std::sqrt(energy(y, 4, a, 0, secs) * energy(y, 4, b, 0, secs));
            EXPECT_LT(std::fabs(r), 0.5) << "outputs " << a << " and " << b;
        }
    }
}


TYPED_TEST(plate_reverb_formats, AtADecayOfOneTheTankHoldsItsEnergy) {
    using sample                     = TypeParam;
    const std::size_t           secs = 48000;
    cattools::plate_reverb_spec frozen;
    frozen.decay       = 1.0;
    frozen.damping     = 0.0;
    const auto   y     = played<sample, 1, 2>(frozen, impulse<sample>(4 * secs));
    const double early = energy(y, 2, 0, secs, 2 * secs);
    const double late  = energy(y, 2, 0, 3 * secs, 4 * secs);
    EXPECT_GT(late, 0.5 * early);
    EXPECT_LT(late, 2.0 * early);
}


TYPED_TEST(plate_reverb_formats, ThePredelayDelaysTheOnset) {
    using sample            = TypeParam;
    const std::size_t secs  = 24000;
    const auto        first = [](const std::vector<sample>& y) {
        for (std::size_t n = 0; n < y.size() / 2; ++n) {
            if (std::fabs(static_cast<double>(y[2 * n])) > 1e-6) {
                return n;
            }
        }
        return y.size();
    };
    cattools::plate_reverb_spec later;
    later.predelay     = 0.1;
    const auto plain   = played<sample, 1, 2>(cattools::plate_reverb_spec{}, impulse<sample>(secs));
    const auto delayed = played<sample, 1, 2>(later, impulse<sample>(secs));
    EXPECT_EQ(first(delayed), first(plain) + 4800);
}


TYPED_TEST(plate_reverb_formats, ADesignRampsToItsNumbersFromWhereTheyStand) {
    using sample             = TypeParam;
    const std::size_t   secs = 24000;
    std::vector<sample> x(secs);
    for (std::size_t n = 0; n < secs; ++n) {
        x[n] = static_cast<sample>(std::sin(0.03 * static_cast<double>(n)));
    }
    cattools::plate_reverb_spec spec;
    auto                        same = spec;
    EXPECT_EQ((played<sample, 1, 2>(spec, x, &same, 6400)), (played<sample, 1, 2>(spec, x)));
    auto darker       = spec;
    darker.damping    = 0.5;
    const auto ramped = played<sample, 1, 2>(spec, x, &darker, 6400);
    const auto plain  = played<sample, 1, 2>(spec, x);
    for (std::size_t n = 0; n < 6400; ++n) {
        ASSERT_FALSE(cattools::detail::differs(ramped[2 * n], plain[2 * n])) << n;
    }
    std::size_t first = 0;
    while (first < secs && !cattools::detail::differs(ramped[2 * first], plain[2 * first])) {
        ++first;
    }
    EXPECT_GE(first, 6400u);
    EXPECT_LT(first, 6400u + 4096u); // the next pass through the damping reaches the taps
}


TYPED_TEST(plate_reverb_formats, AResetEmptiesTheLines) {
    using sample                = TypeParam;
    using stage_type            = cattools::plate_reverb_stage<sample, 1, 2>;
    auto                  stage = *stage_type::from_spec(cattools::plate_reverb_spec{}.with_rate_hz(k_rate));
    auto                  st    = std::make_unique<typename stage_type::state>();
    std::vector<sample>   lines(stage.backing_size());
    catenae::no_workspace none{};
    stage.reset(*st, catenae::span<sample>(lines));
    std::vector<sample> x = impulse<sample>(4800);
    std::vector<sample> y(2 * 4800);
    stage.run(*st, none, catenae::span<const sample>(x), catenae::span<sample>(y));
    stage.reset(*st, catenae::span<sample>(lines));
    const std::vector<sample> silence(4800);
    stage.run(*st, none, catenae::span<const sample>(silence), catenae::span<sample>(y));
    for (const sample v : y) {
        ASSERT_FALSE(cattools::detail::differs(v, sample(0)));
    }
}


TEST(plate_reverb, TheDesignerHoldsItsRangesAndRefusesWhatIsNotANumber) {
    using design = cattools::plate_reverb_design<float>;
    cattools::plate_reverb_spec bad;
    bad.decay = std::nan("");
    EXPECT_EQ(design::from_spec(bad).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::plate_reverb_spec{}.with_rate_hz(0.0)).error(),
              catenae::status::out_of_range);
    cattools::plate_reverb_spec wild;
    wild.decay        = 2.0;
    wild.damping      = 1.0;
    wild.bandwidth    = 0.0;
    wild.predelay     = 1.0;
    wild.mod_depth_ms = 5.0;
    wild.mod_rate_hz  = 50.0;
    const auto d      = *design::from_spec(wild);
    EXPECT_EQ(d.numbers[cattools::detail::plate_reverb_decay], 1.0f);
    EXPECT_EQ(d.numbers[cattools::detail::plate_reverb_damping], 0.9999f);
    EXPECT_EQ(d.numbers[cattools::detail::plate_reverb_bandwidth], 0.0001f);
    EXPECT_EQ(d.numbers[cattools::detail::plate_reverb_predelay], 0.25f);
    EXPECT_EQ(d.numbers[cattools::detail::plate_reverb_depth], 2.0f);
    EXPECT_EQ(d.mod_rate, 10.0f);
}


TEST(plate_reverb, TheHostBindsTheLinesAndRefusesASpecThatNeedsAnother) {
    using host_type = cattools::plate_reverb<float, 2, 2>;
    const auto spec = cattools::plate_reverb_spec{}.with_rate_hz(k_rate);
    const auto size = host_type::backing_size(spec);
    EXPECT_GT(size, 0u);
    auto               h = std::make_unique<host_type>();
    std::vector<float> small(1000);
    EXPECT_EQ(h->prepare(spec, catenae::span<float>(small)).error(), catenae::status::size_mismatch);
    std::vector<float> lines(size);
    ASSERT_TRUE(h->prepare(spec, catenae::span<float>(lines)));
    EXPECT_EQ(h->set(spec.with_rate_hz(96000.0)).error(), catenae::status::size_mismatch);
    auto longer  = spec;
    longer.decay = 0.9;
    EXPECT_TRUE(h->set(longer));
}
