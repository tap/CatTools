/// @file test_spectral.cpp
/// @brief `cattools::nr`, `cattools::spectra` and `cattools::vocoder`: their stages and hosts.
//
// Copyright 2026 Timothy Place

#include <algorithm>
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

#include "cattools/nr.h"
#include "cattools/spectra.h"
#include "cattools/vocoder.h"

namespace {

    constexpr double k_pi   = 3.14159265358979323846;
    constexpr double k_rate = 48000.0;


    template <typename T>
    std::vector<T> sine(double hz, std::size_t frames, double level) {
        std::vector<T> out(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            out[n] = static_cast<T>(level * std::sin(2.0 * k_pi * hz * static_cast<double>(n) / k_rate));
        }
        return out;
    }


    template <typename T>
    std::vector<T> noise(std::size_t frames, double level) {
        std::vector<T> out(frames);
        std::uint32_t  s = 12345u;
        for (T& v : out) {
            s = s * 1664525u + 1013904223u;
            v = static_cast<T>(level * (static_cast<double>(s) / 2147483648.0 - 1.0));
        }
        return out;
    }


    /// The amplitude of `hz` over the last `frames` of `x`: one bin of a DFT.
    template <typename T>
    double amplitude_at(const std::vector<T>& x, double hz, std::size_t frames) {
        double re = 0.0;
        double im = 0.0;
        for (std::size_t n = x.size() - frames; n < x.size(); ++n) {
            const double t = 2.0 * k_pi * hz * static_cast<double>(n) / k_rate;
            re += static_cast<double>(x[n]) * std::cos(t);
            im += static_cast<double>(x[n]) * std::sin(t);
        }
        return 2.0 * std::sqrt(re * re + im * im) / static_cast<double>(frames);
    }


    /// The stage of `spec`: a stage that views its design views `storage`.
    template <typename Stage>
    catenae::expected<Stage, catenae::status> made(const typename Stage::spec_type& spec,
                                                   typename Stage::design_type&     storage) {
        if constexpr (catenae::holds_view<Stage>::value) {
            return Stage::from_spec(spec.with_rate_hz(k_rate), storage);
        }
        else {
            return Stage::from_spec(spec.with_rate_hz(k_rate));
        }
    }


    /// `x` (In samples a frame) through a stage of `spec`, from rest, in buffers of `buffer` frames.
    template <typename Stage, std::size_t In = 1>
    std::vector<typename Stage::sample_type> run_in_blocks(const typename Stage::spec_type&                spec,
                                                           const std::vector<typename Stage::sample_type>& x,
                                                           std::size_t                                     buffer) {
        using sample      = typename Stage::sample_type;
        auto       design = std::make_unique<typename Stage::design_type>(); // what a viewing stage views
        const auto stage  = made<Stage>(spec, *design);
        EXPECT_TRUE(stage.has_value());
        auto st = std::make_unique<typename Stage::state>();
        stage->reset(*st);
        catenae::no_workspace none{};
        const std::size_t     frames = x.size() / In;
        std::vector<sample>   y(frames);
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t n = std::min(buffer, frames - at);
            stage->run(*st, none, catenae::span<const sample>(x.data() + at * In, n * In),
                       catenae::span<sample>(y.data() + at, n));
        }
        return y;
    }


    template <typename T>
    class spectral_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;


    TYPED_TEST_SUITE(spectral_formats, formats, ); // the empty name generator: Clang asks for the third argument


    template <typename T>
    class vocoder_formats : public ::testing::Test {};

    TYPED_TEST_SUITE(vocoder_formats, formats, );

} // namespace


TYPED_TEST(spectral_formats, AreStagesWhoseConfigurationIsPlainNumbers) {
    using nr      = cattools::nr_stage<TypeParam, 512>;
    using spectra = cattools::spectra_stage<TypeParam, 512>;
    static_assert(catenae::is_stage<nr>::value && catenae::is_stage<spectra>::value, "stages");
    static_assert(std::is_trivially_copyable<nr>::value && std::is_trivially_copyable<spectra>::value,
                  "a configuration is trivially copyable");
    static_assert(std::is_trivially_copyable<typename nr::design_type>::value, "so is a design");
    static_assert(nr::exact_latency == catenae::ratio{512, 1}, "TapTools' latency, N");
    const auto s = nr::from_spec(cattools::nr_spec{}.with_rate_hz(k_rate));
    ASSERT_TRUE(s.has_value());
    EXPECT_EQ(s->latency().nominal, 512.0f);
    EXPECT_EQ(s->tail_frames(), 1023u);
}


TYPED_TEST(spectral_formats, RefuseANumberNotFiniteAndHoldTheirRanges) {
    using nr         = cattools::nr_stage<TypeParam, 512>;
    using spectra    = cattools::spectra_stage<TypeParam, 512>;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(nr::from_spec(cattools::nr_spec{nan, 2.0}.with_rate_hz(k_rate)).error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(spectra::from_spec(cattools::spectra_spec{std::numeric_limits<double>::infinity()}.with_rate_hz(k_rate))
                  .error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(nr::from_spec(cattools::nr_spec{5.0, 99.0}.with_rate_hz(k_rate))->design().threshold, TypeParam(1));
    EXPECT_EQ(nr::from_spec(cattools::nr_spec{5.0, 99.0}.with_rate_hz(k_rate))->design().slope, TypeParam(64));
    EXPECT_EQ(spectra::from_spec(cattools::spectra_spec{-1.0}.with_rate_hz(k_rate))->design().remap, 0.0);
}


TYPED_TEST(spectral_formats, OpenTheyAreTheInputExactlyNFramesLater) {
    // A threshold of 0 passes every bin, and a remap of 1 is the identity: the input comes back,
    // N frames late, within the transforms' roundings.
    const auto   x   = noise<TypeParam>(8192, 0.5);
    const double tol = std::is_same<TypeParam, float>::value ? 1e-6 : 1e-14;
    for (const auto& y : {run_in_blocks<cattools::nr_stage<TypeParam, 256>>({0.0, 2.0}, x, 64),
                          run_in_blocks<cattools::spectra_stage<TypeParam, 256>>({1.0}, x, 64)}) {
        for (std::size_t n = 0; n < 256; ++n) { // what the transforms round of the later frames
            ASSERT_NEAR(y[n], TypeParam(0), tol) << n;
        }
        for (std::size_t n = 256; n < x.size(); ++n) {
            ASSERT_NEAR(y[n], x[n - 256], tol) << n;
        }
    }
}


TYPED_TEST(spectral_formats, AnyBlockingGivesTheSameSamples) {
    const auto x = noise<TypeParam>(6000, 0.5);
    using nr     = cattools::nr_stage<TypeParam, 1024>;
    const auto a = run_in_blocks<nr>({0.05, 2.0}, x, 1);
    EXPECT_EQ(a, run_in_blocks<nr>({0.05, 2.0}, x, 64));
    EXPECT_EQ(a, run_in_blocks<nr>({0.05, 2.0}, x, 6000));
}


TYPED_TEST(spectral_formats, TheGateStopsAToneBelowItsThresholdAndPassesOneAbove) {
    // Under the Hann window a sine's bin, scaled by 2/N, is half its amplitude, and its two
    // neighbours half that: a tone of 0.02 reads 0.01 at its bin. A threshold of 0.05 at a slope of
    // 4 takes that bin down by (0.01 / 0.05)^4, 56 dB, and its neighbours by 80 dB, and the tone
    // comes back at the bin's half of it, 62 dB down, and a little of the neighbours': 59 dB
    // measured. A threshold of 0.002 passes all three.
    using nr            = cattools::nr_stage<TypeParam, 1024>;
    const double hz     = 750.0; // bin 16 at 1,024
    const auto   x      = sine<TypeParam>(hz, 16384, 0.02);
    const double gated  = amplitude_at(run_in_blocks<nr>({0.05, 4.0}, x, 64), hz, 8192);
    const double passed = amplitude_at(run_in_blocks<nr>({0.002, 4.0}, x, 64), hz, 8192);
    EXPECT_NEAR(passed, 0.02, 1e-5);
    EXPECT_NEAR(20.0 * std::log10(gated / 0.02), -59.2, 0.5);
}


TYPED_TEST(spectral_formats, ARemapOfAHalfMovesATonesBinsUpAnOctave) {
    using spectra   = cattools::spectra_stage<TypeParam, 1024>;
    const double hz = 750.0; // bin 16: output bins 31 to 33 read it
    const auto   y  = run_in_blocks<spectra>({0.5}, sine<TypeParam>(hz, 16384, 0.25), 64);
    EXPECT_LT(amplitude_at(y, hz, 8192), 1e-3);
    EXPECT_GT(amplitude_at(y, 2.0 * hz, 8192), 0.1);
}


TYPED_TEST(spectral_formats, TheSizeAMaxObjectIsGivenPicksItsType) {
    std::size_t picked = 0;
    EXPECT_TRUE(cattools::with_fft_size(2048, [&](auto size) { picked = decltype(size)::value; }));
    EXPECT_EQ(picked, 2048u);
    EXPECT_FALSE(cattools::with_fft_size(1000, [&](auto) { picked = 0; }));
    EXPECT_FALSE(cattools::with_fft_size(16384, [&](auto) { picked = 0; }));
    EXPECT_EQ(picked, 2048u);
}


TYPED_TEST(spectral_formats, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host   = cattools::spectra<TypeParam, 512>;
    auto       a = std::make_unique<host>();
    auto       b = std::make_unique<host>();
    const auto x = noise<TypeParam>(4096, 0.5);
    ASSERT_TRUE(a->prepare(cattools::spectra_spec{0.7}.with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(cattools::spectra_spec{0.7}.with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> ya(2048);
    std::vector<TypeParam> yb(2048);
    a->process(catenae::span<const TypeParam>(x.data(), 2048), catenae::span<TypeParam>(ya));
    a->clear();
    a->process(catenae::span<const TypeParam>(x.data() + 2048, 2048), catenae::span<TypeParam>(ya));
    b->process(catenae::span<const TypeParam>(x.data() + 2048, 2048), catenae::span<TypeParam>(yb));
    EXPECT_EQ(ya, yb);

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        for (int i = 0; i < 400; ++i) {
            static_cast<void>(a->set({0.25 * (i % 13)}));
            if (i % 50 == 0) {
                a->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> y(64);
    bool                   finite = true;
    while (!done) {
        a->process(catenae::span<const TypeParam>(x.data(), 64), catenae::span<TypeParam>(y));
        finite = finite && std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::isfinite(v); });
    }
    control.join();
    EXPECT_TRUE(finite);
}


TYPED_TEST(vocoder_formats, IsAStageOfTwoSignalsInAndOneOut) {
    using stage = cattools::vocoder_stage<TypeParam>;
    static_assert(catenae::is_stage<stage>::value, "a stage");
    static_assert(stage::input_port::channels == 2 && stage::output_port::channels == 1, "modulator, carrier");
    static_assert(std::is_trivially_copyable<stage>::value, "a configuration is trivially copyable");
    static_assert(std::is_aggregate<typename stage::state>::value, "a state is an aggregate");
    static_assert(catenae::holds_view<stage>::value, "its bands are past a configuration's size: it views them");
    static_assert(sizeof(stage) <= catenae::max_configuration_bytes, "within a configuration's size");
    typename stage::design_type design{};
    const auto                  s = stage::from_spec(typename stage::spec_type{}.with_rate_hz(k_rate), design);
    ASSERT_TRUE(s.has_value());
    EXPECT_EQ(&s->design(), &design);
    EXPECT_GT(s->tail_frames(), s->practical_tail_frames());
    EXPECT_LT(s->tail_frames(), static_cast<std::size_t>(10 * k_rate));
    EXPECT_EQ(stage::from_spec(typename stage::spec_type{std::numeric_limits<double>::quiet_NaN()}.with_rate_hz(k_rate),
                               design)
                  .error(),
              catenae::status::invalid_argument);
    EXPECT_EQ(stage::from_spec(typename stage::spec_type{}.with_rate_hz(0.0), design).error(),
              catenae::status::out_of_range);
}


namespace {

    /// The modulator and the carrier interleaved.
    template <typename T>
    std::vector<T> pair_of(const std::vector<T>& modulator, const std::vector<T>& carrier) {
        std::vector<T> out(2 * modulator.size());
        for (std::size_t n = 0; n < modulator.size(); ++n) {
            out[2 * n]     = modulator[n];
            out[2 * n + 1] = carrier[n];
        }
        return out;
    }

} // namespace


TYPED_TEST(vocoder_formats, SilenceOnEitherSideIsSilenceOut) {
    // The carrier is what is heard: none, nothing; and a band's envelope is the modulator's: none,
    // nothing.
    using stage      = cattools::vocoder_stage<TypeParam>;
    const auto quiet = std::vector<TypeParam>(8000, TypeParam(0));
    const auto voice = noise<TypeParam>(8000, 0.5);
    const auto saw   = sine<TypeParam>(220.0, 8000, 0.5);
    for (const auto& y : {run_in_blocks<stage, 2>({}, pair_of(voice, quiet), 64),
                          run_in_blocks<stage, 2>({}, pair_of(quiet, saw), 64)}) {
        EXPECT_TRUE(std::all_of(y.begin(), y.end(), [](TypeParam v) { return std::fpclassify(v) == FP_ZERO; }));
    }
    const auto both = run_in_blocks<stage, 2>({}, pair_of(voice, saw), 64);
    EXPECT_GT(*std::max_element(both.begin(), both.end()), TypeParam(1e-3));
}


TYPED_TEST(vocoder_formats, AMixOfNoneIsTheCarrier) {
    using stage = cattools::vocoder_stage<TypeParam>;
    cattools::vocoder_spec spec{};
    spec.mix           = 0.0;
    const auto carrier = sine<TypeParam>(220.0, 4000, 0.5);
    const auto y       = run_in_blocks<stage, 2>(spec, pair_of(noise<TypeParam>(4000, 0.5), carrier), 64);
    EXPECT_EQ(y, carrier);
}


TYPED_TEST(vocoder_formats, AnyBlockingGivesTheSameSamplesAndASeedReplays) {
    using stage = cattools::vocoder_stage<TypeParam>;
    cattools::vocoder_spec spec{};
    spec.sibilance = 0.5;
    spec.seed      = 42;
    const auto x   = pair_of(noise<TypeParam>(5000, 0.5), sine<TypeParam>(110.0, 5000, 0.5));
    const auto a   = run_in_blocks<stage, 2>(spec, x, 1);
    const auto b   = run_in_blocks<stage, 2>(spec, x, 100);
    const auto c   = run_in_blocks<stage, 2>(spec, x, 5000);
    EXPECT_EQ(a, b);
    EXPECT_EQ(a, c);
    spec.seed    = 43;
    const auto d = run_in_blocks<stage, 2>(spec, x, 64);
    EXPECT_NE(a, d);
}


TYPED_TEST(vocoder_formats, TheHostsClearIsAFreshStart) {
    using host               = cattools::vocoder<TypeParam>;
    auto                   a = std::make_unique<host>();
    auto                   b = std::make_unique<host>();
    const auto             x = pair_of(noise<TypeParam>(2048, 0.5), sine<TypeParam>(110.0, 2048, 0.5));
    cattools::vocoder_spec spec{};
    spec.sibilance = 0.3;
    ASSERT_TRUE(a->prepare(spec.with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(spec.with_rate_hz(k_rate)).has_value());
    std::vector<TypeParam> ya(1024);
    std::vector<TypeParam> yb(1024);
    a->process(catenae::span<const TypeParam>(x.data(), 2048), catenae::span<TypeParam>(ya));
    a->clear();
    a->process(catenae::span<const TypeParam>(x.data() + 2048, 2048), catenae::span<TypeParam>(ya));
    b->process(catenae::span<const TypeParam>(x.data() + 2048, 2048), catenae::span<TypeParam>(yb));
    EXPECT_EQ(ya, yb);
}
