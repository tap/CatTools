/// @file test_vco.cpp
/// @brief tap.vco~: the voice on catenae's oscillator, and its host.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "catenae/oscillator.h"
#include "cattools/vco.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// A voice of `spec` from rest for `frames` frames, in buffers of `buffer`, its controls each
    /// frame's values of `controls` (one vector a control, or none).
    template <typename Voice>
    std::vector<typename Voice::sample_type>
    voice_in_blocks(const cattools::vco_spec& spec, std::size_t frames,
                    const std::vector<std::vector<typename Voice::sample_type>>& controls = {},
                    std::size_t                                                  buffer   = 64) {
        using sample     = typename Voice::sample_type;
        const auto voice = Voice::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(voice.has_value());
        auto st = std::make_unique<typename Voice::state>();
        voice->reset(*st);
        std::vector<sample> y(frames);
        for (std::size_t at = 0; at < frames; at += buffer) {
            const std::size_t           n = std::min(buffer, frames - at);
            const catenae::span<sample> out(y.data() + at, n);
            if constexpr (catenae::generator_traits<Voice>::controls::size == 0) {
                voice->generate(*st, out);
            }
            else if constexpr (catenae::generator_traits<Voice>::controls::size == 1) {
                voice->generate(*st, out, catenae::span<const sample>(controls[0].data() + at, n));
            }
            else {
                voice->generate(*st, out, catenae::span<const sample>(controls[0].data() + at, n),
                                catenae::span<const sample>(controls[1].data() + at, n));
            }
        }
        return y;
    }


    /// catenae's oscillator of `shape` under the frequency control `c` every frame, times `gain`.
    template <typename S>
    std::vector<S> catenae_shape(catenae::oscillator_shape shape, double width, S c, S gain, std::size_t frames) {
        catenae::oscillator_design<S> d{};
        d.shape = shape;
        d.width = width;
        const catenae::oscillator<S, 1, catenae::oscillator_control::frequency> osc(d);
        typename decltype(osc)::state                                           st{};
        osc.reset(st);
        const std::vector<S> control(frames, c);
        std::vector<S>       y(frames);
        osc.generate(st, catenae::span<S>(y), catenae::span<const S>(control));
        for (S& v : y) {
            v *= gain;
        }
        return y;
    }


    cattools::vco_spec at_shape(double shape) {
        cattools::vco_spec s;
        s.shape = shape;
        return s;
    }


    template <typename T>
    class vco_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;
    TYPED_TEST_SUITE(vco_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(vco_formats, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using design = cattools::vco_design<TypeParam>;
    cattools::vco_spec bad;
    bad.vibrato = std::nan("");
    EXPECT_EQ(design::from_spec(bad.with_rate_hz(k_rate)).error(), catenae::status::invalid_argument);
    EXPECT_EQ(design::from_spec(cattools::vco_spec{}.with_rate_hz(0.0)).error(), catenae::status::out_of_range);
}


TYPED_TEST(vco_formats, EachClassicShapeIsCatenaesOscillatorBitForBit) {
    using sample = TypeParam;
    const struct {
        double                    shape;
        catenae::oscillator_shape catenae_shape;
    } cases[] = {{0.0, catenae::oscillator_shape::sine},
                 {1.0, catenae::oscillator_shape::triangle},
                 {2.0, catenae::oscillator_shape::saw},
                 {3.0, catenae::oscillator_shape::pulse}};
    for (const auto& c : cases) {
        cattools::vco_spec spec = at_shape(c.shape);
        spec.frequency          = 311.0;
        spec.width              = 30.0;
        spec.gain               = -6.0;
        const auto   y          = voice_in_blocks<cattools::vco_voice<sample>>(spec, 4000);
        const auto   design     = *cattools::vco_design<sample>::from_spec(spec.with_rate_hz(k_rate));
        const sample control =
            sample(2)
            * ((design.numbers[cattools::vco_design<sample>::frequency] * sample(1) + sample(0)) / design.rate);
        const auto expect = catenae_shape<sample>(c.catenae_shape, static_cast<double>(sample(30) * sample(0.01)),
                                                  control, design.numbers[cattools::vco_design<sample>::gain], 4000);
        EXPECT_EQ(y, expect) << c.shape;
    }
}


TYPED_TEST(vco_formats, TheMorphIsTheLinearCrossfadeOfItsNeighbours) {
    using sample = TypeParam;
    const auto a = voice_in_blocks<cattools::vco_voice<sample>>(at_shape(2.0), 3000);
    const auto b = voice_in_blocks<cattools::vco_voice<sample>>(at_shape(3.0), 3000);
    const auto m = voice_in_blocks<cattools::vco_voice<sample>>(at_shape(2.25), 3000);
    for (std::size_t n = 0; n < m.size(); ++n) {
        ASSERT_EQ(m[n], sample(0.75) * a[n] + sample(0.25) * b[n]) << n;
    }
}


TYPED_TEST(vco_formats, AMorphAcrossTheShapesKeepsOnePhase) {
    using sample = TypeParam;
    // A sweep of the shape from the sine to the pulse over 100 ms, which brings each oscillator in
    // from another's phase, against the pulse alone: once the sweep is over they are the same.
    cattools::vco_spec sweep = at_shape(0.0);
    sweep.smooth             = 100.0;
    const auto voice         = *cattools::vco_voice<sample>::from_spec(sweep.with_rate_hz(k_rate));
    auto       to            = voice;
    to.set_design(*cattools::vco_design<sample>::from_spec(at_shape(3.0).with_rate_hz(k_rate)));
    typename cattools::vco_voice<sample>::state st{};
    voice.reset(st);
    std::vector<sample> y(9600);
    to.generate(st, catenae::span<sample>(y));
    const auto pulse = voice_in_blocks<cattools::vco_voice<sample>>(at_shape(3.0), 9600);
    for (std::size_t n = 4800 + 64; n < y.size(); ++n) {
        ASSERT_NEAR(y[n], pulse[n], 1e-6) << n;
    }
}


TYPED_TEST(vco_formats, ThePitchIsTheFrequencyAndItsCents) {
    using sample = TypeParam;
    // Rising zero crossings of the sine over a second count its frequency, here 440 Hz detuned up
    // a semitone and bent down two: 440 * 2^(-1 / 12).
    cattools::vco_spec spec = at_shape(0.0);
    spec.frequency          = 440.0;
    spec.detune             = 100.0;
    spec.bend               = -2.0;
    const auto  y           = voice_in_blocks<cattools::vco_voice<sample>>(spec, 48000);
    std::size_t rises       = 0;
    for (std::size_t n = 1; n < y.size(); ++n) {
        rises += (y[n - 1] <= sample(0) && y[n] > sample(0)) ? 1u : 0u;
    }
    EXPECT_NEAR(static_cast<double>(rises), 440.0 * std::exp2(-1.0 / 12.0), 1.0);
}


TYPED_TEST(vco_formats, ANegativeFrequencyRunsThePhaseBackward) {
    using sample = TypeParam;
    // An FM of -440 Hz at 220: -220 Hz, through zero; the saw falls where it rose.
    using voice                     = cattools::vco_voice<sample, 1, cattools::vco_control::fm>;
    const std::vector<sample> fm    = std::vector<sample>(4800, static_cast<sample>(-440.0 * 2.0 / k_rate));
    const auto                down  = voice_in_blocks<voice>(at_shape(2.0), 4800, {fm});
    std::size_t               falls = 0;
    for (std::size_t n = 1; n < down.size(); ++n) {
        falls += down[n] < down[n - 1] ? 1u : 0u;
    }
    EXPECT_GT(falls, down.size() * 9 / 10);
}


TYPED_TEST(vco_formats, TheSyncSourceRestartsThePhaseEachTimeItRisesThroughZero) {
    using sample = TypeParam;
    // A source of 480 frames a cycle restarts a saw of 220 Hz: what follows is periodic in 480.
    using voice = cattools::vco_voice<sample, 1, cattools::vco_control::sync>;
    std::vector<sample> source(9600);
    for (std::size_t n = 0; n < source.size(); ++n) {
        source[n] = static_cast<sample>(-1.0 + 2.0 * static_cast<double>(n % 480) / 480.0);
    }
    const auto y = voice_in_blocks<voice>(at_shape(2.0), 9600, {source});
    for (std::size_t n = 960; n + 480 < y.size(); ++n) {
        ASSERT_NEAR(y[n], y[n + 480], 1e-4) << n;
    }
}


TYPED_TEST(vco_formats, TheSeedDecorrelatesTheDriftAndRepeatsWithItself) {
    using sample            = TypeParam;
    cattools::vco_spec spec = at_shape(2.0);
    spec.drift              = 50.0;
    spec.jitter             = 10.0;
    const auto a            = voice_in_blocks<cattools::vco_voice<sample>>(spec, 24000);
    const auto again        = voice_in_blocks<cattools::vco_voice<sample>>(spec, 24000);
    spec.seed               = 2;
    const auto b            = voice_in_blocks<cattools::vco_voice<sample>>(spec, 24000);
    EXPECT_EQ(a, again);
    EXPECT_NE(a, b);
}


TYPED_TEST(vco_formats, AtNoImperfectionEverySeedIsTheIdealUnit) {
    using sample            = TypeParam;
    cattools::vco_spec spec = at_shape(1.7);
    const auto         one  = voice_in_blocks<cattools::vco_voice<sample>>(spec, 4000);
    spec.seed               = 12345;
    EXPECT_EQ(voice_in_blocks<cattools::vco_voice<sample>>(spec, 4000), one);
    spec.imperfect = 0.5;
    EXPECT_NE(voice_in_blocks<cattools::vco_voice<sample>>(spec, 4000), one);
}


TYPED_TEST(vco_formats, TheVibratoFadesInOverItsDelayAndANewFrequencyRearmsIt) {
    using sample = TypeParam;
    // The vibrato's swing in cents, read from the period of the sine: small in the first 20 ms of
    // a delay of 200 ms, full a second on.
    cattools::vco_spec spec = at_shape(0.0);
    spec.frequency          = 1000.0;
    spec.vibrato            = 100.0;
    spec.vibrato_rate       = 10.0;
    spec.vibrato_delay      = 200.0;
    const auto y            = voice_in_blocks<cattools::vco_voice<sample>>(spec, 96000);
    const auto swing        = [&](std::size_t from, std::size_t to) {
        double lo = 1e9, hi = 0.0, last = -1.0;
        for (std::size_t n = from + 1; n < to; ++n) {
            if (y[n - 1] <= sample(0) && y[n] > sample(0)) {
                const double at = static_cast<double>(n - 1) + static_cast<double>(y[n - 1] / (y[n - 1] - y[n]));
                if (last >= 0.0) {
                    lo = std::min(lo, at - last);
                    hi = std::max(hi, at - last);
                }
                last = at;
            }
        }
        return 1200.0 * std::log2(hi / lo);
    };
    EXPECT_LT(swing(0, 960), 40.0);
    EXPECT_GT(swing(48000, 96000), 150.0);
}


TYPED_TEST(vco_formats, ThePitchControlInOctavesIsTheDesignsFrequencyAtItsRest) {
    using sample    = TypeParam;
    using voice     = cattools::vco_voice<sample, 1, cattools::vco_control::pitch>;
    const auto made = *voice::from_spec(at_shape(2.0).with_rate_hz(k_rate));
    EXPECT_NEAR(static_cast<double>(made.hz_of(made.design().rest)), 220.0, 220.0 * 1e-6);
    EXPECT_EQ(made.hz_of(std::numeric_limits<sample>::quiet_NaN()), sample(0.01));
    EXPECT_EQ(made.hz_of(sample(1000)), sample(20000));
}


TYPED_TEST(vco_formats, TheHostTakesThePitchAsAMidiNoteAndTheFmInHz) {
    using sample = TypeParam;
    using host   = cattools::vco<sample, 1, cattools::vco_control::pitch | cattools::vco_control::fm>;
    static_assert(host::control_count == 2, "the pitch and the FM");
    auto object = std::make_unique<host>();
    ASSERT_TRUE(object->prepare(at_shape(0.0).with_rate_hz(k_rate)).has_value());
    const std::vector<sample> note(48000, sample(81)); // the A at 880 Hz
    const std::vector<sample> fm(48000, sample(-100)); // 100 Hz down, linearly
    std::vector<sample>       y(48000);
    for (std::size_t at = 0; at < y.size(); at += 64) {
        object->process(catenae::span<sample>(y.data() + at, 64), catenae::span<const sample>(note.data() + at, 64),
                        catenae::span<const sample>(fm.data() + at, 64));
    }
    std::size_t rises = 0;
    for (std::size_t n = 1; n < y.size(); ++n) {
        rises += (y[n - 1] <= sample(0) && y[n] > sample(0)) ? 1u : 0u;
    }
    EXPECT_NEAR(static_cast<double>(rises), 780.0, 1.0);
}
