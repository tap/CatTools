/// @file test_step_seq.cpp
/// @brief tap.808.seq~ and tap.303.seq~: their stages and their hosts.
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

#include "cattools/step_seq.h"

namespace {

    constexpr double      k_rate   = 48000.0;
    constexpr std::size_t k_period = 24000; ///< frames a cycle of the test's phasor


    template <typename T>
    std::vector<T> phasor(std::size_t frames, std::size_t period = k_period) {
        std::vector<T> p(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            p[n] = static_cast<T>(static_cast<double>(n % period) / static_cast<double>(period));
        }
        return p;
    }


    /// A stage of a design and its state, run in buffers.
    template <typename Stage>
    struct runner {
        using sample                        = typename Stage::sample_type;
        static constexpr std::size_t out_ch = Stage::output_port::channels;

        explicit runner(const typename Stage::spec_type& spec)
        : design(std::make_unique<typename Stage::design_type>())
        , stage(*Stage::from_spec(spec.with_rate_hz(k_rate), *design))
        , st(std::make_unique<typename Stage::state>()) {
            stage.reset(*st);
        }

        std::vector<sample> run(const std::vector<sample>& phase, std::size_t buffer = 64) {
            std::vector<sample>   y(phase.size() * out_ch);
            catenae::no_workspace none{};
            for (std::size_t at = 0; at < phase.size(); at += buffer) {
                const std::size_t n = std::min(buffer, phase.size() - at);
                stage.run(*st, none, catenae::span<const sample>(phase.data() + at, n),
                          catenae::span<sample>(y.data() + at * out_ch, n * out_ch));
            }
            return y;
        }

        void set(const typename Stage::spec_type& spec) {
            *design = *Stage::design_type::from_spec(spec.with_rate_hz(k_rate));
            stage.set_design(*design);
        }

        std::unique_ptr<typename Stage::design_type> design; ///< what the stage views
        Stage                                        stage;
        std::unique_ptr<typename Stage::state>       st;
    };


    /// The frames where `y` is not 0, every `stride` samples from `offset`.
    template <typename T>
    std::vector<std::size_t> hits(const std::vector<T>& y, std::size_t stride = 1, std::size_t offset = 0) {
        std::vector<std::size_t> at;
        for (std::size_t n = 0; n * stride + offset < y.size(); ++n) {
            if (std::fpclassify(y[n * stride + offset]) != FP_ZERO) {
                at.push_back(n);
            }
        }
        return at;
    }


    /// The frames where the gate rises from 0.
    template <typename T>
    std::vector<std::size_t> rises(const std::vector<T>& y) {
        std::vector<std::size_t> at;
        T                        before = T(0);
        for (std::size_t n = 0; 2 * n + 1 < y.size(); ++n) {
            if (y[2 * n + 1] > T(0) && std::fpclassify(before) == FP_ZERO) {
                at.push_back(n);
            }
            before = y[2 * n + 1];
        }
        return at;
    }


    cattools::trigger_row_spec four_on_the_floor() {
        cattools::trigger_row_spec s{};
        for (std::size_t i = 0; i < 16; i += 4) {
            s.steps[i].velocity = i == 0 ? 0.5 : 0.01;
        }
        return s;
    }


    template <typename T>
    class step_seq_formats : public ::testing::Test {};

    using formats = ::testing::Types<float, double>;

    TYPED_TEST_SUITE(step_seq_formats, formats, ); // the empty name generator: Clang asks for the third argument

} // namespace


TYPED_TEST(step_seq_formats, MakeRefusesANumberNotFiniteAndARateNotAboveZero) {
    using trig                          = cattools::trigger_row_stage<TypeParam>;
    using note                          = cattools::note_row_stage<TypeParam>;
    auto                       t_design = std::make_unique<typename trig::design_type>();
    auto                       n_design = std::make_unique<typename note::design_type>();
    cattools::trigger_row_spec t{};
    t.steps[5].velocity = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(trig::from_spec(t.with_rate_hz(k_rate), *t_design).error(), catenae::status::invalid_argument);
    cattools::note_row_spec n{};
    n.swing = std::numeric_limits<double>::infinity();
    EXPECT_EQ(note::from_spec(n.with_rate_hz(k_rate), *n_design).error(), catenae::status::invalid_argument);
    n                 = {};
    n.steps[63].pitch = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(note::from_spec(n.with_rate_hz(k_rate), *n_design).error(), catenae::status::invalid_argument);
    EXPECT_EQ(trig::from_spec(typename trig::spec_type{}.with_rate_hz(0.0), *t_design).error(),
              catenae::status::out_of_range);
    EXPECT_EQ(note::from_spec(typename note::spec_type{}.with_rate_hz(-1.0), *n_design).error(),
              catenae::status::out_of_range);
}


// A step is entered where floor(phase x length) changes; its impulse is one frame of its velocity.
TYPED_TEST(step_seq_formats, AnImpulseAtEachStepEnteredItsHeightTheVelocity) {
    runner<cattools::trigger_row_stage<TypeParam>> r(four_on_the_floor());
    const auto                                     y = r.run(phasor<TypeParam>(2 * k_period));
    const std::vector<std::size_t>                 want{0, 6000, 12000, 18000, 24000, 30000, 36000, 42000};
    EXPECT_EQ(hits(y), want);
    EXPECT_EQ(y[0], TypeParam(0.5));
    EXPECT_EQ(y[6000], TypeParam(0.01));
    EXPECT_EQ(y[24000], TypeParam(0.5));
}


// Swing delays each odd step by up to half a step: at 2/3 the off-sixteenth lands at a third of the
// pair (the triplet shuffle), at 1 on the next step's start.
TYPED_TEST(step_seq_formats, SwingStartsTheOddStepsLate) {
    cattools::trigger_row_spec s{};
    s.steps[0].velocity = 1.0;
    s.steps[1].velocity = 1.0;
    s.steps[2].velocity = 1.0;
    s.swing             = 2.0 / 3.0;
    runner<cattools::trigger_row_stage<TypeParam>> r(s);
    const auto                                     h = hits(r.run(phasor<TypeParam>(4000)));
    ASSERT_EQ(h.size(), 3u);
    EXPECT_EQ(h[0], 0u);
    EXPECT_NEAR(static_cast<double>(h[1]), 1500.0 * (1.0 + 1.0 / 3.0), 1.0); // a step is 1,500 frames
    EXPECT_EQ(h[2], 3000u);
}


// The row keeps no clock: a phase running backward enters the steps in reverse, and a jump enters
// the step it lands in.
TYPED_TEST(step_seq_formats, ThePhaseIsFollowedBackwardAndAcrossAJump) {
    cattools::trigger_row_spec s{};
    for (std::size_t i = 0; i < 16; ++i) {
        s.steps[i].velocity = static_cast<double>(i + 1) / 16.0;
    }
    runner<cattools::trigger_row_stage<TypeParam>> r(s);
    std::vector<TypeParam>                         p(4000);
    for (std::size_t n = 0; n < p.size(); ++n) {
        p[n] = static_cast<TypeParam>(0.999 - static_cast<double>(n) / 24000.0);
    }
    p.push_back(TypeParam(0.51));
    const auto y = r.run(p);
    EXPECT_EQ(y[0], TypeParam(1.0)); // step 15
    const auto h = hits(y);
    ASSERT_GE(h.size(), 3u);
    EXPECT_EQ(y[h[1]], static_cast<TypeParam>(15.0 / 16.0)); // then step 14
    EXPECT_EQ(y.back(), static_cast<TypeParam>(9.0 / 16.0)); // 0.51 is step 8
}


TYPED_TEST(step_seq_formats, APulseHoldsItsFramesAsTapToolsRoundsThem) {
    auto s  = four_on_the_floor();
    s.pulse = 2.5; // 120 frames
    runner<cattools::trigger_row_stage<TypeParam>> r(s);
    const auto                                     y = r.run(phasor<TypeParam>(6200));
    for (std::size_t n = 0; n < 6200; ++n) {
        const bool on = n < 120 || (n >= 6000 && n < 6120);
        ASSERT_EQ(std::fpclassify(y[n]) != FP_ZERO, on) << n;
    }
}


// The gate opens at the step, 1 plain and 2 accented, and shuts at half its span; the pitch is the
// step's plus the transpose, held after the gate shuts.
TYPED_TEST(step_seq_formats, TheGateOpensAtTheStepAndShutsAtHalfItsSpan) {
    cattools::note_row_spec s{};
    s.steps[0]  = {48.0, true, false, false};
    s.steps[1]  = {51.0, true, true, false};
    s.transpose = -12.0;
    runner<cattools::note_row_stage<TypeParam>> r(s);
    const auto                                  y = r.run(phasor<TypeParam>(3000));
    EXPECT_EQ(y[0], TypeParam(36));
    EXPECT_EQ(y[1], TypeParam(1));
    EXPECT_EQ(y[2 * 749 + 1], TypeParam(1));
    EXPECT_EQ(y[2 * 750 + 1], TypeParam(0));
    EXPECT_EQ(y[2 * 1499], TypeParam(36));
    EXPECT_EQ(y[2 * 1500], TypeParam(39));
    EXPECT_EQ(y[2 * 1500 + 1], TypeParam(2));
    EXPECT_EQ(y[2 * 2250 + 1], TypeParam(0));
}


// A step that slides holds the gate through the boundary while the pitch steps; after a rest a
// slide is a plain note.
TYPED_TEST(step_seq_formats, ASlideHoldsTheGateThroughTheBoundaryAndAfterARestIsANote) {
    cattools::note_row_spec s{};
    s.steps[0] = {48.0, true, false, false};
    s.steps[1] = {55.0, true, false, true};
    s.steps[3] = {50.0, true, true, true};
    runner<cattools::note_row_stage<TypeParam>> r(s);
    const auto                                  y = r.run(phasor<TypeParam>(6000));
    for (std::size_t n = 0; n < 2250; ++n) {
        ASSERT_GT(y[2 * n + 1], TypeParam(0)) << n;
    }
    EXPECT_EQ(y[2 * 1500], TypeParam(55));
    const std::vector<std::size_t> want{0, 4500};
    EXPECT_EQ(rises(y), want);
    EXPECT_EQ(y[2 * 4500 + 1], TypeParam(2));
}


// An edit takes over at once; a recall at the step waits for the next step, at the cycle for step
// 0, the frame derived against the new length.
TYPED_TEST(step_seq_formats, ANewPatternTakesOverAtItsMoment) {
    const auto base = four_on_the_floor();
    auto       next = base;
    next.length     = 8;
    for (auto& st : next.steps) {
        st.velocity = 0.25;
    }
    for (const auto when : {cattools::seq_apply::now, cattools::seq_apply::step, cattools::seq_apply::cycle}) {
        runner<cattools::trigger_row_stage<TypeParam>> r(base);
        const auto                                     p = phasor<TypeParam>(2 * k_period);
        std::vector<TypeParam>                         head(p.begin(), p.begin() + 7000);
        std::vector<TypeParam>                         rest(p.begin() + 7000, p.end());
        r.run(head);
        next.apply = when;
        r.set(next);
        const auto y = r.run(rest);
        // Eight steps of 3,000 frames once it plays, each of 0.25: the first frame of 0.25.
        const auto        at    = std::find(y.begin(), y.end(), TypeParam(0.25));
        const std::size_t first = static_cast<std::size_t>(at - y.begin()) + 7000;
        if (when == cattools::seq_apply::now) {
            EXPECT_EQ(first, 7000u); // at once: frame 7,000 is the new pattern's step 2, entered
        }
        else if (when == cattools::seq_apply::step) {
            EXPECT_EQ(first, 7500u); // the old step 5 is entered and derived again: the new step 2
        }
        else {
            EXPECT_EQ(first, 24000u); // the old pattern plays on to step 0
        }
        EXPECT_EQ(y[hits(y).back()], TypeParam(0.25));
    }
}


TYPED_TEST(step_seq_formats, MuteSilencesTheRowWhileTheClockRuns) {
    auto s = four_on_the_floor();
    s.mute = true;
    runner<cattools::trigger_row_stage<TypeParam>> r(s);
    const auto                                     p = phasor<TypeParam>(k_period);
    EXPECT_TRUE(hits(r.run(std::vector<TypeParam>(p.begin(), p.begin() + 9000))).empty());
    s.mute = false;
    r.set(s);
    const auto                     y = r.run(std::vector<TypeParam>(p.begin() + 9000, p.end()));
    const std::vector<std::size_t> want{3000, 9000}; // 12,000 and 18,000: nothing fires late
    EXPECT_EQ(hits(y), want);
}


TYPED_TEST(step_seq_formats, SlotsStoreAndRecallAPatternForTheControlThread) {
    cattools::seq_slots<cattools::note_row_spec> slots;
    cattools::note_row_spec                      a{};
    a.length   = 7;
    a.steps[2] = {60.0, true, true, false};
    slots.store(3, a);
    slots.store(16, a); // outside: nothing
    cattools::note_row_spec b{};
    b.transpose  = 2.0;
    const auto r = slots.recall(3, b);
    EXPECT_EQ(r.length, 7);
    EXPECT_EQ(r.steps[2].pitch, 60.0);
    EXPECT_EQ(r.transpose, 2.0);
    EXPECT_EQ(r.apply, cattools::seq_apply::cycle);
    EXPECT_EQ(slots.recall(-1, b).length, 16);
    EXPECT_EQ(slots.recall(0, b).length, 16); // an empty slot is an empty pattern of 16
}


TYPED_TEST(step_seq_formats, TheHostsClearIsAFreshStartAndAControlThreadSetsWhileAudioRuns) {
    using host                = cattools::note_row<TypeParam>;
    auto                    a = std::make_unique<host>();
    auto                    b = std::make_unique<host>();
    cattools::note_row_spec s{};
    for (std::size_t i = 0; i < 16; i += 3) {
        s.steps[i] = {40.0 + static_cast<double>(i), true, i % 2 == 0, i % 4 == 0};
    }
    ASSERT_TRUE(a->prepare(s.with_rate_hz(k_rate)).has_value());
    ASSERT_TRUE(b->prepare(s.with_rate_hz(k_rate)).has_value());
    const auto             p = phasor<TypeParam>(2048, 2048);
    std::vector<TypeParam> ya(4096);
    std::vector<TypeParam> yb(4096);
    a->process(p, ya);
    a->clear();
    a->process(p, ya);
    b->process(p, yb);
    EXPECT_EQ(ya, yb);

    std::atomic<bool>      done{false};
    std::thread            control([&] {
        cattools::seq_slots<cattools::note_row_spec> slots;
        slots.store(1, s);
        for (int i = 0; i < 200; ++i) {
            cattools::note_row_spec t = s;
            t.length                  = 1 + i % 64;
            t.swing                   = (i % 5) / 4.0;
            t.transpose               = i % 7;
            t.apply                   = static_cast<cattools::seq_apply>(i % 3);
            static_cast<void>(a->set(i % 4 == 0 ? slots.recall(1, t) : t));
            if (i % 50 == 0) {
                a->clear();
            }
        }
        done = true;
    });
    std::vector<TypeParam> w(128);
    bool                   sane = true;
    while (!done) {
        a->process(catenae::span<const TypeParam>(p.data(), 64), catenae::span<TypeParam>(w));
        for (std::size_t n = 0; n < 64; ++n) {
            const TypeParam gate = w[2 * n + 1]; // 0, 1 or 2
            sane                 = sane && std::isfinite(w[2 * n]) && gate >= TypeParam(0) && gate <= TypeParam(2)
                   && std::fpclassify(gate - std::round(gate)) == FP_ZERO;
        }
    }
    control.join();
    EXPECT_TRUE(sane);
}
