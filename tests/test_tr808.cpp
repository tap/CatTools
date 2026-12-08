/// @file test_tr808.cpp
/// @brief `cattools::tr808`: the eight voices as catenae stages, and the voice a host holds.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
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

#include "catenae/chain.h"
#include "catenae/gain.h"
#include "cattools/tr808.h"

namespace {

    namespace ct = cattools::tr808;

    constexpr double k_rate = 48000.0;


    template <typename T>
    class Tr808Test : public ::testing::Test {};

    using Formats = ::testing::Types<float, double>;
    /// Each case named for its format.
    struct format_names {
        template <typename T>
        static std::string GetName(int) {
            return std::is_same<T, float>::value ? "float" : "double";
        }
    };

    TYPED_TEST_SUITE(Tr808Test, Formats, format_names);


    template <typename V>
    struct tag {
        using type = V;
    };


    /// `f(tag<voice>{}, name)` for each of the eight voices in T.
    template <typename T, typename F>
    void each_voice(F f) {
        f(tag<ct::kick<T>>{}, "kick");
        f(tag<ct::snare<T>>{}, "snare");
        f(tag<ct::tom<T>>{}, "tom");
        f(tag<ct::rim<T>>{}, "rim");
        f(tag<ct::clap<T>>{}, "clap");
        f(tag<ct::cowbell<T>>{}, "cowbell");
        f(tag<ct::hat<T>>{}, "hat");
        f(tag<ct::cymbal<T>>{}, "cymbal");
    }


    /// A stage and its memory, reset.
    template <typename V>
    struct running {
        explicit running(const typename V::spec_type& spec = {}, double rate = k_rate)
        : stage(*V::make(spec, rate)) {
            stage.reset(st);
        }

        /// `frames` of the voice over `in`, `V::triggers` interleaved samples a frame, in blocks
        /// of `block`.
        std::vector<double> run(const std::vector<typename V::sample_type>& in, std::size_t block = 64) {
            using S                      = typename V::sample_type;
            const std::size_t     frames = in.size() / V::triggers;
            std::vector<S>        out(frames);
            catenae::no_workspace none{};
            for (std::size_t at = 0; at < frames; at += block) {
                const std::size_t n = std::min(block, frames - at);
                stage.run(st, none, catenae::span<const S>(in.data() + at * V::triggers, n * V::triggers),
                          catenae::span<S>(out.data() + at, n));
            }
            return std::vector<double>(out.begin(), out.end());
        }

        V                 stage;
        typename V::state st{};
    };


    /// `frames` of trigger input, `V::triggers` channels, silent but for `height` on `which` at
    /// `at`, held there `held` frames.
    template <typename V>
    std::vector<typename V::sample_type> edge(std::size_t frames, std::size_t at, double height = 1.0,
                                              std::size_t held = 1, std::size_t which = V::triggers - 1) {
        using S = typename V::sample_type;
        std::vector<S> in(frames * V::triggers, S(0));
        for (std::size_t n = at; n < std::min(frames, at + held); ++n) {
            in[n * V::triggers + which] = static_cast<S>(height);
        }
        return in;
    }


    double peak(const std::vector<double>& x, std::size_t from = 0, std::size_t to = SIZE_MAX) {
        double p = 0.0;
        for (std::size_t n = from; n < std::min(to, x.size()); ++n) {
            p = std::max(p, std::abs(x[n]));
        }
        return p;
    }


    double largest_distance(const std::vector<double>& a, const std::vector<double>& b) {
        double d = 0.0;
        for (std::size_t n = 0; n < a.size(); ++n) {
            d = std::max(d, std::abs(a[n] - b[n]));
        }
        return d;
    }

} // namespace


TYPED_TEST(Tr808Test, EachVoiceIsACatenaeStage) {
    each_voice<TypeParam>([](auto t, const char*) {
        using V = typename decltype(t)::type;
        static_assert(catenae::stage_traits<V>::opted_in, "a stage");
        static_assert(std::is_trivially_copyable<V>::value, "a configuration is trivially copyable");
        static_assert(std::is_trivially_copyable<typename V::state>::value, "plain state");
        static_assert(std::is_aggregate<typename V::state>::value, "plain state");
        static_assert(std::is_same<typename V::workspace, catenae::no_workspace>::value, "no workspace");
        static_assert(V::output_port::channels == 1, "one output");
        static_assert(V::is_in_place == (V::triggers == 1), "in place with one trigger");
    });
}


TYPED_TEST(Tr808Test, AVoiceRunsInAChainBeforeAGain) {
    using T      = TypeParam;
    using kick_t = ct::kick<T>;
    auto strip   = *kick_t::make({}, k_rate) | catenae::gain<T, 1>{T(0.5), 0};
    auto memory  = std::make_unique<catenae::memory_of<decltype(strip)>>();
    strip.reset(memory->state);
    std::vector<T> in(4800, T(0));
    in[10] = T(1);
    std::vector<T> out(in.size());
    for (std::size_t at = 0; at < in.size(); at += 64) {
        static_cast<void>(
            strip.process(*memory, catenae::span<const T>(in.data() + at, 64), catenae::span<T>(out.data() + at, 64)));
    }
    running<kick_t>           alone;
    const std::vector<double> y = alone.run(in);
    for (std::size_t n = 0; n < y.size(); ++n) {
        ASSERT_EQ(static_cast<double>(out[n]), static_cast<double>(static_cast<T>(y[n]) * T(0.5))) << n;
    }
    EXPECT_GT(peak(y), 0.1);
}


TYPED_TEST(Tr808Test, AVoiceIsSilentUntilItsTriggerWhoseFrameIsItsFirst) {
    each_voice<TypeParam>([](auto t, const char* name) {
        using V = typename decltype(t)::type;
        running<V>                late;
        const std::vector<double> y = late.run(edge<V>(4800, 1000));
        EXPECT_EQ(peak(y, 0, 1000), 0.0) << name;
        EXPECT_GT(peak(y, 1000), 0.05) << name;
        // From rest every square of the bank is high, so no voice is silent on its first frame:
        // a trigger at frame 0 sounds there, and one at frame 1 does not.
        running<V> now;
        running<V> next;
        const auto a = now.run(edge<V>(64, 0));
        const auto b = next.run(edge<V>(64, 1));
        EXPECT_NE(a[0], 0.0) << name;
        EXPECT_EQ(b[0], 0.0) << name;
        EXPECT_NE(b[1], 0.0) << name;
    });
}


TYPED_TEST(Tr808Test, ASignalHeldHighFiresOnce) {
    each_voice<TypeParam>([](auto t, const char* name) {
        using V = typename decltype(t)::type;
        running<V> once;
        running<V> held;
        EXPECT_EQ(once.run(edge<V>(9600, 100)), held.run(edge<V>(9600, 100, 1.0, 4000))) << name;
    });
}


TYPED_TEST(Tr808Test, AnEdgesHeightIsItsAccentAsAMessagesIs) {
    each_voice<TypeParam>([](auto t, const char* name) {
        using V = typename decltype(t)::type;
        using S = typename V::sample_type;
        running<V>                by_edge;
        running<V>                by_message;
        running<V>                full;
        const std::vector<double> soft = by_edge.run(edge<V>(4800, 0, 0.3));
        by_message.stage.trigger(by_message.st, 0.3, V::triggers - 1);
        const std::vector<double> told = by_message.run(std::vector<S>(4800 * V::triggers, S(0)));
        EXPECT_EQ(soft, told) << name;
        EXPECT_GT(peak(full.run(edge<V>(4800, 0, 1.0))), peak(soft)) << name;
    });
}


TYPED_TEST(Tr808Test, HowTheBlocksAreCutDoesNotChangeTheOutput) {
    each_voice<TypeParam>([](auto t, const char* name) {
        using V                                   = typename decltype(t)::type;
        std::vector<typename V::sample_type> in   = edge<V>(9600, 7);
        const auto                           more = edge<V>(9600, 3001, 0.6);
        for (std::size_t n = 0; n < in.size(); ++n) {
            in[n] += more[n];
        }
        running<V> whole;
        running<V> ones;
        running<V> odd;
        const auto y = whole.run(in, in.size());
        EXPECT_EQ(y, ones.run(in, 1)) << name;
        EXPECT_EQ(y, odd.run(in, 37)) << name;
    });
}


TYPED_TEST(Tr808Test, TheLatencyIsExactlyNoneAndTheTailIsPractical) {
    each_voice<TypeParam>([](auto t, const char* name) {
        using V = typename decltype(t)::type;
        static_assert(V::has_exact_latency, "exact");
        static_assert(V::exact_latency.up == 0, "none");
        running<V> r;
        EXPECT_GT(r.stage.practical_tail_frames(), 0u) << name;
        EXPECT_EQ(r.stage.tail_frames(), r.stage.practical_tail_frames()) << name;
        EXPECT_EQ(V::flush_residue(), 0.0f) << name;
    });
}


namespace {

    /// Fired at its loudest and longest, the voice is below a millionth from its practical tail
    /// on, and was not below it a quarter of the tail in.
    template <typename V>
    void holds_its_tail(const typename V::spec_type& spec, const char* name) {
        running<V>        r(spec);
        const std::size_t tail = r.stage.practical_tail_frames();
        const auto        y    = r.run(edge<V>(tail + 4800, 0));
        EXPECT_LT(peak(y, tail), 1e-6) << name << " tail " << tail;
        EXPECT_GT(peak(y, tail / 4), 1e-6) << name << " tail " << tail << " is four times what it needs";
    }

} // namespace


TYPED_TEST(Tr808Test, ThePracticalTailHoldsTheVoiceBelowAMillionth) {
    using T = TypeParam;
    holds_its_tail<ct::kick<T>>(ct::kick_spec{1.0, 0.5, 1.0, 0.25}, "kick, longest");
    holds_its_tail<ct::kick<T>>(ct::kick_spec{0.0, 0.5, 1.0, 1.0}, "kick, shortest");
    holds_its_tail<ct::snare<T>>(ct::snare_spec{0.5, 1.0, 1.0, 0.25}, "snare");
    holds_its_tail<ct::tom<T>>(ct::tom_spec{ct::tom_size::low, ct::tom_model::tom, 0.0}, "tom");
    holds_its_tail<ct::tom<T>>(ct::tom_spec{ct::tom_size::low, ct::tom_model::conga, 0.0}, "conga");
    holds_its_tail<ct::rim<T>>(ct::rim_spec{}, "rimshot");
    holds_its_tail<ct::rim<T>>(ct::rim_spec{ct::rim_model::claves}, "claves");
    holds_its_tail<ct::clap<T>>(ct::clap_spec{ct::clap_model::clap, 1.0, 2.0}, "clap");
    holds_its_tail<ct::clap<T>>(ct::clap_spec{ct::clap_model::maracas}, "maracas");
    holds_its_tail<ct::cowbell<T>>(ct::cowbell_spec{}, "cowbell");
    holds_its_tail<ct::hat<T>>(ct::hat_spec{1.0}, "open hat");
    holds_its_tail<ct::cymbal<T>>(ct::cymbal_spec{0.5, 1.0}, "cymbal");
}


TYPED_TEST(Tr808Test, AClosedHatChokesASoundingOpenOne) {
    using V       = ct::hat<TypeParam>;
    auto       in = edge<V>(9600, 0, 1.0, 1, ct::hat_open);
    running<V> ringing;
    const auto open               = ringing.run(in);
    in[2400 * 2 + ct::hat_closed] = TypeParam(1);
    running<V> choked;
    const auto cut = choked.run(in);
    running<V> closed;
    const auto alone = closed.run(edge<V>(9600, 2400, 1.0, 1, ct::hat_closed));
    EXPECT_EQ(std::vector<double>(open.begin(), open.begin() + 2400),
              std::vector<double>(cut.begin(), cut.begin() + 2400));
    // 20 to 40 ms after the closed hit: the open hat would still ring; choked, what is left is the
    // closed hat's own end.
    EXPECT_GT(peak(open, 3360, 4320), 0.01);
    EXPECT_LT(peak(cut, 3360, 4320), 2.0 * peak(alone, 3360, 4320));
    // An open hit after the choke rings at its length again.
    in[6000 * 2 + ct::hat_open] = TypeParam(1);
    running<V> again;
    const auto reopened = again.run(in);
    EXPECT_GT(peak(reopened, 6000 + 2400, 6000 + 3360), 0.01);
}


TYPED_TEST(Tr808Test, ANumberNotFiniteOrARateNotAboveZeroIsRefused) {
    using T                  = TypeParam;
    constexpr double q       = std::numeric_limits<double>::quiet_NaN();
    constexpr double i       = std::numeric_limits<double>::infinity();
    const auto       invalid = catenae::status::invalid_argument;
    const auto       range   = catenae::status::out_of_range;
    EXPECT_EQ(ct::kick_design<T>::make(ct::kick_spec{q}, k_rate).error(), invalid);
    EXPECT_EQ(ct::snare_design<T>::make(ct::snare_spec{0.5, i}, k_rate).error(), invalid);
    EXPECT_EQ(ct::tom_design<T>::make(ct::tom_spec{ct::tom_size::mid, ct::tom_model::tom, q}, k_rate).error(), invalid);
    EXPECT_EQ(ct::rim_design<T>::make(ct::rim_spec{ct::rim_model::rimshot, 1.0, -i}, k_rate).error(), invalid);
    EXPECT_EQ(ct::clap_design<T>::make(ct::clap_spec{ct::clap_model::clap, 1.0, q}, k_rate).error(), invalid);
    EXPECT_EQ(ct::cowbell_design<T>::make(ct::cowbell_spec{1.0, i}, k_rate).error(), invalid);
    EXPECT_EQ(ct::hat_design<T>::make(ct::hat_spec{0.5, 1.0, q}, k_rate).error(), invalid);
    EXPECT_EQ(ct::cymbal_design<T>::make(ct::cymbal_spec{0.5, 0.5, 1.0, 1.0, q}, k_rate).error(), invalid);
    EXPECT_EQ(ct::kick_design<T>::make({}, q).error(), invalid);
    EXPECT_EQ(ct::kick_design<T>::make({}, 0.0).error(), range);
    EXPECT_EQ(ct::hat_design<T>::make({}, -48000.0).error(), range);

    ct::voice<ct::snare<T>> v;
    EXPECT_EQ(v.prepare(0.0).error(), range);
    std::vector<T> out(64, T(1));
    v.trigger();
    v.process(out);
    EXPECT_EQ(peak(std::vector<double>(out.begin(), out.end())), 0.0);
}


TYPED_TEST(Tr808Test, ASeedReproducesAndAnotherDiffers) {
    using T          = TypeParam;
    const auto snare = [](std::uint64_t seed) {
        ct::snare_spec s{};
        s.seed = seed;
        running<ct::snare<T>> r(s);
        return r.run(edge<ct::snare<T>>(4800, 0));
    };
    EXPECT_EQ(snare(1), snare(1));
    EXPECT_NE(snare(1), snare(2));
    const auto cymbal = [](std::uint64_t seed) {
        ct::cymbal_spec s{};
        s.tolerance = 0.5;
        s.seed      = seed;
        running<ct::cymbal<T>> r(s);
        return r.run(edge<ct::cymbal<T>>(4800, 0));
    };
    EXPECT_EQ(cymbal(3), cymbal(3));
    EXPECT_NE(cymbal(3), cymbal(4));
}


namespace {

    /// The largest distance of the `float` voice from the `double` one over one hit, as a
    /// fraction of the `double` voice's peak.
    template <template <typename> class V>
    double float_from_double(const typename V<double>::spec_type& spec = {}) {
        running<V<double>> d(spec);
        running<V<float>>  f(spec);
        const auto         yd = d.run(edge<V<double>>(24000, 0));
        const auto         yf = f.run(edge<V<float>>(24000, 0));
        return largest_distance(yd, yf) / peak(yd);
    }

} // namespace


TEST(Tr808, FloatStandsNearDoubleWhereNoSquareEdgeMoves) {
    // The voices without the oscillator bank, one hit at the panel's defaults. The metallic
    // voices' squares move an edge by a frame where an increment rounds to float; the comparison
    // with TapTools prints how far that takes them.
    EXPECT_LT(float_from_double<ct::kick>(), 1e-3);
    EXPECT_LT(float_from_double<ct::snare>(), 1e-4);
    EXPECT_LT(float_from_double<ct::tom>(), 1e-3);
    EXPECT_LT(float_from_double<ct::tom>(ct::tom_spec{ct::tom_size::high, ct::tom_model::conga}), 3e-3);
    EXPECT_LT(float_from_double<ct::rim>(), 1e-4);
    EXPECT_LT(float_from_double<ct::clap>(), 1e-4);
    EXPECT_LT(float_from_double<ct::clap>(ct::clap_spec{ct::clap_model::maracas}), 1e-4);
}


TYPED_TEST(Tr808Test, AVoiceFiredByMessageIsTheStageFiredByAnEdgeAtItsFirstFrame) {
    using T = TypeParam;
    using V = ct::hat<T>;
    auto v  = std::make_unique<ct::voice<V>>();
    ASSERT_TRUE(v->prepare(k_rate, ct::hat_spec{0.7}).has_value());
    v->trigger(0.8, ct::hat_open);
    std::vector<T> out(4800);
    v->process(out);
    running<V> r(ct::hat_spec{0.7});
    EXPECT_EQ(std::vector<double>(out.begin(), out.end()), r.run(edge<V>(4800, 0, 0.8, 1, ct::hat_open)));
}


TYPED_TEST(Tr808Test, AClearLeavesSilenceAndAChangeKeepsTheVoiceRinging) {
    using T = TypeParam;
    auto v  = std::make_unique<ct::voice<ct::cymbal<T>>>();
    ASSERT_TRUE(v->prepare(k_rate).has_value());
    std::vector<T> out(480);
    v->trigger();
    v->process(out);
    ct::cymbal_spec s{};
    s.level = 0.5;
    ASSERT_TRUE(v->set(s).has_value());
    EXPECT_EQ(v->spec().level, 0.5);
    v->process(out);
    EXPECT_GT(peak(std::vector<double>(out.begin(), out.end())), 0.01);
    v->clear();
    v->process(out);
    EXPECT_EQ(peak(std::vector<double>(out.begin(), out.end())), 0.0);
    ct::cymbal_spec bad{};
    bad.decay = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(v->set(bad).has_value());
    EXPECT_EQ(v->spec().level, 0.5);
}


TYPED_TEST(Tr808Test, ANewSeedTakesEffectAtTheNextClear) {
    using T             = TypeParam;
    const auto two_hits = [](bool reseed) {
        auto v = std::make_unique<ct::voice<ct::snare<T>>>();
        EXPECT_TRUE(v->prepare(k_rate).has_value());
        std::vector<T> out(2400);
        if (reseed) {
            ct::snare_spec s{};
            s.seed = 2;
            EXPECT_TRUE(v->set(s).has_value());
            v->clear();
        }
        v->trigger();
        v->process(out);
        return std::vector<double>(out.begin(), out.end());
    };
    ct::snare_spec two{};
    two.seed = 2;
    running<ct::snare<T>> fresh(two);
    EXPECT_EQ(two_hits(true), fresh.run(edge<ct::snare<T>>(2400, 0)));
    EXPECT_NE(two_hits(true), two_hits(false));
}


TYPED_TEST(Tr808Test, AControlThreadPostsWhileTheAudioThreadRuns) {
    using T = TypeParam;
    auto v  = std::make_unique<ct::voice<ct::hat<T>>>();
    ASSERT_TRUE(v->prepare(k_rate).has_value());
    std::atomic<bool> done{false};
    std::thread       control([&] {
        for (int i = 0; i < 2000; ++i) {
            ct::hat_spec s{};
            s.decay  = static_cast<double>(i % 100) / 100.0;
            s.tuning = 0.5 + static_cast<double>(i % 7) / 4.0;
            static_cast<void>(v->set(s));
            v->trigger(1.0, static_cast<std::size_t>(i % 2));
            if (i % 97 == 0) {
                v->clear();
            }
        }
        done.store(true);
    });
    std::vector<T>    trig(128, T(0));
    std::vector<T>    out(64);
    bool              finite = true;
    while (!done.load()) {
        v->process(trig, out);
        v->process(out);
        for (const T x : out) {
            finite = finite && std::isfinite(static_cast<double>(x));
        }
    }
    control.join();
    EXPECT_TRUE(finite);
}
