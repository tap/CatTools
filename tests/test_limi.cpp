/// @file test_limi.cpp
/// @brief tap.limi~'s promises: in `double` each frame is the Max object's limiter, written again
/// here from its source with its ring of 256, to the bit, in either recovery, with the DC blocker
/// and without, through a new design; `float` stands near it; no output passes the threshold at the
/// postamp's level; the latency is the look-ahead's; and a clear empties it.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "cattools/limi.h"

namespace {

    constexpr double k_rate = 48000.0;
    constexpr double k_pi   = 3.14159265358979323846;


    /// The Max object's limiter, as its source writes it.
    struct wrapper {
        static constexpr int k_max_samples = 256;

        double threshold = 1.0, preamp = 1.0, postamp = 1.0, recover = 0.0, recip = 0.01;
        int    lookahead = 100;
        bool   linear = false, block_dc = true;
        double buf1[k_max_samples]{}, buf2[k_max_samples]{}, gain[k_max_samples]{};
        long   bp   = 0;
        double last = 1.0, li1 = 0.0, lo1 = 0.0, li2 = 0.0, lo2 = 0.0;

        static double amp(double db) {
            return std::pow(10.0, db * 0.05);
        }

        static double anti_denormal(double x) {
            return (std::abs(x) < 1e-15) ? 0.0 : x;
        }

        void set(const cattools::limi_spec& spec) {
            threshold = amp(spec.threshold_db);
            preamp    = amp(spec.preamp_db);
            postamp   = amp(spec.postamp_db);
            linear    = spec.linear;
            block_dc  = spec.dc_blocker;
            recover   = 1000.0 / (spec.release_ms * k_rate);
            if (!(recover > 0.0)) {
                recover = 1000.0 / (100000.0 * k_rate);
            }
            recover *= linear ? 0.5 : 0.707;
        }

        void reset(int ahead) {
            lookahead = ahead;
            recip     = 1.0 / static_cast<double>(ahead);
            for (int i = 0; i < k_max_samples; ++i) {
                buf1[i] = buf2[i] = 0.0;
                gain[i]           = 1.0;
            }
            bp   = 0;
            last = 1.0;
            li1 = lo1 = li2 = lo2 = 0.0;
        }

        void frame(double i1, double i2, double& o1, double& o2) {
            double ch1 = i1 * preamp;
            double ch2 = i2 * preamp;
            if (block_dc) {
                lo1 = anti_denormal(ch1 - li1 + (lo1 * 0.9997));
                li1 = anti_denormal(ch1);
                lo2 = anti_denormal(ch2 - li2 + (lo2 * 0.9997));
                li2 = anti_denormal(ch2);
                ch1 = lo1;
                ch2 = lo2;
            }
            buf1[bp]      = ch1 * postamp;
            buf2[bp]      = ch2 * postamp;
            double peak   = std::max(std::abs(ch1), std::abs(ch2));
            double rising = linear ? (last + recover) : (last + recover * ((last > 0.01) ? last : 1.0));
            double maybe  = (rising > threshold) ? threshold : rising;
            gain[bp]      = maybe;
            if (peak * maybe > threshold) {
                const double curgain = threshold / peak;
                const double inc     = threshold - curgain;
                double       acc     = 0.0;
                bool         stop    = false;
                for (int i = 0; !stop && i < lookahead; ++i) {
                    long ind = bp - i;
                    if (ind < 0) {
                        ind += k_max_samples;
                    }
                    const double newgain = linear ? (curgain + inc * acc) : (curgain + inc * (acc * acc));
                    if (newgain < gain[ind]) {
                        gain[ind] = newgain;
                    }
                    else {
                        stop = true;
                    }
                    acc += recip;
                }
            }
            long bbp = bp - lookahead;
            if (bbp < 0) {
                bbp += k_max_samples;
            }
            o1   = buf1[bbp] * gain[bbp];
            o2   = buf2[bbp] * gain[bbp];
            last = gain[bp];
            if (++bp >= k_max_samples) {
                bp = 0;
            }
        }
    };


    /// A loud stereo programme: bursts of two tones over a DC offset.
    std::vector<double> programme(std::size_t frames) {
        std::vector<double> x(2 * frames);
        for (std::size_t n = 0; n < frames; ++n) {
            const double t     = static_cast<double>(n) / k_rate;
            const double burst = (n / 3000) % 2 == 0 ? 2.5 : 0.3;
            x[2 * n]           = 0.1 + burst * std::sin(2.0 * k_pi * 220.0 * t);
            x[2 * n + 1]       = burst * 0.8 * std::sin(2.0 * k_pi * 330.0 * t + 0.4);
        }
        return x;
    }


    template <typename S, std::size_t L>
    std::vector<S> limited(const std::vector<double>& x, const cattools::limi_spec& spec,
                           const cattools::limi_spec& later) {
        using stage_type            = cattools::limi_stage<S, L>;
        auto                  stage = *stage_type::from_spec(spec);
        auto                  st    = std::make_unique<typename stage_type::state>();
        catenae::no_workspace none{};
        stage.reset(*st);
        std::vector<S> in(x.size());
        for (std::size_t i = 0; i < x.size(); ++i) {
            in[i] = static_cast<S>(x[i]);
        }
        std::vector<S>    y(in.size());
        const std::size_t half = in.size() / 2;
        for (std::size_t n = 0; n < in.size(); n += 120) { // 60 frames, which divide the half
            if (n == half) {
                stage.set_design(*stage_type::design_type::from_spec(later));
            }
            stage.run(*st, none, catenae::span<const S>(in.data() + n, 120), catenae::span<S>(y.data() + n, 120));
        }
        return y;
    }


    template <std::size_t L>
    void matches_the_wrapper(const cattools::limi_spec& spec, const cattools::limi_spec& later) {
        const auto x = programme(24000);
        const auto y = limited<double, L>(x, spec, later);
        auto       w = std::make_unique<wrapper>();
        w->set(spec);
        w->reset(static_cast<int>(L));
        for (std::size_t n = 0; n < 24000; ++n) {
            if (n == 12000) {
                w->set(later);
            }
            double o1 = 0.0;
            double o2 = 0.0;
            w->frame(x[2 * n], x[2 * n + 1], o1, o2);
            ASSERT_EQ(y[2 * n], o1) << n;
            ASSERT_EQ(y[2 * n + 1], o2) << n;
        }
        const auto f       = limited<float, L>(x, spec, later);
        double     largest = 0.0;
        for (std::size_t n = 0; n < y.size(); ++n) {
            largest = std::max(largest, std::abs(static_cast<double>(f[n]) - y[n]));
        }
        EXPECT_LT(largest, 1e-4);
    }


    cattools::limi_spec spec_of(double threshold, double preamp, double postamp, double release, bool linear, bool dc) {
        cattools::limi_spec spec{};
        spec.threshold_db = threshold;
        spec.preamp_db    = preamp;
        spec.postamp_db   = postamp;
        spec.release_ms   = release;
        spec.linear       = linear;
        spec.dc_blocker   = dc;
        return spec.with_rate_hz(k_rate);
    }

} // namespace


TEST(limi, InDoubleEachFrameIsTheMaxObjectsLimiter) {
    matches_the_wrapper<100>(spec_of(-6.0, 3.0, -1.0, 200.0, false, true), spec_of(-3.0, 0.0, 0.0, 50.0, true, true));
    matches_the_wrapper<7>(spec_of(-12.0, 0.0, 2.0, 20.0, true, false), spec_of(-6.0, 6.0, 0.0, 1000.0, false, false));
    matches_the_wrapper<255>(spec_of(-1.0, 0.0, 0.0, 0.0, false, true), spec_of(-1.0, 0.0, 0.0, 1e300, false, true));
}


TEST(limi, NoOutputPassesTheThresholdAtThePostampsLevel) {
    const auto   x       = programme(24000);
    const auto   s       = spec_of(-6.0, 6.0, -2.0, 100.0, false, true);
    const auto   y       = limited<double, 64>(x, s, s);
    const double ceiling = std::pow(10.0, -6.0 * 0.05) * std::pow(10.0, -2.0 * 0.05);
    double       peak    = 0.0;
    for (const double v : y) {
        peak = std::max(peak, std::abs(v));
    }
    EXPECT_LE(peak, ceiling * (1.0 + 1e-12));
    EXPECT_GT(peak, 0.9 * ceiling);
}


TEST(limi, TheLatencyIsTheLookAhead) {
    using stage_type = cattools::limi_stage<double, 32>;
    static_assert(stage_type::exact_latency.up == 32 && stage_type::exact_latency.down == 1, "32 frames");
    const auto            s     = spec_of(0.0, 0.0, 0.0, 1000.0, false, false);
    auto                  stage = *stage_type::from_spec(s);
    stage_type::state     st{};
    catenae::no_workspace none{};
    stage.reset(st);
    std::vector<double> x(2 * 64, 0.0);
    x[0] = 0.5;
    std::vector<double> y(x.size());
    stage.run(st, none, catenae::span<const double>(x), catenae::span<double>(y));
    for (std::size_t n = 0; n < 64; ++n) {
        EXPECT_EQ(y[2 * n], n == 32 ? 0.5 : 0.0) << n;
    }
}


TEST(limi, AClearEmptiesIt) {
    using stage_type            = cattools::limi_stage<double, 16>;
    auto                  s     = spec_of(-6.0, 0.0, 0.0, 1000.0, false, true);
    auto                  stage = *stage_type::from_spec(s);
    stage_type::state     st{};
    catenae::no_workspace none{};
    stage.reset(st);
    const auto          x = programme(256);
    std::vector<double> y(x.size());
    stage.run(st, none, catenae::span<const double>(x), catenae::span<double>(y));
    s.clears = 1;
    stage.set_design(*stage_type::design_type::from_spec(s));
    const std::vector<double> quiet(2 * 20, 0.0);
    stage.run(st, none, catenae::span<const double>(quiet), catenae::span<double>(y.data(), quiet.size()));
    for (std::size_t n = 0; n < quiet.size(); ++n) {
        EXPECT_EQ(y[n], 0.0) << n;
    }
}


TEST(limi, TheDesignerRefuses) {
    auto spec = spec_of(0.0, 0.0, 0.0, -1.0, false, true);
    EXPECT_EQ(cattools::limi_stage<float>::from_spec(spec).error(), catenae::status::out_of_range);
    spec.release_ms = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(cattools::limi_stage<float>::from_spec(spec).error(), catenae::status::invalid_argument);
}
