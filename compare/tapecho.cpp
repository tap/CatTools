/// @file tapecho.cpp
/// @brief tap.tapecho~ beside TapTools' `tapecho::machine`: its default echo with the transport
/// breathing, four heads panned and levelled, a howl past unity through the saturator, a dark
/// linear loop held to unity, and a scenario whose every value moves at the middle, at three rates.
///
/// The tape is a backing the comparison supplies through the host's `prepare()`. The object ports
/// the machine's expressions in their order, so its `double` distance is gated at the comparison's
/// bound; `float` is printed.
//
// Copyright 2026 Timothy Place

#include "cattools/tapecho.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include "compare.h"
#include "taptools/tapecho.h"

namespace cattools_compare {

    namespace {

        namespace te = tap::tools::tapecho;

        constexpr std::size_t k_seconds = 3;


        constexpr std::size_t middle(std::size_t frames) {
            return frames / 2 / k_block * k_block;
        }


        struct tapecho_scenario {
            const char*            name;
            cattools::tapecho_spec spec;
            cattools::tapecho_spec later; ///< from the middle on
        };


        /// Plucks: a burst of noise falling over 30 ms, every 410 ms.
        std::vector<double> plucks(double rate) {
            const auto                frames = static_cast<std::size_t>(rate) * k_seconds;
            const std::vector<double> n      = noise(frames);
            std::vector<double>       x(frames);
            const auto                period = static_cast<std::size_t>(0.41 * rate);
            for (std::size_t i = 0; i < frames; ++i) {
                const double t = static_cast<double>(i % period) / rate;
                x[i]           = n[i] * std::exp(-t / 0.03);
            }
            return x;
        }


        std::vector<tapecho_scenario> scenarios() {
            std::vector<tapecho_scenario> out;
            cattools::tapecho_spec        echo;
            echo.max_span = 1.0;
            out.push_back({"default echo", echo, echo});

            cattools::tapecho_spec panned = echo;
            panned.span_ms                = 290.0;
            panned.head                   = {{{0.2, 0.9, -1.0}, {0.45, 0.6, -0.3}, {0.7, 0.8, 0.5}, {1.0, 0.4, 1.0}}};
            panned.mix                    = 60.0;
            out.push_back({"panned heads", panned, panned});

            cattools::tapecho_spec howl = echo;
            howl.heads                  = 2;
            howl.span_ms                = 180.0;
            howl.regen                  = 1.3;
            howl.drive                  = 2.5;
            howl.darken                 = 2500.0;
            out.push_back({"howl", howl, howl});

            cattools::tapecho_spec dark = echo;
            dark.heads                  = 1;
            dark.regen                  = 1.4; // held to 1 without drive
            dark.drive                  = 0.0;
            dark.darken                 = 900.0;
            dark.mix                    = 100.0;
            dark.wow_ms                 = 0.0;
            dark.flutter_ms             = 0.0;
            out.push_back({"dark linear", dark, dark});

            cattools::tapecho_spec moved = panned;
            moved.span_ms                = 410.0;
            moved.heads                  = 3;
            moved.head[1].ratio          = 0.62;
            moved.head[2].pan            = -0.8;
            moved.regen                  = 0.7;
            moved.darken                 = 6000.0;
            moved.drive                  = 1.2;
            moved.input                  = 0.5;
            moved.mix                    = 20.0;
            moved.wow_ms                 = 1.1;
            moved.wow_hz                 = 0.6;
            moved.flutter_ms             = 0.08;
            moved.flutter_hz             = 7.0;
            out.push_back({"everything moved", panned, moved});
            return out;
        }


        void set_values(te::machine& m, const cattools::tapecho_spec& s) {
            m.set_span_ms(s.span_ms);
            m.set_heads(s.heads);
            for (int i = 0; i < cattools::tapecho_spec::most_heads; ++i) {
                const auto& h = s.head[static_cast<std::size_t>(i)];
                m.set_head_ratio(i, h.ratio);
                m.set_head_level(i, h.level);
                m.set_head_pan(i, h.pan);
            }
            m.set_regen(s.regen);
            m.set_darken_hz(s.darken);
            m.set_drive(s.drive);
            m.set_input_level(s.input);
            m.set_mix(s.mix);
            m.set_wow(s.wow_ms, s.wow_hz);
            m.set_flutter(s.flutter_ms, s.flutter_hz);
        }


        /// The machine, interleaved: its values snapped at the start, then ramped to from the middle.
        std::vector<double> taptools(const tapecho_scenario& sc, double rate, const std::vector<double>& x) {
            auto m = std::make_unique<te::machine>();
            m->set_smooth_ms(0.0);
            m->prepare(rate, sc.spec.max_span); // a span set before is held to a tape of none
            set_values(*m, sc.spec);
            m->set_smooth_ms(sc.spec.smooth);
            std::vector<double> y(2 * x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                if (n == middle(x.size())) {
                    set_values(*m, sc.later);
                }
                m->process(x[n], y[2 * n], y[2 * n + 1]);
            }
            return y;
        }


        /// The object through its host, interleaved, `later` set from the middle on.
        template <typename S>
        std::vector<double> object(const tapecho_scenario& sc, double rate, const std::vector<double>& x) {
            using host_type  = cattools::tapecho<S>;
            auto           h = std::make_unique<host_type>();
            const auto     s = sc.spec.with_rate_hz(rate);
            std::vector<S> tape(host_type::backing_size(s));
            static_cast<void>(h->prepare(s, catenae::span<S>(tape)));
            std::vector<S> in(x.begin(), x.end());
            std::vector<S> y(2 * x.size());
            for (std::size_t at = 0; at < x.size(); at += k_block) {
                if (at == middle(x.size())) {
                    static_cast<void>(h->set(sc.later.with_rate_hz(rate)));
                }
                const std::size_t k = std::min(k_block, x.size() - at);
                h->process(catenae::span<const S>(in.data() + at, k), catenae::span<S>(y.data() + 2 * at, 2 * k));
            }
            return std::vector<double>(y.begin(), y.end());
        }

    } // namespace


    int compare_tapecho() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x = plucks(rate);
            for (const tapecho_scenario& sc : scenarios()) {
                const auto   reference = taptools(sc, rate, x);
                const double d         = largest_distance(object<double>(sc, rate, x), reference);
                const double f         = largest_distance(object<float>(sc, rate, x), reference);
                const bool   ok        = d <= k_double_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s\n", "tapecho", rate, sc.name, d, f, ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        }
        std::printf("tapecho scenarios=%d largest double=%.3e float=%.3e\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
