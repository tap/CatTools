/// @file tapes.cpp
/// @brief tap.airport~ and tap.reel~ beside TapTools' `airport::loop_bank` and `airport::loop`:
/// plucked noise recorded onto loops of unequal lengths at three rates, then the tape held and
/// played, each lane shaded and placed, and the settings changed on the way.
///
/// The tape is a backing the comparison supplies through the host's `prepare()`. TapTools reads a
/// lane's frame through its Hermite read at a fraction of 0, the frame itself for finite tape other
/// than -0, so the `double` loops are gated at the bound every bit-for-bit object is held to; the
/// `float` ones, whose shading's coefficient ramps linearly, are printed. Each frame's two outputs,
/// left and right, are compared.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include "cattools/airport.h"
#include "cattools/support/numbers.h"
#include "compare.h"
#include "taptools/airport.h"

namespace cattools_compare {

    namespace {

        namespace ta = tap::tools::airport;

        constexpr std::size_t k_seconds = 4;


        /// Where the later spec takes over: the block that starts nearest the middle, so TapTools'
        /// setters and the host's `set()` land on one frame.
        constexpr std::size_t middle(std::size_t frames) {
            return frames / 2 / k_block * k_block;
        }

        struct airport_scenario {
            const char*            name;
            cattools::airport_spec spec;
            cattools::airport_spec later; ///< from the middle on
        };


        /// Plucks: a burst of noise falling over 60 ms, every 170 ms, each at its own level.
        std::vector<double> plucks(double rate) {
            const auto                frames = static_cast<std::size_t>(rate) * k_seconds;
            const std::vector<double> n      = noise(frames);
            std::vector<double>       x(frames);
            const auto                period = static_cast<std::size_t>(0.17 * rate);
            for (std::size_t i = 0; i < frames; ++i) {
                const std::size_t k = i / period;
                const double      t = static_cast<double>(i % period) / rate;
                x[i]                = n[i] * std::exp(-t / 0.06) * (0.5 + 0.5 * static_cast<double>(k % 4) / 3.0);
            }
            return x;
        }


        std::vector<airport_scenario> airport_scenarios() {
            std::vector<airport_scenario> out;
            out.reserve(10);
            cattools::airport_spec one{};
            one.lane[0]                 = {0.5, 1.0, 0.0, 20000.0, true};
            cattools::airport_spec held = one;
            held.lane[0].record         = false;
            out.push_back({"one loop", one, held});

            cattools::airport_spec three{};
            three.loops                = 3;
            three.lane[0]              = {0.5, 0.9, -1.0, 20000.0, true};
            three.lane[1]              = {0.61, 0.7, 0.3, 20000.0, true};
            three.lane[2]              = {0.73, -0.5, 1.0, 20000.0, true};
            cattools::airport_spec off = three;
            for (auto& l : off.lane) {
                l.record = false;
            }
            out.push_back({"three loops", three, off});

            cattools::airport_spec dark     = three;
            dark.lane[0].darken             = 800.0;
            dark.lane[1].darken             = 3000.0;
            dark.lane[2].darken             = 120.0;
            cattools::airport_spec dark_off = dark;
            for (auto& l : dark_off.lane) {
                l.record = false;
            }
            out.push_back({"darkened", dark, dark_off});

            cattools::airport_spec moved = off;
            moved.lane[0].level          = 0.3;
            moved.lane[1].pan            = -0.7;
            moved.lane[2].darken         = 1500.0;
            moved.lane[1].length         = 0.55;
            moved.lane[2].length         = 0.9;
            out.push_back({"moved", three, moved});

            cattools::airport_spec bright = dark_off;
            for (auto& l : bright.lane) {
                l.darken = 20000.0;
            }
            bright.lane[0].pan = 0.5;
            out.push_back({"darken off", dark, bright});

            cattools::airport_spec eight{};
            eight.loops = 8;
            for (std::size_t j = 0; j < 8; ++j) {
                const double f = static_cast<double>(j);
                eight.lane[j]  = {0.5 + 0.083 * f, 1.0 - 0.1 * f, -1.0 + 0.27 * f, 20000.0 - 2400.0 * f, true};
            }
            cattools::airport_spec fewer = eight;
            fewer.loops                  = 2;
            for (auto& l : fewer.lane) {
                l.record = false;
            }
            out.push_back({"eight then two", eight, fewer});

            cattools::airport_spec small     = three;
            small.max_loop                   = 0.6;
            small.lane[2].length             = 2.0; // past the tape: its frames
            cattools::airport_spec small_off = small;
            for (auto& l : small_off.lane) {
                l.record = false;
            }
            out.push_back({"short tape", small, small_off});

            cattools::airport_spec sudden = dark;
            sudden.smooth                 = 0.0;
            cattools::airport_spec jumped = moved;
            jumped.smooth                 = 0.0;
            out.push_back({"smooth 0", sudden, jumped});
            return out;
        }


        /// TapTools' setters for what differs between `from` and `to`, smoothing first.
        void set(ta::loop_bank& b, const cattools::airport_spec& from, const cattools::airport_spec& to, bool all) {
            if (all || cattools::detail::differs(from.smooth, to.smooth)) {
                b.set_smooth_ms(to.smooth);
            }
            if (all || from.loops != to.loops) {
                b.set_loops(to.loops);
            }
            for (int j = 0; j < 8; ++j) {
                const cattools::tape_lane& f = from.lane[static_cast<std::size_t>(j)];
                const cattools::tape_lane& t = to.lane[static_cast<std::size_t>(j)];
                if (all || cattools::detail::differs(f.length, t.length)) {
                    b.set_length_seconds(j, t.length);
                }
                if (all || cattools::detail::differs(f.level, t.level)) {
                    b.set_level(j, t.level);
                }
                if (all || cattools::detail::differs(f.pan, t.pan)) {
                    b.set_pan(j, t.pan);
                }
                if (all || cattools::detail::differs(f.darken, t.darken)) {
                    b.set_darken_hz(j, t.darken);
                }
                if (all || f.record != t.record) {
                    b.record(j, t.record);
                }
            }
        }


        std::vector<double> taptools_airport(const airport_scenario& sc, double rate, const std::vector<double>& x) {
            auto b = std::make_unique<ta::loop_bank>();
            set(*b, sc.spec, sc.spec, true);
            b->prepare(rate, sc.spec.max_loop);
            std::vector<double> y(2 * x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                if (n == middle(x.size())) {
                    set(*b, sc.spec, sc.later, false);
                }
                b->process(x[n], y[2 * n], y[2 * n + 1]);
            }
            return y;
        }


        /// The stage of `Spec` through its host, `later` set from the middle on.
        template <typename Host, typename Spec>
        std::vector<double> through(const Spec& spec, const Spec& later, double rate, const std::vector<double>& x) {
            using S          = typename Host::value_type;
            auto           h = std::make_unique<Host>();
            const auto     s = spec.with_rate_hz(rate);
            std::vector<S> tape(Host::backing_size(s));
            static_cast<void>(h->prepare(s, catenae::span<S>(tape)));
            std::vector<S> in(x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                in[n] = static_cast<S>(x[n]);
            }
            std::vector<S> y(2 * x.size());
            for (std::size_t at = 0; at < x.size(); at += k_block) {
                if (at == middle(x.size())) {
                    static_cast<void>(h->set(later.with_rate_hz(rate)));
                }
                const std::size_t k = std::min(k_block, x.size() - at);
                h->process(catenae::span<const S>(in.data() + at, k), catenae::span<S>(y.data() + 2 * at, 2 * k));
            }
            return std::vector<double>(y.begin(), y.end());
        }


        struct reel_scenario {
            const char*         name;
            cattools::reel_spec spec;
            cattools::reel_spec later; ///< from the middle on
        };


        std::vector<reel_scenario> reel_scenarios() {
            std::vector<reel_scenario> out;
            cattools::reel_spec        base{};
            base.lane                = {0.7, 0.8, 0.4, 2000.0, true};
            cattools::reel_spec held = base;
            held.lane.record         = false;
            out.push_back({"records then holds", base, held});
            cattools::reel_spec moved = held;
            moved.lane.length         = 0.45; // the least: half a second
            moved.lane.pan            = -1.0;
            moved.lane.darken         = 20000.0;
            out.push_back({"spliced and moved", base, moved});
            return out;
        }


        void set(ta::loop& l, const cattools::reel_spec& from, const cattools::reel_spec& to, bool all) {
            if (all || cattools::detail::differs(from.smooth, to.smooth)) {
                l.set_smooth_ms(to.smooth);
            }
            if (all || cattools::detail::differs(from.lane.length, to.lane.length)) {
                l.set_length_seconds(to.lane.length);
            }
            if (all || cattools::detail::differs(from.lane.level, to.lane.level)) {
                l.set_level(to.lane.level);
            }
            if (all || cattools::detail::differs(from.lane.pan, to.lane.pan)) {
                l.set_pan(to.lane.pan);
            }
            if (all || cattools::detail::differs(from.lane.darken, to.lane.darken)) {
                l.set_darken_hz(to.lane.darken);
            }
            if (all || from.lane.record != to.lane.record) {
                l.record(to.lane.record);
            }
        }


        std::vector<double> taptools_reel(const reel_scenario& sc, double rate, const std::vector<double>& x) {
            auto l = std::make_unique<ta::loop>();
            set(*l, sc.spec, sc.spec, true);
            l->prepare(rate, sc.spec.max_loop);
            std::vector<double> y(2 * x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                if (n == middle(x.size())) {
                    set(*l, sc.spec, sc.later, false);
                }
                l->process(x[n], y[2 * n], y[2 * n + 1]);
            }
            return y;
        }

    } // namespace


    int compare_tapes() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x = plucks(rate);
            for (const airport_scenario& sc : airport_scenarios()) {
                const auto   reference = taptools_airport(sc, rate, x);
                const double d =
                    largest_distance(through<cattools::airport<double>>(sc.spec, sc.later, rate, x), reference);
                const double f =
                    largest_distance(through<cattools::airport<float>>(sc.spec, sc.later, rate, x), reference);
                const bool ok = d <= k_double_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s\n", "airport", rate, sc.name, d, f, ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
            for (const reel_scenario& sc : reel_scenarios()) {
                const auto   reference = taptools_reel(sc, rate, x);
                const double d =
                    largest_distance(through<cattools::reel<double>>(sc.spec, sc.later, rate, x), reference);
                const double f =
                    largest_distance(through<cattools::reel<float>>(sc.spec, sc.later, rate, x), reference);
                const bool ok = d <= k_double_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s\n", "reel", rate, sc.name, d, f, ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        }
        std::printf("tapes scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
