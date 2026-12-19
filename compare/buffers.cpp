/// @file buffers.cpp
/// @brief tap.stammer~ and tap.scrub~ beside TapTools' kernels: plucked material and a tone through
/// the stutter and the playhead at three rates, each setting moved, a history outlasted, the
/// playhead frozen, and the settings changed on the way.
///
/// The history is a backing the comparison supplies through the host's `prepare()`. TapTools reads
/// a slice through its Hermite read at a fraction of 0, the frame itself for finite input other
/// than -0, so the `double` stutter is gated at the bound every bit-for-bit object is held to, as the
/// `double` playhead is, whose expressions are TapTools'; the `float` ones (dice from the top 24
/// bits of the stream, the playhead's positions in 32.32 fixed point) are printed.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include "cattools/scrub.h"
#include "cattools/stammer.h"
#include "cattools/support/numbers.h"
#include "compare.h"
#include "taptools/scrub.h"
#include "taptools/stammer.h"

namespace cattools_compare {

    namespace {

        constexpr std::size_t k_frames = 48000;

        namespace ts = tap::tools::stammer;

        struct stammer_scenario {
            const char*            name;
            cattools::stammer_spec spec;
            cattools::stammer_spec later; ///< from the middle on
        };


        /// Plucks: a burst of noise falling over 80 ms, every 230 ms, each at its own level.
        std::vector<double> plucks(double rate) {
            const std::vector<double> n = noise(k_frames);
            std::vector<double>       x(k_frames);
            const auto                period = static_cast<std::size_t>(0.23 * rate);
            for (std::size_t i = 0; i < k_frames; ++i) {
                const std::size_t k = i / period;
                const double      t = static_cast<double>(i % period) / rate;
                x[i]                = n[i] * std::exp(-t / 0.08) * (0.6 + 0.4 * static_cast<double>(k % 3) / 2.0);
            }
            return x;
        }


        std::vector<stammer_scenario> stammer_scenarios() {
            std::vector<stammer_scenario> out;
            const cattools::stammer_spec  base{};
            out.push_back({"defaults", base, base});
            cattools::stammer_spec busy = base;
            busy.step                   = 120.0;
            busy.density                = 0.9;
            busy.divisions              = 8;
            busy.repeats                = 16;
            busy.reverse                = 0.5;
            busy.seed                   = 11;
            out.push_back({"busy", busy, busy});
            cattools::stammer_spec reach = base;
            reach.jump                   = 300.0;
            reach.fade                   = 8.0;
            reach.seed                   = 5;
            out.push_back({"jump", reach, reach});
            cattools::stammer_spec blend = base;
            blend.mix                    = 60.0;
            blend.input                  = 0.5;
            blend.fade                   = 0.0;
            out.push_back({"mix input no fade", blend, blend});
            cattools::stammer_spec small = busy;
            small.max_history            = 0.3;
            small.jump                   = 200.0;
            out.push_back({"short history", small, small});
            cattools::stammer_spec moved = busy;
            moved.density                = 0.3;
            moved.mix                    = 40.0;
            moved.input                  = 0.25;
            moved.step                   = 70.0;
            moved.divisions              = 2;
            out.push_back({"moved", busy, moved});
            cattools::stammer_spec reseeded = busy;
            reseeded.seed                   = 99;
            out.push_back({"seed changed", busy, reseeded});
            cattools::stammer_spec still = busy;
            still.density                = 0.0;
            out.push_back({"density 0", still, still});
            return out;
        }


        /// TapTools' setters for what differs between `from` and `to`, smoothing first.
        void set(ts::machine& m, const cattools::stammer_spec& from, const cattools::stammer_spec& to, bool all) {
            if (all || cattools::detail::differs(from.smooth, to.smooth)) {
                m.set_smooth_ms(to.smooth);
            }
            if (all || cattools::detail::differs(from.step, to.step)) {
                m.set_step_ms(to.step);
            }
            if (all || cattools::detail::differs(from.density, to.density)) {
                m.set_density(to.density);
            }
            if (all || from.divisions != to.divisions) {
                m.set_divisions(to.divisions);
            }
            if (all || from.repeats != to.repeats) {
                m.set_repeats(to.repeats);
            }
            if (all || cattools::detail::differs(from.reverse, to.reverse)) {
                m.set_reverse(to.reverse);
            }
            if (all || cattools::detail::differs(from.jump, to.jump)) {
                m.set_jump_ms(to.jump);
            }
            if (all || cattools::detail::differs(from.fade, to.fade)) {
                m.set_fade_ms(to.fade);
            }
            if (all || from.seed != to.seed) {
                m.set_seed(to.seed);
            }
            if (all || cattools::detail::differs(from.input, to.input)) {
                m.set_input_level(to.input);
            }
            if (all || cattools::detail::differs(from.mix, to.mix)) {
                m.set_mix(to.mix);
            }
        }


        std::vector<double> taptools_stammer(const stammer_scenario& sc, double rate, const std::vector<double>& x) {
            auto m = std::make_unique<ts::machine>();
            set(*m, sc.spec, sc.spec, true);
            m->prepare(rate, sc.spec.max_history * 1000.0);
            std::vector<double> y(k_frames);
            for (std::size_t n = 0; n < k_frames; ++n) {
                if (n == k_frames / 2) {
                    set(*m, sc.spec, sc.later, false);
                }
                y[n] = m->process(x[n]);
            }
            return y;
        }


        template <typename S>
        std::vector<double> cattools_stammer(const stammer_scenario& sc, double rate, const std::vector<double>& x) {
            using host_type  = cattools::stammer<S>;
            auto           h = std::make_unique<host_type>();
            const auto     s = sc.spec.with_rate_hz(rate);
            std::vector<S> tape(host_type::backing_size(s));
            static_cast<void>(h->prepare(s, catenae::span<S>(tape)));
            std::vector<S> in(x.begin(), x.end());
            std::vector<S> y(k_frames);
            for (std::size_t at = 0; at < k_frames; at += k_block) {
                if (at == k_frames / 2) {
                    static_cast<void>(h->set(sc.later.with_rate_hz(rate)));
                }
                h->process(catenae::span<const S>(in.data() + at, k_block), catenae::span<S>(y.data() + at, k_block));
            }
            return std::vector<double>(y.begin(), y.end());
        }


        namespace tsc = tap::tools::scrub;

        struct scrub_scenario {
            const char*          name;
            cattools::scrub_spec spec;
            cattools::scrub_spec later; ///< from the middle on
        };


        /// Plucks over a tone, so a transposition has a pitch to move.
        std::vector<double> plucked_tone(double rate) {
            std::vector<double> x = plucks(rate);
            for (std::size_t i = 0; i < x.size(); ++i) {
                x[i] += 0.3 * std::sin(2.0 * 3.14159265358979323846 * 330.0 * static_cast<double>(i) / rate);
            }
            return x;
        }


        std::vector<scrub_scenario> scrub_scenarios() {
            std::vector<scrub_scenario> out;
            out.reserve(16);
            const cattools::scrub_spec base{};
            out.push_back({"defaults", base, base});
            cattools::scrub_spec back = base;
            back.position             = 150.0;
            out.push_back({"position", back, back});
            cattools::scrub_spec up = back;
            up.pitch                = 7.0;
            out.push_back({"pitch +7", up, up});
            cattools::scrub_spec down = base;
            down.pitch                = -12.0;
            down.overlap              = 4;
            down.size                 = 120.0;
            out.push_back({"pitch -12 x4", down, down});
            cattools::scrub_spec spray = back;
            spray.spray                = 30.0;
            spray.seed                 = 3;
            spray.pitch                = 3.0;
            out.push_back({"spray", spray, spray});
            cattools::scrub_spec drifting = base;
            drifting.drift                = 0.5;
            drifting.position             = 40.0;
            out.push_back({"drift", drifting, drifting});
            cattools::scrub_spec backward = base;
            backward.drift                = -0.3; // the playhead falls behind, 0.3 of a frame a frame
            backward.position             = 100.0;
            backward.pitch                = -5.0;
            out.push_back({"drift back", backward, backward});
            cattools::scrub_spec frozen = up;
            frozen.freeze               = true;
            frozen.drift                = 0.7;
            out.push_back({"freeze", up, frozen});
            cattools::scrub_spec chop = back;
            chop.size                 = 20.0;
            chop.overlap              = 1;
            out.push_back({"overlap 1", chop, chop});
            cattools::scrub_spec blend = up;
            blend.mix                  = 50.0;
            blend.level                = 0.7;
            out.push_back({"mix level", blend, blend});
            cattools::scrub_spec moved = up;
            moved.position             = 320.0;
            moved.pitch                = -9.0;
            moved.drift                = 0.25;
            moved.mix                  = 70.0;
            moved.size                 = 45.0;
            out.push_back({"moved", up, moved});
            cattools::scrub_spec small = drifting;
            small.max_history          = 0.5;
            small.drift                = 2.0;
            small.pitch                = 12.0;
            out.push_back({"short history", small, small});
            return out;
        }


        void set(tsc::machine& m, const cattools::scrub_spec& from, const cattools::scrub_spec& to, bool all) {
            if (all || cattools::detail::differs(from.position, to.position)) {
                m.set_position_ms(to.position);
            }
            if (all || cattools::detail::differs(from.pitch, to.pitch)) {
                m.set_pitch(to.pitch);
            }
            if (all || cattools::detail::differs(from.drift, to.drift)) {
                m.set_drift(to.drift);
            }
            if (all || from.freeze != to.freeze) {
                m.set_freeze(to.freeze);
            }
            if (all || cattools::detail::differs(from.size, to.size)) {
                m.set_size_ms(to.size);
            }
            if (all || from.overlap != to.overlap) {
                m.set_overlap(to.overlap);
            }
            if (all || cattools::detail::differs(from.spray, to.spray)) {
                m.set_spray_ms(to.spray);
            }
            if (all || from.seed != to.seed) {
                m.set_seed(to.seed);
            }
            if (all || cattools::detail::differs(from.mix, to.mix)) {
                m.set_mix(to.mix);
            }
            if (all || cattools::detail::differs(from.level, to.level)) {
                m.set_level(to.level);
            }
        }


        std::vector<double> taptools_scrub(const scrub_scenario& sc, double rate, const std::vector<double>& x) {
            auto m = std::make_unique<tsc::machine>();
            // Prepared first, since the position is held to the history; the first values snapped.
            m->prepare(rate, sc.spec.max_history * 1000.0);
            m->set_smooth_ms(0.0);
            set(*m, sc.spec, sc.spec, true);
            m->set_smooth_ms(sc.spec.smooth);
            std::vector<double> y(k_frames);
            for (std::size_t n = 0; n < k_frames; ++n) {
                if (n == k_frames / 2) {
                    set(*m, sc.spec, sc.later, false);
                }
                y[n] = m->process(x[n]);
            }
            return y;
        }


        template <typename S>
        std::vector<double> cattools_scrub(const scrub_scenario& sc, double rate, const std::vector<double>& x) {
            using host_type  = cattools::scrub<S>;
            auto           h = std::make_unique<host_type>();
            const auto     s = sc.spec.with_rate_hz(rate);
            std::vector<S> tape(host_type::backing_size(s));
            static_cast<void>(h->prepare(s, catenae::span<S>(tape)));
            std::vector<S> in(x.begin(), x.end());
            std::vector<S> y(k_frames);
            for (std::size_t at = 0; at < k_frames; at += k_block) {
                if (at == k_frames / 2) {
                    static_cast<void>(h->set(sc.later.with_rate_hz(rate)));
                }
                h->process(catenae::span<const S>(in.data() + at, k_block), catenae::span<S>(y.data() + at, k_block));
            }
            return std::vector<double>(y.begin(), y.end());
        }

    } // namespace


    int compare_buffers() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x = plucks(rate);
            for (const stammer_scenario& sc : stammer_scenarios()) {
                const auto   reference = taptools_stammer(sc, rate, x);
                const double d         = largest_distance(cattools_stammer<double>(sc, rate, x), reference);
                const double f         = largest_distance(cattools_stammer<float>(sc, rate, x), reference);
                const bool   ok        = d <= k_double_bound;
                std::size_t  slices    = 0; // the frames a slice played, where the output is not the input
                for (std::size_t n = 0; n < k_frames; ++n) {
                    slices += cattools::detail::differs(reference[n], x[n]) ? 1u : 0u;
                }
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e  %3.0f%% sliced%s\n", "stammer", rate, sc.name, d, f,
                            100.0 * static_cast<double>(slices) / static_cast<double>(k_frames), ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        }
        std::printf("stammer scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);

        count   = 0;
        worst_d = 0.0;
        worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x = plucked_tone(rate);
            for (const scrub_scenario& sc : scrub_scenarios()) {
                const auto   reference = taptools_scrub(sc, rate, x);
                const double d         = largest_distance(cattools_scrub<double>(sc, rate, x), reference);
                const double f         = largest_distance(cattools_scrub<float>(sc, rate, x), reference);
                const bool   ok        = d <= k_double_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s\n", "scrub", rate, sc.name, d, f, ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        }
        std::printf("scrub scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
