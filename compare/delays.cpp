/// @file delays.cpp
/// @brief tap.delay~ beside TapTools' `delay::line`: plucked noise through a slapback, a short
/// fractional comb, a truncated read, the least time, feedback and mix ramped, and the time a
/// signal, at three rates.
///
/// The line is a backing the comparison supplies through the host's `prepare()`. The object is
/// catenae's feedback delay, whose mix is a fit of the sine law, so its `double` distance is gated
/// at catenae's own bound against TapTools' delay, 1e-11 of the reference's peak; `float` is
/// printed. A new time is glided to, where TapTools ramps it linearly, so the last scenario, the
/// time moved, is printed and not gated.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include "cattools/delay.h"
#include "compare.h"
#include "taptools/delay.h"

namespace cattools_compare {

    namespace {

        namespace td = tap::tools::delay;

        constexpr std::size_t k_seconds = 3;

        /// catenae's bound against TapTools' delay in `double`, of the reference's peak.
        constexpr double k_delay_bound = 1e-11;


        constexpr std::size_t middle(std::size_t frames) {
            return frames / 2 / k_block * k_block;
        }


        enum class time_source : std::uint8_t {
            attribute, ///< the spec's time
            signal,    ///< a time in ms a frame
        };

        struct delay_scenario {
            const char*          name;
            cattools::delay_spec spec;
            cattools::delay_spec later; ///< from the middle on
            bool                 truncated;
            time_source          source;
            bool                 gated;
        };


        /// Plucks: a burst of noise falling over 40 ms, every 230 ms.
        std::vector<double> plucks(double rate) {
            const auto                frames = static_cast<std::size_t>(rate) * k_seconds;
            const std::vector<double> n      = noise(frames);
            std::vector<double>       x(frames);
            const auto                period = static_cast<std::size_t>(0.23 * rate);
            for (std::size_t i = 0; i < frames; ++i) {
                const double t = static_cast<double>(i % period) / rate;
                x[i]           = n[i] * std::exp(-t / 0.04);
            }
            return x;
        }


        /// A time in ms that sweeps 3 to 17 ms at 0.7 Hz.
        std::vector<double> swept(double rate, std::size_t frames) {
            std::vector<double> t(frames);
            for (std::size_t i = 0; i < frames; ++i) {
                t[i] = 10.0 - 7.0 * std::cos(2.0 * 3.14159265358979323846 * 0.7 * static_cast<double>(i) / rate);
            }
            return t;
        }


        cattools::delay_spec spec_of(double time, double feedback, double mix) {
            cattools::delay_spec s;
            s.time_ms    = time;
            s.feedback   = feedback;
            s.mix        = mix;
            s.buffersize = 400.0;
            return s;
        }


        std::vector<delay_scenario> scenarios() {
            using ts = time_source;
            std::vector<delay_scenario> out;
            const auto                  slap  = spec_of(120.0, 0.3, 35.0);
            const auto                  comb  = spec_of(7.31, 0.9, 100.0);
            const auto                  half  = spec_of(7.31, 0.5, 50.0);
            const auto                  least = spec_of(0.0, 0.8, 70.0);
            const auto                  swing = spec_of(10.0, 0.6, 100.0);
            out.push_back({"slapback", slap, slap, false, ts::attribute, true});
            out.push_back({"fractional comb", comb, comb, false, ts::attribute, true});
            out.push_back({"truncated", half, half, true, ts::attribute, true});
            out.push_back({"least time", least, least, false, ts::attribute, true});
            out.push_back({"ramped", slap, spec_of(120.0, 0.95, 80.0), false, ts::attribute, true});
            out.push_back({"time a signal", swing, swing, false, ts::signal, true});
            out.push_back({"time moved", slap, spec_of(180.0, 0.3, 35.0), false, ts::attribute, false});
            return out;
        }


        std::vector<double> taptools(const delay_scenario& sc, double rate, const std::vector<double>& x) {
            auto l = std::make_unique<td::line>();
            l->set_smooth_ms(sc.spec.smooth);
            l->set_time_ms(sc.spec.time_ms);
            l->set_feedback(sc.spec.feedback);
            l->set_mix(sc.spec.mix);
            l->set_interp(sc.truncated ? td::interp_trunc : td::interp_hermite);
            l->prepare(rate, sc.spec.buffersize);
            const std::vector<double> t = swept(rate, x.size());
            std::vector<double>       y(x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                if (n == middle(x.size())) {
                    l->set_time_ms(sc.later.time_ms);
                    l->set_feedback(sc.later.feedback);
                    l->set_mix(sc.later.mix);
                }
                y[n] = sc.source == time_source::signal ? l->process(x[n], t[n]) : l->process(x[n]);
            }
            return y;
        }


        /// The object through its host, `later` set from the middle on.
        template <typename Host>
        std::vector<double> through(const delay_scenario& sc, double rate, const std::vector<double>& x) {
            using S          = typename Host::value_type;
            auto           h = std::make_unique<Host>();
            const auto     s = sc.spec.with_rate_hz(rate);
            std::vector<S> line(Host::backing_size(s));
            static_cast<void>(h->prepare(s, catenae::span<S>(line)));
            const std::vector<double> t = swept(rate, x.size());
            std::vector<S>            in(x.size());
            std::vector<S>            ms(x.size());
            for (std::size_t n = 0; n < x.size(); ++n) {
                in[n] = static_cast<S>(x[n]);
                ms[n] = static_cast<S>(t[n]);
            }
            std::vector<S> y(x.size());
            for (std::size_t at = 0; at < x.size(); at += k_block) {
                if (at == middle(x.size())) {
                    static_cast<void>(h->set(sc.later.with_rate_hz(rate)));
                }
                const std::size_t k = std::min(k_block, x.size() - at);
                if constexpr (Host::takes_control) {
                    h->process(catenae::span<const S>(in.data() + at, k), catenae::span<S>(y.data() + at, k),
                               catenae::span<const S>(ms.data() + at, k));
                }
                else {
                    h->process(catenae::span<const S>(in.data() + at, k), catenae::span<S>(y.data() + at, k));
                }
            }
            return std::vector<double>(y.begin(), y.end());
        }


        template <typename S>
        std::vector<double> object(const delay_scenario& sc, double rate, const std::vector<double>& x) {
            using catenae::delay_read;
            if (sc.source == time_source::signal) {
                return through<cattools::delay<S, 1, delay_read::hermite, true>>(sc, rate, x);
            }
            if (sc.truncated) {
                return through<cattools::delay<S, 1, delay_read::truncated>>(sc, rate, x);
            }
            return through<cattools::delay<S>>(sc, rate, x);
        }


        double peak(const std::vector<double>& y) {
            double p = 0.0;
            for (const double v : y) {
                p = std::max(p, std::abs(v));
            }
            return p;
        }

    } // namespace


    int compare_delays() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x = plucks(rate);
            for (const delay_scenario& sc : scenarios()) {
                const auto   reference = taptools(sc, rate, x);
                const double scale     = peak(reference);
                const double d         = largest_distance(object<double>(sc, rate, x), reference) / scale;
                const double f         = largest_distance(object<float>(sc, rate, x), reference) / scale;
                const bool   ok        = !sc.gated || d <= k_delay_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s%s\n", "delay", rate, sc.name, d, f,
                            sc.gated ? "" : "  (printed)", ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                if (sc.gated) {
                    worst_d = std::max(worst_d, d);
                    worst_f = std::max(worst_f, f);
                }
            }
        }
        std::printf("delays scenarios=%d largest gated double=%.3e float=%.3e, of the peak\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
