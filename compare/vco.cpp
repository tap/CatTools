/// @file vco.cpp
/// @brief tap.vco~ beside TapTools' kernel: the shapes, the morph, the pitch and its
/// modulations, the FM, the pitch at signal rate, sync and the imperfection.
///
/// CatTools' voice is catenae's oscillator, a 32-bit phase that writes where a frame starts, so it
/// is read a frame later than TapTools'. The pitch is TapTools' in `double`; the shapes are not:
/// the saw, the pulse and the sine stand within the distance a 32-bit phase puts on an edge, which
/// is gated (`k_shape_bound`), and the triangle (exact here, a leaky integral there), sync
/// (corrected on both sides here) and the imperfection (shapers here) are printed and not gated.
//
// Copyright 2026 Timothy Place

#include "cattools/vco.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include "compare.h"
#include "taptools/vco.h"

namespace cattools_compare {

    namespace {

        constexpr std::size_t k_frames = 24000;

        /// The distance a 32-bit phase puts between catenae's saw, pulse and sine and TapTools'
        /// over half a second: the word rounds each frame's increment by up to 2^-33 of a cycle,
        /// so the phase parts by up to 24,000 times that, and an edge's two samples move by that
        /// phase over the increment, 1.2e-3 for a saw at 220 Hz at 48 kHz. The distance grows with
        /// the frames, a tenth of it in the first 2,400; the largest measured is 2.6e-3, under FM.
        constexpr double k_shape_bound = 5e-3;

        namespace tv = tap::tools::vco;

        enum class drive { none, fm, pitch, sync };

        struct scenario {
            const char*        name;
            cattools::vco_spec spec;
            drive              signal;
            bool               gated;
        };


        cattools::vco_spec with_shape(double shape, double width = 50.0) {
            cattools::vco_spec s;
            s.shape = shape;
            s.width = width;
            return s;
        }


        std::vector<scenario> scenarios() {
            std::vector<scenario> out;
            out.push_back({"saw", with_shape(2.0), drive::none, true});
            out.push_back({"pulse 30%", with_shape(3.0, 30.0), drive::none, true});
            out.push_back({"sine", with_shape(0.0), drive::none, true});
            out.push_back({"saw-pulse", with_shape(2.5, 40.0), drive::none, true});
            cattools::vco_spec pitch = with_shape(2.0);
            pitch.detune             = 37.0;
            pitch.bend               = 2.0;
            pitch.track              = 6.0;
            pitch.frequency          = 1320.0;
            out.push_back({"detune bend track", pitch, drive::none, true});
            cattools::vco_spec noisy = with_shape(2.0);
            noisy.drift              = 40.0;
            noisy.jitter             = 10.0;
            noisy.seed               = 9;
            out.push_back({"drift jitter", noisy, drive::none, true});
            cattools::vco_spec vib = with_shape(3.0);
            vib.vibrato            = 50.0;
            vib.vibrato_rate       = 6.0;
            vib.vibrato_delay      = 80.0;
            out.push_back({"vibrato", vib, drive::none, true});
            out.push_back({"fm", with_shape(2.0), drive::fm, true});
            out.push_back({"pitch signal", with_shape(3.0, 25.0), drive::pitch, true});
            out.push_back({"triangle", with_shape(1.0), drive::none, false});
            out.push_back({"sine-triangle", with_shape(0.5), drive::none, false});
            out.push_back({"sync", with_shape(2.0), drive::sync, false});
            cattools::vco_spec rough = with_shape(2.0);
            rough.imperfect          = 0.7;
            rough.seed               = 7;
            out.push_back({"imperfect", rough, drive::none, false});
            return out;
        }


        void set(tv::vco_osc& k, const cattools::vco_spec& s) {
            k.set_seed(s.seed);
            k.set_gain(s.gain);
            k.set_frequency(s.frequency);
            k.set_shape(s.shape);
            k.set_pw(s.width);
            k.set_drift(s.drift);
            k.set_detune(s.detune);
            k.set_imperfect(s.imperfect);
            k.set_jitter(s.jitter);
            k.set_track(s.track);
            k.set_vibrato(s.vibrato);
            k.set_vibrato_rate(s.vibrato_rate);
            k.set_vibrato_delay(s.vibrato_delay);
            k.set_bend(s.bend);
        }


        /// The scenario's signal at frame n: FM in Hz, a pitch as a MIDI note, a sync source.
        double signal_at(drive d, double rate, std::size_t n) {
            const double t = static_cast<double>(n) / rate;
            switch (d) {
            case drive::fm:
                return 700.0 * std::sin(2.0 * 3.14159265358979323846 * 3.0 * t); // through zero at 220 Hz
            case drive::pitch:
                return 57.0 + 12.0 * std::sin(2.0 * 3.14159265358979323846 * 0.7 * t);
            case drive::sync:
                return -1.0 + 2.0 * std::fmod(97.0 * t, 1.0);
            default:
                return 0.0;
            }
        }


        std::vector<double> taptools_output(const scenario& sc, double rate) {
            auto k = std::make_unique<tv::vco_osc>();
            set(*k, sc.spec);
            k->prepare(rate);
            std::vector<double> y(k_frames);
            for (std::size_t n = 0; n < k_frames; ++n) {
                const double s = signal_at(sc.signal, rate, n);
                switch (sc.signal) {
                case drive::fm:
                    y[n] = k->process(s, 0.0);
                    break;
                case drive::pitch:
                    y[n] = k->process_at(440.0 * std::exp2((s - 69.0) / 12.0), 0.0, 0.0);
                    break;
                case drive::sync:
                    y[n] = k->process(0.0, s);
                    break;
                default:
                    y[n] = k->process();
                    break;
                }
            }
            return y;
        }


        template <typename Host>
        std::vector<double> through(const scenario& sc, double rate) {
            using S     = typename Host::value_type;
            auto object = std::make_unique<Host>();
            static_cast<void>(object->prepare(sc.spec.with_rate_hz(rate)));
            std::vector<S> y(k_frames);
            std::vector<S> c(k_frames);
            for (std::size_t n = 0; n < k_frames; ++n) {
                c[n] = static_cast<S>(signal_at(sc.signal, rate, n));
            }
            for (std::size_t at = 0; at < k_frames; at += k_block) {
                const catenae::span<S> out(y.data() + at, k_block);
                if constexpr (Host::takes_control) {
                    object->process(out, catenae::span<const S>(c.data() + at, k_block));
                }
                else {
                    object->process(out);
                }
            }
            return std::vector<double>(y.begin(), y.end());
        }


        template <typename S>
        std::vector<double> cattools_output(const scenario& sc, double rate) {
            switch (sc.signal) {
            case drive::fm:
                return through<cattools::vco<S, 1, cattools::vco_control::fm>>(sc, rate);
            case drive::pitch:
                return through<cattools::vco<S, 1, cattools::vco_control::pitch>>(sc, rate);
            case drive::sync:
                return through<cattools::vco<S, 1, cattools::vco_control::sync>>(sc, rate);
            default:
                return through<cattools::vco<S>>(sc, rate);
            }
        }


        /// The distance with CatTools' output read a frame later.
        double behind(const std::vector<double>& ours, const std::vector<double>& theirs) {
            double d = 0.0;
            for (std::size_t n = 0; n + 1 < ours.size(); ++n) {
                d = std::max(d, std::abs(ours[n + 1] - theirs[n]));
            }
            return d;
        }

    } // namespace


    int compare_vco() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        double loose_d = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            for (const scenario& sc : scenarios()) {
                const auto   reference = taptools_output(sc, rate);
                const double d         = behind(cattools_output<double>(sc, rate), reference);
                const double f         = behind(cattools_output<float>(sc, rate), reference);
                const bool   ok        = !sc.gated || d <= k_shape_bound;
                std::printf("%-10s %6.0f %-18s %12.3e %12.3e%s%s\n", "vco", rate, sc.name, d, f,
                            sc.gated ? "" : "  (printed)", ok ? "" : "  FAIL");
                failing += ok ? 0 : 1;
                ++count;
                if (sc.gated) {
                    worst_d = std::max(worst_d, d);
                    worst_f = std::max(worst_f, f);
                }
                else {
                    loose_d = std::max(loose_d, d);
                }
            }
        }
        std::printf("vco scenarios=%d largest double=%.3e largest float=%.3e (printed only: %.3e)\n", count, worst_d,
                    worst_f, loose_d);
        return failing;
    }

} // namespace cattools_compare
