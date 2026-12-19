/// @file step_seq.cpp
/// @brief tap.808.seq~ and tap.303.seq~ against TapTools' own rows.
///
/// Each row clocked by four phases, 96,000 frames at 48 kHz in buffers of 64: a phasor of 0.5 s, the
/// same running backward, the same jumping by 0.37 every 5,000 frames, and a line from -1 rising
/// 2.3 cycles a second, which the rows wrap; each with swing 0, 2/3 and 1 and a length of 16 or 12.
/// Before block 0 a pattern drawn from the noise is set and a second stored in slot 1; before block
/// 100 a step is edited; before block 300 slot 1 is recalled at the cycle, the step or now, by turns;
/// before block 600 the swing moves and the pulse (to 3 ms) or the transpose (by 5) is set; muted
/// from block 900 to 1000. The `double` rows are compared with TapTools' clocked by the same phase,
/// the `float` ones with TapTools' clocked by the phase rounded to `float`, so the distance printed
/// is the arithmetic's; each prints its largest, and a scenario fails where the `double` distance
/// passes the bound.
//
// Copyright 2026 Timothy Place

#include "cattools/step_seq.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/step_seq.h>

#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr double      k_rate   = 48000.0;
        constexpr std::size_t k_frames = 96000;
        constexpr std::size_t k_blocks = k_frames / k_block;

        std::vector<double> phase_of(int kind) {
            std::vector<double> p(k_frames);
            for (std::size_t n = 0; n < k_frames; ++n) {
                const double t = static_cast<double>(n) / k_rate;
                switch (kind) {
                case 0:
                    p[n] = t / 0.5 - std::floor(t / 0.5);
                    break;
                case 1:
                    p[n] = 1.0 - (t / 0.5 - std::floor(t / 0.5));
                    break;
                case 2: {
                    const double q = t / 0.5 + 0.37 * static_cast<double>(n / 5000);
                    p[n]           = q - std::floor(q);
                    break;
                }
                default:
                    p[n] = -1.0 + 2.3 * t;
                    break;
                }
            }
            return p;
        }

        cattools::seq_apply apply_of(int i) {
            return i % 3 == 0   ? cattools::seq_apply::cycle
                   : i % 3 == 1 ? cattools::seq_apply::step
                                : cattools::seq_apply::now;
        }

        int quantize_of(cattools::seq_apply a) {
            return a == cattools::seq_apply::cycle  ? tap::tools::seq::quantize_cycle
                   : a == cattools::seq_apply::step ? tap::tools::seq::quantize_step
                                                    : tap::tools::seq::quantize_now;
        }

        struct tally {
            const char* name;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;
            double      worst_s = 0.0; ///< the float distance within a frame
            std::size_t moved   = 0;   ///< float frames apart from TapTools'
            std::size_t frames  = 0;   ///< frames compared

            /// The float object's distance and its distance within a frame, each sample against
            /// the nearest of TapTools' at its frame and the two beside it, `stride` a frame.
            void add_float(const std::vector<double>& a, const std::vector<double>& b, std::size_t stride) {
                for (std::size_t n = 0; n < a.size(); ++n) {
                    double near = std::abs(a[n] - b[n]);
                    if (n >= stride) {
                        near = std::min(near, std::abs(a[n] - b[n - stride]));
                    }
                    if (n + stride < b.size()) {
                        near = std::min(near, std::abs(a[n] - b[n + stride]));
                    }
                    worst_s = std::max(worst_s, near);
                    moved += a[n] != b[n] ? 1 : 0;
                }
                frames += a.size();
                worst_f = std::max(worst_f, largest_distance(a, b));
            }

            void add(int variant, double d, double f) {
                const bool ok = d <= k_double_bound;
                if (!ok) {
                    std::printf("%-10s %3d %12.3e %12.3e  FAIL\n", name, variant, d, f);
                }
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }

            int report() const {
                std::printf("%s scenarios=%d largest double=%.3e largest float=%.3e (within a frame %.3e, "
                            "%zu of %zu samples apart)\n",
                            name, count, worst_d, worst_f, worst_s, moved, frames);
                return failing;
            }
        };


        // ---- tap.808.seq~ ------------------------------------------------------------------

        /// The trigger row's spec at each event of scenario `v`.
        struct trigger_script {
            cattools::trigger_row_spec                      a, b;
            cattools::seq_slots<cattools::trigger_row_spec> slots;
        };

        trigger_script trigger_patterns(int v) {
            const std::vector<double> r = noise(256);
            trigger_script            s{};
            s.a.length = v % 2 == 0 ? 16 : 12;
            s.b.length = v % 2 == 0 ? 12 : 16;
            for (std::size_t i = 0; i < 64; ++i) {
                const double x        = r[(i + static_cast<std::size_t>(v)) % 256];
                const double y        = r[(i * 3 + 7) % 256];
                s.a.steps[i].velocity = x > 0.0 ? (x > 0.3 ? 0.5 : 0.01) : 0.0;
                s.b.steps[i].velocity = y > -0.1 ? 0.2 + y : 0.0;
            }
            s.a.swing = (v / 2) % 3 == 0 ? 0.0 : (v / 2) % 3 == 1 ? 2.0 / 3.0 : 1.0;
            s.b.swing = s.a.swing;
            s.slots.store(1, s.b);
            return s;
        }

        std::vector<double> trigger_reference(int v, const std::vector<double>& phase) {
            const trigger_script s   = trigger_patterns(v);
            auto                 k   = std::make_unique<tap::tools::seq::trigger_row>();
            auto&                c   = k->clock();
            const auto           put = [&](const cattools::trigger_row_spec& from) {
                c.data().set_length(from.length);
                for (std::size_t i = 0; i < 64; ++i) {
                    c.data().steps[i].velocity = from.steps[i].velocity;
                }
            };
            put(s.b);
            c.store(1);
            put(s.a);
            c.set_swing(s.a.swing);
            k->prepare(k_rate);
            std::vector<double> y(k_frames);
            bool                mute = false;
            for (std::size_t b = 0; b < k_blocks; ++b) {
                if (b == 100) {
                    c.data().steps[3].velocity = 0.75;
                }
                else if (b == 300) {
                    c.set_quantize(quantize_of(apply_of(v)));
                    c.recall(1);
                }
                else if (b == 600) {
                    c.set_swing(0.25);
                    k->set_pulse_ms(3.0);
                }
                mute = b >= 900 && b < 1000;
                for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                    const double o = k->process(phase[n]);
                    y[n]           = mute ? 0.0 : o;
                }
            }
            return y;
        }

        template <typename S>
        std::vector<double> trigger_object(int v, const std::vector<double>& phase) {
            trigger_script             s    = trigger_patterns(v);
            cattools::trigger_row_spec spec = s.a;
            auto                       row  = std::make_unique<cattools::trigger_row<S>>();
            const std::vector<S>       in(phase.begin(), phase.end());
            std::vector<S>             out(k_frames);
            for (std::size_t b = 0; b < k_blocks; ++b) {
                if (b == 0) {
                    static_cast<void>(row->prepare(spec.with_rate_hz(k_rate)));
                }
                else if (b == 100) {
                    spec.steps[3].velocity = 0.75;
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 300) {
                    spec = s.slots.recall(1, spec, apply_of(v));
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 600) {
                    spec.swing = 0.25;
                    spec.pulse = 3.0;
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 900 || b == 1000) {
                    spec.mute = b == 900;
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                row->process(catenae::span<const S>(in.data() + b * k_block, k_block),
                             catenae::span<S>(out.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }


        // ---- tap.303.seq~ ------------------------------------------------------------------

        struct note_script {
            cattools::note_row_spec                      a, b;
            cattools::seq_slots<cattools::note_row_spec> slots;
        };

        note_script note_patterns(int v) {
            const std::vector<double> r = noise(256);
            note_script               s{};
            s.a.length = v % 2 == 0 ? 16 : 12;
            s.b.length = v % 2 == 0 ? 12 : 16;
            for (std::size_t i = 0; i < 64; ++i) {
                const double x = r[(i + static_cast<std::size_t>(v)) % 256];
                const double y = r[(i * 5 + 11) % 256];
                s.a.steps[i]   = {36.0 + std::floor(24.0 * (x + 0.5)), x > -0.3, x > 0.25, std::abs(x) < 0.2};
                s.b.steps[i]   = {40.0 + std::floor(12.0 * (y + 0.5)), y > -0.2, y < -0.1, y > 0.1};
            }
            s.a.swing = (v / 2) % 3 == 0 ? 0.0 : (v / 2) % 3 == 1 ? 2.0 / 3.0 : 1.0;
            s.b.swing = s.a.swing;
            s.slots.store(1, s.b);
            return s;
        }

        void put(tap::tools::seq::pattern& p, const cattools::note_row_spec& s) {
            p.set_length(s.length);
            for (std::size_t i = 0; i < 64; ++i) {
                p.steps[i].pitch  = s.steps[i].pitch;
                p.steps[i].gate   = s.steps[i].gate;
                p.steps[i].accent = s.steps[i].accent;
                p.steps[i].slide  = s.steps[i].slide;
            }
        }

        std::vector<double> note_reference(int v, const std::vector<double>& phase) {
            const note_script s = note_patterns(v);
            auto              k = std::make_unique<tap::tools::seq::note_row>();
            auto&             c = k->clock();
            put(c.data(), s.b);
            c.store(1);
            put(c.data(), s.a);
            c.set_swing(s.a.swing);
            k->prepare(k_rate);
            std::vector<double> y(2 * k_frames);
            for (std::size_t b = 0; b < k_blocks; ++b) {
                if (b == 100) {
                    c.data().steps[3].pitch  = 50.0;
                    c.data().steps[3].gate   = true;
                    c.data().steps[3].accent = true;
                    c.data().steps[3].slide  = false;
                }
                else if (b == 300) {
                    c.set_quantize(quantize_of(apply_of(v)));
                    c.recall(1);
                }
                else if (b == 600) {
                    c.set_swing(0.25);
                    k->set_transpose(5.0);
                }
                const bool mute = b >= 900 && b < 1000;
                for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                    const auto o = k->process(phase[n]);
                    y[2 * n]     = o.pitch;
                    y[2 * n + 1] = mute ? 0.0 : o.gate;
                }
            }
            return y;
        }

        template <typename S>
        std::vector<double> note_object(int v, const std::vector<double>& phase) {
            note_script             s    = note_patterns(v);
            cattools::note_row_spec spec = s.a;
            auto                    row  = std::make_unique<cattools::note_row<S>>();
            const std::vector<S>    in(phase.begin(), phase.end());
            std::vector<S>          out(2 * k_frames);
            for (std::size_t b = 0; b < k_blocks; ++b) {
                if (b == 0) {
                    static_cast<void>(row->prepare(spec.with_rate_hz(k_rate)));
                }
                else if (b == 100) {
                    spec.steps[3] = {50.0, true, true, false};
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 300) {
                    spec = s.slots.recall(1, spec, apply_of(v));
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 600) {
                    spec.swing     = 0.25;
                    spec.transpose = 5.0;
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                else if (b == 900 || b == 1000) {
                    spec.mute = b == 900;
                    static_cast<void>(row->set(spec.with_rate_hz(k_rate)));
                }
                row->process(catenae::span<const S>(in.data() + b * k_block, k_block),
                             catenae::span<S>(out.data() + 2 * b * k_block, 2 * k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }

    } // namespace


    int compare_step_seq() {
        tally trig{"808.seq"};
        tally note{"303.seq"};
        for (int kind = 0; kind < 4; ++kind) {
            const std::vector<double> phase = phase_of(kind);
            std::vector<double>       rounded(phase.size());
            for (std::size_t n = 0; n < phase.size(); ++n) {
                rounded[n] = static_cast<double>(static_cast<float>(phase[n]));
            }
            for (int v = 0; v < 6; ++v) {
                const int  id = 6 * kind + v;
                const auto tf = trigger_object<float>(v, phase);
                const auto tr = trigger_reference(v, rounded);
                const auto nf = note_object<float>(v, phase);
                const auto nr = note_reference(v, rounded);
                trig.add_float(tf, tr, 1);
                note.add_float(nf, nr, 2);
                trig.add(id, largest_distance(trigger_object<double>(v, phase), trigger_reference(v, phase)),
                         largest_distance(tf, tr));
                note.add(id, largest_distance(note_object<double>(v, phase), note_reference(v, phase)),
                         largest_distance(nf, nr));
            }
        }
        return trig.report() + note.report();
    }

} // namespace cattools_compare
