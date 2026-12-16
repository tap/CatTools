/// @file tr808.cpp
/// @brief The TR-808 voices against TapTools' own kernels, sample for sample.
///
/// Each scenario runs one voice and the kernel it replaces for 96,000 frames in buffers of 64, at
/// 44.1, 48 and 96 kHz: triggers as edges of the input signal (one held high for 200 frames,
/// one at a lower accent) and as messages before a buffer, and three changes of the panel before
/// blocks 300, 700 and 1,100. A change is set before a buffer in both. What a voice takes only at
/// its start, its model, its size and its seed, is not changed on the way: TapTools silences the
/// voice on a new model or size and reseeds at once, and CatTools keeps the voice ringing and
/// reseeds at the next reset (the headers say so). It prints, for each scenario, the largest
/// distance of the `double` voice and of the `float` one from TapTools' `double` kernel, and fails
/// a scenario whose `double` distance passes the bound.
//
// Copyright 2026 Timothy Place

#include "cattools/tr808.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/tr808_clap.h>
#include <taptools/tr808_cowbell.h>
#include <taptools/tr808_cymbal.h>
#include <taptools/tr808_hat.h>
#include <taptools/tr808_kick.h>
#include <taptools/tr808_rim.h>
#include <taptools/tr808_snare.h>
#include <taptools/tr808_tom.h>

#include "compare.h"

namespace cattools_compare {
    namespace {

        namespace ct = cattools::tr808;
        namespace tt = tap::tools::tr808;

        constexpr std::size_t k_frames    = 96000;
        constexpr double      k_threshold = 1e-3; // the voices' edge


        /// A trigger: at `frame`, on input `which`, by the signal or by a message.
        struct event {
            std::size_t frame;
            std::size_t which;
            double      accent;
            bool        message;
            std::size_t held; // frames the signal stays high
        };

        /// The blocks before which the panel changes, the first being the start.
        constexpr std::array<std::size_t, 4> k_change_blocks = {0, 300, 700, 1100};


        /// The events of a voice with `inputs` triggers; a hi-hat's alternate, closed first, and
        /// a closed hit lands on a sounding open hat twice.
        std::vector<event> events(std::size_t inputs) {
            if (inputs == 2) {
                return {
                    {0, 0, 1.0, false, 1},     {3000, 1, 1.0, false, 1},  {5000, 0, 1.0, false, 1},
                    {20000, 1, 0.3, false, 1}, {20480, 0, 1.0, true, 0},  {30000, 1, 1.0, false, 200},
                    {44800, 1, 1.0, true, 0},  {46000, 0, 0.6, false, 1}, {60000, 1, 1.0, false, 1},
                    {76800, 0, 1.0, true, 0},  {76800, 1, 0.8, true, 0},  {90000, 0, 1.0, false, 1},
                };
            }
            return {
                {0, 0, 1.0, false, 1},     {3000, 0, 1.0, false, 1},    {20000, 0, 0.3, false, 1},
                {20480, 0, 1.0, true, 0},  {30000, 0, 1.0, false, 200}, {50000, 0, 0.7, false, 1},
                {60000, 0, 1.0, false, 1}, {76800, 0, 0.9, true, 0},
            };
        }


        /// The input signal of `inputs` interleaved channels that carries the signal's events.
        std::vector<double> trigger_signal(std::size_t inputs) {
            std::vector<double> in(k_frames * inputs, 0.0);
            for (const event& e : events(inputs)) {
                for (std::size_t n = 0; !e.message && n < e.held; ++n) {
                    in[(e.frame + n) * inputs + e.which] = e.accent;
                }
            }
            return in;
        }


        // Each voice: TapTools' kernel, CatTools' stage and spec, how a spec is put on the kernel
        // (`first` at the start, where what is taken only then is set too), and how it fires.

        struct kick_voice {
            using kernel = tt::kick;
            using spec   = ct::kick_spec;
            template <typename S>
            using stage = ct::kick<S>;
            static void apply(kernel& k, const spec& s, bool) {
                k.set_decay(s.decay);
                k.set_tone(s.tone);
                k.set_level(s.level);
                k.set_tuning(s.tuning);
                k.set_pulse_ms(s.pulse);
                k.set_sigh(s.sigh);
                k.set_attack(s.attack);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct snare_voice {
            using kernel = tt::snare;
            using spec   = ct::snare_spec;
            template <typename S>
            using stage = ct::snare<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_seed(s.seed);
                }
                k.set_tone(s.tone);
                k.set_snappy(s.snappy);
                k.set_level(s.level);
                k.set_tuning(s.tuning);
                k.set_drive(s.drive);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct tom_voice {
            using kernel = tt::tom;
            using spec   = ct::tom_spec;
            template <typename S>
            using stage = ct::tom<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_size(static_cast<int>(s.size));
                    k.set_model(static_cast<int>(s.model));
                    k.set_seed(s.seed);
                }
                k.set_tuning(s.tuning);
                k.set_level(s.level);
                k.set_drive(s.drive);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct rim_voice {
            using kernel = tt::rim;
            using spec   = ct::rim_spec;
            template <typename S>
            using stage = ct::rim<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_model(static_cast<int>(s.model));
                }
                k.set_level(s.level);
                k.set_drive(s.drive);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct clap_voice {
            using kernel = tt::clap;
            using spec   = ct::clap_spec;
            template <typename S>
            using stage = ct::clap<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_model(static_cast<int>(s.model));
                    k.set_seed(s.seed);
                }
                k.set_level(s.level);
                k.set_tail(s.tail);
                k.set_drive(s.drive);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct cowbell_voice {
            using kernel = tt::cowbell;
            using spec   = ct::cowbell_spec;
            template <typename S>
            using stage = ct::cowbell<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_seed(s.seed);
                }
                k.set_level(s.level);
                k.set_tuning(s.tuning);
                k.set_tolerance(s.tolerance);
                k.set_drive(s.drive);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };

        struct hat_voice {
            using kernel = tt::hat;
            using spec   = ct::hat_spec;
            template <typename S>
            using stage = ct::hat<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_seed(s.seed);
                }
                k.set_decay(s.decay);
                k.set_closed_level(s.closed_level);
                k.set_open_level(s.open_level);
                k.set_tuning(s.tuning);
                k.set_tolerance(s.tolerance);
            }
            static void fire(kernel& k, std::size_t which, double a) {
                if (which == ct::hat_closed) {
                    k.trigger_closed(a);
                }
                else {
                    k.trigger_open(a);
                }
            }
        };

        struct cymbal_voice {
            using kernel = tt::cymbal;
            using spec   = ct::cymbal_spec;
            template <typename S>
            using stage = ct::cymbal<S>;
            static void apply(kernel& k, const spec& s, bool first) {
                if (first) {
                    k.set_seed(s.seed);
                }
                k.set_tone(s.tone);
                k.set_decay(s.decay);
                k.set_level(s.level);
                k.set_tuning(s.tuning);
                k.set_tolerance(s.tolerance);
            }
            static void fire(kernel& k, std::size_t, double a) {
                k.trigger(a);
            }
        };


        /// TapTools' kernel through the scenario.
        template <typename V>
        std::vector<double> taptools_output(double rate, const std::array<typename V::spec, 4>& specs,
                                            std::size_t inputs) {
            auto k = std::make_unique<typename V::kernel>();
            k->prepare(rate);
            const std::vector<double> in = trigger_signal(inputs);
            const std::vector<event>  ev = events(inputs);
            std::vector<double>       prev(inputs, 0.0);
            std::vector<double>       y(k_frames);
            for (std::size_t b = 0; b * k_block < k_frames; ++b) {
                for (std::size_t c = 0; c < k_change_blocks.size(); ++c) {
                    if (k_change_blocks[c] == b) {
                        V::apply(*k, specs[c], c == 0);
                    }
                }
                for (const event& e : ev) {
                    if (e.message && e.frame == b * k_block) {
                        V::fire(*k, e.which, e.accent);
                    }
                }
                for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                    for (std::size_t c = 0; c < inputs; ++c) {
                        const double x = in[n * inputs + c];
                        if (x > k_threshold && prev[c] <= k_threshold) {
                            V::fire(*k, c, x);
                        }
                        prev[c] = x;
                    }
                    y[n] = k->process();
                }
            }
            return y;
        }


        /// CatTools' voice of S through the scenario.
        template <typename V, typename S>
        std::vector<double> cattools_output(double rate, const std::array<typename V::spec, 4>& specs,
                                            std::size_t inputs) {
            auto                      v   = std::make_unique<ct::voice<typename V::template stage<S>>>();
            const std::vector<double> sig = trigger_signal(inputs);
            const std::vector<S>      in(sig.begin(), sig.end());
            const std::vector<event>  ev = events(inputs);
            std::vector<S>            out(k_frames);
            for (std::size_t b = 0; b * k_block < k_frames; ++b) {
                for (std::size_t c = 0; c < k_change_blocks.size(); ++c) {
                    if (k_change_blocks[c] == b) {
                        const bool ok = c == 0 ? static_cast<bool>(v->prepare(specs[c].with_rate_hz(rate)))
                                               : static_cast<bool>(v->set(specs[c].with_rate_hz(rate)));
                        if (!ok) {
                            std::printf("refused\n");
                        }
                    }
                }
                for (const event& e : ev) {
                    if (e.message && e.frame == b * k_block) {
                        v->trigger(e.accent, e.which);
                    }
                }
                v->process(catenae::span<const S>(in.data() + b * k_block * inputs, k_block * inputs),
                           catenae::span<S>(out.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }


        struct tally {
            int    failing = 0;
            int    count   = 0;
            double worst_d = 0.0;
            double worst_f = 0.0;
        };


        template <typename V>
        void scenario(tally& t, const char* name, const std::array<typename V::spec, 4>& specs,
                      std::size_t inputs = 1) {
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                const std::vector<double> ref = taptools_output<V>(rate, specs, inputs);
                const double              d   = largest_distance(cattools_output<V, double>(rate, specs, inputs), ref);
                const double              f   = largest_distance(cattools_output<V, float>(rate, specs, inputs), ref);
                double                    pk  = 0.0;
                for (const double x : ref) {
                    pk = std::max(pk, std::abs(x));
                }
                const bool ok = d <= k_double_bound && pk > 0.01;
                std::printf("%-10s %6.0f %12.3e %12.3e %8.3f%s\n", name, rate, d, f, pk, ok ? "" : "  FAIL");
                t.failing += ok ? 0 : 1;
                ++t.count;
                t.worst_d = std::max(t.worst_d, d);
                t.worst_f = std::max(t.worst_f, f);
            }
        }


        /// A spec and three changes of it.
        template <typename Spec, typename Change>
        std::array<Spec, 4> changing(const Spec& first, Change change) {
            std::array<Spec, 4> s{first, first, first, first};
            for (std::size_t n = 1; n < 4; ++n) {
                change(s[n], n);
            }
            return s;
        }

    } // namespace


    int compare_tr808() {
        tally t;
        std::printf("%-10s %6s %12s %12s %8s\n", "voice", "rate", "double", "float", "peak");

        scenario<kick_voice>(t, "kick", changing(ct::kick_spec{}, [](ct::kick_spec& s, std::size_t n) {
                                 const double v[] = {0.0, 0.9, 0.1, 1.0};
                                 s.decay          = v[n];
                                 s.tone           = 1.0 - v[n];
                                 s.tuning         = 0.5 + v[n];
                                 s.pulse          = 0.2 + 4.0 * v[n];
                                 s.sigh           = v[n];
                                 s.attack         = 1.0 - 0.5 * v[n];
                                 s.level          = 0.5 + 0.5 * v[n];
                             }));
        scenario<snare_voice>(t, "snare", changing(ct::snare_spec{}, [](ct::snare_spec& s, std::size_t n) {
                                  const double v[] = {0.0, 0.9, 0.2, 0.6};
                                  s.tone           = v[n];
                                  s.snappy         = 1.0 - v[n];
                                  s.tuning         = 0.7 + v[n];
                                  s.drive          = 2.0 * v[n];
                                  s.level          = 0.4 + 0.6 * v[n];
                              }));
        for (int size = 0; size < 3; ++size) {
            for (int model = 0; model < 2; ++model) {
                ct::tom_spec first{};
                first.size              = static_cast<ct::tom_size>(size);
                first.model             = static_cast<ct::tom_model>(model);
                first.seed              = 11;
                const char* names[3][2] = {
                    {"tom low", "conga low"}, {"tom mid", "conga mid"}, {"tom high", "conga high"}};
                scenario<tom_voice>(t, names[size][model], changing(first, [](ct::tom_spec& s, std::size_t n) {
                                        const double v[] = {0.0, 0.9, 0.1, 0.6};
                                        s.tuning         = v[n];
                                        s.drive          = 2.0 * v[n];
                                        s.level          = 0.4 + 0.6 * v[n];
                                    }));
            }
        }
        for (int model = 0; model < 2; ++model) {
            ct::rim_spec first{};
            first.model = static_cast<ct::rim_model>(model);
            scenario<rim_voice>(t, model == 0 ? "rimshot" : "claves",
                                changing(first, [](ct::rim_spec& s, std::size_t n) {
                                    const double v[] = {0.0, -1.0, 3.0, 0.5};
                                    s.drive          = v[n];
                                    s.level          = 1.0 - 0.2 * static_cast<double>(n);
                                }));
        }
        for (int model = 0; model < 2; ++model) {
            ct::clap_spec first{};
            first.model = static_cast<ct::clap_model>(model);
            first.seed  = 5;
            scenario<clap_voice>(t, model == 0 ? "clap" : "maracas",
                                 changing(first, [](ct::clap_spec& s, std::size_t n) {
                                     const double v[] = {0.0, 0.9, 0.1, 0.6};
                                     s.tail           = 2.0 * v[n];
                                     s.drive          = 3.0 * v[n];
                                     s.level          = 0.4 + 0.6 * v[n];
                                 }));
        }
        ct::cowbell_spec bell{};
        bell.seed = 7;
        scenario<cowbell_voice>(t, "cowbell", changing(bell, [](ct::cowbell_spec& s, std::size_t n) {
                                    const double v[] = {0.0, 0.9, 0.1, 0.6};
                                    s.tuning         = 0.6 + v[n];
                                    s.tolerance      = v[n];
                                    s.drive          = 2.0 * v[n];
                                    s.level          = 0.4 + 0.6 * v[n];
                                }));
        ct::hat_spec hat{};
        hat.seed = 3;
        scenario<hat_voice>(t, "hat",
                            changing(hat,
                                     [](ct::hat_spec& s, std::size_t n) {
                                         const double v[] = {0.0, 0.9, 0.1, 0.6};
                                         s.decay          = v[n];
                                         s.tuning         = 0.6 + v[n];
                                         s.tolerance      = v[n];
                                         s.closed_level   = 1.0 - 0.5 * v[n];
                                         s.open_level     = 0.4 + 0.6 * v[n];
                                     }),
                            2);
        ct::cymbal_spec cymbal{};
        cymbal.seed = 9;
        scenario<cymbal_voice>(t, "cymbal", changing(cymbal, [](ct::cymbal_spec& s, std::size_t n) {
                                   const double v[] = {0.0, 0.9, 0.1, 0.6};
                                   s.tone           = v[n];
                                   s.decay          = 1.0 - v[n];
                                   s.tuning         = 0.6 + v[n];
                                   s.tolerance      = v[n];
                                   s.level          = 0.4 + 0.6 * v[n];
                               }));

        std::printf("tr808 scenarios=%d largest double=%.3e largest float=%.3e\n", t.count, t.worst_d, t.worst_f);
        return t.failing;
    }

} // namespace cattools_compare
