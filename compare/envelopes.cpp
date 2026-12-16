/// @file envelopes.cpp
/// @brief The envelope and the amplifier against TapTools' own kernels.
///
/// tap.adsr~: a gate of notes at three amplitudes, with retriggers during the attack and during
/// the release, 48,000 frames in buffers of 64 at 44.1, 48 and 96 kHz, each curve and each
/// sensitivity, the times, the sustain and the threshold changed before blocks 0, 150, 300 and
/// 450, and one set more whose curve changes there too. tap.vca~: noise times a gain that moves
/// through 0 and up to 3, 7,680 frames at the three rates, each circuit with its coupling on and
/// off, the drive and the bias changed before blocks 0, 30, 60 and 90. Each prints the largest
/// distance of the `double` object and of the `float` one from TapTools' `double` kernel, and
/// fails a scenario whose `double` distance passes the bound. A `float` envelope can end a stage
/// a frame apart from TapTools', where its sum of steps reaches the stage's limit a rounding apart,
/// and a frame's step is large at the shortest times; so for the envelope it prints the `float`
/// distance within a frame too, each frame against the nearest of TapTools' frame and its two
/// neighbours.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/adsr.h>
#include <taptools/vca.h>

#include "cattools/adsr.h"
#include "cattools/vca.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        struct tally {
            const char* name;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;
            double      worst_s = -1.0; ///< the float distance within a frame, where it is measured

            void add(double rate, int variant, double d, double f, double shifted = -1.0) {
                const bool ok = d <= k_double_bound;
                if (!ok) {
                    std::printf("%-10s %6.0f %3d %12.3e %12.3e  FAIL\n", name, rate, variant, d, f);
                }
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
                worst_s = std::max(worst_s, shifted);
            }

            int report() const {
                std::printf("%s scenarios=%d largest double=%.3e largest float=%.3e", name, count, worst_d, worst_f);
                if (worst_s >= 0.0) {
                    std::printf(" (within a frame %.3e)", worst_s);
                }
                std::printf("\n");
                return failing;
            }
        };


        /// A CatTools host `Object` over the interleaved `x`, `in_ch` channels in and one out, the
        /// spec `spec_at(change)` before blocks 0, `every`, 2 `every` and 3 `every`. Where the
        /// object takes a control, `x`'s last channel is that control, as TapTools' last inlet.
        template <typename Object, typename SpecAt>
        std::vector<double> cattools_output(double rate, const std::vector<double>& x, std::size_t in_ch,
                                            std::size_t every, SpecAt spec_at) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            std::vector<sample> out(x.size() / in_ch);
            for (std::size_t b = 0; b * k_block < out.size(); ++b) {
                if (b % every == 0 && b / every < 4) {
                    const auto p = spec_at(b / every);
                    if (b == 0) {
                        static_cast<void>(object->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(p.with_rate_hz(rate)));
                    }
                }
                if constexpr (Object::takes_control) {
                    std::array<sample, k_block> audio{};
                    std::array<sample, k_block> control{};
                    for (std::size_t n = 0; n < k_block; ++n) {
                        audio[n]   = in[(b * k_block + n) * in_ch];
                        control[n] = in[(b * k_block + n) * in_ch + in_ch - 1];
                    }
                    object->process(catenae::span<const sample>(audio),
                                    catenae::span<sample>(out.data() + b * k_block, k_block),
                                    catenae::span<const sample>(control));
                }
                else {
                    object->process(catenae::span<const sample>(in.data() + b * k_block * in_ch, k_block * in_ch),
                                    catenae::span<sample>(out.data() + b * k_block, k_block));
                }
            }
            return std::vector<double>(out.begin(), out.end());
        }


        /// The largest distance of each frame of `a` from the nearest of `b`'s frame and its two
        /// neighbours: what is left of a distance once a stage ending a frame early or late is not
        /// counted.
        double distance_within_a_frame(const std::vector<double>& a, const std::vector<double>& b) {
            double d = 0.0;
            for (std::size_t n = 0; n < a.size(); ++n) {
                double e = std::abs(a[n] - b[n]);
                if (n > 0) {
                    e = std::min(e, std::abs(a[n] - b[n - 1]));
                }
                if (n + 1 < a.size()) {
                    e = std::min(e, std::abs(a[n] - b[n + 1]));
                }
                d = std::max(d, e);
            }
            return d;
        }


        // ---- tap.adsr~ ---------------------------------------------------------------------

        constexpr std::size_t k_adsr_frames = 48000;

        /// Notes of 1, 2 and 0.5 with gaps, a retrigger in an attack (a gate that steps up), and
        /// one in a release (a gap shorter than the release).
        std::vector<double> gates(double rate) {
            std::vector<double> g(k_adsr_frames, 0.0);
            const auto          at = [&](double ms) {
                return std::min(k_adsr_frames, static_cast<std::size_t>(ms * 0.001 * rate));
            };
            struct note {
                double on_ms, off_ms, level;
            };
            constexpr std::array<note, 7> notes = {{
                {2.0, 60.0, 1.0},
                {110.0, 125.0, 2.0},
                {128.0, 300.0, 0.5},
                {305.0, 312.0, 0.5}, // during the release before it
                {312.0, 330.0, 2.0}, // steps up during its attack
                {400.0, 640.0, 1.0},
                {700.0, 1000.0, 2.0},
            }};
            for (const note& n : notes) {
                for (std::size_t i = at(n.on_ms); i < at(n.off_ms); ++i) {
                    g[i] = n.level;
                }
            }
            return g;
        }

        struct adsr_change {
            double attack, decay, sustain, release, threshold;
        };

        constexpr std::array<adsr_change, 4> k_adsr_changes = {{
            {8.0, 40.0, -6.0, 60.0, 0.005},
            {2.0, 15.0, -12.0, 25.0, 0.3},
            {30.0, 80.0, 3.0, 120.0, 0.6},
            {1.0, 5.0, -30.0, 200.0, 0.005},
        }};

        int compare_adsr() {
            tally                                         t{"adsr"};
            constexpr std::array<cattools::adsr_curve, 4> curves = {
                cattools::adsr_curve::analog, cattools::adsr_curve::hybrid, cattools::adsr_curve::linear,
                cattools::adsr_curve::exponential};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                const std::vector<double> g = gates(rate);
                for (int v = 0; v < 10; ++v) {
                    const int    which    = v % 5; // 4: the curve moves at each change
                    const double velocity = v < 5 ? 0.0 : 0.7;
                    const auto   curve_at = [&](std::size_t i) {
                        return which < 4 ? curves[static_cast<std::size_t>(which)] : curves[(i + 1) % 4];
                    };
                    const auto spec_at = [&](std::size_t i) {
                        const adsr_change&  c = k_adsr_changes[i];
                        cattools::adsr_spec p{};
                        p.attack    = c.attack;
                        p.decay     = c.decay;
                        p.sustain   = c.sustain;
                        p.release   = c.release;
                        p.threshold = c.threshold;
                        p.velocity  = velocity;
                        p.curve     = curve_at(i);
                        return p;
                    };

                    tap::tools::adsr::generator kernel;
                    kernel.prepare(rate);
                    kernel.set_velocity(velocity);
                    std::vector<double> ref(g.size());
                    for (std::size_t b = 0; b * k_block < g.size(); ++b) {
                        if (b % 150 == 0 && b / 150 < 4) {
                            const adsr_change& c = k_adsr_changes[b / 150];
                            kernel.set_attack_ms(c.attack);
                            kernel.set_decay_ms(c.decay);
                            kernel.set_sustain_db(c.sustain);
                            kernel.set_release_ms(c.release);
                            kernel.set_threshold(c.threshold);
                            kernel.set_mode(static_cast<int>(curve_at(b / 150)));
                        }
                        for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                            ref[n] = kernel.process(g[n]);
                        }
                    }
                    const std::vector<double> f = cattools_output<cattools::adsr<float>>(rate, g, 1, 150, spec_at);
                    t.add(rate, v,
                          largest_distance(cattools_output<cattools::adsr<double>>(rate, g, 1, 150, spec_at), ref),
                          largest_distance(f, ref), distance_within_a_frame(f, ref));
                }
            }
            return t.report();
        }


        // ---- tap.vca~ ----------------------------------------------------------------------

        constexpr std::size_t k_vca_frames = 7680;

        struct vca_change {
            double drive, bias;
        };

        constexpr std::array<vca_change, 4> k_vca_changes = {{
            {2.0, 0.3},
            {6.0, -0.8},
            {0.5, 1.5},
            {12.0, 0.0},
        }};

        int compare_vca() {
            tally                     t{"vca"};
            const std::vector<double> x = noise(k_vca_frames);
            std::vector<double>       in(2 * k_vca_frames);
            for (std::size_t n = 0; n < k_vca_frames; ++n) {
                // A gain from -0.5 to 3 and back, and a stretch of exactly 0.
                const double ph = static_cast<double>(n) / static_cast<double>(k_vca_frames);
                in[2 * n]       = 2.0 * x[n];
                in[2 * n + 1]   = (ph > 0.45 && ph < 0.5) ? 0.0 : 1.25 - 1.75 * std::cos(6.283185307179586 * 3.0 * ph);
            }
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                for (int v = 0; v < 6; ++v) {
                    const auto circuit = static_cast<cattools::vca_circuit>(v % 3);
                    const bool couple  = v < 3;
                    const auto spec_at = [&](std::size_t i) {
                        cattools::vca_spec p{};
                        p.circuit  = circuit;
                        p.drive    = k_vca_changes[i].drive;
                        p.bias     = k_vca_changes[i].bias;
                        p.dc_block = couple;
                        return p;
                    };
                    tap::tools::vca kernel;
                    kernel.set_mode(static_cast<int>(circuit));
                    kernel.set_dc_block(couple);
                    kernel.prepare(rate);
                    std::vector<double> ref(k_vca_frames);
                    for (std::size_t b = 0; b * k_block < k_vca_frames; ++b) {
                        if (b % 30 == 0 && b / 30 < 4) {
                            kernel.set_drive(k_vca_changes[b / 30].drive);
                            kernel.set_bias(k_vca_changes[b / 30].bias);
                        }
                        for (std::size_t n = b * k_block; n < (b + 1) * k_block; ++n) {
                            ref[n] = kernel.process(in[2 * n], in[2 * n + 1]);
                        }
                    }
                    t.add(rate, v,
                          largest_distance(cattools_output<cattools::vca<double>>(rate, in, 2, 30, spec_at), ref),
                          largest_distance(cattools_output<cattools::vca<float>>(rate, in, 2, 30, spec_at), ref));
                }
            }
            return t.report();
        }

    } // namespace


    int compare_envelopes() {
        return compare_adsr() + compare_vca();
    }

} // namespace cattools_compare
