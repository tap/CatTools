/// @file spectral.cpp
/// @brief tap.nr~, tap.spectra~ and tap.vocoder~ against TapTools' own kernels.
///
/// Each scenario runs one object and the kernel it replaces over the same input, 16,384 frames in
/// blocks of 64, with three changes of parameters on the way, set before a buffer in both. The
/// noise reduction and the remap run on noise at 256, 1,024 and 4,096 frames a segment; the
/// vocoder on noise as its modulator and a saw as its carrier at 44.1, 48 and 96 kHz, with and
/// without sibilance and at two mixes, its response, gain and seed changed on the way; a change of
/// its Q, which redesigns the band-passes under their memories, is run too and printed, not gated:
/// catenae's sections hold transposed direct form II's memory and TapTools' direct form I's, so
/// what rings on after the change differs while the filters are the same. It prints, for each object,
/// the largest distance of the `double` object and of the `float` one from TapTools' `double`
/// kernel, and fails a scenario whose `double` distance passes the bound: the transforms and the
/// band-passes are catenae's, so a `double` object stands from TapTools' by a few roundings.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/nr.h>
#include <taptools/spectra.h>
#include <taptools/vocoder.h>

#include "cattools/nr.h"
#include "cattools/spectra.h"
#include "cattools/vocoder.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr std::size_t k_frames = 16384;


        struct tally {
            const char* name;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;

            void add(double d, double f) {
                const bool ok = d <= k_double_bound;
                if (!ok) {
                    std::printf("%-8s scenario %d %12.3e %12.3e  FAIL\n", name, count, d, f);
                }
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }

            int report() const {
                std::printf("%s scenarios=%d largest double=%.3e largest float=%.3e\n", name, count, worst_d, worst_f);
                return failing;
            }
        };


        /// A CatTools host `Object` over `x` (interleaved, `In` samples a frame), the spec
        /// `spec_at(change)` before blocks 0, 64, 128 and 192.
        template <typename Object, std::size_t In = 1, typename SpecAt>
        std::vector<double> cattools_output(double rate, const std::vector<double>& x, SpecAt spec_at) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            const std::size_t   frames = x.size() / In;
            std::vector<sample> out(frames);
            for (std::size_t b = 0; b * k_block < frames; ++b) {
                if (b % 64 == 0 && b / 64 < 4) {
                    const auto p = spec_at(b / 64);
                    if (b == 0) {
                        static_cast<void>(object->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(p.with_rate_hz(rate)));
                    }
                }
                object->process(catenae::span<const sample>(in.data() + b * k_block * In, k_block * In),
                                catenae::span<sample>(out.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }


        constexpr std::array<cattools::nr_spec, 4> k_nr_changes = {{
            {0.002, 2.0},
            {0.02, 0.5},
            {0.0, 2.0},
            {0.01, 16.0},
        }};

        constexpr std::array<double, 4> k_remaps = {{1.0, 0.5, 1.7, 3.2}};


        /// TapTools' spectral kernel `Kernel` over `x`, `set(kernel, change)` before blocks 0,
        /// 64, 128 and 192.
        template <typename Kernel, typename Set>
        std::vector<double> taptools_spectral(int size, const std::vector<double>& x, Set set) {
            auto kernel = std::make_unique<Kernel>();
            kernel->configure(size);
            std::vector<double> y(x.size());
            for (std::size_t b = 0; b * k_block < x.size(); ++b) {
                if (b % 64 == 0 && b / 64 < 4) {
                    set(*kernel, b / 64);
                }
                kernel->process(x.data() + b * k_block, y.data() + b * k_block, static_cast<long>(k_block));
            }
            return y;
        }


        template <std::size_t N>
        void compare_spectral_at(const std::vector<double>& x, tally& nr, tally& spectra) {
            const auto nr_at = [](std::size_t i) { return k_nr_changes[i]; };
            const auto nr_ref =
                taptools_spectral<tap::tools::nr::reducer>(static_cast<int>(N), x, [](auto& k, std::size_t i) {
                    k.set_threshold(k_nr_changes[i].threshold);
                    k.set_slope(k_nr_changes[i].slope);
                });
            nr.add(largest_distance(cattools_output<cattools::nr<double, N>>(48000.0, x, nr_at), nr_ref),
                   largest_distance(cattools_output<cattools::nr<float, N>>(48000.0, x, nr_at), nr_ref));

            const auto remap_at  = [](std::size_t i) { return cattools::spectra_spec{k_remaps[i]}; };
            const auto remap_ref = taptools_spectral<tap::tools::spectra::remapper>(
                static_cast<int>(N), x, [](auto& k, std::size_t i) { k.set_remap(k_remaps[i]); });
            spectra.add(
                largest_distance(cattools_output<cattools::spectra<double, N>>(48000.0, x, remap_at), remap_ref),
                largest_distance(cattools_output<cattools::spectra<float, N>>(48000.0, x, remap_at), remap_ref));
        }


        struct vocoder_change {
            double        q, response, gain;
            std::uint32_t seed;
        };

        constexpr std::array<vocoder_change, 4> k_vocoder_changes = {{
            {12.0, 8.0, 4.0, 7},
            {12.0, 30.0, 8.0, 7},
            {12.0, 2.0, 2.0, 99},
            {12.0, 20.0, 1.0, 99},
        }};


        int compare_vocoder(const std::vector<double>& modulator) {
            tally               t{"vocoder"};
            std::vector<double> carrier(modulator.size());
            for (std::size_t n = 0; n < carrier.size(); ++n) {
                carrier[n] = 0.4 * (2.0 * std::fmod(static_cast<double>(n) * 110.0 / 48000.0, 1.0) - 1.0);
            }
            std::vector<double> both(2 * modulator.size());
            for (std::size_t n = 0; n < modulator.size(); ++n) {
                both[2 * n]     = modulator[n];
                both[2 * n + 1] = carrier[n];
            }
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                for (const double sibilance : {0.0, 0.5}) {
                    for (const double mix : {100.0, 40.0}) {
                        const auto spec_at = [&](std::size_t i) {
                            const vocoder_change& c = k_vocoder_changes[i];
                            return cattools::vocoder_spec{c.q, c.response, c.gain, sibilance, mix, c.seed};
                        };
                        auto kernel = std::make_unique<tap::tools::vocoder::bank>();
                        kernel->prepare(rate);
                        kernel->set_sibilance(sibilance);
                        kernel->set_mix(mix);
                        std::vector<double> ref(modulator.size());
                        std::uint32_t       seed = 1;
                        for (std::size_t n = 0; n < modulator.size(); ++n) {
                            if (n % (64 * k_block) == 0 && n / (64 * k_block) < 4) {
                                const vocoder_change& c = k_vocoder_changes[n / (64 * k_block)];
                                kernel->set_q(c.q);
                                kernel->set_response_ms(c.response);
                                kernel->set_gain(c.gain);
                                if (c.seed != seed) { // CatTools restarts the noise when the seed is new
                                    kernel->set_seed(c.seed);
                                    seed = c.seed;
                                }
                            }
                            ref[n] = kernel->process(modulator[n], carrier[n]);
                        }
                        t.add(largest_distance(cattools_output<cattools::vocoder<double>, 2>(rate, both, spec_at), ref),
                              largest_distance(cattools_output<cattools::vocoder<float>, 2>(rate, both, spec_at), ref));
                    }
                }
            }
            // A change of Q: the same scenario at 48 kHz, Q from 12 to 40 at block 64.
            {
                const auto spec_at = [](std::size_t i) {
                    return cattools::vocoder_spec{i == 0 ? 12.0 : 40.0, 8.0, 4.0, 0.0, 100.0, 7};
                };
                auto kernel = std::make_unique<tap::tools::vocoder::bank>();
                kernel->prepare(48000.0);
                kernel->set_q(12.0);
                kernel->set_response_ms(8.0);
                kernel->set_gain(4.0);
                kernel->set_seed(7);
                std::vector<double> ref(modulator.size());
                for (std::size_t n = 0; n < modulator.size(); ++n) {
                    if (n == 64 * k_block) {
                        kernel->set_q(40.0);
                    }
                    ref[n] = kernel->process(modulator[n], carrier[n]);
                }
                const double d =
                    largest_distance(cattools_output<cattools::vocoder<double>, 2>(48000.0, both, spec_at), ref);
                std::printf("vocoder a change of Q (not gated): double=%.3e\n", d);
            }
            return t.report();
        }

    } // namespace


    int compare_spectral() {
        const std::vector<double> x = noise(k_frames);
        tally                     nr{"nr"};
        tally                     spectra{"spectra"};
        compare_spectral_at<256>(x, nr, spectra);
        compare_spectral_at<1024>(x, nr, spectra);
        compare_spectral_at<4096>(x, nr, spectra);
        return nr.report() + spectra.report() + compare_vocoder(x);
    }

} // namespace cattools_compare
