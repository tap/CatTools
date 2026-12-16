/// @file autowah.cpp
/// @brief The envelope filter against TapTools' own kernel.
///
/// tap.autowah~: plucked notes, a sawtooth decaying under noise, 24,000 frames in buffers of 64 at
/// 44.1, 48 and 96 kHz, in nine voicings (the pedal's home, the band-pass node on a half-wave
/// rectifier, the driven circuit, a sweep down, the sensitivity off, a key that is not the audio,
/// a mix and a gain, the resonance near its top while driven, and the bass voicing), the
/// sensitivity, the times, the bias, the range and the resonance changed before blocks 0, 90, 180
/// and 270, at once in both (smoothing 0): TapTools ramps a parameter in its units and CatTools
/// ramps the numbers, so a ramp is the battery's, not this. It prints the largest distance of the
/// `double` object and of the `float` one from TapTools' `double` kernel, the output and the
/// sweep each, and fails a scenario whose `double` distance passes the bound.
//
// Copyright 2026 Timothy Place

#include "cattools/autowah.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <taptools/autowah.h>

#include "compare.h"

namespace cattools_compare {
    namespace {

        constexpr std::size_t k_frames = 24000;
        constexpr std::size_t k_every  = 90;

        /// A sawtooth's notes, each decaying, over noise a hundredth as loud; the key, where it is
        /// not the audio, is a second set of notes on other beats.
        std::vector<double> plucks(double rate, double period_ms, double offset_ms) {
            std::vector<double>             x(k_frames);
            const std::vector<double>       n      = noise(k_frames);
            constexpr std::array<double, 4> hz     = {{110.0, 146.83, 82.41, 196.0}};
            const double                    period = period_ms * 0.001 * rate;
            for (std::size_t i = 0; i < k_frames; ++i) {
                const double t    = static_cast<double>(i) - offset_ms * 0.001 * rate;
                const double into = t < 0.0 ? -1.0 : std::fmod(t, period);
                const auto   note = t < 0.0 ? 0 : static_cast<std::size_t>(t / period) % hz.size();
                const double ph   = std::fmod(into * hz[note] / rate, 1.0);
                const double amp  = into < 0.0 ? 0.0 : 0.8 * std::exp(-into / (0.12 * rate));
                x[i]              = amp * (2.0 * ph - 1.0) + 0.01 * n[i];
            }
            return x;
        }

        /// The voicing `variant` with its change `change` of four.
        cattools::autowah_spec spec_at(int variant, std::size_t change) {
            cattools::autowah_spec p{};
            p.smooth = 0.0;
            switch (variant) {
            case 1:
                p.response  = cattools::autowah_response::bandpass;
                p.rectifier = cattools::autowah_rectifier::halfwave;
                break;
            case 2:
                p.drive = 9.0;
                break;
            case 3:
                p.bias  = 2000.0;
                p.range = -3.0;
                break;
            case 4:
                p.sensitivity = -60.0;
                p.bias        = 800.0;
                p.resonance   = 0.7;
                break;
            case 6:
                p.mix  = 50.0;
                p.gain = -6.0;
                break;
            case 7:
                p.drive     = 6.0;
                p.resonance = 0.93;
                break;
            case 8:
                p        = cattools::autowah_factory[1];
                p.smooth = 0.0;
                break;
            default:
                break;
            }
            const double c = static_cast<double>(change);
            p.sensitivity  = p.sensitivity <= -60.0 ? -60.0 : p.sensitivity + 6.0 * c - 6.0;
            p.attack *= 1.0 + 2.0 * c;
            p.decay *= 1.0 + 0.5 * c;
            p.bias *= 1.0 + 0.25 * c;
            p.range -= 0.4 * c;
            p.resonance = std::min(p.resonance + 0.02 * c, 1.0);
            return p;
        }

        /// TapTools' kernel at the spec, each parameter set at once.
        void set(tap::tools::autowah::wah_filter& w, const cattools::autowah_spec& p) {
            namespace aw = tap::tools::autowah;
            w.set_sensitivity(p.sensitivity);
            w.set_attack(p.attack);
            w.set_decay(p.decay);
            w.set_bias(p.bias);
            w.set_range(p.range);
            w.set_resonance(p.resonance);
            w.set_drive(p.drive);
            w.set_gain(p.gain);
            w.set_mix(p.mix);
            w.set_mode(p.response == cattools::autowah_response::bandpass ? aw::mode_bandpass : aw::mode_lowpass);
            w.set_rectifier(p.rectifier == cattools::autowah_rectifier::halfwave ? aw::rect_halfwave
                                                                                 : aw::rect_fullwave);
        }

        /// The output and the sweep, interleaved, of a CatTools host over the audio and the key.
        template <typename S>
        std::vector<double> cattools_output(double rate, int variant, const std::vector<double>& x,
                                            const std::vector<double>& key) {
            auto           object = std::make_unique<cattools::autowah<S, 1, true, true>>();
            std::vector<S> in(2 * k_frames);
            for (std::size_t i = 0; i < k_frames; ++i) {
                in[2 * i]     = static_cast<S>(x[i]);
                in[2 * i + 1] = static_cast<S>(key[i]);
            }
            std::vector<S> out(2 * k_frames);
            for (std::size_t b = 0; b * k_block < k_frames; ++b) {
                if (b % k_every == 0 && b / k_every < 4) {
                    const auto p = spec_at(variant, b / k_every);
                    if (b == 0) {
                        static_cast<void>(object->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(p.with_rate_hz(rate)));
                    }
                }
                object->process(catenae::span<const S>(in.data() + 2 * b * k_block, 2 * k_block),
                                catenae::span<S>(out.data() + 2 * b * k_block, 2 * k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }

    } // namespace


    int compare_autowah() {
        int    failing = 0;
        int    count   = 0;
        double worst_d = 0.0;
        double worst_f = 0.0;
        for (const double rate : {44100.0, 48000.0, 96000.0}) {
            const std::vector<double> x     = plucks(rate, 400.0, 0.0);
            const std::vector<double> other = plucks(rate, 300.0, 150.0);
            for (int variant = 0; variant < 9; ++variant) {
                const std::vector<double>& key = variant == 5 ? other : x;

                auto                kernel = std::make_unique<tap::tools::autowah::wah_filter>();
                std::vector<double> reference(2 * k_frames);
                kernel->set_smooth_ms(0.0);
                for (std::size_t n = 0; n < k_frames; ++n) {
                    const std::size_t b = n / k_block;
                    if (n % k_block == 0 && b % k_every == 0 && b / k_every < 4) {
                        set(*kernel, spec_at(variant, b / k_every));
                        if (b == 0) {
                            kernel->prepare(rate);
                        }
                    }
                    reference[2 * n]     = kernel->process(x[n], key[n]);
                    reference[2 * n + 1] = kernel->envelope();
                }

                const double d  = largest_distance(cattools_output<double>(rate, variant, x, key), reference);
                const double f  = largest_distance(cattools_output<float>(rate, variant, x, key), reference);
                const bool   ok = d <= k_double_bound;
                if (!ok) {
                    std::printf("%-10s %6.0f %3d %12.3e %12.3e  FAIL\n", "autowah", rate, variant, d, f);
                }
                failing += ok ? 0 : 1;
                ++count;
                worst_d = std::max(worst_d, d);
                worst_f = std::max(worst_f, f);
            }
        }
        std::printf("autowah scenarios=%d largest double=%.3e largest float=%.3e\n", count, worst_d, worst_f);
        return failing;
    }

} // namespace cattools_compare
