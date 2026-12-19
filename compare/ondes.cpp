/// @file ondes.cpp
/// @brief The Ondes Martenot's objects against TapTools' own kernels.
///
/// tap.touche~: noise scaled by the key, 9,600 frames in buffers of 64 at 44.1, 48 and 96 kHz, its
/// position set before blocks 0, 30, 60, 90 and 120 (through the silent zone, the floor, the band
/// and full press) with the smoothing at 20 ms, each column; and the position as a signal, a slow
/// sine over the travel. The key's ramp is TapTools' law, so it is compared ramping. tap.triode~:
/// noise at full scale, 9,600 frames at the three rates, each tube at each operating point, the
/// drive set to 0.5, 4, 20 and 1 V before blocks 0, 40, 80 and 120, and one set more with the
/// corners moved. tap.ondes~: a ribbon gliding from 12 to 40 semitones under a vibrato, 9,600 frames
/// at the three rates, in nine voicings (the defaults, each other factor, the key before the
/// triodes, the polarity turned, the power stage, a shallow depth with a slower detector, the key
/// a signal, and the ribbon the attribute's, held), the key, the drive and the level set before
/// blocks 0, 40, 80 and 120 with the smoothing at 20 ms, ramping as TapTools' do; the ribbon is
/// catenae's control in octaves, given to the host as a MIDI note, so the voice's `double` distance
/// is gated at its own bound. tap.metallique~ and tap.palme~: noise at 0.8, 9,600
/// frames at the three rates, in six voicings each (the defaults, half mixed, linear transducer, a
/// high body, a long bright one and a slow one; the palme harmonic, dark, in tune, at its lowest and
/// at its highest), the drive, asymmetry, saturation, mix and level set before blocks 0, 40, 80 and
/// 120, the body retuned before block 80. Each prints the
/// largest distance of the `double` object and of the `float` one from TapTools' `double` kernel,
/// and fails a scenario whose `double` distance passes the bound.
//
// Copyright 2026 Timothy Place

#include "cattools/ondes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <type_traits>
#include <vector>

#include <taptools/diffuseur.h>
#include <taptools/ondes.h>
#include <taptools/touche.h>

#include "cattools/diffuseur.h"
#include "cattools/touche.h"
#include "cattools/triode.h"
#include "compare.h"

namespace cattools_compare {
    namespace {

        struct tally {
            const char* name;
            double      bound   = k_double_bound;
            int         failing = 0;
            int         count   = 0;
            double      worst_d = 0.0;
            double      worst_f = 0.0;

            void add(double rate, int variant, double d, double f) {
                const bool ok = d <= bound;
                if (!ok) {
                    std::printf("%-10s %6.0f %3d %12.3e %12.3e  FAIL\n", name, rate, variant, d, f);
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


        // ---- tap.touche~ -------------------------------------------------------------------

        constexpr std::size_t           k_touche_frames = 9600;
        constexpr std::array<double, 5> k_positions     = {{0.2, 0.4527, 0.75, 1.0, 0.6}};

        /// A CatTools key over `in`, `in_ch` samples a frame, its spec `spec_at(change)` before blocks
        /// 0, 30, 60, 90 and 120.
        template <typename Object, typename SpecAt>
        std::vector<double> touche_output(double rate, const std::vector<double>& x, std::size_t in_ch, SpecAt spec_at,
                                          const std::vector<double>& position = {}) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            std::vector<sample> p(position.begin(), position.end());
            std::vector<sample> out(x.size() / in_ch);
            for (std::size_t b = 0; b * k_block < out.size(); ++b) {
                if (b % 30 == 0) {
                    const auto p = spec_at(b / 30);
                    if (b == 0) {
                        static_cast<void>(object->prepare(p.with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(p.with_rate_hz(rate)));
                    }
                }
                const catenae::span<const sample> from(in.data() + b * k_block * in_ch, k_block * in_ch);
                const catenae::span<sample>       to(out.data() + b * k_block, k_block);
                if constexpr (Object::takes_control) {
                    object->process(from, to, catenae::span<const sample>(p.data() + b * k_block, k_block));
                }
                else {
                    object->process(from, to);
                }
            }
            return std::vector<double>(out.begin(), out.end());
        }

        int compare_touche() {
            tally t{"touche"};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                const std::vector<double> x = noise(k_touche_frames);
                for (int variant = 0; variant < 3; ++variant) {
                    const auto mode = variant == 1 ? cattools::touche_mode::force : cattools::touche_mode::displacement;
                    const auto spec_at = [&](std::size_t change) {
                        cattools::touche_spec s{};
                        s.mode     = mode;
                        s.position = k_positions[change % k_positions.size()];
                        return s;
                    };
                    tap::tools::touche::key kernel;
                    kernel.set_mode(variant == 1 ? tap::tools::touche::mode_force
                                                 : tap::tools::touche::mode_displacement);
                    std::vector<double> reference(k_touche_frames);

                    if (variant < 2) {
                        for (std::size_t n = 0; n < k_touche_frames; ++n) {
                            const std::size_t b = n / k_block;
                            if (n % k_block == 0 && b % 30 == 0) {
                                kernel.set_position(spec_at(b / 30).position);
                                if (b == 0) {
                                    kernel.prepare(rate);
                                }
                            }
                            reference[n] = kernel.process(x[n]);
                        }
                        const double d =
                            largest_distance(touche_output<cattools::touche<double>>(rate, x, 1, spec_at), reference);
                        const double f =
                            largest_distance(touche_output<cattools::touche<float>>(rate, x, 1, spec_at), reference);
                        t.add(rate, variant, d, f);
                    }
                    else {
                        // The position a signal: a sine from below the floor to past full press.
                        std::vector<double> position(k_touche_frames);
                        kernel.prepare(rate);
                        for (std::size_t n = 0; n < k_touche_frames; ++n) {
                            position[n] =
                                0.55
                                + 0.55 * std::sin(2.0 * 3.14159265358979323846 * 3.0 * static_cast<double>(n) / rate);
                            reference[n] = kernel.process(x[n], position[n]);
                        }
                        const auto   at = [](std::size_t) { return cattools::touche_spec{}; };
                        const double d  = largest_distance(
                            touche_output<cattools::touche<double, 1, true>>(rate, x, 1, at, position), reference);
                        const double f = largest_distance(
                            touche_output<cattools::touche<float, 1, true>>(rate, x, 1, at, position), reference);
                        t.add(rate, variant, d, f);
                    }
                }
            }
            return t.report();
        }


        // ---- tap.triode~ -------------------------------------------------------------------

        constexpr std::size_t           k_tube_frames = 9600;
        constexpr std::array<double, 4> k_drives      = {{0.5, 4.0, 20.0, 1.0}};

        int compare_triode() {
            tally t{"triode"};
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                std::vector<double> x = noise(k_tube_frames);
                for (double& v : x) {
                    v *= 2.0;
                }
                for (int variant = 0; variant < 10; ++variant) {
                    const int  tube    = variant < 9 ? variant / 3 : 1;
                    const int  point   = variant < 9 ? variant % 3 : 1;
                    const bool corners = variant == 9;
                    const auto spec_at = [&](std::size_t change) {
                        cattools::triode_spec s{};
                        s.tube  = static_cast<cattools::triode_tube>(tube);
                        s.point = static_cast<cattools::triode_point>(point);
                        s.drive = k_drives[change % k_drives.size()];
                        if (corners) {
                            s.highpass = 0.0;
                            s.lowpass  = 3000.0;
                        }
                        return s;
                    };

                    namespace on = tap::tools::ondes;
                    on::triode kernel;
                    kernel.prepare(rate);
                    kernel.set_tube(tube);
                    kernel.set_operating_point(point == 0   ? on::k_op_demod
                                               : point == 1 ? on::k_op_preamp
                                                            : on::k_op_power);
                    if (corners) {
                        kernel.set_corners(0.0, 3000.0);
                    }
                    std::vector<double> reference(k_tube_frames);
                    for (std::size_t n = 0; n < k_tube_frames; ++n) {
                        const std::size_t b = n / k_block;
                        if (n % k_block == 0 && b % 40 == 0) {
                            kernel.set_drive(spec_at(b / 40).drive);
                        }
                        reference[n] = kernel.process(x[n]);
                    }

                    const auto run = [&](auto object) {
                        using sample = typename std::remove_reference_t<decltype(*object)>::value_type;
                        std::vector<sample> in(x.begin(), x.end());
                        std::vector<sample> out(k_tube_frames);
                        for (std::size_t b = 0; b * k_block < k_tube_frames; ++b) {
                            if (b % 40 == 0) {
                                if (b == 0) {
                                    static_cast<void>(object->prepare(spec_at(0).with_rate_hz(rate)));
                                }
                                else {
                                    static_cast<void>(object->set(spec_at(b / 40).with_rate_hz(rate)));
                                }
                            }
                            object->process(catenae::span<const sample>(in.data() + b * k_block, k_block),
                                            catenae::span<sample>(out.data() + b * k_block, k_block));
                        }
                        return std::vector<double>(out.begin(), out.end());
                    };
                    const double d = largest_distance(run(std::make_unique<cattools::triode<double>>()), reference);
                    const double f = largest_distance(run(std::make_unique<cattools::triode<float>>()), reference);
                    t.add(rate, variant, d, f);
                }
            }
            return t.report();
        }


        // ---- tap.ondes~ --------------------------------------------------------------------

        constexpr std::size_t k_voice_frames = 9600;

        /// The voicing `variant` with its change `change` of four.
        /// The bound on the voice's `double` distance, its ribbon a control in octaves.
        constexpr double k_ribbon_bound = 1e-9;


        cattools::ondes_spec voice_at(int variant, std::size_t change) {
            cattools::ondes_spec s{};
            switch (variant) {
            case 1:
                s.oversample = 1;
                break;
            case 2:
                s.oversample = 2;
                break;
            case 3:
                s.oversample = 8;
                break;
            case 4:
                s.key_place = cattools::ondes_key_place::before;
                break;
            case 5:
                s.polarity = -1;
                break;
            case 6:
                s.power = true;
                break;
            case 7:
                s.depth  = 0.6;
                s.detect = 1.0;
                break;
            default:
                break;
            }
            constexpr std::array<double, 4> keys   = {{1.0, 0.62, 0.8, 0.5}};
            constexpr std::array<double, 4> drives = {{1.0, 2.5, 0.4, 1.5}};
            constexpr std::array<double, 4> levels = {{0.25, 0.4, 0.1, 0.3}};
            s.key                                  = keys[change % 4];
            s.drive                                = drives[change % 4];
            s.level                                = levels[change % 4];
            return s;
        }

        void voice_set(tap::tools::ondes::voice& v, const cattools::ondes_spec& s) {
            v.set_key(s.key);
            v.set_depth(s.depth);
            v.set_detect_ms(s.detect);
            v.set_drive(s.drive);
            v.set_key_placement(s.key_place == cattools::ondes_key_place::before ? tap::tools::ondes::key_before
                                                                                 : tap::tools::ondes::key_after);
            v.set_polarity(s.polarity);
            v.set_power_stage(s.power);
            v.set_level(s.level);
        }

        int compare_voice() {
            // The ribbon is a control in octaves about Nyquist: the host's MIDI note to octaves and
            // the voice's way back to semitones are roundings TapTools' semitones do not make.
            tally            t{"ondes", k_ribbon_bound};
            constexpr double pi = 3.14159265358979323846;
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                std::vector<double> ribbon(k_voice_frames);
                std::vector<double> key(k_voice_frames);
                for (std::size_t n = 0; n < k_voice_frames; ++n) {
                    const double u = static_cast<double>(n) / static_cast<double>(k_voice_frames);
                    ribbon[n]      = 12.0 + 28.0 * u + 0.3 * std::sin(2.0 * pi * 5.5 * static_cast<double>(n) / rate);
                    key[n]         = 0.5 + 0.5 * std::sin(2.0 * pi * 2.0 * static_cast<double>(n) / rate);
                }
                for (int variant = 0; variant < 10; ++variant) {
                    const bool signal = variant == 8;
                    const bool held   = variant == 9; // the ribbon the attribute's, 24 semitones
                    auto       kernel = std::make_unique<tap::tools::ondes::voice>();
                    voice_set(*kernel, voice_at(variant, 0));
                    kernel->set_oversample(voice_at(variant, 0).oversample);
                    kernel->set_ribbon(held ? 24.0 : ribbon[0]);
                    kernel->prepare(rate);
                    std::vector<double> reference(k_voice_frames);
                    for (std::size_t n = 0; n < k_voice_frames; ++n) {
                        const std::size_t b = n / k_block;
                        if (n % k_block == 0 && b % 40 == 0 && b > 0) {
                            voice_set(*kernel, voice_at(variant, b / 40));
                        }
                        if (signal) {
                            reference[n] = kernel->process(ribbon[n], key[n]);
                        }
                        else {
                            if (!held) {
                                kernel->set_ribbon(ribbon[n]);
                            }
                            reference[n] = kernel->process();
                        }
                    }

                    // The host takes the ribbon as a MIDI note, A1 its 33, and the key as it is.
                    const auto run = [&](auto object, auto width) {
                        using sample            = typename std::remove_reference_t<decltype(*object)>::value_type;
                        constexpr std::size_t w = decltype(width)::value;
                        std::vector<sample>   note(k_voice_frames);
                        std::vector<sample>   press(k_voice_frames);
                        for (std::size_t n = 0; n < k_voice_frames; ++n) {
                            note[n]  = static_cast<sample>(ribbon[n] + 33.0);
                            press[n] = static_cast<sample>(key[n]);
                        }
                        std::vector<sample> out(k_voice_frames);
                        for (std::size_t b = 0; b * k_block < k_voice_frames; ++b) {
                            if (b % 40 == 0) {
                                if (b == 0) {
                                    static_cast<void>(object->prepare((voice_at(variant, 0)).with_rate_hz(rate)));
                                }
                                else {
                                    static_cast<void>(object->set(voice_at(variant, b / 40).with_rate_hz(rate)));
                                }
                            }
                            const catenae::span<sample>       to(out.data() + b * k_block, k_block);
                            const catenae::span<const sample> at(note.data() + b * k_block, k_block);
                            if constexpr (w == 2) {
                                object->process(to, at,
                                                catenae::span<const sample>(press.data() + b * k_block, k_block));
                            }
                            else if (held) {
                                object->process(to);
                            }
                            else {
                                object->process(to, at);
                            }
                        }
                        return std::vector<double>(out.begin(), out.end());
                    };
                    using one = std::integral_constant<std::size_t, 1>;
                    using two = std::integral_constant<std::size_t, 2>;
                    double d  = 0.0;
                    double f  = 0.0;
                    if (signal) {
                        d = largest_distance(run(std::make_unique<cattools::ondes<double, true>>(), two{}), reference);
                        f = largest_distance(run(std::make_unique<cattools::ondes<float, true>>(), two{}), reference);
                    }
                    else {
                        d = largest_distance(run(std::make_unique<cattools::ondes<double>>(), one{}), reference);
                        f = largest_distance(run(std::make_unique<cattools::ondes<float>>(), one{}), reference);
                    }
                    t.add(rate, variant, d, f);
                }
            }
            return t.report();
        }


        // ---- tap.metallique~ and tap.palme~ ------------------------------------------------

        constexpr std::size_t k_cabinet_frames = 9600;

        /// The cabinet's numbers at change `c`, over a voicing's `base`.
        template <typename Spec>
        Spec cabinet_at(Spec base, std::size_t c) {
            constexpr std::array<double, 4> drive = {{1.0, 3.0, 0.5, 1.5}};
            constexpr std::array<double, 4> asym  = {{0.0, 0.4, 0.15, 1.0}};
            constexpr std::array<double, 4> sat   = {{0.0, 2.0, 0.5, 0.0}};
            constexpr std::array<double, 4> mix   = {{0.0, 35.0, 100.0, 70.0}};
            constexpr std::array<double, 4> level = {{1.0, 0.5, 2.0, 1.0}};
            if (c == 0) {
                return base;
            }
            base.drive      = drive[c];
            base.asymmetry  = base.asymmetry == 0.0 ? 0.0 : asym[c];
            base.saturation = base.saturation == 0.0 ? 0.0 : sat[c];
            base.mix        = base.mix + mix[c] > 100.0 ? mix[c] : base.mix;
            base.level      = level[c];
            return base;
        }

        cattools::metallique_spec metallique_at(int variant, std::size_t c) {
            cattools::metallique_spec s{};
            switch (variant) {
            case 1:
                s.mix = 50.0;
                break;
            case 2:
                s.asymmetry  = 0.0;
                s.saturation = 0.0;
                break;
            case 3:
                s.pitch = 2400.0;
                break;
            case 4:
                s.tilt       = 0.0;
                s.brightness = 1.0;
                s.decay      = 20.0;
                break;
            case 5:
                s.decay = 0.05;
                s.tilt  = 3.0;
                break;
            default:
                break;
            }
            s = cabinet_at(s, c);
            if (c >= 2) {
                s.pitch *= 1.5;
            }
            return s;
        }

        cattools::palme_spec palme_at(int variant, std::size_t c) {
            cattools::palme_spec s{};
            switch (variant) {
            case 1:
                s.tuning = cattools::palme_tuning::harmonic;
                break;
            case 2:
                s.damping = 900.0;
                break;
            case 3:
                s.detune = 0.0;
                break;
            case 4:
                s.root = 25.0;
                break;
            case 5:
                s.root  = 3500.0;
                s.decay = 0.3;
                break;
            default:
                break;
            }
            s = cabinet_at(s, c);
            if (c >= 2) {
                s.root *= 1.25;
                s.decay *= 0.5;
            }
            return s;
        }

        template <typename Kernel>
        void cabinet_set(Kernel& k, const cattools::diffuseur_cabinet_spec& s) {
            k.set_drive(s.drive);
            k.set_asymmetry(s.asymmetry);
            k.set_saturation(s.saturation);
            k.set_mix(s.mix);
            k.set_level(s.level);
        }

        void body_set(tap::tools::diffuseur::metallique& k, const cattools::metallique_spec& s) {
            cabinet_set(k, s);
            k.set_pitch_hz(s.pitch);
            k.set_decay(s.decay);
            k.set_tilt(s.tilt);
            k.set_brightness(s.brightness);
        }

        void body_set(tap::tools::diffuseur::palme& k, const cattools::palme_spec& s) {
            cabinet_set(k, s);
            k.set_root_hz(s.root);
            k.set_tuning(s.tuning == cattools::palme_tuning::harmonic ? tap::tools::diffuseur::tuning_harmonic
                                                                      : tap::tools::diffuseur::tuning_chromatic);
            k.set_decay(s.decay);
            k.set_damping(s.damping);
            k.set_detune(s.detune);
        }

        /// A CatTools cabinet over `x`, its spec `spec_at(change)` before blocks 0, 40, 80 and 120.
        template <typename Object, typename SpecAt>
        std::vector<double> cabinet_output(double rate, const std::vector<double>& x, SpecAt spec_at) {
            using sample               = typename Object::value_type;
            auto                object = std::make_unique<Object>();
            std::vector<sample> in(x.begin(), x.end());
            std::vector<sample> out(x.size());
            for (std::size_t b = 0; b * k_block < out.size(); ++b) {
                if (b % 40 == 0) {
                    if (b == 0) {
                        static_cast<void>(object->prepare(spec_at(0).with_rate_hz(rate)));
                    }
                    else {
                        static_cast<void>(object->set(spec_at(b / 40).with_rate_hz(rate)));
                    }
                }
                object->process(catenae::span<const sample>(in.data() + b * k_block, k_block),
                                catenae::span<sample>(out.data() + b * k_block, k_block));
            }
            return std::vector<double>(out.begin(), out.end());
        }

        template <typename Kernel, typename Double, typename Float, typename SpecAt>
        void compare_cabinet(tally& t, SpecAt spec_at) {
            for (const double rate : {44100.0, 48000.0, 96000.0}) {
                std::vector<double> x = noise(k_cabinet_frames);
                for (double& v : x) {
                    v *= 0.8;
                }
                for (int variant = 0; variant < 6; ++variant) {
                    const auto at     = [&](std::size_t c) { return spec_at(variant, c); };
                    auto       kernel = std::make_unique<Kernel>();
                    kernel->set_smooth_ms(20.0);
                    body_set(*kernel, at(0));
                    kernel->prepare(rate);
                    std::vector<double> reference(k_cabinet_frames);
                    for (std::size_t n = 0; n < k_cabinet_frames; ++n) {
                        const std::size_t b = n / k_block;
                        if (n % k_block == 0 && b % 40 == 0 && b > 0) {
                            body_set(*kernel, at(b / 40));
                        }
                        reference[n] = kernel->process(x[n]);
                    }
                    const double d = largest_distance(cabinet_output<Double>(rate, x, at), reference);
                    const double f = largest_distance(cabinet_output<Float>(rate, x, at), reference);
                    t.add(rate, variant, d, f);
                }
            }
        }

        int compare_diffuseurs() {
            tally m{"metallique"};
            compare_cabinet<tap::tools::diffuseur::metallique, cattools::metallique<double>,
                            cattools::metallique<float>>(m, metallique_at);
            tally p{"palme"};
            compare_cabinet<tap::tools::diffuseur::palme, cattools::palme<double>, cattools::palme<float>>(p, palme_at);
            return m.report() + p.report();
        }

    } // namespace


    int compare_ondes() {
        return compare_touche() + compare_triode() + compare_voice() + compare_diffuseurs();
    }

} // namespace cattools_compare
