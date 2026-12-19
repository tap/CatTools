/// @file render_acid.cpp
/// @brief Renders the TB-303 voice and the two ladders to WAV files.
///
/// `render_acid DIR` writes four of `samples/`'s files into DIR, 48 kHz, 16-bit mono, each object
/// in `float` as a stage: an acid line on the TB-303 voice, clean, its cutoff and envmod turned up
/// over four bars; the same line warm and driven, past the resonance's stock maximum; and a saw
/// chord through the ladder and the diode ladder, the cutoff swept up and down at a resonance near
/// singing. Each file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include "cattools/diode.h"
#include "cattools/ladder.h"
#include "cattools/tb303.h"
#include "wav.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// Sixteen steps: a note, its gate (0 rest, 1 plain, 2 accented), a slide into the next.
    struct step {
        double note;
        double gate;
        bool   slide;
    };

    constexpr step k_line[16] = {
        {36, 1, false}, {36, 0, false}, {48, 2, false}, {36, 1, true},  {39, 1, false}, {36, 1, false},
        {51, 2, false}, {48, 1, true},  {43, 1, false}, {36, 0, false}, {46, 2, false}, {36, 1, false},
        {41, 1, true},  {39, 1, false}, {48, 2, false}, {36, 1, false},
    };


    /// Four bars of the line at 132 beats a minute, the panel `at(bar_fraction)` every 64 frames.
    template <typename At>
    std::vector<float> acid(At at) {
        const auto         step_frames = static_cast<std::size_t>(k_rate * 60.0 / 132.0 / 4.0);
        const std::size_t  frames      = step_frames * 64;
        std::vector<float> in(2 * frames);
        for (std::size_t n = 0; n < frames; ++n) {
            const step& s    = k_line[(n / step_frames) % 16];
            const bool  held = s.slide || (n % step_frames) < step_frames / 2;
            in[2 * n]        = static_cast<float>(s.note);
            in[2 * n + 1]    = held ? static_cast<float>(s.gate) : 0.0f;
        }
        auto                          stage = *cattools::tb303<float>::from_spec(at(0.0).with_rate_hz(k_rate));
        cattools::tb303<float>::state st{};
        stage.reset(st);
        std::vector<float>    out(frames);
        catenae::no_workspace none{};
        for (std::size_t from = 0; from < frames; from += 64) {
            stage.set_design(*cattools::tb303_design<float>::from_spec(
                (at(static_cast<double>(from) / static_cast<double>(frames))).with_rate_hz(k_rate)));
            static_cast<void>(stage.run(st, none, catenae::span<const float>(in.data() + 2 * from, 128),
                                        catenae::span<float>(out.data() + from, 64)));
        }
        return out;
    }


    /// A chord of three saws, a minor triad on A2, `seconds` long.
    std::vector<float> saws(double seconds) {
        const auto         frames = static_cast<std::size_t>(seconds * k_rate);
        std::vector<float> out(frames);
        double             phase[3] = {0.0, 0.0, 0.0};
        const double       hz[3]    = {110.0, 130.8127826502993, 164.81377845643496};
        for (std::size_t n = 0; n < frames; ++n) {
            double x = 0.0;
            for (int v = 0; v < 3; ++v) {
                phase[v] += hz[v] / k_rate;
                phase[v] -= std::floor(phase[v]);
                x += 2.0 * phase[v] - 1.0;
            }
            out[n] = static_cast<float>(0.2 * x);
        }
        return out;
    }


    /// `x` through a filter of `Stage`, its spec `at(fraction)` every 64 frames, ramped.
    template <typename Stage, typename At>
    std::vector<float> swept(const std::vector<float>& x, At at) {
        auto                  stage = *Stage::from_spec(at(0.0).with_rate_hz(k_rate));
        typename Stage::state st{};
        stage.reset(st);
        std::vector<float>    out(x.size());
        catenae::no_workspace none{};
        for (std::size_t from = 0; from + 64 <= x.size(); from += 64) {
            stage.set_design(*Stage::design_type::from_spec(
                (at(static_cast<double>(from) / static_cast<double>(x.size()))).with_rate_hz(k_rate)));
            static_cast<void>(stage.run(st, none, catenae::span<const float>(x.data() + from, 64),
                                        catenae::span<float>(out.data() + from, 64)));
        }
        return out;
    }


    /// Up two octaves and back, from `low` Hz.
    double sweep(double fraction, double low) {
        return low * std::exp2(4.0 * (fraction < 0.5 ? fraction : 1.0 - fraction));
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_acid DIR\n");
        return 2;
    }
    const std::string dir  = argv[1];
    const auto        file = [&dir](const char* name) { return dir + "/" + name; };

    const auto clean = [](double f) {
        cattools::tb303_spec s{};
        s.cutoff    = 250.0 + 900.0 * f;
        s.envmod    = 0.3 + 0.6 * f;
        s.resonance = 0.85;
        s.decay     = 300.0;
        s.accent    = 0.8;
        return s;
    };
    const auto warm = [&clean](double f) {
        cattools::tb303_spec s = clean(f);
        s.vca                  = cattools::tb303_vca::warm;
        s.resonance            = 1.15;
        s.drive                = 9.0;
        s.waveform             = 1.0 - f;
        return s;
    };
    const auto ladder = [](double f) {
        cattools::ladder_spec s{};
        s.frequency = sweep(f, 300.0);
        s.resonance = 0.95;
        s.drive     = 6.0;
        return s;
    };
    const auto diode = [](double f) {
        cattools::diode_spec s{};
        s.frequency = sweep(f, 300.0);
        s.resonance = 1.0;
        s.drive     = 6.0;
        return s;
    };

    const std::vector<float> chord = saws(6.0);
    const bool               ok =
        cattools_tools::write_wav(file("10_tb303.wav"), acid(clean))
        && cattools_tools::write_wav(file("11_tb303_warm.wav"), acid(warm))
        && cattools_tools::write_wav(file("12_ladder.wav"), swept<cattools::ladder_filter<float, 1>>(chord, ladder))
        && cattools_tools::write_wav(file("13_diode.wav"), swept<cattools::diode_filter<float, 1>>(chord, diode));
    return ok ? 0 : 1;
}
