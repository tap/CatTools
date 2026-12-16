/// @file render_spectral.cpp
/// @brief Renders tap.nr~, tap.spectra~ and tap.vocoder~ to WAV files.
///
/// `render_spectral DIR` writes three of `samples/`'s files into DIR, 48 kHz, 16-bit mono, each
/// object in `float` as a stage: a melody of sines in hiss, its first half dry and its second half
/// through the noise reduction (N 2,048); the saw chord through the remap, swept from 1 down to 0.5
/// and up to 2 (N 1,024); and the saw chord vocoded by a synthetic voice, a buzz at 110 Hz through
/// three formant band-passes that step through the vowels a, e, i, o and u (Peterson and Barney,
/// "Control methods used in a study of the vowels", JASA 24(2), 1952, the men's averages). Each
/// file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "cattools/nr.h"
#include "cattools/spectra.h"
#include "cattools/vocoder.h"
#include "wav.h"

namespace {

    constexpr double k_rate = 48000.0;
    constexpr double k_pi   = 3.14159265358979323846;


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


    /// Eight notes of a pentatonic tune, each a sine with a soft attack and release, in hiss 26 dB
    /// below the tune, `seconds` long.
    std::vector<float> tune_in_hiss(double seconds) {
        const auto         frames      = static_cast<std::size_t>(seconds * k_rate);
        const double       notes[8]    = {69, 72, 74, 76, 79, 76, 74, 72};
        const auto         note_frames = frames / 16;
        std::vector<float> out(frames);
        double             phase = 0.0;
        std::uint32_t      s     = 2463534242u;
        for (std::size_t n = 0; n < frames; ++n) {
            const std::size_t i  = n / note_frames;
            const double      hz = 440.0 * std::exp2((notes[i % 8] - 69.0) / 12.0);
            const double      t  = static_cast<double>(n % note_frames) / static_cast<double>(note_frames);
            const double      e  = std::sin(k_pi * t);
            phase += hz / k_rate;
            phase -= std::floor(phase);
            s ^= s << 13u;
            s ^= s >> 17u;
            s ^= s << 5u;
            const double hiss = static_cast<double>(s) / 4294967296.0 - 0.5;
            out[n]            = static_cast<float>(0.4 * e * std::sin(2.0 * k_pi * phase) + 0.04 * hiss);
        }
        return out;
    }


    /// A buzz at 110 Hz through three formants stepping through the vowels, `seconds` long.
    std::vector<float> voice(double seconds) {
        // F1, F2, F3 of a, e, i, o, u: Peterson and Barney's men.
        constexpr double formants[5][3] = {
            {730, 1090, 2440}, {530, 1840, 2480}, {270, 2290, 3010}, {570, 840, 2410}, {300, 870, 2240},
        };
        const auto         frames = static_cast<std::size_t>(seconds * k_rate);
        const auto         vowel  = frames / 10;
        std::vector<float> out(frames);
        double             phase = 0.0;
        double             z[3][2]{};
        for (std::size_t n = 0; n < frames; ++n) {
            phase += 110.0 / k_rate;
            const double pulse = phase >= 1.0 ? 1.0 : 0.0;
            phase -= std::floor(phase);
            const double* f = formants[(n / vowel) % 5];
            double        y = 0.0;
            for (int k = 0; k < 3; ++k) {
                // The cookbook's band-pass of 0 dB at its peak, Q 8, transposed direct form II.
                const double w     = 2.0 * k_pi * f[k] / k_rate;
                const double alpha = std::sin(w) / 16.0;
                const double a0    = 1.0 + alpha;
                const double b0    = alpha / a0;
                const double a1    = -2.0 * std::cos(w) / a0;
                const double a2    = (1.0 - alpha) / a0;
                const double v     = b0 * pulse + z[k][0];
                z[k][0]            = -a1 * v + z[k][1];
                z[k][1]            = -b0 * pulse - a2 * v;
                y += v / static_cast<double>(k + 1);
            }
            out[n] = static_cast<float>(y);
        }
        return out;
    }


    /// `x` (In samples a frame) through a stage of `Stage`, its spec `at(fraction)` every 64 frames.
    template <typename Stage, std::size_t In = 1, typename At>
    std::vector<float> swept(const std::vector<float>& x, At at) {
        // The design the stage runs, which a stage that views its design views.
        auto design =
            std::make_unique<typename Stage::design_type>(*Stage::design_type::from_spec(at(0.0).with_rate_hz(k_rate)));
        Stage                 stage(*design);
        auto                  st     = std::make_unique<typename Stage::state>();
        const std::size_t     frames = x.size() / In;
        std::vector<float>    out(frames);
        catenae::no_workspace none{};
        stage.reset(*st);
        for (std::size_t from = 0; from + 64 <= frames; from += 64) {
            *design = *Stage::design_type::from_spec(
                (at(static_cast<double>(from) / static_cast<double>(frames))).with_rate_hz(k_rate));
            stage.set_design(*design);
            static_cast<void>(stage.run(*st, none, catenae::span<const float>(x.data() + from * In, 64 * In),
                                        catenae::span<float>(out.data() + from, 64)));
        }
        return out;
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_spectral DIR\n");
        return 2;
    }
    const std::string dir  = argv[1];
    const auto        file = [&dir](const char* name) { return dir + "/" + name; };

    const auto nr = [](double f) {
        return cattools::nr_spec{f < 0.5 ? 0.0 : 0.002, 4.0}; // dry, then gated
    };
    const auto remap = [](double f) {
        return cattools::spectra_spec{f < 0.5 ? 1.0 - f : 0.5 + 3.0 * (f - 0.5)}; // 1 to 0.5, then to 2
    };
    const auto vocode = [](double) {
        cattools::vocoder_spec s{};
        s.q        = 12.0;
        s.response = 10.0;
        s.gain     = 40.0;
        return s;
    };

    const std::vector<float> chord = saws(6.0);
    const std::vector<float> talk  = voice(6.0);
    std::vector<float>       pair(2 * chord.size());
    for (std::size_t n = 0; n < chord.size(); ++n) {
        pair[2 * n]     = talk[n];
        pair[2 * n + 1] = chord[n];
    }
    const bool ok =
        cattools_tools::write_wav(file("17_nr.wav"), swept<cattools::nr_stage<float, 2048>>(tune_in_hiss(8.0), nr))
        && cattools_tools::write_wav(file("18_spectra.wav"), swept<cattools::spectra_stage<float, 1024>>(chord, remap))
        && cattools_tools::write_wav(file("19_vocoder.wav"), swept<cattools::vocoder_stage<float>, 2>(pair, vocode));
    return ok ? 0 : 1;
}
