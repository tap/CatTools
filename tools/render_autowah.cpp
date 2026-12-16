/// @file render_autowah.cpp
/// @brief Renders tap.autowah~ to a WAV file.
///
/// `render_autowah DIR` writes `21_autowah.wav` into DIR, 48 kHz, 16-bit mono: plucked notes, two
/// detuned saws each decaying over 150 ms, at 100 beats a minute, through the envelope filter in
/// `float` as a stage. Five phrases of two bars: sixteenths through the pedal's home voicing (the
/// first factory slot); a bass line an octave and a half down through the bass voicing; held chords
/// of three notes, one a bar, through the slow swell, 4 dB up; the sixteenths again through the
/// fixed filter, the sensitivity off, its bias swept from 400 Hz to 1.6 kHz and back by a design
/// set every block and ramped to over the default 20 ms; and the sixteenths through the home
/// voicing driven 12 dB, the resonance at 0.8, its output 9 dB down. The file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include "cattools/autowah.h"
#include "wav.h"

namespace {

    constexpr double      k_rate  = 48000.0;
    constexpr std::size_t k_block = 64;

    enum class line { sixteenths, bass, chords };

    struct phrase {
        cattools::autowah_spec spec;
        line                   notes;
        bool                   swept; ///< the bias swept by a design each block
    };


    constexpr auto        k_sixteenth    = static_cast<std::size_t>(k_rate * 60.0 / 100.0 / 4.0); ///< at 100 bpm
    constexpr std::size_t k_bar          = 16 * k_sixteenth;
    constexpr double      k_riff[16]     = {52, 52, 64, 52, 62, 52, 59, 52, 57, 57, 64, 55, 62, 52, 59, 50}; ///< MIDI
    constexpr double      k_chords[2][3] = {{52, 56, 59}, {57, 60, 64}};


    /// Two bars of `notes` and half a bar's ring, `frames` frames, each voice two detuned saws
    /// whose phases `phase` carries from phrase to phrase.
    std::vector<float> played(line notes, std::size_t frames, std::array<double, 6>& phase) {
        std::vector<float> x(frames, 0.0f);
        for (std::size_t n = 0; n < frames; ++n) {
            const std::size_t step = n / k_sixteenth;
            if (step >= 32) {
                continue;
            }
            double voices[3] = {k_riff[step % 16], 0.0, 0.0};
            int    count     = 1;
            double since     = static_cast<double>(n % k_sixteenth);
            if (notes == line::bass) {
                voices[0] = k_riff[(step / 2) * 2 % 16] - 19.0;
                since     = static_cast<double>(n % (2 * k_sixteenth));
            }
            else if (notes == line::chords) {
                const double* c = k_chords[(step / 16) % 2];
                voices[0]       = c[0];
                voices[1]       = c[1];
                voices[2]       = c[2];
                count           = 3;
                since           = static_cast<double>(n % k_bar);
            }
            const double decay = notes == line::chords ? 0.9 : 0.15;
            const double amp   = 0.5 * std::exp(-since / (decay * k_rate));
            double       sum   = 0.0;
            for (int v = 0; v < count; ++v) {
                for (int d = 0; d < 2; ++d) {
                    double&      ph = phase[static_cast<std::size_t>(2 * v + d)];
                    const double hz = 440.0 * std::exp2((voices[v] - 69.0) / 12.0) * (d == 0 ? 1.0 : 1.005);
                    ph += hz / k_rate;
                    ph -= std::floor(ph);
                    sum += ph - 0.5;
                }
            }
            x[n] = static_cast<float>(amp * sum / count);
        }
        return x;
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_autowah DIR\n");
        return 2;
    }
    const std::string dir = argv[1];

    cattools::autowah_spec fixed  = cattools::autowah_factory[3];
    fixed.bias                    = 400.0;
    cattools::autowah_spec driven = cattools::autowah_factory[0];
    driven.drive                  = 12.0;
    driven.resonance              = 0.8;
    driven.gain                   = -9.0;
    cattools::autowah_spec swell  = cattools::autowah_factory[2];
    swell.gain                    = 4.0;

    const phrase phrases[5] = {
        {cattools::autowah_factory[0], line::sixteenths, false},
        {cattools::autowah_factory[1], line::bass, false},
        {swell, line::chords, false},
        {fixed, line::sixteenths, true},
        {driven, line::sixteenths, false},
    };

    using stage = cattools::autowah_stage<float, 1>;
    std::vector<float>    out;
    std::array<double, 6> phase{};
    for (const phrase& p : phrases) {
        auto                  wah = *stage::from_spec(p.spec.with_rate_hz(k_rate));
        stage::state          st{};
        catenae::no_workspace none{};
        wah.reset(st);

        const std::size_t        frames = 2 * k_bar + k_bar / 2;
        const std::vector<float> x      = played(p.notes, frames, phase);

        std::vector<float> y(frames);
        for (std::size_t at = 0; at < frames; at += k_block) {
            if (p.swept) {
                // 400 Hz to 1.6 kHz and back over the two bars, two octaves on a triangle.
                const double           t   = static_cast<double>(at) / static_cast<double>(2 * k_bar);
                const double           tri = 1.0 - std::abs(2.0 * std::min(t, 1.0) - 1.0);
                cattools::autowah_spec s   = p.spec;
                s.bias                     = 400.0 * std::exp2(2.0 * tri);
                wah.set_design(*stage::design_type::from_spec(s.with_rate_hz(k_rate)));
            }
            const std::size_t n = std::min(k_block, frames - at);
            static_cast<void>(wah.run(st, none, catenae::span<const float>(x.data() + at, n),
                                      catenae::span<float>(y.data() + at, n)));
        }
        out.insert(out.end(), y.begin(), y.end());
    }
    return cattools_tools::write_wav(dir + "/21_autowah.wav", out) ? 0 : 1;
}
