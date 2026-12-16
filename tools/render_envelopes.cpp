/// @file render_envelopes.cpp
/// @brief Renders tap.adsr~ driving tap.vca~ to a WAV file.
///
/// `render_envelopes DIR` writes `20_adsr_vca.wav` into DIR, 48 kHz, 16-bit mono: a line of two
/// detuned saws at 110 beats a minute whose gate drives the envelope, the envelope the amplifier's
/// gain, both in `float` as stages. Four phrases of two bars: a pluck (the analog curve, 2 ms, 180
/// ms, -24 dB, 120 ms) through the clean circuit; a swell (60 ms, 400 ms, -3 dB, 600 ms) at a gain of
/// 3 into the warm circuit, which compresses it and adds its even harmonics; accented notes, gates
/// of 1 and 2 at a sensitivity of 1, through the swing circuit at a drive of 4; and the pluck again
/// on Jamoma's linear curve. The file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include "cattools/adsr.h"
#include "cattools/vca.h"
#include "wav.h"

namespace {

    constexpr double k_rate = 48000.0;

    struct phrase {
        cattools::adsr_spec envelope;
        cattools::vca_spec  amplifier;
        double              level;   ///< the gain the envelope is scaled to
        bool                accents; ///< every third note at 2
    };


    constexpr auto        k_sixteenth = static_cast<std::size_t>(k_rate * 60.0 / 110.0 / 4.0); ///< at 110 bpm
    constexpr std::size_t k_bar       = 16 * k_sixteenth;
    constexpr double      k_notes[16] = {45, 57, 52, 45, 55, 45, 57, 60, 45, 57, 52, 45, 64, 62, 60, 57}; ///< MIDI


    /// The phrase's gate and its two detuned saws, whose phases `phase` carries from phrase to
    /// phrase, into `gate` and `saw`.
    void played(const phrase& p, std::vector<float>& gate, std::vector<float>& saw, std::array<double, 2>& phase) {
        for (std::size_t n = 0; n < gate.size(); ++n) {
            const std::size_t step = n / k_sixteenth;
            const bool        held =
                step < 32 && (p.envelope.release > 200.0 ? (step % 8) < 7 : (n % k_sixteenth) < k_sixteenth / 2);
            const bool loud   = p.accents && step % 3 == 0;
            gate[n]           = held ? (loud ? 2.0f : 1.0f) : 0.0f;
            const double note = k_notes[(p.envelope.release > 200.0 ? (step / 8) * 8 : step) % 16];
            double       x    = 0.0;
            for (int v = 0; v < 2; ++v) {
                const double hz = 440.0 * std::exp2((note - 69.0) / 12.0) * (v == 0 ? 1.0 : 1.004);
                phase[static_cast<std::size_t>(v)] += hz / k_rate;
                phase[static_cast<std::size_t>(v)] -= std::floor(phase[static_cast<std::size_t>(v)]);
                x += phase[static_cast<std::size_t>(v)] - 0.5;
            }
            saw[n] = static_cast<float>(x);
        }
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_envelopes DIR\n");
        return 2;
    }
    const std::string dir = argv[1];

    cattools::adsr_spec pluck{};
    pluck.attack  = 2.0;
    pluck.decay   = 180.0;
    pluck.sustain = -24.0;
    pluck.release = 120.0;
    cattools::adsr_spec swell{};
    swell.attack               = 60.0;
    swell.decay                = 400.0;
    swell.sustain              = -3.0;
    swell.release              = 600.0;
    cattools::adsr_spec accent = pluck;
    accent.velocity            = 1.0;
    cattools::adsr_spec linear = pluck;
    linear.curve               = cattools::adsr_curve::linear;

    cattools::vca_spec clean{};
    cattools::vca_spec warm{};
    warm.circuit = cattools::vca_circuit::warm;
    cattools::vca_spec swing{};
    swing.circuit = cattools::vca_circuit::swing;
    swing.drive   = 4.0;

    const phrase phrases[4] = {
        {pluck, clean, 1.0, false}, {swell, warm, 3.0, false}, {accent, swing, 1.0, true}, {linear, clean, 1.0, false}};

    std::vector<float>    out;
    std::array<double, 2> phase{};
    for (const phrase& p : phrases) {
        auto                                  env = *cattools::adsr_stage<float, 1>::from_spec(p.envelope, k_rate);
        auto                                  amp = *cattools::vca_stage<float, 1>::from_spec(p.amplifier, k_rate);
        cattools::adsr_stage<float, 1>::state env_st{};
        cattools::vca_stage<float, 1>::state  amp_st{};
        catenae::no_workspace                 none{};
        env.reset(env_st);
        amp.reset(amp_st);

        const std::size_t  frames = 2 * k_bar + (p.envelope.release > 200.0 ? k_bar : k_bar / 4);
        std::vector<float> gate(frames, 0.0f);
        std::vector<float> saw(frames, 0.0f);
        played(p, gate, saw, phase);

        std::vector<float> envelope(frames);
        static_cast<void>(env.run(env_st, none, catenae::span<const float>(gate), catenae::span<float>(envelope)));
        std::vector<float> in(2 * frames);
        for (std::size_t n = 0; n < frames; ++n) {
            in[2 * n]     = saw[n];
            in[2 * n + 1] = static_cast<float>(p.level) * envelope[n];
        }
        std::vector<float> y(frames);
        static_cast<void>(amp.run(amp_st, none, catenae::span<const float>(in), catenae::span<float>(y)));
        out.insert(out.end(), y.begin(), y.end());
    }
    return cattools_tools::write_wav(dir + "/20_adsr_vca.wav", out) ? 0 : 1;
}
