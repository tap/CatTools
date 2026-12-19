/// @file render_ondes.cpp
/// @brief Renders tap.ondes~ through its diffuseurs to a WAV file.
///
/// `render_ondes DIR` writes `22_ondes.wav` into DIR, 48 kHz, 16-bit mono: a melody of eleven notes
/// at 66 beats a minute, played on the voice in `float`, a generator with the ribbon and the key as
/// controls, each note a glide of 80 ms on the ribbon under a vibrato of 5.5 Hz that grows over the
/// note, and the key pressed over 60 ms and let go over 200 ms before the next. Three passes: the
/// voice alone (the principal loudspeaker); through the métallique, pitched at the last note, B3,
/// with a decay of 4 s and mixed at 80 %; and through the palme, its strings chromatic up from 110
/// Hz with a decay of 5 s and mixed at 55 %. Each pass rings on for two seconds after its last note
/// and is brought to the same peak, so the three compare by their colour; the file's peak is -1
/// dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "cattools/diffuseur.h"
#include "cattools/ondes.h"
#include "wav.h"

namespace {

    constexpr double      k_rate  = 48000.0;
    constexpr std::size_t k_block = 64;
    constexpr double      k_pi    = 3.14159265358979323846;

    /// The ribbon and the key, interleaved, for the melody.
    std::vector<float> performance(std::size_t& frames) {
        // Semitones above A1, and beats each note lasts.
        const double notes[11][2] = {{31, 1.0}, {34, 0.5}, {36, 0.5}, {38, 1.5}, {36, 0.5}, {34, 1.0},
                                     {33, 1.0}, {31, 0.5}, {29, 0.5}, {31, 1.0}, {26, 3.0}};
        const double beat         = k_rate * 60.0 / 66.0;
        std::size_t  length       = 0;
        for (const auto& n : notes) {
            length += static_cast<std::size_t>(n[1] * beat);
        }
        frames = length + static_cast<std::size_t>(2.0 * k_rate);
        std::vector<float> in(2 * frames, 0.0f);

        double      ribbon = notes[0][0];
        double      vib    = 0.0;
        std::size_t at     = 0;
        for (const auto& n : notes) {
            const auto   len   = static_cast<std::size_t>(n[1] * beat);
            const double from  = ribbon;
            const double glide = 0.08 * k_rate;
            for (std::size_t i = 0; i < len; ++i) {
                const double t = static_cast<double>(i);
                // The glide, a raised cosine; the vibrato's depth grows over the note's first half.
                const double g     = t < glide ? 0.5 - 0.5 * std::cos(k_pi * t / glide) : 1.0;
                const double depth = 0.18 * std::min(1.0, t / (0.5 * static_cast<double>(len)));
                vib += 5.5 / k_rate;
                ribbon         = from + (n[0] - from) * g;
                const double r = ribbon + depth * std::sin(2.0 * k_pi * vib);
                // The key: pressed over 60 ms, let go over the note's last 200 ms.
                const double rest    = static_cast<double>(len - i);
                const double key     = std::min({1.0, t / (0.06 * k_rate), rest / (0.2 * k_rate)});
                in[2 * (at + i)]     = static_cast<float>(r);
                in[2 * (at + i) + 1] = static_cast<float>(0.25 + 0.75 * key);
            }
            at += len;
        }
        for (; at < frames; ++at) {
            in[2 * at]     = static_cast<float>(ribbon);
            in[2 * at + 1] = 0.0f;
        }
        return in;
    }

    template <typename Stage>
    std::vector<float> through(const typename Stage::spec_type& spec, const std::vector<float>& x) {
        const auto            stage = *Stage::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<typename Stage::state>();
        catenae::no_workspace none{};
        stage.reset(*st);
        std::vector<float> y(x.size());
        for (std::size_t at = 0; at < x.size(); at += k_block) {
            const std::size_t n = std::min(k_block, x.size() - at);
            static_cast<void>(stage.run(*st, none, catenae::span<const float>(x.data() + at, n),
                                        catenae::span<float>(y.data() + at, n)));
        }
        return y;
    }

    void append_at_peak(std::vector<float>& out, const std::vector<float>& y) {
        float peak = 0.0f;
        for (const float v : y) {
            peak = std::max(peak, std::abs(v));
        }
        for (const float v : y) {
            out.push_back(peak > 0.0f ? v / peak : 0.0f);
        }
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_ondes DIR\n");
        return 2;
    }
    const std::string dir = argv[1];

    std::size_t              frames = 0;
    const std::vector<float> played = performance(frames);

    // The ribbon to octaves about Nyquist, and the key, each a control.
    std::vector<float> ribbon(frames);
    std::vector<float> key(frames);
    for (std::size_t n = 0; n < frames; ++n) {
        ribbon[n] = static_cast<float>((static_cast<double>(played[2 * n]) - 12.0 * std::log2(k_rate / 110.0)) / 12.0);
        key[n]    = played[2 * n + 1];
    }
    using voice   = cattools::ondes_voice<float, true>;
    const auto v  = *voice::from_spec(cattools::ondes_spec{}.with_rate_hz(k_rate));
    auto       st = std::make_unique<voice::state>();
    v.reset(*st);
    std::vector<float> dry(frames);
    for (std::size_t at = 0; at < frames; at += k_block) {
        const std::size_t n = std::min(k_block, frames - at);
        v.generate(*st, catenae::span<float>(dry.data() + at, n), catenae::span<const float>(ribbon.data() + at, n),
                   catenae::span<const float>(key.data() + at, n));
    }

    cattools::metallique_spec gong{};
    gong.pitch = 246.9;
    gong.decay = 4.0;
    gong.mix   = 80.0;
    cattools::palme_spec harp{};
    harp.root  = 110.0;
    harp.decay = 5.0;
    harp.mix   = 55.0;

    std::vector<float> out;
    append_at_peak(out, dry);
    append_at_peak(out, through<cattools::metallique_stage<float, 1>>(gong, dry));
    append_at_peak(out, through<cattools::palme_stage<float, 1>>(harp, dry));
    return cattools_tools::write_wav(dir + "/22_ondes.wav", out) ? 0 : 1;
}
