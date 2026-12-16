/// @file render_vco.cpp
/// @brief Renders tap.vco~ to a WAV file.
///
/// `render_vco DIR` writes `24_vco.wav` into DIR, 48 kHz, 16-bit mono, the voice in `float`, in six
/// phrases: the four shapes at 110 Hz, a second each, sine, triangle, saw and pulse; the morph swept
/// from the sine to the pulse and back over eight seconds; the pulse's width swept from 10 to 90 %
/// and back over four seconds at 55 Hz; a melody on the pitch control, a MIDI note a frame, on an
/// imperfect unit, the saw with drift, jitter and a vibrato that fades in over 400 ms; hard sync, a
/// saw whose pitch sweeps up three octaves from 110 Hz while a 110 Hz saw restarts it; and a sine
/// at 220 Hz under FM from a sine at 1.41 times that, its depth swelling to 600 Hz and falling.
/// Each phrase is followed by a quarter of a second of silence; the file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "cattools/vco.h"
#include "wav.h"

namespace {

    constexpr double      k_rate  = 48000.0;
    constexpr std::size_t k_block = 64;
    constexpr double      k_pi    = 3.14159265358979323846;


    std::size_t frames_of(double seconds) {
        return static_cast<std::size_t>(seconds * k_rate);
    }


    /// The voice with no controls for `seconds`, `spec_at(t)` its spec at each block, t in [0, 1].
    template <typename SpecAt>
    void free_phrase(std::vector<float>& out, double seconds, SpecAt spec_at) {
        using voice       = cattools::vco_voice<float>;
        auto       v      = *voice::from_spec(spec_at(0.0).with_rate_hz(k_rate));
        auto       st     = std::make_unique<voice::state>();
        const auto frames = frames_of(seconds);
        const auto begin  = out.size();
        v.reset(*st);
        out.resize(begin + frames);
        for (std::size_t at = 0; at < frames; at += k_block) {
            const std::size_t n = std::min(k_block, frames - at);
            const double      t = static_cast<double>(at) / static_cast<double>(frames);
            v.set_design(*cattools::vco_design<float>::from_spec(spec_at(t).with_rate_hz(k_rate)));
            v.generate(*st, catenae::span<float>(out.data() + begin + at, n));
        }
    }


    /// A pitch in Hz as the pitch control's octaves about Nyquist.
    float octaves_of(double hz) {
        return static_cast<float>(std::log2(hz * 2.0 / k_rate));
    }


    /// The melody on the pitch control: MIDI notes, a frame each, on an imperfect unit.
    void melody(std::vector<float>& out) {
        // Notes and the beats each lasts, at 112 beats a minute, a 16th each beat's quarter.
        const double       notes[][2] = {{45, 1.0}, {52, 0.5}, {57, 0.5}, {60, 1.0}, {59, 0.5},
                                         {57, 0.5}, {55, 1.0}, {52, 1.0}, {53, 0.5}, {55, 0.5},
                                         {57, 1.0}, {52, 0.5}, {48, 0.5}, {50, 1.0}, {45, 3.0}};
        const double       beat       = k_rate * 60.0 / 112.0;
        std::vector<float> pitch;
        std::vector<float> gate;
        for (const auto& n : notes) {
            const auto len = static_cast<std::size_t>(n[1] * beat);
            for (std::size_t i = 0; i < len; ++i) {
                pitch.push_back(octaves_of(440.0 * std::exp2((n[0] - 69.0) / 12.0)));
                // A plain envelope of its own, 5 ms up and the last 60 ms down, to phrase it.
                const double rest = static_cast<double>(len - i);
                gate.push_back(static_cast<float>(
                    std::min({1.0, static_cast<double>(i) / (0.005 * k_rate), rest / (0.06 * k_rate)})));
            }
        }
        cattools::vco_spec spec{};
        spec.shape         = 2.0;
        spec.gain          = -6.0;
        spec.drift         = 35.0;
        spec.jitter        = 10.0;
        spec.imperfect     = 0.7;
        spec.vibrato       = 18.0;
        spec.vibrato_rate  = 5.2;
        spec.vibrato_delay = 400.0;
        spec.seed          = 7u;
        using voice        = cattools::vco_voice<float, 1, cattools::vco_control::pitch>;
        const auto v       = *voice::from_spec(spec.with_rate_hz(k_rate));
        auto       st      = std::make_unique<voice::state>();
        v.reset(*st);
        const auto begin = out.size();
        out.resize(begin + pitch.size());
        for (std::size_t at = 0; at < pitch.size(); at += k_block) {
            const std::size_t n = std::min(k_block, pitch.size() - at);
            v.generate(*st, catenae::span<float>(out.data() + begin + at, n),
                       catenae::span<const float>(pitch.data() + at, n));
        }
        for (std::size_t i = 0; i < pitch.size(); ++i) {
            out[begin + i] *= gate[i];
        }
    }


    /// A saw whose pitch sweeps up three octaves from 110 Hz, restarted by a 110 Hz saw.
    void sync_sweep(std::vector<float>& out) {
        const auto         frames = frames_of(5.0);
        std::vector<float> pitch(frames);
        std::vector<float> source(frames);
        double             phase = 0.0;
        for (std::size_t i = 0; i < frames; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(frames);
            // Up and back: three octaves over the first 70 %, down again over the rest.
            const double up = t < 0.7 ? t / 0.7 : (1.0 - t) / 0.3;
            pitch[i]        = octaves_of(110.0 * std::exp2(3.0 * up));
            source[i]       = static_cast<float>(2.0 * phase - 1.0);
            phase += 110.0 / k_rate;
            phase -= std::floor(phase);
        }
        cattools::vco_spec spec{};
        spec.shape    = 2.0;
        spec.gain     = -6.0;
        using voice   = cattools::vco_voice<float, 1, cattools::vco_control::pitch | cattools::vco_control::sync>;
        const auto v  = *voice::from_spec(spec.with_rate_hz(k_rate));
        auto       st = std::make_unique<voice::state>();
        v.reset(*st);
        const auto begin = out.size();
        out.resize(begin + frames);
        for (std::size_t at = 0; at < frames; at += k_block) {
            const std::size_t n = std::min(k_block, frames - at);
            v.generate(*st, catenae::span<float>(out.data() + begin + at, n),
                       catenae::span<const float>(pitch.data() + at, n),
                       catenae::span<const float>(source.data() + at, n));
        }
    }


    /// A sine at 220 Hz under FM from a sine at 1.41 times it, the depth swelling to 600 Hz.
    void fm_swell(std::vector<float>& out) {
        const auto         frames = frames_of(5.0);
        std::vector<float> fm(frames);
        for (std::size_t i = 0; i < frames; ++i) {
            const double t     = static_cast<double>(i) / static_cast<double>(frames);
            const double depth = 600.0 * std::sin(k_pi * t);
            const double hz    = depth * std::sin(2.0 * k_pi * 220.0 * 1.41 * static_cast<double>(i) / k_rate);
            // The control's unit, a fraction of Nyquist.
            fm[i] = static_cast<float>(hz / (0.5 * k_rate));
        }
        cattools::vco_spec spec{};
        spec.shape     = 0.0;
        spec.gain      = -3.0;
        spec.frequency = 220.0;
        using voice    = cattools::vco_voice<float, 1, cattools::vco_control::fm>;
        const auto v   = *voice::from_spec(spec.with_rate_hz(k_rate));
        auto       st  = std::make_unique<voice::state>();
        v.reset(*st);
        const auto begin = out.size();
        out.resize(begin + frames);
        for (std::size_t at = 0; at < frames; at += k_block) {
            const std::size_t n = std::min(k_block, frames - at);
            v.generate(*st, catenae::span<float>(out.data() + begin + at, n),
                       catenae::span<const float>(fm.data() + at, n));
        }
    }


    void pause(std::vector<float>& out) {
        out.resize(out.size() + frames_of(0.25), 0.0f);
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_vco DIR\n");
        return 2;
    }
    const std::string  dir = argv[1];
    std::vector<float> out;

    for (const double shape : {0.0, 1.0, 2.0, 3.0}) {
        free_phrase(out, 1.0, [shape](double) {
            cattools::vco_spec s{};
            s.frequency = 110.0;
            s.shape     = shape;
            s.gain      = -6.0;
            return s;
        });
    }
    pause(out);
    free_phrase(out, 8.0, [](double t) {
        cattools::vco_spec s{};
        s.frequency = 110.0;
        s.shape     = 3.0 * (t < 0.5 ? 2.0 * t : 2.0 - 2.0 * t);
        s.gain      = -6.0;
        return s;
    });
    pause(out);
    free_phrase(out, 4.0, [](double t) {
        cattools::vco_spec s{};
        s.frequency = 55.0;
        s.shape     = 3.0;
        s.width     = 50.0 - 40.0 * std::cos(2.0 * k_pi * t);
        s.gain      = -9.0;
        return s;
    });
    pause(out);
    melody(out);
    pause(out);
    sync_sweep(out);
    pause(out);
    fm_swell(out);
    pause(out);
    return cattools_tools::write_wav(dir + "/24_vco.wav", out) ? 0 : 1;
}
