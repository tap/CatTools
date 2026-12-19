/// @file render_drive.cpp
/// @brief Renders the overdrive, the fuzz and the svf's driven circuit to WAV files.
///
/// `render_drive DIR` writes three of `samples/`'s files into DIR, 48 kHz, 16-bit mono, each
/// object in `float` as a stage: a plucked riff (Karplus and Strong's string, "Digital Synthesis
/// of Plucked-String and Drum Timbres", 1983) through the overdrive, its drive turned up from the
/// edge of breakup to saturated over eight bars; the same riff through the fuzz, its gain and its
/// edge turned up; and a saw chord through the svf's driven circuit, order 4, its cutoff swept up
/// and down with the drive at 12 dB and a resonance near singing. Each file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "cattools/fuzz.h"
#include "cattools/overdrive.h"
#include "cattools/svf_driven.h"
#include "wav.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// A plucked string of `hz`, `frames` long: a burst of noise in a delay line, averaged.
    void pluck(std::vector<float>& out, std::size_t at, double hz, std::size_t frames, std::uint32_t seed) {
        const auto         period = static_cast<std::size_t>(k_rate / hz);
        std::vector<float> line(period);
        std::uint32_t      s = seed;
        for (float& v : line) {
            s = s * 1664525u + 1013904223u;
            v = static_cast<float>(s >> 8) / 8388608.0f - 1.0f;
        }
        for (std::size_t n = 0; n < frames && at + n < out.size(); ++n) {
            const std::size_t i = n % period;
            const float       y = line[i];
            line[i]             = 0.4985f * (y + line[(i + 1) % period]);
            out[at + n] += 0.3f * y;
        }
    }


    /// Eight bars of a riff on E2 at 100 beats a minute: two strings a note, a power chord.
    std::vector<float> riff() {
        const auto         eighth   = static_cast<std::size_t>(k_rate * 60.0 / 100.0 / 2.0);
        const double       notes[8] = {40, 40, 43, 40, 45, 40, 47, 45}; // MIDI
        std::vector<float> out(eighth * 64 + static_cast<std::size_t>(k_rate));
        for (std::size_t e = 0; e < 64; ++e) {
            const double note = notes[e % 8];
            for (const double interval : {0.0, 7.0}) {
                const double hz = 440.0 * std::exp2((note + interval - 69.0) / 12.0);
                pluck(out, e * eighth, hz, 2 * eighth, static_cast<std::uint32_t>(e * 2 + (interval > 0 ? 1 : 0)));
            }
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


    /// `x` through a stage of `Stage`, its spec `at(fraction)` every 64 frames, ramped.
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

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_drive DIR\n");
        return 2;
    }
    const std::string dir  = argv[1];
    const auto        file = [&dir](const char* name) { return dir + "/" + name; };

    const auto overdrive = [](double f) {
        cattools::overdrive_spec s{};
        s.drive     = 0.1 + 0.85 * f;
        s.body      = 0.3;
        s.asymmetry = 0.3;
        s.smooth    = 50.0;
        return s;
    };
    const auto fuzz = [](double f) {
        cattools::fuzz_spec s{};
        s.gain   = 0.3 + 0.7 * f;
        s.edge   = f;
        s.smooth = 50.0;
        return s;
    };
    const auto driven = [](double f) {
        cattools::svf_driven_spec s{};
        s.order     = 4;
        s.frequency = 300.0 * std::exp2(4.0 * (f < 0.5 ? f : 1.0 - f));
        s.resonance = 0.9;
        s.drive     = 12.0;
        return s;
    };

    const std::vector<float> strings = riff();
    const bool               ok =
        cattools_tools::write_wav(file("14_overdrive.wav"),
                                  swept<cattools::overdrive_stage<float, 1>>(strings, overdrive))
        && cattools_tools::write_wav(file("15_fuzz.wav"), swept<cattools::fuzz_stage<float, 1>>(strings, fuzz))
        && cattools_tools::write_wav(file("16_svf_driven.wav"),
                                     swept<cattools::svf_driven_stage<float, 1>>(saws(6.0), driven));
    return ok ? 0 : 1;
}
