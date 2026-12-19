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
/// voicing driven 12 dB, the resonance at 0.8, its output 9 dB down. Then a sixth of four bars:
/// held chords of three notes, one a bar, through the filter keyed by catenae's key, the key a beat
/// of the TR-808's kick, snare and closed hat (`cattools/tr808.h`, in `float` over their trigger
/// signals), the voicing at 6 dB of sensitivity, a decay of 180 ms, the bias at 250 Hz, a range of
/// 3.5 octaves and the resonance at 0.8; the beat is not heard for two bars and is under the
/// chords at half its level for the last two. The file's peak is -1 dBFS.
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
#include "cattools/tr808.h"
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


    constexpr double k_pad[4][3] = {{52, 56, 59}, {57, 60, 64}, {50, 57, 62}, {52, 59, 64}}; ///< MIDI


    /// Held chords of three notes, one a bar from `k_pad`, `frames` long, two detuned saws a note.
    std::vector<float> held(std::size_t frames, std::array<double, 6>& phase) {
        std::vector<float> x(frames, 0.0f);
        for (std::size_t n = 0; n < frames; ++n) {
            const double* c   = k_pad[(n / k_bar) % 4];
            double        sum = 0.0;
            for (std::size_t v = 0; v < 3; ++v) {
                for (std::size_t d = 0; d < 2; ++d) {
                    double&      ph = phase[2 * v + d];
                    const double hz = 440.0 * std::exp2((c[v] - 69.0) / 12.0) * (d == 0 ? 1.0 : 1.006);
                    ph += hz / k_rate;
                    ph -= std::floor(ph);
                    sum += ph - 0.5;
                }
            }
            x[n] = static_cast<float>(0.25 * sum / 3.0);
        }
        return x;
    }


    /// The voice V of its default spec over `frames`, fired at each sixteenth `steps` marks within
    /// a bar with its accent (0 for none), on its trigger input `which`.
    template <typename V>
    std::vector<float> struck(const std::array<double, 16>& steps, std::size_t which, std::size_t frames) {
        auto              voice = *V::from_spec(typename V::spec_type{}.with_rate_hz(k_rate));
        typename V::state st{};
        voice.reset(st);
        std::vector<float> in(frames * V::triggers, 0.0f);
        for (std::size_t f = 0; f < frames; f += k_sixteenth) {
            in[f * V::triggers + which] = static_cast<float>(steps[(f / k_sixteenth) % 16]);
        }
        std::vector<float>    y(frames);
        catenae::no_workspace none{};
        for (std::size_t at = 0; at < frames; at += k_block) {
            const std::size_t n = std::min(k_block, frames - at);
            static_cast<void>(voice.run(st, none,
                                        catenae::span<const float>(in.data() + at * V::triggers, n * V::triggers),
                                        catenae::span<float>(y.data() + at, n)));
        }
        return y;
    }


    /// The 808's beat: the kick on one, three and the and of three, the snare on two and four, the
    /// closed hat on the eighths, `frames` long.
    std::vector<float> beat(std::size_t frames) {
        namespace ct     = cattools::tr808;
        const auto kick  = struck<ct::kick<float>>({1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0.8, 0, 0, 0, 0, 0}, 0, frames);
        const auto snare = struck<ct::snare<float>>({0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0}, 0, frames);
        const auto hat =
            struck<ct::hat<float>>({1, 0, 0.5, 0, 1, 0, 0.5, 0, 1, 0, 0.5, 0, 1, 0, 0.5, 0}, ct::hat_closed, frames);
        std::vector<float> x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            x[n] = kick[n] + 0.7f * snare[n] + 0.5f * hat[n];
        }
        return x;
    }


    /// Four bars of held chords keyed by the 808's beat, then half a bar's ring; the beat under them
    /// for the last two bars.
    std::vector<float> keyed(std::array<double, 6>& phase) {
        cattools::autowah_spec spec = cattools::autowah_factory[0];
        spec.sensitivity            = 6.0;
        spec.decay                  = 180.0;
        spec.bias                   = 250.0;
        spec.range                  = 3.5;
        spec.resonance              = 0.8;

        using stage               = cattools::autowah_stage<float, 1, true>;
        const auto            wah = *stage::from_spec(spec.with_rate_hz(k_rate));
        stage::state          st{};
        catenae::no_workspace none{};
        wah.reset(st);

        const std::size_t        frames = 4 * k_bar + k_bar / 2;
        const std::vector<float> x      = held(frames, phase);
        std::vector<float>       key    = beat(frames);
        std::fill(key.begin() + static_cast<std::ptrdiff_t>(4 * k_bar), key.end(), 0.0f);
        std::vector<float> y(frames);
        for (std::size_t at = 0; at < frames; at += k_block) {
            const std::size_t n = std::min(k_block, frames - at);
            static_cast<void>(wah.run(st, none, catenae::span<const float>(x.data() + at, n),
                                      catenae::span<float>(y.data() + at, n),
                                      catenae::span<const float>(key.data() + at, n)));
        }
        for (std::size_t n = 2 * k_bar; n < frames; ++n) {
            y[n] += 0.5f * key[n];
        }
        return y;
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
    const std::vector<float> k = keyed(phase);
    out.insert(out.end(), k.begin(), k.end());
    return cattools_tools::write_wav(dir + "/21_autowah.wav", out) ? 0 : 1;
}
