/// @file render_tape.cpp
/// @brief Renders tap.stammer~ and tap.scrub~ to WAV files.
///
/// `render_tape DIR` writes three files into DIR, 48 kHz, 16-bit, each object in `float` through its
/// host, over storage the renderer supplies; the first two mono, the third stereo. The material is a TR-808 beat at 120
/// beats a minute (the kick on one, three and the and of three, the snare on two and four, the closed hat on the
/// eighths) under plucked sixteenths, two detuned saws a note, decaying over 150 ms, up an A minor
/// arpeggio.
///
/// `25_stammer.wav`: two bars as recorded; four bars stuttered on a grid of sixteenths, half the
/// points firing, a slice of up to a quarter of the step repeated up to four times, a quarter of the
/// repeats backward; and four bars on a grid of eighths, eight in ten firing, half backward, a slice
/// reaching up to half a second back.
///
/// `26_scrub.wav`: two seconds at the live edge; three an octave up, 150 ms behind; three an octave
/// down; three frozen 500 ms back, grains of 120 ms four at once, sprayed over 40 ms; three with the
/// recording on and the playhead drifting back at half the rate from 200 ms behind; and three a
/// fifth up with a spray of 30 ms, half grains and half input.
///
/// `27_airport.wav`: two minutes of tap.airport~, seven loops of 17.8 to 30.9 s, each recording in
/// turn one sung "aah" (a small formant choir, three detuned voices with a vibrato that arrives
/// late, swelling over 6.2 s; A3, C4, D4, E4, F4, A4, C5), then held, so the voices drift in and
/// out of coincidence; heard from the first loop's return, through a reverb of 5 s (`reverb.h`),
/// and faded over its last 10 s. Each file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "cattools/airport.h"
#include "cattools/scrub.h"
#include "cattools/stammer.h"
#include "cattools/tr808.h"
#include "reverb.h"
#include "wav.h"

namespace {

    constexpr double      k_rate      = 48000.0;
    constexpr std::size_t k_block     = 64;
    constexpr auto        k_sixteenth = static_cast<std::size_t>(k_rate * 60.0 / 120.0 / 4.0); ///< at 120 bpm
    constexpr std::size_t k_bar       = 16 * k_sixteenth;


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


    /// The beat and the plucked arpeggio, `frames` long.
    std::vector<float> material(std::size_t frames) {
        namespace ct     = cattools::tr808;
        const auto kick  = struck<ct::kick<float>>({1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0.8, 0, 0, 0, 0, 0}, 0, frames);
        const auto snare = struck<ct::snare<float>>({0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0}, 0, frames);
        const auto hat =
            struck<ct::hat<float>>({1, 0, 0.5, 0, 1, 0, 0.5, 0, 1, 0, 0.5, 0, 1, 0, 0.5, 0}, ct::hat_closed, frames);
        const double          notes[] = {57, 60, 64, 69, 72, 69, 64, 60};
        std::array<double, 2> phase{};
        std::vector<float>    x(frames);
        for (std::size_t n = 0; n < frames; ++n) {
            const double note  = notes[(n / k_sixteenth) % 8];
            const double since = static_cast<double>(n % k_sixteenth);
            double       saw   = 0.0;
            for (std::size_t d = 0; d < 2; ++d) {
                phase[d] += 440.0 * std::exp2((note - 69.0) / 12.0) * (d == 0 ? 1.0 : 1.006) / k_rate;
                phase[d] -= std::floor(phase[d]);
                saw += phase[d] - 0.5;
            }
            const double pluck = 0.3 * saw * std::exp(-since / (0.15 * k_rate / 6.9));
            x[n]               = kick[n] + 0.7f * snare[n] + 0.5f * hat[n] + static_cast<float>(pluck);
        }
        return x;
    }


    /// `x` through the host H, prepared with the first of `phrases` over storage of its own, each
    /// later one set where the one before it has had its frames.
    template <typename H, typename Spec>
    std::vector<float> through(const std::vector<float>& x, const std::vector<std::pair<Spec, std::size_t>>& phrases) {
        auto               h = std::make_unique<H>();
        std::vector<float> tape(H::backing_size(phrases.front().first.with_rate_hz(k_rate)));
        if (!h->prepare(phrases.front().first.with_rate_hz(k_rate), catenae::span<float>(tape))) {
            std::printf("cannot prepare\n");
            return {};
        }
        std::vector<float> y(x.size() * H::out_channels);
        std::size_t        at = 0;
        for (const auto& [spec, frames] : phrases) {
            static_cast<void>(h->set(spec.with_rate_hz(k_rate)));
            for (std::size_t end = std::min(at + frames, x.size()); at < end; at += k_block) {
                const std::size_t n = std::min(k_block, end - at);
                static_cast<void>(
                    h->process(catenae::span<const float>(x.data() + at, n),
                               catenae::span<float>(y.data() + (at * H::out_channels), n * H::out_channels)));
            }
        }
        return y;
    }


    std::size_t seconds(double s) {
        return static_cast<std::size_t>(s * k_rate);
    }


    /// The vowel "a" as five formants: centre in Hz, level in dB, width in Hz. The tenor and alto
    /// rows of the singing-synthesis tables in the Csound manual's formant appendix, after Klatt.
    struct formant {
        double hz;
        double level_db;
        double width;
    };

    constexpr std::array<formant, 5> k_tenor_a{{{650.0, 0.0, 80.0},
                                                {1080.0, -6.0, 90.0},
                                                {2650.0, -7.0, 120.0},
                                                {2900.0, -8.0, 130.0},
                                                {3250.0, -22.0, 140.0}}};
    constexpr std::array<formant, 5> k_alto_a{{{800.0, 0.0, 80.0},
                                               {1150.0, -4.0, 90.0},
                                               {2800.0, -20.0, 120.0},
                                               {3500.0, -36.0, 130.0},
                                               {4950.0, -60.0, 140.0}}};
    constexpr double                 k_pi = 3.14159265358979323846;


    /// The vowel's envelope at `f`: a peak at each formant's centre, its width the spread.
    double vowel_gain(double f, const std::array<formant, 5>& table) {
        double g = 0.0;
        for (const formant& p : table) {
            const double d = (f - p.hz) / p.width;
            g += std::pow(10.0, p.level_db * 0.05) * std::exp(-0.5 * d * d);
        }
        return g;
    }


    /// One sustained sung note, after TapTools' render (`tools/render/eno_render.cpp`): harmonics
    /// falling as 1/k shaped by the vowel, three unison voices a few cents apart, each with its own
    /// vibrato, which grows over the first 1.2 s, under a sine-squared swell.
    class sung_note {
      public:
        sung_note(double hz, double duration, const std::array<formant, 5>& table, std::uint32_t seed)
        : m_f0(hz)
        , m_duration(duration) {
            const int harmonics = std::min(40, static_cast<int>(16000.0 / hz));
            double    norm      = 0.0;
            for (int k = 1; k <= harmonics; ++k) {
                const double a = vowel_gain(static_cast<double>(k) * hz, table) / static_cast<double>(k);
                m_amp.push_back(a);
                norm += a;
            }
            for (double& a : m_amp) {
                a /= norm;
            }
            for (std::size_t v = 0; v < k_voices; ++v) {
                seed          = seed * 1664525u + 1013904223u;
                m_detune[v]   = std::exp2((static_cast<double>(v) - 1.0) * 5.5 / 1200.0 + uniform(seed) * 1.5 / 1200.0);
                m_vib_rate[v] = 4.8 + 0.35 * static_cast<double>(v) + 0.2 * uniform(seed);
                m_vib_phase[v] = 0.5 * (uniform(seed) + 1.0);
            }
        }

        /// The note `t` seconds after it starts.
        double operator()(double t) const {
            if (t < 0.0 || t >= m_duration) {
                return 0.0;
            }
            const double swell = std::pow(std::sin(k_pi * std::min(t / (0.7 * m_duration), 1.0)), 2.0);
            const double warm  = std::min(t / 1.2, 1.0);
            double       sum   = 0.0;
            for (std::size_t v = 0; v < k_voices; ++v) {
                const double f0    = m_f0 * m_detune[v];
                const double depth = 0.0035 * warm; // about 6 cents at its peak
                // The phase of a sinusoidally modulated oscillator, in closed form.
                const double phase = f0 * t
                                     - depth * f0 / m_vib_rate[v]
                                           * (std::cos(2.0 * k_pi * (m_vib_rate[v] * t + m_vib_phase[v]))
                                              - std::cos(2.0 * k_pi * m_vib_phase[v]))
                                           / (2.0 * k_pi);
                for (std::size_t k = 0; k < m_amp.size(); ++k) {
                    sum += m_amp[k] * std::sin(2.0 * k_pi * static_cast<double>(k + 1) * phase);
                }
            }
            return swell * sum / static_cast<double>(k_voices);
        }

      private:
        static constexpr std::size_t k_voices = 3;

        static double uniform(std::uint32_t s) {
            return (static_cast<double>(s) / 2147483648.0) - 1.0;
        }

        double                       m_f0;
        double                       m_duration;
        std::vector<double>          m_amp;
        std::array<double, k_voices> m_detune{};
        std::array<double, k_voices> m_vib_rate{};
        std::array<double, k_voices> m_vib_phase{};
    };


    /// The loops' lengths, their notes and their places, as TapTools' render has them.
    constexpr std::array<double, 7> k_loop_seconds{17.8, 19.1, 21.3, 23.9, 26.2, 28.7, 30.9};
    constexpr std::array<double, 7> k_loop_midi{57, 60, 62, 64, 65, 69, 72}; // A3 C4 D4 E4 F4 A4 C5
    constexpr std::array<double, 7> k_loop_pan{-0.8, 0.8, -0.45, 0.45, -0.15, 0.15, 0.0};
    constexpr double                k_take  = 7.0; ///< seconds each loop's record gate is open
    constexpr double                k_onset = 0.3; ///< the note's start within its take
    constexpr double                k_sung  = 6.2; ///< the note's length, ended before the gate closes


    /// The seven sung notes, one in each take; lower ones the tenor's vowel, upper the alto's.
    std::vector<float> voices(std::size_t frames) {
        std::vector<float> x(frames, 0.0f);
        for (std::size_t k = 0; k < 7; ++k) {
            const double    hz = 440.0 * std::exp2((k_loop_midi[k] - 69.0) / 12.0);
            const sung_note note(hz, k_sung, k_loop_midi[k] < 63.0 ? k_tenor_a : k_alto_a,
                                 1978u + 17u * static_cast<std::uint32_t>(k));
            const auto      start = seconds(k_take * static_cast<double>(k) + k_onset);
            for (std::size_t i = 0; i < seconds(k_sung) && start + i < frames; ++i) {
                x[start + i] += static_cast<float>(0.85 * note(static_cast<double>(i) / k_rate));
            }
        }
        return x;
    }


    /// `dry`, stereo, through the reverb, from frame `from` for `frames`, the last 10 s faded.
    std::vector<float> in_the_room(const std::vector<float>& dry, std::size_t from, std::size_t frames) {
        cattools_tools::fdn_reverb room(k_rate, 5.0, 0.35, 0.025);
        std::vector<float>         y(2 * frames);
        const std::size_t          fade = seconds(10.0);
        for (std::size_t n = 0; n < frames; ++n) {
            const double l     = static_cast<double>(dry[2 * (from + n)]);
            const double r     = static_cast<double>(dry[2 * (from + n) + 1]);
            double       wet_l = 0.0;
            double       wet_r = 0.0;
            room.frame(l, r, wet_l, wet_r);
            const double gain = n + fade < frames ? 1.0 : static_cast<double>(frames - n) / static_cast<double>(fade);
            y[2 * n]          = static_cast<float>(gain * (0.8 * l + 0.55 * wet_l));
            y[2 * n + 1]      = static_cast<float>(gain * (0.8 * r + 0.55 * wet_r));
        }
        return y;
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_tape DIR\n");
        return 2;
    }
    const std::string dir = argv[1];

    cattools::stammer_spec plain{};
    plain.density = 0.0;
    cattools::stammer_spec sixteenths{};
    sixteenths.step    = 125.0;
    sixteenths.density = 0.5;
    cattools::stammer_spec eighths{};
    eighths.step         = 250.0;
    eighths.density      = 0.8;
    eighths.reverse      = 0.5;
    eighths.divisions    = 2;
    eighths.jump         = 500.0;
    const auto stammered = through<cattools::stammer<float>>(
        material(10 * k_bar), std::vector<std::pair<cattools::stammer_spec, std::size_t>>{
                                  {plain, 2 * k_bar}, {sixteenths, 4 * k_bar}, {eighths, 4 * k_bar}});

    cattools::scrub_spec live{};
    cattools::scrub_spec up{};
    up.position               = 150.0;
    up.pitch                  = 12.0;
    cattools::scrub_spec down = up;
    down.pitch                = -12.0;
    cattools::scrub_spec hold{};
    hold.freeze   = true;
    hold.position = 500.0;
    hold.size     = 120.0;
    hold.overlap  = 4;
    hold.spray    = 40.0;
    cattools::scrub_spec back{};
    back.position = 200.0;
    back.drift    = -0.5;
    cattools::scrub_spec fifth{};
    fifth.position      = 150.0;
    fifth.pitch         = 7.0;
    fifth.spray         = 30.0;
    fifth.mix           = 50.0;
    const auto scrubbed = through<cattools::scrub<float>>(
        material(seconds(17.0)), std::vector<std::pair<cattools::scrub_spec, std::size_t>>{{live, seconds(2.0)},
                                                                                           {up, seconds(3.0)},
                                                                                           {down, seconds(3.0)},
                                                                                           {hold, seconds(3.0)},
                                                                                           {back, seconds(3.0)},
                                                                                           {fifth, seconds(3.0)}});

    // Seven long loops of unequal lengths, each recording one sung note in turn, then all held and
    // playing on; heard from the first loop's return.
    cattools::airport_spec bank{};
    bank.loops    = 7;
    bank.max_loop = 31.0;
    for (std::size_t k = 0; k < 7; ++k) {
        const double darken = k % 2 == 1 ? 5000.0 : 20000.0; // a little tape on every other loop
        bank.lane[k]        = {k_loop_seconds[k], 0.45, k_loop_pan[k], darken, false};
    }
    std::vector<std::pair<cattools::airport_spec, std::size_t>> takes;
    for (std::size_t k = 0; k < 7; ++k) {
        cattools::airport_spec take = bank;
        take.lane[k].record         = true;
        takes.emplace_back(take, seconds(k_take));
    }
    const std::size_t heard = seconds(120.0);
    const std::size_t from  = seconds(k_loop_seconds[0]);
    takes.emplace_back(bank, from + heard);
    const auto looped = in_the_room(through<cattools::airport<float>>(voices(from + heard), takes), from, heard);

    const bool ok = cattools_tools::write_wav(dir + "/25_stammer.wav", stammered)
                    && cattools_tools::write_wav(dir + "/26_scrub.wav", scrubbed)
                    && cattools_tools::write_wav(dir + "/27_airport.wav", looped, 2);
    return ok ? 0 : 1;
}
