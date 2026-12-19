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
/// turn one sung "aah" (`cattools::choir_voice`, six singers, tenors below E4 and altos above,
/// each with their own tuning, drift, wandering vibrato and entry; A3, C4, D4, E4, F4, A4, C5),
/// then held, so the voices drift in and out of coincidence; heard from the first loop's return,
/// through a plate (`cattools::plate_reverb_stage`), and faded over its last 10 s. Each file's peak is -1 dBFS.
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
#include "cattools/choir.h"
#include "cattools/plate_reverb.h"
#include "cattools/scrub.h"
#include "cattools/stammer.h"
#include "cattools/tr808.h"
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


    /// The loops' lengths, their notes and their places, as TapTools' render has them.
    constexpr std::array<double, 7> k_loop_seconds{17.8, 19.1, 21.3, 23.9, 26.2, 28.7, 30.9};
    constexpr std::array<double, 7> k_loop_midi{57, 60, 62, 64, 65, 69, 72}; // A3 C4 D4 E4 F4 A4 C5
    constexpr std::array<double, 7> k_loop_pan{-0.8, 0.8, -0.45, 0.45, -0.15, 0.15, 0.0};
    constexpr double                k_take  = 7.0; ///< seconds each loop's record gate is open
    constexpr double                k_onset = 0.3; ///< the note's start within its take
    constexpr double                k_sung  = 6.2; ///< the note's length, ended before the gate closes


    /// The seven sung notes, one in each take: a choir of six singing "aah" (`choir.h`), the
    /// lower notes tenors and the upper altos, entering over 1.5 s, held, and let go 4.6 s later
    /// over 1.2 s; each take's choir its own seed.
    std::vector<float> voices(std::size_t frames) {
        using voice_type = cattools::choir_voice<float, 1>;
        std::vector<float> x(frames, 0.0f);
        for (std::size_t k = 0; k < 7; ++k) {
            cattools::choir_spec spec;
            spec.frequency_hz = 440.0 * std::exp2((k_loop_midi[k] - 69.0) / 12.0);
            spec.part         = k_loop_midi[k] < 63.0 ? cattools::choir_part::tenor : cattools::choir_part::alto;
            spec.singers      = 6;
            spec.attack       = 1.5;
            spec.release      = 1.2;
            spec.stagger      = 0.4;
            spec.level_db     = -9.0;
            spec.seed         = 1978u + 17u * static_cast<std::uint32_t>(k);
            auto voice        = *voice_type::from_spec(spec.with_rate_hz(k_rate));
            auto st           = std::make_unique<voice_type::state>();
            voice.reset(*st);
            const std::size_t start = seconds(k_take * static_cast<double>(k) + k_onset);
            const std::size_t held  = seconds(k_sung - 1.6);
            const std::size_t sung  = std::min(seconds(k_sung), frames - start);
            for (std::size_t i = 0; i < sung; i += k_block) {
                if (i == held / k_block * k_block) {
                    spec.gate = false;
                    voice.set_design(*voice_type::design_type::from_spec(spec.with_rate_hz(k_rate)));
                }
                const std::size_t n = std::min(k_block, sung - i);
                voice.generate(*st, catenae::span<float>(x.data() + start + i, n));
            }
        }
        return x;
    }


    /// `dry`, stereo, through a plate (`plate_reverb.h`, after Dattorro's), from
    /// frame `from` for `frames`, the last 10 s faded. The plate runs from the start, so its tail
    /// is in the room when the file begins.
    std::vector<float> in_the_room(const std::vector<float>& dry, std::size_t from, std::size_t frames) {
        using plate_type = cattools::plate_reverb_stage<float, 2, 2>;
        cattools::plate_reverb_spec spec;
        spec.decay                  = 0.88;
        spec.damping                = 0.35;
        spec.bandwidth              = 0.6;
        spec.predelay               = 0.03;
        spec.mod_depth_ms           = 0.0; // a still tank: the singers' own wander is the movement
        auto                  plate = *plate_type::from_spec(spec.with_rate_hz(k_rate));
        auto                  st    = std::make_unique<plate_type::state>();
        std::vector<float>    lines(plate.backing_size());
        catenae::no_workspace none{};
        plate.reset(*st, catenae::span<float>(lines));
        const std::size_t  total = from + frames;
        std::vector<float> wet(2 * total);
        for (std::size_t n = 0; n < total; n += k_block) {
            const std::size_t k = std::min(k_block, total - n);
            plate.run(*st, none, catenae::span<const float>(dry.data() + 2 * n, 2 * k),
                      catenae::span<float>(wet.data() + 2 * n, 2 * k));
        }
        std::vector<float> y(2 * frames);
        const std::size_t  fade = seconds(10.0);
        for (std::size_t n = 0; n < frames; ++n) {
            const double gain = n + fade < frames ? 1.0 : static_cast<double>(frames - n) / static_cast<double>(fade);
            for (std::size_t c = 0; c < 2; ++c) {
                const std::size_t at = 2 * (from + n) + c;
                y[2 * n + c]         = static_cast<float>(
                    gain * (0.75 * static_cast<double>(dry[at]) + 0.6 * static_cast<double>(wet[at])));
            }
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
