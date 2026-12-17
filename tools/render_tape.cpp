/// @file render_tape.cpp
/// @brief Renders tap.stammer~ and tap.scrub~ to WAV files.
///
/// `render_tape DIR` writes two files into DIR, 48 kHz, 16-bit mono, each object in `float` through
/// its host, over storage the renderer supplies. The material is a TR-808 beat at 120 beats a minute
/// (the kick on one, three and the and of three, the snare on two and four, the closed hat on the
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
/// fifth up with a spray of 30 ms, half grains and half input. Each file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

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
        std::vector<float> y(x.size());
        std::size_t        at = 0;
        for (const auto& [spec, frames] : phrases) {
            static_cast<void>(h->set(spec.with_rate_hz(k_rate)));
            for (std::size_t end = std::min(at + frames, x.size()); at < end; at += k_block) {
                const std::size_t n = std::min(k_block, end - at);
                static_cast<void>(
                    h->process(catenae::span<const float>(x.data() + at, n), catenae::span<float>(y.data() + at, n)));
            }
        }
        return y;
    }


    std::size_t seconds(double s) {
        return static_cast<std::size_t>(s * k_rate);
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

    const bool ok = cattools_tools::write_wav(dir + "/25_stammer.wav", stammered)
                    && cattools_tools::write_wav(dir + "/26_scrub.wav", scrubbed);
    return ok ? 0 : 1;
}
