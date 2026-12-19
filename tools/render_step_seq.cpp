/// @file render_step_seq.cpp
/// @brief Renders tap.808.seq~ and tap.303.seq~ playing the voices, to a WAV file.
///
/// `render_step_seq DIR` writes `23_step_seq.wav` into DIR, 48 kHz, 16-bit mono: eight bars at
/// 120 beats a minute, every row clocked by one phase rising a cycle a bar, each row a catenae
/// chain into its voice in `float`: `trigger_row_stage | tr808::kick`, the snare's and the clap's
/// rows likewise, and `note_row_stage | tb303`. Bars 1 to 4 are straight; before bar 5 each row's
/// swing is set to 2/3 and the line's second pattern recalled at the cycle, so it takes over on
/// bar 5's downbeat; bars 7 and 8 transpose the line up 5. The mix is the kick at 1, the snare
/// at 0.6, the clap at 0.5 and the line at 0.5; the file's peak is -1 dBFS.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "cattools/step_seq.h"
#include "cattools/tb303.h"
#include "cattools/tr808.h"
#include "wav.h"

namespace {

    constexpr double      k_rate  = 48000.0;
    constexpr std::size_t k_block = 64;
    constexpr std::size_t k_bar   = 96000; ///< frames a bar at 120 beats a minute
    constexpr std::size_t k_bars  = 8;

    namespace ct = cattools::tr808;


    cattools::trigger_row_spec row(std::initializer_list<int> steps, std::initializer_list<int> accents) {
        cattools::trigger_row_spec s{};
        for (const int i : steps) {
            s.steps[static_cast<std::size_t>(i)].velocity = 0.01; // the plain trigger, accent at 0
        }
        for (const int i : accents) {
            s.steps[static_cast<std::size_t>(i)].velocity = 0.5;
        }
        return s;
    }


    /// The chain `row | voice` over the phase, its row's spec `at(bar)` from each bar on, the row's
    /// design kept in `design`, which the row views.
    template <typename Chain, typename Design, typename At>
    std::vector<float> play(Chain chain, Design& design, const std::vector<float>& phase, At at) {
        auto st = std::make_unique<catenae::state_of<Chain>>();
        auto ws = std::make_unique<catenae::workspace_of<Chain>>();
        chain.reset(*st);
        std::vector<float> out(phase.size()); // a voice's one channel
        for (std::size_t from = 0; from < phase.size(); from += k_block) {
            if (from % k_bar == 0) {
                design = *Design::from_spec((at(from / k_bar)).with_rate_hz(k_rate));
                catenae::apply_design<0>(chain, design);
            }
            static_cast<void>(chain.process(*st, *ws, catenae::span<const float>(phase.data() + from, k_block),
                                            catenae::span<float>(out.data() + from, k_block)));
        }
        return out;
    }

} // namespace


int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: render_step_seq DIR\n");
        return 2;
    }
    const std::string  dir    = argv[1];
    const std::size_t  frames = k_bars * k_bar;
    std::vector<float> phase(frames);
    for (std::size_t n = 0; n < frames; ++n) {
        phase[n] = static_cast<float>(static_cast<double>(n % k_bar) / static_cast<double>(k_bar));
    }
    const auto swung = [](cattools::trigger_row_spec s, std::size_t bar) {
        s.swing = bar >= 4 ? 2.0 / 3.0 : 0.0;
        return s;
    };

    cattools::trigger_row_design<float> kick_design{};
    cattools::trigger_row_design<float> snare_design{};
    cattools::trigger_row_design<float> clap_design{};
    const auto                          kick_row  = row({0, 6, 10}, {0, 8});
    const auto                          snare_row = row({12, 15}, {4});
    const auto                          clap_row  = row({}, {4, 12});

    const auto kick =
        play(catenae::chain(*cattools::trigger_row_stage<float>::from_spec(kick_row.with_rate_hz(k_rate), kick_design))
                 | *ct::kick<float>::from_spec(ct::kick_spec{}.with_rate_hz(k_rate)),
             kick_design, phase, [&](std::size_t bar) { return swung(kick_row, bar); });
    const auto snare = play(
        catenae::chain(*cattools::trigger_row_stage<float>::from_spec(snare_row.with_rate_hz(k_rate), snare_design))
            | *ct::snare<float>::from_spec(ct::snare_spec{}.with_rate_hz(k_rate)),
        snare_design, phase, [&](std::size_t bar) { return swung(snare_row, bar); });
    const auto clap =
        play(catenae::chain(*cattools::trigger_row_stage<float>::from_spec(clap_row.with_rate_hz(k_rate), clap_design))
                 | *ct::clap<float>::from_spec(ct::clap_spec{}.with_rate_hz(k_rate)),
             clap_design, phase, [&](std::size_t bar) { return swung(clap_row, bar); });

    // The line: sixteen steps, a note, its gate, accent and slide; a second pattern for bars 5 on.
    cattools::note_row_spec a{};
    const double            notes_a[16] = {36, 36, 48, 36, 39, 36, 51, 48, 43, 36, 46, 36, 41, 39, 48, 36};
    const char*             kind_a      = "x.ax.xas.xa.sxax"; // x a note, a accented, s slid, . a rest
    cattools::note_row_spec b{};
    const double            notes_b[16] = {33, 45, 33, 43, 33, 40, 41, 33, 45, 33, 43, 45, 48, 33, 31, 33};
    const char*             kind_b      = "xaxsx.sxaxsx.axs";
    for (std::size_t i = 0; i < 16; ++i) {
        a.steps[i] = {notes_a[i], kind_a[i] != '.', kind_a[i] == 'a', kind_a[i] == 's'};
        b.steps[i] = {notes_b[i], kind_b[i] != '.', kind_b[i] == 'a', kind_b[i] == 's'};
    }
    cattools::seq_slots<cattools::note_row_spec> slots;
    slots.store(1, b);
    cattools::note_row_design<float> line_design{};
    cattools::tb303_spec             voice{};
    voice.cutoff    = 600.0;
    voice.resonance = 0.8;
    voice.envmod    = 0.6;
    const auto line = play(
        catenae::chain(*cattools::note_row_stage<float>::from_spec(a.with_rate_hz(k_rate), line_design))
            | *cattools::tb303<float>::from_spec(voice.with_rate_hz(k_rate)),
        line_design, phase, [&](std::size_t bar) {
            cattools::note_row_spec s =
                bar >= 4 ? slots.recall(1, a, bar == 4 ? cattools::seq_apply::cycle : cattools::seq_apply::now) : a;
            s.swing     = bar >= 4 ? 2.0 / 3.0 : 0.0;
            s.transpose = bar >= 6 ? 5.0 : 0.0;
            return s;
        });

    std::vector<float> out(frames);
    for (std::size_t n = 0; n < frames; ++n) {
        out[n] = kick[n] + 0.6f * snare[n] + 0.5f * clap[n] + 0.5f * line[n];
    }
    return cattools_tools::write_wav(dir + "/23_step_seq.wav", out) ? 0 : 1;
}
