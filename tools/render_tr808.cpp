/// @file render_tr808.cpp
/// @brief Renders the TR-808 voices to WAV files: each voice alone, then a beat of all of them.
///
/// `render_tr808 DIR` writes `samples/`'s ten files into DIR: 48 kHz, 16-bit mono, each voice in
/// `float` as a stage over a trigger signal, every hit at its frame. Each file is scaled so that
/// its peak is -1 dBFS, so the files' levels are not the voices' against each other; within a file
/// they are.
//
// Copyright 2026 Timothy Place

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>

#include "cattools/tr808.h"

namespace {

    namespace ct = cattools::tr808;

    constexpr double k_rate = 48000.0;


    /// A trigger: at `at` seconds, with `accent`, on input `which`.
    struct hit {
        double      at;
        double      accent;
        std::size_t which;
    };


    std::size_t frames_of(double seconds) {
        return static_cast<std::size_t>(seconds * k_rate);
    }


    /// The voice V of `spec` over `seconds`, fired by `hits`.
    template <typename V>
    std::vector<float> render(const typename V::spec_type& spec, const std::vector<hit>& hits, double seconds) {
        const auto made = V::make(spec, k_rate);
        if (!made) {
            std::printf("a spec was refused\n");
            return std::vector<float>(frames_of(seconds), 0.0f);
        }
        V                 stage = *made;
        typename V::state st{};
        stage.reset(st);
        const std::size_t  frames = frames_of(seconds);
        std::vector<float> in(frames * V::triggers, 0.0f);
        std::vector<float> out(frames);
        for (const hit& h : hits) {
            const std::size_t f = frames_of(h.at);
            if (f < frames) {
                in[f * V::triggers + h.which] = static_cast<float>(h.accent);
            }
        }
        catenae::no_workspace none{};
        for (std::size_t at = 0; at < frames; at += 64) {
            const std::size_t n = std::min<std::size_t>(64, frames - at);
            static_cast<void>(stage.run(st, none,
                                        catenae::span<const float>(in.data() + at * V::triggers, n * V::triggers),
                                        catenae::span<float>(out.data() + at, n)));
        }
        return out;
    }


    void put(std::FILE* f, std::uint32_t v, int bytes) {
        for (int b = 0; b < bytes; ++b) {
            std::fputc(static_cast<int>((v >> (8 * b)) & 0xffu), f);
        }
    }


    /// `x` as a 16-bit WAV file at `path`, its peak at -1 dBFS.
    bool write_wav(const std::string& path, const std::vector<float>& x) {
        float pk = 0.0f;
        for (const float v : x) {
            pk = std::max(pk, std::fabs(v));
        }
        const float g = pk > 0.0f ? 0.89f / pk : 1.0f;
        std::FILE*  f = std::fopen(path.c_str(), "wb");
        if (f == nullptr) {
            std::printf("cannot write %s\n", path.c_str());
            return false;
        }
        const auto n     = static_cast<std::uint32_t>(x.size());
        const auto bytes = n * 2u;
        std::fputs("RIFF", f);
        put(f, 36u + bytes, 4);
        std::fputs("WAVEfmt ", f);
        put(f, 16u, 4);
        put(f, 1u, 2); // PCM
        put(f, 1u, 2); // mono
        put(f, 48000u, 4);
        put(f, 96000u, 4);
        put(f, 2u, 2);
        put(f, 16u, 2);
        std::fputs("data", f);
        put(f, bytes, 4);
        for (const float v : x) {
            const float s = std::clamp(v * g, -1.0f, 1.0f);
            const auto  q = static_cast<std::int16_t>(std::lround(s * 32767.0f));
            put(f, static_cast<std::uint16_t>(q), 2);
        }
        std::fclose(f);
        std::printf("%s %.2f s\n", path.c_str(), static_cast<double>(n) / k_rate);
        return true;
    }


    std::vector<float> concat(std::initializer_list<std::vector<float>> parts) {
        std::vector<float> out;
        for (const auto& p : parts) {
            out.insert(out.end(), p.begin(), p.end());
        }
        return out;
    }


    ct::kick_spec kick(double decay, double tone, double tuning) {
        ct::kick_spec s{};
        s.decay  = decay;
        s.tone   = tone;
        s.tuning = tuning;
        return s;
    }


    ct::snare_spec snare(double tone, double snappy) {
        ct::snare_spec s{};
        s.tone   = tone;
        s.snappy = snappy;
        return s;
    }


    ct::tom_spec tom(ct::tom_size size, ct::tom_model model) {
        ct::tom_spec s{};
        s.size  = size;
        s.model = model;
        return s;
    }


    /// Four bars of 16 steps at 100 BPM, every voice in its place, ending on a fill and a crash.
    std::vector<float> beat() {
        constexpr double step = 60.0 / 100.0 / 4.0;
        constexpr int    bars = 4;
        const double     secs = step * 16.0 * bars + 2.0;
        std::vector<hit> kicks, snares, claps, rims, hats, bells, cymbals, toms_lo, toms_mid, toms_hi, congas;
        for (int b = 0; b < bars; ++b) {
            const auto at = [b](int s) { return static_cast<double>(b * 16 + s) * step; };
            kicks.push_back({at(0), 1.0, 0});
            kicks.push_back({at(10), 1.0, 0});
            if (b % 2 == 1) {
                kicks.push_back({at(7), 0.6, 0});
            }
            snares.push_back({at(4), 1.0, 0});
            snares.push_back({at(12), 0.7, 0});
            claps.push_back({at(12), 1.0, 0});
            for (int s = 0; s < 16; s += 2) {
                if (s == 14) {
                    hats.push_back({at(s), 1.0, ct::hat_open});
                }
                else {
                    hats.push_back({at(s), s % 4 == 0 ? 1.0 : 0.55, ct::hat_closed});
                }
            }
            rims.push_back({at(3), 0.8, 0});
            rims.push_back({at(11), 0.6, 0});
            if (b % 2 == 0) {
                bells.push_back({at(6), 0.7, 0});
            }
            if (b < 3) {
                congas.push_back({at(9), 0.6, 0});
            }
        }
        const double last = 3.0 * 16.0 * step;
        toms_hi.push_back({last + 12.0 * step, 1.0, 0});
        toms_hi.push_back({last + 13.0 * step, 1.0, 0});
        toms_mid.push_back({last + 14.0 * step, 1.0, 0});
        toms_lo.push_back({last + 15.0 * step, 1.0, 0});
        cymbals.push_back({0.0, 1.0, 0});
        cymbals.push_back({bars * 16.0 * step, 1.0, 0});
        kicks.push_back({bars * 16.0 * step, 1.0, 0});

        ct::hat_spec hs{};
        hs.decay = 0.4;
        struct part {
            std::vector<float> x;
            float              gain;
        };
        const std::vector<part> parts = {
            {render<ct::kick<float>>(kick(0.6, 0.5, 1.0), kicks, secs), 1.0f},
            {render<ct::snare<float>>({}, snares, secs), 0.7f},
            {render<ct::clap<float>>({}, claps, secs), 0.45f},
            {render<ct::rim<float>>({}, rims, secs), 0.35f},
            {render<ct::hat<float>>(hs, hats, secs), 0.5f},
            {render<ct::cowbell<float>>({}, bells, secs), 0.3f},
            {render<ct::cymbal<float>>(ct::cymbal_spec{0.5, 0.7}, cymbals, secs), 0.4f},
            {render<ct::tom<float>>(tom(ct::tom_size::high, ct::tom_model::tom), toms_hi, secs), 0.7f},
            {render<ct::tom<float>>(tom(ct::tom_size::mid, ct::tom_model::tom), toms_mid, secs), 0.7f},
            {render<ct::tom<float>>(tom(ct::tom_size::low, ct::tom_model::tom), toms_lo, secs), 0.7f},
            {render<ct::tom<float>>(tom(ct::tom_size::mid, ct::tom_model::conga), congas, secs), 0.45f},
        };
        std::vector<float> mix(parts[0].x.size(), 0.0f);
        for (const part& p : parts) {
            for (std::size_t n = 0; n < mix.size(); ++n) {
                mix[n] += p.gain * p.x[n];
            }
        }
        return mix;
    }

} // namespace


int main(int argc, char** argv) {
    const std::string      dir  = argc > 1 ? argv[1] : ".";
    const auto             file = [&dir](const char* name) { return dir + "/" + name; };
    const std::vector<hit> four = {{0.0, 1.0, 0}, {0.3, 0.6, 0}, {0.6, 1.0, 0}, {0.75, 1.0, 0}};
    ct::hat_spec           hs{};
    hs.decay = 0.7;

    bool ok = write_wav(file("00_beat.wav"), beat());
    ok      = ok
         && write_wav(file("01_kick.wav"),
                      concat({render<ct::kick<float>>(kick(0.5, 0.5, 1.0), {{0.0, 1.0, 0}, {0.8, 0.4, 0}}, 1.6),
                              render<ct::kick<float>>(kick(0.15, 0.9, 1.0), {{0.0, 1.0, 0}}, 0.6),
                              render<ct::kick<float>>(kick(1.0, 0.3, 1.0), {{0.0, 1.0, 0}}, 3.0),
                              render<ct::kick<float>>(kick(0.6, 0.5, 0.75), {{0.0, 1.0, 0}}, 1.8)}));
    ok = ok
         && write_wav(file("02_snare.wav"),
                      concat({render<ct::snare<float>>(snare(0.5, 0.5), {{0.0, 1.0, 0}, {0.5, 0.4, 0}}, 1.0),
                              render<ct::snare<float>>(snare(0.1, 1.0), {{0.0, 1.0, 0}}, 0.6),
                              render<ct::snare<float>>(snare(0.9, 0.2), {{0.0, 1.0, 0}}, 0.6)}));
    ok = ok
         && write_wav(
             file("03_toms.wav"),
             concat({render<ct::tom<float>>(tom(ct::tom_size::high, ct::tom_model::tom), {{0.0, 1.0, 0}}, 0.6),
                     render<ct::tom<float>>(tom(ct::tom_size::mid, ct::tom_model::tom), {{0.0, 1.0, 0}}, 0.7),
                     render<ct::tom<float>>(tom(ct::tom_size::low, ct::tom_model::tom), {{0.0, 1.0, 0}}, 1.0)}));
    ok = ok
         && write_wav(
             file("04_congas.wav"),
             concat({render<ct::tom<float>>(tom(ct::tom_size::high, ct::tom_model::conga), {{0.0, 1.0, 0}}, 0.4),
                     render<ct::tom<float>>(tom(ct::tom_size::mid, ct::tom_model::conga), {{0.0, 1.0, 0}}, 0.4),
                     render<ct::tom<float>>(tom(ct::tom_size::low, ct::tom_model::conga), {{0.0, 1.0, 0}}, 0.7)}));
    ok = ok
         && write_wav(file("05_rimshot_claves.wav"),
                      concat({render<ct::rim<float>>(ct::rim_spec{ct::rim_model::rimshot}, four, 1.2),
                              render<ct::rim<float>>(ct::rim_spec{ct::rim_model::claves}, four, 1.2)}));
    ok = ok
         && write_wav(
             file("06_clap_maracas.wav"),
             concat({render<ct::clap<float>>(ct::clap_spec{ct::clap_model::clap}, {{0.0, 1.0, 0}, {0.6, 0.5, 0}}, 1.2),
                     render<ct::clap<float>>(ct::clap_spec{ct::clap_model::maracas}, four, 1.0)}));
    ok = ok && write_wav(file("07_cowbell.wav"), render<ct::cowbell<float>>(ct::cowbell_spec{}, four, 1.5));
    // Closed, a softer closed, open, an open choked by a closed hit 80 ms on, then a long open.
    ok = ok
         && write_wav(file("08_hihat.wav"), render<ct::hat<float>>(hs,
                                                                   {{0.0, 1.0, ct::hat_closed},
                                                                    {0.25, 0.6, ct::hat_closed},
                                                                    {0.5, 1.0, ct::hat_open},
                                                                    {1.0, 1.0, ct::hat_open},
                                                                    {1.08, 1.0, ct::hat_closed},
                                                                    {1.5, 1.0, ct::hat_open}},
                                                                   2.2));
    ok = ok
         && write_wav(file("09_cymbal.wav"),
                      concat({render<ct::cymbal<float>>(ct::cymbal_spec{0.5, 0.5}, {{0.0, 1.0, 0}}, 1.5),
                              render<ct::cymbal<float>>(ct::cymbal_spec{0.8, 1.0}, {{0.0, 1.0, 0}}, 2.5)}));
    return ok ? 0 : 1;
}
