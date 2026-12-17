/// @file wav.h
/// @brief A 16-bit mono WAV file at 48 kHz, its peak at -1 dBFS: what the render tools write.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TOOLS_WAV_H
#define CATTOOLS_TOOLS_WAV_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace cattools_tools {

    inline void put(std::FILE* f, std::uint32_t v, int bytes) {
        for (int b = 0; b < bytes; ++b) {
            std::fputc(static_cast<int>((v >> (8 * b)) & 0xffu), f);
        }
    }


    /// `x`, `channels` interleaved samples a frame, as a 16-bit WAV file at `path`, its peak at
    /// -1 dBFS.
    inline bool write_wav(const std::string& path, const std::vector<float>& x, std::uint16_t channels = 1) {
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
        const auto n     = static_cast<std::uint32_t>(x.size() / channels);
        const auto bytes = n * 2u * channels;
        std::fputs("RIFF", f);
        put(f, 36u + bytes, 4);
        std::fputs("WAVEfmt ", f);
        put(f, 16u, 4);
        put(f, 1u, 2); // PCM
        put(f, channels, 2);
        put(f, 48000u, 4);
        put(f, 96000u * channels, 4);
        put(f, 2u * channels, 2);
        put(f, 16u, 2);
        std::fputs("data", f);
        put(f, bytes, 4);
        for (const float v : x) {
            const float s = std::clamp(v * g, -1.0f, 1.0f);
            const auto  q = static_cast<std::int16_t>(std::lround(s * 32767.0f));
            put(f, static_cast<std::uint16_t>(q), 2);
        }
        std::fclose(f);
        std::printf("%s %.2f s\n", path.c_str(), static_cast<double>(n) / 48000.0);
        return true;
    }

} // namespace cattools_tools

#endif // CATTOOLS_TOOLS_WAV_H
