/// @file compare.h
/// @brief What the comparison's parts share: its noise, its distance and each part's entry.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_COMPARE_COMPARE_H
#define CATTOOLS_COMPARE_COMPARE_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace cattools_compare {

    /// The block every scenario runs in.
    constexpr std::size_t k_block = 64;

    /// The largest distance a `double` object may stand from TapTools' `double` kernel.
    constexpr double k_double_bound = 1e-12;


    /// Deterministic noise in [-0.5, 0.5): xorshift64*.
    inline std::vector<double> noise(std::size_t frames) {
        std::vector<double> out(frames);
        std::uint64_t       s = 0x9e3779b97f4a7c15ull;
        for (double& x : out) {
            s ^= s >> 12u;
            s ^= s << 25u;
            s ^= s >> 27u;
            x = static_cast<double>((s * 0x2545f4914f6cdd1dull) >> 11u) / 9007199254740992.0 - 0.5;
        }
        return out;
    }


    /// The largest distance between `a` and `b`, which are as long.
    inline double largest_distance(const std::vector<double>& a, const std::vector<double>& b) {
        double d = 0.0;
        for (std::size_t n = 0; n < a.size(); ++n) {
            d = std::max(d, std::abs(a[n] - b[n]));
        }
        return d;
    }


    /// The svf's scenarios; the count failing.
    int compare_svf();

    /// The TR-808 voices' scenarios; the count failing.
    int compare_tr808();

    /// The ladder's and the diode ladder's scenarios; the count failing.
    int compare_ladders();

    /// The TB-303 voice's scenarios; the count failing.
    int compare_tb303();

    /// The overdrive's, the fuzz's and the svf's driven circuit's scenarios; the count failing.
    int compare_distortions();

    /// tap.nr~'s, tap.spectra~'s and tap.vocoder~'s scenarios; the count failing.
    int compare_spectral();

    /// tap.adsr~'s and tap.vca~'s scenarios; the count failing.
    int compare_envelopes();

    /// tap.autowah~'s scenarios; the count failing.
    int compare_autowah();

    /// The Ondes Martenot's objects' scenarios; the count failing.
    int compare_ondes();

    /// tap.808.seq~'s and tap.303.seq~'s scenarios; the count failing.
    int compare_step_seq();

    /// tap.vco~'s scenarios; the count failing.
    int compare_vco();

    /// tap.stammer~'s and tap.scrub~'s scenarios; the count failing.
    int compare_buffers();

    /// tap.airport~'s and tap.reel~'s scenarios; the count failing.
    int compare_tapes();

    /// tap.delay~'s scenarios; the count failing.
    int compare_delays();
    int compare_tapecho();

} // namespace cattools_compare

#endif // CATTOOLS_COMPARE_COMPARE_H
