/// @file compare_with_taptools.cpp
/// @brief CatTools' objects against TapTools' own kernels, sample for sample.
///
/// Runs each part's scenarios (`svf.cpp`, `tr808.cpp`, `ladders.cpp`, `tb303.cpp`,
/// `distortions.cpp`, `spectral.cpp`, `envelopes.cpp`, `autowah.cpp`, `ondes.cpp`, `step_seq.cpp`,
/// `vco.cpp`, `buffers.cpp`, `tapes.cpp`, `delays.cpp`) and prints the count failing, which CTest
/// reads.
//
// Copyright 2026 Timothy Place

#include <cstdio>

#include "compare.h"

int main() {
    const int failing =
        cattools_compare::compare_svf() + cattools_compare::compare_tr808() + cattools_compare::compare_ladders()
        + cattools_compare::compare_tb303() + cattools_compare::compare_distortions()
        + cattools_compare::compare_spectral() + cattools_compare::compare_envelopes()
        + cattools_compare::compare_autowah() + cattools_compare::compare_ondes() + cattools_compare::compare_step_seq()
        + cattools_compare::compare_vco() + cattools_compare::compare_buffers() + cattools_compare::compare_tapes()
        + cattools_compare::compare_delays() + cattools_compare::compare_tapecho();
    std::printf("CATTOOLS_COMPARE scenarios_failing=%d\n", failing);
    return failing == 0 ? 0 : 1;
}
