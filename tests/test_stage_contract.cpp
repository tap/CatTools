//
// Copyright 2026 Timothy Place

/// @file
/// Every CatTools stage against catenae's stage contract: `catenae::stage_traits` formed for it,
/// so a configuration past 512 bytes, a latency declared exact without its value, or any other
/// broken promise fails to compile here; and catenae's generic harness (its own
/// `tests/support/catenae_test/harness.h`) run over it in `float` and `double`: reset over any
/// storage, the counts, the arrival numbers and any chunking.

#include <cstddef>
#include <memory>
#include <tuple>

#include <gtest/gtest.h>

#include "catenae/stage_traits.h"
#include "catenae/table_view.h"
#include "catenae_test/harness.h"
#include "cattools/adsr.h"
#include "cattools/autowah.h"
#include "cattools/diffuseur.h"
#include "cattools/diode.h"
#include "cattools/fuzz.h"
#include "cattools/ladder.h"
#include "cattools/nr.h"
#include "cattools/ondes.h"
#include "cattools/overdrive.h"
#include "cattools/spectra.h"
#include "cattools/step_seq.h"
#include "cattools/svf_driven.h"
#include "cattools/tb303.h"
#include "cattools/touche.h"
#include "cattools/tr808.h"
#include "cattools/triode.h"
#include "cattools/vca.h"
#include "cattools/vocoder.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// Each stage in one format, at a channel count it is used at.
    template <typename S>
    using stages =
        std::tuple<cattools::tr808::kick<S>, cattools::tr808::snare<S>, cattools::tr808::clap<S>,
                   cattools::tr808::tom<S>, cattools::tr808::hat<S>, cattools::tr808::cymbal<S>,
                   cattools::tr808::cowbell<S>, cattools::tr808::rim<S>, cattools::tb303<S>,
                   cattools::ladder_filter<S, 2>, cattools::diode_filter<S, 1>, cattools::svf_driven_stage<S, 2>,
                   cattools::overdrive_stage<S, 2>, cattools::fuzz_stage<S, 2>, cattools::nr_stage<S, 256>,
                   cattools::spectra_stage<S, 256>, cattools::vocoder_stage<S>, cattools::adsr_stage<S, 1>,
                   cattools::vca_stage<S, 1>, cattools::autowah_stage<S, 1, false, false>,
                   cattools::autowah_stage<S, 2, true, true>, cattools::touche_stage<S, 1, false>,
                   cattools::touche_stage<S, 1, true>, cattools::triode_stage<S, 1>, cattools::ondes_stage<S, false>,
                   cattools::ondes_stage<S, true>, cattools::metallique_stage<S, 2>, cattools::trigger_row_stage<S>,
                   cattools::note_row_stage<S>,
                   // At 48 kHz: the harness holds two states on the stack at once.
                   cattools::palme_stage<S, 1, 48000>>;


    /// The stage of its default spec: a stage that views its design views `storage`.
    template <typename Stage>
    Stage made(typename Stage::design_type& storage) {
        if constexpr (catenae::holds_view<Stage>::value) {
            return *Stage::from_spec({}, k_rate, storage);
        }
        else {
            return *Stage::from_spec({}, k_rate);
        }
    }


    /// The four checks on one stage.
    template <typename Stage>
    void meets_the_contract() {
        using traits = catenae::stage_traits<Stage>;
        static_assert(sizeof(Stage) <= catenae::max_configuration_bytes, "a configuration within 512 bytes");
        static_assert(traits::is_in_place == Stage::is_in_place, "the traits are formed");
        SCOPED_TRACE(::testing::internal::GetTypeName<Stage>());
        auto        design = std::make_unique<typename Stage::design_type>();
        const Stage stage  = made<Stage>(*design);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, traits::has_exact_latency));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage));
    }


    template <typename... Stage>
    void each_meets_the_contract(std::tuple<Stage...>*) {
        (meets_the_contract<Stage>(), ...);
    }

} // namespace


TEST(stage_contract, EveryFloatStageMeetsCatenaesContract) {
    each_meets_the_contract(static_cast<stages<float>*>(nullptr));
}


TEST(stage_contract, EveryDoubleStageMeetsCatenaesContract) {
    each_meets_the_contract(static_cast<stages<double>*>(nullptr));
}
