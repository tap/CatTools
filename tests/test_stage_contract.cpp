//
// Copyright 2026 Timothy Place

/// @file
/// Every CatTools stage against catenae's stage contract: `catenae::stage_traits` formed for it,
/// so a configuration past 512 bytes, a latency declared exact without its value, or any other
/// broken promise fails to compile here; and catenae's generic harness (its own
/// `tests/support/catenae_test/harness.h`) run over it in `float` and `double`: reset over any
/// storage, the counts, the arrival numbers and any chunking.

#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <tuple>

#include <gtest/gtest.h>

#include "catenae/gain.h"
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
                   cattools::autowah_stage<S, 1, false, false>, cattools::autowah_stage<S, 2, true, true>,
                   cattools::touche_stage<S, 1, false>, cattools::touche_stage<S, 1, true>,
                   cattools::triode_stage<S, 1>, cattools::ondes_stage<S, false>, cattools::ondes_stage<S, true>,
                   cattools::metallique_stage<S, 2>, cattools::trigger_row_stage<S>, cattools::note_row_stage<S>,
                   // At 48 kHz: the harness holds two states on the stack at once.
                   cattools::palme_stage<S, 1, 48000>>;


    /// The stage of its default spec: a stage that views its design views `storage`.
    template <typename Stage>
    Stage made(typename Stage::design_type& storage) {
        if constexpr (catenae::holds_view<Stage>::value) {
            return *Stage::from_spec(typename Stage::spec_type{}.with_rate_hz(k_rate), storage);
        }
        else {
            return *Stage::from_spec(typename Stage::spec_type{}.with_rate_hz(k_rate));
        }
    }


    /// The four checks on one stage, driven with the signals `sig` where it takes a control.
    template <typename Stage, typename Signals = catenae_test::no_controls>
    void meets_the_contract(const Signals& sig = Signals{}) {
        using traits = catenae::stage_traits<Stage>;
        static_assert(sizeof(Stage) <= catenae::max_configuration_bytes, "a configuration within 512 bytes");
        static_assert(traits::is_in_place == Stage::is_in_place, "the traits are formed");
        SCOPED_TRACE(::testing::internal::GetTypeName<Stage>());
        auto        design = std::make_unique<typename Stage::design_type>();
        const Stage stage  = made<Stage>(*design);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, traits::has_exact_latency, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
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


namespace {

    /// A gain that moves through every sign, past 1 and through 0.
    template <typename S>
    S moving_gain(std::size_t i) {
        return static_cast<S>(1.25 - 1.75 * std::cos(0.01 * static_cast<double>(i)));
    }


    /// A gain past its range or not a number, every fifth frame of each kind.
    template <typename S>
    S wild_gain(std::size_t i) {
        switch (i % 5) {
        case 0:
            return S(-40);
        case 1:
            return S(1e30);
        case 2:
            return std::numeric_limits<S>::quiet_NaN();
        case 3:
            return std::numeric_limits<S>::infinity();
        default:
            return moving_gain<S>(i);
        }
    }


    /// tap.vca~'s stage in each circuit, its gain a control: the four checks and the control's.
    template <typename S>
    void the_amplifier_meets_the_contract() {
        using stage_type = cattools::vca_stage<S, 2>;
        for (const auto circuit :
             {cattools::vca_circuit::clean, cattools::vca_circuit::warm, cattools::vca_circuit::swing}) {
            SCOPED_TRACE(static_cast<int>(circuit));
            const auto stage = *stage_type::from_spec(cattools::vca_spec{circuit}.with_rate_hz(k_rate));
            const auto sig   = catenae_test::signals(&moving_gain<S>);
            EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
            EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
            EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, false, 64, sig));
            EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
            // Held, the gain is 1 from rest, or the last frame's.
            EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                            catenae_test::signals([](std::size_t) { return S(1); })));
            // Past its range or not a number, it is the gain held to its range.
            EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage, catenae_test::signals(&wild_gain<S>),
                                                              std::make_tuple(&stage_type::held_gain)));
        }
        // The clean circuit under a gain that does not move is catenae's gain, bit for bit.
        const auto clean = *stage_type::from_spec(cattools::vca_spec{}.with_rate_hz(k_rate));
        EXPECT_TRUE(catenae_test::steady_control_is_its_design(
            clean, catenae_test::signals([](std::size_t) { return S(0.375); }), catenae::gain<S, 2>{S(0.375), 0}, 0.0));
    }

} // namespace


TEST(stage_contract, TheAmplifierWhoseGainIsAControlMeetsCatenaesContract) {
    the_amplifier_meets_the_contract<float>();
    the_amplifier_meets_the_contract<double>();
}
