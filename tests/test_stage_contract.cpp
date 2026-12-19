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
#include <type_traits>

#include <gtest/gtest.h>

#include "catenae/emit.h"
#include "catenae/gain.h"
#include "catenae/stage_traits.h"
#include "catenae/table_view.h"
#include "catenae_test/harness.h"
#include "cattools/adsr.h"
#include "cattools/airport.h"
#include "cattools/autowah.h"
#include "cattools/choir.h"
#include "cattools/counters.h"
#include "cattools/delay.h"
#include "cattools/diffuseur.h"
#include "cattools/diode.h"
#include "cattools/fourpole.h"
#include "cattools/fuzz.h"
#include "cattools/ladder.h"
#include "cattools/limi.h"
#include "cattools/meters.h"
#include "cattools/mixing.h"
#include "cattools/noise.h"
#include "cattools/nr.h"
#include "cattools/ondes.h"
#include "cattools/overdrive.h"
#include "cattools/plate_reverb.h"
#include "cattools/radians.h"
#include "cattools/scrub.h"
#include "cattools/sift.h"
#include "cattools/spectra.h"
#include "cattools/stammer.h"
#include "cattools/step_seq.h"
#include "cattools/svf_driven.h"
#include "cattools/tapecho.h"
#include "cattools/tb303.h"
#include "cattools/touche.h"
#include "cattools/tr808.h"
#include "cattools/triode.h"
#include "cattools/vca.h"
#include "cattools/vco.h"
#include "cattools/vocoder.h"

namespace {

    constexpr double k_rate = 48000.0;


    /// Each stage in one format, at a channel count it is used at.
    template <typename S>
    using stages = std::tuple<
        cattools::tr808::kick<S>, cattools::tr808::snare<S>, cattools::tr808::clap<S>, cattools::tr808::tom<S>,
        cattools::tr808::hat<S>, cattools::tr808::cymbal<S>, cattools::tr808::cowbell<S>, cattools::tr808::rim<S>,
        cattools::tb303<S>, cattools::ladder_filter<S, 2>, cattools::diode_filter<S, 1>,
        cattools::svf_driven_stage<S, 2>, cattools::overdrive_stage<S, 2>, cattools::fuzz_stage<S, 2>,
        cattools::nr_stage<S, 256>, cattools::spectra_stage<S, 256>, cattools::vocoder_stage<S>,
        cattools::adsr_stage<S, 1>, cattools::autowah_stage<S, 1, false, false>,
        cattools::autowah_stage<S, 2, false, true>, cattools::touche_stage<S, 1, false>, cattools::triode_stage<S, 1>,
        cattools::metallique_stage<S, 2>, cattools::trigger_row_stage<S>, cattools::note_row_stage<S>,
        cattools::stammer_stage<S, 2>, cattools::scrub_stage<S, 2>, cattools::airport_stage<S>, cattools::reel_stage<S>,
        cattools::width_stage<S>, cattools::zerox_stage<S>, cattools::count_stage<S>, cattools::counter_stage<S>,
        cattools::random_stage<S>, cattools::radians_stage<S>, cattools::split_stage<S>, cattools::fourpole_stage<S>,
        cattools::limi_stage<S>, cattools::sift_stage<S>, cattools::plate_reverb_stage<S, 2, 2>,
        cattools::delay_stage<S, 2>, cattools::tapecho_stage<S>,
        // At 48 kHz: the harness holds two states on the stack at once.
        cattools::palme_stage<S, 1, 48000>>;


    /// A spec that keeps the stage busy: its default, or, for the tape loops, which play silence
    /// until they record, short loops recording, shaded and placed.
    template <typename Spec>
    Spec busy() {
        Spec spec{};
        if constexpr (std::is_same<Spec, cattools::airport_spec>::value) {
            spec.loops    = 3;
            spec.max_loop = 1.0;
            spec.lane[0]  = {0.5, 0.8, -1.0, 20000.0, true};
            spec.lane[1]  = {0.6, 0.5, 0.3, 900.0, true};
            spec.lane[2]  = {0.7, -0.4, 1.0, 3000.0, true};
        }
        if constexpr (std::is_same<Spec, cattools::delay_spec>::value) {
            spec.time_ms    = 7.3;
            spec.feedback   = 0.8;
            spec.mix        = 40.0;
            spec.buffersize = 50.0;
        }
        if constexpr (std::is_same<Spec, cattools::tapecho_spec>::value) {
            spec.span_ms  = 30.0;
            spec.regen    = 1.2;
            spec.max_span = 0.1;
        }
        if constexpr (std::is_same<Spec, cattools::reel_spec>::value) {
            spec.max_loop = 1.0;
            spec.lane     = {0.5, 0.8, 0.3, 900.0, true};
        }
        return spec.with_rate_hz(k_rate);
    }


    /// The stage of its busy spec: a stage that views its design views `storage`.
    template <typename Stage>
    Stage made(typename Stage::design_type& storage) {
        if constexpr (catenae::holds_view<Stage>::value) {
            return *Stage::from_spec(busy<typename Stage::spec_type>(), storage);
        }
        else {
            return *Stage::from_spec(busy<typename Stage::spec_type>());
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


namespace {

    /// A cutoff that sweeps 40 Hz to 15 kHz and back, in fractions of Nyquist at the battery's rate.
    template <typename S>
    S moving_cutoff(std::size_t i) {
        const double hz = 40.0 * std::exp2(4.27 - 4.27 * std::cos(0.004 * static_cast<double>(i)));
        return static_cast<S>(hz * 2.0 / k_rate);
    }


    /// A value past its range or not a number, every fifth frame of each kind, and `moving` between.
    template <typename S, S (*Moving)(std::size_t)>
    S wild(std::size_t i) {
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
            return Moving(i);
        }
    }


    /// A stage whose cutoff is a control: the four checks, held against repeated, wild against
    /// clamped, and a cutoff that does not move against the stage whose cutoff is its design's,
    /// within `bound`.
    template <typename Controlled, typename Designed>
    void the_cutoff_meets_the_contract(double bound) {
        using sample       = typename Controlled::sample_type;
        const auto   stage = *Controlled::from_spec(typename Controlled::spec_type{}.with_rate_hz(k_rate));
        const auto   sig   = catenae_test::signals(&moving_cutoff<sample>);
        const sample rest  = stage.design().rest_cutoff;
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, false, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
        // Held, the cutoff is the design's from rest, or the last frame's.
        EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                        catenae_test::signals([rest](std::size_t) { return rest; })));
        // Past Nyquist, below 0 or not a number, it is the cutoff held to 0 to 1.
        EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage,
                                                          catenae_test::signals(&wild<sample, &moving_cutoff<sample>>),
                                                          std::make_tuple(&cattools::detail::held_cutoff<sample>)));
        // At the design's cutoff it is the stage that designs it, within the round trip to Hz.
        const auto designed = *Designed::from_spec(typename Designed::spec_type{}.with_rate_hz(k_rate));
        EXPECT_TRUE(catenae_test::steady_control_is_its_design(
            stage, catenae_test::signals([rest](std::size_t) { return rest; }), designed, bound));
    }


    /// A position that rides the key from below its floor to full press.
    template <typename S>
    S moving_position(std::size_t i) {
        return static_cast<S>(0.5 - 0.5 * std::cos(0.01 * static_cast<double>(i)));
    }


    /// tap.touche~ with its position a control.
    template <typename S>
    void the_key_meets_the_contract() {
        using stage_type = cattools::touche_stage<S, 2, true>;
        cattools::touche_spec spec{};
        spec.position    = 0.7;
        const auto stage = *stage_type::from_spec(spec.with_rate_hz(k_rate));
        const auto sig   = catenae_test::signals(&moving_position<S>);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
        const S rest = stage.design().position;
        EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                        catenae_test::signals([rest](std::size_t) { return rest; })));
        EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage, catenae_test::signals(&wild<S, &moving_position<S>>),
                                                          std::make_tuple(&stage_type::held_position)));
        // At the design's position it is the key whose position is its design's, bit for bit.
        const auto designed = *cattools::touche_stage<S, 2, false>::from_spec(spec.with_rate_hz(k_rate));
        EXPECT_TRUE(catenae_test::steady_control_is_its_design(
            stage, catenae_test::signals([rest](std::size_t) { return rest; }), designed, 0.0));
    }


    /// A ribbon gliding 12 to 40 semitones above A1 under a vibrato, in octaves about Nyquist at
    /// the battery's rate.
    template <typename S>
    S moving_ribbon(std::size_t i) {
        const double t     = static_cast<double>(i);
        const double semis = 26.0 - 14.0 * std::cos(0.0007 * t) + 0.3 * std::sin(0.0072 * t);
        return static_cast<S>((semis - 12.0 * std::log2(k_rate / 110.0)) / 12.0);
    }


    /// A ribbon's value held where it gives the same semitones: below -1,000 octaves, or not a
    /// number, is A1; above 1,000 is the ribbon's top.
    template <typename S>
    S held_ribbon(S o) {
        return o >= S(-1000) ? (o <= S(1000) ? o : S(1000)) : S(-1000);
    }


    /// tap.ondes~, a generator, in an emit: its ribbon a control, and its key too where `Signal`.
    template <typename S, bool Signal>
    void the_voice_meets_the_contract() {
        using voice_type = cattools::ondes_voice<S, Signal>;
        using stage_type = catenae::emit<1, voice_type>;
        static_assert(catenae::generator_traits<voice_type>::opted_in, "a generator");
        static_assert(sizeof(voice_type) <= catenae::max_configuration_bytes, "a configuration within 512 bytes");
        const auto voice  = *voice_type::from_spec(cattools::ondes_spec{}.with_rate_hz(k_rate));
        const auto stage  = stage_type{voice};
        const S    ribbon = voice.design().ribbon;
        const S    key    = voice.design().key;
        const auto check  = [&](const auto& sig, const auto& rest, const auto& wilder, const auto& clamps) {
            EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
            EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
            EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64, sig));
            EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
            EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig, rest));
            EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage, wilder, clamps));
        };
        const auto at_ribbon = [ribbon](std::size_t) { return ribbon; };
        if constexpr (Signal) {
            const auto at_key = [key](std::size_t) { return key; };
            check(catenae_test::signals(&moving_ribbon<S>, &moving_position<S>),
                  catenae_test::signals(at_ribbon, at_key),
                  catenae_test::signals(&wild<S, &moving_ribbon<S>>, &wild<S, &moving_position<S>>),
                  std::make_tuple(&held_ribbon<S>, &voice_type::held_key));
        }
        else {
            check(catenae_test::signals(&moving_ribbon<S>), catenae_test::signals(at_ribbon),
                  catenae_test::signals(&wild<S, &moving_ribbon<S>>), std::make_tuple(&held_ribbon<S>));
        }
    }

} // namespace


TEST(stage_contract, TheFiltersWhoseCutoffIsAControlMeetCatenaesContract) {
    the_cutoff_meets_the_contract<cattools::ladder_filter<float, 2, true>, cattools::ladder_filter<float, 2>>(1e-5);
    the_cutoff_meets_the_contract<cattools::ladder_filter<double, 2, true>, cattools::ladder_filter<double, 2>>(1e-12);
    the_cutoff_meets_the_contract<cattools::diode_filter<float, 1, true>, cattools::diode_filter<float, 1>>(1e-5);
    the_cutoff_meets_the_contract<cattools::diode_filter<double, 1, true>, cattools::diode_filter<double, 1>>(1e-12);
    the_cutoff_meets_the_contract<cattools::svf_driven_stage<float, 2, true>, cattools::svf_driven_stage<float, 2>>(
        1e-5);
    the_cutoff_meets_the_contract<cattools::svf_driven_stage<double, 2, true>, cattools::svf_driven_stage<double, 2>>(
        1e-12);
}


TEST(stage_contract, TheIntensityKeyWhosePositionIsAControlMeetsCatenaesContract) {
    the_key_meets_the_contract<float>();
    the_key_meets_the_contract<double>();
}


namespace {

    /// A crossfade's position, 0 to 1, moving.
    template <typename S>
    S moving_fraction(std::size_t i) {
        return static_cast<S>(0.5 - 0.5 * std::cos(0.013 * static_cast<double>(i)));
    }


    /// A pan's position, -1 to 1, moving.
    template <typename S>
    S moving_place(std::size_t i) {
        return static_cast<S>(std::sin(0.011 * static_cast<double>(i)));
    }


    /// The four checks, held against repeated from `rest` and wild against clamped by `held`, for
    /// a stage of one control.
    template <typename Stage, typename Moving, typename Wild, typename Held>
    void the_position_meets_the_contract(const typename Stage::spec_type& spec, Moving moving, Wild wild, Held held) {
        using sample     = typename Stage::sample_type;
        const auto stage = *Stage::from_spec(spec.with_rate_hz(k_rate));
        const auto sig   = catenae_test::signals(moving);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
        const sample rest = stage.design().position;
        EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                        catenae_test::signals([rest](std::size_t) { return rest; })));
        EXPECT_TRUE(catenae_test::wild_control_is_clamped(stage, catenae_test::signals(wild), std::make_tuple(held)));
    }


    template <typename S>
    void the_mixers_meet_the_contract() {
        using fade = cattools::crossfade_stage<S>;
        using pan  = cattools::pan_stage<S>;
        for (const auto shape : {cattools::crossfade_shape::equal_power, cattools::crossfade_shape::linear}) {
            cattools::crossfade_spec spec{shape, 0.3};
            the_position_meets_the_contract<fade>(spec, &moving_fraction<S>, &wild<S, &moving_fraction<S>>,
                                                  &fade::held_position);
        }
        for (const auto shape :
             {cattools::pan_shape::equal_power, cattools::pan_shape::linear, cattools::pan_shape::square_root}) {
            cattools::pan_spec spec{shape, -0.4};
            the_position_meets_the_contract<pan>(spec, &moving_place<S>, &wild<S, &moving_place<S>>,
                                                 &pan::held_position);
        }
    }

} // namespace


TEST(stage_contract, TheMixersWhosePositionsAreControlsMeetCatenaesContract) {
    the_mixers_meet_the_contract<float>();
    the_mixers_meet_the_contract<double>();
}


TEST(stage_contract, TheVoiceAGeneratorWithControlsMeetsCatenaesContractInAnEmit) {
    the_voice_meets_the_contract<float, false>();
    the_voice_meets_the_contract<float, true>();
    the_voice_meets_the_contract<double, false>();
    the_voice_meets_the_contract<double, true>();
}


namespace {

    /// A key of plucks, each falling, loud enough to sweep the filter.
    template <typename S>
    S plucked_key(std::size_t i) {
        const double t = static_cast<double>(i % 400);
        return static_cast<S>(0.9 * std::exp(-t / 80.0) * std::sin(0.07 * static_cast<double>(i)));
    }


    /// tap.autowah~ with catenae's key, its sweeps after its output.
    template <typename S>
    void the_envelope_key_meets_the_contract() {
        using stage_type = cattools::autowah_stage<S, 2, true, true>;
        static_assert(catenae::stage_traits<stage_type>::has_key, "the key is catenae's");
        const auto sig = catenae_test::signals(&plucked_key<S>);
        meets_the_contract<stage_type>(sig);
        auto             design = std::make_unique<typename stage_type::design_type>();
        const stage_type stage  = made<stage_type>(*design);
        EXPECT_TRUE(
            catenae_test::held_is_run_repeating(stage, sig, catenae_test::signals([](std::size_t) { return S(0); })));
    }

} // namespace


TEST(stage_contract, TheEnvelopeFilterWithAKeyMeetsCatenaesContract) {
    the_envelope_key_meets_the_contract<float>();
    the_envelope_key_meets_the_contract<double>();
}


namespace {

    /// A spec that moves every part of the voice: a morph between two shapes, the drift, the
    /// jitter, a vibrato fading in, the tracking error and the imperfection.
    cattools::vco_spec busy_vco() {
        cattools::vco_spec spec;
        spec.shape         = 1.5;
        spec.drift         = 30.0;
        spec.jitter        = 8.0;
        spec.vibrato       = 40.0;
        spec.vibrato_delay = 5.0;
        spec.track         = 4.0;
        spec.imperfect     = 0.6;
        return spec.with_rate_hz(k_rate);
    }


    /// A pitch sweeping 60 Hz to 2.4 kHz, in octaves about Nyquist.
    template <typename S>
    S moving_pitch(std::size_t i) {
        const double hz = 60.0 * std::exp2(2.66 - 2.66 * std::cos(0.004 * static_cast<double>(i)));
        return static_cast<S>(std::log2(hz * 2.0 / k_rate));
    }


    /// An FM of 0 to 900 Hz each way, through zero, as a fraction of Nyquist.
    template <typename S>
    S moving_fm(std::size_t i) {
        return static_cast<S>(900.0 * std::sin(0.013 * static_cast<double>(i)) * 2.0 / k_rate);
    }


    /// A sync source's phase, a saw of 97 frames from -1 to 1.
    template <typename S>
    S moving_source(std::size_t i) {
        return static_cast<S>(-1.0 + 2.0 * static_cast<double>(i % 97) / 97.0);
    }


    /// An FM held as the voice holds it: not a number as 0.
    template <typename S>
    S held_fm(S c) {
        return cattools::detail::differs(c, c) ? S(0) : c;
    }


    /// tap.vco~, a generator, in an emit: free, and with all three controls.
    template <typename S>
    void the_vco_meets_the_contract() {
        {
            using voice_type = cattools::vco_voice<S, 2>;
            static_assert(catenae::generator_traits<voice_type>::opted_in, "a generator");
            static_assert(sizeof(voice_type) <= catenae::max_configuration_bytes, "within 512 bytes");
            const auto stage = catenae::emit<2, voice_type>{*voice_type::from_spec(busy_vco())};
            EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000));
            EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000));
            EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64));
            EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500));
        }
        using all =
            cattools::vco_voice<S, 1,
                                cattools::vco_control::pitch | cattools::vco_control::fm | cattools::vco_control::sync>;
        using stage_type = catenae::emit<1, all>;
        static_assert(sizeof(all) <= catenae::max_configuration_bytes, "within 512 bytes");
        const auto voice = *all::from_spec(busy_vco());
        const auto stage = stage_type{voice};
        const auto sig   = catenae_test::signals(&moving_pitch<S>, &moving_fm<S>, &moving_source<S>);
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000, sig));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000, sig));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64, sig));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500, sig));
        const S rest = voice.design().rest;
        EXPECT_TRUE(catenae_test::held_is_run_repeating(stage, sig,
                                                        catenae_test::signals([rest](std::size_t) { return rest; },
                                                                              [](std::size_t) { return S(0); },
                                                                              [](std::size_t) { return S(0); })));
        EXPECT_TRUE(catenae_test::wild_control_is_clamped(
            stage, catenae_test::signals(&wild<S, &moving_pitch<S>>, &wild<S, &moving_fm<S>>, &moving_source<S>),
            std::make_tuple(&held_ribbon<S>, &held_fm<S>, [](S c) { return c; })));
    }

} // namespace


TEST(stage_contract, TheVcoAGeneratorOnCatenaesOscillatorMeetsCatenaesContractInAnEmit) {
    the_vco_meets_the_contract<float>();
    the_vco_meets_the_contract<double>();
}


TEST(stage_contract, TheNoiseInAnEmitMeetsCatenaesContractInEachColour) {
    const auto each = [](auto zero) {
        using sample     = decltype(zero);
        using voice_type = cattools::noise_voice<sample>;
        static_assert(catenae::generator_traits<voice_type>::opted_in, "a generator");
        static_assert(sizeof(voice_type) <= catenae::max_configuration_bytes, "a configuration within 512 bytes");
        for (const auto color :
             {cattools::noise_color::white, cattools::noise_color::pink, cattools::noise_color::brown,
              cattools::noise_color::blue, cattools::noise_color::gauss}) {
            cattools::noise_spec spec{};
            spec.color       = color;
            const auto stage = catenae::emit<1, voice_type>{*voice_type::from_spec(spec.with_rate_hz(k_rate))};
            EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000));
            EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000));
            EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64));
            EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500));
        }
    };
    each(0.0f);
    each(0.0);
}


TEST(stage_contract, TheChoirInAnEmitMeetsCatenaesContract) {
    const auto each = [](auto zero) {
        using sample     = decltype(zero);
        using voice_type = cattools::choir_voice<sample, 2>;
        static_assert(catenae::generator_traits<voice_type>::opted_in, "a generator");
        static_assert(sizeof(voice_type) <= catenae::max_configuration_bytes, "a configuration within 512 bytes");
        const auto stage =
            catenae::emit<2, voice_type>{*voice_type::from_spec(cattools::choir_spec{}.with_rate_hz(k_rate))};
        EXPECT_TRUE(catenae_test::reset_ignores_storage(stage, 1000));
        EXPECT_TRUE(catenae_test::counts_are_exact(stage, 2000));
        EXPECT_TRUE(catenae_test::arrival_numbers_hold(stage, true, 64));
        EXPECT_TRUE(catenae_test::splitting_is_bit_exact(stage, 1500));
    };
    each(0.0f);
    each(0.0);
}
