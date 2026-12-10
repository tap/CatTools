/// @file overdrive.h
/// @brief `cattools::overdrive_stage`: tap.overdrive~'s voiced feedback soft-clipper, a stage.
///
/// tap.overdrive~'s circuit, carried from TapTools' `overdrive.h` at a2b2260: the class of the
/// TS-lineage feedback overdrives, a clipper inside a feedback loop with a low-pass, so the bass
/// sees a gain pinned at 2 and stays nearly clean at any drive while the mids and highs see the
/// whole drive and break up first. The loop is solved without a delay (Zavalishin, "The Art of VA
/// Filter Design", 2012): the loop node predicted linearly, then saturated by u / sqrt(1 + u^2)
/// and committed to the one-pole's state. A bias inside the shaper, taken out again at its output,
/// gives even harmonics; a unity clean path summed around the clipper keeps the curve rising. It
/// runs at 1, 2, 4 or 8 times the rate between catenae's order-4 Butterworth low-passes. Around it:
/// the preamp; a one-pole high-pass whose corner `body` slides from 40 to 320 Hz; a DC blocker
/// (R = 0.9997, Jamoma's TTDCBlock); a peaking section at 1,150 Hz and a high shelf at 3.5 kHz,
/// both moved by `body`; and the output, cut as the drive rises. The voicing constants are
/// TapTools', chosen by ear against the Mad Professor Little Green Wonder, and claim no unit.
///
/// The design holds the numbers a frame reads, which a change ramps over the smoothing time
/// (`support/ramp.h`), and the two sections, which catenae's `ramped_biquad` ramps over the same
/// time (`support/eq.h`). TapTools ramps the five controls and computes those every frame: a ramp's
/// path differs here and its ends are the same. A change of factor clears the low-passes and keeps
/// the rest, as there. In `double` every expression is TapTools' but the sections' coefficients,
/// which catenae's cookbook computes by expressions of its own, a rounding apart (both run the
/// section in transposed direct form II); in `float` they run in `float`. On the audio path a frame calls `sqrt` once
/// at each step of the factor, and nothing else of the maths library.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Spec       | drive 0 to 1; body -1 to 1; asymmetry 0 to 1; preamp and output -24 to 24 dB;          |
/// |            | factor 1, 2, 4 or 8; smoothing ms                                                     |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the low-passes' and the sections' delay at low frequencies                 |
/// | Tail       | the DC blocker's, the high-pass's and the sections' to 1e-15, with the low-passes'     |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`; what the |
/// |            | cookbook refuses, at a rate whose Nyquist is below 3.5 kHz                            |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_OVERDRIVE_H
#define CATTOOLS_OVERDRIVE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/eq.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"

namespace cattools {

    /// tap.overdrive~'s attributes, in its units, at its defaults.
    struct overdrive_spec {
        double drive      = 0.35; ///< 0 (the edge of breakup) to 1 (saturated)
        double body       = 0.0;  ///< -1 (full lows, a treble lift) to 1 (thin lows, a mid push)
        double asymmetry  = 0.15; ///< 0 (odd harmonics alone) to 1
        double preamp     = 0.0;  ///< input gain, dB: -24 to 24
        double output     = 0.0;  ///< output gain, dB: -24 to 24
        int    oversample = 4;    ///< 1, 2, 4 or 8
        double smooth     = 20.0; ///< ms a change takes, 0 and above
    };


    /// The overdrive's numbers at one rate, in S.
    template <typename S>
    struct overdrive_design {
        /// The numbers a frame reads, which a change ramps.
        enum number : std::size_t {
            shaper_gain, ///< the drive into the clipper
            g_lp,        ///< the loop low-pass's integrator gain
            lp_norm,     ///< its 1 / (1 + g)
            gfb_lp,      ///< the feedback over (1 + g)
            loop_norm,   ///< the loop's 1 / (1 + beta)
            bias,        ///< inside the shaper
            bias_out,    ///< the shaper's output at the bias, taken out
            pre_gain,    ///< the preamp
            post_gain,   ///< the output, trimmed by the drive
            a_hp,        ///< the body's high-pass
            count
        };

        std::array<S, count> numbers;     ///< what a change ramps
        eq_setting<S>        mid;         ///< the upper-mid push
        eq_setting<S>        shelf;       ///< the treble lift
        oversampling<S>      oversampler; ///< the factor and its low-passes
        std::uint32_t        ramp_frames; ///< frames a change of the numbers takes

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
        /// `out_of_range` where the rate is not above 0, or the cookbook's status. Values are held
        /// to their ranges.
        static catenae::expected<overdrive_design, catenae::status> make(const overdrive_spec& spec,
                                                                         double                rate) noexcept;

        /// The clipper's curve, u / sqrt(1 + u^2): smooth, monotonic, toward +-1.
        static S shape(S u) noexcept {
            return u / std::sqrt(S(1) + u * u);
        }
    };


    /// tap.overdrive~'s circuit over `Ch` interleaved channels.
    template <typename S, std::size_t Ch>
    class overdrive_stage : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the input
        using output_port                       = catenae::port<S, Ch>;  ///< the overdrive
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = overdrive_design<S>;   ///< what it runs
        using spec_type                         = overdrive_spec;        ///< what a design is made from
        using section_type                      = eq_section<S, Ch>;     ///< a voicing section
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< its filters delay each frequency their own way

        /// One channel's memory.
        struct channel {
            S                     hp_lp; ///< the body's high-pass's low-pass
            S                     lp_s;  ///< the loop low-pass
            S                     dc_x1; ///< the DC blocker's last input
            S                     dc_y1; ///< and output
            oversampling_state<S> os;    ///< the low-passes'
        };

        /// The stage's memory.
        struct state {
            coefficient_ramp<S, design_type::count> ramp;   ///< the numbers it runs
            coefficient_ramp<S, 1>                  output; ///< the output gain, after the sections
            typename section_type::state            mid;    ///< the upper-mid push's
            typename section_type::state            shelf;  ///< the treble lift's
            std::array<channel, Ch>                 ch;     ///< each channel's
            int                                     factor; ///< the factor it runs at
        };

        /// An overdrive of `design`.
        explicit overdrive_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The overdrive of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<overdrive_stage, catenae::status> make(const overdrive_spec& spec,
                                                                        double                rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return overdrive_stage(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: ramped to, its low-passes cleared where its factor
        /// differs.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest at the design.
        void reset(state& st) const noexcept {
            st        = state{};
            st.factor = m_design.oversampler.factor();
            st.ramp.snap(m_design.numbers);
            st.output.snap({m_design.numbers[design_type::post_gain]});
            section(m_design.mid).reset(st.mid);
            section(m_design.shelf).reset(st.shelf);
        }

        /// The low-passes' and the sections' delay at low frequencies, in frames.
        catenae::stage_latency latency() const noexcept {
            catenae::stage_latency l{
                section(m_design.mid).latency().nominal + section(m_design.shelf).latency().nominal,
                section(m_design.mid).latency().deviation + section(m_design.shelf).latency().deviation};
            const int f = m_design.oversampler.factor();
            if (f > 1) {
                const auto one = m_design.oversampler.filter().latency();
                l.nominal += 2.0f * one.nominal / static_cast<float>(f);
                l.deviation += 2.0f * one.deviation / static_cast<float>(f);
            }
            return l;
        }

        /// The frames until the high-pass, the DC blocker, the low-passes and the sections have
        /// let go of their input.
        std::size_t tail_frames() const noexcept {
            return frames_to(1e-15) + section(m_design.mid).tail_frames() + section(m_design.shelf).tail_frames();
        }

        /// The same to a millionth.
        std::size_t practical_tail_frames() const noexcept {
            return frames_to(1e-6) + section(m_design.mid).practical_tail_frames()
                   + section(m_design.shelf).practical_tail_frames();
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The overdrive over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            if (st.factor != m_design.oversampler.factor()) {
                for (channel& ch : st.ch) {
                    ch.os = {};
                }
                st.factor = m_design.oversampler.factor();
            }
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
            st.output.follow({m_design.numbers[design_type::post_gain]}, m_design.ramp_frames);
            constexpr S k_dc_r = S(0.9997);
            for (std::size_t n = 0; n < frames; ++n) {
                st.ramp.tick();
                const auto& v = st.ramp.current;
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel& ch = st.ch[c];
                    S        x  = in[n * Ch + c] * v[design_type::pre_gain];
                    ch.hp_lp += v[design_type::a_hp] * (x - ch.hp_lp);
                    const S xn      = x - ch.hp_lp;
                    const S y       = m_design.oversampler.run(ch.os, xn, [&](S u) { return core(ch, v, u); });
                    const S d       = y - ch.dc_x1 + k_dc_r * ch.dc_y1;
                    ch.dc_x1        = y;
                    ch.dc_y1        = anti_denormal(d);
                    out[n * Ch + c] = d;
                }
            }
            catenae::no_workspace  none{};
            const catenae::span<S> block = out.first(frames * Ch);
            static_cast<void>(section(m_design.mid).run(st.mid, none, catenae::span<const S>(block), block));
            static_cast<void>(section(m_design.shelf).run(st.shelf, none, catenae::span<const S>(block), block));
            for (std::size_t n = 0; n < frames; ++n) {
                st.output.tick();
                for (std::size_t c = 0; c < Ch; ++c) {
                    out[n * Ch + c] *= st.output.current[0];
                }
            }
            return frames;
        }

      private:
        static S anti_denormal(S x) noexcept {
            return std::abs(x) < S(1e-15) ? S(0) : x;
        }

        // The feedback clipper at the factor's rate: the loop node predicted with the shaper as
        // a line, saturated, and committed to the one-pole; the clean path summed around it.
        static S core(channel& ch, const std::array<S, design_type::count>& v, S x) noexcept {
            const S w_lin =
                (v[design_type::shaper_gain] * x - v[design_type::gfb_lp] * ch.lp_s) * v[design_type::loop_norm];
            const S w  = design_type::shape(w_lin + v[design_type::bias]) - v[design_type::bias_out];
            const S lp = (v[design_type::g_lp] * w + ch.lp_s) * v[design_type::lp_norm];
            ch.lp_s    = anti_denormal(S(2) * lp - ch.lp_s);
            return w + S(1) * x;
        }

        // A one-pole of `keep` a frame from 1 to `floor`, in frames.
        static double one_pole_frames(double keep, double floor) noexcept {
            return keep > 0.0 && keep < 1.0 ? std::ceil(std::log(floor) / std::log(keep)) : 0.0;
        }

        std::size_t frames_to(double floor) const noexcept {
            double frames = one_pole_frames(0.9997, floor);
            frames += one_pole_frames(1.0 - static_cast<double>(m_design.numbers[design_type::a_hp]), floor);
            const int f = m_design.oversampler.factor();
            if (f > 1) {
                const double os = static_cast<double>(m_design.oversampler.filter().tail_frames());
                frames += 2.0 * std::ceil(os / static_cast<double>(f));
            }
            return static_cast<std::size_t>(frames) + 1;
        }

        // A tone section of `setting`: its configuration is its design, so it is made where it runs
        // and the stage holds the design once.
        static section_type section(const eq_setting<S>& setting) noexcept {
            return section_type(setting.get().filter, setting.get().ramp_frames);
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<overdrive_design<S>, catenae::status> overdrive_design<S>::make(const overdrive_spec& spec,
                                                                                      double rate) noexcept {
        if (!(std::isfinite(spec.drive) && std::isfinite(spec.body) && std::isfinite(spec.asymmetry)
              && std::isfinite(spec.preamp) && std::isfinite(spec.output) && std::isfinite(spec.smooth)
              && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi_s  = 3.14159265358979323846;
        const double     drive = std::clamp(spec.drive, 0.0, 1.0);
        const double     body  = std::clamp(spec.body, -1.0, 1.0);
        const double     asym  = std::clamp(spec.asymmetry, 0.0, 1.0);

        overdrive_design d{};
        d.oversampler   = oversampling<S>::make(spec.oversample, 8);
        d.ramp_frames   = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        const double os = static_cast<double>(d.oversampler.factor());

        // The drive sweeps the shaper's gain from 6 to 46 dB; the feedback pins the loop's gain
        // at low frequencies at 2.
        const double gain_db   = 6.0 + drive * (46.0 - 6.0);
        const double gain      = std::pow(10.0, gain_db / 20.0);
        const double g_fb      = std::max(0.0, gain / 2.0 - 1.0);
        const double g         = std::tan(pi_s * 660.0 / (rate * os));
        const double norm      = 1.0 / (1.0 + g);
        d.numbers[shaper_gain] = static_cast<S>(gain);
        d.numbers[g_lp]        = static_cast<S>(g);
        d.numbers[lp_norm]     = static_cast<S>(norm);
        d.numbers[gfb_lp]      = static_cast<S>(g_fb * norm);
        d.numbers[loop_norm]   = static_cast<S>(1.0 / (1.0 + g_fb * g * norm));
        const double b         = 0.5 * asym;
        d.numbers[bias]        = static_cast<S>(b);
        d.numbers[bias_out]    = static_cast<S>(b / std::sqrt(1.0 + b * b));
        d.numbers[pre_gain]    = static_cast<S>(std::pow(10.0, std::clamp(spec.preamp, -24.0, 24.0) / 20.0));
        d.numbers[post_gain] =
            static_cast<S>(std::pow(10.0, (std::clamp(spec.output, -24.0, 24.0) + -6.0 - drive * 10.0) / 20.0));
        const double hp_hz = 40.0 * std::pow(320.0 / 40.0, 0.5 * (body + 1.0));
        d.numbers[a_hp]    = static_cast<S>(1.0 - std::exp(-2.0 * pi_s * hp_hz / rate));

        const auto mid_eq   = eq_design<S>(catenae::biquad_response::peaking, 1150.0, 0.8,
                                           1.5 + 4.5 * std::max(0.0, body), rate, d.ramp_frames);
        const auto shelf_eq = eq_design<S>(catenae::biquad_response::high_shelf, 3500.0, 1.0 / std::sqrt(2.0),
                                           2.5 * std::max(0.0, -body), rate, d.ramp_frames);
        if (!mid_eq) {
            return catenae::unexpected<catenae::status>(mid_eq.error());
        }
        if (!shelf_eq) {
            return catenae::unexpected<catenae::status>(shelf_eq.error());
        }
        d.mid   = *mid_eq;
        d.shelf = *shelf_eq;
        return d;
    }


    /// tap.overdrive~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using overdrive = host<overdrive_stage<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::overdrive_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_OVERDRIVE_H
