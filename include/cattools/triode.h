/// @file triode.h
/// @brief `cattools::triode_stage`: tap.triode~, one of the Ondes Martenot's triode stages, a stage.
///
/// tap.triode~, carried from TapTools' `ondes.h` at a2b2260: a common-cathode triode gain stage
/// on the published tube model at a published operating point, as Najnudel, Hélie, Roze and
/// Boutin give them for instrument No. 169 ("Simulation of an ondes Martenot circuit", IEEE/ACM
/// TASLP 28, 2651-2660, 2020, Table II): Koren's model ("Improved vacuum tube models for Spice
/// simulations", Glass Audio 8(5), 1996) as Cohen and Hélie extend it (AES 129th Convention, 2010),
/// its 6F5, 6C5 and 2A3 fitted to the instrument's tubes, and the demodulator's,
/// the preamplifier's and the power amplifier's supply, cathode resistor and plate load. The stage
/// is Yeh, Abel and Smith's simplified cascade (DAFx-07): a one-pole high-pass (the coupling and
/// grid leak, 20 Hz), the drive in grid volts, the load line's static solution
/// ipc(vpc, vgc) = (Vbias - Vk - vpc) / Rp at the cathode's self-bias, and a one-pole low-pass (the
/// Miller capacitance and the plate's pole, 12 kHz). The curve is the plate's swing from its
/// quiescent point, inverted as the stage inverts, tabulated at 1,025 grid voltages over +-30 V by
/// 48 bisections each and read by linear interpolation, and the output divided by the stage's small
/// signal gain and the drive, so the drive changes the distortion and not the level. The nine
/// curves (three tubes at three operating points) are solved once, at a design's first `make()`,
/// into static storage, and a design points at one.
///
/// A change applies from the next call, as TapTools' setters do; the filters keep their memory. In
/// `double` every expression is TapTools', its curves the same numbers; in `float` the stage runs
/// in `float` over the curve rounded to `float`. A frame calls nothing of the maths library.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, Ch>` in and out, interleaved, in place                                       |
/// | Spec     | the tube; the operating point; drive 0.001 to 40 V; high-pass from 0 Hz, low-pass from |
/// |          | 1 Hz                                                                                    |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | not exact: the low-pass's delay at DC                                                  |
/// | Tail     | the high-pass's memory to 1e-15 of a full-scale input, and the low-pass's after it    |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
///
/// The model is a reduction, as TapTools says: a static curve between first-order filters, not the
/// paper's passive circuit solve, and the load line holds the plate current alone, the grid current
/// of the paper's Eq. 9 (`triode_grid_current`) not in it, as it is not in TapTools'; and its tubes
/// are one instrument's, whose 1930s valves spread widely.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TRIODE_H
#define CATTOOLS_TRIODE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"

namespace cattools {

    /// The instrument's tubes: the 6F5 oscillates, the 6C5 demodulates and preamplifies, the 2A3
    /// drives the diffuseur.
    enum class triode_tube : int { t6f5, t6c5, t2a3 };

    /// The published operating points.
    enum class triode_point : int {
        demodulator,  ///< 100 V supply, 1 kOhm cathode, 4 kOhm plate load
        preamplifier, ///< 180 V, 1 kOhm, 4 kOhm
        power,        ///< 230 V, 750 Ohm, 1.5 kOhm (the diffuseur's input)
    };


    /// One triode's enhanced-Koren parameters: TASLP 28 (2020), Table II, verbatim.
    struct triode_tube_params {
        double mu;  ///< amplification factor
        double ex;  ///< plate-current exponent
        double kg;  ///< plate-current scale
        double kp;  ///< knee sharpness
        double kvb; ///< knee voltage
        double vct; ///< contact-potential offset
        double va;  ///< grid-conduction threshold
        double rgk; ///< grid-conduction resistance
    };

    /// One stage's operating point: TASLP 28 (2020), Table II.
    struct triode_operating_point {
        double vbias; ///< the supply, V
        double rk;    ///< the cathode resistor, Ohm
        double rp;    ///< the plate load, Ohm
    };


    /// The tube's parameters.
    constexpr triode_tube_params triode_params(triode_tube t) noexcept {
        return t == triode_tube::t6f5   ? triode_tube_params{98.0, 1.6, 2614.0, 905.0, 1.87, 0.5, 0.33, 1300.0}
               : t == triode_tube::t2a3 ? triode_tube_params{4.3, 1.5, 1685.0, 43.0, 102.0, -1.2, 0.33, 1300.0}
                                        : triode_tube_params{20.0, 1.5, 2837.0, 138.0, 89.0, 0.8, 0.33, 1300.0};
    }

    /// The operating point's numbers.
    constexpr triode_operating_point triode_op(triode_point p) noexcept {
        return p == triode_point::preamplifier ? triode_operating_point{180.0, 1000.0, 4000.0}
               : p == triode_point::power      ? triode_operating_point{230.0, 750.0, 1500.0}
                                               : triode_operating_point{100.0, 1000.0, 4000.0};
    }


    /// The plate current in amps: the enhanced Koren law, TASLP Eq. 8.
    inline double triode_plate_current(const triode_tube_params& t, double vpc, double vgc) noexcept {
        if (vpc <= 0.0) {
            return 0.0;
        }
        const double z = t.kp * (1.0 / t.mu + (vgc + t.vct) / std::sqrt(t.kvb + vpc * vpc));
        // log1p(exp(z)), z itself where exp would overflow.
        const double s  = (z > 60.0) ? z : std::log1p(std::exp(std::max(z, -60.0)));
        const double e1 = (vpc / t.kp) * s;
        return (e1 > 0.0) ? 2.0 * std::pow(e1, t.ex) / t.kg : 0.0;
    }

    /// The grid current in amps: TASLP Eq. 9, 0 below the conduction threshold.
    inline double triode_grid_current(const triode_tube_params& t, double vgc) noexcept {
        return (vgc < t.va) ? 0.0 : (vgc - t.va) / t.rgk;
    }


    /// A stage's static curve: the plate's swing from quiescent at each grid voltage, and its
    /// quiescent point.
    template <typename S>
    struct triode_curve {
        static constexpr std::size_t points = 1025; ///< odd, so the quiescent point is a point
        static constexpr double      span_v = 30.0; ///< the grid swing it covers, either way

        std::array<S, points> swing;     ///< plate volts from quiescent, inverted as the stage is
        S                     gain;      ///< the small-signal gain's magnitude, 1 where cut off
        double                bias_v;    ///< the cathode's self-bias
        double                plate_v;   ///< the quiescent plate voltage
        double                current_a; ///< the quiescent plate current

        /// The swing at `grid_volts`, clamped at the table's ends.
        S at(S grid_volts) const noexcept {
            const S p = (grid_volts / S(span_v) + S(1)) * S(0.5) * static_cast<S>(points - 1);
            if (p <= S(0)) {
                return swing[0];
            }
            if (p >= static_cast<S>(points - 1)) {
                return swing[points - 1];
            }
            const S           f = std::floor(p);
            const std::size_t i = static_cast<std::size_t>(f);
            const S           u = p - f;
            return swing[i] + u * (swing[i + 1] - swing[i]);
        }

        /// The curve of `tube` at `point`, solved at its first call (outside the audio path: a
        /// design's `make()` makes it) and held for the program's life.
        static const triode_curve& of(triode_tube tube, triode_point point) noexcept;
    };


    /// tap.triode~'s attributes, in its units, at its defaults.
    struct triode_spec {
        triode_tube  tube     = triode_tube::t6c5;         ///< the valve
        triode_point point    = triode_point::demodulator; ///< the operating point
        double       drive    = 1.0;                       ///< peak grid volts for a full-scale input
        double       highpass = 20.0;                      ///< the coupling's corner, Hz
        double       lowpass  = 12000.0;                   ///< the plate's pole, Hz
    };


    /// The stage's numbers at one rate, in S.
    template <typename S>
    struct triode_design {
        const triode_curve<S>* curve; ///< the tube's curve at the point, in static storage
        S                      drive; ///< grid volts for a unit input
        S                      a_hp;  ///< the high-pass's one-pole coefficient
        S                      a_lp;  ///< the low-pass's
        std::size_t            tail;  ///< frames to let go of a full-scale input

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite and
        /// `out_of_range` where the rate is not above 0. The drive is held to its range.
        static catenae::expected<triode_design, catenae::status> make(const triode_spec& spec, double rate) noexcept;
    };


    /// The triode stage's memory for one channel: the two one-poles.
    template <typename S>
    struct triode_channel {
        S hp; ///< the high-pass's low-passed input
        S lp; ///< the low-pass's output
    };


    /// One sample through a triode stage of `curve` at `drive`: the high-pass, the curve normalized
    /// by the small-signal gain and the drive, the low-pass. TapTools' `triode::process`.
    template <typename S>
    S triode_step(const triode_curve<S>& curve, S drive, S a_hp, S a_lp, triode_channel<S>& ch, S x) noexcept {
        ch.hp += a_hp * (x - ch.hp);
        const S y = curve.at((x - ch.hp) * drive) / (curve.gain * drive);
        ch.lp += a_lp * (y - ch.lp);
        return ch.lp;
    }


    /// tap.triode~ over `Ch` interleaved channels.
    template <typename S, std::size_t Ch>
    class triode_stage : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the grid
        using output_port                       = catenae::port<S, Ch>;  ///< the plate, inverted and normalized
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = triode_design<S>;      ///< what it runs
        using spec_type                         = triode_spec;           ///< what a design is made from
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< its one-poles have none

        /// The stage's memory: each channel's filters.
        struct state {
            std::array<triode_channel<S>, Ch> ch; ///< each channel's
        };

        /// A stage of `design`.
        explicit triode_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The stage of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<triode_stage, catenae::status> make(const triode_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return triode_stage(*design);
        }

        /// The design it runs.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// The filters at rest.
        static void reset(state& st) noexcept {
            st = state{};
        }

        /// The low-pass's group delay at DC, (1 - a) / a frames.
        catenae::stage_latency latency() const noexcept {
            const float a = static_cast<float>(m_design.a_lp);
            const float d = a > 0.0f ? (1.0f - a) / a : 0.0f;
            return {d, d};
        }

        /// The frames the high-pass's memory takes to fall to 1e-15 of a full-scale input, and the
        /// low-pass's after it.
        std::size_t tail_frames() const noexcept {
            return m_design.tail;
        }

        /// The same: the curve is exactly 0 at rest.
        std::size_t practical_tail_frames() const noexcept {
            return m_design.tail;
        }

        /// None.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The stage over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t      frames = std::min(in.size(), out.size()) / Ch;
            const triode_curve<S>& curve  = *m_design.curve;
            for (std::size_t n = 0; n < frames; ++n) {
                for (std::size_t c = 0; c < Ch; ++c) {
                    out[n * Ch + c] =
                        triode_step(curve, m_design.drive, m_design.a_hp, m_design.a_lp, st.ch[c], in[n * Ch + c]);
                }
            }
            return frames;
        }

      private:
        design_type m_design;
    };


    namespace detail_triode {

        constexpr int    k_solve_steps = 48; // bisections a point
        constexpr double k_pi          = 3.14159265358979323846;

        // The plate voltage at a grid-to-cathode voltage: the load line falls and the current rises
        // with the plate voltage, so their difference is monotone and bisection cannot miss.
        inline double solve_plate(const triode_tube_params& t, const triode_operating_point& op, double vgc,
                                  double vk) noexcept {
            double lo = 0.0;
            double hi = op.vbias;
            for (int i = 0; i < k_solve_steps; ++i) {
                const double mid = 0.5 * (lo + hi);
                if (triode_plate_current(t, mid, vgc) < (op.vbias - vk - mid) / op.rp) {
                    lo = mid;
                }
                else {
                    hi = mid;
                }
            }
            return 0.5 * (lo + hi);
        }

        inline double span_of(std::size_t i) noexcept {
            constexpr std::size_t n = triode_curve<double>::points;
            return (2.0 * static_cast<double>(i) / static_cast<double>(n - 1) - 1.0) * triode_curve<double>::span_v;
        }

        // The cathode's self-bias by a damped fixed point, then the curve around it; TapTools'
        // `triode::build`.
        template <typename S>
        triode_curve<S> build(triode_tube tube, triode_point point) noexcept {
            const triode_tube_params     t  = triode_params(tube);
            const triode_operating_point op = triode_op(point);
            constexpr std::size_t        n  = triode_curve<S>::points;
            triode_curve<S>              c{};
            std::array<double, n>        curve{};
            double                       vk = 1.0;
            for (int i = 0; i < 200; ++i) {
                const double vp = solve_plate(t, op, -vk, vk);
                vk              = 0.8 * vk + 0.2 * (triode_plate_current(t, vp, -vk) * op.rk);
            }
            const double vp0 = solve_plate(t, op, -vk, vk);
            c.bias_v         = vk;
            c.plate_v        = vp0;
            c.current_a      = triode_plate_current(t, vp0, -vk);
            for (std::size_t i = 0; i < n; ++i) {
                curve[i]   = solve_plate(t, op, span_of(i) - vk, vk) - vp0;
                c.swing[i] = static_cast<S>(curve[i]);
            }
            const std::size_t mid  = n / 2;
            const double      dv   = span_of(mid + 1) - span_of(mid - 1);
            double            gain = std::abs((curve[mid + 1] - curve[mid - 1]) / dv);
            if (!(gain > 1e-9)) {
                gain = 1.0; // a cut-off point has no gain to normalize by
            }
            c.gain = static_cast<S>(gain);
            return c;
        }


        template <typename S>
        struct all_curves {
            std::array<triode_curve<S>, 9> c;
            all_curves() noexcept {
                for (int t = 0; t < 3; ++t) {
                    for (int p = 0; p < 3; ++p) {
                        c[static_cast<std::size_t>(3 * t + p)] =
                            build<S>(static_cast<triode_tube>(t), static_cast<triode_point>(p));
                    }
                }
            }
        };

    } // namespace detail_triode


    template <typename S>
    const triode_curve<S>& triode_curve<S>::of(triode_tube tube, triode_point point) noexcept {
        static const detail_triode::all_curves<S> all;
        const int                                 t = std::clamp(static_cast<int>(tube), 0, 2);
        const int                                 p = std::clamp(static_cast<int>(point), 0, 2);
        return all.c[static_cast<std::size_t>(3 * t + p)];
    }


    template <typename S>
    catenae::expected<triode_design<S>, catenae::status> triode_design<S>::make(const triode_spec& spec,
                                                                                double             rate) noexcept {
        if (!(std::isfinite(spec.drive) && std::isfinite(spec.highpass) && std::isfinite(spec.lowpass)
              && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        using detail_triode::k_pi;
        triode_design d{};
        d.curve          = &triode_curve<S>::of(spec.tube, spec.point);
        d.drive          = static_cast<S>(std::clamp(spec.drive, 0.001, 40.0));
        const double ahp = 1.0 - std::exp(-2.0 * k_pi * std::max(spec.highpass, 0.0) / rate);
        const double alp = 1.0 - std::exp(-2.0 * k_pi * std::max(spec.lowpass, 1.0) / rate);
        d.a_hp           = static_cast<S>(ahp);
        d.a_lp           = static_cast<S>(alp);
        // The high-pass's memory, at most a full-scale input, falls by 1 - a a frame, and the curve's
        // output with it where the curve is a line (it is exactly 0 at rest); the low-pass follows
        // by its own 1 - a.
        const auto frames = [](double a, double top) {
            return a >= 1.0 ? 1.0 : a > 0.0 ? std::ceil(std::log(1e-15 / top) / std::log(1.0 - a)) : 0.0;
        };
        d.tail = static_cast<std::size_t>(frames(ahp, 1.0) + frames(alp, 1.0)) + 2;
        return d;
    }


    /// tap.triode~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using triode = host<triode_stage<S, Ch>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::triode_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TRIODE_H
