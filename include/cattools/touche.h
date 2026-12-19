/// @file touche.h
/// @brief `cattools::touche_stage`: tap.touche~, the Ondes Martenot's intensity key, a stage.
///
/// tap.touche~, carried from TapTools' `touche.h` at a2b2260: the *touche d'intensité*, the pressure
/// key the player's left hand rides, as the gain it gives. The curve is the published measurement,
/// not a model: Quartier, Meurisse, Colmars, Frelat and Vaiedelich, "Intensity Key of the Ondes
/// Martenot: An Early Mechanical Haptic Device", Acta Acustica united with Acustica 101(2), 421-428,
/// 2015, Table II, the boundaries of six nuances over 50 dB, at 4.3 to 8.8 mm of the key's travel or
/// at 0.39 to 9.6 N of the finger's force. The seven points are joined by Fritsch and Carlson's
/// monotone cubic (SIAM J. Numer. Anal. 17, 1980), which passes through each and cannot overshoot,
/// and the curve tabulated at 1,025 points in the measured band, full press 0 dB, and read by
/// linear interpolation. The position is 0 to 1 of the key's physical travel, 9.5 mm (or of 9.6 N):
/// below the measured band the key is silent, exactly 0, the bending of its strip before it reaches
/// the powder bag, about the first 45 % of the throw; above it, the gain is 1. The paper finds the
/// intensity follows the position and not the gesture's speed, so the law has no memory.
///
/// Where `Signal` is not set the position is the design's, and a change ramps to it in position
/// over the smoothing time, as TapTools' attribute does; where it is set, the position is a control
/// of catenae's `unit::level`, 0 to 1 of the travel, read every frame, as tap.touche~'s right inlet
/// is, and `run_held` carries on at the last frame's position, or the design's before any frame. A
/// position is held to 0 to 1 and one that is not a number is 0, silence, where TapTools passes it
/// on. A change of the column (the travel or the force) applies from the next call. In `double`
/// every expression is TapTools', its curve's table the same numbers; in `float` the lookup runs in
/// `float` over the table rounded to `float`. A frame calls nothing of the maths library.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in and out, interleaved, in place                                      |
/// | Controls   | where `Signal`, the position, `unit::level`, 0 to 1, 0 for not a number; held, the    |
/// |            | last frame's, at rest the design's                                                    |
/// | Spec       | position 0 to 1; the column, travel or force; smoothing ms                            |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | exact: 0                                                                              |
/// | Tail       | none                                                                                  |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
///
/// The limits are the measurement's: one instrument (No. 320), whose key's weight and thickness
/// differ from another's by more than 10 %; pressing only, the release not measured, so the same
/// curve both ways (TapTools' assumption); and a shape, not a level, the paper's dB_SPL taken
/// relative to full press.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TOUCHE_H
#define CATTOOLS_TOUCHE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"

CATTOOLS_BEGIN_NAMESPACE


/// The measured column the position reads.
enum class touche_mode : int {
    displacement, ///< millimetres of the key's travel, the paper's primary map
    force,        ///< newtons of the finger's force, the same table's other column
};


/// The key's numbers: Quartier et al. 2015, Table II, and the travel they sit in.
struct touche_measurement {
    static constexpr std::size_t points = 7; ///< the nuances' boundaries

    /// dB_SPL at each boundary.
    static constexpr std::array<double, points> db = {{45.0, 53.3, 61.6, 70.0, 78.3, 86.6, 95.0}};

    /// The key's displacement there, mm.
    static constexpr std::array<double, points> mm = {{4.3, 5.3, 5.9, 6.4, 6.8, 7.3, 8.8}};

    /// The finger's force there, N.
    static constexpr std::array<double, points> newtons = {{0.39, 0.47, 0.52, 0.62, 0.82, 1.34, 9.60}};

    static constexpr double travel_mm = 9.5;  ///< the key's physical travel, which 0 to 1 spans
    static constexpr double travel_n  = 9.60; ///< the force axis's
};


/// A curve tabulated over the measured band, full press 1, and where the band sits in the travel.
template <typename S>
struct touche_curve {
    static constexpr std::size_t size = 1025; ///< the table's points, about 4.4 um apart

    std::array<S, size> gain;  ///< linear, from the band's floor to its top
    S                   floor; ///< the band's floor, a position
    S                   top;   ///< and its top

    /// The gain at position `p`, 0 to 1 of the travel: 0 below the floor, 1's table entry above
    /// the top, the table interpolated between.
    S at(S p) const noexcept {
        const S q = std::clamp(p, S(0), S(1));
        if (q < floor) {
            return S(0);
        }
        if (q >= top) {
            return gain[size - 1];
        }
        const S           t = (q - floor) / (top - floor) * static_cast<S>(size - 1);
        const S           f = std::floor(t);
        const std::size_t i = static_cast<std::size_t>(f);
        const S           a = t - f;
        return gain[i] * (S(1) - a) + gain[i + 1] * a;
    }

    /// The curve for `mode`, made at its first call (outside the audio path: a design's
    /// `from_spec()` makes it) and held for the program's life.
    static const touche_curve& of(touche_mode mode) noexcept;
};


/// tap.touche~'s attributes, in its units, at its defaults.
struct touche_spec {
    double      position = 0.0;                       ///< 0 to 1 of the travel; at rest, silent
    touche_mode mode     = touche_mode::displacement; ///< the column
    double      smooth   = 20.0;                      ///< ms a change of the position takes
    double      rate_hz  = 48000.0;                   ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr touche_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &touche_spec::rate_hz, value);
    }
};


/// The position of `mm` millimetres of the key's travel.
constexpr double touche_position_of_mm(double mm) noexcept {
    return mm / touche_measurement::travel_mm;
}


/// The position of `n` newtons of the finger's force.
constexpr double touche_position_of_newtons(double n) noexcept {
    return n / touche_measurement::travel_n;
}


/// The key's numbers at one rate, in S.
template <typename S>
struct touche_design {
    const touche_curve<S>* curve;       ///< the column's curve, in static storage
    S                      position;    ///< 0 to 1 of the travel
    touche_mode            mode;        ///< the column
    std::uint32_t          ramp_frames; ///< frames a change of the position takes

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. The position is held to 0 to 1.
    static catenae::expected<touche_design, catenae::status> from_spec(const touche_spec& spec) noexcept;
};


namespace detail {

    /// Nothing where the key's position is its design's.
    template <typename S, bool Signal>
    struct position_controls {};


    /// Where it is a signal, one control of catenae's `unit::level`, 0 to 1 of the travel.
    template <typename S>
    struct position_controls<S, true> {
        using controls = catenae::control_list<catenae::control_port_for<S, catenae::unit::level>>; ///< the position
    };

} // namespace detail


/// tap.touche~ over `Ch` interleaved channels, one key on all of them; the position the design's,
/// or a control of `unit::level` where `Signal` is set.
template <typename S, std::size_t Ch, bool Signal = false>
class touche_stage : public catenae::one_to_one, public detail::position_controls<S, Signal> {
  public:
    using input_port                                  = catenae::port<S, Ch>;  ///< the audio
    using output_port                                 = catenae::port<S, Ch>;  ///< the audio, scaled by the key
    using workspace                                   = catenae::no_workspace; ///< nothing
    using sample_type                                 = S;                     ///< its type
    using design_type                                 = touche_design<S>;      ///< what it runs
    using spec_type                                   = touche_spec;           ///< what a design is made from
    static constexpr bool           is_in_place       = true;
    static constexpr bool           has_exact_latency = true;
    static constexpr catenae::ratio exact_latency{0, 1}; ///< none

    /// The stage's memory: the position it stands at.
    struct state {
        coefficient_ramp<S, 1> ramp; ///< the position: ramping to the design's, or a control's last
        S                      rest; ///< the design's position it last took up, where `Signal`
    };

    /// A key of `design`.
    explicit touche_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The key of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<touche_stage, catenae::status> from_spec(const touche_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return touche_stage(*design);
    }

    /// The design it runs or ramps to.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call; its position ramped to.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At the design's position.
    void reset(state& st) const noexcept {
        st = state{};
        st.ramp.snap({m_design.position});
        st.rest = m_design.position;
    }

    /// None.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// None.
    static constexpr std::size_t tail_frames() noexcept {
        return 0;
    }

    /// None.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return 0;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The audio in `in` scaled by the key into `out`.
    template <bool B = Signal, std::enable_if_t<!B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t      frames = std::min(in.size(), out.size()) / Ch;
        const touche_curve<S>& curve  = *m_design.curve;
        st.ramp.follow({m_design.position}, m_design.ramp_frames);
        for (std::size_t n = 0; n < frames; ++n) {
            st.ramp.tick();
            scale(in, out, n, curve.at(st.ramp.current[0]));
        }
        return frames;
    }

    /// The same, the key at each frame's position in `position`.
    template <bool B = Signal, std::enable_if_t<B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> position) const noexcept {
        const std::size_t      frames = std::min(in.size(), out.size()) / Ch;
        const touche_curve<S>& curve  = *m_design.curve;
        take_up(st);
        for (std::size_t n = 0; n < frames; ++n) {
            const S p = held_position(position[n]);
            st.ramp.snap({p});
            scale(in, out, n, curve.at(p));
        }
        return frames;
    }

    /// The same with the position held: the last frame's, or the design's.
    template <bool B = Signal, std::enable_if_t<B, int> = 0>
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size()) / Ch;
        take_up(st);
        const S gain = m_design.curve->at(st.ramp.current[0]);
        for (std::size_t n = 0; n < frames; ++n) {
            scale(in, out, n, gain);
        }
        return frames;
    }

    /// The position a control's value gives: held to 0 to 1, and 0, silence, for one that is not
    /// a number.
    static S held_position(S p) noexcept {
        return p >= S(0) ? (p <= S(1) ? p : S(1)) : S(0);
    }

  private:
    // A new design's position takes over from the control's last value.
    void take_up(state& st) const noexcept {
        if (detail::differs(m_design.position, st.rest)) {
            st.rest = m_design.position;
            st.ramp.snap({st.rest});
        }
    }

    // Frame `n` of `in` times `gain` into `out`.
    static void scale(catenae::span<const S> in, catenae::span<S> out, std::size_t n, S gain) noexcept {
        for (std::size_t c = 0; c < Ch; ++c) {
            out[n * Ch + c] = in[n * Ch + c] * gain;
        }
    }

    design_type m_design;
};


namespace detail {

    // Fritsch and Carlson's monotone cubic through the seven points, in `double`, TapTools' to
    // its order of operations.
    struct pchip {
        using points_t                = std::array<double, touche_measurement::points>;
        static constexpr int k_points = static_cast<int>(touche_measurement::points);

        points_t x{};
        points_t y{};
        points_t m{};

        pchip(const points_t& xs, const points_t& ys) noexcept
        : x(xs)
        , y(ys) {
            std::array<double, touche_measurement::points - 1> h{};
            std::array<double, touche_measurement::points - 1> delta{};
            for (int i = 0; i < k_points - 1; ++i) {
                const auto u = static_cast<std::size_t>(i);
                h[u]         = x[u + 1] - x[u];
                delta[u]     = (y[u + 1] - y[u]) / h[u];
            }
            // Interior slopes: a weighted harmonic mean, 0 where the slope changes sign.
            for (int i = 1; i < k_points - 1; ++i) {
                const auto   u  = static_cast<std::size_t>(i);
                const double d0 = delta[u - 1];
                const double d1 = delta[u];
                if (d0 * d1 <= 0.0) {
                    m[u] = 0.0;
                }
                else {
                    const double w1 = 2.0 * h[u] + h[u - 1];
                    const double w2 = h[u] + 2.0 * h[u - 1];
                    m[u]            = (w1 + w2) / (w1 / d0 + w2 / d1);
                }
            }
            m[0]            = end_slope(h[0], h[1], delta[0], delta[1]);
            m[k_points - 1] = end_slope(h[k_points - 2], h[k_points - 3], delta[k_points - 2], delta[k_points - 3]);
        }

        // The one-sided three-point slope at an end, limited so that segment stays monotone.
        static double end_slope(double h0, double h1, double d0, double d1) noexcept {
            double s = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
            if (s * d0 <= 0.0) {
                s = 0.0;
            }
            else if (d0 * d1 <= 0.0 && std::abs(s) > std::abs(3.0 * d0)) {
                s = 3.0 * d0;
            }
            return s;
        }

        double at(double t) const noexcept {
            if (t <= x[0]) {
                return y[0];
            }
            if (t >= x[k_points - 1]) {
                return y[k_points - 1];
            }
            int i = 0;
            while (i < k_points - 2 && t >= x[static_cast<std::size_t>(i + 1)]) {
                ++i;
            }
            const auto   u   = static_cast<std::size_t>(i);
            const double h   = x[u + 1] - x[u];
            const double s   = (t - x[u]) / h;
            const double s2  = s * s;
            const double s3  = s2 * s;
            const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
            const double h10 = s3 - 2.0 * s2 + s;
            const double h01 = -2.0 * s3 + 3.0 * s2;
            const double h11 = s3 - s2;
            return h00 * y[u] + h10 * h * m[u] + h01 * y[u + 1] + h11 * h * m[u + 1];
        }
    };


    template <typename S>
    touche_curve<S> touche_curve_of(touche_mode mode) noexcept {
        using tm              = touche_measurement;
        const bool      force = mode == touche_mode::force;
        const pchip     curve(force ? tm::newtons : tm::mm, tm::db);
        const double    lo     = force ? tm::newtons.front() : tm::mm.front();
        const double    hi     = force ? tm::newtons.back() : tm::mm.back();
        const double    travel = force ? tm::travel_n : tm::travel_mm;
        touche_curve<S> c{};
        c.floor = static_cast<S>(lo / travel);
        c.top   = static_cast<S>(hi / travel);
        for (std::size_t i = 0; i < touche_curve<S>::size; ++i) {
            const double q  = static_cast<double>(i) / static_cast<double>(touche_curve<S>::size - 1);
            const double db = curve.at(lo + q * (hi - lo)) - tm::db.back();
            c.gain[i]       = static_cast<S>(std::pow(10.0, db / 20.0));
        }
        return c;
    }

} // namespace detail


template <typename S>
const touche_curve<S>& touche_curve<S>::of(touche_mode mode) noexcept {
    static const touche_curve displacement = detail::touche_curve_of<S>(touche_mode::displacement);
    static const touche_curve force        = detail::touche_curve_of<S>(touche_mode::force);
    return mode == touche_mode::force ? force : displacement;
}


template <typename S>
catenae::expected<touche_design<S>, catenae::status> touche_design<S>::from_spec(const touche_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.position) && std::isfinite(spec.smooth) && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    touche_design d{};
    d.mode        = spec.mode == touche_mode::force ? touche_mode::force : touche_mode::displacement;
    d.curve       = &touche_curve<S>::of(d.mode);
    d.position    = static_cast<S>(std::clamp(spec.position, 0.0, 1.0));
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    return d;
}


/// tap.touche~ as a host holds it.
template <typename S, std::size_t Ch = 1, bool Signal = false>
using touche = host<touche_stage<S, Ch, Signal>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch, bool Signal>
    struct is_stage<cattools::touche_stage<S, Ch, Signal>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TOUCHE_H
