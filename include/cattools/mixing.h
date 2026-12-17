/// @file mixing.h
/// @brief `cattools::crossfade_stage`, `cattools::pan_stage` and `cattools::split_stage`: tap.crossfade~,
/// tap.pan~ and tap.split~, the first two with their position a control.
///
/// The three Max objects' own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools': their
/// expressions in their order, which the battery pins.
///
/// - tap.crossfade~ weighs input A by w_a and input B by w_b at a position p from 0 (A) to 1 (B):
///   equal power, w_a = cos(p pi/2) and w_b = sin(p pi/2), or linear, 1 - p and p.
/// - tap.pan~ places a mono input at a position p from -1 (left) to 1 (right), s = (p + 1) / 2:
///   equal power, cos(s pi/2) and sin(s pi/2); linear, 1 - s and s; or square root, sqrt(1 - s)
///   and sqrt(s).
/// - tap.split~ sends a frame between `low` and `high`, both included, to its first output and
///   anything else to its second, the third 1 where it went to the first and 0 where not.
///
/// Each position is a control of catenae's `unit::level`, a value a frame, as the Max object's
/// signal inlet is; `run_held` carries on at the last frame's value, or the design's before any
/// frame, and a new design's value takes over from the control's last. A position is held to its
/// range and one that is not a number is 0, the crossfade's A and the pan's centre. The split's
/// limits are its design's: as signals they would be two controls of one unit, which catenae
/// refuses (tap/catenae#135). The Max objects' `mode` attribute changes nothing in TapTools
/// either. A frame calls `cos` and `sin`, or `sqrt` twice, where a position moves.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | crossfade `port<S, 2>` in, A and B, `port<S, 1>` out; pan `port<S, 1>` in, `port<S, 2>` |
/// |            | out; split `port<S, 1>` in, `port<S, 3>` out                                        |
/// | Controls   | `unit::level`: the crossfade's position 0 to 1 and the pan's -1 to 1, each 0 for not a  |
/// |            | number; held, the last frame's or the design's                                      |
/// | Spec       | the shape; the position; the limits                                                 |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none, exact                                                                         |
/// | Tail       | none                                                                                |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | tap.split~'s limits as signals, two controls of one unit (tap/catenae#135)          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_MIXING_H
#define CATTOOLS_MIXING_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "catenae/unit.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.crossfade~'s curves.
enum class crossfade_shape : int {
    equal_power, ///< cos and sin of a quarter turn
    linear,      ///< 1 - p and p
};


/// tap.crossfade~'s attributes.
struct crossfade_spec {
    crossfade_shape shape    = crossfade_shape::equal_power; ///< the curve
    double          position = 0.5;                          ///< 0 (A) to 1 (B)
    double          rate_hz  = 48000.0;                      ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr crossfade_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &crossfade_spec::rate_hz, value);
    }
};


/// tap.pan~'s curves.
enum class pan_shape : int {
    equal_power, ///< cos and sin of a quarter turn
    linear,      ///< 1 - s and s
    square_root, ///< sqrt(1 - s) and sqrt(s)
};


/// tap.pan~'s attributes.
struct pan_spec {
    pan_shape shape    = pan_shape::equal_power; ///< the curve
    double    position = 0.0;                    ///< -1 (left) to 1 (right)
    double    rate_hz  = 48000.0;                ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr pan_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &pan_spec::rate_hz, value);
    }
};


/// tap.split~'s attributes.
struct split_spec {
    double low     = 0.0;     ///< the in-range region's lower limit, included
    double high    = 1.0;     ///< and its upper, included
    double rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr split_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &split_spec::rate_hz, value);
    }
};


namespace detail {

    /// `design`, or `invalid_argument` where the rate or one of `values` is not finite and
    /// `out_of_range` where the rate is not above 0.
    template <typename D, typename... V>
    catenae::expected<D, catenae::status> designed_unless_refused(const D& design, double rate, V... values) noexcept {
        if (!(std::isfinite(rate) && (std::isfinite(values) && ...))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        return design;
    }

    /// A value held to [lo, hi], and 0 for one that is not a number.
    template <typename S>
    S held_between(S v, S lo, S hi) noexcept {
        return v >= lo ? (v <= hi ? v : hi) : (v < lo ? lo : S(0));
    }

    /// What every stage here shares: a control's value, the design's before any frame, which a new
    /// design's takes over from.
    template <typename S>
    struct held_value {
        S value; ///< the last frame's, or the design's
        S rest;  ///< the design's it last took up

        void start(S design) noexcept {
            value = design;
            rest  = design;
        }

        void take_up(S design) noexcept {
            if (differs(design, rest)) {
                rest  = design;
                value = design;
            }
        }
    };

} // namespace detail


/// The crossfade's numbers.
template <typename S>
struct crossfade_design {
    S               position; ///< 0 to 1
    crossfade_shape shape;    ///< the curve

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0. The position is held to 0 to 1.
    static catenae::expected<crossfade_design, catenae::status> from_spec(const crossfade_spec& spec) noexcept {
        const crossfade_design d{static_cast<S>(std::clamp(spec.position, 0.0, 1.0)), spec.shape};
        return detail::designed_unless_refused(d, spec.rate_hz, spec.position);
    }
};


/// tap.crossfade~: A and B in, one out, the position a control.
template <typename S>
class crossfade_stage : public catenae::one_to_one_immediate {
  public:
    using input_port  = catenae::port<S, 2>;                                                       ///< A, B
    using output_port = catenae::port<S, 1>;                                                       ///< the blend
    using controls    = catenae::control_list<catenae::control_port_for<S, catenae::unit::level>>; ///< the position
    using workspace   = catenae::no_workspace;                                                     ///< nothing
    using sample_type = S;                                                                         ///< its type
    using design_type = crossfade_design<S>;                                                       ///< what it runs
    using spec_type   = crossfade_spec; ///< what a design is made from
    static constexpr bool is_in_place = false;

    /// The position and the two weights it gives.
    struct state {
        detail::held_value<S> position;    ///< the last frame's, or the design's
        S                     weights_for; ///< the position the weights are for
        S                     a;           ///< A's weight
        S                     b;           ///< B's weight
    };

    /// A crossfade of `design`.
    explicit crossfade_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The crossfade of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<crossfade_stage, catenae::status> from_spec(const crossfade_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return crossfade_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, its position taking over from the control's last.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At the design's position.
    void reset(state& st) const noexcept {
        st = state{};
        st.position.start(m_design.position);
        st.weights_for = S(-1);
    }

    /// The position a control's value gives: held to 0 to 1, and 0 for one that is not a number.
    static S held_position(S p) noexcept {
        return detail::held_between(p, S(0), S(1));
    }

    /// A and B in `in` blended into `out`, each frame at its position in `position`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> position) const noexcept {
        const std::size_t frames = std::min(in.size() / 2, out.size());
        st.position.take_up(m_design.position);
        for (std::size_t n = 0; n < frames; ++n) {
            st.position.value = held_position(position[n]);
            out[n]            = blend(st, in[2 * n], in[2 * n + 1]);
        }
        return frames;
    }

    /// The same at the last frame's position, or the design's.
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size() / 2, out.size());
        st.position.take_up(m_design.position);
        for (std::size_t n = 0; n < frames; ++n) {
            out[n] = blend(st, in[2 * n], in[2 * n + 1]);
        }
        return frames;
    }

  private:
    S blend(state& st, S a, S b) const noexcept {
        const S p = st.position.value;
        if (detail::differs(p, st.weights_for)) {
            st.weights_for = p;
            if (m_design.shape == crossfade_shape::equal_power) {
                const S rad = p * static_cast<S>(1.57079632679489661923);
                st.a        = std::cos(rad);
                st.b        = std::sin(rad);
            }
            else {
                st.a = S(1) - p;
                st.b = p;
            }
        }
        return a * st.a + b * st.b;
    }

    design_type m_design;
};


/// The pan's numbers.
template <typename S>
struct pan_design {
    S         position; ///< -1 to 1
    pan_shape shape;    ///< the curve

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0. The position is held to -1 to 1.
    static catenae::expected<pan_design, catenae::status> from_spec(const pan_spec& spec) noexcept {
        const pan_design d{static_cast<S>(std::clamp(spec.position, -1.0, 1.0)), spec.shape};
        return detail::designed_unless_refused(d, spec.rate_hz, spec.position);
    }
};


/// tap.pan~: one in, left and right out, the position a control.
template <typename S>
class pan_stage : public catenae::one_to_one_immediate {
  public:
    using input_port  = catenae::port<S, 1>;                                                       ///< the audio
    using output_port = catenae::port<S, 2>;                                                       ///< left, right
    using controls    = catenae::control_list<catenae::control_port_for<S, catenae::unit::level>>; ///< the position
    using workspace   = catenae::no_workspace;                                                     ///< nothing
    using sample_type = S;                                                                         ///< its type
    using design_type = pan_design<S>;                                                             ///< what it runs
    using spec_type   = pan_spec; ///< what a design is made from
    static constexpr bool is_in_place = false;

    /// The position and the two weights it gives.
    struct state {
        detail::held_value<S> position;    ///< the last frame's, or the design's
        S                     weights_for; ///< the position the weights are for
        S                     left;        ///< the left's weight
        S                     right;       ///< the right's
    };

    /// A pan of `design`.
    explicit pan_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The pan of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<pan_stage, catenae::status> from_spec(const pan_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return pan_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, its position taking over from the control's last.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At the design's position.
    void reset(state& st) const noexcept {
        st = state{};
        st.position.start(m_design.position);
        st.weights_for = S(-2);
    }

    /// The position a control's value gives: held to -1 to 1, and 0, the centre, for one that is
    /// not a number.
    static S held_position(S p) noexcept {
        return detail::held_between(p, S(-1), S(1));
    }

    /// `in` placed into `out`, each frame at its position in `position`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> position) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size() / 2);
        st.position.take_up(m_design.position);
        for (std::size_t n = 0; n < frames; ++n) {
            st.position.value = held_position(position[n]);
            place(st, in[n], out.data() + 2 * n);
        }
        return frames;
    }

    /// The same at the last frame's position, or the design's.
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size() / 2);
        st.position.take_up(m_design.position);
        for (std::size_t n = 0; n < frames; ++n) {
            place(st, in[n], out.data() + 2 * n);
        }
        return frames;
    }

  private:
    void place(state& st, S x, S* out) const noexcept {
        const S p = st.position.value;
        if (detail::differs(p, st.weights_for)) {
            st.weights_for = p;
            const S scaled = S(0.5) * (p + S(1));
            if (m_design.shape == pan_shape::linear) {
                st.left  = S(1) - scaled;
                st.right = scaled;
            }
            else if (m_design.shape == pan_shape::square_root) {
                st.left  = std::sqrt(S(1) - scaled);
                st.right = std::sqrt(scaled);
            }
            else {
                const S rad = scaled * static_cast<S>(1.57079632679489661923);
                st.left     = std::cos(rad);
                st.right    = std::sin(rad);
            }
        }
        out[0] = x * st.left;
        out[1] = x * st.right;
    }

    design_type m_design;
};


/// The split's limits.
template <typename S>
struct split_design {
    S low;  ///< included
    S high; ///< included

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0.
    static catenae::expected<split_design, catenae::status> from_spec(const split_spec& spec) noexcept {
        const split_design d{static_cast<S>(spec.low), static_cast<S>(spec.high)};
        return detail::designed_unless_refused(d, spec.rate_hz, spec.low, spec.high);
    }
};


/// tap.split~: one in; the frame in range, the frame outside it and the comparison out.
template <typename S>
class split_stage : public catenae::one_to_one_immediate {
  public:
    using input_port                    = catenae::port<S, 1>;   ///< the value
    using output_port                   = catenae::port<S, 3>;   ///< in range, outside, the comparison
    using workspace                     = catenae::no_workspace; ///< nothing
    using sample_type                   = S;                     ///< its type
    using design_type                   = split_design<S>;       ///< what it runs
    using spec_type                     = split_spec;            ///< what a design is made from
    static constexpr bool is_in_place   = false;
    static constexpr bool rests_at_zero = true; ///< it remembers nothing

    /// Nothing.
    struct state {};

    /// A split of `design`.
    explicit split_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The split of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<split_stage, catenae::status> from_spec(const split_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return split_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// `in` split into `out` between the design's limits.
    std::size_t run(state&, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size() / 3);
        for (std::size_t n = 0; n < frames; ++n) {
            const S x  = in[n];
            S*      to = out.data() + 3 * n;
            if (x >= m_design.low && x <= m_design.high) {
                to[0] = x;
                to[1] = S(0);
                to[2] = S(1);
            }
            else {
                to[0] = S(0);
                to[1] = x;
                to[2] = S(0);
            }
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// tap.crossfade~ as a host holds it.
template <typename S>
using crossfade = host<crossfade_stage<S>>;

/// tap.pan~ as a host holds it.
template <typename S>
using pan = host<pan_stage<S>>;

/// tap.split~ as a host holds it.
template <typename S>
using split = host<split_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::crossfade_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::pan_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::split_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_MIXING_H
