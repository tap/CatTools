/// @file vca.h
/// @brief `cattools::vca_stage`: tap.vca~'s voltage-controlled amplifier, clean, warm or swing, a stage.
///
/// tap.vca~'s circuits, carried from TapTools' `vca.h` at a2b2260. Each multiplies the audio by the
/// gain and runs the product through a saturator:
///
/// - `clean`, the identity: the product alone, bit for bit a multiply;
/// - `warm`, the TB-303's one-transistor class-A stage, a biased tanh with its operating point taken
///   out and its slope at 0 made 1, S(v) = (tanh(d v + b) - tanh(b)) / (d sech^2(b)), d the drive and
///   b the bias, then the output's coupling, a one-pole high-pass at 20 Hz, unless it is turned off;
/// - `swing`, the TR-808's swing-type VCA, a differential pair's odd curve, tanh(d v) / d.
///
/// The saturator sees the product, so its warmth follows the gain. The gain is a control of
/// catenae's `unit::level`, a linear factor a frame that drives every channel, as tap.vca~'s right
/// inlet does; `run_held` carries on at the last frame's gain, or at 1 before any frame, so a host
/// with no gain signal gives its gain attribute as a control that does not move, or none for 1. A
/// gain is held to -16 to 16 (24 dB) and one that is not a number is 0, silence, where TapTools
/// passes either on: what catenae asks of a control, an output that stays finite. A change of the
/// circuit, the drive, the bias or the coupling applies from the next frame, as TapTools' setters
/// do; the high-pass keeps its memory across it.
///
/// In `double` a frame is TapTools' frame. In `float` the warm curve is written
/// tanh(d v) / (d (1 + tanh(d v) tanh(b))), the same function (tanh(x + b) - tanh(b) = tanh(x)
/// sech^2(b) / (1 + tanh(x) tanh(b))) with no difference of two near numbers and exactly 0 at
/// rest, as the TB-303's warm VCA is in `float` (`tb303.h`). The high-pass's coefficient is made
/// between calls; on the audio path a frame calls `tanh` once in `warm` and `swing`.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, Ch>` in and out; the gain a control of `unit::level`                         |
/// | Controls | the gain, -16 to 16, 0 for not a number; held, the last frame's, at rest 1            |
/// | Spec     | the circuit; drive 0.1 to 12; bias -2 to 2; the coupling on or off                    |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | not exact: the warm coupling's high-pass; 0 in the other circuits                      |
/// | Tail     | the warm coupling's high-pass from its largest state to exactly 0; none otherwise      |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_VCA_H
#define CATTOOLS_VCA_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "catenae/unit.h"
#include "cattools/host.h"
#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


/// The amplifier's circuits.
enum class vca_circuit : int {
    clean, ///< a multiply
    warm,  ///< the TB-303's class-A transistor stage, and its output's coupling
    swing  ///< the TR-808's swing-type stage
};


/// tap.vca~'s attributes, in its units, at its defaults.
struct vca_spec {
    vca_circuit circuit  = vca_circuit::clean;
    double      drive    = 2.0;     ///< into the transistor stage, 0.1 to 12
    double      bias     = 0.3;     ///< the warm stage's operating point, -2 to 2
    bool        dc_block = true;    ///< the warm stage's output coupling
    double      rate_hz  = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr vca_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &vca_spec::rate_hz, value);
    }
};


/// The amplifier's numbers at one rate, in S.
template <typename S>
struct vca_design {
    vca_circuit circuit;  ///< which runs
    S           drive;    ///< d
    S           bias;     ///< b
    S           off;      ///< tanh(b)
    S           norm;     ///< 1 / (d sech^2(b))
    S           dc_a;     ///< the coupling's one-pole coefficient
    bool        dc_block; ///< whether the warm stage couples its output
    std::size_t tail;     ///< frames the coupling takes to let go of its largest state

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. The drive and the bias are held to their
    /// ranges.
    static catenae::expected<vca_design, catenae::status> from_spec(const vca_spec& spec) noexcept;
};


/// tap.vca~'s circuits over `Ch` interleaved channels, and the gain, a control, that drives them all.
template <typename S, std::size_t Ch>
class vca_stage : public catenae::one_to_one {
  public:
    using input_port  = catenae::port<S, Ch>; ///< the audio
    using output_port = catenae::port<S, Ch>; ///< the amplified audio
    using controls    = catenae::control_list<catenae::control_port_for<S, catenae::unit::level>>; ///< the gain
    using workspace   = catenae::no_workspace;                                                     ///< nothing
    using sample_type = S;                                                                         ///< its type
    using design_type = vca_design<S>;                                                             ///< what it runs
    using spec_type   = vca_spec; ///< what a design is made from
    static constexpr bool is_in_place       = true;
    static constexpr bool has_exact_latency = false; ///< the warm coupling's high-pass has none

    /// The stage's memory: each channel's coupling, and the gain the held form carries on at.
    struct state {
        std::array<S, Ch> lp;   ///< the high-pass's low-pass
        S                 gain; ///< the last frame's gain, at rest 1
    };

    /// An amplifier of `design`.
    explicit vca_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The amplifier of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<vca_stage, catenae::status> from_spec(const vca_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return vca_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next frame.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The coupling at rest, and the gain 1.
    void reset(state& st) const noexcept {
        st.lp   = {};
        st.gain = S(1);
    }

    /// The gain a control's value gives: held to -16 to 16, and 0 for one that is not a number,
    /// which fails both comparisons.
    static S held_gain(S c) noexcept {
        return c >= S(-16) ? (c <= S(16) ? c : S(16)) : (c < S(-16) ? S(-16) : S(0));
    }

    /// None at the frequencies the coupling passes.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// The frames the warm coupling takes to bring its largest state to exactly 0.
    std::size_t tail_frames() const noexcept {
        return m_design.tail;
    }

    /// The same: the coupling flushes to exactly 0.
    std::size_t practical_tail_frames() const noexcept {
        return m_design.tail;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The audio in `in` amplified into `out`, each frame by its gain in `gain`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> gain) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size()) / Ch;
        for (std::size_t n = 0; n < frames; ++n) {
            st.gain = held_gain(gain[n]);
            amplify(st, in, out, n);
        }
        return frames;
    }

    /// The same with the gain held: every frame at the last frame's gain, or at 1.
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size()) / Ch;
        for (std::size_t n = 0; n < frames; ++n) {
            amplify(st, in, out, n);
        }
        return frames;
    }

    /// The circuit's saturator applied to a sample already multiplied by its gain.
    S shape(S v) const noexcept {
        switch (m_design.circuit) {
        case vca_circuit::warm:
            if constexpr (std::is_same<S, float>::value) {
                const S th = std::tanh(m_design.drive * v);
                return th / (m_design.drive * (S(1) + th * m_design.off));
            }
            else {
                return (std::tanh(m_design.drive * v + m_design.bias) - m_design.off) * m_design.norm;
            }
        case vca_circuit::swing:
            return m_design.drive > S(0) ? std::tanh(m_design.drive * v) / m_design.drive : v;
        case vca_circuit::clean:
            break;
        }
        return v;
    }

  private:
    // Frame n of `in` at the gain the state holds.
    void amplify(state& st, catenae::span<const S> in, catenae::span<S> out, std::size_t n) const noexcept {
        const bool couple = m_design.circuit == vca_circuit::warm && m_design.dc_block;
        for (std::size_t c = 0; c < Ch; ++c) {
            const S s       = shape(in[n * Ch + c] * st.gain);
            out[n * Ch + c] = couple ? coupled(st.lp[c], s) : s;
        }
    }

    // TapTools' leaky-integrator high-pass, its state flushed below 1e-15.
    S coupled(S& lp, S x) const noexcept {
        lp += (x - lp) * m_design.dc_a;
        lp = (std::abs(lp) < S(1e-15)) ? S(0) : lp;
        return x - lp;
    }

    design_type m_design;
};


template <typename S>
catenae::expected<vca_design<S>, catenae::status> vca_design<S>::from_spec(const vca_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.drive) && std::isfinite(spec.bias) && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    const double drive = std::clamp(spec.drive, 0.1, 12.0);
    const double bias  = std::clamp(spec.bias, -2.0, 2.0);
    const double off   = std::tanh(bias);
    const double norm  = 1.0 / (drive * (1.0 - off * off));
    const double a     = 1.0 - std::exp(-2.0 * 3.14159265358979323846 * 20.0 / rate);

    vca_design d{};
    d.circuit  = spec.circuit;
    d.drive    = static_cast<S>(drive);
    d.bias     = static_cast<S>(bias);
    d.off      = static_cast<S>(off);
    d.norm     = static_cast<S>(norm);
    d.dc_a     = static_cast<S>(a);
    d.dc_block = spec.dc_block;
    // The coupling's state is at most the warm stage's largest output, (1 + |tanh(b)|) norm,
    // and it is flushed to 0 below 1e-15.
    const double top = (1.0 + std::abs(off)) * norm;
    d.tail           = spec.circuit == vca_circuit::warm && spec.dc_block
                           ? static_cast<std::size_t>(std::ceil(std::log(1e-15 / top) / std::log(1.0 - a))) + 2
                           : 0;
    return d;
}


/// tap.vca~ as a host holds it.
template <typename S, std::size_t Ch = 1>
using vca = host<vca_stage<S, Ch>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::vca_stage<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_VCA_H
