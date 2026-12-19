/// @file vco.h
/// @brief `cattools::vco_voice`: tap.vco~, the virtual-analog oscillator, a generator on catenae's
/// `oscillator`.
///
/// tap.vco~, after TapTools' `vco.h` at a2b2260, written on catenae's `oscillator`: its shapes are
/// catenae's, each edge band-limited by catenae's two-point kernel, and what TapTools adds around
/// them is written here. One phase drives every shape, and `shape` morphs continuously from the
/// sine (0) to the triangle (1), the saw (2) and the pulse (3), a linear crossfade of the two
/// neighbouring shapes, each a catenae oscillator under the same frequency control, so they hold
/// the same phase; one that joins a crossfade starts from the phase of one that runs. The pulse's
/// width is 1 to 99 %. The pitch is TapTools': the frequency, 0.01 Hz to 20 kHz, times 2 to the
/// cents of the detune, the drift (a sample-and-hold of seeded noise at 2 Hz through a 0.5 Hz
/// pole), the jitter (the same at 80 Hz through 40 Hz), the vibrato (a sine at its rate, faded in
/// over its delay after each new frequency), the bend and the unit's own offset, and of the
/// tracking error (cents an octave from A440), over 1,200, plus the FM in Hz, through zero: a
/// negative frequency runs the phase backward. The increment is held to 0.49 of a cycle a frame.
/// `imperfect` scales the unit's tolerances, drawn from the seed: the pitch offset, the pulse's
/// width, the saw's bow, the sine's second harmonic, and a one-pole that rounds the output from
/// 22 kHz toward 8 kHz; at 0 every seed is the ideal unit.
///
/// It is a catenae generator. `Control` names its controls, in this order: `pitch`, catenae's
/// `unit::octaves`, octaves about Nyquist, the exponential control an analog VCO's pitch is, in
/// place of the design's frequency (TapTools' `process_at`, which does not re-arm the vibrato),
/// held to 0.01 Hz to 20 kHz and 0.01 Hz for not a number; `fm`, `unit::frequency`, a fraction of
/// Nyquist added through zero, 0 for not a number; and `sync`, catenae's `unit::phase`, a sync
/// source's phase, which restarts the oscillator where it rises through 0 the short way, catenae's
/// sync with its step and turn corrected. catenae gives a stage one control of a unit, so the
/// pitch is in octaves and the FM, linear as TapTools' is, in a fraction of Nyquist; a host gives
/// the pitch as a MIDI note and the FM in Hz. `generate_held` carries on at the last frame's
/// values, or the design's frequency, no FM and a source standing at 0 before any frame, and a new
/// design's frequency takes over from the pitch control's.
///
/// Where it differs from TapTools, on purpose: the shapes are catenae's, so its triangle is exact
/// where TapTools integrates a square through a leak of 0.999 (curved at low frequencies), its
/// phase is a 32-bit word, and it writes the phase a frame starts at, where TapTools writes the one
/// it ends at, so it runs a frame behind; a sync restart is catenae's, corrected on both sides,
/// where TapTools corrects the frame after; the sine's imperfection is a shaper on catenae's sine
/// with the second harmonic and the mean of TapTools' bowed phase to first order in the bow, and
/// the saw's bow the same parabola on catenae's saw; the gain ramps as a factor, where TapTools
/// ramps decibels, and the vibrato's delay as its coefficient. Every other number ramps in its
/// units as TapTools' do, and in `double` the pitch is TapTools' expressions in their order. A
/// frame calls `exp2` where the pitch moved (twice where the pitch control moved), `log2` where the tracking error is
/// set and the frequency moved, `sin` where the vibrato is deep and `exp` where the imperfection moved.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | a generator: `port<S, Ch>` out, the same sample on every channel, no input           |
/// | Controls   | by `Control`: pitch, `unit::octaves`; FM, `unit::frequency`; sync, `unit::phase`;    |
/// |            | held, the last frame's or the design's                                               |
/// | Spec       | gain dB; frequency 0.01 Hz to 20 kHz; shape 0 to 3; width 1 to 99 %; drift 0 to 100,  |
/// |            | detune -1200 to 1200, jitter 0 to 20, track -10 to 10, vibrato 0 to 100 cents; rate   |
/// |            | 0.05 to 20 Hz; delay 0 to 5000 ms; bend -24 to 24; imperfect 0 to 1; seed; smoothing   |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | none, a generator's                                                                  |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the triangle's skew under `imperfect`, which catenae's triangle, its turn at a half, |
/// |            | does not have; presets and their morph, the wrapper's                                |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_VCO_H
#define CATTOOLS_VCO_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/generator_traits.h"
#include "catenae/oscillator.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"

CATTOOLS_BEGIN_NAMESPACE

/// The classic shapes, the points `shape` passes through.
enum class vco_waveform : int { sine = 0, triangle = 1, saw = 2, pulse = 3 };

/// Which controls a voice takes: a set, each control a bit, in this order.
enum class vco_control : unsigned { none = 0, pitch = 1, fm = 2, sync = 4 };


/// Both of two sets of controls.
constexpr vco_control operator|(vco_control a, vco_control b) noexcept {
    return static_cast<vco_control>(static_cast<unsigned>(a) | static_cast<unsigned>(b));
}


/// tap.vco~'s attributes, in their units: TapTools' defaults, a saw at 220 Hz.
struct vco_spec {
    double        gain          = 0.0;     ///< dB
    double        frequency     = 220.0;   ///< Hz, 0.01 to 20,000
    double        shape         = 2.0;     ///< 0 sine, 1 triangle, 2 saw, 3 pulse, and between
    double        width         = 50.0;    ///< the pulse's, 1 to 99 %
    double        drift         = 0.0;     ///< cents, 0 to 100
    double        detune        = 0.0;     ///< cents, -1200 to 1200
    double        imperfect     = 0.0;     ///< 0 to 1
    double        jitter        = 0.0;     ///< cents, 0 to 20
    double        track         = 0.0;     ///< cents an octave from A440, -10 to 10
    double        vibrato       = 0.0;     ///< cents, 0 to 100
    double        vibrato_rate  = 5.0;     ///< Hz, 0.05 to 20
    double        vibrato_delay = 0.0;     ///< ms, 0 to 5000, 0 at once
    double        bend          = 0.0;     ///< semitones, -24 to 24
    std::uint32_t seed          = 1;       ///< the noise's and the unit's tolerances', 0 as 1
    double        smooth        = 20.0;    ///< ms a change takes
    double        rate_hz       = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr vco_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &vco_spec::rate_hz, value);
    }
};


/// The voice's numbers at one rate, in S.
template <typename S>
struct vco_design {
    /// The numbers a frame reads, ramped together.
    enum number : std::size_t {
        gain,         ///< linear
        frequency,    ///< Hz
        shape,        ///< 0 to 3
        width,        ///< %, 1 to 99
        drift,        ///< cents
        detune,       ///< cents
        imperfect,    ///< 0 to 1
        jitter,       ///< cents
        track,        ///< cents an octave
        vibrato,      ///< cents
        vibrato_rate, ///< Hz
        vibrato_coef, ///< the onset's pole, 1 at once
        bend,         ///< semitones
        count
    };

    std::array<S, count> numbers;       ///< the goal a change ramps to
    S                    rate;          ///< frames per second
    S                    half_rate;     ///< Nyquist, Hz
    S                    rest;          ///< the design's frequency as a pitch control, octaves
    S                    drift_coef;    ///< the drift's pole, 0.5 Hz
    S                    jitter_coef;   ///< the jitter's, 40 Hz
    S                    tol_width;     ///< the unit's width offset, % at imperfect 1
    S                    tol_cents;     ///< its pitch offset, cents at imperfect 1
    S                    tol_curve;     ///< its bow's scale
    int                  drift_frames;  ///< frames a drift value holds
    int                  jitter_frames; ///< a jitter value
    std::uint32_t        seed;          ///< the noise's
    std::uint32_t        ramp_frames;   ///< frames a change takes

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<vco_design, catenae::status> from_spec(const vco_spec& spec) noexcept;
};


namespace detail {

    /// A list with `Port` after its ports where `Add` is set.
    template <typename List, typename Port, bool Add>
    struct vco_append {
        using type = List;
    };

    template <typename... Ports, typename Port>
    struct vco_append<catenae::control_list<Ports...>, Port, true> {
        using type = catenae::control_list<Ports..., Port>;
    };

    /// Whether a set takes a control.
    constexpr bool vco_takes(vco_control set, vco_control one) noexcept {
        return (static_cast<unsigned>(set) & static_cast<unsigned>(one)) != 0u;
    }

    /// A voice's `controls`, in the order of the bits; the free voice has no such member.
    template <typename S, vco_control Control, bool Any = Control != vco_control::none>
    struct vco_controls {};

    template <typename S, vco_control Control>
    struct vco_controls<S, Control, true> {
      private:
        using octaves_port   = catenae::control_port_for<S, catenae::unit::octaves>;
        using frequency_port = catenae::control_port_for<S, catenae::unit::frequency>;
        using phase_port     = catenae::control_port_for<S, catenae::unit::phase>;
        using with_pitch =
            typename vco_append<catenae::control_list<>, octaves_port, vco_takes(Control, vco_control::pitch)>::type;
        using with_fm = typename vco_append<with_pitch, frequency_port, vco_takes(Control, vco_control::fm)>::type;

      public:
        using controls =
            typename vco_append<with_fm, phase_port, vco_takes(Control, vco_control::sync)>::type; ///< its own
    };

} // namespace detail


/// tap.vco~, a generator over catenae's `oscillator`: the controls `Control` names, the same
/// sample on each of `Ch` channels out.
template <typename S, std::size_t Ch = 1, vco_control Control = vco_control::none>
class vco_voice : public detail::vco_controls<S, Control> {
    static constexpr bool        k_pitch    = detail::vco_takes(Control, vco_control::pitch);
    static constexpr bool        k_fm       = detail::vco_takes(Control, vco_control::fm);
    static constexpr bool        k_sync     = detail::vco_takes(Control, vco_control::sync);
    static constexpr std::size_t k_controls = std::size_t{k_pitch} + std::size_t{k_fm} + std::size_t{k_sync};

    static constexpr catenae::oscillator_control k_osc_control =
        k_sync ? catenae::oscillator_control::frequency | catenae::oscillator_control::sync
               : catenae::oscillator_control::frequency;
    using osc_type = catenae::oscillator<S, 1, k_osc_control>;

  public:
    using output_port = catenae::port<S, Ch>; ///< the voice on every channel
    using sample_type = S;                    ///< its type
    using design_type = vco_design<S>;        ///< what it runs
    using spec_type   = vco_spec;             ///< what a design is made from

    /// The stage's memory.
    struct state {
        coefficient_ramp<S, design_type::count> ramp;         ///< the numbers it runs
        std::array<typename osc_type::state, 4> osc;          ///< each shape's oscillator, sine first
        std::uint32_t                           current;      ///< the oscillators whose phase is now's, a bit each
        std::uint32_t                           rng;          ///< the noise's
        int                                     drift_count;  ///< frames until the next drift value
        int                                     jitter_count; ///< and jitter value
        S                                       drift_sh;     ///< the drift's value
        S                                       drift_lp;     ///< and its pole's
        S                                       jitter_sh;    ///< the jitter's
        S                                       jitter_lp;    ///< and its pole's
        S                                       vib_phase;    ///< the vibrato's, 0 to 1
        S                                       vib_env;      ///< its onset, 0 to 1
        S                                       round_lp;     ///< the rounding pole's
        S                                       round_coef;   ///< and its coefficient
        S                                       round_imp;    ///< the imperfection it is for, or -1
        S                                       cents;        ///< the cents the factor is for
        S                                       factor;       ///< 2^(cents / 1200)
        S                                       track_hz;     ///< the frequency the tracking cents are for
        S                                       track_cents;  ///< the tracking error there, per cent an octave
        S                                       goal;         ///< the design's frequency it last took up
        S                                       rest;         ///< and its rest as a pitch control
        S                                       pitch;        ///< the pitch control's last value, octaves
        S                                       pitch_for;    ///< the value the frequency is for
        S                                       pitch_hz;     ///< its frequency, Hz
        S                                       fm;           ///< the FM's
        S                                       sync;         ///< the sync source's
    };

    /// A voice of `design`.
    explicit vco_voice(const design_type& design) noexcept
    : m_design(design) {}

    /// The voice of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<vco_voice, catenae::status> from_spec(const vco_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return vco_voice(*design);
    }

    /// The design it runs or ramps to.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, ramped to; a new frequency re-arms the vibrato's onset.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At phase 0 and at the design, the noise at its seed, the vibrato's onset at 0.
    void reset(state& st) const noexcept {
        st = state{};
        st.ramp.snap(m_design.numbers);
        const osc_type o(osc_design(0, S(0.5)));
        for (auto& s : st.osc) {
            o.reset(s);
        }
        st.current    = 0xFu;
        st.rng        = m_design.seed;
        st.round_imp  = S(-1);
        st.round_coef = S(1);
        st.factor     = S(1);
        st.track_hz   = S(-1);
        st.goal       = m_design.numbers[design_type::frequency];
        st.rest       = m_design.rest;
        st.pitch      = m_design.rest;
        st.pitch_for  = m_design.rest;
        st.pitch_hz   = hz_of(m_design.rest);
    }

    /// The free voice into `out`.
    template <std::size_t K = k_controls, std::enable_if_t<K == 0, int> = 0>
    void generate(state& st, catenae::span<S> out) const noexcept {
        frames(st, out, {});
    }

    /// With its one control.
    template <std::size_t K = k_controls, std::enable_if_t<K == 1, int> = 0>
    void generate(state& st, catenae::span<S> out, catenae::span<const S> a) const noexcept {
        frames(st, out, {a.data()});
    }

    /// With its two controls, in the order of `vco_control`.
    template <std::size_t K = k_controls, std::enable_if_t<K == 2, int> = 0>
    void generate(state& st, catenae::span<S> out, catenae::span<const S> a, catenae::span<const S> b) const noexcept {
        frames(st, out, {a.data(), b.data()});
    }

    /// With all three: the frequency, the FM and the sync source.
    template <std::size_t K = k_controls, std::enable_if_t<K == 3, int> = 0>
    void generate(state& st, catenae::span<S> out, catenae::span<const S> a, catenae::span<const S> b,
                  catenae::span<const S> c) const noexcept {
        frames(st, out, {a.data(), b.data(), c.data()});
    }

    /// Every control held: the last frame's values, or the design's frequency, no FM and a
    /// source standing at 0.
    template <std::size_t K = k_controls, std::enable_if_t<K != 0, int> = 0>
    void generate_held(state& st, catenae::span<S> out) const noexcept {
        frames(st, out, {});
    }

    /// The pitch control's value, octaves about Nyquist, as Hz: held to 0.01 Hz to 20 kHz, 0.01
    /// Hz for not a number.
    S hz_of(S octaves) const noexcept {
        const S hz = std::exp2(octaves) * m_design.half_rate;
        return hz >= S(0.01) ? (hz <= S(20000) ? hz : S(20000)) : S(0.01);
    }

  private:
    static constexpr S           k_pi    = S(detail::k_pi);
    static constexpr std::size_t k_chunk = 64;

    // A frame's numbers before the oscillators run: the control they take and the crossfade.
    struct plan {
        std::array<S, k_chunk>             control; // the oscillators' frequency control
        std::array<S, k_chunk>             sync;    // the sync source
        std::array<S, k_chunk>             mix;     // the upper shape's weight
        std::array<S, k_chunk>             width;   // the pulse's, a fraction of the cycle
        std::array<S, k_chunk>             imp;     // the imperfection
        std::array<S, k_chunk>             gain;    // linear
        std::array<unsigned char, k_chunk> pair;    // the lower shape, 0 to 2
    };

    // A catenae oscillator of the shape at `index` (sine first) and the pulse's `width`.
    static catenae::oscillator_design<S> osc_design(unsigned index, S width) noexcept {
        constexpr catenae::oscillator_shape shapes[4] = {
            catenae::oscillator_shape::sine, catenae::oscillator_shape::triangle, catenae::oscillator_shape::saw,
            catenae::oscillator_shape::pulse};
        catenae::oscillator_design<S> d{};
        d.shape = shapes[index];
        d.width = static_cast<double>(width);
        return d;
    }

    // Deterministic noise in [-1, 1].
    static S uniform(state& st) noexcept {
        st.rng = st.rng * 1664525u + 1013904223u;
        return static_cast<S>(st.rng) / S(2147483648.0) - S(1);
    }

    // The pitch control's frequency, made again where it moved.
    S pitch_hz(state& st) const noexcept {
        if (detail::differs(st.pitch, st.pitch_for)) {
            st.pitch_for = st.pitch;
            st.pitch_hz  = hz_of(st.pitch);
        }
        return st.pitch_hz;
    }

    // A new design's frequency re-arms the vibrato and its rest takes over from the control's.
    void take_up(state& st) const noexcept {
        if (detail::differs(m_design.numbers[design_type::frequency], st.goal)) {
            st.goal    = m_design.numbers[design_type::frequency];
            st.vib_env = S(0);
        }
        if (detail::differs(m_design.rest, st.rest)) {
            st.rest  = m_design.rest;
            st.pitch = m_design.rest;
        }
    }

    // The controls' values at frame `n`, where given.
    void read(state& st, const std::array<const S*, 3>& c, std::size_t n) const noexcept {
        std::size_t i = 0;
        if constexpr (k_pitch) {
            if (c[i] != nullptr) {
                st.pitch = c[i][n];
            }
            ++i;
        }
        if constexpr (k_fm) {
            if (c[i] != nullptr) {
                const S fm = c[i][n];
                st.fm      = detail::differs(fm, fm) ? S(0) : fm;
            }
            ++i;
        }
        if constexpr (k_sync) {
            if (c[i] != nullptr) {
                st.sync = c[i][n];
            }
        }
        (void)c;
        (void)n;
        (void)i;
    }

    // The slow random walk, in cents.
    S drift(state& st, S depth) const noexcept {
        if (depth <= S(0)) {
            return S(0);
        }
        if (--st.drift_count <= 0) {
            st.drift_count = m_design.drift_frames;
            st.drift_sh    = uniform(st);
        }
        st.drift_lp += m_design.drift_coef * (st.drift_sh - st.drift_lp);
        return depth * st.drift_lp;
    }

    // The fast pitch noise, in cents.
    S jitter(state& st, S depth) const noexcept {
        if (depth <= S(0)) {
            return S(0);
        }
        if (--st.jitter_count <= 0) {
            st.jitter_count = m_design.jitter_frames;
            st.jitter_sh    = uniform(st);
        }
        st.jitter_lp += m_design.jitter_coef * (st.jitter_sh - st.jitter_lp);
        return depth * st.jitter_lp;
    }

    // The vibrato, in cents: its phase and its onset advance whatever its depth.
    S vibrato(state& st, const std::array<S, design_type::count>& v) const noexcept {
        st.vib_phase += v[design_type::vibrato_rate] / m_design.rate;
        st.vib_phase -= std::floor(st.vib_phase);
        const S a = v[design_type::vibrato_coef];
        if (a >= S(1)) {
            st.vib_env = S(1);
        }
        else {
            st.vib_env += a * (S(1) - st.vib_env);
        }
        const S depth = v[design_type::vibrato];
        if (depth <= S(0)) {
            return S(0);
        }
        return depth * st.vib_env * std::sin(S(2) * k_pi * st.vib_phase);
    }

    // The frequency control the oscillators take this frame: the pitch, as TapTools makes it.
    S pitch(state& st, const std::array<S, design_type::count>& v) const noexcept {
        const S base  = k_pitch ? pitch_hz(st) : v[design_type::frequency];
        const S imp   = v[design_type::imperfect];
        const S d     = drift(st, v[design_type::drift]);
        const S j     = jitter(st, v[design_type::jitter]);
        const S vib   = vibrato(st, v);
        S       cents = v[design_type::detune] + d + j + vib + v[design_type::bend] * S(100) + imp * m_design.tol_cents;
        const S track = v[design_type::track];
        if (detail::differs(track, S(0)) && base > S(0)) {
            if (detail::differs(base, st.track_hz)) {
                st.track_hz    = base;
                st.track_cents = std::log2(base / S(440));
            }
            cents += track * st.track_cents;
        }
        if (detail::differs(cents, st.cents)) {
            st.cents  = cents;
            st.factor = std::exp2(cents / S(1200));
        }
        const S fm_hz = k_fm ? st.fm * m_design.half_rate : S(0);
        const S dt    = std::clamp((base * st.factor + fm_hz) / m_design.rate, S(-0.49), S(0.49));
        return S(2) * dt;
    }

    // The next frames' plan, up to `k_chunk`.
    void plan_frames(state& st, plan& p, std::size_t at, std::size_t n,
                     const std::array<const S*, 3>& c) const noexcept {
        for (std::size_t i = 0; i < n; ++i) {
            read(st, c, at + i);
            st.ramp.tick();
            const auto& v        = st.ramp.current;
            p.control[i]         = pitch(st, v);
            p.sync[i]            = st.sync;
            const S        shape = v[design_type::shape];
            const unsigned k     = shape <= S(1) ? 0u : (shape <= S(2) ? 1u : 2u);
            p.pair[i]            = static_cast<unsigned char>(k);
            p.mix[i]             = shape - static_cast<S>(k);
            p.imp[i]             = v[design_type::imperfect];
            p.width[i] =
                std::clamp(v[design_type::width] * S(0.01) + p.imp[i] * m_design.tol_width * S(0.01), S(0.01), S(0.99));
            p.gain[i] = v[design_type::gain];
        }
    }

    // The shape at `index` from frame `from` to `to` of the plan into `y`, its oscillator brought
    // to now's phase first where it fell behind.
    void run_shape(state& st, const plan& p, unsigned index, std::size_t from, std::size_t to, S* y) const noexcept {
        auto& s = st.osc[index];
        if ((st.current & (1u << index)) == 0u) {
            for (unsigned other = 0; other < 4; ++other) {
                if ((st.current & (1u << other)) != 0u) {
                    const auto& lead = st.osc[other];
                    s.phase          = lead.phase;
                    s.increment      = lead.increment;
                    s.source         = lead.source;
                    s.fresh          = lead.fresh;
                    s.carry          = S(0);
                    break;
                }
            }
        }
        const osc_type               o(osc_design(index, p.width[from]));
        const std::size_t            n = to - from;
        const catenae::span<S>       out(y + from, n);
        const catenae::span<const S> control(p.control.data() + from, n);
        if constexpr (k_sync) {
            o.generate(s, out, control, catenae::span<const S>(p.sync.data() + from, n));
        }
        else {
            o.generate(s, out, control);
        }
    }

    // The imperfection's shapers: the sine's second harmonic and mean, the saw's bow.
    S shaped(unsigned index, S y, S imp) const noexcept {
        if (!(imp > S(0))) {
            return y;
        }
        const S bend = S(0.35) * imp * m_design.tol_curve;
        if (index == 0u) {
            return y + bend * (S(10.0 / (9.0 * detail::k_pi)) * y * y - S(19.0 / (18.0 * detail::k_pi)));
        }
        if (index == 2u) {
            return y + bend * (S(1) - y * y) * S(0.5);
        }
        return y;
    }

    // The frames of a chunk the same pair runs, the pulse's width the same where it runs.
    static std::size_t segment(const plan& p, std::size_t from, std::size_t n) noexcept {
        std::size_t to    = from + 1;
        const bool  pulse = p.pair[from] == 2u;
        while (to < n && p.pair[to] == p.pair[from] && !(pulse && detail::differs(p.width[to], p.width[from]))) {
            ++to;
        }
        return to;
    }

    void run_chunk(state& st, const plan& p, std::size_t n, S* out) const noexcept {
        std::array<S, k_chunk> lo{};
        std::array<S, k_chunk> hi{};
        for (std::size_t from = 0; from < n;) {
            const std::size_t to      = segment(p, from, n);
            const unsigned    k       = p.pair[from];
            bool              need_lo = false;
            bool              need_hi = false;
            for (std::size_t i = from; i < to; ++i) {
                need_lo = need_lo || p.mix[i] < S(1);
                need_hi = need_hi || p.mix[i] > S(0);
            }
            std::uint32_t ran = 0;
            if (need_lo) {
                run_shape(st, p, k, from, to, lo.data());
                ran |= 1u << k;
            }
            if (need_hi) {
                run_shape(st, p, k + 1, from, to, hi.data());
                ran |= 1u << (k + 1);
            }
            st.current = ran;
            for (std::size_t i = from; i < to; ++i) {
                const S a = p.mix[i];
                S       y = a <= S(0)
                                ? shaped(k, lo[i], p.imp[i])
                                : (a >= S(1) ? shaped(k + 1, hi[i], p.imp[i])
                                             : (S(1) - a) * shaped(k, lo[i], p.imp[i]) + a * shaped(k + 1, hi[i], p.imp[i]));
                y         = round(st, y, p.imp[i]);
                const S g = y * p.gain[i];
                for (std::size_t c = 0; c < Ch; ++c) {
                    out[i * Ch + c] = g;
                }
            }
            from = to;
        }
    }

    // The rounded corner: a pole from 22 kHz toward 8 kHz as the imperfection rises, bypassed at 0.
    S round(state& st, S y, S imp) const noexcept {
        if (imp > S(0)) {
            if (detail::differs(imp, st.round_imp)) {
                const S fc    = std::min(S(22000) - S(14000) * imp, S(0.45) * m_design.rate);
                st.round_coef = S(1) - std::exp(S(-2) * k_pi * fc / m_design.rate);
                st.round_imp  = imp;
            }
            st.round_lp += st.round_coef * (y - st.round_lp);
            return st.round_lp;
        }
        st.round_lp = y;
        return y;
    }

    void frames(state& st, catenae::span<S> out, const std::array<const S*, 3>& c) const noexcept {
        take_up(st);
        st.ramp.follow(m_design.numbers, m_design.ramp_frames);
        const std::size_t frames = out.size() / Ch;
        plan              p{};
        for (std::size_t at = 0; at < frames; at += k_chunk) {
            const std::size_t n = std::min(k_chunk, frames - at);
            plan_frames(st, p, at, n, c);
            run_chunk(st, p, n, out.data() + at * Ch);
        }
    }

    design_type m_design;
};


template <typename S>
catenae::expected<vco_design<S>, catenae::status> vco_design<S>::from_spec(const vco_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.gain) && std::isfinite(spec.frequency) && std::isfinite(spec.shape)
          && std::isfinite(spec.width) && std::isfinite(spec.drift) && std::isfinite(spec.detune)
          && std::isfinite(spec.imperfect) && std::isfinite(spec.jitter) && std::isfinite(spec.track)
          && std::isfinite(spec.vibrato) && std::isfinite(spec.vibrato_rate) && std::isfinite(spec.vibrato_delay)
          && std::isfinite(spec.bend) && std::isfinite(spec.smooth) && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    constexpr double pi_d  = 3.14159265358979323846;
    const double     hz    = std::clamp(spec.frequency, 0.01, 20000.0);
    const double     delay = std::clamp(spec.vibrato_delay, 0.0, 5000.0);

    vco_design d{};
    d.numbers[gain]         = static_cast<S>(std::pow(10.0, spec.gain * 0.05));
    d.numbers[frequency]    = static_cast<S>(hz);
    d.numbers[shape]        = static_cast<S>(std::clamp(spec.shape, 0.0, 3.0));
    d.numbers[width]        = static_cast<S>(std::clamp(spec.width, 1.0, 99.0));
    d.numbers[drift]        = static_cast<S>(std::clamp(spec.drift, 0.0, 100.0));
    d.numbers[detune]       = static_cast<S>(std::clamp(spec.detune, -1200.0, 1200.0));
    d.numbers[imperfect]    = static_cast<S>(std::clamp(spec.imperfect, 0.0, 1.0));
    d.numbers[jitter]       = static_cast<S>(std::clamp(spec.jitter, 0.0, 20.0));
    d.numbers[track]        = static_cast<S>(std::clamp(spec.track, -10.0, 10.0));
    d.numbers[vibrato]      = static_cast<S>(std::clamp(spec.vibrato, 0.0, 100.0));
    d.numbers[vibrato_rate] = static_cast<S>(std::clamp(spec.vibrato_rate, 0.05, 20.0));
    d.numbers[vibrato_coef] = delay <= 0.0 ? S(1) : static_cast<S>(1.0 - std::exp(-1.0 / (delay * 0.001 * rate)));
    d.numbers[bend]         = static_cast<S>(std::clamp(spec.bend, -24.0, 24.0));
    d.rate                  = static_cast<S>(rate);
    d.half_rate             = static_cast<S>(rate * 0.5);
    d.rest                  = static_cast<S>(std::log2(hz * (2.0 / rate)));
    d.drift_coef            = static_cast<S>(1.0 - std::exp(-2.0 * pi_d * 0.5 / rate));
    d.jitter_coef           = static_cast<S>(1.0 - std::exp(-2.0 * pi_d * 40.0 / rate));
    d.drift_frames          = static_cast<int>(rate / 2.0);
    d.jitter_frames         = std::max(1, static_cast<int>(rate / 80.0));
    d.seed                  = spec.seed == 0 ? 1u : spec.seed;

    // The unit's tolerances: a stream of their own from the seed, as TapTools draws them.
    std::uint32_t r    = d.seed * 2654435761u + 12345u;
    const auto    next = [&r]() {
        r = r * 1664525u + 1013904223u;
        return (r / 2147483648.0) - 1.0;
    };
    d.tol_width = static_cast<S>(next() * 1.5);
    static_cast<void>(next()); // the triangle's skew, not ported
    d.tol_cents   = static_cast<S>(next() * 2.0);
    d.tol_curve   = static_cast<S>(0.8 + 0.2 * next());
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    return d;
}


/// tap.vco~ as a host holds it.
template <typename S, std::size_t Ch = 1, vco_control Control = vco_control::none>
using vco = host<vco_voice<S, Ch, Control>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch, cattools::vco_control Control>
    struct is_generator<cattools::vco_voice<S, Ch, Control>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_VCO_H
