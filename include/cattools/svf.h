/// @file svf.h
/// @brief `cattools::svf`: tap.svf~'s clean circuit on catenae's state-variable filter.
///
/// The object a host holds for tap.svf~: parameters in the host's own units (Hz, a resonance from
/// 0 to 1, a morph position, a gain in dB, a smoothing time in ms, the rate), a mode, an order and
/// where the cutoff comes from, and a buffer of audio at a time, with a cutoff signal or without. The filter is
/// catenae's `svf` (Simper's trapezoidal state-variable filter), of one, two or four sections; this header adds only
/// what TapTools' kernel (`taptools/svf.h` at a2b2260) put between the host and that filter: the mapping from the
/// host's units to a design, an order that is chosen at run time, and the thread that sets a parameter being another
/// than the one that runs the audio.
///
/// A parameter is set on the control thread (`set()`, or the setters), where the design is made
/// with catenae's `from_spec()`; the design crosses to the audio thread through a catenae `mailbox`,
/// newest winning, and `process()` applies it before its first frame. A change of frequency,
/// resonance, morph or gain is ramped over the smoothing time by catenae's `svf`, which moves the
/// filter's own numbers (`g`, `k` and the mixes) linearly; a change of mode or order applies at
/// once, as TapTools' does. `clear()` is a count carried with the design, so a clear is never lost
/// behind a later change; a new rate, or a new source of the cutoff, is a fresh start as a clear is.
///
/// With `cutoff` a `signal`, as a Max object whose cutoff inlet has a signal is prepared, the
/// filter is catenae's `svf` with `svf_control::frequency`: the cutoff in Hz a frame, made a
/// fraction of Nyquist, is its control, `g` the fit of it every frame and `k` and the mixes ramped
/// as above; `frequency` is where it rests before any frame, and `process()` without a cutoff holds
/// the last frame's. The control is held to TapTools' range, 1 Hz to 20 kHz and 0.49 of the rate,
/// within catenae's range for S; a shelf's range catenae narrows by its factor, each end as far as
/// it holds (at 96 kHz in `double`, a low shelf that boosts or a high shelf that cuts reaches 1.1
/// to 1.9 Hz). In `double` it is TapTools' `process(x, cutoff_hz)` within 2e-7, the fit's distance
/// from tan, and in `float` its corner stops at catenae's lowest (`compare/svf.cpp`).
///
/// What it maps, from TapTools' kernel: order 2, 4 or 8 is one, two or four sections (any other
/// order snaps down, as there); the bell and the shelves run one section at any order; at one
/// section the resonance is a Q, `1 / max(sqrt(2) (1 - r), 1/100)`, and at two or four it is
/// catenae's `resonance`, which scales the last section's 1/Q by `1 - r` down to 1/100, the same
/// law; the bell's and the shelves' Q is `sqrt(1/2) / max(1 - r, 1e-4)` as there, held to 100,
/// catenae's largest. Frequencies are held to 1 Hz to 20 kHz, then to 0.49 of the rate and to
/// catenae's range for S (in `float`, 1e-4 of the rate: 4.8 Hz at 48 kHz).
///
/// | Contract   |                                                                                         |
/// |------------|-----------------------------------------------------------------------------------------|
/// | Formats    | `float` and `double` (a Max host's is `double`)                                         |
/// | Channels   | `Ch`, interleaved, a compile-time count; a Max object runs one, and `mc.` the rest       |
/// | Threads    | `prepare()` with the audio stopped; `set()`, the setters and `clear()` on one control   |
/// |            | thread; `process()` on one audio thread                                                  |
/// | Ramps      | frequency, resonance, morph and gain over `smooth` ms, linear in `g`, `k` and the mixes |
/// | Jumps      | a change of mode, order, the cutoff's source or the rate; a clear, which ends a ramp     |
/// | Cutoff     | the attribute, or a signal in Hz: catenae's control of `unit::frequency`, held to range |
/// | Refused    | a parameter that is not finite, `invalid_argument`; a rate not above 0, `out_of_range` |
/// | Elsewhere  | the driven circuit is `svf_driven.h`'s                                                   |
///
/// The driven circuit (a tanh in the band node, oversampled) is a nonlinear stage catenae does not
/// have, written here (`svf_driven.h`); a host that offers both circuits holds both. In TapTools a
/// ramp moves the frequency in Hz and recomputes `tan` every frame; here it moves `g` linearly, so a
/// sweep's path differs while it ramps and its ends are the same filter. The host flushes
/// subnormals to zero, as catenae assumes.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SVF_H
#define CATTOOLS_SVF_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/mailbox.h"
#include "catenae/span.h"
#include "catenae/svf.h"
#include "catenae/svf_controlled_design.h"
#include "catenae/svf_design.h"
#include "catenae/with.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.svf~'s modes, in its order (the Max attribute's indices).
enum class svf_mode : std::uint8_t {
    lowpass,    ///< low-pass
    highpass,   ///< high-pass
    bandpass,   ///< band-pass, its peak Q
    notch,      ///< notch
    peak,       ///< high-pass less low-pass
    allpass,    ///< all-pass
    morph,      ///< low-pass, band-pass, high-pass, notch and back, by `morph`
    bell,       ///< peaking EQ, one section
    low_shelf,  ///< low shelf, one section
    high_shelf, ///< high shelf, one section
};


/// Where the cutoff comes from: the `frequency` attribute, or a signal, Hz a frame.
enum class svf_cutoff : std::uint8_t {
    attribute, ///< `frequency`, ramped over `smooth`
    signal,    ///< a signal, every frame; `frequency` where it rests before any frame
};


/// What the host sets, in its own units. TapTools' defaults.
struct svf_params {
    svf_mode   mode      = svf_mode::lowpass;     ///< the response
    int        order     = 2;                     ///< 2, 4 or 8 (12, 24 or 48 dB an octave)
    double     frequency = 1000.0;                ///< the cutoff or centre, Hz
    double     resonance = 0.0;                   ///< 0, maximally flat, to 1
    double     morph     = 0.0;                   ///< 0 to 1, in `morph` mode
    double     gain      = 0.0;                   ///< dB, -24 to 24, for the bell and the shelves
    double     smooth    = 20.0;                  ///< ms a change of a parameter takes
    svf_cutoff cutoff    = svf_cutoff::attribute; ///< where the cutoff comes from
    double     rate_hz   = 48000.0;               ///< the rate it runs at, frames per second

    /// A copy with this `cutoff`.
    constexpr svf_params with_cutoff(svf_cutoff value) const noexcept {
        return catenae::with(*this, &svf_params::cutoff, value);
    }

    /// A copy with this `rate_hz`.
    constexpr svf_params with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &svf_params::rate_hz, value);
    }
};


/// The modes that run one section at any order.
constexpr bool is_eq(svf_mode mode) noexcept {
    return mode == svf_mode::bell || mode == svf_mode::low_shelf || mode == svf_mode::high_shelf;
}


/// The order an `order` snaps to: 8, 4 or 2, as TapTools' does.
constexpr int snapped_order(int order) noexcept {
    return order >= 8 ? 8 : (order >= 4 ? 4 : 2);
}


/// The sections `params` run: 1, 2 or 4.
constexpr std::size_t sections_for(const svf_params& params) noexcept {
    if (is_eq(params.mode)) {
        return 1;
    }
    const int order = snapped_order(params.order);
    return order == 8 ? std::size_t{4} : (order == 4 ? std::size_t{2} : std::size_t{1});
}


/// Whether every number of `params` is finite.
inline bool finite(const svf_params& params) noexcept {
    return std::isfinite(params.frequency) && std::isfinite(params.resonance) && std::isfinite(params.morph)
           && std::isfinite(params.gain) && std::isfinite(params.smooth) && std::isfinite(params.rate_hz);
}


/// `params` held to tap.svf~'s ranges, as TapTools' `clamp_param` holds them; a value that is
/// not finite is left as it is, for the designer to refuse.
inline svf_params clamped(const svf_params& params) noexcept {
    svf_params out  = params;
    const auto hold = [](double x, double lo, double hi) { return std::isfinite(x) ? std::clamp(x, lo, hi) : x; };
    out.order       = snapped_order(params.order);
    out.frequency   = hold(params.frequency, 1.0, 20000.0);
    out.resonance   = hold(params.resonance, 0.0, 1.0);
    out.morph       = hold(params.morph, 0.0, 1.0);
    out.gain        = hold(params.gain, -24.0, 24.0);
    out.smooth      = hold(params.smooth, 0.0, 10000.0);
    return out;
}


/// The spec of catenae's filter for `params` at `sample_rate`, `ramp_frames` its ramp. The
/// parameters are held first (`clamped`).
template <typename S>
catenae::svf_spec<S> svf_spec_for(const svf_params& params, double sample_rate, std::uint32_t ramp_frames) noexcept {
    using real                    = typename catenae::svf_spec<S>::real;
    constexpr double k_root_half  = 0.70710678118654752; // the Butterworth Q of one section
    constexpr double k_least_damp = 0.01;                // TapTools' clean floor, catenae's 1/100
    constexpr double k_largest_q  = 100.0;               // catenae's largest Q
    const svf_params p            = clamped(params);
    const double     hz           = std::min(p.frequency, 0.49 * sample_rate);
    const double     cycles       = hz / sample_rate;
    const double     lo           = static_cast<double>(catenae::svf_min_frequency<S>);
    const double     hi           = static_cast<double>(catenae::svf_max_frequency<S>);
    const double     frequency    = std::isfinite(cycles) ? std::clamp(cycles, lo, hi) : cycles;

    double q = k_root_half;
    if (is_eq(p.mode)) {
        q = std::min(k_root_half / std::max(1.0 - p.resonance, 1e-4), k_largest_q);
    }
    else if (sections_for(p) == 1) {
        q = 1.0 / std::max((1.0 / k_root_half) * (1.0 - p.resonance), k_least_damp);
    }

    static constexpr catenae::svf_response k_response[] = {
        catenae::svf_response::lowpass,    catenae::svf_response::highpass, catenae::svf_response::bandpass,
        catenae::svf_response::notch,      catenae::svf_response::peak,     catenae::svf_response::allpass,
        catenae::svf_response::morph,      catenae::svf_response::bell,     catenae::svf_response::low_shelf,
        catenae::svf_response::high_shelf,
    };
    return catenae::svf_spec<S>{k_response[static_cast<std::size_t>(p.mode)],
                                static_cast<real>(frequency),
                                static_cast<real>(q),
                                static_cast<real>(p.resonance),
                                static_cast<real>(p.morph),
                                static_cast<real>(p.gain),
                                ramp_frames};
}


/// The frames `smooth_ms` is at `sample_rate`, held to catenae's longest ramp, 2^24.
inline std::uint32_t ramp_frames_for(double smooth_ms, double sample_rate) noexcept {
    const double frames = std::round(smooth_ms * 0.001 * sample_rate);
    if (!(frames > 0.0)) {
        return 0;
    }
    return static_cast<std::uint32_t>(std::min(frames, 16777216.0));
}


/// The range a cutoff signal is held to in cycles per sample, as TapTools holds it, 1 Hz to
/// 20 kHz and then 0.49 of the rate, and then to catenae's range for S.
template <typename S>
catenae::svf_control_range<S> cutoff_range_for(double sample_rate) noexcept {
    using real      = typename catenae::svf_control_range<S>::real;
    const double lo = static_cast<double>(catenae::svf_min_frequency<S>);
    const double hi = static_cast<double>(catenae::svf_max_frequency<S>);
    return catenae::svf_control_range<S>{
        static_cast<real>(std::clamp(1.0 / sample_rate, lo, hi)),
        static_cast<real>(std::clamp(std::min(20000.0, 0.49 * sample_rate) / sample_rate, lo, hi))};
}


/// The designs of catenae's filter at one, two or four sections, designed or with its corner a
/// control, and the count of clears so far: what crosses from the control thread to the audio
/// thread. Trivially copyable, so a mailbox carries it.
template <typename S>
class svf_setting {
  public:
    using one_design      = catenae::svf_design<S, 1>;            ///< order 2, and the bell and the shelves
    using two_design      = catenae::svf_design<S, 2>;            ///< order 4
    using four_design     = catenae::svf_design<S, 4>;            ///< order 8
    using one_controlled  = catenae::svf_controlled_design<S, 1>; ///< the same, its corner a control
    using two_controlled  = catenae::svf_controlled_design<S, 2>; ///< and at order 4
    using four_controlled = catenae::svf_controlled_design<S, 4>; ///< and at order 8

    /// One section's design, after `clears` clears.
    constexpr svf_setting(const one_design& design, std::uint32_t clears) noexcept
    : m_sections(1)
    , m_controlled(false)
    , m_clears(clears)
    , m_one(design) {}

    /// Two sections' design, after `clears` clears.
    constexpr svf_setting(const two_design& design, std::uint32_t clears) noexcept
    : m_sections(2)
    , m_controlled(false)
    , m_clears(clears)
    , m_two(design) {}

    /// Four sections' design, after `clears` clears.
    constexpr svf_setting(const four_design& design, std::uint32_t clears) noexcept
    : m_sections(4)
    , m_controlled(false)
    , m_clears(clears)
    , m_four(design) {}

    /// One section's design under a control, after `clears` clears.
    constexpr svf_setting(const one_controlled& design, std::uint32_t clears) noexcept
    : m_sections(1)
    , m_controlled(true)
    , m_clears(clears)
    , m_one_c(design) {}

    /// Two sections' design under a control, after `clears` clears.
    constexpr svf_setting(const two_controlled& design, std::uint32_t clears) noexcept
    : m_sections(2)
    , m_controlled(true)
    , m_clears(clears)
    , m_two_c(design) {}

    /// Four sections' design under a control, after `clears` clears.
    constexpr svf_setting(const four_controlled& design, std::uint32_t clears) noexcept
    : m_sections(4)
    , m_controlled(true)
    , m_clears(clears)
    , m_four_c(design) {}

    /// The same design after `clears` clears.
    constexpr svf_setting with_clears(std::uint32_t clears) const noexcept {
        svf_setting copy = *this;
        copy.m_clears    = clears;
        return copy;
    }

    /// The same design, made at `rate_hz`.
    constexpr svf_setting at_rate(double rate_hz) const noexcept {
        svf_setting copy = *this;
        copy.m_rate_hz   = rate_hz;
        return copy;
    }

    /// The rate it was made at, frames per second.
    constexpr double rate_hz() const noexcept {
        return m_rate_hz;
    }

    /// 1, 2 or 4.
    constexpr std::size_t sections() const noexcept {
        return m_sections;
    }

    /// Whether the corner is a control's.
    constexpr bool controlled() const noexcept {
        return m_controlled;
    }

    /// How many clears the host has asked for.
    constexpr std::uint32_t clears() const noexcept {
        return m_clears;
    }

    /// The design, where `sections()` is 1 and the corner is the design's.
    constexpr const one_design& one() const noexcept {
        return m_one;
    }

    /// The design, where `sections()` is 2 and the corner is the design's.
    constexpr const two_design& two() const noexcept {
        return m_two;
    }

    /// The design, where `sections()` is 4 and the corner is the design's.
    constexpr const four_design& four() const noexcept {
        return m_four;
    }

    /// The design, where `sections()` is 1 and the corner is a control's.
    constexpr const one_controlled& one_c() const noexcept {
        return m_one_c;
    }

    /// The design, where `sections()` is 2 and the corner is a control's.
    constexpr const two_controlled& two_c() const noexcept {
        return m_two_c;
    }

    /// The design, where `sections()` is 4 and the corner is a control's.
    constexpr const four_controlled& four_c() const noexcept {
        return m_four_c;
    }

  private:
    std::uint8_t  m_sections;
    bool          m_controlled;
    std::uint32_t m_clears;
    double        m_rate_hz = 0.0;
    union {
        one_design      m_one;
        two_design      m_two;
        four_design     m_four;
        one_controlled  m_one_c;
        two_controlled  m_two_c;
        four_controlled m_four_c;
    };
};


/// The audio thread's side: catenae's filter at one, two and four sections, designed and with
/// its corner a control, each with its state, one of the six running. Made on the control
/// thread, then used on the audio thread alone.
template <typename S, std::size_t Ch>
class svf_engine {
  public:
    using one_stage    = catenae::svf<S, Ch, 1>; ///< order 2, and the bell and the shelves
    using two_stage    = catenae::svf<S, Ch, 2>; ///< order 4
    using four_stage   = catenae::svf<S, Ch, 4>; ///< order 8
    using one_stage_c  = catenae::svf<S, Ch, 1, catenae::svf_control::frequency>; ///< its corner a control
    using two_stage_c  = catenae::svf<S, Ch, 2, catenae::svf_control::frequency>; ///< and at order 4
    using four_stage_c = catenae::svf<S, Ch, 4, catenae::svf_control::frequency>; ///< and at order 8
    using value_type   = catenae::storage_t<S>;                                   ///< a sample

    /// The six filters at their designs, `sections` of the designed ones running or, where
    /// `controlled`, of the others, at rest.
    svf_engine(const svf_setting<S>& one, const svf_setting<S>& two, const svf_setting<S>& four,
               const svf_setting<S>& one_c, const svf_setting<S>& two_c, const svf_setting<S>& four_c,
               std::size_t sections, bool controlled) noexcept
    : m_one(one.one())
    , m_two(two.two())
    , m_four(four.four())
    , m_one_c(one_c.one_c())
    , m_two_c(two_c.two_c())
    , m_four_c(four_c.four_c())
    , m_sections(sections)
    , m_controlled(controlled)
    , m_rate_hz(one.rate_hz()) {
        m_one.reset(m_one_state);
        m_two.reset(m_two_state);
        m_four.reset(m_four_state);
        m_one_c.reset(m_one_c_state);
        m_two_c.reset(m_two_c_state);
        m_four_c.reset(m_four_c_state);
    }

    /// A setting from the control thread. A design for the filter running is ramped to; one for
    /// another filter makes that filter the one running, at rest at its design. A new count of
    /// clears puts the running filter at rest.
    void apply(const svf_setting<S>& setting) noexcept {
        const bool switched = setting.sections() != m_sections || setting.controlled() != m_controlled;
        m_sections          = setting.sections();
        m_controlled        = setting.controlled();
        m_rate_hz           = setting.rate_hz();
        if (m_controlled) {
            if (m_sections == 1) {
                m_one_c.set_design(setting.one_c());
            }
            else if (m_sections == 2) {
                m_two_c.set_design(setting.two_c());
            }
            else {
                m_four_c.set_design(setting.four_c());
            }
        }
        else if (m_sections == 1) {
            m_one.set_design(setting.one());
        }
        else if (m_sections == 2) {
            m_two.set_design(setting.two());
        }
        else {
            m_four.set_design(setting.four());
        }
        if (switched || setting.clears() != m_clears) {
            m_clears = setting.clears();
            rest();
        }
    }

    /// `in`'s frames through the running filter into `out`, a controlled one held; the frames run.
    std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
        catenae::no_workspace none{};
        if (m_controlled) {
            if (m_sections == 1) {
                return m_one_c.run_held(m_one_c_state, none, in, out);
            }
            if (m_sections == 2) {
                return m_two_c.run_held(m_two_c_state, none, in, out);
            }
            return m_four_c.run_held(m_four_c_state, none, in, out);
        }
        if (m_sections == 1) {
            return m_one.run(m_one_state, none, in, out);
        }
        if (m_sections == 2) {
            return m_two.run(m_two_state, none, in, out);
        }
        return m_four.run(m_four_state, none, in, out);
    }

    /// The same, a controlled filter's corner `corner` a frame, a fraction of Nyquist; a designed
    /// one does not read it.
    std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out,
                    catenae::span<const value_type> corner) noexcept {
        if (!m_controlled) {
            return run(in, out);
        }
        catenae::no_workspace none{};
        if (m_sections == 1) {
            return m_one_c.run(m_one_c_state, none, in, out, corner);
        }
        if (m_sections == 2) {
            return m_two_c.run(m_two_c_state, none, in, out, corner);
        }
        return m_four_c.run(m_four_c_state, none, in, out, corner);
    }

    /// 1, 2 or 4.
    std::size_t sections() const noexcept {
        return m_sections;
    }

    /// Whether the filter running takes its corner from a control.
    bool controlled() const noexcept {
        return m_controlled;
    }

    /// The rate of the design running, frames per second.
    double rate_hz() const noexcept {
        return m_rate_hz;
    }

  private:
    /// The running filter at rest at its design.
    void rest() noexcept {
        if (m_controlled) {
            if (m_sections == 1) {
                m_one_c.reset(m_one_c_state);
            }
            else if (m_sections == 2) {
                m_two_c.reset(m_two_c_state);
            }
            else {
                m_four_c.reset(m_four_c_state);
            }
        }
        else if (m_sections == 1) {
            m_one.reset(m_one_state);
        }
        else if (m_sections == 2) {
            m_two.reset(m_two_state);
        }
        else {
            m_four.reset(m_four_state);
        }
    }

    one_stage                    m_one;
    two_stage                    m_two;
    four_stage                   m_four;
    one_stage_c                  m_one_c;
    two_stage_c                  m_two_c;
    four_stage_c                 m_four_c;
    typename one_stage::state    m_one_state{};
    typename two_stage::state    m_two_state{};
    typename four_stage::state   m_four_state{};
    typename one_stage_c::state  m_one_c_state{};
    typename two_stage_c::state  m_two_c_state{};
    typename four_stage_c::state m_four_c_state{};
    std::size_t                  m_sections;
    bool                         m_controlled;
    double                       m_rate_hz;
    std::uint32_t                m_clears = 0;
};


/// tap.svf~'s clean circuit over `Ch` interleaved channels of S: what a host holds.
template <typename S, std::size_t Ch = 1>
class svf {
    static_assert(std::is_same<S, float>::value || std::is_same<S, double>::value,
                  "cattools: svf is float or double; fixed point is not ported yet");

  public:
    using value_type = catenae::storage_t<S>; ///< a sample
    using params     = svf_params;            ///< what the host sets
    using status     = catenae::status;       ///< why a setting was refused

    /// Not prepared: `process()` writes silence until `prepare()`.
    svf() noexcept = default;

    svf(const svf&)            = delete;
    svf& operator=(const svf&) = delete;

    /// The first parameters, their rate with them, at rest; the parameters held, or why they were
    /// refused, in which case the object is not prepared. With the audio stopped.
    catenae::expected<params, status> prepare(const params& first = {}) noexcept {
        m_engine.reset();
        m_box.reset();
        m_clears = 0;
        if (!finite(first)) {
            return catenae::unexpected<status>(status::invalid_argument);
        }
        if (!(first.rate_hz > 0.0)) {
            return catenae::unexpected<status>(status::out_of_range);
        }
        const params held = clamped(first);
        // Each filter's design for these parameters, or for a low-pass at their frequency where
        // a bell or a shelf has no design of two or four sections. Only the running one is heard;
        // a controlled filter not running is made over one point, its range unread.
        svf_params lowpass         = held;
        lowpass.mode               = svf_mode::lowpass;
        const svf_params& many     = is_eq(held.mode) ? lowpass : held;
        const bool        sig      = held.cutoff == svf_cutoff::signal;
        const auto        one      = setting_of<1>(held, false, 0, false);
        const auto        two      = setting_of<2>(with_order(many, 4), false, 0, false);
        const auto        four     = setting_of<4>(with_order(many, 8), false, 0, false);
        const std::size_t sections = sections_for(held);
        const auto        one_c    = setting_of<1>(held, true, 0, sig && sections == 1);
        const auto        two_c    = setting_of<2>(with_order(many, 4), true, 0, sig && sections == 2);
        const auto        four_c   = setting_of<4>(with_order(many, 8), true, 0, sig && sections == 4);
        for (const auto* made : {&one, &two, &four, &one_c, &two_c, &four_c}) {
            if (!*made) {
                return catenae::unexpected<status>(made->error());
            }
        }
        m_engine.emplace(*one, *two, *four, *one_c, *two_c, *four_c, sections, sig);
        m_params   = held;
        m_sections = sections;
        m_clears   = 0;
        m_last.reset();
        return held;
    }

    /// New parameters, ramped to over their `smooth`, or at once where the mode, the order, the
    /// cutoff's source or the rate changed, a new rate a fresh start as a clear is; the parameters
    /// held, or why they were refused, in which case nothing changes. On the control thread, after
    /// `prepare()`.
    catenae::expected<params, status> set(const params& next) noexcept {
        if (!m_engine) {
            return catenae::unexpected<status>(status::unsupported);
        }
        if (!finite(next)) {
            return catenae::unexpected<status>(status::invalid_argument);
        }
        if (!(next.rate_hz > 0.0)) {
            return catenae::unexpected<status>(status::out_of_range);
        }
        const params      held     = clamped(next);
        const std::size_t sections = sections_for(held);
        const bool        new_rate = detail::differs(held.rate_hz, m_params.rate_hz);
        const bool        jump =
            held.mode != m_params.mode || sections != m_sections || held.cutoff != m_params.cutoff || new_rate;
        const std::uint32_t                       ramp = jump ? 0 : ramp_frames_for(held.smooth, held.rate_hz);
        const bool                                sig  = held.cutoff == svf_cutoff::signal;
        catenae::expected<svf_setting<S>, status> made = sections == 1   ? setting_of<1>(held, sig, ramp, sig)
                                                         : sections == 2 ? setting_of<2>(held, sig, ramp, sig)
                                                                         : setting_of<4>(held, sig, ramp, sig);
        if (!made) {
            return catenae::unexpected<status>(made.error());
        }
        if (new_rate) {
            ++m_clears;
        }
        m_params   = held;
        m_sections = sections;
        m_last.emplace(*made);
        post();
        return held;
    }

    /// The parameters last held.
    const params& parameters() const noexcept {
        return m_params;
    }

    /// The rate of the parameters last held.
    double sample_rate() const noexcept {
        return m_params.rate_hz;
    }

    /// The mode, at once.
    catenae::expected<params, status> set_mode(svf_mode mode) noexcept {
        params p = m_params;
        p.mode   = mode;
        return set(p);
    }

    /// The order, 2, 4 or 8, at once.
    catenae::expected<params, status> set_order(int order) noexcept {
        params p = m_params;
        p.order  = order;
        return set(p);
    }

    /// The cutoff or centre in Hz, ramped; with the cutoff a signal, where it rests.
    catenae::expected<params, status> set_frequency(double hz) noexcept {
        params p    = m_params;
        p.frequency = hz;
        return set(p);
    }

    /// The resonance, 0 to 1, ramped.
    catenae::expected<params, status> set_resonance(double resonance) noexcept {
        params p    = m_params;
        p.resonance = resonance;
        return set(p);
    }

    /// The morph position, 0 to 1, ramped.
    catenae::expected<params, status> set_morph(double morph) noexcept {
        params p = m_params;
        p.morph  = morph;
        return set(p);
    }

    /// The bell's or a shelf's gain in dB, ramped.
    catenae::expected<params, status> set_gain(double db) noexcept {
        params p = m_params;
        p.gain   = db;
        return set(p);
    }

    /// The time later changes take, in ms. Changes nothing now.
    void set_smooth(double ms) noexcept {
        if (std::isfinite(ms)) {
            m_params.smooth = std::clamp(ms, 0.0, 10000.0);
        }
    }

    /// Silence in the filter from the next `process()`, its parameters unchanged and any ramp
    /// ended. On the control thread, after `prepare()`.
    void clear() noexcept {
        if (!m_engine) {
            return;
        }
        ++m_clears;
        // A clear is carried with a design: the last one posted, or this one with no ramp.
        if (!m_last) {
            const bool sig  = m_params.cutoff == svf_cutoff::signal;
            const auto made = m_sections == 1   ? setting_of<1>(m_params, sig, 0, sig)
                              : m_sections == 2 ? setting_of<2>(m_params, sig, 0, sig)
                                                : setting_of<4>(m_params, sig, 0, sig);
            if (!made) {
                return;
            }
            m_last.emplace(*made);
        }
        post();
    }

    /// `in`'s frames, `Ch` interleaved samples each, through the filter into `out`, which may be
    /// `in`; the frames written. With the cutoff a signal, the filter holds the last frame's
    /// cutoff, or rests at `frequency` before any frame. Silence before `prepare()`. On the audio
    /// thread.
    std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
        const std::size_t frames = std::min(in.size(), out.size()) / Ch;
        if (!m_engine) {
            std::fill(out.data(), out.data() + frames * Ch, value_type(0));
            return frames;
        }
        m_box.take([this](const svf_setting<S>& setting) { m_engine->apply(setting); });
        return m_engine->run(in.first(frames * Ch), out.first(frames * Ch));
    }

    /// The same with the cutoff a signal, `cutoff_hz` a frame in Hz, held to 1 Hz to 20 kHz and
    /// 0.49 of the rate (one not a number is the lowest); prepared with the cutoff an attribute,
    /// the filter does not read it. The frames written, at most `cutoff_hz`'s count. On the audio
    /// thread.
    std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out,
                        catenae::span<const value_type> cutoff_hz) noexcept {
        const std::size_t frames = std::min(std::min(in.size(), out.size()) / Ch, cutoff_hz.size());
        if (!m_engine) {
            std::fill(out.data(), out.data() + frames * Ch, value_type(0));
            return frames;
        }
        m_box.take([this](const svf_setting<S>& setting) { m_engine->apply(setting); });
        if (!m_engine->controlled()) {
            return m_engine->run(in.first(frames * Ch), out.first(frames * Ch));
        }
        // The cutoff as catenae's control, a fraction of Nyquist, a chunk at a time.
        const value_type                to_nyquist = static_cast<value_type>(2.0 / m_engine->rate_hz());
        constexpr std::size_t           k_chunk    = 64;
        std::array<value_type, k_chunk> corner{};
        for (std::size_t at = 0; at < frames; at += k_chunk) {
            const std::size_t n = std::min(k_chunk, frames - at);
            for (std::size_t i = 0; i < n; ++i) {
                corner[i] = cutoff_hz[at + i] * to_nyquist;
            }
            m_engine->run(in.subspan(at * Ch, n * Ch), out.subspan(at * Ch, n * Ch),
                          catenae::span<const value_type>(corner.data(), n));
        }
        return frames;
    }

  private:
    using one_design  = catenae::svf_design<S, 1>;
    using two_design  = catenae::svf_design<S, 2>;
    using four_design = catenae::svf_design<S, 4>;

    static params with_order(params p, int order) noexcept {
        p.order = order;
        return p;
    }

    /// The setting of `Sections` for `held`, its ramp `ramp`, designed or, where `controlled`,
    /// under a control over TapTools' range (`full`) or over the rest corner alone.
    template <std::size_t Sections>
    catenae::expected<svf_setting<S>, status> setting_of(const params& held, bool controlled, std::uint32_t ramp,
                                                         bool full) const noexcept {
        const auto spec = svf_spec_for<S>(held, held.rate_hz, ramp);
        if (!controlled) {
            const auto design = catenae::svf_design<S, Sections>::from_spec(spec);
            if (!design) {
                return catenae::unexpected<status>(design.error());
            }
            return svf_setting<S>(*design, m_clears).at_rate(held.rate_hz);
        }
        using controlled_design = catenae::svf_controlled_design<S, Sections>;
        if (!full) {
            const auto design = controlled_design::from_spec(spec, {});
            if (!design) {
                return catenae::unexpected<status>(design.error());
            }
            return svf_setting<S>(*design, m_clears).at_rate(held.rate_hz);
        }
        const auto range  = cutoff_range_for<S>(held.rate_hz);
        const auto design = controlled_design::from_spec(spec, range);
        if (design) {
            return svf_setting<S>(*design, m_clears).at_rate(held.rate_hz);
        }
        if (design.error() != status::out_of_range) {
            return catenae::unexpected<status>(design.error());
        }
        // A shelf's factor narrows the range: each end as far from the rest corner as its design
        // holds, found by halving the octaves between them.
        const auto widest = [&](bool upper) noexcept {
            auto       r    = catenae::svf_control_range<S>{spec.frequency, spec.frequency};
            const auto end  = upper ? range.highest_frequency : range.lowest_frequency;
            double     good = 0.0;
            double     bad  = 1.0;
            for (int i = 0; i < 24; ++i) {
                const double mid = 0.5 * (good + bad);
                const auto   at  = static_cast<typename catenae::svf_control_range<S>::real>(
                    static_cast<double>(spec.frequency)
                    * std::pow(static_cast<double>(end) / static_cast<double>(spec.frequency), mid));
                auto probe                                                 = r;
                (upper ? probe.highest_frequency : probe.lowest_frequency) = at;
                if (controlled_design::from_spec(spec, probe)) {
                    good = mid;
                    r    = probe;
                }
                else {
                    bad = mid;
                }
            }
            return upper ? r.highest_frequency : r.lowest_frequency;
        };
        const auto narrowed = catenae::svf_control_range<S>{widest(false), widest(true)};
        const auto design2  = controlled_design::from_spec(spec, narrowed);
        if (!design2) {
            return catenae::unexpected<status>(design2.error());
        }
        return svf_setting<S>(*design2, m_clears).at_rate(held.rate_hz);
    }

    void post() noexcept {
        m_box.post(m_last->with_clears(m_clears));
    }

    std::optional<svf_engine<S, Ch>> m_engine;
    catenae::mailbox<svf_setting<S>> m_box;
    params                           m_params{};
    std::size_t                      m_sections = 1;
    std::uint32_t                    m_clears   = 0;
    std::optional<svf_setting<S>>    m_last;
};


CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_SVF_H
