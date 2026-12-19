/// @file ondes.h
/// @brief `cattools::ondes_voice`: tap.ondes~, the Ondes Martenot's voice, a stage.
///
/// tap.ondes~, carried from TapTools' `ondes.h` at a2b2260: the instrument without its diffuseur,
/// after Najnudel, Hélie, Roze and Boutin's reductions of their circuit ("Simulation of an ondes
/// Martenot circuit", IEEE/ACM TASLP 28, 2651-2660, 2020). Its two oscillators near 80 kHz are not
/// simulated: for amplitudes 1 and `depth` the envelope of their sum is exactly
/// sqrt(1 + depth^2 + 2 depth cos(2 pi f t)), and the demodulator's grid, a diode charged at once
/// and discharged through R4 C21 (200 us), follows it as max(envelope, previous e^(-1/(tau fs))).
/// That runs into the demodulator triode (its grid the negated envelope, as grid-leak detection
/// gives it), the preamplifier triode, the 2A3 power stage where it is switched on (off by default,
/// as the paper drops it), then a DC blocker (0.999) and the intensity key's gain (`touche.h`),
/// after the triodes by default or before them, and the level. The triodes are `triode.h`'s,
/// 6C5 at the demodulator's and the preamplifier's points, 2A3 at the power amplifier's, each at a
/// drive of 0.9, 0.6 and 0.5 grid volts times `drive`. The ribbon is linear in semitones, the
/// paper's Eq. 7: 55 Hz times 2^(semitones / 12), 0 to 72 semitones, held to 20 Hz to 4 kHz. The
/// envelope and the triodes run at 1, 2, 4 or 8 times the rate (4 by default) and an order-8
/// Butterworth low-pass at 0.45 of the original Nyquist takes the output down; nothing is taken
/// up, the source running fast.
///
/// The voice is a catenae generator: it has no input, and the ribbon is a control of catenae's
/// `unit::octaves`, octaves about Nyquist, read every frame, as tap.ondes~'s left inlet is. The
/// voice takes it back to semitones above A1, held to 0 to 72 and 0 for not a number, and to Hz
/// where it moved; a host gives it as a MIDI note (A1 is 33), and the round trip through octaves
/// puts the `double` voice within 4.0e-14 of TapTools' (`compare/ondes.cpp`), which given the
/// semitones themselves it matched bit for bit. Where `Signal` is set the key is a control too, of
/// `unit::level`, 0 to 1 of its travel and 0 for not a number, read every frame, as the right inlet
/// is (TapTools' `process(semitones, key)`); otherwise it is the design's, ramped over the
/// smoothing time as `touche.h`'s is. `generate_held` carries on at the last frame's ribbon and
/// key, or the design's (`ribbon`, 24 semitones by default, TapTools' 220 Hz, and `key`) before any
/// frame, and a new design's ribbon or key takes over from the controls'. The drive and the level
/// ramp, each on its own, as TapTools' do. A change of the depth, the detector's time, the key's
/// place, the polarity or the power stage applies from the next call; a change of the factor starts
/// every filter and the detector from rest, as TapTools' does. In `double` every other expression
/// is TapTools', the decimator catenae's `butterworth`, which gives TapTools' numbers here; in
/// `float` the voice runs in `float` over the curves and the key's table rounded to `float`. A
/// frame calls `exp2` where the ribbon moved, and `cos` and `sqrt` at each step of the factor.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | a generator: `port<S, 1>` out, no input                                              |
/// | Controls   | the ribbon, `unit::octaves`; the key, `unit::level`, where `Signal`; held, the last   |
/// |            | frame's or the design's                                                               |
/// | Spec       | ribbon 0 to 72; key 0 to 1; depth 0 to 1; detector 0.005 to 20 ms; drive 0 to 8;      |
/// |            | the key's place; polarity; the power stage; level; factor 1, 2, 4 or 8; smoothing ms   |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | none, a generator's; its decimator delays what it makes                               |
/// | Tail       | none, a generator's; the oscillators run while the key is down                        |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the waveform registers, which no source gives, as in TapTools                         |
///
/// Its limits are TapTools': a reduction of the circuit and not its solve, the key's place in the
/// chain not published, and the closed form 3.0 to 3.2 % above a follower that chases the real
/// carrier's half-cycles.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_ONDES_H
#define CATTOOLS_ONDES_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "catenae/biquad.h"
#include "catenae/biquad_design.h"
#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/ramp.h"
#include "cattools/touche.h"
#include "cattools/triode.h"

CATTOOLS_BEGIN_NAMESPACE


/// Where the intensity key sits.
enum class ondes_key_place : int {
    after,  ///< after the triodes: the pressure changes the level, not the dirt
    before, ///< before them: soft is clean, hard is loud and dirty
};


/// tap.ondes~'s attributes, in its units, at its defaults.
struct ondes_spec {
    double          ribbon     = 24.0;                   ///< semitones above A1 (55 Hz), 0 to 72
    double          key        = 1.0;                    ///< 0 to 1 of the key's travel
    double          depth      = 1.0;                    ///< the second oscillator's amplitude
    double          detect     = 0.2;                    ///< the detector's time constant, ms
    double          drive      = 1.0;                    ///< the triodes' drive, times nominal
    ondes_key_place key_place  = ondes_key_place::after; ///< where the key sits
    int             polarity   = 1;                      ///< the coupling's sign, +1 or -1
    bool            power      = false;                  ///< the 2A3 power stage
    double          level      = 0.25;                   ///< linear
    int             oversample = 4;                      ///< 1, 2, 4 or 8
    double          smooth     = 20.0;                   ///< ms the key, drive and level take
    double          rate_hz    = 48000.0;                ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr ondes_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &ondes_spec::rate_hz, value);
    }
};


/// The voice's numbers at one rate, in S.
template <typename S>
struct ondes_design {
    using decimator = catenae::butterworth<S, 1, 8>; ///< the way down

    const touche_curve<S>* key_curve;   ///< the key's
    const triode_curve<S>* demod;       ///< 6C5 at the demodulator's point
    const triode_curve<S>* preamp;      ///< 6C5 at the preamplifier's
    const triode_curve<S>* power_curve; ///< 2A3 at the power amplifier's
    decimator              down;        ///< at 0.45 of the original Nyquist
    S                      ribbon;      ///< the ribbon's rest, octaves about Nyquist
    S                      semitones;   ///< semitones above A1 at Nyquist, 12 log2(fs / 110)
    S                      key;         ///< 0 to 1 of the travel
    S                      drive;       ///< times nominal
    S                      level;       ///< linear
    S                      depth;       ///< 0 to 1
    S                      decay;       ///< the detector's discharge a step
    S                      osr;         ///< the factor's rate
    S                      a_hp;        ///< the triodes' coupling, at the factor's rate
    S                      a_lp;        ///< and their plate's pole
    S                      polarity;    ///< +1 or -1
    ondes_key_place        key_place;   ///< where the key sits
    bool                   power;       ///< the 2A3 runs
    int                    factor;      ///< 1, 2, 4 or 8
    std::uint32_t          ramp_frames; ///< frames a change of the key, drive or level takes

    /// A design at the defaults at 48 kHz, as a host holds before it is prepared.
    ondes_design() noexcept
    : ondes_design(*from_spec(ondes_spec{})) {}

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<ondes_design, catenae::status> from_spec(const ondes_spec& spec) noexcept;

  private:
    explicit ondes_design(decimator d) noexcept
    : down(d) {}
};


namespace detail {

    /// The ribbon a control of `unit::octaves`, and the key one of `unit::level` where `Signal`.
    template <typename S, bool Signal>
    struct ondes_controls {
        using controls = catenae::control_list<catenae::control_port_for<S, catenae::unit::octaves>>; ///< the ribbon
    };

    template <typename S>
    struct ondes_controls<S, true> {
        using controls = catenae::control_list<catenae::control_port_for<S, catenae::unit::octaves>,
                                               catenae::control_port_for<S, catenae::unit::level>>; ///< ribbon, key
    };

} // namespace detail


/// tap.ondes~, a generator: the ribbon a control, and the key one too where `Signal` is set; the
/// voice out.
template <typename S, bool Signal = false>
class ondes_voice : public detail::ondes_controls<S, Signal> {
  public:
    using output_port = catenae::port<S, 1>; ///< the voice
    using sample_type = S;                   ///< its type
    using design_type = ondes_design<S>;     ///< what it runs
    using spec_type   = ondes_spec;          ///< what a design is made from

    /// The stage's memory.
    struct state {
        coefficient_ramp<S, 1>                     key;    ///< the key's position
        coefficient_ramp<S, 1>                     drive;  ///< the drive
        coefficient_ramp<S, 1>                     level;  ///< the level
        S                                          rest;   ///< the design's ribbon it last took up
        S                                          press0; ///< and its key
        S                                          ribbon; ///< the ribbon's last control, octaves
        S                                          semis;  ///< the ribbon the frequency is for
        S                                          hz;     ///< its frequency
        S                                          press;  ///< the key's last control, 0 to 1
        S                                          phase;  ///< the envelope's, 0 to 1
        S                                          env;    ///< the detector's
        std::array<triode_channel<S>, 3>           tube;   ///< the three triodes' filters
        typename ondes_design<S>::decimator::state down;   ///< the decimator's
        S                                          dc_x1;  ///< the DC blocker's input
        S                                          dc_y1;  ///< and output
        int                                        factor; ///< the factor it runs at
    };

    /// A voice of `design`.
    explicit ondes_voice(const design_type& design) noexcept
    : m_design(design) {}

    /// The voice of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<ondes_voice, catenae::status> from_spec(const ondes_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return ondes_voice(*design);
    }

    /// The design it runs or ramps to.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: its key, drive and level ramped to, the rest at once,
    /// and a new factor from rest.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At rest: the detector discharged, every filter empty, the ribbon and the key at the
    /// design's, the drive and the level too.
    void reset(state& st) const noexcept {
        st = state{};
        st.key.snap({m_design.key});
        st.drive.snap({m_design.drive});
        st.level.snap({m_design.level});
        st.rest   = m_design.ribbon;
        st.press0 = m_design.key;
        st.ribbon = m_design.ribbon;
        st.semis  = semitones_of(m_design.ribbon);
        st.hz     = hz_of(st.semis);
        st.press  = m_design.key;
        st.factor = m_design.factor;
        st.down   = {}; // a Butterworth rests at zero
    }

    /// The voice, the ribbon each frame's value in `ribbon`, octaves about Nyquist.
    template <bool B = Signal, std::enable_if_t<!B, int> = 0>
    void generate(state& st, catenae::span<S> out, catenae::span<const S> ribbon) const noexcept {
        frames(st, out, ribbon.data(), nullptr);
    }

    /// The voice, the ribbon and the key each frame's values in `ribbon` and `key`.
    template <bool B = Signal, std::enable_if_t<B, int> = 0>
    void generate(state& st, catenae::span<S> out, catenae::span<const S> ribbon,
                  catenae::span<const S> key) const noexcept {
        frames(st, out, ribbon.data(), key.data());
    }

    /// The same with every control held: the last frame's values, or the design's.
    void generate_held(state& st, catenae::span<S> out) const noexcept {
        frames(st, out, nullptr, nullptr);
    }

    /// Semitones above A1 for a ribbon control's value in octaves about Nyquist, held to 0 to 72,
    /// 0 for one that is not a number.
    S semitones_of(S octaves) const noexcept {
        const S semis = S(12) * octaves + m_design.semitones;
        return semis >= S(0) ? (semis <= S(72) ? semis : S(72)) : S(0);
    }

    /// The key's position for a control's value: held to 0 to 1, 0, silence, for not a number.
    static S held_key(S p) noexcept {
        return p >= S(0) ? (p <= S(1) ? p : S(1)) : S(0);
    }

  private:
    static constexpr S k_pi = S(detail::k_pi);

    // The ribbon's frequency, the paper's Eq. 7.
    static S hz_of(S semis) noexcept {
        return std::clamp(S(55) * std::exp2(semis / S(12)), S(20), S(4000));
    }

    // A new design's ribbon and key take over from the controls' last values.
    void take_up(state& st) const noexcept {
        if (detail::differs(m_design.ribbon, st.rest)) {
            st.rest   = m_design.ribbon;
            st.ribbon = m_design.ribbon;
            st.semis  = semitones_of(m_design.ribbon);
            st.hz     = hz_of(st.semis);
        }
        if (detail::differs(m_design.key, st.press0)) {
            st.press0 = m_design.key;
            st.press  = m_design.key;
        }
    }

    // The ribbon's control: to semitones above A1 and to Hz, where it moved.
    void read_ribbon(state& st, S octaves) const noexcept {
        if (detail::differs(octaves, st.ribbon)) {
            st.ribbon     = octaves;
            const S semis = semitones_of(octaves);
            if (detail::differs(semis, st.semis)) {
                st.semis = semis;
                st.hz    = hz_of(semis);
            }
        }
    }

    // The voice into `out`, the ribbon and the key each frame's where they are given.
    void frames(state& st, catenae::span<S> out, const S* ribbon, const S* key) const noexcept {
        const design_type& d = m_design;
        if (st.factor != d.factor) {
            reset_filters(st);
        }
        st.key.follow({d.key}, d.ramp_frames);
        st.drive.follow({d.drive}, d.ramp_frames);
        st.level.follow({d.level}, d.ramp_frames);
        take_up(st);
        const S    nominal[3] = {S(0.9), S(0.6), S(0.5)};
        const bool before     = d.key_place == ondes_key_place::before;
        for (std::size_t n = 0; n < out.size(); ++n) {
            if (ribbon != nullptr) {
                read_ribbon(st, ribbon[n]);
            }
            if (key != nullptr) {
                st.press = held_key(key[n]);
            }
            st.drive.tick();
            st.level.tick();
            st.key.tick();
            const S drive = st.drive.current[0];
            const S level = st.level.current[0];
            S       grid[3];
            for (int i = 0; i < 3; ++i) {
                grid[i] = std::clamp(std::max(S(0.001), nominal[i] * drive), S(0.001), S(40));
            }
            const S key_gain = d.key_curve->at(Signal ? st.press : st.key.current[0]);

            S y = S(0);
            for (int j = 0; j < d.factor; ++j) {
                const S raw = detect(st);
                const S s   = core(st, grid, before ? raw * key_gain : raw);
                y           = d.factor == 1 ? s : decimate(st, s);
            }

            // The envelope's DC, what the stages' coupling leaves of it.
            const S dc = y - st.dc_x1 + S(0.999) * st.dc_y1;
            st.dc_x1   = y;
            st.dc_y1   = std::abs(dc) < S(1e-15) ? S(0) : dc;

            const S keyed = before ? st.dc_y1 : st.dc_y1 * key_gain;
            out[n]        = keyed * level;
        }
    }


    void reset_filters(state& st) const noexcept {
        st.phase  = S(0);
        st.env    = S(0);
        st.tube   = {};
        st.dc_x1  = S(0);
        st.dc_y1  = S(0);
        st.factor = m_design.factor;
        st.down   = {}; // a Butterworth rests at zero
    }

    // One step of the heterodyne pair's envelope through the diode and R4 C21.
    S detect(state& st) const noexcept {
        const S dep = m_design.depth;
        st.phase += st.hz / m_design.osr;
        st.phase -= std::floor(st.phase);
        const S e = std::sqrt(std::max(S(0), S(1) + dep * dep + S(2) * dep * std::cos(S(2) * k_pi * st.phase)));
        st.env    = std::max(e, st.env * m_design.decay);
        return st.env;
    }

    // The demodulator on the negated envelope, the preamplifier, and the power stage where it runs.
    S core(state& st, const S (&grid)[3], S x) const noexcept {
        const design_type& d = m_design;
        S                  y = triode_step(*d.preamp, grid[1], d.a_hp, d.a_lp, st.tube[1],
                                           d.polarity * triode_step(*d.demod, grid[0], d.a_hp, d.a_lp, st.tube[0], -x));
        if (d.power) {
            y = triode_step(*d.power_curve, grid[2], d.a_hp, d.a_lp, st.tube[2], y);
        }
        return y;
    }

    S decimate(state& st, S x) const noexcept {
        catenae::no_workspace none{};
        S                     y = S(0);
        static_cast<void>(m_design.down.run(st.down, none, catenae::span<const S>(&x, 1), catenae::span<S>(&y, 1)));
        return y;
    }

    design_type m_design;
};


template <typename S>
catenae::expected<ondes_design<S>, catenae::status> ondes_design<S>::from_spec(const ondes_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.key) && std::isfinite(spec.depth) && std::isfinite(spec.detect)
          && std::isfinite(spec.ribbon) && std::isfinite(spec.drive) && std::isfinite(spec.level)
          && std::isfinite(spec.smooth) && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    constexpr double pi_d   = 3.14159265358979323846;
    const int        v      = std::clamp(spec.oversample, 1, 8);
    const int        factor = v >= 8 ? 8 : v >= 4 ? 4 : v >= 2 ? 2 : 1;
    const double     osr    = rate * factor;
    const auto       lp     = catenae::butterworth_design<S, 8>::from_spec({0.45 / static_cast<double>(factor)});

    ondes_design d{decimator(*lp)};
    d.key_curve   = &touche_curve<S>::of(touche_mode::displacement);
    d.demod       = &triode_curve<S>::of(triode_tube::t6c5, triode_point::demodulator);
    d.preamp      = &triode_curve<S>::of(triode_tube::t6c5, triode_point::preamplifier);
    d.power_curve = &triode_curve<S>::of(triode_tube::t2a3, triode_point::power);
    d.ribbon      = static_cast<S>((std::clamp(spec.ribbon, 0.0, 72.0) - 12.0 * std::log2(rate / 110.0)) / 12.0);
    d.semitones   = static_cast<S>(12.0 * std::log2(rate / 110.0));
    d.key         = static_cast<S>(std::clamp(spec.key, 0.0, 1.0));
    d.drive       = static_cast<S>(std::clamp(spec.drive, 0.0, 8.0));
    d.level       = static_cast<S>(spec.level);
    d.depth       = static_cast<S>(std::clamp(spec.depth, 0.0, 1.0));
    d.decay       = static_cast<S>(std::exp(-1.0 / (std::clamp(spec.detect, 0.005, 20.0) * 0.001 * osr)));
    d.osr         = static_cast<S>(osr);
    d.a_hp        = static_cast<S>(1.0 - std::exp(-2.0 * pi_d * 20.0 / osr));
    d.a_lp        = static_cast<S>(1.0 - std::exp(-2.0 * pi_d * 12000.0 / osr));
    d.polarity    = spec.polarity < 0 ? S(-1) : S(1);
    d.key_place   = spec.key_place == ondes_key_place::before ? ondes_key_place::before : ondes_key_place::after;
    d.power       = spec.power;
    d.factor      = factor;
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    return d;
}


/// tap.ondes~ as a host holds it.
template <typename S, bool Signal = false>
using ondes = host<ondes_voice<S, Signal>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, bool Signal>
    struct is_generator<cattools::ondes_voice<S, Signal>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_ONDES_H
