/// @file autowah.h
/// @brief `cattools::autowah_stage`: tap.autowah~'s envelope filter, a stage.
///
/// tap.autowah~, carried from TapTools' `autowah.h` at a2b2260: a behavioural model of an
/// envelope-filter pedal, a state-variable filter whose cutoff an envelope follower pushes up
/// from a resting point. The filter is Simper's trapezoidal state-variable filter ("Solving the
/// continuous SVF equations using trapezoidal integration and equivalent currents", Cytomic,
/// 2013), one section, its low-pass or band-pass node, clean or driven as `svf_driven.h`'s is
/// (a gain in, a tanh on the band node, twice the rate between catenae's order-4 Butterworth
/// low-passes), the driven circuit running wherever the drive is above 0 dB. The detector is a gain
/// (the sensitivity), a full- or half-wave rectifier and a one-pole follower whose coefficient is
/// the attack's while the rectified level rises and the decay's while it falls, each a time
/// constant to 63 %. The sweep is tanh(1.5 e) of the follower e, and the cutoff
/// bias 2^(sweep range), held to 20 Hz and to the smaller of 20 kHz and 0.45 of the rate; the
/// range is signed, so a negative one sweeps down. A sensitivity at its floor, -60 dB, is off:
/// the filter rests at the bias, a fixed filter the bias tunes. The output is an equal-power mix
/// of the input and the filter (100 %, the filter alone, the pedal) times a gain.
///
/// The cutoff moves every frame with the follower, inside the stage: no control at signal rate is
/// needed. A key, the signal the follower tracks in place of the input, is catenae's key where
/// `Keyed` is set: `key_port`, `Ch` interleaved channels beside the input, as tap.autowah~'s right
/// inlet is. Its held run reads the key silent, as an unconnected inlet is, so the follower falls
/// and the filter rests at the bias. Where `Envelope` is set the output carries `Ch` more channels
/// after the audio's, each channel's sweep, 0 to 1, as its right outlet does.
///
/// The design holds the numbers a frame reads (the sensitivity's gain, the follower's two
/// coefficients, the bias, the range, the damping, the gain in, the dry and wet gains), which a
/// change ramps over the smoothing time (`support/ramp.h`). TapTools ramps the parameters in their
/// units, so a ramp's path differs here and its ends are the same. A change of the response or the
/// rectifier applies from the next call, as there. A change of circuit (the drive leaving or
/// reaching 0 dB) jumps to the new numbers and starts the low-passes from zero, where TapTools keeps
/// what they held when the driven circuit last ran. In `double` every expression is TapTools', in
/// its order. In `float` the same expressions run in `float`, the design made in `double`; a frame
/// calls `tanh` and `exp2` once a channel, `tan` once a channel where the cutoff or the damping moved,
/// and in the driven circuit `tanh` once more at each of the two steps.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, Ch>` in; `port<S, Ch>` out, then `Ch` sweeps where `Envelope`; interleaved, |
/// |            | in place where `Envelope` is not set                                                 |
/// | Key        | `key_port`, `port<S, Ch>`, where `Keyed`; silent in the held run                     |
/// | Spec       | sensitivity -60 (off) to 24 dB; attack 0.05 to 100 ms; decay 10 to 5000 ms; bias 20  |
/// |            | Hz to 20 kHz; range -5 to 5 octaves; resonance 0 to 1; drive 0 to 24 dB; gain dB;    |
/// |            | mix 0 to 100 %; response; rectifier; smoothing ms                                     |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the filter's delay at DC at the bias, and the low-passes' when driven      |
/// | Tail       | the follower's and the filter's at its lowest cutoff to 1e-15, where the tanh is a    |
/// |            | line; endless where the driven circuit's damping is not above 0 (`endless_tail`)      |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the preset slots and their morph                                                      |
///
/// Not ported: TapTools' sixteen preset slots and the morph between them, which are the host's (a
/// spec is the slot, and a host that sets one with a smoothing time morphs to it). Its four factory
/// voicings are `autowah_factory`.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_AUTOWAH_H
#define CATTOOLS_AUTOWAH_H

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// The filter's node the envelope filter gives.
enum class autowah_response : int {
    lowpass,  ///< the resonant low-pass, the pedal's voicing
    bandpass, ///< the band-pass, the circuit's other node
};


/// The follower's rectifier.
enum class autowah_rectifier : int {
    fullwave, ///< |x|
    halfwave, ///< max(x, 0), the single diode
};


/// tap.autowah~'s attributes, in its units, at its defaults (the pedal's home position).
struct autowah_spec {
    double            sensitivity = 0.0;                         ///< dB into the follower; -60 is off
    double            attack      = 2.0;                         ///< ms, 0.05 to 100
    double            decay       = 250.0;                       ///< ms, 10 to 5000
    double            bias        = 250.0;                       ///< the resting cutoff, Hz
    double            range       = 3.3;                         ///< octaves the sweep spans, signed
    double            resonance   = 0.55;                        ///< 0 to 1
    double            drive       = 0.0;                         ///< dB into the driven circuit, 0 to 24
    double            gain        = 0.0;                         ///< the output's, dB
    double            mix         = 100.0;                       ///< % of the filter, equal-power
    autowah_response  response    = autowah_response::lowpass;   ///< the node
    autowah_rectifier rectifier   = autowah_rectifier::fullwave; ///< the follower's
    double            smooth      = 20.0;                        ///< ms a change takes
    double            rate_hz     = 48000.0;                     ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr autowah_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &autowah_spec::rate_hz, value);
    }
};


/// TapTools' four factory voicings: the pedal's home, the bass switch, slow swells and a fixed
/// filter (the sensitivity off).
inline constexpr std::array<autowah_spec, 4> autowah_factory = {{
    {},
    {0.0, 2.0, 300.0, 120.0, 3.0, 0.5},
    {0.0, 5.0, 1500.0, 200.0, 3.3, 0.65},
    {-60.0, 2.0, 250.0, 800.0, 3.3, 0.7},
}};


/// The envelope filter's numbers at one rate, in S.
template <typename S>
struct autowah_design {
    /// The numbers a change ramps.
    enum number : std::size_t {
        sensitivity, ///< the follower's input gain, 0 where off
        attack,      ///< the follower's coefficient while the level rises
        decay,       ///< and while it falls
        bias,        ///< the resting cutoff, Hz
        range,       ///< the sweep's span, octaves
        damping,     ///< the section's k
        in_gain,     ///< the gain into the section, 1 when clean
        dry,         ///< the input's gain in the output
        wet,         ///< the filter's
        count,       ///< every number
    };

    std::array<S, count> numbers;     ///< what a change ramps
    oversampling<S>      oversampler; ///< the driven circuit's factor, 2, or 1 when clean
    S                    rate;        ///< the factor's rate, frames a second
    S                    ceiling;     ///< the highest cutoff, Hz
    autowah_response     response;    ///< the node
    autowah_rectifier    rectifier;   ///< the follower's
    bool                 driven;      ///< whether the driven circuit runs
    std::uint32_t        ramp_frames; ///< frames a change of the numbers takes
    double               delay;       ///< the latency's nominal value, frames
    std::size_t          tail;        ///< frames to 1e-15
    std::size_t          practical;   ///< frames to 1e-6

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite,
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<autowah_design, catenae::status> from_spec(const autowah_spec& spec) noexcept;
};


namespace detail {

    /// What a keyed envelope filter declares beside its ports: its key, or nothing.
    template <typename S, std::size_t Ch, bool Keyed>
    struct autowah_key {};

    template <typename S, std::size_t Ch>
    struct autowah_key<S, Ch, true> {
        using key_port = catenae::port<S, Ch>; ///< a key a channel
    };

} // namespace detail


/// tap.autowah~ over `Ch` interleaved channels, each with its own follower; `Keyed` takes a key
/// for each channel as catenae's key, `Envelope` gives each channel's sweep after the output.
template <typename S, std::size_t Ch, bool Keyed = false, bool Envelope = false>
class autowah_stage : public catenae::one_to_one, public detail::autowah_key<S, Ch, Keyed> {
    static constexpr std::size_t k_out_width = Envelope ? 2 * Ch : Ch;

  public:
    using input_port                        = catenae::port<S, Ch>;          ///< the audio
    using output_port                       = catenae::port<S, k_out_width>; ///< the audio, then the sweeps
    using workspace                         = catenae::no_workspace;         ///< nothing
    using sample_type                       = S;                             ///< its type
    using design_type                       = autowah_design<S>;             ///< what it runs
    using spec_type                         = autowah_spec;                  ///< what a design is made from
    static constexpr bool is_in_place       = !Envelope;
    static constexpr bool has_exact_latency = false; ///< its filter delays each frequency its own way

    /// One channel's memory.
    struct channel {
        S                     follower; ///< e
        S                     sweep;    ///< tanh(1.5 e)
        S                     cutoff;   ///< the cutoff the section's numbers are for, or -1
        S                     k;        ///< and the damping
        S                     g;        ///< tan(pi f / fs)
        S                     a1;       ///< 1 / (1 + g (g + k))
        S                     a2;       ///< g a1
        S                     ic1;      ///< the band integrator's equivalent current
        S                     ic2;      ///< the low one's
        oversampling_state<S> os;       ///< the low-passes'
    };

    /// The stage's memory.
    struct state {
        coefficient_ramp<S, design_type::count> ramp;   ///< the numbers it runs
        std::array<channel, Ch>                 ch;     ///< each channel's
        bool                                    driven; ///< the circuit it runs
    };

    /// An envelope filter of `design`.
    explicit autowah_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The envelope filter of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<autowah_stage, catenae::status> from_spec(const autowah_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return autowah_stage(*design);
    }

    /// The design it runs or ramps to.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: ramped to, or jumped to where its circuit differs.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// At rest at the design, each follower at 0.
    void reset(state& st) const noexcept {
        st        = state{};
        st.driven = m_design.driven;
        st.ramp.snap(m_design.numbers);
        for (channel& c : st.ch) {
            c.cutoff = S(-1);
        }
    }

    /// The section's delay at DC at the bias, and the low-passes' when driven, in frames.
    catenae::stage_latency latency() const noexcept {
        catenae::stage_latency l{static_cast<float>(m_design.delay), static_cast<float>(m_design.delay)};
        const int              f = m_design.oversampler.factor();
        if (f > 1) {
            const auto one = m_design.oversampler.filter().latency();
            l.nominal += 2.0f * one.nominal / static_cast<float>(f);
            l.deviation += 2.0f * one.deviation / static_cast<float>(f);
        }
        return l;
    }

    /// The frames until the follower and the filter, where the tanh is a line, have let go of
    /// their input; `endless_tail` where the driven section can oscillate.
    std::size_t tail_frames() const noexcept {
        return m_design.tail;
    }

    /// The same to a millionth.
    std::size_t practical_tail_frames() const noexcept {
        return m_design.practical;
    }

    /// None stated.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The envelope filter over `in` into `out`, following the input.
    template <bool B = Keyed, std::enable_if_t<!B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        return run_frames(st, in, out, std::min(in.size() / Ch, out.size() / k_out_width), nullptr);
    }

    /// The same following `key`, a frame of `Ch` interleaved values for each of the input's.
    template <bool B = Keyed, std::enable_if_t<B, int> = 0>
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out,
                    catenae::span<const S> key) const noexcept {
        const std::size_t frames = std::min({in.size() / Ch, out.size() / k_out_width, key.size() / Ch});
        return run_frames(st, in, out, frames, key.data());
    }

    /// The same with the key silent.
    template <bool B = Keyed, std::enable_if_t<B, int> = 0>
    std::size_t run_held(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        return run_frames(st, in, out, std::min(in.size() / Ch, out.size() / k_out_width), nullptr);
    }

  private:
    static constexpr S k_pi = S(detail::k_pi);

    // The frames, the follower tracking `key` where there is one, silence where the stage is keyed
    // and there is none, and the input where it is not keyed.
    std::size_t run_frames(state& st, catenae::span<const S> in, catenae::span<S> out, std::size_t frames,
                           const S* key) const noexcept {
        follow(st);
        const bool half = m_design.rectifier == autowah_rectifier::halfwave;
        const bool band = m_design.response == autowah_response::bandpass;
        for (std::size_t n = 0; n < frames; ++n) {
            st.ramp.tick();
            const auto& v = st.ramp.current;
            for (std::size_t c = 0; c < Ch; ++c) {
                channel& ch      = st.ch[c];
                const S  x       = in[n * Ch + c];
                const S  tracked = followed(key, n * Ch + c, x);

                // The follower: gain, rectifier, one pole at the attack's or the decay's rate.
                const S driven = tracked * v[design_type::sensitivity];
                const S rect   = half ? std::max(driven, S(0)) : std::abs(driven);
                const S coef   = rect > ch.follower ? v[design_type::attack] : v[design_type::decay];
                ch.follower    = anti_denormal(ch.follower + coef * (rect - ch.follower));

                // The sweep and the cutoff, then the section's numbers where either moved.
                ch.sweep   = std::tanh(S(1.5) * ch.follower);
                const S hz = std::clamp(v[design_type::bias] * std::exp2(ch.sweep * v[design_type::range]), S(20),
                                        m_design.ceiling);
                const S fc = std::clamp(hz, S(1), S(20000));
                const S k  = v[design_type::damping];
                if (detail::differs(fc, ch.cutoff) || detail::differs(k, ch.k)) {
                    ch.cutoff  = fc;
                    ch.k       = k;
                    const S fs = m_design.rate;
                    const S f  = std::min(std::max(fc, S(1)), S(0.49) * fs);
                    ch.g       = std::tan(k_pi * f / fs);
                    ch.a1      = S(1) / (S(1) + ch.g * (ch.g + k));
                    ch.a2      = ch.g * ch.a1;
                }

                const S in_gain = v[design_type::in_gain];
                S       w;
                if (st.driven) {
                    w = m_design.oversampler.run(ch.os, x, [&](S u) { return section<true>(ch, in_gain, band, u); });
                }
                else {
                    w = section<false>(ch, in_gain, band, x);
                }
                out[n * k_out_width + c] = x * v[design_type::dry] + w * v[design_type::wet];
                if (Envelope) {
                    out[n * k_out_width + Ch + c] = ch.sweep;
                }
            }
        }
        return frames;
    }

    // What the follower tracks at index `i`: the key, silence where the stage is keyed and there is
    // none, the input `x` where it is not keyed.
    static S followed(const S* key, std::size_t i, S x) noexcept {
        if constexpr (Keyed) {
            return key != nullptr ? key[i] : S(0);
        }
        else {
            (void)key;
            (void)i;
            return x;
        }
    }

    // A change of circuit jumps to the new numbers and starts the low-passes from zero.
    void follow(state& st) const noexcept {
        if (st.driven != m_design.driven) {
            st.driven = m_design.driven;
            for (channel& c : st.ch) {
                c.os = {};
            }
            st.ramp.snap(m_design.numbers);
            return;
        }
        st.ramp.follow(m_design.numbers, m_design.ramp_frames);
    }

    static S anti_denormal(S x) noexcept {
        return std::abs(x) < S(1e-15) ? S(0) : x;
    }

    // Simper's section: the band node's linear prediction (its tanh committed when driven), the
    // trapezoidal advance, and the node the response names.
    template <bool Driven>
    static S section(channel& ch, S in_gain, bool band, S x) noexcept {
        const S v0 = in_gain * x;
        const S v3 = v0 - ch.ic2;
        S       v1 = ch.a1 * ch.ic1 + ch.a2 * v3;
        if (Driven) {
            v1 = std::tanh(v1);
        }
        const S v2 = ch.ic2 + ch.g * v1;
        ch.ic1     = anti_denormal(S(2) * v1 - ch.ic1);
        ch.ic2     = anti_denormal(S(2) * v2 - ch.ic2);
        return band ? S(0) * v0 + S(1) * v1 + S(0) * v2 : S(0) * v0 + S(0) * v1 + S(1) * v2;
    }

    design_type m_design;
};


namespace detail {

    // The frames a section of damping `k` and gain `g` takes to fall to `floor`, at its rate, or
    // `endless_tail` where it does not fall.
    inline std::size_t section_frames(double k, double g, double floor) noexcept {
        if (!(k > 0.0)) {
            return endless_tail;
        }
        // The poles of s^2 + k s + 1 through z = (1 + g s) / (1 - g s).
        const std::complex<double> root = std::sqrt(std::complex<double>(k * k - 4.0, 0.0));
        double                     r    = 0.0;
        for (const std::complex<double> s : {(-k + root) / 2.0, (-k - root) / 2.0}) {
            r = std::max(r, std::abs((1.0 + g * s) / (1.0 - g * s)));
        }
        if (!(r < 1.0)) {
            return endless_tail;
        }
        return r > 0.0 ? static_cast<std::size_t>(std::ceil(std::log(floor) / std::log(r))) : 1;
    }

} // namespace detail


template <typename S>
catenae::expected<autowah_design<S>, catenae::status> autowah_design<S>::from_spec(const autowah_spec& spec) noexcept {
    const double rate = spec.rate_hz;
    if (!(std::isfinite(spec.sensitivity) && std::isfinite(spec.attack) && std::isfinite(spec.decay)
          && std::isfinite(spec.bias) && std::isfinite(spec.range) && std::isfinite(spec.resonance)
          && std::isfinite(spec.drive) && std::isfinite(spec.gain) && std::isfinite(spec.mix)
          && std::isfinite(spec.smooth) && std::isfinite(rate))) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    constexpr double pi_d = 3.14159265358979323846;

    const double sens_db   = std::clamp(spec.sensitivity, -60.0, 24.0);
    const double attack_ms = std::clamp(spec.attack, 0.05, 100.0);
    const double decay_ms  = std::clamp(spec.decay, 10.0, 5000.0);
    const double bias_hz   = std::clamp(spec.bias, 20.0, 20000.0);
    const double range_oct = std::clamp(spec.range, -5.0, 5.0);
    const double res       = std::clamp(spec.resonance, 0.0, 1.0);
    const double drive     = std::clamp(spec.drive, 0.0, 24.0);
    const double mix       = std::clamp(spec.mix, 0.0, 100.0);
    const bool   driven    = drive > 1e-6;

    autowah_design d{};
    d.driven      = driven;
    d.oversampler = oversampling<S>::build(driven ? 2 : 1);
    d.response    = spec.response;
    d.rectifier   = spec.rectifier;
    d.ramp_frames = ramp_frames_of(std::max(0.0, spec.smooth), rate);

    const double fs      = rate * d.oversampler.factor();
    const double ceiling = std::min(20000.0, 0.45 * rate);
    d.rate               = static_cast<S>(fs);
    d.ceiling            = static_cast<S>(ceiling);

    // The damping: the Butterworth section's, sharpened by the resonance, floored when clean
    // and let past 0 when driven, as `svf.h`'s and `svf_driven.h`'s are.
    double k = 1.0 / 0.70710678118654752;
    k        = driven ? k * (1.0 - 1.05 * res) : std::max(k * (1.0 - res), 0.01);

    const double sens  = sens_db <= -60.0 + 1e-9 ? 0.0 : std::pow(10.0, sens_db * 0.05);
    const double a     = 1.0 - std::exp(-1000.0 / (std::max(attack_ms, 0.01) * rate));
    const double r     = 1.0 - std::exp(-1000.0 / (std::max(decay_ms, 0.01) * rate));
    const double g     = std::pow(10.0, spec.gain * 0.05);
    const double theta = mix * 0.01 * (pi_d * 0.5);

    d.numbers[sensitivity] = static_cast<S>(sens);
    d.numbers[attack]      = static_cast<S>(a);
    d.numbers[decay]       = static_cast<S>(r);
    d.numbers[bias]        = static_cast<S>(bias_hz);
    d.numbers[range]       = static_cast<S>(range_oct);
    d.numbers[damping]     = static_cast<S>(k);
    d.numbers[in_gain]     = static_cast<S>(driven ? std::pow(10.0, drive / 20.0) : 1.0);
    d.numbers[dry]         = static_cast<S>(std::cos(theta) * g);
    d.numbers[wet]         = static_cast<S>(std::sin(theta) * g);

    // The section's numbers at a cutoff, at the factor's rate.
    const auto gain_at = [&](double hz) {
        const double f = std::min(std::max(std::clamp(hz, 20.0, ceiling), 1.0), 0.49 * fs);
        return std::tan(pi_d * f / fs);
    };
    const double g_bias = gain_at(bias_hz);
    d.delay             = k / (2.0 * g_bias) / d.oversampler.factor();

    // The slowest the section rings is at the lowest cutoff the sweep reaches; the follower
    // falls from the largest level a unit input gives it.
    const double g_low     = gain_at(std::min(bias_hz, bias_hz * std::exp2(range_oct)));
    const double top       = std::max(1.0, sens);
    const auto   frames_to = [&](double floor) -> std::size_t {
        const std::size_t s = detail::section_frames(k, g_low, floor);
        if (s == endless_tail) {
            return endless_tail;
        }
        const int   f      = d.oversampler.factor();
        std::size_t filter = (s + static_cast<std::size_t>(f) - 1) / static_cast<std::size_t>(f);
        if (f > 1) {
            const std::size_t os = d.oversampler.filter().tail_frames();
            filter += 2 * ((os + static_cast<std::size_t>(f) - 1) / static_cast<std::size_t>(f));
        }
        const std::size_t follower =
            sens > 0.0 ? static_cast<std::size_t>(std::ceil(std::log(floor / top) / std::log(1.0 - r))) : 0;
        return std::max(filter, follower) + 1;
    };
    d.tail      = frames_to(1e-15);
    d.practical = frames_to(1e-6);
    return d;
}


/// tap.autowah~ as a host holds it.
template <typename S, std::size_t Ch = 1, bool Keyed = false, bool Envelope = false>
using autowah = host<autowah_stage<S, Ch, Keyed, Envelope>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch, bool Keyed, bool Envelope>
    struct is_stage<cattools::autowah_stage<S, Ch, Keyed, Envelope>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_AUTOWAH_H
