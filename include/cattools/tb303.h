/// @file tb303.h
/// @brief `cattools::tb303`: tap.303~'s acid-bass voice, a stage; `tb303_voice`, what a host holds.
///
/// tap.303~'s voice, carried from TapTools' `tb303_voice.h` with what it uses of `vco.h` and
/// `vca.h`, at a2b2260: a band-limited saw (polyBLEP; Valimaki and Huovilainen, "Antialiasing
/// oscillators in subtractive synthesis", 2007), its square shaped from it by Open303's measured
/// biased tanh, -tanh(10^(36.9/20) s + 4.37) of the saw half a cycle on, the two blended; a
/// coupling high-pass at 44.486 Hz; the diode ladder of `diode.h`, its cutoff moved every frame
/// by the main envelope through Open303's measured envmod law and by the accent sweep; the VCA,
/// clean (a multiply) or warm (the one-transistor stage, (tanh(2v + 0.3) - tanh(0.3)) / (2
/// sech^2(0.3)), before the output's coupling); and a coupling high-pass at 24.167 Hz. The main
/// envelope rises in 3 ms and decays over the decay knob, or the accent clock on an accented
/// note; the VCA's rises over the attack, decays over 1,230 ms while the gate is held and in 2 ms
/// once it falls. The accent sweep is the Devil Fish's C13: the accented envelope charges it in
/// 47 ms, it drains in 150 ms, and successive accents find its charge (Robin Schmidt's Open303
/// for the measured constants, Robin Whittle's Devil Fish pages for the circuits, Stinchcombe
/// for the filter). A seed and a tolerance spread a unit's parts as TapTools does.
///
/// The input is two channels, the pitch as a MIDI note and the gate, as tap.303~'s two inlets
/// are: a gate rising through 0.001 plays the pitch at that frame, accented by its amplitude
/// above 1 (2 is full); falling through it releases; a pitch that moves while the gate is held
/// slides there over the slide time, without a new note. The output is one channel. The messages
/// (`note`, `bang`, `release`, a pitch alone, `clear`) are `tb303_event`s that `event()` applies
/// to the state before a frame, as tap.303~ applies them between perform calls; `tb303_voice`
/// carries them from the control thread in their order.
///
/// The design holds the numbers a frame reads, which a change ramps over the smoothing time
/// (`support/ramp.h`): the tuning, the cutoff and the envmod law's scaler and offset, the
/// resonance's two numbers, the accent, the blend, the drive and the gain, the envelopes' and the
/// slide's coefficients and the oscillator's imperfection. TapTools ramps its parameters and
/// computes those from them; a ramp's path differs here and its ends are the same. The parts a
/// seed spreads, the factor and the solver apply at once, as there. In `double` every expression
/// is TapTools', in its order; the designer computes in `double` and gives the numbers in S, and
/// in `float` a frame runs in `float`, with two changes: the slide decays the distance to its
/// note, where TapTools' step stalls half a cent short in `float`, and the warm VCA's curve is
/// written so that it is exactly 0 at rest. A frame calls `exp2` twice, `tan` once and `tanh` up to
/// eleven times: the cutoff and the pitch move every frame.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | in `port<S, 2>`, pitch (MIDI) and gate interleaved; out `port<S, 1>`                  |
/// | Spec       | tap.303~'s attributes and its bends, in its units (`tb303_spec`)                      |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: the filter's two low-passes, at the factor's rate                          |
/// | Tail       | the VCA's release, and in warm mode the output high-pass, to their last bit           |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the preset slots and their morph, which are the host's                                |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TB303_H
#define CATTOOLS_TB303_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "catenae/expected.h"
#include "catenae/mailbox.h"
#include "catenae/stage.h"
#include "cattools/diode.h"
#include "cattools/support/oversampling.h"
#include "cattools/support/ramp.h"

namespace cattools {

    /// The VCA's circuit.
    enum class tb303_vca : std::uint8_t {
        clean, ///< a multiply
        warm   ///< the one-transistor stage's biased saturation
    };


    /// tap.303~'s attributes, in its units, at its defaults.
    struct tb303_spec {
        double        gain       = 0.0;                ///< output gain, dB
        double        tuning     = 0.0;                ///< cents, -1,200 to 1,200
        double        cutoff     = 1000.0;             ///< the cutoff knob, Hz: 100 to 5,000
        double        resonance  = 0.5;                ///< 0 to 1.5; 1 is the stock maximum
        double        envmod     = 0.5;                ///< the envelope's depth, 0 to 1
        double        decay      = 400.0;              ///< the main envelope's decay, ms: 200 to 2,000
        double        accent     = 0.5;                ///< the accent knob, 0 to 1
        double        waveform   = 0.0;                ///< 0 saw to 1 square, blended
        double        slide      = 60.0;               ///< the slide's RC, ms: 10 to 500
        double        attack     = 3.0;                ///< the VCA's attack, ms: 0.3 to 30
        double        accdecay   = 200.0;              ///< the accent's envelope clock, ms: 50 to 2,000
        double        drive      = 0.0;                ///< dB into the diodes: -24 to 24
        tb303_vca     vca        = tb303_vca::clean;   ///< the VCA's circuit
        std::uint32_t seed       = 1;                  ///< which unit off the line
        double        tolerance  = 0.0;                ///< how far its parts stray, 0 to 1
        diode_solver  solver     = diode_solver::fast; ///< the filter's solver
        int           oversample = 2;                  ///< the filter's factor: 1, 2 or 4
        double        smooth     = 20.0;               ///< ms a change takes, 0 and above
    };


    /// What a message asks of the voice.
    struct tb303_event {
        /// Which message.
        enum kind_type : std::uint8_t {
            note,    ///< play `pitch` at `accent`, or slide there where `slide` and the gate is held
            bang,    ///< play the last note again, plain
            pitch,   ///< the next note's pitch, and a slide there where the gate is held
            release, ///< the gate falls
            clear    ///< silence and the circuits at rest; the pitch kept
        };

        kind_type kind;   ///< the message
        double    value;  ///< the pitch, a MIDI note, for `note` and `pitch`
        double    accent; ///< 0 to 1, for `note`
        bool      slide;  ///< for `note`
    };


    /// The voice's numbers at one rate, in S.
    template <typename S>
    struct tb303_design {
        /// The numbers a frame reads, which a change ramps.
        enum number : std::size_t {
            tune,             ///< cents, the knob and the unit's trim
            cutoff_hz,        ///< the knob, scaled by the unit's tracking
            scaler,           ///< the envmod law's octaves of the envelope
            offset,           ///< the envmod law's resting point
            res_mix,          ///< the accent sweep's share of the resonance pot
            accent,           ///< the knob
            blend,            ///< the square's share
            k,                ///< the filter's loop gain
            in_gain,          ///< the drive
            out_gain,         ///< the gain
            meg_decay,        ///< the main envelope's decay a frame
            meg_accent_decay, ///< its decay on an accented note
            vca_attack,       ///< the VCA's rise a frame
            slide_coef,       ///< the slide's a frame
            imperfect,        ///< the oscillator's imperfection
            round_a,          ///< its rounding low-pass
            count
        };

        std::array<S, count> numbers;       ///< what a change ramps
        S                    rate;          ///< frames a second
        S                    fs_os;         ///< the filter's rate
        S                    gh;            ///< the filter's feedback high-pass, 1 - G
        S                    meg_attack;    ///< the main envelope's rise a frame
        S                    vca_decay;     ///< the VCA's decay a frame, gate held
        S                    vca_release;   ///< and gate fallen
        S                    c13_charge;    ///< the accent capacitor's charge a frame
        S                    c13_drain;     ///< its drain
        S                    pre_a;         ///< the input coupling's low-pass
        S                    post_a;        ///< the output coupling's low-pass
        S                    tol_cents;     ///< the oscillator's offset at full imperfection
        S                    tol_curve;     ///< its saw's curvature
        S                    vca_bias_tanh; ///< tanh(0.3), the warm VCA's operating point
        tb303_vca            vca;           ///< the VCA's circuit
        diode_solver         solver;        ///< the filter's solver
        oversampling<S>      oversampler;   ///< the filter's factor and low-passes
        std::uint32_t        ramp_frames;   ///< frames a change of the numbers takes

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite,
        /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
        static catenae::expected<tb303_design, catenae::status> make(const tb303_spec& spec, double rate) noexcept;
    };


    /// tap.303~'s voice: pitch and gate in, the voice out.
    template <typename S>
    class tb303 : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, 2>;   ///< pitch, gate
        using output_port                       = catenae::port<S, 1>;   ///< the voice
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = tb303_design<S>;       ///< what it runs
        using spec_type                         = tb303_spec;            ///< what a design is made from
        static constexpr bool is_in_place       = false;
        static constexpr bool has_exact_latency = false; ///< the filter delays each frequency its own way

        /// The gate's threshold, tap.303~'s.
        static constexpr S gate_threshold = S(0.001);

        /// The voice's memory.
        struct state {
            coefficient_ramp<S, design_type::count> ramp;        ///< the numbers it runs
            diode_core_state<S>                     filter;      ///< the diode ladder's
            oversampling_state<S>                   os;          ///< its low-passes'
            int                                     factor;      ///< the factor they run at
            S                                       pitch;       ///< the note sounding, MIDI
            S                                       target;      ///< the note it slides to
            S                                       pending;     ///< the note the next trigger plays
            S                                       glide;       ///< in `float`, the pitch less its note
            S                                       glide_to;    ///< and the note it was taken from
            S                                       prev_gate;   ///< the gate's last frame
            S                                       note_accent; ///< the note's accent, 0 to 1
            S                                       meg;         ///< the main envelope
            S                                       vca;         ///< the VCA's envelope
            S                                       c13;         ///< the accent capacitor's charge
            S                                       phase;       ///< the oscillator's, 0 to 1
            S                                       round_lp;    ///< its rounding low-pass
            S                                       pre_lp;      ///< the input coupling's low-pass
            S                                       post_lp;     ///< the output coupling's
            bool                                    gate;        ///< held
            bool                                    meg_rising;  ///< the main envelope rises
            bool                                    vca_rising;  ///< the VCA's rises
        };

        /// A voice of `design`.
        explicit tb303(const design_type& design) noexcept
        : m_design(design) {}

        /// The voice of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<tb303, catenae::status> make(const tb303_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return tb303(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: its numbers ramped to, the rest at once.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest: silent, the gate low, the pitch and the next note A1 (45).
        void reset(state& st) const noexcept {
            st         = state{};
            st.pitch   = S(45);
            st.target  = S(45);
            st.pending = S(45);
            st.factor  = m_design.oversampler.factor();
            diode_core<S>::reset(st.filter);
            st.ramp.snap(m_design.numbers);
        }

        /// tap.303~'s `clear`: silent and every circuit at rest, the pitch at its target; the
        /// numbers, the next note and the gate signal's last frame are kept.
        void silence(state& st) const noexcept {
            st.gate        = false;
            st.meg         = S(0);
            st.vca         = S(0);
            st.meg_rising  = false;
            st.vca_rising  = false;
            st.note_accent = S(0);
            st.c13         = S(0);
            st.pitch       = st.target;
            st.phase       = S(0);
            st.round_lp    = S(0);
            st.os          = {};
            diode_core<S>::reset(st.filter);
            st.pre_lp  = S(0);
            st.post_lp = S(0);
        }

        /// A trigger: where the gate is low, the pitch jumps to `note` and both envelopes fire at
        /// `accent`, 0 to 1; where it is held, a slide to `note`.
        static void note_on(state& st, S note, S accent) noexcept {
            st.target = note;
            if (!st.gate) {
                st.pitch       = note;
                st.note_accent = std::clamp(accent, S(0), S(1));
                st.meg_rising  = true;
                st.vca_rising  = true;
                st.gate        = true;
            }
        }

        /// The gate falls.
        static void note_off(state& st) noexcept {
            st.gate = false;
        }

        /// A message, before the next frame, as tap.303~ applies it.
        void event(state& st, const tb303_event& e) const noexcept {
            switch (e.kind) {
            case tb303_event::note:
                st.pending = static_cast<S>(e.value);
                if (e.slide && st.gate) {
                    st.target = st.pending;
                }
                else {
                    note_off(st);
                    note_on(st, st.pending, static_cast<S>(std::clamp(e.accent, 0.0, 1.0)));
                }
                break;
            case tb303_event::bang:
                note_off(st);
                note_on(st, st.pending, S(0));
                break;
            case tb303_event::pitch:
                st.pending = static_cast<S>(e.value);
                if (st.gate) {
                    st.target = st.pending;
                }
                break;
            case tb303_event::release:
                note_off(st);
                break;
            case tb303_event::clear:
                silence(st);
                break;
            }
        }

        /// The filter's low-passes' delay at low frequencies, in frames.
        catenae::stage_latency latency() const noexcept {
            const int f = m_design.oversampler.factor();
            if (f == 1) {
                return {0.0f, 0.0f};
            }
            const auto one = m_design.oversampler.filter().latency();
            return {2.0f * one.nominal / static_cast<float>(f), 2.0f * one.deviation / static_cast<float>(f)};
        }

        /// The frames after the gate falls until the VCA's envelope, and in warm mode the output
        /// high-pass, reach their last bit: the filter sounds through the VCA alone. A ramp
        /// running toward a longer attack can lengthen it.
        std::size_t tail_frames() const noexcept {
            return frames_to(S(1e-15));
        }

        /// The same to a millionth.
        std::size_t practical_tail_frames() const noexcept {
            return frames_to(S(1e-6));
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The pitch and gate `in` into the voice `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size() / 2, out.size());
            if (st.factor != m_design.oversampler.factor()) {
                st.os = {};
                diode_core<S>::reset(st.filter);
                st.factor = m_design.oversampler.factor();
            }
            st.ramp.follow(m_design.numbers, m_design.ramp_frames);
            for (std::size_t n = 0; n < frames; ++n) {
                const S p = in[2 * n];
                const S g = in[2 * n + 1];
                if (st.prev_gate < gate_threshold && g >= gate_threshold) {
                    st.pending = p;
                    note_on(st, st.pending, std::clamp(g - S(1), S(0), S(1)));
                }
                else if (st.prev_gate >= gate_threshold && g < gate_threshold) {
                    note_off(st);
                }
                st.prev_gate = g;
                if (st.gate) {
                    st.target = p;
                }
                out[n] = frame(st);
            }
            return frames;
        }

      private:
        using nb = design_type;

        static constexpr bool k_float = sizeof(S) < sizeof(double);

        static S zeroed(S x) noexcept {
            return x < S(1e-15) ? S(0) : x;
        }

        // A rise toward 1 to its knee, then a decay toward 0.
        static void step_env(S& e, bool& rising, S attack, S decay) noexcept {
            if (rising) {
                e += (S(1) - e) * attack;
                if (e >= S(0.999)) {
                    e      = S(1);
                    rising = false;
                }
            }
            else {
                e *= decay;
                e = zeroed(e);
            }
        }

        static S coupled(S& lp, S a, S x) noexcept {
            lp += (x - lp) * a;
            lp = (std::abs(lp) < S(1e-15)) ? S(0) : lp;
            return x - lp;
        }

        static S poly_blep(S t, S dt) noexcept {
            if (t < dt) {
                t /= dt;
                return t + t - t * t - S(1);
            }
            if (t > S(1) - dt) {
                t = (t - S(1)) / dt;
                return t * t + t + t + S(1);
            }
            return S(0);
        }

        // The polyBLEP saw at `hz`, bent and rounded by the unit's imperfection.
        S oscillator(state& st, S hz) const noexcept {
            const auto& v     = st.ramp.current;
            const S     imp   = v[nb::imperfect];
            const S     cents = imp * m_design.tol_cents;
            const S     f_eff = std::clamp(hz, S(0.01), S(20000)) * std::exp2(cents / S(1200));
            const S     dt    = std::clamp(f_eff / m_design.rate, S(-0.49), S(0.49));
            const S     adt   = std::max(std::abs(dt), S(1.0e-8));
            const S     bend  = S(0.35) * imp * m_design.tol_curve;
            st.phase          = st.phase + dt - std::floor(st.phase + dt);
            const S p         = st.phase;
            S       y         = S(2) * (p + bend * p * (S(1) - p)) - S(1) - poly_blep(p, adt);
            if (imp > S(0)) {
                st.round_lp += v[nb::round_a] * (y - st.round_lp);
                y = st.round_lp;
            }
            else {
                st.round_lp = y;
            }
            return y;
        }

        S frame(state& st) const noexcept {
            constexpr S k_square_gain = S(69.98419960022734);
            constexpr S k_square_bias = S(4.37);

            st.ramp.tick();
            const auto& v = st.ramp.current;

            if constexpr (k_float) {
                // In `float` the step falls below the pitch's last bit half a cent short, so the
                // distance to the note is held and decays, to nothing; it is taken again where
                // the note or the pitch was moved from outside.
                if (st.target != st.glide_to || st.pitch != st.glide_to + st.glide) {
                    st.glide    = st.pitch - st.target;
                    st.glide_to = st.target;
                }
                st.glide *= S(1) - v[nb::slide_coef];
                st.pitch = st.target + st.glide;
            }
            else {
                st.pitch += (st.target - st.pitch) * v[nb::slide_coef];
            }
            const S note = st.pitch + v[nb::tune] * S(0.01);
            const S hz   = S(440) * std::exp2((note - S(69)) / S(12));

            step_env(st.meg, st.meg_rising, m_design.meg_attack,
                     (st.note_accent > S(0)) ? v[nb::meg_accent_decay] : v[nb::meg_decay]);
            step_env(st.vca, st.vca_rising, v[nb::vca_attack], st.gate ? m_design.vca_decay : m_design.vca_release);

            const S acc_amt = v[nb::accent] * st.note_accent;
            const S drive   = acc_amt * st.meg;
            if (drive > st.c13) {
                st.c13 += (drive - st.c13) * m_design.c13_charge;
            }
            st.c13 -= st.c13 * m_design.c13_drain;
            st.c13 = zeroed(st.c13);

            const S acc_oct = S(2) * v[nb::res_mix] * (S(0.4) * std::max(drive - st.c13, S(0)) + st.c13);
            const S fc_eff  = v[nb::cutoff_hz] * std::exp2(v[nb::scaler] * (st.meg - v[nb::offset]) + acc_oct);

            const S saw = oscillator(st, hz);
            const S mix = v[nb::blend];
            S       osc = saw;
            if (mix > S(0)) {
                const S shifted = (saw < S(0)) ? saw + S(1) : saw - S(1);
                const S square  = -std::tanh(k_square_gain * shifted + k_square_bias);
                osc             = saw + mix * (square - saw);
            }

            const diode_core<S> core{diode_core<S>::stage_gain(std::clamp(fc_eff, S(10), S(20000)), m_design.fs_os),
                                     v[nb::k], m_design.gh, v[nb::in_gain], m_design.solver};
            const S             x = coupled(st.pre_lp, m_design.pre_a, osc);
            const S filtered      = m_design.oversampler.run(st.os, x, [&](S u) { return core.run(st.filter, u); });
            const S boost         = S(1) + v[nb::accent] * st.note_accent;

            if (m_design.vca == tb303_vca::warm) {
                const S u = filtered * st.vca * boost;
                S       s;
                if constexpr (k_float) {
                    // The same curve as tanh(x + b) - tanh(b) = tanh(x) sech^2(b) / (1 + tanh(x)
                    // tanh(b)): no difference of two near numbers, and exactly 0 at rest, where
                    // a `tanh(0.3f)` the compiler folds can stand a bit from the one a frame runs.
                    const S th = std::tanh(S(2) * u);
                    s          = th / (S(2) * (S(1) + th * m_design.vca_bias_tanh));
                }
                else {
                    const S off  = std::tanh(S(0.3));
                    const S norm = S(1) / (S(2) * (S(1) - off * off));
                    s            = (std::tanh(S(2) * u + S(0.3)) - off) * norm;
                }
                return coupled(st.post_lp, m_design.post_a, s) * v[nb::out_gain];
            }
            const S shaped = coupled(st.post_lp, m_design.post_a, filtered);
            return shaped * st.vca * boost * v[nb::out_gain];
        }

        // A gate that falls while the VCA's envelope rises leaves it rising to its knee first.
        std::size_t frames_to(S floor) const noexcept {
            const double attack  = static_cast<double>(m_design.numbers[nb::vca_attack]);
            const double release = static_cast<double>(m_design.vca_release);
            double       frames  = std::ceil(std::log(0.001) / std::log(1.0 - attack));
            frames += std::ceil(std::log(static_cast<double>(floor)) / std::log(release));
            if (m_design.vca == tb303_vca::warm) {
                const double keep = 1.0 - static_cast<double>(m_design.post_a);
                frames += std::ceil(std::log(static_cast<double>(floor)) / std::log(keep));
            }
            return static_cast<std::size_t>(frames) + 1;
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<tb303_design<S>, catenae::status> tb303_design<S>::make(const tb303_spec& spec,
                                                                              double            rate) noexcept {
        const double numbers[] = {spec.gain,     spec.tuning, spec.cutoff,    spec.resonance, spec.envmod,
                                  spec.decay,    spec.accent, spec.waveform,  spec.slide,     spec.attack,
                                  spec.accdecay, spec.drive,  spec.tolerance, spec.smooth,    rate};
        for (const double x : numbers) {
            if (!std::isfinite(x)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double k_pi     = 3.14159265358979323846;
        const double     sr       = rate;
        const auto       one_pole = [sr](double ms) { return 1.0 - std::exp(-1000.0 / (std::max(0.01, ms) * sr)); };
        const auto       attack   = [sr](double ms) { return 1.0 - std::exp(-3000.0 / (std::max(0.01, ms) * sr)); };
        const auto       decay    = [sr](double ms) { return std::exp(-1000.0 / (std::max(0.01, ms) * sr)); };
        // A unit's draw in [-1, 1]: xorshift64* on the seed and a salt, TapTools'.
        const auto draw = [&spec](std::uint32_t salt) {
            std::uint64_t x = (static_cast<std::uint64_t>(spec.seed) << 32U) ^ (0x9e3779b97f4a7c15ULL * (salt + 1U));
            x ^= x >> 12U;
            x ^= x << 25U;
            x ^= x >> 27U;
            x *= 0x2545f4914f6cdd1dULL;
            return 2.0 * (static_cast<double>(x >> 11U) / 9007199254740992.0) - 1.0;
        };

        const double t           = std::clamp(spec.tolerance, 0.0, 1.0);
        const double unit_tune   = 8.0 * t * draw(0);
        const double unit_cutoff = std::exp2(0.12 * t * draw(1));
        const double unit_env    = 1.0 + 0.10 * t * draw(2);
        const double unit_vca    = 1.0 + 0.10 * t * draw(3);
        const double unit_slide  = 1.0 + 0.15 * t * draw(4);
        const double unit_c13    = 1.0 + 0.15 * t * draw(5);
        const double unit_attack = 1.0 + 0.20 * t * draw(6);

        const double cutoff = std::clamp(spec.cutoff, 100.0, 5000.0) * unit_cutoff;
        const double e      = std::clamp(spec.envmod, 0.0, 1.0);
        const double c      = std::clamp(std::log(cutoff / 3.138152786059267e+02) * 0.4921045673846009, 0.0, 1.0);
        const double res    = std::clamp(spec.resonance, 0.0, 1.5);
        const double imp    = 0.6 * t;

        tb303_design d{};
        d.numbers[tune]             = static_cast<S>(std::clamp(spec.tuning, -1200.0, 1200.0) + unit_tune);
        d.numbers[cutoff_hz]        = static_cast<S>(cutoff);
        d.numbers[scaler]           = static_cast<S>((1.0 - c) * (3.773996325111173 * e + 0.736965594166206)
                                                     + c * (4.194548788411135 * e + 0.864344900642434));
        d.numbers[offset]           = static_cast<S>(0.048292930943553 * c + 0.294391201442418);
        d.numbers[res_mix]          = static_cast<S>(0.3 + 0.7 * std::min(res, 1.0));
        d.numbers[accent]           = static_cast<S>(std::clamp(spec.accent, 0.0, 1.0));
        d.numbers[blend]            = static_cast<S>(std::clamp(spec.waveform, 0.0, 1.0));
        d.numbers[k]                = S(17) * static_cast<S>(res);
        d.numbers[in_gain]          = static_cast<S>(std::pow(10.0, std::clamp(spec.drive, -24.0, 24.0) * 0.05));
        d.numbers[out_gain]         = static_cast<S>(std::pow(10.0, spec.gain * 0.05));
        d.numbers[meg_decay]        = static_cast<S>(decay(std::clamp(spec.decay, 200.0, 2000.0) * unit_env));
        d.numbers[meg_accent_decay] = static_cast<S>(decay(std::clamp(spec.accdecay, 50.0, 2000.0) * unit_env));
        d.numbers[vca_attack]       = static_cast<S>(attack(std::clamp(spec.attack, 0.3, 30.0) * unit_attack));
        d.numbers[slide_coef]       = static_cast<S>(one_pole(std::clamp(spec.slide, 10.0, 500.0) * unit_slide));
        d.numbers[imperfect]        = static_cast<S>(imp);
        d.numbers[round_a] =
            static_cast<S>(1.0 - std::exp(-2.0 * k_pi * std::min(22000.0 - 14000.0 * imp, 0.45 * sr) / sr));

        d.oversampler = oversampling<S>::make(spec.oversample);
        d.rate        = static_cast<S>(sr);
        d.fs_os       = static_cast<S>(sr * d.oversampler.factor());
        d.gh          = diode_core<S>::high_pass_gain(S(150), d.fs_os);
        d.meg_attack  = static_cast<S>(attack(3.0));
        d.vca_decay   = static_cast<S>(decay(1230.0 * unit_vca));
        d.vca_release = static_cast<S>(decay(2.0));
        d.c13_charge  = static_cast<S>(one_pole(47.0 * unit_c13));
        d.c13_drain   = static_cast<S>(one_pole(150.0 * unit_c13));
        d.pre_a       = static_cast<S>(1.0 - std::exp(-2.0 * k_pi * 44.486 / sr));
        d.post_a      = static_cast<S>(1.0 - std::exp(-2.0 * k_pi * 24.167 / sr));

        // The oscillator's parts, TapTools' vco.h, its seed 0 taken as 1.
        std::uint32_t r    = (spec.seed == 0 ? 1U : spec.seed) * 2654435761U + 12345U;
        const auto    next = [&r]() {
            r = r * 1664525U + 1013904223U;
            return (r / 2147483648.0) - 1.0;
        };
        next(); // the pulse width's
        next(); // the triangle's
        d.tol_cents = static_cast<S>(next() * 2.0);
        d.tol_curve = static_cast<S>(0.8 + 0.2 * next());

        d.vca_bias_tanh = static_cast<S>(std::tanh(0.3));
        d.vca           = spec.vca == tb303_vca::warm ? tb303_vca::warm : tb303_vca::clean;
        d.solver        = spec.solver == diode_solver::exact ? diode_solver::exact : diode_solver::fast;
        d.ramp_frames   = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        return d;
    }


    /// tap.303~ as a host holds it: its attributes, its messages in their order, and its two
    /// signals or none.
    ///
    /// | Contract |                                                                                   |
    /// |----------|-----------------------------------------------------------------------------------|
    /// | Threads  | `prepare()` with the audio stopped; `set()` and the messages on one control         |
    /// |          | thread; `process()` on one audio thread                                             |
    /// | Messages | applied before the next block in the order sent; past 16 between two blocks, the    |
    /// |          | oldest are lost                                                                     |
    /// | Refused  | a spec number not finite, `invalid_argument`; a rate not above 0, `out_of_range`     |
    template <typename S>
    class tb303_voice {
      public:
        using stage_type  = tb303<S>;        ///< what runs
        using spec_type   = tb303_spec;      ///< what the host sets
        using design_type = tb303_design<S>; ///< what the stage runs
        using value_type  = S;               ///< a sample
        using status      = catenae::status; ///< why a spec was refused

        static constexpr std::size_t queue = 16; ///< messages held between two blocks

        /// What crosses from the control thread: a design and the messages, numbered.
        struct setting {
            design_type                    design; ///< the voice's numbers
            std::array<tb303_event, queue> events; ///< the latest, by number modulo `queue`
            std::uint32_t                  sent;   ///< messages sent
        };

        /// Not prepared: `process()` writes silence until `prepare()`.
        tb303_voice() noexcept = default;

        tb303_voice(const tb303_voice&)            = delete;
        tb303_voice& operator=(const tb303_voice&) = delete;

        /// The rate and the first spec, at rest; the spec, or why it was refused, in which case
        /// the voice is not prepared. With the audio stopped.
        catenae::expected<spec_type, status> prepare(double rate, const spec_type& first = {}) noexcept {
            m_engine.reset();
            m_box.reset();
            const auto design = design_type::make(first, rate);
            if (!design) {
                return catenae::unexpected<status>(design.error());
            }
            m_engine.emplace(*design);
            m_rate   = rate;
            m_spec   = first;
            m_design = *design;
            m_events = {};
            m_sent   = 0;
            return first;
        }

        /// A new spec, from the next block; the spec, or why it was refused, in which case
        /// nothing changes. On the control thread, after `prepare()`.
        catenae::expected<spec_type, status> set(const spec_type& next) noexcept {
            if (!m_engine) {
                return catenae::unexpected<status>(status::unsupported);
            }
            const auto design = design_type::make(next, m_rate);
            if (!design) {
                return catenae::unexpected<status>(design.error());
            }
            m_spec   = next;
            m_design = *design;
            post();
            return next;
        }

        /// The spec last set.
        const spec_type& spec() const noexcept {
            return m_spec;
        }

        /// The rate `prepare()` was given.
        double sample_rate() const noexcept {
            return m_rate;
        }

        /// `note <pitch> [accent] [slide]`: play `pitch`, accented 0 to 1, or slide there where
        /// `slide` and a note is held. On the control thread.
        void note(double pitch, double accent = 0.0, bool slide = false) noexcept {
            send({tb303_event::note, pitch, accent, slide});
        }

        /// `bang`: the last note again, plain.
        void bang() noexcept {
            send({tb303_event::bang, 0.0, 0.0, false});
        }

        /// A pitch alone: the next note's, and a slide there where a note is held.
        void pitch(double note) noexcept {
            send({tb303_event::pitch, note, 0.0, false});
        }

        /// `release`: the gate falls.
        void release() noexcept {
            send({tb303_event::release, 0.0, 0.0, false});
        }

        /// `clear`: silent, every circuit at rest.
        void clear() noexcept {
            send({tb303_event::clear, 0.0, 0.0, false});
        }

        /// The pitch and gate `in`, interleaved, into the voice `out`; the frames written. Silence
        /// before `prepare()`. On the audio thread.
        std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
            const std::size_t frames = std::min(in.size() / 2, out.size());
            if (!m_engine) {
                std::fill(out.data(), out.data() + frames, value_type(0));
                return frames;
            }
            take();
            return m_engine->run(in.first(frames * 2), out.first(frames));
        }

        /// The voice into `out` with neither signal: the messages alone play it. On the audio
        /// thread.
        std::size_t process(catenae::span<value_type> out) noexcept {
            if (!m_engine) {
                std::fill(out.data(), out.data() + out.size(), value_type(0));
                return out.size();
            }
            take();
            static constexpr std::size_t        k_chunk = 64;
            std::array<value_type, k_chunk * 2> in{};
            std::size_t                         at = 0;
            while (at < out.size()) {
                const std::size_t n = std::min(k_chunk, out.size() - at);
                for (std::size_t i = 0; i < n; ++i) {
                    in[2 * i]     = m_engine->st.pending;
                    in[2 * i + 1] = value_type(0);
                }
                m_engine->run(catenae::span<const value_type>(in.data(), n * 2), out.subspan(at, n));
                at += n;
            }
            return out.size();
        }

      private:
        struct engine {
            explicit engine(const design_type& design) noexcept
            : stage(design) {
                stage.reset(st);
            }

            void apply(const setting& s) noexcept {
                stage.set_design(s.design);
                const std::uint32_t behind = s.sent - seen;
                const std::uint32_t from   = behind > queue ? s.sent - static_cast<std::uint32_t>(queue) : seen;
                for (std::uint32_t i = from; i != s.sent; ++i) {
                    stage.event(st, s.events[i % queue]);
                }
                seen = s.sent;
            }

            std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
                catenae::no_workspace none{};
                return stage.run(st, none, in, out);
            }

            stage_type                 stage;
            typename stage_type::state st{};
            std::uint32_t              seen = 0;
        };

        void send(const tb303_event& e) noexcept {
            if (!m_engine) {
                return;
            }
            m_events[m_sent % queue] = e;
            ++m_sent;
            post();
        }

        void post() noexcept {
            m_box.post(setting{m_design, m_events, m_sent});
        }

        void take() noexcept {
            m_box.take([this](const setting& s) { m_engine->apply(s); });
        }

        std::optional<engine>          m_engine;
        catenae::mailbox<setting>      m_box;
        spec_type                      m_spec{};
        design_type                    m_design{};
        std::array<tb303_event, queue> m_events{};
        std::uint32_t                  m_sent = 0;
        double                         m_rate = 0.0;
    };

} // namespace cattools


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tb303<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TB303_H
