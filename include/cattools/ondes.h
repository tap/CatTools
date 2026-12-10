/// @file ondes.h
/// @brief `cattools::ondes_stage`: tap.ondes~, the Ondes Martenot's voice, a stage.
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
/// The ribbon is the input's first channel, in semitones above A1, as tap.ondes~'s left inlet is: a
/// control at signal rate is one more channel until catenae's control port is built, and a host
/// with no ribbon signal gives its attribute as that channel, which TapTools does not ramp. The key
/// is the input's second channel where `Signal` is set, read every frame, as the right inlet is;
/// otherwise it is the design's, ramped over the smoothing time as `touche.h`'s is. The drive and
/// the level ramp too, each on its own, as TapTools' do. A change of the depth, the detector's
/// time, the key's place, the polarity or the power stage applies from the next call; a change of
/// the factor starts every filter and the detector from rest, as TapTools' does. In `double` every
/// expression is TapTools', the decimator catenae's `butterworth`, which gives TapTools' numbers
/// here; in `float` the voice runs in `float` over the curves and the key's table rounded to
/// `float`. A frame calls `exp2` where the ribbon moved, and `cos` and `sqrt` at each step of the
/// factor.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 1>` in, the ribbon, or `port<S, 2>`, the ribbon and the key, where `Signal`; |
/// |            | `port<S, 1>` out                                                                     |
/// | Spec       | key 0 to 1; depth 0 to 1; detector 0.005 to 20 ms; drive 0 to 8; the key's place;     |
/// |            | polarity; the power stage; level; factor 1, 2, 4 or 8; smoothing ms                   |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | not exact: a source, whose decimator delays it                                        |
/// | Tail       | endless: the oscillators run while the key is down (`endless_tail`)                   |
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
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"
#include "cattools/touche.h"
#include "cattools/triode.h"

namespace cattools {

    /// Where the intensity key sits.
    enum class ondes_key_place : int {
        after,  ///< after the triodes: the pressure changes the level, not the dirt
        before, ///< before them: soft is clean, hard is loud and dirty
    };


    /// tap.ondes~'s attributes, in its units, at its defaults.
    struct ondes_spec {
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
        : ondes_design(*make(ondes_spec{}, 48000.0)) {}

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite and
        /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
        static catenae::expected<ondes_design, catenae::status> make(const ondes_spec& spec, double rate) noexcept;

      private:
        explicit ondes_design(decimator d) noexcept
        : down(d) {}
    };


    /// tap.ondes~: the ribbon in, and the key where `Signal` is set; the voice out.
    template <typename S, bool Signal = false>
    class ondes_stage : public catenae::one_to_one {
        static constexpr std::size_t in_width = Signal ? 2 : 1;

      public:
        using input_port                        = catenae::port<S, in_width>; ///< the ribbon, then the key
        using output_port                       = catenae::port<S, 1>;        ///< the voice
        using workspace                         = catenae::no_workspace;      ///< nothing
        using sample_type                       = S;                          ///< its type
        using design_type                       = ondes_design<S>;            ///< what it runs
        using spec_type                         = ondes_spec;                 ///< what a design is made from
        static constexpr bool is_in_place       = !Signal;
        static constexpr bool has_exact_latency = false; ///< a source behind a decimator

        /// The stage's memory.
        struct state {
            coefficient_ramp<S, 1>                     key;    ///< the key's position
            coefficient_ramp<S, 1>                     drive;  ///< the drive
            coefficient_ramp<S, 1>                     level;  ///< the level
            S                                          semis;  ///< the ribbon the frequency is for
            S                                          hz;     ///< its frequency
            S                                          phase;  ///< the envelope's, 0 to 1
            S                                          env;    ///< the detector's
            std::array<triode_channel<S>, 3>           tube;   ///< the three triodes' filters
            typename ondes_design<S>::decimator::state down;   ///< the decimator's
            S                                          dc_x1;  ///< the DC blocker's input
            S                                          dc_y1;  ///< and output
            int                                        factor; ///< the factor it runs at
        };

        /// A voice of `design`.
        explicit ondes_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The voice of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<ondes_stage, catenae::status> make(const ondes_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return ondes_stage(*design);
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

        /// At rest: the detector discharged, every filter empty, at the design's key, drive and
        /// level.
        void reset(state& st) const noexcept {
            st = state{};
            st.key.snap({m_design.key});
            st.drive.snap({m_design.drive});
            st.level.snap({m_design.level});
            st.semis  = S(-1);
            st.factor = m_design.factor;
            st.down   = {}; // a Butterworth rests at zero
        }

        /// The decimator's delay at low frequencies, in frames.
        catenae::stage_latency latency() const noexcept {
            if (m_design.factor == 1) {
                return {0.0f, 0.0f};
            }
            const auto one = m_design.down.latency();
            const auto f   = static_cast<float>(m_design.factor);
            return {one.nominal / f, one.deviation / f};
        }

        /// Endless: a source.
        static constexpr std::size_t tail_frames() noexcept {
            return endless_tail;
        }

        /// Endless: a source.
        static constexpr std::size_t practical_tail_frames() noexcept {
            return endless_tail;
        }

        /// None stated.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The voice for the ribbon (and the key) in `in`, into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const design_type& d      = m_design;
            const std::size_t  frames = std::min(in.size() / in_width, out.size());
            if (st.factor != d.factor) {
                reset_filters(st);
            }
            st.key.follow({d.key}, d.ramp_frames);
            st.drive.follow({d.drive}, d.ramp_frames);
            st.level.follow({d.level}, d.ramp_frames);
            const S    nominal[3] = {S(0.9), S(0.6), S(0.5)};
            const bool before     = d.key_place == ondes_key_place::before;
            for (std::size_t n = 0; n < frames; ++n) {
                // The ribbon: semitones above A1 to Hz, where it moved.
                const S semis = std::clamp(in[n * in_width], S(0), S(72));
                if (semis != st.semis) {
                    st.semis = semis;
                    st.hz    = std::clamp(S(55) * std::exp2(semis / S(12)), S(20), S(4000));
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
                const S ramped   = d.key_curve->at(st.key.current[0]);
                const S key_gain = Signal ? d.key_curve->at(std::clamp(in[n * in_width + 1], S(0), S(1))) : ramped;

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
            return frames;
        }

      private:
        static constexpr S pi = S(3.14159265358979323846);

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
            const S e = std::sqrt(std::max(S(0), S(1) + dep * dep + S(2) * dep * std::cos(S(2) * pi * st.phase)));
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
    catenae::expected<ondes_design<S>, catenae::status> ondes_design<S>::make(const ondes_spec& spec,
                                                                              double            rate) noexcept {
        if (!(std::isfinite(spec.key) && std::isfinite(spec.depth) && std::isfinite(spec.detect)
              && std::isfinite(spec.drive) && std::isfinite(spec.level) && std::isfinite(spec.smooth)
              && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr double pi_d   = 3.14159265358979323846;
        const int        v      = std::clamp(spec.oversample, 1, 8);
        const int        factor = v >= 8 ? 8 : v >= 4 ? 4 : v >= 2 ? 2 : 1;
        const double     osr    = rate * factor;
        const auto       lp     = catenae::butterworth_design<S, 8>::make(0.45 / static_cast<double>(factor));

        ondes_design d{decimator(*lp)};
        d.key_curve   = &touche_curve<S>::of(touche_mode::displacement);
        d.demod       = &triode_curve<S>::of(triode_tube::t6c5, triode_point::demodulator);
        d.preamp      = &triode_curve<S>::of(triode_tube::t6c5, triode_point::preamplifier);
        d.power_curve = &triode_curve<S>::of(triode_tube::t2a3, triode_point::power);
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
    using ondes = host<ondes_stage<S, Signal>>;

} // namespace cattools


namespace catenae {

    template <typename S, bool Signal>
    struct is_stage<cattools::ondes_stage<S, Signal>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_ONDES_H
