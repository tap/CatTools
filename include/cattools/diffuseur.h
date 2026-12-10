/// @file diffuseur.h
/// @brief `cattools::metallique_stage` and `cattools::palme_stage`: the Ondes Martenot's resonating
/// diffuseurs, tap.metallique~ and tap.palme~, stages.
///
/// tap.metallique~ and tap.palme~, carried from TapTools' `diffuseur.h` at a2b2260. The instrument
/// plays through a rack of loudspeakers, and two of them colour it with a body driven by the
/// signal: the métallique, a gong driven by a motor transducer, and the palme, an electromagnet
/// driving twelve strings on a soundboard (Najnudel, Hélie, Roze and Boutin, IEEE/ACM TASLP 28,
/// 2020; Wijnand, Boutin, Jossic and Maniguet, Forum Acusticum 2023). Each is driven, not struck:
/// the signal reaches a transducer first and its motion excites the body. The transducer is the
/// moving-iron principle, a gain, a squared term (the force follows the square of the gap's flux,
/// so a bias leaves its even harmonic, `asymmetry`), a bounded saturator, tanh(s v) / s, and a DC
/// blocker (pole 0.999, normalized to 1 at Nyquist); its coefficients are a knob, not a
/// measurement. The body follows, and the output is an equal-power balance of the input and the
/// body, exact at its ends, times a level.
///
/// The métallique's body is eight modes of a free circular plate at Rayleigh's ratios at
/// Poisson's 0.3 (Fletcher and Rossing, The Physics of Musical Instruments, 2nd ed.), 1, 1.730,
/// 2.328, 3.910, 4.110, 6.300, 6.710 and 7.340, the upper seven scattered by up to 4 cents by a hash
/// of their index, each a doublet split by 1.5 cents, weighted 0.30 down to 0.03 times
/// brightness^m and silent from 0.45 of the rate, each mode the constant-peak-gain two-pole
/// resonator (Steiglitz; Smith, Introduction to Digital Filters), its ring time T60 / ratio^tilt.
/// The palme's body is twelve strings, each a delay loop read by a 4-point Hermite interpolator
/// through a one-pole damping low-pass and a DC blocker, its gain set for the ring time with what
/// the two filters take at its fundamental, at most 0.9995, its ringing summed over 12^-1/2;
/// tuned chromatically up from the root or to its first twelve partials, each scattered by up to
/// the detune in cents by a hash of its index. Neither body is a measurement of Martenot's; both
/// are the general physics, as TapTools says.
///
/// The transducer's drive, asymmetry and saturation, the mix and the level each ramp on their own
/// over the smoothing time, as TapTools' do, so they are compared ramping; a change of the body
/// applies from the next call, its memory kept. The palme's loops are in its state, sized by the
/// type for rates up to `MaxRate` (192 kHz by default): 0.026 s of frames a string, 12 a channel,
/// and `make()` refuses a higher rate with `out_of_range`; at a rate each loop runs over the frames
/// TapTools buys at it, so a read position rounds as its does. In `double` every expression is
/// TapTools'; in `float` the same run in `float`, the designs made in `double`, and a string's read
/// position is its integer and fractional parts apart, where `float` holds the write position to
/// 5e-4 of a frame. A frame calls `tanh` once a channel where the saturation is above 0, and `cos`
/// and `sin` where the mix moves between its ends.
///
/// Neither body is sure to fall silent. TapTools flushes a resonator's or a loop's output to 0
/// below 1e-15 (as tap.comb~ does), and doing so at a zero crossing, the previous output kept, kicks
/// the resonator; its gain near its pole, about 1 / (1 - R), holds a cycle with no input, as TapTools'
/// own kernel does: at 0.3 s the métallique's cycle stands below 1e-12 five seconds on (the
/// battery's `TheFlushHoldsTheMetalliqueInACycleFarBelowItsFloor`), and the palme's loops more often
/// fall silent. So the tail is endless, and the practical tail, to 1e-6, is the one a host waits
/// for.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, Ch>` in and out, interleaved, in place                                       |
/// | Spec     | the métallique: pitch 20 Hz to 4 kHz, decay 0.01 to 60 s, tilt 0 to 3, brightness 0   |
/// |          | to 1; the palme: root 20 Hz to 4 kHz, tuning, decay, damping 200 Hz to 20 kHz, detune |
/// |          | 0 to 50 cents; both: drive, asymmetry 0 to 1, saturation, mix 0 to 100 %, level,      |
/// |          | smoothing ms                                                                          |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | not exact: a resonator has none to state                                              |
/// | Tail     | endless: the flush below 1e-15 keeps a resonator in a cycle (`endless_tail`);         |
/// |          | practical, the body's slowest decay to 1e-6 and the transducer's blocker's            |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, or the palme's above     |
/// |          | `MaxRate`, `out_of_range`                                                             |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_DIFFUSEUR_H
#define CATTOOLS_DIFFUSEUR_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

namespace cattools {

    /// The transducer's and the balance's attributes, which both diffuseurs share.
    struct diffuseur_cabinet_spec {
        double drive      = 1.0;   ///< linear, into the transducer
        double asymmetry  = 0.15;  ///< the moving-iron squared term, 0 to 1
        double saturation = 0.5;   ///< the bounding saturator's; 0 is a line
        double mix        = 100.0; ///< % of the body, equal-power
        double level      = 1.0;   ///< linear
        double smooth     = 20.0;  ///< ms a change of these takes
    };


    /// tap.metallique~'s attributes, at its defaults.
    struct metallique_spec : diffuseur_cabinet_spec {
        double pitch      = 180.0; ///< the (2,0) mode, Hz
        double decay      = 6.0;   ///< the fundamental's T60, s
        double tilt       = 1.0;   ///< the upper modes die this power of their ratio faster
        double brightness = 0.7;   ///< the upper modes' weight
    };


    /// How the palme's twelve strings are tuned: not published, so a choice.
    enum class palme_tuning : int {
        chromatic, ///< twelve semitones up from the root
        harmonic,  ///< the root's first twelve partials
    };


    /// tap.palme~'s attributes, at its defaults.
    struct palme_spec : diffuseur_cabinet_spec {
        double       root    = 110.0;                   ///< the lowest string, Hz
        palme_tuning tuning  = palme_tuning::chromatic; ///< the strings' layout
        double       decay   = 6.0;                     ///< the strings' T60, s
        double       damping = 4000.0;                  ///< the loops' low-pass corner, Hz
        double       detune  = 6.0;                     ///< each string's scatter, cents
    };


    /// The transducer's and the balance's numbers, and what the cabinet holds of them a frame.
    template <typename S>
    struct diffuseur_cabinet {
        /// The numbers that ramp.
        enum number : std::size_t { drive, asymmetry, saturation, mix, level, count };

        std::array<S, count> numbers;     ///< their goals
        std::uint32_t        ramp_frames; ///< frames a change takes

        /// Each number's ramp, each on its own as TapTools' are; the transducer's blocker; the
        /// balance's gains for the mix they were made at.
        struct state {
            std::array<coefficient_ramp<S, 1>, count> ramp; ///< each number's
            S                                         x1;   ///< the blocker's input
            S                                         y1;   ///< and output
            S                                         at;   ///< the mix the gains are for, or -1
            S                                         dry;  ///< cos of it
            S                                         wet;  ///< sin of it
        };

        /// The cabinet of `spec`; false where a number is not finite.
        static bool make(const diffuseur_cabinet_spec& spec, double rate, diffuseur_cabinet& c) noexcept;

        /// At its numbers, the blocker empty.
        void reset(state& st) const noexcept {
            st = state{};
            for (std::size_t i = 0; i < count; ++i) {
                st.ramp[i].snap({numbers[i]});
            }
            st.at = S(-1);
        }

        /// Each ramp toward its goal.
        void follow(state& st) const noexcept {
            for (std::size_t i = 0; i < count; ++i) {
                st.ramp[i].follow({numbers[i]}, ramp_frames);
            }
        }

        /// The transducer, its ramps ticked: the gain, the squared term, the saturator, the blocker.
        static S drive_stage(state& st, S x) noexcept {
            st.ramp[drive].tick();
            st.ramp[asymmetry].tick();
            st.ramp[saturation].tick();
            const S u   = st.ramp[drive].current[0] * x;
            const S a   = st.ramp[asymmetry].current[0];
            const S sat = st.ramp[saturation].current[0];
            const S v   = u + a * u * u; // (I0 + i)^2 leaves a squared term
            const S s   = sat > S(0) ? std::tanh(sat * v) / sat : v;
            const S dc  = S(0.9995) * (s - st.x1) + S(0.999) * st.y1;
            st.x1       = s;
            st.y1       = std::abs(dc) < S(1e-15) ? S(0) : dc;
            return st.y1;
        }

        /// The balance of `dry` and `wet` and the level, its ramps ticked; exact at its ends.
        static S blend(state& st, S dry, S wet) noexcept {
            st.ramp[mix].tick();
            st.ramp[level].tick();
            const S pct = st.ramp[mix].current[0];
            const S lin = st.ramp[level].current[0];
            if (pct >= S(100)) {
                return wet * lin;
            }
            if (pct <= S(0)) {
                return dry * lin;
            }
            if (pct != st.at) {
                const S theta = pct * S(0.01) * (S(3.14159265358979323846) * S(0.5));
                st.at         = pct;
                st.dry        = std::cos(theta);
                st.wet        = std::sin(theta);
            }
            return (st.dry * dry + st.wet * wet) * lin;
        }
    };


    namespace detail_diffuseur {

        constexpr double k_pi = 3.14159265358979323846;

        // A draw in [-1, 1) keyed by an index: xorshift64*, with no state.
        inline double index_unit(std::uint64_t index) noexcept {
            std::uint64_t s = (index + 1) * 0x9e3779b97f4a7c15ULL;
            s ^= s >> 12;
            s ^= s << 25;
            s ^= s >> 27;
            const double u = static_cast<double>((s * 0x2545f4914f6cdd1dULL) >> 11) / 9007199254740992.0;
            return 2.0 * u - 1.0;
        }

        template <typename S>
        S anti_denormal(S x) noexcept {
            return std::abs(x) < S(1e-15) ? S(0) : x;
        }

        // The frames a unit takes to reach `floor` under a decay of `r` a frame.
        inline double frames_to(double floor, double r) noexcept {
            return r > 0.0 && r < 1.0 ? std::ceil(std::log(floor) / std::log(r)) : 0.0;
        }

    } // namespace detail_diffuseur


    template <typename S>
    bool diffuseur_cabinet<S>::make(const diffuseur_cabinet_spec& spec, double rate, diffuseur_cabinet& c) noexcept {
        if (!(std::isfinite(spec.drive) && std::isfinite(spec.asymmetry) && std::isfinite(spec.saturation)
              && std::isfinite(spec.mix) && std::isfinite(spec.level) && std::isfinite(spec.smooth))) {
            return false;
        }
        c.numbers[drive]      = static_cast<S>(std::max(0.0, spec.drive));
        c.numbers[asymmetry]  = static_cast<S>(std::clamp(spec.asymmetry, 0.0, 1.0));
        c.numbers[saturation] = static_cast<S>(std::max(0.0, spec.saturation));
        c.numbers[mix]        = static_cast<S>(std::clamp(spec.mix, 0.0, 100.0));
        c.numbers[level]      = static_cast<S>(spec.level);
        c.ramp_frames         = ramp_frames_of(std::max(0.0, spec.smooth), rate);
        return true;
    }


    // ---- tap.metallique~ --------------------------------------------------------------------------

    /// The métallique's numbers at one rate, in S.
    template <typename S>
    struct metallique_design {
        static constexpr std::size_t modes = 8; ///< the plate's

        /// One resonator's numbers: H(z) = b0 (1 - z^-2) / (1 - a1 z^-1 - a2 z^-2).
        struct resonator {
            S b0; ///< (1 - R^2) / 2
            S a1; ///< 2 R cos w
            S a2; ///< -R^2
        };

        diffuseur_cabinet<S>             cabinet;    ///< the transducer and the balance
        std::array<resonator, 2 * modes> resonators; ///< each doublet's two halves
        std::array<S, modes>             weight;     ///< each doublet's half-weight, 0 past 0.45 of the rate
        std::size_t                      practical;  ///< frames to 1e-6

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite and
        /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
        static catenae::expected<metallique_design, catenae::status> make(const metallique_spec& spec,
                                                                          double                 rate) noexcept;
    };


    /// tap.metallique~ over `Ch` interleaved channels, each its own gong.
    template <typename S, std::size_t Ch>
    class metallique_stage : public catenae::one_to_one {
      public:
        using input_port                        = catenae::port<S, Ch>;  ///< the signal into the transducer
        using output_port                       = catenae::port<S, Ch>;  ///< the body against the input
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using design_type                       = metallique_design<S>;  ///< what it runs
        using spec_type                         = metallique_spec;       ///< what a design is made from
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< a resonator

        /// One resonator's memory.
        struct resonator_state {
            S x1, x2, y1, y2; ///< its last two inputs and outputs
        };

        /// One channel's memory.
        struct channel {
            typename diffuseur_cabinet<S>::state                cabinet; ///< the transducer's and balance's
            std::array<resonator_state, 2 * design_type::modes> r;       ///< the plate's
        };

        /// The stage's memory.
        struct state {
            std::array<channel, Ch> ch; ///< each channel's
        };

        /// A métallique of `design`.
        explicit metallique_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The métallique of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<metallique_stage, catenae::status> make(const metallique_spec& spec,
                                                                         double                 rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return metallique_stage(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: the transducer and the balance ramped to, the body at once.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest, at the design.
        void reset(state& st) const noexcept {
            st = state{};
            for (channel& c : st.ch) {
                m_design.cabinet.reset(c.cabinet);
            }
        }

        /// None to state.
        static constexpr catenae::stage_latency latency() noexcept {
            return {0.0f, 0.0f};
        }

        /// Endless: a cycle the flush keeps outlasts the input.
        static constexpr std::size_t tail_frames() noexcept {
            return endless_tail;
        }

        /// The slowest mode's decay to 1e-6, and the blocker's.
        std::size_t practical_tail_frames() const noexcept {
            return m_design.practical;
        }

        /// None.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The gong over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            for (channel& c : st.ch) {
                m_design.cabinet.follow(c.cabinet);
            }
            for (std::size_t n = 0; n < frames; ++n) {
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel& ch     = st.ch[c];
                    const S  x      = in[n * Ch + c];
                    const S  driven = diffuseur_cabinet<S>::drive_stage(ch.cabinet, x);
                    S        sum    = S(0);
                    for (std::size_t m = 0; m < design_type::modes; ++m) {
                        sum += m_design.weight[m]
                               * (resonate(m_design.resonators[2 * m], ch.r[2 * m], driven)
                                  + resonate(m_design.resonators[2 * m + 1], ch.r[2 * m + 1], driven));
                    }
                    out[n * Ch + c] = diffuseur_cabinet<S>::blend(ch.cabinet, x, sum);
                }
            }
            return frames;
        }

      private:
        static S resonate(const typename design_type::resonator& k, resonator_state& r, S x) noexcept {
            const S y = k.b0 * (x - r.x2) + k.a1 * r.y1 + k.a2 * r.y2;
            r.x2      = r.x1;
            r.x1      = x;
            r.y2      = r.y1;
            r.y1      = detail_diffuseur::anti_denormal(y);
            return r.y1;
        }

        design_type m_design;
    };


    template <typename S>
    catenae::expected<metallique_design<S>, catenae::status> metallique_design<S>::make(const metallique_spec& spec,
                                                                                        double rate) noexcept {
        using namespace detail_diffuseur;
        metallique_design d{};
        if (!(std::isfinite(spec.pitch) && std::isfinite(spec.decay) && std::isfinite(spec.tilt)
              && std::isfinite(spec.brightness) && std::isfinite(rate))
            || !diffuseur_cabinet<S>::make(spec, rate, d.cabinet)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        constexpr std::array<double, modes> ratio  = {{1.000, 1.730, 2.328, 3.910, 4.110, 6.300, 6.710, 7.340}};
        constexpr std::array<double, modes> level  = {{0.30, 0.22, 0.16, 0.12, 0.08, 0.05, 0.04, 0.03}};
        const double                        pitch  = std::clamp(spec.pitch, 20.0, 4000.0);
        const double                        t60    = std::clamp(spec.decay, 0.01, 60.0);
        const double                        tilt   = std::clamp(spec.tilt, 0.0, 3.0);
        const double                        bright = std::clamp(spec.brightness, 0.0, 1.0);

        const double split = std::exp2(1.5 / 2400.0); // half the doublet's split, up and down
        double       shine = 1.0;
        double       slow  = 0.0;
        for (std::size_t m = 0; m < modes; ++m) {
            const double r_m = ratio[m] * ((m > 0) ? std::exp2(4.0 * index_unit(m) / 1200.0) : 1.0);
            const double hz  = pitch * r_m;
            const double t   = std::max(t60 / std::pow(ratio[m], tilt), 0.01);
            for (int half = 0; half < 2; ++half) {
                const double f  = std::clamp(half == 0 ? hz * split : hz / split, 1.0, 0.49 * rate);
                const double w  = 2.0 * k_pi * f / rate;
                const double r  = std::min(std::pow(10.0, -3.0 / (std::max(t, 1e-4) * rate)), 0.99999);
                const double rr = r * r;
                d.resonators[2 * m + static_cast<std::size_t>(half)] = {
                    static_cast<S>(0.5 * (1.0 - rr)), static_cast<S>(2.0 * r * std::cos(w)), static_cast<S>(-rr)};
                if (hz < 0.45 * rate) {
                    slow = std::max(slow, r);
                }
            }
            d.weight[m] = static_cast<S>((hz < 0.45 * rate) ? 0.5 * level[m] * shine : 0.0);
            shine *= bright;
        }
        d.practical = static_cast<std::size_t>(frames_to(1e-6, slow) + frames_to(1e-6, 0.999)) + 2;
        return d;
    }


    // ---- tap.palme~ ------------------------------------------------------------------------------

    /// The palme's numbers at one rate, in S, for loops sized for rates up to `MaxRate`.
    template <typename S, std::size_t MaxRate = 192000>
    struct palme_design {
        static constexpr std::size_t strings = 12; ///< the peer-reviewed count

        /// Frames a string's loop holds: 0.026 s at `MaxRate`, as TapTools buys at its rate.
        static constexpr std::size_t capacity = (MaxRate * 26 + 999) / 1000;

        /// One string's numbers.
        /// The loop's length is `whole` + `delay` frames: in `double` `whole` is 0 and `delay` all
        /// of it, read as TapTools reads it; in `float` `whole` is its integer part and `delay` its
        /// fractional part, which `float` holds apart from a write position of a few thousand.
        struct string {
            S             delay; ///< the loop's length past `whole`, frames
            std::uint32_t whole; ///< its integer part in `float`; 0 in `double`
            S             lp_a;  ///< the damping one-pole's coefficient
            S             fb;    ///< the loop's gain
        };

        diffuseur_cabinet<S>        cabinet;   ///< the transducer and the balance
        std::array<string, strings> string_of; ///< each string's
        std::size_t                 loop;      ///< frames of each loop in use, TapTools' at the rate
        std::size_t                 practical; ///< frames to 1e-6

        /// The design of `spec` at `rate`, or `invalid_argument` where a number is not finite and
        /// `out_of_range` where the rate is not above 0 or its loops would be longer than
        /// `capacity` frames. Values are held to their ranges.
        static catenae::expected<palme_design, catenae::status> make(const palme_spec& spec, double rate) noexcept;
    };


    /// tap.palme~ over `Ch` interleaved channels, each its own soundboard, at rates up to `MaxRate`.
    template <typename S, std::size_t Ch, std::size_t MaxRate = 192000>
    class palme_stage : public catenae::one_to_one {
      public:
        using design_type = palme_design<S, MaxRate>; ///< what it runs

        /// Frames a string's loop holds.
        static constexpr std::size_t capacity = design_type::capacity;

        using input_port                        = catenae::port<S, Ch>;  ///< the signal into the electromagnet
        using output_port                       = catenae::port<S, Ch>;  ///< the strings against the input
        using workspace                         = catenae::no_workspace; ///< nothing
        using sample_type                       = S;                     ///< its type
        using spec_type                         = palme_spec;            ///< what a design is made from
        static constexpr bool is_in_place       = true;
        static constexpr bool has_exact_latency = false; ///< a resonator

        /// One string's memory.
        struct string_state {
            std::array<S, capacity> loop;  ///< the delay line
            std::size_t             write; ///< where the next frame goes
            S                       lp;    ///< the damping one-pole's
            S                       x1;    ///< the blocker's input
            S                       y1;    ///< and output
        };

        /// One channel's memory.
        struct channel {
            typename diffuseur_cabinet<S>::state           cabinet; ///< the transducer's and balance's
            std::array<string_state, design_type::strings> s;       ///< each string's
        };

        /// The stage's memory.
        struct state {
            std::array<channel, Ch> ch; ///< each channel's
        };

        /// A palme of `design`.
        explicit palme_stage(const design_type& design) noexcept
        : m_design(design) {}

        /// The palme of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<palme_stage, catenae::status> make(const palme_spec& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return palme_stage(*design);
        }

        /// The design it runs or ramps to.
        const design_type& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call: the transducer and the balance ramped to, the strings at once.
        void set_design(const design_type& design) noexcept {
            m_design = design;
        }

        /// At rest, at the design.
        void reset(state& st) const noexcept {
            for (channel& c : st.ch) {
                for (string_state& s : c.s) {
                    s.loop.fill(S(0));
                    s.write = 0;
                    s.lp    = S(0);
                    s.x1    = S(0);
                    s.y1    = S(0);
                }
                m_design.cabinet.reset(c.cabinet);
            }
        }

        /// None to state.
        static constexpr catenae::stage_latency latency() noexcept {
            return {0.0f, 0.0f};
        }

        /// Endless: a cycle the flush keeps outlasts the input.
        static constexpr std::size_t tail_frames() noexcept {
            return endless_tail;
        }

        /// The slowest string's decay to 1e-6, and the blocker's.
        std::size_t practical_tail_frames() const noexcept {
            return m_design.practical;
        }

        /// None.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The strings over `in` into `out`.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            for (channel& c : st.ch) {
                m_design.cabinet.follow(c.cabinet);
            }
            for (std::size_t n = 0; n < frames; ++n) {
                for (std::size_t c = 0; c < Ch; ++c) {
                    channel& ch     = st.ch[c];
                    const S  x      = in[n * Ch + c];
                    const S  driven = diffuseur_cabinet<S>::drive_stage(ch.cabinet, x);
                    S        sum    = S(0);
                    for (std::size_t i = 0; i < design_type::strings; ++i) {
                        sum += pluck(m_design.string_of[i], ch.s[i], driven, m_design.loop);
                    }
                    out[n * Ch + c] = diffuseur_cabinet<S>::blend(ch.cabinet, x, sum * S(0.28867513459481288));
                }
            }
            return frames;
        }

      private:
        static std::size_t wrap(long i, long length) noexcept {
            return static_cast<std::size_t>(((i % length) + length) % length);
        }

        // The four-point third-order Hermite read at `base + frac`, in a loop of `length` frames.
        static S hermite(const string_state& s, long base, S frac, long length) noexcept {
            const S xm1 = s.loop[wrap(base - 1, length)];
            const S x0  = s.loop[wrap(base, length)];
            const S x1  = s.loop[wrap(base + 1, length)];
            const S x2  = s.loop[wrap(base + 2, length)];
            const S c   = (x1 - xm1) * S(0.5);
            const S v   = x0 - x1;
            const S w   = c + v;
            const S a   = w + v + (x2 - x0) * S(0.5);
            const S b   = w + a;
            return (((a * frac - b) * frac + c) * frac + x0);
        }

        // One frame of a string: the read a loop back, the damping, the blocker, the loop's gain
        // and the drive written back; what it rings with. The loop is `length` frames of its
        // storage, TapTools' at the rate, so that in `double` the read position rounds as its does.
        static S pluck(const typename design_type::string& k, string_state& s, S x, std::size_t loop) noexcept {
            const long length = static_cast<long>(loop);
            S          delayed;
            if constexpr (std::is_same<S, double>::value) {
                const double pos  = static_cast<double>(s.write) - k.delay;
                const double fpos = std::floor(pos);
                delayed           = hermite(s, static_cast<long>(fpos), pos - fpos, length);
            }
            else {
                // The integer and fractional parts apart: `float` holds a write position of a few
                // thousand to 5e-4 of a frame.
                const long whole = static_cast<long>(s.write) - static_cast<long>(k.whole);
                delayed =
                    k.delay > S(0) ? hermite(s, whole - 1, S(1) - k.delay, length) : hermite(s, whole, S(0), length);
            }
            s.lp += k.lp_a * (delayed - s.lp);
            const S dc      = S(0.9995) * (s.lp - s.x1) + S(0.999) * s.y1;
            s.x1            = s.lp;
            s.y1            = detail_diffuseur::anti_denormal(dc);
            const S ring    = k.fb * s.y1;
            s.loop[s.write] = detail_diffuseur::anti_denormal(x + ring);
            s.write         = s.write + 1 >= loop ? 0 : s.write + 1;
            return ring;
        }

        design_type m_design;
    };


    template <typename S, std::size_t MaxRate>
    catenae::expected<palme_design<S, MaxRate>, catenae::status> palme_design<S, MaxRate>::make(const palme_spec& spec,
                                                                                                double rate) noexcept {
        using namespace detail_diffuseur;
        palme_design d{};
        if (!(std::isfinite(spec.root) && std::isfinite(spec.decay) && std::isfinite(spec.damping)
              && std::isfinite(spec.detune) && std::isfinite(rate))
            || !diffuseur_cabinet<S>::make(spec, rate, d.cabinet)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        // TapTools buys a loop of the longest string's period and a millisecond, at least 8 frames.
        const double bought = std::max(8.0, std::ceil((1.0 / 40.0 + 0.001) * rate));
        if (!(rate > 0.0) || bought > static_cast<double>(capacity)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        d.loop               = static_cast<std::size_t>(bought);
        const double root    = std::clamp(spec.root, 20.0, 4000.0);
        const double t60     = std::clamp(spec.decay, 0.01, 60.0);
        const double damp_hz = std::clamp(spec.damping, 200.0, 20000.0);
        const double detune  = std::clamp(spec.detune, 0.0, 50.0);
        const double r_dc    = 0.999;
        const double norm    = (1.0 + r_dc) * 0.5;

        double slowest = 0.0;
        double longest = 0.0;
        for (std::size_t i = 0; i < strings; ++i) {
            const double step  = spec.tuning == palme_tuning::harmonic ? static_cast<double>(i + 1)
                                                                       : std::exp2(static_cast<double>(i) / 12.0);
            const double drift = std::exp2(detune * index_unit(100 + i) / 1200.0);
            const double hz    = root * step * drift;

            const double f     = std::clamp(hz, 40.0, 0.49 * rate);
            const double delay = std::clamp(rate / f, 2.5, bought - 4.0);
            const double w     = 2.0 * k_pi * f / rate;
            const double lp_a  = 1.0 - std::exp(-2.0 * k_pi * damp_hz / rate);
            // What a trip round the loop loses to its two filters at the fundamental.
            const double p     = 1.0 - lp_a;
            const double lp_g  = lp_a / std::sqrt(std::max(1.0 - 2.0 * p * std::cos(w) + p * p, 1e-30));
            const double dcnum = 2.0 - 2.0 * std::cos(w);
            const double dcden = 1.0 - 2.0 * r_dc * std::cos(w) + r_dc * r_dc;
            const double dc_g  = norm * std::sqrt(dcnum / std::max(dcden, 1e-30));
            const double want  = std::pow(10.0, -3.0 * delay / (std::max(t60, 0.01) * rate));
            const double fb    = std::min(want / std::max(lp_g * dc_g, 1e-3), 0.9995);

            string& s = d.string_of[i];
            if constexpr (std::is_same<S, double>::value) {
                s.delay = delay;
                s.whole = 0;
            }
            else {
                s.delay = static_cast<S>(delay - std::floor(delay));
                s.whole = static_cast<std::uint32_t>(std::floor(delay));
            }
            s.lp_a = static_cast<S>(lp_a);
            s.fb   = static_cast<S>(fb);
            // A trip's gain is at most the loop's gain: the low-pass and the blocker pass no more
            // than 1. The decay a frame is that over the loop's length.
            const double per_frame = std::pow(fb, 1.0 / delay);
            if (per_frame > slowest) {
                slowest = per_frame;
                longest = delay;
            }
        }
        d.practical = static_cast<std::size_t>(frames_to(1e-6, slowest) + longest + frames_to(1e-6, 0.999)) + 2;
        return d;
    }


    /// tap.metallique~ as a host holds it.
    template <typename S, std::size_t Ch = 1>
    using metallique = host<metallique_stage<S, Ch>>;

    /// tap.palme~ as a host holds it.
    template <typename S, std::size_t Ch = 1, std::size_t MaxRate = 192000>
    using palme = host<palme_stage<S, Ch, MaxRate>>;

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_stage<cattools::metallique_stage<S, Ch>> : std::true_type {};

    template <typename S, std::size_t Ch, std::size_t MaxRate>
    struct is_stage<cattools::palme_stage<S, Ch, MaxRate>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_DIFFUSEUR_H
