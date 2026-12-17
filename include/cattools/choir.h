/// @file choir.h
/// @brief `cattools::choir_voice`: a small choir singing one vowel on one note, each singer a saw
/// through a parallel bank of five formants, each singer's pitch, vibrato and level wandering on
/// its own; a generator.
///
/// The source-filter voice of Klatt's parallel synthesizer (Klatt, "Software for a cascade/parallel
/// formant synthesizer", JASA 67(3), 1980): a glottal source, here catenae's band-limited saw
/// steepened by a one-pole at twice the note to the voice's fall of about 12 dB an octave, with a
/// breath of noise beside it, through five band-passes in parallel, each a state-variable filter
/// in its trapezoidal form (Zavalishin, "The Art of VA Filter Design", 2012; Simper, "Linear
/// trapezoidal integrated state variable filter", 2013) at unity gain at its centre, times the
/// formant's level. The formants are the singing tables of the Csound manual's Appendix D (soprano,
/// alto, countertenor, tenor and bass; a, e, i, o and u). A choir is several singers who do not
/// agree (Ternström, "Choir acoustics: an overview of scientific research published to date", Int.
/// J. Research in Choral Singing 1(1), 2003; Sundberg, "The Science of the Singing Voice", 1987):
/// each singer is drawn from the seed a pitch a few cents off the note (`scatter_cents`, its
/// standard deviation), formants a few percent off the table's (`formant_spread`), a vibrato rate
/// and depth of their own and a place across the stereo field; and, as they sing, a slow drift of
/// pitch (`drift_cents`), a vibrato whose rate and depth themselves wander (`vibrato_wander`),
/// which arrives over `vibrato_delay` after the singer enters, a fast jitter of pitch
/// (`jitter_cents`) and of level (`shimmer_db`). A wander is held noise, a value drawn at its rate
/// and smoothed by two one-poles at half that rate, scaled so its standard deviation is a third of
/// its depth (`k_wander_gain`, which the battery pins): drift at 1 Hz, the vibrato's rate and
/// depth at 0.3 Hz, jitter at 30 Hz and shimmer at 25 Hz. By default the vibrato is shallow,
/// 6 cents at 4.5 Hz, nearer the straight tone a choir holds than a soloist's; deeper, the singers'
/// independent vibratos beat against each other as a warble.
///
/// A gate that opens draws each singer an entry within `stagger` seconds, and each enters on a
/// one-pole of `attack` (to 95 %); a gate that closes lets each go on `release`. A new note glides
/// each singer to it over `glide` (to 95 %); a new vowel, part or spread moves the formants over
/// 50 ms, their centres and widths linearly. The pitch's deviation is applied by a cubic of
/// 2^(c / 1200), within 1e-5 cents to ±100 cents; the vibrato is a parabolic pseudo-sine. A call
/// calls `tan`, `cos` and `sin` only where the vowel, the part, the spread, the singers, the width
/// or the seed moved, and `exp` where they or the note did.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | a generator: `port<S, Ch>` out, 1 or 2 channels, the singers across a stereo pair    |
/// | Spec       | the note in Hz, the gate, the part and vowel, 1 to 8 singers, the level, attack,     |
/// |            | release, stagger and glide in seconds, the pitch's scatter, drift, vibrato and       |
/// |            | jitter in cents, the vibrato's rate, wander and delay, shimmer in dB, breath,        |
/// |            | the formants' spread, the width, the seed                                            |
/// | Formats    | `float` and `double`                                                                 |
/// | Latency    | none, a generator's                                                                  |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_CHOIR_H
#define CATTOOLS_CHOIR_H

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

CATTOOLS_BEGIN_NAMESPACE

/// Who sings: the Csound tables' five voices.
enum class choir_part : std::uint8_t { soprano, alto, countertenor, tenor, bass };

/// What they sing.
enum class choir_vowel : std::uint8_t { a, e, i, o, u };


/// The choir's parameters.
struct choir_spec {
    double        frequency_hz   = 220.0;             ///< the note, 20 Hz to 2 kHz
    bool          gate           = true;              ///< whether they sing
    choir_part    part           = choir_part::tenor; ///< the formants' voice
    choir_vowel   vowel          = choir_vowel::a;    ///< and vowel
    std::uint32_t singers        = 6;                 ///< 1 to 8
    double        level_db       = -6.0;              ///< the sum's level, -120 to 12 dB
    double        attack         = 0.6;               ///< seconds to 95 %, 0.001 to 10
    double        release        = 1.5;               ///< seconds to 5 %, 0.001 to 20
    double        stagger        = 0.25;              ///< the latest entry, seconds, 0 to 2
    double        glide          = 0.06;              ///< seconds to 95 % of a new note, 0 to 2
    double        scatter_cents  = 8.0;               ///< the singers' tuning's deviation, 0 to 50
    double        drift_cents    = 6.0;               ///< the slow drift's depth, 0 to 50
    double        vibrato_hz     = 4.5;               ///< 0.1 to 12
    double        vibrato_cents  = 6.0;               ///< its depth, 0 to 100
    double        vibrato_wander = 0.15;              ///< its rate's and depth's wander, 0 to 1
    double        vibrato_delay  = 0.4;               ///< seconds for it to arrive, 0 to 5
    double        jitter_cents   = 2.0;               ///< 0 to 20
    double        shimmer_db     = 0.5;               ///< 0 to 6
    double        breath         = 0.03;              ///< noise beside the source, 0 to 1
    double        formant_spread = 0.03;              ///< the singers' formants' deviation, 0 to 0.2
    double        width          = 0.7;               ///< the singers' spread across the pair, 0 to 1
    std::uint32_t seed           = 1;                 ///< the singers and their wanders
    double        rate_hz        = 48000.0;           ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr choir_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &choir_spec::rate_hz, value);
    }
};


namespace detail {

    /// One formant: centre Hz, level dB, width Hz.
    struct choir_formant {
        float hz;
        float db;
        float width;
    };

    using choir_vowel_row = std::array<choir_formant, 5>;

    /// The Csound manual's Appendix D, "Formant Values": [part][vowel], five formants each.
    // clang-format off
    constexpr std::array<std::array<choir_vowel_row, 5>, 5> k_choir_formants{{
        {{ // soprano
            {{{800, 0, 80}, {1150, -6, 90}, {2900, -32, 120}, {3900, -20, 130}, {4950, -50, 140}}},
            {{{350, 0, 60}, {2000, -20, 100}, {2800, -15, 120}, {3600, -40, 150}, {4950, -56, 200}}},
            {{{270, 0, 60}, {2140, -12, 90}, {2950, -26, 100}, {3900, -26, 120}, {4950, -44, 120}}},
            {{{450, 0, 40}, {800, -11, 80}, {2830, -22, 100}, {3800, -22, 120}, {4950, -50, 120}}},
            {{{325, 0, 50}, {700, -16, 60}, {2700, -35, 170}, {3800, -40, 180}, {4950, -60, 200}}},
        }},
        {{ // alto
            {{{800, 0, 80}, {1150, -4, 90}, {2800, -20, 120}, {3500, -36, 130}, {4950, -60, 140}}},
            {{{400, 0, 60}, {1600, -24, 80}, {2700, -30, 120}, {3300, -35, 150}, {4950, -60, 200}}},
            {{{350, 0, 50}, {1700, -20, 100}, {2700, -30, 120}, {3700, -36, 150}, {4950, -60, 200}}},
            {{{450, 0, 70}, {800, -9, 80}, {2830, -16, 100}, {3500, -28, 130}, {4950, -55, 135}}},
            {{{325, 0, 50}, {700, -12, 60}, {2530, -30, 170}, {3500, -40, 180}, {4950, -64, 200}}},
        }},
        {{ // countertenor
            {{{660, 0, 80}, {1120, -6, 90}, {2750, -23, 120}, {3000, -24, 130}, {3350, -38, 140}}},
            {{{440, 0, 70}, {1800, -14, 80}, {2700, -18, 100}, {3000, -20, 120}, {3300, -20, 120}}},
            {{{270, 0, 40}, {1850, -24, 90}, {2900, -24, 100}, {3350, -36, 120}, {3590, -36, 120}}},
            {{{430, 0, 40}, {820, -10, 80}, {2700, -26, 100}, {3000, -22, 120}, {3300, -34, 120}}},
            {{{370, 0, 40}, {630, -20, 60}, {2750, -23, 100}, {3000, -30, 120}, {3400, -34, 120}}},
        }},
        {{ // tenor
            {{{650, 0, 80}, {1080, -6, 90}, {2650, -7, 120}, {2900, -8, 130}, {3250, -22, 140}}},
            {{{400, 0, 70}, {1700, -14, 80}, {2600, -12, 100}, {3200, -14, 120}, {3580, -20, 120}}},
            {{{290, 0, 40}, {1870, -15, 90}, {2800, -18, 100}, {3250, -20, 120}, {3540, -30, 120}}},
            {{{400, 0, 70}, {800, -10, 80}, {2600, -12, 100}, {2800, -12, 130}, {3000, -26, 135}}},
            {{{350, 0, 40}, {600, -20, 60}, {2700, -17, 100}, {2900, -14, 120}, {3300, -26, 120}}},
        }},
        {{ // bass
            {{{600, 0, 60}, {1040, -7, 70}, {2250, -9, 110}, {2450, -9, 120}, {2750, -20, 130}}},
            {{{400, 0, 40}, {1620, -12, 80}, {2400, -9, 100}, {2800, -12, 120}, {3100, -18, 120}}},
            {{{250, 0, 60}, {1750, -30, 90}, {2600, -16, 100}, {3050, -22, 120}, {3340, -28, 120}}},
            {{{400, 0, 40}, {750, -11, 80}, {2400, -21, 100}, {2600, -20, 120}, {2900, -40, 120}}},
            {{{350, 0, 40}, {600, -20, 80}, {2400, -32, 100}, {2675, -28, 120}, {2950, -36, 120}}},
        }},
    }};
    // clang-format on

    /// The most singers.
    constexpr std::size_t k_choir_singers = 8;

    /// A wander's gain: its standard deviation a third of its depth.
    constexpr double k_wander_gain = 0.775;

    /// The source's gain, which puts the defaults' peak near the level.
    constexpr double k_choir_source = 4.0;

    /// The frames a call runs a singer's source over at once.
    constexpr std::size_t k_choir_chunk = 64;


    /// A stream of draws: xorshift64*.
    inline double choir_draw(std::uint64_t& s) noexcept {
        s ^= s >> 12u;
        s ^= s << 25u;
        s ^= s >> 27u;
        return static_cast<double>((s * 0x2545f4914f6cdd1dULL) >> 11u) / 4503599627370496.0 - 1.0; // [-1, 1)
    }


    /// A seed's stream for singer `v`: splitmix64 of both, never 0.
    inline std::uint64_t choir_stream(std::uint32_t seed, std::size_t v) noexcept {
        std::uint64_t z = (static_cast<std::uint64_t>(seed) << 8u) + v + 0x9e3779b97f4a7c15ULL;
        z               = (z ^ (z >> 30u)) * 0xbf58476d1ce4e5b9ULL;
        z               = (z ^ (z >> 27u)) * 0x94d049bb133111ebULL;
        z ^= z >> 31u;
        return z == 0 ? 1 : z;
    }


    /// A one-pole's coefficient reaching 95 % of a step in `seconds`.
    inline double choir_settle(double seconds, double rate) noexcept {
        const double frames = seconds * rate;
        return frames < 1.0 ? 1.0 : 1.0 - std::exp(std::log(0.05) / frames);
    }


    /// A one-pole's coefficient at a corner of `hz`.
    inline double choir_corner(double hz, double rate) noexcept {
        return 1.0 - std::exp(-2.0 * 3.14159265358979323846 * hz / rate);
    }


    /// Held noise smoothed twice: a draw every `period` frames through two one-poles.
    template <typename S>
    struct choir_wander {
        S             held;  ///< the last draw
        S             one;   ///< the first one-pole
        S             two;   ///< the second, the wander
        std::uint32_t count; ///< frames to the next draw
    };

} // namespace detail


/// The choir's numbers.
template <typename S>
struct choir_design {
    S                            frequency; ///< the note, Hz
    S                            level;   ///< the sum's factor, over the singers' square root, times the source's gain
    S                            attack;  ///< the entry's one-pole
    S                            release; ///< the release's
    S                            glide;   ///< the glide's
    S                            tilt;    ///< the source's one-pole, at twice the note
    S                            vibrato_hz;     ///< the vibrato's rate
    S                            vibrato_cents;  ///< its depth
    S                            vibrato_wander; ///< its wander, a fraction
    S                            vibrato_step;   ///< its arrival a frame, 1 over the delay's frames
    S                            scatter;        ///< cents
    S                            drift;          ///< cents
    S                            jitter;         ///< cents
    S                            shimmer;        ///< the level's wander, 10^(dB / 20) - 1
    S                            breath;         ///< the noise's level
    S                            spread;         ///< the formants' deviation
    S                            width;          ///< the stereo spread
    std::array<S, 5>             wander_pole;    ///< drift, vibrato rate, vibrato depth, jitter, shimmer
    std::array<std::uint32_t, 5> wander_period;  ///< their draws' periods, frames
    std::uint32_t                stagger;        ///< the latest entry, frames
    std::uint32_t                singers;        ///< 1 to 8
    std::uint32_t                seed;           ///< the singers
    choir_part                   part;           ///< the formants' voice
    choir_vowel                  vowel;          ///< and vowel
    bool                         gate;           ///< whether they sing
    double                       rate;           ///< the rate, Hz

    /// The design of `spec`, each number held to its range, or `invalid_argument` where one is
    /// not finite and `out_of_range` where the rate is not above 0.
    static catenae::expected<choir_design, catenae::status> from_spec(const choir_spec& spec) noexcept {
        const std::array<double, 19> all{spec.frequency_hz,
                                         spec.level_db,
                                         spec.attack,
                                         spec.release,
                                         spec.stagger,
                                         spec.glide,
                                         spec.scatter_cents,
                                         spec.drift_cents,
                                         spec.vibrato_hz,
                                         spec.vibrato_cents,
                                         spec.vibrato_wander,
                                         spec.vibrato_delay,
                                         spec.jitter_cents,
                                         spec.shimmer_db,
                                         spec.breath,
                                         spec.formant_spread,
                                         spec.width,
                                         spec.rate_hz,
                                         0.0};
        for (const double v : all) {
            if (!std::isfinite(v)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(spec.rate_hz > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const double rate    = spec.rate_hz;
        const double hz      = std::clamp(spec.frequency_hz, 20.0, std::min(2000.0, 0.2 * rate));
        const auto   singers = std::clamp<std::uint32_t>(spec.singers, 1, detail::k_choir_singers);
        choir_design d{};
        d.frequency = static_cast<S>(hz);
        d.level = static_cast<S>(detail::k_choir_source * std::pow(10.0, std::clamp(spec.level_db, -120.0, 12.0) / 20.0)
                                 / std::sqrt(static_cast<double>(singers)));
        d.attack           = static_cast<S>(detail::choir_settle(std::clamp(spec.attack, 0.001, 10.0), rate));
        d.release          = static_cast<S>(detail::choir_settle(std::clamp(spec.release, 0.001, 20.0), rate));
        d.glide            = static_cast<S>(detail::choir_settle(std::clamp(spec.glide, 0.0, 2.0), rate));
        d.tilt             = static_cast<S>(detail::choir_corner(std::min(2.0 * hz, 0.45 * rate), rate));
        d.vibrato_hz       = static_cast<S>(std::clamp(spec.vibrato_hz, 0.1, 12.0));
        d.vibrato_cents    = static_cast<S>(std::clamp(spec.vibrato_cents, 0.0, 100.0));
        d.vibrato_wander   = static_cast<S>(std::clamp(spec.vibrato_wander, 0.0, 1.0));
        const double delay = std::clamp(spec.vibrato_delay, 0.0, 5.0) * rate;
        d.vibrato_step     = static_cast<S>(delay < 1.0 ? 1.0 : 1.0 / delay);
        d.scatter          = static_cast<S>(std::clamp(spec.scatter_cents, 0.0, 50.0));
        d.drift            = static_cast<S>(std::clamp(spec.drift_cents, 0.0, 50.0));
        d.jitter           = static_cast<S>(std::clamp(spec.jitter_cents, 0.0, 20.0));
        d.shimmer          = static_cast<S>(std::pow(10.0, std::clamp(spec.shimmer_db, 0.0, 6.0) / 20.0) - 1.0);
        d.breath           = static_cast<S>(std::clamp(spec.breath, 0.0, 1.0));
        d.spread           = static_cast<S>(std::clamp(spec.formant_spread, 0.0, 0.2));
        d.width            = static_cast<S>(std::clamp(spec.width, 0.0, 1.0));
        const std::array<double, 5> wander_hz{1.0, 0.3, 0.3, 30.0, 25.0};
        for (std::size_t w = 0; w < 5; ++w) {
            d.wander_pole[w]   = static_cast<S>(detail::choir_corner(0.5 * wander_hz[w], rate));
            d.wander_period[w] = static_cast<std::uint32_t>(std::max(1.0, std::round(rate / wander_hz[w])));
        }
        d.stagger = static_cast<std::uint32_t>(std::clamp(spec.stagger, 0.0, 2.0) * rate);
        d.singers = singers;
        d.seed    = spec.seed;
        d.part    = spec.part;
        d.vowel   = spec.vowel;
        d.gate    = spec.gate;
        d.rate    = rate;
        return d;
    }
};


/// A choir of up to eight singers on one note, into `Ch` channels, 1 or 2.
template <typename S, std::size_t Ch = 2>
class choir_voice {
    static_assert(Ch == 1 || Ch == 2, "a choir sings into one channel or a pair");

    static constexpr std::size_t k_singers = detail::k_choir_singers;
    static constexpr std::size_t k_chunk   = detail::k_choir_chunk;
    using osc_type                         = catenae::oscillator<S, 1, catenae::oscillator_control::frequency>;

  public:
    using output_port = catenae::port<S, Ch>; ///< the choir
    using sample_type = S;                    ///< its type
    using design_type = choir_design<S>;      ///< what it runs
    using spec_type   = choir_spec;           ///< what a design is made from

    /// A formant bank's numbers: each band's `g`, `k` and level.
    using bank = std::array<std::array<S, 3>, 5>;

    /// One singer: who they are and where they are.
    struct singer {
        typename osc_type::state               osc;     ///< the saw
        std::uint64_t                          rng;     ///< the singer's draws
        std::array<detail::choir_wander<S>, 5> wander;  ///< drift, vibrato rate and depth, jitter, shimmer
        S                                      tuning;  ///< the scatter, a factor
        S                                      shift;   ///< the formants' factor
        S                                      rate;    ///< the vibrato's rate, a factor
        S                                      depth;   ///< its depth, a factor
        S                                      phase;   ///< the vibrato's, 0 to 1
        S                                      arrived; ///< the vibrato's arrival, 0 to 1
        S                                      hz;      ///< the note the singer is gliding on
        S                                      env;     ///< the entry and release
        std::uint32_t                          wait;    ///< frames to the entry
        S                                      tilt;    ///< the source's one-pole
        std::array<S, 5>                       ic1;     ///< each band's first state
        std::array<S, 5>                       ic2;     ///< and second
        bank                                   now;     ///< the bands' numbers this frame
        bank                                   solved;  ///< each band's a1, a2 and a3 from `now`
        bank                                   goal;    ///< where they move to
        bank                                   step;    ///< each frame's move
        std::uint32_t                          moving;  ///< frames of the move left
        std::array<S, 2>                       pan;     ///< left, right
    };

    /// The singers and what they took up of the design.
    struct state {
        std::array<singer, k_singers> singers; ///< each singer
        bool                          gate;    ///< the gate taken up
        std::uint32_t                 seed;    ///< the seed taken up
        std::uint32_t                 count;   ///< the singers taken up
        choir_part                    part;    ///< the part taken up
        choir_vowel                   vowel;   ///< the vowel taken up
        S                             spread;  ///< the spread taken up
        S                             width;   ///< the width taken up
        double                        rate;    ///< the rate taken up
    };

    /// A choir of `design`.
    explicit choir_voice(const design_type& design) noexcept
    : m_design(design)
    , m_osc(catenae::oscillator_design<S>{}) {}

    /// The choir of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<choir_voice, catenae::status> from_spec(const choir_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return choir_voice(*design);
    }

    /// The design it sings.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: a new note glides, a new gate enters or releases, new
    /// formants move over 50 ms, a new seed draws new singers.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The singers drawn from the seed, silent, entering from the first frame where the gate is
    /// open.
    void reset(state& st) const noexcept {
        st = state{};
        draw(st);
        st.gate = false;
        for (singer& s : st.singers) {
            s.hz = m_design.frequency;
        }
        take_up(st, true);
    }

    /// Fills `out` with the next frames.
    void generate(state& st, catenae::span<S> out) const noexcept {
        if (st.seed != m_design.seed) {
            draw(st);
        }
        take_up(st, false);
        const std::size_t frames = out.size() / Ch;
        for (S& y : out) {
            y = S(0);
        }
        for (std::size_t from = 0; from < frames; from += k_chunk) {
            const std::size_t n = std::min(k_chunk, frames - from);
            for (std::size_t v = 0; v < m_design.singers; ++v) {
                sing(st.singers[v], out.data() + Ch * from, n);
            }
        }
    }

  private:
    // Each singer's tuning, formants, vibrato and stream, from the seed.
    void draw(state& st) const noexcept {
        for (std::size_t v = 0; v < k_singers; ++v) {
            singer& s = st.singers[v];
            s.rng     = detail::choir_stream(m_design.seed, v);
            // the sum of three draws: a deviation of 1, near a bell
            const double bell = detail::choir_draw(s.rng) + detail::choir_draw(s.rng) + detail::choir_draw(s.rng);
            s.tuning          = static_cast<S>(bell); // in deviations; the cents are applied at take-up
            s.shift           = static_cast<S>(detail::choir_draw(s.rng) * std::sqrt(3.0));
            s.rate            = static_cast<S>(1.0 + 0.06 * detail::choir_draw(s.rng));
            s.depth           = static_cast<S>(1.0 + 0.25 * detail::choir_draw(s.rng));
            s.phase           = static_cast<S>(0.5 + 0.5 * detail::choir_draw(s.rng));
            m_osc.reset(s.osc);
            s.osc.phase = static_cast<std::uint32_t>(s.rng >> 32u);
            for (detail::choir_wander<S>& w : s.wander) {
                w.count = 1 + static_cast<std::uint32_t>(s.rng >> 48u) % 64u;
            }
        }
        st.seed  = m_design.seed;
        st.count = 0; // the bank and the places are made again
    }

    // The gate's edges, and the formants and places where what makes them moved.
    void take_up(state& st, bool snap) const noexcept {
        const design_type& d = m_design;
        if (d.gate && !st.gate) {
            for (singer& s : st.singers) {
                const double u = 0.5 + 0.5 * detail::choir_draw(s.rng);
                s.wait         = static_cast<std::uint32_t>(u * static_cast<double>(d.stagger));
                s.arrived      = S(0);
            }
        }
        st.gate = d.gate;
        if (snap || st.count != d.singers || st.part != d.part || st.vowel != d.vowel
            || detail::differs(st.spread, d.spread) || detail::differs(st.width, d.width)
            || detail::differs(st.rate, d.rate)) {
            for (std::size_t v = 0; v < k_singers; ++v) {
                place(st.singers[v], v, snap);
            }
            st.count  = d.singers;
            st.part   = d.part;
            st.vowel  = d.vowel;
            st.spread = d.spread;
            st.width  = d.width;
            st.rate   = d.rate;
        }
    }

    // Singer `v`'s formants, moving to them unless `snap`, and its place across the pair.
    void place(singer& s, std::size_t v, bool snap) const noexcept {
        const design_type& d = m_design;
        const auto& row = detail::k_choir_formants[static_cast<std::size_t>(d.part)][static_cast<std::size_t>(d.vowel)];
        const auto  frames = static_cast<std::uint32_t>(std::max(1.0, 0.05 * d.rate));
        const double shift = 1.0 + static_cast<double>(d.spread) * static_cast<double>(s.shift);
        bank         goal{};
        for (std::size_t f = 0; f < 5; ++f) {
            const double hz = std::min(static_cast<double>(row[f].hz) * shift, 0.45 * d.rate);
            const double g  = std::tan(3.14159265358979323846 * hz / d.rate);
            const double k  = static_cast<double>(row[f].width) / hz;
            goal[f]         = {static_cast<S>(g), static_cast<S>(k),
                               static_cast<S>(std::pow(10.0, static_cast<double>(row[f].db) / 20.0))};
        }
        if (snap) {
            s.now    = goal;
            s.moving = 0;
            solve(s);
        }
        else if (moved(goal, s.goal)) {
            for (std::size_t f = 0; f < 5; ++f) {
                for (std::size_t c = 0; c < 3; ++c) {
                    s.step[f][c] = (goal[f][c] - s.now[f][c]) / static_cast<S>(frames);
                }
            }
            s.moving = frames;
        }
        s.goal                  = goal;
        const std::size_t count = d.singers;
        const double      where = count < 2
                                      ? 0.0
                                      : static_cast<double>(d.width)
                                       * (2.0 * (static_cast<double>(v) + 0.5) / static_cast<double>(count) - 1.0);
        const double      angle = (where + 1.0) * 3.14159265358979323846 / 4.0;
        s.pan                   = {static_cast<S>(std::cos(angle)), static_cast<S>(std::sin(angle))};
    }


    // One frame of a moving bank: the step, or the goal at its last frame.
    static void move(singer& s) noexcept {
        --s.moving;
        for (std::size_t f = 0; f < 5; ++f) {
            for (std::size_t c = 0; c < 3; ++c) {
                s.now[f][c] = s.moving == 0 ? s.goal[f][c] : s.now[f][c] + s.step[f][c];
            }
        }
        solve(s);
    }


    // The five bands over `v0`, summed at their levels: Simper's trapezoidal SVF, its band-pass
    // times k, unity at the centre.
    static S formants(singer& s, S v0) noexcept {
        S y = S(0);
        for (std::size_t f = 0; f < 5; ++f) {
            const S k  = s.now[f][1];
            const S a1 = s.solved[f][0];
            const S a2 = s.solved[f][1];
            const S a3 = s.solved[f][2];
            const S v3 = v0 - s.ic2[f];
            const S v1 = a1 * s.ic1[f] + a2 * v3;
            const S v2 = s.ic2[f] + a2 * s.ic1[f] + a3 * v3;
            s.ic1[f]   = S(2) * v1 - s.ic1[f];
            s.ic2[f]   = S(2) * v2 - s.ic2[f];
            y += s.now[f][2] * k * v1;
        }
        return y;
    }


    // Whether two banks differ anywhere.
    static bool moved(const bank& a, const bank& b) noexcept {
        for (std::size_t f = 0; f < 5; ++f) {
            for (std::size_t c = 0; c < 3; ++c) {
                if (detail::differs(a[f][c], b[f][c])) {
                    return true;
                }
            }
        }
        return false;
    }


    // Each band's a1 = 1 / (1 + g (g + k)), a2 = g a1, a3 = g a2, Simper's, from `now`.
    static void solve(singer& s) noexcept {
        for (std::size_t f = 0; f < 5; ++f) {
            const S g   = s.now[f][0];
            const S k   = s.now[f][1];
            const S a1  = S(1) / (S(1) + g * (g + k));
            s.solved[f] = {a1, g * a1, g * g * a1};
        }
    }


    // A wander's next value, about -1 to 1.
    S wandered(detail::choir_wander<S>& w, std::uint64_t& rng, std::size_t which) const noexcept {
        if (--w.count == 0) {
            w.held  = static_cast<S>(detail::choir_draw(rng));
            w.count = m_design.wander_period[which];
        }
        const S a = m_design.wander_pole[which];
        w.one += a * (w.held - w.one);
        w.two += a * (w.one - w.two);
        return static_cast<S>(detail::k_wander_gain) * w.two;
    }

    // A parabolic pseudo-sine of a phase, 0 to 1.
    static S shape(S phase) noexcept {
        if (phase < S(0.5)) {
            const S d = phase - S(0.25);
            return S(1) - S(16) * d * d;
        }
        const S d = phase - S(0.75);
        return S(16) * d * d - S(1);
    }

    // One frame of the entry, the release and the vibrato's arrival.
    void enter(singer& s) const noexcept {
        const design_type& d       = m_design;
        const bool         entered = d.gate && s.wait == 0;
        if (d.gate && s.wait > 0) {
            --s.wait;
        }
        if (entered) {
            s.env += d.attack * (S(1) - s.env);
            s.arrived = std::min(S(1), s.arrived + d.vibrato_step);
        }
        else {
            s.env -= d.release * s.env;
        }
    }


    // One singer over `n` frames, added into `out`.
    void sing(singer& s, S* out, std::size_t n) const noexcept {
        const design_type&     d = m_design;
        std::array<S, k_chunk> control{};
        std::array<S, k_chunk> level{};
        std::array<S, k_chunk> source{};
        const S                fs     = static_cast<S>(d.rate);
        const S                tuning = s.tuning * d.scatter;
        const S                ln2    = S(0.693147180559945309) / S(1200);
        for (std::size_t i = 0; i < n; ++i) {
            const S drift  = d.drift * wandered(s.wander[0], s.rng, 0);
            const S rate   = d.vibrato_hz * s.rate * (S(1) + d.vibrato_wander * wandered(s.wander[1], s.rng, 1));
            const S depth  = d.vibrato_cents * s.depth * (S(1) + d.vibrato_wander * wandered(s.wander[2], s.rng, 2));
            const S jitter = d.jitter * wandered(s.wander[3], s.rng, 3);
            const S wobble = d.shimmer * wandered(s.wander[4], s.rng, 4);
            enter(s);
            s.phase += rate / fs;
            s.phase -= std::floor(s.phase);
            s.hz += d.glide * (d.frequency - s.hz);
            const S cents = tuning + drift + jitter + s.arrived * depth * shape(s.phase);
            const S x     = cents * ln2;
            const S ratio = S(1) + x * (S(1) + x * (S(0.5) + x / S(6)));
            control[i]    = std::min(S(2) * s.hz * ratio / fs, S(0.9));
            level[i]      = s.env * (S(1) + wobble);
        }
        m_osc.generate(s.osc, catenae::span<S>(source.data(), n), catenae::span<const S>(control.data(), n));
        for (std::size_t i = 0; i < n; ++i) {
            if (s.moving != 0) {
                move(s);
            }
            s.tilt += d.tilt * (source[i] - s.tilt);
            const S breath = d.breath * static_cast<S>(detail::choir_draw(s.rng)) * s.env;
            const S v0     = s.tilt * level[i] + breath;
            const S y      = d.level * formants(s, v0);
            if constexpr (Ch == 2) {
                out[2 * i] += s.pan[0] * y;
                out[2 * i + 1] += s.pan[1] * y;
            }
            else {
                out[i] += y;
            }
        }
    }

    design_type m_design;
    osc_type    m_osc;
};


/// A choir as a host holds it.
template <typename S, std::size_t Ch = 2>
using choir = host<choir_voice<S, Ch>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Ch>
    struct is_generator<cattools::choir_voice<S, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_CHOIR_H
