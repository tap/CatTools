/// @file noise.h
/// @brief `cattools::noise_voice`: tap.noise~, white, pink, brown, blue or gaussian noise, a
/// generator.
///
/// The Max object's own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools: its port of
/// Jamoma's TTNoise, its expressions in their order, which the battery pins. White is a linear
/// congruential source, a = (3877 a + 29573) mod 139968 and s = 1 - 2 a / 139968; pink is Kellet's
/// seven-pole weighting of it, as Jamoma carries it; brown is s / 10 summed and held to -1 to 1,
/// out at a quarter; blue is s less the frame before's output, held to -1 to 1. Each is times the
/// gain. The source starts at the seed less 1, so seed 1 is Jamoma's sequence.
///
/// Gaussian differs on purpose: the Max object draws from the standard library's
/// `normal_distribution`, whose sequence each library makes its own way, so here a draw is Box and
/// Muller's pair over a seeded xorshift64* stream, as tap.random~'s is, mean plus deviation times it, the
/// gain not applied, as the Max object's is not. A new seed restarts both sources; the `clear`
/// message is a count of clears in the spec, which empties the filters' memory. Each is taken up
/// at the next call. In `double` white, pink, brown and blue are the Max object's to the bit.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | a generator: `port<S, 1>` out                                                       |
/// | Spec       | the colour, the seed (1 and up), the gain in dB, the gaussian's mean and deviation  |
/// |            | (0 to 1), the clears                                                                |
/// | Formats    | `float` and `double`                                                                |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
/// | Not ported | the gaussian's sequence, which is the standard library's                            |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_NOISE_H
#define CATTOOLS_NOISE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/generator_traits.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.noise~'s colours.
enum class noise_color : int {
    white, ///< flat
    pink,  ///< -3 dB an octave
    brown, ///< -6 dB an octave
    blue,  ///< +6 dB an octave
    gauss, ///< normally distributed
};


/// tap.noise~'s attributes, and its `clear` message as a count of clears.
struct noise_spec {
    noise_color   color     = noise_color::white; ///< the colour
    int           seed      = 1;                  ///< 1 and up; a change restarts the sources
    double        gain_db   = 0.0;                ///< the output's, dB; not the gaussian's
    double        mean      = 0.0;                ///< the gaussian's
    double        deviation = 1.0;                ///< the gaussian's, 0 to 1
    std::uint32_t clears    = 0;                  ///< a change empties the filters
    double        rate_hz   = 48000.0;            ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr noise_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &noise_spec::rate_hz, value);
    }
};


/// The noise's numbers.
template <typename S>
struct noise_design {
    noise_color   color;     ///< the colour
    std::int64_t  seed;      ///< 1 and up
    S             gain;      ///< amplitude
    S             mean;      ///< the gaussian's
    S             deviation; ///< the gaussian's
    std::uint32_t clears;    ///< the clears asked for

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0. A seed below 1 is 1 and a deviation is held to 0 to 1, as the
    /// Max object's setters hold them.
    static catenae::expected<noise_design, catenae::status> from_spec(const noise_spec& spec) noexcept {
        if (!(std::isfinite(spec.gain_db) && std::isfinite(spec.mean) && std::isfinite(spec.deviation)
              && std::isfinite(spec.rate_hz))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(spec.rate_hz > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        return noise_design{spec.color,
                            std::max(1, spec.seed),
                            static_cast<S>(std::pow(10.0, spec.gain_db * 0.05)),
                            static_cast<S>(spec.mean),
                            static_cast<S>(std::clamp(spec.deviation, 0.0, 1.0)),
                            spec.clears};
    }
};


/// tap.noise~, a generator: one colour of noise.
template <typename S>
class noise_voice {
  public:
    using output_port = catenae::port<S, 1>; ///< the noise
    using sample_type = S;                   ///< its type
    using design_type = noise_design<S>;     ///< what it runs
    using spec_type   = noise_spec;          ///< what a design is made from

    /// The sources, the filters' memory and what it has taken up of the design.
    struct state {
        std::int64_t     accum;   ///< the congruential source
        std::uint64_t    rng;     ///< the gaussian's stream
        std::array<S, 7> b;       ///< the pink weighting's poles
        S                last;    ///< brown's and blue's frame before
        S                spare;   ///< the gaussian pair's second
        std::uint32_t    pending; ///< whether `spare` is waiting
        std::uint32_t    clears;  ///< the clears taken up
        std::int64_t     seed;    ///< the seed taken up
    };

    /// A noise of `design`.
    explicit noise_voice(const design_type& design) noexcept
    : m_design(design) {}

    /// The noise of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<noise_voice, catenae::status> from_spec(const noise_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return noise_voice(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The sources at the seed, the filters empty.
    void reset(state& st) const noexcept {
        st        = state{};
        st.clears = m_design.clears;
        restart(st);
    }

    /// The next frames of noise into `out`.
    void generate(state& st, catenae::span<S> out) const noexcept {
        if (st.seed != m_design.seed) {
            restart(st);
        }
        if (st.clears != m_design.clears) {
            st.b      = {};
            st.last   = S(0);
            st.clears = m_design.clears;
        }
        for (S& y : out) {
            y = frame(st);
        }
    }

  private:
    void restart(state& st) const noexcept {
        st.seed    = m_design.seed;
        st.accum   = m_design.seed - 1;
        st.rng     = static_cast<std::uint64_t>(m_design.seed) * 0x9e3779b97f4a7c15ULL;
        st.pending = 0;
    }

    S frame(state& st) const noexcept {
        const noise_design<S>& d = m_design;
        if (d.color == noise_color::gauss) {
            return d.mean + d.deviation * gaussian(st);
        }
        st.accum = (st.accum * 3877 + 29573) % 139968;
        S s      = S(1) - (S(2) * static_cast<S>(st.accum) / S(139968));
        if (d.color == noise_color::pink) {
            auto& b = st.b;
            b[0]    = S(0.99886) * b[0] + s * S(0.0555179);
            b[1]    = S(0.99332) * b[1] + s * S(0.0750759);
            b[2]    = S(0.96900) * b[2] + s * S(0.1538520);
            b[3]    = S(0.86650) * b[3] + s * S(0.3104856);
            b[4]    = S(0.55000) * b[4] + s * S(0.5329522);
            b[5]    = S(-0.7616) * b[5] - s * S(0.0168980);
            b[6]    = s * S(0.115926);
            return (b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + s * S(0.5362)) * d.gain;
        }
        if (d.color == noise_color::brown) {
            s *= S(0.1);
            s       = st.last + s; // 6 dB an octave down
            s       = std::clamp(s, S(-1), S(1));
            st.last = s;
            return s * S(0.25) * d.gain;
        }
        if (d.color == noise_color::blue) {
            s -= st.last; // 6 dB an octave up
            s       = std::clamp(s, S(-1), S(1));
            st.last = s;
            return s * d.gain;
        }
        return s * d.gain;
    }

    // A uniform draw in (0, 1], 53 bits of the stream.
    static double uniform(state& st) noexcept {
        st.rng ^= st.rng >> 12;
        st.rng ^= st.rng << 25;
        st.rng ^= st.rng >> 27;
        const std::uint64_t word = st.rng * 0x2545f4914f6cdd1dULL;
        return 1.0 - static_cast<double>(word >> 11) * (1.0 / 9007199254740992.0);
    }

    // Box and Muller's pair, the second kept for the next frame.
    static S gaussian(state& st) noexcept {
        if (st.pending != 0u) {
            st.pending = 0;
            return st.spare;
        }
        const S radius = std::sqrt(S(-2) * std::log(static_cast<S>(uniform(st))));
        const S angle  = static_cast<S>(6.28318530717958647692 * uniform(st));
        st.spare       = radius * std::sin(angle);
        st.pending     = 1;
        return radius * std::cos(angle);
    }

    design_type m_design;
};


/// tap.noise~ as a host holds it.
template <typename S>
using noise = host<noise_voice<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_generator<cattools::noise_voice<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_NOISE_H
