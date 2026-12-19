/// @file plate_reverb.h
/// @brief `cattools::plate_reverb_stage`: a plate reverb after Dattorro, `In` inputs to `Out`
/// outputs over a ring of `Branches` tank branches.
///
/// Dattorro, "Effect Design, Part 1: Reverberator and Other Filters" (J. Audio Eng. Soc. 45(9),
/// 1997), the plate "in the Griesinger style", generalized to any count of inputs and outputs and
/// to a ring of branches: each input
/// is delayed (the predelay) and band-limited by a one-pole low-pass, y = bw x + (1 - bw) y; a
/// matrix of rotated Sylvester-Hadamard signs scaled by sqrt(2 / K) spreads the inputs over the K
/// branches; each branch diffuses its share through four allpasses (0.750, 0.750, 0.625, 0.625 at
/// 142, 107, 379 and 277 frames); and the tank is a ring of branches, each an allpass whose delay
/// a pseudo-sine slowly moves (decay diffusion 1), a delay, a damping low-pass, the decay, an
/// allpass (decay diffusion 2), a delay and the decay again, into the next branch. Two branches
/// are Dattorro's figure of eight; each pair past the first stretches the paper's lengths by
/// 6.18 %. Each output sums seven signed taps at 0.6 across the branches' lines, a walk of
/// branches and golden-ratio positions in the output's index, so each output is its own view of
/// one tank. Every length is the paper's at 29761 Hz, scaled to the rate and made odd. The stage
/// is wet alone; the dry path is the caller's.
///
/// Its lines are a catenae backing, `backing_size()` values, which the reset binds and empties;
/// the lengths, the taps and the spread are made there from the rate, in `float` in either format,
/// so a new rate is a reset over storage of the new size and the geometry is the same in both. A
/// new design's numbers ramp linearly over 128 frames, each from where it stands (each frame
/// from + (to - from)(i + 1) / 128); the modulation's rate jumps.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, In>` in, `port<S, Out>` out, wet alone                                     |
/// | Spec       | decay, damping, bandwidth, the four diffusions, the predelay in seconds (to 0.25),   |
/// |            | the modulation's depth in ms (to 2) and rate in Hz (to 10)                          |
/// | Backing    | the lines, `backing_size()` values of S, made at the reset from the rate            |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none stated: the tank delays each frequency its own way                             |
/// | Tail       | endless: at a decay of 1 the tank rings on (`endless_tail`)                         |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`          |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_PLATE_REVERB_H
#define CATTOOLS_PLATE_REVERB_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/numbers.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// The plate's parameters, by default Dattorro's table 1, the excursion of 16 frames at
/// 29761 Hz as 0.5376 ms.
struct plate_reverb_spec {
    double decay             = 0.5;     ///< the tail's decay a pass, 0 to 1; 1 freezes
    double damping           = 0.0005;  ///< the tank's high-frequency damping, 0 to 0.9999
    double bandwidth         = 0.9995;  ///< the input's band, 0.0001 to 1
    double input_diffusion_1 = 0.750;   ///< the first two input allpasses, 0 to 0.9999
    double input_diffusion_2 = 0.625;   ///< the last two
    double decay_diffusion_1 = 0.70;    ///< the tank's modulated allpass
    double decay_diffusion_2 = 0.50;    ///< the tank's second allpass
    double predelay          = 0.0;     ///< seconds, 0 to 0.25
    double mod_depth_ms      = 0.5376;  ///< the modulated allpass's excursion, 0 to 2 ms
    double mod_rate_hz       = 1.0;     ///< its rate, 0 to 10 Hz
    double rate_hz           = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr plate_reverb_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &plate_reverb_spec::rate_hz, value);
    }
};


namespace detail {

    /// The plate's ramped numbers.
    enum plate_reverb_number : std::size_t {
        plate_reverb_decay,
        plate_reverb_damping,
        plate_reverb_bandwidth,
        plate_reverb_id1,
        plate_reverb_id2,
        plate_reverb_dd1,
        plate_reverb_dd2,
        plate_reverb_predelay,
        plate_reverb_depth,
        plate_reverb_numbers,
    };

    /// Dattorro's lengths at his rate, the branches' stretch and the taps' recipe.
    struct plate_reverb_constants {
        static constexpr float                                     k_reference_rate = 29761.0f;
        static constexpr std::array<std::size_t, 4>                k_diffusion{142, 107, 379, 277};
        static constexpr std::array<std::array<std::size_t, 4>, 2> k_tank{
            {{672, 4453, 1800, 3720}, {908, 4217, 2656, 3163}}};
        static constexpr float                      k_branch_deviation = 0.0618f;
        static constexpr float                      k_tap_gain         = 0.6f;
        static constexpr std::array<std::size_t, 7> k_tap_components{0, 0, 1, 2, 0, 1, 2};
        static constexpr std::array<std::size_t, 7> k_tap_steps{1, 3, 5, 7, 0, 2, 4};
        static constexpr std::array<float, 7>       k_tap_signs{1.0f, 1.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f};
        static constexpr float                      k_max_predelay = 0.25f; ///< seconds
        static constexpr float                      k_max_depth    = 2.0f;  ///< ms
        static constexpr std::size_t                k_smoothing    = 128;   ///< frames a ramp takes
        static constexpr float                      k_phi_fraction = 0.6180339887f;
    };


    /// The least power of two at or above `n`.
    constexpr std::size_t plate_reverb_ceiling(std::size_t n) noexcept {
        std::size_t p = 1;
        while (p < n) {
            p *= 2;
        }
        return p;
    }


    /// `x` less its floor, in `float`.
    inline float plate_reverb_fraction(float x) noexcept {
        return x - std::floor(x);
    }

} // namespace detail


/// The plate's numbers.
template <typename S>
struct plate_reverb_design {
    std::array<S, detail::plate_reverb_numbers> numbers;  ///< the ramped ones, `detail::plate_reverb_number`
    S                                           mod_rate; ///< Hz
    float                                       fs;       ///< the rate, in `float`, from which the geometry is made

    /// The design of `spec`, each number held to its range, or
    /// `invalid_argument` where one is not finite and `out_of_range` where the rate is not above 0.
    static catenae::expected<plate_reverb_design, catenae::status> from_spec(const plate_reverb_spec& spec) noexcept {
        const std::array<double, 11> all{spec.decay,
                                         spec.damping,
                                         spec.bandwidth,
                                         spec.input_diffusion_1,
                                         spec.input_diffusion_2,
                                         spec.decay_diffusion_1,
                                         spec.decay_diffusion_2,
                                         spec.predelay,
                                         spec.mod_depth_ms,
                                         spec.mod_rate_hz,
                                         spec.rate_hz};
        for (const double v : all) {
            if (!std::isfinite(v)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(spec.rate_hz > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const auto held = [](double v, float lo, float hi) {
            return static_cast<S>(std::clamp(static_cast<float>(v), lo, hi));
        };
        plate_reverb_design d{};
        d.numbers[detail::plate_reverb_decay]     = held(spec.decay, 0.0f, 1.0f);
        d.numbers[detail::plate_reverb_damping]   = held(spec.damping, 0.0f, 0.9999f);
        d.numbers[detail::plate_reverb_bandwidth] = held(spec.bandwidth, 0.0001f, 1.0f);
        d.numbers[detail::plate_reverb_id1]       = held(spec.input_diffusion_1, 0.0f, 0.9999f);
        d.numbers[detail::plate_reverb_id2]       = held(spec.input_diffusion_2, 0.0f, 0.9999f);
        d.numbers[detail::plate_reverb_dd1]       = held(spec.decay_diffusion_1, 0.0f, 0.9999f);
        d.numbers[detail::plate_reverb_dd2]       = held(spec.decay_diffusion_2, 0.0f, 0.9999f);
        d.numbers[detail::plate_reverb_predelay] =
            held(spec.predelay, 0.0f, detail::plate_reverb_constants::k_max_predelay);
        d.numbers[detail::plate_reverb_depth] =
            held(spec.mod_depth_ms, 0.0f, detail::plate_reverb_constants::k_max_depth);
        d.mod_rate = held(spec.mod_rate_hz, 0.0f, 10.0f);
        d.fs       = static_cast<float>(spec.rate_hz);
        return d;
    }
};


/// A plate reverb of `In` inputs, `Out` outputs and `Branches` tank branches, 2 to 8.
template <typename S, std::size_t In, std::size_t Out, std::size_t Branches = 4>
class plate_reverb_stage : public catenae::one_to_one {
    static_assert(In >= 1 && In <= 64, "1 to 64 inputs");
    static_assert(Out >= 1 && Out <= 64, "1 to 64 outputs");
    static_assert(Branches >= 2 && Branches <= 8, "2 to 8 branches");

    using constants                   = detail::plate_reverb_constants;
    static constexpr std::size_t k_n  = detail::plate_reverb_numbers;
    static constexpr std::size_t k_br = Branches;

  public:
    using input_port                               = catenae::port<S, In>;   ///< the dry signal
    using output_port                              = catenae::port<S, Out>;  ///< the wet
    using workspace                                = catenae::no_workspace;  ///< nothing
    using backing_value                            = S;                      ///< the lines' values
    using sample_type                              = S;                      ///< its type
    using design_type                              = plate_reverb_design<S>; ///< what it runs
    using spec_type                                = plate_reverb_spec;      ///< what a design is made from
    static constexpr bool        is_in_place       = false;
    static constexpr bool        has_exact_latency = false; ///< the tank delays each frequency its own way
    static constexpr std::size_t taps              = 7;     ///< summed into each output

    /// One line in the backing: a power of two from its offset, read at its length.
    struct line {
        std::size_t offset; ///< from the backing's start
        std::size_t mask;   ///< its capacity less 1
        std::size_t length; ///< its delay, frames
    };

    /// One output's tap: a signed read of a tank line.
    struct tap {
        std::size_t line;  ///< which of the branches' tapped lines
        std::size_t delay; ///< frames back
        S           gain;  ///< 0.6, signed
    };

    /// The lines, the taps, the filters' memory, the modulation and the ramp.
    struct state {
        S*                                     rings;         ///< the backing
        std::size_t                            t;             ///< frames since the reset
        std::array<line, In>                   predelay_line; ///< each input's
        std::array<std::array<line, 4>, k_br>  diffusion;     ///< each branch's four allpasses
        std::array<line, k_br>                 ap1;           ///< the modulated allpass
        std::array<line, k_br>                 delay1;        ///< the first delay
        std::array<line, k_br>                 ap2;           ///< the second allpass
        std::array<line, k_br>                 delay2;        ///< the second delay
        std::array<line, 3 * k_br>             tap_lines;     ///< each branch's delay 1, allpass 2, delay 2
        std::array<std::array<tap, taps>, Out> outputs;       ///< each output's taps
        std::array<std::array<S, k_br>, In>    inject;        ///< the spread's signs, scaled
        std::array<S, k_br>                    lfo_factor;    ///< each branch's rate, 1 to 1.5
        std::array<S, In>                      bandwidth;     ///< the input low-passes' memory
        std::array<S, k_br>                    damping;       ///< the tank low-passes' memory
        std::array<S, k_br>                    lfo_phase;     ///< each branch's, 0 to 1
        S                                      excursion;     ///< the deepest, frames
        std::array<S, k_n>                     now;           ///< the numbers this frame
        std::array<S, k_n>                     from;          ///< where the ramp started
        std::array<S, k_n>                     to;            ///< where it goes
        std::array<std::size_t, k_n>           position;      ///< frames into each ramp
    };

    /// A plate of `design`.
    explicit plate_reverb_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The plate of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<plate_reverb_stage, catenae::status> from_spec(const plate_reverb_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return plate_reverb_stage(*design);
    }

    /// The design it runs or ramps to.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, its numbers ramped to; a new rate needs a reset.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The lines' values at the design's rate.
    std::size_t backing_size() const noexcept {
        state probe{};
        return layout(probe);
    }

    /// Binds `rings`, empties them and makes the lines, the taps and the spread from the rate,
    /// every number at the design's.
    void reset(state& st, catenae::span<S> rings) const noexcept {
        st                      = state{};
        const std::size_t total = layout(st);
        for (std::size_t i = 0; i < total; ++i) {
            rings[i] = S(0);
        }
        st.rings = rings.data();
        inject(st);
        for (std::size_t b = 0; b < k_br; ++b) {
            st.lfo_factor[b] =
                static_cast<S>(1.0f + 0.5f * detail::plate_reverb_fraction(0.6180339887f * static_cast<float>(b + 1)));
            st.lfo_phase[b] = static_cast<S>(static_cast<float>(b) / static_cast<float>(k_br));
        }
        st.now  = m_design.numbers;
        st.from = m_design.numbers;
        st.to   = m_design.numbers;
        st.position.fill(constants::k_smoothing);
    }

    /// None stated.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: at a decay of 1 the tank rings on.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None stated.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The plate over `in` into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        for (std::size_t i = 0; i < k_n; ++i) {
            if (detail::differs(m_design.numbers[i], st.to[i])) { // from where it stands
                st.from[i]     = st.now[i];
                st.to[i]       = m_design.numbers[i];
                st.position[i] = 0;
            }
        }
        const std::size_t frames = std::min(in.size() / In, out.size() / Out);
        for (std::size_t n = 0; n < frames; ++n) {
            frame(st, in.data() + In * n, out.data() + Out * n);
        }
        return frames;
    }

  private:
    // Each line's length and capacity, the taps; the backing's size.
    std::size_t layout(state& st) const noexcept {
        const float rate_scale = m_design.fs / constants::k_reference_rate;
        const float excursion  = constants::k_max_depth * 0.001f * m_design.fs;
        st.excursion           = static_cast<S>(excursion);
        const auto scaled      = [rate_scale](std::size_t reference, std::size_t branch) {
            const float stretch = 1.0f + constants::k_branch_deviation * static_cast<float>(branch / 2);
            auto length = static_cast<std::size_t>(std::lround(static_cast<float>(reference) * stretch * rate_scale));
            length |= 1u;
            return std::max<std::size_t>(length, 2);
        };
        std::size_t total   = 0;
        const auto  reserve = [&total](line& l, std::size_t length, std::size_t headroom) {
            l.length               = length;
            const std::size_t need = detail::plate_reverb_ceiling(length + headroom);
            l.offset               = total;
            l.mask                 = need - 1;
            total += need;
        };
        const auto predelay_span = static_cast<std::size_t>(constants::k_max_predelay * m_design.fs) + 4;
        for (std::size_t n = 0; n < In; ++n) {
            reserve(st.predelay_line[n], predelay_span, 2);
        }
        const auto headroom = static_cast<std::size_t>(excursion) + 3;
        for (std::size_t b = 0; b < k_br; ++b) {
            for (std::size_t a = 0; a < 4; ++a) {
                reserve(st.diffusion[b][a], scaled(constants::k_diffusion[a], b), 2);
            }
            const auto& set = constants::k_tank[b % 2];
            reserve(st.ap1[b], scaled(set[0], b), headroom);
            reserve(st.delay1[b], scaled(set[1], b), 2);
            reserve(st.ap2[b], scaled(set[2], b), 2);
            reserve(st.delay2[b], scaled(set[3], b), 2);
            st.tap_lines[b * 3 + 0] = st.delay1[b];
            st.tap_lines[b * 3 + 1] = st.ap2[b];
            st.tap_lines[b * 3 + 2] = st.delay2[b];
        }
        for (std::size_t m = 0; m < Out; ++m) {
            for (std::size_t j = 0; j < taps; ++j) {
                const std::size_t branch = (m + constants::k_tap_steps[j]) % k_br;
                const std::size_t which  = branch * 3 + constants::k_tap_components[j];
                const line&       l      = st.tap_lines[which];
                const float       u =
                    detail::plate_reverb_fraction(constants::k_phi_fraction * static_cast<float>(m * taps + j + 1));
                st.outputs[m][j].line  = which;
                st.outputs[m][j].delay = 1 + static_cast<std::size_t>(u * static_cast<float>(l.length - 2));
                st.outputs[m][j].gain  = static_cast<S>(constants::k_tap_gain * constants::k_tap_signs[j]);
            }
        }
        return total;
    }

    // The spread: rotated Sylvester-Hadamard signs scaled by sqrt(2 / K).
    static void inject(state& st) noexcept {
        const std::size_t width = detail::plate_reverb_ceiling(k_br);
        const float       scale = std::sqrt(2.0f / static_cast<float>(k_br));
        for (std::size_t n = 0; n < In; ++n) {
            const std::size_t row      = n % width;
            const std::size_t rotation = n / width;
            for (std::size_t b = 0; b < k_br; ++b) {
                const std::size_t col = (b + rotation) % width;
                std::size_t       odd = row & col;
                std::size_t       pop = 0;
                for (; odd != 0; odd &= odd - 1) {
                    ++pop;
                }
                st.inject[n][b] = static_cast<S>((pop % 2 != 0) ? -scale : scale);
            }
        }
    }

    static S read(const state& st, const line& l, std::size_t delay) noexcept {
        return st.rings[l.offset + ((st.t - delay) & l.mask)];
    }

    static S read_fraction(const state& st, const line& l, S delay) noexcept {
        const auto whole = static_cast<std::size_t>(delay);
        const S    frac  = delay - static_cast<S>(whole);
        const S    a     = st.rings[l.offset + ((st.t - whole) & l.mask)];
        const S    b     = st.rings[l.offset + ((st.t - whole - 1) & l.mask)];
        return a + (b - a) * frac;
    }

    static void write(state& st, const line& l, S value) noexcept {
        st.rings[l.offset + (st.t & l.mask)] = value;
    }

    // Schroeder's allpass around a line at its length: (z^-L - g) / (1 - g z^-L).
    static S allpass(state& st, const line& l, S g, S x) noexcept {
        const S z = read(st, l, l.length);
        const S v = x + g * z;
        write(st, l, v);
        return z - g * v;
    }

    static S allpass_moved(state& st, const line& l, S g, S delay, S x) noexcept {
        const S z = read_fraction(st, l, delay);
        const S v = x + g * z;
        write(st, l, v);
        return z - g * v;
    }

    // A parabolic pseudo-sine of a phase, 0 to 1.
    static S lfo_shape(S phase) noexcept {
        if (phase < S(0.5)) {
            const S d = phase - S(0.25);
            return S(1) - S(16) * d * d;
        }
        const S d = phase - S(0.75);
        return S(16) * d * d - S(1);
    }

    // The ramp: each number from + (to - from)(i + 1) / 128 until it lands.
    static void tick_numbers(state& st) noexcept {
        for (std::size_t i = 0; i < k_n; ++i) {
            if (st.position[i] < constants::k_smoothing) {
                const S alpha = (static_cast<S>(st.position[i]) + S(1)) / static_cast<S>(constants::k_smoothing);
                st.now[i]     = st.from[i] + (st.to[i] - st.from[i]) * alpha;
                ++st.position[i];
            }
        }
    }

    // One frame: the input stage, the diffusion, the tank and the taps.
    void frame(state& st, const S* in, S* out) const noexcept {
        tick_numbers(st);
        const S fs        = static_cast<S>(m_design.fs);
        const S decay     = st.now[detail::plate_reverb_decay];
        const S damping   = st.now[detail::plate_reverb_damping];
        const S bandwidth = st.now[detail::plate_reverb_bandwidth];
        const S id1       = st.now[detail::plate_reverb_id1];
        const S id2       = st.now[detail::plate_reverb_id2];
        const S dd1       = st.now[detail::plate_reverb_dd1];
        const S dd2       = st.now[detail::plate_reverb_dd2];
        const S predelay  = st.now[detail::plate_reverb_predelay] * fs;
        const S depth     = std::min(st.now[detail::plate_reverb_depth] * static_cast<S>(0.001) * fs, st.excursion);
        const S rate      = m_design.mod_rate;

        std::array<S, In> pre{};
        for (std::size_t n = 0; n < In; ++n) {
            write(st, st.predelay_line[n], in[n]);
            const S delayed = read_fraction(st, st.predelay_line[n], predelay);
            st.bandwidth[n] = bandwidth * delayed + (S(1) - bandwidth) * st.bandwidth[n];
            pre[n]          = st.bandwidth[n];
        }

        std::array<S, k_br> branch_in{};
        for (std::size_t b = 0; b < k_br; ++b) {
            S s = S(0);
            for (std::size_t n = 0; n < In; ++n) {
                s += st.inject[n][b] * pre[n];
            }
            s            = allpass(st, st.diffusion[b][0], id1, s);
            s            = allpass(st, st.diffusion[b][1], id1, s);
            s            = allpass(st, st.diffusion[b][2], id2, s);
            s            = allpass(st, st.diffusion[b][3], id2, s);
            branch_in[b] = s;
        }

        // The tank's allpasses take their coefficients negated, as the paper's figure has them.
        for (std::size_t b = 0; b < k_br; ++b) {
            const std::size_t prev = (b + k_br - 1) % k_br;
            const S           fed  = branch_in[b] + decay * read(st, st.delay2[prev], st.delay2[prev].length);

            st.lfo_phase[b] += rate * st.lfo_factor[b] / fs;
            st.lfo_phase[b] -= std::floor(st.lfo_phase[b]);
            const S excursion = depth * lfo_shape(st.lfo_phase[b]);
            const S moved     = std::max(S(1), static_cast<S>(st.ap1[b].length) + excursion);

            S v = allpass_moved(st, st.ap1[b], -dd1, moved, fed);

            const S tapped = read(st, st.delay1[b], st.delay1[b].length);
            write(st, st.delay1[b], v);

            st.damping[b] = (S(1) - damping) * tapped + damping * st.damping[b];
            v             = st.damping[b] * decay;
            v             = allpass(st, st.ap2[b], -dd2, v);
            write(st, st.delay2[b], v);
        }

        for (std::size_t m = 0; m < Out; ++m) {
            S acc = S(0);
            for (const tap& t : st.outputs[m]) {
                acc += t.gain * read(st, st.tap_lines[t.line], t.delay);
            }
            out[m] = acc;
        }

        ++st.t;
    }

    design_type m_design;
};


/// A plate reverb as a host holds it.
template <typename S, std::size_t In, std::size_t Out, std::size_t Branches = 4>
using plate_reverb = host<plate_reverb_stage<S, In, Out, Branches>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t In, std::size_t Out, std::size_t Branches>
    struct is_stage<cattools::plate_reverb_stage<S, In, Out, Branches>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_PLATE_REVERB_H
