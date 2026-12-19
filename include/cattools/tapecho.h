/// @file tapecho.h
/// @brief `cattools::tapecho_stage`: tap.tapecho~, a tape echo of several playback heads whose
/// tape is storage the caller supplies.
///
/// tap.tapecho~, after TapTools' `tapecho.h` and `tape_loop.h` at a2b2260: the multi-head tape echo
/// of the Copicat and Space Echo school as its topology, from the published tape-echo models
/// (Arnardottir, Abel and Smith, "A Digital Model of the Echoplex Tape Delay", AES 125, 2008). One
/// record head writes the input, scaled by `input`, and the regeneration onto a tape; up to four
/// playback heads read it at their places along the path, each a `ratio` of the motor's `span` ms,
/// so a new span moves every head together, and its glide bends the pitch as a tape speed does.
/// Each head is read at its fraction of a frame by a 4-point Hermite read, set by its `level` and
/// placed by an equal-power `pan` with exact ends; the heads not heard (`heads` 0 to 4) still ramp.
/// One transport displaces every head together, `wow` and `flutter` two sines of a depth in ms and
/// a rate. The heads' sum returns through the wear, a one-pole low-pass at `darken` Hz, a swing
/// saturator tanh(d x) / d at `drive` and the normalized DC blocker, and `regen`, which may pass 1
/// while `drive` is above 0 and is held to 1 while it is 0, where the wear is linear and 1 sustains.
/// The outputs are the input and the heads' left and right, mixed at equal power, `mix` 0 the input
/// and 100 the heads exactly.
///
/// The tape is a catenae backing: `max_span` seconds of frames, at least 8, which the caller
/// supplies and a reset empties. A design whose `max_span` or rate needs another size is a new
/// reset with storage of its size. Every number but the transport's ramps over `smooth` ms; the
/// transport's are set at once.
///
/// Where it differs from TapTools, in `float` alone: a head's place on the tape is taken from its
/// whole frames and its fraction, where TapTools subtracts its delay from the write head's frame,
/// which in `float` would round the fraction away on a long tape; the wear's coefficient ramps with
/// `darken`, linearly between the two filters' coefficients, where TapTools computes it from the
/// ramped Hz each frame, as the `double` stage does; and the transport's phases are counts of 2^32
/// turns, where a `float` sum of 1.2 Hz at 48 kHz would drift. A frame calls `sin` twice for the
/// transport, `tanh` where driven, and `cos` and `sin` where a pan or the mix moves.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 1>` in; `port<S, 2>` out, left and right                                   |
/// | Backing    | the tape: `max_span` seconds of frames of `S`, at least 8, emptied at a reset        |
/// | Spec       | span 1 ms to the tape; heads 0 to 4, each a ratio of 0.001 to 1, a level, a pan -1  |
/// |            | to 1; regen 0 to 1.5; darken 20 Hz to 20 kHz; drive 0 and up; input; mix 0 to 100;   |
/// |            | wow and flutter, a depth in ms and a rate to 5 and 30 Hz; smoothing; `max_span` s    |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | none: the input itself is mixed in, nominal                                         |
/// | Tail       | endless: a regeneration past 1 sustains (`endless_tail`)                            |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0, or tape past 2^31      |
/// |            | frames, `out_of_range`                                                              |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TAPECHO_H
#define CATTOOLS_TAPECHO_H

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
#include "cattools/support/ramp.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// One playback head's attributes.
struct tapecho_head {
    double ratio = 1.0; ///< its place along the path, a fraction of the span, 0.001 to 1
    double level = 1.0; ///< linear, any sign; also its send into the regeneration
    double pan   = 0.0; ///< -1 left to 1 right, equal power
};


/// tap.tapecho~'s attributes, the Max object's defaults: four heads evenly along a 375 ms path.
struct tapecho_spec {
    static constexpr std::size_t most_heads = 4; ///< the heads it holds

    double                               span_ms = 375.0; ///< the delay of a head at ratio 1
    int                                  heads   = 4;     ///< the heads heard, the first ones, 0 to 4
    std::array<tapecho_head, most_heads> head{{{0.25}, {0.5}, {0.75}, {1.0}}}; ///< each head
    double                               regen      = 0.35;                    ///< into the record head, 0 to 1.5
    double                               darken     = 4000.0;  ///< Hz of the wear's low-pass, 20 to 20000
    double                               drive      = 0.5;     ///< the record head's saturation, 0 and up
    double                               input      = 1.0;     ///< the input's level into the record head
    double                               mix        = 35.0;    ///< 0 the input to 100 the heads
    double                               wow_ms     = 0.4;     ///< the wow's depth, ms of tape
    double                               wow_hz     = 1.2;     ///< its rate, to 5 Hz
    double                               flutter_ms = 0.03;    ///< the flutter's depth
    double                               flutter_hz = 11.0;    ///< its rate, to 30 Hz
    double                               smooth     = 20.0;    ///< ms a change takes
    double                               max_span   = 4.0;     ///< seconds of tape, at least 0.001
    double                               rate_hz    = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr tapecho_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &tapecho_spec::rate_hz, value);
    }
};


namespace detail {

    constexpr double k_tapecho_min_span_ms  = 1.0;                          // below this a comb, not an echo
    constexpr double k_tapecho_min_ratio    = 0.001;                        // a head at the record head is not a head
    constexpr double k_tapecho_regen_driven = 1.5;                          // past unity, bounded by the saturator
    constexpr double k_tapecho_regen_linear = 1.0;                          // drive 0: 1 sustains and cannot grow
    constexpr double k_tapecho_min_read     = 2.5;                          // the Hermite read's least delay, frames
    constexpr double k_tapecho_dark_floor   = 20.0;                         // the wear's band
    constexpr double k_tapecho_dark_ceil    = 20000.0;                      // and its top
    constexpr double k_tapecho_wow_max      = 5.0;                          // wow lives below a few Hz
    constexpr double k_tapecho_flutter_max  = 30.0;                         // flutter above it, below audio rate
    constexpr double k_tapecho_dc_r         = 0.999;                        // the wear's DC blocker's pole
    constexpr double k_tapecho_dc_norm      = (1.0 + k_tapecho_dc_r) * 0.5; // its gain at Nyquist, 1

} // namespace detail


/// tap.tapecho~'s numbers at one rate, in S.
template <typename S>
struct tapecho_design {
    static constexpr std::size_t heads_held = tapecho_spec::most_heads; ///< the heads it holds

    std::array<S, heads_held> ratio;         ///< 0.001 to 1
    std::array<S, heads_held> level;         ///< linear
    std::array<S, heads_held> pan;           ///< -1 to 1
    S                         span_ms;       ///< 1 ms to the tape
    S                         regen;         ///< 0 to 1.5
    S                         darken;        ///< Hz
    S                         pole;          ///< the wear's coefficient at `darken`
    S                         drive;         ///< 0 and up
    S                         input;         ///< linear
    S                         mix;           ///< 0 to 100
    S                         wow_depth;     ///< ms
    S                         wow_rate;      ///< Hz
    S                         flutter_depth; ///< ms
    S                         flutter_rate;  ///< Hz
    S                         rate;          ///< frames per second
    std::uint32_t             wow_step;      ///< the wow's turn a frame, of 2^32, in `float`
    std::uint32_t             flutter_step;  ///< the flutter's
    std::uint32_t             capacity;      ///< the tape's frames
    std::uint32_t             ramp_frames;   ///< frames a change takes
    std::uint32_t             heads;         ///< the heads heard

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0 or the tape passes 2^31 frames. Values are held
    /// to their ranges.
    static catenae::expected<tapecho_design, catenae::status> from_spec(const tapecho_spec& spec) noexcept;
};


/// tap.tapecho~: one tape, one transport, one wear, four playback heads; mono in, stereo out.
template <typename S>
class tapecho_stage : public catenae::one_to_one {
    static_assert(std::is_floating_point<S>::value, "cattools: tap.tapecho~ is float or double");
    static constexpr bool        k_double = std::is_same<S, double>::value;
    static constexpr std::size_t k_heads  = tapecho_spec::most_heads;

  public:
    using input_port    = catenae::port<S, 1>;   ///< what is recorded
    using output_port   = catenae::port<S, 2>;   ///< left and right
    using workspace     = catenae::no_workspace; ///< nothing
    using backing_value = S;                     ///< the tape's values
    using sample_type   = S;                     ///< its type
    using design_type   = tapecho_design<S>;     ///< what it runs
    using spec_type     = tapecho_spec;          ///< what a design is made from

    static constexpr bool is_in_place       = false;
    static constexpr bool has_exact_latency = false; ///< the heads are the effect

    /// One head's memory: its ramps and its pan's two gains.
    struct head {
        coefficient_ramp<S, 1> ratio;   ///< 0.001 to 1
        coefficient_ramp<S, 1> level;   ///< linear
        coefficient_ramp<S, 1> pan;     ///< -1 to 1
        S                      pan_for; ///< the pan the gains are for
        S                      left;    ///< its cosine
        S                      right;   ///< its sine
    };

    /// The stage's memory: the tape's view, the heads, the ramps, the transport and the wear.
    struct state {
        S*                        tape;          ///< the backing; null until reset
        std::uint32_t             capacity;      ///< its frames
        std::uint32_t             write;         ///< the record head's frame
        std::array<head, k_heads> heads;         ///< each playback head
        coefficient_ramp<S, 1>    span_ms;       ///< the motor
        coefficient_ramp<S, 1>    regen;         ///< into the record head
        coefficient_ramp<S, 1>    darken;        ///< Hz
        coefficient_ramp<S, 1>    pole;          ///< the wear's coefficient, in `float`
        coefficient_ramp<S, 1>    drive;         ///< the saturation
        coefficient_ramp<S, 1>    input;         ///< the input's level
        coefficient_ramp<S, 1>    mix;           ///< 0 to 100
        S                         wow_phase;     ///< turns, 0 to 1, in `double`
        S                         flutter_phase; ///< turns, 0 to 1, in `double`
        std::uint32_t             wow_turn;      ///< turns of 2^32, in `float`
        std::uint32_t             flutter_turn;  ///< turns of 2^32, in `float`
        S                         shade_for;     ///< the Hz `a` is for, in `double`
        S                         a;             ///< the low-pass's coefficient, in `double`
        S                         low;           ///< the low-pass's
        S                         dc_in;         ///< the blocker's input before
        S                         dc_out;        ///< and its output
        S                         mix_for;       ///< the mix the two gains are for
        S                         dry;           ///< its cosine
        S                         wet;           ///< its sine
    };

    /// The echo of `design`.
    explicit tapecho_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The echo of `spec` at its rate, or the designer's status. Outside the audio path.
    static catenae::expected<tapecho_stage, catenae::status> from_spec(const tapecho_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return tapecho_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call: every number but the transport's ramped to, the heads
    /// heard and the transport at once.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// None, nominal: the input itself is mixed in.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: a regeneration past 1 sustains.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The tape's frames.
    std::size_t backing_size() const noexcept {
        return m_design.capacity;
    }

    /// Binds `tape`, empties it, and rests: the record head at the start, the transport at phase 0,
    /// the wear empty, every number at the design's.
    void reset(state& st, catenae::span<S> tape) const noexcept {
        const std::size_t size = backing_size();
        for (std::size_t i = 0; i < size; ++i) {
            tape[i] = S(0);
        }
        st          = state{};
        st.tape     = tape.data();
        st.capacity = m_design.capacity;
        for (std::size_t j = 0; j < k_heads; ++j) {
            head& h = st.heads[j];
            h.ratio.snap({m_design.ratio[j]});
            h.level.snap({m_design.level[j]});
            h.pan.snap({m_design.pan[j]});
            h.pan_for = S(-2);
        }
        st.span_ms.snap({m_design.span_ms});
        st.regen.snap({m_design.regen});
        st.darken.snap({m_design.darken});
        st.pole.snap({m_design.pole});
        st.drive.snap({m_design.drive});
        st.input.snap({m_design.input});
        st.mix.snap({m_design.mix});
        st.shade_for = m_design.darken;
        st.a         = m_design.pole;
        st.mix_for   = S(-1);
    }

    /// Each frame: the heads read onto the two outputs, their sum worn and recorded with the input,
    /// and the input mixed in.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        follow(st);
        const std::size_t frames = std::min(in.size(), out.size() / 2);
        for (std::size_t f = 0; f < frames; ++f) {
            frame(st, in[f], out[2 * f], out[2 * f + 1]);
        }
        return frames;
    }

  private:
    // Every ramp toward the design's numbers.
    void follow(state& st) const noexcept {
        const std::uint32_t n = m_design.ramp_frames;
        for (std::size_t j = 0; j < k_heads; ++j) {
            st.heads[j].ratio.follow({m_design.ratio[j]}, n);
            st.heads[j].level.follow({m_design.level[j]}, n);
            st.heads[j].pan.follow({m_design.pan[j]}, n);
        }
        st.span_ms.follow({m_design.span_ms}, n);
        st.regen.follow({m_design.regen}, n);
        st.darken.follow({m_design.darken}, n);
        st.pole.follow({m_design.pole}, n);
        st.drive.follow({m_design.drive}, n);
        st.input.follow({m_design.input}, n);
        st.mix.follow({m_design.mix}, n);
    }

    // The transport's displacement in frames, then its phases one frame on: TapTools' wow_flutter.
    // In `float` a phase is a count of 2^32 turns, which steps exactly where a float's sum would
    // round each step by up to 1/400th of itself.
    S transport(state& st) const noexcept {
        const S two_pi = static_cast<S>(2.0 * detail::k_pi);
        S       wow_at = S(0);
        S       flt_at = S(0);
        if constexpr (k_double) {
            wow_at = st.wow_phase;
            flt_at = st.flutter_phase;
            st.wow_phase += m_design.wow_rate / m_design.rate;
            st.wow_phase -= std::floor(st.wow_phase);
            st.flutter_phase += m_design.flutter_rate / m_design.rate;
            st.flutter_phase -= std::floor(st.flutter_phase);
        }
        else {
            const S of_turns = S(1) / S(4294967296.0);
            wow_at           = static_cast<S>(st.wow_turn) * of_turns;
            flt_at           = static_cast<S>(st.flutter_turn) * of_turns;
            st.wow_turn += m_design.wow_step; // unsigned: a turn wraps
            st.flutter_turn += m_design.flutter_step;
        }
        const S wow     = m_design.wow_depth * S(0.001) * m_design.rate * std::sin(two_pi * wow_at);
        const S flutter = m_design.flutter_depth * S(0.001) * m_design.rate * std::sin(two_pi * flt_at);
        return wow + flutter;
    }

    // The tape `d` frames behind the record head, by TapTools' 4-point Hermite read.
    static S read(const state& st, S d) noexcept {
        const auto n    = static_cast<long>(st.capacity);
        long       base = 0;
        S          frac = S(0);
        if constexpr (k_double) {
            const S pos  = static_cast<S>(st.write) - d;
            const S fpos = std::floor(pos);
            frac         = pos - fpos;
            base         = static_cast<long>(fpos);
        }
        else { // whole frames and the fraction apart, which a long tape's frame would round away
            const S whole = std::ceil(d);
            frac          = whole - d;
            base          = static_cast<long>(st.write) - static_cast<long>(whole);
        }
        const auto at  = [&](long i) { return st.tape[static_cast<std::size_t>(((i % n) + n) % n)]; };
        const S    xm1 = at(base - 1);
        const S    x0  = at(base);
        const S    x1  = at(base + 1);
        const S    x2  = at(base + 2);
        const S    c   = (x1 - xm1) * S(0.5);
        const S    v   = x0 - x1;
        const S    w   = c + v;
        const S    a   = w + v + (x2 - x0) * S(0.5);
        const S    b   = w + a;
        return (((a * frac - b) * frac + c) * frac + x0);
    }

    // One head's frame: its ramps on, then, where heard, its read placed onto the outputs and
    // returned at its level for the regeneration.
    S play(state& st, std::size_t j, S span, S offset, S& left, S& right) const noexcept {
        head& h = st.heads[j];
        h.ratio.tick();
        h.level.tick();
        h.pan.tick();
        if (j >= m_design.heads) { // muted, not frozen
            return S(0);
        }
        const S at  = span * h.ratio.current[0] - offset;
        const S d   = std::clamp(at, static_cast<S>(detail::k_tapecho_min_read), static_cast<S>(st.capacity) - S(2));
        const S g   = h.level.current[0] * read(st, d);
        const S pan = h.pan.current[0];
        if (pan <= S(-1)) {
            left += g;
        }
        else if (pan >= S(1)) {
            right += g;
        }
        else {
            if (detail::differs(pan, h.pan_for)) {
                const S theta = (pan + S(1)) * S(0.25) * static_cast<S>(detail::k_pi);
                h.pan_for     = pan;
                h.left        = std::cos(theta);
                h.right       = std::sin(theta);
            }
            left += h.left * g;
            right += h.right * g;
        }
        return g;
    }

    // The wear: the one-pole low-pass, the swing saturator and the normalized DC blocker.
    S wear(state& st, S x, S drive) const noexcept {
        S a = st.pole.current[0];
        if constexpr (k_double) {
            const S hz = st.darken.current[0];
            if (detail::differs(hz, st.shade_for)) {
                st.shade_for = hz;
                st.a         = 1.0 - std::exp(-2.0 * detail::k_pi * hz / m_design.rate);
            }
            a = st.a;
        }
        st.low += a * (x - st.low);
        const S sat = drive > S(0) ? std::tanh(drive * st.low) / drive : st.low;
        const S y   = static_cast<S>(detail::k_tapecho_dc_norm) * (sat - st.dc_in)
                    + static_cast<S>(detail::k_tapecho_dc_r) * st.dc_out;
        st.dc_in  = sat;
        st.dc_out = std::abs(y) < S(1e-15) ? S(0) : y;
        return st.dc_out;
    }

    // The input and the heads at equal power, the ends exact.
    static void mixed(state& st, S mix, S x, S left, S right, S& out_left, S& out_right) noexcept {
        if (mix <= S(0)) {
            out_left  = x;
            out_right = x;
            return;
        }
        if (mix >= S(100)) {
            out_left  = left;
            out_right = right;
            return;
        }
        if (detail::differs(mix, st.mix_for)) {
            const S theta = mix * S(0.01) * (static_cast<S>(detail::k_pi) * S(0.5));
            st.mix_for    = mix;
            st.dry        = std::cos(theta);
            st.wet        = std::sin(theta);
        }
        out_left  = st.dry * x + st.wet * left;
        out_right = st.dry * x + st.wet * right;
    }

    // One frame, in TapTools' order.
    void frame(state& st, S x, S& out_left, S& out_right) const noexcept {
        for (auto* r : {&st.span_ms, &st.regen, &st.darken, &st.pole, &st.drive, &st.input, &st.mix}) {
            r->tick();
        }
        const S span   = st.span_ms.current[0] * S(0.001) * m_design.rate;
        const S drive  = st.drive.current[0];
        const S offset = transport(st);
        S       left   = S(0);
        S       right  = S(0);
        S       sum    = S(0);
        for (std::size_t j = 0; j < k_heads; ++j) {
            sum += play(st, j, span, offset, left, right);
        }
        const S most  = static_cast<S>(drive > S(0) ? detail::k_tapecho_regen_driven : detail::k_tapecho_regen_linear);
        const S regen = std::min(st.regen.current[0], most);
        st.tape[st.write] = st.input.current[0] * x + regen * wear(st, sum, drive);
        st.write          = st.write + 1u == st.capacity ? 0u : st.write + 1u;
        mixed(st, st.mix.current[0], x, left, right, out_left, out_right);
    }

    design_type m_design;
};


template <typename S>
catenae::expected<tapecho_design<S>, catenae::status> tapecho_design<S>::from_spec(const tapecho_spec& spec) noexcept {
    const double rate   = spec.rate_hz;
    bool         finite = std::isfinite(spec.span_ms) && std::isfinite(spec.regen) && std::isfinite(spec.darken)
                  && std::isfinite(spec.drive) && std::isfinite(spec.input) && std::isfinite(spec.mix)
                  && std::isfinite(spec.wow_ms) && std::isfinite(spec.wow_hz) && std::isfinite(spec.flutter_ms)
                  && std::isfinite(spec.flutter_hz) && std::isfinite(spec.smooth) && std::isfinite(spec.max_span)
                  && std::isfinite(rate);
    for (const tapecho_head& h : spec.head) {
        finite = finite && std::isfinite(h.ratio) && std::isfinite(h.level) && std::isfinite(h.pan);
    }
    if (!finite) {
        return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
    }
    if (!(rate > 0.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    const double frames =
        std::max(8.0, std::ceil(std::max(detail::k_tapecho_min_span_ms * 0.001, spec.max_span) * rate));
    if (!(frames <= 2147483648.0)) {
        return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
    }
    const double most_ms = frames * 1000.0 / rate;
    const double hz      = std::clamp(spec.darken, detail::k_tapecho_dark_floor, detail::k_tapecho_dark_ceil);

    tapecho_design d{};
    d.rate          = static_cast<S>(rate);
    d.capacity      = static_cast<std::uint32_t>(frames);
    d.ramp_frames   = ramp_frames_of(std::max(0.0, spec.smooth), rate);
    d.heads         = static_cast<std::uint32_t>(std::clamp(spec.heads, 0, static_cast<int>(heads_held)));
    d.span_ms       = static_cast<S>(std::clamp(spec.span_ms, detail::k_tapecho_min_span_ms, most_ms));
    d.regen         = static_cast<S>(std::clamp(spec.regen, 0.0, detail::k_tapecho_regen_driven));
    d.darken        = static_cast<S>(hz);
    d.pole          = static_cast<S>(1.0 - std::exp(-2.0 * detail::k_pi * hz / rate));
    d.drive         = static_cast<S>(std::max(0.0, spec.drive));
    d.input         = static_cast<S>(spec.input);
    d.mix           = static_cast<S>(std::clamp(spec.mix, 0.0, 100.0));
    d.wow_depth     = static_cast<S>(std::max(0.0, spec.wow_ms));
    d.wow_rate      = static_cast<S>(std::clamp(spec.wow_hz, 0.0, detail::k_tapecho_wow_max));
    d.flutter_depth = static_cast<S>(std::max(0.0, spec.flutter_ms));
    d.flutter_rate  = static_cast<S>(std::clamp(spec.flutter_hz, 0.0, detail::k_tapecho_flutter_max));
    const auto step = [rate](double turns_per_second) {
        return static_cast<std::uint32_t>(std::llround(turns_per_second / rate * 4294967296.0) & 0xffffffffLL);
    };
    d.wow_step     = step(static_cast<double>(d.wow_rate));
    d.flutter_step = step(static_cast<double>(d.flutter_rate));
    for (std::size_t j = 0; j < heads_held; ++j) {
        d.ratio[j] = static_cast<S>(std::clamp(spec.head[j].ratio, detail::k_tapecho_min_ratio, 1.0));
        d.level[j] = static_cast<S>(spec.head[j].level);
        d.pan[j]   = static_cast<S>(std::clamp(spec.head[j].pan, -1.0, 1.0));
    }
    return d;
}


/// tap.tapecho~ as a host holds it, prepared with its tape's storage.
template <typename S>
using tapecho = host<tapecho_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::tapecho_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_TAPECHO_H
