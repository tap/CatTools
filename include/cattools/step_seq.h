/// @file step_seq.h
/// @brief `cattools::trigger_row_stage` and `cattools::note_row_stage`: the step sequencers
/// tap.808.seq~ and tap.303.seq~, stages over a phase.
///
/// tap.808.seq~ and tap.303.seq~, carried from TapTools' `step_seq.h` at a2b2260. A row is clocked
/// by a phase, the input's channel, 0 to 1 a cycle of the pattern (phasor~ in Max), and holds no
/// clock of its own: the step is floor(phase × length), the phase wrapped into [0, 1), and a step
/// is entered where it differs from the frame before's, so a phase that jumps, scrubs or runs
/// backward is followed, and rows driven by one phase stay together, a different length off the
/// same phase being polymeter. Swing, 0 to 1, starts each odd step late by up to half a step (2/3
/// is the triplet shuffle); a step's position runs 0 to 1 over its swung span.
///
/// The trigger row, tap.808.seq~, writes an impulse where a step with a velocity above 0 is
/// entered, its height the velocity, the TR-808 voices' accent bus (`tr808::`'s rising edge through
/// 1e-3), held for `pulse` ms where that is above 0. The note row, tap.303.seq~, writes the TB-303
/// voice's two inputs, the pitch as a MIDI note, held between notes, and the gate, 1 plain and 2
/// accented, opened where a step with its gate is entered and closed at half its span (Open303's
/// step length of 0.5), except where the next step slides in, which holds it through the boundary
/// so the voice glides without a new note; a slide after a rest is a plain note. Pitch is the
/// step's plus the transpose.
///
/// The pattern, up to 64 steps, is the design, and with it when a new one takes over: `now`, from
/// the next call, as an edit does in TapTools; or, as its `recall` arms a stored slot, where the
/// next step is entered (`step`) or step 0 (`cycle`, TapTools' default), the frame re-derived
/// against the new pattern's length. The stage holds the pattern in play in its state and takes
/// the design's where they differ and its moment comes. TapTools' sixteen slots are a control
/// thread's, not the audio's: `seq_slots` stores and recalls specs. An edit while a recall waits
/// edits the pattern that waits, where TapTools edits the one playing. In `double` every expression
/// is TapTools'; in `float` the same in `float`.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, 1>` in, the phase; out `port<S, 1>`, the trigger, or `port<S, 2>`, the pitch |
/// |          | and the gate                                                                          |
/// | Spec     | length 1 to 64, the steps, swing 0 to 1, when a pattern takes over, mute; the trigger |
/// |          | row's pulse ms; the note row's transpose                                              |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | none                                                                                  |
/// | Tail     | endless: the output follows the phase, not the input's energy (`endless_tail`)        |
/// | Refused  | a number not finite, `invalid_argument`; a rate not above 0, `out_of_range`           |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_STEP_SEQ_H
#define CATTOOLS_STEP_SEQ_H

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
#include "cattools/support/design_view.h"
#include "cattools/support/numbers.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE

/// Steps a pattern holds.
inline constexpr int seq_max_steps = 64;


/// When a new pattern takes over from the one playing.
enum class seq_apply : int {
    now,   ///< from the next call: an edit
    step,  ///< where the next step is entered
    cycle, ///< where step 0 is entered: TapTools' recall
};


/// One trigger step.
struct trigger_step {
    double velocity = 0.0; ///< 0 is a rest; held to 1
};


/// One note step.
struct note_step {
    double pitch  = 45.0;  ///< MIDI note, A2 the 303's home
    bool   gate   = false; ///< sounds
    bool   accent = false; ///< a gate of 2
    bool   slide  = false; ///< approached legato from the step before
};


/// tap.808.seq~'s attributes and pattern.
struct trigger_row_spec {
    int                                     length = 16;              ///< steps, 1 to 64
    std::array<trigger_step, seq_max_steps> steps{};                  ///< the pattern
    double                                  swing   = 0.0;            ///< 0 to 1
    seq_apply                               apply   = seq_apply::now; ///< when this pattern takes over
    double                                  pulse   = 0.0;            ///< ms an impulse holds; 0 is a frame
    bool                                    mute    = false;          ///< silence, the clock running
    double                                  rate_hz = 48000.0;        ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr trigger_row_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &trigger_row_spec::rate_hz, value);
    }
};


/// tap.303.seq~'s attributes and pattern.
struct note_row_spec {
    int                                  length = 16;                ///< steps, 1 to 64
    std::array<note_step, seq_max_steps> steps{};                    ///< the pattern
    double                               swing     = 0.0;            ///< 0 to 1
    seq_apply                            apply     = seq_apply::now; ///< when this pattern takes over
    double                               transpose = 0.0;            ///< semitones
    bool                                 mute      = false;          ///< the gate shut, the clock running
    double                               rate_hz   = 48000.0;        ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr note_row_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &note_row_spec::rate_hz, value);
    }
};


/// TapTools' sixteen slots, on the control thread: a pattern stored from a spec and recalled
/// into one, to be set on the host.
template <typename Spec>
class seq_slots {
  public:
    static constexpr int slots = 16; ///< as TapTools has

    /// `spec`'s pattern into `slot`, 0 to 15; nothing where it is outside.
    void store(int slot, const Spec& spec) noexcept {
        if (slot >= 0 && slot < slots) {
            m_length[static_cast<std::size_t>(slot)] = spec.length;
            m_steps[static_cast<std::size_t>(slot)]  = spec.steps;
        }
    }

    /// `spec` with `slot`'s pattern, taking over at `when`; `spec` where the slot is outside.
    Spec recall(int slot, Spec spec, seq_apply when = seq_apply::cycle) const noexcept {
        if (slot >= 0 && slot < slots) {
            spec.length = m_length[static_cast<std::size_t>(slot)];
            spec.steps  = m_steps[static_cast<std::size_t>(slot)];
            spec.apply  = when;
        }
        return spec;
    }

  private:
    std::array<int, slots> m_length = [] {
        std::array<int, slots> a{};
        a.fill(16);
        return a;
    }();
    std::array<decltype(Spec{}.steps), slots> m_steps{};
};


namespace detail {

    /// A pattern in S: its length and steps.
    template <typename Step>
    struct pattern {
        int                             length; ///< 1 to 64
        std::array<Step, seq_max_steps> steps;  ///< the steps
    };

    template <typename Step>
    bool operator==(const pattern<Step>& a, const pattern<Step>& b) noexcept {
        if (a.length != b.length) {
            return false;
        }
        for (std::size_t i = 0; i < seq_max_steps; ++i) {
            if (!(a.steps[i] == b.steps[i])) {
                return false;
            }
        }
        return true;
    }

    /// A step the engine is in, whether the frame entered it, and how far through its span.
    template <typename S>
    struct tick {
        bool entered;
        int  index;
        S    pos;
    };

    /// The engine's memory: the pattern in play and the step the frame before was in.
    template <typename Step>
    struct clock {
        pattern<Step> play; ///< the pattern in play
        int           prev; ///< the step of the frame before, or -1
    };

    template <typename S>
    S wrap(S p) noexcept {
        p -= std::floor(p);
        return (p < S(0) || p >= S(1)) ? S(0) : p;
    }

    /// The swung start of step `k`, in phase.
    template <typename S>
    S start(int k, int length, S swing) noexcept {
        const S late = (k & 1) ? swing * S(0.5) : S(0);
        return (static_cast<S>(k) + late) / static_cast<S>(length);
    }

    template <typename S>
    int derive(S phase, int length, S swing) noexcept {
        const S u = wrap(phase) * static_cast<S>(length);
        int     k = std::min(static_cast<int>(u), length - 1);
        // An odd step's start is late: its first swing / 2 belongs to the step before.
        if ((k & 1) && (u - static_cast<S>(k)) < swing * S(0.5)) {
            --k;
        }
        return k;
    }

    template <typename S>
    S position(S phase, int k, int length, S swing) noexcept {
        const S b0   = start(k, length, swing);
        const S b1   = (k + 1 < length) ? start(k + 1, length, swing) : S(1);
        const S span = b1 - b0;
        if (span <= S(0)) {
            return S(0);
        }
        return std::clamp((wrap(phase) - b0) / span, S(0), S(1));
    }

    /// One frame of the engine: the step `phase` is in, the waiting pattern taken where its
    /// moment comes and the frame derived again against it.
    template <typename S, typename Step>
    tick<S> step(clock<Step>& c, const pattern<Step>& next, bool waiting, seq_apply when, S swing, S phase) noexcept {
        int     k = derive(phase, c.play.length, swing);
        tick<S> t{k != c.prev, 0, S(0)};
        if (t.entered && waiting && (when == seq_apply::step || k == 0) && !(c.play == next)) {
            c.play = next;
            k      = derive(phase, c.play.length, swing);
        }
        c.prev  = k;
        t.index = k;
        t.pos   = position(phase, k, c.play.length, swing);
        return t;
    }

} // namespace detail


// ---- tap.808.seq~ ----------------------------------------------------------------------------

/// One trigger step in S.
template <typename S>
struct trigger_row_step {
    S velocity; ///< 0 to 1

    friend bool operator==(const trigger_row_step& a, const trigger_row_step& b) noexcept {
        return !detail::differs(a.velocity, b.velocity);
    }
};


/// The trigger row's numbers, in S.
template <typename S>
struct trigger_row_design {
    detail::pattern<trigger_row_step<S>> pattern;      ///< the pattern to play
    seq_apply                            apply;        ///< when it takes over
    S                                    swing;        ///< 0 to 1
    std::int32_t                         pulse_frames; ///< frames an impulse holds, at least 1
    bool                                 mute;         ///< silence

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<trigger_row_design, catenae::status> from_spec(const trigger_row_spec& spec) noexcept {
        const double rate = spec.rate_hz;
        if (!(std::isfinite(spec.swing) && std::isfinite(spec.pulse) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        for (const trigger_step& s : spec.steps) {
            if (!std::isfinite(s.velocity)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        trigger_row_design d{};
        d.pattern.length = std::clamp(spec.length, 1, seq_max_steps);
        for (std::size_t i = 0; i < seq_max_steps; ++i) {
            d.pattern.steps[i].velocity = static_cast<S>(std::clamp(spec.steps[i].velocity, 0.0, 1.0));
        }
        d.apply = spec.apply;
        d.swing = static_cast<S>(std::clamp(spec.swing, 0.0, 1.0));
        // TapTools' rounding of the pulse, against a rate of at least 1.
        const double ms = std::max(spec.pulse, 0.0);
        d.pulse_frames  = std::max(1, static_cast<int>(std::lround(ms * 0.001 * std::max(rate, 1.0))));
        d.mute          = spec.mute;
        return d;
    }
};


/// tap.808.seq~: a drum row's triggers over a phase.
template <typename S>
class trigger_row_stage : public catenae::one_to_one {
  public:
    using input_port                                  = catenae::port<S, 1>;   ///< the phase
    using output_port                                 = catenae::port<S, 1>;   ///< the trigger
    using workspace                                   = catenae::no_workspace; ///< nothing
    using sample_type                                 = S;                     ///< its type
    using design_type                                 = trigger_row_design<S>; ///< what it runs
    using spec_type                                   = trigger_row_spec;      ///< what a design is made from
    static constexpr bool           is_in_place       = true;
    static constexpr bool           has_exact_latency = true;
    static constexpr catenae::ratio exact_latency{0, 1}; ///< none

    /// The stage's memory.
    struct state {
        detail::clock<trigger_row_step<S>> clock; ///< the pattern in play, the step before
        std::int32_t                       hold;  ///< frames of impulse left
        S                                  level; ///< its height
    };

    /// A row of `design`, which the caller keeps: the stage views it.
    explicit trigger_row_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// A temporary design: refused, the view would outlive it.
    explicit trigger_row_stage(const design_type&&) = delete;

    /// The row of `spec` at its rate, its design written into `storage`, which the stage views; or
    /// the designer's status. Outside the audio path.
    static catenae::expected<trigger_row_stage, catenae::status> from_spec(const trigger_row_spec& spec,
                                                                           design_type&            storage) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        storage = *design;
        return trigger_row_stage(storage);
    }

    /// The design it plays or waits to.
    const design_type& design() const noexcept {
        return m_design.get();
    }

    /// A new design from the next call; its pattern at its moment.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// A temporary design: refused.
    void set_design(const design_type&&) = delete;

    /// At rest, playing the design's pattern, its next frame entering a step.
    void reset(state& st) const noexcept {
        st            = state{};
        st.clock.play = m_design.get().pattern;
        st.clock.prev = -1;
    }

    /// None.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: it follows the phase.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// Endless: it follows the phase.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The triggers of the phase `in` into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames  = std::min(in.size(), out.size());
        const bool        waiting = !(st.clock.play == m_design.get().pattern);
        if (waiting && m_design.get().apply == seq_apply::now) {
            st.clock.play = m_design.get().pattern;
        }
        const bool pending = waiting && m_design.get().apply != seq_apply::now;
        for (std::size_t n = 0; n < frames; ++n) {
            const auto t = detail::step(st.clock, m_design.get().pattern, pending, m_design.get().apply,
                                        m_design.get().swing, in[n]);
            if (t.entered) {
                const S v = st.clock.play.steps[static_cast<std::size_t>(t.index)].velocity;
                if (v > S(0)) {
                    st.level = v;
                    st.hold  = m_design.get().pulse_frames;
                }
            }
            S y = S(0);
            if (st.hold > 0) {
                --st.hold;
                y = st.level;
            }
            out[n] = m_design.get().mute ? S(0) : y;
        }
        return frames;
    }

  private:
    design_view<design_type> m_design;
};


// ---- tap.303.seq~ ----------------------------------------------------------------------------

/// One note step in S.
template <typename S>
struct note_row_step {
    S    pitch;  ///< MIDI note
    bool gate;   ///< sounds
    bool accent; ///< a gate of 2
    bool slide;  ///< legato from the step before

    friend bool operator==(const note_row_step& a, const note_row_step& b) noexcept {
        return !detail::differs(a.pitch, b.pitch) && a.gate == b.gate && a.accent == b.accent && a.slide == b.slide;
    }
};


/// The note row's numbers, in S.
template <typename S>
struct note_row_design {
    detail::pattern<note_row_step<S>> pattern;   ///< the pattern to play
    seq_apply                         apply;     ///< when it takes over
    S                                 swing;     ///< 0 to 1
    S                                 transpose; ///< semitones
    bool                              mute;      ///< the gate shut

    /// The design of `spec` at its rate, or `invalid_argument` where a number is not finite and
    /// `out_of_range` where the rate is not above 0. Values are held to their ranges.
    static catenae::expected<note_row_design, catenae::status> from_spec(const note_row_spec& spec) noexcept {
        const double rate = spec.rate_hz;
        if (!(std::isfinite(spec.swing) && std::isfinite(spec.transpose) && std::isfinite(rate))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        for (const note_step& s : spec.steps) {
            if (!std::isfinite(s.pitch)) {
                return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
            }
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        note_row_design d{};
        d.pattern.length = std::clamp(spec.length, 1, seq_max_steps);
        for (std::size_t i = 0; i < seq_max_steps; ++i) {
            const note_step& s = spec.steps[i];
            d.pattern.steps[i] = {static_cast<S>(s.pitch), s.gate, s.accent, s.slide};
        }
        d.apply     = spec.apply;
        d.swing     = static_cast<S>(std::clamp(spec.swing, 0.0, 1.0));
        d.transpose = static_cast<S>(spec.transpose);
        d.mute      = spec.mute;
        return d;
    }
};


/// tap.303.seq~: a bass line's pitch and gate over a phase.
template <typename S>
class note_row_stage : public catenae::one_to_one {
  public:
    using input_port                                  = catenae::port<S, 1>;   ///< the phase
    using output_port                                 = catenae::port<S, 2>;   ///< the pitch, then the gate
    using workspace                                   = catenae::no_workspace; ///< nothing
    using sample_type                                 = S;                     ///< its type
    using design_type                                 = note_row_design<S>;    ///< what it runs
    using spec_type                                   = note_row_spec;         ///< what a design is made from
    static constexpr bool           is_in_place       = false;
    static constexpr bool           has_exact_latency = true;
    static constexpr catenae::ratio exact_latency{0, 1}; ///< none

    /// The stage's memory.
    struct state {
        detail::clock<note_row_step<S>> clock; ///< the pattern in play, the step before
        S                               pitch; ///< the pitch held
        S                               gate;  ///< 0, 1 or 2
    };

    /// A row of `design`, which the caller keeps: the stage views it.
    explicit note_row_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// A temporary design: refused, the view would outlive it.
    explicit note_row_stage(const design_type&&) = delete;

    /// The row of `spec` at its rate, its design written into `storage`, which the stage views; or
    /// the designer's status. Outside the audio path.
    static catenae::expected<note_row_stage, catenae::status> from_spec(const note_row_spec& spec,
                                                                        design_type&         storage) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        storage = *design;
        return note_row_stage(storage);
    }

    /// The design it plays or waits to.
    const design_type& design() const noexcept {
        return m_design.get();
    }

    /// A new design from the next call; its pattern at its moment.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// A temporary design: refused.
    void set_design(const design_type&&) = delete;

    /// At rest, the gate shut, the pitch A2, playing the design's pattern.
    void reset(state& st) const noexcept {
        st            = state{};
        st.clock.play = m_design.get().pattern;
        st.clock.prev = -1;
        st.pitch      = S(45);
    }

    /// None.
    static constexpr catenae::stage_latency latency() noexcept {
        return {0.0f, 0.0f};
    }

    /// Endless: it follows the phase.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// Endless: it follows the phase.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The pitch and the gate of the phase `in` into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames  = std::min(in.size(), out.size() / 2);
        const bool        waiting = !(st.clock.play == m_design.get().pattern);
        if (waiting && m_design.get().apply == seq_apply::now) {
            st.clock.play = m_design.get().pattern;
        }
        const bool pending = waiting && m_design.get().apply != seq_apply::now;
        for (std::size_t n = 0; n < frames; ++n) {
            const auto t = detail::step(st.clock, m_design.get().pattern, pending, m_design.get().apply,
                                        m_design.get().swing, in[n]);
            follow(st, t);
            out[2 * n]     = st.pitch;
            out[2 * n + 1] = m_design.get().mute ? S(0) : st.gate;
        }
        return frames;
    }

  private:
    /// The pitch and the gate after the frame `t`.
    void follow(state& st, const detail::tick<S>& t) const noexcept {
        const auto& pn = st.clock.play;
        const auto& s  = pn.steps[static_cast<std::size_t>(t.index)];
        if (t.entered) {
            if (s.gate) {
                st.pitch = s.pitch + m_design.get().transpose;
                // Legato only from a note sounding; a slide after a rest is a plain note.
                if (!(s.slide && st.gate > S(0))) {
                    st.gate = s.accent ? S(2) : S(1);
                }
            }
            else {
                st.gate = S(0);
            }
        }
        else if (st.gate > S(0) && s.gate && t.pos >= S(0.5)) {
            // Shut at half the span, unless the next step slides in.
            const auto& nx = pn.steps[static_cast<std::size_t>((t.index + 1) % pn.length)];
            if (!(nx.gate && nx.slide)) {
                st.gate = S(0);
            }
        }
    }

    design_view<design_type> m_design;
};


/// tap.808.seq~ as a host holds it.
template <typename S>
using trigger_row = host<trigger_row_stage<S>>;

/// tap.303.seq~ as a host holds it.
template <typename S>
using note_row = host<note_row_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::trigger_row_stage<S>> : std::true_type {};

    template <typename S>
    struct holds_view<cattools::trigger_row_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::note_row_stage<S>> : std::true_type {};

    template <typename S>
    struct holds_view<cattools::note_row_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_STEP_SEQ_H
