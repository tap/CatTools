/// @file counters.h
/// @brief `cattools::count_stage`, `cattools::counter_stage` and `cattools::random_stage`: tap.count~,
/// tap.counter~ and tap.random~, counts and draws a signal's edges drive.
///
/// The three Max objects' own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools': their
/// expressions in their order, which the battery pins.
///
/// - tap.count~ counts the frames its input is not 0, from `low` again each time the input leaves
///   0, and at `high` stops (`loop`) or holds there (not `loop`).
/// - tap.counter~ steps a count on each frame the input leaves 0, up from `low` to `high` and round
///   to `low`, or down and round to `high`.
/// - tap.random~ draws a value between `low` and `high` on each frame the input leaves 0, and holds
///   it; it draws one at a reset.
///
/// The Max objects' messages are a spec's: a change of `restarts` restarts the count before the
/// next call, as the message does before the next buffer, tap.count~ from `low` and tap.counter~
/// from `start` (its `reset`, at its `init_value`, and its `set n`, at n); tap.count~'s `active`
/// takes over where the design's changes. A reset is the object's start: tap.count~ from 0, or `low`
/// where `autoreset`, and tap.counter~ from `start`.
///
/// Where it differs: tap.random~ draws from its own seeded xorshift64*, the top 15 bits of a word
/// over 32768, where the Max object takes 15 bits of an LCG over the C library's `rand()`, whose
/// stream the process shares; so a seed replays.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, 1>` in and out                                                               |
/// | Spec     | count: low, high, loop, autoreset, active, restarts; counter: low, high, up or down,  |
/// |          | start, restarts; random: low, high, seed                                              |
/// | Formats  | `float` and `double`; a count is an integer, output as `S`                            |
/// | Latency  | none                                                                                  |
/// | Tail     | endless: each output holds its value (`endless_tail`)                                 |
/// | Refused  | a rate not finite or not above 0; random's bounds not finite                           |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_COUNTERS_H
#define CATTOOLS_COUNTERS_H

#include <algorithm>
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


/// tap.count~'s attributes, and its `reset` message as a count of restarts.
struct count_spec {
    std::int64_t  low       = 0;       ///< where a count starts
    std::int64_t  high      = 32000;   ///< where it stops or holds
    bool          loop      = true;    ///< at `high`: stop (true) or hold (false)
    bool          autoreset = false;   ///< a reset starts at `low`, not 0
    bool          active    = true;    ///< whether it counts; taken over where it changes
    std::uint32_t restarts  = 0;       ///< a change restarts the count at `low`
    double        rate_hz   = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr count_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &count_spec::rate_hz, value);
    }
};


/// tap.counter~'s attributes, and its `reset` and `set` messages as a restart at `start`.
struct counter_spec {
    std::int64_t  low      = 0;       ///< the count's least, where it wraps going up
    std::int64_t  high     = 2000000; ///< its most, where it wraps going down
    bool          up       = true;    ///< the direction
    std::int64_t  start    = 0;       ///< where a reset or a restart puts it
    std::uint32_t restarts = 0;       ///< a change puts the count at `start`
    double        rate_hz  = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr counter_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &counter_spec::rate_hz, value);
    }
};


/// tap.random~'s attributes.
struct random_spec {
    double        low     = -1.0;    ///< a draw's least
    double        high    = 1.0;     ///< the bound it stays under
    std::uint64_t seed    = 1;       ///< the stream's; a change restarts it
    double        rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr random_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &random_spec::rate_hz, value);
    }
};


namespace detail {

    /// `design`, or the refusal of a rate not finite (`invalid_argument`) or not above 0
    /// (`out_of_range`).
    template <typename D>
    catenae::expected<D, catenae::status> counted_unless_refused(const D& design, double rate) noexcept {
        if (!std::isfinite(rate)) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(rate > 0.0)) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        return design;
    }


    /// The scaffolding the three counters share: the factory, the design and an endless tail.
    template <typename Stage, typename Design, typename Spec>
    class counter_base : public catenae::one_to_one_immediate {
      public:
        using design_type = Design; ///< what it runs
        using spec_type   = Spec;   ///< what a design is made from

        /// A counter of `design`.
        explicit counter_base(const Design& design) noexcept
        : m_design(design) {}

        /// The counter of `spec`, or the designer's status. Outside the audio path.
        static catenae::expected<Stage, catenae::status> from_spec(const Spec& spec) noexcept {
            const auto design = Design::from_spec(spec);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return Stage(*design);
        }

        /// The design it runs.
        const Design& design() const noexcept {
            return m_design;
        }

        /// A new design from the next call.
        void set_design(const Design& design) noexcept {
            m_design = design;
        }

        /// Endless: the output holds its value.
        static constexpr std::size_t tail_frames() noexcept {
            return endless_tail;
        }

        /// The same.
        static constexpr std::size_t practical_tail_frames() noexcept {
            return endless_tail;
        }

      protected:
        Design m_design; ///< what it runs
    };

} // namespace detail


/// The count's numbers.
struct count_design {
    std::int64_t  low;       ///< where a count starts
    std::int64_t  high;      ///< where it stops or holds
    std::uint32_t restarts;  ///< the restarts asked for
    bool          loop;      ///< stop at `high`
    bool          autoreset; ///< a reset at `low`
    bool          active;    ///< counting

    /// The design of `spec`, or the rate's refusal.
    static catenae::expected<count_design, catenae::status> from_spec(const count_spec& spec) noexcept {
        const count_design d{spec.low, spec.high, spec.restarts, spec.loop, spec.autoreset, spec.active};
        return detail::counted_unless_refused(d, spec.rate_hz);
    }
};


/// tap.count~: the frames the input has not been 0, from `low`.
template <typename S>
class count_stage : public detail::counter_base<count_stage<S>, count_design, count_spec> {
    using base = detail::counter_base<count_stage<S>, count_design, count_spec>;

  public:
    using input_port                  = catenae::port<S, 1>;   ///< the gate
    using output_port                 = catenae::port<S, 1>;   ///< the count
    using workspace                   = catenae::no_workspace; ///< nothing
    using sample_type                 = S;                     ///< its type
    static constexpr bool is_in_place = true;

    /// The count and what it has taken up of the design.
    struct state {
        std::int64_t  value;       ///< the count
        std::uint32_t restarts;    ///< the restarts taken up
        std::uint8_t  active;      ///< counting
        std::uint8_t  active_rest; ///< the design's `active` taken up
    };

    using base::base;

    /// The object's start: from 0, or `low` where `autoreset`.
    void reset(state& st) const noexcept {
        st.value       = this->m_design.autoreset ? this->m_design.low : 0;
        st.restarts    = this->m_design.restarts;
        st.active      = this->m_design.active ? 1u : 0u;
        st.active_rest = st.active;
    }

    /// Each frame's count.
    std::size_t run(state& st, catenae::no_workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const count_design& d = this->m_design;
        if (st.restarts != d.restarts) {
            st.restarts = d.restarts;
            st.value    = d.low;
        }
        const std::uint8_t active = d.active ? 1u : 0u;
        if (active != st.active_rest) {
            st.active_rest = active;
            st.active      = active;
        }
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            if (detail::differs(in[n], S(0))) {
                if (st.active == 0u) { // the input has just left 0
                    st.value  = d.low;
                    st.active = 1u;
                }
            }
            else {
                st.active = 0u;
            }
            if (st.active != 0u) {
                ++st.value;
            }
            if (st.value >= d.high) {
                if (d.loop) {
                    st.active = 0u;
                }
                else {
                    st.value = d.high;
                }
            }
            out[n] = static_cast<S>(st.value);
        }
        return frames;
    }
};


/// The counter's numbers.
struct counter_design {
    std::int64_t  low;      ///< the least
    std::int64_t  high;     ///< the most
    std::int64_t  start;    ///< where a reset or a restart puts it
    std::uint32_t restarts; ///< the restarts asked for
    bool          up;       ///< the direction

    /// The design of `spec`, or the rate's refusal.
    static catenae::expected<counter_design, catenae::status> from_spec(const counter_spec& spec) noexcept {
        const counter_design d{spec.low, spec.high, spec.start, spec.restarts, spec.up};
        return detail::counted_unless_refused(d, spec.rate_hz);
    }
};


/// tap.counter~: a count stepped on each frame the input leaves 0.
template <typename S>
class counter_stage : public detail::counter_base<counter_stage<S>, counter_design, counter_spec> {
    using base = detail::counter_base<counter_stage<S>, counter_design, counter_spec>;

  public:
    using input_port                  = catenae::port<S, 1>;   ///< the edges
    using output_port                 = catenae::port<S, 1>;   ///< the count
    using workspace                   = catenae::no_workspace; ///< nothing
    using sample_type                 = S;                     ///< its type
    static constexpr bool is_in_place = true;

    /// The count, the frame before and the restarts taken up.
    struct state {
        std::int64_t  value;    ///< the count
        S             last;     ///< the frame before
        std::uint32_t restarts; ///< the restarts taken up
    };

    using base::base;

    /// At `start`, the frame before 0.
    void reset(state& st) const noexcept {
        st.value    = this->m_design.start;
        st.last     = S(0);
        st.restarts = this->m_design.restarts;
    }

    /// Each frame's count.
    std::size_t run(state& st, catenae::no_workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const counter_design& d = this->m_design;
        if (st.restarts != d.restarts) {
            st.restarts = d.restarts;
            st.value    = d.start;
        }
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            const S x = in[n];
            if (detail::differs(x, S(0)) && !detail::differs(st.last, S(0))) { // an edge from 0
                if (d.up) {
                    ++st.value;
                    if (st.value > d.high) {
                        st.value = d.low;
                    }
                }
                else {
                    --st.value;
                    if (st.value < d.low) {
                        st.value = d.high;
                    }
                }
            }
            st.last = x;
            out[n]  = static_cast<S>(st.value);
        }
        return frames;
    }
};


/// The random generator's numbers.
template <typename S>
struct random_design {
    S             low;  ///< a draw's least
    S             span; ///< high less low
    std::uint64_t seed; ///< the stream's

    /// The design of `spec`, or `invalid_argument` where a bound is not finite, or the rate's
    /// refusal.
    static catenae::expected<random_design, catenae::status> from_spec(const random_spec& spec) noexcept {
        if (!(std::isfinite(spec.low) && std::isfinite(spec.high))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        const random_design d{static_cast<S>(spec.low), static_cast<S>(spec.high - spec.low), spec.seed};
        return detail::counted_unless_refused(d, spec.rate_hz);
    }
};


/// tap.random~: a draw held from each frame the input leaves 0.
template <typename S>
class random_stage : public detail::counter_base<random_stage<S>, random_design<S>, random_spec> {
    using base = detail::counter_base<random_stage<S>, random_design<S>, random_spec>;

  public:
    using input_port                  = catenae::port<S, 1>;   ///< the trigger
    using output_port                 = catenae::port<S, 1>;   ///< the draw held
    using workspace                   = catenae::no_workspace; ///< nothing
    using sample_type                 = S;                     ///< its type
    static constexpr bool is_in_place = true;

    /// The stream, the draw and whether the frame before was 0.
    struct state {
        std::uint64_t rng;      ///< the stream
        std::uint64_t seed;     ///< the seed it started from
        S             value;    ///< the draw held
        std::uint32_t was_zero; ///< whether the frame before was 0
    };

    using base::base;

    /// The stream at its seed and a first draw, the frame before 0.
    void reset(state& st) const noexcept {
        st.seed     = this->m_design.seed;
        st.rng      = seeded(st.seed);
        st.was_zero = 1u;
        draw(st);
    }

    /// Each frame's draw.
    std::size_t run(state& st, catenae::no_workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        if (st.seed != this->m_design.seed) {
            st.seed = this->m_design.seed;
            st.rng  = seeded(st.seed);
        }
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            const bool zero = !detail::differs(in[n], S(0));
            if (st.was_zero != 0u && !zero) {
                draw(st);
            }
            st.was_zero = zero ? 1u : 0u;
            out[n]      = st.value;
        }
        return frames;
    }

  private:
    static std::uint64_t seeded(std::uint64_t seed) noexcept {
        return seed != 0u ? seed : 0x9e3779b97f4a7c15ULL;
    }

    // The next word's top 15 bits over 32768, scaled to the bounds, as the Max object scales its
    // own 15 bits.
    void draw(state& st) const noexcept {
        st.rng ^= st.rng >> 12;
        st.rng ^= st.rng << 25;
        st.rng ^= st.rng >> 27;
        const std::uint64_t word = st.rng * 0x2545f4914f6cdd1dULL;
        const S             t    = static_cast<S>(word >> 49) / S(32768);
        st.value                 = t * this->m_design.span + this->m_design.low;
    }
};


/// tap.count~ as a host holds it.
template <typename S>
using count = host<count_stage<S>>;

/// tap.counter~ as a host holds it.
template <typename S>
using counter = host<counter_stage<S>>;

/// tap.random~ as a host holds it.
template <typename S>
using random = host<random_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::count_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::counter_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::random_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_COUNTERS_H
