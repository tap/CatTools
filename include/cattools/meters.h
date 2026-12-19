/// @file meters.h
/// @brief `cattools::width_stage` and `cattools::zerox_stage`: tap.width~ and tap.zerox~, a signal's
/// pulses and zero crossings measured as signals.
///
/// The two Max objects' own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools': their
/// expressions in their order, which the battery pins.
///
/// - tap.width~ counts the frames the input stays above 0 and, on the first frame at or below 0
///   after a pulse, outputs the pulse's width in ms, held until the next pulse ends. A frame that is
///   not a number neither counts nor ends a pulse.
/// - tap.zerox~ marks each frame whose sign differs from the frame before's, above 0 against not
///   (the first output), and, every `size` frames, outputs the marks in that window over `size`,
///   held until the next window ends (the second). The frame before the first is taken as not
///   above 0.
///
/// In `double` the width is TapTools' (1000 c) / rate; in `float` it is c times the milliseconds a
/// frame, made between calls, the count of frames an integer in both. A new `size` applies from the
/// next call, the window's frames so far kept, as TapTools' setter does.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | width `port<S, 1>` in and out; zerox `port<S, 1>` in, `port<S, 2>` out, the rate and   |
/// |          | the mark                                                                              |
/// | Spec     | zerox's window, 1 frame and up                                                        |
/// | Formats  | `float` and `double`                                                                  |
/// | Latency  | none                                                                                  |
/// | Tail     | width endless, its width held (`endless_tail`); zerox two windows, its last full of    |
/// |          | silence                                                                               |
/// | Refused  | a rate not finite or not above 0, `invalid_argument` or `out_of_range`                |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_METERS_H
#define CATTOOLS_METERS_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.width~'s attributes: the rate alone.
struct width_spec {
    double rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr width_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &width_spec::rate_hz, value);
    }
};


/// tap.zerox~'s attributes.
struct zerox_spec {
    int    size    = 2000;    ///< the window's frames, 1 and up
    double rate_hz = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr zerox_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &zerox_spec::rate_hz, value);
    }
};


namespace detail {

    /// `out_of_range` or `invalid_argument` for a rate a meter cannot run at, or none.
    inline bool meter_rate_refused(double rate, catenae::status& why) noexcept {
        if (!std::isfinite(rate)) {
            why = catenae::status::invalid_argument;
            return true;
        }
        if (!(rate > 0.0)) {
            why = catenae::status::out_of_range;
            return true;
        }
        return false;
    }

} // namespace detail


/// The width's numbers.
template <typename S>
struct width_design {
    S rate;         ///< frames per second
    S ms_per_frame; ///< 1000 over the rate

    /// The design of `spec`, or the rate's refusal.
    static catenae::expected<width_design, catenae::status> from_spec(const width_spec& spec) noexcept {
        catenae::status why{};
        if (detail::meter_rate_refused(spec.rate_hz, why)) {
            return catenae::unexpected<catenae::status>(why);
        }
        return width_design{static_cast<S>(spec.rate_hz), static_cast<S>(1000.0 / spec.rate_hz)};
    }
};


/// tap.width~: the width in ms of the last pulse above 0.
template <typename S>
class width_stage : public catenae::one_to_one_immediate {
  public:
    using input_port                    = catenae::port<S, 1>;   ///< the signal tested
    using output_port                   = catenae::port<S, 1>;   ///< the last width, ms
    using workspace                     = catenae::no_workspace; ///< nothing
    using sample_type                   = S;                     ///< its type
    using design_type                   = width_design<S>;       ///< what it runs
    using spec_type                     = width_spec;            ///< what a design is made from
    static constexpr bool is_in_place   = true;
    static constexpr bool rests_at_zero = true; ///< no pulse, and no width yet

    /// The pulse's frames so far and the last width.
    struct state {
        std::uint64_t count; ///< frames above 0 in this pulse
        S             width; ///< the last pulse's, ms
    };

    /// A meter of `design`.
    explicit width_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The meter of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<width_stage, catenae::status> from_spec(const width_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return width_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Endless: the last width is held.
    static constexpr std::size_t tail_frames() noexcept {
        return endless_tail;
    }

    /// The same.
    static constexpr std::size_t practical_tail_frames() noexcept {
        return endless_tail;
    }

    /// Each frame's last width.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size());
        for (std::size_t n = 0; n < frames; ++n) {
            const S x = in[n];
            if (x > S(0)) {
                ++st.count;
            }
            else if (x <= S(0) && st.count != 0u) {
                if constexpr (std::is_same<S, double>::value) {
                    st.width = (1000.0 * static_cast<double>(st.count)) / m_design.rate;
                }
                else {
                    st.width = static_cast<S>(st.count) * m_design.ms_per_frame;
                }
                st.count = 0;
            }
            out[n] = st.width;
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// The zero-crossing meter's numbers.
template <typename S>
struct zerox_design {
    std::int64_t size;  ///< the window's frames
    S            rsize; ///< 1 over it

    /// The design of `spec`, or the rate's refusal. The window is at least a frame.
    static catenae::expected<zerox_design, catenae::status> from_spec(const zerox_spec& spec) noexcept {
        catenae::status why{};
        if (detail::meter_rate_refused(spec.rate_hz, why)) {
            return catenae::unexpected<catenae::status>(why);
        }
        const int size = std::max(1, spec.size);
        return zerox_design{size, static_cast<S>(1.0 / static_cast<double>(size))};
    }
};


/// tap.zerox~: the crossings a frame over the last window, and a mark on each crossing.
template <typename S>
class zerox_stage : public catenae::one_to_one_immediate {
  public:
    using input_port                    = catenae::port<S, 1>;   ///< the signal analysed
    using output_port                   = catenae::port<S, 2>;   ///< the window's rate, the mark
    using workspace                     = catenae::no_workspace; ///< nothing
    using sample_type                   = S;                     ///< its type
    using design_type                   = zerox_design<S>;       ///< what it runs
    using spec_type                     = zerox_spec;            ///< what a design is made from
    static constexpr bool is_in_place   = false;
    static constexpr bool rests_at_zero = true; ///< below 0, no crossing, the window at its start

    /// The window so far and the last window's rate.
    struct state {
        std::int64_t  count;    ///< crossings in this window
        std::int64_t  location; ///< frames into it
        S             rate;     ///< the last window's crossings over its frames
        std::uint32_t above;    ///< whether the frame before was above 0
    };

    /// A meter of `design`.
    explicit zerox_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The meter of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<zerox_stage, catenae::status> from_spec(const zerox_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return zerox_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call, the window's frames so far kept.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// Two windows: the one silence enters, then one of silence alone.
    std::size_t tail_frames() const noexcept {
        return 2u * static_cast<std::size_t>(m_design.size);
    }

    /// The same.
    std::size_t practical_tail_frames() const noexcept {
        return tail_frames();
    }

    /// Each frame's window rate and mark.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        const std::size_t frames = std::min(in.size(), out.size() / 2);
        for (std::size_t n = 0; n < frames; ++n) {
            const std::uint32_t above    = S(0) < in[n] ? 1u : 0u;
            const bool          crossing = st.above != above;
            st.above                     = above;
            st.count += crossing ? 1 : 0;
            ++st.location;
            if (st.location >= m_design.size) {
                st.rate     = static_cast<S>(st.count) * m_design.rsize;
                st.location = 0;
                st.count    = 0;
            }
            out[2 * n]     = st.rate;
            out[2 * n + 1] = crossing ? S(1) : S(0);
        }
        return frames;
    }

  private:
    design_type m_design;
};


/// tap.width~ as a host holds it.
template <typename S>
using width = host<width_stage<S>>;

/// tap.zerox~ as a host holds it.
template <typename S>
using zerox = host<zerox_stage<S>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S>
    struct is_stage<cattools::width_stage<S>> : std::true_type {};

    template <typename S>
    struct is_stage<cattools::zerox_stage<S>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_METERS_H
