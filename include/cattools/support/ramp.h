/// @file ramp.h
/// @brief `cattools::coefficient_ramp`: a stage's numbers moved linearly to a new design.
///
/// A stage written here whose design changes between calls holds the numbers it runs in its
/// state, not in its design: the design is the goal, and the state follows it. Where a call finds
/// the design's numbers changed, each moves linearly from where it stands to the goal over the
/// frames the design holds, one step a frame, and lands on the goal exactly at the last; a design
/// with no frames is a jump. A new goal set while a ramp runs starts a new ramp from where the
/// numbers stand. TapTools ramps a parameter in its own units (Hz, dB) and computes the numbers
/// from it every frame; here the numbers themselves move, so a ramp's path differs and its ends
/// are the same.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SUPPORT_RAMP_H
#define CATTOOLS_SUPPORT_RAMP_H

#include <array>
#include <cstddef>
#include <cstdint>

namespace cattools {

    /// N numbers of S following a goal: plain storage, in a stage's state.
    template <typename S, std::size_t N>
    struct coefficient_ramp {
        std::array<S, N> current;   ///< what the stage runs this frame
        std::array<S, N> goal;      ///< where they are going
        std::array<S, N> step;      ///< added each frame while a ramp runs
        std::uint32_t    remaining; ///< frames of ramp left

        /// At `goal`, no ramp running.
        void snap(const std::array<S, N>& to) noexcept {
            current   = to;
            goal      = to;
            step      = {};
            remaining = 0;
        }

        /// Toward `to` over `frames` frames from where the numbers stand, where `to` is a new
        /// goal; a goal already followed changes nothing.
        void follow(const std::array<S, N>& to, std::uint32_t frames) noexcept {
            if (to == goal) {
                return;
            }
            goal = to;
            if (frames == 0) {
                current   = to;
                remaining = 0;
                return;
            }
            for (std::size_t i = 0; i < N; ++i) {
                step[i] = (to[i] - current[i]) / static_cast<S>(frames);
            }
            remaining = frames;
        }

        /// One frame on: the step added, or the goal at the ramp's last frame.
        void tick() noexcept {
            if (remaining == 0) {
                return;
            }
            if (--remaining == 0) {
                current = goal;
                return;
            }
            for (std::size_t i = 0; i < N; ++i) {
                current[i] += step[i];
            }
        }

        /// Whether a ramp runs.
        bool ramping() const noexcept {
            return remaining != 0;
        }
    };


    /// The frames of a smoothing time of `ms` milliseconds at `rate`, as TapTools counts them:
    /// truncated, and held to what a count of frames holds.
    inline std::uint32_t ramp_frames_of(double ms, double rate) noexcept {
        const double frames = ms * 0.001 * rate;
        if (!(frames > 0.0)) {
            return 0;
        }
        return frames >= 4294967295.0 ? 4294967295u : static_cast<std::uint32_t>(frames);
    }

} // namespace cattools

#endif // CATTOOLS_SUPPORT_RAMP_H
