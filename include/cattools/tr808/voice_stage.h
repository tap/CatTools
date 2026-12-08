/// @file voice_stage.h
/// @brief What every TR-808 voice is as a catenae stage: a trigger signal in, the voice out.
///
/// A voice is a catenae stage over `port<S, Inputs>` in and `port<S, 1>` out, one frame out for
/// each frame in, in place where it has one input. Its input is its trigger: a rising edge through
/// 1e-3 fires the voice, the edge's height (held to 0 to 1) its accent, as the Max wrappers read
/// their inlets; a voice with two triggers (the hi-hat's closed and open) reads one a channel, the
/// first before the second. A trigger may also come as an event, `trigger(state, accent, which)`,
/// on the thread that runs the voice and between its calls: the voice fires before the next
/// frame, as a message to the Max object fires it.
///
/// A voice rings from its state after its trigger, so silence in is not silence out: it has no
/// exact tail. Each design states a practical one, the frames its slowest part takes to fall
/// 120 dB at the design's settings, which the battery measures; `tail_frames()` reports that too.
///
/// | Contract  |                                                                                    |
/// |-----------|------------------------------------------------------------------------------------|
/// | Ports     | `port<S, Inputs>` in, the triggers; `port<S, 1>` out, the voice                     |
/// | Ratio     | 1:1, input group 1; in place where `Inputs` is 1                                    |
/// | Trigger   | a rising edge through 1e-3, its height the accent; or `trigger()` between calls     |
/// | Latency   | exactly 0: a trigger's frame is the voice's first                                   |
/// | Tail      | none exact; the design's practical tail, 120 dB, for both                           |
/// | Workspace | none                                                                                |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_VOICE_STAGE_H
#define CATTOOLS_TR808_VOICE_STAGE_H

#include <algorithm>
#include <array>
#include <cstddef>

#include "catenae/stage.h"
#include "cattools/tr808/circuit.h"

namespace cattools {
    namespace tr808 {

        /// The members every voice declares alike. `Voice` is the voice (its design `m_design`,
        /// its `fire()` and `tick()`), S its type, `Inputs` its triggers.
        template <typename Voice, typename S, std::size_t Inputs>
        class voice_stage : public catenae::one_to_one {
          public:
            using input_port                                  = catenae::port<S, Inputs>; ///< its triggers
            using output_port                                 = catenae::port<S, 1>;      ///< the voice
            using workspace                                   = catenae::no_workspace;    ///< nothing
            using sample_type                                 = S;                        ///< its type
            static constexpr std::size_t    triggers          = Inputs;                   ///< how many
            static constexpr bool           is_in_place       = Inputs == 1;
            static constexpr bool           has_exact_latency = true; ///< a trigger's frame is the voice's first
            static constexpr catenae::ratio exact_latency{0, 1};      ///< none

            /// None.
            static constexpr catenae::stage_latency latency() noexcept {
                return {0.0f, 0.0f};
            }

            /// No exact tail: the design's practical one stands for it.
            std::size_t tail_frames() const noexcept {
                return self().design().practical_tail_frames;
            }

            /// The frames the voice's slowest part takes to fall 120 dB.
            std::size_t practical_tail_frames() const noexcept {
                return self().design().practical_tail_frames;
            }

            /// None stated: the tail is practical.
            static constexpr float flush_residue() noexcept {
                return 0.0f;
            }

            /// Fire trigger `which` with `accent` (held to 0 to 1) before the next frame. On the
            /// thread that runs the voice, between its calls.
            template <typename State>
            void trigger(State& st, double accent, std::size_t which = 0) const noexcept {
                self().fire(st, std::clamp(static_cast<S>(accent), S(0), S(1)), std::min(which, Inputs - 1));
            }

            /// Each frame's triggers read, a rising edge firing, and the voice's sample written.
            template <typename State>
            std::size_t run(State& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
                const std::size_t frames = in.size() / Inputs;
                const S* const    from   = in.data();
                S* const          to     = out.data();
                for (std::size_t f = 0; f < frames; ++f) {
                    for (std::size_t c = 0; c < Inputs; ++c) {
                        const S x = from[f * Inputs + c];
                        if (x > k_edge_threshold<S> && st.edge[c] <= k_edge_threshold<S>) {
                            self().fire(st, std::clamp(x, S(0), S(1)), c);
                        }
                        st.edge[c] = x;
                    }
                    to[f] = self().tick(st);
                }
                return frames;
            }

          private:
            const Voice& self() const noexcept {
                return static_cast<const Voice&>(*this);
            }
        };


        /// The practical tail at `rate` of a part falling with amplitude time constant `tau_s`,
        /// from `level` times full scale: the frames to 120 dB below full scale, and one more.
        template <typename S>
        std::size_t tail_frames_for(S tau_s, S rate, S level = S(1)) noexcept {
            const S fall = std::log(std::max(level, S(1)) * S(1e6)); // to 1e-6 of full scale
            return static_cast<std::size_t>(std::ceil(tau_s * fall * rate)) + 1;
        }

    } // namespace tr808
} // namespace cattools

#endif // CATTOOLS_TR808_VOICE_STAGE_H
