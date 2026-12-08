/// @file voice.h
/// @brief `cattools::tr808::voice<Stage>`: what a host holds for any TR-808 voice.
///
/// The object a Max wrapper of tap.808.<name>~ holds, written once for every voice: the rate
/// given once to `prepare()`, the voice's spec (its panel and its bends) set on one control thread,
/// and the voice run a block at a time on one audio thread, from a trigger signal or from none. A
/// spec is made into a design on the control thread and crosses to the audio thread through a
/// catenae `mailbox`, newest winning, with two counts: of triggers (`trigger()`, a bang), each
/// with its last accent, and of clears. Counts and not flags, so a trigger or a clear posted
/// before a later change is carried by it; two triggers of one kind before a block are one, at
/// the later accent, as two messages between two of TapTools' perform calls are. Before the next
/// frame the audio thread clears, applies the design (the circuit's memory kept, as a knob
/// turned), then fires.
///
/// | Contract |                                                                                    |
/// |----------|------------------------------------------------------------------------------------|
/// | Threads  | `prepare()` with the audio stopped; `set()`, `trigger()` and `clear()` on one        |
/// |          | control thread; `process()` on one audio thread                                     |
/// | Triggers | the signal's rising edges, and `trigger()`: fired before the next block's first frame |
/// | Refused  | a spec number not finite, `invalid_argument`; a rate not above 0, `out_of_range`     |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_VOICE_H
#define CATTOOLS_TR808_VOICE_H

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "catenae/expected.h"
#include "catenae/mailbox.h"
#include "catenae/span.h"

namespace cattools {
    namespace tr808 {

        /// What crosses from the control thread: a design, and the counts of triggers and clears.
        template <typename Design, std::size_t Triggers>
        struct voice_setting {
            Design                              design;  ///< the voice's numbers
            std::array<std::uint32_t, Triggers> fired;   ///< triggers asked for, of each kind
            std::array<double, Triggers>        accent;  ///< the last accent of each kind
            std::uint32_t                       cleared; ///< clears asked for
        };


        /// A TR-808 voice as a host holds it: `Stage` is one of `cattools/tr808/`'s voices.
        template <typename Stage>
        class voice {
          public:
            using stage_type                      = Stage;                       ///< the voice
            using spec_type                       = typename Stage::spec_type;   ///< its panel
            using design_type                     = typename Stage::design_type; ///< its numbers
            using value_type                      = typename Stage::sample_type; ///< a sample
            using status                          = catenae::status;             ///< why refused
            static constexpr std::size_t triggers = Stage::triggers;             ///< its inlets

            /// Not prepared: `process()` writes silence until `prepare()`.
            voice() noexcept = default;

            voice(const voice&)            = delete;
            voice& operator=(const voice&) = delete;

            /// The rate and the first spec, silent; the spec, or why it was refused, in which case
            /// the voice is not prepared. With the audio stopped.
            catenae::expected<spec_type, status> prepare(double rate, const spec_type& first = {}) noexcept {
                m_engine.reset();
                m_box.reset();
                const auto design = design_type::make(first, rate);
                if (!design) {
                    return catenae::unexpected<status>(design.error());
                }
                m_engine.emplace(*design);
                m_rate    = rate;
                m_spec    = first;
                m_design  = *design;
                m_fired   = {};
                m_accent  = {};
                m_cleared = 0;
                return first;
            }

            /// A new spec, from the next block; the spec, or why it was refused, in which case
            /// nothing changes. On the control thread, after `prepare()`.
            catenae::expected<spec_type, status> set(const spec_type& next) noexcept {
                if (!m_engine) {
                    return catenae::unexpected<status>(status::unsupported);
                }
                const auto design = design_type::make(next, m_rate);
                if (!design) {
                    return catenae::unexpected<status>(design.error());
                }
                m_spec   = next;
                m_design = *design;
                post();
                return next;
            }

            /// The spec last set.
            const spec_type& spec() const noexcept {
                return m_spec;
            }

            /// The rate `prepare()` was given.
            double sample_rate() const noexcept {
                return m_rate;
            }

            /// Fire trigger `which` (0, or 1 for a hi-hat's open) with `accent`, 0 to 1, before the
            /// next block: a bang. On the control thread, after `prepare()`.
            void trigger(double accent = 1.0, std::size_t which = 0) noexcept {
                if (!m_engine) {
                    return;
                }
                const std::size_t w = std::min(which, triggers - 1);
                ++m_fired[w];
                m_accent[w] = accent;
                post();
            }

            /// Silence from the next block, nothing ringing. On the control thread, after
            /// `prepare()`.
            void clear() noexcept {
                if (!m_engine) {
                    return;
                }
                ++m_cleared;
                post();
            }

            /// The triggers `in`, `triggers` interleaved samples a frame, into the voice `out`;
            /// the frames written. Silence before `prepare()`. On the audio thread.
            std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
                const std::size_t frames = std::min(in.size() / triggers, out.size());
                if (!m_engine) {
                    std::fill(out.data(), out.data() + frames, value_type(0));
                    return frames;
                }
                take();
                return m_engine->run(in.first(frames * triggers), out.first(frames));
            }

            /// The voice into `out` with no trigger signal: only `trigger()` fires it. On the audio
            /// thread.
            std::size_t process(catenae::span<value_type> out) noexcept {
                if (!m_engine) {
                    std::fill(out.data(), out.data() + out.size(), value_type(0));
                    return out.size();
                }
                take();
                static constexpr std::size_t                                k_chunk = 64;
                static constexpr std::array<value_type, k_chunk * triggers> k_zeros{};
                std::size_t                                                 at = 0;
                while (at < out.size()) {
                    const std::size_t n = std::min(k_chunk, out.size() - at);
                    m_engine->run(catenae::span<const value_type>(k_zeros.data(), n * triggers), out.subspan(at, n));
                    at += n;
                }
                return out.size();
            }

          private:
            /// The audio thread's side: the stage, its memory and the counts it has seen.
            struct engine {
                explicit engine(const design_type& design) noexcept
                : stage(design) {
                    stage.reset(st);
                }

                void apply(const voice_setting<design_type, triggers>& s) noexcept {
                    stage.set_design(s.design); // first, so a clear starts from its seed
                    if (s.cleared != cleared) {
                        cleared = s.cleared;
                        stage.reset(st);
                    }
                    for (std::size_t w = 0; w < triggers; ++w) {
                        if (s.fired[w] != fired[w]) {
                            fired[w] = s.fired[w];
                            stage.trigger(st, s.accent[w], w);
                        }
                    }
                }

                std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
                    catenae::no_workspace none{};
                    return stage.run(st, none, in, out);
                }

                Stage                               stage;
                typename Stage::state               st{};
                std::array<std::uint32_t, triggers> fired{};
                std::uint32_t                       cleared = 0;
            };

            void post() noexcept {
                m_box.post(voice_setting<design_type, triggers>{m_design, m_fired, m_accent, m_cleared});
            }

            void take() noexcept {
                m_box.take([this](const voice_setting<design_type, triggers>& s) { m_engine->apply(s); });
            }

            std::optional<engine>                                  m_engine;
            catenae::mailbox<voice_setting<design_type, triggers>> m_box;
            spec_type                                              m_spec{};
            design_type                                            m_design{};
            std::array<std::uint32_t, triggers>                    m_fired{};
            std::array<double, triggers>                           m_accent{};
            std::uint32_t                                          m_cleared = 0;
            double                                                 m_rate    = 0.0;
        };

    } // namespace tr808
} // namespace cattools

#endif // CATTOOLS_TR808_VOICE_H
