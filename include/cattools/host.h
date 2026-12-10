/// @file host.h
/// @brief `cattools::host<Stage>`: what a host holds for a stage written here that has a spec.
///
/// The object a Max wrapper holds around one of CatTools' own stages: the rate given once to
/// `prepare()`, the stage's spec (the object's attributes, in the host's units) set on one control
/// thread, and the stage run a block at a time on one audio thread. A spec is made into a design
/// on the control thread (`Stage::design_type::make(spec, rate)`) and crosses to the audio thread
/// through a catenae `mailbox`, newest winning, with a count of clears, so a clear posted before a
/// later change is carried by it. Before the next frame the audio thread clears, where one was
/// asked for, then applies the design, which the stage ramps to or jumps to as its header says.
///
/// | Contract |                                                                                   |
/// |----------|-----------------------------------------------------------------------------------|
/// | Threads  | `prepare()` with the audio stopped; `set()` and `clear()` on one control thread;    |
/// |          | `process()` on one audio thread                                                     |
/// | Refused  | what the stage's designer refuses, and nothing is posted                            |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_HOST_H
#define CATTOOLS_HOST_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "catenae/expected.h"
#include "catenae/mailbox.h"
#include "catenae/span.h"
#include "catenae/table_view.h"

namespace cattools {

    /// What crosses from the control thread: a design and the count of clears.
    template <typename Design>
    struct host_setting {
        Design        design;  ///< the stage's numbers
        std::uint32_t cleared; ///< clears asked for
    };


    namespace detail {

        /// What a host's stage runs, kept beside it where the stage views its design
        /// (`catenae::holds_view`); nothing where it holds its own.
        template <typename Design, bool Viewed>
        struct kept_design {
            explicit kept_design(const Design&) noexcept {}

            /// The design to give the stage: `next` itself.
            const Design& keep(const Design& next) noexcept {
                return next;
            }
        };

        template <typename Design>
        struct kept_design<Design, true> {
            explicit kept_design(const Design& first) noexcept
            : design(first) {}

            /// The design to give the stage: `next`, copied where the stage can view it.
            const Design& keep(const Design& next) noexcept {
                design = next;
                return design;
            }

            Design design; ///< what the stage views
        };

    } // namespace detail


    /// One of CatTools' stages as a host holds it.
    template <typename Stage>
    class host {
      public:
        using stage_type  = Stage;                       ///< what runs
        using spec_type   = typename Stage::spec_type;   ///< what the host sets
        using design_type = typename Stage::design_type; ///< what the stage runs
        using value_type  = typename Stage::sample_type; ///< a sample
        using status      = catenae::status;             ///< why a spec was refused

        static constexpr std::size_t channels     = Stage::input_port::channels;  ///< interleaved, in
        static constexpr std::size_t out_channels = Stage::output_port::channels; ///< interleaved, out

        /// Not prepared: `process()` writes silence until `prepare()`.
        host() noexcept = default;

        host(const host&)            = delete;
        host& operator=(const host&) = delete;

        /// The rate and the first spec, at rest; the spec, or why it was refused, in which case
        /// the object is not prepared. With the audio stopped.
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

        /// At rest from the next block. On the control thread, after `prepare()`.
        void clear() noexcept {
            if (!m_engine) {
                return;
            }
            ++m_cleared;
            post();
        }

        /// `in` into `out`, `channels` interleaved samples a frame in and `out_channels` out; the
        /// frames written. Silence before `prepare()`. On the audio thread.
        std::size_t process(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
            const std::size_t frames = std::min(in.size() / channels, out.size() / out_channels);
            if (!m_engine) {
                std::fill(out.data(), out.data() + frames * out_channels, value_type(0));
                return frames;
            }
            m_box.take([this](const host_setting<design_type>& s) { m_engine->apply(s); });
            return m_engine->run(in.first(frames * channels), out.first(frames * out_channels));
        }

      private:
        /// The audio thread's side: the stage, its memory and the clears it has seen.
        struct engine {
            explicit engine(const design_type& design) noexcept
            : kept(design)
            , stage(kept.keep(design)) {
                stage.reset(st);
            }

            void apply(const host_setting<design_type>& s) noexcept {
                if (s.cleared != cleared) {
                    cleared = s.cleared;
                    stage.set_design(kept.keep(s.design));
                    stage.reset(st);
                    return;
                }
                stage.set_design(kept.keep(s.design));
            }

            std::size_t run(catenae::span<const value_type> in, catenae::span<value_type> out) noexcept {
                catenae::no_workspace none{};
                return stage.run(st, none, in, out);
            }

            detail::kept_design<design_type, catenae::holds_view<Stage>::value> kept;
            Stage                                                               stage;
            typename Stage::state                                               st{};
            std::uint32_t                                                       cleared = 0;
        };

        void post() noexcept {
            m_box.post(host_setting<design_type>{m_design, m_cleared});
        }

        std::optional<engine>                       m_engine;
        catenae::mailbox<host_setting<design_type>> m_box;
        spec_type                                   m_spec{};
        design_type                                 m_design{};
        std::uint32_t                               m_cleared = 0;
        double                                      m_rate    = 0.0;
    };

} // namespace cattools

#endif // CATTOOLS_HOST_H
