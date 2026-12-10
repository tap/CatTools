//
// Copyright 2026 Timothy Place

/// @file
/// @brief `cattools::design_view`: a design a stage reads and does not own.
///
/// A stage's configuration is at most catenae's 512 bytes. Where a design is larger (the
/// vocoder's 24 band-passes, a sequencer's pattern), the stage holds a view of it, as catenae's
/// `mix` and `fir` hold a table past that size by `table_view`: the caller keeps the design, the
/// view refuses a temporary, and `catenae::holds_view` says so, so a chain composes it and a
/// mailbox refuses it. The design itself is a plain value that a mailbox carries; `host` keeps
/// the copy the stage views on the audio thread's side.

#ifndef CATTOOLS_SUPPORT_DESIGN_VIEW_H
#define CATTOOLS_SUPPORT_DESIGN_VIEW_H

#include <type_traits>

#include "catenae/table_view.h"

namespace cattools {

    /// A design of type `D` that outlives the view.
    template <typename D>
    class design_view {
        static_assert(std::is_trivially_copyable<D>::value, "cattools: a viewed design is a plain value");

      public:
        /// A design the caller keeps.
        constexpr design_view(const D& design) noexcept // implicit, as table_view's
        : m_design(&design) {}

        /// A temporary: refused, the view would outlive it.
        design_view(const D&&) = delete;

        /// The design.
        constexpr const D& get() const noexcept {
            return *m_design;
        }

      private:
        const D* m_design; // the caller's design
    };

} // namespace cattools


namespace catenae {

    template <typename D>
    struct holds_view<cattools::design_view<D>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SUPPORT_DESIGN_VIEW_H
