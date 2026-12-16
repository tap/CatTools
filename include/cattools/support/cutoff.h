//
// Copyright 2026 Timothy Place

/// @file
/// @brief A cutoff at signal rate: the control port a stage declares for it and how it is held.

#ifndef CATTOOLS_SUPPORT_CUTOFF_H
#define CATTOOLS_SUPPORT_CUTOFF_H

#include "catenae/port.h"
#include "catenae/stage_traits.h"
#include "catenae/unit.h"
#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


namespace detail {

    /// Nothing where a stage's cutoff is its design's.
    template <typename S, bool Signal>
    struct cutoff_controls {};


    /// Where it is a signal, one control of catenae's `unit::frequency`, a fraction of Nyquist.
    template <typename S>
    struct cutoff_controls<S, true> {
        using controls = catenae::control_list<catenae::control_port_for<S, catenae::unit::frequency>>; ///< the cutoff
    };


    /// A cutoff in fractions of Nyquist held to [0, 1], 0 for not a number.
    template <typename S>
    constexpr S held_cutoff(S c) noexcept {
        return c >= S(0) ? (c <= S(1) ? c : S(1)) : S(0);
    }

} // namespace detail


CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_SUPPORT_CUTOFF_H
