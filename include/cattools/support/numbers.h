//
// Copyright 2026 Timothy Place

/// @file
/// @brief The numbers and the comparison more than one of CatTools' headers names.

#ifndef CATTOOLS_SUPPORT_NUMBERS_H
#define CATTOOLS_SUPPORT_NUMBERS_H

#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


namespace detail {

    /// pi, as TapTools writes it; a format's is this rounded to it.
    inline constexpr double k_pi = 3.14159265358979323846;


    /// Whether `a` and `b` differ as values: `a != b`, -0 and 0 alike and a NaN unlike anything,
    /// written without `==` on a floating value, which catenae's warning sets refuse.
    template <typename T>
    constexpr bool differs(T a, T b) noexcept {
        return !(a <= b && a >= b);
    }

} // namespace detail


CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_SUPPORT_NUMBERS_H
