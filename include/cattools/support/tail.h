/// @file tail.h
/// @brief `cattools::endless_tail`: what a stage that can ring on forever reports as its tail.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SUPPORT_TAIL_H
#define CATTOOLS_SUPPORT_TAIL_H

#include <cstddef>
#include <limits>

#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE

/// The tail of a stage that can oscillate on its own (a ladder at its highest resonances):
/// no count of frames bounds it. A fraction of the largest count, so that a chain, which adds
/// its stages' tails, does not wrap a few of them round to a small number.
inline constexpr std::size_t endless_tail = std::numeric_limits<std::size_t>::max() / 64;

CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_SUPPORT_TAIL_H
