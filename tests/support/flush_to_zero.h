/// @file flush_to_zero.h
/// @brief The battery's host: the thread flushes subnormals to zero, as catenae assumes.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TESTS_SUPPORT_FLUSH_TO_ZERO_H
#define CATTOOLS_TESTS_SUPPORT_FLUSH_TO_ZERO_H

namespace cattools_test {

    /// Flush subnormals to zero on this thread, where the target has a control for it.
    void flush_to_zero() noexcept;

} // namespace cattools_test

#endif // CATTOOLS_TESTS_SUPPORT_FLUSH_TO_ZERO_H
