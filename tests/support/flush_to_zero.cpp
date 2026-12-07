/// @file flush_to_zero.cpp
/// @brief The battery's host: flush-to-zero on the main thread before any test runs, as a Max
/// host's audio thread has it.
//
// Copyright 2026 Timothy Place

#include "support/flush_to_zero.h"

#if defined(__SSE2__) || defined(_M_X64) || defined(_M_AMD64)
#include <xmmintrin.h>
#define CATTOOLS_TEST_FTZ_X86 1
#elif defined(__aarch64__) && !defined(_MSC_VER)
#define CATTOOLS_TEST_FTZ_AARCH64 1
#endif

namespace cattools_test {

    void flush_to_zero() noexcept {
#if defined(CATTOOLS_TEST_FTZ_X86)
        // FTZ (bit 15) and DAZ (bit 6) of MXCSR.
        _mm_setcsr(_mm_getcsr() | 0x8040u);
#elif defined(CATTOOLS_TEST_FTZ_AARCH64)
        unsigned long fpcr = 0;
        __asm__ volatile("mrs %0, fpcr" : "=r"(fpcr));
        __asm__ volatile("msr fpcr, %0" : : "r"(fpcr | (1ul << 24)));
#endif
    }

    namespace {

        struct at_start_up {
            at_start_up() noexcept {
                flush_to_zero();
            }
        };

        const at_start_up k_at_start_up;

    } // namespace

} // namespace cattools_test
