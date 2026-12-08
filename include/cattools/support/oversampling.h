/// @file oversampling.h
/// @brief `cattools::oversampling`: a nonlinear core run at 1, 2 or 4 times the rate.
///
/// TapTools' ladder and diode ladder (`ladder.h`, `diode_ladder.h` at a2b2260) run their core at
/// 1, 2 or 4 times the rate between two order-4 Butterworth low-passes at 0.45 of the original
/// Nyquist: each input frame is stuffed with zeros to the higher rate (times the factor, to keep
/// its level), filtered against images, run through the core, filtered against aliases, and the
/// last of the factor's outputs is kept. The low-passes are catenae's `butterworth`, the bilinear
/// design with pre-warping that DspTap's stage was, one channel each, run a frame at a time.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SUPPORT_OVERSAMPLING_H
#define CATTOOLS_SUPPORT_OVERSAMPLING_H

#include <cstddef>

#include "catenae/biquad.h"
#include "catenae/biquad_design.h"
#include "catenae/span.h"

namespace cattools {

    /// The memory of one channel's two low-passes.
    template <typename S>
    struct oversampling_state {
        typename catenae::butterworth<S, 1, 4>::state up;   ///< against images
        typename catenae::butterworth<S, 1, 4>::state down; ///< against aliases
    };


    /// The factor and the low-passes it runs: plain, trivially copyable numbers.
    template <typename S>
    class oversampling {
      public:
        using filter_type = catenae::butterworth<S, 1, 4>; ///< either low-pass

        /// A factor of 2, TapTools' default. Designs a filter: outside the audio path.
        oversampling() noexcept
        : oversampling(make(2)) {}

        /// A factor of 1, 2 or 4 (any other is the nearest below, 1 at least).
        static oversampling make(int factor) noexcept {
            const int f = factor >= 4 ? 4 : factor >= 2 ? 2 : 1;
            // 0.45 of the original Nyquist at the higher rate; a factor of 1 holds the 2x design
            // unused, so every factor holds a filter.
            const auto design = catenae::butterworth_design<S, 4>::make(0.45 / static_cast<double>(f == 1 ? 2 : f));
            return oversampling(f, filter_type(*design));
        }

        /// The factor.
        int factor() const noexcept {
            return m_factor;
        }

        /// Either low-pass.
        const filter_type& filter() const noexcept {
            return m_filter;
        }

        /// One frame of `x` through `core` at the factor's rate: `core(S) -> S`, called `factor`
        /// times.
        template <typename Core>
        S run(oversampling_state<S>& st, S x, Core&& core) const noexcept {
            if (m_factor == 1) {
                return core(x);
            }
            catenae::no_workspace none{};
            S                     y = S(0);
            for (int j = 0; j < m_factor; ++j) {
                S       up = j == 0 ? x * static_cast<S>(m_factor) : S(0);
                S       c  = S(0);
                const S in = up;
                static_cast<void>(m_filter.run(st.up, none, catenae::span<const S>(&in, 1), catenae::span<S>(&up, 1)));
                c = core(up);
                static_cast<void>(m_filter.run(st.down, none, catenae::span<const S>(&c, 1), catenae::span<S>(&y, 1)));
            }
            return y;
        }

      private:
        oversampling(int factor, const filter_type& filter) noexcept
        : m_factor(factor)
        , m_filter(filter) {}

        int         m_factor;
        filter_type m_filter;
    };

} // namespace cattools

#endif // CATTOOLS_SUPPORT_OVERSAMPLING_H
