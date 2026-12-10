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

#include <array>
#include <cstddef>
#include <utility>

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

        /// A factor of 1, 2 or 4, or 8 where `largest` is 8 (any other is the nearest below, 1 at
        /// least).
        static oversampling make(int factor, int largest = 4) noexcept {
            const int top = largest >= 8 ? 8 : 4;
            const int f   = factor >= 8 && top == 8 ? 8 : factor >= 4 ? 4 : factor >= 2 ? 2 : 1;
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


    /// The memory of one channel's cascade: a low-pass up and one down for each doubling.
    template <typename S>
    struct cascade_state {
        std::array<typename catenae::butterworth<S, 1, 8>::state, 3> up;   ///< against images
        std::array<typename catenae::butterworth<S, 1, 8>::state, 3> down; ///< against aliases
    };


    /// A nonlinear core run at 1, 2, 4 or 8 times the rate by doublings, as TapTools' `fuzz.h`
    /// runs its clipper: each doubling stuffs a zero after each frame (times 2, to keep the level)
    /// and filters by an order-8 Butterworth low-pass at 0.225 of its own higher rate, and the way
    /// down filters each frame of a pair by its doubling's other low-pass and keeps the first. The
    /// corner never tightens however many doublings run, which is TapTools' measured reason for
    /// it. The low-passes are catenae's `butterworth`.
    template <typename S>
    class cascade_oversampling {
      public:
        using filter_type = catenae::butterworth<S, 1, 8>; ///< every low-pass

        /// A factor of 4, TapTools' default. Designs a filter: outside the audio path.
        cascade_oversampling() noexcept
        : cascade_oversampling(make(4)) {}

        /// A factor of 1, 2, 4 or 8 (any other is the nearest below, 1 at least).
        static cascade_oversampling make(int factor) noexcept {
            const int  f      = factor >= 8 ? 8 : factor >= 4 ? 4 : factor >= 2 ? 2 : 1;
            const auto design = catenae::butterworth_design<S, 8>::make(0.225);
            return cascade_oversampling(f, filter_type(*design));
        }

        /// The factor.
        int factor() const noexcept {
            return m_factor;
        }

        /// The doublings.
        int doublings() const noexcept {
            return m_factor == 8 ? 3 : m_factor == 4 ? 2 : m_factor == 2 ? 1 : 0;
        }

        /// Each low-pass.
        const filter_type& filter() const noexcept {
            return m_filter;
        }

        /// One frame of `x` through `core` at the factor's rate: `core(S) -> S`, called `factor`
        /// times, after the frame is taken up and before it is taken down.
        template <typename Core>
        S run(cascade_state<S>& st, S x, Core&& core) const noexcept {
            const int stages = doublings();
            if (stages == 0) {
                return core(x);
            }
            std::array<S, 8> a{};
            std::array<S, 8> b{};
            a[0]              = x;
            std::size_t count = 1;
            for (int i = 0; i < stages; ++i) {
                auto& up = st.up[static_cast<std::size_t>(i)];
                for (std::size_t j = 0; j < count; ++j) {
                    b[2 * j]     = tick(up, a[j] * S(2));
                    b[2 * j + 1] = tick(up, S(0));
                }
                std::swap(a, b);
                count *= 2;
            }
            for (std::size_t j = 0; j < count; ++j) {
                a[j] = core(a[j]);
            }
            for (int i = stages - 1; i >= 0; --i) {
                auto& down = st.down[static_cast<std::size_t>(i)];
                for (std::size_t j = 0; j < count / 2; ++j) {
                    b[j] = tick(down, a[2 * j]);
                    static_cast<void>(tick(down, a[2 * j + 1]));
                }
                std::swap(a, b);
                count /= 2;
            }
            return a[0];
        }

      private:
        cascade_oversampling(int factor, const filter_type& filter) noexcept
        : m_factor(factor)
        , m_filter(filter) {}

        S tick(typename filter_type::state& st, S x) const noexcept {
            catenae::no_workspace none{};
            S                     y = S(0);
            static_cast<void>(m_filter.run(st, none, catenae::span<const S>(&x, 1), catenae::span<S>(&y, 1)));
            return y;
        }

        int         m_factor;
        filter_type m_filter;
    };

} // namespace cattools

#endif // CATTOOLS_SUPPORT_OVERSAMPLING_H
