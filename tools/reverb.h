/// @file reverb.h
/// @brief A feedback delay network reverb for the render tools: the room the loops are heard in.
///
/// Eight delay lines of 29 to 78 ms, their outputs mixed by a Hadamard matrix scaled by 1/sqrt(8),
/// which is orthogonal, so the loop is lossless but for each line's gain, 10^(-3 d / (T rate)) for
/// a decay of 60 dB in T seconds; a one-pole low-pass in each line makes the highs die sooner.
/// After Stautner and Puckette, "Designing multi-channel reverberators" (Computer Music Journal
/// 6(1), 1982), and Jot and Chaigne, "Digital delay networks for designing artificial
/// reverberators" (AES Convention 90, 1991). The input is the mono sum after a predelay; the left
/// output is the even lines' sum and the right the odd lines', so the two decorrelate. A tool's,
/// not a stage: it allocates.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TOOLS_REVERB_H
#define CATTOOLS_TOOLS_REVERB_H

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace cattools_tools {

    /// The network, at a rate, a decay time and a damping.
    class fdn_reverb {
      public:
        /// The lines at `rate`, a 60 dB decay of `seconds`, each line's low-pass pole `damping`
        /// (0 none, towards 1 darker), the input `predelay` seconds late.
        fdn_reverb(double rate, double seconds, double damping, double predelay)
        : m_damping(damping) {
            constexpr std::array<std::size_t, 8> lengths{1399, 1747, 2111, 2437, 2741, 3083, 3371, 3709};
            for (std::size_t i = 0; i < 8; ++i) {
                m_line[i].assign(lengths[i], 0.0);
                m_gain[i] = std::pow(10.0, -3.0 * static_cast<double>(lengths[i]) / (seconds * rate));
            }
            m_pre.assign(static_cast<std::size_t>(predelay * rate) + 1, 0.0);
        }

        /// One stereo frame in, the wet frame out.
        void frame(double left, double right, double& wet_left, double& wet_right) {
            const double in = m_pre[m_pre_at];
            m_pre[m_pre_at] = 0.5 * (left + right);
            m_pre_at        = m_pre_at + 1 == m_pre.size() ? 0 : m_pre_at + 1;
            std::array<double, 8> v{};
            wet_left  = 0.0;
            wet_right = 0.0;
            for (std::size_t i = 0; i < 8; ++i) {
                const double out = m_line[i][m_at[i]];
                ((i % 2 == 0) ? wet_left : wet_right) += out;
                m_low[i] = (1.0 - m_damping) * out + m_damping * m_low[i];
                v[i]     = m_gain[i] * m_low[i];
            }
            hadamard(v);
            for (std::size_t i = 0; i < 8; ++i) {
                m_line[i][m_at[i]] = v[i] + ((i % 2 == 0) ? in : -in);
                m_at[i]            = m_at[i] + 1 == m_line[i].size() ? 0 : m_at[i] + 1;
            }
            wet_left *= 0.5;
            wet_right *= 0.5;
        }

      private:
        // The fast Walsh-Hadamard transform of 8, scaled by 1/sqrt(8).
        static void hadamard(std::array<double, 8>& v) {
            for (std::size_t h = 1; h < 8; h *= 2) {
                for (std::size_t i = 0; i < 8; i += 2 * h) {
                    for (std::size_t j = i; j < i + h; ++j) {
                        const double a = v[j];
                        const double b = v[j + h];
                        v[j]           = a + b;
                        v[j + h]       = a - b;
                    }
                }
            }
            for (double& x : v) {
                x *= 0.35355339059327376220; // 1/sqrt(8)
            }
        }

        std::array<std::vector<double>, 8> m_line;
        std::array<std::size_t, 8>         m_at{};
        std::array<double, 8>              m_gain{};
        std::array<double, 8>              m_low{};
        std::vector<double>                m_pre;
        std::size_t                        m_pre_at = 0;
        double                             m_damping;
    };

} // namespace cattools_tools

#endif // CATTOOLS_TOOLS_REVERB_H
