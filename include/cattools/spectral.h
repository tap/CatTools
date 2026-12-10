/// @file spectral.h
/// @brief `cattools::spectral_stage`: a spectral operation between catenae's `stft` and `istft`.
///
/// TapTools' spectral kernels (`stft.h` at a2b2260, under tap.nr~ and tap.spectra~) share one
/// scaffold: a periodic Hann window of N frames, a hop of N/4, the forward transform, an operation
/// on the N/2 + 1 bins, the inverse, the window again, overlap-add and a division that makes an
/// unmodified spectrum the input itself, N frames later. Here the scaffold is catenae's: `stft`,
/// the operation as a stage over its spectra, and `istft`, whose least-squares synthesis is that
/// division (Griffin and Lim, IEEE Trans. ASSP 32(2), 1984), inside `steady`, which hands a block of
/// any length back as many frames, N - 1 frames later; a frame's delay makes it N, TapTools'
/// latency, so a host's delay compensation is the same. The operation `Op<S, Bins, Ch>` is a stage
/// of spectra with a `design_type` that a spec makes (`Op<...>::design_type::make(spec, rate)`).
///
/// N is a type's, from 16 to 8192 (catenae's Hann window is a constant up to there): a Max object
/// whose size is an argument picks its type when it is made, with `with_fft_size`. A new design
/// applies from the next frame of the spectrum, as TapTools' does; nothing ramps. The transforms
/// are catenae's, not DspTap's, so a `double` object stands from TapTools' kernel by what two
/// engines' roundings make, not by nothing.
///
/// | Contract |                                                                                       |
/// |----------|---------------------------------------------------------------------------------------|
/// | Ports    | `port<S, Ch>` in and out, interleaved, in place                                        |
/// | Geometry | N from 16 to 8192, a power of two; a hop of N/4; the periodic Hann window               |
/// | Latency  | exactly N frames, TapTools'                                                            |
/// | Tail     | 2 N - 1 frames: the segment and its overlap-add                                         |
/// | Formats  | `float` and `double`                                                                   |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SPECTRAL_H
#define CATTOOLS_SPECTRAL_H

#include <algorithm>
#include <array>
#include <cstddef>
#include <type_traits>
#include <utility>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "catenae/steady.h"
#include "catenae/stft.h"
#include "catenae/window.h"

namespace cattools {

    /// Calls `fn(std::integral_constant<std::size_t, N>{})` where `n` is a size the spectral
    /// objects take, 16 to 8192, a power of two; false, and no call, where it is not.
    template <typename Fn>
    bool with_fft_size(int n, Fn&& fn) {
        switch (n) {
        case 16:
            fn(std::integral_constant<std::size_t, 16>{});
            return true;
        case 32:
            fn(std::integral_constant<std::size_t, 32>{});
            return true;
        case 64:
            fn(std::integral_constant<std::size_t, 64>{});
            return true;
        case 128:
            fn(std::integral_constant<std::size_t, 128>{});
            return true;
        case 256:
            fn(std::integral_constant<std::size_t, 256>{});
            return true;
        case 512:
            fn(std::integral_constant<std::size_t, 512>{});
            return true;
        case 1024:
            fn(std::integral_constant<std::size_t, 1024>{});
            return true;
        case 2048:
            fn(std::integral_constant<std::size_t, 2048>{});
            return true;
        case 4096:
            fn(std::integral_constant<std::size_t, 4096>{});
            return true;
        case 8192:
            fn(std::integral_constant<std::size_t, 8192>{});
            return true;
        default:
            return false;
        }
    }


    /// `Op` between an STFT of N and its inverse, over `Ch` interleaved channels.
    template <typename S, std::size_t N, template <typename, std::size_t, std::size_t> class Op, std::size_t Ch = 1>
    class spectral_stage : public catenae::one_to_one {
        static_assert(N >= 16 && N <= 8192 && (N & (N - 1)) == 0, "cattools: N is a power of two, 16 to 8192");

      public:
        static constexpr std::size_t size = N;         ///< the segment, in frames
        static constexpr std::size_t hop  = N / 4;     ///< TapTools' overlap of 4
        static constexpr std::size_t bins = N / 2 + 1; ///< a channel's, DC to Nyquist

        using op_type                               = Op<S, bins, Ch>;       ///< what is done to the spectra
        using input_port                            = catenae::port<S, Ch>;  ///< the input
        using output_port                           = catenae::port<S, Ch>;  ///< the output, N frames later
        using workspace                             = catenae::no_workspace; ///< nothing: the region's is in the state
        using sample_type                           = S;                     ///< its type
        using design_type                           = typename op_type::design_type;   ///< the operation's
        using spec_type                             = typename design_type::spec_type; ///< what a design is made from
        static constexpr bool           is_in_place = true;
        static constexpr bool           has_exact_latency = true;                        ///< every frequency alike
        static constexpr catenae::ratio exact_latency{static_cast<std::uint32_t>(N), 1}; ///< TapTools'

      private:
        using stft_type  = catenae::stft<S, N, hop, Ch>;
        using istft_type = catenae::istft<S, N, hop, Ch>;
        using inner_type = decltype(std::declval<stft_type>() | std::declval<op_type>() | std::declval<istft_type>());
        using region     = catenae::steady<inner_type>;
        static_assert(region::exact_latency == catenae::ratio{static_cast<std::uint32_t>(N - 1), 1},
                      "cattools: the region is N - 1 frames late");

      public:
        /// The stage's memory: the region's, its workspace, and the frame held back.
        struct state {
            typename region::state     inner; ///< the STFT's, the operation's and the inverse's
            typename region::workspace ws;    ///< what a call of the region needs
            std::array<S, Ch>          held;  ///< the frame a frame late
        };

        /// The operation of `design` between an STFT and its inverse.
        explicit spectral_stage(const design_type& design) noexcept
        : m_region(stft_type{catenae::window::hann} | op_type{design} | istft_type{catenae::window::hann}) {}

        /// The stage of `spec` at `rate`, or the designer's status. Outside the audio path.
        static catenae::expected<spectral_stage, catenae::status> make(const spec_type& spec, double rate) noexcept {
            const auto design = design_type::make(spec, rate);
            if (!design) {
                return catenae::unexpected<catenae::status>(design.error());
            }
            return spectral_stage(*design);
        }

        /// The design it runs.
        const design_type& design() const noexcept {
            return catenae::stage<op_type>(m_region.inner()).design();
        }

        /// A new design, from the next frame of the spectrum.
        void set_design(const design_type& design) noexcept {
            catenae::apply_design<op_type>(m_region.inner(), design);
        }

        /// At rest.
        void reset(state& st) const noexcept {
            m_region.reset(st.inner);
            st.held = {};
        }

        /// N frames, exactly.
        catenae::stage_latency latency() const noexcept {
            return {static_cast<float>(N), 0.0f};
        }

        /// The segment and its overlap-add, and the frame held back.
        std::size_t tail_frames() const noexcept {
            return 2 * N - 1;
        }

        /// The same.
        std::size_t practical_tail_frames() const noexcept {
            return 2 * N - 1;
        }

        /// None: zeros transform to zeros.
        static constexpr float flush_residue() noexcept {
            return 0.0f;
        }

        /// The operation over `in` into `out`, N frames later.
        std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
            const std::size_t frames = std::min(in.size(), out.size()) / Ch;
            static_cast<void>(m_region.run(st.inner, st.ws, in.first(frames * Ch), out.first(frames * Ch)));
            for (std::size_t n = 0; n < frames; ++n) {
                for (std::size_t c = 0; c < Ch; ++c) {
                    std::swap(out[n * Ch + c], st.held[c]);
                }
            }
            return frames;
        }

      private:
        region m_region;
    };

} // namespace cattools


namespace catenae {

    template <typename S, std::size_t N, template <typename, std::size_t, std::size_t> class Op, std::size_t Ch>
    struct is_stage<cattools::spectral_stage<S, N, Op, Ch>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_SPECTRAL_H
