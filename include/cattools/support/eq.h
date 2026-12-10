/// @file eq.h
/// @brief `cattools::eq_section`: one of catenae's cookbook sections, ramped, as a voicing EQ.
///
/// TapTools' distortions voice their output with RBJ cookbook sections (Bristow-Johnson, "Cookbook
/// formulae for audio EQ biquad filter coefficients"), redesigned every frame a control moves.
/// Here each is catenae's `ramped_biquad` of one section, made by catenae's cookbook, which ramps
/// its coefficients to a new design over the design's frames. Both run the section in transposed
/// direct form II; catenae's cookbook computes the coefficients by expressions of its own, so they
/// stand from TapTools' by a rounding.
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_SUPPORT_EQ_H
#define CATTOOLS_SUPPORT_EQ_H

#include <cstddef>
#include <cstdint>

#include "catenae/biquad_design.h"
#include "catenae/expected.h"
#include "catenae/ramped_biquad.h"

namespace cattools {

    /// One cookbook section over `Ch` channels, ramped.
    template <typename S, std::size_t Ch>
    using eq_section = catenae::ramped_biquad<S, Ch, 1>;


    /// A section's design that a design can hold by value: flat, a peaking section of 0 dB, where
    /// it is made with none (catenae's has no default). Plain, trivially copyable numbers.
    template <typename S>
    class eq_setting {
      public:
        using design_type = catenae::ramped_biquad_design<S, 1>; ///< what it holds

        /// Flat, jumped to. Designs a filter: outside the audio path.
        eq_setting() noexcept
        : m_design{*catenae::biquad_design<S, 1>::make(
                       catenae::biquad_spec{catenae::biquad_response::peaking, 0.1, 0.7071067811865476, 0.0}),
                   0} {}

        /// `design`.
        explicit eq_setting(const design_type& design) noexcept
        : m_design(design) {}

        /// The section's design.
        const design_type& get() const noexcept {
            return m_design;
        }

      private:
        design_type m_design;
    };


    /// A plain section's design that a design can hold by value: flat, a peaking section of 0 dB,
    /// where it is made with none. Plain, trivially copyable numbers.
    template <typename S>
    class section_setting {
      public:
        using design_type = catenae::biquad_design<S, 1>; ///< what it holds

        /// Flat. Designs a filter: outside the audio path.
        section_setting() noexcept
        : m_design{*design_type::make(
              catenae::biquad_spec{catenae::biquad_response::peaking, 0.1, 0.7071067811865476, 0.0})} {}

        /// `design`.
        explicit section_setting(const design_type& design) noexcept
        : m_design(design) {}

        /// The section's design.
        const design_type& get() const noexcept {
            return m_design;
        }

      private:
        design_type m_design;
    };


    /// The design of a cookbook section of `response` at `hz` and `rate`, Q `q` and `gain_db`,
    /// ramped over `ramp_frames`; or the cookbook's status.
    template <typename S>
    catenae::expected<eq_setting<S>, catenae::status> eq_design(catenae::biquad_response response, double hz, double q,
                                                                double gain_db, double rate,
                                                                std::uint32_t ramp_frames) noexcept {
        const auto filter = catenae::biquad_design<S, 1>::make(catenae::biquad_spec{response, hz / rate, q, gain_db});
        if (!filter) {
            return catenae::unexpected<catenae::status>(filter.error());
        }
        return eq_setting<S>(catenae::ramped_biquad_design<S, 1>{*filter, ramp_frames});
    }

} // namespace cattools

#endif // CATTOOLS_SUPPORT_EQ_H
