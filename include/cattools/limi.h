/// @file limi.h
/// @brief `cattools::limi_stage`: tap.limi~, a linked stereo look-ahead limiter with a DC blocker,
/// pre and post gain, and linear or exponential recovery.
///
/// The Max object's own DSP at TapTools-Max 73c2e68, which has no kernel of TapTools: the wrapper's
/// port of ttblue's `tt_limiter`, its expressions in their order, which the battery pins. A frame
/// is scaled by the preamp, has its DC blocked (y = x - x[n - 1] + 0.9997 y[n - 1], each value
/// under 1e-15 taken as 0), is stored at the postamp's level, and its peak over both channels sets
/// the gain: where peak times the recovering gain passes the threshold, the gain falls to threshold
/// over peak there and rises back over the `Lookahead` frames before it, linearly or as a square,
/// stopping at the first frame already lower. The output is the frame `Lookahead` frames back times
/// its gain. The gain recovers by 1000 / (release rate) a frame, times 0.5 (linear) or 0.707 times
/// the gain above 0.01 (exponential); a release of 0 ms recovers at once, its step infinite, and
/// one too long to step at all as one of 100 s.
///
/// The look-ahead is the type's, 1 to 255 frames, as catenae's `limiter`'s is, so the latency is
/// exact; the Max object's attribute is the choice of type. The ring holds `Lookahead + 1` frames,
/// where the Max object's holds 256, which changes no value. A new design applies from the next
/// call; the `clear` message is a count of clears in the spec, taken up at the next call. In
/// `double` a frame is the Max object's to the bit.
///
/// | Contract   |                                                                                     |
/// |------------|-------------------------------------------------------------------------------------|
/// | Ports      | `port<S, 2>` in and out, the two channels linked                                    |
/// | Spec       | threshold, preamp and postamp in dB; release in ms; linear or exponential; the DC   |
/// |            | blocker; the clears                                                                 |
/// | Formats    | `float` and `double`                                                                |
/// | Latency    | `Lookahead` frames, exact                                                           |
/// | Tail       | `Lookahead` frames, endless with the DC blocker, whose memory decays on              |
/// |            | (`endless_tail`)                                                                    |
/// | Refused    | a number not finite, `invalid_argument`; a rate not above 0 or a release below 0,    |
/// |            | `out_of_range`                                                                      |
/// | Not ported | `bypass` and `mute`, which are the host's; the look-ahead at run time, which is the  |
/// |            | type's                                                                              |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_LIMI_H
#define CATTOOLS_LIMI_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "catenae/expected.h"
#include "catenae/stage.h"
#include "cattools/host.h"
#include "cattools/namespace.h"
#include "cattools/support/tail.h"

CATTOOLS_BEGIN_NAMESPACE


/// tap.limi~'s attributes, and its `clear` message as a count of clears.
struct limi_spec {
    double        threshold_db = 0.0;     ///< the ceiling, dB
    double        preamp_db    = 0.0;     ///< before the limiter, dB
    double        postamp_db   = 0.0;     ///< after it, dB
    double        release_ms   = 1000.0;  ///< the gain's recovery
    bool          linear       = false;   ///< linear recovery, or exponential
    bool          dc_blocker   = true;    ///< the DC blocker in the path
    std::uint32_t clears       = 0;       ///< a change clears the limiter
    double        rate_hz      = 48000.0; ///< the rate it runs at, frames per second

    /// A copy with this `rate_hz`.
    constexpr limi_spec with_rate_hz(double value) const noexcept {
        return catenae::with(*this, &limi_spec::rate_hz, value);
    }
};


/// The limiter's numbers.
template <typename S>
struct limi_design {
    S             threshold;  ///< amplitude
    S             preamp;     ///< amplitude
    S             postamp;    ///< amplitude
    S             recover;    ///< the gain's step a frame
    bool          linear;     ///< the recovery's law
    bool          dc_blocker; ///< in the path
    std::uint32_t clears;     ///< the clears asked for

    /// The design of `spec`, or `invalid_argument` where a number is not finite and `out_of_range`
    /// where the rate is not above 0 or the release below 0.
    static catenae::expected<limi_design, catenae::status> from_spec(const limi_spec& spec) noexcept {
        if (!(std::isfinite(spec.threshold_db) && std::isfinite(spec.preamp_db) && std::isfinite(spec.postamp_db)
              && std::isfinite(spec.release_ms) && std::isfinite(spec.rate_hz))) {
            return catenae::unexpected<catenae::status>(catenae::status::invalid_argument);
        }
        if (!(spec.rate_hz > 0.0) || spec.release_ms < 0.0) {
            return catenae::unexpected<catenae::status>(catenae::status::out_of_range);
        }
        const double sr      = spec.rate_hz;
        double       recover = 1000.0 / (spec.release_ms * sr);
        if (!(recover > 0.0)) { // a release too long to step: the Max object's 100 s
            recover = 1000.0 / (100000.0 * sr);
        }
        recover *= spec.linear ? 0.5 : 0.707;
        return limi_design{
            amp(spec.threshold_db), amp(spec.preamp_db), amp(spec.postamp_db), static_cast<S>(recover), spec.linear,
            spec.dc_blocker,        spec.clears};
    }

  private:
    static S amp(double db) noexcept {
        return static_cast<S>(std::pow(10.0, db * 0.05));
    }
};


/// tap.limi~: a linked stereo look-ahead limiter of `Lookahead` frames, 1 to 255.
template <typename S, std::size_t Lookahead = 100>
class limi_stage : public catenae::one_to_one {
    static_assert(Lookahead >= 1 && Lookahead <= 255, "a look-ahead of 1 to 255 frames, as the Max object's");
    static constexpr std::size_t k_ring = Lookahead + 1;

  public:
    using input_port                                  = catenae::port<S, 2>;   ///< left, right
    using output_port                                 = catenae::port<S, 2>;   ///< limited, `Lookahead` frames late
    using workspace                                   = catenae::no_workspace; ///< nothing
    using sample_type                                 = S;                     ///< its type
    using design_type                                 = limi_design<S>;        ///< what it runs
    using spec_type                                   = limi_spec;             ///< what a design is made from
    static constexpr std::size_t    lookahead         = Lookahead;             ///< frames
    static constexpr bool           is_in_place       = true;
    static constexpr bool           has_exact_latency = true;
    static constexpr catenae::ratio exact_latency{static_cast<std::uint32_t>(Lookahead), 1};

    /// The rings, the gain and the DC blocker's memory.
    struct state {
        std::array<S, k_ring> left;      ///< the frames, at the postamp's level
        std::array<S, k_ring> right;     ///< the same
        std::array<S, k_ring> gain;      ///< each frame's gain
        std::size_t           at;        ///< the frame being written
        S                     last;      ///< the gain at the frame before
        S                     in_left;   ///< the DC blocker's input, the frame before
        S                     out_left;  ///< its output
        S                     in_right;  ///< the same, right
        S                     out_right; ///< the same
        std::uint32_t         clears;    ///< the clears taken up
    };

    /// A limiter of `design`.
    explicit limi_stage(const design_type& design) noexcept
    : m_design(design) {}

    /// The limiter of `spec`, or the designer's status. Outside the audio path.
    static catenae::expected<limi_stage, catenae::status> from_spec(const limi_spec& spec) noexcept {
        const auto design = design_type::from_spec(spec);
        if (!design) {
            return catenae::unexpected<catenae::status>(design.error());
        }
        return limi_stage(*design);
    }

    /// The design it runs.
    const design_type& design() const noexcept {
        return m_design;
    }

    /// A new design from the next call.
    void set_design(const design_type& design) noexcept {
        m_design = design;
    }

    /// The Max object's reset: empty rings, every gain 1.
    void reset(state& st) const noexcept {
        clear(st);
        st.clears = m_design.clears;
    }

    /// The look-ahead, exactly.
    static constexpr catenae::stage_latency latency() noexcept {
        return {static_cast<float>(Lookahead), 0.0f};
    }

    /// The ring empties, or endless where the DC blocker's memory decays on.
    std::size_t tail_frames() const noexcept {
        return m_design.dc_blocker ? endless_tail : Lookahead;
    }

    /// The same.
    std::size_t practical_tail_frames() const noexcept {
        return tail_frames();
    }

    /// None.
    static constexpr float flush_residue() noexcept {
        return 0.0f;
    }

    /// The limiter over `in` into `out`.
    std::size_t run(state& st, workspace&, catenae::span<const S> in, catenae::span<S> out) const noexcept {
        if (st.clears != m_design.clears) {
            clear(st);
            st.clears = m_design.clears;
        }
        const limi_design<S>& d      = m_design;
        const std::size_t     frames = std::min(in.size(), out.size()) / 2;
        for (std::size_t n = 0; n < frames; ++n) {
            S ch1 = in[2 * n] * d.preamp;
            S ch2 = in[2 * n + 1] * d.preamp;
            if (d.dc_blocker) {
                st.out_left  = anti_denormal(ch1 - st.in_left + (st.out_left * S(0.9997)));
                st.in_left   = anti_denormal(ch1);
                st.out_right = anti_denormal(ch2 - st.in_right + (st.out_right * S(0.9997)));
                st.in_right  = anti_denormal(ch2);
                ch1          = st.out_left;
                ch2          = st.out_right;
            }
            st.left[st.at]  = ch1 * d.postamp;
            st.right[st.at] = ch2 * d.postamp;
            const S peak    = std::max(std::abs(ch1), std::abs(ch2));
            const S rising =
                d.linear ? (st.last + d.recover) : (st.last + d.recover * ((st.last > S(0.01)) ? st.last : S(1)));
            const S maybe  = (rising > d.threshold) ? d.threshold : rising;
            st.gain[st.at] = maybe;
            if (peak * maybe > d.threshold) {
                lower(st, d.threshold / peak);
            }
            const std::size_t back = st.at + 1 == k_ring ? 0 : st.at + 1; // Lookahead frames before
            out[2 * n]             = st.left[back] * st.gain[back];
            out[2 * n + 1]         = st.right[back] * st.gain[back];
            st.last                = st.gain[st.at];
            st.at                  = back;
        }
        return frames;
    }

  private:
    static constexpr S k_recip = S(1.0 / static_cast<double>(Lookahead));

    static S anti_denormal(S x) noexcept {
        return (std::abs(x) < S(1e-15)) ? S(0) : x;
    }

    static void clear(state& st) noexcept {
        st.left.fill(S(0));
        st.right.fill(S(0));
        st.gain.fill(S(1));
        st.at        = 0;
        st.last      = S(1);
        st.in_left   = S(0);
        st.out_left  = S(0);
        st.in_right  = S(0);
        st.out_right = S(0);
    }

    // The gain at this frame and the Lookahead - 1 before it, rising back from `curgain`, each
    // lowered until one is already lower.
    void lower(state& st, S curgain) const noexcept {
        const S     inc = m_design.threshold - curgain;
        S           acc = S(0);
        std::size_t ind = st.at;
        for (std::size_t i = 0; i < Lookahead; ++i) {
            const S newgain = m_design.linear ? (curgain + inc * acc) : (curgain + inc * (acc * acc));
            if (newgain < st.gain[ind]) {
                st.gain[ind] = newgain;
            }
            else {
                break;
            }
            acc += k_recip;
            ind = ind == 0 ? k_ring - 1 : ind - 1;
        }
    }

    design_type m_design;
};


/// tap.limi~ as a host holds it.
template <typename S, std::size_t Lookahead = 100>
using limi = host<limi_stage<S, Lookahead>>;

CATTOOLS_END_NAMESPACE


namespace catenae {

    template <typename S, std::size_t Lookahead>
    struct is_stage<cattools::limi_stage<S, Lookahead>> : std::true_type {};

} // namespace catenae

#endif // CATTOOLS_LIMI_H
