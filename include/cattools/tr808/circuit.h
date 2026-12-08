/// @file circuit.h
/// @brief The TR-808 voices' shared circuit blocks, each split into the numbers a design holds
/// and the state a voice carries.
///
/// What every voice of `cattools/tr808/` is built from, carried from TapTools' `bridged_t.h`,
/// `swing_vca.h`, `vca.h` and `metal_bank.h` at a2b2260: a first-order section by the bilinear
/// transform, the bridged-T resonator solved by trapezoidal companion models (Werner, Abel and
/// Smith, "A Physically-Informed, Circuit-Bendable, Digital Model of the Roland TR-808 Bass Drum
/// Circuit", DAFx-14), the RC decay envelope, the seeded white noise, the constant-peak band-pass
/// biquad (Bristow-Johnson's cookbook), the six-oscillator bank of the metallic voices, and the
/// swing-type VCA's symmetric saturator. TapTools' blocks hold their coefficients and their
/// memory together; here each block's numbers (a design's, made between calls) are a trivially
/// copyable struct whose `make()` computes them in the voice's own type, and its memory is a
/// plain struct the voice's state holds. In `double` every expression is TapTools' own, in its
/// order, so a `double` voice is TapTools' output to the last bits of a few roundings; in `float`
/// the same expressions run in `float`.
///
/// | Block         | Numbers (design)                         | Memory (state)                   |
/// |---------------|------------------------------------------|----------------------------------|
/// | `first_order` | n0, n1, d1 of H(s) = (b1 s + b0)/(a1 s + a0) | one value                   |
/// | `bridged_t`   | five conductances and the leg            | two history currents, two nodes  |
/// | `decay_env`   | the rise's and the fall's coefficients   | the envelope and its target      |
/// | `white_noise` | the seed                                 | xorshift64*'s word               |
/// | `bandpass`    | b0, a1, a2 of the cookbook's band-pass   | two values                       |
/// | `metal_bank`  | six phase increments                     | six phases and six outputs       |
//
// Copyright 2026 Timothy Place

#ifndef CATTOOLS_TR808_CIRCUIT_H
#define CATTOOLS_TR808_CIRCUIT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace cattools {
    namespace tr808 {

        /// pi, in the voice's type.
        template <typename S>
        inline constexpr S k_pi = S(3.14159265358979323846);

        /// The level above which a trigger input's rising edge fires a voice, its height (held to
        /// 0 to 1) the accent: the Max wrappers' threshold.
        template <typename S>
        inline constexpr S k_edge_threshold = S(1e-3);


        /// Whether every one of `values` is finite.
        template <typename... T>
        inline bool all_finite(T... values) noexcept {
            return (std::isfinite(values) && ...);
        }


        /// A first-order section H(s) = (b1 s + b0) / (a1 s + a0) by the untuned bilinear
        /// transform (c = 2 fs, the paper's choice), direct form II transposed.
        template <typename S>
        struct first_order {
            S n0 = S(1); ///< the input's coefficient
            S n1 = S(0); ///< the state's input coefficient
            S d1 = S(0); ///< the state's feedback

            /// The section of the analog prototype `b1 s + b0` over `a1 s + a0` at `rate`.
            static first_order make(S b1, S b0, S a1, S a0, S rate) noexcept {
                const S     c   = S(2) * rate;
                const S     a0d = a1 * c + a0;
                first_order f{};
                f.n0 = (b1 * c + b0) / a0d;
                f.n1 = (b0 - b1 * c) / a0d;
                f.d1 = (a0 - a1 * c) / a0d;
                return f;
            }

            /// The one-pole high-pass s tau / (s tau + 1) at `hz`.
            static first_order highpass(S hz, S rate) noexcept {
                const S tau = S(1) / (S(2) * k_pi<S> * hz);
                return make(tau, S(0), tau, S(1), rate);
            }

            /// The one-pole low-pass 1 / (s tau + 1) at `hz`.
            static first_order lowpass(S hz, S rate) noexcept {
                const S tau = S(1) / (S(2) * k_pi<S> * hz);
                return make(S(0), S(1), tau, S(1), rate);
            }

            /// One sample through the section whose memory is `z`.
            S process(S& z, S x) const noexcept {
                const S y = n0 * x + z;
                z         = n1 * x - d1 * y;
                return y;
            }
        };


        /// The bridged-T resonator's memory.
        template <typename S>
        struct bridged_t_state {
            S ieq_in;  ///< the inner arm's history current
            S ieq_out; ///< the outer arm's
            S v_comm;  ///< the centre node, after the last sample
            S v_out;   ///< the op-amp's output, after the last sample
        };


        /// The bridged-T op-amp resonator, the 808's universal voice circuit: capacitive arms from
        /// the inverting node to the centre and from the centre to the output, a resistive bridge
        /// across both, a leg from the centre to ground and up to two injections into the centre.
        /// Rings at 1 / (2 pi sqrt(R_leg R_bridge C_a C_b)). Component values in ohms and farads.
        template <typename S>
        struct bridged_t {
            S g_in    = S(0); ///< the inner arm's companion conductance, 2 C / T
            S g_out   = S(0); ///< the outer arm's
            S g_br    = S(0); ///< the bridge's conductance
            S g_inj_a = S(0); ///< injection A's, 0 where there is none
            S g_inj_b = S(0); ///< injection B's
            S r_leg   = S(0); ///< the leg's resistance at rest

            /// The resonator of these parts at `rate`, its arms scaled by `cap_scale` (held to 1/16
            /// to 16: the "tuning" bend, fc by its reciprocal). A zero injection resistor is none.
            static bridged_t make(S c_arm_in, S c_arm_out, S r_bridge, S r_inject_a, S r_inject_b, S r_leg, S rate,
                                  S cap_scale = S(1)) noexcept {
                const S   scale = std::clamp(cap_scale, S(0.0625), S(16));
                const S   t     = S(1) / rate;
                bridged_t b{};
                b.g_in    = S(2) * c_arm_in * scale / t;
                b.g_out   = S(2) * c_arm_out * scale / t;
                b.g_br    = S(1) / r_bridge;
                b.g_inj_a = r_inject_a > S(0) ? S(1) / r_inject_a : S(0);
                b.g_inj_b = r_inject_b > S(0) ? S(1) / r_inject_b : S(0);
                b.r_leg   = r_leg;
                return b;
            }

            /// One sample: `v_plus` on the non-inverting input, `v_inject_a` and `v_inject_b`
            /// behind the injection resistors, `leg` the leg's resistance now (held to 1 ohm).
            /// Returns the op-amp's output; the centre node is `st.v_comm` after it.
            S process(bridged_t_state<S>& st, S v_plus, S v_inject_a, S v_inject_b, S leg) const noexcept {
                const S g_leg = S(1) / std::max(leg, S(1));
                // KCL at the inverting node (pinned to v_plus) and at the centre, the two unknowns
                // the centre node and the output.
                const S g_sum = g_in + g_out + g_inj_a + g_inj_b + g_leg;
                const S r1    = (g_in + g_br) * v_plus - st.ieq_in;
                const S r2    = g_in * v_plus - st.ieq_in + st.ieq_out + g_inj_a * v_inject_a + g_inj_b * v_inject_b;
                const S det   = -(g_in * g_out + g_br * g_sum);
                st.v_comm     = (-g_out * r1 - g_br * r2) / det;
                st.v_out      = (g_in * r2 - g_sum * r1) / det;
                // The companions: Ieq' = 2 G v - Ieq.
                const S v_arm_in  = v_plus - st.v_comm;
                const S v_arm_out = st.v_comm - st.v_out;
                st.ieq_in         = S(2) * g_in * v_arm_in - st.ieq_in;
                st.ieq_out        = S(2) * g_out * v_arm_out - st.ieq_out;
                // TapTools' guard: a decayed tail's history currents shrink for ever.
                if (std::abs(st.ieq_in) < S(1e-30)) {
                    st.ieq_in = S(0);
                }
                if (std::abs(st.ieq_out) < S(1e-30)) {
                    st.ieq_out = S(0);
                }
                return st.v_out;
            }

            /// One sample with no injections and the leg at rest.
            S process(bridged_t_state<S>& st, S v_plus) const noexcept {
                return process(st, v_plus, S(0), S(0), r_leg);
            }
        };


        /// The amplitude time constant of a bridged-T's ring with no injections: 2 R_bridge C_a C_b /
        /// (C_a + C_b), from its denominator R_leg R_bridge C_a C_b s^2 + R_leg (C_a + C_b) s + 1.
        template <typename S>
        S ring_tau(S r_bridge, S c_a, S c_b) noexcept {
            return S(2) * r_bridge * c_a * c_b / (c_a + c_b);
        }


        /// The resistance of a bridged-T voiced to ring at `fc` Hz and fall 40 dB in `decay_s`
        /// seconds with bridge `r_bridge`: the leg, and the equal arms' capacitance.
        template <typename S>
        struct voicing {
            S r_leg; ///< ohms
            S c_arm; ///< farads, each arm

            /// TapTools' voicing: -40 dB is 4.6 amplitude time constants, Q = pi fc tau, and
            /// Q = sqrt(R_bridge / R_leg) / 2.
            static voicing make(S fc, S decay_s, S r_bridge) noexcept {
                const S tau = decay_s / S(4.6);
                const S q   = k_pi<S> * fc * tau;
                voicing v{};
                v.r_leg = r_bridge / (S(4) * q * q);
                v.c_arm = S(1) / (S(2) * k_pi<S> * fc * std::sqrt(v.r_leg * r_bridge));
                return v;
            }
        };


        /// The RC decay envelope's memory.
        template <typename S>
        struct decay_env_state {
            S env;    ///< the envelope
            S target; ///< the level a rise is aiming at; 0 while it falls
        };


        /// Trigger to a level: a one-pole rise, then an exponential fall (the RC discharge).
        /// Retriggering re-aims the rise from where the envelope is.
        template <typename S>
        struct decay_env {
            S attack_a = S(1); ///< the rise's coefficient
            S decay_a  = S(0); ///< the fall's

            /// The envelope rising with time constant `attack_s` and falling with `decay_s` (each
            /// held to a microsecond) at `rate`.
            static decay_env make(S attack_s, S decay_s, S rate) noexcept {
                decay_env e{};
                e.attack_a = S(1) - std::exp(S(-1) / (std::max(attack_s, S(1e-6)) * rate));
                e.decay_a  = std::exp(S(-1) / (std::max(decay_s, S(1e-6)) * rate));
                return e;
            }

            /// Fire: aim at `level`, from which it then falls.
            static void trigger(decay_env_state<S>& st, S level) noexcept {
                st.target = level;
            }

            /// One sample.
            S process(decay_env_state<S>& st) const noexcept {
                return process(st, decay_a);
            }

            /// One sample, falling by `fall` in place of the envelope's own.
            S process(decay_env_state<S>& st, S fall) const noexcept {
                if (st.target > S(0)) {
                    st.env += attack_a * (st.target - st.env);
                    if (st.env >= st.target * S(0.995)) {
                        st.env    = st.target;
                        st.target = S(0);
                    }
                }
                else {
                    st.env *= fall;
                    if (st.env < S(1e-12)) {
                        st.env = S(0);
                    }
                }
                return st.env;
            }
        };


        /// Deterministic white noise in [-1, 1): xorshift64*, keyed by a seed. Its words are the
        /// same in every type; only the last step, to a sample, is the voice's.
        struct white_noise {
            /// The memory a seed starts from: the seed, or the golden ratio's word for 0.
            static constexpr std::uint64_t start(std::uint64_t seed) noexcept {
                return seed != 0 ? seed : 0x9e3779b97f4a7c15ULL;
            }

            /// The next sample.
            template <typename S>
            static S process(std::uint64_t& word) noexcept {
                word ^= word >> 12u;
                word ^= word << 25u;
                word ^= word >> 27u;
                const std::uint64_t r = word * 0x2545f4914f6cdd1dULL;
                return static_cast<S>(r >> 11u) * (S(2) / S(9007199254740992.0)) - S(1);
            }
        };


        /// A constant-peak band-pass biquad (the cookbook's), transposed direct form II.
        template <typename S>
        struct bandpass {
            S b0 = S(0); ///< b2 is -b0 and b1 is 0
            S a1 = S(0); ///< the first feedback
            S a2 = S(0); ///< the second

            /// The band-pass at `fc_hz` of quality `q` at `rate`.
            static bandpass make(S rate, S fc_hz, S q) noexcept {
                const S  w  = S(2) * k_pi<S> * fc_hz / rate;
                const S  al = std::sin(w) / (S(2) * q);
                const S  a0 = S(1) + al;
                bandpass b{};
                b.b0 = al / a0;
                b.a1 = S(-2) * std::cos(w) / a0;
                b.a2 = (S(1) - al) / a0;
                return b;
            }

            /// One sample through the section whose memory is `z`.
            S process(std::array<S, 2>& z, S x) const noexcept {
                const S y = b0 * x + z[0];
                z[0]      = z[1] - a1 * y;
                z[1]      = -b0 * x - a2 * y;
                return y;
            }
        };


        /// The metallic voices' six square oscillators (the hi-hat's, the cymbal's and the
        /// cowbell's), their frequencies from the Service Notes and TapTools' per-unit spread.
        inline constexpr std::size_t k_bank_oscs = 6;


        /// The bank's memory.
        template <typename S>
        struct metal_bank_state {
            std::array<S, k_bank_oscs> phase; ///< each oscillator's phase, 0 to 1
            std::array<S, k_bank_oscs> out;   ///< each one's output, +1 or -1
        };


        /// The six-oscillator bank.
        template <typename S>
        struct metal_bank {
            std::array<S, k_bank_oscs> inc{}; ///< each oscillator's phase increment

            /// The bank at `rate`, every oscillator scaled by `tuning` (held to 1/4 to 4) and each
            /// moved by its own fixed draw from `seed` of up to 20 % times `tolerance` (0 to 1).
            static metal_bank make(S tuning, S tolerance, std::uint64_t seed, S rate) noexcept {
                constexpr S k_hz[k_bank_oscs] = {S(205.3), S(369.6), S(304.4), S(522.7), S(800.0), S(540.0)};
                const S     t                 = std::clamp(tuning, S(0.25), S(4));
                const S     spread            = std::clamp(tolerance, S(0), S(1));
                const auto  key               = seed != 0 ? seed : std::uint64_t{1};
                metal_bank  b{};
                for (std::size_t i = 0; i < k_bank_oscs; ++i) {
                    std::uint64_t s =
                        key * 0x9e3779b97f4a7c15ULL + static_cast<std::uint64_t>(i + 1) * 0xbf58476d1ce4e5b9ULL;
                    s ^= s >> 12u;
                    s ^= s << 25u;
                    s ^= s >> 27u;
                    const S u   = static_cast<S>((s * 0x2545f4914f6cdd1dULL) >> 11u) / S(9007199254740992.0);
                    const S dev = S(1) + (S(2) * u - S(1)) * S(0.20) * spread;
                    b.inc[i]    = k_hz[i] * t * dev / rate;
                }
                return b;
            }

            /// Every oscillator one sample on.
            void process(metal_bank_state<S>& st) const noexcept {
                for (std::size_t i = 0; i < k_bank_oscs; ++i) {
                    st.phase[i] += inc[i];
                    if (st.phase[i] >= S(1)) {
                        st.phase[i] -= S(1);
                    }
                    st.out[i] = st.phase[i] < S(0.4798) ? S(1) : S(-1);
                }
            }

            /// The passive mix, each square +-1/6.
            static S sum(const metal_bank_state<S>& st) noexcept {
                S s = S(0);
                for (const S v : st.out) {
                    s += v;
                }
                return s / static_cast<S>(k_bank_oscs);
            }
        };


        /// The swing-type VCA: `x` times the envelope `env`, then, where `drive` is above 0, the
        /// symmetric saturator tanh(drive v) / drive (unity slope at 0, so quiet tails stay clean).
        template <typename S>
        S swing_vca(S x, S env, S drive) noexcept {
            const S v = x * env;
            return drive > S(0) ? std::tanh(drive * v) / drive : v;
        }


        /// A trigger's accent, 0 to 1, on the 4 to 14 V bus of the family: `lo` to `hi` volts.
        template <typename S>
        S bus_volts(S accent, S lo, S hi) noexcept {
            return lo + std::clamp(accent, S(0), S(1)) * (hi - lo);
        }

    } // namespace tr808
} // namespace cattools

#endif // CATTOOLS_TR808_CIRCUIT_H
