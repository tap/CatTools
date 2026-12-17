# Notices

CatTools carries code from TapTools (`tap/TapTools`), at the commit named for each file below,
under TapTools' license, which follows. CatTools itself has no license yet.

| CatTools | Carried from TapTools | At | What |
|---|---|---|---|
| `include/cattools/svf.h` | `include/taptools/svf.h` | `a2b2260` | the mapping from tap.svf~'s parameters: ranges, the order's sections, resonance to Q, the smoothing time |
| `include/cattools/tr808/circuit.h` | `bridged_t.h`, `swing_vca.h`, `vca.h`, `metal_bank.h` | `a2b2260` | the first-order section, the bridged-T resonator, the decay envelope, the seeded noise, the band-pass, the oscillator bank, the swing VCA, the trigger bus: their equations and constants, each block's numbers split from its memory |
| `include/cattools/tr808/kick.h` | `tr808_kick.h` | `a2b2260` | the bass drum's circuit, its constants and its bends |
| `include/cattools/tr808/snare.h` | `tr808_snare.h` | `a2b2260` | the snare's circuit, its constants and its bends |
| `include/cattools/tr808/tom.h` | `tr808_tom.h` | `a2b2260` | the toms' and congas' circuit, the chart's tunings |
| `include/cattools/tr808/rim.h` | `tr808_rim.h` | `a2b2260` | the rimshot's and claves' circuit |
| `include/cattools/tr808/clap.h` | `tr808_clap.h` | `a2b2260` | the handclap's and maracas' circuit |
| `include/cattools/tr808/cowbell.h` | `tr808_cowbell.h` | `a2b2260` | the cowbell's circuit |
| `include/cattools/tr808/hat.h` | `tr808_hat.h` | `a2b2260` | the hi-hats' circuit and the choke |
| `include/cattools/tr808/cymbal.h` | `tr808_cymbal.h` | `a2b2260` | the cymbal's circuit |
| `include/cattools/ladder.h` | `ladder.h` | `a2b2260` | the ladder's core: its prediction, its two solvers and their tolerances, the asymmetry, the compensation, the modes' mixes, the ranges |
| `include/cattools/diode.h` | `diode_ladder.h` | `a2b2260` | the diode ladder's core: its closed-form linear solve, the secant gains, its two solvers, the feedback high-pass, the tuning, the ranges |
| `include/cattools/support/oversampling.h` | `ladder.h`, `diode_ladder.h`, `fuzz.h` | `a2b2260` | how the cores run faster than the rate: the zeros stuffed, the gain, the low-passes' corner, the last output kept; the fuzz's doublings, their order-8 low-passes at 0.225 and the first of each pair kept |
| `include/cattools/tb303.h` | `tb303_voice.h`, `vco.h`, `vca.h` | `a2b2260` | the voice: its envelopes, the accent and its C13 circuit, the envmod law and the square shaper's measured constants (Open303's, as TapTools carries them), the coupling high-passes, the slide, the unit's spread and its draws; the saw, its bend and rounding and its tolerances; the warm VCA's curve |
| `include/cattools/svf_driven.h` | `svf.h` | `a2b2260` | the driven circuit: the drive, the tanh on the band node, the last section's damping past the threshold, with the modes' mixes, the morph, the sections' Qs and the EQ tables the clean circuit's mapping carries |
| `include/cattools/overdrive.h` | `overdrive.h` | `a2b2260` | the feedback clipper: its loop solved without a delay, the shaper and its bias, the clean path, the drive's and the body's laws and the voicing constants, the high-pass, the DC blocker, the two sections' frequencies, Qs and gains, the output's trim |
| `include/cattools/fuzz.h` | `fuzz.h` | `a2b2260` | the two clipping stages: their curves, knees, bias and offset, the coupling filters' corners, the gain's and the edge's laws, the three sections' frequencies, Qs and gains, the DC blocker |
| `include/cattools/support/eq.h` | `overdrive.h`, `fuzz.h` | `a2b2260` | a shelf's Q of the square root of one half |
| `include/cattools/spectral.h` | `stft.h` | `a2b2260` | the scaffold's geometry: the periodic Hann window, a hop of a quarter, a latency of N |
| `include/cattools/nr.h` | `nr.h` | `a2b2260` | the gate: the magnitude scaled by 2/N, the threshold and the soft knee's power, the ranges |
| `include/cattools/spectra.h` | `spectra.h` | `a2b2260` | the remap: the bin read, rounded half away, what is past Nyquist silent, DC and Nyquist real, the range |
| `include/cattools/vocoder.h` | `vocoder.h` | `a2b2260` | the bank: 24 bands from 50 Hz to 12 kHz, held to 0.45 of the rate, the followers, the sibilance noise and its bands, the equal-power mix, the defaults and ranges |
| `include/cattools/adsr.h` | `adsr.h` | `a2b2260` | the envelope: the analog curve's 1.4 overshoot, its attack's and its settling's laws and the end at 1e-6, Jamoma's TTAdsr curves with their floor at -120 dB, the threshold, the velocity's law, the ranges and the defaults |
| `include/cattools/vca.h` | `vca.h` | `a2b2260` | the three circuits: the warm stage's normalized biased tanh and its coupling at 20 Hz, the swing stage's curve, the drive's and the bias's defaults |
| `include/cattools/autowah.h` | `autowah.h`, `svf.h` | `a2b2260` | the envelope filter: the follower and its rectifiers, the sweep's knee of 1.5 and its law, the cutoff's floor and ceiling, the sensitivity's floor as off, the section's damping clean and driven and its tanh, the equal-power mix, the ranges, the defaults and the four factory voicings |
| `include/cattools/touche.h` | `touche.h` | `a2b2260` | the intensity key: Quartier et al.'s Table II as TapTools carries it, the travel of 9.5 mm and 9.6 N, Fritsch and Carlson's interpolant with its end slopes, the table of 1,025 points over the measured band, the silence below it, the lookup |
| `include/cattools/triode.h` | `ondes.h` | `a2b2260` | the triode stage: TASLP Table II's tube parameters and operating points, the enhanced Koren plate current and the grid current, the load line's bisection, the cathode's damped self-bias, the curve of 1,025 points over +-30 V, the small-signal gain's normalization, the coupling's and the plate's corners |
| `include/cattools/ondes.h` | `ondes.h` | `a2b2260` | the voice: the heterodyne envelope's closed form and the detector, the ribbon's law, the nominal grid drives, the key's place, the polarity, the power stage, the DC blocker, the factors and their decimator's corner, the defaults |
| `include/cattools/diffuseur.h` | `diffuseur.h`, `tape_loop.h`, `vca.h` | `a2b2260` | the diffuseurs: the transducer's squared term, saturator and DC blocker, the equal-power mix, the plate's eight Rayleigh ratios, weights, doublet split and scatter, the two-pole resonator's normalization and pole cap, the strings' loop length, Hermite read, damping and loop-gain compensation and cap, the twelve tunings and their scatter's hash, the sum's normalization, the ranges and the defaults |
| `include/cattools/step_seq.h` | `step_seq.h` | `a2b2260` | the rows: the step a phase is in and its entering, the swing's late odd steps and a step's position, the 64 steps and the sixteen slots, the pulse's rounding, the gate's 1 and 2, its close at half a span and the slide's hold, the transpose, a pattern taking over at once, at the step or at the cycle |
| `include/cattools/vco.h` | `vco.h` | `a2b2260` | the pitch: the frequency's range, detune, drift's and jitter's sample-and-hold noise and their low-passes, the vibrato and its delay, the bend, the keyboard track, their order and the increment's limit of 0.49; the unit's tolerances drawn from the seed's stream, the rounding one-pole, the morph's crossfade, the defaults and the ranges |
| `include/cattools/stammer.h` | `stammer.h`, `tape_loop.h`, `swing_vca.h` | `a2b2260` | the stutter: the grid's countdown, the order of the dice (fire, division, repeats, jump, reverse), the slice's length and origin, the quarter-sine flanks, the equal-power mix, the history's sizing and its floor of 8 frames, the xorshift64* stream and its seeding, the ranges and the defaults |
| `include/cattools/scrub.h` | `scrub.h`, `tape_loop.h` | `a2b2260` | the playhead: the grain scheduler and its six grains, the Hann window, the Hermite read, the phase-continuous head and its wander of three grains, the spray's draw only where armed, the drift, the freeze, the overlap's normalization, the mix and level, the ranges and the defaults |
| `include/cattools/airport.h` | `airport.h`, `tape_loop.h` | `a2b2260` | the loops: a lane's head that plays then records at a whole frame, the splice that keeps the head modulo the new length, the reel's sizing and its floor of 8 frames, the least loop of half a second, the shading (TapTools' wear at no drive: the one-pole's exact coefficient, the normalized DC blocker at 0.999 and its flush below 1e-15, bypassed at 20 kHz), the equal-power pan with exact ends, the composite period's arithmetic, the ranges and the defaults |

CatTools also carries its tooling from catenae (`tap/catenae`, at `77d0171`), its own
submodule, which has no license yet: `.clang-format`, `.clang-tidy`, `scripts/tidy.sh` and the
pre-commit configuration, each changed only for CatTools' paths.

TapTools' license:

```
MIT License

Copyright (c) 2002-2026 Timothy Place and the TapTools contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
