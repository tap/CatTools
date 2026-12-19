# CatTools

TapTools' objects on [catenae](https://github.com/tap/catenae)'s contracts: the portable kernels a
Max package's wrappers call, built against catenae instead of DspTap and TapTools' own DSP.
C++17, no exceptions, no RTTI, no heap.

Each object is what a host holds: parameters in the host's own units, the sample rate among them,
set on a control thread and carried to the audio thread through a catenae `mailbox`, and a block
of audio at a time. The DSP is catenae's stages wherever catenae has one; CatTools adds the mapping
from the host's units to a stage's design, and what changes at run time that a catenae type fixes
at compile time (an order, a mode).

| Object | Header | On catenae's | Ported | Not yet |
|---|---|---|---|---|
| tap.svf~ | `cattools/svf.h` | `svf`, one, two or four sections | the clean circuit: ten modes, orders 2, 4 and 8, resonance, morph, gain, smoothing; the cutoff a signal, catenae's control of frequency | nothing (the driven circuit is `svf_driven.h`) |
| tap.808.kick~ | `cattools/tr808/kick.h` | a stage of its own | the bridged-T bass drum: decay, tone, level and the bends (tuning, pulse, sigh, attack) | |
| tap.808.snare~ | `cattools/tr808/snare.h` | a stage of its own | two resonators and the snappy noise: tone, snappy, level, tuning, drive, seed | |
| tap.808.tom~ | `cattools/tr808/tom.h` | a stage of its own | low, mid and high, tom or conga: tuning, level, drive, seed | a new size or model silencing the voice, as TapTools' does |
| tap.808.rim~ | `cattools/tr808/rim.h` | a stage of its own | rimshot or claves: level, drive | |
| tap.808.clap~ | `cattools/tr808/clap.h` | a stage of its own | handclap or maracas: level, tail, drive, seed | |
| tap.808.cowbell~ | `cattools/tr808/cowbell.h` | a stage of its own | the oscillator bank's pair: level, tuning, tolerance, seed, drive | |
| tap.808.hat~ | `cattools/tr808/hat.h` | a stage of its own | closed and open, two triggers, the choke: decay, the two levels, tuning, tolerance, seed | |
| tap.808.cymbal~ | `cattools/tr808/cymbal.h` | a stage of its own | the bank through strike and body: tone, decay, level, tuning, tolerance, seed | |
| tap.ladder~ | `cattools/ladder.h` | a stage of its own, catenae's `butterworth` around it | the transistor ladder: six modes, frequency, resonance, drive, compensation, asymmetry, gain, the fast and exact solvers, 1, 2 or 4 times the rate; the cutoff a signal, catenae's control of frequency | presets and their morph |
| tap.diode~ | `cattools/diode.h` | a stage of its own, catenae's `butterworth` around it | the TB-303's diode ladder: frequency, resonance, drive, the feedback high-pass, gain, both solvers, 1, 2 or 4 times the rate; the cutoff a signal, catenae's control of frequency | presets and their morph |
| tap.303~ | `cattools/tb303.h` | a stage of its own, over `diode.h`'s core | the whole voice: pitch and gate signals, accent, slide, the C13 sweep, the panel and the Devil Fish bends, the clean and warm VCA, seed and tolerance, the `note`, `bang`, `release`, pitch and `clear` messages | presets and their morph |
| tap.svf~, driven | `cattools/svf_driven.h` | a stage of its own, catenae's `butterworth` around it | the driven circuit: the drive, a tanh on each section's band node, self-oscillation from a resonance of 1/1.05, the clean circuit's modes, orders and parameters, 1, 2 or 4 times the rate; the cutoff a signal, catenae's control of frequency | |
| tap.overdrive~ | `cattools/overdrive.h` | a stage of its own, catenae's `butterworth` and `ramped_biquad` around it | the feedback soft-clipper: drive, body, asymmetry, preamp, output, 1, 2, 4 or 8 times the rate | |
| tap.fuzz~ | `cattools/fuzz.h` | a stage of its own, catenae's `butterworth` and `ramped_biquad` around it | the two clipping stages: gain, edge, asymmetry, bass, treble, contrast, level, 1, 2, 4 or 8 times the rate by doublings | |
| tap.nr~ | `cattools/nr.h` | `stft`, `istft` and `steady`, a stage of spectra between them | the spectral gate: threshold, slope, the FFT size (16 to 8,192, chosen by type) | sizes above 8,192 |
| tap.spectra~ | `cattools/spectra.h` | `stft`, `istft` and `steady`, a stage of spectra between them | the remap of bins: remap, the FFT size (16 to 8,192) | sizes above 8,192 |
| tap.vocoder~ | `cattools/vocoder.h` | a stage of its own over catenae's `biquad` | the 24-band channel vocoder: Q, response, gain, sibilance and its seed, mix | |
| tap.vco~ | `cattools/vco.h` | a generator over catenae's `oscillator`, one for each shape | the analog oscillator: sine, triangle, saw and pulse and the morph between neighbours, width, gain, the pitch's drift, detune, jitter, keyboard track, vibrato with its rate and delay, bend, the unit's tolerances by seed, imperfection, smoothing; the pitch a signal, catenae's control of octaves, the FM a signal, its control of frequency, and hard sync its control of phase | the triangle's skew, which catenae's triangle does not have (tap/catenae#129); presets and their morph |
| tap.adsr~ | `cattools/adsr.h` | a stage of its own | the envelope: the analog curve and Jamoma's hybrid, linear and exponential, attack, decay, sustain, release, the threshold, the velocity's sensitivity; a gate a channel | the `trigger` attribute, which is the host's: it gives a gate of 1 or 0 |
| tap.vca~ | `cattools/vca.h` | a stage of its own | the clean, warm and swing circuits, drive, bias, the warm stage's coupling; the gain a signal, catenae's control of level | the `gain` attribute, which is the host's: it gives the gain as that control |
| tap.autowah~ | `cattools/autowah.h` | a stage of its own | the envelope filter: sensitivity (off at -60 dB, a fixed filter), attack, decay, bias, a signed range, resonance, the low-pass and band-pass nodes, the full- and half-wave rectifiers, drive into the driven circuit at twice the rate, gain, mix; the key catenae's key and the envelope as channels | presets and their morph (the four factory voicings are `autowah_factory`) |
| tap.touche~ | `cattools/touche.h` | a stage of its own | the intensity key: Quartier et al.'s published curve, monotone cubic through its seven points, the travel or the force column, the position the design's and ramped or a signal, catenae's control of level | |
| tap.triode~ | `cattools/triode.h` | a stage of its own | a triode stage on the published tube model: the 6F5, 6C5 and 2A3 at the demodulator's, preamplifier's and power amplifier's points, drive, the coupling's and the plate's corners | |
| tap.ondes~ | `cattools/ondes.h` | a generator of its own, catenae's `butterworth` after it | the voice: the heterodyne envelope in closed form, the detector, the two triodes and the power stage, the key after or before them, depth, the detector's time, drive, polarity, level, 1, 2, 4 or 8 times the rate; the ribbon a signal, catenae's control of octaves, and the key the design's or a signal, its control of level | the waveform registers, which no source gives |
| tap.metallique~ | `cattools/diffuseur.h` | a stage of its own | the gong diffuseur: the moving-iron transducer (drive, asymmetry, saturation), eight plate modes as doublets, pitch, decay, tilt, brightness, the equal-power mix, level | |
| tap.palme~ | `cattools/diffuseur.h` | a stage of its own | the string diffuseur: the same transducer, twelve sympathetic strings chromatic or harmonic, root, decay, damping, detune, the mix, level; loops sized by the type for rates up to 192 kHz | |
| tap.808.seq~ | `cattools/step_seq.h` | a stage of its own | the drum row over a phase: up to 64 steps of velocity, swing, the pulse's length, mute, a pattern taking over now, at the next step or at step 0, the sixteen slots on the control thread (`seq_slots`) | its own clock: a phase drives it, as phasor~ does in Max |
| tap.303.seq~ | `cattools/step_seq.h` | a stage of its own | the bass line over a phase: up to 64 steps of pitch, gate, accent and slide into the TB-303 voice's pitch and gate, swing, transpose, mute, the same takeovers and slots | its own clock, as tap.808.seq~ |
| tap.stammer~ | `cattools/stammer.h` | a stage of its own over a catenae backing | the stutter: a grid of steps, the density that fires a point, divisions, repeats, reverse, a jump back, each repeat's fade, the seed, the input recorded and the mix ramped; the history the caller's storage | |
| tap.scrub~ | `cattools/scrub.h` | a stage of its own over a catenae backing | the granular playhead: position, pitch, drift, freeze, the grain's size, overlap, spray and its seed, mix, level, each ramped; the history the caller's storage | the position and the pitch as signals: the position waits on catenae's `unit::frames`, the pitch on a unit for a transposition (tap/catenae#133) |
| tap.airport~ | `cattools/airport.h` | a stage of its own over a catenae backing | the loop bank: up to eight free-running loops, `loops` of them heard, each with its length (a splice), level, equal-power pan, darken and record gate; smoothing; the tape the caller's storage; `composite_period_seconds()` | the `phase` report, a value the audio thread would post back, which the host does not carry |
| tap.reel~ | `cattools/airport.h` | the same stage, one lane | one free-running loop: length, level, pan, darken, record; the tape the caller's storage | the `phase`, `length` and `samples` reports |
| tap.delay~ | `cattools/delay.h` | catenae's `feedback_delay` over its `dc_blocker`, the line a catenae backing | the feedback delay: time, feedback to 0.99, the equal-power mix, smoothing, the buffer, the Hermite or the truncated read; the time a signal, catenae's control of frames | `interp` at run time: the read is the stage's type |
| tap.tapecho~ | `cattools/tapecho.h` | a stage of its own over a catenae backing | the multi-head tape echo: span, up to four heads each with its ratio, level and equal-power pan, regeneration to 1.5 bounded by the drive's saturator, darken, drive, input, mix, wow and flutter, smoothing; the tape the caller's storage | |
| tap.crossfade~ | `cattools/mixing.h` | a stage of its own | equal power or linear between two inputs; the position a signal, catenae's control of level | |
| tap.pan~ | `cattools/mixing.h` | a stage of its own | linear, square root or equal power from mono to stereo; the position a signal, catenae's control of level | |
| tap.split~ | `cattools/mixing.h` | a stage of its own | a value within its limits, both included, to the first output, anything else to the second, the comparison to the third | the limits as signals: two controls of one unit, which catenae refuses (tap/catenae#135) |
| tap.width~ | `cattools/meters.h` | a stage of its own | the last pulse's width in milliseconds, held | |
| tap.zerox~ | `cattools/meters.h` | a stage of its own | the crossings a frame over the last window, the window's size, and a mark on each crossing | |
| tap.count~ | `cattools/counters.h` | a stage of its own | a gate's count from `low`: `high`, loop (stop) or hold, autoreset, `active`, `reset` as a count of restarts | |
| tap.counter~ | `cattools/counters.h` | a stage of its own | a count stepped on each edge from 0: up or down, wrapping between `low` and `high`, `reset` and `set` as a restart at `start` | |
| tap.random~ | `cattools/counters.h` | a stage of its own | a draw within the bounds on each edge from 0, held; the seed | the Max object's generator: a seeded stream of its own |
| tap.radians~ | `cattools/radians.h` | a stage of its own | hertz, radians and degrees, each way the Max object converts | |
| tap.noise~ | `cattools/noise.h` | a generator of its own | white, pink, brown and blue from Jamoma's congruential source and filters, the seed, the gain, `clear`; gaussian with its mean and deviation | the gaussian's sequence, which is the standard library's: a seeded stream of its own |
| tap.limi~ | `cattools/limi.h` | a stage of its own | the linked stereo look-ahead limiter: threshold, preamp, postamp, release, linear or exponential recovery, the DC blocker, `clear`; the look-ahead the type's, 1 to 255 frames, as catenae's `limiter`'s | `bypass` and `mute`, which are the host's; the look-ahead at run time |
| tap.fourpole~ | `cattools/fourpole.h` | a stage of its own | the wrapper's four-pole ladder on two channels: frequency, q, `clear` | |
| tap.sift~ | `cattools/sift.h` | a stage of its own | the signal mode: a frame equal to the value held at the last other | the float mode, values the audio thread would post back as messages, which the host does not carry |
| tap.autothru~ | | | | all of it: it routes by the patch's connections, which is the host's |
| tap.convolve~ | | | | all of it: a partitioned convolution and an impulse response loaded at run time, which catenae does not have (its `fft_fir` is one partition; tap/catenae#131) |

The TR-808's voices are not in catenae: each is a catenae stage written here (`tr808/voice_stage.h`),
its circuit's blocks (`tr808/circuit.h`) each split into numbers made between calls and memory the
stage's state holds, and `tr808::voice<Stage>` is what a host holds. A voice fires on a rising edge
of its input signal through 1e-3, the edge's height its accent, or on `trigger()` from the control
thread before the next buffer (a bang at a frame within a buffer would come through catenae's MIDI
queue, not yet taken up here, and is the signal's edge meanwhile); it has no latency, and its tail is practical (120 dB of its slowest
part at its settings, which the battery measures). A new panel takes effect at the next buffer and
keeps the voice ringing; a new seed takes effect at the next `clear()`.

The ladder and the diode ladder are stages of their own too, solved without a delay in the loop
as TapTools solves them, between catenae's order-4 Butterworth low-passes where they run faster
than the rate (`support/oversampling.h`); `cattools::host<Stage>` is what a host holds for either.
A change of their panel ramps the numbers the core runs (the stage's g, the loop gain, the gains)
over the smoothing time, where TapTools ramps the panel and computes those every frame: the ends
are the same filter. Past their threshold they sing on with no input, so their tail is endless.
Their cutoff, and the driven svf's, can be a signal: a template argument makes it catenae's control
of frequency, a fraction of Nyquist a frame, which the host takes in Hz (`ladder_signal`,
`diode_signal`, `svf_driven_signal`), and where no signal comes it holds the last frame's, or the
panel's before any.
The TB-303 voice takes two signals, as tap.303~ does: the pitch as a MIDI note and the gate,
whose rise through 1e-3 plays the note, accented by its height above 1; a pitch that moves while
the gate is held slides. Its messages (`note`, `bang`, `release`, a pitch alone, `clear`) are
carried to the audio thread in their order and applied before the next buffer, sixteen at most
between two buffers. Its cutoff and its pitch move every frame, so a frame calls `exp2`, `tan` and
`tanh`; its tail is the VCA's release once the gate falls.
The distortions are stages of their own as well: tap.overdrive~'s clipper in a loop with a
low-pass, tap.fuzz~'s two clipping stages and tap.svf~'s driven circuit, each run faster than the
rate between catenae's Butterworth low-passes, and the overdrive's and the fuzz's voicing sections
catenae's `ramped_biquad` from its cookbook (`support/eq.h`), whose coefficients stand from
TapTools' by a rounding. Their numbers ramp as the ladders' do; tap.svf~'s driven
circuit sings on past its threshold, and its tail is then endless.
tap.nr~ and tap.spectra~ are catenae's STFT and its inverse with a stage of spectra between them,
in `steady`, and a frame's delay so their latency is TapTools', N frames (`spectral.h`); their
size is a type's, and a Max object given its size as an argument picks the type with
`with_fft_size`. tap.vocoder~ is a stage of its own over 48 of catenae's band-passes; it takes two
signals, the modulator and the carrier.
tap.adsr~ and tap.vca~ are stages of their own: the envelope a gate a channel in and its envelope
out, which reaches its peak at the attack time and releases to exactly 0, and the amplifier the
audio's channels in and out, its gain catenae's control of level, a value a frame, held at the
last frame's (or at 1 before any) where no signal comes.
tap.autowah~ is a stage of its own: a follower that sweeps a state-variable section's cutoff
from its bias, each channel its own, the cutoff moving every frame inside the stage; its key, the
signal the follower tracks, is catenae's key (`key_port`), which the host takes after the output
and reads silent where none is given, and its envelope is more channels of the output, each where
a template argument asks for it.
tap.touche~, the Ondes Martenot's intensity key, is a stage of its own: the published
measurement's curve as a gain, its two tables made once in static storage and a design pointing
at one; its position is the design's, ramped as TapTools ramps it, or catenae's control of
level.
tap.triode~ is the published tube model at a published operating point, its nine curves solved
once into static storage; tap.ondes~ is the instrument's voice before its diffuseur, over those
triodes and the key, a catenae generator with no input: its ribbon is catenae's control of
octaves, which the host takes as a MIDI note, and its key the design's or a control of level. tap.metallique~ and tap.palme~ are its diffuseurs, the loudspeakers with a body,
each its own stage after the voice: the palme's twelve loops are in its state, sized by its type
for rates up to a template argument (192 kHz), and neither falls silent, as TapTools' do not, the
flush below 1e-15 holding a resonator in a cycle far below the practical tail's floor.
tap.vco~ is a catenae generator over catenae's `oscillator`: the four shapes are four oscillators
on one phase, the morph a crossfade of the two beside it, each edge band-limited by catenae's kernel,
and TapTools' pitch (its drift, jitter, vibrato and tolerances in TapTools' order and from its
stream) gives each frame's frequency. Its pitch is catenae's control of octaves, which the host takes
as a MIDI note, its FM a control of frequency in Hz, and its sync a control of phase, restarting the
shapes where the source rises through 0. catenae's triangle is exact where TapTools' is a leaky
integral, and has no skew.
tap.808.seq~ and tap.303.seq~ are stages of their own over a phase, a cycle of the pattern from 0
to 1, so rows driven by one phase stay together. A pattern of 64 steps is past catenae's 512 bytes
for a configuration, so the stage views its design (`design_view`, as the vocoder's bands are
viewed), and the host keeps the copy it views on the audio side.
tap.stammer~ and tap.scrub~ record their input into storage the caller supplies, a catenae backing:
`host::backing_size(spec)` values, given to `prepare()`, which the stage's state views. A new spec
that needs another size (a longer history, a new rate) is refused, and the host is prepared again
over new storage. tap.stammer~ fires on a grid, each fire a slice of the newest material repeated
forward or backward under a quarter-sine fade, from TapTools' xorshift64* stream in its order of
draws; tap.scrub~ reads its history with up to four grains under a Hann window, Hermite
interpolated, the head wrapped back within a wander of three grains as TapTools wraps it. Its
`float` playhead is a Q32.32 count of frames, so a slow drift moves it as it moves the `double` one.
tap.airport~ is a bank of tape loops of unequal lengths after Eno's published account of "2/1",
each lane a head that plays and records at a whole frame, its tape a span of the same backing:
tap.reel~ is one lane of it, the same stage. Nothing but a reset moves a head, so a new length is
a splice and a new record gate punches in where the head is.

The utilities (tap.crossfade~, tap.pan~, tap.split~, tap.width~, tap.zerox~, tap.count~,
tap.counter~, tap.random~, tap.radians~, tap.noise~, tap.limi~, tap.fourpole~ and tap.sift~) have
no kernel in TapTools: their DSP is the Max wrappers' own, at TapTools-Max `73c2e68`, carried in
its expressions and its order, which the battery pins (`tests/test_mixing.cpp`, `test_meters.cpp`,
`test_counters.cpp`, `test_radians.cpp`, `test_noise.cpp`, `test_limi.cpp`, `test_fourpole.cpp`,
`test_sift.cpp`), so there is nothing in `compare/` for them. The noise, the limiter and the
four-pole filter are checked against the wrapper's own code, written again in the battery, and
match it to the bit in `double`. A message that restarts a count is a count of restarts
in the spec, which the stage takes up at its next call.

Two are not TapTools'. The plate reverb (`cattools/plate_reverb.h`,
`plate_reverb_stage<S, In, Out, Branches>`), Dattorro's reverberator generalized: `In` inputs
spread over a ring of 2 to 8 tank branches and `Out` outputs each tapping the ring its own way,
wet alone, its lines a catenae backing, a new design ramping over 128 frames. Its battery is `tests/test_plate_reverb.cpp`.

And the choir (`cattools/choir.h`, `choir_voice<S, Ch>`), a generator: up to eight singers on one
note and vowel, each catenae's band-limited saw, steepened and with a breath of noise, through
five formants in parallel (Klatt's parallel synthesis; the Csound manual's singing tables for
soprano, alto, countertenor, tenor and bass), each singer drawn from the seed a tuning, formants,
a vibrato and a place of their own, and as they sing a slow drift, a vibrato whose rate and depth
wander and arrive late, jitter, shimmer and a staggered entry (after Ternström's and Sundberg's
accounts of choirs and singers). Its battery is `tests/test_choir.cpp`; there is nothing to
compare it with.

## Build and test

```sh
git submodule update --init
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release     # -DCATTOOLS_CXX_STANDARD=20 or 23,
cmake --build build                                # -DCATENAE_CHECKS=audit
ctest --test-dir build --output-on-failure
```

The comparison with TapTools' own kernels, sample for sample, needs a TapTools checkout (and a
DspTap one where its submodule is not initialised):

```sh
cmake -S . -B build -DCATTOOLS_TAPTOOLS=/path/to/TapTools -DCATTOOLS_DSPTAP=/path/to/DspTap
cmake --build build
ctest --test-dir build -L compare --output-on-failure    # or build/compare/cattools_compare
```

Against TapTools at `a2b2260` and DspTap at `b26a7db`, GCC 13.3, `-O3`, contraction off: 72
scenarios of tap.svf~'s clean circuit (ten modes, each order, 44.1, 48 and 96 kHz, three changes
of parameters on the way), the `double` object within 1.2e-14 of TapTools' `double` kernel (and bit
for bit in most at 48 and 96 kHz), the `float` one within 1.8e-5; and 72 more with the cutoff a
signal swept through three octaves and a half and past both ends of its range, the `double` object
within 2.5e-14 of TapTools' `process(x, cutoff_hz)` but where catenae narrows a shelf's range at
96 kHz (4.1e-5), the `float` one within 4.2e-1, its corner stopping at catenae's lowest, 1e-4 of
the rate, where TapTools' reaches 1 Hz (4.1e-5 with that stretch at 40 Hz). And 45 scenarios of the eight
TR-808 voices (each model and size, 44.1, 48 and 96 kHz, triggers by edge, held and by message, three
changes of the panel on the way, the hi-hat's choke): each `double` voice is TapTools' kernel bit
for bit. A `float` voice stands from it by at most 5.7e-5 (clap, rim, snare, maracas), 4.0e-3
(kick), 1.8e-3 (toms) and 1.7e-2 (congas), against peaks of 0.5 to 1.4; the metallic voices
(cowbell 9.6e-2, hat 0.29, cymbal 0.39) differ where a square of the oscillator bank changes sign a
frame apart, its frequency rounded to `float` (about 0.1 ppm), which moves the output by a step of
the square through the voice's filters and is not a different sound. And 108 scenarios of the
ladder (each mode, factor and solver at 44.1, 48 and 96 kHz, three changes on the way) and 18 of
the diode ladder (each factor and solver), each `double` filter TapTools' bit for bit, the `float`
ladder within 1.5e-5 and the `float` diode ladder within 5.9e-5. And 72 scenarios of the TB-303
voice (a two-second pattern with accents and slides, each factor, solver and VCA, tolerance 0 and
0.7, a change of the whole panel at the second bar): the `double` voice is TapTools' bit for bit.
The `float` voice stands up to 0.52 from it against peaks of 0.44: its oscillator keeps its phase
in `float`, so after a few notes the saw's edge falls a little away from TapTools' and the samples
beside it differ by up to the edge's height. Its pitch is the battery's to measure, within 1e-4 of
the note's. And the distortions: 36 scenarios of the overdrive (each factor, body -1, 0 and 0.6,
44.1, 48 and 96 kHz, three changes on the way) and 36 of the fuzz (each factor, edge 0, 0.4 and
0.8), the `double` objects within 1.3e-15 and 5.1e-15 of TapTools' kernels, where the voicing
sections' coefficients round apart, and the `float` ones within 7.5e-6 and 1.4e-4; and 270 of
tap.svf~'s driven circuit (ten modes, each order and factor), the `double` filter TapTools' bit for
bit and the `float` one within 5.4e-6. With the cutoff a signal (a sweep through 120 Hz to 11 kHz
twice, past both ends of the range on the way), TapTools' `process(x, cutoff_hz)` against the
objects whose cutoff is catenae's control, given in Hz: the `double` ladder within 1.5e-12, the
diode ladder within 2.6e-13 and the driven circuit within 7.6e-15, the host's Hz to a fraction of
Nyquist and the stage's way back two roundings, and the `float` ones within 1.7e-5, 6.1e-4 and
6.9e-5. And the spectral objects: tap.nr~ and tap.spectra~ at
256, 1,024 and 4,096 frames a segment, three changes on the way, the `double` objects within 4.5e-16
of TapTools' (the transforms are catenae's, not DspTap's) and the `float` ones within 1.6e-7; and 12
scenarios of tap.vocoder~ (44.1, 48 and 96 kHz, with and without sibilance, two mixes, its response,
gain and seed changed on the way), the `double` object within 1.1e-14 and the `float` one within
1.9e-5. A change of the vocoder's Q is printed and not gated: catenae's band-passes hold transposed
direct form II's memory where TapTools' hold direct form I's, so what rings on after the bands are
redesigned differs, by 4.7e-3 in that scenario, while the filters are the same. And 30 scenarios of
tap.adsr~ (a gate of notes at 1, 2 and 0.5 with retriggers in an attack and in a release, each
curve, sensitivity 0 and 0.7, 44.1, 48 and 96 kHz, the times, the sustain and the threshold changed
on the way, and the curve too in a fifth of them) and 18 of tap.vca~ (each circuit, its coupling on
and off, a gain through 0 to 3, the drive and the bias changed on the way): each `double` object
TapTools' bit for bit, the `float` amplifier within 3.6e-6. A `float` envelope can end a stage a
frame apart from TapTools', where its sum of steps reaches the stage's limit a rounding apart, and a
frame's step is large at the shortest times (0.41, an attack that ends a frame early, its next frame
the sustain of +3 dB); allowing for a frame, each frame against the nearest of TapTools' frame and its two
neighbours, it stands within 7.9e-3, the analog curve within 1e-4 and the rest Jamoma's dB curves
summing their steps in `float`. And 27 scenarios of tap.autowah~ (plucked notes at 44.1, 48 and
96 kHz in nine voicings: the pedal's home, the band-pass node on a half-wave rectifier, driven,
a sweep down, the sensitivity off, a key that is not the audio, a mix and a gain, driven near its
top resonance, the bass voicing; the sensitivity, the times, the bias, the range and the resonance
changed on the way): the `double` object TapTools' bit for bit, the output and the sweep, and the
`float` one within 5.6e-6. And 9 of tap.touche~ (noise through the key at 44.1, 48 and 96 kHz, its
position moved through the silent zone, the floor, the band and full press with the smoothing on,
each column, and the position as a signal): the `double` object TapTools' bit for bit, the ramp
included, and the `float` one within 5.6e-5, where the curve is steep at its floor. And 30 of
tap.triode~ (noise at full scale, each tube at each point, the drive from 0.5 to 20 V, the corners
moved): the `double` object TapTools' bit for bit and the `float` one within 4.3e-6. And 30 of
tap.ondes~ (a ribbon gliding under a vibrato, each factor, the key before the triodes, the polarity
turned, the power stage, a shallow depth, the key a signal, the ribbon the attribute's, the key,
the drive and the level ramping): the `double` voice within 4.0e-14 of TapTools', its ribbon
catenae's control in octaves, which the host takes as a MIDI note, so two roundings from
TapTools' semitones, the voice's decimator catenae's `butterworth`, and the `float` one within
1.3e-4. And 18 each of tap.metallique~ and tap.palme~ (noise at 0.8 at the three rates in six
voicings, the transducer, the mix and the level ramping and the body retuned on the way): each
`double` object TapTools' bit for bit, the `float` métallique within 3.4e-5 and the `float` palme
within 2.8e-4. And 24 each of tap.808.seq~ and tap.303.seq~ (four phases, forward, backward,
jumping and a line the rows wrap, at three swings and two lengths, a step edited, a slot recalled at
the cycle, the step or at once, the swing, the pulse and the transpose moved and a mute): each
`double` row TapTools' bit for bit; the `float` drum row, clocked by the phase rounded to `float`,
enters some steps a frame apart from TapTools' and stands within 2.0e-8 allowing for a frame, and
the `float` bass line, allowing for a frame, within 0.
And 39 of tap.vco~ (each shape, a pulse at 30 %, a morph, detune, bend and track, drift and
jitter, a vibrato fading in, FM and the pitch a signal, at the three rates, its output read a frame
later): the `double` voice within 2.6e-3 of TapTools', the distance growing from catenae's phase,
a 32-bit word, against TapTools' `double` over 24,000 frames; the triangle, sync and imperfection
are printed, catenae's triangle exact, its sync two-sided and its imperfection a shaper where
TapTools' differ, and the `float` voice within 0.25, its vibrato's phase drifting at the edges.
And 24 of tap.stammer~ (its defaults, a busy grid, a jump back, the mix and input with no fade, a
short history, every setting moved halfway, a new seed and a density of 0, at the three rates; 38
to 100 % of the frames sliced) and 36 of tap.scrub~ (its defaults, a position, a fifth up, two
octaves down four grains at once, spray, drift each way, freeze, one grain, the mix and level, every
setting moved halfway and a short history): each `double` object TapTools' bit for bit, the `float`
stutter within 4.8e-6 and the `float` scrub within 4.4e-2, where a grain's start computed in
`float` falls a fraction of a frame from TapTools'.
And 30 of tap.airport~ and tap.reel~ (one loop, three, darkened, every setting moved, the shading
switched off, eight loops then two, a tape shorter than a loop and no smoothing, at the three rates,
the record gates closed halfway): each `double` frame of both outputs TapTools' bit for bit, and the
`float` ones within 3.5e-2, where `darken` ramps and the `float` stage ramps the shading's
coefficient linearly; elsewhere within 6.5e-7.
And 21 of tap.delay~ (a slapback, a fractional comb at a feedback of 0.9, a truncated read, the
least time, the feedback and the mix ramped, the time a signal swept from 3 to 17 ms, and a time
moved, at the three rates): the `double` object within 8.1e-12 of the reference's peak, inside
catenae's own bound of 1e-11 for its feedback delay against TapTools', whose mix is a fit of the
sine law; the `float` one within 2.3e-6, and 2.3e-4 with the time a signal, a `float` time's ulp.
A time moved is glided to where TapTools ramps it linearly, so that scenario is printed, not gated.
And 15 of tap.tapecho~ (its default echo with wow and flutter, four heads panned and levelled, a
howl past unity through the saturator, a dark linear loop held to unity, and every value moved at
the middle, at the three rates): each `double` frame of both outputs TapTools' bit for bit; the
`float` ones within 2.6e-3, and 5.3e-2 where the loop howls or every value moves, the `float`
stage's place on the tape, its phases and its shading taken apart from TapTools' `double`.
`build/compare/cattools_compare` prints every scenario.

## Using it

```cpp
#include "cattools/svf.h"

cattools::svf<double> filter;                         // one channel, as a Max object runs
if (!filter.prepare(cattools::svf_params{cattools::svf_mode::lowpass, 4, 1200.0, 0.3}.with_rate_hz(48000.0))) {
    // refused: a rate or a parameter that is not finite
}

// The control thread: each setter returns the parameters as held, or why they were refused.
const auto held = filter.set_frequency(30000.0);      // ramped over `smooth` ms; held->frequency is 20000
static_cast<void>(filter.set_mode(cattools::svf_mode::bandpass)); // at once

// The audio thread, a buffer at a time:
filter.process(in, out);                              // spans, or containers
```

```cpp
#include "cattools/tr808.h"

cattools::tr808::voice<cattools::tr808::hat<float>> hat;   // closed and open, as tap.808.hat~
static_cast<void>(hat.prepare(cattools::tr808::hat_spec{0.7}.with_rate_hz(48000.0))); // decay 0.7

hat.trigger(1.0, cattools::tr808::hat_open);                // the control thread: a bang
hat.process(triggers, out);   // the audio thread: two trigger channels in, interleaved, or
hat.process(out);             // no trigger signal, only bangs
```

```cpp
#include "cattools/tb303.h"

cattools::tb303_voice<float> acid;                  // as tap.303~
static_cast<void>(acid.prepare(cattools::tb303_spec{}.with_rate_hz(44100.0))); // its defaults at 44.1 kHz

acid.note(36.0, 1.0);                               // the control thread: an accented C2
acid.note(48.0, 0.0, true);                         // a slide to C3, the gate held
acid.process(pitch_and_gate, out);                  // the audio thread: two signals in, or
acid.process(out);                                  // none, only messages
```

`samples/` holds what they sound like: a four-bar beat and each TR-808 voice alone, an acid line
on the TB-303 voice clean and then warm and driven, and a saw chord swept through the ladder and
the diode ladder, a plucked riff through the overdrive and the fuzz, their drive turned up, and
the saw chord swept through tap.svf~'s driven circuit, a tune in hiss, dry and then through
tap.nr~, the saw chord through tap.spectra~'s remap swept down and up, and the saw chord vocoded
by a synthetic voice stepping through the vowels, and a saw line whose gate drives tap.adsr~ and
the envelope tap.vca~, through each circuit, and plucked notes through tap.autowah~'s factory
voicings, its fixed filter swept by hand and its driven circuit, then held chords keyed by the
808's kick, snare and hat through its key, and a melody on tap.ondes~, its
ribbon gliding under a vibrato, alone and then through tap.metallique~ and tap.palme~, and eight
bars of tap.808.seq~'s kick, snare and clap rows and tap.303.seq~'s line into the TB-303 voice, swung
from the fifth bar, a second line recalled there and transposed from the seventh, and tap.vco~'s
four shapes, its morph swept, its pulse's width swept, a melody on its pitch control on an imperfect
unit with drift and a vibrato fading in, a hard-sync sweep and an FM swell, and the TR-808's beat under plucked sixteenths through
tap.stammer~ on two grids and through tap.scrub~ an octave up and down, frozen, drifting back and a
fifth up with spray, and seven sung notes from the choir, six singers a note, recorded in turn onto
tap.airport~'s loops of 17.8 to 30.9 s and left to drift, in stereo, through the plate reverb; in `float`
at 48 kHz, each file scaled to a peak of -1 dBFS. `build/tools/cattools_render_tr808 samples`,
`build/tools/cattools_render_acid samples`, `build/tools/cattools_render_drive samples`,
`build/tools/cattools_render_spectral samples`, `build/tools/cattools_render_envelopes samples`,
`build/tools/cattools_render_autowah samples`, `build/tools/cattools_render_ondes samples`,
`build/tools/cattools_render_step_seq samples`, `build/tools/cattools_render_vco samples` and
`build/tools/cattools_render_tape samples` write them again (`tools/render_tr808.cpp`, `tools/render_acid.cpp`, `tools/render_drive.cpp`,
`tools/render_spectral.cpp`, `tools/render_envelopes.cpp`, `tools/render_autowah.cpp`,
`tools/render_ondes.cpp`, `tools/render_step_seq.cpp`, `tools/render_vco.cpp`, `tools/render_tape.cpp`).

CatTools is a library written on catenae as catenae offers one (its `docs/contracts/outside.md`):
its names stand in an inline namespace that catenae's check level names, `cattools::boundary` or
`cattools::audit`, written `cattools::` all the same, and its battery is built with catenae's
test support (`CATENAE_TEST_SUPPORT`).

Or the stage alone, in a chain: `*cattools::tr808::kick<float>::from_spec({}) | catenae::gain<float, 1>{0.5f, 64}`.

The host flushes subnormals to zero on its audio thread, as catenae assumes. CatTools has no
license yet; what it carries from TapTools, and TapTools' license, are in `NOTICE.md`.
