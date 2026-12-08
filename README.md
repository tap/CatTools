# CatTools

TapTools' objects on [catenae](https://github.com/tap/catenae)'s contracts: the portable kernels a
Max package's wrappers call, built against catenae instead of DspTap and TapTools' own DSP.
C++17, no exceptions, no RTTI, no heap.

Each object is what a host holds: a sample rate given once, parameters in the host's own units,
set on a control thread and carried to the audio thread through a catenae `mailbox`, and a block
of audio at a time. The DSP is catenae's stages wherever catenae has one; CatTools adds the mapping
from the host's units to a stage's design, and what changes at run time that a catenae type fixes
at compile time (an order, a mode).

| Object | Header | On catenae's | Ported | Not yet |
|---|---|---|---|---|
| tap.svf~ | `cattools/svf.h` | `svf`, one, two or four sections | the clean circuit: ten modes, orders 2, 4 and 8, resonance, morph, gain, smoothing | the driven circuit and its oversampling; a cutoff at signal rate |
| tap.808.kick~ | `cattools/tr808/kick.h` | a stage of its own | the bridged-T bass drum: decay, tone, level and the bends (tuning, pulse, sigh, attack) | |
| tap.808.snare~ | `cattools/tr808/snare.h` | a stage of its own | two resonators and the snappy noise: tone, snappy, level, tuning, drive, seed | |
| tap.808.tom~ | `cattools/tr808/tom.h` | a stage of its own | low, mid and high, tom or conga: tuning, level, drive, seed | a new size or model silencing the voice, as TapTools' does |
| tap.808.rim~ | `cattools/tr808/rim.h` | a stage of its own | rimshot or claves: level, drive | |
| tap.808.clap~ | `cattools/tr808/clap.h` | a stage of its own | handclap or maracas: level, tail, drive, seed | |
| tap.808.cowbell~ | `cattools/tr808/cowbell.h` | a stage of its own | the oscillator bank's pair: level, tuning, tolerance, seed, drive | |
| tap.808.hat~ | `cattools/tr808/hat.h` | a stage of its own | closed and open, two triggers, the choke: decay, the two levels, tuning, tolerance, seed | |
| tap.808.cymbal~ | `cattools/tr808/cymbal.h` | a stage of its own | the bank through strike and body: tone, decay, level, tuning, tolerance, seed | |

The TR-808's voices are not in catenae: each is a catenae stage written here (`tr808/voice_stage.h`),
its circuit's blocks (`tr808/circuit.h`) each split into numbers made between calls and memory the
stage's state holds, and `tr808::voice<Stage>` is what a host holds. A voice fires on a rising edge
of its input signal through 1e-3, the edge's height its accent, or on `trigger()` from the control
thread before the next block (a bang at a frame within a block waits on catenae's events, trial
T1, and is the signal's edge meanwhile); it has no latency, and its tail is practical (120 dB of its slowest
part at its settings, which the battery measures). A new panel takes effect at the next block and
keeps the voice ringing; a new seed takes effect at the next `clear()`.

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
for bit in most at 48 and 96 kHz), the `float` one within 1.8e-5. And 45 scenarios of the eight
TR-808 voices (each model and size, 44.1, 48 and 96 kHz, triggers by edge, held and by message, three
changes of the panel on the way, the hi-hat's choke): each `double` voice is TapTools' kernel bit
for bit. A `float` voice stands from it by at most 5.7e-5 (clap, rim, snare, maracas), 4.0e-3
(kick), 1.8e-3 (toms) and 1.7e-2 (congas), against peaks of 0.5 to 1.4; the metallic voices
(cowbell 9.6e-2, hat 0.29, cymbal 0.39) differ where a square of the oscillator bank changes sign a
frame apart, its frequency rounded to `float` (about 0.1 ppm), which moves the output by a step of
the square through the voice's filters and is not a different sound. `build/compare/cattools_compare`
prints every scenario.

## Using it

```cpp
#include "cattools/svf.h"

cattools::svf<double> filter;                         // one channel, as a Max object runs
if (!filter.prepare(48000.0, {cattools::svf_mode::lowpass, 4, 1200.0, 0.3})) {
    // refused: a rate or a parameter that is not finite
}

// The control thread: each setter returns the parameters as held, or why they were refused.
const auto held = filter.set_frequency(30000.0);      // ramped over `smooth` ms; held->frequency is 20000
static_cast<void>(filter.set_mode(cattools::svf_mode::bandpass)); // at once

// The audio thread, a block at a time:
filter.process(in, out);                              // spans, or containers
```

```cpp
#include "cattools/tr808.h"

cattools::tr808::voice<cattools::tr808::hat<float>> hat;   // closed and open, as tap.808.hat~
static_cast<void>(hat.prepare(48000.0, {0.7}));            // decay 0.7; refused if not finite

hat.trigger(1.0, cattools::tr808::hat_open);                // the control thread: a bang
hat.process(triggers, out);   // the audio thread: two trigger channels in, interleaved, or
hat.process(out);             // no trigger signal, only bangs
```

`samples/` holds what they sound like: a four-bar beat and each voice alone, in `float` at 48 kHz,
each file scaled to a peak of -1 dBFS. `build/tools/cattools_render_tr808 samples` writes them
again (`tools/render_tr808.cpp`).

Or the stage alone, in a chain: `*cattools::tr808::kick<float>::make({}, 48000.0) | catenae::gain<float, 1>{0.5f, 64}`.

The host flushes subnormals to zero on its audio thread, as catenae assumes. CatTools has no
license yet; what it carries from TapTools, and TapTools' license, are in `NOTICE.md`.
