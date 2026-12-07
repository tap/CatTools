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
for bit in most at 48 and 96 kHz), the `float` one within 1.8e-5.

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

The host flushes subnormals to zero on its audio thread, as catenae assumes. CatTools has no
license yet; what it carries from TapTools, and TapTools' license, are in `NOTICE.md`.
