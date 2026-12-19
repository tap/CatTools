# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

**CatTools**: TapTools' objects (`tap/TapTools`, the kernels behind `tap/TapTools-Max`) on
catenae's contracts (`tap/catenae`, pinned as `submodules/catenae`). Each object is a header
under `include/cattools/`, namespace `cattools`, that a Max wrapper (or any host) holds:
parameters in the host's units, the rate among them (`rate_hz`, the last member of every spec),
given first to `prepare()` and then set on one control thread and carried to the audio thread
through a catenae `mailbox`, and `process()` on one audio thread.

## How to work here

- **catenae's DSP first.** Where catenae has the stage, an object wraps it and adds only the
  mapping from the host's units to a design and what changes at run time that a catenae type
  fixes at compile time. Where it does not, the stage is written on catenae's contracts
  (`docs/contracts/` in catenae), from published literature; whether it belongs in catenae
  instead is the maintainer's question, raised and not decided here. What CatTools needs of catenae
  is filed in catenae's issue tracker (`tap/catenae`), one issue a need, and the object that waits
  on one names it under "Not ported".
- **Re-design for `float`, don't copy `double`.** TapTools is `double` throughout and calls
  `tan`, `pow` and `exp` per sample; catenae's trial (`submodules/catenae/docs/trial.md`, T8)
  shows what that costs in `float`. Coefficients are made between calls, in the stage's type.
- **Compared with TapTools.** Each object runs beside the kernel it replaces in `compare/`
  (`svf.cpp`, `tr808.cpp`, `ladders.cpp`, `tb303.cpp`, `distortions.cpp`, `spectral.cpp`,
  `envelopes.cpp`, `autowah.cpp`, `ondes.cpp`, `step_seq.cpp`, `vco.cpp`, `buffers.cpp`,
  `tapes.cpp`, `delays.cpp`, `tapecho.cpp`, run by `compare_with_taptools.cpp`); a `double` object's distance is gated, a
  `float` one's printed. The plate (`plate_reverb.h`, after Dattorro) and the choir (`choir.h`) are
  CatTools' own, from the literature they cite, with nothing in `compare/` to run beside.
  Where it differs on purpose (a ramp's law, a range catenae holds), the header says so.
  The utilities (`mixing.h`, `meters.h`, `counters.h`, `radians.h`, `noise.h`, `limi.h`,
  `fourpole.h`, `sift.h`) port a Max wrapper's own DSP
  (TapTools-Max at `73c2e68`), which has no kernel to run beside, so their tests pin the wrapper's
  expressions instead.
- **catenae's controls for a value at signal rate.** A control is catenae's (D61,
  `docs/contracts/control.md`): tap.vca~'s gain is a control of `unit::level`; tap.svf~'s cutoff,
  with `cutoff` a `signal`, is catenae's `svf` with `svf_control::frequency`; the ladders', the
  diode's and the driven svf's cutoffs are `unit::frequency` where their `Signal` argument is set;
  tap.touche~'s position is `unit::level` there too; and tap.ondes~ is a catenae generator, its
  ribbon `unit::octaves` and, with `Signal`, its key `unit::level`; tap.vco~ is a generator over
  catenae's `oscillator`, its pitch `unit::octaves`, its FM `unit::frequency` and its sync
  `unit::phase`, each where its `vco_control` asks; tap.delay~'s time, with `Signal`, is catenae's
  `feedback_delay` with `unit::frames`, which a host gives in ms. A host (`host.h`) gives a
  control a value a frame in its own units (a frequency in Hz, octaves as a MIDI note), or none for
  the held form, which carries on at the last frame's value or the design's, and a new design's
  value takes over from it. A side input is catenae's key (`key_port`): tap.autowah~'s, with
  `Keyed`, which a host takes after the output and reads silent where none is given.
- **Events are catenae's MIDI queue** (its D69, which decided trial T1: `queue.h`, `frame_clock.h`,
  `midi.h` and `play`, which splits a chain's call at each due packet), not yet taken up here. The
  TR-808 voices' `trigger()` and the TB-303's messages apply before the next buffer, as a Max
  message does, and a note at a frame within a buffer is the input signal's edge; a frame-accurate
  event without a signal would come through the queue.
- **Storage the caller supplies is catenae's backing** (its D67, which decided trial T5): a stage
  over a long history or a tape (tap.stammer~'s, tap.scrub~'s, tap.airport~'s, tap.reel~'s and tap.tapecho~'s, and
  tap.delay~'s line, catenae's `feedback_delay`) declares `backing_value` and
  `backing_size()` and is reset over the caller's span. `host` takes that storage in `prepare()`,
  at least `backing_size(spec)` values, and refuses (`status::size_mismatch`) a spec that needs
  another size; the host is prepared again over new storage.
- **Bit for bit in `double`.** Where an object ports a kernel of its own (the 808 voices, the
  ladders, the TB-303, the driven svf, the envelope, the amplifier, the envelope filter, the
  intensity key, the triode, the voice, the diffuseurs, the step sequencers, the stutter, the playhead, the tape loops and the tape echo), its `double` expressions are
  TapTools', in their order, and the comparison finds no distance; the overdrive and the fuzz stand within 1e-14,
  where catenae's cookbook rounds the sections' coefficients apart from TapTools', and the
  spectral objects within 1e-14, their transforms catenae's; tap.delay~ within 1e-11 of the
  output's peak, catenae's own bound for its feedback delay, whose mix is a fit of the sine law. A value a control carries in
  catenae's unit and not TapTools' (a cutoff as a fraction of Nyquist, the ribbon in octaves) is
  two roundings from it, so those scenarios have a bound of their own (1e-9). A `float` path may
  differ where `float` needs it (the TB-303's slide and warm VCA, the envelope's analog decay), and
  says so.
- **catenae's stage contract holds for every stage.** `tests/test_stage_contract.cpp` forms
  `catenae::stage_traits` for each stage in `float` and `double` and runs catenae's generic
  harness over it (`catenae_test/harness.h`, from `catenae::test_support`); a new stage joins
  its list. A configuration is at most 512 bytes: a filter no setting changes is a constant
  (`tools/oversampling_tables.cpp` writes the oversamplers', checked on Linux by
  `tools.OversamplingTablesAreTheGeneratorsOutput`), and a design past the budget (the vocoder's
  bands, a sequencer's pattern) is held by `design_view`, the caller keeping it,
  `from_spec(spec, storage)` writing it, and `host` keeping the copy the stage views on the audio
  side.
- catenae's words (its D64): a stage's or designer's factory is `from_spec(spec)`, the rate in
  the spec (`rate_hz`), as catenae's `async_servo_spec` holds its rate; a new rate is a fresh
  start, as a clear is; a circuit block's or an oversampler's factory over bare numbers is
  `build()`; what one call passes is a *buffer*, and a chain's own division of it a *chunk*.
- A measured number is quoted with the command that reproduces it.
- **A library written on catenae**, as catenae offers one (its `docs/contracts/outside.md`, public
  and provisional). CatTools' namespace holds an inline namespace named by catenae's check level,
  `CATENAE_CHECKS_NAMESPACE` (`cattools/namespace.h`), so `cattools::ladder_filter` is
  `cattools::boundary::ladder_filter` or `cattools::audit::ladder_filter`, as catenae's own names
  are. The battery uses catenae's test support (`CATENAE_TEST_SUPPORT`, `cmake/catenae_testing.cmake`):
  one image that `catenae_add_test_image()` makes, over `catenae::test_support` and
  `catenae::check_trap`, with GoogleTest at catenae's pin. Nothing names `catenae::detail` or a
  private target of catenae's: what catenae does not offer is raised there, not reached for.
- C++17, no exceptions, no RTTI, no heap; warnings are errors under catenae's own sets
  (`cattools_strict` links `catenae::test_warnings`, `catenae::no_exceptions` and
  `catenae::contraction`, with `CATENAE_WERROR` on where the battery is built: GCC's, Clang's
  `-Weverything` less its list, MSVC's `/W4` and more). A float is compared with `detail::differs` (`support/numbers.h`), which
  is IEEE `!=` without `-Wfloat-equal`. The banner is
  `// Copyright 2026 Timothy Place`; no license is chosen, so no SPDX line and no license file.
  What is carried from TapTools is recorded in `NOTICE.md` with its commit.
- catenae's style: its `.clang-format` and `.clang-tidy` (`scripts/tidy.sh`, every finding an
  error), its naming (D30: a public constant has no `k_`, a private one or one in `detail` has),
  and its layout: a file opens `cattools` with `CATTOOLS_BEGIN_NAMESPACE` and closes it with
  `CATTOOLS_END_NAMESPACE` (`cattools/namespace.h`), its contents at the left margin, with the
  blank lines catenae's `check_layout.py` holds (`--fix` makes them, then clang-format). Include
  guards are `CATTOOLS_<PATH>_<FILE>_H`. `style.yml` runs the four in CI.

## Build and test

```sh
git submodule update --init
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
# beside TapTools: -DCATTOOLS_TAPTOOLS=/path/to/TapTools -DCATTOOLS_DSPTAP=/path/to/DspTap, then -L compare

scripts/tidy.sh                                                       # clang-tidy (CXX=clang++-18)
python3 submodules/catenae/scripts/check_naming.py -p build-tidy --root .   # D30
python3 submodules/catenae/scripts/check_layout.py --root .                 # blank lines, banner
pre-commit install                                                    # clang-format on commit
```

The battery's host sets flush-to-zero at start-up (`tests/support/flush_to_zero.cpp`), as a Max
audio thread has it and catenae assumes. CI (`.github/workflows/ci.yml`) builds GCC, Clang,
AppleClang and MSVC, C++17 and 20, catenae's audit level, the thread sanitizer, and the
comparison against TapTools at `a2b2260` and DspTap at `b26a7db`.
