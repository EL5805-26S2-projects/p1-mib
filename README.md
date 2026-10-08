# EL5805 — Procesamiento Digital de Señales

## Proyecto 1: Laboratorio de Audio en Tiempo Real

Escuela de Ingeniería Electrónica · Instituto Tecnológico de Costa Rica  
Prof. Pablo Alvarado · v0.3.0

---

### Integrantes

| Nombre | Carné |
|--------|-------|
|    Jose Bernardo Barquero Bonilla    |    2023150476   |
|    Mariano Mora  Leon  |    2023066684   |
|    Isaac Vanderlucht Lopez |  |

---

## Overview

This repository provides the infrastructure for a real-time audio
processing platform.  Student teams implement the DSP algorithms
marked with `// TODO: Students —` blocks in the source files.

The platform supports three audio backends (JACK, PipeWire, and ALSA),
two sample types (`float` and `dsp::q15_t`), and a Qt6 GUI with
oscilloscope, EQ sliders, volume control, and pitch display.

---

## Architecture

```
main.cpp
 └─ audio_engine<float>
      ├─ audio_backend      (jack_backend OR pipewire_backend OR alsa_backend)
      ├─ routed_audio_source<float>
      └─ audio_pipeline<float>
           ├─ equalizer<float>       ← stage 1   [student task]
           ├─ volume<float>          ← stage 2   [reference implementation]
           ├─ [hum_filter<float>]    ← [student task — position to decide]
           ├─ delay_line<float>      ← [student task — position to decide]
           ├─ pitch_detector<float>  ← [student task — position to decide]
           └─ audio_probe<float>     ← oscilloscope tap
```

> **Note:** the position of `hum_filter`, `delay_line` and
> `pitch_detector` in the pipeline is a design decision to be made
> by each team and justified in the report.

### Design decisions

**`cascade` is NOT a pipeline stage.**
`dsp::cascade` is a pure value-type utility used internally by the
equalizer.  It has no virtual dispatch, which allows the compiler to
see the inner loop directly.  Only concrete `audio_processor`
subclasses (which have a vtable) are added to the pipeline.

**Two PCM handles for ALSA.**
The ALSA backend opens separate capture and playback handles rather
than using full-duplex mode.  This improves portability across
consumer sound card drivers.

**PipeWire backend uses separate capture and playback streams.**
The PipeWire backend creates one `pw_stream` for capture and one for
playback.  Buffer geometry (sample rate, block size) is negotiated
with the server at connection time.

**Stereo output, mono processing.**
All DSP runs on a single mono channel.  The ALSA and JACK backends
duplicate the mono output to all physical playback channels before
writing to hardware.

---

## Quick start

### Prerequisites

| Package | Ubuntu/Debian | Fedora |
|---------|---------------|--------|
| C++20 compiler | `g++ >= 12` or `clang++ >= 14` | same |
| Meson + Ninja | `meson ninja-build` | `meson ninja-build` |
| JACK | `libjack-jackd2-dev` | `jack-audio-connection-kit-devel` |
| ALSA | `libasound2-dev` | `alsa-lib-devel` |
| PipeWire | `libpipewire-0.3-dev` | `pipewire-devel` |
| Doxygen | `doxygen graphviz` | `doxygen graphviz` |
| sndfile | `libsndfile1-dev` | `libsndfile-devel` |
| Qt6 | `qt6-base-dev` | `qt6-qtbase-devel` |
| Boost | `libboost-program-options-dev` | `boost-devel` |
| GTest | `libgtest-dev` | `gtest-devel` |
| Google Benchmark | `libbenchmark-dev` | `google-benchmark-devel` |

### Build

Both audio backends are compiled into the same binary; the backend
is selected at runtime via a command-line flag.

```bash
meson setup builddir
cd builddir && ninja
```

### Run

```bash
# No backend specified — probes the system and recommends one
cd builddir && ./pds_lab

# JACK backend — jackd must be running (start with qjackctl)
cd builddir && ./pds_lab --jack

# JACK via PipeWire bridge (Kubuntu 26.04 with PipeWire/JACK coexistence)
cd builddir && pw-jack ./pds_lab --jack

# PipeWire backend — no separate server needed on Ubuntu 24.04+
cd builddir && ./pds_lab --pipewire

# ALSA backend — direct hardware access, no server needed
cd builddir && ./pds_lab --alsa

# Preload an audio file
cd builddir && ./pds_lab --jack --files ../samples/test.wav

# Full options
cd builddir && ./pds_lab --help
```

### Tests

```bash
cd builddir && ninja test
# With verbose output:
cd builddir && ./test_pds --gtest_verbose
```

### Benchmarks

```bash
cd builddir && ./bm_dsp
```

### Documentation

```bash
cd builddir && ninja docs
```

HTML output is written to `builddir/docs/html/index.html`.  Open it in
any browser.  Requires `doxygen` and `graphviz` (for call graphs).
If either is missing, the `docs` target will not be generated — Meson
prints a message during `setup` indicating whether it was found.



---

## System setup for real-time audio

Users must belong to the `audio` group to allow the audio thread to
raise its scheduling priority:

```bash
sudo usermod -aG audio $USER
# Log out and back in for the change to take effect.
```

For JACK, a recommended `/etc/security/limits.d/99-audio.conf`:

```
@audio  -  rtprio   95
@audio  -  memlock  unlimited
```

---

## Student tasks

Every location that must be implemented is marked with a comment
block beginning `// TODO: Students —`.

Files with student tasks:

- `src/dsp/biquad.cpp`
- `src/dsp/cascade.cpp`
- `src/dsp/delay_line.cpp`
- `src/dsp/pitch_detector.cpp`
- `src/dsp/equalizer.cpp`

Additionally, each team must **create** the following files,
which do not exist in the base code:

- `include/dsp/filter_bank.h` y `src/dsp/filter_bank.cpp`
- `include/dsp/hum_filter.h` y `src/dsp/hum_filter.cpp`

Teams must integrate the new components into the processing pipeline
in `src/main.cpp` at the position they consider most appropriate,
and justify that decision in the report.

### Files that must not be modified

- Everything under `include/core/` and `src/core/`.
- `include/dsp/volume.h` (reference implementation — read it, do not change it).
- Files under `include/backends/` and `src/backends/`.
- Existing tests in `tests/` must not be removed; teams may add new
  tests to existing files or create new ones following the naming
  convention.

---

## Sample types

| Type | Description | Range |
|------|-------------|-------|
| `float` | IEEE 754 single precision | [−1.0, +1.0] |
| `dsp::q15_t` | Q1.15 signed 16-bit fixed-point | [−32768, +32767] |

See `include/core/audio_types.h` for conversion functions
(`to_q15`, `to_float`) and saturating arithmetic helpers
(`add_q15`, `sub_q15`, `mul_q15`).

---

## Template system

This codebase makes extensive use of C++20 templates.

**`SampleConcept`** — constrains template parameters to `float` or
`q15_t`.  Any class templated on `SampleType` produces a clear
compile-time error for unsupported types.

**`.tpp` files** — template implementations that must be visible to
every translation unit.  They are `#include`-d at the bottom of their
corresponding `.h` file.  See `include/dsp/cascade.tpp` for a
documented example.

**Explicit template specialisation** — used in `dsp::volume` to
provide different implementations for `float` (IEEE multiply) and
`q15_t` (saturating fixed-point multiply).

**`extern template`** — used in `dsp::pitch_detector` to suppress
implicit instantiation in every translation unit that includes the
header.  The explicit instantiation definitions live in
`src/dsp/pitch_detector.cpp`.

---

## File index

```
include/
  core/
    aligned_allocator.h    Stateless over-aligned heap allocator
    aligned_vector.h       vector16/32/64<T> aliases (include for convenience)
    audio_types.h          Q1.15 type, SampleConcept, fixed-point helpers
    audio_processor.h      Pure abstract base class for DSP stages
    audio_pipeline.h       Chain of audio_processor pointers
    audio_engine.h         Connects backend + source + pipeline
    audio_source.h         File / microphone routing
    prealloc_ringbuffer.h  Preallocated SPSC ring buffer
  dsp/
    biquad.h               SOS biquad interface          ← STUDENT TASK
    cascade.h              SOS cascade interface         ← STUDENT TASK
    cascade.tpp            SOS cascade implementation    ← STUDENT TASK
    filter_bank.h          [to be created]               ← STUDENT TASK
    volume.h               Gain stage                    ← REFERENCE IMPLEMENTATION
    equalizer.h            EQ skeleton                   ← STUDENT TASK
    delay_line.h           Delay/echo interface          ← STUDENT TASK
    hum_filter.h           [to be created]               ← STUDENT TASK
    pitch_detector.h       Pitch detector interface      ← STUDENT TASK
    audio_probe.h          Oscilloscope tap
  backends/
    backend_probe.h        Runtime audio server detection
    alsa_backend.h         ALSA driver
    jack_backend.h         JACK driver
    pipewire_backend.h     PipeWire native driver
  ui/
    mainwindow.h           Qt6 main window
    oscilloscope_widget.h  Waveform display

src/
  core/
    audio_engine.cpp
    audio_file_reader.cpp
    audio_source.cpp
  dsp/
    biquad.cpp             ← STUDENT TASK
    cascade.cpp            ← STUDENT TASK
    filter_bank.cpp        [to be created]  ← STUDENT TASK
    delay_line.cpp         ← STUDENT TASK
    equalizer.cpp          ← STUDENT TASK
    hum_filter.cpp         [to be created]  ← STUDENT TASK
    pitch_detector.cpp     ← STUDENT TASK
    audio_probe.cpp
  backends/
    backend_probe.cpp
    alsa_backend.cpp
    jack_backend.cpp
    pipewire_backend.cpp
  ui/
    mainwindow.cpp
    mainwindow.ui
    oscilloscope_widget.cpp
  main.cpp                 ← integrate hum_filter and order the pipeline

doc/
  Doxyfile.in            Doxygen configuration template

tests/
  test_infrastructure.cpp  Infrastructure tests — DO NOT REMOVE
  test_biquad.cpp          Biquad tests — DO NOT REMOVE
  test_biquad_reference.cpp Numerical quality test — DO NOT REMOVE
  test_fixed_point.cpp     Fixed-point arithmetic tests

benchmarks/
  bm_dsp.cpp               Google Benchmark harness
```

---

## License

BSD 3-Clause.  See individual source file headers.
