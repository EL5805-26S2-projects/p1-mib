# meson.build — EL5805 PDS Audio Laboratory
# v0.3.0
#
# Build targets:
#   pds_lab          — main executable (audio backend + Qt6 GUI)
#   test_pds         — unit test executable (GTest)
#   bm_dsp           — Google Benchmark harness (optional)
#
# Configure:
#   meson setup builddir
#
# Build:
#   cd builddir && ninja
#
# Test:
#   cd builddir && ninja test
#   cd builddir && ctest --output-on-failure

project('pds_lab', 'cpp',
  version         : '0.3.0',
  default_options : [
    'cpp_std=c++20',
    'warning_level=3',
    'werror=false',
    'buildtype=debugoptimized',
  ]
)

# ---------------------------------------------------------------------------
# Compiler flags
# ---------------------------------------------------------------------------

cxx = meson.get_compiler('cpp')

extra_flags = [
  '-Wno-unused-parameter',   # Many audio callback parameters are documented
                             # but unused in stub implementations.
]

add_project_arguments(extra_flags, language : 'cpp')

# ---------------------------------------------------------------------------
# External dependencies
# ---------------------------------------------------------------------------

qt6     = import('qt6')
qt6_dep = dependency('qt6', modules : ['Core', 'Widgets', 'Gui'])
boost   = dependency('boost', modules : ['program_options'])
sndfile = dependency('sndfile')
gtest   = dependency('gtest', main : true, required : false)
gbench  = dependency('benchmark',        required : false)

# ---------------------------------------------------------------------------
# Audio backend dependencies — all optional, but at least one is required.
# Each found backend contributes its source file, dependency, and a
# compile-time feature flag consumed by main.cpp.
# ---------------------------------------------------------------------------

jack_dep      = dependency('jack',             required : false)
alsa_dep      = dependency('alsa',             required : false)
pipewire_dep  = dependency('libpipewire-0.3',  required : false)
if pipewire_dep.found()
  # PipeWire's headers use GNU statement-expression extensions
  # (see spa/utils/hook.h) that trip -Wpedantic under warning_level=3
  # when the include path isn't treated as a system path. Marking the
  # dependency as 'system' switches it to -isystem, silencing warnings
  # from headers we don't own without weakening -Wpedantic elsewhere.
  pipewire_dep = pipewire_dep.as_system('system')
endif

backend_sources = files('src/backends/backend_probe.cpp')
backend_deps    = []
backend_flags   = []

if jack_dep.found()
  backend_sources += files('src/backends/jack_backend.cpp')
  backend_deps    += jack_dep
  backend_flags   += '-DHAVE_JACK'
  message('Backend: JACK found')
else
  warning('Backend: JACK not found — --jack will not be available')
endif

if alsa_dep.found()
  backend_sources += files('src/backends/alsa_backend.cpp')
  backend_deps    += alsa_dep
  backend_flags   += '-DHAVE_ALSA'
  message('Backend: ALSA found')
else
  warning('Backend: ALSA not found — --alsa will not be available')
endif

if pipewire_dep.found()
  backend_sources += files('src/backends/pipewire_backend.cpp')
  backend_deps    += pipewire_dep
  backend_flags   += '-DHAVE_PIPEWIRE'
  message('Backend: PipeWire found')
else
  warning('Backend: PipeWire not found — --pipewire will not be available')
endif

if backend_sources.length() == 0
  error('No audio backend found.  Install at least one of: '
      + 'libjack-jackd2-dev, libasound2-dev, libpipewire-0.3-dev')
endif

add_project_arguments(backend_flags, language : 'cpp')

# ---------------------------------------------------------------------------
# Include directories
# ---------------------------------------------------------------------------

inc = include_directories('include')

# ---------------------------------------------------------------------------
# Qt MOC and UI code generation
# ---------------------------------------------------------------------------

qt_sources = qt6.preprocess(
  moc_headers : [
    'include/ui/mainwindow.h',
    'include/ui/oscilloscope_widget.h',
  ],
  ui_files : [
    'src/ui/mainwindow.ui',
  ],
  include_directories : inc
)

# ---------------------------------------------------------------------------
# Core infrastructure sources (instructor-owned, students do NOT modify)
# ---------------------------------------------------------------------------

# DSP and core sources — NO Qt headers.  Safe to link into test_pds and bm_dsp.
#
# audio_pipeline<T> and audio_source<T> are header-only templates;
# audio_engine.cpp is the only core .cpp because it provides explicit
# template instantiations.
# Every DSP template declares its interface in a header and defines it in
# the matching .cpp with explicit instantiations for float and q15_t; see
# the convention note in include/core/audio_processor.h.  The only
# header-only template left is prealloc_ringbuffer, which is generic over
# its element type and so has no finite instantiation set.
dsp_sources = files(
  'src/core/audio_engine.cpp',
  'src/core/audio_file_reader.cpp',
  'src/dsp/biquad.cpp',
  'src/dsp/cascade.cpp',
  'src/dsp/volume.cpp',
  'src/dsp/equalizer.cpp',
  'src/dsp/delay_line.cpp',
  'src/dsp/filter_bank.cpp',
  'src/dsp/hum_filter.cpp',
  'src/dsp/pitch_detector.cpp',
  'src/dsp/tone_synth.cpp',
)

# UI sources — pull in Qt headers; must NOT be linked into test_pds or bm_dsp.
ui_sources = files(
  'src/ui/mainwindow.cpp',
  'src/ui/oscilloscope_widget.cpp',
)

# ---------------------------------------------------------------------------
# Main executable
# ---------------------------------------------------------------------------

executable('pds_lab',
  sources : [
    dsp_sources,
    ui_sources,
    backend_sources,
    qt_sources,
    'src/main.cpp',
  ],
  include_directories : inc,
  dependencies        : [qt6_dep, boost, sndfile] + backend_deps,
)

# ---------------------------------------------------------------------------
# Unit tests
# ---------------------------------------------------------------------------

if gtest.found()
  test_sources = files(
    'tests/test_infrastructure.cpp',
    'tests/test_biquad.cpp',
    'tests/test_fixed_point.cpp',
    'tests/test_biquad_reference.cpp',
    'tests/test_biquad_q15.cpp',
    'tests/test_cascade_q15.cpp',
    'tests/test_pitch_detector.cpp',
    'tests/test_tone_synth.cpp',
    'tests/test_hum_filter.cpp',
    'tests/test_filter_bank.cpp',
    'tests/test_equalizer.cpp',
    'tests/test_delay_line.cpp',
  )

  test_exe = executable('test_pds',
    sources : [
      dsp_sources,
      backend_sources,
      test_sources,
    ],
    include_directories : inc,
    dependencies        : [gtest, sndfile] + backend_deps,
  )

  test('unit tests', test_exe,
    timeout     : 60,
    is_parallel : true,
  )
else
  warning('GTest not found — unit tests will not be built.')
endif

# ---------------------------------------------------------------------------
# Benchmarks (optional)
# ---------------------------------------------------------------------------

if gbench.found()
  executable('bm_dsp',
    sources : [
      dsp_sources,
      backend_sources,
      'benchmarks/bm_dsp.cpp',
    ],
    include_directories : inc,
    dependencies        : [gbench, sndfile] + backend_deps,
  )

  executable('bm_pitch_detector',
    sources : [
      'src/dsp/pitch_detector.cpp',
      'benchmarks/bm_pitch_detector.cpp',
    ],
    include_directories : inc,
    dependencies        : [gbench],
  )

  executable('bm_tone_synth',
    sources : [
      'src/dsp/tone_synth.cpp',
      'benchmarks/bm_tone_synth.cpp',
    ],
    include_directories : inc,
    dependencies        : [gbench],
  )
endif

# ---------------------------------------------------------------------------
# Documentation (optional — requires doxygen and dot/graphviz)
# ---------------------------------------------------------------------------

doxygen = find_program('doxygen', required : false)

if doxygen.found()
  # Resolve absolute paths that Doxyfile.in needs.
  src_dir  = meson.project_source_root()
  build_dir = meson.project_build_root()
  doc_dir  = join_paths(build_dir, 'docs')

  # Generate Doxyfile from the template in doc/Doxyfile.in.
  doxyfile = configure_file(
    input         : 'doc/Doxyfile.in',
    output        : 'Doxyfile',
    configuration : {
      'PROJECT_NAME'    : meson.project_name(),
      'PROJECT_VERSION' : meson.project_version(),
      'INPUT_DIR'       : join_paths(src_dir, 'include') + ' ' +
                          join_paths(src_dir, 'src'),
      'OUTPUT_DIR'      : doc_dir,
      'STRIP_FROM_PATH' : src_dir,
    }
  )

  # Custom target: ninja docs
  run_target('docs',
    command : [doxygen, doxyfile],
    depends : [],
  )

  message('Documentation: run "ninja docs" in the build directory.')
else
  message('Documentation: doxygen not found — install it to enable "ninja docs".')
endif
