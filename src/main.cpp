/**
 * @file main.cpp
 * @brief Application entry point — wires the audio engine and launches the GUI.
 * @version v0.2.2
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors
 *    may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <QApplication>
#include <boost/program_options.hpp>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#ifdef HAVE_JACK
#include "backends/jack_backend.h"
#endif
#ifdef HAVE_PIPEWIRE
#  include "backends/pipewire_backend.h"
#endif
#ifdef HAVE_ALSA
#  include "backends/alsa_backend.h"
#endif
#include "backends/backend_probe.h"
#include "core/audio_engine.h"
#include "core/audio_pipeline.h"
#include "core/audio_source.h"
#include "dsp/audio_probe.h"
#include "dsp/delay_line.h"
#include "dsp/equalizer.h"
#include "dsp/hum_filter.h"
#include "dsp/pitch_detector.h"
#include "dsp/tone_synth.h"
#include "dsp/volume.h"
#include "ui/mainwindow.h"

namespace po = boost::program_options;
namespace fs = std::filesystem;

int main(int argc, char* argv[]) {
  // -----------------------------------------------------------------------
  // 1. Parse command-line options
  // -----------------------------------------------------------------------
  po::options_description desc("PDS Audio Laboratory — options");
  desc.add_options()
    ("help,h", "Show this help message and exit.")
    ("jack,j", "Use the JACK backend (requires jackd running via qjackctl).")
    ("pipewire,p", "Use the native PipeWire backend.")
    ("alsa,a", "Use the ALSA backend (direct hardware access, no server needed).")
    ("device,d", po::value<std::string>()->default_value("default"),
      "ALSA device name (ignored when using JACK).")
    ("files,f", po::value<std::vector<fs::path>>()->multitoken(),
      "Audio files (.wav, .flac, …) to preload into the playlist.")
    ("client,c", po::value<std::string>()->default_value("pds_lab"),
      "Client name registered with the audio server.");

  po::variables_map vm;
  try {
    po::store(po::parse_command_line(argc, argv, desc), vm);
    po::notify(vm);
  } catch (const std::exception& e) {
    std::cerr << "Command-line error: " << e.what() << "\n" << desc << "\n";
    return EXIT_FAILURE;
  }

  if (vm.count("help")) {
    std::cout << desc << "\n";
    return EXIT_SUCCESS;
  }

  // -----------------------------------------------------------------------
  // 2. Initialise Qt application framework
  // -----------------------------------------------------------------------
  QApplication app(argc, argv);

  // -----------------------------------------------------------------------
  // 3. Select and construct the audio backend (Strategy pattern)
  //
  // The backend is selected at runtime via CLI flags.  Both backends
  // implement the dsp::audio_backend interface, so the rest of the code
  // is backend-agnostic.
  // -----------------------------------------------------------------------
  const bool want_jack     = vm.count("jack")     > 0;
  const bool want_pipewire = vm.count("pipewire") > 0;
  const bool want_alsa     = vm.count("alsa")     > 0;
  const int  n_backends    = want_jack + want_pipewire + want_alsa;

  if (n_backends > 1) {
    std::cerr << "E> Specify at most one backend "
      "(--jack, --pipewire, or --alsa).\n";
    return EXIT_FAILURE;
  }

  std::unique_ptr<dsp::audio_backend> backend;
  std::string backend_name;

  if (n_backends == 0) {
    // No backend specified: probe the system and recommend.
    const core::BackendProbe probe = core::probe_backends();
    core::print_backend_recommendation(probe);
    return EXIT_SUCCESS;
  } else if (want_jack) {
#ifdef HAVE_JACK    
    std::cout << "I> Initialising JACK backend.\n"
	      << "   Tip: if audio is choppy, try: "
      "pw-jack ./pds_lab --jack\n";
    backend_name = "JACK";
    backend = std::make_unique<dsp::jack_backend>();
#else
    std::cerr << "E> This build was compiled without JACK support.\n"
              << "   Install libjack-jackd2-dev and rebuild.\n";
    return EXIT_FAILURE;
#endif    
  } else if (want_pipewire) {
#ifdef HAVE_PIPEWIRE    
    std::cout << "I> Initialising PipeWire backend.\n";
    backend_name = "PipeWire";
    backend = std::make_unique<dsp::pipewire_backend>();
#else
    std::cerr << "E> This build was compiled without PipeWire support.\n"
              << "   Install libpipewire-0.3-dev and rebuild.\n";
    return EXIT_FAILURE;
#endif
  } else {
#ifdef HAVE_ALSA
    const std::string device = vm["device"].as<std::string>();
    std::cout << "I> Initialising ALSA backend on device: " << device << "\n";
    backend_name = "ALSA";
    backend = std::make_unique<dsp::alsa_backend>(device);
#else
    std::cerr << "E> This build was compiled without ALSA support.\n"
              << "   Install libasound2-dev and rebuild.\n";
    return EXIT_FAILURE;
#endif
  }

  // -----------------------------------------------------------------------
  // 4. Construct the audio source and DSP pipeline
  // -----------------------------------------------------------------------
  auto source = std::make_shared<dsp::routed_audio_source<float>>();
  auto pipeline = std::make_shared<dsp::audio_pipeline<float>>();

  // -----------------------------------------------------------------------
  // 5. Construct DSP stages
  //
  // Pipeline order: hum → equalizer → volume → delay → pitch → tone_synth →
  //                 probe
  //
  // The probe must be the LAST stage so it taps the fully processed
  // signal for oscilloscope display.  All other stages may be reordered
  // by students as part of the lab experiments.
  //
  // Why the hum filter goes first:
  //   - The equalizer can add +10 dB or more on the low bands, which would
  //     amplify any residual mains hum instead of removing it.
  //   - The delay line stores the hum in its taps and re-emits it, so
  //     filtering afterwards would leave the interference in the echo.
  //   - The pitch detector measures the fundamental of its input; a strong
  //     50/60 Hz component drags the estimate away from the note.
  //
  // Architecture note:
  //   - dsp::equalizer owns its parallel bank internally (dsp::filter_bank)
  //     and is added here as a single stage; the bank is not itself a
  //     pipeline stage.
  //   - Every stage added here is a concrete dsp::audio_processor
  //     subclass (has a vtable).  The vtable dispatch overhead occurs
  //     once per block per stage — negligible compared to the per-sample
  //     arithmetic inside each stage.
  // -----------------------------------------------------------------------
  auto hum = std::make_shared<dsp::hum_filter<float>>();
  auto eq = std::make_shared<dsp::equalizer<float>>();
  auto vol = std::make_shared<dsp::volume<float>>();
  auto fx = std::make_shared<dsp::delay_line<float>>();
  auto pitch = std::make_shared<dsp::pitch_detector<float>>();

  auto synth = std::make_shared<dsp::tone_synth<float>>([pitch]() noexcept {
        return pitch->get_pitch_hz();
      });

  auto probe = std::make_shared<dsp::audio_probe<float>>(4096);

  pipeline->add_stage(hum);
  pipeline->add_stage(eq);
  pipeline->add_stage(vol);
  pipeline->add_stage(fx);
  pipeline->add_stage(pitch);
  pipeline->add_stage(synth);
  pipeline->add_stage(probe);

  // -----------------------------------------------------------------------
  // 6. Construct the audio engine and initialise the backend
  // -----------------------------------------------------------------------
  auto engine = std::make_unique<dsp::audio_engine<float>>(std::move(backend),
                                                           source, pipeline);

  const std::string client_name = vm["client"].as<std::string>();
  if (!engine->initialize(client_name)) {
    std::cerr << "E> Failed to initialise audio engine (client: " << client_name
              << ").\n";
    return EXIT_FAILURE;
  }

  // -----------------------------------------------------------------------
  // 7. Preload audio files from the command line
  // -----------------------------------------------------------------------
  std::string initial_file;
  if (vm.count("files")) {
    for (const auto& file : vm["files"].as<std::vector<fs::path>>()) {
      std::cout << "I> Preloading: " << file << "\n";
      source->load_file(file);
      if (initial_file.empty()) {
        initial_file = file.string();
      }
    }
  }

  // -----------------------------------------------------------------------
  // 8. Start background workers and audio streaming
  // -----------------------------------------------------------------------
  source->start();
  engine->start();

  // -----------------------------------------------------------------------
  // 9. Show the main window
  // -----------------------------------------------------------------------
  // engine outlives w (it is declared, and therefore destroyed, later
  // in this scope), so capturing its raw pointer here is safe. See
  // MainWindow::is_alive's Doxygen for why this is a predicate rather
  // than a reference to the engine itself.
  MainWindow w(backend_name, engine->sample_rate(), engine->buffer_size(),
               source, hum, eq, vol, fx, pitch, synth, probe,
               [eng = engine.get()] { return eng->is_alive(); });
  if (!initial_file.empty()) {
    w.set_file_path(initial_file);
  }
  w.show();

  const int ret = app.exec();

  // -----------------------------------------------------------------------
  // 10. Orderly shutdown — stop audio threads before Qt tears down objects
  // -----------------------------------------------------------------------
  engine->stop();
  source->stop();

  return ret;
}
