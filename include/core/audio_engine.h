/**
 * @file audio_engine.h
 * @brief Lean audio orchestrator adhering to SRP.
 * @version v0.1.0
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors may be
 *    used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef AUDIO_ENGINE_H
#define AUDIO_ENGINE_H

#include <memory>
#include <string_view>

#include "audio_pipeline.h"
#include "audio_source.h"
#include "backends/audio_backend.h"

namespace dsp {

/**
 * @class audio_engine
 * @brief Coordinates hardware audio I/O with an input source and DSP pipeline.
 *
 * Single Responsibility: Manage hardware driver sessions and forward
 * real-time callbacks from the active input source to the DSP pipeline.
 *
 * @tparam SampleType Sample representation (`float` or `q15_t`).
 */
template <SampleConcept SampleType>
class audio_engine {
 public:
  audio_engine(std::unique_ptr<audio_backend> backend,
               std::shared_ptr<audio_source<SampleType>> source,
               std::shared_ptr<audio_pipeline<SampleType>> pipeline);

  ~audio_engine();

  audio_engine(const audio_engine&) = delete;
  audio_engine& operator=(const audio_engine&) = delete;

  audio_engine(audio_engine&&) noexcept = default;
  audio_engine& operator=(audio_engine&&) noexcept = default;

  bool initialize(std::string_view client_name);
  bool start();
  void stop();

  [[nodiscard]] std::size_t sample_rate() const noexcept {
    return backend_ ? backend_->sample_rate() : 0;
  }

  [[nodiscard]] std::size_t buffer_size() const noexcept {
    return backend_ ? backend_->buffer_size() : 0;
  }

  /**
   * @brief Whether the backend can still deliver audio.
   *
   * Forwards to audio_backend::is_alive(); see that method for what
   * makes it go false. The GUI polls this (MainWindow::gui_timer_,
   * ~10 Hz) rather than the engine pushing a notification, because the
   * only thread allowed to detect the underlying condition is the
   * backend's own real-time callback, and that thread must not call
   * into Qt.
   */
  [[nodiscard]] bool is_alive() const noexcept {
    return backend_ && backend_->is_alive();
  }
  
 private:
  void process_callback(std::span<const SampleType> hw_in,
                        std::span<SampleType> hw_out);

  std::unique_ptr<audio_backend> backend_;
  std::shared_ptr<audio_source<SampleType>> source_;
  std::shared_ptr<audio_pipeline<SampleType>> pipeline_;
};

}  // namespace dsp

#endif  // AUDIO_ENGINE_H
