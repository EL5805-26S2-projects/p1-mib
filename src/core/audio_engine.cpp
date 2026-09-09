/**
 * @file audio_engine.cpp
 * @brief Implementation of the decoupled audio orchestrator.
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

#include "core/audio_engine.h"

#include <iostream>

namespace dsp {

template <SampleConcept SampleType>
audio_engine<SampleType>::audio_engine(
    std::unique_ptr<audio_backend> backend,
    std::shared_ptr<audio_source<SampleType>> source,
    std::shared_ptr<audio_pipeline<SampleType>> pipeline)
    : backend_(std::move(backend)),
      source_(std::move(source)),
      pipeline_(std::move(pipeline)) {}

template <SampleConcept SampleType>
audio_engine<SampleType>::~audio_engine() {
  stop();
}

template <SampleConcept SampleType>
bool audio_engine<SampleType>::initialize(std::string_view client_name) {
  if (!backend_ || !source_ || !pipeline_) {
    std::cerr << "E> audio_engine::initialize: Missing dependencies.\n";
    return false;
  }

  auto cb = [this](std::span<const SampleType> in, std::span<SampleType> out) {
    this->process_callback(in, out);
  };

  if (!backend_->initialize(client_name, cb)) {
    return false;
  }

  const std::size_t rate = backend_->sample_rate();
  const std::size_t block = backend_->buffer_size();

  source_->prepare(rate, block);
  pipeline_->prepare(rate, block);

  return true;
}

template <SampleConcept SampleType>
bool audio_engine<SampleType>::start() {
  return backend_ ? backend_->start() : false;
}

template <SampleConcept SampleType>
void audio_engine<SampleType>::stop() {
  if (backend_) {
    backend_->stop();
  }
}

template <SampleConcept SampleType>
void audio_engine<SampleType>::process_callback(
    std::span<const SampleType> hw_in, std::span<SampleType> hw_out) {
  // 1. Acquire current input block (mic or file stream)
  std::span<const SampleType> active_in = source_->next_block(hw_in);

  // 2. Dispatch frames through the DSP pipeline
  pipeline_->process(active_in, hw_out);
}

template class audio_engine<float>;
template class audio_engine<q15_t>;

}  // namespace dsp
