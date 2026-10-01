/**
 * @file pitch_detector.cpp
 * @brief Pitch detection — explicit process() specialisations and
 *        explicit template instantiations.
 * @version v0.5.0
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

#include "dsp/pitch_detector.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace dsp {

// ---------------------------------------------------------------------------
// Lifecycle — generic across both sample types
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
pitch_detector<SampleType>::pitch_detector() {
  reset();
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::on_prepare(
    std::size_t sample_rate, std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Pitch detector requires nonzero audio geometry");
  }

  const double rate = static_cast<double>(sample_rate);

  min_period_ = std::max(
      std::size_t{1},
      static_cast<std::size_t>(std::floor(rate / PITCH_MAX_HZ)));
  max_period_ =
      static_cast<std::size_t>(std::ceil(rate / PITCH_MIN_HZ));

  const auto reference_size = static_cast<std::size_t>(
      std::ceil(rate * REFERENCE_WINDOW_SIZE / REFERENCE_SAMPLE_RATE));
  const std::size_t window_size =
      std::max(reference_size, 2 * (max_period_ + 1));

  hop_size_ = std::max(
      std::size_t{1}, window_size / ANALYSIS_HOP_DIVISOR);

  history_.resize(window_size);
  analysis_window_.resize(window_size);
  difference_.resize(max_period_ + 2);
  normalized_difference_.resize(max_period_ + 2);

  reset();
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::reset() {
  std::fill(history_.begin(), history_.end(), 0.0f);
  std::fill(analysis_window_.begin(), analysis_window_.end(), 0.0f);
  std::fill(difference_.begin(), difference_.end(), 0.0f);
  std::fill(normalized_difference_.begin(),
            normalized_difference_.end(), 1.0f);

  pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

template <>
void pitch_detector<float>::process(std::span<const float> in,
                                    std::span<float> out) {
  assert(in.size() == out.size());

  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }

  if (!is_enabled()) {
    pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
    return;
  }

  pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
}

// ---------------------------------------------------------------------------
// process() — q15_t specialisation
// ---------------------------------------------------------------------------

template <>
void pitch_detector<q15_t>::process(std::span<const q15_t> in,
                                    std::span<q15_t> out) {
  // Fallback version
  std::memcpy(out.data(), in.data(), in.size_bytes());

  // TODO: the fixed point version
}

// ---------------------------------------------------------------------------
// Explicit instantiations
//
// Must appear AFTER the process() specialisations above: instantiating the
// class first would implicitly instantiate the generic process() and make
// the later specialisations ill-formed.
// ---------------------------------------------------------------------------
template class pitch_detector<float>;
template class pitch_detector<q15_t>;

}  // namespace dsp
