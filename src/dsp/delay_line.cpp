/**
 * @file delay_line.cpp
 * @brief Delay line processing stubs.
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

#include "dsp/delay_line.h"

#include <algorithm>
#include <cstring>

#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
delay_line<SampleType>::delay_line() {
  // Initialise alpha to a sensible default so the delay is audible
  // even before the GUI sends its first parameter update.
  set_alpha(0.5f);
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void delay_line<SampleType>::on_prepare(
    [[maybe_unused]] std::size_t sample_rate,
    [[maybe_unused]] std::size_t max_block_size) {
  reset();
}

template <SampleConcept SampleType>
void delay_line<SampleType>::reset() {
  // TODO: Clear historical buffer contents.
}

// ---------------------------------------------------------------------------
// Parameter setters (called from the GUI / control thread)
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void delay_line<SampleType>::set_delay_ms(float delay_ms) {
  const float clamped = std::clamp(delay_ms, DELAY_MIN_MS, DELAY_MAX_MS);
  delay_ms_.store(clamped, std::memory_order_relaxed);
}

template <SampleConcept SampleType>
void delay_line<SampleType>::set_alpha(float alpha) {
  const float clamped = std::clamp(alpha, DELAY_ALPHA_MIN, DELAY_ALPHA_MAX);
  alpha_.store(clamped, std::memory_order_relaxed);
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

template <>
void delay_line<float>::process(std::span<const float> in,
                                std::span<float> out) {
  if (!enabled_.load(std::memory_order_relaxed)) {
    std::memcpy(out.data(), in.data(), in.size_bytes());
    return;
  }

  // TODO: Implement floating-point delay/reverb algorithm.
  std::memcpy(out.data(), in.data(), in.size_bytes());
}

// ---------------------------------------------------------------------------
// process() — q15_t specialisation
// ---------------------------------------------------------------------------

template <>
void delay_line<q15_t>::process(std::span<const q15_t> in,
                                std::span<q15_t> out) {
  if (!enabled_.load(std::memory_order_relaxed)) {
    std::memcpy(out.data(), in.data(), in.size_bytes());
    return;
  }

  // TODO: Implement fixed-point delay/reverb algorithm.
  std::memcpy(out.data(), in.data(), in.size_bytes());
}

// ---------------------------------------------------------------------------
// Explicit instantiations
// ---------------------------------------------------------------------------
template class delay_line<float>;
template class delay_line<q15_t>;

}  // namespace dsp
