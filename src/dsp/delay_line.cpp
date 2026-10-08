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

/* Implementación de la línea de retardo: historial circular y procesamiento en
 * float de los modos rebote y eco, con parámetros de retardo y ganancia ajustables.
 *
 * Generado por: ChatGPT 6.1 Astra Light
 * Guiado por: Jose Barquero
 * Razón guía: Apoyo en la generación de código y en la verificación del funcionamiento
 * del buffer circular, la conversión del retardo de milisegundos a muestras y la mezcla
 * de la señal retardada. Se revisó el almacenamiento de la entrada en modo rebote y de
 * la salida realimentada en modo eco, el reinicio del historial al cambiar de modo y
 * la validación de parámetros finitos dentro de sus límites. El historial se reserva
 * en la preparación; la especialización Q15 permanece como copia de la entrada.
 */

#include "dsp/delay_line.h"

#include <algorithm>
#include <cassert>
#include <cmath>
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
    std::size_t sample_rate,
    [[maybe_unused]] std::size_t max_block_size) {
  assert(sample_rate > 0);

  constexpr double milliseconds_per_second = 1000.0;
  const double maximum_samples = static_cast<double>(sample_rate) * DELAY_MAX_MS / milliseconds_per_second;

  const auto maximum_delay = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(maximum_samples)));

  history_.resize(maximum_delay + 1);
  reset();
}

template <SampleConcept SampleType>
void delay_line<SampleType>::reset() {
  std::fill(history_.begin(), history_.end(), SampleType{});
  write_index_ = 0;
}

template <SampleConcept SampleType>
void delay_line<SampleType>::apply_requested_mode() {
  const delay_mode requested = requested_mode_.load(std::memory_order_relaxed);

  if (requested == active_mode_) {
    return;
  }

  reset();
  active_mode_ = requested;
}

template <SampleConcept SampleType>
std::size_t delay_line<SampleType>::delay_samples() const noexcept {
  assert(history_.size() > 1);

  constexpr double milliseconds_per_second = 1000.0;
  const double requested_ms = delay_ms_.load(std::memory_order_relaxed);
  const double samples = requested_ms * static_cast<double>(this->sample_rate()) / milliseconds_per_second;

  const auto rounded = static_cast<std::size_t>(std::round(samples));

  return std::clamp(rounded, std::size_t{1}, history_.size() - 1);
}

// ---------------------------------------------------------------------------
// Parameter setters (called from the GUI / control thread)
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void delay_line<SampleType>::set_delay_ms(float delay_ms) {
  if (!std::isfinite(delay_ms)) {
    return;
  }

  const float clamped = std::clamp(delay_ms, DELAY_MIN_MS, DELAY_MAX_MS);
  delay_ms_.store(clamped, std::memory_order_relaxed);
}

template <SampleConcept SampleType>
void delay_line<SampleType>::set_alpha(float alpha) {
  if (!std::isfinite(alpha)) {
    return;
  }

  const float clamped = std::clamp(alpha, DELAY_ALPHA_MIN, DELAY_ALPHA_MAX);
  alpha_.store(clamped, std::memory_order_relaxed);
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

template <>
void delay_line<float>::process(std::span<const float> in,
                                std::span<float> out) {
  assert(in.size() == out.size());

  if (in.empty()) {
    return;
  }

  if (!enabled_.load(std::memory_order_relaxed)) {
    if (in.data() != out.data()) {
      std::memcpy(out.data(), in.data(), in.size_bytes());
    }
    return;
  }

  assert(history_.size() > 1);
  apply_requested_mode();

  const std::size_t delay = delay_samples();
  const std::size_t capacity = history_.size();
  const float alpha = alpha_.load(std::memory_order_relaxed);
  const bool echo = active_mode_ == delay_mode::echo;
  const float input_gain = echo ? 1.0f - alpha : 1.0f;

  for (std::size_t i = 0; i < in.size(); ++i) {
    const std::size_t read_index = write_index_ >= delay ? write_index_ - delay : capacity - (delay - write_index_);

    const float input = in[i];
    const float delayed = history_[read_index];
    const float output = input_gain * input + alpha * delayed;

    out[i] = output;
    history_[write_index_] = echo ? output : input;

    if (++write_index_ == capacity) {
      write_index_ = 0;
    }
  }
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
