/**
 * @file delay_line.h
 * @brief Time-delay and reverberation stage interface.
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

#ifndef DELAY_LINE_H
#define DELAY_LINE_H

#include <atomic>
#include <vector>

#include "core/audio_processor.h"

namespace dsp {

/// Maximum supported delay in milliseconds.
static constexpr float DELAY_MAX_MS = 2000.0f;

/// Minimum delay in milliseconds.
static constexpr float DELAY_MIN_MS = 1.0f;

/// Maximum feedback coefficient.
static constexpr float DELAY_ALPHA_MAX = 0.99f;

/// Minimum feedback coefficient.
static constexpr float DELAY_ALPHA_MIN = 0.0f;

/// Selects the signal stored in the delay history.
enum class delay_mode {
  rebound,
  echo
};

/**
 * @class delay_line
 * @brief Time-delay audio processor skeleton.
 */
template <SampleConcept SampleType>
class delay_line final : public audio_processor<SampleType> {
 public:
  delay_line();
  ~delay_line() override = default;

  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;
  void reset() override;

  /**
   * @brief Sets the delay length in milliseconds. Thread-safe.
   */
  void set_delay_ms(float delay_ms);

  /**
   * @brief Sets the feedback gain. Thread-safe.
   */
  void set_alpha(float alpha);

  /**
  * @brief Requests a processing mode. Thread-safe.
  *
  * The audio thread applies the request at a block boundary.
  */
  void set_mode(delay_mode mode) noexcept {
    requested_mode_.store(mode, std::memory_order_relaxed);
  }

  /**
   * @brief Enables or disables the delay effect.  Thread-safe.
   *
   * @param enabled  @c true to apply delay; @c false for passthrough.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /** @brief Returns whether the delay stage is currently active. */
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  /// Configures internal buffers using base stream geometry.
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// Converts the requested delay to a valid integer sample count.
  [[nodiscard]] std::size_t delay_samples() const noexcept;

  /// Applies a pending mode change and clears incompatible history.
  void apply_requested_mode();

  /// Input history, allocated only during preparation.
  std::vector<SampleType> history_;

  /// Position where the next input sample will be stored.
  std::size_t write_index_{0};

  /// Requested mode, written by the control thread.
  std::atomic<delay_mode> requested_mode_{delay_mode::rebound};

  /// Current mode, owned by the audio thread during processing.
  delay_mode active_mode_{delay_mode::rebound};

  std::atomic<float> delay_ms_{250.0f};
  std::atomic<float> alpha_{0.5f};
  std::atomic<bool> enabled_{false};
};

}  // namespace dsp

#endif  // DELAY_LINE_H
