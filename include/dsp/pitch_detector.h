/**
 * @file pitch_detector.h
 * @brief Pitch detection stage interface.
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

/* Etapa transparente de detección de tono: pasa el audio sin modificar mientras estima la
 * frecuencia fundamental f0 y la publica en una variable atómica para la GUI.
 *
 * Generado por: ChatGPT 6.1 Astra Light
 * Guiado por: Jose Barquero
 * Razón guía: Al ser una etapa de análisis pasivo, la estimación se expone en un
 * std::atomic que la GUI lee periódicamente sin bloquear el hilo de audio; los buffers de
 * ventana se asignan únicamente en prepare() (fuera del camino caliente) y process()
 * tiene costo acotado por muestra para respetar las restricciones de tiempo real.
 */

#ifndef PITCH_DETECTOR_H
#define PITCH_DETECTOR_H

#include <atomic>
#include <cstddef>
#include <vector>

#include "core/audio_processor.h"

namespace dsp {

/// Minimum detectable fundamental frequency in Hz.
static constexpr float PITCH_MIN_HZ = 60.0f;

/// Maximum detectable fundamental frequency in Hz.
static constexpr float PITCH_MAX_HZ = 1000.0f;

/// Sentinel value returned by get_pitch_hz() when no pitch is detected.
static constexpr float PITCH_NOT_DETECTED = 0.0f;

/**
 * @class pitch_detector
 * @brief Pitch detection stage skeleton.
 *
 * @details Transparent analysis stage: passes input audio to output unchanged
 * while estimating the fundamental frequency (f0). The estimated pitch is
 * stored in an atomic variable read periodically by the GUI.
 */
template <SampleConcept SampleType>
class pitch_detector final : public audio_processor<SampleType> {
 public:
  pitch_detector();
  ~pitch_detector() override = default;

  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;

  void reset() override;

  /**
   * @brief Returns the most recently estimated fundamental frequency.
   *
   * Returns @c PITCH_NOT_DETECTED (0.0 Hz) when no periodic signal is
   * detected or when the detector has been reset.
   *
   * This method is safe to call from any thread: the underlying atomic
   * uses @c std::memory_order_acquire.
   */
  [[nodiscard]] float get_pitch_hz() const noexcept {
    if (!is_enabled()) {
      return PITCH_NOT_DETECTED;
    }

    return pitch_hz_.load(std::memory_order_acquire);
  }

  /**
   * @brief Enables or disables pitch detection.  Thread-safe.
   *
   * When disabled, @c process() is a passthrough and @c get_pitch_hz()
   * always returns PITCH_NOT_DETECTED.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /** @brief Returns whether pitch detection is currently active. */
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:

   /// Allow offline tests to inspect YIN intermediate results.
  friend struct pitch_detector_test_access;

  /// Initial analysis geometry: 2048 samples at 48 kHz.
  static constexpr std::size_t REFERENCE_WINDOW_SIZE = 2048;
  static constexpr double REFERENCE_SAMPLE_RATE = 48000.0;

  /// Analyze after advancing one quarter of the window.
  static constexpr std::size_t ANALYSIS_HOP_DIVISOR = 4;

  /// Minimum mean square
  static constexpr double MIN_SIGNAL_MEAN_SQUARE = 1.0e-6;

  /// Maximum normalized difference accepted for a period candidate.
  static constexpr float YIN_THRESHOLD = 0.1f;

  /// Average over approximately one quarter of the shortest target period.
  static constexpr double SMOOTHING_FREQUENCY_FACTOR = 4.0;

  /// Reset circular-buffer positions without reallocating or clearing storage.
  void reset_analysis_state() noexcept;

  /// Store one sample and report whether an analysis window is ready.
  [[nodiscard]] bool append_sample(float sample) noexcept;

  /// Copy the circular history into chronological order.
  void copy_analysis_window() noexcept;

  /// Check whether the analysis window has sufficient signal level.
  [[nodiscard]] bool has_signal() const noexcept;

  /// Build a smoothed analysis copy using complete averaging groups.
  void smooth_analysis_window() noexcept;

  /// Compute squared differences using a fixed comparison length.
  void compute_difference() noexcept;

  /// Normalize differences using their cumulative mean.
  void normalize_difference() noexcept;

  /// Find the first acceptable local minimum, or return zero.
  [[nodiscard]] std::size_t select_period() const noexcept;

  /// Refine an integer period using neighboring raw differences.
  [[nodiscard]] double refine_period(std::size_t period) const noexcept;

  /// Convert an accepted period into a frequency, or return zero.
  [[nodiscard]] float estimate_pitch() const noexcept;

  /// Check signal presence and publish the analysis result.
  void analyze_window() noexcept;

  /// Integer period search limits, in samples.
  std::size_t min_period_{0};
  std::size_t max_period_{0};

  /// Number of new samples between consecutive analyses.
  std::size_t hop_size_{0};

  /// Number of consecutive samples used by the analysis prefilter.
  std::size_t smoothing_size_{1};

  /// Position where the next incoming sample will be written.
  std::size_t write_position_{0};

  /// Number of valid samples stored, capped at the history size.
  std::size_t samples_collected_{0};

  /// New samples received since the previous analysis window.
  std::size_t samples_since_analysis_{0};

  /// Recent input samples; managed as a circular buffer in the next commit.
  std::vector<float> history_;

  /// Chronologically ordered samples for one analysis.
  std::vector<float> analysis_window_;

  /// Smoothed samples used only by the YIN difference calculation.
  std::vector<float> smoothed_window_;

  /// Raw squared differences and cumulative mean normalized differences.
  std::vector<float> difference_;
  std::vector<float> normalized_difference_;

  /// Most recently published fundamental frequency.
  std::atomic<float> pitch_hz_{PITCH_NOT_DETECTED};

  /// Detection is disabled until explicitly enabled.
  std::atomic<bool> enabled_{false};
};

}  // namespace dsp

#endif  // PITCH_DETECTOR_H
