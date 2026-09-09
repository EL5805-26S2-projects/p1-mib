/**
 * @file equalizer.h
 * @brief Graphic/parametric equalizer stage — student implementation target.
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

#ifndef EQUALIZER_H
#define EQUALIZER_H

#include <atomic>

#include "core/audio_processor.h"
#include "dsp/cascade.h"

namespace dsp {

/// Number of equalizer bands exposed to the GUI (matches mainwindow.ui).
static constexpr std::size_t EQ_NUM_BANDS = 4;

/**
 * @class equalizer
 * @brief Multi-band IIR equalizer stage using a cascade of biquad sections.
 *
 * @details
 * This class is a **skeleton** — the interface and plumbing are provided,
 * but the signal processing is left as a student exercise.  The work happens
 * in @c src/dsp/equalizer.cpp.
 *
 * @par Architecture
 * The equalizer is a concrete @c audio_processor subclass.  It owns a
 * @c dsp::cascade<SampleType> member holding the bank of second-order filter
 * sections.  This composition is the recommended pattern for any stage that
 * needs IIR filtering:
 *
 * @code
 *   audio_pipeline
 *     └─ equalizer<float>       (audio_processor — has vtable)
 *          └─ cascade<float>    (value-type utility — no vtable)
 *               └─ biquad<float>[N]
 * @endcode
 *
 * @par What you must implement (in equalizer.cpp)
 * 1. @c set_band_gain_db() — compute new SOS coefficients whenever a slider
 *    moves and load them into @c filter_ via @c filter_.set_coefficients().
 * 2. @c process() — delegate to @c filter_.process() when enabled, or fall
 *    back to passthrough when disabled.  See @c dsp::volume for the
 *    canonical bypass pattern.
 *
 * @par What you must NOT change
 * - The class name, template parameter, and base class.
 * - The @c prepare() / @c reset() / @c set_enabled() signatures.
 * - @c EQ_NUM_BANDS (the GUI is wired to exactly 5 bands).
 *
 * @tparam SampleType  @c float or @c dsp::q15_t.
 */
template <SampleConcept SampleType>
class equalizer final : public audio_processor<SampleType> {
 public:
  equalizer() = default;
  ~equalizer() override = default;

  /// @brief Resets all biquad state and returns every band gain to 0 dB.
  void reset() override;

  /**
   * @brief Filters the input block through the equalizer cascade.
   *
   * @par Student task
   * Replace the passthrough stub with a bypass check plus a call to
   * @c filter_.process(in, out).
   *
   * @param in   Input audio block.
   * @param out  Output audio block (same size as @p in).
   */
  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;

  /**
   * @brief Updates one band's gain and recomputes the SOS matrix.
   *
   * Called from the GUI thread when a slider moves.
   *
   * @par Student task
   * 1. Clamp @p gain_db to a sensible range (e.g. ±20 dB).
   * 2. Store it in @c band_gains_db_[band].
   * 3. Compute new IIR coefficients and call
   *    @c filter_.set_coefficients(sos_matrix).
   *
   * @param band     Band index in [0, EQ_NUM_BANDS).
   * @param gain_db  Desired gain for that band, in decibels.
   */
  void set_band_gain_db(std::size_t band, float gain_db);

  /**
   * @brief Returns the current gain of a band in decibels.
   * @param band  Band index in [0, EQ_NUM_BANDS).
   */
  [[nodiscard]] float get_band_gain_db(std::size_t band) const;

  /**
   * @brief Enables or disables the equalizer.  Thread-safe.
   * @param enabled  @c true to apply equalization; @c false to bypass.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// @brief Returns whether the equalizer is currently active.
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  /**
   * @brief Prepares the internal cascade for the given stream geometry.
   *
   * Delegates to @c filter_.prepare().
   */
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

  /// The SOS filter bank.  Populated by set_band_gain_db().
  cascade<SampleType> filter_;

  /// Per-band gain in dB.  Updated atomically from the GUI thread.
  std::atomic<float> band_gains_db_[EQ_NUM_BANDS]{};

  /// Bypass flag.  Checked at the top of process().
  ///
  /// Defaults to FALSE: process() is an unimplemented stub, so the stage
  /// ships disabled and the signal passes through untouched.  Enable it
  /// from the GUI once set_band_gain_db() and process() are implemented.
  std::atomic<bool> enabled_{false};
};

}  // namespace dsp

#endif  // EQUALIZER_H
