/**
 * @file biquad.h
 * @brief Digital biquadratic filter section (vtable-free value type).
 * @version v0.4.0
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

/* Implementación del filtro biquad: procesamiento IIR de segundo orden en float
 * con SIMD y look-ahead, y especialización Q1.15 con historial independiente.
 *
 * Generado por: Agentic de OpenCode; ChatGPT 6.1 Astra Light (especialización Q15)
 * Guiado por: Mariano Mora; Jose Barquero (especialización Q15)
 * Razón guía: Apoyo en la generación de código y en la verificación del funcionamiento
 * del filtrado, la normalización de coeficientes y la conservación del historial entre
 * bloques. Para la especialización Q15, asistencia en la implementación y revisión de
 * la forma directa I con acumulación de productos en 64 bits, redondeo y saturación
 * de la salida, manteniendo su estado separado del procesamiento en float.
 */

#ifndef BIQUAD_H
#define BIQUAD_H

#include <initializer_list>
#include <span>
#include <vector>

#include "core/audio_types.h"

namespace dsp {

/**
 * @class biquad
 * @brief Second-order IIR filter section.
 *
 * @details
 * A biquad (biquadratic) filter implements the transfer function:
 *
 * @verbatim
 *          b0 + b1*z^-1 + b2*z^-2
 *  H(z) = -------------------------
 *           a0 + a1*z^-1 + a2*z^-2
 * @endverbatim
 *
 * The denominator coefficient @c a0 is always 1.0 in a normalised SOS
 * matrix (as produced by scipy.signal.butter, etc.) and is therefore
 * not stored.  @c set_coefficients() asserts this assumption in debug
 * builds.
 *
 * This class intentionally does not inherit from @c audio_processor
 * to avoid virtual dispatch overhead in high-throughput inner loops.
 * The internal realization structure (e.g., Direct Form I, II, or
 * Transposed) and state storage strategy are design choices left to
 * the implementation.
 *
 * @par Default coefficients
 * The default coefficient set (b0=1, all others=0) implements a unity-
 * gain passthrough, so an unconfigured biquad is safe to use in a
 * pipeline.
 *
 * @tparam SampleType  @c float or @c q15_t (enforced by SampleConcept).
 */
template <SampleConcept SampleType>
class biquad {
 public:
  biquad();
  ~biquad() = default;

  /**
   * @brief Configures stream parameters prior to processing.
   *
   * Must be invoked from the non-real-time control thread before
   * processing begins or whenever stream geometry changes. Calls
   * @c reset() internally.
   *
   * @param sample_rate    System sampling frequency in Hertz.
   * @param max_block_size Maximum period frame count per callback.
   */
  void prepare(std::size_t sample_rate, std::size_t max_block_size);

  /**
   * @brief Filters one audio block in real time.
   *
   * @param in  Read-only input sample span.
   * @param out Writable output sample span.
   *
   * @pre @c in.size() == @c out.size()
   * @pre @c prepare() has been called at least once.
   * @note Hard real-time constraints apply: wait-free, allocation-free,
   *       and non-blocking execution.
   */
  void process(std::span<const SampleType> in, std::span<SampleType> out);

  /**
   * @brief Clears filter delay registers without altering coefficients.
   *
   * Safe to invoke from the control thread when the audio stream is
   * interrupted or restarted.
   */
  void reset();

  /**
   * @brief Directly assigns the five filter coefficients (canonical SSOT).
   *
   * @param b0 Numerator coefficient for z^0.
   * @param b1 Numerator coefficient for z^-1.
   * @param b2 Numerator coefficient for z^-2.
   * @param a1 Denominator feedback coefficient for z^-1.
   * @param a2 Denominator feedback coefficient for z^-2.
   */
  void set_coefficients(SampleType b0, SampleType b1, SampleType b2,
                        SampleType a1, SampleType a2);

  /**
   * @brief Loads coefficients from a contiguous view over an SOS row.
   *
   * Validates that the input view contains at least 6 elements, enforces
   * a0 == 1.0 (or Q15_MAX for q15_t), and forwards to the direct setter.
   *
   * @param coeffs Contiguous view over at least 6 coefficients.
   */
  void set_coefficients(std::span<const SampleType> coeffs);

  /**
   * @brief Braced-init overload forwarding to the span interface.
   *
   * @param coeffs Initializer list containing at least 6 elements.
   */
  void set_coefficients(std::initializer_list<SampleType> coeffs);

 private:
  // Numerator coefficients. Q1.15 unity uses its closest representable value.
  SampleType b0_{std::same_as<SampleType, q15_t>
                     ? static_cast<SampleType>(fixed_point::Q15_MAX)
                     : static_cast<SampleType>(1)};
  SampleType b1_{static_cast<SampleType>(0)};
  SampleType b2_{static_cast<SampleType>(0)};

  // Denominator (feedback) coefficients.
  // Note: a0 is normalised to 1 and is not stored.
  SampleType a1_{static_cast<SampleType>(0)};
  SampleType a2_{static_cast<SampleType>(0)};

  // Past-sample history for the hybrid SIMD + two-step look-ahead engine.
  //
  // x1_/x2_ keep x[n-1] / x[n-2] so the feedforward FIR can evaluate x[0]
  // of a new block; y1_/y2_ keep y[n-1] / y[n-2] so the recursive feedback
  // can evaluate y[0].  Colocating them in one 32-byte aligned block lets
  // reset() flush all four floats with a single aligned store.  Only the
  // biquad<float> specialization reads this state; the q15_t path keeps
  // its own processing.
  struct delay_line {
    float x1;  // most recent input sample,  x[n-1]
    float x2;  // previous input sample,     x[n-2]
    float y1;  // most recent output sample, y[n-1]
    float y2;  // previous output sample,    y[n-2]
  };
  alignas(32) delay_line delay_{0.0f, 0.0f, 0.0f, 0.0f};

  // Direct Form I history for Q1.15 processing
  struct q15_delay_line {
    q15_t x1{0};  // x[n-1]
    q15_t x2{0};  // x[n-2]
    q15_t y1{0};  // y[n-1]
    q15_t y2{0};  // y[n-2]
  };

  q15_delay_line q15_delay_{};

  // Two-step look-ahead constants derived from the feedback coefficients:
  //   y[n+1] = (w[n+1] - a1*w[n]) + alpha*y[n-1] + beta*y[n-2]
  //   alpha = a1^2 - a2,  beta = a1*a2
  // Recomputed exactly once per set_coefficients() call and read-only
  // inside process(), so the hot path never re-derives them.
  float alpha_{0.0f};
  float beta_{0.0f};

  std::size_t sample_rate_{48000};
};

}  // namespace dsp

#endif  // BIQUAD_H