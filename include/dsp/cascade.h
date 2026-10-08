/**
 * @file cascade.h
 * @brief Multi-section filter bank utility interface (vtable-free value type).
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

/* Implementación de la cascada de filtros: encadenamiento de secciones biquad
 * mediante buffers alternos y procesamiento de bloques en float y Q1.15.
 *
 * Generado por: Agentic de OpenCode; ChatGPT 6.1 Astra Light (especialización Q15)
 * Guiado por: Mariano Mora; Jose Barquero (especialización Q15)
 * Razón guía: Apoyo en la generación de código y en la verificación de la carga de
 * matrices SOS, el orden de las secciones y la conservación del estado entre bloques.
 * Para Q15, asistencia en la adaptación y revisión del encadenamiento de biquads en
 * punto fijo. Los buffers se reservan durante la preparación y los bloques que superan
 * su capacidad se procesan sobre la salida, sin reservar memoria en process().
 */

#ifndef CASCADE_H
#define CASCADE_H

#include <span>
#include <vector>

#include "core/audio_types.h"
#include "dsp/biquad.h"

namespace dsp {

/**
 * @class cascade
 * @brief Efficient series of biquadratic (SOS) filter sections.
 *
 * @details
 * A cascade implements a higher-order IIR filter by chaining several
 * second-order sections (SOS) in series.  Each section is a
 * @c dsp::biquad filter.
 *
 * @par Why a separate class from audio_pipeline?
 * @c audio_pipeline manages coarse-grained, block-level processing
 * stages (equalizer → volume → delay → probe).  Each stage processes
 * the entire block before the next stage begins.
 *
 * @c cascade, by contrast, is a fine-grained, sample-level tool used
 * *inside* a single pipeline stage.  Its inner loop may be structured
 * sample-by-sample across all sections, a layout that maximizes cache
 * reuse of the biquad state variables and enables the compiler to
 * vectorise or unroll the inner SOS chain.
 *
 * A concrete @c audio_processor subclass (e.g., @c dsp::equalizer)
 * owns a @c cascade<SampleType> member and delegates its real-time
 * computation to it.
 *
 * @par Where is the implementation?
 * In @c src/dsp/cascade.cpp, together with explicit instantiations for
 * the only two types this framework supports.  See the note in
 * @c audio_processor.h on the project-wide template convention.
 *
 * @tparam SampleType  Sample representation (@c float or @c q15_t).
 */
template <SampleConcept SampleType>
class cascade {
 public:
  cascade() = default;
  ~cascade() = default;

  // Non-copyable to avoid accidental deep copies of filter banks.
  cascade(const cascade&) = delete;
  cascade& operator=(const cascade&) = delete;
  cascade(cascade&&) = default;
  cascade& operator=(cascade&&) = default;

  /**
   * @brief Preallocates scratchpad memory and configures all stages.
   *
   * Must be called from the non-real-time thread before the first
   * call to @c process().
   *
   * @param sample_rate     Hardware sampling rate in Hz.
   * @param max_block_size  Maximum frames per callback period.
   */
  void prepare(std::size_t sample_rate, std::size_t max_block_size);

  /**
   * @brief Resets all biquad state variables to zero.
   *
   * Does not release memory.  Safe to call from the non-real-time
   * thread when the stream is paused.
   */
  void reset();

  /**
   * @brief Loads SOS coefficients from a contiguous flat buffer.
   *
   * @p sos_matrix must contain flattened N×6 coefficients row by row:
   *
   *   [b0_0, b1_0, b2_0, a0_0, a1_0, a2_0,
   *    b0_1, b1_1, b2_1, a0_1, a1_1, a2_1, ...]
   *
   * Each section must satisfy a0 != 0 (usually a0=1).
   * The total number of coefficients must be an exact multiple of 6.
   *
   * @param sos_matrix Flat view over contiguous SOS coefficients.
   * @throws std::invalid_argument if sos_matrix.size() % 6 != 0.
   */
  void set_coefficients(std::span<const SampleType> sos_matrix);

  /**
   * @brief Filters one block of samples through the entire SOS chain.
   *
   * @param in   Input samples (read-only).
   * @param out  Output samples (writable, same size as @p in).
   *
   * @note Real-time safe — no allocation, no locks.
   */
  void process(std::span<const SampleType> in, std::span<SampleType> out);

  /**
   * @brief Returns the number of second-order sections in the chain.
   */
  [[nodiscard]] std::size_t num_stages() const noexcept {
    return num_stages_;
  }

 private:
  // Number of configured second-order sections.
  std::size_t num_stages_{0};
  std::size_t sample_rate_{48000};

  // One SOS section per row of the coefficient matrix.  Each section owns
  // its look-ahead AVX2 engine and preserves its history between blocks.
  std::vector<dsp::biquad<SampleType>> sections_;

  // Ping-pong scratch buffers preallocated in prepare() so process() never
  // allocates.  Consecutive sections write to opposite buffers, keeping the
  // working block resident in L1 across the SOS chain.
  std::vector<SampleType> ping_;
  std::vector<SampleType> pong_;
};

}  // namespace dsp

#endif  // CASCADE_H
