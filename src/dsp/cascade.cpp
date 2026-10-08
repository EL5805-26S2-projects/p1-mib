/**
 * @file cascade.cpp
 * @brief Multi-section filter bank fallback stubs.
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

#include "dsp/cascade.h"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <stdexcept>

namespace dsp {

namespace {

constexpr std::size_t SOS_ROW_SIZE = 6;  // [b0, b1, b2, a0, a1, a2]

// Block-by-SOS chain: the whole block runs through section 0 first, then
// section 1, and so on, so each intermediate result stays hot in L1 cache.
// Section 0 reads `in`; the last section writes `out`; sections in between
// alternate between ping (scratch_a) and pong (scratch_b).  `scratch_a` may
// alias `out` (scratchless fallback): every biquad section supports
// in-place operation, so no allocation is ever needed in the hot path.
template <SampleConcept SampleType>
void run_sections(std::vector<dsp::biquad<SampleType>>& sections,
                  std::span<const SampleType> in, std::span<SampleType> ping,
                  std::span<SampleType> pong, std::span<SampleType> out) {
  const std::size_t stages = sections.size();
  if (stages == 1) {
    sections[0].process(in, out);
    return;
  }

  sections[0].process(in, ping);
  std::span<SampleType> read = ping;
  std::span<SampleType> write = pong;
  for (std::size_t index = 1; index + 1 < stages; ++index) {
    sections[index].process(
        std::span<const SampleType>(read.data(), read.size()), write);
    std::swap(read, write);
  }
  sections[stages - 1].process(
      std::span<const SampleType>(read.data(), read.size()), out);
}

}  // namespace

template <SampleConcept SampleType>
void cascade<SampleType>::prepare(std::size_t sample_rate,
                                  std::size_t max_block_size) {
  sample_rate_ = sample_rate;
  if (ping_.size() < max_block_size) {
    ping_.resize(max_block_size);
  }
  if (pong_.size() < max_block_size) {
    pong_.resize(max_block_size);
  }
  reset();
}

template <SampleConcept SampleType>
void cascade<SampleType>::reset() {
  for (auto& section : sections_) {
    section.reset();
  }
  std::fill(ping_.begin(), ping_.end(), static_cast<SampleType>(0));
  std::fill(pong_.begin(), pong_.end(), static_cast<SampleType>(0));
}

template <SampleConcept SampleType>
void cascade<SampleType>::set_coefficients(
    std::span<const SampleType> sos_matrix) {
  if (sos_matrix.size() % SOS_ROW_SIZE != 0) {
    throw std::invalid_argument(
        "Flat SOS matrix size must be a multiple of 6.");
  }

  const std::size_t stages = sos_matrix.size() / SOS_ROW_SIZE;
  sections_.resize(stages);
  for (std::size_t index = 0; index < stages; ++index) {
    sections_[index].set_coefficients(
        sos_matrix.subspan(index * SOS_ROW_SIZE, SOS_ROW_SIZE));
  }
  num_stages_ = stages;
  reset();
}

template <SampleConcept SampleType>
void cascade<SampleType>::process(std::span<const SampleType> in,
                                  std::span<SampleType> out) {
  assert(in.size() == out.size());
  const std::size_t sample_count = in.size();
  if (sample_count == 0) {
    return;
  }

  if (sections_.empty()) {
    if (in.data() != out.data()) {
      std::memcpy(out.data(), in.data(), in.size_bytes());
    }
    return;
  }

  if (sample_count <= ping_.size()) {
    run_sections(sections_, in,
                 std::span<SampleType>(ping_.data(), sample_count),
                 std::span<SampleType>(pong_.data(), sample_count), out);
    return;
  }

  // Scratchless fallback for a block larger than the configured maximum:
  // each section runs in place, so no temporary buffer is required.
  run_sections(sections_, in, out, out, out);
}

// ---------------------------------------------------------------------------
// Explicit instantiations
//
// SampleConcept admits exactly two types, so both are instantiated here once.
// Every translation unit that includes cascade.h links against these
// definitions instead of instantiating its own copy.
// ---------------------------------------------------------------------------
template class cascade<float>;
template class cascade<q15_t>;

}  // namespace dsp
