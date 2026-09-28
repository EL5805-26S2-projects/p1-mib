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

#include "dsp/cascade.h"

#include <cassert>
#include <cstring>
#include <stdexcept>

namespace dsp {

template <SampleConcept SampleType>
void cascade<SampleType>::prepare(std::size_t sample_rate,
                                  std::size_t max_block_size) {
  sample_rate_ = sample_rate;
  max_block_size_ = max_block_size;

  for (auto& section : sections_) {
    section.prepare(sample_rate, max_block_size);
  }
}

template <SampleConcept SampleType>
void cascade<SampleType>::reset() {
  for (auto& section : sections_) {
    section.reset();
  }
}

template <SampleConcept SampleType>
void cascade<SampleType>::set_coefficients(
    std::span<const SampleType> sos_matrix) {
  constexpr std::size_t SOS_ROW_SIZE = 6;

  if (sos_matrix.size() % SOS_ROW_SIZE != 0) {
    throw std::invalid_argument(
        "Flat SOS matrix size must be a multiple of 6.");
  }

  const std::size_t previous_stage_count = sections_.size();
  const std::size_t new_stage_count =
      sos_matrix.size() / SOS_ROW_SIZE;

  sections_.resize(new_stage_count);

  for (std::size_t stage = 0; stage < new_stage_count; ++stage) {
    const auto row =
        sos_matrix.subspan(stage * SOS_ROW_SIZE, SOS_ROW_SIZE);

    sections_[stage].set_coefficients(row);
  }

  // If new sections are added after prepare(), configure only
  // those new sections with the current stream geometry.
  if (max_block_size_ != 0 && new_stage_count > previous_stage_count) {
    for (std::size_t stage = previous_stage_count;
         stage < new_stage_count; ++stage) {
      sections_[stage].prepare(sample_rate_, max_block_size_);
    }
  }

  num_stages_ = new_stage_count;
}

template <SampleConcept SampleType>
void cascade<SampleType>::process(
    std::span<const SampleType> in,
    std::span<SampleType> out) {
  assert(in.size() == out.size());

  if (in.empty()) {
    return;
  }

  if (sections_.empty()) {
    if (in.data() != out.data()) {
      std::memcpy(out.data(), in.data(), in.size_bytes());
    }
    return;
  }

  // First section: input -> output.
  sections_[0].process(in, out);

  // Remaining sections operate directly on the output buffer.
  const std::span<const SampleType> stage_input(out.data(), out.size());

  for (std::size_t stage = 1; stage < sections_.size(); ++stage) {
    sections_[stage].process(stage_input, out);
  }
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
