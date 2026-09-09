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

#include <cstring>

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
    [[maybe_unused]] std::size_t sample_rate,
    [[maybe_unused]] std::size_t max_block_size) {
  reset();

  // TODO: setup all internal buffers.
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::reset() {
  // TODO: clean up all internal buffers
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

template <>
void pitch_detector<float>::process(std::span<const float> in,
                                    std::span<float> out) {
  // Fallback version
  std::memcpy(out.data(), in.data(), in.size_bytes());

  // TODO: the floating point version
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
