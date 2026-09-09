/**
 * @file equalizer.cpp
 * @brief Equalizer stage — plumbing provided, DSP left as student exercise.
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

#include "dsp/equalizer.h"

#include <cstring>

namespace dsp {

template <SampleConcept SampleType>
void equalizer<SampleType>::on_prepare(std::size_t sample_rate,
                                       std::size_t max_block_size) {
  filter_.prepare(sample_rate, max_block_size);
}

template <SampleConcept SampleType>
void equalizer<SampleType>::reset() {
  filter_.reset();
  for (auto& g : band_gains_db_) {
    g.store(0.0f, std::memory_order_relaxed);
  }
}

template <SampleConcept SampleType>
void equalizer<SampleType>::process(std::span<const SampleType> in,
                                    std::span<SampleType> out) {
  // TODO: implement the bypass check and delegate to filter_:
  //
  //   if (!enabled_.load(std::memory_order_relaxed)) {
  //       std::memcpy(out.data(), in.data(), in.size_bytes());
  //       return;
  //   }
  //   filter_.process(in, out);
  //
  // See dsp::volume::process() in src/dsp/volume.cpp for the canonical
  // bypass pattern, including the memory ordering used on the flag.
  std::memcpy(out.data(), in.data(), in.size_bytes());
}

template <SampleConcept SampleType>
void equalizer<SampleType>::set_band_gain_db(std::size_t band, float gain_db) {
  if (band >= EQ_NUM_BANDS) {
    return;
  }
  // TODO: Students — clamp gain_db to a sensible range, then recompute the
  // SOS coefficient matrix for the band bank and load it:
  //
  //   std::vector<std::vector<SampleType>> sos = design_bands();
  //   filter_.set_coefficients(sos);
  //
  // Note that set_coefficients() allocates, so it must only ever be called
  // from this (GUI) thread — never from process().
  band_gains_db_[band].store(gain_db, std::memory_order_relaxed);
}

template <SampleConcept SampleType>
float equalizer<SampleType>::get_band_gain_db(std::size_t band) const {
  if (band >= EQ_NUM_BANDS) {
    return 0.0f;
  }
  return band_gains_db_[band].load(std::memory_order_relaxed);
}

// ---------------------------------------------------------------------------
// Explicit instantiations
// ---------------------------------------------------------------------------
template class equalizer<float>;
template class equalizer<q15_t>;

}  // namespace dsp
