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

#ifndef BIQUAD_H
#define BIQUAD_H

#include <initializer_list>
#include <span>
#include <vector>

#include "core/audio_types.h"

namespace dsp {

template <SampleConcept SampleType>
class biquad {
 public:
  biquad();
  ~biquad() = default;

  void prepare(std::size_t sample_rate, std::size_t max_block_size);
  void process(std::span<const SampleType> in, std::span<SampleType> out);
  void reset();

  void set_coefficients(SampleType b0, SampleType b1, SampleType b2,
                        SampleType a1, SampleType a2);
  void set_coefficients(std::span<const SampleType> coeffs);
  void set_coefficients(std::initializer_list<SampleType> coeffs);

 private:
  // Numerator (feed-forward) coefficients
  SampleType b0_{static_cast<SampleType>(1)};
  SampleType b1_{static_cast<SampleType>(0)};
  SampleType b2_{static_cast<SampleType>(0)};

  // Denominator (feedback) coefficients
  SampleType a1_{static_cast<SampleType>(0)};
  SampleType a2_{static_cast<SampleType>(0)};

  std::size_t sample_rate_{48000};

  // State delay registers for Direct Form I (DF1)
  SampleType x1_{static_cast<SampleType>(0)};  // x[n-1]
  SampleType x2_{static_cast<SampleType>(0)};  // x[n-2]
  SampleType y1_{static_cast<SampleType>(0)};  // y[n-1]
  SampleType y2_{static_cast<SampleType>(0)};  // y[n-2]
};

}  // namespace dsp

#endif  // BIQUAD_H