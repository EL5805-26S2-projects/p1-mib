/**
 * @file biquad.cpp
 * @brief Biquad coefficient management and processing fallback stubs.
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

#include "dsp/biquad.h"

#include <cassert>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Constructor / lifecycle
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
biquad<SampleType>::biquad() {
  // Default coefficients implement an identity filter.
  reset();
}

template <SampleConcept SampleType>
void biquad<SampleType>::prepare(std::size_t sample_rate,
                                 [[maybe_unused]] std::size_t max_block_size) {
  sample_rate_ = sample_rate;
  reset();
}

template <SampleConcept SampleType>
void biquad<SampleType>::reset() {
  // Return the TDFII delay line to rest (zero).
  //
  // After a reset the filter behaves as if it had never seen a sample:
  // the same input block fed before and after a reset produces identical
  // output (see tests/test_infrastructure.cpp, ResetClearsDelayState).
  //
  // Coefficients are intentionally NOT touched here: reset() only clears
  // the filter history, never the configured transfer function.
  z1_ = 0.0f;
  z2_ = 0.0f;
}

// ---------------------------------------------------------------------------
// Coefficient loading
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void biquad<SampleType>::set_coefficients(SampleType b0, SampleType b1,
                                          SampleType b2, SampleType a1,
                                          SampleType a2) {
  b0_ = b0;
  b1_ = b1;
  b2_ = b2;
  a1_ = a1;
  a2_ = a2;
}

template <SampleConcept SampleType>
void biquad<SampleType>::set_coefficients(std::span<const SampleType> coeffs) {
  assert(coeffs.size() >= 6 &&
         "SOS row must have at least 6 elements: "
         "[b0, b1, b2, a0, a1, a2]");

  if (coeffs.size() < 6) {
    throw std::invalid_argument(
        "SOS row must contain at least 6 elements [b0, b1, b2, a0, a1, a2]");
  }

  if constexpr (std::same_as<SampleType, float>) {
    const float a0 = coeffs[3];
    assert(a0 != 0.0f && "Denominator coefficient a0 cannot be zero.");
    if (std::fabs(a0) < 1e-12f) {
      throw std::invalid_argument(
          "Denominator coefficient a0 cannot be zero in an SOS section.");
    }

    // Direct assignment if already monic within single-precision tolerance.
    if (std::fabs(a0 - 1.0f) < 1e-6f) {
      set_coefficients(coeffs[0], coeffs[1], coeffs[2], coeffs[4], coeffs[5]);
      return;
    }

    // Normalize entire transfer function to enforce monic denominator (a0 = 1).
    const float inv_a0 = 1.0f / a0;
    set_coefficients(coeffs[0] * inv_a0, coeffs[1] * inv_a0, coeffs[2] * inv_a0,
                     coeffs[4] * inv_a0, coeffs[5] * inv_a0);
  } else {
    const q15_t a0_raw = coeffs[3];
    assert(a0_raw != 0 && "Denominator coefficient a0 cannot be zero.");
    if (a0_raw == 0) {
      throw std::invalid_argument(
          "Denominator coefficient a0 cannot be zero in a Q1.15 SOS section.");
    }

    // Direct assignment if normalized to maximum representable Q1.15 unity.
    if (std::abs(static_cast<int>(a0_raw) -
                 static_cast<int>(fixed_point::Q15_MAX)) <= 1) {
      set_coefficients(coeffs[0], coeffs[1], coeffs[2], coeffs[4], coeffs[5]);
      return;
    }

    // Normalize via floating-point intermediate to avoid integer truncation.
    const float a0_flt = fixed_point::to_float(a0_raw);
    const float inv_a0 = 1.0f / a0_flt;

    set_coefficients(
        fixed_point::to_q15(fixed_point::to_float(coeffs[0]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[1]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[2]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[4]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[5]) * inv_a0));
  }
}

template <SampleConcept SampleType>
void biquad<SampleType>::set_coefficients(
    std::initializer_list<SampleType> coeffs) {
  set_coefficients(std::span<const SampleType>(coeffs.begin(), coeffs.size()));
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

/**
 * Filters one block in real time using Transposed Direct Form II (TDFII).
 *
 * Transfer function implemented (a0 is normalised to 1 and not stored):
 *
 * @verbatim
 *          b0 + b1*z^-1 + b2*z^-2
 *  H(z) = -------------------------
 *          1  + a1*z^-1 + a2*z^-2
 * @endverbatim
 *
 * Difference equation (a1, a2 enter with their stored sign):
 *
 * @verbatim
 *  y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
 *               - a1*y[n-1] - a2*y[n-2]
 * @endverbatim
 *
 * TDFII rearranges that recurrence to need only TWO state variables,
 * which is the minimum for a second-order section and keeps the inner
 * loop fast:
 *
 * @verbatim
 *  y   = b0*x + z1
 *  z1  = b1*x - a1*y + z2
 *  z2  = b2*x - a2*y
 * @endverbatim
 *
 * Real-time safety: the loop performs pure scalar arithmetic only.  No
 * heap allocation, no locks, no I/O, no calls that could block.  The two
 * state variables live in the object (z1_, z2_) and are read in and
 * written back once per call, so state is preserved across blocks and a
 * long signal partitioned into blocks gives the same result as a single
 * block.
 *
 * The recurrence reads each input sample exactly once and overwrites it
 * only after it has been consumed, so in-place processing (out.data() ==
 * in.data()) is safe.
 */
template <>
void biquad<float>::process(std::span<const float> in, std::span<float> out) {
  assert(in.size() == out.size());
  const std::size_t n = in.size();

  // Coefficients are set from the control thread and do not change during
  // processing, so load them ONCE into locals.  The compiler can keep them
  // in registers for the whole loop instead of re-loading the member
  // variables on every sample (5 fewer loads per sample).
  const float b0 = b0_;
  const float b1 = b1_;
  const float b2 = b2_;
  const float a1 = a1_;
  const float a2 = a2_;

  // Work on local copies of the delay-line state so the whole recursion
  // stays in registers.  They are written back at the end of the block.
  float z1 = z1_;
  float z2 = z2_;

  const float* const x = in.data();
  float* const       y = out.data();

  for (std::size_t i = 0; i < n; ++i) {
    const float xi  = x[i];             // current input sample
    const float acc = b0 * xi + z1;     // output sample y[n]
    y[i] = acc;
    z1 = b1 * xi - a1 * acc + z2;       // advance first-order delay
    z2 = b2 * xi - a2 * acc;            // advance second-order delay
  }

  // Persist the state for the next block.
  z1_ = z1;
  z2_ = z2;
}

// ---------------------------------------------------------------------------
// process() — q15_t specialisation
// ---------------------------------------------------------------------------

template <>
void biquad<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  assert(in.size() == out.size());

  // Passthrough fallback until difference equations are implemented.
  std::memcpy(out.data(), in.data(), in.size_bytes());
}

// ---------------------------------------------------------------------------
// Explicit instantiations — required for templates defined in .cpp files
// ---------------------------------------------------------------------------
template class biquad<float>;
template class biquad<q15_t>;

}  // namespace dsp