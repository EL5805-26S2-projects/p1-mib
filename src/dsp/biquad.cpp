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

#include "dsp/biquad.h"

#include <array>
#include <cassert>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <cstdint>

#if defined(__i386__) || defined(__x86_64__)
#include <immintrin.h>
#endif

#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Look-ahead engine helpers (file-local, per SRP)
// ---------------------------------------------------------------------------

namespace {

// The accumulator has 30 fractional bits. Round once, then saturate.
// Halfway cases round toward positive infinity, as in mul_q15().
q15_t quantize_q30(std::int64_t accumulator) noexcept {
  const std::int64_t rounded = (accumulator + fixed_point::Q30_ROUND_BIAS) >> fixed_point::Q15_FRACTIONAL_BITS;

  return static_cast<q15_t>(std::clamp<std::int64_t>(rounded, fixed_point::Q15_MIN, fixed_point::Q15_MAX));
}

// Feedforward tap of the transfer function:
//   w[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
inline float fir_tap(float b0, float b1, float b2, float xn, float xp1,
                     float xp2) {
  return (b0 * xn) + (b1 * xp1) + (b2 * xp2);
}

// One second-order denominator step:
//   y[n] = w[n] - a1*y[n-1] - a2*y[n-2]
inline float iir_step(float w, float a1, float a2, float yp1, float yp2) {
  return w - (a1 * yp1) - (a2 * yp2);
}

// Closes the recursion for two CONSECUTIVE output samples in one step:
//   y[n]   = w[n]   - a1*y[n-1]          - a2*y[n-2]
//   y[n+1] = (w[n+1] - a1*w[n])          + alpha*y[n-1] + beta*y[n-2]
// y[n+1] depends only on two-step-old outputs, so it does not wait for
// y[n]: the pair halves the recursion depth of the sample-by-sample form.
//   alpha = a1^2 - a2,  beta = a1*a2
inline void iir_lookahead2(float w0, float w1, float a1, float a2, float alpha,
                           float beta, float yp1, float yp2, float& y0,
                           float& y1) {
  y0 = w0 - (a1 * yp1) - (a2 * yp2);
  y1 = (w1 - (a1 * w0)) + (alpha * yp1) + (beta * yp2);
}

constexpr std::size_t kSimdWidth = 8;  // __m256 holds eight floats

// Compile the AVX2/FMA kernel only for x86_64/i386; a scalar twin keeps
// the file buildable on other targets.  The function-scope target attribute
// confines the AVX2 requirement to this one kernel, leaving the rest of the
// program on baseline x86-64 instructions.
#if defined(__i386__) || defined(__x86_64__)
#define PDS_BIQUAD_AVX2_TARGET __attribute__((target("avx2,fma")))

PDS_BIQUAD_AVX2_TARGET
void fir_chunk_simd(const float* x, float b0, float b1, float b2, float prev2,
                    float prev1, float* w, float& next2, float& next1) {
  // One unaligned load serves all three FIR taps.  The delayed lanes are
  // reconstructed from that same vector plus the two carried-in samples,
  // so the input history is captured BEFORE the caller overwrites `x`
  // during in-place processing (out == in).
  const __m256 x0 = _mm256_loadu_ps(x);
  const __m256 vb0 = _mm256_set1_ps(b0);
  const __m256 vb1 = _mm256_set1_ps(b1);
  const __m256 vb2 = _mm256_set1_ps(b2);
  const __m256i kShift1 = _mm256_setr_epi32(7, 0, 1, 2, 3, 4, 5, 6);
  const __m256i kShift2 = _mm256_setr_epi32(6, 7, 0, 1, 2, 3, 4, 5);

  __m256 x1 = _mm256_permutevar8x32_ps(x0, kShift1);
  x1 = _mm256_blend_ps(
      x1, _mm256_setr_ps(prev1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
      0x01);
  __m256 x2 = _mm256_permutevar8x32_ps(x0, kShift2);
  x2 = _mm256_blend_ps(
      x2, _mm256_setr_ps(prev2, prev1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
      0x03);

  const __m256 wv = _mm256_fmadd_ps(
      vb0, x0, _mm256_fmadd_ps(vb1, x1, _mm256_mul_ps(vb2, x2)));
  _mm256_store_ps(w, wv);

  // Carry for the next chunk; read here, before any store to `x`.
  next2 = x[kSimdWidth - 2];
  next1 = x[kSimdWidth - 1];
}

#undef PDS_BIQUAD_AVX2_TARGET

#else

void fir_chunk_simd(const float* x, float b0, float b1, float b2, float prev2,
                    float prev1, float* w, float& next2, float& next1) {
  for (std::size_t i = 0; i < kSimdWidth; ++i) {
    const float xn = x[i];
    const float xp1 = (i == 0) ? prev1 : x[i - 1];
    const float xp2 = (i == 0) ? prev2 : (i == 1) ? prev1 : x[i - 2];
    w[i] = b0 * xn + b1 * xp1 + b2 * xp2;
  }
  next2 = x[kSimdWidth - 2];
  next1 = x[kSimdWidth - 1];
}

#endif

// SIMD feedforward stage: eight-wide FIR chunks over samples x[i..n).
// Each chunk is immediately consumed by two-sample look-ahead feedback,
// so the recursion depth stays constant regardless of block length.
// In-place safe: fir_chunk_simd captures the input history before any
// output slot is written.
void process_chunks(const float* x, float* y, std::size_t& i, std::size_t n,
                    float b0, float b1, float b2, float a1, float a2,
                    float alpha, float beta, float& xp2, float& xp1, float& yp2,
                    float& yp1) {
  alignas(kSimdWidth * sizeof(float)) std::array<float, kSimdWidth> wbuf;
  while (i + kSimdWidth <= n) {
    float next2;
    float next1;
    fir_chunk_simd(x + i, b0, b1, b2, xp2, xp1, wbuf.data(), next2, next1);
    for (std::size_t j = 0; j < kSimdWidth; j += 2) {
      float yy0;
      float yy1;
      iir_lookahead2(wbuf[j], wbuf[j + 1], a1, a2, alpha, beta, yp1, yp2, yy0,
                     yy1);
      y[i + j] = yy0;
      y[i + j + 1] = yy1;
      yp2 = yy0;
      yp1 = yy1;
    }
    xp2 = next2;
    xp1 = next1;
    i += kSimdWidth;
  }
}

// Scalar tail: pairs, then a possible final lone sample.  State shifts
// (xp2/xp1, yp2/yp1) are applied so a following block sees the correct
// two-sample history regardless of the tail length.
void process_tail(const float* x, float* y, std::size_t& i, std::size_t n,
                  float b0, float b1, float b2, float a1, float a2, float alpha,
                  float beta, float& xp2, float& xp1, float& yp2, float& yp1) {
  float y0;
  float y1;
  for (; i + 2 <= n; i += 2) {
    const float xi = x[i];
    const float xi1 = x[i + 1];
    iir_lookahead2(fir_tap(b0, b1, b2, xi, xp1, xp2),
                   fir_tap(b0, b1, b2, xi1, xi, xp1), a1, a2, alpha, beta, yp1,
                   yp2, y0, y1);
    xp2 = xi;
    xp1 = xi1;
    y[i] = y0;
    y[i + 1] = y1;
    yp2 = y0;
    yp1 = y1;
  }
  if (i < n) {
    const float xi = x[i];
    y[i] = iir_step(fir_tap(b0, b1, b2, xi, xp1, xp2), a1, a2, yp1, yp2);
    xp2 = xp1;
    xp1 = xi;
    yp2 = yp1;
    yp1 = y[i];
  }
}

// Processes one block with the hybrid engine.  Samples 0 and 1 are seeded
// from the persisted delay line; the rest run through process_chunks and
// process_tail.  `x` points at the block start; xp2/xp1 and yp2/yp1 are the
// filter history (x[-2..-1], y[-2..-1]) carried in/out by reference.
void process_block(const float* x, float* y, std::size_t n, float b0, float b1,
                   float b2, float a1, float a2, float alpha, float beta,
                   float& xp2, float& xp1, float& yp2, float& yp1) {
  if (n == 1) {
    const float x0 = x[0];
    y[0] = iir_step(fir_tap(b0, b1, b2, x0, xp1, xp2), a1, a2, yp1, yp2);
    yp2 = yp1;
    yp1 = y[0];
    xp2 = xp1;
    xp1 = x0;
    return;
  }

  // Seeded pair: reads x[0..1] and the persisted history before the first
  // write, keeping the input history intact for the chunk engine that
  // follows (in-place safe).
  const float w0 = fir_tap(b0, b1, b2, x[0], xp1, xp2);
  const float w1 = fir_tap(b0, b1, b2, x[1], x[0], xp1);
  const float x0 = x[0];
  const float x1 = x[1];
  float y0;
  float y1;
  iir_lookahead2(w0, w1, a1, a2, alpha, beta, yp1, yp2, y0, y1);
  xp2 = x0;
  xp1 = x1;
  y[0] = y0;
  y[1] = y1;
  yp2 = y0;
  yp1 = y1;

  std::size_t i = 2;
  process_chunks(x, y, i, n, b0, b1, b2, a1, a2, alpha, beta, xp2, xp1, yp2,
                 yp1);
  process_tail(x, y, i, n, b0, b1, b2, a1, a2, alpha, beta, xp2, xp1, yp2, yp1);
}

}  // namespace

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
  // Return every delay register to rest (0.0f), so the filter behaves as if
  // it had never seen a sample.  Coefficients (and the look-ahead constants
  // derived from them) are intentionally NOT touched: reset() clears only
  // the filter history, never the configured transfer function.
  delay_ = {};
  q15_delay_ = {};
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

  if constexpr (std::same_as<SampleType, float>) {
    // Precompute the two-step look-ahead constants exactly once per
    // coefficient update, so the real-time path never re-derives them.
    alpha_ = (a1 * a1) - a2;
    beta_ = a1 * a2;
  }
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

template <>
void biquad<float>::process(std::span<const float> in, std::span<float> out) {
  assert(in.size() == out.size());
  if (in.empty()) {
    return;
  }

  const float* const x = in.data();
  float* const y = out.data();

  // Coefficients are written from the control thread and never change
  // during processing, so they and the filter history are hoisted into
  // locals for the duration of the block.
  const float b0 = b0_;
  const float b1 = b1_;
  const float b2 = b2_;
  const float a1 = a1_;
  const float a2 = a2_;
  const float alpha = alpha_;
  const float beta = beta_;
  float xp2 = delay_.x2;
  float xp1 = delay_.x1;
  float yp2 = delay_.y2;
  float yp1 = delay_.y1;

  process_block(x, y, in.size(), b0, b1, b2, a1, a2, alpha, beta, xp2, xp1, yp2,
                yp1);

  // Persist the delay line for the next block.
  delay_.x2 = xp2;
  delay_.x1 = xp1;
  delay_.y2 = yp2;
  delay_.y1 = yp1;
}

// ---------------------------------------------------------------------------
// process() — q15_t specialisation
// ---------------------------------------------------------------------------
template <>
void biquad<q15_t>::process(std::span<const q15_t> in,
                            std::span<q15_t> out) {
  assert(in.size() == out.size());
  if (in.empty()) {
    return;
  }

  const std::int64_t b0 = b0_;
  const std::int64_t b1 = b1_;
  const std::int64_t b2 = b2_;
  const std::int64_t a1 = a1_;
  const std::int64_t a2 = a2_;
  auto history = q15_delay_;

  for (std::size_t i = 0; i < in.size(); ++i) {
    const q15_t input = in[i];
    const std::int64_t accumulator = b0 * input + b1 * history.x1 + b2 * history.x2 - a1 * history.y1 - a2 * history.y2;
    const q15_t output = quantize_q30(accumulator);

    history.x2 = history.x1;
    history.x1 = input;
    history.y2 = history.y1;
    history.y1 = output;
    out[i] = output;
  }

  q15_delay_ = history;
}

// ---------------------------------------------------------------------------
// Explicit instantiations — required for templates defined in .cpp files
// ---------------------------------------------------------------------------
template class biquad<float>;
template class biquad<q15_t>;

}  // namespace dsp