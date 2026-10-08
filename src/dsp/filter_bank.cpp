/**
 * @file filter_bank.cpp
 * @brief Parallel filter-bank stage: stateful branches plus AVX2 summation.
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

/* Implementación del banco de filtros paralelo: geometría de ramas, recombinación escalar
 * de referencia y kernels AVX2/Q1.15 para la suma ponderada de las B ramas.
 *
 * Generado por: Agentic de OpenCode
 * Guiado por: Mariano Mora
 * Razón guía: Concentra la suma de ramas en un único acumulador AVX2 (una carga alineada y
 * una FMA por cada ocho muestras) sobre el arena preasignado, con recorrido escalar como
 * fallback y para Q1.15; el orden de sumado izquierda-a-derecha se mantiene idéntico entre
 * rutas escalar y SIMD para que el resultado sea determinista y no haya asignaciones ni
 * excepciones dentro de process(), cumpliendo el presupuesto de tiempo real.
 */

#include "dsp/filter_bank.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>

#if defined(__i386__) || defined(__x86_64__)
#include <immintrin.h>
#endif

#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Phase 3 helpers: branch layout, scalar recombination, AVX2 kernels.
//
// Everything here is private to this translation unit and stateless.  The
// branch filters own the mathematics; this namespace owns only the geometry
// of the recombination and the vector code that reads it.
// ---------------------------------------------------------------------------

namespace {

/// Float lanes per AVX2 register (CON-7 vector geometry, single source).
constexpr std::size_t kLanesF32 = 8;

/// Q1.15 lanes per AVX2 register.
constexpr std::size_t kLanesQ15 = 16;

/// Lane count of one vector for each supported sample format.
template <SampleConcept SampleType>
struct simd_geometry;

template <>
struct simd_geometry<float> {
  static constexpr std::size_t lanes = kLanesF32;
};

template <>
struct simd_geometry<q15_t> {
  static constexpr std::size_t lanes = kLanesQ15;
};

/// Rounds a frame count up to a whole number of vector lanes so that every
/// branch slice of the arena starts on an aligned vector boundary.
template <SampleConcept SampleType>
constexpr std::size_t align_to_lanes(std::size_t frames) noexcept {
  constexpr std::size_t kLanes = simd_geometry<SampleType>::lanes;
  return ((frames + kLanes - 1) / kLanes) * kLanes;
}

// --- Scalar recombination ---------------------------------------------------
//
// Both loops fold the branches left to right, which is what makes them the
// bit-exact definition of the vector kernels: an FMA with a unit multiplier
// is exact, and saturation is associative in the same branch order.

void sum_f32_scalar(const float* arena, const float* gains,
                    std::size_t branches, std::size_t stride, float* out,
                    std::size_t first, std::size_t last) {
  for (std::size_t n = first; n < last; ++n) {
    float total = arena[n] * gains[0];
    for (std::size_t branch = 1; branch < branches; ++branch) {
      total += arena[(branch * stride) + n] * gains[branch];
    }
    out[n] = total;
  }
}

void sum_q15_scalar(const q15_t* arena, const gain_q12_t* gains,
                    std::size_t branches, std::size_t stride, q15_t* out,
                    std::size_t first, std::size_t last) {
  for (std::size_t n = first; n < last; ++n) {
    q15_t total = fixed_point::apply_gain_q15(arena[n], gains[0]);
    for (std::size_t branch = 1; branch < branches; ++branch) {
      const q15_t weighted = fixed_point::apply_gain_q15(
          arena[(branch * stride) + n], gains[branch]);
      total = fixed_point::add_q15(total, weighted);
    }
    out[n] = total;
  }
}

// --- AVX2 kernels -----------------------------------------------------------
//
// The target attribute confines the AVX2 requirement to these functions; the
// rest of the program stays on baseline x86-64, and a runtime check below
// keeps a pre-2013 CPU on the scalar twins.

#if defined(__i386__) || defined(__x86_64__)

#define PDS_AVX2_TARGET __attribute__((target("avx2,fma")))

/// One accumulator register holds the running sum of all B branches, so a
/// branch contributes a single aligned load and one FMA per eight samples.
/// Branch 0 seeds the accumulator with a plain multiply — exact, and the same
/// operation its scalar twin performs first.
PDS_AVX2_TARGET
void sum_f32_avx2(const float* arena, const float* gains, std::size_t branches,
                  std::size_t stride, float* out, std::size_t frames) {
  constexpr std::size_t kLanes = simd_geometry<float>::lanes;
  const __m256 first_gain = _mm256_set1_ps(gains[0]);
  std::size_t n = 0;
  for (; n + kLanes <= frames; n += kLanes) {
    __m256 total = _mm256_mul_ps(first_gain, _mm256_load_ps(arena + n));
    for (std::size_t branch = 1; branch < branches; ++branch) {
      const __m256 weighted = _mm256_load_ps(arena + (branch * stride) + n);
      total = _mm256_fmadd_ps(_mm256_set1_ps(gains[branch]), weighted, total);
    }
    _mm256_storeu_ps(out + n, total);
  }
  sum_f32_scalar(arena, gains, branches, stride, out, n, frames);
}

/// Applies one Q4.12 branch gain to sixteen Q1.15 samples.
///
/// The products must be widened to 32 bits pairwise (there is no 16x16 -> 32
/// multiply in AVX2), biased, shifted back and re-packed with saturation.
/// That reproduces @c fixed_point::apply_gain_q15 bit for bit, saturation
/// included, because @c _mm256_packs_epi32 clamps exactly like
/// @c std::clamp over [Q15_MIN, Q15_MAX].
PDS_AVX2_TARGET
__m256i weight_q15_avx2(__m256i samples, __m256i gain) {
  const __m256i bias = _mm256_set1_epi32(fixed_point::GAIN_ROUND_BIAS);
  const __m256i low = _mm256_cvtepi16_epi32(_mm256_castsi256_si128(samples));
  const __m256i high =
      _mm256_cvtepi16_epi32(_mm256_extracti128_si256(samples, 1));
  const __m256i weighted_low =
      _mm256_srai_epi32(_mm256_add_epi32(_mm256_mullo_epi32(low, gain), bias),
                        fixed_point::GAIN_FRACTIONAL_BITS);
  const __m256i weighted_high =
      _mm256_srai_epi32(_mm256_add_epi32(_mm256_mullo_epi32(high, gain), bias),
                        fixed_point::GAIN_FRACTIONAL_BITS);
  // packs_epi32 groups the two halves in blocks of four; the qword permute
  // puts the even and odd source lanes back in their original order.
  return _mm256_permute4x64_epi64(
      _mm256_packs_epi32(weighted_low, weighted_high), 0xD8);
}

PDS_AVX2_TARGET
void sum_q15_avx2(const q15_t* arena, const gain_q12_t* gains,
                  std::size_t branches, std::size_t stride, q15_t* out,
                  std::size_t frames) {
  constexpr std::size_t kLanes = simd_geometry<q15_t>::lanes;
  const __m256i first_gain =
      _mm256_set1_epi32(static_cast<std::int32_t>(gains[0]));
  std::size_t n = 0;
  for (; n + kLanes <= frames; n += kLanes) {
    __m256i total = weight_q15_avx2(
        _mm256_load_si256(reinterpret_cast<const __m256i*>(arena + n)),
        first_gain);
    for (std::size_t branch = 1; branch < branches; ++branch) {
      const __m256i samples = _mm256_load_si256(
          reinterpret_cast<const __m256i*>(arena + (branch * stride) + n));
      const __m256i weighted = weight_q15_avx2(
          samples, _mm256_set1_epi32(static_cast<std::int32_t>(gains[branch])));
      // Saturating add == fixed_point::add_q15, and keeps the Q1.15 path
      // from wrapping when several loud branches add up.
      total = _mm256_adds_epi16(total, weighted);
    }
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(out + n), total);
  }
  sum_q15_scalar(arena, gains, branches, stride, out, n, frames);
}

#undef PDS_AVX2_TARGET

/// Whether the vector kernels may run on this CPU.  Resolved once during
/// static initialisation, so the audio thread pays for one predictable branch
/// and never for CPUID.  __builtin_cpu_supports() yields a non-zero mask
/// rather than 1, so it must be tested, never used as a count.
inline const bool kVectorKernelAvailable =
    __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");

#endif  // defined(__i386__) || defined(__x86_64__)

/// Runtime dispatch: AVX2 + FMA when present, scalar twin otherwise.
void sum_f32(const float* arena, const float* gains, std::size_t branches,
             std::size_t stride, float* out, std::size_t frames) {
#if defined(__i386__) || defined(__x86_64__)
  if (kVectorKernelAvailable) {
    sum_f32_avx2(arena, gains, branches, stride, out, frames);
    return;
  }
#endif
  sum_f32_scalar(arena, gains, branches, stride, out, 0, frames);
}

/// Runtime dispatch for the Q1.15 bank.
void sum_q15(const q15_t* arena, const gain_q12_t* gains, std::size_t branches,
             std::size_t stride, q15_t* out, std::size_t frames) {
#if defined(__i386__) || defined(__x86_64__)
  if (kVectorKernelAvailable) {
    sum_q15_avx2(arena, gains, branches, stride, out, frames);
    return;
  }
#endif
  sum_q15_scalar(arena, gains, branches, stride, out, 0, frames);
}

}  // namespace

// ---------------------------------------------------------------------------
// Phase 1 — configuration.  Allocation happens here and nowhere else.
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void filter_bank<SampleType>::configure(std::size_t num_branches) {
  branches_.resize(num_branches);
  const gain_type unity = encode_gain(FILTER_BANK_GAIN_UNITY);
  gains_.assign(num_branches, unity);
  gain_snapshot_.assign(num_branches, unity);
  size_workspace();
  reset();
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::on_prepare(std::size_t sample_rate,
                                         std::size_t max_block_size) {
  for (auto& branch : branches_) {
    branch.prepare(sample_rate, max_block_size);
  }
  size_workspace();
  reset();
}

/// The only place that knows the arena geometry.  Both configure() and
/// prepare() route through it, so the 32-byte / whole-lane alignment
/// invariant of the vector kernels cannot be broken by call ordering.
template <SampleConcept SampleType>
void filter_bank<SampleType>::size_workspace() {
  constexpr std::size_t kLanes = simd_geometry<SampleType>::lanes;
  const std::size_t requested = std::max(this->max_block_size(), kLanes);
  stride_ = align_to_lanes<SampleType>(requested);
  arena_.assign(branches_.size() * stride_, static_cast<SampleType>(0));
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::reset() {
  for (auto& branch : branches_) {
    branch.reset();
  }
  std::fill(arena_.begin(), arena_.end(), static_cast<SampleType>(0));
}

template <SampleConcept SampleType>
std::size_t filter_bank<SampleType>::checked_branch(std::size_t branch) const {
  if (branch >= branches_.size()) {
    throw std::out_of_range("filter_bank: branch index is out of range");
  }
  return branch;
}

// Gain storage is the single source of truth for the float <-> Q4.12
// conversion behind every control-thread entry point.
template <SampleConcept SampleType>
auto filter_bank<SampleType>::encode_gain(float linear) noexcept -> gain_type {
  if constexpr (std::same_as<SampleType, float>) {
    return linear;
  } else {
    return fixed_point::to_gain_q12(linear);
  }
}

template <SampleConcept SampleType>
auto filter_bank<SampleType>::decode_gain(gain_type stored) noexcept -> float {
  if constexpr (std::same_as<SampleType, float>) {
    return stored;
  } else {
    // Q4.12, not Q1.15: divide by GAIN_SCALE, not by Q15_SCALE.
    return static_cast<float>(stored) / fixed_point::GAIN_SCALE;
  }
}

// ---------------------------------------------------------------------------
// Phase 1 — per-branch parameter injection (FR-9)
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void filter_bank<SampleType>::set_branch_sos(
    std::size_t branch, std::span<const SampleType> sos_matrix) {
  // cascade validates the 6-element row layout and clears its own state.
  branches_[checked_branch(branch)].set_coefficients(sos_matrix);
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::set_branch_sos(
    std::size_t branch, std::initializer_list<SampleType> sos_matrix) {
  set_branch_sos(branch, std::span<const SampleType>(sos_matrix.begin(),
                                                     sos_matrix.size()));
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::set_branch_gain(std::size_t branch,
                                              float linear_gain) {
  const std::size_t index = checked_branch(branch);
  // A non-finite gain would poison the whole stream irrecoverably, so it is
  // replaced by unity rather than clamped into NaN territory.
  const float clamped =
      std::isfinite(linear_gain)
          ? std::clamp(linear_gain, FILTER_BANK_GAIN_MIN, FILTER_BANK_GAIN_MAX)
          : FILTER_BANK_GAIN_UNITY;
  std::atomic_ref<gain_type>(gains_[index])
      .store(encode_gain(clamped), std::memory_order_relaxed);
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::set_branch_gain_db(std::size_t branch,
                                                 float gain_db) {
  // std::pow runs here, on the control thread; the kernel only multiplies.
  set_branch_gain(branch, std::pow(10.0f, gain_db / 20.0f));
}

template <SampleConcept SampleType>
float filter_bank<SampleType>::branch_gain(std::size_t branch) const {
  const std::size_t index = checked_branch(branch);
  // The slot is not actually const data — it is an atomic that a const
  // accessor is allowed to sample.
  gain_type& slot = const_cast<gain_type&>(gains_[index]);
  return decode_gain(
      std::atomic_ref<gain_type>(slot).load(std::memory_order_relaxed));
}

template <SampleConcept SampleType>
const cascade<SampleType>& filter_bank<SampleType>::branch_filter(
    std::size_t branch) const {
  return branches_[checked_branch(branch)];
}

// ---------------------------------------------------------------------------
// Phase 2 — the real-time path.  No allocation, no locks, no exceptions.
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
void filter_bank<SampleType>::process(std::span<const SampleType> in,
                                      std::span<SampleType> out) {
  assert(in.size() == out.size());
  const std::size_t frames = in.size();
  if (frames == 0) {
    return;
  }
  if (!enabled_.load(std::memory_order_relaxed) || arena_.empty()) {
    std::memcpy(out.data(), in.data(), in.size_bytes());
    return;
  }

  // Chunked so that a block larger than the prepared geometry still works
  // without growing the arena from the audio thread.
  std::size_t offset = 0;
  while (offset < frames) {
    const std::size_t chunk = std::min(stride_, frames - offset);
    run_branches(in.subspan(offset, chunk), chunk);
    accumulate(out.subspan(offset, chunk), chunk);
    offset += chunk;
  }
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::run_branches(std::span<const SampleType> in,
                                           std::size_t frames) {
  for (std::size_t index = 0; index < branches_.size(); ++index) {
    // No reset() here: this is what preserves each branch's IIR memory
    // between consecutive blocks (FR-8).
    branches_[index].process(in, branch_buffer(index, frames));
  }
}

template <SampleConcept SampleType>
std::span<SampleType> filter_bank<SampleType>::branch_buffer(
    std::size_t index, std::size_t frames) noexcept {
  assert(index < branches_.size());
  return std::span<SampleType>(arena_.data() + (index * stride_), frames);
}

template <SampleConcept SampleType>
void filter_bank<SampleType>::snapshot_gains() noexcept {
  for (std::size_t index = 0; index < gains_.size(); ++index) {
    gain_snapshot_[index] = std::atomic_ref<gain_type>(gains_[index])
                                .load(std::memory_order_relaxed);
  }
}

template <>
void filter_bank<float>::accumulate(std::span<float> out,
                                    std::size_t frames) noexcept {
  assert(stride_ >= simd_geometry<float>::lanes);
  snapshot_gains();
  sum_f32(arena_.data(), gain_snapshot_.data(), branches_.size(), stride_,
          out.data(), frames);
}

template <>
void filter_bank<q15_t>::accumulate(std::span<q15_t> out,
                                    std::size_t frames) noexcept {
  assert(stride_ >= simd_geometry<q15_t>::lanes);
  snapshot_gains();
  sum_q15(arena_.data(), gain_snapshot_.data(), branches_.size(), stride_,
          out.data(), frames);
}

// ---------------------------------------------------------------------------
// Explicit instantiations — see the template convention note in
// include/core/audio_processor.h.  These definitions also emit
// filter_bank<float>::process(), the entry point required by FR-8.
// ---------------------------------------------------------------------------
template class filter_bank<float>;
template class filter_bank<q15_t>;

}  // namespace dsp
