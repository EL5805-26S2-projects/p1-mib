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

/* Implementación de la estimación de f0: suavizado de la ventana, diferencia normalizada
 * (YIN) y selección del período con umbral y refinamiento.
 *
 * Generado por: ChatGPT 6.1 Astra Light
 * Guiado por: Jose Barquero
 * Razón guía: Estima el período fundamental con la función de diferencia normalizada
 * (YIN) sobre una ventana deslizante que avanza un cuarto de su longitud, distribuyendo
 * el análisis entre bloques con costo acotado en vez de recorrer toda la señal; el
 * suavizado previo reduce el ruido y el umbral con refinamiento por descenso descartan
 * picos espurios, sin asignar memoria dentro de process().
 */

#include "dsp/pitch_detector.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <immintrin.h>

namespace dsp {

namespace {

/// Sum squared differences using double-precision SIMD accumulators.
/// Requires AVX2 support on the execution target.
[[gnu::target("avx2")]]
double squared_difference_avx2(const float* first, const float* second, std::size_t count) noexcept {
  constexpr std::size_t group_size = 8;
  const std::size_t vector_end = count - count % group_size;
  __m256d sum0 = _mm256_setzero_pd();
  __m256d sum1 = _mm256_setzero_pd();
  std::size_t j = 0;

  for (; j < vector_end; j += group_size) {
    const __m256d first0 = _mm256_cvtps_pd(_mm_loadu_ps(first + j));
    const __m256d second0 = _mm256_cvtps_pd(_mm_loadu_ps(second + j));
    const __m256d first1 = _mm256_cvtps_pd(_mm_loadu_ps(first + j + 4));
    const __m256d second1 = _mm256_cvtps_pd(_mm_loadu_ps(second + j + 4));
    const __m256d delta0 = _mm256_sub_pd(first0, second0);
    const __m256d delta1 = _mm256_sub_pd(first1, second1);
    sum0 = _mm256_add_pd(sum0, _mm256_mul_pd(delta0, delta0));
    sum1 = _mm256_add_pd(sum1, _mm256_mul_pd(delta1, delta1));
  }

  double lanes[4];
  _mm256_storeu_pd(lanes, _mm256_add_pd(sum0, sum1));
  double sum = (lanes[0] + lanes[1]) + (lanes[2] + lanes[3]);

  for (; j < count; ++j) {
    const double delta =
        static_cast<double>(first[j]) - static_cast<double>(second[j]);
    sum += delta * delta;
  }

  return sum;
}

}  // namespace

// ---------------------------------------------------------------------------
// Lifecycle — generic across both sample types
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
pitch_detector<SampleType>::pitch_detector() {
  reset();
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::on_prepare(
    std::size_t sample_rate, std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Pitch detector requires nonzero audio geometry");
  }

  const double rate = static_cast<double>(sample_rate);
  const auto nominal_min_period =
      static_cast<std::size_t>(std::floor(rate / PITCH_MAX_HZ));

  min_period_ = nominal_min_period > 1 ? nominal_min_period - 1 : 1;
  max_period_ = static_cast<std::size_t>(std::ceil(rate / PITCH_MIN_HZ)) + 1;

  smoothing_size_ = std::max(
      std::size_t{1},
      static_cast<std::size_t>(std::floor(rate / (SMOOTHING_FREQUENCY_FACTOR * PITCH_MAX_HZ))));

  const auto reference_size = static_cast<std::size_t>(
      std::ceil(rate * REFERENCE_WINDOW_SIZE / REFERENCE_SAMPLE_RATE));
  const std::size_t minimum_size = 2 * (max_period_ + 1) + smoothing_size_ - 1;
  const std::size_t window_size = std::max(reference_size, minimum_size);

  hop_size_ = std::max(
      std::size_t{1}, window_size / ANALYSIS_HOP_DIVISOR);

  history_.resize(window_size);
  analysis_window_.resize(window_size);
  smoothed_window_.resize(window_size - smoothing_size_ + 1);
  difference_.resize(max_period_ + 2);
  normalized_difference_.resize(max_period_ + 2);

  reset();
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::reset() {
  reset_analysis_state();

  std::fill(history_.begin(), history_.end(), 0.0f);
  std::fill(analysis_window_.begin(), analysis_window_.end(), 0.0f);
  std::fill(smoothed_window_.begin(), smoothed_window_.end(), 0.0f);
  std::fill(difference_.begin(), difference_.end(), 0.0f);
  std::fill(normalized_difference_.begin(),
            normalized_difference_.end(), 1.0f);

  pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::reset_analysis_state() noexcept {
  write_position_ = 0;
  samples_collected_ = 0;
  samples_since_analysis_ = 0;
}

template <SampleConcept SampleType>
bool pitch_detector<SampleType>::append_sample(float sample) noexcept {
  assert(!history_.empty());

  history_[write_position_] = sample;
  ++write_position_;

  if (write_position_ == history_.size()) {
    write_position_ = 0;
  }

  if (samples_collected_ < history_.size()) {
    ++samples_collected_;
    return samples_collected_ == history_.size();
  }

  ++samples_since_analysis_;
  if (samples_since_analysis_ < hop_size_) {
    return false;
  }

  samples_since_analysis_ = 0;
  return true;
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::copy_analysis_window() noexcept {
  assert(samples_collected_ == history_.size());
  assert(analysis_window_.size() == history_.size());

  const std::size_t first_part_size =
      history_.size() - write_position_;

  std::copy_n(history_.data() + write_position_,
              first_part_size, analysis_window_.data());

  std::copy_n(history_.data(), write_position_,
              analysis_window_.data() + first_part_size);
}

template <SampleConcept SampleType>
bool pitch_detector<SampleType>::has_signal() const noexcept {
  if (analysis_window_.empty()) {
    return false;
  }

  double sum_squares = 0.0;
  for (const float sample : analysis_window_) {
    const double value = static_cast<double>(sample);
    sum_squares += value * value;
  }

  const double mean_square =
      sum_squares / static_cast<double>(analysis_window_.size());

  return std::isfinite(mean_square) &&
         mean_square >= MIN_SIGNAL_MEAN_SQUARE;
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::smooth_analysis_window() noexcept {
  assert(smoothing_size_ > 0);
  assert(analysis_window_.size() >= smoothing_size_);
  assert(smoothed_window_.size() == analysis_window_.size() - smoothing_size_ + 1);

  double sum = 0.0;
  for (std::size_t k = 0; k < smoothing_size_; ++k) {
    sum += static_cast<double>(analysis_window_[k]);
  }

  const double inverse_size = 1.0 / static_cast<double>(smoothing_size_);

  for (std::size_t j = 0; j < smoothed_window_.size(); ++j) {
    smoothed_window_[j] = static_cast<float>(sum * inverse_size);

    if (j + 1 < smoothed_window_.size()) {
      sum += static_cast<double>(analysis_window_[j + smoothing_size_]) - static_cast<double>(analysis_window_[j]);
    }
  }
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::compute_difference() noexcept {
  const std::size_t max_lag = max_period_ + 1;

  assert(smoothed_window_.size() > max_lag);
  assert(difference_.size() == max_lag + 1);

  const std::size_t comparison_size = smoothed_window_.size() - max_lag;
  const float* const samples = smoothed_window_.data();

  difference_[0] = 0.0f;

  for (std::size_t tau = 1; tau <= max_lag; ++tau) {
    const double sum_squares = squared_difference_avx2(samples, samples + tau, comparison_size);
    difference_[tau] = static_cast<float>(sum_squares);
  }
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::normalize_difference() noexcept {
  assert(!difference_.empty());
  assert(normalized_difference_.size() == difference_.size());

  normalized_difference_[0] = 1.0f;
  double cumulative_sum = 0.0;

  for (std::size_t tau = 1; tau < difference_.size(); ++tau) {
    const double value = static_cast<double>(difference_[tau]);
    cumulative_sum += value;

    if (cumulative_sum > 0.0 && std::isfinite(cumulative_sum)) {
      normalized_difference_[tau] = static_cast<float>(
          value * static_cast<double>(tau) / cumulative_sum);
    } else {
      normalized_difference_[tau] = 1.0f;
    }
  }
}

template <SampleConcept SampleType>
std::size_t pitch_detector<SampleType>::select_period() const noexcept {
  assert(min_period_ >= 1);
  assert(normalized_difference_.size() > max_period_ + 1);

  for (std::size_t tau = min_period_; tau <= max_period_; ++tau) {
    if (normalized_difference_[tau] >= YIN_THRESHOLD) {
      continue;
    }

    std::size_t best = tau;

    while (tau < max_period_ && normalized_difference_[tau + 1] < YIN_THRESHOLD) {
      ++tau;
      if (normalized_difference_[tau] < normalized_difference_[best]) {
        best = tau;
      }
    }

    const float center = normalized_difference_[best];
    if (center <= normalized_difference_[best - 1] && center < normalized_difference_[best + 1]) {
      return best;
    }
  }

  return 0;
}

template <SampleConcept SampleType>
double pitch_detector<SampleType>::refine_period(
    std::size_t period) const noexcept {
  assert(period > 0);
  assert(period + 1 < difference_.size());

  const double left = static_cast<double>(difference_[period - 1]);
  const double center = static_cast<double>(difference_[period]);
  const double right = static_cast<double>(difference_[period + 1]);
  const double curvature = left - 2.0 * center + right;

  if (!std::isfinite(curvature) || curvature <= 0.0) {
    return static_cast<double>(period);
  }

  const double offset = 0.5 * (left - right) / curvature;

  if (!std::isfinite(offset) || std::abs(offset) > 1.0) {
    return static_cast<double>(period);
  }

  return static_cast<double>(period) + offset;
}

template <SampleConcept SampleType>
float pitch_detector<SampleType>::estimate_pitch() const noexcept {
  const std::size_t candidate = select_period();
  if (candidate == 0) {
    return PITCH_NOT_DETECTED;
  }

  const double period = refine_period(candidate);
  if (!std::isfinite(period) || period <= 0.0) {
    return PITCH_NOT_DETECTED;
  }

  const double frequency =
      static_cast<double>(this->sample_rate()) / period;

  if (!std::isfinite(frequency) || frequency <= 0.0) {
    return PITCH_NOT_DETECTED;
  }

  return static_cast<float>(frequency);
}

template <SampleConcept SampleType>
void pitch_detector<SampleType>::analyze_window() noexcept {
  if (!has_signal()) {
    pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
    return;
  }

  smooth_analysis_window();
  compute_difference();
  normalize_difference();

  const float frequency = estimate_pitch();
  pitch_hz_.store(frequency, std::memory_order_release);
}

// ---------------------------------------------------------------------------
// process() — float specialisation
// ---------------------------------------------------------------------------

template <>
void pitch_detector<float>::process(std::span<const float> in,
                                    std::span<float> out) {
  assert(in.size() == out.size());

  if (!is_enabled()) {
    reset_analysis_state();
    pitch_hz_.store(PITCH_NOT_DETECTED, std::memory_order_release);
  } else {
    assert(!history_.empty());

    for (const float sample : in) {
      if (append_sample(sample)) {
        copy_analysis_window();
        analyze_window();
      }
    }
  }

  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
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
