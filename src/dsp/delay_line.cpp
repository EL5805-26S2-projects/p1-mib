/**
 * @file delay_line.cpp
 * @brief Echo (IIR) and bounce (FIR) delay line.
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

// ---------------------------------------------------------------------------
// Design notes
//
// Storage
//   Two dsp::prealloc_ringbuffer instances (project infrastructure, reused
//   instead of a new circular buffer) hold past inputs and past outputs.
//   Both are sized in on_prepare() for DELAY_MAX_MS at the stream sample
//   rate; process() never allocates or frees memory.
//
// Processing
//   delay, alpha and mode are read once per block, so a whole block uses
//   a consistent set of parameters.  Each sample reads x[n - tau] and
//   y[n - tau], computes y[n] and then stores x[n] and y[n].  The input
//   sample is copied to a local before the output is written, so in-place
//   processing is safe.
//
//   float : echo   y = beta x + alpha y[n - tau],  beta = 1 - alpha
//           bounce y = x + alpha x[n - tau]
//   q15_t : both modes are evaluated as y = x + alpha d with
//           d = y[n - tau] - x (echo) or d = x[n - tau] (bounce).  This is
//           the echo equation rewritten without beta, which equals 1 when
//           alpha = 0 and is therefore not representable in Q1.15.  A
//           64-bit accumulator keeps every intermediate value exact before
//           the final rounding and saturation.
//
// Bypass
//   While disabled the stage is a passthrough and the histories are left
//   untouched (no work per sample).  On the first enabled block after a
//   bypass the audio thread clears the histories, in O(1), so no stale
//   echo is heard.  Only the audio thread touches the histories.
// ---------------------------------------------------------------------------

#include "dsp/delay_line.h"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "dsp/block_copy.h"

namespace dsp {

namespace {

constexpr double MS_PER_SECOND = 1000.0;

// Converts a delay in milliseconds to whole samples (nearest, >= 1).
auto delay_to_samples(float delay_ms, std::size_t sample_rate) -> std::size_t {
  const double samples = static_cast<double>(delay_ms) *
                         static_cast<double>(sample_rate) / MS_PER_SECOND;
  return std::max<std::size_t>(1,
                               static_cast<std::size_t>(std::llround(samples)));
}

// Per-block gains in the arithmetic of each sample type.
template <SampleConcept SampleType>
struct gains;

template <>
struct gains<float> {
  explicit gains(float feedback) : alpha(feedback), beta(1.0F - feedback) {}
  float alpha;
  float beta;  // unity DC gain in echo mode: beta / (1 - alpha) = 1
};

template <>
struct gains<q15_t> {
  explicit gains(float feedback) : alpha(fixed_point::to_q15(feedback)) {}
  std::int64_t alpha;
};

auto render(float input, float delayed_input, float delayed_output,
            delay_mode mode, const gains<float>& gain) -> float {
  if (mode == delay_mode::bounce_fir) {
    return input + (gain.alpha * delayed_input);
  }
  return (gain.beta * input) + (gain.alpha * delayed_output);
}

auto render(q15_t input, q15_t delayed_input, q15_t delayed_output,
            delay_mode mode, const gains<q15_t>& gain) -> q15_t {
  const std::int64_t current = input;
  const std::int64_t difference = (mode == delay_mode::bounce_fir)
                                      ? std::int64_t{delayed_input}
                                      : delayed_output - current;
  const std::int64_t accumulator =
      (current << fixed_point::Q15_FRACTIONAL_BITS) +
      (gain.alpha * difference) + fixed_point::Q30_ROUND_BIAS;
  return static_cast<q15_t>(
      std::clamp<std::int64_t>(accumulator >> fixed_point::Q15_FRACTIONAL_BITS,
                               fixed_point::Q15_MIN, fixed_point::Q15_MAX));
}

}  // namespace

// ---------------------------------------------------------------------------
// detail::delay_history
// ---------------------------------------------------------------------------

namespace detail {

template <SampleConcept SampleType>
void delay_history<SampleType>::allocate(std::size_t capacity) {
  inputs_.allocate(capacity, SampleType{});
  outputs_.allocate(capacity, SampleType{});
  valid_ = 0;
}

template <SampleConcept SampleType>
void delay_history<SampleType>::clear() noexcept {
  valid_ = 0;
}

template <SampleConcept SampleType>
auto delay_history<SampleType>::capacity() const noexcept -> std::size_t {
  return inputs_.capacity();
}

template <SampleConcept SampleType>
auto delay_history<SampleType>::delayed_input(std::size_t delay) const noexcept
    -> SampleType {
  return read(inputs_, delay);
}

template <SampleConcept SampleType>
auto delay_history<SampleType>::delayed_output(std::size_t delay) const noexcept
    -> SampleType {
  return read(outputs_, delay);
}

template <SampleConcept SampleType>
void delay_history<SampleType>::push(SampleType input,
                                     SampleType output) noexcept {
  if (capacity() == 0) {
    return;  // not allocated: back() would touch an empty vector
  }
  inputs_.push_back();
  inputs_.back() = input;
  outputs_.push_back();
  outputs_.back() = output;
  valid_ = std::min(valid_ + 1, capacity());
}

template <SampleConcept SampleType>
auto delay_history<SampleType>::read(
    const prealloc_ringbuffer<SampleType>& history,
    std::size_t delay) const noexcept -> SampleType {
  // Samples older than the last clear() (or never written) are silence.
  // valid_ <= history.size(), so the index below is always in range; the
  // newest sample sits at size() - 1, i.e. delay = 1.
  if (delay == 0 || delay > valid_) {
    return SampleType{};
  }
  return history[history.size() - delay];
}

template class delay_history<float>;
template class delay_history<q15_t>;

}  // namespace detail

// ---------------------------------------------------------------------------
// delay_line
// ---------------------------------------------------------------------------

template <SampleConcept SampleType>
delay_line<SampleType>::delay_line() = default;

template <SampleConcept SampleType>
void delay_line<SampleType>::on_prepare(
    std::size_t sample_rate, [[maybe_unused]] std::size_t max_block_size) {
  // The only allocation of the stage: room for the longest delay.
  history_.allocate(delay_to_samples(DELAY_MAX_MS, sample_rate));
  reset();
}

template <SampleConcept SampleType>
void delay_line<SampleType>::reset() {
  history_.clear();
}

template <SampleConcept SampleType>
void delay_line<SampleType>::set_delay_ms(float delay_ms) {
  const float clamped = std::clamp(delay_ms, DELAY_MIN_MS, DELAY_MAX_MS);
  delay_ms_.store(clamped, std::memory_order_relaxed);
}

template <SampleConcept SampleType>
void delay_line<SampleType>::set_alpha(float alpha) {
  const float clamped = std::clamp(alpha, DELAY_ALPHA_MIN, DELAY_ALPHA_MAX);
  alpha_.store(clamped, std::memory_order_relaxed);
}

template <SampleConcept SampleType>
void delay_line<SampleType>::process(std::span<const SampleType> in,
                                     std::span<SampleType> out) {
  assert(in.size() == out.size());
  // Never touch memory past the shorter span, even when NDEBUG removes the
  // assertion above.
  const std::size_t frames = std::min(in.size(), out.size());
  const auto source = in.first(frames);
  const auto target = out.first(frames);

  const bool active =
      enabled_.load(std::memory_order_relaxed) && history_.capacity() != 0;
  if (!active) {
    was_enabled_ = false;  // histories stay frozen while bypassed
    copy_block(source, target);
    return;
  }
  if (!was_enabled_) {
    history_.clear();  // forget audio from before the bypass
    was_enabled_ = true;
  }
  render_block(source, target);
}

template <SampleConcept SampleType>
void delay_line<SampleType>::render_block(std::span<const SampleType> source,
                                          std::span<SampleType> target) {
  const std::size_t delay =
      std::min(delay_to_samples(delay_ms_.load(std::memory_order_relaxed),
                                this->sample_rate()),
               history_.capacity());
  const delay_mode mode = mode_.load(std::memory_order_relaxed);
  const gains<SampleType> gain(alpha_.load(std::memory_order_relaxed));

  for (std::size_t index = 0; index < source.size(); ++index) {
    const SampleType input = source[index];
    const SampleType output =
        render(input, history_.delayed_input(delay),
               history_.delayed_output(delay), mode, gain);
    history_.push(input, output);
    target[index] = output;
  }
}

// ---------------------------------------------------------------------------
// Explicit instantiations
// ---------------------------------------------------------------------------
template class delay_line<float>;
template class delay_line<q15_t>;

}  // namespace dsp
