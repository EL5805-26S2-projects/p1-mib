/**
 * @file tone_synth.cpp
 * @brief Generación senoidal y mezcla para audio en float.
 *
 */

#include "dsp/tone_synth.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace dsp {

namespace {

constexpr double TWO_PI = 2.0 * std::numbers::pi_v<double>;

void validate_audio_geometry(std::size_t sample_rate, std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Tone synth requires nonzero audio geometry");
  }
}

template <SampleConcept SampleType>
void copy_audio(std::span<const SampleType> in, std::span<SampleType> out) {
  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
}

}  // namespace

tone_synth<float>::tone_synth(pitch_reader read_pitch) : read_pitch_(std::move(read_pitch)) {}

void tone_synth<float>::on_prepare(std::size_t sample_rate, std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
  radians_per_hz_ = TWO_PI / static_cast<double>(sample_rate);
  reset();
}

void tone_synth<float>::reset() {
  phase_ = 0.0;
}

double tone_synth<float>::read_frequency() const {
  if (!read_pitch_) {
    return 0.0;
  }

  const double frequency = static_cast<double>(read_pitch_());
  const double nyquist = 0.5 * static_cast<double>(sample_rate());

  if (!std::isfinite(frequency) || frequency <= 0.0 || frequency >= nyquist) {
    return 0.0;
  }

  return frequency;
}

float tone_synth<float>::next_sample(double phase_step) noexcept {
  const float sample = static_cast<float>(static_cast<double>(TONE_SYNTH_AMPLITUDE) * std::sin(phase_));

  phase_ += phase_step;

  if (phase_ >= TWO_PI) {
    phase_ -= TWO_PI;
  }

  return sample;
}

void tone_synth<float>::process(std::span<const float> in, std::span<float> out) {
  assert(in.size() == out.size());
  assert(sample_rate() > 0);

  if (in.empty()) {
    return;
  }

  if (!is_enabled()) {
    copy_audio(in, out);
    return;
  }

  const double frequency = read_frequency();
  const double phase_step = radians_per_hz_ * frequency;
  const float mix = get_mix();
  const float dry_gain = 1.0f - mix;

  for (std::size_t i = 0; i < in.size(); ++i) {
    const float tone = frequency > 0.0 ? next_sample(phase_step) : 0.0f;

    out[i] = mix == 0.0f ? in[i] : dry_gain * in[i] + mix * tone;
  }
}

void tone_synth<float>::set_mix(float mix) noexcept {
  if (!std::isfinite(mix)) {
    return;
  }

  mix_.store(std::clamp(mix, TONE_SYNTH_MIN_MIX, TONE_SYNTH_MAX_MIX), std::memory_order_relaxed);
}

void tone_synth<q15_t>::on_prepare(std::size_t sample_rate, std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
  reset();
}

void tone_synth<q15_t>::reset() {
  // No fixed-point oscillator state exists yet.
}

void tone_synth<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  assert(in.size() == out.size());
  copy_audio(in, out);
}

}  // namespace dsp