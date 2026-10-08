/**
 * @file tone_synth.cpp
 * @brief Generación senoidal y mezcla para audio en float.
 *
 */

/* Generación senoidal por acumulación de fase con envoltura en 2π, rampa suavizada de
 * frecuencia y mezcla con la señal de entrada.
 *
 * Generado por: ChatGPT 6.1 Astra Light
 * Guiado por: Jose Barquero
 * Razón guía: La acumulación de fase con restas de 2π (en lugar de fmod) preserva la
 * continuidad de la onda, evitando discontinuidades y clicks al cambiar de frecuencia; la
 * rampa de transición suaviza los saltos de parámetro y process() opera solo sobre estado
 * preasignado, sin alojar memoria, para cumplir las restricciones de tiempo real.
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

  transition_samples_ = std::max(std::size_t{1}, static_cast<std::size_t>(std::ceil(TONE_SYNTH_TRANSITION_SECONDS * static_cast<double>(sample_rate))));

  reset();
}

void tone_synth<float>::reset() {
  phase_ = 0.0;
  frequency_ramp_.reset(0.0);
  mix_ramp_.reset(0.0);
  amplitude_ramp_.reset(0.0);
}

void tone_synth<float>::linear_ramp::reset(double value) noexcept {
  current = value;
  target = value;
  step = 0.0;
  remaining = 0;
}

void tone_synth<float>::linear_ramp::set_target(
    double value, std::size_t samples) noexcept {
  assert(samples > 0);

  if (value == target) {
    return;
  }

  target = value;
  remaining = samples;
  step = (target - current) / static_cast<double>(samples);
}

double tone_synth<float>::linear_ramp::next() noexcept {
  if (remaining > 0) {
    current += step;
    --remaining;

    if (remaining == 0) {
      current = target;
    }
  }

  return current;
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

bool tone_synth<float>::update_targets() {
  mix_ramp_.set_target(is_enabled() ? get_mix() : 0.0, transition_samples_);

  const double frequency = read_frequency();

  if (frequency == 0.0) {
    frequency_ramp_.reset(0.0);
    amplitude_ramp_.reset(0.0);
    return false;
  }

  if (frequency_ramp_.current == 0.0) {
    frequency_ramp_.reset(frequency);
  } else {
    frequency_ramp_.set_target(frequency, transition_samples_);
  }

  amplitude_ramp_.set_target(1.0, transition_samples_);
  return true;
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

  const bool has_pitch = update_targets();

  if (mix_ramp_.current == 0.0 && mix_ramp_.target == 0.0) {
    copy_audio(in, out);
    return;
  }

  for (std::size_t i = 0; i < in.size(); ++i) {
    const float mix = static_cast<float>(mix_ramp_.next());

    if (mix_ramp_.current == 0.0 && mix_ramp_.target == 0.0) {
      copy_audio(in.subspan(i), out.subspan(i));
      return;
    }

    float tone = 0.0f;

    if (has_pitch) {
      const double phase_step = radians_per_hz_ * frequency_ramp_.next();

      const float amplitude = static_cast<float>(amplitude_ramp_.next());

      tone = amplitude * next_sample(phase_step);
    }

    out[i] = mix == 0.0f ? in[i] : (1.0f - mix) * in[i] + mix * tone;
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