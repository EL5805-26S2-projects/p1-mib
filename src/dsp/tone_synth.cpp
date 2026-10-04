/**
 * @file tone_synth.cpp
 * @brief Base del sintetizador de tono.
 *
 */

#include "dsp/tone_synth.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace dsp {

namespace {

void validate_audio_geometry(std::size_t sample_rate, std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Tone synth requires nonzero audio geometry");
  }
}

}  // namespace

void tone_synth<float>::on_prepare(std::size_t sample_rate, std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
  reset();
}

void tone_synth<float>::reset() {
  // No oscillator state exists yet. Preserve the requested controls.
}

void tone_synth<float>::process(std::span<const float> in, std::span<float> out) {
  assert(in.size() == out.size());
  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
}

void tone_synth<float>::set_mix(float mix) noexcept {
  if (!std::isfinite(mix)) {
    return;
  }
  mix_.store(std::clamp(mix, TONE_SYNTH_MIN_MIX, TONE_SYNTH_MAX_MIX), std::memory_order_relaxed);
}

void tone_synth<q15_t>::on_prepare(std::size_t sample_rate,
                                  std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
  reset();
}

void tone_synth<q15_t>::reset() {
  // No fixed-point oscillator state exists yet.
}

void tone_synth<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  assert(in.size() == out.size());

  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
}

}  // namespace dsp