/**
 * @file volume.cpp
 * @brief Implementation of the volume gain stage specialisations.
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

#include "dsp/volume.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dsp {

// ===========================================================================
// volume<float>
//
// Note: these are members of a FULL class template specialisation, so they
// are defined like any ordinary class member — no 'template <>' prefix, and
// no explicit instantiation is needed at the bottom of this file.
// ===========================================================================

volume<float>::volume() : linear_gain_(1.0f), enabled_(true) {}

void volume<float>::on_prepare([[maybe_unused]] std::size_t sample_rate,
                               [[maybe_unused]] std::size_t max_block_size) {
  reset();
}

void volume<float>::process(std::span<const float> in, std::span<float> out) {
  if (!enabled_.load(std::memory_order_relaxed)) {
    std::memcpy(out.data(), in.data(), in.size_bytes());
    return;
  }
  const float g = linear_gain_.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < in.size(); ++i) {
    out[i] = g * in[i];
  }
}

void volume<float>::reset() {
  linear_gain_.store(1.0f, std::memory_order_relaxed);
}

void volume<float>::set_gain_db(float db) {
  const float clamped = std::clamp(db, VOLUME_MIN_DB, VOLUME_MAX_DB);
  // The transcendental call happens here, in the GUI thread, so that
  // process() performs nothing but multiplications.
  linear_gain_.store(std::pow(10.0f, clamped / 20.0f),
                     std::memory_order_relaxed);
}

// ===========================================================================
// volume<q15_t>
// ===========================================================================

volume<q15_t>::volume()
    : gain_(fixed_point::to_gain_q12(1.0f)), enabled_(true) {}

void volume<q15_t>::on_prepare([[maybe_unused]] std::size_t sample_rate,
                               [[maybe_unused]] std::size_t max_block_size) {
  reset();
}

void volume<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  if (!enabled_.load(std::memory_order_relaxed)) {
    std::memcpy(out.data(), in.data(), in.size_bytes());
    return;
  }
  const gain_q12_t g = gain_.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < in.size(); ++i) {
    // Saturating Q1.15 x Q4.12 -> Q1.15.  Samples driven past full scale
    // by a gain above unity are clipped HERE, at this stage boundary.
    out[i] = fixed_point::apply_gain_q15(in[i], g);
  }
}

void volume<q15_t>::reset() {
  // Unity gain: 1.0 is exactly representable in Q4.12 (4096).
  gain_.store(fixed_point::to_gain_q12(1.0f), std::memory_order_relaxed);
}

void volume<q15_t>::set_gain_db(float db) {
  // Same clamp range as volume<float>.  Q4.12 reaches +8.0, so the whole
  // range up to VOLUME_MAX_DB (+12 dB = 3.98) is representable.
  const float clamped = std::clamp(db, VOLUME_MIN_DB, VOLUME_MAX_DB);
  const float linear = std::pow(10.0f, clamped / 20.0f);
  gain_.store(fixed_point::to_gain_q12(linear), std::memory_order_relaxed);
}

}  // namespace dsp
