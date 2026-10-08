/**
 * @file hum_filter.cpp
 * @brief Rechazo del zumbido de red (50/60 Hz) y sus primeros armonicos.
 * @version v1.0.0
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

/* Implementación del filtro de zumbido: secciones trampa de segundo orden, configuración
 * de armonicos y procesamiento en bloque para float y Q1.15.
 *
 * Generado por: Agentic de OpenCode
 * Guiado por: Mariano Mora
 * Razón guía: Cada notch se configura con su propia forma numérica de segundo orden
 * (evitando la forma directa de dsp::biquad por su sensibilidad de desbordamiento), las
 * secciones se recorren en cascada con costo fijo por muestra y la salida se mezcla con
 * la señal seca mediante rampa, de modo que process() es determinista, sin asignaciones ni
 * bloqueos, apto para el camino de audio en tiempo real.
 */

#include "dsp/hum_filter.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>

namespace dsp {

namespace {

constexpr double TWO_PI = 2.0 * std::numbers::pi_v<double>;

/// Rechaza geometrias de flujo imposibles antes de que lleguen al audio.
void validate_audio_geometry(std::size_t sample_rate,
                             std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Hum filter requires nonzero audio geometry");
  }
}

/// Copia in-place o entre buffers distintos sin solapar parcialmente.
void copy_audio(std::span<const float> in, std::span<float> out) {
  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// notch_section — la trampa de segundo orden
// ---------------------------------------------------------------------------

void hum_filter<float>::notch_section::configure(double frequency,
                                                 double sample_rate,
                                                 double bandwidth) noexcept {
  // w0 = 2*pi*f0/fs.  La trampa de RBJ tiene
  //   H(z) = (1 - 2cos(w0)z^-1 + z^-2) / (1 + a - 2cos(w0)z^-1 + (1-a)z^-2)
  // con a = sin(w0)/(2Q) y Q = f0/BW.
  const double omega = TWO_PI * frequency / sample_rate;
  const double sin_omega = std::sin(omega);
  const double alpha = sin_omega / (2.0 * (frequency / bandwidth));
  const double a0 = 1.0 + alpha;

  // g = 2 - 2cos(w0) = 4sin^2(w0/2).  El numerador reordenado es
  //   x - x1 - (x1 - x2) + g*x1 = x + x2 + (g - 2)*x1
  // y (g - 2) = -2cos(w0), de modo que la seccion es exactamente el filtro
  // trampa con el denominador normalizado por a0.  Ver la nota numerica de
  // hum_filter: esta reordenacion es lo que aleja el nulo del suelo de -34 dB
  // que impone la forma directa en punto flotante.
  const double half_sine = std::sin(0.5 * omega);

  norm = static_cast<float>(1.0 / a0);
  curvature = static_cast<float>(4.0 * half_sine * half_sine);
  a1 = static_cast<float>(-2.0 * std::cos(omega) / a0);
  a2 = static_cast<float>((1.0 - alpha) / a0);

  reset();
}

void hum_filter<float>::notch_section::reset() noexcept {
  x1 = 0.0f;
  x2 = 0.0f;
  y1 = 0.0f;
  y2 = 0.0f;
}

float hum_filter<float>::notch_section::process(float sample) noexcept {
  // Las dos restas son entre numeros muy proximos: Sterbenz las hace
  // exactas, de modo que el unico error de redondeo es el de la realimentacion.
  const float w = ((sample - x1) - (x1 - x2) + curvature * x1) * norm;
  const float y = w - a1 * y1 - a2 * y2;

  x2 = x1;
  x1 = sample;
  y2 = y1;
  y1 = y;

  return y;
}

// ---------------------------------------------------------------------------
// gain_ramp — la rampa de mezcla seca/filtrada
// ---------------------------------------------------------------------------

void hum_filter<float>::gain_ramp::reset(double value) noexcept {
  current = value;
  target = value;
  step = 0.0;
  remaining = 0;
}

void hum_filter<float>::gain_ramp::set_target(double value,
                                              std::size_t samples) noexcept {
  assert(samples > 0);

  if (value == target) {
    return;
  }

  target = value;
  remaining = samples;
  step = (target - current) / static_cast<double>(samples);
}

double hum_filter<float>::gain_ramp::next() noexcept {
  if (remaining > 0) {
    current += step;
    --remaining;

    if (remaining == 0) {
      current = target;
    }
  }

  return current;
}

// ---------------------------------------------------------------------------
// hum_filter<float>
// ---------------------------------------------------------------------------

void hum_filter<float>::on_prepare(std::size_t sample_rate,
                                   std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);

  transition_samples_ = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::ceil(HUM_FILTER_TRANSITION_SECONDS *
                                            static_cast<double>(sample_rate))));

  wet_gain_.reset(0.0);
  refresh_configuration();
}

void hum_filter<float>::reset() {
  for (auto& section : sections_) {
    section.reset();
  }

  wet_gain_.reset(0.0);
}

void hum_filter<float>::refresh_configuration() {
  const double rate = static_cast<double>(sample_rate());
  const double fundamental = static_cast<double>(get_target_frequency());
  const double bandwidth = static_cast<double>(get_bandwidth_hz());
  const double limit = HUM_FILTER_MAX_NOTCH_RATIO * 0.5 * rate;

  // Los armonicos crecen con k, asi que las trampas utilizables forman siempre
  // un prefijo: en cuanto k*fundamental >= limit, k y todos los mayores quedan
  // fuera y basta con abandonar el bucle.
  active_notches_ = 0;

  for (std::size_t k = 1; k <= HUM_FILTER_HARMONICS; ++k) {
    const double frequency = fundamental * static_cast<double>(k);

    if (frequency >= limit) {
      break;
    }

    sections_[active_notches_].configure(frequency, rate, bandwidth);
    ++active_notches_;
  }

  applied_rate_ = sample_rate();
  applied_revision_ = revision_.load(std::memory_order_relaxed);
}

void hum_filter<float>::filter_block(std::span<const float> in,
                                     std::span<float> out) {
  for (std::size_t i = 0; i < in.size(); ++i) {
    const float dry = in[i];
    float wet = dry;

    for (std::size_t k = 0; k < active_notches_; ++k) {
      wet = sections_[k].process(wet);
    }

    const double gain = wet_gain_.next();

    if (gain <= 0.0) {
      out[i] = dry;
    } else if (gain >= 1.0) {
      out[i] = wet;
    } else {
      out[i] = static_cast<float>(
          static_cast<double>(dry) +
          gain * (static_cast<double>(wet) - static_cast<double>(dry)));
    }
  }
}

void hum_filter<float>::process(std::span<const float> in,
                                std::span<float> out) {
  assert(in.size() == out.size());
  assert(sample_rate() > 0);

  if (in.empty()) {
    return;
  }

  if (revision_.load(std::memory_order_relaxed) != applied_revision_ ||
      sample_rate() != applied_rate_) {
    refresh_configuration();
  }

  wet_gain_.set_target(is_enabled() ? 1.0 : 0.0, transition_samples_);

  // Bypass estable: la etapa no gasta CPU en la cascada mientras la mezcla sea
  // exactamente 0, y la rampa de 20 ms cubre el transitorio al rearmarla.
  if (wet_gain_.current == 0.0 && wet_gain_.target == 0.0) {
    copy_audio(in, out);
    return;
  }

  filter_block(in, out);
}

void hum_filter<float>::set_target_frequency(float hz) {
  if (!std::isfinite(hz)) {
    return;
  }

  const float clamped = std::clamp(hz, HUM_FILTER_MIN_HZ, HUM_FILTER_MAX_HZ);

  if (clamped != target_hz_.load(std::memory_order_relaxed)) {
    target_hz_.store(clamped, std::memory_order_relaxed);
    revision_.fetch_add(1, std::memory_order_relaxed);
  }
}

void hum_filter<float>::set_bandwidth_hz(float hz) {
  if (!std::isfinite(hz)) {
    return;
  }

  const float clamped =
      std::clamp(hz, HUM_FILTER_MIN_BANDWIDTH_HZ, HUM_FILTER_MAX_BANDWIDTH_HZ);

  if (clamped != bandwidth_hz_.load(std::memory_order_relaxed)) {
    bandwidth_hz_.store(clamped, std::memory_order_relaxed);
    revision_.fetch_add(1, std::memory_order_relaxed);
  }
}

// ---------------------------------------------------------------------------
// hum_filter<q15_t> — passthrough explicito
// ---------------------------------------------------------------------------

void hum_filter<q15_t>::on_prepare(std::size_t sample_rate,
                                   std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
}

void hum_filter<q15_t>::reset() {
  // No hay estado de punto fijo que limpiar.
}

void hum_filter<q15_t>::process(std::span<const q15_t> in,
                                std::span<q15_t> out) {
  assert(in.size() == out.size());

  if (in.empty() || in.data() == out.data()) {
    return;
  }

  std::memmove(out.data(), in.data(), in.size_bytes());
}

}  // namespace dsp