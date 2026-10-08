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
/**
 * @brief Calcula la suma de diferencias al cuadrado entre dos secuencias.
 * @details Convierte las muestras float a double y procesa grupos de ocho con
 * AVX2, usando dos acumuladores vectoriales. Reduce sus componentes a una suma
 * escalar y procesa individualmente las muestras restantes. Esta suma mide la
 * semejanza entre una ventana y su copia desplazada para el cálculo de YIN.
 * @param[in] first Inicio de la primera secuencia de muestras.
 * @param[in] second Inicio de la segunda secuencia de muestras.
 * @param[in] count Cantidad de pares de muestras que se comparan.
 * @return Suma de (first[j] - second[j]) al cuadrado para los pares indicados.
 * @pre Ambos punteros permiten leer al menos count muestras; pueden solaparse
 *     y no requieren alineación especial.
 * @pre El procesador de ejecución soporta AVX2; no hay selección alternativa
 *     de implementación en esta función.
 */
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

/**
 * @brief Construye el detector con el análisis vacío y sin tono detectado.
 * @details Llama a reset() para inicializar contadores, buffers existentes y
 * la frecuencia publicada. La reserva de las ventanas se realiza posteriormente
 * al preparar el procesador mediante on_prepare().
 * @tparam SampleType Tipo de muestra admitido por SampleConcept.
 */
template <SampleConcept SampleType>
pitch_detector<SampleType>::pitch_detector() {
  reset();
}

/**
 * @brief Dimensiona las ventanas y los límites de análisis para la tasa de audio.
 * @details Convierte PITCH_MIN_HZ y PITCH_MAX_HZ en límites de período con
 * margen de una muestra y calcula la longitud de la media móvil. Escala la
 * ventana de referencia según sample_rate y garantiza espacio para comparar
 * los retardos requeridos tras el suavizado. Fija el avance entre análisis
 * como un cuarto de la ventana, con mínimo de una muestra, reserva los buffers
 * y llama a reset() para descartar el análisis anterior.
 * @param[in] sample_rate Frecuencia de muestreo en Hz, mayor que cero.
 * @param[in] max_block_size Tamaño máximo del bloque, mayor que cero; se valida
 *     pero no interviene en el dimensionamiento de las ventanas.
 * @throws std::invalid_argument Si alguno de los dos parámetros es cero.
 * @note Puede reasignar memoria; corresponde a la preparación del procesador.
 */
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

/**
 * @brief Borra el historial de análisis y publica que no se ha detectado tono.
 * @details Reinicia los índices y contadores, llena de ceros las ventanas y
 * las diferencias sin normalizar, y de unos las diferencias normalizadas.
 * Publica PITCH_NOT_DETECTED con orden de memoria release. Conserva los tamaños
 * de los buffers, la geometría preparada y el estado de habilitación.
 */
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

/**
 * @brief Reinicia únicamente la posición de escritura y los contadores.
 * @details Sitúa la próxima escritura al inicio del historial y exige reunir
 * una ventana completa antes del siguiente análisis. No borra muestras,
 * redimensiona buffers ni modifica por sí sola la frecuencia publicada.
 */
template <SampleConcept SampleType>
void pitch_detector<SampleType>::reset_analysis_state() noexcept {
  write_position_ = 0;
  samples_collected_ = 0;
  samples_since_analysis_ = 0;
}

/**
 * @brief Inserta una muestra en el historial circular y señala cuándo analizar.
 * @details Avanza la posición de escritura con retorno al inicio del buffer.
 * Durante el llenado inicial habilita el análisis al completar la ventana;
 * después lo habilita cada hop_size_ muestras nuevas, reiniciando el contador
 * de avance. Las muestras más antiguas se sobrescriben al circular.
 * @param[in] sample Muestra de entrada que se incorpora al historial.
 * @return true al completar la primera ventana o el avance entre análisis;
 *     false mientras aún faltan muestras.
 * @pre history_ contiene almacenamiento preparado y hop_size_ es positivo.
 */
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

/**
 * @brief Copia el historial circular en orden cronológico para analizarlo.
 * @details La posición de la próxima escritura identifica la muestra más
 * antigua cuando el historial está lleno. Copia primero desde esa posición
 * hasta el final y luego el tramo inicial, dejando en analysis_window_ las
 * muestras desde la más antigua hasta la más reciente, sin alterar el historial.
 * @pre El historial está completamente lleno y analysis_window_ tiene el
 *     mismo tamaño que history_.
 */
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

/**
 * @brief Comprueba si la ventana tiene energía suficiente para buscar un tono.
 * @details Acumula los cuadrados de las muestras en double y calcula su media,
 * sin extraer la raíz cuadrada. Rechaza una ventana vacía, una media no finita
 * o un nivel inferior a MIN_SIGNAL_MEAN_SQUARE.
 * @return true si la potencia media es finita y alcanza el umbral; false
 *     en caso contrario. No comprueba por sí sola la periodicidad de la señal.
 */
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

/**
 * @brief Suaviza la ventana mediante una media móvil de longitud fija.
 * @details Calcula la suma del primer grupo de smoothing_size_ muestras y
 * la actualiza añadiendo la muestra entrante y restando la saliente. Guarda
 * cada promedio en smoothed_window_, usando únicamente grupos completos y
 * sin modificar analysis_window_. La salida tiene N - smoothing_size_ + 1
 * muestras para una entrada de N muestras.
 * @pre smoothing_size_ es positivo, cabe en la ventana de análisis y el
 *     buffer de salida tiene exactamente la longitud indicada.
 */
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

/**
 * @brief Calcula la función de diferencia de YIN sobre la ventana suavizada.
 * @details Para cada retardo tau desde 1 hasta max_period_ + 1 suma los
 * cuadrados de las diferencias entre muestras separadas por tau, mediante
 * squared_difference_avx2(). Todos los retardos comparan la misma cantidad
 * de pares: smoothed_window_.size() - (max_period_ + 1). Guarda las sumas en
 * difference_ y fija la diferencia de retardo cero en cero. El retardo extra
 * proporciona el vecino derecho para seleccionar y refinar el período máximo.
 * @pre Los buffers están dimensionados y la ventana suavizada contiene más
 *     de max_period_ + 1 muestras.
 * @pre El procesador de ejecución soporta AVX2.
 */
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

/**
 * @brief Normaliza las diferencias de YIN con su media acumulada.
 * @details Fija normalized_difference_[0] en uno. Para cada retardo tau
 * calcula difference_[tau] * tau dividido entre la suma de difference_[1]
 * a difference_[tau]. Los valores pequeños indican posibles períodos. Si la
 * suma acumulada no es positiva o no es finita, guarda uno para ese retardo.
 * Conserva las diferencias originales para el refinamiento posterior.
 * @pre difference_ no está vacío y ambos buffers de diferencias tienen
 *     el mismo tamaño.
 */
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

/**
 * @brief Busca el primer mínimo local aceptable de la diferencia normalizada.
 * @details Recorre los retardos de min_period_ a max_period_. Al encontrar
 * un valor inferior a YIN_THRESHOLD, recorre toda la región consecutiva bajo
 * ese umbral y conserva su menor valor. Acepta el candidato si no supera al
 * vecino izquierdo y es estrictamente menor que el derecho; de lo contrario
 * continúa con la siguiente región. Así prioriza el primer período aceptable
 * en lugar de buscar el mínimo global de todos los retardos.
 * @return Período entero en muestras, o cero si ninguna región cumple.
 * @pre min_period_ es al menos uno y existen los vecinos de todos los
 *     candidatos en normalized_difference_.
 */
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

/**
 * @brief Refina un período entero mediante interpolación parabólica.
 * @details Usa las diferencias sin normalizar del candidato y sus dos vecinos.
 * Calcula la curvatura left - 2 * center + right y el desplazamiento
 * 0.5 * (left - right) / curvature. Si la curvatura no es finita o positiva,
 * o el desplazamiento no es finito o supera una muestra en valor absoluto,
 * conserva el período entero para evitar un refinamiento inválido.
 * @param[in] period Retardo entero del mínimo seleccionado, en muestras.
 * @return Período refinado en muestras, o period convertido a double si
 *     la interpolación no resulta admisible.
 * @pre period es positivo y sus vecinos existen en difference_.
 */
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

/**
 * @brief Obtiene la frecuencia fundamental a partir del período seleccionado.
 * @details Busca un candidato con select_period(), lo refina con
 * refine_period() y divide la frecuencia de muestreo entre el período en
 * muestras. Rechaza la ausencia de candidato y los períodos o frecuencias
 * no finitos o no positivos. No modifica la frecuencia atómica publicada.
 * @return Frecuencia estimada en Hz, o PITCH_NOT_DETECTED si no hay una
 *     estimación válida.
 * @pre Las diferencias originales y normalizadas corresponden al análisis
 *     actual y la geometría del detector está preparada.
 */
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

/**
 * @brief Ejecuta el análisis de una ventana y publica su frecuencia estimada.
 * @details Comprueba primero el nivel de señal. Si no alcanza el umbral,
 * publica PITCH_NOT_DETECTED y termina. En caso contrario suaviza la ventana,
 * calcula las diferencias de YIN, las normaliza y estima la frecuencia.
 * Publica el resultado en pitch_hz_ con orden de memoria release, incluyendo
 * el valor de ausencia de tono cuando no existe un período aceptable.
 * @pre analysis_window_ contiene la ventana cronológica actual y todos los
 *     buffers y límites de análisis están preparados.
 */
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

/**
 * @brief Analiza un bloque float y conserva el audio de entrada en la salida.
 * @details Si está habilitado, incorpora cada muestra al historial y ejecuta
 * el análisis cuando se completa la ventana inicial o el avance previsto;
 * un bloque puede producir varios análisis o ninguno. Si está deshabilitado,
 * reinicia los contadores y publica PITCH_NOT_DETECTED, de modo que al
 * reactivarlo se deba reunir una ventana nueva. Finalmente copia el audio
 * con memmove cuando entrada y salida no comparten el mismo inicio.
 * @param[in] in Bloque de muestras de entrada.
 * @param[out] out Bloque que recibe el mismo audio; admite procesamiento
 *     sobre el propio buffer de entrada.
 * @pre Ambos spans tienen la misma longitud y, si el detector está habilitado,
 *     sus buffers ya fueron preparados.
 * @note No reserva memoria durante el procesamiento.
 */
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

/**
 * @brief Copia el bloque Q1.15 como implementación provisional del detector.
 * @details Usa memcpy para transferir el audio sin estimar la frecuencia
 * fundamental ni actualizar el estado de análisis. La detección en punto fijo
 * está pendiente de implementación.
 * @param[in] in Bloque de muestras Q1.15 de entrada.
 * @param[out] out Almacenamiento de destino para las muestras copiadas.
 * @pre out tiene capacidad para todas las muestras de in y las regiones
 *     copiadas no se solapan, conforme al contrato de memcpy.
 */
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
