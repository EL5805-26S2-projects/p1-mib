/**
 * @file cascade.cpp
 * @brief Cascade of biquad sections: SOS loading and block processing.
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

// ---------------------------------------------------------------------------
// Design notes
//
// Data structure
//   The cascade owns a fixed-capacity std::array of dsp::biquad instances
//   plus the count of active sections (num_stages_).  Keeping the sections
//   inside the object guarantees that no call ever allocates, so the class
//   is real-time safe by construction and trivially RAII-compliant.  The
//   price is an upper bound on the number of sections (MAX_STAGES).
//
// Processing order
//   Block-major: each section filters the whole block before the next one
//   starts.  Section 0 reads `in` and writes `out`; every later section
//   filters `out` in place (dsp::biquad reads each input sample before
//   writing the output sample, so aliasing is safe).  A sample-major order
//   would need a per-sample entry point that dsp::biquad does not expose.
//
// Coefficient reload
//   The new matrix is loaded into a staged copy of the sections and only
//   committed if every row is accepted, which gives the strong exception
//   guarantee.  If the number of sections is unchanged, each section keeps
//   its history so that live coefficient updates do not click; otherwise
//   all sections restart from rest.
// ---------------------------------------------------------------------------

#include "dsp/cascade.h"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <stdexcept>
#include <string>

namespace dsp {

namespace {

// Width of one SOS row: [b0, b1, b2, a0, a1, a2].
constexpr std::size_t SOS_ROW_SIZE = 6; //Se define constante con el npumero de coeficientes de cada filtro. Se conoce ya en tiempo de compilacion

//Funcion independiente a la clase. Existe solo dentro de este archivo cascade.cpp
// Rejects malformed matrices before any state is modified.
void validate_sos_shape(std::size_t coefficient_count, std::size_t capacity) {
  if (coefficient_count % SOS_ROW_SIZE != 0) { //En caso que el numero coeficientes no sea multiplo de 6...
    throw std::invalid_argument("Flat SOS matrix size must be a multiple of " +
                                std::to_string(SOS_ROW_SIZE) + ".");
  }
  if (coefficient_count / SOS_ROW_SIZE > capacity) { //En caso que se hayan introducido más coeficientes de los que se necesitan para n filtros...
    throw std::invalid_argument("SOS matrix exceeds the cascade capacity of " +
                                std::to_string(capacity) + " sections.");
  }
}

// Returns every given section to rest (zero state, coefficients kept).
template <SampleConcept SampleType>
void reset_sections(std::span<biquad<SampleType>> sections) {
  for (auto& section : sections) {
    section.reset(); //Aplica metodo reset a cada biquad dentro del arreglo 
  }
}

// Copies a non-empty block; tolerates source and target being the same
// buffer (memmove is defined for overlapping ranges, memcpy is not).
//Se usa cuando no hay filtros activos y se copia la entrada a la salida
template <SampleConcept SampleType>
void copy_block(std::span<const SampleType> source,
                std::span<SampleType> target) noexcept {
  if (source.data() != target.data()) {
    std::memmove(target.data(), source.data(), source.size_bytes());
  }
}

}  // namespace

template <SampleConcept SampleType>
void cascade<SampleType>::prepare(std::size_t sample_rate,
                                  std::size_t max_block_size) {
  sample_rate_ = sample_rate;
  // biquad::prepare() also resets the section state, so no extra reset().
  for (auto& section : sections_) {
    section.prepare(sample_rate, max_block_size); //Se ajusta cada etapa indiviual
  }
}

template <SampleConcept SampleType>
void cascade<SampleType>::reset() {
  reset_sections<SampleType>(sections_); 
}

template <SampleConcept SampleType>
void cascade<SampleType>::set_coefficients(
    std::span<const SampleType> sos_matrix) {
  validate_sos_shape(sos_matrix.size(), sections_.size()); //Se valida el vector de coeficientes
  const std::size_t stages = sos_matrix.size() / SOS_ROW_SIZE;  //Se extrae el numero de etapas activas

  // Staged load: if a biquad rejects its row (e.g. a0 == 0) the exception
  // propagates here and the live sections remain untouched.
  auto staged = sections_; //Copia el arreglo de biquads existente
  for (std::size_t row = 0; row < stages; ++row) {
    staged.at(row).set_coefficients(
        sos_matrix.subspan(row * SOS_ROW_SIZE, SOS_ROW_SIZE)); //Se asignan los coeficientes extrayendo un pedacito de todo el vector
  }
  if (stages != num_stages_) { //En caso que se quiera cambiar el numero de etapas, TODAS SE REINICIAN
    reset_sections<SampleType>(staged);
  }

  sections_ = staged; //Se actualizan los biquads con los nuevos coeficientes
  num_stages_ = stages; //Se actualiza el numero de etapas activas
}

template <SampleConcept SampleType>
void cascade<SampleType>::process(std::span<const SampleType> in,
                                  std::span<SampleType> out) { //Se pone el const para evitar modificar las muestras de la entrada
  assert(in.size() == out.size());
  // Never touch memory past the shorter span, even when NDEBUG removes the
  // assertion above.
  const std::size_t frames = std::min(in.size(), out.size()); //Asigna el número de muestras a procesar usando el buffer más pequeño entre entrada y salida
  //Ambos buffers pueden ser de distinta longitud
  if (frames == 0) { //Si no hay nada que procesar retorna
    return;
  }
  //Extraigo un mismo numero de muestras del buffer de entrada y salida (según lo definido antes)
  //Con el método first genero vistas de la entrada y salida
  const auto source = in.first(frames); 
  const auto target = out.first(frames);

  // Only the first num_stages_ sections take part in the chain.
  // Crea una view del arreglo de biquads existente, para solo considerar los que están activos.
  const auto sections =
      std::span<biquad<SampleType>>(sections_).first(num_stages_);
  if (sections.empty()) { //Si no hay filtros activos se copia el buffer de entrada en el de salida
    copy_block(source, target);
    return;
  }

  //A como se encuentra actualmente, cada buffer debe ser procesado al completo antes de ser pasado al siguiente biquad
  //Solo uno de los biquads queda acttivo procesando, mientras que el resto queda ocioso. Esto se puede mejorar
  sections.front().process(source, target); //Mete al primer biquad el buffer de entrada y escribe su resultado en el buffer de salida
  for (auto& section : sections.subspan(1)) { //sections.subspan(1) genera otra vista que no incluye el primer biquad
    section.process(target, target); //Toma la salida del anterior biquad y la usa como entrada. A su vez, guarda el resultado en el mismo target
  }
}

// ---------------------------------------------------------------------------
// Explicit instantiations
//
// SampleConcept admits exactly two types, so both are instantiated here once.
// Every translation unit that includes cascade.h links against these
// definitions instead of instantiating its own copy.
// ---------------------------------------------------------------------------
template class cascade<float>;
template class cascade<q15_t>;

}  // namespace dsp