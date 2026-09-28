/**
 * @file biquad.cpp
 * @brief Biquad coefficient management and processing fallback stubs.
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

#pragma GCC target("avx2,fma")  // Habilita instrucciones AVX2 y FMA3 para este archivo
#include "dsp/biquad.h" //Archivo de cabecera 

#include <immintrin.h>  // Intrinsics AVX2 / FMA3

#include <cassert> 
#include <cmath>
#include <cstring>
#include <stdexcept>

#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Constructor / lifecycle
// ---------------------------------------------------------------------------

template <SampleConcept SampleType> 
biquad<SampleType>::biquad() { //Constructor de la clase. 
  reset(); //Llamada al método reset
}

template <SampleConcept SampleType> //Metodo que configura la frecuencia de muestreo de la instancia del filtro y reinicia los estados
void biquad<SampleType>::prepare(std::size_t sample_rate, 
                                 [[maybe_unused]] std::size_t max_block_size) { //Usar size_t para sample_rate hace que el sistema
                                  //sea más flexible respecto a usar un simple uint_x
  sample_rate_ = sample_rate;
  reset();
}

template <SampleConcept SampleType>
void biquad<SampleType>::reset() { //Método que reinicia los estados del filtro
  x1_ = static_cast<SampleType>(0); //***Preguntar por qué no solo = 0
  x2_ = static_cast<SampleType>(0);
  y1_ = static_cast<SampleType>(0);
  y2_ = static_cast<SampleType>(0);
}

// ---------------------------------------------------------------------------
// Coefficient loading
// ---------------------------------------------------------------------------

template <SampleConcept SampleType> //Método que asigna los coeficientes internos (atributos) de la instancia
void biquad<SampleType>::set_coefficients(SampleType b0, SampleType b1,
                                          SampleType b2, SampleType a1,
                                          SampleType a2) { //Coeficientes son de ese tipo de dato para mantener coherencia
                                                          //con el tipo de dato de las muestras, evitando castings
  b0_ = b0;
  b1_ = b1;
  b2_ = b2;
  a1_ = a1;
  a2_ = a2;
} //** Ojo con esto para q1.15: coeficientes deben sí o sí ser menores a 1 en magnitud

template <SampleConcept SampleType> //Asigna los coeficientes en caso de que se pasen como un arreglo empaquetado. 
void biquad<SampleType>::set_coefficients(std::span<const SampleType> coeffs) { // El uso de std::span<const SampleType> ayuda a no acceder a memoria no asignada y permite solo leer
  assert(coeffs.size() >= 6 &&
         "SOS row must have at least 6 elements: [b0, b1, b2, a0, a1, a2]"); //Verifica que el arreglo sea de al menos 6 elementos. No debería ser de maximo 6?

  if (coeffs.size() < 6) { 
    throw std::invalid_argument(
        "SOS row must contain at least 6 elements [b0, b1, b2, a0, a1, a2]");
  }

  if constexpr (std::same_as<SampleType, float>) {
    const float a0 = coeffs[3];
    assert(a0 != 0.0f && "Denominator coefficient a0 cannot be zero.");
    if (std::fabs(a0) < 1e-12f) {
      throw std::invalid_argument(
          "Denominator coefficient a0 cannot be zero in an SOS section.");
    }

    if (std::fabs(a0 - 1.0f) < 1e-6f) {
      set_coefficients(coeffs[0], coeffs[1], coeffs[2], coeffs[4], coeffs[5]);
      return;
    }

    const float inv_a0 = 1.0f / a0;
    set_coefficients(coeffs[0] * inv_a0, coeffs[1] * inv_a0, coeffs[2] * inv_a0,
                     coeffs[4] * inv_a0, coeffs[5] * inv_a0);
  } else {
    const q15_t a0_raw = coeffs[3];
    assert(a0_raw != 0 && "Denominator coefficient a0 cannot be zero.");
    if (a0_raw == 0) {
      throw std::invalid_argument(
          "Denominator coefficient a0 cannot be zero in a Q1.15 SOS section.");
    }

    if (std::abs(static_cast<int>(a0_raw) -
                 static_cast<int>(fixed_point::Q15_MAX)) <= 1) {
      set_coefficients(coeffs[0], coeffs[1], coeffs[2], coeffs[4], coeffs[5]);
      return;
    }

    const float a0_flt = fixed_point::to_float(a0_raw);
    const float inv_a0 = 1.0f / a0_flt;

    set_coefficients(
        fixed_point::to_q15(fixed_point::to_float(coeffs[0]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[1]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[2]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[4]) * inv_a0),
        fixed_point::to_q15(fixed_point::to_float(coeffs[5]) * inv_a0));
  }
}

template <SampleConcept SampleType> //Revisar despues esta tercera implementacion del metodo
void biquad<SampleType>::set_coefficients(
    std::initializer_list<SampleType> coeffs) {
  set_coefficients(std::span<const SampleType>(coeffs.begin(), coeffs.size())); //Revosar como funciona esta conversion 
}

// ---------------------------------------------------------------------------
// process() — float specialisation (AVX2 / FMA3 Accelerated)
// ---------------------------------------------------------------------------

template <>
void biquad<float>::process(std::span<const float> in, std::span<float> out) {
  assert(in.size() == out.size()); //Revisar después por qué se coloca la aserción aquí, en vez de al final

  // Copia local en registros de CPU para evitar re-lecturas en RAM
  float x1 = x1_;
  float x2 = x2_;
  float y1 = y1_;
  float y2 = y2_;

  //MEJORA: Ahora se cargan los coeficientes fuera del bucle, evitando cargarlos en cada muestra procesada.
  const __m128 v_b0 = _mm_set_ss(b0_);
  const __m128 v_b1 = _mm_set_ss(b1_);
  const __m128 v_b2 = _mm_set_ss(b2_);
  const __m128 v_ma1 = _mm_set_ss(-a1_);
  const __m128 v_ma2 = _mm_set_ss(-a2_);

  const std::size_t num_samples = in.size(); //Se guarda el numero de muestras en tipo de dato size_t

  for (std::size_t i = 0; i < num_samples; ++i) {
    const float x0 = in[i]; //in[i] corresponde a la muestra actual x0

    // Cargar operandos en registros SIMD de 128 bits.
    //Aquí debo revisar lo de [0,0,0, variable]. Al parecer no hay correspondencia directa entre __m128 y cada registro vectorial //Toma los coeficientes y muestras y los coloca en los registros vectoriales
    const __m128 v_x0 = _mm_set_ss(x0);
    const __m128 v_x1 = _mm_set_ss(x1);
    const __m128 v_x2 = _mm_set_ss(x2);
    const __m128 v_y1 = _mm_set_ss(y1);
    const __m128 v_y2 = _mm_set_ss(y2);

    // Acumulación en hardware mediante Fused Multiply-Add (FMA)
    // Calcula: (-a2 * y2) + (-a1 * y1) + (b2 * x2) + (b1 * x1) + (b0 * x0)
    __m128 acc = _mm_mul_ss(v_ma2, v_y2); //Multiplica
    acc = _mm_fmadd_ss(v_ma1, v_y1, acc); //MUltiplica y suma al acumulador. Aqui es dond esta la ventaja de AVX2
    acc = _mm_fmadd_ss(v_b2, v_x2, acc);
    acc = _mm_fmadd_ss(v_b1, v_x1, acc);
    acc = _mm_fmadd_ss(v_b0, v_x0, acc);

    out[i] = _mm_cvtss_f32(acc); //EXtrae el acumulador del registro y lo convierte a float. Corresponde a la muestra actual de salida y0

    // Actualización de estados locales del METODO
    x2 = x1;
    x1 = x0;
    y2 = y1;
    y1 = out[i];
  }

  // Se actualizan los estados (atributos) de la clase
  x1_ = x1;
  x2_ = x2;
  y1_ = y1;
  y2_ = y2;
}

// ---------------------------------------------------------------------------
// process() — q15_t specialisation (Pendiente)
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// process() — q15_t specialisation (Fixed-Point Direct Form I)
// ---------------------------------------------------------------------------

template <>
void biquad<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  assert(in.size() == out.size());

  // Copia inicial de los estados (atributos)
  q15_t x1 = x1_;
  q15_t x2 = x2_;
  q15_t y1 = y1_;
  q15_t y2 = y2_;

  const std::size_t num_samples = in.size(); //Se guarda el numero de muestras

  for (std::size_t i = 0; i < num_samples; ++i) { //Se recorre cada muestra de entrada
    const q15_t x0 = in[i]; //Es necesaria esta asignacion?

   
    std::int32_t acc = 0; //Se inicia en 0 acumulador entero
    acc += static_cast<std::int32_t>(b0_) * static_cast<std::int32_t>(x0);
    //Se toman los dos Q1.15 y se interpretan como de 32 bits (extendiendo el signo) para multiplicarlos. Esto evita que ocurra desbordamiento
    acc += static_cast<std::int32_t>(b1_) * static_cast<std::int32_t>(x1);
    acc += static_cast<std::int32_t>(b2_) * static_cast<std::int32_t>(x2);
    acc -= static_cast<std::int32_t>(a1_) * static_cast<std::int32_t>(y1);
    acc -= static_cast<std::int32_t>(a2_) * static_cast<std::int32_t>(y2);
    //El resultado está contenido en el acumulador es ENTERO de 32 bits; se puede interpretar como Q2.30. Hay que transformarlo de nuevo a Q1.15

    acc >>= 15; // desplazamiento de 15 bits preservando el signo (divide por 2e15). Se retorna al rango Q1.15 pero con 32 bits

    // Saturacion para quedarnos entre -1 y 0.999...
    if (acc > 32767) { //Maximo de entero con signo (16 bits)
      acc = 32767;
    } else if (acc < -32768) { //Minimo de entero con signo (16 bits)
      acc = -32768;
    }

    const auto y0 = static_cast<q15_t>(acc); //Se convierte a q15_t
    out[i] = y0;

    // Actualización de estados locales del METODO
    x2 = x1;
    x1 = x0;
    y2 = y1;
    y1 = y0;
  }

  // Se actualizan los estados (atributos) de la clase
  x1_ = x1;
  x2_ = x2;
  y1_ = y1;
  y2_ = y2;
}

// ---------------------------------------------------------------------------
// Explicit instantiations
// ---------------------------------------------------------------------------
template class biquad<float>;
template class biquad<q15_t>;

}  // namespace dsp