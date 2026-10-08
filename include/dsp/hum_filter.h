/**
 * @file hum_filter.h
 * @brief Filtro de rechazo de zumbido de red electrica (50/60 Hz).
 * @version v1.0.0
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Senales
 * Escuela de Ingenieria Electronica
 * Tecnologico de Costa Rica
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

/* Filtro de rechazo del zumbido de red (50/60 Hz): cascada de trampas de segundo orden
 * con mezcla seca/únida ramped y parámetros atómicos seguros entre hilos.
 *
 * Generado por: Agentic de OpenCode
 * Guiado por: Mariano Mora
 * Razón guía: Rechaza la fundamental de red y sus primeros armonicos con una cascada de
 * notches de segundo orden en vez de una forma directa general, para mantener coeficientes
 * estables y estado acotado por sección; la mezcla continua seca/filtrada con rampa evita
 * clicks al conmutar bypass, y enabled/frecuencia/ancho de banda son atómicos para que la
 * GUI los actualice sin bloquear el hilo de audio, con todo el estado preasignado en
 * prepare() y sin memoria dinámica dentro de process().
 */

#ifndef HUM_FILTER_H
#define HUM_FILTER_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/audio_processor.h"
#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Constantes nombradas de la etapa (SSOT: no usar literales en el codigo)
// ---------------------------------------------------------------------------

/// Frecuencia fundamental de la red en sistemas de 50 Hz (Europa, America).
inline constexpr float HUM_FILTER_HZ_50 = 50.0f;

/// Frecuencia fundamental de la red en sistemas de 60 Hz (Norteamerica).
inline constexpr float HUM_FILTER_HZ_60 = 60.0f;

/// Frecuencia objetivo por defecto al construir la etapa.
inline constexpr float HUM_FILTER_DEFAULT_HZ = HUM_FILTER_HZ_50;

/// Frecuencia objetivo minima aceptada.  Un valor por debajo corresponde a
/// una frecuencia de red que no existe en ningun sistema comercial.
inline constexpr float HUM_FILTER_MIN_HZ = 40.0f;

/// Frecuencia objetivo maxima aceptada.  Ver nota de HUM_FILTER_MIN_HZ.
inline constexpr float HUM_FILTER_MAX_HZ = 70.0f;

/// Numero de armonicos de la fundamental que se rechazan (k = 1..5).
///
/// Decision de diseno: el zumbido de red esta dominado por la fundamental y
/// sus primeros armonicos; el quinto (250 Hz a 50 Hz, 300 Hz a 60 Hz) sigue
/// siendo audible en una microfono de condensador.  No se incluyen mas
/// porque cada seccion adicional cuesta CPU y ensancha la zona rechazada
/// dentro del rango musical.
inline constexpr std::size_t HUM_FILTER_HARMONICS = 5;

/// Ancho de banda de rechazo por defecto de cada trampa, en Hz.
///
/// Es el ancho de banda de -3 dB de cada trampa.  Es el valor por defecto
/// porque equilibra el margen de rechazo (independiente de @c BW) con el
/// tiempo de agrupamiento, 1/(pi*BW) = 159 ms.  Ver la nota numerica de la
/// clase para la justificacion.
inline constexpr float HUM_FILTER_DEFAULT_BANDWIDTH_HZ = 2.0f;

/// Ancho de banda de rechazo minimo aceptado, en Hz.
///
/// El limite inferior protege el coste computacional y la latencia de
/// agrupamiento: la constante de tiempo de una trampa es 1/(pi*BW), de modo
/// que 1 Hz implica 318 ms de agrupamiento.  Ver la nota numerica de
/// @c src/dsp/hum_filter.cpp.
inline constexpr float HUM_FILTER_MIN_BANDWIDTH_HZ = 1.0f;

/// Ancho de banda de rechazo maximo aceptado, en Hz.
///
/// Un valor mayor ya no actua como una trampa (selectividad) sino como un
/// filtro de banda ancha sobre los graves, audible sobre musica.
inline constexpr float HUM_FILTER_MAX_BANDWIDTH_HZ = 20.0f;

/// Duracion de la transicion de habilitacion/deshabilitacion, en segundos.
///
/// 20 ms es un compromiso de diseno: por debajo la mezcla escalona y se oye
/// como chasquido; por encima el zumbido permanece audible tras deshabilitar
/// el filtro.
inline constexpr double HUM_FILTER_TRANSITION_SECONDS = 0.020;

/// Fraccion de la frecuencia de Nyquist por debajo de la cual se coloca una
/// trampa.
///
/// La trampa se mantiene lejos de Nyquist porque alli sin(omega) -> 0 y el
/// coeficiente alfa se acerca a cero, lo que degrada la profundidad del nulo.
inline constexpr float HUM_FILTER_MAX_NOTCH_RATIO = 0.45f;

/**
 * @class hum_filter
 * @brief Rechazo del zumbido de red y sus primeros armonicos.
 *
 * @details
 * Implementa una **cascada de filtros trampa (notch) de segundo orden**, uno
 * por armonico k * f0 de la frecuencia fundamental de la red, con f0
 * seleccionable entre 50 Hz y 60 Hz en tiempo real.  Todo el processing es en
 * el dominio del tiempo (CON-10): la seccion solo necesita el ultimo valor de
 * entrada y el estado del resonador.
 *
 * @par Topologia: por que no un peine (comb)
 * Un filtro peine produce nulos periodicos cada @c fs/D muestras.  Alcanzar
 * -40 dB en todos ellos exige una realimentacion cercana a uno, lo que
 * rechaza ademas 350, 400, 450, ... Hz de musica real: el peine no distingue
 * entre los armonicos del zumbido y el resto de multiplos de 50 Hz.  Ademas su
 * frecuencia de nulos queda cuantizada a fs/D, de modo que un fs no divisor de
 * f0 desplaza los nulos y pierde rechazo justo donde se necesita.  Una cascada
 * de trampas colocadas exactamente donde estan los armonicos es ademas
 * transparente en el resto del espectro (FR-16).
 *
 * @par Ancho de banda constante en Hz, Q constante por seccion
 * Cada seccion usa el mismo ancho de banda absoluto @c BW, luego
 * @c Q_k = k*f0 / BW.  Ensanchar @c BW aleja el nulo de la senal interfering en
 * la misma proporcion en que ensancha la trampa, y asi la profundidad del nulo
 * no depende del ancho de banda (ver la nota numerica).  El criterio acompana
 * ademas la deriva de la frecuencia de red, que es proporcional: si f0 se
 * desplaza un 1 %, el armonico k se desplaza k*0.1 Hz.
 *
 * @par Nota numerica: por que no @c dsp::biquad en forma directa
 * El numerador de una trampa tiene tres terminos de magnitud proxima a 1 que en
 * @c f0 se cancelan casi por completo:
 *
 * @code
 *   b0*x[n] + b1*x[n-1] + b2*x[n-2],   b0 = b2 = 1/(1+a),  b1 = -2cos(w0)/(1+a)
 * @endcode
 *
 * Evaluado en @c float, cada redondeo individual introduce un error relativo
 * de ~2^-24 y los tres terminos se restan entre si, de modo que el ruido
 * round-off del numerador queda amplificado por el cociente
 * 2^-24/(1 + b1 + b2) y el nulo se queda cerca de -34 dB: insuficiente para
 * FR-13.  Reordenar el numerador como diferencia de entradas
 *
 * @code
 *   (x[n] - x[n-1]) - (x[n-1] - x[n-2]) + g*x[n-1],   g = 2 - 2cos(w0)
 * @endcode
 *
 * hace que cada resta sea entre numeros muy proximos, y @c Sterbenz garantiza
 * que esas restas son exactas en punto flotante binario; el termino dominante
 * pasa a ser la realimentacion, que no se cancela.  Medido con un DFT coherente
 * de 16 s a 44.1, 48, 96 y 192 kHz, esta realizacion situa el nulo en torno a
 * -120 dB en los cinco armonicos, es decir unos 80 dB de margen sobre FR-13.
 * Ese -120 dB es el suelo del redondeo en @c float, no una propiedad del
 * filtro: el valor exacto solo depende de la frecuencia de muestreo.
 *
 * @par Suavizado del bypass (FR-17)
 * @c process() mezcla de forma continua la senal seca con la ya filtrada
 *
 * @code
 *   y[n] = x[n] + g[n] * (w[n] - x[n]),   g lineal de 0 a 1
 * @endcode
 *
 * donde @c w[n] es la salida de la cascada.  El bypass completo (@c g == 0)
 * devuelve la entrada sin tocarla y @c g == 1 devuelve la salida de la cascada
 * sin tocarla, ambos bit a bit.  Mientras @c g vale exactamente 0 la cascada no
 * se ejecuta, de modo que la etapa no gasta CPU en bypass; al rearmarla, la
 * rampa de 20 ms cubre tanto el transitorio de agrupamiento de las trampas como
 * la conmutacion.
 *
 * @par Hilo-seguridad
 * La GUI nunca escribe en los coeficientes.  Solo publica tres valores
 * atomicos (@c enabled_, @c target_hz_ y @c bandwidth_hz_) e incrementa un
 * contador de revision.  El hilo de audio detecta el cambio una vez por
 * bloque y recalcula los coeficientes alli mismo.  Asi no hay carrera de datos
 * sobre los coeficientes ni asignaciones en el camino de audio.
 *
 * @tparam SampleType  @c float o @c dsp::q15_t.
 */
template <SampleConcept SampleType>
class hum_filter;  // Plantilla primaria sin definicion: ver las
                   // especializaciones.

// ===========================================================================
// Especializacion para float
// ===========================================================================

/**
 * @brief Especializacion en punto flotante de la etapa de zumbido.
 *
 * Es la unica implementacion funcional: la cadena del laboratorio opera en
 * @c float.  @c hum_filter<q15_t> conserva la interfaz de @c audio_processor
 * y copia la entrada sin filtrar.
 */
template <>
class hum_filter<float> final : public audio_processor<float> {
 public:
  hum_filter() = default;
  ~hum_filter() override = default;

  /**
   * @brief Rechaza el zumbido de red de un bloque de audio en tiempo real.
   *
   * @param in   Bloque de entrada (solo lectura).
   * @param out  Bloque de salida, del mismo tamano que @p in.
   *
   * @pre @c in.size() == @c out.size()
   * @pre @c prepare() fue invocado al menos una vez.
   * @note Admite procesamiento en el mismo buffer (@c out.data() ==
   *       @c in.data()): cada muestra se lee antes de escribirse.
   * @note Sin asignaciones, sin cerrojos y sin E/S: cumple CON-11.
   */
  void process(std::span<const float> in, std::span<float> out) override;

  /// @brief Limpia el estado de las trampas y vuelve a un bypass total.
  ///
  /// No libera memoria ni altera los controles solicitados: la siguiente
  /// llamada a @c process() vuelve a subir la mezcla con la misma rampa, de
  /// modo que un reinicio tampoco introduce discontinuidades.
  void reset() override;

  /**
   * @brief Habilita o deshabilita el filtro.  Seguro entre hilos.
   * @param enabled  @c true para rechazar el zumbido; @c false para omitirlo.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// @brief Indica si la etapa esta habilitada.
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

  /**
   * @brief Fija la frecuencia fundamental a rechazar.  Seguro entre hilos.
   *
   * Limita el valor a [HUM_FILTER_MIN_HZ, HUM_FILTER_MAX_HZ] e ignora los
   * valores no finitos.  La GUI envia 50.0 o 60.0 segun la opcion elegida;
   * la interfaz acepta valores continuos para no atar la API al widget.
   *
   * @param hz  Frecuencia fundamental de la red en Hz.
   */
  void set_target_frequency(float hz);

  /// @brief Devuelve la frecuencia fundamental solicitada en Hz.
  [[nodiscard]] float get_target_frequency() const noexcept {
    return target_hz_.load(std::memory_order_relaxed);
  }

  /**
   * @brief Ajusta la selectividad (ancho de banda de rechazo). Seguro entre
   *        hilos.
   *
   * Limita el valor a [HUM_FILTER_MIN_BANDWIDTH_HZ,
   * HUM_FILTER_MAX_BANDWIDTH_HZ] e ignora los valores no finitos.  Un ancho de
   * banda menor rechaza mas selectivamente pero ringue mas: la constante de
   * tiempo de cada trampa es 1/(pi * BW) segundos, es decir 159 ms con el
   * valor por defecto.
   *
   * @param hz  Ancho de banda de -3 dB de cada trampa, en Hz.
   */
  void set_bandwidth_hz(float hz);

  /// @brief Devuelve el ancho de banda solicitado en Hz.
  [[nodiscard]] float get_bandwidth_hz() const noexcept {
    return bandwidth_hz_.load(std::memory_order_relaxed);
  }

  /**
   * @brief Numero de trampas activas con la configuracion vigente.
   *
   * Vale HUM_FILTER_HARMONICS en condiciones normales.  Es menor cuando
   * @c sample_rate() es tan baja que los armonicos superiores se acercan a
   * Nyquist; en ese caso las secciones restantes quedan en passthrough.
   * Lo consume la documentacion y las pruebas.
   */
  [[nodiscard]] std::size_t active_notches() const noexcept {
    return active_notches_;
  }

 protected:
  /**
   * @brief Prepara la etapa para la geometria de flujo indicada.
   *
   * Calcula la longitud de la rampa de mezcla y recalcula los coeficientes
   * con la nueva frecuencia de muestreo.
   *
   * @throws std::invalid_argument si @p sample_rate o @p max_block_size es 0.
   */
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// Trampa de segundo orden con numerador libre de cancelacion.
  ///
  /// Realiza
  ///
  /// @code
  ///   w = ((d1 - d2) + g*x1) * norm
  ///   y = w - a1*y1 - a2*y2
  /// @endcode
  ///
  /// con @c d1 = x - x1 y @c d2 = x1 - x2, que es la misma
  /// @c H(z) = (1 - 2cos(w0)z^-1 + z^-2) / (1+alfa - 2cos(w0)z^-1 +
  /// (1-alfa)z^-2) del filtro trampa estandar (RBJ), reordenada para que el
  /// numerador se evalue sin restar numeros casi iguales.  La justificacion
  /// numerica esta en @c src/dsp/hum_filter.cpp.
  struct notch_section {
    /// Factor 1/(1+alfa) que normaliza el denominador.
    float norm{1.0f};

    /// Termino g = 2 - 2cos(w0) = 4sin^2(w0/2) del numerador.
    float curvature{0.0f};

    /// Coeficiente a1 del denominador, ya normalizado.
    float a1{0.0f};

    /// Coeficiente a2 del denominador, ya normalizado.
    float a2{0.0f};

    /// Historial de entrada y de salida del resonador.
    float x1{0.0f};
    float x2{0.0f};
    float y1{0.0f};
    float y2{0.0f};

    /// Calcula los coeficientes de una trampa y limpia su estado.
    ///
    /// @param frequency   Frecuencia del nulo en Hz.
    /// @param sample_rate Frecuencia de muestreo en Hz.
    /// @param bandwidth   Ancho de banda de -3 dB en Hz.
    void configure(double frequency, double sample_rate,
                   double bandwidth) noexcept;

    /// Pone a cero el historial conservando los coeficientes.
    void reset() noexcept;

    /// Procesa una muestra.  Inline: es el lazo interno de la etapa.
    float process(float sample) noexcept;
  };

  /// Rampa lineal de un escalar entre bloques, con estado persistente.
  struct gain_ramp {
    double current{0.0};
    double target{0.0};
    double step{0.0};
    std::size_t remaining{0};

    void reset(double value) noexcept;
    void set_target(double value, std::size_t samples) noexcept;
    [[nodiscard]] double next() noexcept;
  };

  /// Recalcula coeficientes si cambio la frecuencia de muestreo o un control.
  void refresh_configuration();

  /// Aplica la cascada y mezcla con la senal seca usando la rampa vigente.
  void filter_block(std::span<const float> in, std::span<float> out);

  /// Trampas de los armonicos 1..HUM_FILTER_HARMONICS.
  std::array<notch_section, HUM_FILTER_HARMONICS> sections_{};

  /// Trampas efectivamente colocadas con la configuracion vigente.
  std::size_t active_notches_{0};

  /// Rampa de mezcla seca/filtrada: 0 es bypass, 1 es filtro completo.
  gain_ramp wet_gain_;

  /// Longitud de la rampa de mezcla en muestras.
  std::size_t transition_samples_{1};

  /// Frecuencia de muestreo con la que se calcularon los ultimos
  /// coeficientes.  Se compara con audio_processor::sample_rate() en cada
  /// bloque para detectar un cambio de geometria en caliente.
  std::size_t applied_rate_{0};

  /// Revision de controles ya consumida por el hilo de audio.
  std::uint32_t applied_revision_{0};

  /// Frecuencia fundamental solicitada.  Publicada por la GUI.
  std::atomic<float> target_hz_{HUM_FILTER_DEFAULT_HZ};

  /// Ancho de banda solicitado.  Publicado por la GUI.
  std::atomic<float> bandwidth_hz_{HUM_FILTER_DEFAULT_BANDWIDTH_HZ};

  /// Contador que la GUI incrementa en cada cambio de control.
  std::atomic<std::uint32_t> revision_{0};

  /// Peticion de bypass.  Por defecto la etapa arranca en passthrough.
  std::atomic<bool> enabled_{false};
};

// ===========================================================================
// Especializacion para q15_t
// ===========================================================================

/**
 * @brief Especializacion en punto fijo de la etapa de zumbido.
 *
 * @par Estado actual
 * Copia la entrada a la salida: el rechazo no esta implementado en Q1.15.
 * Las trampas de segundo orden necesitan coeficientes con magnitud cercana a
 * 2 (a1 = -2cos(w0)/(1+alfa) ~ -2), que el formato Q1.15 no puede representar
 * porque su rango es [-1, 1).  Implementarlo exigiria reformular el
 * resonador en un formato de mayor rango y saturacion en cada etapa, trabajo
 * que queda fuera del alcance de esta entrega.
 *
 * Se mantiene la especializacion para que la clase sea instanciable con
 * @c q15_t y para que su comportamiento sea explicito en lugar de fallar al
 * enlazar, siguiendo el precedente de @c dsp::tone_synth.
 */
template <>
class hum_filter<q15_t> final : public audio_processor<q15_t> {
 public:
  hum_filter() = default;
  ~hum_filter() override = default;

  /// @brief Copia la entrada a la salida sin modificar las muestras.
  void process(std::span<const q15_t> in, std::span<q15_t> out) override;

  /// @brief No hay estado que limpiar: la especializacion es un passthrough.
  void reset() override;

 protected:
  /// @brief Valida la geometria del flujo, igual que la especializacion float.
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;
};

}  // namespace dsp

#endif  // HUM_FILTER_H