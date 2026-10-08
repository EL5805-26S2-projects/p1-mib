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

/**
 * @brief Valida que la configuración de audio tenga dimensiones no nulas.
 * @details Es la comprobación común de las especializaciones float y Q1.15
 * antes de preparar su estado; no configura buffers ni parámetros de síntesis.
 * @param[in] sample_rate Frecuencia de muestreo en Hz.
 * @param[in] max_block_size Cantidad máxima de muestras por bloque.
 * @throws std::invalid_argument Si sample_rate o max_block_size es cero.
 */
void validate_audio_geometry(std::size_t sample_rate, std::size_t max_block_size) {
  if (sample_rate == 0 || max_block_size == 0) {
    throw std::invalid_argument("Tone synth requires nonzero audio geometry");
  }
}

/**
 * @brief Copia un bloque de audio conservando sus muestras sin cambios.
 * @details Omite la copia cuando la entrada está vacía o ambos spans empiezan
 * en la misma dirección. En los demás casos usa memmove, que permite regiones
 * solapadas, y copia exactamente la cantidad de bytes de la entrada.
 * @tparam SampleType Tipo de muestra admitido por SampleConcept.
 * @param[in] in Muestras que se deben conservar.
 * @param[out] out Almacenamiento de destino, con capacidad para toda la entrada.
 * @pre out tiene al menos tantas muestras como in.
 */
template <SampleConcept SampleType>
void copy_audio(std::span<const SampleType> in, std::span<SampleType> out) {
  if (!in.empty() && in.data() != out.data()) {
    std::memmove(out.data(), in.data(), in.size_bytes());
  }
}

}  // namespace

/**
 * @brief Construye el sintetizador float con su proveedor de frecuencia.
 * @details Transfiere el objeto invocable a read_pitch_ para consultarlo al
 * actualizar los objetivos de cada bloque no vacío. La geometría del oscilador
 * se configura posteriormente al preparar el procesador.
 * @param[in] read_pitch Función que devuelve la frecuencia fundamental en Hz;
 *     puede estar vacía, en cuyo caso no se dispone de un tono válido.
 */
tone_synth<float>::tone_synth(pitch_reader read_pitch) : read_pitch_(std::move(read_pitch)) {}

/**
 * @brief Configura el avance de fase y la duración de las transiciones.
 * @details Valida la geometría, calcula TWO_PI / sample_rate como factor
 * para convertir Hz en radianes por muestra y convierte la duración
 * TONE_SYNTH_TRANSITION_SECONDS en un número entero de muestras, redondeado
 * hacia arriba y con mínimo de uno. Finalmente reinicia el estado de síntesis.
 * @param[in] sample_rate Frecuencia de muestreo en Hz, mayor que cero.
 * @param[in] max_block_size Tamaño máximo del bloque, mayor que cero; solo
 *     se utiliza para validar la geometría.
 * @throws std::invalid_argument Si alguno de los parámetros es cero.
 */
void tone_synth<float>::on_prepare(std::size_t sample_rate, std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);

  radians_per_hz_ = TWO_PI / static_cast<double>(sample_rate);

  transition_samples_ = std::max(std::size_t{1}, static_cast<std::size_t>(std::ceil(TONE_SYNTH_TRANSITION_SECONDS * static_cast<double>(sample_rate))));

  reset();
}

/**
 * @brief Reinicia la fase y las transiciones del sintetizador.
 * @details Sitúa la fase en cero y cancela las rampas de frecuencia, mezcla
 * y amplitud, fijando sus valores actuales y objetivos en cero. Conserva el
 * proveedor de frecuencia, la geometría preparada, la mezcla solicitada y el
 * estado de habilitación; el siguiente bloque vuelve a establecer los objetivos.
 */
void tone_synth<float>::reset() {
  phase_ = 0.0;
  frequency_ramp_.reset(0.0);
  mix_ramp_.reset(0.0);
  amplitude_ramp_.reset(0.0);
}

/**
 * @brief Fija inmediatamente el valor de una rampa y cancela su transición.
 * @details Iguala current y target al valor recibido, anula el incremento
 * por muestra y deja cero pasos pendientes. La siguiente llamada a next()
 * devuelve ese valor mientras no se establezca un objetivo distinto.
 * @param[in] value Valor que pasa a ser tanto el estado actual como el objetivo.
 */
void tone_synth<float>::linear_ramp::reset(double value) noexcept {
  current = value;
  target = value;
  step = 0.0;
  remaining = 0;
}

/**
 * @brief Programa una transición lineal desde el valor actual a un objetivo.
 * @details Si el objetivo coincide con el ya almacenado, conserva la rampa
 * en curso sin reiniciarla. Si cambia, establece samples pasos pendientes y
 * calcula (target - current) / samples como incremento. Una transición nueva
 * parte del valor actual, aunque la anterior no haya terminado.
 * @param[in] value Nuevo valor objetivo.
 * @param[in] samples Número de llamadas a next() para alcanzar el objetivo.
 * @pre samples es mayor que cero.
 */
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

/**
 * @brief Avanza una muestra de la transición y devuelve su valor actualizado.
 * @details Mientras quedan pasos, suma step a current y reduce el contador.
 * En el último paso asigna target directamente para eliminar el error
 * acumulado por redondeo. Si la transición terminó, mantiene el valor actual.
 * @return Valor de la rampa después del avance, o el valor estable si no
 *     hay pasos pendientes.
 */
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

/**
 * @brief Consulta el proveedor de tono y valida la frecuencia recibida.
 * @details Si existe read_pitch_, lo invoca una vez y exige que la frecuencia
 * sea finita, estrictamente positiva y menor que la frecuencia de Nyquist
 * (sample_rate() / 2). Un proveedor vacío o un valor inválido indican ausencia
 * de tono utilizable por el oscilador.
 * @return Frecuencia válida en Hz, o cero si no hay tono utilizable.
 * @pre La frecuencia de muestreo del procesador está preparada.
 */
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

/**
 * @brief Actualiza los objetivos de mezcla, frecuencia y amplitud del bloque.
 * @details Dirige la rampa de mezcla hacia get_mix() si la etapa está
 * habilitada, o hacia cero si está deshabilitada. Consulta la frecuencia y,
 * si no es válida, cancela inmediatamente las rampas de frecuencia y amplitud.
 * Con un tono válido, fija la frecuencia directamente si parte de cero o
 * programa su transición si ya había tono; también dirige la amplitud hacia
 * uno. Las transiciones usan transition_samples_ y la fase no se reinicia.
 * @return true si existe una frecuencia válida para generar tono en el bloque;
 *     false si la consulta indica ausencia de tono.
 * @pre La geometría y la duración de transición están preparadas.
 */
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

/**
 * @brief Genera una muestra senoidal y avanza la fase del oscilador.
 * @details Evalúa TONE_SYNTH_AMPLITUDE * sin(phase_) antes de sumar el avance.
 * Si la fase resultante alcanza TWO_PI, resta una vuelta para conservarla
 * en el intervalo de una revolución. La envolvente de amplitud y la mezcla
 * se aplican posteriormente en process().
 * @param[in] phase_step Incremento de fase en radianes para esta muestra.
 * @return Muestra senoidal float correspondiente a la fase previa al avance.
 * @pre phase_ está en [0, TWO_PI) y phase_step es finito y pertenece a
 *     [0, TWO_PI), de modo que basta una sola resta para envolver la fase.
 */
float tone_synth<float>::next_sample(double phase_step) noexcept {
  const float sample = static_cast<float>(static_cast<double>(TONE_SYNTH_AMPLITUDE) * std::sin(phase_));

  phase_ += phase_step;

  if (phase_ >= TWO_PI) {
    phase_ -= TWO_PI;
  }

  return sample;
}

/**
 * @brief Genera un tono suavizado y lo mezcla con el bloque de entrada.
 * @details Para un bloque no vacío actualiza los objetivos una vez. Si la
 * mezcla actual y su objetivo son cero, copia directamente la entrada.
 * En otro caso avanza la mezcla por muestra y, cuando hay tono válido, avanza
 * las rampas de frecuencia y amplitud para generar la senoide sin reiniciar
 * su fase. Calcula (1 - mix) * entrada + mix * tono; sin frecuencia válida,
 * el tono vale cero. Si la mezcla llega a cero con objetivo cero, copia el
 * resto del bloque. La fase solo avanza cuando se genera una muestra de tono.
 * @param[in] in Bloque de audio de entrada.
 * @param[out] out Bloque de audio mezclado; puede ser el mismo buffer que in.
 * @pre Ambos spans tienen igual longitud y el procesador está preparado
 *     con una frecuencia de muestreo positiva.
 * @note El procesamiento no reserva memoria propia; el comportamiento del
 *     proveedor de frecuencia depende del objeto invocable suministrado.
 */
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

/**
 * @brief Actualiza de forma atómica la proporción de tono solicitada.
 * @details Ignora valores NaN o infinitos y limita los demás al intervalo
 * [TONE_SYNTH_MIN_MIX, TONE_SYNTH_MAX_MIX]. Almacena el resultado con orden de
 * memoria relaxed. La rampa aplica el cambio al procesar bloques posteriores,
 * sin modificar directamente la mezcla actual ni el estado del oscilador.
 * @param[in] mix Proporción deseada: cero conserva la entrada y uno selecciona
 *     únicamente el tono generado.
 */
void tone_synth<float>::set_mix(float mix) noexcept {
  if (!std::isfinite(mix)) {
    return;
  }

  mix_.store(std::clamp(mix, TONE_SYNTH_MIN_MIX, TONE_SYNTH_MAX_MIX), std::memory_order_relaxed);
}

/**
 * @brief Valida la geometría de la especialización Q1.15 y reinicia su estado.
 * @details Comparte la validación de dimensiones con la versión float y
 * llama a reset(). Esta especialización todavía no configura un oscilador
 * ni transiciones de síntesis en punto fijo.
 * @param[in] sample_rate Frecuencia de muestreo en Hz, mayor que cero.
 * @param[in] max_block_size Tamaño máximo del bloque, mayor que cero.
 * @throws std::invalid_argument Si alguno de los parámetros es cero.
 */
void tone_synth<q15_t>::on_prepare(std::size_t sample_rate, std::size_t max_block_size) {
  validate_audio_geometry(sample_rate, max_block_size);
  reset();
}

/**
 * @brief Representa el reinicio de la especialización Q1.15 aún sin oscilador.
 * @details Actualmente no realiza operaciones porque esta implementación
 * solo copia audio y no mantiene estado de síntesis en punto fijo.
 */
void tone_synth<q15_t>::reset() {
  // No fixed-point oscillator state exists yet.
}

/**
 * @brief Transfiere el audio Q1.15 sin generar ni mezclar un tono.
 * @details Comprueba que los bloques tienen igual longitud y delega la copia
 * en copy_audio(), que omite bloques vacíos o buffers con el mismo inicio.
 * Es el comportamiento provisional mientras se implementa la síntesis Q1.15.
 * @param[in] in Bloque de muestras Q1.15 de entrada.
 * @param[out] out Bloque que recibe las mismas muestras; puede compartir
 *     almacenamiento con in.
 * @pre Ambos spans tienen la misma longitud.
 */
void tone_synth<q15_t>::process(std::span<const q15_t> in, std::span<q15_t> out) {
  assert(in.size() == out.size());
  copy_audio(in, out);
}

}  // namespace dsp