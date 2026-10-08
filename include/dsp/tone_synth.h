/**
 * @file tone_synth.h
 * @brief Interfaz del sintetizador de tono.
 *
 */

/* Interfaz del sintetizador de tono: especializaciones float y Q1.15 con parámetros
 * atómicos de frecuencia, mezcla y habilitación.
 *
 * Generado por: ChatGPT 6.1 Astra Light
 * Guiado por: Jose Barquero
 * Razón guía: Los parámetros que la GUI modifica (frecuencia, mezcla, enable) se exponen
 * como atómicos para actualizarse sin bloquear el hilo de audio, y la fase se acumula en
 * double para minimizar la deriva numérica en sesiones de síntesis prolongadas.
 */

#ifndef TONE_SYNTH_H
#define TONE_SYNTH_H

#include <atomic>
#include <functional>
#include <span>
#include <cstddef>

#include "core/audio_processor.h"

namespace dsp {

inline constexpr float TONE_SYNTH_MIN_MIX = 0.0f;
inline constexpr float TONE_SYNTH_MAX_MIX = 1.0f;
inline constexpr float TONE_SYNTH_DEFAULT_MIX = 0.5f;

/// Amplitud pico del tono generado: decisión de diseño.
inline constexpr float TONE_SYNTH_AMPLITUDE = 0.2f;

/// Duración inicial de las transiciones: 5 ms, decisión de diseño.
inline constexpr double TONE_SYNTH_TRANSITION_SECONDS = 0.005;

template <SampleConcept SampleType>
class tone_synth;

template <>
class tone_synth<float> final : public audio_processor<float> {
 public:
  using pitch_reader = std::function<float()>;

  explicit tone_synth(pitch_reader read_pitch = {});
  ~tone_synth() override = default;

  void process(std::span<const float> in, std::span<float> out) override;
  void reset() override;

  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

  void set_mix(float mix) noexcept;

  [[nodiscard]] float get_mix() const noexcept {
    return mix_.load(std::memory_order_relaxed);
  }

 protected:
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

  private:
  /// Transición lineal cuyo estado se conserva entre bloques.
  struct linear_ramp {
    double current{0.0};
    double target{0.0};
    double step{0.0};
    std::size_t remaining{0};

    void reset(double value) noexcept;
    void set_target(double value, std::size_t samples) noexcept;
    [[nodiscard]] double next() noexcept;
  };

  [[nodiscard]] double read_frequency() const;
  [[nodiscard]] bool update_targets();
  [[nodiscard]] float next_sample(double phase_step) noexcept;

  double phase_{0.0};
  double radians_per_hz_{0.0};
  std::size_t transition_samples_{1};

  linear_ramp frequency_ramp_;
  linear_ramp mix_ramp_;
  linear_ramp amplitude_ramp_;

  const pitch_reader read_pitch_;
  std::atomic<bool> enabled_{false};
  std::atomic<float> mix_{TONE_SYNTH_DEFAULT_MIX};
};

template <>
class tone_synth<q15_t> final : public audio_processor<q15_t> {
 public:
  tone_synth() = default;
  ~tone_synth() override = default;

  void process(std::span<const q15_t> in, std::span<q15_t> out) override;

  void reset() override;

 protected:
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;
};

}  // namespace dsp

#endif  // TONE_SYNTH_H