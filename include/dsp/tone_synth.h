/**
 * @file tone_synth.h
 * @brief Interfaz del sintetizador de tono.
 *
 */

#ifndef TONE_SYNTH_H
#define TONE_SYNTH_H

#include <atomic>
#include <functional>
#include <span>

#include "core/audio_processor.h"

namespace dsp {

inline constexpr float TONE_SYNTH_MIN_MIX = 0.0f;
inline constexpr float TONE_SYNTH_MAX_MIX = 1.0f;
inline constexpr float TONE_SYNTH_DEFAULT_MIX = 0.5f;

/// Amplitud pico del tono generado: decisión de diseño.
inline constexpr float TONE_SYNTH_AMPLITUDE = 0.2f;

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
  /// Obtiene una frecuencia válida o cero si no hay tono utilizable.
  [[nodiscard]] double read_frequency() const;

  /// Genera una muestra y avanza la fase del oscilador.
  [[nodiscard]] float next_sample(double phase_step) noexcept;

  /// Fase de la siguiente muestra, en radianes.
  double phase_{0.0};

  /// Factor 2*pi/sample_rate para calcular el avance de fase.
  double radians_per_hz_{0.0};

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