/**
 * @file jack_backend.h
 * @brief JACK Audio Connection Kit driver without static monostate.
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 */

#ifndef JACK_BACKEND_H
#define JACK_BACKEND_H

#include <jack/jack.h>

#include <vector>

#include "audio_backend.h"
#include "core/aligned_vector.h"

namespace dsp {

class jack_backend final : public audio_backend {
 public:
  jack_backend();
  ~jack_backend() override;

  bool initialize(std::string_view client_name, float_callback cb) override;
  bool initialize(std::string_view client_name, q15_callback cb) override;

  bool start() override;
  void stop() override;

  [[nodiscard]] std::size_t sample_rate() const noexcept override {
    return sample_rate_;
  }
  [[nodiscard]] std::size_t buffer_size() const noexcept override {
    return buffer_size_;
  }

 private:
  static int process_adapter(jack_nframes_t nframes, void* arg);
  static void shutdown_adapter(void* arg);

  jack_client_t* client_{nullptr};
  jack_port_t* input_port_{nullptr};
  jack_port_t* output_port_{nullptr};

  float_callback float_cb_;
  q15_callback q15_cb_;
  bool is_q15_mode_{false};

  core::vector64<q15_t> q15_in_buffer_;
  core::vector64<q15_t> q15_out_buffer_;

  std::size_t sample_rate_{0};
  std::size_t buffer_size_{0};
};

}  // namespace dsp

#endif  // JACK_BACKEND_H
