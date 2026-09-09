/**
 * @file jack_backend.cpp
 * @brief JACK Audio Connection Kit driver implementation.
 * @version v0.2.1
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

#include "backends/jack_backend.h"

#include <iostream>

namespace dsp {

jack_backend::jack_backend() = default;

jack_backend::~jack_backend() {
  stop();
}

bool jack_backend::initialize(std::string_view client_name, float_callback cb) {
  float_cb_ = std::move(cb);
  is_q15_mode_ = false;

  jack_status_t status;
  client_ = jack_client_open(client_name.data(), JackNullOption, &status);
  if (!client_)
    return false;

  sample_rate_ = jack_get_sample_rate(client_);
  buffer_size_ = jack_get_buffer_size(client_);

  jack_set_process_callback(client_, process_adapter, this);
  jack_on_shutdown(client_, shutdown_adapter, this);

  input_port_ = jack_port_register(client_, "input", JACK_DEFAULT_AUDIO_TYPE,
                                   JackPortIsInput, 0);
  output_port_ = jack_port_register(client_, "output", JACK_DEFAULT_AUDIO_TYPE,
                                    JackPortIsOutput, 0);

  return (input_port_ && output_port_);
}

bool jack_backend::initialize(std::string_view client_name, q15_callback cb) {
  q15_cb_ = std::move(cb);
  is_q15_mode_ = true;

  jack_status_t status;
  client_ = jack_client_open(client_name.data(), JackNullOption, &status);
  if (!client_)
    return false;

  sample_rate_ = jack_get_sample_rate(client_);
  buffer_size_ = jack_get_buffer_size(client_);

  // Pre-allocate conversion buffers so the real-time callback never
  // performs heap allocation.
  q15_in_buffer_.resize(buffer_size_);
  q15_out_buffer_.resize(buffer_size_);

  jack_set_process_callback(client_, process_adapter, this);
  jack_on_shutdown(client_, shutdown_adapter, this);

  input_port_ = jack_port_register(client_, "input", JACK_DEFAULT_AUDIO_TYPE,
                                   JackPortIsInput, 0);
  output_port_ = jack_port_register(client_, "output", JACK_DEFAULT_AUDIO_TYPE,
                                    JackPortIsOutput, 0);

  return (input_port_ && output_port_);
}

bool jack_backend::start() {
  if (!client_)
    return false;
  if (jack_activate(client_) != 0)
    return false;

  // Connect the first physical capture port (microphone) to our input.
  const char** capture = jack_get_ports(client_, nullptr, nullptr,
                                        JackPortIsPhysical | JackPortIsOutput);
  if (capture && capture[0]) {
    jack_connect(client_, capture[0], jack_port_name(input_port_));
    jack_free(capture);
  }

  // Connect our single mono output to ALL physical playback ports (L, R, …).
  // This ensures the processed signal is audible regardless of how many
  // output channels the sound card exposes.
  const char** playback = jack_get_ports(client_, nullptr, nullptr,
                                         JackPortIsPhysical | JackPortIsInput);
  if (playback) {
    std::size_t i = 0;
    while (playback[i] != nullptr) {
      jack_connect(client_, jack_port_name(output_port_), playback[i]);
      ++i;
    }
    std::cout << "I> JACK: connected output to " << i
              << " physical playback channel(s).\n";
    jack_free(playback);
  }

  return true;
}

void jack_backend::stop() {
  if (client_) {
    jack_deactivate(client_);
    jack_client_close(client_);
    client_ = nullptr;
  }
}

int jack_backend::process_adapter(jack_nframes_t nframes, void* arg) {
  auto* self = static_cast<jack_backend*>(arg);

  // JACK's own buffer size can change live (e.g. via qjackctl) while
  // we're connected. q15_in_buffer_/q15_out_buffer_ were preallocated
  // once, at the size negotiated during initialize(); the rest of the
  // pipeline (audio_file_reader's ring buffer, in particular) makes
  // the same assumption. We do not support live reconfiguration, so
  // on a mismatch we stop touching those fixed-size buffers rather
  // than overrun them, and let the caller unwind via is_alive().
  if (nframes != self->buffer_size_) {
    self->mark_fatal_error(
        "JACK: block size changed at runtime (qjackctl?) — this build "
        "does not support live reconfiguration; stopping.");
    return 0;
  }

  auto* in = static_cast<const float*>(
      jack_port_get_buffer(self->input_port_, nframes));
  auto* out =
      static_cast<float*>(jack_port_get_buffer(self->output_port_, nframes));

  if (!self->is_q15_mode_ && self->float_cb_) {
    self->float_cb_(std::span<const float>(in, nframes),
                    std::span<float>(out, nframes));
  } else if (self->is_q15_mode_ && self->q15_cb_) {
    // Convert float JACK samples to Q1.15 for the callback.
    for (std::size_t i = 0; i < nframes; ++i) {
      self->q15_in_buffer_[i] = fixed_point::to_q15(in[i]);
    }
    self->q15_cb_(std::span<const q15_t>(self->q15_in_buffer_.data(), nframes),
                  std::span<q15_t>(self->q15_out_buffer_.data(), nframes));
    // Convert Q1.15 results back to float for JACK output.
    for (std::size_t i = 0; i < nframes; ++i) {
      out[i] = fixed_point::to_float(self->q15_out_buffer_[i]);
    }
  }
  return 0;
}

void jack_backend::shutdown_adapter(void* arg) {
  auto* self = static_cast<jack_backend*>(arg);
  // JACK has shut down — invalidate the client pointer so stop() is safe.
  self->client_ = nullptr;
}

}  // namespace dsp
