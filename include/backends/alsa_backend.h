/**
 * @file alsa_backend.h
 * @brief Native ALSA (Advanced Linux Sound Architecture) audio driver.
 * @version v0.2.0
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

#ifndef ALSA_BACKEND_H
#define ALSA_BACKEND_H

#include <alsa/asoundlib.h>

#include <atomic>
#include <thread>
#include <vector>

#include "audio_backend.h"

namespace dsp {

/**
 * @class alsa_backend
 * @brief Concrete audio backend using the ALSA kernel interface directly.
 *
 * @details
 * Opens two independent PCM handles on the same device — one for capture
 * (microphone input) and one for playback (speaker output) — mirroring
 * the single-input / single-output topology of the JACK backend.
 *
 * @par Why two separate handles?
 * ALSA's full-duplex mode (a single handle opened for both directions)
 * requires hardware that explicitly supports it and is fragile across
 * sound card drivers.  Opening two independent handles on the @c "default"
 * device works on virtually all consumer hardware and is the approach
 * recommended by the ALSA project for portable applications.
 *
 * @par Stereo output
 * Most consumer sound cards expose stereo output.  This backend captures
 * a mono signal from the first microphone channel, processes it as mono,
 * then replicates the result to both left and right output channels via
 * an interleaved stereo buffer.  The helper @c mono_to_stereo() performs
 * this duplication generically for both @c float and @c q15_t.
 *
 * @par Thread model
 * A single worker thread (@c worker_thread_) runs the capture→process→
 * playback loop.  The real-time priority of this thread should be raised
 * by the operating system scheduler; users must belong to the @c audio
 * group (see README.md).
 */
class alsa_backend final : public audio_backend {
 public:
  explicit alsa_backend(std::string device_name = "default");
  ~alsa_backend() override;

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
  /**
   * @brief Opens and configures both capture and playback PCM handles.
   *
   * Factored out of the two @c initialize() overloads to avoid
   * duplicating the ALSA setup sequence.
   *
   * @param format  ALSA sample format for the native sample type.
   * @return        @c true on success, @c false on any ALSA error.
   */
  bool open_pcm_handles(snd_pcm_format_t format);

  /**
   * @brief Worker loop: capture → callback → stereo duplicate → playback.
   *
   * Runs entirely inside @c worker_thread_.  Reads mono frames from
   * @c pcm_capture_, invokes the active callback, then writes stereo-
   * interleaved frames to @c pcm_playback_.
   */
  void capture_playback_loop();

  /**
   * @brief Duplicates a mono buffer into an interleaved stereo buffer.
   *
   * This helper is templated so the same logic covers both @c float and
   * @c q15_t without duplication (DRY).
   *
   * @tparam T        Sample type (@c float or @c q15_t).
   * @param mono      Source mono samples (length = @p frames).
   * @param stereo    Destination interleaved stereo (length = 2×frames).
   * @param frames    Number of mono frames to duplicate.
   */
  template <typename T>
  static void mono_to_stereo(const T* mono, T* stereo,
                             std::size_t frames) noexcept {
    for (std::size_t i = 0; i < frames; ++i) {
      stereo[2 * i] = mono[i];
      stereo[2 * i + 1] = mono[i];
    }
  }

  std::string device_name_;
  snd_pcm_t* pcm_capture_{nullptr};   ///< Microphone input handle
  snd_pcm_t* pcm_playback_{nullptr};  ///< Speaker output handle

  float_callback float_cb_;
  q15_callback q15_cb_;
  bool is_q15_mode_{false};

  std::size_t sample_rate_{48000};
  std::size_t buffer_size_{256};

  std::thread worker_thread_;
  std::atomic<bool> running_{false};
};

}  // namespace dsp

#endif  // ALSA_BACKEND_H
