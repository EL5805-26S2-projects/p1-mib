/**
 * @file alsa_backend.cpp
 * @brief Native ALSA backend — full-duplex mono capture / stereo playback.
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

#include "backends/alsa_backend.h"

#include <iostream>

namespace dsp {

// ALSA latency target in microseconds.
// 50 000 µs = 50 ms.  Lower values reduce latency but increase xrun risk.
static constexpr unsigned int ALSA_LATENCY_US = 50000;

// Number of output channels.  Consumer sound cards are always stereo.
// We capture mono and duplicate to both channels in playback.
static constexpr unsigned int ALSA_OUTPUT_CHANNELS = 2;

// Number of input (capture) channels.  We use the first channel only.
static constexpr unsigned int ALSA_INPUT_CHANNELS = 1;

// ---------------------------------------------------------------------------
// Constructor / destructor
// ---------------------------------------------------------------------------

alsa_backend::alsa_backend(std::string device_name)
    : device_name_(std::move(device_name)) {}

alsa_backend::~alsa_backend() {
  stop();
}

// ---------------------------------------------------------------------------
// Private helper: open and configure both PCM handles
// ---------------------------------------------------------------------------

bool alsa_backend::open_pcm_handles(snd_pcm_format_t format) {
  // Open the capture (input) handle — reads from the microphone.
  int err = snd_pcm_open(&pcm_capture_, device_name_.c_str(),
                         SND_PCM_STREAM_CAPTURE, 0);
  if (err < 0) {
    std::cerr << "E> ALSA: Cannot open capture device '" << device_name_
              << "': " << snd_strerror(err) << "\n";
    return false;
  }

  err = snd_pcm_set_params(pcm_capture_, format, SND_PCM_ACCESS_RW_INTERLEAVED,
                           ALSA_INPUT_CHANNELS,
                           static_cast<unsigned int>(sample_rate_),
                           1,  // allow ALSA resampling
                           ALSA_LATENCY_US);
  if (err < 0) {
    std::cerr << "E> ALSA: Cannot configure capture: " << snd_strerror(err)
              << "\n";
    snd_pcm_close(pcm_capture_);
    pcm_capture_ = nullptr;
    return false;
  }

  // Open the playback (output) handle — writes to the speakers.
  // Stereo output: the mono processed signal is duplicated to L and R.
  err = snd_pcm_open(&pcm_playback_, device_name_.c_str(),
                     SND_PCM_STREAM_PLAYBACK, 0);
  if (err < 0) {
    std::cerr << "E> ALSA: Cannot open playback device '" << device_name_
              << "': " << snd_strerror(err) << "\n";
    snd_pcm_close(pcm_capture_);
    pcm_capture_ = nullptr;
    return false;
  }

  err = snd_pcm_set_params(pcm_playback_, format, SND_PCM_ACCESS_RW_INTERLEAVED,
                           ALSA_OUTPUT_CHANNELS,
                           static_cast<unsigned int>(sample_rate_), 1,
                           ALSA_LATENCY_US);
  if (err < 0) {
    std::cerr << "E> ALSA: Cannot configure playback: " << snd_strerror(err)
              << "\n";
    snd_pcm_close(pcm_capture_);
    snd_pcm_close(pcm_playback_);
    pcm_capture_ = nullptr;
    pcm_playback_ = nullptr;
    return false;
  }

  return true;
}

// ---------------------------------------------------------------------------
// initialize() overloads
// ---------------------------------------------------------------------------

bool alsa_backend::initialize([[maybe_unused]] std::string_view client_name,
                              float_callback cb) {
  float_cb_ = std::move(cb);
  is_q15_mode_ = false;
  return open_pcm_handles(SND_PCM_FORMAT_FLOAT_LE);
}

bool alsa_backend::initialize([[maybe_unused]] std::string_view client_name,
                              q15_callback cb) {
  q15_cb_ = std::move(cb);
  is_q15_mode_ = true;
  // S16_LE is native signed 16-bit little-endian, matching q15_t (int16_t).
  return open_pcm_handles(SND_PCM_FORMAT_S16_LE);
}

// ---------------------------------------------------------------------------
// start / stop
// ---------------------------------------------------------------------------

bool alsa_backend::start() {
  if (!pcm_capture_ || !pcm_playback_)
    return false;
  running_.store(true);
  worker_thread_ = std::thread(&alsa_backend::capture_playback_loop, this);
  return true;
}

void alsa_backend::stop() {
  running_.store(false);
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  if (pcm_capture_) {
    snd_pcm_close(pcm_capture_);
    pcm_capture_ = nullptr;
  }
  if (pcm_playback_) {
    snd_pcm_close(pcm_playback_);
    pcm_playback_ = nullptr;
  }
}

// ---------------------------------------------------------------------------
// Worker loop
// ---------------------------------------------------------------------------

void alsa_backend::capture_playback_loop() {
  if (!is_q15_mode_) {
    // --- Float path ---
    // Capture buffer: mono, buffer_size_ frames.
    std::vector<float> in(buffer_size_, 0.0f);
    // Process output: mono, buffer_size_ frames.
    std::vector<float> out(buffer_size_, 0.0f);
    // Playback buffer: stereo interleaved, 2 × buffer_size_ frames.
    std::vector<float> stereo_out(buffer_size_ * ALSA_OUTPUT_CHANNELS, 0.0f);

    while (running_.load(std::memory_order_relaxed)) {
      // Read mono frames from the capture device.
      snd_pcm_readi(pcm_capture_, in.data(),
                    static_cast<snd_pcm_uframes_t>(buffer_size_));

      if (float_cb_) {
        float_cb_(std::span<const float>(in), std::span<float>(out));
      }

      // Duplicate mono output to both stereo channels before playback.
      mono_to_stereo(out.data(), stereo_out.data(), buffer_size_);

      snd_pcm_writei(pcm_playback_, stereo_out.data(),
                     static_cast<snd_pcm_uframes_t>(buffer_size_));
    }
  } else {
    // --- Q1.15 fixed-point path ---
    std::vector<q15_t> in(buffer_size_, 0);
    std::vector<q15_t> out(buffer_size_, 0);
    std::vector<q15_t> stereo_out(buffer_size_ * ALSA_OUTPUT_CHANNELS, 0);

    while (running_.load(std::memory_order_relaxed)) {
      snd_pcm_readi(pcm_capture_, in.data(),
                    static_cast<snd_pcm_uframes_t>(buffer_size_));

      if (q15_cb_) {
        q15_cb_(std::span<const q15_t>(in), std::span<q15_t>(out));
      }

      mono_to_stereo(out.data(), stereo_out.data(), buffer_size_);

      snd_pcm_writei(pcm_playback_, stereo_out.data(),
                     static_cast<snd_pcm_uframes_t>(buffer_size_));
    }
  }
}

}  // namespace dsp
