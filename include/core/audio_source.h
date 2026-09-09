/**
 * @file audio_source.h
 * @brief Strategy abstraction and routing for audio input sources.
 * @version v0.3.0
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors may be
 *    used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef AUDIO_SOURCE_H
#define AUDIO_SOURCE_H

#include <atomic>
#include <filesystem>
#include <memory>
#include <span>

#include "core/audio_file_reader.h"
#include "core/audio_types.h"

namespace dsp {

/**
 * @class audio_source
 * @brief Strategy interface providing audio input frames to the DSP pipeline.
 *
 * @details Adheres strictly to the Single Responsibility Principle (SRP) by
 * isolating frame acquisition from DSP filtering, hardware management, and UI
 * event dispatching. Provides a polymorphic contract whether frames originate
 * from live hardware capture (mic) or asynchronous disk playback.
 *
 * @tparam SampleType Concrete sample representation (`float` or `q15_t`).
 */
template <SampleConcept SampleType>
class audio_source {
 public:
  virtual ~audio_source() = default;

  /**
   * @brief Prepares internal buffers and streaming state for target formats.
   * @param sample_rate Audio sampling frequency in Hertz.
   * @param block_size Number of audio frames processed per callback cycle.
   */
  virtual void prepare(std::size_t sample_rate, std::size_t block_size) = 0;

  /**
   * @brief Obtains the active input block for the current real-time period.
   *
   * @note MUST BE LOCK-FREE, WAIT-FREE, AND ALLOCATION-FREE.
   *
   * @param hw_in Read-only span referencing raw physical hardware capture.
   * @return Span referencing active samples to route into the pipeline.
   */
  virtual std::span<const SampleType> next_block(
      std::span<const SampleType> hw_in) = 0;
};

/**
 * @class routed_audio_source
 * @brief Concrete multiplexer switching between microphone and file stream.
 *
 * @details Encapsulates an audio_file_reader worker thread and an atomic flag
 * to switch input channels seamlessly. If file playback is active and valid
 * decoded blocks exist in the queue, file samples are dispatched; otherwise,
 * it immediately falls back to the live hardware stream without blocking.
 *
 * @tparam SampleType Concrete sample representation (`float` or `q15_t`).
 */
template <SampleConcept SampleType>
class routed_audio_source final : public audio_source<SampleType> {
 public:
  /**
   * @brief Constructs an idle routed audio source with microphone default.
   */
  routed_audio_source() = default;

  /**
   * @brief Destructor. Ensures background reader threads terminate cleanly.
   */
  ~routed_audio_source() override = default;

  /**
   * @brief Configures internal file reader geometry and preallocations.
   * @param sample_rate Sampling rate in Hertz.
   * @param block_size Period buffer length in frames.
   */
  void prepare(std::size_t sample_rate, std::size_t block_size) override {
    file_reader_.init(block_size, sample_rate);
  }

  /**
   * @brief Spawns the background file reader worker thread.
   */
  void start() {
    file_reader_.start();
  }

  /**
   * @brief Halts and joins the background file reader worker thread.
   */
  void stop() {
    file_reader_.stop();
  }

  /**
   * @brief Appends an audio file to the playlist and activates file mode.
   * @param path Valid filesystem path pointing to an audio file (.wav, .flac).
   */
  void load_file(const std::filesystem::path& path) {
    if (file_reader_.append_file(path)) {
      use_file_.store(true, std::memory_order_relaxed);
    }
  }

  /**
   * @brief Queues @p path to play right after the current file.
   *
   * Bound to Shift+Enter in the GUI file path field.
   * @param path Filesystem path to an audio file.
   */
  void play_file_next(const std::filesystem::path& path) {
    if (file_reader_.insert_file_next(path)) {
      use_file_.store(true, std::memory_order_relaxed);
    }
  }

  /**
   * @brief Abandons the current file and plays @p path immediately.
   *
   * Bound to Ctrl+Enter in the GUI file path field.
   * @param path Filesystem path to an audio file.
   */
  void play_file_now(const std::filesystem::path& path) {
    if (file_reader_.play_file_now(path)) {
      use_file_.store(true, std::memory_order_relaxed);
    }
  }

  /**
   * @brief Path of the file currently being decoded, empty when idle.
   *
   * Retains the last played path after the playlist drains.
   */
  [[nodiscard]] std::string current_file() const {
    return file_reader_.current_file();
  }

  /**
   * @brief Clears pending playlist items and immediately reverts to mic mode.
   */
  void clear_files() {
    file_reader_.clear_playlist();
    use_file_.store(false, std::memory_order_relaxed);
  }

  /**
   * @brief Explicitly switches between file stream and live microphone.
   * @param enabled If true, file is favored; if false, mic is used.
   */
  void set_use_file(bool enabled) noexcept {
    use_file_.store(enabled, std::memory_order_relaxed);
  }

  /**
   * @brief Retrieves active input block for the current real-time period.
   *
   * Inquires the non-blocking ring buffer if use_file_ is set. When a block
   * is found, marks its status as Garbage so the disk thread can overwrite
   * it, and returns a span over the decoded data. If an underrun occurs or
   * use_file_ is false, hw_in is returned immediately.
   *
   * @param hw_in Raw hardware input buffer span from audio driver.
   * @return Active input span for the pipeline.
   */
  std::span<const SampleType> next_block(
      std::span<const SampleType> hw_in) override {
    if (use_file_.load(std::memory_order_relaxed)) {
      auto* block = file_reader_.next_block();
      if (block != nullptr) {
        const SampleType* ptr = nullptr;
        if constexpr (std::same_as<SampleType, float>) {
          ptr = block->float_data.data();
        } else {
          ptr = block->q15_data.data();
        }
        // Mark buffer block for reclamation by background thread.
        // Release ordering pairs with the worker's acquiring load in
        // read_buffers(), which pops Garbage slots off the ring.
        block->status.store(audio_file_reader::Status::Garbage,
                            std::memory_order_release);
        return std::span<const SampleType>(ptr, hw_in.size());
      }
    }
    // Fallback to physical hardware capture (microphone)
    return hw_in;
  }

 private:
  audio_file_reader file_reader_;      ///< Disk reader background thread
  std::atomic<bool> use_file_{false};  ///< Multiplexing selector flag
};

}  // namespace dsp

#endif  // AUDIO_SOURCE_H
