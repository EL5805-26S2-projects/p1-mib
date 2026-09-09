/**
 * @file audio_file_reader.h
 * @brief Background worker thread for asynchronous audio file decoding.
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

#ifndef AUDIO_FILE_READER_H
#define AUDIO_FILE_READER_H

#include <sndfile.h>

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <list>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/audio_types.h"
#include "core/prealloc_ringbuffer.h"

namespace dsp {

/**
 * @class audio_file_reader
 * @brief Asynchronous file player feeding real-time audio processing threads.
 *
 * @details Reads audio files from disk using libsndfile inside a dedicated
 * background worker thread, performs software sample-rate conversion via linear
 * phase interpolation, downmixes multi-channel streams into mono, and enqueues
 * pre-quantized frames into a preallocated circular queue.
 *
 * @par Memory and Thread Safety Architecture
 * Real-time audio threads cannot perform blocking disk I/O, lock traditional
 * mutexes, or make dynamic heap allocations without risking buffer underruns
 * (xruns). To guarantee deterministic real-time behavior:
 * - The disk decoding loop runs exclusively in a low-priority worker thread.
 * - Audio blocks are preallocated during initialization.
 * - Communication between the reader thread and real-time processing threads
 *   occurs over a lock-free Single-Producer Single-Consumer (SPSC) protocol
 *   using atomic lifecycle states per block.
 */
class audio_file_reader {
 public:
  /**
   * @enum Status
   * @brief State machine indicator governing individual circular buffer slots.
   */
  enum class Status {
    ReadyToPlay,  ///< Slot contains valid, decoded, resampled audio frames.
    Playing,      ///< Slot is currently being consumed by the audio thread.
    Garbage       ///< Slot data has been consumed; ready for disk overwrite.
  };

  /**
   * @struct file_block
   * @brief Preallocated fixed-size dual-representation audio frame buffer.
   *
   * Houses both IEEE single-precision floating-point samples and saturated
   * Q1.15 fixed-point integers to avoid conversions in real-time callbacks.
   */
  struct file_block {
    /// Lifecycle synchronization flag.
    ///
    /// Atomic because three threads touch it: the worker publishes
    /// ReadyToPlay, the audio thread claims ReadyToPlay -> Playing, and
    /// an abort may force ReadyToPlay -> Garbage concurrently with that
    /// claim.  The claim is a compare-exchange so exactly one of those
    /// two wins; see next_block() and discard_pending_blocks().
    std::atomic<Status> status{Status::Garbage};
    std::vector<float> float_data;  ///< Decoded IEEE 754 float samples
    std::vector<q15_t> q15_data;    ///< Pre-quantized Q1.15 fixed-point samples

    /**
     * @brief Default constructor creating an uninitialized, empty block.
     */
    file_block() = default;

    /**
     * @brief Constructs a block preallocating frame capacities.
     * @param size Exact number of frames per audio callback period.
     */
    explicit file_block(std::size_t size)
        : status(Status::Garbage), float_data(size, 0.0f), q15_data(size, 0) {}

    /**
     * @brief Copy constructor copying sample buffers and atomic states.
     * @param other Instance to copy from.
     */
    file_block(const file_block& other)
        : status(other.status.load(std::memory_order_relaxed)),
          float_data(other.float_data),
          q15_data(other.q15_data) {}

    /**
     * @brief Copy assignment operator ensuring deep data duplication.
     * @param other Instance to copy from.
     * @return Reference to self.
     */
    file_block& operator=(const file_block& other) {
      if (this != &other) {
        status.store(other.status.load(std::memory_order_relaxed),
                     std::memory_order_relaxed);
        float_data = other.float_data;
        q15_data = other.q15_data;
      }
      return *this;
    }

    /**
     * @brief Move constructor transferring buffer ownership.
     *
     * Hand-written because std::atomic is neither copyable nor movable,
     * so the compiler cannot default this.  The status is relocated with
     * a relaxed load/store; moves only happen during (re)allocation in
     * init(), never while streaming.
     */
    file_block(file_block&& other) noexcept
        : status(other.status.load(std::memory_order_relaxed)),
          float_data(std::move(other.float_data)),
          q15_data(std::move(other.q15_data)) {}

    /**
     * @brief Move assignment operator transferring buffer ownership.
     *
     * Hand-written for the same reason as the move constructor.
     */
    file_block& operator=(file_block&& other) noexcept {
      if (this != &other) {
        status.store(other.status.load(std::memory_order_relaxed),
                     std::memory_order_relaxed);
        float_data = std::move(other.float_data);
        q15_data = std::move(other.q15_data);
      }
      return *this;
    }

    /**
     * @brief Resizes internal sample vectors and resets status to Garbage.
     * @param size Target frame length.
     */
    void resize(std::size_t size) {
      status.store(Status::Garbage, std::memory_order_relaxed);
      float_data.assign(size, 0.0f);
      q15_data.assign(size, 0);
    }

    /**
     * @brief Returns the frame capacity of the allocated block.
     * @return Number of frames stored in this block.
     */
    [[nodiscard]] std::size_t size() const noexcept {
      return float_data.size();
    }
  };

  /**
   * @brief Constructs an idle, unconfigured audio file reader instance.
   */
  audio_file_reader();

  /**
   * @brief Destructor. Halts worker threads and releases open file handles.
   */
  ~audio_file_reader();

  // Prevent copy semantics to avoid duplicate file decoders and thread handles
  audio_file_reader(const audio_file_reader&) = delete;
  audio_file_reader& operator=(const audio_file_reader&) = delete;

  /**
   * @brief Configures internal buffer capacities and target sampling
   * parameters.
   *
   * @warning Must be invoked prior to calling start() and never inside
   * real-time audio threads, as vector allocations occur here.
   *
   * @param block_size Number of audio frames per hardware period.
   * @param sampling_rate Target system sampling frequency in Hertz.
   * @param buffer_blocks Total number of preallocated blocks in ring buffer.
   */
  void init(std::size_t block_size, std::size_t sampling_rate,
            std::size_t buffer_blocks = 10);

  /**
   * @brief Spawns the asynchronous background worker thread.
   */
  void start();

  /**
   * @brief Requests worker thread termination, joins it, and cleans state.
   */
  void stop();

  /**
   * @brief Enqueues an audio file path to the internal playback playlist.
   *
   * Thread-safe; protected by a standard mutex in the control plane.
   *
   * @param file Valid filesystem path pointing to an audio file.
   * @return true if file exists on disk and was enqueued, false otherwise.
   */
  bool append_file(const std::filesystem::path& file);

  /**
   * @brief Inserts a file at the FRONT of the playlist ("play next").
   *
   * The file currently playing finishes normally; @p file starts
   * immediately afterwards, ahead of anything already queued.
   *
   * @param file Valid filesystem path pointing to an audio file.
   * @return true if the file exists on disk and was enqueued.
   */
  bool insert_file_next(const std::filesystem::path& file);

  /**
   * @brief Abandons the current file and starts @p file immediately.
   *
   * Inserts at the front of the playlist, then raises the abort flag.  The
   * worker thread closes the active decoder and discards already-decoded
   * blocks on its next iteration, then opens @p file.
   *
   * @par Expected gap
   * Up to one polling period (half a block, a few ms) before the abort is
   * noticed, plus at most one block of the abandoned file that the audio
   * thread had already claimed.
   *
   * @note libsndfile is never touched from the calling thread; see the
   *       abort protocol documented on abort_requested_.
   *
   * @param file Valid filesystem path pointing to an audio file.
   * @return true if the file exists on disk and was enqueued.
   */
  bool play_file_now(const std::filesystem::path& file);

  /**
   * @brief Flushes pending playlist items and closes the active file decoder.
   *
   * When the worker thread is running the close is delegated to it via the
   * abort flag rather than performed here, because closing the SNDFILE*
   * from this thread would race with sf_readf_float() on the worker.
   */
  void clear_playlist();

  /**
   * @brief Path of the file currently being decoded, or empty when idle.
   *
   * Retains the last played path after the playlist drains, so a GUI can
   * keep displaying it.  Thread-safe.
   *
   * @warning Briefly locks a mutex; never call from the audio thread.
   */
  [[nodiscard]] std::string current_file() const;

  /**
   * @brief Fetches the next available decoded block from the real-time thread.
   *
   * Performs a lock-free linear scan of the preallocated circular buffer for
   * a slot marked Status::ReadyToPlay. When found, marks the slot as
   * Status::Playing and returns its pointer.
   *
   * @note This method is wait-free, non-blocking, and allocation-free.
   * @return Pointer to valid file_block, or nullptr if underrun occurs.
   */
  file_block* next_block();

  /**
   * @brief Checks whether an audio file is actively being read and played.
   * @return true if currently decoding and playing, false otherwise.
   */
  [[nodiscard]] bool is_playing() const noexcept {
    return playing_file_.load(std::memory_order_relaxed);
  }

 private:
  /**
   * @brief Continuous worker loop driving the background decoder thread.
   */
  void worker_loop();

  /**
   * @brief Inspects playlist, opening the next track when current finishes.
   */
  void check_files();

  /**
   * @brief Scans ring buffer and fills depleted slots from disk audio.
   */
  void read_buffers();

  /**
   * @brief Reads samples, computes mono downmix, and writes to target block.
   * @param block Reference to target storage slot to populate.
   */
  void read_block(file_block& block);

  /**
   * @brief Closes the active decoder.  WORKER THREAD ONLY (or after join).
   */
  void close_current_file();

  /**
   * @brief Marks every ReadyToPlay slot as Garbage.  WORKER THREAD ONLY.
   *
   * Uses compare-exchange so a block the audio thread has already claimed
   * (Playing) is left untouched and released normally.
   */
  void discard_pending_blocks();

  std::size_t block_size_{0};                    ///< Period size in frames
  std::size_t sample_rate_{0};                   ///< Target sampling rate (Hz)
  prealloc_ringbuffer<file_block> ring_buffer_;  ///< Lock-free block ring

  std::thread worker_thread_;         ///< Background worker thread handle
  std::atomic<bool> running_{false};  ///< Master thread termination flag

  std::list<std::filesystem::path> playlist_;  ///< Enqueued audio tracks
  /// Mutex guarding playlist_ and current_file_.  Mutable so the const
  /// accessor current_file() can lock it.
  mutable std::mutex playlist_mutex_;

  /**
   * @brief Request to abandon the current file, raised by any thread.
   *
   * @par Why a flag instead of closing the handle directly
   * clear_playlist() previously called sf_close() from the GUI thread while
   * the worker could be inside sf_readf_float() on the same SNDFILE*, which
   * is a use-after-free.  All libsndfile calls now happen on the worker
   * thread; other threads only raise this flag, which the worker consumes
   * at the top of worker_loop().
   *
   * Raising it does NOT clear the playlist, so play_file_now() can push its
   * file to the front first and have it picked up right after the abort.
   */
  std::atomic<bool> abort_requested_{false};

  /// Path of the file currently open, for GUI display.
  /// Guarded by playlist_mutex_.
  std::string current_file_;

  SNDFILE* file_handler_{nullptr};         ///< libsndfile opaque stream handle
  std::atomic<bool> playing_file_{false};  ///< Stream decoding indicator
  std::size_t current_file_sample_rate_{0};  ///< Native file sampling rate
  std::size_t current_file_channels_{0};     ///< Native file channel count

  std::vector<float> file_cache_;  ///< Interleaved native sample cache
  std::size_t cache_size_{0};      ///< Capacity of interleaved cache
};

}  // namespace dsp

#endif  // AUDIO_FILE_READER_H
