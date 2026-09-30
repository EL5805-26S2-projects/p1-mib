/**
 * @file delay_line.h
 * @brief Time-delay and reverberation stage interface.
 * @version v0.5.0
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

#ifndef DELAY_LINE_H
#define DELAY_LINE_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/audio_processor.h"
#include "core/audio_types.h"
#include "core/prealloc_ringbuffer.h"

namespace dsp {

/// Maximum supported delay in milliseconds.
static constexpr float DELAY_MAX_MS = 2000.0f;

/// Minimum delay in milliseconds.
static constexpr float DELAY_MIN_MS = 1.0f;

/// Maximum feedback coefficient.
static constexpr float DELAY_ALPHA_MAX = 0.99f;

/// Minimum feedback coefficient.
static constexpr float DELAY_ALPHA_MIN = 0.0f;

/// Delay used until the GUI sends its first update, in milliseconds.
static constexpr float DELAY_DEFAULT_MS = 250.0f;

/// Feedback used until the GUI sends its first update; audible by design.
static constexpr float DELAY_ALPHA_DEFAULT = 0.5f;

/**
 * @brief Operating mode of the delay line.
 *
 * The enumerator order matches the mode selector of the GUI.
 */
enum class delay_mode : std::uint8_t {
  /// IIR echo: y[n] = beta x[n] + alpha y[n - tau], beta = 1 - alpha.
  /// Default mode; beta keeps the DC gain at exactly 1 (0 dB).
  echo_iir,
  /// FIR bounce: y[n] = x[n] + alpha x[n - tau], no feedback.
  bounce_fir,
};

namespace detail {

/**
 * @class delay_history
 * @brief Input and output histories of a delay line.
 *
 * Wraps two @c prealloc_ringbuffer instances that are always written
 * together, one sample at a time: past inputs x[n] (FIR mode) and past
 * outputs y[n] (IIR mode).  Keeping both up to date lets the mode change
 * at any time with a valid history.
 *
 * Memory is reserved only in allocate().  clear() is O(1): instead of
 * zeroing the buffers it forgets how many samples are valid, and reads
 * beyond that count return silence.  Every other member is real-time safe.
 */
template <SampleConcept SampleType>
class delay_history {
 public:
  /// Reserves room for @p capacity samples per history (non-real-time).
  void allocate(std::size_t capacity);

  /// Forgets the whole history; subsequent reads return silence.
  void clear() noexcept;

  /// Largest delay, in samples, that can be read.
  [[nodiscard]] auto capacity() const noexcept -> std::size_t;

  /// Input written @p delay samples ago (0 if unknown), 1 <= delay.
  [[nodiscard]] auto delayed_input(std::size_t delay) const noexcept
      -> SampleType;

  /// Output written @p delay samples ago (0 if unknown), 1 <= delay.
  [[nodiscard]] auto delayed_output(std::size_t delay) const noexcept
      -> SampleType;

  /// Appends the current input and output samples.
  void push(SampleType input, SampleType output) noexcept;

 private:
  [[nodiscard]] auto read(const prealloc_ringbuffer<SampleType>& history,
                          std::size_t delay) const noexcept -> SampleType;

  prealloc_ringbuffer<SampleType> inputs_;
  prealloc_ringbuffer<SampleType> outputs_;
  // Samples written since the last clear() (invariant: <= capacity()).
  std::size_t valid_{0};
};

}  // namespace detail

/**
 * @class delay_line
 * @brief Echo (IIR) and bounce (FIR) time-delay effect.
 *
 * Parameters (delay, alpha, mode, enabled) are atomics written by the GUI
 * thread and read once per block by the audio thread.  While disabled the
 * stage is a passthrough and its histories stay frozen; when it is enabled
 * again the audio thread clears them before the first processed block, so
 * no stale echo from before the bypass is heard.
 */
template <SampleConcept SampleType>
class delay_line final : public audio_processor<SampleType> {
 public:
  delay_line();
  ~delay_line() override = default;

  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;
  void reset() override;

  /**
   * @brief Sets the delay length in milliseconds. Thread-safe.
   */
  void set_delay_ms(float delay_ms);

  /**
   * @brief Sets the feedback gain. Thread-safe.
   */
  void set_alpha(float alpha);

  /**
   * @brief Enables or disables the delay effect.  Thread-safe.
   *
   * @param enabled  @c true to apply delay; @c false for passthrough.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /** @brief Returns whether the delay stage is currently active. */
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

  /**
   * @brief Selects the echo (IIR) or bounce (FIR) mode.  Thread-safe.
   *
   * Takes effect from the next processed block; the history is kept.
   */
  void set_mode(delay_mode mode) noexcept {
    mode_.store(mode, std::memory_order_relaxed);
  }

  /** @brief Returns the current operating mode. */
  [[nodiscard]] auto mode() const noexcept -> delay_mode {
    return mode_.load(std::memory_order_relaxed);
  }

 protected:
  /// Configures internal buffers using base stream geometry.
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// Applies the active mode to a non-empty block (audio thread only).
  void render_block(std::span<const SampleType> source,
                    std::span<SampleType> target);

  // Parameters shared with the GUI thread.
  std::atomic<float> delay_ms_{DELAY_DEFAULT_MS};
  std::atomic<float> alpha_{DELAY_ALPHA_DEFAULT};
  std::atomic<bool> enabled_{false};
  std::atomic<delay_mode> mode_{delay_mode::echo_iir};

  // Audio-thread state.
  detail::delay_history<SampleType> history_;
  bool was_enabled_{false};  // enabled during the previous block?
};

}  // namespace dsp

#endif  // DELAY_LINE_H
