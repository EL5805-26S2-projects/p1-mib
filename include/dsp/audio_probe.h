/**
 * @file audio_probe.h
 * @brief Lock-free tapping stage for non-intrusive signal visualization.
 * @version v0.4.0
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

#ifndef AUDIO_PROBE_H
#define AUDIO_PROBE_H

#include <algorithm>
#include <atomic>
#include <cstring>
#include <vector>

#include "core/audio_processor.h"

namespace dsp {

/**
 * @class audio_probe
 * @brief Lock-free inspection tap bridging audio callbacks and UI widgets.
 *
 * Single Responsibility: Non-intrusively copy streaming audio frames
 * into an internal circular buffer and expose them to concurrent reader
 * threads (such as Qt visualizers) without modifying audio or blocking.
 *
 * @tparam SampleType Sample representation (`float` or `q15_t`).
 */
template <SampleConcept SampleType>
class audio_probe final : public audio_processor<SampleType> {
 public:
  /**
   * @brief Constructs an audio probe with a preallocated reservoir.
   * @param capacity Total number of historical samples preserved.
   */
  explicit audio_probe(std::size_t capacity = 4096)
      : buffer_(capacity, static_cast<SampleType>(0)), capacity_(capacity) {}

  ~audio_probe() override = default;

  /**
   * @brief Resets the internal index pointer to zero.
   */
  void reset() override {
    write_idx_.store(0, std::memory_order_relaxed);
  }

  /**
   * @brief Real-time tap callback.
   * @param in Read-only view over incoming samples.
   * @param out Writable view over outgoing samples.
   */
  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override {
    if (in.data() != out.data()) {
      std::memcpy(out.data(), in.data(), in.size_bytes());
    }

    // Lock-free circular write (Single Producer)
    std::size_t curr_idx = write_idx_.load(std::memory_order_relaxed);
    for (std::size_t i = 0; i < in.size(); ++i) {
      buffer_[(curr_idx + i) % capacity_] = in[i];
    }
    write_idx_.store((curr_idx + in.size()) % capacity_,
                     std::memory_order_release);
  }

  /**
   * @brief Extracts the latest N samples into a float destination buffer.
   * @note Invoked exclusively from the GUI visualization thread.
   * @param dest Output destination span allocated by the visualizer.
   */
  void pull_latest(std::span<float> dest) const {
    std::size_t end_idx = write_idx_.load(std::memory_order_acquire);
    std::size_t count = std::min(dest.size(), capacity_);
    std::size_t start_idx = (end_idx + capacity_ - count) % capacity_;

    for (std::size_t i = 0; i < count; ++i) {
      SampleType val = buffer_[(start_idx + i) % capacity_];
      if constexpr (std::same_as<SampleType, float>) {
        dest[i] = val;
      } else {
        dest[i] = fixed_point::to_float(val);
      }
    }
  }

  /**
   * @brief Returns the circular capacity of the reservoir.
   */
  [[nodiscard]] std::size_t capacity() const noexcept {
    return capacity_;
  }

 protected:
  /**
   * @brief Resets circular write indices upon stream preparation.
   */
  void on_prepare([[maybe_unused]] std::size_t sample_rate,
                  [[maybe_unused]] std::size_t max_block_size) override {
    reset();
  }

 private:
  std::vector<SampleType> buffer_;
  const std::size_t capacity_;
  std::atomic<std::size_t> write_idx_{0};
};

}  // namespace dsp

#endif  // AUDIO_PROBE_H
