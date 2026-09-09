/**
 * @file audio_pipeline.h
 * @brief Composite DSP execution pipeline.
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

#ifndef AUDIO_PIPELINE_H
#define AUDIO_PIPELINE_H

#include <cstring>
#include <memory>
#include <vector>

#include "audio_processor.h"
#include "core/aligned_vector.h"

namespace detail {

/// Stateless allocator that aligns every allocation to @p Align bytes.
/// Plug-in replacement for std::allocator; required for AVX2 load/store
/// intrinsics (_mm256_load_ps / _mm256_store_ps) on pipeline scratchpads.
template <typename T, std::size_t Align = 64>
struct aligned_allocator {
  using value_type = T;
  T* allocate(std::size_t n) {
    void* p = nullptr;
    if (::posix_memalign(&p, Align, n * sizeof(T)) != 0)
      throw std::bad_alloc{};
    return static_cast<T*>(p);
  }
  void deallocate(T* p, std::size_t) noexcept {
    std::free(p);
  }
  template <typename U>
  struct rebind {
    using other = aligned_allocator<U, Align>;
  };
};

}  // namespace detail

namespace dsp {

/**
 * @class audio_pipeline
 * @brief Composite processor executing an arbitrary DSP chain in series.
 *
 * Implements the Composite Pattern over audio_processor<SampleType>.
 * Single Responsibility: Own the linear chain of digital signal
 * processing stages and manage the intermediate preallocated ping-pong
 * memory required for multi-stage filtering.
 *
 * @tparam SampleType Sample representation (`float` or `q15_t`).
 */
template <SampleConcept SampleType>
class audio_pipeline final : public audio_processor<SampleType> {
 public:
  audio_pipeline() = default;
  ~audio_pipeline() override = default;

  /**
   * @brief Appends a DSP processing stage to the execution chain.
   * @param stage Shared pointer to an audio_processor<SampleType>.
   */
  void add_stage(std::shared_ptr<audio_processor<SampleType>> stage) {
    if (stage) {
      stages_.push_back(stage);
    }
  }

  /**
   * @brief Resets filter states and delay lines across all stages.
   */
  void reset() override {
    for (auto& stage : stages_) {
      stage->reset();
    }
  }

  /**
   * @brief Real-time stream processing loop.
   *
   * Daisy-chains processing stages through the scratchpad buffer.
   * If no stages are present, it copies in directly to out.
   *
   * @param in Input audio block view.
   * @param out Output destination audio block view.
   */
  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override {
    if (stages_.empty()) {
      std::memcpy(out.data(), in.data(), in.size_bytes());
      return;
    }

    // Primary stage reads directly from original input
    stages_[0]->process(in, out);

    // Subsequent stages daisy-chain via the scratchpad
    for (std::size_t i = 1; i < stages_.size(); ++i) {
      std::memcpy(scratchpad_.data(), out.data(), in.size_bytes());
      stages_[i]->process(
          std::span<const SampleType>(scratchpad_.data(), in.size()), out);
    }
  }

  /**
   * @brief Returns the total number of registered processing stages.
   */
  [[nodiscard]] std::size_t size() const noexcept {
    return stages_.size();
  }

 protected:
  /**
   * @brief Allocates ping-pong memory and propagates stream geometry.
   * @param sample_rate Hardware sampling rate in Hertz.
   * @param max_block_size Maximum callback period frame capacity.
   */
  void on_prepare(std::size_t sample_rate,
                  std::size_t max_block_size) override {
    scratchpad_.resize(max_block_size, static_cast<SampleType>(0));
    for (auto& stage : stages_) {
      stage->prepare(sample_rate, max_block_size);
    }
  }

 private:
  std::vector<std::shared_ptr<audio_processor<SampleType>>> stages_;
  core::vector64<SampleType> scratchpad_;
};

}  // namespace dsp

#endif  // AUDIO_PIPELINE_H
