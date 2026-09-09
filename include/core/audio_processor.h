/**
 * @file audio_processor.h
 * @brief Pure abstract interface for all digital signal processing units.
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

#ifndef AUDIO_PROCESSOR_H
#define AUDIO_PROCESSOR_H

#include <cstddef>
#include <span>

#include "audio_types.h"

namespace dsp {

/**
 * @class audio_processor
 * @brief Pure abstract base class (interface) for every DSP stage in the
 *        processing pipeline.
 *
 * @details
 * This class defines the contract that every digital signal processing
 * block must satisfy so it can be inserted into an @c audio_pipeline.
 * It follows the **Template Method** and **Strategy** design patterns:
 * the pipeline calls the three virtual methods in a well-defined order
 * and each concrete subclass supplies its own algorithm.
 *
 * @par Lifecycle
 * Every processor goes through the following state transitions:
 *
 *  1. **Construction** — object is created; no audio parameters are
 *     known yet.
 *  2. **prepare()** — called once (or whenever the stream format
 *     changes) with the hardware sample rate and maximum block size.
 *     Implementations must allocate any internal buffers here.
 *     @warning Never allocate inside @c process(); real-time threads
 *     must not call @c new or @c delete.
 *  3. **process()** — called repeatedly from the real-time audio
 *     callback with a block of input samples; must write the same
 *     number of samples to the output span.
 *  4. **reset()** — clears all internal state (delay lines, filter
 *     memories, accumulators) without releasing memory.  Called when
 *     the stream is interrupted or the user presses "stop".
 *
 * @par Real-time constraints
 * @c process() is invoked from a real-time audio thread.  Concrete
 * implementations MUST NOT:
 *   - allocate or free heap memory,
 *   - acquire any mutex or lock,
 *   - perform blocking I/O (file, socket, console),
 *   - call any function that may block or have unbounded execution time.
 *
 * @par Single Responsibility Principle
 * Each subclass is responsible for exactly one DSP operation.  Side
 * effects (e.g., writing to a visualisation buffer) are acceptable only
 * if they are lock-free and non-blocking.
 *
 * @par Bypass pattern
 * Concrete processors that support runtime bypass MUST check an
 * @c enabled_ flag at the top of @c process() and fall back to a
 * simple passthrough (memcpy from @p in to @p out) when disabled.
 * See @c dsp::volume for a fully worked example.
 *
 * @par Project-wide template convention
 * Because @c SampleConcept admits exactly two types, every DSP template in
 * this project declares its interface in a header and defines it in a
 * matching @c .cpp, ending with explicit instantiations:
 *
 * @code
 *   template class foo<float>;
 *   template class foo<q15_t>;
 * @endcode
 *
 * This is applied uniformly to @c biquad, @c cascade, @c volume,
 * @c equalizer, @c delay_line and @c pitch_detector.  It keeps headers
 * readable, gives students a @c .cpp to work in rather than editing
 * headers, and compiles each template body once instead of once per
 * translation unit.
 *
 * The one exception is @c dsp::prealloc_ringbuffer, which is genuinely
 * generic over its element type and therefore has no finite instantiation
 * set — it must remain header-only.  Trivial one-line accessors (atomic
 * getters, size queries) also stay inline, as they would in any
 * non-template class.
 *
 * @tparam SampleType  Sample representation.  Constrained by
 *                     @c SampleConcept to @c float or @c q15_t.
 */
template <SampleConcept SampleType>
class audio_processor {
 public:
  virtual ~audio_processor() = default;

  /**
   * @brief Configures stream geometry and records state before streaming.
   *
   * Enforces the Non-Virtual Interface (NVI) pattern: updates the base
   * geometry parameters and invokes @c on_prepare() for subclass setup.
   *
   * @param sample_rate     Hardware sampling frequency in Hz.
   * @param max_block_size  Maximum number of frames per callback period.
   */
  void prepare(std::size_t sample_rate, std::size_t max_block_size) {
    sample_rate_ = sample_rate;
    max_block_size_ = max_block_size;
    on_prepare(sample_rate, max_block_size);
  }

  /// @brief Returns the configured hardware sampling frequency in Hz.
  [[nodiscard]] std::size_t sample_rate() const noexcept {
    return sample_rate_;
  }

  /// @brief Returns the maximum period buffer capacity in frames.
  [[nodiscard]] std::size_t max_block_size() const noexcept {
    return max_block_size_;
  }

  /**
   * @brief Processes one block of audio in real time.
   *
   * @param in   Read-only view over @c in.size() input samples.
   * @param out  Writable view over @c out.size() output samples.
   *             Implementations must write exactly @c in.size() samples.
   *
   * @pre  @c in.size() == @c out.size()
   * @pre  @c prepare() has been called at least once before the first
   *       invocation of @c process().
   * @pre  Neither @p in nor @p out is empty.
   * @note This method is called from a real-time thread.  See class
   *       documentation for the list of forbidden operations.
   */
  virtual void process(std::span<const SampleType> in,
                       std::span<SampleType> out) = 0;

  /**
   * @brief Resets all internal state to its post-prepare() condition.
   *
   * Clears delay lines, filter memories, and any accumulator without
   * releasing or reallocating memory.  Called when the stream is
   * paused or restarted.
   */
  virtual void reset() = 0;

 protected:
  /**
   * @brief Custom preparation hook for derived stages.
   *
   * Subclasses allocate memory or resize scratchpads here. Default
   * implementation is an intentional no-op for stages without buffers.
   *
   * @param sample_rate     Hardware sampling frequency in Hz.
   * @param max_block_size  Maximum number of frames per callback period.
   */
  virtual void on_prepare([[maybe_unused]] std::size_t sample_rate,
                          [[maybe_unused]] std::size_t max_block_size) {}

 private:
  /// Configured hardware sampling frequency; 0 indicates unconfigured.
  std::size_t sample_rate_{0};

  /// Maximum frames processed per callback; 0 indicates unconfigured.
  std::size_t max_block_size_{0};
};

}  // namespace dsp

#endif  // AUDIO_PROCESSOR_H
