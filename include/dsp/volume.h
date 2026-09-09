/**
 * @file volume.h
 * @brief Gain stage with dB interface — fully implemented reference stage.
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

#ifndef VOLUME_H
#define VOLUME_H

#include <atomic>
#include <span>

#include "core/audio_processor.h"
#include "core/audio_types.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Named constants for the volume stage
// ---------------------------------------------------------------------------

/// Minimum gain in decibels.  Below this level the signal is muted.
/// -60 dB corresponds to a linear gain of 0.001 — effectively silence.
static constexpr float VOLUME_MIN_DB = -60.0f;

/// Maximum gain in decibels.  +12 dB = linear gain of ~3.98.
/// Louder values risk clipping the output, so we refuse them at the API.
static constexpr float VOLUME_MAX_DB = 12.0f;

/// Default gain in decibels: 0 dB = unity gain (no amplification).
static constexpr float VOLUME_DEFAULT_DB = 0.0f;

// ---------------------------------------------------------------------------
// Primary template — declared, never defined.
//
// Only the two explicit specialisations below exist.  Instantiating
// volume<T> with any other type produces a compile-time error pointing
// here, rather than an obscure link failure.
//
// This is deliberately stronger than the SampleConcept constraint alone:
// the concept checks the interface, this guarantees an implementation
// actually exists.
// ---------------------------------------------------------------------------

/**
 * @class volume
 * @brief Gain stage with decibel interface, bypass support, and type-safe
 *        specialisations for @c float and @c q15_t.
 *
 * @details
 * This class is the **reference implementation** for the course.  Study it
 * before writing your own @c audio_processor subclasses — it demonstrates
 * every pattern you are expected to follow:
 *
 *   - Inheriting from @c audio_processor<SampleType>.
 *   - Implementing the @c prepare() / @c process() / @c reset() lifecycle.
 *   - Providing a bypass flag via @c set_enabled().
 *   - Separating parameter update (@c set_gain_db) from the real-time path
 *     (@c process), so no expensive computation (@c std::pow) ever runs in
 *     the audio callback.
 *   - Using @c std::atomic for parameters shared between the GUI thread and
 *     the real-time audio thread.
 *   - Using explicit template specialisation to give floating-point and
 *     fixed-point sample types genuinely different implementations.
 *
 * @par Template specialisation
 * The primary template above has no definition.  Only these exist:
 *   - @c volume<float>   — multiplies each sample by a @c float gain factor.
 *   - @c volume<q15_t>   — applies gain via saturating Q1.15 multiplication.
 *   - @c volume<anything_else> — compile error.
 *
 * Because these are *full class* specialisations, each is an ordinary
 * concrete class: its members are defined in @c src/dsp/volume.cpp with no
 * @c template<> prefix and need no explicit instantiation.
 *
 * @par Gain units
 * @c set_gain_db() accepts decibels.  The linear factor is computed once,
 *
 *   linear_gain = 10^(dB / 20)
 *
 * and stored.  The @c process() hot path then only multiplies.
 *
 * @tparam SampleType  Must be @c float or @c dsp::q15_t.
 */
template <SampleConcept SampleType>
class volume;  // Primary template — no definition.  See below.

// ===========================================================================
// Explicit specialisation for float
// ===========================================================================

/**
 * @brief Floating-point specialisation of the volume stage.
 *
 * Each output sample is computed as @c out[n] = linear_gain_ * in[n].
 */
template <>
class volume<float> final : public audio_processor<float> {
 public:
  /// @brief Constructs a unity-gain (0 dB), enabled volume stage.
  volume();
  ~volume() override = default;

  /**
   * @brief Applies the current gain to every sample in the block.
   *
   * When the stage is disabled, input is copied to output unchanged.
   * Real-time safe: only multiplications and a conditional memcpy.
   */
  void process(std::span<const float> in, std::span<float> out) override;

  /// @brief Resets gain to unity (0 dB) without releasing memory.
  void reset() override;

  /**
   * @brief Sets the gain in decibels.  Thread-safe.
   *
   * @p db is clamped to [VOLUME_MIN_DB, VOLUME_MAX_DB] before conversion,
   * to avoid extreme gains that could damage speakers.  The dB → linear
   * conversion happens here, off the real-time path.
   *
   * @param db  Desired gain in decibels.
   */
  void set_gain_db(float db);

  /**
   * @brief Enables or disables this stage.  Thread-safe.
   * @param enabled  @c true to apply gain; @c false to bypass.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// @brief Returns whether the stage is currently active.
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  /// Resets gain stage state when stream parameters are configured.
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// Linear gain factor — updated from the GUI thread.
  std::atomic<float> linear_gain_;

  /// Bypass flag — when false, process() is a no-op passthrough.
  ///
  /// Unlike every other stage, volume ships ENABLED because it is the
  /// completed reference implementation.  It is the only audible effect
  /// in a freshly-cloned repository.
  std::atomic<bool> enabled_;
};

// ===========================================================================
// Explicit specialisation for q15_t
// ===========================================================================

/**
 * @brief Fixed-point specialisation of the volume stage.
 *
 * Each output sample is @c out[n] = apply_gain_q15(gain_, in[n]).
 *
 * @par Two Q formats, on purpose
 * Samples are Q1.15, range [-1.0, 1.0) — correct for a normalised signal,
 * but useless for a gain coefficient above unity.  The gain is therefore
 * stored as @c gain_q12_t (Q4.12, range [-8.0, 8.0)), which comfortably
 * holds VOLUME_MAX_DB = +12 dB ≈ 3.98.  Choosing a Q format per quantity
 * according to its dynamic range is standard fixed-point practice.
 *
 * @par This stage accepts exactly the same dB range as volume<float>
 * Both specialisations clamp to [VOLUME_MIN_DB, VOLUME_MAX_DB].  Amplifying
 * past full scale clips in either arithmetic — the difference is only
 * WHERE.  @c apply_gain_q15() saturates here, at this stage boundary, and
 * the over-range information is destroyed on the spot.  A float pipeline
 * carries the same over-range sample forward intact and clips only at the
 * output converter, so a later attenuation stage can still recover it.
 *
 * Feeding a loud signal through this stage at +12 dB and comparing the
 * result against the float build is the most direct way to hear what
 * fixed-point saturation costs.
 */
template <>
class volume<q15_t> final : public audio_processor<q15_t> {
 public:
  /// @brief Constructs a unity-gain (0 dB), enabled volume stage.
  volume();
  ~volume() override = default;

  /**
   * @brief Applies Q1.15 saturating gain to every sample in the block.
   *
   * Uses @c dsp::fixed_point::mul_q15, which handles the Q15_MIN × Q15_MIN
   * overflow case and rounds before the right-shift.
   */
  void process(std::span<const q15_t> in, std::span<q15_t> out) override;

  void reset() override;

  /**
   * @brief Sets the gain in decibels.  Thread-safe.
   *
   * Clamped to [VOLUME_MIN_DB, VOLUME_MAX_DB] — the same range as the
   * float specialisation.  Gains above 0 dB will saturate loud samples;
   * that is intended behaviour, not a defect.
   *
   * @param db  Desired gain in decibels.
   */
  void set_gain_db(float db);

  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  /// Resets gain stage state when stream parameters are configured.
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// Q4.12 gain coefficient — updated atomically from the GUI thread.
  /// Note the format differs from the sample format; see the class note.
  std::atomic<gain_q12_t> gain_;

  /// Bypass flag.  See the note on volume<float>::enabled_.
  std::atomic<bool> enabled_;
};

}  // namespace dsp

#endif  // VOLUME_H
