/**
 * @file audio_types.h
 * @brief Fundamental numeric types and fixed-point Q1.15 arithmetic routines.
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
 * modification, are permitted provided that the following conditions are
 * met:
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

#ifndef AUDIO_TYPES_H
#define AUDIO_TYPES_H

#include <algorithm>
#include <concepts>
#include <cstdint>
#include <limits>

namespace dsp {

/**
 * @typedef q15_t
 * @brief Signed two's complement 16-bit fixed-point type (Q1.15 format).
 *
 * In Q1.15 format the single integer bit is the sign bit, and the
 * remaining 15 bits represent the fractional part.  This yields the
 * representable range:
 *
 *   [-1.0,  1.0 - 2^(-15)]  =  [-32768, 32767]
 *
 * The quantisation step (resolution) is:
 *
 *   Q = 2^(-15) ≈ 3.0517578125e-5
 *
 * Note the asymmetry: +1.0 is NOT exactly representable.  The closest
 * value is 32767/32768 ≈ 0.999969.  This is a fundamental property of
 * two's complement fixed-point arithmetic and must be handled in every
 * saturation path.
 */
using q15_t = std::int16_t;

/**
 * @typedef gain_q12_t
 * @brief Signed 16-bit fixed-point in Q4.12 format, for gain coefficients.
 *
 * @par Why a second format?
 * Samples live in Q1.15, whose range is [-1.0, 1.0).  That is exactly right
 * for a normalised audio signal, but it makes Q1.15 useless for a gain
 * coefficient greater than unity: an amplifier needs to multiply by, say,
 * 3.98 (+12 dB), which simply is not representable.
 *
 * Q4.12 reallocates the same 16 bits: 3 magnitude bits plus sign, and 12
 * fractional bits, giving a range of [-8.0, 8.0) with a resolution of
 * 2^(-12) ≈ 2.44e-4.  Coarser than Q1.15, but coefficients do not need the
 * resolution that samples do.
 *
 * @par The general lesson
 * In fixed-point DSP the Q format is chosen per quantity according to its
 * expected dynamic range — signals, coefficients, and accumulators
 * frequently use three different formats in the same algorithm.  Using one
 * format everywhere is a beginner's mistake that either wastes resolution
 * or silently clips.
 *
 * @note Declared here in namespace @c dsp alongside @c q15_t, because it is
 *       a type used in class interfaces.  The associated constants and
 *       arithmetic live in @c dsp::fixed_point.
 */
using gain_q12_t = std::int16_t;

/**
 * @concept SampleConcept
 * @brief Constrains template parameters to the two supported sample types.
 *
 * Only @c float (IEEE 754 single precision) and @c q15_t (Q1.15 16-bit
 * fixed-point) are valid sample representations in this framework.
 * Attempting to instantiate any templated DSP class with another type
 * produces a clear compile-time error rather than silent misbehaviour.
 *
 * @par Design rationale
 * A C++20 concept is used instead of static_assert so that compilers
 * report a concise, actionable diagnostic that names the unsatisfied
 * constraint rather than a deep template instantiation trace.
 */
template <typename T>
concept SampleConcept = std::same_as<T, float> || std::same_as<T, q15_t>;

// -----------------------------------------------------------------------
// Q1.15 fixed-point arithmetic
// -----------------------------------------------------------------------

/**
 * @namespace dsp::fixed_point
 * @brief Saturating arithmetic and conversion helpers for Q1.15 samples.
 *
 * All functions in this namespace are constexpr or inline and produce
 * no heap allocations.  They are safe to call from real-time audio
 * threads.
 *
 * @par Q1.15 format recap
 * A Q1.15 integer @c n represents the real value:
 *
 *   x = n / Q15_SCALE   where  Q15_SCALE = 32768
 *
 * Multiplication of two Q1.15 values @c a and @c b yields a Q2.30
 * intermediate result.  To return to Q1.15 the product must be
 * right-shifted by 15 bits.  Because this shift truncates, a rounding
 * bias of 2^14 (half an LSB in the final Q1.15 format) is added before
 * the shift.
 */
namespace fixed_point {

// -----------------------------------------------------------------------
// Named constants — never use raw numeric literals in arithmetic code.
// -----------------------------------------------------------------------

/// Number of fractional bits in Q1.15 format.
static constexpr int Q15_FRACTIONAL_BITS = 15;

/// Denominator used to convert integer ↔ real:  real = integer / Q15_SCALE
static constexpr float Q15_SCALE = 32768.0f;

/// Maximum representable Q1.15 integer value (+1.0 − LSB).
static constexpr q15_t Q15_MAX = 32767;

/// Minimum representable Q1.15 integer value (−1.0 exactly).
static constexpr q15_t Q15_MIN = -32768;

/**
 * @brief Rounding bias added before right-shifting a Q2.30 product.
 *
 * When multiplying two Q1.15 numbers the raw 32-bit product is in
 * Q2.30 format.  Right-shifting by 15 would truncate (round toward
 * negative infinity), introducing a systematic bias.  Adding 2^14
 * before the shift implements unbiased round-half-up.
 *
 *   Q30_ROUND_BIAS = 2^(Q15_FRACTIONAL_BITS - 1) = 2^14 = 0x4000
 */
static constexpr std::int32_t Q30_ROUND_BIAS =
    1 << (Q15_FRACTIONAL_BITS - 1);  // 0x4000 = 16384

// -----------------------------------------------------------------------
// Q4.12 — a second fixed-point format, for COEFFICIENTS rather than samples
// -----------------------------------------------------------------------

/// Number of fractional bits in the Q4.12 coefficient format.
static constexpr int GAIN_FRACTIONAL_BITS = 12;

/// Denominator converting Q4.12 integer <-> real:  real = integer / GAIN_SCALE
static constexpr float GAIN_SCALE = 4096.0f;

/// Maximum representable Q4.12 value (~+7.9998).
static constexpr gain_q12_t GAIN_MAX = 32767;

/// Minimum representable Q4.12 value (-8.0 exactly).
static constexpr gain_q12_t GAIN_MIN = -32768;

/// Rounding bias for the Q4.12 -> Q1.15 shift: 2^(GAIN_FRACTIONAL_BITS - 1).
static constexpr std::int32_t GAIN_ROUND_BIAS =
    1 << (GAIN_FRACTIONAL_BITS - 1);  // 0x800 = 2048

// -----------------------------------------------------------------------
// Conversion functions
// -----------------------------------------------------------------------

/**
 * @brief Converts a real value in [-1.0, 1.0] to its Q1.15 integer.
 *
 * Values outside [-1.0, 1.0] are saturated to [Q15_MIN, Q15_MAX].
 * Round-half-away-from-zero is applied to minimise DC bias.
 *
 * @param val  Real-valued sample (IEEE 754 single precision).
 * @return     Saturated Q1.15 integer representation.
 */
[[nodiscard]] constexpr q15_t to_q15(float val) noexcept {
  // Scale to the Q1.15 integer range.
  // Note: Q15_SCALE = 32768, but Q15_MAX = 32767.
  // +1.0f * 32768 = 32768 which exceeds Q15_MAX, hence the
  // saturation check below is essential.
  float scaled = val * Q15_SCALE;

  if (scaled >= static_cast<float>(Q15_MAX))
    return Q15_MAX;
  if (scaled <= static_cast<float>(Q15_MIN))
    return Q15_MIN;

  // Round-half-away-from-zero.
  return static_cast<q15_t>(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

/**
 * @brief Converts a Q1.15 integer to its real floating-point value.
 *
 * The result lies in [-1.0, 1.0 - 2^(-15)].
 *
 * @param val  Q1.15 integer sample.
 * @return     Real-valued equivalent.
 */
[[nodiscard]] constexpr float to_float(q15_t val) noexcept {
  return static_cast<float>(val) / Q15_SCALE;
}

// -----------------------------------------------------------------------
// Saturating arithmetic
// -----------------------------------------------------------------------

/**
 * @brief Saturating addition of two Q1.15 values.
 *
 * The intermediate sum is computed in 32-bit signed integer to detect
 * overflow before clamping back to the 16-bit range.
 *
 * @param a  First operand.
 * @param b  Second operand.
 * @return   Saturated Q1.15 sum.
 */
[[nodiscard]] inline q15_t add_q15(q15_t a, q15_t b) noexcept {
  std::int32_t sum =
      static_cast<std::int32_t>(a) + static_cast<std::int32_t>(b);
  return static_cast<q15_t>(std::clamp<std::int32_t>(sum, Q15_MIN, Q15_MAX));
}

/**
 * @brief Saturating subtraction of two Q1.15 values.
 *
 * @param a  Minuend.
 * @param b  Subtrahend.
 * @return   Saturated Q1.15 difference.
 */
[[nodiscard]] inline q15_t sub_q15(q15_t a, q15_t b) noexcept {
  std::int32_t diff =
      static_cast<std::int32_t>(a) - static_cast<std::int32_t>(b);
  return static_cast<q15_t>(std::clamp<std::int32_t>(diff, Q15_MIN, Q15_MAX));
}

/**
 * @brief Saturating multiplication of two Q1.15 values.
 *
 * @par Algorithm
 * 1. Promote both operands to 32-bit signed integer.
 * 2. Multiply: result is in Q2.30 format (30 fractional bits).
 * 3. Add rounding bias (Q30_ROUND_BIAS = 2^14) to round-half-up.
 * 4. Right-shift by 15 to return to Q1.15 format.
 *
 * @par Special case: Q15_MIN × Q15_MIN
 * (-32768) × (-32768) = 1073741824 = 2^30, which after the shift
 * gives 32768 — one above Q15_MAX.  This is the only case where
 * multiplication overflows, so it is handled explicitly by returning
 * Q15_MAX (saturated to +1.0 − LSB).
 *
 * @param a  First operand.
 * @param b  Second operand.
 * @return   Saturated Q1.15 product.
 */
/**
 * @brief Converts a real gain factor to Q4.12, saturating out of range.
 *
 * @param val  Real gain, expected in [-8.0, 8.0).
 * @return     Saturated Q4.12 coefficient.
 */
[[nodiscard]] constexpr gain_q12_t to_gain_q12(float val) noexcept {
  float scaled = val * GAIN_SCALE;
  if (scaled >= static_cast<float>(GAIN_MAX))
    return GAIN_MAX;
  if (scaled <= static_cast<float>(GAIN_MIN))
    return GAIN_MIN;
  return static_cast<gain_q12_t>(scaled >= 0.0f ? scaled + 0.5f
                                                : scaled - 0.5f);
}

/**
 * @brief Multiplies a Q1.15 sample by a Q4.12 gain, saturating the result.
 *
 * @par Algorithm
 * A Q1.15 value times a Q4.12 value yields a Q5.27 product:
 *
 *   sample = s / 2^15,  gain = g / 2^12
 *   product = (s * g) / 2^27
 *
 * To express that product back in Q1.15 (multiply by 2^15) the raw integer
 * product must be shifted right by 27 - 15 = 12 = GAIN_FRACTIONAL_BITS.
 * A rounding bias of 2^11 is added first, exactly as in mul_q15().
 *
 * @par Saturation is the point
 * Unlike mul_q15(), the result here routinely exceeds the Q1.15 range --
 * that is what a gain above unity means.  The final clamp is therefore not
 * an edge case but the normal path for loud signals, and it is where
 * fixed-point audio audibly clips.
 *
 * Note that this saturation happens at THIS stage boundary.  A float
 * pipeline would carry the same over-range value forward untouched and clip
 * only at the output converter, so a later attenuation could still recover
 * it.  Here the information is destroyed immediately.  This difference,
 * rather than any limit on representable gain, is the real distinction
 * between the two arithmetic modes.
 *
 * @param sample  Q1.15 audio sample.
 * @param gain    Q4.12 gain coefficient.
 * @return        Saturated Q1.15 result.
 */
[[nodiscard]] inline q15_t apply_gain_q15(q15_t sample,
                                          gain_q12_t gain) noexcept {
  std::int32_t prod =
      static_cast<std::int32_t>(sample) * static_cast<std::int32_t>(gain);
  prod += GAIN_ROUND_BIAS;
  prod >>= GAIN_FRACTIONAL_BITS;
  return static_cast<q15_t>(std::clamp<std::int32_t>(prod, Q15_MIN, Q15_MAX));
}

[[nodiscard]] inline q15_t mul_q15(q15_t a, q15_t b) noexcept {
  // Handle the single overflow case before the general path.
  if (a == Q15_MIN && b == Q15_MIN) {
    return Q15_MAX;
  }
  std::int32_t prod =
      static_cast<std::int32_t>(a) * static_cast<std::int32_t>(b);
  // Add rounding bias then shift from Q2.30 back to Q1.15.
  prod += Q30_ROUND_BIAS;
  return static_cast<q15_t>(prod >> Q15_FRACTIONAL_BITS);
}

}  // namespace fixed_point
}  // namespace dsp

#endif  // AUDIO_TYPES_H
