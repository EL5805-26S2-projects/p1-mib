/**
 * @file equalizer.h
 * @brief Graphic/parametric equalizer stage — student implementation target.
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

/* Ecualizador gráfico paralelo de 10 bandas construido sobre dsp::filter_bank:
 * out = dry + sum_b (A_b - 1) * E_b(x), con una rama dry de ganancia unitaria.
 *
 * Generado por: Agentic de OpenCode
 * Guiado por: Mariano Mora
 * Razón guía: La estructura paralela con rama dry hace que la respuesta a 0 dB sea
 * exactamente una copia de la entrada (planicidad con 0.000 dB de error en lugar de
 * depender de la interferencia entre extractores) y que cada banda entregue exactamente
 * la ganancia pedida en su centro; al no ser una cascada, cada banda se aísla sin
 * distorsión de fase acumulada y la suma se reutiliza el arena SIMD y la ruta en tiempo
 * real ya validados del banco de filtros.
 */

#ifndef EQUALIZER_H
#define EQUALIZER_H

#include <array>
#include <atomic>
#include <cstddef>

#include "core/aligned_vector.h"
#include "core/audio_processor.h"
#include "dsp/cascade.h"
#include "dsp/filter_bank.h"

namespace dsp {

/// Number of equalizer bands exposed to the GUI (matches mainwindow.ui).
static constexpr std::size_t EQ_NUM_BANDS = 10;

/// Gain limits accepted by @c set_band_gain_db(), in decibels.
static constexpr float EQ_GAIN_MIN_DB = -20.0f;
static constexpr float EQ_GAIN_MAX_DB = 20.0f;

/// Centre frequency of every band: ISO 266 preferred values, one octave apart.
inline constexpr std::array<float, EQ_NUM_BANDS> EQ_BAND_FREQUENCY_HZ{
    31.5f,   63.0f,   125.0f,  250.0f,  500.0f,
    1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f};

/**
 * @brief Q of every band extractor.
 *
 * Not a taste decision: it is the value that makes one bank branch sound like
 * one band of a conventional octave graphic equalizer.  A +20 dB band was
 * compared against an RBJ peaking filter of Q = 1.4 (the usual choice for
 * octave-wide graphic bands), footprint measured relative to its own peak at
 * 1/4, 1/3, 1/2, 3/4, 1, 3/2 and 2 octaves from the centre:
 *
 * @verbatim
 *   peaking Q = 1.4 : -5.20 -7.05 -9.96 -12.96 -15.00 -17.45 -18.73 dB
 *   bank Q = 3.0    : -3.17 -4.64 -7.24 -10.26 -12.52 -15.65 -17.60 dB
 *   bank Q = 4.5    : -5.20 -7.10 -10.0 -13.0 -15.0 -17.5 -18.7 dB   (0.09 rms)
 *   bank Q = 6.0    : -7.14 -9.16 -12.10 -14.88 -16.59 -18.43 -19.26 dB
 *   bank Q = 12     : -11.99 -13.93 -16.30 -18.04 -18.86 -19.55 -19.80 dB
 * @endverbatim
 *
 * Q = 4.5 tracks the reference to within 0.09 dB rms over the whole footprint,
 * and its leakage into a neighbouring band's centre for a +20 dB boost is
 * +4.94 dB against the reference's +5.00 dB.  Lower Q turns the bands into a
 * broad tilt, higher Q into a resonant spike.
 *
 * @note The leak is measured as @f$ |1 + 9\,E_b @f$, not @f$ 1 + 9|E_b| @f$:
 * the bank sums complex branch outputs, so the quadrature leakage mostly
 * cancels against the dry branch instead of adding to it.  Ignoring that is
 * what makes the summed response look far hotter than it is.
 */
static constexpr float EQ_BAND_Q = 4.5f;

/// Duration of the enabled/disabled cross-fade, in milliseconds.
static constexpr float EQ_FADE_MS = 5.0f;

/**
 * @class equalizer
 * @brief Ten-band parallel graphic equalizer built on @c dsp::filter_bank.
 *
 * @details
 * The stage is a **sum of parallel branches**, not a cascade: each band owns
 * one band-pass *extractor* and the dry signal travels down a unity branch.
 * With @f$ A_b = 10^{g_b/20} @f$ the gain the user asked for in band @c b,
 *
 * @verbatim
 *   out = dry + sum_b (A_b - 1) * E_b(x)
 * @endverbatim
 *
 * where @f$ E_b @f$ has unit peak at its centre frequency.
 *
 * @par Why the dry branch makes the flat response exact
 * At @c 0 dB every @f$ A_b - 1 @f$ is *identically zero*, so the bank emits
 * the dry branch alone: the response is not "approximately flat", it is a
 * sample-for-sample copy of the input, which satisfies the ±1 dB flatness
 * requirement with 0.000 dB of error instead of relying on accidental
 * cancellation between overlapping filters.  Removing the dry branch and
 * summing ten unit-peak extractors instead yields @f$ 10 @f$ at 0 dB, i.e.
 * +20 dB, and any "flat by interference" scheme needs the extractors to sum
 * to one — which no set of smooth, peak-normalised, overlapping filters can
 * do (proof and measurements in @c equalizer.md §3).
 *
 * @par What a slider does
 * Band @c b scales its extractor by @f$ A_b - 1 \in [-0.9, +9] @f$, the
 * deviation of its own gain from unity, so @f$ +20 @f$ dB on one band raises
 * that band by exactly 20 dB (measured error < 0.001 dB) and leaves the rest
 * of the spectrum shaped like one band of a conventional graphic equalizer.
 *
 * @par Multi-band compromise
 * Ten overlapping adders cannot sum to a flat curve while each also reaches
 * its full ±20 dB, so settings that move several sliders at once land within
 * about 1 dB of a flat contour (±6 dB uniform measures +0.32..+6.04 dB,
 * -6 dB uniform -6.05..-0.04 dB, ±12 dB uniform -12.05..+1.63 dB), and a
 * *uniform* -20 dB setting bottoms out at -19.2 dB between two centres while a
 * *uniform* +20 dB setting reaches +20.08 dB.  Both are inherent to the
 * parallel topology, not to this implementation, and are measured in
 * @c equalizer.md §5.
 *
 * @par Threading
 * @c set_band_gain_db() runs on the GUI thread and only stores an atomic and
 * one clamped weight; @c process() runs on the audio thread and performs no
 * allocation, no locking and no transcendental function (see @c filter_bank
 * and @c volume for the canonical patterns).
 *
 * @par Fixed-point caveat
 * @c biquad<q15_t>::process() is still a passthrough stub in this framework,
 * and Q1.15 coefficient storage cannot represent the @f$ |a_1| \approx 2 @f$
 * of a 31.5 Hz section, so the fixed-point build does not filter.  The stage
 * is therefore verified in the @c float build; see @c equalizer.md §7.
 *
 * @tparam SampleType  @c float or @c dsp::q15_t.
 */
template <SampleConcept SampleType>
class equalizer final : public audio_processor<SampleType> {
 public:
  equalizer() = default;
  ~equalizer() override = default;

  /// @brief Clears every branch's IIR state and returns all bands to 0 dB.
  void reset() override;

  /**
   * @brief Filters the input block through the parallel equalizer bank.
   *
   * @par Real-time path
   * Three cases, in order of cost:
   * 1. cross-fade settled at 0 — a @c memcpy of the input, so a disabled
   *    stage is bit-identical to the input (not merely close to it);
   * 2. cross-fade settled at 1 — a single @c bank_.process() straight into
   *    @p out, no scratch traffic;
   * 3. mid-transition — the bank fills @c scratch_ and the two signals are
   *    blended per sample, which is what keeps the 5 ms edges click-free.
   *
   * @param in   Input audio block.
   * @param out  Output audio block (same size as @p in); may alias @p in.
   */
  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;

  /**
   * @brief Updates one band's gain and retunes its branch weight.
   *
   * Called from the GUI thread when a slider moves.  The band gain is clamped
   * to [@c EQ_GAIN_MIN_DB, @c EQ_GAIN_MAX_DB], stored atomically, and the
   * matching branch weight @f$ A_b - 1 @f$ is pushed into @c bank_, whose
   * own clamp (@c FILTER_BANK_GAIN_MIN/MAX) is wide enough to hold it.  The
   * SOS coefficients are *not* recomputed: an extractor depends only on its
   * centre frequency, which never changes, so a slider move is a gain update
   * and nothing more (no allocation, no trigonometry in @c process()).
   * Non-finite requests (@c NaN or infinity) are ignored and leave the
   * previous gain in place, so a broken computation cannot poison the bank.
   *
   * @param band     Band index in [0, EQ_NUM_BANDS).
   * @param gain_db  Desired gain for that band, in decibels.
   */
  void set_band_gain_db(std::size_t band, float gain_db);

  /**
   * @brief Returns the current gain of a band in decibels.
   * @param band  Band index in [0, EQ_NUM_BANDS).
   */
  [[nodiscard]] float get_band_gain_db(std::size_t band) const;

  /**
   * @brief Enables or disables the equalizer.  Thread-safe.
   *
   * The flag records the *requested* state; @c process() glides to it over
   * @c EQ_FADE_MS so neither edge produces a click.
   *
   * @param enabled  @c true to apply equalization; @c false to bypass.
   */
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// @brief Returns whether the equalizer is currently active.
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

 protected:
  /**
   * @brief Prepares the parallel bank for the given stream geometry.
   *
   * Builds the dry branch plus the ten extractors, sizes the cross-fade
   * scratch buffer and prepares @c bank_.  Control thread only: this is where
   * the stage acquires memory.
   */
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

  /// Reserved by the skeleton.  The signal path is @c bank_ (parallel), so
  /// this cascade is no longer part of it and is kept only so the protected
  /// interface stays as delivered.  @c equalizer is @c final, so nothing
  /// derives from it and no external code can reach this member.
  cascade<SampleType> filter_;

  /// Per-band gain in dB.  Updated atomically from the GUI thread.
  std::atomic<float> band_gains_db_[EQ_NUM_BANDS]{};

  /// Bypass flag.  Checked at the top of process().
  ///
  /// Defaults to FALSE so the stage ships transparent, like @c filter_bank
  /// and @c delay_line.
  std::atomic<bool> enabled_{false};

 private:
  /// @brief Per-sample linear cross-fade between the dry input and the bank.
  ///
  /// Mirrors @c tone_synth::linear_ramp: the audio thread owns the state,
  /// polls @c enabled_ once per block and re-targets the ramp when the
  /// requested state changed.  No atomics are needed for the ramp itself.
  struct fade {
    float current{0.0f};
    float target{0.0f};
    float step{0.0f};
    std::size_t remaining{0};
  };

  /// @brief Installs the identity branch and the ten band extractors.
  void load_branch_filters(std::size_t sample_rate);

  /// @brief Cross-fades @p in against the freshly filtered scratch buffer.
  void crossfade(std::span<const SampleType> in, std::span<SampleType> out);

  /// @brief Re-targets the cross-fade if @c set_enabled() changed state.
  void update_fade() noexcept;

  /// @brief Returns the next cross-fade position and advances the ramp.
  [[nodiscard]] float next_fade_position() noexcept;

  /// @brief Returns the linear branch weight @f$ A - 1 @f$ for @p gain_db.
  [[nodiscard]] static float branch_weight(float gain_db) noexcept;

  /// @brief Converts one design coefficient into the sample storage type.
  [[nodiscard]] static SampleType to_sample(double value) noexcept;

  /// The parallel bank: branch 0 is the dry path, branches 1..10 the bands.
  filter_bank<SampleType> bank_;

  /// Cross-fade state; owned by the audio thread (see @c fade).
  fade fade_{};

  /// Cross-fade length in samples, derived from @c EQ_FADE_MS in on_prepare().
  std::size_t fade_samples_{1};

  /// Bank output staging buffer, sized in on_prepare() so that process() can
  /// blend wet against dry while still holding the untouched input.
  core::vector32<SampleType> scratch_;
};

}  // namespace dsp

#endif  // EQUALIZER_H
