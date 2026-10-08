/**
 * @file filter_bank.h
 * @brief Parallel filter-bank stage: B stateful branches summed with AVX2.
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

/* Banco de filtros paralelo: B ramas con estado propio cuyas salidas se suman en
 * un arena SIMD preasignado (AVX2), con configuración y streaming claramente separados.
 *
 * Generado por: Agentic de OpenCode
 * Guiado por: Mariano Mora
 * Razón guía: Separa la fase de configuración (donde se permite alojar memoria) de la fase
 * de streaming en tiempo real, y almacena las salidas de las ramas en un arena alineado a
 * 32 bytes para que process() sea lock-free, sin asignaciones dinámicas y de costo acotado:
 * la geometría precalculada elimina trabajo indeterminado en el camino caliente y permite
 * vectorizar la recombinación de las ramas.
 */

#ifndef FILTER_BANK_H
#define FILTER_BANK_H

#include <atomic>
#include <concepts>
#include <cstddef>
#include <initializer_list>
#include <span>
#include <type_traits>
#include <vector>

#include "core/aligned_vector.h"
#include "core/audio_processor.h"
#include "dsp/cascade.h"

namespace dsp {

// ---------------------------------------------------------------------------
// Named constants — the single source of truth for the public limits.
// ---------------------------------------------------------------------------

/// Largest linear gain accepted by @c set_branch_gain() (~+20 dB).
/// Sized so a summing bank can host one branch per equalizer band at
/// @c 10^(20/20) - 1 = 9, which is the weight @c dsp::equalizer gives the
/// band it is boosting by +20 dB (see @c equalizer.md §2).
static constexpr float FILTER_BANK_GAIN_MAX = 10.0f;

/// Smallest linear gain accepted by @c set_branch_gain() (~-20 dB).
/// Negative gains invert the branch polarity, which is occasionally useful
/// when phase-cancelling two branches.  @c dsp::equalizer uses -0.9, the
/// weight of a band cut by 20 dB.
static constexpr float FILTER_BANK_GAIN_MIN = -10.0f;

/// Per-branch gain installed by @c configure().  Unity, so that an
/// unweighted bank computes the exact sum of its branch outputs (FR-8).
static constexpr float FILTER_BANK_GAIN_UNITY = 1.0f;

/**
 * @class filter_bank
 * @brief Parallel bank of @c B independent filter branches whose outputs are
 *        summed into a single signal.
 *
 * @details
 * The bank decomposes one input block into @c B branches that all see the
 * *same* input, and recombines them:
 *
 * @verbatim
 *              ┌─ branch 0 ─ cascade ─ y0 ─┐
 *              ├─ branch 1 ─ cascade ─ y1 ─┤
 *   in  ───────┤         ...               ├──── (+) ────  out
 *              └─ branch B-1 ─ cascade ─ yB ┘
 * @endverbatim
 *
 * @par Architecture and reuse (DRY / Open-Closed)
 * Each branch is a @c dsp::cascade, which already owns the SOS sections and
 * their per-section IIR memory.  This class therefore contains **no filter
 * mathematics of its own**: it owns geometry (branch count, arena layout),
 * the branch iteration, and the vectorised recombination.  Consequences:
 *
 *   - Adding a new branch flavour (a FIR, a comb, a nested cascade) means
 *     adding one member type — not touching the accumulation loop
 *     (Open/Closed).
 *   - The IIR state preservation required by FR-8 is inherited from
 *     @c cascade and @c biquad, both of which keep their delay lines across
 *     calls and are only cleared by @c reset().
 *   - The hot loop holds exactly one @c __m256 accumulator, so the
 *     recombination never round-trips through memory (CON-7).
 *
 * @par Two phases, strictly separated
 *
 * **Phase 1 — configuration (control thread, allocation allowed).**
 * @c configure() defines @c B and instantiates the branch filters;
 * @c prepare() (from @c audio_processor) prepares every branch and sizes the
 * SIMD arena to a whole number of vector lanes.  This is the only place
 * where memory is acquired; all of it is owned by RAII containers.
 *
 * **Phase 2 — real-time streaming.**  @c process() performs, per block:
 * no allocation, no locks, no I/O, no unbounded work, no exception.
 * Branch outputs are written into a preallocated arena laid out as
 * @c B independent slices of @c stride_ samples, then summed eight (float)
 * or sixteen (Q1.15) lanes at a time with FMA, folding each branch's gain
 * into the multiply so weighting costs no extra memory traffic.
 *
 * @par Branch state across blocks (FR-8)
 * @c process() never resets a branch.  Consecutive blocks therefore continue
 * the same IIR recursion, exactly as if the stream had been filtered in one
 * continuous run.  @c reset() is the explicit, thread-safe way to clear that
 * state; it preserves the configuration (coefficients and gains), matching
 * the contract of @c biquad::reset().
 *
 * @par Alignment invariant
 * The arena is allocated through @c core::aligned_allocator with 32-byte
 * alignment and each branch slice starts a whole number of SIMD lanes from
 * the base, so the vector kernel may use *aligned* loads
 * (@c _mm256_load_ps / @c _mm256_load_si256).  The caller's @p out span is
 * of unknown alignment and is therefore written with an unaligned store.
 * Changing the slice pitch without honouring the lane multiple would break
 * this assumption, which is why @c stride_ is rounded up once, in
 * configuration, instead of inside the hot path.
 *
 * @par In-place processing
 * @p out may alias @p in: every branch consumes the input chunk before the
 * accumulator is stored, and no branch reads the output.  @c process()
 * therefore supports @c out == @p in without a scratch copy.
 *
 * @par Oversized blocks
 * @c process() splits a block longer than @c stride_ into chunks of
 * @c stride_ frames.  Correctness is independent of the chunking, and the
 * arena never has to grow from the real-time thread.
 *
 * @par Bypass
 * The stage ships **disabled**, like @c equalizer and @c delay_line: a bank
 * configured with @c B branches and unity gains raises the signal level by
 * @c B, which is not a safe default to hand to a live audio device.  Until
 * @c set_enabled(true) is called, @c process() is a wire.
 *
 * @par Usage
 * @code
 *   dsp::filter_bank<float> bank;
 *   bank.configure(3);                       // B = 3 branches
 *   bank.set_branch_sos(0, sos_low);         // per-branch configuration
 *   bank.set_branch_sos(1, sos_mid);
 *   bank.set_branch_sos(2, sos_high);
 *   bank.set_branch_gain(0, 0.5f);           // unity-normalised bank
 *   bank.prepare(48000, 512);                // allocates the SIMD arena
 *   bank.set_enabled(true);
 *
 *   bank.process(in, out);                   // real-time: no allocation
 * @endcode
 *
 * @tparam SampleType  @c float or @c dsp::q15_t (enforced by SampleConcept).
 */
template <SampleConcept SampleType>
class filter_bank final : public audio_processor<SampleType> {
 public:
  /**
   * @brief Representation of a per-branch gain in the bank storage.
   *
   * Linear @c float in the floating-point build, Q4.12 in the fixed-point
   * one — chosen from the sample format because a gain above unity is not
   * representable in Q1.15 (see the note in @c audio_types.h).
   */
  using gain_type =
      std::conditional_t<std::same_as<SampleType, float>, float, gain_q12_t>;

  filter_bank() = default;
  ~filter_bank() override = default;

  // Copying a bank would duplicate state that the real-time thread believes
  // it owns; moving one is safe and cheap.
  filter_bank(const filter_bank&) = delete;
  filter_bank& operator=(const filter_bank&) = delete;
  filter_bank(filter_bank&&) = default;
  filter_bank& operator=(filter_bank&&) = default;

  // -------------------------------------------------------------------------
  // Phase 1 — configuration (control thread only)
  // -------------------------------------------------------------------------

  /**
   * @brief Defines the number of branches and allocates every resource the
   *        bank will ever need.
   *
   * Call this before @c prepare() and always from the control thread: it
   * resizes the branch container, resets every per-branch gain to
   * @c FILTER_BANK_GAIN_UNITY and clears all filter state.
   *
   * @param num_branches  Branch count @c B (0 disables summation).
   *
   * @note Safe to call again to resize a live bank, but only while the audio
   *       thread is stopped: the branch container is reallocated.
   */
  void configure(std::size_t num_branches);

  /**
   * @brief Injects the SOS coefficients of one branch (FR-9).
   *
   * @param branch      Branch index in [0, num_branches()).
   * @param sos_matrix  Flattened @c N x 6 SOS matrix for that branch alone,
   *                    i.e. @c [b0, b1, b2, a0, a1, a2] rows.  See
   *                    @c cascade::set_coefficients for the layout.
   *
   * @throws std::out_of_range if @p branch is not a valid index.
   * @throws std::invalid_argument if the matrix is not a multiple of 6.
   * @note The branch keeps processing with a cleared state afterwards, so
   *       coefficient updates do not leave stale IIR memory behind.
   */
  void set_branch_sos(std::size_t branch,
                      std::span<const SampleType> sos_matrix);

  /// @brief Braced-init convenience overload; forwards to the span version.
  void set_branch_sos(std::size_t branch,
                      std::initializer_list<SampleType> sos_matrix);

  /**
   * @brief Sets one branch's linear gain, weighted during accumulation.
   *
   * @param branch       Branch index in [0, num_branches()).
   * @param linear_gain  Gain clamped to
   *                     [@c FILTER_BANK_GAIN_MIN, @c FILTER_BANK_GAIN_MAX].
   *
   * @throws std::out_of_range if @p branch is not a valid index.
   * @note Thread-safe: stored as an atomic and folded into the accumulator
   *       with a single FMA, so the audio thread never pays for it.
   */
  void set_branch_gain(std::size_t branch, float linear_gain);

  /// @brief Decibel convenience overload; converts off the real-time path.
  void set_branch_gain_db(std::size_t branch, float gain_db);

  // -------------------------------------------------------------------------
  // Introspection — control thread and tests
  // -------------------------------------------------------------------------

  /// @brief Returns the configured branch count @c B.
  [[nodiscard]] std::size_t num_branches() const noexcept {
    return branches_.size();
  }

  /// @brief Returns one branch's linear gain, decoded from its storage form.
  [[nodiscard]] float branch_gain(std::size_t branch) const;

  /**
   * @brief Read-only view of one branch's cascade, for verification.
   *
   * Exposed deliberately: a test can drive a single branch in isolation and
   * compare it against the bank's sum, which is the only way to assert the
   * SIMD recombination independently of the filter implementations.
   *
   * @throws std::out_of_range if @p branch is not a valid index.
   */
  [[nodiscard]] const cascade<SampleType>& branch_filter(
      std::size_t branch) const;

  // -------------------------------------------------------------------------
  // Bypass — see @c volume for the canonical pattern
  // -------------------------------------------------------------------------

  /// @brief Enables or bypasses the whole bank.  Thread-safe.
  void set_enabled(bool enabled) noexcept {
    enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// @brief Returns whether the bank is currently summing its branches.
  [[nodiscard]] bool is_enabled() const noexcept {
    return enabled_.load(std::memory_order_relaxed);
  }

  // -------------------------------------------------------------------------
  // Lifecycle
  // -------------------------------------------------------------------------

  /**
   * @brief Sums the @c B branch outputs into @p out (FR-8).
   *
   * @param in   Input block; read by every branch.
   * @param out  Output block, same size as @p in.  May alias @p in.
   *
   * @pre @c in.size() == @c out.size()
   * @pre @c configure() and @c prepare() have been called.
   * @note Real-time safe: allocation-free, lock-free, bounded work.
   */
  void process(std::span<const SampleType> in,
               std::span<SampleType> out) override;

  /// @brief Clears every branch's IIR state; keeps coefficients and gains.
  void reset() override;

 protected:
  /**
   * @brief Prepares each branch and sizes the SIMD arena (Phase 1).
   *
   * This is the single place where the arena geometry is computed, so the
   * 32-byte / whole-lane alignment invariant holds no matter which of
   * @c configure() or @c prepare() ran last.
   */
  void on_prepare(std::size_t sample_rate, std::size_t max_block_size) override;

 private:
  /// @brief Fills branch slices @c 0..B-1 of the arena with their outputs.
  void run_branches(std::span<const SampleType> in, std::size_t frames);

  /// @brief Combines the arena slices into @p out (AVX2 kernel per type).
  void accumulate(std::span<SampleType> out, std::size_t frames) noexcept;

  /// @brief Returns branch @p index's writable slice of @p frames samples.
  [[nodiscard]] std::span<SampleType> branch_buffer(
      std::size_t index, std::size_t frames) noexcept;

  /// @brief Copies the atomic gains into the plain array the kernels read.
  void snapshot_gains() noexcept;

  /// @brief Sizes the arena from the current branch count and stream geometry.
  void size_workspace();

  /// @brief Validates a branch index for the control-thread accessors.
  [[nodiscard]] std::size_t checked_branch(std::size_t branch) const;

  /// @brief Converts a real linear gain into the bank storage representation.
  [[nodiscard]] static gain_type encode_gain(float linear) noexcept;

  /// @brief Decodes a stored gain back into a real linear gain.
  [[nodiscard]] static float decode_gain(gain_type stored) noexcept;

  /// The branch filters.  Each one owns and preserves its own SOS state.
  std::vector<cascade<SampleType>> branches_;

  /// Per-branch gains written by the control thread.  Accessed from the audio
  /// thread through @c std::atomic_ref, because @c std::atomic is neither
  /// copyable nor movable and therefore cannot live in a resizable vector.
  core::vector32<gain_type> gains_;

  /// Per-block snapshot of @c gains_, so one block sees a coherent set of
  /// gains and the vector kernels read plain, non-atomic memory.
  core::vector32<gain_type> gain_snapshot_;

  /// B slices of @c stride_ samples, 32-byte aligned for aligned AVX2 loads.
  core::vector32<SampleType> arena_;

  /// Samples per branch slice: the block size rounded up to whole lanes.
  std::size_t stride_{0};

  /// Bypass flag; the bank ships disabled because it sums at unity gain.
  std::atomic<bool> enabled_{false};
};

}  // namespace dsp

#endif  // FILTER_BANK_H
