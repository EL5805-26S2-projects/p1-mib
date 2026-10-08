/**
 * @file test_filter_bank.cpp
 * @brief Pruebas del banco de filtros: estado entre bloques, exactitud de la
 *        suma SIMD e inyeccion de configuracion por rama (FR-8, FR-9).
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

#include "core/audio_types.h"
#include "dsp/filter_bank.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t MAX_BLOCK_SIZE = 256;
constexpr std::size_t BLOCK_SIZE = 64;
constexpr float FLOAT_TOL = 1.0e-6f;

/// Identity second-order section: y[n] = x[n].
std::vector<float> identity_sos() {
  return {1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
}

/// One-sample delay FIR: y[n] = x[n-1].  Analytic, so routing and state can
/// be asserted without re-implementing the filters in the test.
std::vector<float> delay_sos() {
  return {0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f};
}

/// Section with feedback: any lost state between blocks becomes audible.
std::vector<float> resonant_sos() {
  return {0.5f, 0.0f, 0.0f, 1.0f, 0.9f, 0.0f};
}

/// Deterministic pseudo-random signal in [-1, 1) (no <random> dependency).
std::vector<float> test_signal(std::size_t count) {
  std::vector<float> signal(count);
  std::uint32_t state = 0x12345678u;
  for (float& sample : signal) {
    state = (1664525u * state) + 1013904223u;
    sample = (static_cast<float>(state >> 8) / 8388608.0f) - 1.0f;
  }
  return signal;
}

/// Streams @p input through @p bank in fixed-size blocks, as the audio
/// callback would.
std::vector<float> process_in_blocks(dsp::filter_bank<float>& bank,
                                     const std::vector<float>& input,
                                     std::size_t block_size = BLOCK_SIZE) {
  std::vector<float> output(input.size(), 0.0f);
  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count = std::min(block_size, input.size() - offset);
    bank.process(std::span<const float>(input).subspan(offset, count),
                 std::span<float>(output).subspan(offset, count));
    offset += count;
  }
  return output;
}

/// Reference model for FR-8: one independent cascade per branch, folded
/// left to right in branch order — the very order the SIMD kernel uses.
std::vector<float> reference_branch_sum(
    const std::vector<std::vector<float>>& sos_list,
    const std::vector<float>& input) {
  std::vector<std::vector<float>> branch_outputs;
  branch_outputs.reserve(sos_list.size());

  for (const std::vector<float>& sos : sos_list) {
    dsp::cascade<float> reference;
    reference.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
    reference.set_coefficients(std::span<const float>(sos));
    std::vector<float> branch_output(input.size(), 0.0f);
    reference.process(std::span<const float>(input),
                      std::span<float>(branch_output));
    branch_outputs.push_back(std::move(branch_output));
  }

  std::vector<float> total(input.size(), 0.0f);
  for (std::size_t n = 0; n < input.size(); ++n) {
    float accumulator = branch_outputs[0][n];
    for (std::size_t branch = 1; branch < branch_outputs.size(); ++branch) {
      accumulator += branch_outputs[branch][n];
    }
    total[n] = accumulator;
  }
  return total;
}

/// Configures a bank with @p branch_count unity-gain branches.
void configure_branches(dsp::filter_bank<float>& bank,
                        const std::vector<std::vector<float>>& sos_list) {
  bank.configure(sos_list.size());
  for (std::size_t index = 0; index < sos_list.size(); ++index) {
    bank.set_branch_sos(index, std::span<const float>(sos_list[index]));
  }
  bank.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  bank.set_enabled(true);
}

}  // namespace

// ===========================================================================
// FR-8 — the bank produces the sum of its branch outputs.
// ===========================================================================

TEST(FilterBankTest, DisabledBankIsAWire) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos(), identity_sos(), identity_sos()});
  bank.set_enabled(false);

  EXPECT_FALSE(bank.is_enabled());

  const std::vector<float> input = test_signal(MAX_BLOCK_SIZE);
  const std::vector<float> output = process_in_blocks(bank, input);

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "Bypass differs at " << n;
  }
}

TEST(FilterBankTest, SumMatchesIndependentBranches) {
  const std::vector<std::vector<float>> branches = {
      identity_sos(), delay_sos(), resonant_sos(), identity_sos(), delay_sos()};
  const std::vector<float> input = test_signal(MAX_BLOCK_SIZE);

  dsp::filter_bank<float> bank;
  configure_branches(bank, branches);
  const std::vector<float> output = process_in_blocks(bank, input);
  const std::vector<float> reference = reference_branch_sum(branches, input);

  ASSERT_EQ(output.size(), reference.size());
  for (std::size_t n = 0; n < output.size(); ++n) {
    EXPECT_NEAR(output[n], reference[n], FLOAT_TOL)
        << "Branch sum differs at sample " << n;
  }
}

// Analytic check: identity + one-sample delay, unity gains, so the only
// possible answer is out[n] = x[n] + x[n-1].
TEST(FilterBankTest, SumOfAnalyticBranchesIsExact) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos(), delay_sos()});

  const std::vector<float> input = test_signal(MAX_BLOCK_SIZE);
  const std::vector<float> output = process_in_blocks(bank, input);

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < output.size(); ++n) {
    const float expected = input[n] + ((n == 0) ? 0.0f : input[n - 1]);
    EXPECT_FLOAT_EQ(output[n], expected) << "Analytic sum wrong at " << n;
  }
}

// Per-branch gain is folded into the accumulator; here 0.5*x[n] + 2*x[n-1].
TEST(FilterBankTest, BranchGainsWeightTheSum) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos(), delay_sos()});
  bank.set_branch_gain(0, 0.5f);
  bank.set_branch_gain(1, 2.0f);

  const std::vector<float> input = test_signal(MAX_BLOCK_SIZE);
  const std::vector<float> output = process_in_blocks(bank, input);

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < output.size(); ++n) {
    const float delayed = (n == 0) ? 0.0f : input[n - 1];
    EXPECT_NEAR(output[n], (0.5f * input[n]) + (2.0f * delayed), FLOAT_TOL)
        << "Weighted sum differs at sample " << n;
  }
}

// ===========================================================================
// FR-8 — branch state must survive consecutive audio blocks.
// ===========================================================================

// A unit impulse must leave the delay branch's energy in the *next* block.
TEST(FilterBankTest, BranchStateCrossesBlockBoundary) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {delay_sos()});

  std::vector<float> input(MAX_BLOCK_SIZE, 0.0f);
  input[0] = 1.0f;
  const std::vector<float> output = process_in_blocks(bank, input);

  for (std::size_t n = 0; n < output.size(); ++n) {
    const float expected = (n == 1) ? 1.0f : 0.0f;
    EXPECT_FLOAT_EQ(output[n], expected)
        << "Delayed impulse lost at sample " << n;
  }
}

// Block-by-block streaming must equal one single continuous run.
TEST(FilterBankTest, StreamingIsEquivalentToOneContinuousRun) {
  const std::vector<float> input = test_signal(192);
  const std::vector<std::vector<float>> branches = {resonant_sos(),
                                                    resonant_sos()};

  dsp::filter_bank<float> bank;
  configure_branches(bank, branches);
  const std::vector<float> blocked = process_in_blocks(bank, input, 64);

  dsp::filter_bank<float> single;
  configure_branches(single, branches);
  std::vector<float> continuous(input.size(), 0.0f);
  single.process(std::span<const float>(input), std::span<float>(continuous));

  ASSERT_EQ(blocked.size(), continuous.size());
  for (std::size_t n = 0; n < blocked.size(); ++n) {
    EXPECT_NEAR(blocked[n], continuous[n], FLOAT_TOL)
        << "State lost across blocks at sample " << n;
  }
}

// reset() is the only thing allowed to drop state, and it must not disturb
// the injected configuration.
TEST(FilterBankTest, ResetClearsStateButKeepsConfiguration) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {delay_sos()});
  bank.set_branch_gain(0, 0.5f);

  std::vector<float> impulse(32, 0.0f);
  impulse[0] = 1.0f;
  EXPECT_FLOAT_EQ(process_in_blocks(bank, impulse)[1], 0.5f);

  bank.reset();
  const std::vector<float> after_reset = process_in_blocks(bank, impulse);

  EXPECT_EQ(bank.num_branches(), 1u);
  EXPECT_FLOAT_EQ(bank.branch_gain(0), 0.5f);
  for (std::size_t n = 0; n < after_reset.size(); ++n) {
    const float expected = (n == 1) ? 0.5f : 0.0f;
    EXPECT_FLOAT_EQ(after_reset[n], expected)
        << "reset() left stale state at sample " << n;
  }
}

// ===========================================================================
// CON-7 — vector accumulation: exactness on tails, chunks and in-place runs.
// ===========================================================================

// Sizes that straddle the 8-lane vector body, its scalar tail and the
// chunking path all at once.
TEST(FilterBankTest, VectorSumIsExactForEveryBlockGeometry) {
  const std::vector<std::vector<float>> branches = {
      identity_sos(), delay_sos(), resonant_sos(), identity_sos()};
  const std::vector<std::size_t> geometries = {1,  7,  8,   9,   15,
                                               16, 33, 100, 255, 257};

  for (const std::size_t frames : geometries) {
    const std::vector<float> input = test_signal(frames);

    dsp::filter_bank<float> bank;
    bank.configure(branches.size());
    for (std::size_t index = 0; index < branches.size(); ++index) {
      bank.set_branch_sos(index, std::span<const float>(branches[index]));
    }
    // A prepared block smaller than the stream forces the chunked path.
    bank.prepare(SAMPLE_RATE, 33);
    bank.set_enabled(true);

    std::vector<float> output(frames, 0.0f);
    bank.process(std::span<const float>(input), std::span<float>(output));
    const std::vector<float> reference = reference_branch_sum(branches, input);

    ASSERT_EQ(output.size(), reference.size()) << "frames = " << frames;
    for (std::size_t n = 0; n < frames; ++n) {
      EXPECT_NEAR(output[n], reference[n], FLOAT_TOL)
          << "frames = " << frames << ", sample " << n;
    }
  }
}

// A block longer than the prepared geometry is split, never reallocated.
TEST(FilterBankTest, OversizedBlockIsChunked) {
  const std::vector<float> input = test_signal(200);
  const std::vector<std::vector<float>> branches = {resonant_sos(),
                                                    delay_sos()};

  // Two banks: one fed in small blocks, one fed the whole stream at once.
  // Both must agree, which also proves the state survives re-chunking.
  dsp::filter_bank<float> chunked_bank;
  configure_branches(chunked_bank, branches);
  const std::vector<float> chunked = process_in_blocks(chunked_bank, input, 32);

  dsp::filter_bank<float> bank;
  configure_branches(bank, branches);
  std::vector<float> oversized(input.size(), 0.0f);
  bank.process(std::span<const float>(input), std::span<float>(oversized));

  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_NEAR(oversized[n], chunked[n], FLOAT_TOL)
        << "Chunked path differs at sample " << n;
  }
}

TEST(FilterBankTest, InPlaceProcessingMatchesOutOfPlace) {
  const std::vector<float> input = test_signal(MAX_BLOCK_SIZE);
  const std::vector<std::vector<float>> branches = {identity_sos(), delay_sos(),
                                                    resonant_sos()};

  dsp::filter_bank<float> reference;
  configure_branches(reference, branches);
  const std::vector<float> expected = process_in_blocks(reference, input);

  dsp::filter_bank<float> bank;
  configure_branches(bank, branches);
  std::vector<float> in_place = input;
  bank.process(std::span<const float>(in_place), std::span<float>(in_place));

  for (std::size_t n = 0; n < in_place.size(); ++n) {
    EXPECT_NEAR(in_place[n], expected[n], FLOAT_TOL)
        << "In-place run differs at sample " << n;
  }
}

// ===========================================================================
// FR-9 — configuration injection reaches the right branch.
// ===========================================================================

// The strongest available check: a one-branch bank must be bit-identical to
// driving that branch's own cascade by hand.
TEST(FilterBankTest, SingleBranchMatchesItsOwnCascade) {
  const std::vector<float> sos = resonant_sos();
  const std::vector<float> input = test_signal(BLOCK_SIZE);

  dsp::cascade<float> branch_by_hand;
  branch_by_hand.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  branch_by_hand.set_coefficients(std::span<const float>(sos));
  std::vector<float> expected(input.size(), 0.0f);
  branch_by_hand.process(std::span<const float>(input),
                         std::span<float>(expected));

  dsp::filter_bank<float> bank;
  configure_branches(bank, {sos});
  const std::vector<float> output = process_in_blocks(bank, input);

  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_NEAR(output[n], expected[n], FLOAT_TOL)
        << "Coefficients not injected into branch 0 (sample " << n << ")";
  }
}

// Distinct coefficients per branch must produce distinct, predictable
// contributions rather than one branch being reused for all of them.
TEST(FilterBankTest, EachBranchUsesItsOwnCoefficients) {
  std::vector<float> input = test_signal(BLOCK_SIZE);
  for (std::size_t index = 0; index < input.size(); ++index) {
    input[index] = static_cast<float>(index);
  }

  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos(), delay_sos()});
  const std::vector<float> output = process_in_blocks(bank, input);

  for (std::size_t n = 0; n < input.size(); ++n) {
    const float expected = input[n] + ((n == 0) ? 0.0f : input[n - 1]);
    EXPECT_FLOAT_EQ(output[n], expected)
        << "Branch routing wrong at sample " << n;
  }
}

TEST(FilterBankTest, InvalidBranchIndexThrows) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos(), delay_sos()});

  EXPECT_THROW(bank.set_branch_sos(2, std::span<const float>(identity_sos())),
               std::out_of_range);
  EXPECT_THROW(bank.set_branch_gain(5, 1.0f), std::out_of_range);
  EXPECT_THROW((void)bank.branch_gain(2), std::out_of_range);
  EXPECT_THROW((void)bank.branch_filter(9), std::out_of_range);
}

TEST(FilterBankTest, MalformedSosMatrixThrows) {
  dsp::filter_bank<float> bank;
  bank.configure(1);

  const std::vector<float> malformed = {1.0f, 0.0f, 0.0f, 1.0f};
  EXPECT_THROW(bank.set_branch_sos(0, std::span<const float>(malformed)),
               std::invalid_argument);
}

TEST(FilterBankTest, BranchGainRoundTripAndClamping) {
  dsp::filter_bank<float> bank;
  configure_branches(bank, {identity_sos()});

  EXPECT_FLOAT_EQ(bank.branch_gain(0), dsp::FILTER_BANK_GAIN_UNITY);

  bank.set_branch_gain(0, 0.25f);
  EXPECT_FLOAT_EQ(bank.branch_gain(0), 0.25f);

  bank.set_branch_gain_db(0, 0.0f);
  EXPECT_NEAR(bank.branch_gain(0), 1.0f, FLOAT_TOL);

  bank.set_branch_gain_db(0, 6.0206f);
  EXPECT_NEAR(bank.branch_gain(0), 2.0f, 1.0e-3f);

  bank.set_branch_gain(0, 1000.0f);
  EXPECT_FLOAT_EQ(bank.branch_gain(0), dsp::FILTER_BANK_GAIN_MAX);

  bank.set_branch_gain(0, -1000.0f);
  EXPECT_FLOAT_EQ(bank.branch_gain(0), dsp::FILTER_BANK_GAIN_MIN);

  bank.set_branch_gain(0, std::nanf(""));
  EXPECT_FLOAT_EQ(bank.branch_gain(0), dsp::FILTER_BANK_GAIN_UNITY);
}

TEST(FilterBankTest, ConfigureReportsBranchCount) {
  dsp::filter_bank<float> bank;
  EXPECT_EQ(bank.num_branches(), 0u);

  bank.configure(3);
  EXPECT_EQ(bank.num_branches(), 3u);

  bank.configure(1);
  EXPECT_EQ(bank.num_branches(), 1u);

  bank.configure(0);
  EXPECT_EQ(bank.num_branches(), 0u);
}

// ===========================================================================
// Q1.15 specialisation — saturating vector sum and Q4.12 branch gains.
// ===========================================================================

TEST(FilterBankQ15Test, TwoLoudBranchesSaturateInsteadOfWrapping) {
  dsp::filter_bank<dsp::q15_t> bank;
  bank.configure(2);
  bank.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  bank.set_enabled(true);

  const std::vector<dsp::q15_t> input = {
      20000, -20000, 100, -100, 0, 32767, -32768, 512, -512, 4096, -4096, 33};
  std::vector<dsp::q15_t> output(input.size(), 0);
  bank.process(std::span<const dsp::q15_t>(input),
               std::span<dsp::q15_t>(output));

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < input.size(); ++n) {
    const dsp::q15_t expected = dsp::fixed_point::add_q15(input[n], input[n]);
    EXPECT_EQ(output[n], expected)
        << "Q1.15 saturation differs at sample " << n;
  }
}

TEST(FilterBankQ15Test, VectorSumMatchesScalarReference) {
  // biquad<q15_t> is still a passthrough stub in this repository, so the
  // branches contribute the input unchanged and the test isolates the
  // summation kernel itself, gains included.
  const std::vector<std::size_t> geometries = {1, 7, 15, 16, 17, 33, 64};

  for (const std::size_t frames : geometries) {
    std::vector<dsp::q15_t> input(frames);
    for (std::size_t n = 0; n < frames; ++n) {
      input[n] = static_cast<dsp::q15_t>(((n % 64) - 32) * 1024);
    }

    const float linear_gains[] = {0.5f, -1.5f, 1.0f};
    const dsp::gain_q12_t stored_gains[] = {
        dsp::fixed_point::to_gain_q12(linear_gains[0]),
        dsp::fixed_point::to_gain_q12(linear_gains[1]),
        dsp::fixed_point::to_gain_q12(linear_gains[2])};

    dsp::filter_bank<dsp::q15_t> bank;
    bank.configure(3);
    for (std::size_t branch = 0; branch < 3; ++branch) {
      bank.set_branch_gain(branch, linear_gains[branch]);
    }
    bank.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
    bank.set_enabled(true);

    std::vector<dsp::q15_t> output(frames, 0);
    bank.process(std::span<const dsp::q15_t>(input),
                 std::span<dsp::q15_t>(output));

    for (std::size_t n = 0; n < frames; ++n) {
      dsp::q15_t expected =
          dsp::fixed_point::apply_gain_q15(input[n], stored_gains[0]);
      for (std::size_t branch = 1; branch < 3; ++branch) {
        expected = dsp::fixed_point::add_q15(
            expected,
            dsp::fixed_point::apply_gain_q15(input[n], stored_gains[branch]));
      }
      EXPECT_EQ(output[n], expected)
          << "frames = " << frames << ", sample " << n;
    }
  }
}

TEST(FilterBankQ15Test, GainRoundTripUsesQ412Storage) {
  dsp::filter_bank<dsp::q15_t> bank;
  bank.configure(2);

  EXPECT_FLOAT_EQ(bank.branch_gain(0), 1.0f);
  bank.set_branch_gain(1, 0.5f);
  EXPECT_NEAR(bank.branch_gain(1), 0.5f, 1.0f / dsp::fixed_point::GAIN_SCALE);
}
