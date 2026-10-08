/**
 * @file test_delay_line.cpp
 * @brief Unit tests for the echo (IIR) and bounce (FIR) delay line.
 *
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * Conventions:
 *   - Results produced with the same float arithmetic as the stage (the
 *     reference model below) are compared for exact equality.
 *   - A tolerance is used only against values computed another way
 *     (closed-form impulse responses, steady-state gains).
 *   - All tests run at 48 kHz unless stated otherwise, so 1 ms = 48
 *     samples.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

#include "core/audio_types.h"
#include "dsp/delay_line.h"

using namespace dsp;
using namespace dsp::fixed_point;

namespace {

constexpr std::size_t RATE = 48000;
constexpr std::size_t SAMPLES_PER_MS = RATE / 1000;
constexpr float CLOSED_FORM_TOL = 1e-6F;

// Parameters shared by most tests.
constexpr float SHORT_MS = 1.0F;  // tau = 48 samples
constexpr float ALPHA = 0.7F;
constexpr float HALF = 0.5F;
constexpr float HIGH_ALPHA = 0.9F;
constexpr float MAX_FEEDBACK = DELAY_ALPHA_MAX;  // clamp limit of set_alpha()
constexpr std::size_t BLOCK = 256;
constexpr std::size_t SIGNAL_LENGTH = 1000;
constexpr std::size_t LONG_LENGTH = 5000;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Enables @p line with the given parameters (prepare() is separate).
template <SampleConcept SampleType>
void configure(delay_line<SampleType>& line, delay_mode mode, float delay_ms,
               float alpha) {
  line.set_mode(mode);
  line.set_delay_ms(delay_ms);
  line.set_alpha(alpha);
  line.set_enabled(true);
}

/// Processes @p input in consecutive blocks of the given sizes; the last
/// size is repeated until the input is exhausted.
template <SampleConcept SampleType>
auto run(delay_line<SampleType>& line, const std::vector<SampleType>& input,
         const std::vector<std::size_t>& block_sizes)
    -> std::vector<SampleType> {
  std::vector<SampleType> output(input.size());
  const std::span<const SampleType> source(input);
  const std::span<SampleType> target(output);
  std::size_t offset = 0;
  std::size_t block = 0;
  while (offset < input.size()) {
    const std::size_t wanted =
        block_sizes[std::min(block, block_sizes.size() - 1)];
    const std::size_t size = std::min(wanted, input.size() - offset);
    line.process(source.subspan(offset, size), target.subspan(offset, size));
    offset += size;
    ++block;
  }
  return output;
}

/// Processes @p input as a single block.
template <SampleConcept SampleType>
auto run(delay_line<SampleType>& line, const std::vector<SampleType>& input)
    -> std::vector<SampleType> {
  return run(line, input, {input.size()});
}

/// Unit impulse of @p length samples.
auto impulse(std::size_t length) -> std::vector<float> {
  std::vector<float> signal(length, 0.0F);
  signal.at(0) = 1.0F;
  return signal;
}

/// Deterministic pseudo-random signal in [-1, 1].
auto noise(std::size_t length, std::uint32_t seed = 1U) -> std::vector<float> {
  std::mt19937 generator(seed);
  const double scale = 2.0 / static_cast<double>(std::mt19937::max());
  std::vector<float> signal(length);
  for (auto& sample : signal) {
    const double value = static_cast<double>(generator()) * scale;
    sample = static_cast<float>(value - 1.0);
  }
  return signal;
}

/// Deterministic pseudo-random Q1.15 signal covering the full range.
auto noise_q15(std::size_t length) -> std::vector<q15_t> {
  std::vector<q15_t> signal;
  signal.reserve(length + 2);
  for (const float sample : noise(length)) {
    signal.push_back(to_q15(sample));
  }
  signal.push_back(Q15_MAX);
  signal.push_back(Q15_MIN);
  return signal;
}

/// Index of the first non-zero sample after n = 0 (0 if there is none).
auto first_echo(const std::vector<float>& output) -> std::size_t {
  const auto echo =
      std::ranges::find_if(output.begin() + 1, output.end(),
                           [](float sample) -> bool { return sample != 0.0F; });
  return echo == output.end() ? 0
                              : static_cast<std::size_t>(echo - output.begin());
}

/// Expects @p output to be zero everywhere except at the listed indices.
void expect_zero_except(const std::vector<float>& output,
                        const std::vector<std::size_t>& nonzero) {
  for (std::size_t index = 0; index < output.size(); ++index) {
    if (std::ranges::find(nonzero, index) == nonzero.end()) {
      ASSERT_EQ(output[index], 0.0F) << "n = " << index;
    }
  }
}

// ---------------------------------------------------------------------------
// Reference model (float): full vectors and direct access to n - tau
// ---------------------------------------------------------------------------

/// A run of samples processed with constant parameters.
struct segment {
  std::size_t length;
  std::size_t tau;
  float alpha;
  delay_mode mode;
};

/// Direct implementation of the difference equations over whole vectors.
/// Uses the same expressions as the stage, so results must match exactly.
auto reference(const std::vector<float>& input,
               const std::vector<segment>& plan) -> std::vector<float> {
  std::vector<float> output(input.size(), 0.0F);
  std::size_t index = 0;
  for (const auto& part : plan) {
    const float beta = 1.0F - part.alpha;
    const std::size_t end = std::min(index + part.length, input.size());
    for (; index < end; ++index) {
      const bool known = index >= part.tau;
      const float past_in = known ? input[index - part.tau] : 0.0F;
      const float past_out = known ? output[index - part.tau] : 0.0F;
      output[index] = (part.mode == delay_mode::bounce_fir)
                          ? input[index] + (part.alpha * past_in)
                          : (beta * input[index]) + (part.alpha * past_out);
    }
  }
  return output;
}

/// Reference model with a single set of parameters.
auto reference(const std::vector<float>& input, std::size_t tau, float alpha,
               delay_mode mode) -> std::vector<float> {
  return reference(input, {{input.size(), tau, alpha, mode}});
}

}  // namespace

// ===========================================================================
// FIR (bounce) mode
// ===========================================================================

TEST(DelayLineFirTest, ImpulseResponse) {
  constexpr float DELAY_MS = 10.0F;
  constexpr std::size_t TAU = 10 * SAMPLES_PER_MS;
  delay_line<float> line;
  line.prepare(RATE, 4 * TAU);
  configure(line, delay_mode::bounce_fir, DELAY_MS, ALPHA);

  const auto output = run(line, impulse(4 * TAU));

  EXPECT_EQ(output[0], 1.0F);
  EXPECT_EQ(output[TAU], ALPHA);
  expect_zero_except(output, {0, TAU});
}

TEST(DelayLineFirTest, LongSignalMatchesModel) {
  constexpr float DELAY_MS = 3.0F;
  constexpr std::size_t TAU = 3 * SAMPLES_PER_MS;
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::bounce_fir, DELAY_MS, ALPHA);

  const auto input = noise(LONG_LENGTH);
  EXPECT_EQ(run(line, input, {BLOCK}),
            reference(input, TAU, ALPHA, delay_mode::bounce_fir));
}

TEST(DelayLineFirTest, ZeroAlphaIsIdentity) {
  delay_line<float> line;
  line.prepare(RATE, SIGNAL_LENGTH);
  configure(line, delay_mode::bounce_fir, SHORT_MS, 0.0F);

  const auto input = noise(SIGNAL_LENGTH);
  EXPECT_EQ(run(line, input), input);
}

// ===========================================================================
// IIR (echo) mode
// ===========================================================================

TEST(DelayLineIirTest, ImpulseResponse) {
  constexpr float DELAY_MS = 5.0F;
  constexpr std::size_t TAU = 5 * SAMPLES_PER_MS;
  constexpr std::size_t ECHOES = 6;
  constexpr float FEEDBACK = 0.8F;
  delay_line<float> line;
  line.prepare(RATE, ECHOES * TAU);
  configure(line, delay_mode::echo_iir, DELAY_MS, FEEDBACK);

  const auto output = run(line, impulse(ECHOES * TAU));

  std::vector<std::size_t> taps;
  for (std::size_t echo = 0; echo < ECHOES; ++echo) {
    const double expected =
        (1.0 - FEEDBACK) * std::pow(static_cast<double>(FEEDBACK), echo);
    EXPECT_NEAR(output[echo * TAU], expected, CLOSED_FORM_TOL)
        << "k = " << echo;
    taps.push_back(echo * TAU);
  }
  expect_zero_except(output, taps);
}

TEST(DelayLineIirTest, UnityDcGain) {
  constexpr std::size_t LENGTH = 2000 * SAMPLES_PER_MS;  // 2000 echoes
  constexpr float DC_TOL = 1e-4F;
  for (const float alpha : {0.0F, HALF, HIGH_ALPHA, DELAY_ALPHA_MAX}) {
    delay_line<float> line;
    line.prepare(RATE, BLOCK);
    configure(line, delay_mode::echo_iir, SHORT_MS, alpha);

    const auto output = run(line, std::vector<float>(LENGTH, HALF), {BLOCK});
    EXPECT_NEAR(output.back(), HALF, DC_TOL) << "alpha = " << alpha;
  }
}

TEST(DelayLineIirTest, HighFeedbackNeverExceedsInputPeak) {
  // |y| <= beta M + alpha M = M by induction, with M = max |x| = 1.
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, SHORT_MS, MAX_FEEDBACK);

  const auto output = run(line, noise(RATE), {BLOCK});
  for (std::size_t index = 0; index < output.size(); ++index) {
    ASSERT_LE(std::fabs(output[index]), 1.0F + CLOSED_FORM_TOL)
        << "n = " << index;
  }
}

TEST(DelayLineIirTest, LongSignalMatchesModel) {
  constexpr float DELAY_MS = 3.0F;
  constexpr std::size_t TAU = 3 * SAMPLES_PER_MS;
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, DELAY_MS, ALPHA);

  const auto input = noise(LONG_LENGTH);
  EXPECT_EQ(run(line, input, {BLOCK}),
            reference(input, TAU, ALPHA, delay_mode::echo_iir));
}

// ===========================================================================
// Modes and parameters
// ===========================================================================

TEST(DelayLineParamTest, DefaultModeIsIir) {
  delay_line<float> line;
  EXPECT_EQ(line.mode(), delay_mode::echo_iir);

  // Defaults: 250 ms (12000 samples) and alpha = 0.5.
  constexpr std::size_t TAU = 250 * SAMPLES_PER_MS;
  line.prepare(RATE, 2 * TAU);
  line.set_enabled(true);

  const auto output = run(line, impulse(2 * TAU));
  EXPECT_EQ(output[0], 1.0F - DELAY_ALPHA_DEFAULT);  // FIR would give 1
  EXPECT_EQ(output[TAU], DELAY_ALPHA_DEFAULT * (1.0F - DELAY_ALPHA_DEFAULT));
}

TEST(DelayLineParamTest, ModeChangeBetweenBlocksKeepsHistory) {
  constexpr float DELAY_MS = 2.0F;
  constexpr std::size_t TAU = 2 * SAMPLES_PER_MS;
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::bounce_fir, DELAY_MS, ALPHA);

  const auto input = noise(3 * BLOCK);
  const std::span<const float> source(input);
  std::vector<float> output(input.size());
  const std::span<float> target(output);

  line.process(source.first(BLOCK), target.first(BLOCK));
  line.set_mode(delay_mode::echo_iir);
  line.process(source.subspan(BLOCK, BLOCK), target.subspan(BLOCK, BLOCK));
  line.set_mode(delay_mode::bounce_fir);
  line.process(source.last(BLOCK), target.last(BLOCK));

  EXPECT_EQ(output,
            reference(input, {{BLOCK, TAU, ALPHA, delay_mode::bounce_fir},
                              {BLOCK, TAU, ALPHA, delay_mode::echo_iir},
                              {BLOCK, TAU, ALPHA, delay_mode::bounce_fir}}));
}

TEST(DelayLineParamTest, MillisecondsRoundToNearestSample) {
  constexpr std::size_t CD_RATE = 44100;
  constexpr std::size_t CD_TAU = 44;  // 44.1 rounds to 44
  constexpr float DEFAULT_MS = 250.0F;
  constexpr std::size_t DEFAULT_TAU = 12000;  // exact
  constexpr std::size_t LENGTH = 2 * DEFAULT_TAU;
  const auto echo_index = [](std::size_t rate, float delay_ms) -> std::size_t {
    delay_line<float> line;
    line.prepare(rate, LENGTH);
    configure(line, delay_mode::bounce_fir, delay_ms, HALF);
    return first_echo(run(line, impulse(LENGTH)));
  };
  EXPECT_EQ(echo_index(CD_RATE, SHORT_MS), CD_TAU);
  EXPECT_EQ(echo_index(RATE, DEFAULT_MS), DEFAULT_TAU);
}

TEST(DelayLineParamTest, ParameterChangesApplyFromNextBlock) {
  constexpr float FIRST_MS = 2.0F;
  constexpr float SECOND_MS = 3.0F;
  constexpr float SECOND_ALPHA = 0.8F;
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, FIRST_MS, HALF);

  const auto input = noise(2 * BLOCK);
  const std::span<const float> source(input);
  std::vector<float> output(input.size());
  const std::span<float> target(output);

  line.process(source.first(BLOCK), target.first(BLOCK));
  line.set_delay_ms(SECOND_MS);
  line.set_alpha(SECOND_ALPHA);
  line.process(source.last(BLOCK), target.last(BLOCK));

  const segment first{.length = BLOCK,
                      .tau = 2 * SAMPLES_PER_MS,
                      .alpha = HALF,
                      .mode = delay_mode::echo_iir};
  const segment second{.length = BLOCK,
                       .tau = 3 * SAMPLES_PER_MS,
                       .alpha = SECOND_ALPHA,
                       .mode = delay_mode::echo_iir};
  EXPECT_EQ(output, reference(input, {first, second}));
}

TEST(DelayLineParamTest, ClampedParametersAreAudible) {
  constexpr std::size_t MAX_TAU = 2000 * SAMPLES_PER_MS;  // 96000
  constexpr std::size_t SHORT_LENGTH = 2 * SAMPLES_PER_MS;
  constexpr float HUGE_MS = 1e9F;
  constexpr float TOO_HIGH = 2.0F;
  constexpr float TOO_LOW = -1.0F;
  const auto echo_of = [](float delay_ms, float alpha,
                          std::size_t length) -> std::vector<float> {
    delay_line<float> line;
    line.prepare(RATE, length);
    configure(line, delay_mode::bounce_fir, delay_ms, alpha);
    return run(line, impulse(length));
  };

  // 0 ms is clamped to DELAY_MIN_MS = 1 ms, i.e. 48 samples.
  const auto shortest = echo_of(0.0F, HALF, SHORT_LENGTH);
  EXPECT_EQ(shortest[SAMPLES_PER_MS], HALF);
  expect_zero_except(shortest, {0, SAMPLES_PER_MS});

  const auto longest = echo_of(HUGE_MS, HALF, MAX_TAU + SAMPLES_PER_MS);
  EXPECT_EQ(longest[MAX_TAU], HALF);
  expect_zero_except(longest, {0, MAX_TAU});

  const auto loudest = echo_of(SHORT_MS, TOO_HIGH, SHORT_LENGTH);
  EXPECT_EQ(loudest[SAMPLES_PER_MS], DELAY_ALPHA_MAX);
  expect_zero_except(echo_of(SHORT_MS, TOO_LOW, SHORT_LENGTH), {0});
}

// ===========================================================================
// Block handling and state
// ===========================================================================

TEST(DelayLineStateTest, IrregularBlocksMatchSingleBlock) {
  // Sizes include 1 sample, blocks shorter and longer than tau = 48.
  constexpr std::array<std::size_t, 8> SIZES = {1, 20, 47, 48, 1, 100, 7, 33};
  const std::vector<std::size_t> sizes(SIZES.begin(), SIZES.end());
  for (const auto mode : {delay_mode::bounce_fir, delay_mode::echo_iir}) {
    const auto input = noise(SIGNAL_LENGTH);
    delay_line<float> whole;
    delay_line<float> pieces;
    whole.prepare(RATE, SIGNAL_LENGTH);
    pieces.prepare(RATE, SIGNAL_LENGTH);
    configure(whole, mode, SHORT_MS, ALPHA);
    configure(pieces, mode, SHORT_MS, ALPHA);

    EXPECT_EQ(run(pieces, input, sizes), run(whole, input));
  }
}

TEST(DelayLineStateTest, DisableFreezesAndEnableClears) {
  constexpr float DELAY_MS = 2.0F;
  const auto before = noise(BLOCK, 1U);
  const auto bypassed = noise(BLOCK, 2U);
  const auto after = noise(BLOCK, 3U);
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, DELAY_MS, ALPHA);

  run(line, before);
  line.set_enabled(false);
  EXPECT_EQ(run(line, bypassed), bypassed);  // passthrough while bypassed
  line.set_enabled(true);

  delay_line<float> fresh;
  fresh.prepare(RATE, BLOCK);
  configure(fresh, delay_mode::echo_iir, DELAY_MS, ALPHA);
  EXPECT_EQ(run(line, after), run(fresh, after));  // nothing left of before
}

TEST(DelayLineStateTest, ResetClearsHistory) {
  constexpr std::size_t PULSE_LENGTH = SAMPLES_PER_MS / 4;  // shorter than tau
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::bounce_fir, SHORT_MS, HIGH_ALPHA);

  run(line, impulse(PULSE_LENGTH));  // the echo would arrive at n = 48
  line.reset();
  expect_zero_except(run(line, std::vector<float>(BLOCK, 0.0F)), {});
}

TEST(DelayLineStateTest, InPlaceMatchesOutOfPlace) {
  for (const auto mode : {delay_mode::bounce_fir, delay_mode::echo_iir}) {
    const auto input = noise(4 * BLOCK);
    delay_line<float> separate;
    delay_line<float> in_place;
    separate.prepare(RATE, BLOCK);
    in_place.prepare(RATE, BLOCK);
    configure(separate, mode, SHORT_MS, ALPHA);
    configure(in_place, mode, SHORT_MS, ALPHA);

    std::vector<float> buffer = input;
    const std::span<float> data(buffer);
    for (std::size_t offset = 0; offset < data.size(); offset += BLOCK) {
      const auto block = data.subspan(offset, BLOCK);
      in_place.process(block, block);
    }
    EXPECT_EQ(buffer, run(separate, input, {BLOCK}));
  }
}

TEST(DelayLineStateTest, EmptyBlockIsHarmless) {
  const auto input = noise(BLOCK);
  delay_line<float> line;
  delay_line<float> fresh;
  line.prepare(RATE, BLOCK);
  fresh.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, SHORT_MS, ALPHA);
  configure(fresh, delay_mode::echo_iir, SHORT_MS, ALPHA);

  line.process(std::span<const float>{}, std::span<float>{});
  EXPECT_EQ(run(line, input), run(fresh, input));
}

TEST(DelayLineStateTest, ProcessBeforePrepareIsPassthrough) {
  delay_line<float> line;
  configure(line, delay_mode::bounce_fir, SHORT_MS, HIGH_ALPHA);

  const auto input = noise(BLOCK);
  EXPECT_EQ(run(line, input), input);
}

TEST(DelayLineStateTest, PrepareAgainResizesHistory) {
  constexpr std::size_t HIGH_RATE = 2 * RATE;     // 96 kHz
  constexpr std::size_t MAX_TAU = 2 * HIGH_RATE;  // 2000 ms
  delay_line<float> line;
  line.prepare(RATE, BLOCK);
  line.prepare(HIGH_RATE, BLOCK);
  configure(line, delay_mode::bounce_fir, DELAY_MAX_MS, HALF);

  const auto output = run(line, impulse(MAX_TAU + BLOCK), {BLOCK});
  EXPECT_EQ(output[MAX_TAU], HALF);
  expect_zero_except(output, {0, MAX_TAU});
}

// ===========================================================================
// Q1.15
// ===========================================================================

TEST(DelayLineQ15Test, FirEchoAmplitude) {
  constexpr float DELAY_MS = 10.0F;
  constexpr std::size_t TAU = 10 * SAMPLES_PER_MS;
  delay_line<q15_t> line;
  line.prepare(RATE, 2 * TAU);
  configure(line, delay_mode::bounce_fir, DELAY_MS, ALPHA);

  std::vector<q15_t> input(2 * TAU, 0);
  input[0] = Q15_MAX;
  const auto output = run(line, input);

  EXPECT_EQ(output[0], Q15_MAX);
  EXPECT_NEAR(output[TAU], to_q15(ALPHA), 1);  // Q15_MAX is 1 - 2^-15
  for (std::size_t index = 1; index < output.size(); ++index) {
    if (index != TAU) {
      ASSERT_EQ(output[index], 0) << "n = " << index;
    }
  }
}

TEST(DelayLineQ15Test, IirUnityDcGain) {
  // Rounding leaves a dead band: e = y - x stops decaying once
  // |e| (1 - alpha) <= 1/2 LSB, so the bound grows as alpha -> 1.
  constexpr q15_t LEVEL = 16384;  // 0.5
  constexpr std::size_t LENGTH = 2000 * SAMPLES_PER_MS;
  for (const float alpha : {0.0F, HALF, HIGH_ALPHA, DELAY_ALPHA_MAX}) {
    delay_line<q15_t> line;
    line.prepare(RATE, BLOCK);
    configure(line, delay_mode::echo_iir, SHORT_MS, alpha);

    const auto output = run(line, std::vector<q15_t>(LENGTH, LEVEL), {BLOCK});
    const double dead_band = std::floor(HALF / (1.0 - alpha)) + 1.0;
    EXPECT_NEAR(output.back(), LEVEL, dead_band) << "alpha = " << alpha;
  }
}

TEST(DelayLineQ15Test, IirZeroAlphaIsExactIdentity) {
  // beta = 1 is not representable in Q1.15; the stage must still be exact.
  delay_line<q15_t> line;
  line.prepare(RATE, BLOCK);
  configure(line, delay_mode::echo_iir, SHORT_MS, 0.0F);

  const auto input = noise_q15(LONG_LENGTH);
  EXPECT_EQ(run(line, input, {BLOCK}), input);
}

TEST(DelayLineQ15Test, FirSaturatesAtFullScale) {
  constexpr std::size_t TAU = SAMPLES_PER_MS;
  delay_line<q15_t> line;
  line.prepare(RATE, 4 * TAU);
  configure(line, delay_mode::bounce_fir, SHORT_MS, MAX_FEEDBACK);

  // input = MAX for 2 tau, then MIN for 2 tau.
  std::vector<q15_t> input(4 * TAU, Q15_MAX);
  std::ranges::fill(input.begin() + (2 * TAU), input.end(), Q15_MIN);
  const auto output = run(line, input);

  for (std::size_t index = TAU; index < 2 * TAU; ++index) {
    ASSERT_EQ(output[index], Q15_MAX) << "n = " << index;  // MAX + 0.99 MAX
  }
  for (std::size_t index = 3 * TAU; index < 4 * TAU; ++index) {
    ASSERT_EQ(output[index], Q15_MIN) << "n = " << index;  // MIN + 0.99 MIN
  }
}
