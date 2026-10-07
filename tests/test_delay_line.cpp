/**
 * @file test_delay_line.cpp
 * @brief Behavioral tests for the FIR delay line.
 *
 * Developed with assistance from ChatGPT (OpenAI).
 * Human validation: run and review the tests described with this change.
 */

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <span>

#include "dsp/delay_line.h"

namespace {

constexpr std::size_t kSampleRate = 1000;
constexpr float kDelayMs = 3.0f;
constexpr float kAlpha = 0.5f;
constexpr float kTolerance = 1e-6f;

void prepare_rebound(dsp::delay_line<float>& delay, std::size_t block_size) {
  delay.prepare(kSampleRate, block_size);
  delay.set_delay_ms(kDelayMs);
  delay.set_alpha(kAlpha);
  delay.set_enabled(true);
}

}  // namespace

TEST(DelayLineFirTest, ImpulseProducesExactlyOneDelayedCopy) {
  constexpr std::size_t count = 10;
  dsp::delay_line<float> delay;
  prepare_rebound(delay, count);

  std::array<float, count> input{};
  std::array<float, count> output{};
  input[0] = 1.0f;

  delay.process(input, output);

  for (std::size_t i = 0; i < count; ++i) {
    const float expected =
        i == 0 ? 1.0f : (i == 3 ? kAlpha : 0.0f);
    EXPECT_NEAR(output[i], expected, kTolerance)
        << "Sample " << i;
  }
}

TEST(DelayLineFirTest, ZeroAlphaPreservesInputWithExistingHistory) {
  dsp::delay_line<float> delay;
  prepare_rebound(delay, 4);

  const std::array<float, 4> previous{1.0f, 0.5f, -0.5f, 0.25f};
  std::array<float, 4> output{};
  delay.process(previous, output);
  delay.set_alpha(0.0f);

  const std::array<float, 4> input{0.2f, -0.4f, 0.6f, -0.8f};
  delay.process(input, output);

  for (std::size_t i = 0; i < input.size(); ++i) {
    EXPECT_FLOAT_EQ(output[i], input[i]);
  }
}

TEST(DelayLineFirTest, DelayedCopyCrossesBlockBoundary) {
  dsp::delay_line<float> delay;
  prepare_rebound(delay, 2);

  const std::array<float, 2> first{1.0f, 0.0f};
  const std::array<float, 2> silence{};
  std::array<float, 2> output{};

  delay.process(first, output);
  EXPECT_NEAR(output[0], 1.0f, kTolerance);
  EXPECT_NEAR(output[1], 0.0f, kTolerance);

  delay.process(silence, output);
  EXPECT_NEAR(output[0], 0.0f, kTolerance);
  EXPECT_NEAR(output[1], kAlpha, kTolerance);
}

TEST(DelayLineFirTest, ResetRemovesPendingDelayedCopy) {
  dsp::delay_line<float> delay;
  prepare_rebound(delay, 4);

  const std::array<float, 1> impulse{1.0f};
  std::array<float, 1> first_output{};
  delay.process(impulse, first_output);
  delay.reset();

  const std::array<float, 4> silence{};
  std::array<float, 4> output{};
  delay.process(silence, output);

  for (float sample : output) {
    EXPECT_FLOAT_EQ(sample, 0.0f);
  }
}