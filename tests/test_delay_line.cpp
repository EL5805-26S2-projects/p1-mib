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
#include <vector>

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

void prepare_echo(dsp::delay_line<float>& delay,
                  std::size_t block_size) {
  prepare_rebound(delay, block_size);
  delay.set_mode(dsp::delay_mode::echo);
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

TEST(DelayLineEchoTest, ImpulseMatchesAnalyticalResponse) {
  constexpr std::size_t count = 10;
  dsp::delay_line<float> delay;
  prepare_echo(delay, count);

  std::array<float, count> input{};
  std::array<float, count> output{};
  input[0] = 1.0f;

  const std::array<float, count> expected{
      0.5f, 0.0f, 0.0f,
      0.25f, 0.0f, 0.0f,
      0.125f, 0.0f, 0.0f,
      0.0625f};

  delay.process(input, output);

  for (std::size_t i = 0; i < count; ++i) {
    EXPECT_NEAR(output[i], expected[i], kTolerance)
        << "Sample " << i;
  }
}

TEST(DelayLineEchoTest, ConstantInputConvergesToUnityGain) {
  constexpr std::size_t count = 6000;
  constexpr float input_level = 0.25f;
  constexpr float dc_tolerance = 1e-5f;
  const std::array<float, 3> alphas{0.0f, 0.5f, 0.99f};

  const std::vector<float> input(count, input_level);
  std::vector<float> output(count);

  for (float alpha : alphas) {
    dsp::delay_line<float> delay;
    prepare_echo(delay, count);
    delay.set_alpha(alpha);
    delay.process(input, output);

    for (std::size_t i = count - 3; i < count; ++i) {
      EXPECT_NEAR(output[i], input_level, dc_tolerance)
          << "Alpha " << alpha << ", sample " << i;
    }
  }
}

TEST(DelayLineEchoTest, ZeroAlphaPreservesInputWithExistingHistory) {
  dsp::delay_line<float> delay;
  prepare_echo(delay, 4);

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

TEST(DelayLineModeTest, SwitchingModesClearsPreviousHistory) {
  const std::array<dsp::delay_mode, 2> modes{
      dsp::delay_mode::rebound, dsp::delay_mode::echo};

  for (std::size_t i = 0; i < modes.size(); ++i) {
    dsp::delay_line<float> delay;
    prepare_rebound(delay, 4);
    delay.set_mode(modes[i]);

    const std::array<float, 1> impulse{1.0f};
    std::array<float, 1> first_output{};
    delay.process(impulse, first_output);

    delay.set_mode(modes[1 - i]);

    const std::array<float, 4> silence{};
    std::array<float, 4> output{};
    delay.process(silence, output);

    for (float sample : output) {
      EXPECT_FLOAT_EQ(sample, 0.0f);
    }
  }
}

TEST(DelayLineModeTest, SelectingSameModePreservesHistory) {
  dsp::delay_line<float> delay;
  prepare_echo(delay, 3);

  const std::array<float, 1> impulse{1.0f};
  std::array<float, 1> first_output{};
  delay.process(impulse, first_output);

  delay.set_mode(dsp::delay_mode::echo);

  const std::array<float, 3> silence{};
  std::array<float, 3> output{};
  delay.process(silence, output);

  EXPECT_NEAR(output[0], 0.0f, kTolerance);
  EXPECT_NEAR(output[1], 0.0f, kTolerance);
  EXPECT_NEAR(output[2], 0.25f, kTolerance);
}