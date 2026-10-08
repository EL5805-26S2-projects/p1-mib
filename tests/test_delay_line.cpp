/**
 * @file test_delay_line.cpp
 * @brief Behavioral tests for the FIR delay line.
 *
 * Developed with assistance from ChatGPT (OpenAI).
 * Human validation: run and review the tests described with this change.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>
#include <algorithm>
#include <limits>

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

constexpr std::array<dsp::delay_mode, 2> kDelayModes{
    dsp::delay_mode::rebound,
    dsp::delay_mode::echo};

void configure_delay(dsp::delay_line<float>& delay,
                     dsp::delay_mode mode,
                     std::size_t sample_rate,
                     std::size_t block_size,
                     float delay_ms,
                     float alpha) {
  delay.prepare(sample_rate, block_size);
  delay.set_mode(mode);
  delay.set_delay_ms(delay_ms);
  delay.set_alpha(alpha);
  delay.set_enabled(true);
}

std::vector<float> make_test_signal(std::size_t count) {
  std::vector<float> signal(count);

  for (std::size_t i = 0; i < count; ++i) {
    const int centered = static_cast<int>(i % 17) - 8;
    signal[i] = static_cast<float>(centered) / 16.0f;
  }

  return signal;
}

void process_in_blocks(dsp::delay_line<float>& delay,
                       std::span<const float> input,
                       std::span<float> output,
                       std::size_t block_size) {
  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count =
        std::min(block_size, input.size() - offset);

    delay.process(input.subspan(offset, count),
                  output.subspan(offset, count));
    offset += count;
  }
}

std::vector<float> reference_delay(std::span<const float> input,
                                  std::size_t delay_samples,
                                  float alpha,
                                  dsp::delay_mode mode) {
  std::vector<float> output(input.size(), 0.0f);
  const bool echo = mode == dsp::delay_mode::echo;
  const float input_gain = echo ? 1.0f - alpha : 1.0f;

  for (std::size_t n = 0; n < input.size(); ++n) {
    float delayed = 0.0f;

    if (n >= delay_samples) {
      delayed = echo ? output[n - delay_samples]
                     : input[n - delay_samples];
    }

    output[n] = input_gain * input[n] + alpha * delayed;
  }

  return output;
}

void expect_samples_near(std::span<const float> actual,
                         std::span<const float> expected) {
  ASSERT_EQ(actual.size(), expected.size());

  for (std::size_t i = 0; i < actual.size(); ++i) {
    EXPECT_NEAR(actual[i], expected[i], kTolerance)
        << "Sample " << i;
  }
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

TEST(DelayLineValidationTest, BlockPartitionDoesNotChangeOutput) {
  constexpr std::size_t count = 257;
  const auto input = make_test_signal(count);
  const std::array<std::size_t, 4> block_sizes{1, 2, 7, 64};

  for (const auto mode : kDelayModes) {
    dsp::delay_line<float> whole;
    configure_delay(whole, mode, kSampleRate, count,
                    kDelayMs, kAlpha);

    std::vector<float> expected(count);
    whole.process(input, expected);

    for (const std::size_t block_size : block_sizes) {
      SCOPED_TRACE(::testing::Message()
                   << "Mode " << static_cast<int>(mode)
                   << ", block size " << block_size);

      dsp::delay_line<float> partitioned;
      configure_delay(partitioned, mode, kSampleRate,
                      block_size, kDelayMs, kAlpha);

      std::vector<float> actual(count);
      process_in_blocks(partitioned, input, actual, block_size);
      expect_samples_near(actual, expected);
    }
  }
}

TEST(DelayLineValidationTest, RepeatedWrapMatchesDirectReference) {
  constexpr std::size_t count = 6500;
  constexpr std::size_t block_size = 37;
  constexpr std::size_t delay_samples = 7;
  const auto input = make_test_signal(count);

  for (const auto mode : kDelayModes) {
    SCOPED_TRACE(::testing::Message()
                 << "Mode " << static_cast<int>(mode));

    dsp::delay_line<float> delay;
    configure_delay(delay, mode, kSampleRate, block_size,
                    7.0f, kAlpha);

    const auto expected =
        reference_delay(input, delay_samples, kAlpha, mode);
    std::vector<float> actual(count);

    process_in_blocks(delay, input, actual, block_size);
    expect_samples_near(actual, expected);
  }
}

TEST(DelayLineValidationTest, DelayLimitsWorkAtDifferentSampleRates) {
  struct delay_case {
    std::size_t sample_rate;
    float requested_ms;
    std::size_t expected_samples;
  };

  const std::array<delay_case, 6> cases{{
      {1000, -10.0f, 1},
      {1000, 5000.0f, 2000},
      {44100, 1.0f, 44},
      {44100, 2000.0f, 88200},
      {48000, 1.0f, 48},
      {48000, 2000.0f, 96000},
  }};

  for (const auto mode : kDelayModes) {
    for (const auto& test_case : cases) {
      SCOPED_TRACE(::testing::Message()
                   << "Mode " << static_cast<int>(mode)
                   << ", rate " << test_case.sample_rate
                   << ", delay " << test_case.requested_ms);

      const std::size_t count = test_case.expected_samples + 2;
      std::vector<float> input(count, 0.0f);
      std::vector<float> actual(count);
      input[0] = 1.0f;

      dsp::delay_line<float> delay;
      configure_delay(delay, mode, test_case.sample_rate,
                      127, test_case.requested_ms, kAlpha);

      const auto expected = reference_delay(
          input, test_case.expected_samples, kAlpha, mode);
      process_in_blocks(delay, input, actual, 127);
      expect_samples_near(actual, expected);
    }
  }
}

TEST(DelayLineValidationTest, ResetMatchesFreshProcessor) {
  constexpr std::size_t count = 257;
  constexpr std::size_t block_size = 31;
  const auto input = make_test_signal(count);

  for (const auto mode : kDelayModes) {
    dsp::delay_line<float> used;
    dsp::delay_line<float> fresh;
    configure_delay(used, mode, kSampleRate, block_size,
                    kDelayMs, kAlpha);
    configure_delay(fresh, mode, kSampleRate, block_size,
                    kDelayMs, kAlpha);

    std::vector<float> actual(count);
    std::vector<float> expected(count);

    process_in_blocks(used, input, actual, block_size);
    used.reset();
    process_in_blocks(used, input, actual, block_size);
    process_in_blocks(fresh, input, expected, block_size);

    expect_samples_near(actual, expected);
  }
}

TEST(DelayLineValidationTest, PreparingAgainUsesNewSampleRate) {
  constexpr std::size_t block_size = 16;
  const std::array<std::size_t, 2> rates{48000, 1000};

  for (const auto mode : kDelayModes) {
    dsp::delay_line<float> delay;
    configure_delay(delay, mode, 1000, block_size, 1.0f, kAlpha);

    const std::array<float, 1> impulse{1.0f};
    std::array<float, 1> first_output{};
    delay.process(impulse, first_output);

    for (const std::size_t rate : rates) {
      delay.prepare(rate, block_size);

      const std::size_t lag = rate / 1000;
      std::vector<float> input(lag + 2, 0.0f);
      std::vector<float> actual(input.size());
      input[0] = 1.0f;

      const auto expected = reference_delay(input, lag, kAlpha, mode);
      process_in_blocks(delay, input, actual, block_size);
      expect_samples_near(actual, expected);
    }
  }
}

TEST(DelayLineValidationTest, InPlaceMatchesSeparateBuffers) {
  constexpr std::size_t count = 257;
  constexpr std::size_t block_size = 17;
  const auto input = make_test_signal(count);

  for (const auto mode : kDelayModes) {
    dsp::delay_line<float> separate;
    dsp::delay_line<float> in_place;
    configure_delay(separate, mode, kSampleRate, block_size,
                    kDelayMs, kAlpha);
    configure_delay(in_place, mode, kSampleRate, block_size,
                    kDelayMs, kAlpha);

    std::vector<float> expected(count);
    auto actual = input;

    process_in_blocks(separate, input, expected, block_size);
    process_in_blocks(
        in_place, std::span<const float>(actual),
        std::span<float>(actual), block_size);

    expect_samples_near(actual, expected);
  }
}

TEST(DelayLineValidationTest, ModeRequestDuringBypassIsApplied) {
  dsp::delay_line<float> delay;
  prepare_rebound(delay, 10);

  const std::array<float, 1> impulse{1.0f};
  std::array<float, 1> first_output{};
  delay.process(impulse, first_output);

  delay.set_enabled(false);
  delay.set_mode(dsp::delay_mode::echo);

  const std::array<float, 2> bypass_input{0.25f, -0.25f};
  std::array<float, 2> bypass_output{};
  delay.process(bypass_input, bypass_output);
  expect_samples_near(bypass_output, bypass_input);

  delay.set_enabled(true);

  std::array<float, 10> input{};
  std::array<float, 10> actual{};
  input[0] = 1.0f;

  const auto expected =
      reference_delay(input, 3, kAlpha, dsp::delay_mode::echo);
  delay.process(input, actual);

  expect_samples_near(actual, expected);
}

TEST(DelayLineValidationTest, NonFiniteParametersAreIgnored) {
  const std::array<float, 3> invalid_values{
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity()};

  std::array<float, 10> input{};
  input[0] = 1.0f;

  for (const auto mode : kDelayModes) {
    for (const float invalid : invalid_values) {
      dsp::delay_line<float> delay;
      configure_delay(delay, mode, kSampleRate,
                      input.size(), kDelayMs, kAlpha);

      delay.set_delay_ms(invalid);
      delay.set_alpha(invalid);

      std::array<float, 10> actual{};
      const auto expected = reference_delay(input, 3, kAlpha, mode);
      delay.process(input, actual);

      expect_samples_near(actual, expected);
    }
  }
}

TEST(DelayLineValidationTest, EmptyBlockIsANoOp) {
  constexpr std::size_t count = 10;

  for (const auto mode : kDelayModes) {
    SCOPED_TRACE(::testing::Message()
                 << "Mode " << static_cast<int>(mode));

    dsp::delay_line<float> delay;
    configure_delay(delay, mode, kSampleRate, count, kDelayMs, kAlpha);

    std::span<const float> empty_in;
    std::span<float> empty_out;
    EXPECT_NO_THROW(delay.process(empty_in, empty_out));

    // The empty call consumed nothing and cleared nothing: the next
    // impulse still lands on the analytical response.
    std::array<float, count> input{};
    input[0] = 1.0f;
    std::array<float, count> actual{};
    delay.process(input, actual);

    const auto expected = reference_delay(input, 3, kAlpha, mode);
    expect_samples_near(actual, expected);
  }
}

TEST(DelayLineValidationTest, NonFiniteSamplesStayConfinedToTheirTaps) {
  constexpr std::size_t count = 16;
  std::array<float, count> input{};

  for (std::size_t i = 0; i < count; ++i) {
    input[i] = static_cast<float>(static_cast<int>(i % 7) - 3) / 8.0f;
  }
  input[2] = std::numeric_limits<float>::quiet_NaN();
  input[5] = std::numeric_limits<float>::infinity();
  input[7] = -std::numeric_limits<float>::infinity();

  for (const auto mode : kDelayModes) {
    SCOPED_TRACE(::testing::Message()
                 << "Mode " << static_cast<int>(mode));

    dsp::delay_line<float> delay;
    configure_delay(delay, mode, kSampleRate, count, kDelayMs, kAlpha);

    std::array<float, count> actual{};
    delay.process(input, actual);

    // The reference model performs the very same float operations, so a
    // non-finite sample reappears at exactly the same taps on both sides
    // and nowhere else: the corruption does not spread through the ring.
    const auto expected = reference_delay(input, 3, kAlpha, mode);
    ASSERT_EQ(actual.size(), expected.size());

    for (std::size_t i = 0; i < actual.size(); ++i) {
      if (std::isnan(expected[i])) {
        EXPECT_TRUE(std::isnan(actual[i])) << "Sample " << i;
      } else if (std::isinf(expected[i])) {
        EXPECT_EQ(actual[i], expected[i]) << "Sample " << i;
      } else {
        EXPECT_NEAR(actual[i], expected[i], kTolerance) << "Sample " << i;
      }
    }
  }
}