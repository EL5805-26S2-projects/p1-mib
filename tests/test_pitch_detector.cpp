#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>
#include <span>
#include <vector>

#include "dsp/pitch_detector.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t BLOCK_SIZE = 256;
constexpr std::size_t SIGNAL_SIZE = 8192;
constexpr float SIGNAL_AMPLITUDE = 0.5f;
constexpr double MAX_ERROR_CENTS = 5.0;

std::vector<float> make_sine(double frequency) {
  std::vector<float> signal(SIGNAL_SIZE);

  const double phase_step =
      2.0 * std::numbers::pi_v<double> * frequency /
      static_cast<double>(SAMPLE_RATE);

  for (std::size_t n = 0; n < signal.size(); ++n) {
    signal[n] = static_cast<float>(
        SIGNAL_AMPLITUDE *
        std::sin(phase_step * static_cast<double>(n)));
  }

  return signal;
}

void process_blocks(dsp::pitch_detector<float>& detector,
                    std::span<const float> input,
                    std::span<float> output,
                    std::size_t block_size) {
  ASSERT_EQ(input.size(), output.size());
  ASSERT_GT(block_size, 0u);

  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count =
        std::min(block_size, input.size() - offset);

    detector.process(input.subspan(offset, count),
                     output.subspan(offset, count));

    offset += count;
  }
}

void expect_pitch_near(float measured, double expected) {
  ASSERT_TRUE(std::isfinite(measured));
  ASSERT_GT(measured, 0.0f);

  const double error_cents =
      1200.0 * std::log2(static_cast<double>(measured) / expected);

  EXPECT_LT(std::abs(error_cents), MAX_ERROR_CENTS)
      << "Expected: " << expected << " Hz, measured: "
      << measured << " Hz, error: " << error_cents << " cents";
}

class PitchDetectorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    detector_.prepare(SAMPLE_RATE, BLOCK_SIZE);
    detector_.set_enabled(true);
  }

  void feed(std::span<const float> input) {
    std::vector<float> output(input.size());
    process_blocks(detector_, input, output, BLOCK_SIZE);
  }

  dsp::pitch_detector<float> detector_;
};

TEST(PitchDetectorLifecycle, StartsDisabledWithoutPitch) {
  dsp::pitch_detector<float> detector;

  EXPECT_FALSE(detector.is_enabled());
  EXPECT_EQ(detector.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  detector.prepare(SAMPLE_RATE, BLOCK_SIZE);

  EXPECT_FALSE(detector.is_enabled());
  EXPECT_EQ(detector.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

TEST_F(PitchDetectorTest, SilenceDoesNotProducePitch) {
  const std::vector<float> silence(SIGNAL_SIZE, 0.0f);

  feed(silence);

  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

TEST_F(PitchDetectorTest, ConstantSignalDoesNotProducePitch) {
  const std::vector<float> constant(SIGNAL_SIZE, 0.25f);

  feed(constant);

  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

class PitchDetectorToneTest
    : public PitchDetectorTest,
      public ::testing::WithParamInterface<double> {};

TEST_P(PitchDetectorToneTest, DetectsPureSine) {
  const double frequency = GetParam();
  const auto input = make_sine(frequency);

  feed(input);

  expect_pitch_near(detector_.get_pitch_hz(), frequency);
}

INSTANTIATE_TEST_SUITE_P(
    KnownFrequencies,
    PitchDetectorToneTest,
    ::testing::Values(60.0, 400.0, 440.0, 1000.0));

TEST_F(PitchDetectorTest, PreservesSamplesExactly) {
  auto input = make_sine(440.0);
  input[0] = 0.0f;
  input[1] = -0.0f;
  std::vector<float> output(input.size());

  for (const bool enabled : {false, true}) {
    SCOPED_TRACE(enabled ? "enabled" : "disabled");
    detector_.set_enabled(enabled);
    std::fill(output.begin(), output.end(), 123.0f);

    process_blocks(detector_, input, output, BLOCK_SIZE);

    EXPECT_EQ(std::memcmp(input.data(), output.data(),
                          input.size() * sizeof(float)), 0);
  }
}

TEST_F(PitchDetectorTest, SupportsInPlaceProcessing) {
  auto audio = make_sine(440.0);
  const auto original = audio;

  process_blocks(detector_, std::span<const float>(audio),
                 std::span<float>(audio), BLOCK_SIZE);

  EXPECT_EQ(std::memcmp(audio.data(), original.data(),
                        audio.size() * sizeof(float)), 0);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);
}

TEST(PitchDetectorStreaming, ResultDoesNotDependOnBlockPartition) {
  const auto input = make_sine(440.0);
  std::vector<float> output(input.size());
  const std::array<std::size_t, 4> block_sizes{64, 257, 1024, 4096};

  float reference = dsp::PITCH_NOT_DETECTED;

  for (const std::size_t block_size : block_sizes) {
    SCOPED_TRACE(block_size);
    dsp::pitch_detector<float> detector;
    detector.prepare(SAMPLE_RATE, block_size);
    detector.set_enabled(true);

    process_blocks(detector, input, output, block_size);

    const float measured = detector.get_pitch_hz();
    expect_pitch_near(measured, 440.0);

    if (block_size == block_sizes.front()) {
      reference = measured;
    } else {
      EXPECT_FLOAT_EQ(measured, reference);
    }
  }
}

TEST_F(PitchDetectorTest, UpdatesPitchWhenToneChanges) {
  const auto first_tone = make_sine(400.0);
  const auto second_tone = make_sine(440.0);

  feed(first_tone);
  expect_pitch_near(detector_.get_pitch_hz(), 400.0);

  feed(second_tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);
}

TEST_F(PitchDetectorTest, ClearsPitchAfterSilence) {
  const auto tone = make_sine(440.0);
  const std::vector<float> silence(SIGNAL_SIZE, 0.0f);

  feed(tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);

  feed(silence);
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

TEST_F(PitchDetectorTest, ResetDiscardsPitchAndHistory) {
  const auto tone = make_sine(440.0);

  feed(tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);

  detector_.reset();

  EXPECT_TRUE(detector_.is_enabled());
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  const std::array<float, BLOCK_SIZE> silence{};
  feed(silence);

  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  feed(tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);
}

TEST_F(PitchDetectorTest, DisableAndReenableStartsWithFreshHistory) {
  const auto tone = make_sine(440.0);

  feed(tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);

  detector_.set_enabled(false);
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  feed(tone);
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  detector_.set_enabled(true);
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  const std::array<float, BLOCK_SIZE> silence{};
  feed(silence);
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);

  feed(tone);
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);
}

}  // namespace