/**
 * @file test_tone_synth.cpp
 * @brief Pruebas del sintetizador mediante frecuencias controladas.
 *
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

#include "dsp/tone_synth.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t BLOCK_SIZE = 256;
constexpr std::size_t MAX_BLOCK_SIZE = 4096;
constexpr std::size_t WARMUP_SAMPLES = 1024;
constexpr double SAMPLE_TOLERANCE = 2.0e-6;
constexpr double TWO_PI = 2.0 * std::numbers::pi_v<double>;

std::size_t transition_samples(std::size_t sample_rate) {
  return std::max(
      std::size_t{1},
      static_cast<std::size_t>(std::ceil(
          dsp::TONE_SYNTH_TRANSITION_SECONDS *
          static_cast<double>(sample_rate))));
}

double sine_at(double frequency, double sample,
               double sample_rate = SAMPLE_RATE) {
  return static_cast<double>(dsp::TONE_SYNTH_AMPLITUDE) *
         std::sin(TWO_PI * frequency * sample / sample_rate);
}

std::vector<float> run_blocks(dsp::tone_synth<float>& synth,
                              std::span<const float> input,
                              std::size_t block_size = BLOCK_SIZE) {
  std::vector<float> output(input.size(), 123.0f);

  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count =
        std::min(block_size, input.size() - offset);

    synth.process(input.subspan(offset, count),
                  std::span<float>(output).subspan(offset, count));
    offset += count;
  }

  return output;
}

class ToneSynthTest : public ::testing::Test {
 protected:
  void SetUp() override {
    synth_.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
    synth_.set_enabled(true);
    synth_.set_mix(1.0f);
  }

  std::vector<float> feed(std::size_t count, float value = 0.0f) {
    const std::vector<float> input(count, value);
    return run_blocks(synth_, input);
  }

  float frequency_{440.0f};
  dsp::tone_synth<float> synth_{[this] { return frequency_; }};
};

TEST(ToneSynthLifecycle, DefaultsAndMissingReader) {
  dsp::tone_synth<float> synth;

  EXPECT_FALSE(synth.is_enabled());
  EXPECT_FLOAT_EQ(synth.get_mix(), dsp::TONE_SYNTH_DEFAULT_MIX);

  synth.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  synth.set_enabled(true);
  synth.set_mix(1.0f);

  const std::vector<float> input(WARMUP_SAMPLES, 0.4f);
  const auto output = run_blocks(synth, input);
  const std::size_t settled = transition_samples(SAMPLE_RATE);

  for (std::size_t i = settled; i < output.size(); ++i) {
    EXPECT_EQ(output[i], 0.0f);
  }
}

TEST(ToneSynthLifecycle, RejectsZeroGeometry) {
  dsp::tone_synth<float> synth;

  EXPECT_THROW(synth.prepare(0, BLOCK_SIZE), std::invalid_argument);
  EXPECT_THROW(synth.prepare(SAMPLE_RATE, 0), std::invalid_argument);
}

TEST(ToneSynthControls, ClampsMixAndRejectsNonfiniteValues) {
  dsp::tone_synth<float> synth;

  synth.set_mix(-1.0f);
  EXPECT_FLOAT_EQ(synth.get_mix(), 0.0f);

  synth.set_mix(2.0f);
  EXPECT_FLOAT_EQ(synth.get_mix(), 1.0f);

  synth.set_mix(0.25f);
  synth.set_mix(std::numeric_limits<float>::quiet_NaN());
  EXPECT_FLOAT_EQ(synth.get_mix(), 0.25f);

  synth.set_mix(std::numeric_limits<float>::infinity());
  EXPECT_FLOAT_EQ(synth.get_mix(), 0.25f);
}

TEST(ToneSynthSignal, MatchesSineAtDifferentRatesAndFrequencies) {
  for (const std::size_t rate : {44100u, 48000u, 96000u}) {
    for (const float frequency : {60.0f, 440.0f, 997.0f, 1000.0f}) {
      SCOPED_TRACE(::testing::Message()
                   << "rate=" << rate << ", frequency=" << frequency);

      dsp::tone_synth<float> synth([frequency] { return frequency; });
      synth.prepare(rate, MAX_BLOCK_SIZE);
      synth.set_enabled(true);
      synth.set_mix(1.0f);

      const std::vector<float> input(MAX_BLOCK_SIZE, 0.0f);
      const auto output = run_blocks(synth, input);

      for (std::size_t n = transition_samples(rate);
           n < output.size(); ++n) {
        EXPECT_NEAR(output[n], sine_at(frequency, n, rate),
                    SAMPLE_TOLERANCE)
            << "sample=" << n;
      }
    }
  }
}

TEST_F(ToneSynthTest, BypassAndZeroMixPreserveSamplesExactly) {
  const std::vector<float> input{
      0.0f, -0.0f, 0.25f, -0.75f, 1.0f, -1.0f};

  synth_.set_enabled(false);
  auto output = run_blocks(synth_, input);

  EXPECT_EQ(std::memcmp(input.data(), output.data(),
                        input.size() * sizeof(float)), 0);

  synth_.set_mix(0.0f);
  synth_.set_enabled(true);
  output = run_blocks(synth_, input);

  EXPECT_EQ(std::memcmp(input.data(), output.data(),
                        input.size() * sizeof(float)), 0);
}

TEST_F(ToneSynthTest, SteadyMixMatchesWeightedSum) {
  constexpr float input_value = 0.3f;

  for (const float mix : {0.0f, 0.25f, 0.5f, 1.0f}) {
    SCOPED_TRACE(mix);

    synth_.set_mix(mix);
    synth_.reset();
    feed(WARMUP_SAMPLES);
    const auto output = feed(BLOCK_SIZE, input_value);

    for (std::size_t n = 0; n < output.size(); ++n) {
      const double tone = sine_at(frequency_, WARMUP_SAMPLES + n);
      const double expected =
          (1.0 - mix) * input_value + mix * tone;

      EXPECT_NEAR(output[n], expected, SAMPLE_TOLERANCE);
    }
  }
}

TEST_F(ToneSynthTest, InvalidPitchImmediatelySilencesOscillator) {
  const std::array<float, 6> invalid{
      0.0f, -1.0f, 24000.0f, 48000.0f,
      std::numeric_limits<float>::infinity(),
      std::numeric_limits<float>::quiet_NaN()};

  for (const float value : invalid) {
    SCOPED_TRACE(value);

    frequency_ = 440.0f;
    synth_.reset();
    feed(WARMUP_SAMPLES);

    frequency_ = value;
    const auto output = feed(BLOCK_SIZE, 0.4f);

    for (const float sample : output) {
      EXPECT_EQ(sample, 0.0f);
    }
  }
}

TEST_F(ToneSynthTest, StartupUsesGradualMixAndAmplitude) {
  const std::size_t length = transition_samples(SAMPLE_RATE);
  const auto output = feed(length + BLOCK_SIZE);

  for (std::size_t n = 0; n < output.size(); ++n) {
    const double progress = std::min(
        1.0, static_cast<double>(n + 1) / length);

    const double expected =
        progress * progress * sine_at(frequency_, n);

    EXPECT_NEAR(output[n], expected, SAMPLE_TOLERANCE);
  }
}

TEST_F(ToneSynthTest, MixChangeFollowsLinearRamp) {
  constexpr float input_value = 0.3f;
  constexpr float target_mix = 0.25f;

  feed(WARMUP_SAMPLES);
  synth_.set_mix(target_mix);

  const std::size_t length = transition_samples(SAMPLE_RATE);
  const auto output = feed(length + BLOCK_SIZE, input_value);

  for (std::size_t n = 0; n < output.size(); ++n) {
    const double progress = std::min(
        1.0, static_cast<double>(n + 1) / length);
    const double mix = 1.0 + (target_mix - 1.0) * progress;

    const double expected =
        (1.0 - mix) * input_value +
        mix * sine_at(frequency_, WARMUP_SAMPLES + n);

    EXPECT_NEAR(output[n], expected, SAMPLE_TOLERANCE);
  }
}

TEST_F(ToneSynthTest, DisableFadesToExactBypass) {
  constexpr float input_value = 0.3f;

  feed(WARMUP_SAMPLES);
  synth_.set_enabled(false);

  const std::size_t length = transition_samples(SAMPLE_RATE);
  const auto output = feed(length + BLOCK_SIZE, input_value);

  for (std::size_t n = 0; n < output.size(); ++n) {
    const double progress = std::min(
        1.0, static_cast<double>(n + 1) / length);
    const double mix = 1.0 - progress;

    const double expected =
        (1.0 - mix) * input_value +
        mix * sine_at(frequency_, WARMUP_SAMPLES + n);

    EXPECT_NEAR(output[n], expected, SAMPLE_TOLERANCE);

    if (n + 1 >= length) {
      EXPECT_EQ(output[n], input_value);
    }
  }

  EXPECT_FLOAT_EQ(synth_.get_mix(), 1.0f);
}

TEST_F(ToneSynthTest, FrequencyChangePreservesPhase) {
  constexpr double first_frequency = 440.0;
  constexpr double second_frequency = 660.0;

  feed(WARMUP_SAMPLES);
  frequency_ = static_cast<float>(second_frequency);

  const double length = transition_samples(SAMPLE_RATE);
  const auto output = feed(WARMUP_SAMPLES);

  for (std::size_t n = 0; n < output.size(); ++n) {
    const double count = static_cast<double>(n);
    const double ramp_count = std::min(count, length);

    const double accumulated_frequency =
        first_frequency * count +
        (second_frequency - first_frequency) *
            (ramp_count * (ramp_count + 1.0) / (2.0 * length) +
             count - ramp_count);

    const double phase =
        TWO_PI * (first_frequency * WARMUP_SAMPLES +
                  accumulated_frequency) / SAMPLE_RATE;

    const double expected =
        dsp::TONE_SYNTH_AMPLITUDE * std::sin(phase);

    EXPECT_NEAR(output[n], expected, SAMPLE_TOLERANCE)
        << "sample=" << n;
  }
}

TEST(ToneSynthStreaming, TransitionsDoNotDependOnBlockPartition) {
  float frequency = 440.0f;
  dsp::tone_synth<float> whole([&] { return frequency; });
  dsp::tone_synth<float> split([&] { return frequency; });

  whole.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  split.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);

  const std::array<float, 7> frequencies{
      440.0f, 660.0f, 660.0f, 660.0f, 660.0f, 0.0f, 440.0f};
  const std::array<float, 7> mixes{
      1.0f, 1.0f, 0.25f, 0.25f, 0.25f, 1.0f, 1.0f};
  const std::array<bool, 7> enabled{
      true, true, true, false, true, true, true};
  const std::vector<float> input(389, 0.3f);

  for (std::size_t event = 0; event < frequencies.size(); ++event) {
    SCOPED_TRACE(event);
    frequency = frequencies[event];

    whole.set_mix(mixes[event]);
    split.set_mix(mixes[event]);
    whole.set_enabled(enabled[event]);
    split.set_enabled(enabled[event]);

    const auto expected = run_blocks(whole, input, input.size());
    const auto actual = run_blocks(split, input, 31);

    EXPECT_EQ(actual, expected);
  }
}

TEST_F(ToneSynthTest, ResetRestoresStateAndPreservesControls) {
  synth_.set_mix(0.25f);
  feed(WARMUP_SAMPLES);
  synth_.reset();

  EXPECT_TRUE(synth_.is_enabled());
  EXPECT_FLOAT_EQ(synth_.get_mix(), 0.25f);

  dsp::tone_synth<float> fresh([this] { return frequency_; });
  fresh.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  fresh.set_enabled(true);
  fresh.set_mix(0.25f);

  const std::vector<float> input(WARMUP_SAMPLES, 0.3f);
  EXPECT_EQ(run_blocks(synth_, input), run_blocks(fresh, input));
}

TEST_F(ToneSynthTest, SupportsExactInPlaceProcessing) {
  std::vector<float> input(WARMUP_SAMPLES);

  for (std::size_t n = 0; n < input.size(); ++n) {
    input[n] = static_cast<float>(sine_at(220.0, n));
  }

  synth_.set_mix(0.5f);
  const auto expected = run_blocks(synth_, input);

  synth_.reset();
  auto actual = input;

  for (std::size_t offset = 0; offset < actual.size();
       offset += BLOCK_SIZE) {
    auto block = std::span<float>(actual).subspan(offset, BLOCK_SIZE);
    synth_.process(std::span<const float>(block), block);
  }

  EXPECT_EQ(actual, expected);
}

TEST(ToneSynthLifecycle, EmptyBlockDoesNotReadPitch) {
  int reads = 0;
  dsp::tone_synth<float> synth([&] {
    ++reads;
    return 440.0f;
  });

  synth.prepare(SAMPLE_RATE, BLOCK_SIZE);
  synth.set_enabled(true);
  synth.process(std::span<const float>{}, std::span<float>{});

  EXPECT_EQ(reads, 0);
}

TEST(ToneSynthPlatform, ControlsAreLockFreeOnTarget) {
  std::atomic<float> mix{0.5f};
  std::atomic<bool> enabled{false};

  EXPECT_TRUE(mix.is_lock_free());
  EXPECT_TRUE(enabled.is_lock_free());
}

TEST(ToneSynthQ15, PlaceholderPreservesSamples) {
  dsp::tone_synth<dsp::q15_t> synth;
  synth.prepare(SAMPLE_RATE, BLOCK_SIZE);

  const std::array<dsp::q15_t, 5> input{
      -32768, -16384, 0, 16384, 32767};
  std::array<dsp::q15_t, 5> output{};

  synth.process(input, output);
  EXPECT_EQ(output, input);

  synth.reset();
  synth.process(input, output);
  EXPECT_EQ(output, input);
}

}  // namespace