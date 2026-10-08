#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>
#include <span>
#include <vector>
#include <limits>
#include <random>
#include <string>

#include <filesystem>
#include <fstream>
#include <iomanip>

#include "dsp/pitch_detector.h"

namespace dsp {

struct pitch_detector_test_access {
  struct Snapshot {
    std::vector<float> window;
    std::vector<float> difference;
    std::vector<float> normalized;
    std::size_t min_period;
    std::size_t max_period;
    std::size_t selected_period;
    double refined_period;
    std::size_t comparison_size;
  };

  static Snapshot capture(const pitch_detector<float>& detector) {
    const std::size_t selected =
        detector.has_signal() ? detector.select_period() : 0;

    const double refined =
        selected == 0 ? 0.0 : detector.refine_period(selected);

    return {
        detector.analysis_window_,
        detector.difference_,
        detector.normalized_difference_,
        detector.min_period_,
        detector.max_period_,
        selected,
        refined,
        detector.smoothed_window_.size() - (detector.max_period_ + 1),
    };
  }
};

}  // namespace dsp

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t BLOCK_SIZE = 256;
constexpr std::size_t SIGNAL_SIZE = 8192;
constexpr float SIGNAL_AMPLITUDE = 0.5f;
constexpr double MAX_ERROR_CENTS = 5.0;

std::vector<float> make_sine(double frequency, double phase = 0.0) {
  std::vector<float> signal(SIGNAL_SIZE);

  const double phase_step =
      2.0 * std::numbers::pi_v<double> * frequency /
      static_cast<double>(SAMPLE_RATE);

  for (std::size_t n = 0; n < signal.size(); ++n) {
    signal[n] = static_cast<float>(
        SIGNAL_AMPLITUDE *
        std::sin(phase_step * static_cast<double>(n) + phase));
  }

  return signal;
}

void add_noise(std::vector<float>& signal, double snr_db,
               unsigned int seed) {
  std::mt19937 generator(seed);
  std::normal_distribution<double> distribution(0.0, 1.0);
  std::vector<double> noise(signal.size());

  double signal_energy = 0.0;
  double noise_energy = 0.0;

  for (std::size_t i = 0; i < signal.size(); ++i) {
    const double sample = static_cast<double>(signal[i]);
    noise[i] = distribution(generator);
    signal_energy += sample * sample;
    noise_energy += noise[i] * noise[i];
  }

  const double power_ratio = std::pow(10.0, snr_db / 10.0);
  const double scale =
      std::sqrt(signal_energy / (noise_energy * power_ratio));

  for (std::size_t i = 0; i < signal.size(); ++i) {
    signal[i] = static_cast<float>(
        static_cast<double>(signal[i]) + scale * noise[i]);
  }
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

struct PitchQuality {
  double worst_error_cents{0.0};
  std::size_t missing_estimates{0};
  std::size_t checked_estimates{0};
};

PitchQuality measure_quality(std::span<const float> input,
                             double expected) {
  dsp::pitch_detector<float> detector;
  detector.prepare(SAMPLE_RATE, BLOCK_SIZE);
  detector.set_enabled(true);
  std::vector<float> output(BLOCK_SIZE);
  PitchQuality result;

  constexpr std::size_t evaluation_start = SIGNAL_SIZE / 2;

  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count =
        std::min(BLOCK_SIZE, input.size() - offset);
    detector.process(input.subspan(offset, count),
                     std::span<float>(output).first(count));
    offset += count;

    if (offset < evaluation_start) {
      continue;
    }

    ++result.checked_estimates;
    const float measured = detector.get_pitch_hz();

    if (!std::isfinite(measured) || measured <= 0.0f) {
      ++result.missing_estimates;
      continue;
    }

    const double error =
        1200.0 * std::log2(static_cast<double>(measured) / expected);
    result.worst_error_cents =
        std::max(result.worst_error_cents, std::abs(error));
  }

  return result;
}

struct PitchLatency {
  double first_detection_ms{std::numeric_limits<double>::infinity()};
  double first_accurate_ms{std::numeric_limits<double>::infinity()};
};

PitchLatency measure_latency(double frequency, std::size_t block_size,
                             std::size_t onset) {
  const auto tone = make_sine(frequency);
  std::vector<float> input(onset + tone.size(), 0.0f);
  std::copy(tone.begin(), tone.end(), input.data() + onset);
  std::vector<float> output(block_size);
  dsp::pitch_detector<float> detector;
  detector.prepare(SAMPLE_RATE, block_size);
  detector.set_enabled(true);
  PitchLatency result;

  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count =
        std::min(block_size, input.size() - offset);
    detector.process(std::span<const float>(input).subspan(offset, count),
                     std::span<float>(output).first(count));
    offset += count;

    const float measured = detector.get_pitch_hz();
    if (offset <= onset || !std::isfinite(measured) || measured <= 0.0f) {
      continue;
    }

    const double elapsed_ms =
        1000.0 * static_cast<double>(offset - onset) / SAMPLE_RATE;
    if (!std::isfinite(result.first_detection_ms)) {
      result.first_detection_ms = elapsed_ms;
    }

    const double error =
        1200.0 * std::log2(static_cast<double>(measured) / frequency);
    if (std::abs(error) < MAX_ERROR_CENTS) {
      result.first_accurate_ms = elapsed_ms;
      return result;
    }
  }

  return result;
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

TEST(PitchDetectorQuality, EstimatesNoisySinesWithinFiveCents) {
  const std::array<double, 10> frequencies{
      60.0, 61.0, 73.4, 110.0, 220.0,
      440.0, 659.25, 880.0, 997.0, 1000.0};
  const std::array<double, 2> snr_values{20.1, 30.0};

  double worst_error = 0.0;
  std::size_t missing = 0;

  for (const double frequency : frequencies) {
    for (const double snr : snr_values) {
      for (unsigned int seed = 1; seed <= 3; ++seed) {
        SCOPED_TRACE(::testing::Message()
                     << "frequency=" << frequency
                     << ", SNR=" << snr << ", seed=" << seed);

        auto signal = make_sine(frequency, 0.7 * seed);
        add_noise(signal, snr, seed);
        const auto result = measure_quality(signal, frequency);

        EXPECT_GT(result.checked_estimates, 0u);
        EXPECT_EQ(result.missing_estimates, 0u);
        EXPECT_LT(result.worst_error_cents, MAX_ERROR_CENTS);

        worst_error = std::max(worst_error, result.worst_error_cents);
        missing += result.missing_estimates;
      }
    }
  }

  RecordProperty("worst_error_cents", std::to_string(worst_error));
  RecordProperty("missing_estimates", std::to_string(missing));
}

TEST(PitchDetectorQuality, FirstAccurateEstimateBefore100msOfAudio) {
  const std::array<double, 3> frequencies{60.0, 440.0, 1000.0};
  const std::array<std::size_t, 3> block_sizes{64, 256, 1024};
  const std::array<std::size_t, 2> onsets{0, 4233};

  double worst_detection = 0.0;
  double worst_accurate = 0.0;

  for (const double frequency : frequencies) {
    for (const std::size_t block_size : block_sizes) {
      for (const std::size_t onset : onsets) {
        SCOPED_TRACE(::testing::Message()
                     << "frequency=" << frequency
                     << ", block=" << block_size << ", onset=" << onset);

        const auto result = measure_latency(frequency, block_size, onset);
        EXPECT_TRUE(std::isfinite(result.first_detection_ms));
        EXPECT_LT(result.first_accurate_ms, 100.0);

        worst_detection =
            std::max(worst_detection, result.first_detection_ms);
        worst_accurate =
            std::max(worst_accurate, result.first_accurate_ms);
      }
    }
  }

  RecordProperty("first_detection_ms", std::to_string(worst_detection));
  RecordProperty("first_accurate_ms", std::to_string(worst_accurate));
}

TEST_F(PitchDetectorTest, RecordsOutOfRangeBehavior) {
  for (const double frequency : {20.0, 1500.0}) {
    SCOPED_TRACE(frequency);
    detector_.reset();

    const auto signal = make_sine(frequency);
    feed(signal);

    const float measured = detector_.get_pitch_hz();
    EXPECT_TRUE(std::isfinite(measured));
    EXPECT_GE(measured, 0.0f);

    const std::string key =
        frequency == 20.0 ? "input_20_hz" : "input_1500_hz";
    RecordProperty(key, std::to_string(measured));
  }
}

// ===========================================================================
// Edge cases: empty blocks, corrupted samples, near silence and the exact
// limits of the search range.
// ===========================================================================

TEST_F(PitchDetectorTest, EmptyBlockIsANoOp) {
  std::span<const float> empty_in;
  std::span<float> empty_out;

  for (const bool enabled : {false, true}) {
    SCOPED_TRACE(enabled ? "enabled" : "disabled");
    detector_.set_enabled(enabled);
    EXPECT_NO_THROW(detector_.process(empty_in, empty_out));
    EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
  }

  // The no-op left the detector fully operational afterwards.
  detector_.set_enabled(true);
  feed(make_sine(440.0));
  expect_pitch_near(detector_.get_pitch_hz(), 440.0);
}

TEST_F(PitchDetectorTest, NonFiniteSamplesNeverYieldAnInvalidPitch) {
  const std::array<float, 4> corrupt{
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity(),
      0.0f};
  std::vector<float> input(SIGNAL_SIZE);
  for (std::size_t n = 0; n < input.size(); ++n) {
    input[n] = corrupt[n % corrupt.size()];
  }

  std::vector<float> output(input.size(), 123.0f);
  process_blocks(detector_, input, output, BLOCK_SIZE);

  // The audio path is a plain copy: corrupted samples pass through as is.
  EXPECT_EQ(std::memcmp(input.data(), output.data(),
                        input.size() * sizeof(float)),
            0);
  // The energy gate rejects the window, so the estimate stays a real
  // number (PITCH_NOT_DETECTED), never NaN or infinity.
  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

TEST_F(PitchDetectorTest, NearSilenceStaysUndetected) {
  // 0.5 * 1e-3 of amplitude is a mean square of 1.25e-7, a quarter of the
  // MIN_SIGNAL_MEAN_SQUARE gate: a well-shaped waveform the detector must
  // still treat as silence instead of inventing a pitch for it.
  auto input = make_sine(440.0);
  for (float& sample : input) {
    sample *= 1.0e-3f;
  }

  feed(input);

  EXPECT_EQ(detector_.get_pitch_hz(), dsp::PITCH_NOT_DETECTED);
}

TEST_F(PitchDetectorTest, DetectsAtBothSearchRangeLimits) {
  const std::array<double, 2> frequencies{
      static_cast<double>(dsp::PITCH_MIN_HZ),
      static_cast<double>(dsp::PITCH_MAX_HZ)};

  for (const double frequency : frequencies) {
    SCOPED_TRACE(frequency);
    detector_.reset();

    feed(make_sine(frequency));
    expect_pitch_near(detector_.get_pitch_hz(), frequency);
  }
}

TEST_F(PitchDetectorTest, FrequenciesJustOutsideTheSearchRangeStaySane) {
  const std::array<double, 2> frequencies{
      static_cast<double>(dsp::PITCH_MIN_HZ) - 1.0,
      static_cast<double>(dsp::PITCH_MAX_HZ) + 1.0};

  for (const double frequency : frequencies) {
    SCOPED_TRACE(frequency);
    detector_.reset();

    feed(make_sine(frequency));

    // Whatever the estimator does outside its window, the answer is a
    // real number: either nothing detected or a frequency inside the
    // searchable band, never a wild value.
    const float measured = detector_.get_pitch_hz();
    ASSERT_TRUE(std::isfinite(measured));
    ASSERT_GE(measured, 0.0f);

    if (measured > 0.0f) {
      EXPECT_GE(measured, dsp::PITCH_MIN_HZ * 0.9f);
      EXPECT_LE(measured, dsp::PITCH_MAX_HZ * 1.1f);
    }
  }
}

using PitchSnapshot = dsp::pitch_detector_test_access::Snapshot;

struct PitchDiagnosticCase {
  double frequency;
  double snr_db;
  unsigned int seed;
};

double measure_snr(std::span<const float> clean,
                   std::span<const float> noisy) {
  double signal_energy = 0.0;
  double noise_energy = 0.0;

  for (std::size_t i = 0; i < clean.size(); ++i) {
    const double signal = static_cast<double>(clean[i]);
    const double noise = static_cast<double>(noisy[i]) - signal;

    signal_energy += signal * signal;
    noise_energy += noise * noise;
  }

  if (noise_energy == 0.0) {
    return std::numeric_limits<double>::infinity();
  }

  return 10.0 * std::log10(signal_energy / noise_energy);
}

std::size_t lowest_near_expected(const PitchSnapshot& snapshot,
                                double expected_period) {
  constexpr double relative_radius = 0.05;

  const std::size_t begin = std::max(
      snapshot.min_period,
      static_cast<std::size_t>(
          std::floor(expected_period * (1.0 - relative_radius))));

  const std::size_t end = std::min(
      snapshot.normalized.size() - 1,
      static_cast<std::size_t>(
          std::ceil(expected_period * (1.0 + relative_radius))));

  std::size_t best = begin;
  for (std::size_t tau = begin + 1; tau <= end; ++tau) {
    if (snapshot.normalized[tau] < snapshot.normalized[best]) {
      best = tau;
    }
  }

  return best;
}

void write_diagnostic_curve(std::ostream& output,
                            const PitchDiagnosticCase& scenario,
                            std::size_t end_sample,
                            const PitchSnapshot& snapshot) {
  for (std::size_t tau = 0; tau < snapshot.difference.size(); ++tau) {
    output << scenario.frequency << ','
           << scenario.snr_db << ','
           << scenario.seed << ','
           << end_sample << ','
           << tau << ','
           << snapshot.difference[tau] << ','
           << snapshot.normalized[tau] << '\n';
  }
}

void run_pitch_diagnostic(const PitchDiagnosticCase& scenario,
                          std::ostream& summary,
                          std::ostream& curves) {
  constexpr std::size_t block_size = 512;
  const auto clean = make_sine(scenario.frequency, 0.7 * scenario.seed);
  auto noisy = clean;
  add_noise(noisy, scenario.snr_db, scenario.seed);

  dsp::pitch_detector<float> detector;
  detector.prepare(SAMPLE_RATE, block_size);
  detector.set_enabled(true);
  std::vector<float> output(block_size);

  for (std::size_t offset = 0; offset < noisy.size(); offset += block_size) {
    detector.process(
        std::span<const float>(noisy).subspan(offset, block_size), output);
    const std::size_t end_sample = offset + block_size;
    if (end_sample < SIGNAL_SIZE / 2) {
      continue;
    }

    const auto snapshot = dsp::pitch_detector_test_access::capture(detector);
    const auto clean_window = std::span<const float>(clean).subspan(
        end_sample - snapshot.window.size(), snapshot.window.size());
    const auto actual_window = std::span<const float>(snapshot.window);
    const std::size_t comparison_size = snapshot.comparison_size;
    const double expected_period = SAMPLE_RATE / scenario.frequency;
    const std::size_t nearby = lowest_near_expected(snapshot, expected_period);
    const float pitch = detector.get_pitch_hz();
    const double error = pitch > 0.0f
        ? 1200.0 * std::log2(static_cast<double>(pitch) / scenario.frequency)
        : std::numeric_limits<double>::quiet_NaN();

    summary << scenario.frequency << ',' << scenario.snr_db << ','
            << scenario.seed << ',' << end_sample << ',' << pitch << ','
            << error << ',' << measure_snr(clean_window, actual_window) << ','
            << measure_snr(clean_window.first(comparison_size),
                           actual_window.first(comparison_size)) << ','
            << expected_period << ',' << snapshot.selected_period << ','
            << snapshot.refined_period << ',' << nearby << ','
            << snapshot.normalized[nearby] << '\n';

    write_diagnostic_curve(curves, scenario, end_sample, snapshot);
  }
}

TEST(PitchDetectorDiagnostics, DISABLED_ExportNoisyWindows) {
  const std::array<PitchDiagnosticCase, 6> scenarios{{
      {60.0, 20.1, 1},
      {60.0, 30.0, 1},
      {61.0, 20.1, 3},
      {73.4, 20.1, 1},
      {220.0, 20.1, 2},
      {440.0, 20.1, 1},
  }};

  const std::filesystem::path directory =
      "results/pitch/diagnostics";
  std::filesystem::create_directories(directory);

  std::ofstream summary(directory / "summary.csv");
  std::ofstream curves(directory / "curves.csv");
  ASSERT_TRUE(summary.is_open());
  ASSERT_TRUE(curves.is_open());

  summary << std::setprecision(17);
  curves << std::setprecision(17);

  summary << "frequency_hz,target_snr_db,seed,end_sample,pitch_hz,"
             "error_cents,window_snr_db,raw_prefix_snr_db,"
             "expected_period,selected_period,refined_period,"
             "lowest_near_expected,lowest_normalized_value\n";

  curves << "frequency_hz,target_snr_db,seed,end_sample,"
            "tau,difference,normalized_difference\n";

  for (const auto& scenario : scenarios) {
    SCOPED_TRACE(::testing::Message()
                 << "frequency=" << scenario.frequency
                 << ", SNR=" << scenario.snr_db
                 << ", seed=" << scenario.seed);
    run_pitch_diagnostic(scenario, summary, curves);
  }

  summary.flush();
  curves.flush();
  ASSERT_TRUE(summary.good());
  ASSERT_TRUE(curves.good());
}

}  // namespace