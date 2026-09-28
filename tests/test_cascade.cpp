// Student-developed unit tests for dsp::cascade<float>.
// Record the use of AI assistance and the team's validation in IA_MANIFEST.txt.
// This test was made by ChatGPT plus with human guidance and verification

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

#include "dsp/biquad.h"
#include "dsp/cascade.h"

namespace {

constexpr std::size_t kSampleRate = 48000;
constexpr float kTolerance = 2e-6f;

// Both IIR sections have stable, nontrivial feedback coefficients.
constexpr std::array<float, 6> kSectionA = {
    0.6f, 0.2f, 0.1f, 1.0f, -0.25f, 0.08f};
constexpr std::array<float, 6> kSectionB = {
    0.7f, -0.3f, 0.12f, 1.0f, -0.15f, 0.05f};
constexpr std::array<float, 12> kTwoSos = {
    0.6f, 0.2f, 0.1f, 1.0f, -0.25f, 0.08f,
    0.7f, -0.3f, 0.12f, 1.0f, -0.15f, 0.05f};
constexpr std::array<float, 24> kFourSos = {
    0.6f, 0.2f, 0.1f, 1.0f, -0.25f, 0.08f,
    0.7f, -0.3f, 0.12f, 1.0f, -0.15f, 0.05f,
    0.5f, 0.5f, 0.0f, 1.0f,  0.0f,  0.0f,
    1.2f, 0.3f, -0.2f, 2.0f, -0.4f, 0.08f};

std::vector<float> MakeSignal(std::size_t count) {
  std::vector<float> signal(count);
  for (std::size_t i = 0; i < count; ++i) {
    const float t = static_cast<float>(i);
    signal[i] = 0.35f * std::sin(0.071f * t) +
                0.22f * std::cos(0.13f * t);
  }
  return signal;
}

void ExpectSamplesNear(std::span<const float> actual,
                       std::span<const float> expected,
                       float tolerance = kTolerance) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i) {
    SCOPED_TRACE(::testing::Message() << "Sample index: " << i);
    EXPECT_NEAR(actual[i], expected[i], tolerance);
  }
}

std::vector<float> ProcessAll(dsp::cascade<float>& filter,
                              const std::vector<float>& input) {
  std::vector<float> output(input.size(), -99.0f);
  filter.process(input, output);
  return output;
}

// Independent reference: run distinct biquad instances one after another.
std::vector<float> SequentialReference(const std::vector<float>& input,
                                       std::span<const float> sos_matrix) {
  std::vector<float> current = input;
  std::vector<float> next(input.size());

  for (std::size_t stage = 0; stage < sos_matrix.size() / 6; ++stage) {
    dsp::biquad<float> section;
    section.set_coefficients(sos_matrix.subspan(stage * 6, 6));
    section.prepare(kSampleRate, input.size());
    section.process(current, next);
    current.swap(next);
  }
  return current;
}

TEST(CascadeTest, EmptyCascadePassesThrough) {
  dsp::cascade<float> filter;
  filter.prepare(kSampleRate, 64);
  const auto input = MakeSignal(64);

  EXPECT_EQ(filter.num_stages(), 0u);
  ExpectSamplesNear(ProcessAll(filter, input), input, 0.0f);
}

TEST(CascadeTest, EmptyCascadeSupportsExactInPlaceProcessing) {
  dsp::cascade<float> filter;
  filter.prepare(kSampleRate, 32);
  auto samples = MakeSignal(32);
  const auto original = samples;

  filter.process(std::span<const float>(samples), std::span<float>(samples));
  ExpectSamplesNear(samples, original, 0.0f);
}

TEST(CascadeTest, SingleStageMatchesOneBiquad) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kSectionA);
  filter.prepare(kSampleRate, 257);
  const auto input = MakeSignal(257);

  EXPECT_EQ(filter.num_stages(), 1u);
  ExpectSamplesNear(ProcessAll(filter, input),
                    SequentialReference(input, kSectionA));
}

TEST(CascadeTest, TwoStagesMatchSequentialBiquads) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kTwoSos);
  filter.prepare(kSampleRate, 511);
  const auto input = MakeSignal(511);

  EXPECT_EQ(filter.num_stages(), 2u);
  ExpectSamplesNear(ProcessAll(filter, input),
                    SequentialReference(input, kTwoSos));
}

TEST(CascadeTest, FourStagesMatchSequentialBiquads) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kFourSos);
  filter.prepare(kSampleRate, 321);
  const auto input = MakeSignal(321);

  EXPECT_EQ(filter.num_stages(), 4u);
  ExpectSamplesNear(ProcessAll(filter, input),
                    SequentialReference(input, kFourSos));
}

TEST(CascadeTest, TwoFirSectionsHaveKnownImpulseResponse) {
  // (0.5 + 0.5 z^-1) * (1 - z^-1)
  // = 0.5 - 0.5 z^-2, so the impulse response is known exactly.
  constexpr std::array<float, 12> fir_sos = {
      0.5f, 0.5f, 0.0f, 1.0f, 0.0f, 0.0f,
      1.0f, -1.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  const std::vector<float> impulse = {1.0f, 0.0f, 0.0f,
                                      0.0f, 0.0f, 0.0f};
  const std::vector<float> expected = {0.5f, 0.0f, -0.5f,
                                       0.0f, 0.0f, 0.0f};
  dsp::cascade<float> filter;
  filter.set_coefficients(fir_sos);
  filter.prepare(kSampleRate, impulse.size());

  ExpectSamplesNear(ProcessAll(filter, impulse), expected, 0.0f);
}

TEST(CascadeTest, ConsecutiveUnequalBlocksMatchOneWholeBlock) {
  const auto input = MakeSignal(523);
  dsp::cascade<float> whole;
  dsp::cascade<float> blocked;
  whole.set_coefficients(kFourSos);
  blocked.set_coefficients(kFourSos);
  whole.prepare(kSampleRate, input.size());
  blocked.prepare(kSampleRate, 32);

  const auto expected = ProcessAll(whole, input);
  std::vector<float> actual(input.size());
  for (std::size_t offset = 0; offset < input.size();) {
    const auto count = std::min<std::size_t>(
        1 + offset % 23, input.size() - offset);
    blocked.process(std::span<const float>(input.data() + offset, count),
                    std::span<float>(actual.data() + offset, count));
    offset += count;
  }

  ExpectSamplesNear(actual, expected);
  ExpectSamplesNear(actual, SequentialReference(input, kFourSos));
}

TEST(CascadeTest, ExactInPlaceMatchesSeparateInputAndOutput) {
  const auto input = MakeSignal(385);
  dsp::cascade<float> separate;
  dsp::cascade<float> in_place;
  separate.set_coefficients(kFourSos);
  in_place.set_coefficients(kFourSos);
  separate.prepare(kSampleRate, input.size());
  in_place.prepare(kSampleRate, input.size());

  const auto expected = ProcessAll(separate, input);
  auto actual = input;
  in_place.process(std::span<const float>(actual), std::span<float>(actual));
  ExpectSamplesNear(actual, expected);
}

TEST(CascadeTest, ResetClearsStatesButKeepsCoefficients) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kTwoSos);
  filter.prepare(kSampleRate, 64);
  const auto input = MakeSignal(64);
  const auto expected = ProcessAll(filter, input);

  filter.reset();
  EXPECT_EQ(filter.num_stages(), 2u);
  ExpectSamplesNear(ProcessAll(filter, input), expected);
}

TEST(CascadeTest, CallingPrepareAgainResetsStates) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kTwoSos);
  filter.prepare(kSampleRate, 64);
  const auto input = MakeSignal(64);
  const auto expected = ProcessAll(filter, input);

  filter.prepare(kSampleRate, 64);
  ExpectSamplesNear(ProcessAll(filter, input), expected);
}

TEST(CascadeTest, UpdatingSameStageCountPreservesFilterHistory) {
  dsp::cascade<float> filter;
  dsp::biquad<float> reference;
  filter.set_coefficients(kSectionA);
  reference.set_coefficients(kSectionA);
  filter.prepare(kSampleRate, 64);
  reference.prepare(kSampleRate, 64);

  const auto first = MakeSignal(41);
  std::vector<float> first_actual(first.size());
  std::vector<float> first_expected(first.size());
  filter.process(first, first_actual);
  reference.process(first, first_expected);
  ExpectSamplesNear(first_actual, first_expected);

  filter.set_coefficients(kSectionB);
  reference.set_coefficients(kSectionB);
  const auto second = MakeSignal(37);
  std::vector<float> expected(second.size());
  reference.process(second, expected);
  ExpectSamplesNear(ProcessAll(filter, second), expected);
}

TEST(CascadeTest, GrowingAfterPrepareKeepsOldStateAndAddsNewStage) {
  dsp::cascade<float> filter;
  dsp::biquad<float> first_reference;
  dsp::biquad<float> second_reference;
  filter.set_coefficients(kSectionA);
  filter.prepare(kSampleRate, 64);
  first_reference.set_coefficients(kSectionA);
  first_reference.prepare(kSampleRate, 64);
  second_reference.set_coefficients(kSectionB);
  second_reference.prepare(kSampleRate, 64);

  const auto first = MakeSignal(39);
  std::vector<float> ignored(first.size());
  filter.process(first, ignored);
  first_reference.process(first, ignored);

  filter.set_coefficients(kTwoSos);
  EXPECT_EQ(filter.num_stages(), 2u);
  const auto second = MakeSignal(31);
  std::vector<float> intermediate(second.size());
  std::vector<float> expected(second.size());
  first_reference.process(second, intermediate);
  second_reference.process(intermediate, expected);
  ExpectSamplesNear(ProcessAll(filter, second), expected);
}

TEST(CascadeTest, ShrinkingCascadeRemovesExtraSections) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kFourSos);
  filter.prepare(kSampleRate, 128);
  filter.set_coefficients(kSectionA);
  const auto input = MakeSignal(128);

  EXPECT_EQ(filter.num_stages(), 1u);
  ExpectSamplesNear(ProcessAll(filter, input),
                    SequentialReference(input, kSectionA));
}

TEST(CascadeTest, EmptyCoefficientMatrixRemovesAllStages) {
  dsp::cascade<float> filter;
  filter.set_coefficients(kTwoSos);
  filter.prepare(kSampleRate, 32);
  filter.set_coefficients(std::span<const float>{});
  const auto input = MakeSignal(32);

  EXPECT_EQ(filter.num_stages(), 0u);
  ExpectSamplesNear(ProcessAll(filter, input), input, 0.0f);
}

TEST(CascadeTest, NonUnitA0IsNormalizedByBiquad) {
  constexpr std::array<float, 6> non_normalized = {
      1.2f, 0.3f, -0.2f, 2.0f, -0.4f, 0.08f};
  constexpr std::array<float, 6> normalized = {
      0.6f, 0.15f, -0.1f, 1.0f, -0.2f, 0.04f};
  dsp::cascade<float> filter;
  filter.set_coefficients(non_normalized);
  filter.prepare(kSampleRate, 101);
  const auto input = MakeSignal(101);

  ExpectSamplesNear(ProcessAll(filter, input),
                    SequentialReference(input, normalized));
}

TEST(CascadeTest, MalformedMatrixLengthThrowsWithoutChangingStageCount) {
  constexpr std::array<float, 5> short_row = {1, 0, 0, 1, 0};
  constexpr std::array<float, 7> extra_value = {1, 0, 0, 1, 0, 0, 2};
  dsp::cascade<float> filter;
  filter.set_coefficients(kSectionA);

  EXPECT_THROW(filter.set_coefficients(short_row), std::invalid_argument);
  EXPECT_THROW(filter.set_coefficients(extra_value), std::invalid_argument);
  EXPECT_EQ(filter.num_stages(), 1u);
}

TEST(CascadeTest, NearZeroButNonzeroA0Throws) {
  // This is nonzero, so it passes biquad's debug assert, then fails
  // its explicit near-zero validation in debug and release builds.
  constexpr std::array<float, 6> invalid = {
      1.0f, 0.0f, 0.0f, 1e-13f, 0.0f, 0.0f};
  dsp::cascade<float> filter;
  EXPECT_THROW(filter.set_coefficients(invalid), std::invalid_argument);
}

TEST(CascadeDeathTest, ZeroA0IsRejected) {
  constexpr std::array<float, 6> invalid = {
      1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
#ifndef NDEBUG
  // In debug builds the existing biquad asserts BEFORE it can throw.
  EXPECT_DEATH(
      {
        dsp::cascade<float> filter;
        filter.set_coefficients(invalid);
      },
      "Denominator coefficient a0 cannot be zero");
#else
  dsp::cascade<float> filter;
  EXPECT_THROW(filter.set_coefficients(invalid), std::invalid_argument);
#endif
}

TEST(CascadeTest, EmptyInputDoesNotAlterStoredStates) {
  dsp::cascade<float> tested;
  dsp::cascade<float> reference;
  tested.set_coefficients(kTwoSos);
  reference.set_coefficients(kTwoSos);
  tested.prepare(kSampleRate, 64);
  reference.prepare(kSampleRate, 64);
  const auto first = MakeSignal(32);
  ProcessAll(tested, first);
  ProcessAll(reference, first);

  tested.process(std::span<const float>{}, std::span<float>{});
  const auto second = MakeSignal(27);
  ExpectSamplesNear(ProcessAll(tested, second),
                    ProcessAll(reference, second));
}

}  // namespace
