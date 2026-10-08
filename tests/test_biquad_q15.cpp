// AI assistance: OpenAI ChatGPT — Q15 tests and independent reference.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "core/audio_types.h"
#include "dsp/biquad.h"

namespace {

using dsp::q15_t;
using Coefficients = std::array<q15_t, 5>;
using Samples = std::vector<q15_t>;

constexpr Coefficients kIir{12000, -6000, 3000, -18000, 6000};

void configure(dsp::biquad<q15_t>& filter, const Coefficients& c) {
  filter.set_coefficients(c[0], c[1], c[2], c[3], c[4]);
}

Samples make_signal() {
  Samples input(257);
  for (std::size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<q15_t>((static_cast<int>(i % 31) - 15) * 2000);
  }
  return input;
}

Samples run_filter(const Coefficients& coefficients,
                   std::span<const q15_t> input) {
  dsp::biquad<q15_t> filter;
  filter.prepare(48000, input.size());
  configure(filter, coefficients);

  Samples output(input.size());
  filter.process(input, output);
  return output;
}

// Independent arithmetic oracle: exact integer-valued products in double,
// division and floor instead of the production helper and bit shifts.
// The output is quantized at EVERY sample before entering feedback.
Samples reference_df1(const Coefficients& c,
                      std::span<const q15_t> input) {
  Samples output(input.size());

  for (std::size_t n = 0; n < input.size(); ++n) {
    double accumulator = static_cast<double>(c[0]) * input[n];

    if (n >= 1) {
      accumulator += static_cast<double>(c[1]) * input[n - 1];
      accumulator -= static_cast<double>(c[3]) * output[n - 1];
    }
    if (n >= 2) {
      accumulator += static_cast<double>(c[2]) * input[n - 2];
      accumulator -= static_cast<double>(c[4]) * output[n - 2];
    }

    const double rounded = std::floor(accumulator / 32768.0 + 0.5);
    output[n] = static_cast<q15_t>(
        std::clamp(rounded, -32768.0, 32767.0));
  }

  return output;
}

TEST(BiquadQ15Validation, DefaultIdentityWithinOneLsbForAllInputs) {
  Samples input(65536);
  for (std::size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<q15_t>(static_cast<int>(i) - 32768);
  }

  dsp::biquad<q15_t> filter;
  filter.prepare(48000, input.size());

  Samples output(input.size());
  filter.process(input, output);

  for (std::size_t i = 0; i < input.size(); ++i) {
    ASSERT_LE(std::abs(static_cast<int>(output[i]) - input[i]), 1)
        << "Sample " << i;
  }
}

TEST(BiquadQ15Validation, FirImpulseHasExpectedTaps) {
  const Coefficients c{16384, 8192, -4096, 0, 0};
  const Samples input{16384, 0, 0, 0, 0};
  const Samples expected{8192, 4096, -2048, 0, 0};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, NegativeA1ProducesDecayingPositiveResponse) {
  const Coefficients c{16384, 0, 0, -16384, 0};
  const Samples input{16384, 0, 0, 0, 0};
  const Samples expected{8192, 4096, 2048, 1024, 512};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, PositiveA1ProducesAlternatingResponse) {
  const Coefficients c{16384, 0, 0, 16384, 0};
  const Samples input{16384, 0, 0, 0, 0};
  const Samples expected{8192, -4096, 2048, -1024, 512};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, HalfwayRoundingGoesTowardPositiveInfinity) {
  const Coefficients c{16384, 0, 0, 0, 0};
  const Samples input{1, -1, 3, -3};
  const Samples expected{1, 0, 2, -1};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, MinusOneTimesMinusOneSaturates) {
  const Coefficients c{-32768, 0, 0, 0, 0};
  const Samples input{-32768};
  const Samples expected{32767};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, WideAccumulatorSaturatesBothSigns) {
  const Coefficients c{-32768, -32768, -32768, 0, 0};
  const Samples input{-32768, -32768, -32768, 32767, 32767, 32767};
  const Samples expected{32767, 32767, 32767, 32767, -32766, -32768};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, CancellationHappensBeforeSaturation) {
  const Coefficients c{32767, 32767, -32767, 0, 0};
  const Samples input{32767, 32767, 32767};
  const Samples expected{32766, 32767, 32766};

  EXPECT_EQ(run_filter(c, input), expected);
}

TEST(BiquadQ15Validation, MatchesIndependentReferenceWithAllFiveTerms) {
  const Samples input = make_signal();

  EXPECT_EQ(run_filter(kIir, input), reference_df1(kIir, input));
}

TEST(BiquadQ15Validation, FeedbackUsesSaturatedOutput) {
  const Coefficients c{32767, 16384, 0, -16384, 0};
  const Samples input{32767, 32767, 0, 0, 0, 0, -32768, -32768, 0};
  const Samples output = run_filter(c, input);

  ASSERT_EQ(output[1], 32767);
  EXPECT_EQ(output, reference_df1(c, input));
}

TEST(BiquadQ15Validation, BlockPartitionsMatchSingleBlockExactly) {
  const Samples input = make_signal();
  const Samples expected = run_filter(kIir, input);

  for (const std::size_t block :
       std::array<std::size_t, 5>{1, 2, 7, 17, 64}) {
    dsp::biquad<q15_t> filter;
    filter.prepare(48000, block);
    configure(filter, kIir);
    Samples output(input.size());

    for (std::size_t offset = 0; offset < input.size(); offset += block) {
      const auto count = std::min(block, input.size() - offset);
      filter.process(std::span<const q15_t>(input).subspan(offset, count),
                     std::span<q15_t>(output).subspan(offset, count));
    }

    EXPECT_EQ(output, expected) << "Block size " << block;
  }
}

TEST(BiquadQ15Validation, InPlaceMatchesSeparateBuffers) {
  Samples buffer = make_signal();
  const Samples expected = run_filter(kIir, buffer);

  dsp::biquad<q15_t> filter;
  filter.prepare(48000, buffer.size());
  configure(filter, kIir);
  filter.process(buffer, buffer);

  EXPECT_EQ(buffer, expected);
}

TEST(BiquadQ15Validation, ResetClearsHistoryAndPreservesCoefficients) {
  const Samples input = make_signal();
  const Samples expected = run_filter(kIir, input);

  dsp::biquad<q15_t> filter;
  filter.prepare(48000, input.size());
  configure(filter, kIir);

  Samples output(input.size());
  filter.process(input, output);
  filter.reset();
  filter.process(input, output);

  EXPECT_EQ(output, expected);
}

TEST(BiquadQ15Validation, EmptyBlockPreservesHistory) {
  dsp::biquad<q15_t> filter;
  filter.prepare(48000, 1);
  configure(filter, Coefficients{16384, 0, 0, -16384, 0});

  const Samples impulse{16384};
  const Samples silence{0};
  Samples output(1);

  filter.process(impulse, output);
  ASSERT_EQ(output[0], 8192);

  filter.process({}, {});
  filter.process(silence, output);

  EXPECT_EQ(output[0], 4096);
}

TEST(BiquadQ15Validation, SosNormalizationMatchesRepresentableRatios) {
  const std::array<q15_t, 6> sos{8192, 4096, 0, 16384, -4096, 0};
  const Coefficients normalized{16384, 8192, 0, -8192, 0};
  const Samples input = make_signal();

  dsp::biquad<q15_t> filter;
  filter.prepare(48000, input.size());
  filter.set_coefficients(sos);

  Samples output(input.size());
  filter.process(input, output);

  EXPECT_EQ(output, reference_df1(normalized, input));
}

// Characterizes an existing setter limitation: 0.5 / 0.25 = 2.0
// is clipped to Q15_MAX. This does NOT preserve the requested filter.
TEST(BiquadQ15Validation, ExistingNormalizationClipsOutOfRangeRatio) {
  const std::array<q15_t, 6> sos{16384, 0, 0, 8192, 0, 0};
  const Samples input{8192};
  Samples output(1);

  dsp::biquad<q15_t> filter;
  filter.prepare(48000, 1);
  filter.set_coefficients(sos);
  filter.process(input, output);

  EXPECT_EQ(output[0], 8192);
  EXPECT_NE(output[0], 16384);
}

}  // namespace