#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

#include "dsp/biquad.h"
#include "dsp/cascade.h"

namespace {

using dsp::q15_t;
using Samples = std::vector<q15_t>;

constexpr std::size_t kSosWidth = 6;
constexpr std::array<q15_t, 24> kSos{
    12000, -6000, 3000, 32767, -18000, 6000,
    16384, 8192, 0, 32767, 4096, 0,
    20000, 0, -4000, 32767, -8000, 2000,
    8192, 4096, 2048, 32767, 0, 0};

Samples make_signal() {
  Samples input(257);
  for (std::size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<q15_t>((static_cast<int>(i % 31) - 15) * 2000);
  }
  return input;
}

// Wiring reference: independent biquad calls with separate buffers.
// These rows use the existing Q15_MAX convention for normalized a0.
Samples sequential_reference(std::span<const q15_t> sos,
                             std::span<const q15_t> input) {
  Samples current(input.begin(), input.end());
  Samples next(input.size());

  for (std::size_t offset = 0; offset < sos.size(); offset += kSosWidth) {
    const auto row = sos.subspan(offset, kSosWidth);
    dsp::biquad<q15_t> section;
    section.prepare(48000, input.size());
    section.set_coefficients(row[0], row[1], row[2], row[4], row[5]);
    section.process(current, next);
    current.swap(next);
  }

  return current;
}

Samples run_cascade(std::span<const q15_t> sos,
                    std::span<const q15_t> input, std::size_t capacity) {
  dsp::cascade<q15_t> chain;
  chain.prepare(48000, capacity);
  chain.set_coefficients(sos);

  Samples output(input.size());
  chain.process(input, output);
  return output;
}

TEST(CascadeQ15Validation, EmptyCascadeCopiesInputExactly) {
  const Samples input = make_signal();

  EXPECT_EQ(run_cascade({}, input, input.size()), input);
}

TEST(CascadeQ15Validation, EmptyCascadeSupportsInPlace) {
  Samples buffer = make_signal();
  const Samples expected = buffer;

  dsp::cascade<q15_t> chain;
  chain.prepare(48000, buffer.size());
  chain.process(buffer, buffer);

  EXPECT_EQ(buffer, expected);
}

TEST(CascadeQ15Validation, OneToFourSectionsMatchSequentialReference) {
  const Samples input = make_signal();

  for (std::size_t stages = 1; stages <= 4; ++stages) {
    const auto sos =
        std::span<const q15_t>(kSos).first(stages * kSosWidth);

    EXPECT_EQ(run_cascade(sos, input, input.size()),
              sequential_reference(sos, input))
        << "Stages " << stages;
  }
}

TEST(CascadeQ15Validation, InPlaceMatchesSequentialReference) {
  const Samples input = make_signal();

  for (std::size_t stages = 1; stages <= 4; ++stages) {
    const auto sos =
        std::span<const q15_t>(kSos).first(stages * kSosWidth);
    Samples buffer = input;

    dsp::cascade<q15_t> chain;
    chain.prepare(48000, input.size());
    chain.set_coefficients(sos);
    chain.process(buffer, buffer);

    EXPECT_EQ(buffer, sequential_reference(sos, input));
  }
}

TEST(CascadeQ15Validation, OversizedBlockSupportsSeparateAndSharedBuffers) {
  const Samples input = make_signal();

  for (std::size_t stages = 1; stages <= 4; ++stages) {
    const auto sos =
        std::span<const q15_t>(kSos).first(stages * kSosWidth);
    const Samples expected = sequential_reference(sos, input);

    EXPECT_EQ(run_cascade(sos, input, 8), expected);

    Samples buffer = input;
    dsp::cascade<q15_t> chain;
    chain.prepare(48000, 8);
    chain.set_coefficients(sos);
    chain.process(buffer, buffer);

    EXPECT_EQ(buffer, expected);
  }
}

TEST(CascadeQ15Validation, BlockPartitionsPreserveEverySectionState) {
  const Samples input = make_signal();
  const Samples expected = sequential_reference(kSos, input);

  for (const std::size_t block :
       std::array<std::size_t, 4>{1, 7, 17, 64}) {
    dsp::cascade<q15_t> chain;
    chain.prepare(48000, block);
    chain.set_coefficients(kSos);
    Samples output(input.size());

    for (std::size_t offset = 0; offset < input.size(); offset += block) {
      const auto count = std::min(block, input.size() - offset);
      chain.process(std::span<const q15_t>(input).subspan(offset, count),
                    std::span<q15_t>(output).subspan(offset, count));
    }

    EXPECT_EQ(output, expected) << "Block size " << block;
  }
}

TEST(CascadeQ15Validation, ResetClearsAllSectionsAndPreservesCoefficients) {
  const Samples input = make_signal();

  dsp::cascade<q15_t> chain;
  chain.prepare(48000, input.size());
  chain.set_coefficients(kSos);

  Samples output(input.size());
  chain.process(input, output);
  chain.reset();
  chain.process(input, output);

  EXPECT_EQ(chain.num_stages(), 4U);
  EXPECT_EQ(output, sequential_reference(kSos, input));
}

TEST(CascadeQ15Validation, EmptyBlockPreservesState) {
  const Samples input = make_signal();
  Samples output(input.size());

  dsp::cascade<q15_t> chain;
  chain.prepare(48000, input.size());
  chain.set_coefficients(kSos);

  chain.process(std::span<const q15_t>(input).first(17),
                std::span<q15_t>(output).first(17));
  chain.process({}, {});
  chain.process(std::span<const q15_t>(input).subspan(17),
                std::span<q15_t>(output).subspan(17));

  EXPECT_EQ(output, sequential_reference(kSos, input));
}

TEST(CascadeQ15Validation, EmptyConfigurationRemovesSections) {
  const Samples input = make_signal();
  Samples output(input.size());

  dsp::cascade<q15_t> chain;
  chain.prepare(48000, input.size());
  chain.set_coefficients(kSos);
  chain.process(input, output);

  chain.set_coefficients({});
  EXPECT_EQ(chain.num_stages(), 0U);

  chain.process(input, output);
  EXPECT_EQ(output, input);
}

TEST(CascadeQ15Validation, RejectsIncompleteSosRow) {
  dsp::cascade<q15_t> chain;
  const std::array<q15_t, 5> invalid{16384, 0, 0, 32767, 0};

  EXPECT_THROW(chain.set_coefficients(invalid), std::invalid_argument);
}

TEST(CascadeQ15Validation, LaterAttenuationCannotRecoverClippedSamples) {
  const std::array<q15_t, 12> sos{
      24576, 24576, 0, 32767, 0, 0,
      16384, 0, 0, 32767, 0, 0};
  const Samples input(8, 24576);
  const Samples output = run_cascade(sos, input, input.size());

  EXPECT_EQ(output[0], 9216);

  for (std::size_t i = 1; i < output.size(); ++i) {
    EXPECT_EQ(output[i], 16384);
    EXPECT_NE(output[i], 18432);
  }

  EXPECT_EQ(output, sequential_reference(sos, input));
}

TEST(CascadeQ15Validation, MovingAttenuationBeforeFirAvoidsClipping) {
  const std::array<q15_t, 12> sos{
      16384, 0, 0, 32767, 0, 0,
      24576, 24576, 0, 32767, 0, 0};
  const Samples input(8, 24576);
  const Samples output = run_cascade(sos, input, input.size());

  EXPECT_EQ(output[0], 9216);

  for (std::size_t i = 1; i < output.size(); ++i) {
    EXPECT_EQ(output[i], 18432);
  }

  EXPECT_EQ(output, sequential_reference(sos, input));
}

}  // namespace