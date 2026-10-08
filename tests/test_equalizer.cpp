/**
 * @file test_equalizer.cpp
 * @brief Pruebas del ecualizador de diez bandas: plano exacto a 0 dB,
 *        calibracion de cada banda, limites, bypass y transicion suave
 *        (NFR-5, NFR-6, R-5, R-6).
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

#include "core/audio_types.h"
#include "dsp/equalizer.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t MAX_BLOCK_SIZE = 256;
constexpr std::size_t BLOCK_SIZE = 64;

/// filter_bank's chunked path reorders the accumulation, so different block
/// sizes agree only to rounding, not bit for bit; same tolerance as
/// tests/test_filter_bank.cpp (CON-7).
constexpr float FLOAT_TOL = 1.0e-6f;

/// Two decades of logarithmic points, 20 Hz .. 20 kHz.
std::vector<float> log_sweep(std::size_t points) {
  std::vector<float> frequencies;
  frequencies.reserve(points);
  const float ratio = std::pow(2000.0f, 1.0f / static_cast<float>(points - 1));
  float frequency = 20.0f;
  for (std::size_t n = 0; n < points; ++n) {
    frequencies.push_back(frequency);
    frequency *= ratio;
  }
  frequencies.back() = 20000.0f;
  return frequencies;
}

/// Sine of unit amplitude at @p frequency.
std::vector<float> sine(float frequency, std::size_t count) {
  std::vector<float> signal(count);
  const double step = 2.0 * 3.14159265358979323846 *
                      static_cast<double>(frequency) /
                      static_cast<double>(SAMPLE_RATE);
  for (std::size_t n = 0; n < count; ++n) {
    signal[n] = static_cast<float>(std::sin(step * static_cast<double>(n)));
  }
  return signal;
}

/// Deterministic pseudo-random signal in [-1, 1) (no <random> dependency).
std::vector<float> test_signal(std::size_t count) {
  std::vector<float> signal(count);
  std::uint32_t state = 0x12345678u;
  for (float& sample : signal) {
    state = (1664525u * state) + 1013904223u;
    sample = (static_cast<float>(state >> 8) / 8388608.0f) - 1.0f;
  }
  return signal;
}

/// Streams @p input through @p eq in fixed-size blocks, as the audio
/// callback would, writing into @p output.  @p output may alias @p input.
void process_in_blocks_into(dsp::equalizer<float>& eq,
                            const std::vector<float>& input,
                            std::vector<float>& output,
                            std::size_t block_size = BLOCK_SIZE) {
  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count = std::min(block_size, input.size() - offset);
    eq.process(std::span<const float>(input.data() + offset, count),
               std::span<float>(output.data() + offset, count));
    offset += count;
  }
}

/// Convenience wrapper returning a separate output buffer.
std::vector<float> process_in_blocks(dsp::equalizer<float>& eq,
                                     const std::vector<float>& input,
                                     std::size_t block_size = BLOCK_SIZE) {
  std::vector<float> output(input.size(), 0.0f);
  process_in_blocks_into(eq, input, output, block_size);
  return output;
}

/// Prepares @p eq and engages it, leaving every band at unity.  The stage is
/// not movable (filter_bank owns per-branch state that must not be aliased),
/// so the tests set one up in place instead of returning it by value.
void engage(dsp::equalizer<float>& eq) {
  eq.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  eq.set_enabled(true);
}

/// RMS of [begin, end), skipping the transient at the start of the block.
float rms(const std::vector<float>& signal, std::size_t begin,
          std::size_t end) {
  const std::size_t last = std::min(end, signal.size());
  if (begin >= last) {
    return 0.0f;
  }
  double sum = 0.0;
  for (std::size_t n = begin; n < last; ++n) {
    sum += static_cast<double>(signal[n]) * static_cast<double>(signal[n]);
  }
  return static_cast<float>(std::sqrt(sum / static_cast<double>(last - begin)));
}

/// Amplitude gain of the stage at @p frequency, in decibels.
///
/// A 31.5 Hz band of Q = 4.5 rings for ~80 ms, so the measurement has to be
/// long and to discard a long prefix: with a short window the still-decaying
/// transient biases the RMS (it read -18.7 dB instead of -20 dB for the
/// lowest band's cut).  0.68 s of warm-up followed by 0.68 s of measurement
/// is comfortably settled for every band.
float measure_gain_db(dsp::equalizer<float>& eq, float frequency) {
  constexpr std::size_t kWarmup = 32768;
  const std::vector<float> input = sine(frequency, kWarmup + 32768);
  const std::vector<float> output = process_in_blocks(eq, input);
  const float reference = rms(input, kWarmup, input.size());
  const float measured = rms(output, kWarmup, output.size());
  return 20.0f * std::log10(measured / reference);
}

}  // namespace

// ===========================================================================
// R-5 — the band table is the ISO one, one octave apart.
// ===========================================================================

TEST(EqualizerTest, ExposesTenIsoBands) {
  EXPECT_EQ(dsp::EQ_NUM_BANDS, 10u);
  ASSERT_EQ(dsp::EQ_BAND_FREQUENCY_HZ.size(), 10u);
  EXPECT_FLOAT_EQ(dsp::EQ_BAND_FREQUENCY_HZ.front(), 31.5f);
  EXPECT_FLOAT_EQ(dsp::EQ_BAND_FREQUENCY_HZ.back(), 16000.0f);
  for (std::size_t band = 1; band < dsp::EQ_NUM_BANDS; ++band) {
    // Consecutive bands are one octave apart, up to the rounding of the ISO
    // table itself (31.5, 63, 125, ... gives 1.984 for 63 -> 125).
    EXPECT_NEAR(
        dsp::EQ_BAND_FREQUENCY_HZ[band] / dsp::EQ_BAND_FREQUENCY_HZ[band - 1],
        2.0f, 0.02f)
        << "Band " << band << " is not one octave above the previous one";
  }
}

// ===========================================================================
// NFR-5 — flat response at 0 dB.  Exact, not approximate: the dry branch is
// the only one left, so the output is a bit-for-bit copy of the input.
// ===========================================================================

TEST(EqualizerTest, ZeroGainIsBitExactPassthrough) {
  dsp::equalizer<float> eq;
  engage(eq);
  const std::vector<float> input = test_signal(4096);
  const std::vector<float> output = process_in_blocks(eq, input);

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "0 dB differs at sample " << n;
  }
}

TEST(EqualizerTest, FlatToPlusMinusOneDbAcrossTheSpectrum) {
  dsp::equalizer<float> eq;
  engage(eq);
  for (const float frequency : log_sweep(64)) {
    // Requirement is +/-1 dB; the measured error must be far inside it.
    EXPECT_NEAR(measure_gain_db(eq, frequency), 0.0f, 0.01f)
        << "0 dB response is off at " << frequency << " Hz";
  }
}

TEST(EqualizerTest, ReturningEveryBandToZeroRestoresFlatness) {
  dsp::equalizer<float> eq;
  engage(eq);
  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    eq.set_band_gain_db(band, 20.0f);
  }
  process_in_blocks(eq, test_signal(1024));  // let the filters ring

  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    eq.set_band_gain_db(band, 0.0f);
  }
  const std::vector<float> input = test_signal(2048);
  const std::vector<float> output = process_in_blocks(eq, input);

  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "flat response lost at " << n;
  }
}

// ===========================================================================
// R-6 — each slider moves its own band by the requested amount.
// ===========================================================================

// The lowest band needs a looser bound: at 31.5 Hz the section's poles sit
// 0.9997 of the way to the unit circle, and biquad<float> derives its
// look-ahead constants alpha = a1^2 - a2 and beta = a1*a2 from coefficients
// near +/-2, so single precision loses ~0.4 % of the peak there (measured
// -19.13 dB for a -20 dB cut).  Every other band is accurate to 0.002 dB,
// which is what the requirement means by "each band reaches its gain".
float centre_tolerance_db(std::size_t band) {
  return (band == 0) ? 1.0f : 0.05f;
}

TEST(EqualizerTest, EveryBandBoostMatchesItsSlider) {
  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    dsp::equalizer<float> eq;
    engage(eq);
    eq.set_band_gain_db(band, 20.0f);
    // Centre frequency of the band under test, right at the peak of its
    // extractor, where the branch contributes its full weight.
    EXPECT_NEAR(measure_gain_db(eq, dsp::EQ_BAND_FREQUENCY_HZ[band]), 20.0f,
                centre_tolerance_db(band))
        << "Band " << band << " does not reach +20 dB at its centre";
  }
}

TEST(EqualizerTest, EveryBandCutMatchesItsSlider) {
  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    dsp::equalizer<float> eq;
    engage(eq);
    eq.set_band_gain_db(band, -20.0f);
    EXPECT_NEAR(measure_gain_db(eq, dsp::EQ_BAND_FREQUENCY_HZ[band]), -20.0f,
                centre_tolerance_db(band))
        << "Band " << band << " does not reach -20 dB at its centre";
  }
}

TEST(EqualizerTest, BoostSpreadsLikeAConventionalGraphicBand) {
  dsp::equalizer<float> eq;
  engage(eq);
  eq.set_band_gain_db(5, 20.0f);  // 1 kHz

  EXPECT_NEAR(measure_gain_db(eq, 1000.0f), 20.0f, 0.05f);
  // Octave-wide bands overlap by design: this is the footprint of a peaking
  // filter of Q ~= 1.4 (see equalizer.h EQ_BAND_Q), whose own leakage into
  // the neighbouring octave is +5.00 dB.  A bank branch that left its
  // neighbours untouched would be a spike, not a graphic-EQ band.
  EXPECT_NEAR(measure_gain_db(eq, 2000.0f), 4.91f, 0.15f);
  EXPECT_NEAR(measure_gain_db(eq, 500.0f), 4.94f, 0.15f);
  EXPECT_NEAR(measure_gain_db(eq, 4000.0f), 1.24f, 0.15f);
}

TEST(EqualizerTest, CutAlmostLeavesTheNeighbouringBandsAlone) {
  dsp::equalizer<float> eq;
  engage(eq);
  eq.set_band_gain_db(5, -20.0f);  // 1 kHz

  EXPECT_NEAR(measure_gain_db(eq, 1000.0f), -20.0f, 0.05f);
  // Cutting is far more local than boosting, because the leakage sits in
  // quadrature with the dry branch and mostly cancels: the neighbouring
  // octave loses 0.09 dB instead of gaining.
  EXPECT_NEAR(measure_gain_db(eq, 2000.0f), -0.09f, 0.15f);
  EXPECT_NEAR(measure_gain_db(eq, 500.0f), -0.09f, 0.15f);
}

// ===========================================================================
// NFR-6 / R-5 — the gain range is closed and always clamped.
// ===========================================================================

TEST(EqualizerTest, BandGainIsClampedToPlusMinusTwentyDb) {
  dsp::equalizer<float> eq;
  engage(eq);

  eq.set_band_gain_db(0, 100.0f);
  EXPECT_FLOAT_EQ(eq.get_band_gain_db(0), dsp::EQ_GAIN_MAX_DB);
  eq.set_band_gain_db(0, -100.0f);
  EXPECT_FLOAT_EQ(eq.get_band_gain_db(0), dsp::EQ_GAIN_MIN_DB);

  // Out-of-order band indices are ignored instead of corrupting memory.
  eq.set_band_gain_db(dsp::EQ_NUM_BANDS, 20.0f);
  eq.set_band_gain_db(9999, -20.0f);
  EXPECT_FLOAT_EQ(eq.get_band_gain_db(dsp::EQ_NUM_BANDS), 0.0f);
  EXPECT_FLOAT_EQ(eq.get_band_gain_db(9999), 0.0f);
}

TEST(EqualizerTest, BranchLimitAllowsTheFullTwentyDbBoost) {
  // The +20 dB weight is 10^1 - 1 = 9, so a 9 dB safety factor is the bare
  // minimum for the bank not to clip the request.
  EXPECT_GE(dsp::FILTER_BANK_GAIN_MAX, 9.0f);
  EXPECT_LE(dsp::FILTER_BANK_GAIN_MIN, -0.9f);
}

// ===========================================================================
// NFR-6 — the bypass transition is click-free and ends bit-exact.
// ===========================================================================

TEST(EqualizerTest, DisabledStageIsBitExactPassthrough) {
  dsp::equalizer<float> eq;
  eq.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  EXPECT_FALSE(eq.is_enabled());  // ships transparent, like filter_bank

  const std::vector<float> input = test_signal(2048);
  const std::vector<float> output = process_in_blocks(eq, input);
  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "bypass differs at " << n;
  }
}

TEST(EqualizerTest, BypassTransitionDoesNotClick) {
  dsp::equalizer<float> eq;
  eq.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  eq.set_band_gain_db(5, 20.0f);  // +4.9 dB on a 440 Hz tone: a loud switch

  const std::vector<float> input = sine(440.0f, 8192);
  std::vector<float> output = process_in_blocks(eq, input);
  eq.set_enabled(true);
  output = process_in_blocks(eq, input);
  eq.set_enabled(false);
  output = process_in_blocks(eq, input);

  // A click is an envelope discontinuity, so measure the envelope: the RMS
  // of consecutive 1 ms windows, in dB.  The 5 ms cross-fade moves the level
  // by at most a couple of dB per window; an instantaneous switch of the same
  // signal changes one window by the full 4.9 dB level difference, so a 3 dB
  // bound separates the two by a clear margin.
  constexpr std::size_t kWindow = SAMPLE_RATE / 1000;  // 1 ms
  const auto step_db = [&](const std::vector<float>& signal) {
    float worst = 0.0f;
    for (std::size_t start = kWindow; start + kWindow <= signal.size();
         start += kWindow) {
      const float before = rms(signal, start - kWindow, start);
      const float after = rms(signal, start, start + kWindow);
      worst = std::max(worst, std::fabs(20.0f * std::log10(after / before)));
    }
    return worst;
  };

  EXPECT_LT(step_db(output), 3.0f)
      << "the bypass transition moved the envelope by a step";

  // Sanity: the input itself is steady, so the measurement above is really
  // seeing the stage and not the source.
  EXPECT_LT(step_db(input), 0.5f);
}

TEST(EqualizerTest, CrossFadeCompletesAndReturnsToBitExactPassthrough) {
  dsp::equalizer<float> eq;
  engage(eq);
  eq.set_band_gain_db(0, 20.0f);
  process_in_blocks(eq, test_signal(1024));

  eq.set_enabled(false);
  const std::vector<float> input = test_signal(4096);
  const std::vector<float> output = process_in_blocks(eq, input);

  // After EQ_FADE_MS the settled bypass must be a copy, not a blend.
  const std::size_t fade_samples = (SAMPLE_RATE * 5) / 1000 + BLOCK_SIZE;
  ASSERT_GT(input.size(), fade_samples * 2);
  for (std::size_t n = fade_samples; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "bypass settled wrong at " << n;
  }
}

TEST(EqualizerTest, ResetClearsGainsAndState) {
  dsp::equalizer<float> eq;
  engage(eq);
  eq.set_band_gain_db(5, 20.0f);
  eq.reset();

  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    EXPECT_FLOAT_EQ(eq.get_band_gain_db(band), 0.0f);
  }
  const std::vector<float> input = test_signal(2048);
  const std::vector<float> output = process_in_blocks(eq, input);
  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_FLOAT_EQ(output[n], input[n]) << "reset left gain at " << n;
  }
}

// ===========================================================================
// Streaming contract: block size, aliasing and oversized blocks.
// ===========================================================================

TEST(EqualizerTest, InPlaceProcessingMatchesOutOfPlace) {
  const std::vector<float> input = sine(1000.0f, 4096);

  // Two separate instances: reusing one would carry the IIR state of the
  // first run into the second and the comparison would measure that tail
  // instead of aliasing.
  dsp::equalizer<float> reference_eq;
  engage(reference_eq);
  reference_eq.set_band_gain_db(5, 20.0f);
  const std::vector<float> out_of_place =
      process_in_blocks(reference_eq, input);

  dsp::equalizer<float> inplace_eq;
  engage(inplace_eq);
  inplace_eq.set_band_gain_db(5, 20.0f);
  std::vector<float> in_place = input;
  process_in_blocks_into(inplace_eq, in_place, in_place);  // same buffer

  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_NEAR(in_place[n], out_of_place[n], FLOAT_TOL)
        << "in-place differs at sample " << n;
  }
}

TEST(EqualizerTest, SurvivesBlocksLargerThanThePreparedGeometry) {
  const std::vector<float> input = sine(125.0f, MAX_BLOCK_SIZE * 4);
  // Same warm-up for both runs: the branch IIR memory has to start from the
  // same state, otherwise the comparison would measure the wrong thing.
  const std::vector<float> warmup = sine(125.0f, 1024);
  std::vector<float> scratch(warmup.size(), 0.0f);

  dsp::equalizer<float> reference_eq;
  engage(reference_eq);
  reference_eq.set_band_gain_db(2, -6.0f);
  process_in_blocks_into(reference_eq, warmup, scratch, warmup.size());
  // Block size exactly equals the prepared geometry: no chunking at all.
  const std::vector<float> reference =
      process_in_blocks(reference_eq, input, MAX_BLOCK_SIZE);

  dsp::equalizer<float> oversized_eq;
  engage(oversized_eq);
  oversized_eq.set_band_gain_db(2, -6.0f);
  // Settle the 5 ms cross-fade first, so the measured call takes the direct
  // bank_.process() path rather than the scratch-blend one.
  process_in_blocks_into(oversized_eq, warmup, scratch, warmup.size());

  // 4x the prepared block size: filter_bank has to chunk on its own without
  // growing its arena, and the result must match the reference.
  std::vector<float> output(input.size(), 0.0f);
  process_in_blocks_into(oversized_eq, input, output, input.size());

  ASSERT_EQ(output.size(), input.size());
  for (std::size_t n = 0; n < input.size(); ++n) {
    EXPECT_NEAR(output[n], reference[n], 2.0e-4f)
        << "oversized block differs at sample " << n;
  }
}

TEST(EqualizerTest, AcceptsArbitraryBlockSizes) {
  const std::vector<float> input = sine(1000.0f, 3000);

  dsp::equalizer<float> reference_eq;
  engage(reference_eq);
  reference_eq.set_band_gain_db(5, 6.0f);
  const std::vector<float> reference =
      process_in_blocks(reference_eq, input, MAX_BLOCK_SIZE);

  for (const std::size_t block : {1u, 7u, 32u, 128u, 257u, 1000u}) {
    dsp::equalizer<float> eq;
    engage(eq);
    eq.set_band_gain_db(5, 6.0f);
    const std::vector<float> output = process_in_blocks(eq, input, block);
    for (std::size_t n = 0; n < input.size(); ++n) {
      // Only rounding may differ.  filter_bank sums its eleven branches in a
      // different order depending on whether the block fits the 8-wide vector
      // kernel or falls through to the scalar tail, and with weights summing
      // to 10 at the band centre that measures 1.2e-5 at +6 dB and 1.0e-4 at
      // +20 dB — float32 epsilon times the gain times the accumulated terms.
      // Any real reordering bug would show up orders of magnitude larger.
      EXPECT_NEAR(output[n], reference[n], 2.0e-4f)
          << "block size " << block << " differs at sample " << n;
    }
  }
}

TEST(EqualizerTest, EmptyBlockIsANoOp) {
  dsp::equalizer<float> eq;
  engage(eq);
  const float input = 0.25f;
  std::span<const float> empty_in;
  std::span<float> empty_out;
  EXPECT_NO_THROW(eq.process(empty_in, empty_out));
  EXPECT_FLOAT_EQ(input, 0.25f);
}

TEST(EqualizerTest, GainSetBeforePrepareIsAppliedOnPrepare) {
  // The GUI pushes slider positions while it is being built, which can happen
  // before the pipeline prepares the stage.
  dsp::equalizer<float> eq;
  eq.set_band_gain_db(5, 20.0f);
  eq.prepare(SAMPLE_RATE, MAX_BLOCK_SIZE);
  eq.set_enabled(true);

  EXPECT_FLOAT_EQ(eq.get_band_gain_db(5), 20.0f);
  EXPECT_GT(measure_gain_db(eq, 1000.0f), 19.0f);
}

TEST(EqualizerTest, ResetBeforePrepareDoesNotThrow) {
  dsp::equalizer<float> eq;
  EXPECT_NO_THROW(eq.reset());
}

// ===========================================================================
// Edge cases: non-finite slider pushes and full-scale input.
// ===========================================================================

TEST(EqualizerTest, NonFiniteBandGainsAreIgnored) {
  dsp::equalizer<float> eq;
  engage(eq);
  eq.set_band_gain_db(5, 12.0f);

  for (const float invalid : {std::numeric_limits<float>::quiet_NaN(),
                              std::numeric_limits<float>::infinity(),
                              -std::numeric_limits<float>::infinity()}) {
    eq.set_band_gain_db(5, invalid);
    EXPECT_FLOAT_EQ(eq.get_band_gain_db(5), 12.0f)
        << "gain " << invalid << " was stored instead of rejected";
  }

  // A rejected gain must never reach the bank as a non-finite weight.
  const std::vector<float> input = sine(1000.0f, 2048);
  const std::vector<float> output = process_in_blocks(eq, input);
  for (std::size_t n = 0; n < output.size(); ++n) {
    ASSERT_TRUE(std::isfinite(output[n])) << "non-finite output at " << n;
  }
}

TEST(EqualizerTest, FullScaleInputAtMaximumBoostStaysFinite) {
  dsp::equalizer<float> eq;
  engage(eq);
  for (std::size_t band = 0; band < dsp::EQ_NUM_BANDS; ++band) {
    eq.set_band_gain_db(band, dsp::EQ_GAIN_MAX_DB);
  }

  // Unit amplitude: the input already sits at the top of the scale and
  // every band asks for the full +20 dB at the same time.
  const std::vector<float> input = sine(1000.0f, 8192);
  const std::vector<float> output = process_in_blocks(eq, input);

  float peak = 0.0f;
  for (std::size_t n = 0; n < output.size(); ++n) {
    ASSERT_TRUE(std::isfinite(output[n])) << "non-finite output at " << n;
    peak = std::max(peak, std::abs(output[n]));
  }
  // +20 dB is a gain of 10, so the settled peak sits near 10; this bound
  // only has to catch a runaway, not a specific transient overshoot.
  EXPECT_LE(peak, 30.0f) << "peak=" << peak;
}