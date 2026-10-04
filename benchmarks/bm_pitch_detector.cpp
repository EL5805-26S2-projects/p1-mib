/**
 * @file bm_pitch_detector.cpp
 * @brief Measures steady-state processing time of the YIN pitch detector.
 */

#include <benchmark/benchmark.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "dsp/pitch_detector.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t SIGNAL_SIZE = 8192;
constexpr double TONE_FREQUENCY = 375.0;
constexpr double TONE_AMPLITUDE = 0.5;

std::vector<float> make_signal() {
  std::vector<float> signal(SIGNAL_SIZE);

  const double phase_step =
      2.0 * std::numbers::pi_v<double> * TONE_FREQUENCY /
      static_cast<double>(SAMPLE_RATE);

  for (std::size_t n = 0; n < signal.size(); ++n) {
    signal[n] = static_cast<float>(
        TONE_AMPLITUDE *
        std::sin(phase_step * static_cast<double>(n)));
  }

  return signal;
}

void warm_up(dsp::pitch_detector<float>& detector,
             std::span<const float> input,
             std::span<float> output) {
  const std::size_t block_size = output.size();

  for (std::size_t offset = 0; offset < input.size();
       offset += block_size) {
    detector.process(input.subspan(offset, block_size), output);
  }
}

void BM_PitchDetector_Float(benchmark::State& state) {
  const auto block_size = static_cast<std::size_t>(state.range(0));
  const auto input = make_signal();
  std::vector<float> output(block_size);
  dsp::pitch_detector<float> detector;
  detector.prepare(SAMPLE_RATE, block_size);
  detector.set_enabled(true);
  warm_up(detector, input, output);

  const float initial_pitch = detector.get_pitch_hz();
  if (!std::isfinite(initial_pitch) || initial_pitch <= 0.0f) {
    state.SkipWithError("No pitch detected during warm-up");
    return;
  }

  const double budget_seconds =
      static_cast<double>(block_size) / SAMPLE_RATE;
  double maximum_seconds = 0.0;
  double overruns = 0.0;
  std::size_t offset = 0;

  for (auto _ : state) {
    const auto block =
        std::span<const float>(input).subspan(offset, block_size);
    const auto start = std::chrono::steady_clock::now();
    detector.process(block, output);
    const auto stop = std::chrono::steady_clock::now();
    const double seconds =
        std::chrono::duration<double>(stop - start).count();

    state.SetIterationTime(seconds);
    maximum_seconds = std::max(maximum_seconds, seconds);
    overruns += seconds > budget_seconds ? 1.0 : 0.0;
    offset = (offset + block_size) % input.size();
    auto pitch = detector.get_pitch_hz();
    benchmark::DoNotOptimize(pitch);
    benchmark::ClobberMemory();
  }

  state.counters["max_block_us"] = maximum_seconds * 1.0e6;
  state.counters["budget_us"] = budget_seconds * 1.0e6;
  state.counters["max_budget_pct"] =
      100.0 * maximum_seconds / budget_seconds;
  state.counters["overruns"] = overruns;
}

BENCHMARK(BM_PitchDetector_Float)
    ->Arg(64)
    ->Arg(128)
    ->Arg(256)
    ->Arg(512)
    ->Arg(1024)
    ->UseManualTime()
    ->Unit(benchmark::kMicrosecond);

}  // namespace

BENCHMARK_MAIN();