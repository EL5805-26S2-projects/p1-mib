/**
 * @file bm_tone_synth.cpp
 * @brief Rendimiento por bloque del sintetizador.
 *
 */

#include <benchmark/benchmark.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "dsp/tone_synth.h"

namespace {

constexpr std::size_t SAMPLE_RATE = 48000;
constexpr std::size_t WARMUP_BLOCKS = 8;
constexpr double MICROSECONDS_PER_SECOND = 1.0e6;

void BM_ToneSynth(benchmark::State& state) {
  const auto block_size = static_cast<std::size_t>(state.range(0));
  const bool changing = state.range(1) != 0;
  float frequency = 440.0f;
  bool alternate = false;

  dsp::tone_synth<float> synth([&] { return frequency; });
  synth.prepare(SAMPLE_RATE, block_size);
  synth.set_enabled(true);
  synth.set_mix(0.5f);

  std::vector<float> input(block_size, 0.1f);
  std::vector<float> output(block_size);

  for (std::size_t i = 0; i < WARMUP_BLOCKS; ++i) {
    synth.process(input, output);
  }

  for (auto _ : state) {
    (void)_;

    if (changing) {
      alternate = !alternate;
      frequency = alternate ? 660.0f : 440.0f;
      synth.set_mix(alternate ? 0.75f : 0.25f);
    }

    synth.process(input, output);
    benchmark::DoNotOptimize(output.data());
    benchmark::ClobberMemory();
  }

  state.SetItemsProcessed(
      state.iterations() * static_cast<std::int64_t>(block_size));

  state.counters["block_budget_us"] =
      MICROSECONDS_PER_SECOND * block_size / SAMPLE_RATE;
  state.SetLabel(changing ? "changing" : "steady");
}

BENCHMARK(BM_ToneSynth)
    ->Args({64, 0})
    ->Args({256, 0})
    ->Args({1024, 0})
    ->Args({4096, 0})
    ->Args({64, 1})
    ->Args({256, 1})
    ->Args({1024, 1})
    ->Args({4096, 1})
    ->UseRealTime()
    ->Unit(benchmark::kNanosecond);

}  // namespace

BENCHMARK_MAIN();