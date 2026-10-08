/**
 * @file bm_dsp.cpp
 * @brief Benchmark suite comparing float vs Q1.15 execution performance.
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 */

#include <benchmark/benchmark.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <random>
#include <vector>

#include "dsp/biquad.h"
#include "dsp/cascade.h"

// AI assistance: OpenAI ChatGPT — nontrivial Q15 benchmark workloads.
namespace {

constexpr std::size_t kQ15SosWidth = 6;

constexpr std::array<dsp::q15_t, 24> kQ15BenchmarkSos{
    12000, -6000, 3000, 32767, -18000, 6000,
    16384, 8192, 0, 32767, 4096, 0,
    20000, 0, -4000, 32767, -8000, 2000,
    8192, 4096, 2048, 32767, 0, 0};

std::vector<dsp::q15_t> make_q15_benchmark_input(std::size_t size) {
  std::vector<dsp::q15_t> input(size);

  for (std::size_t i = 0; i < size; ++i) {
    input[i] = static_cast<dsp::q15_t>(
        (static_cast<int>(i % 31) - 15) * 1000);
  }

  return input;
}

void report_q15_samples(benchmark::State& state) {
  state.SetItemsProcessed(
      state.iterations() * static_cast<std::int64_t>(state.range(0)));
}

}  // namespace

static void BM_Biquad_Float(benchmark::State& state) {
  dsp::biquad<float> dut;
  dut.prepare(48000, state.range(0));
  std::vector<float> in(state.range(0), 0.5f);
  std::vector<float> out(state.range(0), 0.0f);

  for (auto _ : state) {
    dut.process(in, out);
    benchmark::DoNotOptimize(out.data());
    benchmark::ClobberMemory();
  }
}
BENCHMARK(BM_Biquad_Float)->Range(64, 4096);

static void BM_Biquad_Q15(benchmark::State& state) {
  dsp::biquad<dsp::q15_t> dut;
  dut.prepare(48000, state.range(0));
  std::vector<dsp::q15_t> in(state.range(0), 16384);
  std::vector<dsp::q15_t> out(state.range(0), 0);

  for (auto _ : state) {
    dut.process(in, out);
    benchmark::DoNotOptimize(out.data());
    benchmark::ClobberMemory();
  }
}
BENCHMARK(BM_Biquad_Q15)->Range(64, 4096);

static void BM_Cascade_Float(benchmark::State& state) {
  // 5-section Butterworth-style cascade processed block-by-SOS using the
  // same look-ahead AVX2 engine as the single biquad.
  dsp::cascade<float> dut;
  dut.prepare(48000, state.range(0));
  std::vector<float> sos;
  for (int i = 0; i < 5; ++i) {
    sos.insert(sos.end(),
               {0.003916f, 0.007832f, 0.003916f, 1.0f, -1.8153f, 0.831f});
  }
  dut.set_coefficients(sos);
  std::vector<float> in(state.range(0), 0.5f);
  std::vector<float> out(state.range(0), 0.0f);

  for (auto _ : state) {
    dut.process(in, out);
    benchmark::DoNotOptimize(out.data());
    benchmark::ClobberMemory();
  }
}
BENCHMARK(BM_Cascade_Float)->Range(64, 4096);

static void BM_Biquad_Q15_Filtered(benchmark::State& state) {
  const auto block_size = static_cast<std::size_t>(state.range(0));

  dsp::biquad<dsp::q15_t> dut;
  dut.prepare(48000, block_size);
  dut.set_coefficients(
      std::span<const dsp::q15_t>(kQ15BenchmarkSos).first(kQ15SosWidth));

  const auto input = make_q15_benchmark_input(block_size);
  std::vector<dsp::q15_t> output(block_size);

  for (auto _ : state) {
    dut.process(input, output);
    benchmark::DoNotOptimize(output.data());
    benchmark::ClobberMemory();
  }

  report_q15_samples(state);
}

BENCHMARK(BM_Biquad_Q15_Filtered)
    ->RangeMultiplier(2)
    ->Range(64, 4096);

static void BM_Cascade_Q15_4Sections(benchmark::State& state) {
  const auto block_size = static_cast<std::size_t>(state.range(0));

  dsp::cascade<dsp::q15_t> dut;
  dut.prepare(48000, block_size);
  dut.set_coefficients(kQ15BenchmarkSos);

  const auto input = make_q15_benchmark_input(block_size);
  std::vector<dsp::q15_t> output(block_size);

  for (auto _ : state) {
    dut.process(input, output);
    benchmark::DoNotOptimize(output.data());
    benchmark::ClobberMemory();
  }

  report_q15_samples(state);
}

BENCHMARK(BM_Cascade_Q15_4Sections)
    ->RangeMultiplier(2)
    ->Range(64, 4096);

BENCHMARK_MAIN();
