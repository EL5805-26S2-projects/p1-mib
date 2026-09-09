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
#include "dsp/biquad.h"
#include <vector>
#include <random>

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

BENCHMARK_MAIN();
