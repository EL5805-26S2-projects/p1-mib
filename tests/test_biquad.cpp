/**
 * @file test_biquad.cpp
 * @brief Unit tests verifying dsp::biquad interface and filtering contracts.
 * @version v0.4.0
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 */

#include <gtest/gtest.h>
#include "dsp/biquad.h"
#include <vector>
#include <cmath>
#include <span>

using namespace dsp;
using namespace dsp::fixed_point;

static constexpr float FLOAT_TOL = 1e-4f;

// ---------------------------------------------------------------------------
// Helper: SOS identity row  [b0=1, b1=0, b2=0, a0=1, a1=0, a2=0]
// ---------------------------------------------------------------------------
static const std::vector<float> IDENTITY_SOS =
    {1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};

// ---------------------------------------------------------------------------
// Identity-coefficient passthrough test.
// ---------------------------------------------------------------------------

TEST(BiquadTest, IdentityCoefficientsArePassthrough) {
    biquad<float> bq;
    bq.prepare(48000, 8);
    // Verifies conversion from std::vector to std::span.
    bq.set_coefficients(IDENTITY_SOS);

    const std::vector<float> in = {0.1f,  0.5f, -0.3f,  0.9f,
                                    -0.7f,  0.2f,  0.0f,  1.0f};
    std::vector<float> out(8, 0.0f);
    bq.process(std::span<const float>(in), std::span<float>(out));

    for (std::size_t i = 0; i < in.size(); ++i) {
        EXPECT_NEAR(out[i], in[i], FLOAT_TOL)
            << "Identity biquad failed at index " << i;
    }
}

// ---------------------------------------------------------------------------
// Impulse response test.
// ---------------------------------------------------------------------------

TEST(BiquadTest, ImpulseResponseFIRCoefficients) {
    biquad<float> bq;
    bq.prepare(48000, 8);
    // Verifies initializer list support and normalization.
    bq.set_coefficients({0.5f, 0.25f, 0.1f, 1.0f, 0.0f, 0.0f});

    std::vector<float> in(8, 0.0f);
    in[0] = 1.0f;  // unit impulse

    std::vector<float> out(8, 0.0f);
    bq.process(std::span<const float>(in), std::span<float>(out));

    EXPECT_NEAR(out[0], 0.5f,  FLOAT_TOL);
    EXPECT_NEAR(out[1], 0.25f, FLOAT_TOL);
    EXPECT_NEAR(out[2], 0.1f,  FLOAT_TOL);
    for (std::size_t i = 3; i < 8; ++i) {
        EXPECT_NEAR(out[i], 0.0f, FLOAT_TOL)
            << "Impulse tail non-zero at index " << i;
    }
}

// ---------------------------------------------------------------------------
// DC gain test.
// ---------------------------------------------------------------------------
TEST(BiquadTest, SteadyStateDCGain) {
    biquad<float> bq;
    bq.prepare(48000, 256);
    bq.set_coefficients({0.5f, 0.0f, 0.0f, 1.0f, 0.5f, 0.0f});

    // Feed a constant signal; the last quarter of the block should be
    // in steady state.
    std::vector<float> in(256, 1.0f);
    std::vector<float> out(256, 0.0f);
    bq.process(std::span<const float>(in), std::span<float>(out));

    const float expected_dc = 0.5f / 1.5f;  // H(1) = 0.5 / (1 + 0.5)
    // Check only the last few samples — transient has decayed by then.
    for (std::size_t i = 200; i < 256; ++i) {
        EXPECT_NEAR(out[i], expected_dc, 1e-3f)
            << "DC steady state failed at index " << i;
    }
}

// ---------------------------------------------------------------------------
// Q1.15 identity passthrough
// ---------------------------------------------------------------------------

TEST(BiquadQ15Test, IdentityCoefficientsArePassthrough) {
    biquad<q15_t> bq;
    bq.prepare(48000, 4);

    bq.set_coefficients({
        Q15_MAX, q15_t(0), q15_t(0),
        Q15_MAX, q15_t(0), q15_t(0)
    });

    const std::vector<q15_t> in  = {16384, -16384, 8192, -8192};
    std::vector<q15_t>       out(4, 0);
    bq.process(std::span<const q15_t>(in), std::span<q15_t>(out));

    for (std::size_t i = 0; i < in.size(); ++i) {
        EXPECT_NEAR(out[i], in[i], 1)
            << "Q1.15 identity failed at index " << i;
    }
}
