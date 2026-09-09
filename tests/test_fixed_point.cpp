/**
 * @file test_fixed_point.cpp
 * @brief Unit tests for Q1.15 fixed-point arithmetic routines.
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 */

#include <gtest/gtest.h>
#include "core/audio_types.h"

using namespace dsp::fixed_point;

TEST(FixedPointTest, ConversionAccuracy) {
    EXPECT_EQ(to_q15(0.0f), 0);
    EXPECT_EQ(to_q15(1.0f), 32767);
    EXPECT_EQ(to_q15(-1.0f), -32768);
    EXPECT_NEAR(to_float(16384), 0.5f, 1e-4f);
}

TEST(FixedPointTest, AdditionSaturation) {
    EXPECT_EQ(add_q15(20000, 20000), 32767);
    EXPECT_EQ(add_q15(-20000, -20000), -32768);
    EXPECT_EQ(add_q15(1000, 2000), 3000);
}

TEST(FixedPointTest, MultiplicationSaturated) {
    EXPECT_NEAR(mul_q15(16384, 16384), 8192, 1);
    EXPECT_EQ(mul_q15(-32768, -32768), 32767);
}
