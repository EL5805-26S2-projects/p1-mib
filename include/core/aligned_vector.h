/**
 * @file aligned_vector.h
 * @brief Convenience type aliases for over-aligned std::vector.
 * @version v1.0.0
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors
 *    may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * ---------------------------------------------------------------------------
 * PURPOSE
 * ---------------------------------------------------------------------------
 * Provides vector16<T>, vector32<T> and vector64<T> — shorthand for
 * std::vector with core::aligned_allocator at the corresponding alignment.
 *
 * The numbers refer to the alignment guarantee in bytes:
 *   vector16  sufficient for SSE  (_mm_load_ps,    16-byte aligned)
 *   vector32  sufficient for AVX2 (_mm256_load_ps, 32-byte aligned)
 *   vector64  sufficient for AVX-512 and one cache line
 *             (_mm512_load_ps, 64-byte aligned)
 *
 * Include this header when you need the aliases.  Include
 * aligned_allocator.h directly when you only need the allocator itself.
 */

#ifndef ALIGNED_VECTOR_H
#define ALIGNED_VECTOR_H

#include "core/aligned_allocator.h"
#include <vector>

namespace core {

template <typename T>
using vector16 = std::vector<T, aligned_allocator<T, 16>>;

template <typename T>
using vector32 = std::vector<T, aligned_allocator<T, 32>>;

template <typename T>
using vector64 = std::vector<T, aligned_allocator<T, 64>>;

} // namespace core

#endif // ALIGNED_VECTOR_H
