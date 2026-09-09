/**
 * @file aligned_allocator.h
 * @brief Stateless allocator that guarantees over-aligned heap memory.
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
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors may be
 *    used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * ---------------------------------------------------------------------------
 * PURPOSE
 * ---------------------------------------------------------------------------
 * Provides core::aligned_allocator<T, Align>, a drop-in replacement for
 * std::allocator that guarantees every allocation is aligned to Align bytes.
 *
 * The default alignment of 64 bytes covers:
 *   - SSE  (16-byte aligned loads/stores: _mm_load_ps)
 *   - AVX2 (32-byte aligned loads/stores: _mm256_load_ps)
 *   - AVX-512 (64-byte aligned loads/stores: _mm512_load_ps)
 *   - One full cache line on all common x86-64 microarchitectures
 *
 * Typical use:
 *   std::vector<float, core::aligned_allocator<float>> buf;
 *   std::vector<q15_t, core::aligned_allocator<q15_t>> q15_buf;
 *
 * Requirements:
 *   - Align must be a power of two.
 *   - Align must be a multiple of sizeof(void*).
 *   Both are asserted at compile time.
 */

#ifndef ALIGNED_ALLOCATOR_H
#define ALIGNED_ALLOCATOR_H

#include <cstddef>
#include <cstdlib>
#include <new>
#include <type_traits>

namespace core {

template <typename T, std::size_t Align = 64>
struct aligned_allocator {
  static_assert(Align >= alignof(T),
                "Align must be at least as large as alignof(T)");
  static_assert((Align & (Align - 1)) == 0, "Align must be a power of two");
  static_assert(Align % sizeof(void*) == 0,
                "Align must be a multiple of sizeof(void*)");

  using value_type = T;
  using size_type = std::size_t;
  using difference_type = std::ptrdiff_t;

  // Rebind support (required by some STL implementations).
  template <typename U>
  struct rebind {
    using other = aligned_allocator<U, Align>;
  };

  aligned_allocator() noexcept = default;
  aligned_allocator(const aligned_allocator&) noexcept = default;

  template <typename U>
  explicit aligned_allocator(const aligned_allocator<U, Align>&) noexcept {}

  [[nodiscard]] T* allocate(std::size_t n) {
    if (n == 0)
      return nullptr;
    void* p = nullptr;
    if (::posix_memalign(&p, Align, n * sizeof(T)) != 0)
      throw std::bad_alloc{};
    return static_cast<T*>(p);
  }

  void deallocate(T* p, std::size_t) noexcept {
    std::free(p);
  }

  // Two aligned_allocators of the same Align are always interchangeable.
  template <typename U, std::size_t A>
  friend bool operator==(const aligned_allocator&,
                         const aligned_allocator<U, A>&) noexcept {
    return Align == A;
  }

  template <typename U, std::size_t A>
  friend bool operator!=(const aligned_allocator& lhs,
                         const aligned_allocator<U, A>& rhs) noexcept {
    return !(lhs == rhs);
  }
};

}  // namespace core

#endif  // ALIGNED_ALLOCATOR_H
