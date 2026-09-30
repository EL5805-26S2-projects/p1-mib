/**
 * @file block_copy.h
 * @brief Overlap-safe block copy shared by the DSP stages.
 *
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * Passthrough paths copy the input block to the output block.  The
 * pipeline may process in place (both spans on the same buffer), and
 * std::memcpy on overlapping memory is undefined behaviour even when the
 * two pointers are identical.  This helper is the single implementation
 * of that copy for every stage.
 *
 * Header-only, like dsp::prealloc_ringbuffer: it is a generic utility
 * rather than a DSP stage.
 */

#ifndef BLOCK_COPY_H
#define BLOCK_COPY_H

#include <cstring>
#include <span>
#include <type_traits>

namespace dsp {

/**
 * @brief Copies @p source into @p target.
 *
 * @pre @p target is at least as long as @p source.
 *
 * Restricted to trivially copyable types, the only ones std::memmove may
 * copy without undefined behaviour.
 *
 * Does nothing when both spans start at the same address (in-place
 * passthrough) and uses std::memmove otherwise, which is defined for
 * overlapping ranges.  An empty @p source is also a no-op, so a null
 * data pointer is never passed to std::memmove.
 */
template <typename SampleType>
  requires std::is_trivially_copyable_v<SampleType>
inline void copy_block(std::span<const SampleType> source,
                       std::span<SampleType> target) noexcept {
  if (source.empty() || source.data() == target.data()) {
    return;
  }
  std::memmove(target.data(), source.data(), source.size_bytes());
}

}  // namespace dsp

#endif  // BLOCK_COPY_H
