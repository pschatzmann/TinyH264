#pragma once
#if !defined(PICO_RP2350) || !defined(ARDUINO)
#error "PSRAMAllocatorRP2350.h needs an RP2350 and the arduino-pico core (uses pmalloc())."
#endif
#include <Arduino.h>
#include <cstddef>
#include <cstdlib>

/*
 * The counterpart of PSRAMAllocatorESP32.h for RP2350 boards with PSRAM and
 * the arduino-pico core (rp2040:rp2040). Select a board with PSRAM, or set its
 * size and chip select pin in the Tools menu of "Generic RP2350".
 *
 * Usage:
 *   #include <PSRAMAllocatorRP2350.h>
 *   using namespace tinyh264;
 *   TinyH264Decoder<PSRAMAllocatorRP2350<uint8_t>> decoder;
 *
 * Falls back to the regular heap if there is no (more) PSRAM, and returns
 * nullptr instead of throwing if that fails, too (see StdAllocator.h).
 */

namespace tinyh264 {

/// C++ Allocator that takes its memory from the PSRAM of an RP2350 board.
template <typename T>
class PSRAMAllocatorRP2350 {
 public:
  using value_type = T;

  PSRAMAllocatorRP2350() noexcept = default;
  template <typename U>
  PSRAMAllocatorRP2350(const PSRAMAllocatorRP2350<U>&) noexcept {}

  /// Memory for n objects, or nullptr.
  T* allocate(std::size_t n) noexcept {
    if (n > (std::size_t(-1) / sizeof(T))) return nullptr;
    void* p = pmalloc(n * sizeof(T));
    if (p == nullptr) p = malloc(n * sizeof(T));
    return static_cast<T*>(p);
  }
  /// free() recognizes both kinds of memory.
  void deallocate(T* p, std::size_t) noexcept { free(p); }
};

/// All instances are equal, as they have no state.
template <typename T, typename U>
bool operator==(const PSRAMAllocatorRP2350<T>&,
                const PSRAMAllocatorRP2350<U>&) noexcept {
  return true;
}
template <typename T, typename U>
bool operator!=(const PSRAMAllocatorRP2350<T>&,
                const PSRAMAllocatorRP2350<U>&) noexcept {
  return false;
}

template <typename T>
using PSRAMAllocator = PSRAMAllocatorRP2350<T>;

}  // namespace tinyh264
