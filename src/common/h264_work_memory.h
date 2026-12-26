#pragma once
#include "common/MemoryResource.h"

#include <stdlib.h>
#if defined(ESP32) || defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#include <esp_memory_utils.h>
#elif defined(PICO_RP2350)
#include <hardware/regs/addressmap.h>
#endif

/*
 * Header-only. WorkMemory: where the decoder gets the fast memory for its row
 * window (decoder/h264_row_window.h) and macroblock table, if the pictures
 * are in slow external RAM. Select an implementation with the third template
 * argument of TinyH264Decoder:
 *
 *  - WorkMemoryInternalESP32: internal RAM, but only if the pictures are in
 *    PSRAM. The default on ESP32 chips.
 *  - WorkMemoryInternalRP2350: the same for the RP2350, the default there.
 *  - WorkMemoryHeap: always the regular heap. For other boards whose picture
 *    allocator uses an external RAM.
 *  - WorkMemoryNone: decode directly into the pictures. The default on all
 *    other chips.
 */

namespace tinyh264 {

/// Interface, see the file comment. allocate() returns nullptr on failure.
class WorkMemory : public MemoryResource {
 public:
  /// True if decoding into this memory first pays off for `picture`.
  virtual bool usefulFor(const uint8_t* picture) const = 0;
};

/// No work memory: decode directly into the pictures.
class WorkMemoryNone final : public WorkMemory {
 public:
  uint8_t* allocate(size_t) override { return nullptr; }
  void deallocate(uint8_t*, size_t) noexcept override {}
  bool usefulFor(const uint8_t*) const override { return false; }
};

/// Work memory from the regular heap, used unconditionally.
class WorkMemoryHeap final : public WorkMemory {
 public:
  uint8_t* allocate(size_t bytes) override {
    return static_cast<uint8_t*>(malloc(bytes));
  }
  void deallocate(uint8_t* p, size_t) noexcept override { free(p); }
  bool usefulFor(const uint8_t*) const override { return true; }
};

#if defined(ESP32) || defined(ESP_PLATFORM)
/// Work memory from internal RAM, used if the pictures are in PSRAM.
class WorkMemoryInternalESP32 final : public WorkMemory {
 public:
  uint8_t* allocate(size_t bytes) override {
    return static_cast<uint8_t*>(
        heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  }
  void deallocate(uint8_t* p, size_t) noexcept override { heap_caps_free(p); }
  bool usefulFor(const uint8_t* picture) const override {
    return esp_ptr_external_ram(picture);
  }
};
using DefaultWorkMemory = WorkMemoryInternalESP32;
#elif defined(PICO_RP2350)
/// Work memory from the regular heap (internal RAM), used if the pictures are
/// in PSRAM.
class WorkMemoryInternalRP2350 final : public WorkMemory {
 public:
  uint8_t* allocate(size_t bytes) override {
    return static_cast<uint8_t*>(malloc(bytes));
  }
  void deallocate(uint8_t* p, size_t) noexcept override { free(p); }
  bool usefulFor(const uint8_t* picture) const override {
    return (uintptr_t)picture >= XIP_BASE && (uintptr_t)picture < XIP_END;
  }
};
using DefaultWorkMemory = WorkMemoryInternalRP2350;
#else
using DefaultWorkMemory = WorkMemoryNone;
#endif

/// Shared instance, for code that isn't told which one to use.
inline WorkMemory& defaultWorkMemory() {
  static DefaultWorkMemory instance;
  return instance;
}

}  // namespace tinyh264
