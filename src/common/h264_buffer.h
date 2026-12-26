#pragma once
#include "common/Logger.h"
#include "common/MemoryResource.h"

#include <new>
#include <stddef.h>
#include <stdint.h>

/*
 * Header-only. Buffer<T>: this project's std::vector replacement
 * everywhere a heap-allocated, allocate-once array is needed -
 * Frame's Y/U/V planes (common/h264_frame.h) and MbInfoTable's
 * per-macroblock metadata (common/h264_mb_info.h) both use it, so it
 * lives here rather than inside either one specifically. Backed by a
 * MemoryResource (../MemoryResource.h) passed in at construction -
 * a runtime-selected allocation strategy rather than a compile-time
 * Allocator template parameter, so this class itself only needs to be
 * templated on the element type T, not T *and* an allocator.
 *
 * Deliberately not a general-purpose vector: std::vector's contract
 * assumes allocation either succeeds or throws, and *writes through*
 * the pointer it returns (to value-initialize the new elements) before
 * a caller ever gets to inspect it. With a no-throw allocation strategy
 * (see ../StdAllocator.h's StdAllocator, wrapped by
 * AllocatorMemoryResource - ../MemoryResource.h - as this project's
 * default) that returns nullptr on failure instead of throwing, that
 * write-before-check ordering is a null-pointer write - this was
 * verified empirically on this project's own toolchain (g++/libstdc++):
 * it segfaults at -O0, and at -O2 the optimizer proves the null write is
 * undefined behavior and elides it entirely, leaving the vector in an
 * inconsistent state (size() > 0 but data() == nullptr) that crashes or
 * corrupts memory later instead, at some less obvious point. Buffer
 * sidesteps this by calling the MemoryResource itself and checking the
 * returned pointer *before* anything is written through it - never
 * delegating that check to a container that assumes it can't fail.
 *
 * Deliberately narrow in the other direction too: every user of this
 * class only ever allocates its storage once (allocate()) and either
 * keeps it or releases it outright (release()) - there's no mid-life
 * resize/grow the way std::vector supports, so this doesn't implement
 * one.
 */

namespace tinyh264 {

/**
 * Fixed-capacity, allocate-once array of T, backed by a MemoryResource
 * (expected to be usable in a no-throw way - see the file comment above
 * and ../StdAllocator.h). Elements are placement-new default-constructed
 * on allocate() and destroyed on release(), same as std::vector would -
 * this matters for correctness (not just as a formality) for non-trivial
 * element types, and is free (optimized away entirely) for the trivial
 * ones (uint8_t, int16_t, aggregate structs of only trivial members)
 * this project actually instantiates it with.
 */
template <typename T>
class Buffer {
 public:
  explicit Buffer(MemoryResource& memRes) : memRes_(&memRes) {}
  Buffer(const Buffer&) = delete;
  Buffer& operator=(const Buffer&) = delete;
  Buffer(Buffer&& other) noexcept { moveFrom(other); }
  Buffer& operator=(Buffer&& other) noexcept {
    if (this != &other) {
      release();
      moveFrom(other);
    }
    return *this;
  }
  ~Buffer() { release(); }

  bool empty() const { return data_ == nullptr; }
  size_t size() const { return size_; }
  T* data() { return data_; }
  const T* data() const { return data_; }
  T& operator[](size_t i) { return data_[i]; }
  const T& operator[](size_t i) const { return data_[i]; }

  /**
   * Allocates storage for `n` elements if this Buffer doesn't already
   * hold any (a no-op, returning true, otherwise - matching the old
   * std::vector-based ensureAllocated()/reset()'s "allocate once"
   * contract). Returns false, without throwing and without writing
   * through a possibly-null pointer, if the allocator reports failure -
   * either a null return from a no-throw allocation strategy (the
   * expected case, see ../StdAllocator.h), or - for a throwing one like
   * plain std::allocator<uint8_t> wrapped in AllocatorMemoryResource
   * (../MemoryResource.h) - a caught std::bad_alloc, when this is built
   * with C++ exceptions enabled.
   */
  bool allocate(size_t n) {
    if (data_) return true;
    T* p = tryAllocate(n);
    if (!p) {
      H264LOG.error("Buffer::allocate(%zu x %zu bytes) failed - out of memory",
                     n, sizeof(T));
      return false;
    }
    for (size_t i = 0; i < n; i++) new (&p[i]) T();
    data_ = p;
    size_ = n;
    return true;
  }

  /// Destroys every element and frees this Buffer's storage (a no-op if not currently allocated).
  void release() {
    if (data_) {
      for (size_t i = 0; i < size_; i++) data_[i].~T();
      memRes_->deallocate(raw_, size_ * sizeof(T) + kExtraBytes);
      raw_ = nullptr;
      data_ = nullptr;
      size_ = 0;
    }
  }

 private:
  /**
   * The storage is aligned to 16 bytes and followed by 32 readable bytes:
   * the SIMD kernels (h264_pie.h) store to aligned addresses only and load
   * whole 16-byte groups, which can reach beyond a plane's last sample.
   * malloc() guarantees less than that, so ask for a bit more and align here.
   */
  static constexpr size_t kAlign = 16;
  static constexpr size_t kExtraBytes = kAlign + 32;

  T* tryAllocate(size_t n) {
#if __cpp_exceptions
    try {
      raw_ = memRes_->allocate(n * sizeof(T) + kExtraBytes);
    } catch (...) {
      raw_ = nullptr;
    }
#else
    raw_ = memRes_->allocate(n * sizeof(T) + kExtraBytes);
#endif
    if (!raw_) return nullptr;
    uintptr_t p = reinterpret_cast<uintptr_t>(raw_);
    return reinterpret_cast<T*>((p + kAlign - 1) & ~(uintptr_t)(kAlign - 1));
  }

  void moveFrom(Buffer& other) {
    raw_ = other.raw_;
    data_ = other.data_;
    size_ = other.size_;
    memRes_ = other.memRes_;
    other.raw_ = nullptr;
    other.data_ = nullptr;
    other.size_ = 0;
  }

  uint8_t* raw_ = nullptr;  ///< what the MemoryResource returned
  T* data_ = nullptr;       ///< raw_, aligned
  size_t size_ = 0;
  MemoryResource* memRes_ = nullptr;
};

}  // namespace tinyh264
