#pragma once
#include "common/h264_frame.h"
#include "common/h264_pie.h"
#include "common/h264_work_memory.h"
#include "h264_config.h"

#include <stddef.h>
#include <stdint.h>
#if defined(PICO_RP2350)
#include <hardware/regs/addressmap.h>
#endif

/*
 * Header-only. RowWindow: the part of the picture that is being worked on, in
 * fast memory. Idea taken from ELV1 (https://github.com/emresurucu/ELV1).
 *
 * Macroblocks are reconstructed in the window. Deblocking runs one macroblock
 * row behind, because intra prediction needs the unfiltered last line of the
 * row above. It changes up to 3 lines above the filtered row and reads a 4th
 * one, so the window has 4 + 16 + 16 luma lines:
 *
 *    4 lines   end of row n-2, waiting for the filtering of row n-1
 *   16 lines   row n-1, reconstructed
 *   16 lines   row n, being reconstructed
 *
 * After row n, row n-1 is filtered, the lines which are final now are written
 * to the picture, and the window moves down by one row. The picture is thus
 * written once, sequentially, and never read. Chroma has half as many lines.
 */

namespace tinyh264 {

/**
 * Copies whole lines, upwards, so that dst < src may overlap. Both must be
 * aligned to 16 bytes, like `bytes`. The memcpy()/memmove() of an embedded C
 * library is often optimized for size and copies single bytes, which would
 * cost more than what the window saves.
 */
TINYH264_WARM void copyLines(uint8_t* dst, const uint8_t* src, size_t bytes) {
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
  h264_pie_copy_blocks64(dst, src, (int)(bytes / 64));
  dst += bytes & ~(size_t)63;
  src += bytes & ~(size_t)63;
  bytes &= 63;
#endif
  typedef uint32_t __attribute__((may_alias)) Word;
  Word* d = reinterpret_cast<Word*>(dst);
  const Word* s = reinterpret_cast<const Word*>(src);
#if defined(PICO_RP2350)
  if ((uintptr_t)dst - XIP_BASE < XIP_END - XIP_BASE) {
    // PSRAM: the cache would read every line before it is overwritten. So
    // drop what it has of them, and write directly.
    constexpr uintptr_t kInvalidate = XIP_MAINTENANCE_BASE - XIP_BASE + 2;
    constexpr uintptr_t kUncached = XIP_NOCACHE_NOALLOC_BASE - XIP_BASE;
    volatile uint8_t* op =
        reinterpret_cast<volatile uint8_t*>((uintptr_t)dst + kInvalidate);
    for (size_t i = 0; i < bytes; i += 8) op[i] = 0;
    __sync_synchronize();
    d = reinterpret_cast<Word*>((uintptr_t)dst + kUncached);
  }
#endif
  for (; bytes >= 16; bytes -= 16, d += 4, s += 4) {
    Word w0 = s[0], w1 = s[1], w2 = s[2], w3 = s[3];
    d[0] = w0;
    d[1] = w1;
    d[2] = w2;
    d[3] = w3;
  }
#if defined(PICO_RP2350)
  __sync_synchronize();
#endif
}

class RowWindow {
 public:
  explicit RowWindow(WorkMemory& memory) : lines_(memory) {}

  /// Sets the maximum picture width, for the allocation.
  void setMaxWidth(int maxWidth) { lines_.setMaxDimension(maxWidth, kLines); }

  /// Allocates the window if necessary. False if there isn't enough memory.
  bool allocate() { return lines_.ensureAllocated(); }
  void release() { lines_.release(); }

  /// Starts a picture of the given width.
  bool beginPicture(int width) {
    if (!lines_.setSize(width, kLines)) return false;
    lines_.firstRow = -(kLines - 16);
    return true;
  }

  /// The window; its row accessors take line numbers of the picture.
  Frame& frame() { return lines_; }

  /**
   * To be called when row `mbY` has been reconstructed and the row before it
   * (if `last`: also mbY itself) has been filtered: writes the lines which are
   * final to `picture` and moves the window down.
   */
  void finishRow(Frame& picture, int mbY, bool last) {
    int from = mbY > 0 ? (mbY - 1) * 16 - kPending : 0;
    if (from < 0) from = 0;
    int to = last ? picture.height : mbY * 16 - kPending;
    if (to > from) {
      copyLines(picture.yRow(from), lines_.yRow(from),
             (size_t)(to - from) * lines_.strideY);
      // Rounded down to even lines, which covers the 1 pending chroma line.
      int fromC = from / 2, toC = to / 2;
      size_t bytes = (size_t)(toC - fromC) * lines_.strideC;
      copyLines(picture.uRow(fromC), lines_.uRow(fromC), bytes);
      copyLines(picture.vRow(fromC), lines_.vRow(fromC), bytes);
    }
    if (last) return;
    const int keep = kLines - 16;
    copyLines(lines_.y(), lines_.y() + 16 * lines_.strideY,
            (size_t)keep * lines_.strideY);
    copyLines(lines_.u(), lines_.u() + 8 * lines_.strideC,
            (size_t)(keep / 2) * lines_.strideC);
    copyLines(lines_.v(), lines_.v() + 8 * lines_.strideC,
            (size_t)(keep / 2) * lines_.strideC);
    lines_.firstRow += 16;
  }

 private:
  static constexpr int kLines = 4 + 16 + 16;
  /// Lines at the end of a filtered row that filtering the next one changes:
  /// 3, rounded up to an even number.
  static constexpr int kPending = 4;

  Frame lines_;
};

}  // namespace tinyh264
