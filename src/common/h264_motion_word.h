#pragma once
#include "common/h264_motion.h"

#include <stdint.h>
#if defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>
#endif

/*
 * Header-only. MotionCompensationWord: motion compensation for 32-bit CPUs
 * without SIMD instructions. It handles 4 pixels at a time by keeping two
 * 16-bit intermediate values in one 32-bit register: the pixels 0 and 2 of a
 * word in one ("even"), 1 and 3 in another ("odd"). The results are exact.
 * On ARM CPUs with the DSP extension (Cortex-M4, M7, M33) the filters use its
 * instructions for two 16-bit values.
 *
 * Only aligned words are loaded and stored, so this works on every CPU, but
 * it relies on the byte order: little endian only.
 */

namespace tinyh264 {

typedef uint32_t __attribute__((may_alias)) McWord;
typedef uint16_t __attribute__((may_alias)) McHalfWord;

/// Bytes per line of the intermediate buffers: 16 + 5 pixels, rounded up.
static constexpr int kMcStride = 24;
static constexpr int kMcWords = kMcStride / 4;

/// What to do with the result of a half-pel filter.
enum McAverage {
  kMcStore,     ///< nothing
  kMcWithFull,  ///< average with a full-pel sample next to it, see `second`
  kMcWithDst    ///< average with what is in dst already
};

/// Pixels 0 and 2 of a word, as two 16-bit values.
inline __attribute__((always_inline)) uint32_t mcPair(uint32_t word) { return word & 0x00FF00FFu; }

/// Average, rounded up, of each of the 4 bytes.
inline __attribute__((always_inline)) uint32_t mcAverage(uint32_t a, uint32_t b) {
#if defined(__ARM_FEATURE_DSP)
  return ~__uhadd8(~a, ~b);  // __uhadd8() rounds down
#else
  return (a | b) - (((a ^ b) >> 1) & 0x7F7F7F7Fu);
#endif
}

/// tap6() for two pixels, plus 2560 to keep both results positive.
inline __attribute__((always_inline)) uint32_t mcTap(uint32_t a, uint32_t b, uint32_t c, uint32_t d,
                               uint32_t e, uint32_t f) {
  // The borrow between the halves cancels out, as the final sums are >= 0
  return a + f + 5 * (((c + d) << 2) - (b + e)) + 0x0A000A00u;
}

/// clip255() of two values which are 80 too high.
inline __attribute__((always_inline)) uint32_t mcClipPair(uint32_t v) {
  return clip255((int)(v & 0xFFFF) - 80) |
         (uint32_t)clip255((int)(v >> 16) - 80) << 16;
}

/// Rounds, scales and clips 2 results of mcTap(), and combines the pixels.
inline __attribute__((always_inline)) uint32_t mcFinish(uint32_t even, uint32_t odd) {
  even = ((even + 0x00100010u) >> 5) & 0x07FF07FFu;
  odd = ((odd + 0x00100010u) >> 5) & 0x07FF07FFu;
  // The high bytes become 0x80 for 0..255, else 0x7F or 0x81
  uint32_t checkEven = even + 0x7FB07FB0u, checkOdd = odd + 0x7FB07FB0u;
  if (((checkEven | checkOdd) & 0xFF00FF00u) == 0x80008000u) {
    return mcPair(checkEven) | (mcPair(checkOdd) << 8);
  }
  return mcClipPair(even) | (mcClipPair(odd) << 8);
}

#if defined(__ARM_FEATURE_DSP)
/// tap6() for two pixels, plus 16 for rounding, saturated to 0..8191.
inline __attribute__((always_inline)) uint32_t mcTapSaturated(
    uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f) {
  int16x2_t sum = __ssub16((int16x2_t)(a + f + 20 * (c + d) + 0x00100010u),
                           (int16x2_t)(5 * (b + e)));
  return (uint32_t)__usat16(sum, 13);
}
#endif

/// The half-pel filter for 4 pixels: 0 and 2 from a0..f0, 1 and 3 from a1..f1.
inline __attribute__((always_inline)) uint32_t mcFilter(
    uint32_t a0, uint32_t b0, uint32_t c0, uint32_t d0, uint32_t e0,
    uint32_t f0, uint32_t a1, uint32_t b1, uint32_t c1, uint32_t d1,
    uint32_t e1, uint32_t f1) {
#if defined(__ARM_FEATURE_DSP)
  // Saturating to 13 bits before the shift by 5 is the same as clip255() after
  return mcPair(mcTapSaturated(a0, b0, c0, d0, e0, f0) >> 5) |
         ((mcTapSaturated(a1, b1, c1, d1, e1, f1) << 3) & 0xFF00FF00u);
#else
  return mcFinish(mcTap(a0, b0, c0, d0, e0, f0),
                  mcTap(a1, b1, c1, d1, e1, f1));
#endif
}

/**
 * Copies the w x h window at (x,y) of a plane, any part of which may lie
 * outside of it, to dst. dst and dstStride are aligned to 4. The width is
 * rounded up to whole words.
 */
TINYH264_HOT void mcFetch(const uint8_t* plane, int stride, int planeW,
                          int planeH, int x, int y, int w, int h, uint8_t* dst,
                          int dstStride) {
  if (!windowInside(planeW, planeH, x, y, w, h)) {
    copyWindowClamped(plane, stride, planeW, planeH, x, y, w, h, dst,
                      dstStride);
    return;
  }
  const int words = (w + 3) >> 2;
  const uint8_t* src = plane + (ptrdiff_t)y * stride + x;
#if defined(PICO_RP2350) && defined(__ARM_FEATURE_UNALIGNED)
  // Unaligned loads work in all of its memories. Not used for other CPUs, as
  // they fail in external RAM if it isn't configured as normal memory.
  for (; h > 0; h--, src += stride, dst += dstStride) {
    McWord* d = reinterpret_cast<McWord*>(dst);
    for (int i = 0; i < words; i++) {
      uint32_t word;
      __builtin_memcpy(&word, src + 4 * i, 4);
      d[i] = word;
    }
  }
#else
  for (; h > 0; h--, src += stride, dst += dstStride) {
    const int shift = (int)((uintptr_t)src & 3) * 8;
    const McWord* s = reinterpret_cast<const McWord*>(src - (shift >> 3));
    McWord* d = reinterpret_cast<McWord*>(dst);
    if (shift == 0) {
      for (int i = 0; i < words; i++) d[i] = s[i];
      continue;
    }
    uint32_t low = s[0];
    for (int i = 0; i < words; i++) {
      uint32_t high = s[i + 1];
      d[i] = (low >> shift) | (high << (32 - shift));
      low = high;
    }
  }
#endif
}

/**
 * Horizontal half-pel filter ("b"). `src` starts 2 pixels before the block.
 * `second` selects the full-pel sample for kMcWithFull: false = to the left,
 * true = to the right.
 */
template <McAverage kAverage>
inline __attribute__((always_inline)) void mcHorizontal(uint8_t* dst, int dstStride,
                                  const McWord* src, int words, int h,
                                  bool second = false) {
  for (; h > 0; h--, dst += dstStride, src += kMcWords) {
    McWord* out = reinterpret_cast<McWord*>(dst);
    uint32_t w0 = src[0], w1 = src[1];
    uint32_t a = mcPair(w0), b = mcPair(w0 >> 8);
    for (int i = 0; i < words; i++) {
      uint32_t w2 = src[i + 2];
      uint32_t left = (w0 >> 16) | (w1 << 16);
      uint32_t right = (w0 >> 24) | (w1 << 8);
      uint32_t c = mcPair(left), d = mcPair(right);
      uint32_t e = mcPair(w1), f = mcPair(w1 >> 8);
      uint32_t g = mcPair((w1 >> 16) | (w2 << 16));
      uint32_t v = mcFilter(a, b, c, d, e, f, b, c, d, e, f, g);
      if (kAverage == kMcWithFull) v = mcAverage(v, second ? right : left);
      if (kAverage == kMcWithDst) v = mcAverage(v, out[i]);
      out[i] = v;
      a = e;
      b = f;
      w0 = w1;
      w1 = w2;
    }
  }
}

/**
 * Vertical half-pel filter ("h"). `src` starts 2 lines above the block.
 * `second`: see mcHorizontal(), false = above, true = below.
 */
template <McAverage kAverage>
inline __attribute__((always_inline)) void mcVertical(uint8_t* dst, int dstStride, const McWord* src,
                                int words, int h, bool second = false) {
  const int fullLine = second ? 3 * kMcWords : 2 * kMcWords;
  for (int i = 0; i < words; i++) {
    const McWord* s = src + i;
    uint8_t* out = dst + i * 4;
    uint32_t a0 = mcPair(s[0]), a1 = mcPair(s[0] >> 8);
    uint32_t b0 = mcPair(s[kMcWords]), b1 = mcPair(s[kMcWords] >> 8);
    uint32_t c0 = mcPair(s[2 * kMcWords]), c1 = mcPair(s[2 * kMcWords] >> 8);
    uint32_t d0 = mcPair(s[3 * kMcWords]), d1 = mcPair(s[3 * kMcWords] >> 8);
    uint32_t e0 = mcPair(s[4 * kMcWords]), e1 = mcPair(s[4 * kMcWords] >> 8);
    s += 5 * kMcWords;
    for (int y = 0; y < h; y++, s += kMcWords, out += dstStride) {
      uint32_t w = *s;
      uint32_t f0 = mcPair(w), f1 = mcPair(w >> 8);
      uint32_t v = mcFilter(a0, b0, c0, d0, e0, f0, a1, b1, c1, d1, e1, f1);
      McWord* o = reinterpret_cast<McWord*>(out);
      if (kAverage == kMcWithFull) {
        v = mcAverage(v, s[fullLine - 5 * kMcWords]);
      }
      if (kAverage == kMcWithDst) v = mcAverage(v, *o);
      *o = v;
      a0 = b0, b0 = c0, c0 = d0, d0 = e0, e0 = f0;
      a1 = b1, b1 = c1, c1 = d1, d1 = e1, e1 = f1;
    }
  }
}

/**
 * Center half-pel position ("j"). `src` starts 2 pixels before and 2 lines
 * above the block.
 */
inline __attribute__((always_inline)) void mcCenter(uint8_t* dst, int dstStride, const McWord* src,
                              int words, int h) {
  static constexpr int kSumWords = 8;  // per line: 16 values of 16 bits
  McWord sums[21 * kSumWords];
  McWord* t = sums;
  for (int y = 0; y < h + 5; y++, src += kMcWords, t += kSumWords) {
    uint32_t w0 = src[0], w1 = src[1];
    uint32_t a = mcPair(w0), b = mcPair(w0 >> 8);
    for (int i = 0; i < words; i++) {
      uint32_t w2 = src[i + 2];
      uint32_t c = mcPair((w0 >> 16) | (w1 << 16));
      uint32_t d = mcPair((w0 >> 24) | (w1 << 8));
      uint32_t e = mcPair(w1), f = mcPair(w1 >> 8);
      uint32_t g = mcPair((w1 >> 16) | (w2 << 16));
      t[2 * i] = mcTap(a, b, c, d, e, f);
      t[2 * i + 1] = mcTap(b, c, d, e, f, g);
      a = e;
      b = f;
      w0 = w1;
      w1 = w2;
    }
  }
  // The second pass needs more than 16 bits, so one pixel at a time
#if defined(__ARM_FEATURE_DSP)
  // The biased sums are at most 13260, so they are positive as signed values
  constexpr uint32_t kOneMinus5 = 0xFFFB0001u, k20 = 0x00140014u;
  constexpr uint32_t kMinus5One = 0x0001FFFBu;
  constexpr int kRound = 512 - 32 * 2560;
  for (int i = 0; i < 2 * words; i++) {
    const McWord* s = sums + i;  // pixels 0 and 2, or 1 and 3
    uint8_t* out = dst + (i >> 1) * 4 + (i & 1);
    uint32_t a = s[0], b = s[kSumWords], c = s[2 * kSumWords];
    uint32_t d = s[3 * kSumWords], e = s[4 * kSumWords];
    s += 5 * kSumWords;
    for (int y = 0; y < h; y++, s += kSumWords, out += dstStride) {
      uint32_t f = *s;
      int v = kRound;
      v = __smlad((a & 0xFFFFu) | (b << 16), kOneMinus5, v);
      v = __smlad((c & 0xFFFFu) | (d << 16), k20, v);
      v = __smlad((e & 0xFFFFu) | (f << 16), kMinus5One, v);
      out[0] = (uint8_t)__usat(v >> 10, 8);
      v = kRound;
      v = __smlad((a >> 16) | (b & 0xFFFF0000u), kOneMinus5, v);
      v = __smlad((c >> 16) | (d & 0xFFFF0000u), k20, v);
      v = __smlad((e >> 16) | (f & 0xFFFF0000u), kMinus5One, v);
      out[2] = (uint8_t)__usat(v >> 10, 8);
      a = b, b = c, c = d, d = e, e = f;
    }
  }
#else
  static constexpr int kLine = 2 * kSumWords;
  const McHalfWord* values = reinterpret_cast<const McHalfWord*>(sums);
  for (int x = 0; x < words * 4; x++) {
    // Pixel order within 2 words: 0 2 1 3
    const McHalfWord* s = values + (x & ~3) + ((x & 1) << 1) + ((x >> 1) & 1);
    uint8_t* out = dst + x;
    int a = s[0], b = s[kLine], c = s[2 * kLine], d = s[3 * kLine];
    int e = s[4 * kLine];
    s += 5 * kLine;
    for (int y = 0; y < h; y++, s += kLine, out += dstStride) {
      int f = *s;
      // The weights add up to 32, so the 2560 are in there 32 times
      *out = clip255((a + f + 5 * (((c + d) << 2) - (b + e)) + 512 -
                      32 * 2560) >> 10);
      a = b, b = c, c = d, d = e, e = f;
    }
  }
#endif
}

/// Same as motionCompLuma(), but dst and dstStride must be aligned to 4.
TINYH264_HOT void mcLumaAligned(uint8_t* dst, int dstStride, const Frame& ref,
                                int x, int y, int w, int h, int fracX,
                                int fracY) {
  const uint8_t* plane = ref.y();
  const int stride = ref.strideY, planeW = ref.width, planeH = ref.height;
  const int words = w >> 2;
  if ((fracX | fracY) == 0) {
    mcFetch(plane, stride, planeW, planeH, x, y, w, h, dst, dstStride);
    return;
  }
  McWord window[21 * kMcWords];
  uint8_t* bytes = reinterpret_cast<uint8_t*>(window);

  bool stored = false;
  if ((fracX == 2 && fracY != 0) || (fracY == 2 && fracX != 0)) {
    // f, i, j, k, q: center first
    mcFetch(plane, stride, planeW, planeH, x - 2, y - 2, w + 5, h + 5, bytes,
            kMcStride);
    mcCenter(dst, dstStride, window, words, h);
    stored = true;
  }
  if (fracX == 2 && fracY != 0) {  // f, j, q: average with "b" or "s"
    if (fracY == 2) return;
    // Its lines are in the window already
    mcHorizontal<kMcWithDst>(dst, dstStride,
                             window + (fracY == 3 ? 3 : 2) * kMcWords, words,
                             h);
    return;
  }
  if (fracX != 0 && !stored) {  // a, b, c, or the first half of e, g, p, r
    mcFetch(plane, stride, planeW, planeH, x - 2, y + (fracY == 3 ? 1 : 0),
            w + 5, h, bytes, kMcStride);
    if (fracY != 0 || fracX == 2) {
      mcHorizontal<kMcStore>(dst, dstStride, window, words, h);
      stored = true;
    } else {
      mcHorizontal<kMcWithFull>(dst, dstStride, window, words, h, fracX == 3);
    }
    if (fracY == 0) return;
  }
  mcFetch(plane, stride, planeW, planeH, x + (fracX == 3 ? 1 : 0), y - 2, w,
          h + 5, bytes, kMcStride);
  if (stored) {
    mcVertical<kMcWithDst>(dst, dstStride, window, words, h);
  } else if (fracY == 2) {
    mcVertical<kMcStore>(dst, dstStride, window, words, h);
  } else {
    mcVertical<kMcWithFull>(dst, dstStride, window, words, h, fracY == 3);
  }
}

/**
 * Same as motionCompChroma(), but dst and dstStride must be aligned to 4, or
 * to 2 for a block of width 2.
 */
TINYH264_HOT void mcChromaAligned(uint8_t* dst, int dstStride,
                                  const uint8_t* plane, int stride, int planeW,
                                  int planeH, int x, int y, int w, int h,
                                  int fracX, int fracY) {
  if ((fracX | fracY) == 0 && w >= 4) {
    mcFetch(plane, stride, planeW, planeH, x, y, w, h, dst, dstStride);
    return;
  }
  McWord window[9 * kMcWords];
  mcFetch(plane, stride, planeW, planeH, x, y, w + 1, h + 1,
          reinterpret_cast<uint8_t*>(window), kMcStride);
  const uint32_t x1 = (uint32_t)fracX, x0 = 8 - x1;
  const uint32_t y1 = (uint32_t)fracY, y0 = 8 - y1;
  for (int i = 0; i < w; i += 4) {
    const McWord* s = window + (i >> 2);
    uint8_t* out = dst + i;
    uint32_t topEven = 0, topOdd = 0;
    for (int line = 0; line <= h; line++, s += kMcWords) {
      uint32_t w0 = s[0], w1 = s[1];
      uint32_t p0 = mcPair(w0), p1 = mcPair(w0 >> 8);
      uint32_t p2 = mcPair((w0 >> 16) | (w1 << 16));
      uint32_t even = x0 * p0 + x1 * p1, odd = x0 * p1 + x1 * p2;
      if (line > 0) {
        uint32_t v =
            mcPair((y0 * topEven + y1 * even + 0x00200020u) >> 6) |
            (mcPair((y0 * topOdd + y1 * odd + 0x00200020u) >> 6) << 8);
        if (w == 2) {
          *reinterpret_cast<McHalfWord*>(out) = (uint16_t)v;
        } else {
          *reinterpret_cast<McWord*>(out) = v;
        }
        out += dstStride;
      }
      topEven = even;
      topOdd = odd;
    }
  }
}

/// 4 pixels at a time in 32-bit registers, for little endian CPUs.
class MotionCompensationWord final : public MotionCompensation {
 public:
  void luma(uint8_t* dst, int dstStride, const Frame& ref, int originX,
            int originY, int blockW, int blockH, int mvX, int mvY) override {
    const int x = originX + (mvX >> 2), y = originY + (mvY >> 2);
    if (aligned(dst, dstStride, 4)) {
      mcLumaAligned(dst, dstStride, ref, x, y, blockW, blockH, mvX & 3,
                    mvY & 3);
      return;
    }
    McWord block[4 * 16];  // can't happen with Frame's buffers
    uint8_t* bytes = reinterpret_cast<uint8_t*>(block);
    mcLumaAligned(bytes, 16, ref, x, y, blockW, blockH, mvX & 3, mvY & 3);
    copyWindowClamped(bytes, 16, 16, 16, 0, 0, blockW, blockH, dst, dstStride);
  }
  void chroma(uint8_t* dst, int dstStride, const uint8_t* refPlane,
              int refStride, int refW, int refH, int originX, int originY,
              int blockW, int blockH, int mvX, int mvY) override {
    const int x = originX + (mvX >> 3), y = originY + (mvY >> 3);
    if (aligned(dst, dstStride, blockW == 2 ? 2 : 4)) {
      mcChromaAligned(dst, dstStride, refPlane, refStride, refW, refH, x, y,
                      blockW, blockH, mvX & 7, mvY & 7);
      return;
    }
    McWord block[2 * 8];
    uint8_t* bytes = reinterpret_cast<uint8_t*>(block);
    mcChromaAligned(bytes, 8, refPlane, refStride, refW, refH, x, y, blockW,
                    blockH, mvX & 7, mvY & 7);
    copyWindowClamped(bytes, 8, 8, 8, 0, 0, blockW, blockH, dst, dstStride);
  }

 private:
  static bool aligned(const uint8_t* dst, int stride, int bytes) {
    return (((uintptr_t)dst | (uintptr_t)stride) & (uintptr_t)(bytes - 1)) == 0;
  }
};

}  // namespace tinyh264
