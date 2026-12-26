#pragma once
#include "common/h264_motion.h"

#include <stdint.h>

/*
 * Header-only. MotionCompensationS3 and MotionCompensationP4: motion
 * compensation with the SIMD instructions of the ESP32-S3 (kernels in
 * h264_pie.S) and ESP32-P4 (h264_pie_p4.S). Each class only exists when
 * compiling for that chip; the code here is the same for both.
 */

#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
#include "common/h264_pie.h"

namespace tinyh264 {

/**
 * Loads the w x h window at (x,y) into a SIMD intermediate buffer. `k` selects
 * signed (h264_pie_const) or unsigned (h264_pie_const_unsigned) pixels, `edge`
 * is a second buffer of the same size, used if the window leaves the plane.
 */
inline __attribute__((always_inline)) void pieFetch(
    const uint8_t* plane, int stride, int planeW, int planeH, int x, int y,
    int w, int h, uint8_t* out, uint8_t* edge, const int8_t* k) {
  const uint8_t* src = plane + y * stride + x;
  if (!windowInside(planeW, planeH, x, y, w, h)) {
    copyWindowClamped(plane, stride, planeW, planeH, x, y, w, h, edge, 32);
    src = edge;
    stride = 32;
  }
  if (w > 16) {
    h264_pie_fetch32(out, src, stride, h, k);
  } else {
    h264_pie_fetch16(out, src, stride, h, k);
  }
}

/// Copies the 4 (or 2) leftmost columns of a 16-byte stride buffer to dst.
inline __attribute__((always_inline)) void pieCopyNarrow(
    uint8_t* dst, int dstStride, const uint8_t* src, int w, int h) {
  typedef uint32_t __attribute__((may_alias)) Word;
  typedef uint16_t __attribute__((may_alias)) HalfWord;
  for (; h > 0; h--, dst += dstStride, src += 16) {
    if (w == 4) {
      *(Word*)dst = *(const Word*)src;
    } else {
      *(HalfWord*)dst = *(const HalfWord*)src;
    }
  }
}

/**
 * SIMD counterpart of interpLumaBlock() for w = 16 or 8, including the
 * window handling. dst has to be aligned to w. (x,y) is the full-pel position.
 */
TINYH264_HOT void pieLuma(uint8_t* dst, int dstStride,
                                  const uint8_t* plane, int stride, int planeW,
                                  int planeH, int x, int y, int w, int h,
                                  int fracX, int fracY) {
  const bool wide = w == 16;
  if (fracX == 0 && fracY == 0) {
    if (!windowInside(planeW, planeH, x, y, w, h)) {
      copyWindowClamped(plane, stride, planeW, planeH, x, y, w, h, dst,
                        dstStride);
    } else if (wide) {
      h264_pie_copy16(dst, plane + y * stride + x, stride, dstStride, h);
    } else {
      h264_pie_copy8(dst, plane + y * stride + x, stride, dstStride, h);
    }
    return;
  }

  alignas(16) uint8_t window[32 * 21];
  alignas(16) uint8_t temp[32 * 21];
  alignas(16) uint8_t second[16 * 16];
  const int8_t* k = h264_pie_const;

  if (fracY == 0) {  // a, b, c
    pieFetch(plane, stride, planeW, planeH, x - 2, y, w + 5, h, window, temp, k);
    (fracX == 1 ? h264_pie_h1 : fracX == 2 ? h264_pie_h2 : h264_pie_h3)(
        temp, window, h, k);
    (wide ? h264_pie_out16 : h264_pie_out8)(dst, temp, dstStride, h, k);
    return;
  }
  if (fracX == 0) {  // d, h, n
    pieFetch(plane, stride, planeW, planeH, x, y - 2, w, h + 5, window, temp, k);
    if (wide) {
      (fracY == 1 ? h264_pie_v1_16 : fracY == 2 ? h264_pie_v2_16
                                                : h264_pie_v3_16)(
          dst, window, dstStride, h, k);
    } else {
      (fracY == 1 ? h264_pie_v1_8 : fracY == 2 ? h264_pie_v2_8 : h264_pie_v3_8)(
          dst, window, dstStride, h, k);
    }
    return;
  }

  const bool center = fracX == 2 || fracY == 2;
  if (center) {  // j, also the first half of f, i, k, q
    pieFetch(plane, stride, planeW, planeH, x - 2, y - 2, w + 5, h + 5, window,
             temp, h264_pie_const_unsigned);
    if (wide) {
      h264_pie_jh16(temp, window, h + 5, h264_pie_const_j);
      h264_pie_jv8(dst + 8, temp + 16 * 21, dstStride, h, h264_pie_const_j);
    } else {
      h264_pie_jh8(temp, window, h + 5, h264_pie_const_j);
    }
    h264_pie_jv8(dst, temp, dstStride, h, h264_pie_const_j);
    if (fracX == 2 && fracY == 2) return;
  }
  if (fracY != 2) {  // horizontal half-pel row above or below
    pieFetch(plane, stride, planeW, planeH, x - 2, y + (fracY == 3 ? 1 : 0),
             w + 5, h, window, temp, k);
    h264_pie_h2(temp, window, h, k);
    (wide ? h264_pie_out16 : h264_pie_out8)(center ? second : dst, temp,
                                            center ? 16 : dstStride, h, k);
  }
  if (fracX != 2) {  // vertical half-pel column to the left or right
    pieFetch(plane, stride, planeW, planeH, x + (fracX == 3 ? 1 : 0), y - 2, w,
             h + 5, window, temp, k);
    (wide ? h264_pie_v2_16 : h264_pie_v2_8)(second, window, 16, h, k);
  }
  (wide ? h264_pie_avg16 : h264_pie_avg8)(dst, second, dstStride, h, k);
}
/// SIMD counterpart of motionCompLuma(), same parameters and result.
TINYH264_HOT void pieMotionCompLuma(uint8_t* dst, int dstStride,
                                    const Frame& ref, int originX, int originY,
                                    int blockW, int blockH, int mvX, int mvY) {
  if ((((uintptr_t)dst | (uintptr_t)dstStride) & (blockW - 1)) != 0) {
    // Can't happen with Frame's buffers; the kernels need an aligned dst.
    motionCompLuma(dst, dstStride, ref, originX, originY, blockW, blockH, mvX,
                   mvY);
    return;
  }
  int x = originX + (mvX >> 2);
  int y = originY + (mvY >> 2);
  if (blockW == 4) {
    alignas(16) uint8_t block[16 * 16];
    pieLuma(block, 16, ref.y(), ref.strideY, ref.width, ref.height, x, y, 8,
            blockH, mvX & 3, mvY & 3);
    pieCopyNarrow(dst, dstStride, block, 4, blockH);
  } else {
    pieLuma(dst, dstStride, ref.y(), ref.strideY, ref.width, ref.height, x, y,
            blockW, blockH, mvX & 3, mvY & 3);
  }
}

/// SIMD counterpart of motionCompChroma(), same parameters and result.
TINYH264_HOT void pieMotionCompChroma(uint8_t* dst, int dstStride,
                                      const uint8_t* refPlane, int refStride,
                                      int refW, int refH, int originX,
                                      int originY, int blockW, int blockH,
                                      int mvX, int mvY) {
  int fracX = mvX & 7;
  int fracY = mvY & 7;
  int x = originX + (mvX >> 3);
  int y = originY + (mvY >> 3);
  if ((fracX | fracY) == 0 && blockW == 8 && ((uintptr_t)dst & 7) == 0 &&
      windowInside(refW, refH, x, y, blockW, blockH)) {
    h264_pie_copy8(dst, refPlane + y * refStride + x, refStride, dstStride,
                   blockH);
    return;
  }
  if ((fracX | fracY) == 0 ||  // a plain copy (small or at the picture edge)
      (((uintptr_t)dst | (uintptr_t)dstStride) & (blockW - 1)) != 0) {
    motionCompChroma(dst, dstStride, refPlane, refStride, refW, refH, originX,
                     originY, blockW, blockH, mvX, mvY);
    return;
  }
  alignas(16) uint8_t fetched[32 * 9];
  alignas(16) uint8_t edge[32 * 9];
  pieFetch(refPlane, refStride, refW, refH, x, y, blockW + 1, blockH + 1,
           fetched, edge, h264_pie_const);
  const int8_t weights[6] = {(int8_t)((8 - fracX) * (8 - fracY)),
                             (int8_t)(fracX * (8 - fracY)),
                             (int8_t)((8 - fracX) * fracY),
                             (int8_t)(fracX * fracY),
                             32,
                             -128};
  if (blockW == 8) {
    h264_pie_chroma8(dst, fetched, dstStride, blockH, weights);
  } else {
    h264_pie_chroma8(edge, fetched, 16, blockH, weights);
    pieCopyNarrow(dst, dstStride, edge, blockW, blockH);
  }
}

/// The SIMD implementation. Call from tasks only, not from an ISR.
class MotionCompensationPie final : public MotionCompensation {
 public:
  void luma(uint8_t* dst, int dstStride, const Frame& ref, int originX,
            int originY, int blockW, int blockH, int mvX, int mvY) override {
    PieRounding rounding;
    pieMotionCompLuma(dst, dstStride, ref, originX, originY, blockW, blockH,
                      mvX, mvY);
  }
  void chroma(uint8_t* dst, int dstStride, const uint8_t* refPlane,
              int refStride, int refW, int refH, int originX, int originY,
              int blockW, int blockH, int mvX, int mvY) override {
    PieRounding rounding;
    pieMotionCompChroma(dst, dstStride, refPlane, refStride, refW, refH,
                        originX, originY, blockW, blockH, mvX, mvY);
  }
};

#if defined(CONFIG_IDF_TARGET_ESP32S3)
using MotionCompensationS3 = MotionCompensationPie;
#else
using MotionCompensationP4 = MotionCompensationPie;
#endif

}  // namespace tinyh264

#endif  // ESP32-S3 or ESP32-P4
