#pragma once
#include "common/h264_frame.h"
#include "common/h264_transform.h"  // clip255
#include "h264_config.h"

#include <stdint.h>
#include <string.h>

/*
 * Header-only. Inter prediction support: motion vector median prediction
 * (clause 8.4.1.3) and motion compensation / sub-pel interpolation
 * (clause 8.4.2.2). Luma uses quarter-sample precision (6-tap FIR for
 * half-sample positions, then bilinear averaging for quarter-sample
 * positions); chroma (4:2:0) uses eighth-sample bilinear interpolation
 * directly, reusing the luma MV value unscaled (clause 8.4.1.4: for 4:2:0,
 * non-interlaced, mvCLX == mvLX).
 *
 * Structure (after ELV1, https://github.com/emresurucu/ELV1): the reference
 * window of a whole block is bounds-checked once - and only copied, with the
 * picture edges replicated, if it really crosses an edge - and then filtered
 * with plain pointers. This file holds the portable implementation and the
 * MotionCompensation interface behind which it, or a faster one like
 * MotionCompensationWord or MotionCompensationS3, is selected (the default is
 * in h264_motion_default.h) - see the end of this
 * section. The per-sample functions up to interpLumaSample() are the
 * literal transcription of the spec; the decoder no longer calls them, they
 * are the reference that test_motion_comp.cpp checks the block filters
 * against.
 */

namespace tinyh264 {

/**
 * Clamped (edge-replicated) full-pel sample fetch - motion vectors can
 * legally point outside the picture, and the spec requires the picture
 * border to be treated as extended by replicating the edge samples
 * (clause 8.4.2.2.1, "the sample value at that location shall be
 * substituted for the value at the boundary").
 */
inline int clampedSample(const uint8_t* plane, int stride, int width,
                          int height, int x, int y) {
  if (x < 0) x = 0;
  if (x >= width) x = width - 1;
  if (y < 0) y = 0;
  if (y >= height) y = height - 1;
  return plane[(size_t)y * stride + x];
}

/**
 * The 6-tap FIR filter kernel [1,-5,20,20,-5,1] used for every half-pel
 * luma interpolation, clause 8.4.2.2.1.
 */
inline int tap6(int a, int b, int c, int d, int e, int f) {
  return a - 5 * b + 20 * c + 20 * d - 5 * e + f;
}

/**
 * Raw (unclipped, unrounded) horizontal 6-tap sum centered between (x,y)
 * and (x+1,y) - the "b" half-pel position's pre-normalization value.
 */
inline int rawHalfH(const uint8_t* plane, int stride, int w, int h, int x,
                     int y) {
  return tap6(clampedSample(plane, stride, w, h, x - 2, y),
              clampedSample(plane, stride, w, h, x - 1, y),
              clampedSample(plane, stride, w, h, x, y),
              clampedSample(plane, stride, w, h, x + 1, y),
              clampedSample(plane, stride, w, h, x + 2, y),
              clampedSample(plane, stride, w, h, x + 3, y));
}
/**
 * Raw (unclipped, unrounded) vertical 6-tap sum centered between (x,y)
 * and (x,y+1) - the "h" half-pel position's pre-normalization value.
 */
inline int rawHalfV(const uint8_t* plane, int stride, int w, int h, int x,
                     int y) {
  return tap6(clampedSample(plane, stride, w, h, x, y - 2),
              clampedSample(plane, stride, w, h, x, y - 1),
              clampedSample(plane, stride, w, h, x, y),
              clampedSample(plane, stride, w, h, x, y + 1),
              clampedSample(plane, stride, w, h, x, y + 2),
              clampedSample(plane, stride, w, h, x, y + 3));
}
/**
 * Normalized, clipped horizontal half-pel luma sample "b" ((sum+16)>>5,
 * clause 8.4.2.2.1).
 */
inline int halfH(const uint8_t* plane, int stride, int w, int h, int x,
                  int y) {
  return clip255((rawHalfH(plane, stride, w, h, x, y) + 16) >> 5);
}
/// Normalized, clipped vertical half-pel luma sample "h" ((sum+16)>>5).
inline int halfV(const uint8_t* plane, int stride, int w, int h, int x,
                  int y) {
  return clip255((rawHalfV(plane, stride, w, h, x, y) + 16) >> 5);
}
/**
 * Rounded average of two samples - the bilinear step used for quarter-pel
 * luma positions once the nearest half-pel neighbor(s) are known.
 */
inline int avg2(int a, int b) { return (a + b + 1) >> 1; }

/**
 * Center ("j") half-pel luma sample: a second 6-tap pass over the
 * *unrounded* horizontal half-pel sums at 6 consecutive rows (equivalent
 * to doing it over the vertical sums instead - the spec's formula is
 * symmetric), clause 8.4.2.2.1.
 */
inline int centerJ(const uint8_t* plane, int stride, int w, int h, int x,
                    int y) {
  int s0 = rawHalfH(plane, stride, w, h, x, y - 2);
  int s1 = rawHalfH(plane, stride, w, h, x, y - 1);
  int s2 = rawHalfH(plane, stride, w, h, x, y);
  int s3 = rawHalfH(plane, stride, w, h, x, y + 1);
  int s4 = rawHalfH(plane, stride, w, h, x, y + 2);
  int s5 = rawHalfH(plane, stride, w, h, x, y + 3);
  return clip255((tap6(s0, s1, s2, s3, s4, s5) + 512) >> 10);
}

/**
 * Interpolates one luma sample at full-pel base (x0,y0) plus quarter-pel
 * fractional offset (fracX,fracY in 0..3), clause 8.4.2.2.1 / Figure 8-4's
 * labeled quarter/half-sample positions (G=integer, b/h/j=half-pel,
 * a/c/d/n/f/i/k/q/e/g/p/r=quarter-pel, named per the spec figure and
 * referenced by those single-letter names in the comments below).
 */
inline uint8_t interpLumaSample(const uint8_t* plane, int stride, int w,
                                 int h, int x0, int y0, int fracX,
                                 int fracY) {
  if (fracX == 0 && fracY == 0) {
    return (uint8_t)clampedSample(plane, stride, w, h, x0, y0);
  }
  int G = clampedSample(plane, stride, w, h, x0, y0);
  if (fracY == 0) {
    int b = halfH(plane, stride, w, h, x0, y0);
    if (fracX == 2) return (uint8_t)b;
    int H = clampedSample(plane, stride, w, h, x0 + 1, y0);
    return (uint8_t)(fracX == 1 ? avg2(G, b) : avg2(b, H));
  }
  if (fracX == 0) {
    int hh = halfV(plane, stride, w, h, x0, y0);
    if (fracY == 2) return (uint8_t)hh;
    int M = clampedSample(plane, stride, w, h, x0, y0 + 1);
    return (uint8_t)(fracY == 1 ? avg2(G, hh) : avg2(hh, M));
  }
  if (fracX == 2 && fracY == 2) {
    return (uint8_t)centerJ(plane, stride, w, h, x0, y0);
  }
  int b = halfH(plane, stride, w, h, x0, y0);          // top row, horiz half
  int s = halfH(plane, stride, w, h, x0, y0 + 1);       // bottom row, horiz half
  int hCol = halfV(plane, stride, w, h, x0, y0);        // left col, vert half
  int m = halfV(plane, stride, w, h, x0 + 1, y0);       // right col, vert half
  if (fracX == 2) {
    /*
     * f (fracY==1): average the top-row half b with center j.
     * q (fracY==3): average the bottom-row half s with center j.
     */
    int j = centerJ(plane, stride, w, h, x0, y0);
    return (uint8_t)avg2(fracY == 1 ? b : s, j);
  }
  if (fracY == 2) {
    /*
     * i (fracX==1): average the left-col half h with center j.
     * k (fracX==3): average the right-col half m with center j.
     */
    int j = centerJ(plane, stride, w, h, x0, y0);
    return (uint8_t)avg2(fracX == 1 ? hCol : m, j);
  }
  /*
   * Diagonal quarter positions e,g,p,r: average the nearest horizontal-half
   * and vertical-half samples.
   */
  if (fracX == 1 && fracY == 1) return (uint8_t)avg2(hCol, b);  // e
  if (fracX == 3 && fracY == 1) return (uint8_t)avg2(b, m);     // g
  if (fracX == 1 && fracY == 3) return (uint8_t)avg2(hCol, s);  // p
  return (uint8_t)avg2(m, s);                                   // r
}

// --- Block filters -------------------------------------------------------

/// True if the w x h window at (x,y) lies completely inside the plane.
inline bool windowInside(int planeW, int planeH, int x, int y, int w, int h) {
  return x >= 0 && y >= 0 && x + w <= planeW && y + h <= planeH;
}

/// memcpy() for a part of a line.
inline void copyPixels(uint8_t* dst, const uint8_t* src, int count) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  // Its memcpy() copies single bytes, but the CPU can access unaligned words.
  typedef uint32_t __attribute__((may_alias)) Word;
  for (; count >= 4; count -= 4, dst += 4, src += 4) {
    *reinterpret_cast<Word*>(dst) = *reinterpret_cast<const Word*>(src);
  }
  for (; count > 0; count--) *dst++ = *src++;
#else
  memcpy(dst, src, count);
#endif
}

/**
 * Copies the w x h window at (x,y), any part of which may lie outside the
 * plane, replicating the edge samples (same result as clampedSample()).
 */
inline void copyWindowClamped(const uint8_t* plane, int stride, int planeW,
                               int planeH, int x, int y, int w, int h,
                               uint8_t* dst, int dstStride) {
  int left = x < 0 ? (-x < w ? -x : w) : 0;
  int right = x + w > planeW ? (x + w - planeW < w ? x + w - planeW : w) : 0;
  int middle = w - left - right;
  for (int i = 0; i < h; i++, dst += dstStride) {
    int sy = y + i;
    sy = sy < 0 ? 0 : (sy >= planeH ? planeH - 1 : sy);
    const uint8_t* row = plane + (size_t)sy * stride;
    for (int k = 0; k < left; k++) dst[k] = row[0];
    if (middle > 0) copyPixels(dst + left, row + x + left, middle);
    for (int k = w - right; k < w; k++) dst[k] = row[planeW - 1];
  }
}

/// Stores a filtered sample, or averages it with the one already in dst.
template <bool kAverage>
inline void putSample(uint8_t* dst, int v) {
  *dst = (uint8_t)(kAverage ? avg2(*dst, v) : v);
}

/// Copies (or averages into dst) a block of full-pel samples.
template <bool kAverage>
inline void blockFull(uint8_t* dst, int dstStride, const uint8_t* src,
                       int srcStride, int w, int h) {
  for (; h > 0; h--, dst += dstStride, src += srcStride) {
    for (int x = 0; x < w; x++) putSample<kAverage>(dst + x, src[x]);
  }
}

/**
 * Half-pel filter over a block. `step` is the distance between the filter
 * taps: 1 for the horizontal ("b"), srcStride for the vertical ("h") position.
 */
template <bool kAverage>
inline void blockHalf(uint8_t* dst, int dstStride, const uint8_t* src,
                       int srcStride, int step, int w, int h) {
  for (; h > 0; h--, dst += dstStride, src += srcStride) {
    for (int x = 0; x < w; x++) {
      const uint8_t* s = src + x;
      int sum = tap6(s[-2 * step], s[-step], s[0], s[step], s[2 * step],
                     s[3 * step]);
      putSample<kAverage>(dst + x, clip255((sum + 16) >> 5));
    }
  }
}

/// Center half-pel position "j" over a block (at most 16x16).
inline void blockCenter(uint8_t* dst, int dstStride, const uint8_t* src,
                         int srcStride, int w, int h) {
  int16_t sums[21 * 16];
  int16_t* t = sums;
  src -= 2 * srcStride;
  for (int y = 0; y < h + 5; y++, src += srcStride, t += w) {
    for (int x = 0; x < w; x++) {
      const uint8_t* s = src + x;
      t[x] = (int16_t)tap6(s[-2], s[-1], s[0], s[1], s[2], s[3]);
    }
  }
  t = sums;
  for (int y = 0; y < h; y++, dst += dstStride, t += w) {
    for (int x = 0; x < w; x++) {
      const int16_t* s = t + x;
      dst[x] = clip255((tap6(s[0], s[w], s[2 * w], s[3 * w], s[4 * w],
                             s[5 * w]) + 512) >> 10);
    }
  }
}

/**
 * Portable luma interpolation: `src` points to the block's full-pel position
 * in a plane (or window) that has valid samples 2 before and 3 after the
 * block in every direction with a fractional part. See interpLumaSample()
 * for the meaning of the 16 positions.
 */
TINYH264_HOT void interpLumaBlock(uint8_t* dst, int dstStride,
                                          const uint8_t* src, int srcStride,
                                          int w, int h, int fracX, int fracY) {
  if (fracX == 2 && fracY == 2) {
    blockCenter(dst, dstStride, src, srcStride, w, h);
    return;
  }
  // Nearest full/half-pel column and row for the 1/4 and 3/4 positions.
  const uint8_t* right = src + (fracX == 3 ? 1 : 0);
  const uint8_t* below = src + (fracY == 3 ? srcStride : 0);
  if (fracY == 0) {
    blockHalf<false>(dst, dstStride, src, srcStride, 1, w, h);
    if (fracX != 2) blockFull<true>(dst, dstStride, right, srcStride, w, h);
  } else if (fracX == 0) {
    blockHalf<false>(dst, dstStride, src, srcStride, srcStride, w, h);
    if (fracY != 2) blockFull<true>(dst, dstStride, below, srcStride, w, h);
  } else if (fracX == 2) {
    blockCenter(dst, dstStride, src, srcStride, w, h);
    blockHalf<true>(dst, dstStride, below, srcStride, 1, w, h);
  } else if (fracY == 2) {
    blockCenter(dst, dstStride, src, srcStride, w, h);
    blockHalf<true>(dst, dstStride, right, srcStride, srcStride, w, h);
  } else {
    blockHalf<false>(dst, dstStride, below, srcStride, 1, w, h);
    blockHalf<true>(dst, dstStride, right, srcStride, srcStride, w, h);
  }
}

/**
 * Motion-compensates a wxh luma block from `ref` into `dst` (dst has its
 * own stride, e.g. the current frame's luma stride at some MB offset),
 * clause 8.4.2.2. mvX/mvY are in quarter-luma-sample units; originX/originY
 * are the block's integer top-left position in the current picture. Blocks
 * are at most 16x16.
 */
TINYH264_HOT void motionCompLuma(uint8_t* dst, int dstStride,
                                         const Frame& ref, int originX,
                                         int originY, int blockW, int blockH,
                                         int mvX, int mvY) {
  int x = originX + (mvX >> 2);
  int y = originY + (mvY >> 2);
  int fracX = mvX & 3;
  int fracY = mvY & 3;
  const uint8_t* plane = ref.y();
  const int stride = ref.strideY;

  // The 6-tap filter needs 2 samples before and 3 after the block.
  int before = (fracX | fracY) ? 2 : 0;
  int extra = (fracX | fracY) ? 5 : 0;
  const uint8_t* src = plane + (ptrdiff_t)y * stride + x;
  int srcStride = stride;
  uint8_t window[21 * 21];
  if (!windowInside(ref.width, ref.height, x - before, y - before,
                    blockW + extra, blockH + extra)) {
    copyWindowClamped(plane, stride, ref.width, ref.height, x - before,
                      y - before, blockW + extra, blockH + extra, window, 21);
    src = window + before * 21 + before;
    srcStride = 21;
  }
  if ((fracX | fracY) == 0) {
    for (int i = 0; i < blockH; i++) {
      copyPixels(dst + i * dstStride, src + i * srcStride, blockW);
    }
  } else {
    interpLumaBlock(dst, dstStride, src, srcStride, blockW, blockH, fracX,
                    fracY);
  }
}

/**
 * Motion-compensates a wxh chroma block (bilinear, eighth-pel), for one
 * plane (Cb or Cr), clause 8.4.2.2.2. mvX/mvY are the *luma* MV
 * (quarter-pel); for 4:2:0 non-interlaced this is reused directly as an
 * eighth-pel chroma MV (clause 8.4.1.4: mvCLX == mvLX, since ChromaArrayType
 * == 1 makes the horizontal/vertical scaling factors both 2, matching the
 * quarter-to-eighth-pel unit change exactly). Blocks are at most 8x8.
 */
TINYH264_HOT void motionCompChroma(uint8_t* dst, int dstStride,
                                           const uint8_t* refPlane,
                                           int refStride, int refW, int refH,
                                           int originX, int originY, int blockW,
                                           int blockH, int mvX, int mvY) {
  int x = originX + (mvX >> 3);
  int y = originY + (mvY >> 3);
  int fracX = mvX & 7;
  int fracY = mvY & 7;
  // Weights of the samples at (0,0), (1,0), (0,1) and (1,1)
  const int wA = (8 - fracX) * (8 - fracY), wB = fracX * (8 - fracY);
  const int wC = (8 - fracX) * fracY, wD = fracX * fracY;

  int extraX = fracX ? 1 : 0, extraY = fracY ? 1 : 0;
  const uint8_t* src = refPlane + (ptrdiff_t)y * refStride + x;
  int srcStride = refStride;
  uint8_t window[9 * 9];
  if (!windowInside(refW, refH, x, y, blockW + extraX, blockH + extraY)) {
    copyWindowClamped(refPlane, refStride, refW, refH, x, y, blockW + extraX,
                      blockH + extraY, window, 9);
    src = window;
    srcStride = 9;
  }
  if ((fracX | fracY) == 0) {
    for (int i = 0; i < blockH; i++) {
      copyPixels(dst + i * dstStride, src + i * srcStride, blockW);
    }
    return;
  }
  // Without a fractional part the second sample has weight 0: don't read it.
  const uint8_t* below = src + (extraY ? srcStride : 0);
  for (int i = 0; i < blockH; i++) {
    for (int k = 0; k < blockW; k++) {
      dst[k] = (uint8_t)((wA * src[k] + wB * src[k + extraX] + wC * below[k] +
                          wD * below[k + extraX] + 32) >> 6);
    }
    dst += dstStride;
    src += srcStride;
    below += srcStride;
  }
}

// --- Selectable implementations -------------------------------------------

/**
 * Interface through which the decoder and the encoder do their motion
 * compensation. The implementation is chosen with a template argument of
 * TinyH264Decoder/TinyH264Encoder, next to the Allocator:
 *
 *   TinyH264Decoder<StdAllocator<uint8_t>, MotionCompensationCpp> decoder;
 *
 * All implementations have to give bit-identical results: this selects the
 * speed, never the output. Derive from this class to add another one; objects
 * may be shared by several decoders, so they should not hold any state. The
 * calls are virtual, which is negligible at one call per block, and keeps
 * everything below the two public classes free of template parameters (the
 * same idea as MemoryResource for the Allocator).
 */
class MotionCompensation {
 public:
  /// Luma, for blocks up to 16x16 - see motionCompLuma() for the parameters.
  virtual void luma(uint8_t* dst, int dstStride, const Frame& ref, int originX,
                    int originY, int blockW, int blockH, int mvX, int mvY) = 0;
  /// One chroma plane, for blocks up to 8x8 - see motionCompChroma().
  virtual void chroma(uint8_t* dst, int dstStride, const uint8_t* refPlane,
                      int refStride, int refW, int refH, int originX,
                      int originY, int blockW, int blockH, int mvX,
                      int mvY) = 0;

 protected:
  ~MotionCompensation() = default;  // never deleted through this interface
};

/// The portable C++ implementation, available on every target.
class MotionCompensationCpp final : public MotionCompensation {
 public:
  void luma(uint8_t* dst, int dstStride, const Frame& ref, int originX,
            int originY, int blockW, int blockH, int mvX, int mvY) override {
    motionCompLuma(dst, dstStride, ref, originX, originY, blockW, blockH, mvX,
                   mvY);
  }
  void chroma(uint8_t* dst, int dstStride, const uint8_t* refPlane,
              int refStride, int refW, int refH, int originX, int originY,
              int blockW, int blockH, int mvX, int mvY) override {
    motionCompChroma(dst, dstStride, refPlane, refStride, refW, refH, originX,
                     originY, blockW, blockH, mvX, mvY);
  }
};

// --- Motion vector prediction (clause 8.4.1.3) ------------------------

/**
 * Median of three integers, computed without branching on the middle
 * value directly (sum minus the min minus the max) - used component-wise
 * by predictMv() for the neighbor-A/B/C motion vector median.
 */
inline int median3(int a, int b, int c) {
  return a + b + c - (a < b ? (a < c ? a : c) : (b < c ? b : c)) -
         (a > b ? (a > c ? a : c) : (b > c ? b : c));
}

/**
 * The three spatial neighbor motion vectors (A=left, B=top, C=top-right
 * or top-left fallback) feeding clause 8.4.1.3's median predictor, plus
 * per-neighbor availability flags. Built by the caller
 * (predictMvGeneral() in h264_macroblock_inter.h) from the current
 * partition's actual neighbor lookup before calling predictMv().
 */
struct MvPredictorInput {
  bool haveA = false, haveB = false, haveC = false;
  int16_t mvA[2] = {0, 0}, mvB[2] = {0, 0}, mvC[2] = {0, 0};
};

/**
 * Plain component-wise median of A/B/C (clause 8.4.1.3.1's general case).
 * Unavailable/Intra neighbors contribute (0,0), per clause 8.4.1.3.2. The
 * "exactly one neighbor has a matching ref_idx" and 16x8/8x16 directional
 * shortcuts that can bypass this median entirely are resolved by the
 * caller (predictMvGeneral() in h264_macroblock_inter.h) before falling
 * back to this function.
 */
inline void predictMv(const MvPredictorInput& in, int16_t* outMv) {
  int ax = in.haveA ? in.mvA[0] : 0, ay = in.haveA ? in.mvA[1] : 0;
  int bx = in.haveB ? in.mvB[0] : 0, by = in.haveB ? in.mvB[1] : 0;
  int cx = in.haveC ? in.mvC[0] : 0, cy = in.haveC ? in.mvC[1] : 0;
  outMv[0] = (int16_t)median3(ax, bx, cx);
  outMv[1] = (int16_t)median3(ay, by, cy);
}

}  // namespace tinyh264
