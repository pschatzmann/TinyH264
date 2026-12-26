#pragma once
#include "common/h264_tables.h"

#include <stdint.h>

/*
 * Header-only. Inverse quantization + inverse transform, ITU-T H.264
 * clauses 8.5.9 (4x4 residual scaling), 8.5.10 (luma DC Hadamard + scaling),
 * 8.5.11 (chroma DC Hadamard + scaling), 8.5.12.2 (4x4 core inverse
 * transform). Only the flat (no scaling-list) case is implemented, which is
 * the only case a Baseline-profile stream can signal.
 */

namespace tinyh264 {

/**
 * Table 8-15 (chroma_qp_index_offset already applied and clamped to
 * 0..51 by the caller): maps QPI -> QPC for 8-bit video.
 */
static const uint8_t kChromaQpTable[52] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 29, 30,
    31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38,
    39, 39, 39, 39,
};

/**
 * Derives QP_C from QP_Y (clause 8.5.8): clamps QP_Y + the PPS's
 * chroma_qp_index_offset into 0..51, then looks up Table 8-15.
 */
inline int chromaQp(int lumaQp, int chromaQpIndexOffset) {
  int qpi = lumaQp + chromaQpIndexOffset;
  if (qpi < 0) qpi = 0;
  if (qpi > 51) qpi = 51;
  return kChromaQpTable[qpi];
}

/**
 * Scales a 4x4 block of quantized transform coefficients back to the
 * residual domain, in place (raster order, 16 entries), clause 8.5.9 -
 * the "flat scaling list" (weightScale == 16 everywhere) case, the only
 * one a Baseline-profile stream can signal. If `skipDC` is true,
 * position 0 is left untouched (used for I_16x16 luma AC blocks and all
 * chroma AC blocks, where the DC term instead comes from the separately
 * Hadamard-transformed DC block via dequantLumaDC4x4()/
 * dequantChromaDC2x2()).
 */
inline void dequant4x4(int32_t* c, int qp, bool skipDC) {
  // Position class ((row & 1) + (col & 1)) per raster index
  static const uint8_t kClass[16] = {0, 1, 0, 1, 1, 2, 1, 2,
                                     0, 1, 0, 1, 1, 2, 1, 2};
  const uint8_t* norm = kNormAdjust4x4[qp % 6];
  int shift = qp / 6;
  // scale = norm * 16, then << (shift - 4) with rounding: the factor 16
  // cancels out exactly, leaving a plain shift.
  for (int idx = skipDC ? 1 : 0; idx < 16; idx++) {
    if (c[idx] != 0) c[idx] = c[idx] * norm[kClass[idx]] * (1 << shift);
  }
}

/**
 * 4x4 Walsh-Hadamard transform used for I_16x16 luma DC coefficients, in
 * place (raster order), clause 8.5.10. No rounding: the DC-specific
 * dequant step below (dequantLumaDC4x4()) handles scaling.
 */
inline void hadamard4x4(int32_t* block) {
  int32_t tmp[16];
  for (int i = 0; i < 4; i++) {
    int32_t d0 = block[i + 0 * 4], d1 = block[i + 1 * 4];
    int32_t d2 = block[i + 2 * 4], d3 = block[i + 3 * 4];
    int32_t e0 = d0 + d2, e1 = d0 - d2, e2 = d1 - d3, e3 = d1 + d3;
    tmp[i + 0 * 4] = e0 + e3;
    tmp[i + 1 * 4] = e1 + e2;
    tmp[i + 2 * 4] = e1 - e2;
    tmp[i + 3 * 4] = e0 - e3;
  }
  for (int j = 0; j < 4; j++) {
    int32_t d0 = tmp[j * 4 + 0], d1 = tmp[j * 4 + 1];
    int32_t d2 = tmp[j * 4 + 2], d3 = tmp[j * 4 + 3];
    int32_t e0 = d0 + d2, e1 = d0 - d2, e2 = d1 - d3, e3 = d1 + d3;
    block[j * 4 + 0] = e0 + e3;
    block[j * 4 + 1] = e1 + e2;
    block[j * 4 + 2] = e1 - e2;
    block[j * 4 + 3] = e0 - e3;
  }
}

/**
 * Scales an already-Hadamard-transformed (via hadamard4x4()) 4x4 luma DC
 * block in place, clause 8.5.10. Result feeds into the corresponding
 * AC block's position 0 (see decodeLumaBlockAc() in h264_macroblock.h).
 */
inline void dequantLumaDC4x4(int32_t* f, int qp) {
  int m = qp % 6;
  int shift = qp / 6;
  int32_t scale = (int32_t)kNormAdjust4x4[m][0] * 16;
  for (int i = 0; i < 16; i++) {
    if (shift >= 6) {
      f[i] = f[i] * scale * (1 << (shift - 6));
    } else {
      f[i] = (f[i] * scale + (1 << (5 - shift))) >> (6 - shift);
    }
  }
}

/**
 * 2x2 Walsh-Hadamard transform for chroma DC coefficients (4:2:0), in
 * place, raster order {c00, c01, c10, c11}, clause 8.5.11.
 */
inline void hadamard2x2(int32_t* f) {
  int32_t c00 = f[0], c01 = f[1], c10 = f[2], c11 = f[3];
  f[0] = c00 + c01 + c10 + c11;
  f[1] = c00 - c01 + c10 - c11;
  f[2] = c00 + c01 - c10 - c11;
  f[3] = c00 - c01 - c10 + c11;
}

/**
 * Scales an already-Hadamard-transformed (via hadamard2x2()) 2x2 chroma
 * DC block in place, clause 8.5.11, using the chroma QP (see chromaQp()).
 */
inline void dequantChromaDC2x2(int32_t* f, int chromaQp) {
  int m = chromaQp % 6;
  int shift = chromaQp / 6;
  int32_t scale = (int32_t)kNormAdjust4x4[m][0] * 16;
  for (int i = 0; i < 4; i++) {
    f[i] = (f[i] * scale * (1 << shift)) >> 5;
  }
}

/**
 * 4x4 inverse core transform, in place (raster order), clause 8.5.12.2.
 * Includes the final (+32) >> 6 rounding/normalization, so the output is
 * directly the spatial-domain residual ready for addResidual4x4(). The rows
 * must be transformed before the columns: because of the truncating >> 1 the
 * other order gives a different result for a QP below 12.
 */
inline void idct4x4(int32_t* block) {
  int32_t tmp[16];
  for (int j = 0; j < 4; j++) {
    int32_t d0 = block[j * 4 + 0], d1 = block[j * 4 + 1];
    int32_t d2 = block[j * 4 + 2], d3 = block[j * 4 + 3];
    int32_t e0 = d0 + d2, e1 = d0 - d2;
    int32_t e2 = (d1 >> 1) - d3, e3 = d1 + (d3 >> 1);
    tmp[j * 4 + 0] = e0 + e3;
    tmp[j * 4 + 1] = e1 + e2;
    tmp[j * 4 + 2] = e1 - e2;
    tmp[j * 4 + 3] = e0 - e3;
  }
  for (int i = 0; i < 4; i++) {
    int32_t d0 = tmp[i + 0 * 4], d1 = tmp[i + 1 * 4];
    int32_t d2 = tmp[i + 2 * 4], d3 = tmp[i + 3 * 4];
    int32_t e0 = d0 + d2, e1 = d0 - d2;
    int32_t e2 = (d1 >> 1) - d3, e3 = d1 + (d3 >> 1);
    block[i + 0 * 4] = (e0 + e3 + 32) >> 6;
    block[i + 1 * 4] = (e1 + e2 + 32) >> 6;
    block[i + 2 * 4] = (e1 - e2 + 32) >> 6;
    block[i + 3 * 4] = (e0 - e3 + 32) >> 6;
  }
}

/**
 * Clip1_Y/Clip1_C (clause 8.5.12.1, and generally "Clip1" throughout the
 * spec for 8-bit video): clamps a signed sample value into the valid
 * [0,255] pixel range.
 */
inline uint8_t clip255(int32_t v) {
  if ((v & ~255) == 0) return (uint8_t)v;  // nearly always
  return v < 0 ? 0 : 255;
}

/**
 * Adds a 4x4 residual block (raster order, as produced by idct4x4()) to
 * an 8-bit prediction block already sitting at dst (stride `stride`),
 * clipping to [0,255] - the "prediction + residual" reconstruction step
 * common to clause 8.3 (intra) and 8.4 (inter) sample reconstruction.
 */
inline void addResidual4x4(uint8_t* dst, int stride, const int32_t* residual) {
  for (int y = 0; y < 4; y++) {
    for (int x = 0; x < 4; x++) {
      dst[y * stride + x] =
          clip255((int32_t)dst[y * stride + x] + residual[y * 4 + x]);
    }
  }
}

/**
 * Same result as idct4x4() + addResidual4x4(), but faster: the second pass
 * adds to the prediction directly, and rows without AC coefficients, which is
 * most of them, are handled separately.
 */
inline void idct4x4Add(uint8_t* dst, int stride, const int32_t* block) {
  int32_t tmp[16];
  for (int j = 0; j < 16; j += 4) {
    int32_t d0 = block[j], d1 = block[j + 1];
    int32_t d2 = block[j + 2], d3 = block[j + 3];
    if ((d1 | d2 | d3) == 0) {
      tmp[j] = tmp[j + 1] = tmp[j + 2] = tmp[j + 3] = d0;
      continue;
    }
    int32_t e0 = d0 + d2, e1 = d0 - d2;
    int32_t e2 = (d1 >> 1) - d3, e3 = d1 + (d3 >> 1);
    tmp[j] = e0 + e3;
    tmp[j + 1] = e1 + e2;
    tmp[j + 2] = e1 - e2;
    tmp[j + 3] = e0 - e3;
  }
  uint8_t* row1 = dst + stride;
  uint8_t* row2 = row1 + stride;
  uint8_t* row3 = row2 + stride;
  for (int i = 0; i < 4; i++) {
    int32_t d0 = tmp[i] + 32, d1 = tmp[i + 4];
    int32_t d2 = tmp[i + 8], d3 = tmp[i + 12];
    int32_t e0 = d0 + d2, e1 = d0 - d2;
    int32_t e2 = (d1 >> 1) - d3, e3 = d1 + (d3 >> 1);
    dst[i] = clip255(dst[i] + ((e0 + e3) >> 6));
    row1[i] = clip255(row1[i] + ((e1 + e2) >> 6));
    row2[i] = clip255(row2[i] + ((e1 - e2) >> 6));
    row3[i] = clip255(row3[i] + ((e0 - e3) >> 6));
  }
}

/// a + b for each of the 4 bytes, limited to 255.
inline uint32_t addBytesSaturated(uint32_t a, uint32_t b) {
  const uint32_t kMsb = 0x80808080u;
  uint32_t sum = ((a & ~kMsb) + (b & ~kMsb)) ^ ((a ^ b) & kMsb);
  uint32_t carry = ((a & b) | ((a | b) & ~sum)) & kMsb;
  return sum | ((carry >> 7) * 255u);
}

/**
 * Shortcut for a block of which only the DC coefficient is (possibly)
 * non-zero: same result as idct4x4() + addResidual4x4(), where every residual
 * sample becomes (dc + 32) >> 6. `dst` and `stride` must be aligned to 4, as
 * all blocks of a Frame are.
 */
inline void addDcResidual4x4(uint8_t* dst, int stride, int32_t dc) {
  int32_t r = (dc + 32) >> 6;
  if (r == 0) return;
  // a - b = ~(~a + b), so inverting the pixels covers a negative residual
  const uint32_t invert = r < 0 ? ~(uint32_t)0 : 0;
  if (r < 0) r = -r;
  const uint32_t add = (r > 255 ? 255u : (uint32_t)r) * 0x01010101u;
  // Not memcpy(): GCC doesn't inline it for the ESP32
  typedef uint32_t __attribute__((may_alias)) Word;
  for (int y = 0; y < 4; y++, dst += stride) {
    Word* pixels = reinterpret_cast<Word*>(dst);
    *pixels = addBytesSaturated(*pixels ^ invert, add) ^ invert;
  }
}

}  // namespace tinyh264
