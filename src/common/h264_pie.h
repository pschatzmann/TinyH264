#pragma once
#include <stdint.h>

/*
 * Declarations of the SIMD ("PIE") kernels for the ESP32-S3 (h264_pie.S) and
 * ESP32-P4 (h264_pie_p4.S), some of them derived from ELV1 (see there for the
 * license). They don't exist on other chips. Used by h264_motion_pie.h and
 * h264_deblock_pie.h.
 */

extern "C" {
/// Filter constants: {1, -5, 20, rounding 16, sign flipper 0x80}, 16 bytes each.
extern const int8_t h264_pie_const[80];
/// Same layout, sign flipper 0: makes the fetch kernels keep unsigned pixels.
extern const int8_t h264_pie_const_unsigned[80];
/// Constants of the center position ("j") kernels.
extern const int16_t h264_pie_const_j[24];

/*
 * All strides are in bytes. The "intermediate buffer" is 16-byte aligned with
 * a row stride of 32 bytes. dst must be aligned to the block width (16 or 8).
 */

// Unaligned source -> intermediate buffer. Reads whole 16-byte groups, i.e.
// up to 31 bytes beyond the requested pixels.
void h264_pie_fetch32(void* dst, const void* src, int srcStride, int h, const void* k);
void h264_pie_fetch16(void* dst, const void* src, int srcStride, int h, const void* k);
// Unaligned source -> aligned destination.
void h264_pie_copy16(void* dst, const void* src, int srcStride, int dstStride, int h);
void h264_pie_copy8(void* dst, const void* src, int srcStride, int dstStride, int h);
// Horizontal luma filter for quarter positions 1/2/3, intermediate -> intermediate.
void h264_pie_h1(void* dst, const void* src, int h, const void* k);
void h264_pie_h2(void* dst, const void* src, int h, const void* k);
void h264_pie_h3(void* dst, const void* src, int h, const void* k);
// Intermediate -> unsigned pixels.
void h264_pie_out16(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_out8(void* dst, const void* src, int dstStride, int h, const void* k);
// Vertical luma filter for quarter positions 1/2/3, intermediate -> unsigned pixels.
void h264_pie_v1_16(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_v2_16(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_v3_16(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_v1_8(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_v2_8(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_v3_8(void* dst, const void* src, int dstStride, int h, const void* k);
// dst = rounded average of dst and src; src has a stride of 16 bytes.
void h264_pie_avg16(void* dst, const void* src, int dstStride, int h, const void* k);
void h264_pie_avg8(void* dst, const void* src, int dstStride, int h, const void* k);
// Center position "j": horizontal sums, then the vertical pass (8 columns per call).
void h264_pie_jh8(void* tmp, const void* src, int rows, const void* k);
void h264_pie_jh16(void* tmp, const void* src, int rows, const void* k);
void h264_pie_jv8(void* dst, const void* tmp, int dstStride, int h, const void* k);
// Bilinear chroma; weights = {A, B, C, D, 32, -128}.
void h264_pie_chroma8(void* dst, const void* src, int dstStride, int h, const int8_t* weights);
// Sum of absolute differences, 16 pixels wide; block is aligned, stride 16.
int h264_pie_sad16(const void* block, const void* ref, int refStride, int h, const void* k);
// Copies blocks of 64 bytes, dst and src aligned. Forward, so dst < src may overlap.
void h264_pie_copy_blocks64(void* dst, const void* src, int blocks);

/// Parameters and constants of the deblocking kernels, 16 bytes each.
struct alignas(16) PieDeblockParams {
  uint32_t alpha[4], beta[4];  ///< thresholds, at most 127
  uint32_t tc0[4];             ///< per sample; -1: don't filter it
  uint32_t strongLimit[4];     ///< (alpha >> 2) + 2
  uint32_t constants[7][4] = {
      {0x80808080, 0x80808080, 0x80808080, 0x80808080},
      {0x04040404, 0x04040404, 0x04040404, 0x04040404},
      {0xFCFCFCFC, 0xFCFCFCFC, 0xFCFCFCFC, 0xFCFCFCFC},
      {0x01010101, 0x01010101, 0x01010101, 0x01010101},
      {0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF},
      {0x02020202, 0x02020202, 0x02020202, 0x02020202},
      {0x03030303, 0x03030303, 0x03030303, 0x03030303}};
  uint32_t scratch[14][4];
};
// Filter 16 samples along an edge. pix: first row after the edge, aligned like
// the stride. Return 0 if nothing was changed.
int h264_pie_deblock_luma(uint8_t* pix, int stride, PieDeblockParams* params);
int h264_pie_deblock_luma_strong(uint8_t* pix, int stride, PieDeblockParams* params);
int h264_pie_deblock_chroma(uint8_t* pix, int stride, PieDeblockParams* params);
int h264_pie_deblock_chroma_strong(uint8_t* pix, int stride, PieDeblockParams* params);
// Transpose 8 rows of 8 pixels at a and 8 at b (aligned to 4) to 8 rows of 16
// pixels, and back.
void h264_pie_gather8x16(uint8_t* dst, const uint8_t* a, const uint8_t* b, int stride);
void h264_pie_scatter8x16(const uint8_t* src, uint8_t* a, uint8_t* b, int stride);
}

namespace tinyh264 {

/**
 * Exists while kernels are called: on the ESP32-P4 the rounding mode of the
 * SIMD instructions is a setting of the task, which other SIMD code may have
 * changed. The kernels need the default, "round down"; the previous setting is
 * restored at the end. The ESP32-S3 has no such setting.
 */
class PieRounding {
 public:
#if defined(CONFIG_IDF_TARGET_ESP32P4)
  inline __attribute__((always_inline)) PieRounding() {
    register uint32_t cfg asm("a5");
    asm volatile("esp.movx.r.cfg %0" : "=r"(cfg));
    saved_ = cfg;
    if (saved_ & kModeMask) write(saved_ & ~kModeMask);
  }
  inline __attribute__((always_inline)) ~PieRounding() {
    if (saved_ & kModeMask) write(saved_);
  }

 private:
  static constexpr uint32_t kModeMask = 0x70;
  static inline __attribute__((always_inline)) void write(uint32_t value) {
    register uint32_t cfg asm("a5") = value;
    asm volatile("esp.movx.w.cfg %0" : : "r"(cfg));
  }
  uint32_t saved_;
#else
  PieRounding() {}
#endif
  PieRounding(const PieRounding&) = delete;
  PieRounding& operator=(const PieRounding&) = delete;
};

}  // namespace tinyh264
