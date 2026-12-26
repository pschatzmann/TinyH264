#pragma once
#include "common/h264_pie.h"
#include "decoder/h264_deblock_filter.h"

#include <stdint.h>

/*
 * Header-only. EdgeFilterPie: the deblocking filters with the SIMD instructions
 * of the ESP32-S3 and ESP32-P4 (kernels in common/h264_pie*.S), 16 samples at
 * a time. The kernels work on rows, so vertical edges are transposed before
 * and after.
 * Create an EdgeFilterPie on the stack; it holds the parameters of the kernels.
 * Also selects EdgeFilter, the implementation used by h264_deblock.h.
 */

namespace tinyh264 {

#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
typedef uint32_t __attribute__((may_alias)) PieWord;
static constexpr int kPieMaxAlpha = 127;  // the kernels compare signed bytes

/// tC0 as a byte, 0xFF for samples which are not to be filtered.
inline uint32_t pieTc0(int bS, const DeblockThresholds& t) {
  return bS == 0 ? 0xFFu : (uint32_t)t.tc0[bS];
}
inline void pieSetThresholds(PieDeblockParams& p, const DeblockThresholds& t) {
  const uint32_t alpha = t.alpha * 0x01010101u, beta = t.beta * 0x01010101u;
  const uint32_t limit = ((t.alpha >> 2) + 2) * 0x01010101u;
  for (int i = 0; i < 4; i++) {
    p.alpha[i] = alpha;
    p.beta[i] = beta;
    p.strongLimit[i] = limit;
  }
}

/// EdgeFilterPie::luma()
TINYH264_HOT void pieDeblockLuma(PieDeblockParams& p, uint8_t* pix, int stride,
                                 bool vertical, const uint8_t* bS,
                                 const DeblockThresholds& t) {
  if (t.alpha > kPieMaxAlpha) {
    EdgeFilterCpp().luma(pix, stride, vertical, bS, t);
    return;
  }
  const bool strong = bS[0] == 4;  // then all of them are
  pieSetThresholds(p, t);
  if (!strong) {
    for (int g = 0; g < 4; g++) p.tc0[g] = pieTc0(bS[g], t) * 0x01010101u;
  }
  auto filter = strong ? h264_pie_deblock_luma_strong : h264_pie_deblock_luma;
  if (!vertical) {
    filter(pix, stride, &p);
    return;
  }
  alignas(16) uint8_t rows[8 * 16];
  uint8_t* a = pix - 4;
  h264_pie_gather8x16(rows, a, a + 8 * stride, stride);
  if (filter(rows + 4 * 16, 16, &p)) {
    h264_pie_scatter8x16(rows, a, a + 8 * stride, stride);
  }
}

/// EdgeFilterPie::chroma()
TINYH264_HOT void pieDeblockChroma(PieDeblockParams& p, uint8_t* u, uint8_t* v,
                                   int stride, bool vertical,
                                   const uint8_t* bS,
                                   const DeblockThresholds& t) {
  if (t.alpha > kPieMaxAlpha) {
    EdgeFilterCpp().chroma(u, v, stride, vertical, bS, t);
    return;
  }
  const bool strong = bS[0] == 4;
  pieSetThresholds(p, t);
  if (!strong) {
    p.tc0[0] = p.tc0[2] =
        pieTc0(bS[0], t) * 0x0101u | pieTc0(bS[1], t) * 0x01010000u;
    p.tc0[1] = p.tc0[3] =
        pieTc0(bS[2], t) * 0x0101u | pieTc0(bS[3], t) * 0x01010000u;
  }
  auto filter =
      strong ? h264_pie_deblock_chroma_strong : h264_pie_deblock_chroma;
  alignas(16) uint8_t rows[8 * 16];
  if (vertical) {
    h264_pie_gather8x16(rows, u - 4, v - 4, stride);
    if (filter(rows + 4 * 16, 16, &p)) {
      h264_pie_scatter8x16(rows, u - 4, v - 4, stride);
    }
    return;
  }
  // Both planes side by side: 2 rows before and 2 after the edge
  PieWord* r = reinterpret_cast<PieWord*>(rows);
  for (int y = -2; y < 2; y++, r += 4) {
    const PieWord* su = reinterpret_cast<const PieWord*>(u + y * stride);
    const PieWord* sv = reinterpret_cast<const PieWord*>(v + y * stride);
    r[0] = su[0];
    r[1] = su[1];
    r[2] = sv[0];
    r[3] = sv[1];
  }
  if (!filter(rows + 2 * 16, 16, &p)) return;
  r = reinterpret_cast<PieWord*>(rows + 16);  // only p0 and q0 can change
  for (int y = -1; y < 1; y++, r += 4) {
    PieWord* du = reinterpret_cast<PieWord*>(u + y * stride);
    PieWord* dv = reinterpret_cast<PieWord*>(v + y * stride);
    du[0] = r[0];
    du[1] = r[1];
    dv[0] = r[2];
    dv[1] = r[3];
  }
}

/// The SIMD implementation of the edge filters.
struct EdgeFilterPie {
  /// See EdgeFilterCpp. pix and stride must be aligned to 16 bytes for a
  /// horizontal edge, to 4 bytes for a vertical one.
  void luma(uint8_t* pix, int stride, bool vertical, const uint8_t* bS,
            const DeblockThresholds& t) {
    pieDeblockLuma(p, pix, stride, vertical, bS, t);
  }
  /// See EdgeFilterCpp. u, v and stride must be aligned to 4 bytes.
  void chroma(uint8_t* u, uint8_t* v, int stride, bool vertical,
              const uint8_t* bS, const DeblockThresholds& t) {
    pieDeblockChroma(p, u, v, stride, vertical, bS, t);
  }

 private:
  PieDeblockParams p;
  PieRounding rounding_;
};
using EdgeFilter = EdgeFilterPie;
#else
using EdgeFilter = EdgeFilterCpp;
#endif

}  // namespace tinyh264
