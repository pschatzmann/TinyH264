/*
 * ESP32-S3 and ESP32-P4: checks the SIMD kernels of src/common/h264_pie*.S on
 * the real chip (they can't run on a desktop) and prints PASS or FAIL:
 *  - MotionCompensationS3 or MotionCompensationP4, and also the ones for other
 *    chips, against the literal per-sample formulas of the H.264 spec, like
 *    test/native/test_motion_comp.cpp
 *  - the deblocking filters of EdgeFilterPie against EdgeFilterCpp
 *  - MotionEstimationS3 or MotionEstimationP4, and also the ones for other
 *    chips, against the plain formula, like test/native/test_motion_estimation.cpp
 *
 * Any board will run this sketch, but only these two have SIMD kernels.
 */
#include <TinyH264Decoder.h>
#include <TinyH264Encoder.h>

using namespace tinyh264;

static uint32_t rngState = 1;
static uint32_t rng() {
  rngState = rngState * 1664525u + 1013904223u;
  return rngState >> 8;
}

static const int kW = 64, kH = 48;
static int failures = 0;

static void check(MotionCompensation& mc, const Frame& ref, Frame& dst, int px, int py, int w, int h,
                  int mvX, int mvY) {
  // Everything around the block has to stay untouched.
  memset(dst.y(), 77, (size_t)kW * kH);
  memset(dst.u(), 77, (size_t)kW * kH / 4);
  mc.luma(dst.yRow(py) + px, dst.strideY, ref, px, py, w, h, mvX, mvY);
  int cw = w / 2, ch = h / 2, cx = px / 2, cy = py / 2;
  mc.chroma(dst.uRow(cy) + cx, dst.strideC, ref.u(), ref.strideC,
                   kW / 2, kH / 2, cx, cy, cw, ch, mvX, mvY);

  int bad = 0;
  for (int y = 0; y < kH; y++) {
    for (int x = 0; x < kW; x++) {
      int want = 77;
      if (x >= px && x < px + w && y >= py && y < py + h) {
        want = interpLumaSample(ref.y(), ref.strideY, kW, kH, x + (mvX >> 2),
                                y + (mvY >> 2), mvX & 3, mvY & 3);
      }
      if (dst.yRow(y)[x] != want) bad++;
    }
  }
  int badC = 0;
  int fx = mvX & 7, fy = mvY & 7;
  for (int y = 0; y < kH / 2; y++) {
    for (int x = 0; x < kW / 2; x++) {
      int want = 77;
      if (x >= cx && x < cx + cw && y >= cy && y < cy + ch) {
        int X = x + (mvX >> 3), Y = y + (mvY >> 3);
        auto at = [&](int i, int j) {
          return clampedSample(ref.u(), ref.strideC, kW / 2, kH / 2, i, j);
        };
        want = ((8 - fx) * (8 - fy) * at(X, Y) + fx * (8 - fy) * at(X + 1, Y) +
                (8 - fx) * fy * at(X, Y + 1) + fx * fy * at(X + 1, Y + 1) +
                32) >> 6;
      }
      if (dst.uRow(y)[x] != want) badC++;
    }
  }
  if ((bad || badC) && failures++ < 10) {
    Serial.printf("FAIL %dx%d at (%d,%d) mv (%d,%d): %d luma, %d chroma samples\n", w,
           h, px, py, mvX, mvY, bad, badC);
  }
}

bool runTests(MotionCompensation& mc) {
  failures = 0;
  AllocatorMemoryResource<StdAllocator<uint8_t>> mem;
  Frame ref(mem), dst(mem);
  ref.setMaxDimension(kW, kH);
  dst.setMaxDimension(kW, kH);
  if (!ref.setSize(kW, kH) || !dst.setSize(kW, kH)) return false;

  static const int sizes[7][2] = {{16, 16}, {16, 8}, {8, 16}, {8, 8},
                                  {8, 4},   {4, 8},  {4, 4}};
  int cases = 0;
  for (int content = 0; content < 2; content++) {
    for (int i = 0; i < kW * kH; i++)
      ref.y()[i] = content ? (rng() & 1 ? 255 : 0) : rng();
    for (int i = 0; i < kW * kH / 4; i++)
      ref.u()[i] = content ? (rng() & 1 ? 255 : 0) : rng();
    for (auto& s : sizes) {
      for (int frac = 0; frac < 64; frac++) {
        for (int k = 0; k < 12; k++) {
          int px = rng() % ((kW - s[0]) / s[0] + 1) * s[0];
          int py = rng() % ((kH - s[1]) / s[1] + 1) * s[1];
          // Wide range: from fully inside to completely off the picture.
          int range = k < 6 ? 8 : 100;
          int mvX = ((int)(rng() % (2 * range)) - range) * 8 + (frac & 7);
          int mvY = ((int)(rng() % (2 * range)) - range) * 8 + (frac >> 3);
          check(mc, ref, dst, px, py, s[0], s[1], mvX, mvY);
          cases++;
        }
      }
    }
  }
  Serial.printf("%s: %d cases, %d failures\n", failures ? "FAIL" : "PASS", cases,
         failures);
  return failures == 0;
}

#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
// Filters the same random edges with both implementations.
void testDeblocking() {
  static uint8_t start[32 * 32] __attribute__((aligned(16)));
  static uint8_t simd[32 * 32] __attribute__((aligned(16)));
  static uint8_t expected[32 * 32] __attribute__((aligned(16)));
  int cases = 0, bad = 0, changed = 0;
  for (int i = 0; i < 40000; i++) {
    // Smooth content with different contrast, so that all branches are taken
    int range = 1 + rng() % (i % 8 == 0 ? 256 : 12);
    int base = rng() % (257 - range);
    int step = rng() % 60;
    for (int k = 0; k < 32 * 32; k++) {
      int v = base + rng() % range + ((k & 16) ? step : 0) + ((k & 512) ? step : 0);
      start[k] = v > 255 ? 255 : v;
    }
    memcpy(simd, start, sizeof(start));
    memcpy(expected, start, sizeof(start));
    uint8_t bS[4];
    bool strong = rng() % 4 == 0;
    for (int g = 0; g < 4; g++) bS[g] = strong ? 4 : rng() % 4;
    DeblockThresholds t(rng() % 52, (int)(rng() % 13) - 6, (int)(rng() % 13) - 6);
    bool vertical = i & 1, luma = i & 2;
    EdgeFilterPie simdFilter;
    EdgeFilterCpp cpp;
    if (luma) {  // the edge in the middle of the 32x32 pixels
      int at = vertical ? 8 * 32 + 16 : 16 * 32;
      simdFilter.luma(simd + at, 32, vertical, bS, t);
      cpp.luma(expected + at, 32, vertical, bS, t);
    } else {  // two 8x8 blocks
      int u = vertical ? 4 * 32 + 16 : 16 * 32 + 8, v = u + (vertical ? 512 : 8);
      simdFilter.chroma(simd + u, simd + v, 32, vertical, bS, t);
      cpp.chroma(expected + u, expected + v, 32, vertical, bS, t);
    }
    cases++;
    changed += memcmp(expected, start, sizeof(start)) != 0;
    if (memcmp(simd, expected, sizeof(start)) != 0 && bad++ < 10) {
      Serial.printf("FAIL %s %s bS %d %d %d %d alpha %d beta %d\n",
                    luma ? "luma" : "chroma", vertical ? "vertical" : "horizontal",
                    bS[0], bS[1], bS[2], bS[3], t.alpha, t.beta);
    }
  }
  Serial.printf("%s: %d cases (%d changed pixels), %d failures\n",
                bad ? "FAIL" : "PASS", cases, changed, bad);
}
#endif

/// Compares a MotionEstimation class with the plain formula.
static void testMotionEstimation(MotionEstimation& me) {
  alignas(16) static uint8_t block[256];
  alignas(16) static uint8_t ref[17 * 48];
  int cases = 0, bad = 0;
  auto check = [&](const char* name, int got, int want, int limit) {
    cases++;
    bool ok = want < limit ? got == want : got >= limit;
    if (!ok && bad++ < 10) {
      Serial.printf("FAIL %s got %d, want %d, limit %d\n", name, got, want, limit);
    }
  };
  for (int i = 0; i < 200; i++) {
    for (uint8_t& p : block) p = i == 0 ? 255 : (i & 1) ? rng() : (rng() & 1) * 255;
    for (uint8_t& p : ref) p = i == 0 ? 0 : (i & 2) ? rng() : (rng() & 1) * 255;
    for (int stride = 32; stride <= 48; stride += 16) {
      for (int offset = 0; offset < 16; offset++) {
        int want = 0;
        for (int k = 0; k < 256; k++) {
          want += abs(block[k] - ref[offset + k / 16 * stride + k % 16]);
        }
        check("16x16", me.sad16x16(block, ref + offset, stride, 0x7FFFFFFF), want,
              0x7FFFFFFF);
        check("16x16", me.sad16x16(block, ref + offset, stride, want), want, want);
      }
    }
    for (int b = 0; b < 256; b += 16) {
      int want = 0;
      for (int k = b; k < b + 16; k++) want += abs(block[k] - ref[k]);
      check("4x4", me.sad4x4(block + b, ref + b, 0x7FFFFFFF), want, 0x7FFFFFFF);
      check("4x4", me.sad4x4(block + b, ref + b, want), want, want);
    }
  }
  Serial.printf("%s: %d cases, %d failures\n", bad ? "FAIL" : "PASS", cases, bad);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
}

void loop() {
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
  Serial.println("Testing the SIMD motion compensation");
  DefaultMotionCompensation simd;
  runTests(simd);
#endif
#if defined(CONFIG_IDF_TARGET_ESP32P4)
  // As if other SIMD code of this task had changed the rounding mode
  uint32_t cfg;
  asm volatile("esp.movx.r.cfg %0" : "=r"(cfg));
  asm volatile("esp.movx.w.cfg %0" : : "r"(cfg | 0x40));
  Serial.println("Testing with another rounding mode");
  runTests(simd);
  testDeblocking();
  asm volatile("esp.movx.w.cfg %0" : : "r"(cfg));
#endif
  Serial.println("Testing MotionCompensationCpp");
  MotionCompensationCpp portable;
  runTests(portable);
  Serial.println("Testing MotionCompensationWord");
  MotionCompensationWord word;
  runTests(word);
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
  Serial.println("Testing EdgeFilterPie");
  testDeblocking();
#endif
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
  Serial.println("Testing the SIMD motion estimation");
  DefaultMotionEstimation estimation;
  testMotionEstimation(estimation);
#endif
  Serial.println("Testing MotionEstimationCpp");
  MotionEstimationCpp portableEstimation;
  testMotionEstimation(portableEstimation);
  Serial.println("Testing MotionEstimationWord");
  MotionEstimationWord wordEstimation;
  testMotionEstimation(wordEstimation);
  Serial.println("DONE");
  delay(5000);
}
