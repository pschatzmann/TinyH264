/*
 * Desktop-only test: checks the block-based motion compensation
 * (MotionCompensationCpp and MotionCompensationWord) against the literal per-sample
 * formulas of clause 8.4.2.2 (interpLumaSample()/clampedSample()), for every
 * fractional position, every partition size, and positions inside, across
 * and far outside the picture edges. Noise and hard black/white content is
 * used so that rounding and clipping both get exercised. The same check runs
 * against the SIMD classes in examples/SimdUnitTests. Also checks that
 * TinyH264Decoder/TinyH264Encoder use the implementation they are given.
 */
#include <cstdio>
#include <cstring>
#include <vector>
#include "../../src/TinyH264Decoder.h"
#include "../../src/TinyH264Encoder.h"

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
    printf("FAIL %dx%d at (%d,%d) mv (%d,%d): %d luma, %d chroma samples\n", w,
           h, px, py, mvX, mvY, bad, badC);
  }
}

static bool runTests(MotionCompensation& mc) {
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
  printf("%s: %d cases, %d failures\n", failures ? "FAIL" : "PASS", cases,
         failures);
  return failures == 0;
}

/// A user-defined implementation, to check that the selected one gets used.
static int customCalls = 0;
class CustomMotionCompensation : public MotionCompensation {
 public:
  void luma(uint8_t* dst, int dstStride, const Frame& ref, int originX,
            int originY, int blockW, int blockH, int mvX, int mvY) override {
    customCalls++;
    portable_.luma(dst, dstStride, ref, originX, originY, blockW, blockH, mvX,
                   mvY);
  }
  void chroma(uint8_t* dst, int dstStride, const uint8_t* refPlane,
              int refStride, int refW, int refH, int originX, int originY,
              int blockW, int blockH, int mvX, int mvY) override {
    customCalls++;
    portable_.chroma(dst, dstStride, refPlane, refStride, refW, refH, originX,
                     originY, blockW, blockH, mvX, mvY);
  }

 private:
  MotionCompensationCpp portable_;
};

/// Encodes and decodes an I- and a P-frame with the given implementation.
template <typename MotionComp>
static int roundTrip() {
  static TinyH264Encoder<StdAllocator<uint8_t>, MotionComp> encoder;
  static TinyH264Decoder<StdAllocator<uint8_t>, MotionComp> decoder;
  encoder.setSize(kW, kH);
  encoder.setQp(28);
  std::vector<uint8_t> y(kW * kH), c(kW * kH / 4, 128), out(20000);
  int before = customCalls, pictures = 0;
  for (int f = 0; f < 2; f++) {
    for (int i = 0; i < kW * kH; i++)
      y[i] = (uint8_t)((i % kW + 3 * f) * 3 + i / kW);
    size_t n = encoder.encodeFrame(y.data(), c.data(), c.data(), out.data(),
                                   out.size());
    int encoderCalls = customCalls - before;
    decoder.setCallback([](auto&, void* p) { ++*(int*)p; }, &pictures);
    decoder.write(out.data(), n);
    if (f == 1 && customCalls != before &&
        (encoderCalls == 0 || customCalls - before == encoderCalls))
      return -1;  // only one of the two used it
  }
  return pictures == 2 ? customCalls - before : -1;
}

int main() {
  MotionCompensationCpp portable;
  MotionCompensationWord word;
  bool ok = runTests(portable);
  ok = runTests(word) && ok;
  int custom = roundTrip<CustomMotionCompensation>();
  int standard = roundTrip<DefaultMotionCompensation>();
  if (custom <= 0 || standard != 0) {
    printf("FAIL: selected implementation not used (%d, %d)\n", custom,
           standard);
    ok = false;
  }
  return ok ? 0 : 1;
}
