/*
 * Desktop-only test: checks the implementations of MotionEstimation
 * (MotionEstimationCpp and MotionEstimationWord) against the plain formula, for
 * all alignments of the reference, with noise, hard black/white content and
 * similar blocks, and with and without a limit. The SIMD class is checked the
 * same way in examples/SimdUnitTests. Also checks that exhaustiveSearch(),
 * which rules out most candidates, finds the same vector as comparing all of
 * them, and that TinyH264Encoder uses the implementation it is given.
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "../../src/TinyH264Encoder.h"

using namespace tinyh264;

static uint32_t rngState = 1;
static uint32_t rng() {
  rngState = rngState * 1664525u + 1013904223u;
  return rngState >> 8;
}

static int failures = 0;

static int plainSad(const uint8_t* a, int strideA, const uint8_t* b, int strideB,
                    int size) {
  int sad = 0;
  for (int y = 0; y < size; y++) {
    for (int x = 0; x < size; x++) sad += abs(a[y * strideA + x] - b[y * strideB + x]);
  }
  return sad;
}

static void fill(uint8_t* data, int size, int kind) {
  for (int i = 0; i < size; i++) {
    data[i] = (uint8_t)(kind == 0   ? rng()
                        : kind == 1 ? ((rng() & 1) ? 255 : 0)
                        : kind == 2 ? 126 + (rng() & 3)
                                    : 255);
  }
}

static void checkSad(MotionEstimation& me, const char* name) {
  alignas(16) uint8_t block[256];
  alignas(16) uint8_t ref[17 * 48];
  int cases = 0;
  auto check = [&](int got, int want, int limit) {
    cases++;
    bool ok = want < limit ? got == want : got >= limit;
    if (!ok && failures++ < 10) {
      printf("FAIL: %s got %d, want %d, limit %d\n", name, got, want, limit);
    }
  };
  for (int i = 0; i < 400; i++) {
    fill(block, sizeof(block), i % 4);
    fill(ref, sizeof(ref), i / 4 % 4);
    if (i == 0) memset(ref, 0, sizeof(ref));
    if (i == 0) memset(block, 255, sizeof(block));  // the largest possible SAD
    for (int stride : {32, 48, 33}) {
      if (stride == 33 && i % 8 != 0) continue;
      for (int offset = 0; offset < 16; offset++) {
        int want = plainSad(block, 16, ref + offset, stride, 16);
        for (int limit : {0x7FFFFFFF, want + 1, want, want / 2}) {
          check(me.sad16x16(block, ref + offset, stride, limit), want, limit);
        }
      }
    }
    for (int k = 0; k < 16; k++) {
      int want = plainSad(block + k * 16, 4, ref + k * 16, 4, 4);
      for (int limit : {0x7FFFFFFF, want + 1, want, want / 2}) {
        check(me.sad4x4(block + k * 16, ref + k * 16, limit), want, limit);
      }
    }
  }
  printf("%s: %d cases\n", name, cases);
}

/// Compares exhaustiveSearch() with trying all candidates one after the other.
static void checkSearch(int range, int kind) {
  const int w = 80, h = 64;
  AllocatorMemoryResource<StdAllocator<uint8_t>> memory;
  Frame ref(memory), rec(memory);
  MbInfoTable info(memory);
  ref.setSize(w, h);
  rec.setSize(w, h);
  info.reset(w / 16, h / 16);
  for (int y = 0; y < h; y++) fill(ref.yRow(y), w, kind);
  if (kind == 3) {  // a gradient: many similar candidates
    for (int y = 0; y < h; y++) {
      for (int x = 0; x < w; x++) ref.yRow(y)[x] = (uint8_t)(x * 2 + y);
    }
  }
  // The source is the reference moved by a few pixels, plus some noise
  int moveX = (int)(rng() % 13) - 6, moveY = (int)(rng() % 13) - 6;
  std::vector<uint8_t> srcY(w * h), srcC(w * h / 4, 128);
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++) {
      int value = clampedSample(ref.y(), ref.strideY, w, h, x + moveX, y + moveY) +
                  (int)(rng() % 9) - 4;
      srcY[y * w + x] = (uint8_t)(value < 0 ? 0 : value > 255 ? 255 : value);
    }
  }

  MbEncodeContext ctx{};
  ctx.motionComp = &defaultMotionCompensation();
  ctx.motionEst = &defaultMotionEstimation();
  ctx.frame = &rec;
  ctx.mbInfo = &info;
  ctx.srcY = srcY.data();
  ctx.srcStrideY = w;
  ctx.srcU = ctx.srcV = srcC.data();
  ctx.srcStrideC = w / 2;
  for (int mbY = 0; mbY < h / 16; mbY++) {
    for (int mbX = 0; mbX < w / 16; mbX++) {
      ctx.beginMb(mbX, mbY);
      auto sad = [&](int dx, int dy) {
        int sum = 0;
        for (int y = 0; y < 16; y++) {
          for (int x = 0; x < 16; x++) {
            sum += abs(ctx.blockY[y * 16 + x] -
                       clampedSample(ref.y(), ref.strideY, w, h, mbX * 16 + x + dx,
                                     mbY * 16 + y + dy));
          }
        }
        return sum;
      };
      int bestX = 0, bestY = 0, bestSad = sad(0, 0), bestCost = bestSad;
      for (int dy = -range; dy <= range; dy++) {
        for (int dx = -range; dx <= range; dx++) {
          int s = sad(dx, dy), cost = s + abs(dx) + abs(dy);
          if (cost < bestCost) {
            bestX = dx, bestY = dy, bestSad = s, bestCost = cost;
          }
        }
      }
      int16_t mv[2];
      int got = motionSearch(ctx, ref, mv, range, MotionSearchAlgorithm::Exhaustive);
      if ((got != bestSad || mv[0] != bestX * 4 || mv[1] != bestY * 4) &&
          failures++ < 10) {
        printf("FAIL: range %d kind %d mb %d,%d: got %d,%d SAD %d, want %d,%d SAD %d\n",
               range, kind, mbX, mbY, mv[0] / 4, mv[1] / 4, got, bestX, bestY, bestSad);
      }
    }
  }
}

/// Counts its calls, to see that the encoder uses it.
class CountingMotionEstimation final : public MotionEstimation {
 public:
  static int calls;
  int sad16x16(const uint8_t* block, const uint8_t* ref, int refStride,
               int limit) override {
    calls++;
    return portable_.sad16x16(block, ref, refStride, limit);
  }
  int sad4x4(const uint8_t* a, const uint8_t* b, int limit) override {
    calls++;
    return portable_.sad4x4(a, b, limit);
  }

 private:
  MotionEstimationCpp portable_;
};
int CountingMotionEstimation::calls = 0;

template <class Encoder>
static std::vector<uint8_t> encode() {
  const int w = 96, h = 80;
  Encoder encoder;
  encoder.setMaxDimension(w, h);
  encoder.setSize(w, h);
  encoder.setQp(26);
  rngState = 7;
  std::vector<uint8_t> image(w * h * 3 / 2), out(200000), stream;
  for (int i = 0; i < 3; i++) {
    for (int y = 0; y < h; y++) {
      for (int x = 0; x < w; x++) {
        image[y * w + x] = (uint8_t)((x + i * 3) * (y + i) / 9 + rng() % 5);
      }
    }
    memset(&image[w * h], 128, w * h / 2);
    size_t size = encoder.encodeFrame(image.data(), &image[w * h],
                                      &image[w * h * 5 / 4], out.data(), out.size());
    if (size == 0) {
      printf("FAIL: encodeFrame\n");
      failures++;
    }
    stream.insert(stream.end(), out.begin(), out.begin() + size);
  }
  return stream;
}

int main() {
  MotionEstimationCpp portable;
  MotionEstimationWord word;
  checkSad(portable, "MotionEstimationCpp");
  checkSad(word, "MotionEstimationWord");

  for (int range : {1, 4, 8, 11, 16, 18}) {
    for (int kind = 0; kind < 4; kind++) checkSearch(range, kind);
  }

  using Heap = StdAllocator<uint8_t>;
  auto a = encode<TinyH264Encoder<Heap, DefaultMotionCompensation, CountingMotionEstimation>>();
  auto b = encode<TinyH264Encoder<Heap, DefaultMotionCompensation, MotionEstimationWord>>();
  if (CountingMotionEstimation::calls == 0) {
    printf("FAIL: the encoder doesn't use the class it is given\n");
    failures++;
  }
  if (a != b) {
    printf("FAIL: the stream depends on the implementation\n");
    failures++;
  }

  printf(failures ? "%d FAILURES\n" : "ALL PASSED\n", failures);
  return failures ? 1 : 0;
}
