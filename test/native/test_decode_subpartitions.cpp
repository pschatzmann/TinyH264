/*
 * Desktop-only test: decodes a QCIF stream (1 I + 5 P, 3 reference frames,
 * 2 slices per picture) encoded with x264's partitions=all, i.e. with P_8x8
 * macroblocks split into 8x4/4x8/4x4 sub-partitions, and compares it
 * pixel-for-pixel against ffmpeg's decode. x264 doesn't produce those by
 * default, so no other asset covers them. Regression test for (1) a stack
 * overflow with more than 4 partitions per macroblock and (2) MV prediction
 * using a not yet decoded partition of the same macroblock as neighbor C.
 *
 * As the stream has 2 slices per picture it is also used to check that losing
 * any one of them doesn't crash and that a lost first slice is concealed.
 */
#include <cstdio>
#include <vector>
#include "../../src/TinyH264Decoder.h"

using namespace tinyh264;

static std::vector<uint8_t> readFile(const char* path) {
  std::vector<uint8_t> buf;
  FILE* f = fopen(path, "rb");
  if (!f) return buf;
  uint8_t chunk[4096];
  size_t n;
  while ((n = fread(chunk, 1, sizeof(chunk), f)) > 0)
    buf.insert(buf.end(), chunk, chunk + n);
  fclose(f);
  return buf;
}

static std::vector<uint8_t> reference;
static size_t offset = 0;
static int frames = 0, mismatches = 0;

static void comparePlane(const uint8_t* p, int stride, int w, int h) {
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++, offset++) {
      if (offset >= reference.size() || p[y * stride + x] != reference[offset])
        mismatches++;
    }
  }
}

static void onFrame(TinyH264Decoder<>& d, void*) {
  frames++;
  comparePlane(d.y(), d.strideY(), d.width(), d.height());
  comparePlane(d.u(), d.strideUV(), d.width() / 2, d.height() / 2);
  comparePlane(d.v(), d.strideUV(), d.width() / 2, d.height() / 2);
}

int main() {
  std::vector<uint8_t> stream = readFile("assets/subpart.264");
  reference = readFile("assets/subpart_ref.yuv");
  TinyH264Decoder<> decoder;
  decoder.setCallback(onFrame);
  decoder.write(stream.data(), stream.size());
  bool ok = !stream.empty() && !decoder.hasError() && frames == 6 &&
            offset == reference.size() && mismatches == 0;
  printf("%s: %d frames, %d mismatching samples\n", ok ? "PASS" : "FAIL",
         frames, mismatches);

  // Start codes of the slice NAL units (types 1 and 5)
  std::vector<size_t> nals;
  for (size_t i = 0; i + 3 < stream.size(); i++) {
    if (stream[i] == 0 && stream[i + 1] == 0 && stream[i + 2] == 1)
      nals.push_back(i);
  }
  nals.push_back(stream.size());
  int slices = 0;
  for (size_t k = 0; k + 1 < nals.size(); k++) {
    int type = stream[nals[k] + 3] & 31;
    if (type != 1 && type != 5) continue;
    std::vector<uint8_t> damaged(stream.begin(), stream.begin() + nals[k]);
    damaged.insert(damaged.end(), stream.begin() + nals[k + 1], stream.end());
    TinyH264Decoder<> d;
    frames = 0;
    d.setCallback([](TinyH264Decoder<>&, void*) { frames++; });
    d.write(damaged.data(), damaged.size());
    slices++;
    // Without its first slice, a picture is still completed by the second one
    // (concealed). Without the second one it isn't, and the decoder may then
    // stop because later pictures ask for more references than there are.
    if (slices % 2 == 1 && frames != 6) {
      printf("FAIL: %d pictures after losing slice %d\n", frames, slices);
      ok = false;
    }
  }
  if (slices != 12) ok = false;
  return ok ? 0 : 1;
}
