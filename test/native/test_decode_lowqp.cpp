/*
 * Desktop-only test: decodes a 96x80 stream (1 I + 5 P) encoded by x264 with
 * QP 9 and compares it pixel-for-pixel against ffmpeg's decode. Regression
 * test for the order of the two inverse transform passes (rows first), which
 * makes no difference from QP 12 on - and all other assets are above that.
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
  std::vector<uint8_t> stream = readFile("assets/lowqp.264");
  reference = readFile("assets/lowqp_ref.yuv");
  TinyH264Decoder<> decoder;
  decoder.setCallback(onFrame);
  decoder.write(stream.data(), stream.size());
  bool ok = !stream.empty() && !decoder.hasError() && frames == 6 &&
            offset == reference.size() && mismatches == 0;
  printf("%s: %d frames, %d mismatching samples\n", ok ? "PASS" : "FAIL",
         frames, mismatches);
  return ok ? 0 : 1;
}
