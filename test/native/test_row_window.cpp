/*
 * Desktop-only test of decoding through the row window
 * (src/decoder/h264_row_window.h), which is otherwise only used on ESP32
 * chips with the pictures in PSRAM:
 *  - the result must match ffmpeg's decode,
 *  - with any one slice lost, it must match decoding directly in the picture,
 *  - if the work memory can't be allocated, decoding must work without it.
 */
#include <cstdio>
#include <vector>
#include "../../src/TinyH264Decoder.h"

using namespace tinyh264;

typedef std::vector<uint8_t> Bytes;

/// Work memory that runs out after a number of allocations.
class WorkMemoryLimited : public WorkMemory {
 public:
  static int allowed;
  static int granted;
  uint8_t* allocate(size_t bytes) override {
    if (allowed <= 0) return nullptr;
    allowed--;
    granted++;
    return static_cast<uint8_t*>(malloc(bytes));
  }
  void deallocate(uint8_t* p, size_t) noexcept override { free(p); }
  bool usefulFor(const uint8_t*) const override { return true; }
};
int WorkMemoryLimited::allowed = 0;
int WorkMemoryLimited::granted = 0;

static Bytes readFile(const char* path) {
  Bytes buf;
  FILE* f = fopen(path, "rb");
  if (!f) return buf;
  uint8_t chunk[4096];
  size_t n;
  while ((n = fread(chunk, 1, sizeof(chunk), f)) > 0)
    buf.insert(buf.end(), chunk, chunk + n);
  fclose(f);
  return buf;
}

/// All pictures of a stream, as packed YUV 4:2:0.
template <typename WorkMem>
static Bytes decode(const Bytes& stream) {
  typedef TinyH264Decoder<StdAllocator<uint8_t>, DefaultMotionCompensation,
                          WorkMem>
      Decoder;
  static Bytes out;
  out.clear();
  Decoder decoder;
  decoder.setCallback(+[](Decoder& d, void*) {
    for (int y = 0; y < d.height(); y++) {
      const uint8_t* row = d.y() + y * d.strideY();
      out.insert(out.end(), row, row + d.width());
    }
    for (const uint8_t* plane : {d.u(), d.v()}) {
      for (int y = 0; y < d.height() / 2; y++) {
        const uint8_t* row = plane + y * d.strideUV();
        out.insert(out.end(), row, row + d.width() / 2);
      }
    }
  });
  decoder.write(stream.data(), stream.size());
  return out;
}

/// The stream without its `index`-th slice; empty if there are fewer.
static Bytes withoutSlice(const Bytes& stream, int index) {
  std::vector<size_t> nals;
  for (size_t i = 0; i + 3 < stream.size(); i++) {
    if (stream[i] == 0 && stream[i + 1] == 0 && stream[i + 2] == 1)
      nals.push_back(i);
  }
  nals.push_back(stream.size());
  for (size_t i = 0; i + 1 < nals.size(); i++) {
    int type = stream[nals[i] + 3] & 0x1F;
    if ((type == 1 || type == 5) && index-- == 0) {
      Bytes result(stream.begin(), stream.begin() + nals[i]);
      result.insert(result.end(), stream.begin() + nals[i + 1], stream.end());
      return result;
    }
  }
  return Bytes();
}

static int failures = 0;
static void check(bool ok, const char* what, const char* detail) {
  if (!ok) failures++;
  printf("%s: %s (%s)\n", ok ? "PASS" : "FAIL", what, detail);
}

int main() {
  static const char* const assets[][2] = {
      {"assets/qcif_test.264", "assets/all_frames_ref.yuv"},
      {"assets/qcif_nodbf.264", "assets/all_frames_nodbf_ref.yuv"},
      {"assets/multiref.264", "assets/multiref_ref.yuv"},
      {"assets/lowqp.264", "assets/lowqp_ref.yuv"},
      {"assets/subpart.264", "assets/subpart_ref.yuv"},
  };
  for (const auto& asset : assets) {
    Bytes stream = readFile(asset[0]), reference = readFile(asset[1]);
    check(!reference.empty() && decode<WorkMemoryHeap>(stream) == reference,
          "row window matches ffmpeg", asset[0]);
  }

  // 2 slices per picture
  Bytes stream = readFile("assets/subpart.264");
  int lost = 0, different = 0, pictures = 0;
  for (;; lost++) {
    Bytes damaged = withoutSlice(stream, lost);
    if (damaged.empty()) break;
    Bytes direct = decode<WorkMemoryNone>(damaged);
    if (decode<WorkMemoryHeap>(damaged) != direct) {
      different++;
      printf("  slice %d\n", lost);
    }
    if (!direct.empty()) pictures++;
  }
  check(lost == 12 && different == 0 && pictures > 6,
        "same result with a lost slice", "assets/subpart.264");

  Bytes reference = readFile("assets/subpart_ref.yuv");
  bool ok = true;
  int limit = 0;
  for (;; limit++) {
    WorkMemoryLimited::allowed = limit;
    WorkMemoryLimited::granted = 0;
    ok = ok && decode<WorkMemoryLimited>(stream) == reference;
    if (WorkMemoryLimited::allowed > 0) break;  // had enough
  }
  check(ok && limit > 2, "works without enough work memory",
        "assets/subpart.264");

  printf("%s\n", failures == 0 ? "ALL PASS" : "FAILED");
  return failures == 0 ? 0 : 1;
}
