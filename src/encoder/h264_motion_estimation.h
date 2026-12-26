#pragma once
#include "h264_config.h"

#include <stdint.h>
#if defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>
#endif

/*
 * Header-only. The comparison of two pixel blocks, which the encoder does up to
 * hundreds of times per macroblock to find its motion vector, and to choose the
 * intra prediction. This
 * is the counterpart of MotionCompensation (common/h264_motion.h): a class
 * which is selected with a template argument of TinyH264Encoder. All of them
 * give the same result, so the choice only affects the speed:
 *  - MotionEstimationS3, MotionEstimationP4: SIMD of the ESP32-S3 and ESP32-P4
 *    (h264_motion_estimation_pie.h)
 *  - MotionEstimationWord: 4 pixels at a time in 32-bit registers, on the
 *    Cortex-M4, M7 and M33 (e.g. RP2350) with the instruction USADA8
 *  - MotionEstimationCpp: portable, one pixel at a time; the fastest one for
 *    the ESP32 and RP2040
 * DefaultMotionEstimation (h264_motion_estimation_default.h) is the fastest
 * one for the chip.
 */

namespace tinyh264 {

/// Interface of the implementations. To add one, derive a class from this.
class MotionEstimation {
 public:
  /**
   * Sum of absolute differences of two blocks of 16x16 pixels. `block` is
   * aligned to 16 bytes and has no gaps between the lines (stride 16), `ref`
   * can have any alignment. The caller only needs the exact result if it is
   * below `limit`: as soon as the sum reaches it, any value >= limit can be
   * returned.
   */
  virtual int sad16x16(const uint8_t* block, const uint8_t* ref, int refStride,
                       int limit) = 0;

  /**
   * Sum of absolute differences of two blocks of 4x4 pixels, which are both
   * aligned to 16 bytes and have no gaps between the lines (stride 4). Used to
   * choose the Intra_4x4 prediction. The meaning of `limit` is the same.
   */
  virtual int sad4x4(const uint8_t* a, const uint8_t* b, int limit) = 0;

 protected:
  ~MotionEstimation() = default;  // never deleted through this interface
};

/// One pixel at a time.
TINYH264_HOT int sad16x16Cpp(const uint8_t* block, const uint8_t* ref,
                             int refStride, int limit) {
  int sad = 0;
  for (int y = 0; y < 16 && sad < limit; y++, block += 16, ref += refStride) {
    for (int x = 0; x < 16; x++) {
      int d = (int)block[x] - ref[x];
      sad += d < 0 ? -d : d;
    }
  }
  return sad;
}

/// One pixel at a time.
inline int sad4x4Cpp(const uint8_t* a, const uint8_t* b, int limit) {
  int sad = 0;
  for (int y = 0; y < 4 && sad < limit; y++, a += 4, b += 4) {
    for (int x = 0; x < 4; x++) {
      int d = (int)a[x] - b[x];
      sad += d < 0 ? -d : d;
    }
  }
  return sad;
}

/// The portable C++ implementation, available on every target.
class MotionEstimationCpp final : public MotionEstimation {
 public:
  int sad16x16(const uint8_t* block, const uint8_t* ref, int refStride,
               int limit) override {
    return sad16x16Cpp(block, ref, refStride, limit);
  }
  int sad4x4(const uint8_t* a, const uint8_t* b, int limit) override {
    return sad4x4Cpp(a, b, limit);
  }
};

#if defined(__ARM_FEATURE_DSP)

/// 4 pixels at a time with the USADA8 instruction (Cortex-M4, M7, M33).
TINYH264_HOT int sad16x16Word(const uint8_t* block, const uint8_t* ref,
                              int refStride, int limit) {
  typedef uint32_t __attribute__((may_alias)) Word;
  // These CPUs can load unaligned words
  struct __attribute__((packed, may_alias)) UnalignedWord {
    uint32_t value;
  };
  uint32_t sad = 0;
  for (int y = 0; y < 16 && (int)sad < limit;
       y++, block += 16, ref += refStride) {
    const Word* a = reinterpret_cast<const Word*>(block);
    const UnalignedWord* b = reinterpret_cast<const UnalignedWord*>(ref);
    sad = __usada8(a[0], b[0].value, sad);
    sad = __usada8(a[1], b[1].value, sad);
    sad = __usada8(a[2], b[2].value, sad);
    sad = __usada8(a[3], b[3].value, sad);
  }
  return (int)sad;
}

inline int sad4x4Word(const uint8_t* block1, const uint8_t* block2) {
  typedef uint32_t __attribute__((may_alias)) Word;
  const Word* a = reinterpret_cast<const Word*>(block1);
  const Word* b = reinterpret_cast<const Word*>(block2);
  return (int)__usada8(a[0], b[0], __usada8(a[1], b[1],
                       __usada8(a[2], b[2], __usad8(a[3], b[3]))));
}

#else

/// |a - b| for each of the 4 bytes, summed up to two 16-bit values.
inline __attribute__((always_inline)) uint32_t absoluteDifferences(uint32_t a,
                                                                   uint32_t b) {
  const uint32_t kMsb = 0x80808080u;
  uint32_t diff = ((a | kMsb) - (b & ~kMsb)) ^ (~(a ^ b) & kMsb);  // a - b
  uint32_t less = ((~a & b) | (~(a ^ b) & diff)) & kMsb;           // a < b
  uint32_t ones = less >> 7;
  diff = (diff ^ ((less << 1) - ones)) + ones;  // negate those
  return (diff & 0x00FF00FFu) + ((diff >> 8) & 0x00FF00FFu);
}

/// 4 pixels at a time. Only aligned words are loaded; little endian only.
TINYH264_HOT int sad16x16Word(const uint8_t* block, const uint8_t* ref,
                              int refStride, int limit) {
  typedef uint32_t __attribute__((may_alias)) Word;
  if (((uintptr_t)refStride & 3) != 0) {
    return sad16x16Cpp(block, ref, refStride, limit);
  }
  const Word* a = reinterpret_cast<const Word*>(block);
  const Word* b = reinterpret_cast<const Word*>((uintptr_t)ref & ~(uintptr_t)3);
  const int shift = (int)((uintptr_t)ref & 3) * 8;
  int sad = 0;
  for (int y = 0; y < 16 && sad < limit; y++, a += 4, b += refStride / 4) {
    uint32_t sums;
    if (shift == 0) {
      sums = absoluteDifferences(a[0], b[0]) + absoluteDifferences(a[1], b[1]) +
             absoluteDifferences(a[2], b[2]) + absoluteDifferences(a[3], b[3]);
    } else {
      const int up = 32 - shift;
      uint32_t b1 = b[1], b2 = b[2], b3 = b[3];
      sums = absoluteDifferences(a[0], (b[0] >> shift) | (b1 << up)) +
             absoluteDifferences(a[1], (b1 >> shift) | (b2 << up)) +
             absoluteDifferences(a[2], (b2 >> shift) | (b3 << up)) +
             absoluteDifferences(a[3], (b3 >> shift) | (b[4] << up));
    }
    sad += (int)((sums & 0xFFFF) + (sums >> 16));
  }
  return sad;
}

inline int sad4x4Word(const uint8_t* block1, const uint8_t* block2) {
  typedef uint32_t __attribute__((may_alias)) Word;
  const Word* a = reinterpret_cast<const Word*>(block1);
  const Word* b = reinterpret_cast<const Word*>(block2);
  uint32_t sums =
      absoluteDifferences(a[0], b[0]) + absoluteDifferences(a[1], b[1]) +
      absoluteDifferences(a[2], b[2]) + absoluteDifferences(a[3], b[3]);
  return (int)((sums & 0xFFFF) + (sums >> 16));
}

#endif

/// 4 pixels at a time, for 32-bit little endian CPUs.
class MotionEstimationWord final : public MotionEstimation {
 public:
  int sad16x16(const uint8_t* block, const uint8_t* ref, int refStride,
               int limit) override {
    return sad16x16Word(block, ref, refStride, limit);
  }
  int sad4x4(const uint8_t* a, const uint8_t* b, int /*limit*/) override {
    return sad4x4Word(a, b);
  }
};

}  // namespace tinyh264
