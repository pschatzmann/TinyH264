#pragma once
#include "encoder/h264_motion_estimation.h"

/*
 * Header-only. MotionEstimationS3 and MotionEstimationP4: motion estimation
 * with the SIMD instructions of the ESP32-S3 and ESP32-P4 (kernels in
 * common/h264_pie.S and h264_pie_p4.S). Each of them only exists when compiling
 * for that chip.
 */

#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32P4)
#include "common/h264_pie.h"

namespace tinyh264 {

/// The SIMD implementation. Call from tasks only, not from an ISR.
class MotionEstimationPie final : public MotionEstimation {
 public:
  int sad16x16(const uint8_t* block, const uint8_t* ref, int refStride,
               int /*limit*/) override {
    return h264_pie_sad16(block, ref, refStride, 16, h264_pie_const);
  }
  // 4x4 pixels without gaps are the same as one line of 16 pixels
  int sad4x4(const uint8_t* a, const uint8_t* b, int /*limit*/) override {
    return h264_pie_sad16(a, b, 16, 1, h264_pie_const);
  }
};

#if defined(CONFIG_IDF_TARGET_ESP32S3)
using MotionEstimationS3 = MotionEstimationPie;
#else
using MotionEstimationP4 = MotionEstimationPie;
#endif

}  // namespace tinyh264

#endif  // ESP32-S3 or ESP32-P4
