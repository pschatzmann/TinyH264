#pragma once
#include "encoder/h264_motion_estimation.h"
#include "encoder/h264_motion_estimation_pie.h"

/// Header-only. Selects the motion estimation for the chip.

namespace tinyh264 {

#if defined(CONFIG_IDF_TARGET_ESP32S3)
using DefaultMotionEstimation = MotionEstimationS3;
#elif defined(CONFIG_IDF_TARGET_ESP32P4)
using DefaultMotionEstimation = MotionEstimationP4;
#elif defined(__XTENSA__)
// ESP32: it has an instruction for the absolute value, so this is faster than
// 4 pixels at a time (73 instead of 81 ms per P picture in QCIF)
using DefaultMotionEstimation = MotionEstimationCpp;
#elif defined(__ARM_ARCH_6M__)
// Cortex-M0+ (RP2040): it has too few registers for 4 pixels at a time (84
// instead of 93 ms per P picture in QCIF)
using DefaultMotionEstimation = MotionEstimationCpp;
#elif defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
using DefaultMotionEstimation = MotionEstimationWord;
#else
using DefaultMotionEstimation = MotionEstimationCpp;
#endif

/// A shared DefaultMotionEstimation, used where none was passed in.
inline MotionEstimation& defaultMotionEstimation() {
  static DefaultMotionEstimation instance;
  return instance;
}

}  // namespace tinyh264
