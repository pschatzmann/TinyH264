#pragma once
#include "common/h264_motion.h"
#include "common/h264_motion_pie.h"
#include "common/h264_motion_word.h"

/*
 * Header-only. DefaultMotionCompensation: the fastest implementation for the
 * chip being compiled for. Include this file to select one of them.
 */

namespace tinyh264 {

#if defined(CONFIG_IDF_TARGET_ESP32S3)
using DefaultMotionCompensation = MotionCompensationS3;
#elif defined(CONFIG_IDF_TARGET_ESP32P4)
using DefaultMotionCompensation = MotionCompensationP4;
#elif defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
using DefaultMotionCompensation = MotionCompensationWord;
#else
using DefaultMotionCompensation = MotionCompensationCpp;
#endif

/// A shared DefaultMotionCompensation, used where none was passed in.
inline MotionCompensation& defaultMotionCompensation() {
  static DefaultMotionCompensation instance;
  return instance;
}

}  // namespace tinyh264
