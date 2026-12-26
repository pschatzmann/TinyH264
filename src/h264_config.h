#pragma once
/*
 * Compile-time resource limits. Tuned for a plain ESP32 (no/little PSRAM).
 *
 * Frame buffers are YUV 4:2:0 planar and sized H264_MAX_WIDTH x H264_MAX_HEIGHT
 * (rounded up to a macroblock, i.e. multiples of 16). curFrame_ (being
 * reconstructed) plus up to H264_MAX_REF_FRAMES stored reference pictures
 * are kept resident - see H264_MAX_REF_FRAMES below for how that count is
 * chosen and how it can be lowered at runtime. Each picture's Y/U/V planes
 * are 3 separate heap allocations (see Frame in common/h264_frame.h), not
 * one merged buffer - this matters on a plain ESP32, where WiFi/BT can
 * fragment the heap badly enough that the *largest single contiguous
 * block* is well below total free heap; splitting keeps each individual
 * allocation small enough to still find a home.
 *
 * QCIF (176x144): 38016 bytes/frame (25344 Y + 6336 U + 6336 V) -> ~76KB
 * for 2 buffers (1 current + 1 reference), ~152KB for 4 (this file's
 * H264_MAX_REF_FRAMES=3 default).
 * QVGA (320x240): 115200 bytes/frame (76800 Y + 19200 U + 19200 V) ->
 * ~230KB for 2 buffers. Each individual plane allocation (largest: Y at
 * 76800 bytes) is small enough to fit a fragmented plain-ESP32 heap in
 * practice, but the *total* (up to ~460KB at the 4-buffer default) may
 * exceed free heap - call TinyH264Decoder::setMaxRefFrames(1) at QVGA on
 * a plain ESP32 to cap it to 2 resident buffers; see
 * examples/DecodeFromProgmem for a worked example. PSRAM (e.g. ESP32-S3
 * via PSRAMAllocatorESP32, see H264_FRAME_ALLOC_PSRAM below) removes the
 * budget pressure entirely and isn't required just to make QVGA fit.
 */

#ifndef H264_MAX_WIDTH
#define H264_MAX_WIDTH 320
#endif

#ifndef H264_MAX_HEIGHT
#define H264_MAX_HEIGHT 240
#endif

// Just the defaults - SoftwareDecoder::setMaxDimension()/
// SoftwareEncoder::setMaxDimension() (or the TinyH264Decoder/
// TinyH264Encoder wrappers of the same name)
// override these per instance at runtime instead, if you'd rather not use
// a #define.

/*
 * Compile-time *upper bound* on stored reference pictures - sizes a static
 * array of Frame (SoftwareDecoder::refFrames_), so it must be fixed at
 * compile time like the other limits in this file. The *active* count used
 * by any given decode is a separate, runtime-adjustable value (default:
 * this constant) - see TinyH264Decoder::setMaxRefFrames() /
 * SoftwareDecoder::setMaxRefFrames(), clamped to [1, H264_MAX_REF_FRAMES]. Raising
 * the runtime value can never exceed this compile-time bound; raise this
 * constant (via -D or #define before including any TinyH264 header) if you
 * need more headroom than the default.
 *
 * H.264 Baseline profile permits multiple reference frames (it restricts
 * which *coding tools* are allowed, not the DPB size) - libx264's actual
 * default reference-frame count depends on -preset, not on
 * -profile:v baseline alone (verified via ffmpeg's trace_headers filter):
 * - ultrafast          1
 * - fast                2
 * - medium (ffmpeg default) 3
 * - slow                5
 * - veryslow           16
 * 3 is chosen as this library's default to match ffmpeg's own default
 * preset out of the box, without requiring every caller to pass -preset
 * ultrafast/-x264-params ref=1 just to stay decodable.
 */
#ifndef H264_MAX_REF_FRAMES
#define H264_MAX_REF_FRAMES 3
#endif

// Macroblocks are always 16x16 luma / 8x8 chroma in 4:2:0.
#define H264_MB_SIZE 16
#define H264_MAX_MB_WIDTH ((H264_MAX_WIDTH + H264_MB_SIZE - 1) / H264_MB_SIZE)
#define H264_MAX_MB_HEIGHT ((H264_MAX_HEIGHT + H264_MB_SIZE - 1) / H264_MB_SIZE)
#define H264_MAX_MBS (H264_MAX_MB_WIDTH * H264_MAX_MB_HEIGHT)

/*
 * Maximum size of a single NAL unit's RBSP payload we will buffer at once
 * (after emulation-prevention removal). Slice data for QCIF frames is well
 * under this even at low QP; raise it if larger pictures fail with kError.
 */
#ifndef H264_MAX_NAL_SIZE
#define H264_MAX_NAL_SIZE 32768
#endif

/*
 * Number of SPS/PPS entries retained simultaneously (ids 0..N-1). Most
 * streams use a single SPS/PPS pair.
 */
#define H264_MAX_SPS 4
#define H264_MAX_PPS 4

/*
 * TINYH264_HOT replaces "inline" for the innermost loops,
 * TINYH264_WARM for the functions that run once per macroblock or block. On
 * the ESP32-S3 both are placed in internal RAM ("static" because GCC can't
 * combine inline functions with a section attribute): with the frame buffers
 * going through the same external memory bus, instruction cache misses are
 * expensive. On the ESP32 only the loops are: its instruction RAM is a
 * separate one of 128KB, which Bluetooth and WiFi need most of. "noinline,
 * noclone" keeps the compiler from storing several copies. The same applies to
 * the RP2350 (both) and the RP2040 (only the loops, ~17KB for the decoder: it
 * has less RAM). TINYH264_HOT_ENCODER is TINYH264_HOT except on the ESP32: for
 * loops of the encoder that don't fit there together with Bluetooth and WiFi.
 *
 * Define TINYH264_NO_IRAM to keep the functions in flash; on the ESP32-S3 and
 * RP2350 this gives ~47KB of internal RAM back. This can't be a class like the choice
 * of the MotionCompensation (common/h264_motion.h): the section of a function
 * is fixed when it is compiled.
 */
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif
#if (defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)) && \
    !defined(TINYH264_NO_IRAM)
#include "esp_attr.h"
#define TINYH264_HOT static IRAM_ATTR __attribute__((noinline, noclone, unused))
#elif (defined(PICO_RP2040) || defined(PICO_RP2350)) && !defined(TINYH264_NO_IRAM)
#define TINYH264_HOT \
  static __attribute__((noinline, noclone, unused, section(".time_critical.tinyh264")))
#else
#define TINYH264_HOT inline
#endif
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(PICO_RP2350)
#define TINYH264_WARM TINYH264_HOT
#else
#define TINYH264_WARM inline
#endif
#if defined(CONFIG_IDF_TARGET_ESP32)
#define TINYH264_HOT_ENCODER inline
#else
#define TINYH264_HOT_ENCODER TINYH264_HOT
#endif

/*
 * Activate optimizations. Loops are not to be turned into memcpy()/memset()
 * calls: ours only cover a few bytes, and on the ESP32 these functions process
 * single bytes.
 */
#pragma GCC optimize("O3", "no-tree-loop-distribute-patterns")
