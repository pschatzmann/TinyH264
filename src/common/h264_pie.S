/*
 * ESP32-S3 PIE (128-bit SIMD) kernels for the decoder/encoder hot paths,
 * declared in h264_pie.h and used by MotionCompensationS3 (h264_motion_pie.h). This file assembles to nothing on every other
 * target.
 *
 * The h264_pie_{fetch,copy,h,v,out,avg}* kernels are taken from ELV1
 * (https://github.com/emresurucu/ELV1, decoder/elv_pie.S), renamed but
 * otherwise unchanged:
 *
 *   MIT License - Copyright (c) 2026 Emrelabs
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a
 *   copy of this software and associated documentation files (the
 *   "Software"), to deal in the Software without restriction, including
 *   without limitation the rights to use, copy, modify, merge, publish,
 *   distribute, sublicense, and/or sell copies of the Software, and to
 *   permit persons to whom the Software is furnished to do so, subject to
 *   the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included
 *   in all copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 *   OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 *   MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 *   IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 *   CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 *   TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 *   SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * The j* and chroma kernels are H.264 specific and written for this library:
 * ELV1 rounds between the horizontal and the vertical pass, H.264 does not.
 *
 * "Intermediate buffer" = 16-byte aligned rows with a stride of 32 bytes,
 * holding pixels XORed with 0x80 so that they fit the int8 instructions.
 * int8 saturation then is exactly H.264's Clip1(). Call from tasks only,
 * never from an ISR.
 *
 * h264_pie_p4.S is the ESP32-P4's translation; change both together.
 */
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif
#if defined(CONFIG_IDF_TARGET_ESP32S3)

// Constants, in internal RAM. See h264_pie.h.
    .section .dram1.tinyh264_pie,"aw"
    .align  16
    .global h264_pie_const
h264_pie_const:
    .fill 16, 1, 1
    .fill 16, 1, 0xFB           // -5
    .fill 16, 1, 20
    .fill 16, 1, 16             // rounding
    .fill 16, 1, 0x80           // sign flipper
    .global h264_pie_const_unsigned
h264_pie_const_unsigned:        // only used at +64: a sign flipper of 0
    .fill 64, 1, 0
    .fill 16, 1, 0
    .global h264_pie_const_j
h264_pie_const_j:
    .short 1, -5, 20, 0, 0, 0, 0, 0
    .fill 8, 2, 512
    .fill 8, 2, 255

    .section .iram1.tinyh264_pie,"ax"

// (dst, src, src_stride, h, k): unaligned 32 pixels -> intermediate buffer
    .align  4
    .global h264_pie_fetch32
    .type   h264_pie_fetch32, @function
h264_pie_fetch32:
    entry   a1, 32
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    addi a4, a4, -32
    loopgtz a5, 1f
    ee.ld.128.usar.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.vld.128.xp q2, a3, a4
    ee.src.q q3, q0, q1
    ee.xorq q3, q3, q7
    ee.src.q q4, q1, q2
    ee.vst.128.ip q3, a2, 16
    ee.xorq q4, q4, q7
    ee.vst.128.ip q4, a2, 16
1:
    retw.n
    .size   h264_pie_fetch32, .-h264_pie_fetch32

// (block, ref, ref_stride, h, k): sum of absolute differences, 16 pixels wide,
// aligned block with a stride of 16, unaligned ref. |a - b| = max - min, and
// only the sums of these are needed. The minimum and maximum are for signed
// values, so the pixels are converted by flipping the sign bit.
    .align  4
    .global h264_pie_sad16
    .type   h264_pie_sad16, @function
h264_pie_sad16:
    entry   a1, 32
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0     // sign flipper
    ee.vld.128.ip q6, a6, 0     // 1
    ee.zero.q q5
    ee.notq q5, q5              // -1
    ee.zero.accx
    addi a4, a4, -16
    ee.vld.128.ip q4, a2, 16
    loopgtz a5, 1f
    ee.ld.128.usar.ip q0, a3, 16
    ee.vld.128.xp q1, a3, a4
    ee.xorq q4, q4, q7
    ee.src.q q2, q0, q1
    ee.xorq q2, q2, q7
    ee.vmax.s8 q3, q4, q2
    ee.vmin.s8.ld.incp q4, a2, q2, q4, q2
    ee.vmulas.s8.accx q3, q6
    ee.vmulas.s8.accx q2, q5
1:
    movi.n a7, 0
    ee.srs.accx a2, a7, 0
    retw.n
    .size   h264_pie_sad16, .-h264_pie_sad16

// (dst, src, src_stride, h, k): unaligned 16 pixels -> intermediate buffer
    .align  4
    .global h264_pie_fetch16
    .type   h264_pie_fetch16, @function
h264_pie_fetch16:
    entry   a1, 32
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    addi a4, a4, -16
    loopgtz a5, 1f
    ee.ld.128.usar.ip q0, a3, 16
    ee.vld.128.xp q1, a3, a4
    ee.src.q q3, q0, q1
    ee.xorq q3, q3, q7
    ee.vst.128.ip q3, a2, 32
1:
    retw.n
    .size   h264_pie_fetch16, .-h264_pie_fetch16

// (dst, src, src_stride, dst_stride, h): 16-pixel wide copy from unaligned source
    .align  4
    .global h264_pie_copy16
    .type   h264_pie_copy16, @function
h264_pie_copy16:
    entry   a1, 32
    addi a4, a4, -16
    loopgtz a6, 1f
    ee.ld.128.usar.ip q0, a3, 16
    ee.vld.128.xp q1, a3, a4
    ee.src.q q2, q0, q1
    ee.vst.128.xp q2, a2, a5
1:
    retw.n
    .size   h264_pie_copy16, .-h264_pie_copy16

// (dst, src, src_stride, dst_stride, h): 8-pixel wide copy from unaligned source
    .align  4
    .global h264_pie_copy8
    .type   h264_pie_copy8, @function
h264_pie_copy8:
    entry   a1, 32
    addi a4, a4, -16
    loopgtz a6, 1f
    ee.ld.128.usar.ip q0, a3, 16
    ee.vld.128.xp q1, a3, a4
    ee.src.q q2, q0, q1
    ee.vst.l.64.xp q2, a2, a5
1:
    retw.n
    .size   h264_pie_copy8, .-h264_pie_copy8

// (dst, src, h, k): horizontal luma filter, quarter position 1/4
    .align  4
    .global h264_pie_h1
    .type   h264_pie_h1, @function
h264_pie_h1:
    entry   a1, 32
    ee.vld.128.ip q5, a5, 16
    ee.vld.128.ip q6, a5, 16
    ee.vld.128.ip q7, a5, 16
    ee.vld.128.ip q4, a5, 16
    movi.n a7, 5
    movi.n a6, 1
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc q0, q5
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    mv.qr q2, q0
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q5
    ee.srcmb.s8.qacc q3, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q3, q5
    ee.vmulas.s8.qacc q2, q5
    ee.srcmb.s8.qacc q3, a6, 0
    ee.vst.128.ip q3, a2, 32
1:
    retw.n
    .size   h264_pie_h1, .-h264_pie_h1

// (dst, src, h, k): horizontal luma filter, quarter position 2/4
    .align  4
    .global h264_pie_h2
    .type   h264_pie_h2, @function
h264_pie_h2:
    entry   a1, 32
    ee.vld.128.ip q5, a5, 16
    ee.vld.128.ip q6, a5, 16
    ee.vld.128.ip q7, a5, 16
    ee.vld.128.ip q4, a5, 16
    movi.n a7, 5
    movi.n a6, 1
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc q0, q5
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q5
    ee.srcmb.s8.qacc q3, a7, 0
    ee.vst.128.ip q3, a2, 32
1:
    retw.n
    .size   h264_pie_h2, .-h264_pie_h2

// (dst, src, h, k): horizontal luma filter, quarter position 3/4
    .align  4
    .global h264_pie_h3
    .type   h264_pie_h3, @function
h264_pie_h3:
    entry   a1, 32
    ee.vld.128.ip q5, a5, 16
    ee.vld.128.ip q6, a5, 16
    ee.vld.128.ip q7, a5, 16
    ee.vld.128.ip q4, a5, 16
    movi.n a7, 5
    movi.n a6, 1
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc q0, q5
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q7
    mv.qr q2, q0
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q6
    ee.srci.2q q1, q0, 0
    ee.vmulas.s8.qacc q0, q5
    ee.srcmb.s8.qacc q3, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q3, q5
    ee.vmulas.s8.qacc q2, q5
    ee.srcmb.s8.qacc q3, a6, 0
    ee.vst.128.ip q3, a2, 32
1:
    retw.n
    .size   h264_pie_h3, .-h264_pie_h3

// (dst, src, dst_stride, h, k): intermediate buffer -> unsigned pixels
    .align  4
    .global h264_pie_out16
    .type   h264_pie_out16, @function
h264_pie_out16:
    entry   a1, 32
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    loopgtz a5, 1f
    ee.vld.128.ip q0, a3, 32
    ee.xorq q0, q0, q7
    ee.vst.128.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_out16, .-h264_pie_out16

// (dst, src, dst_stride, h, k): intermediate buffer -> unsigned pixels
    .align  4
    .global h264_pie_out8
    .type   h264_pie_out8, @function
h264_pie_out8:
    entry   a1, 32
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    loopgtz a5, 1f
    ee.vld.128.ip q0, a3, 32
    ee.xorq q0, q0, q7
    ee.vst.l.64.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_out8, .-h264_pie_out8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 1/4
    .align  4
    .global h264_pie_v1_16
    .type   h264_pie_v1_16, @function
h264_pie_v1_16:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q2, q5
    ee.srcmb.s8.qacc q0, a10, 0
    ee.xorq q0, q0, q1
    ee.vst.128.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v1_16, .-h264_pie_v1_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 2/4
    .align  4
    .global h264_pie_v2_16
    .type   h264_pie_v2_16, @function
h264_pie_v2_16:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    ee.xorq q0, q0, q1
    ee.vst.128.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v2_16, .-h264_pie_v2_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 3/4
    .align  4
    .global h264_pie_v3_16
    .type   h264_pie_v3_16, @function
h264_pie_v3_16:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q3, q5
    ee.srcmb.s8.qacc q0, a10, 0
    ee.xorq q0, q0, q1
    ee.vst.128.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v3_16, .-h264_pie_v3_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 1/4
    .align  4
    .global h264_pie_v1_8
    .type   h264_pie_v1_8, @function
h264_pie_v1_8:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q2, q5
    ee.srcmb.s8.qacc q0, a10, 0
    ee.xorq q0, q0, q1
    ee.vst.l.64.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v1_8, .-h264_pie_v1_8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 2/4
    .align  4
    .global h264_pie_v2_8
    .type   h264_pie_v2_8, @function
h264_pie_v2_8:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    ee.xorq q0, q0, q1
    ee.vst.l.64.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v2_8, .-h264_pie_v2_8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 3/4
    .align  4
    .global h264_pie_v3_8
    .type   h264_pie_v3_8, @function
h264_pie_v3_8:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q4, a6, 16
    movi.n a7, 5
    movi.n a8, 32
    movi a9, -128
    movi.n a10, 1
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    ee.vld.128.xp q1, a3, a8
    ee.mov.s8.qacc q4
    ee.vmulas.s8.qacc.ld.xp q2, a3, a8, q0, q5
    ee.vmulas.s8.qacc.ld.xp q3, a3, a8, q1, q6
    ee.vmulas.s8.qacc.ld.xp q0, a3, a8, q2, q7
    ee.vmulas.s8.qacc.ld.xp q1, a3, a9, q3, q7
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q1, a6, 0
    ee.srcmb.s8.qacc q0, a7, 0
    // average with the neighboring full pixel
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q3, q5
    ee.srcmb.s8.qacc q0, a10, 0
    ee.xorq q0, q0, q1
    ee.vst.l.64.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_v3_8, .-h264_pie_v3_8

// (dst, src, dst_stride, h, k): dst = average(dst, src), src stride 16
    .align  4
    .global h264_pie_avg16
    .type   h264_pie_avg16, @function
h264_pie_avg16:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 0
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    movi.n a7, 1
    loopgtz a5, 1f
    ee.vld.128.ip q0, a2, 0
    ee.vld.128.ip q1, a3, 16
    ee.xorq q0, q0, q7
    ee.mov.s8.qacc q5
    ee.xorq q1, q1, q7
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q1, q5
    ee.srcmb.s8.qacc q0, a7, 0
    ee.xorq q0, q0, q7
    ee.vst.128.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_avg16, .-h264_pie_avg16

// (dst, src, dst_stride, h, k): dst = average(dst, src), src stride 16
    .align  4
    .global h264_pie_avg8
    .type   h264_pie_avg8, @function
h264_pie_avg8:
    entry   a1, 32
    ee.vld.128.ip q5, a6, 0
    addi a7, a6, 64
    ee.vld.128.ip q7, a7, 0
    movi.n a7, 1
    loopgtz a5, 1f
    ee.vld.l.64.ip q0, a2, 0
    ee.vld.128.ip q1, a3, 16
    ee.xorq q0, q0, q7
    ee.mov.s8.qacc q5
    ee.xorq q1, q1, q7
    ee.vmulas.s8.qacc q0, q5
    ee.vmulas.s8.qacc q1, q5
    ee.srcmb.s8.qacc q0, a7, 0
    ee.xorq q0, q0, q7
    ee.vst.l.64.xp q0, a2, a4
1:
    retw.n
    .size   h264_pie_avg8, .-h264_pie_avg8

// (tmp, src, rows, k): horizontal 6-tap sums, 8 columns, int16, not rounded. src holds plain unsigned pixels
    .align  4
    .global h264_pie_jh8
    .type   h264_pie_jh8, @function
h264_pie_jh8:
    entry   a1, 32
    ee.vld.128.ip q7, a5, 0
    movi.n a7, 0
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 32
    ee.zero.q q1
    ee.vzip.8 q0, q1
    ee.zero.qacc
    ee.vsmulas.s16.qacc q0, q7, 0
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 1
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 2
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 2
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 1
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 0
    ee.srcmb.s16.qacc q2, a7, 0
    ee.vst.128.ip q2, a2, 16
1:
    retw.n
    .size   h264_pie_jh8, .-h264_pie_jh8

// (tmp, src, rows, k): same for 16 columns. Columns 8..15 go to tmp + 336 (= 21 rows x 16 bytes)
    .align  4
    .global h264_pie_jh16
    .type   h264_pie_jh16, @function
h264_pie_jh16:
    entry   a1, 32
    ee.vld.128.ip q7, a5, 0
    movi.n a7, 0
    movi a6, 336
    add a6, a2, a6
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q2, a3, 16
    ee.zero.q q1
    ee.zero.q q3
    ee.vzip.8 q0, q1
    ee.vzip.8 q2, q3
    mv.qr q4, q1
    ee.zero.qacc
    ee.vsmulas.s16.qacc q0, q7, 0
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 1
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 2
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 2
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 1
    ee.srci.2q q1, q0, 1
    ee.vsmulas.s16.qacc q0, q7, 0
    ee.srcmb.s16.qacc q5, a7, 0
    ee.vst.128.ip q5, a2, 16
    ee.zero.qacc
    ee.vsmulas.s16.qacc q4, q7, 0
    ee.srci.2q q2, q4, 1
    ee.vsmulas.s16.qacc q4, q7, 1
    ee.srci.2q q2, q4, 1
    ee.vsmulas.s16.qacc q4, q7, 2
    ee.srci.2q q2, q4, 1
    ee.vsmulas.s16.qacc q4, q7, 2
    ee.srci.2q q2, q4, 1
    ee.vsmulas.s16.qacc q4, q7, 1
    ee.srci.2q q2, q4, 1
    ee.vsmulas.s16.qacc q4, q7, 0
    ee.srcmb.s16.qacc q5, a7, 0
    ee.vst.128.ip q5, a6, 16
1:
    retw.n
    .size   h264_pie_jh16, .-h264_pie_jh16

// (dst, tmp, dst_stride, h, k): vertical 6-tap over the sums of jh8/jh16: center position "j", 8 columns, unsigned pixels
    .align  4
    .global h264_pie_jv8
    .type   h264_pie_jv8, @function
h264_pie_jv8:
    entry   a1, 32
    ee.vld.128.ip q7, a6, 16
    ee.vld.128.ip q6, a6, 16
    ee.vld.128.ip q5, a6, 16
    ee.zero.q q4
    movi.n a7, 10
    movi a8, -80
    loopgtz a5, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.mov.s16.qacc q6
    ee.vsmulas.s16.qacc.ld.incp q2, a3, q0, q7, 0
    ee.vsmulas.s16.qacc.ld.incp q3, a3, q1, q7, 1
    ee.vsmulas.s16.qacc.ld.incp q0, a3, q2, q7, 2
    ee.vsmulas.s16.qacc.ld.incp q1, a3, q3, q7, 2
    ee.vsmulas.s16.qacc q0, q7, 1
    ee.vsmulas.s16.qacc q1, q7, 0
    add a3, a3, a8
    ee.srcmb.s16.qacc q2, a7, 0
    ee.vmin.s16 q2, q2, q5
    ee.vmax.s16 q2, q2, q4
    ee.vunzip.8 q2, q3
    ee.vst.l.64.xp q2, a2, a4
1:
    retw.n
    .size   h264_pie_jv8, .-h264_pie_jv8

// (dst, src, dst_stride, h, w): bilinear chroma, 8 columns; w = int8 {A, B, C, D weights, 32, -128}. Reads h + 1 rows of 9 pixels
    .align  4
    .global h264_pie_chroma8
    .type   h264_pie_chroma8, @function
h264_pie_chroma8:
    entry   a1, 32
    ee.vldbc.8.ip q4, a6, 1
    ee.vldbc.8.ip q5, a6, 1
    ee.vldbc.8.ip q6, a6, 1
    ee.vldbc.8.ip q7, a6, 1
    addi a8, a6, 1
    movi.n a7, 6
    ee.vld.128.ip q0, a3, 32
    mv.qr q1, q0
    ee.zero.q q3
    ee.srci.2q q3, q1, 0
    loopgtz a5, 1f
    ee.vldbc.8 q3, a6
    ee.vld.128.ip q2, a3, 32
    ee.mov.s8.qacc q3
    ee.vmulas.s8.qacc q0, q4
    ee.vmulas.s8.qacc q1, q5
    mv.qr q0, q2
    mv.qr q1, q2
    ee.srci.2q q3, q1, 0
    ee.vmulas.s8.qacc q0, q6
    ee.vmulas.s8.qacc q1, q7
    ee.vldbc.8 q3, a8
    ee.srcmb.s8.qacc q2, a7, 0
    ee.xorq q2, q2, q3
    ee.vst.l.64.xp q2, a2, a4
1:
    retw.n
    .size   h264_pie_chroma8, .-h264_pie_chroma8

// (dst, src, blocks): copies blocks of 64 bytes, both aligned, upwards
    .align  4
    .global h264_pie_copy_blocks64
    .type   h264_pie_copy_blocks64, @function
h264_pie_copy_blocks64:
    entry   a1, 32
    loopgtz a4, 1f
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a3, 16
    ee.vld.128.ip q2, a3, 16
    ee.vld.128.ip q3, a3, 16
    ee.vst.128.ip q0, a2, 16
    ee.vst.128.ip q1, a2, 16
    ee.vst.128.ip q2, a2, 16
    ee.vst.128.ip q3, a2, 16
1:
    retw.n
    .size   h264_pie_copy_blocks64, .-h264_pie_copy_blocks64

// ---- Deblocking ------------------------------------------------------------
// pix is the first sample after the edge (q0), the rows across the edge are
// `stride` apart and aligned. params is a PieDeblockParams (h264_pie.h). The
// pixels are made signed by flipping the top bit, which cancels out in all
// sums. The filters return 0 if there was nothing to change. |a - b| saturates at 127, so the thresholds must not be above that.

// (pix, stride, params): luma filter for bS 1..3, 16 samples along the edge
    .align  4
    .global h264_pie_deblock_luma
    .type   h264_pie_deblock_luma, @function
h264_pie_deblock_luma:
    entry   a1, 32
    addi a6, a4, 64
    ee.vld.128.ip q7, a6, 112               // FLIP
    sub a5, a2, a3
    sub a5, a5, a3
    sub a5, a5, a3
    ee.vld.128.xp q0, a5, a3
    ee.vld.128.xp q1, a5, a3
    ee.vld.128.xp q2, a5, a3
    ee.vld.128.xp q3, a5, a3
    ee.vld.128.xp q4, a5, a3
    ee.vld.128.xp q5, a5, a3
    ee.xorq q0, q0, q7
    ee.xorq q1, q1, q7
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    ee.xorq q4, q4, q7
    ee.xorq q5, q5, q7
    ee.vst.128.ip q0, a6, 80                // T0
    ee.vst.128.ip q5, a6, -256              // T5
    ee.vsubs.s8 q6, q2, q3
    ee.vsubs.s8 q7, q3, q2
    ee.vmax.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // ALPHA
    ee.vcmp.lt.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // BETA
    ee.vsubs.s8 q0, q1, q2
    ee.vsubs.s8 q5, q2, q1
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.vsubs.s8 q0, q4, q3
    ee.vsubs.s8 q5, q3, q4
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.vld.128.ip q0, a6, 240               // TC0
    ee.zero.q q5
    ee.vcmp.lt.s8 q5, q0, q5
    ee.notq q5, q5
    ee.andq q6, q6, q5
    ee.movi.32.a q6, a8, 0
    ee.movi.32.a q6, a9, 1
    ee.movi.32.a q6, a10, 2
    ee.movi.32.a q6, a11, 3
    or a8, a8, a9
    or a10, a10, a11
    or a8, a8, a10
    beqz a8, 9f
    ee.vst.128.ip q6, a6, -96               // T6
    ee.vld.128.ip q0, a6, 80                // T0
    ee.vsubs.s8 q5, q0, q2
    ee.vsubs.s8 q0, q2, q0
    ee.vmax.s8 q5, q5, q0
    ee.vcmp.lt.s8 q5, q5, q7
    ee.vld.128.ip q0, a6, 16                // T5
    ee.vsubs.s8 q6, q0, q3
    ee.vsubs.s8 q0, q3, q0
    ee.vmax.s8 q6, q6, q0
    ee.vcmp.lt.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // T6
    ee.andq q5, q5, q7
    ee.andq q6, q6, q7
    ee.vst.128.ip q5, a6, 16                // T7
    ee.vst.128.ip q6, a6, -272              // T8
    ee.vld.128.ip q0, a6, 48                // TC0
    ee.vsubs.s8 q0, q0, q5
    ee.vsubs.s8 q0, q0, q6
    ee.vld.128.ip q5, a6, 16                // C4
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q3, q5
    ee.vld.128.ip q6, a6, 16                // CM4
    ee.vmulas.s8.qacc q2, q6
    ee.vld.128.ip q5, a6, 16                // C1
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q6, a6, 192               // CM1
    ee.vmulas.s8.qacc q4, q6
    movi.n a8, 3
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vmin.s8 q5, q5, q0
    ee.zero.q q6
    ee.vsubs.s8 q6, q6, q0
    ee.vmax.s8 q5, q5, q6
    ee.andq q5, q5, q7
    ee.vst.128.ip q5, a6, -208              // T9
    movi.n a8, 2
    ee.vld.128.ip q5, a6, 32                // C1
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q2, q5
    ee.vmulas.s8.qacc q3, q5
    ee.vld.128.ip q6, a6, 32                // C2
    ee.vld.128.ip q0, a6, -80               // T0
    ee.vmulas.s8.qacc q0, q6
    ee.vld.128.ip q6, a6, -64               // CM4
    ee.vmulas.s8.qacc q1, q6
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q0, a6, 256               // TC0
    ee.vmin.s8 q5, q5, q0
    ee.zero.q q6
    ee.vsubs.s8 q6, q6, q0
    ee.vmax.s8 q5, q5, q6
    ee.vld.128.ip q7, a6, -176              // T7
    ee.andq q5, q5, q7
    ee.vadds.s8 q1, q1, q5
    ee.vld.128.ip q5, a6, 32                // C1
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q2, q5
    ee.vmulas.s8.qacc q3, q5
    ee.vld.128.ip q6, a6, 112               // C2
    ee.vld.128.ip q0, a6, -160              // T5
    ee.vmulas.s8.qacc q0, q6
    ee.vld.128.ip q6, a6, -64               // CM4
    ee.vmulas.s8.qacc q4, q6
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q0, a6, 272               // TC0
    ee.vmin.s8 q5, q5, q0
    ee.zero.q q6
    ee.vsubs.s8 q6, q6, q0
    ee.vmax.s8 q5, q5, q6
    ee.vld.128.ip q7, a6, 16                // T8
    ee.andq q5, q5, q7
    ee.vadds.s8 q4, q4, q5
    ee.vld.128.ip q5, a6, -256              // T9
    ee.vadds.s8 q2, q2, q5
    ee.vsubs.s8 q3, q3, q5
    ee.vld.128.ip q7, a6, 0                 // FLIP
    ee.xorq q1, q1, q7
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    ee.xorq q4, q4, q7
    sub a5, a2, a3
    sub a5, a5, a3
    ee.vst.128.xp q1, a5, a3
    ee.vst.128.xp q2, a5, a3
    ee.vst.128.xp q3, a5, a3
    ee.vst.128.xp q4, a5, a3
    retw.n
9:
    movi.n a2, 0
    retw.n
    .size   h264_pie_deblock_luma, .-h264_pie_deblock_luma

// (pix, stride, params): luma filter for bS 4, 16 samples along the edge
    .align  4
    .global h264_pie_deblock_luma_strong
    .type   h264_pie_deblock_luma_strong, @function
h264_pie_deblock_luma_strong:
    entry   a1, 32
    addi a6, a4, 64
    ee.vld.128.ip q7, a6, 272               // FLIP
    slli a5, a3, 2
    sub a5, a2, a5
    ee.vld.128.xp q0, a5, a3
    ee.vld.128.xp q1, a5, a3
    ee.vld.128.xp q2, a5, a3
    ee.vld.128.xp q3, a5, a3
    ee.xorq q0, q0, q7
    ee.xorq q1, q1, q7
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    ee.vst.128.ip q0, a6, -160              // T10
    ee.vst.128.ip q1, a6, 16                // T0
    ee.vst.128.ip q2, a6, 16                // T1
    ee.vst.128.ip q3, a6, 16                // T2
    ee.vld.128.xp q4, a5, a3
    ee.vld.128.xp q5, a5, a3
    ee.vld.128.xp q6, a5, a3
    ee.vld.128.xp q0, a5, a3
    ee.xorq q4, q4, q7
    ee.xorq q5, q5, q7
    ee.xorq q6, q6, q7
    ee.xorq q0, q0, q7
    ee.vst.128.ip q4, a6, 16                // T3
    ee.vst.128.ip q5, a6, 16                // T4
    ee.vst.128.ip q6, a6, 96                // T5
    ee.vst.128.ip q0, a6, -32               // T11
    ee.vsubs.s8 q0, q3, q4
    ee.vsubs.s8 q7, q4, q3
    ee.vmax.s8 q0, q0, q7
    ee.vst.128.ip q0, a6, -304              // T9
    ee.vsubs.s8 q0, q1, q3
    ee.vsubs.s8 q1, q3, q1
    ee.vmax.s8 q1, q1, q0
    ee.vsubs.s8 q0, q6, q4
    ee.vsubs.s8 q6, q4, q6
    ee.vmax.s8 q6, q6, q0
    ee.vsubs.s8 q0, q2, q3
    ee.vsubs.s8 q7, q3, q2
    ee.vmax.s8 q0, q0, q7
    ee.vsubs.s8 q2, q5, q4
    ee.vsubs.s8 q7, q4, q5
    ee.vmax.s8 q2, q2, q7
    ee.vld.128.ip q7, a6, 304               // BETA
    ee.vcmp.lt.s8 q0, q0, q7
    ee.vcmp.lt.s8 q1, q1, q7
    ee.vcmp.lt.s8 q2, q2, q7
    ee.vcmp.lt.s8 q6, q6, q7
    ee.andq q0, q0, q2
    ee.vld.128.ip q7, a6, -320              // T9
    ee.vld.128.ip q2, a6, 272               // ALPHA
    ee.vcmp.lt.s8 q2, q7, q2
    ee.andq q0, q0, q2
    ee.movi.32.a q0, a8, 0
    ee.movi.32.a q0, a9, 1
    ee.movi.32.a q0, a10, 2
    ee.movi.32.a q0, a11, 3
    or a8, a8, a9
    or a10, a10, a11
    or a8, a8, a10
    beqz a8, 9f
    ee.vst.128.ip q0, a6, -224              // T6
    ee.vld.128.ip q2, a6, 240               // SC
    ee.vcmp.lt.s8 q2, q7, q2
    ee.andq q2, q2, q0
    ee.andq q1, q1, q2
    ee.andq q6, q6, q2
    ee.vst.128.ip q1, a6, 16                // T7
    ee.vst.128.ip q6, a6, -128              // T8
    ee.vld.128.ip q0, a6, 16                // T0
    ee.vld.128.ip q1, a6, 16                // T1
    ee.vld.128.ip q2, a6, 16                // T2
    ee.vld.128.ip q3, a6, 16                // T3
    ee.vld.128.ip q4, a6, -96               // T4
    ee.vld.128.ip q6, a6, -32               // C2
    ee.vld.128.ip q7, a6, 160               // C1
    movi.n a8, 2
    ee.mov.s8.qacc q6
    ee.vmulas.s8.qacc q1, q6
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q4, q7
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q7, a6, -192              // T6
    ee.xorq q5, q5, q2
    ee.andq q5, q5, q7
    ee.xorq q5, q5, q2
    ee.vld.128.ip q7, a6, 32                // C4
    ee.mov.s8.qacc q7
    ee.vmulas.s8.qacc q1, q6
    ee.vmulas.s8.qacc q2, q6
    ee.vmulas.s8.qacc q3, q6
    ee.vld.128.ip q7, a6, 176               // C1
    ee.vmulas.s8.qacc q0, q7
    ee.vmulas.s8.qacc q4, q7
    movi.n a9, 3
    ee.srcmb.s8.qacc q4, a9, 0
    ee.vld.128.ip q7, a6, 80                // T7
    ee.xorq q4, q4, q5
    ee.andq q4, q4, q7
    ee.xorq q5, q5, q4
    ee.vst.128.ip q5, a6, -256              // T12
    ee.mov.s8.qacc q6
    ee.vld.128.ip q7, a6, 176               // C1
    ee.vmulas.s8.qacc q0, q7
    ee.vmulas.s8.qacc q1, q7
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q3, q7
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q4, a6, 96                // T7
    ee.xorq q5, q5, q1
    ee.andq q5, q5, q4
    ee.xorq q5, q5, q1
    ee.vst.128.ip q5, a6, -304              // T13
    ee.vld.128.ip q5, a6, 256               // C4
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q1, q7
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q3, q7
    ee.vld.128.ip q5, a6, -176              // T10
    ee.vmulas.s8.qacc q5, q6
    ee.vld.128.ip q5, a6, 224               // C3
    ee.vmulas.s8.qacc q0, q5
    ee.srcmb.s8.qacc q5, a9, 0
    ee.xorq q5, q5, q0
    ee.andq q5, q5, q4
    ee.xorq q5, q5, q0
    ee.vld.128.ip q6, a6, -16               // T13
    ee.vld.128.ip q4, a6, -304              // T12
    ee.vld.128.ip q7, a6, 192               // FLIP
    ee.xorq q4, q4, q7
    ee.xorq q5, q5, q7
    ee.xorq q6, q6, q7
    sub a5, a2, a3
    sub a5, a5, a3
    sub a5, a5, a3
    ee.vst.128.xp q5, a5, a3
    ee.vst.128.xp q6, a5, a3
    ee.vst.128.xp q4, a5, a3
    ee.vld.128.ip q0, a6, -16               // T5
    ee.vld.128.ip q1, a6, -16               // T4
    ee.vld.128.ip q2, a6, -16               // T3
    ee.vld.128.ip q3, a6, -16               // T2
    ee.vld.128.ip q4, a6, -48               // T1
    ee.vld.128.ip q6, a6, -32               // C2
    ee.vld.128.ip q7, a6, 160               // C1
    movi.n a8, 2
    ee.mov.s8.qacc q6
    ee.vmulas.s8.qacc q1, q6
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q4, q7
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q7, a6, -192              // T6
    ee.xorq q5, q5, q2
    ee.andq q5, q5, q7
    ee.xorq q5, q5, q2
    ee.vld.128.ip q7, a6, 32                // C4
    ee.mov.s8.qacc q7
    ee.vmulas.s8.qacc q1, q6
    ee.vmulas.s8.qacc q2, q6
    ee.vmulas.s8.qacc q3, q6
    ee.vld.128.ip q7, a6, 192               // C1
    ee.vmulas.s8.qacc q0, q7
    ee.vmulas.s8.qacc q4, q7
    movi.n a9, 3
    ee.srcmb.s8.qacc q4, a9, 0
    ee.vld.128.ip q7, a6, 64                // T8
    ee.xorq q4, q4, q5
    ee.andq q4, q4, q7
    ee.xorq q5, q5, q4
    ee.vst.128.ip q5, a6, -256              // T12
    ee.mov.s8.qacc q6
    ee.vld.128.ip q7, a6, 192               // C1
    ee.vmulas.s8.qacc q0, q7
    ee.vmulas.s8.qacc q1, q7
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q3, q7
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vld.128.ip q4, a6, 80                // T8
    ee.xorq q5, q5, q1
    ee.andq q5, q5, q4
    ee.xorq q5, q5, q1
    ee.vst.128.ip q5, a6, -304              // T13
    ee.vld.128.ip q5, a6, 272               // C4
    ee.mov.s8.qacc q5
    ee.vmulas.s8.qacc q1, q7
    ee.vmulas.s8.qacc q2, q7
    ee.vmulas.s8.qacc q3, q7
    ee.vld.128.ip q5, a6, -192              // T11
    ee.vmulas.s8.qacc q5, q6
    ee.vld.128.ip q5, a6, 224               // C3
    ee.vmulas.s8.qacc q0, q5
    ee.srcmb.s8.qacc q5, a9, 0
    ee.xorq q5, q5, q0
    ee.andq q5, q5, q4
    ee.xorq q5, q5, q0
    ee.vld.128.ip q6, a6, -16               // T13
    ee.vld.128.ip q4, a6, -304              // T12
    ee.vld.128.ip q7, a6, 0                 // FLIP
    ee.xorq q4, q4, q7
    ee.xorq q5, q5, q7
    ee.xorq q6, q6, q7
    mov.n a5, a2
    ee.vst.128.xp q4, a5, a3
    ee.vst.128.xp q6, a5, a3
    ee.vst.128.xp q5, a5, a3
    retw.n
9:
    movi.n a2, 0
    retw.n
    .size   h264_pie_deblock_luma_strong, .-h264_pie_deblock_luma_strong

// (pix, stride, params): chroma filter for bS 1..3, 16 samples along the edge
    .align  4
    .global h264_pie_deblock_chroma
    .type   h264_pie_deblock_chroma, @function
h264_pie_deblock_chroma:
    entry   a1, 32
    addi a6, a4, 64
    ee.vld.128.ip q7, a6, -64               // FLIP
    sub a5, a2, a3
    sub a5, a5, a3
    ee.vld.128.xp q1, a5, a3
    ee.vld.128.xp q2, a5, a3
    ee.vld.128.xp q3, a5, a3
    ee.vld.128.xp q4, a5, a3
    ee.xorq q1, q1, q7
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    ee.xorq q4, q4, q7
    ee.vsubs.s8 q6, q2, q3
    ee.vsubs.s8 q7, q3, q2
    ee.vmax.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // ALPHA
    ee.vcmp.lt.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // BETA
    ee.vsubs.s8 q0, q1, q2
    ee.vsubs.s8 q5, q2, q1
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.vsubs.s8 q0, q4, q3
    ee.vsubs.s8 q5, q3, q4
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.vld.128.ip q0, a6, 48                // TC0
    ee.zero.q q5
    ee.vcmp.lt.s8 q5, q0, q5
    ee.notq q5, q5
    ee.andq q6, q6, q5
    ee.movi.32.a q6, a8, 0
    ee.movi.32.a q6, a9, 1
    ee.movi.32.a q6, a10, 2
    ee.movi.32.a q6, a11, 3
    or a8, a8, a9
    or a10, a10, a11
    or a8, a8, a10
    beqz a8, 9f
    ee.vld.128.ip q7, a6, 16                // C4
    ee.mov.s8.qacc q7
    ee.vmulas.s8.qacc q3, q7
    ee.vld.128.ip q7, a6, 16                // CM4
    ee.vmulas.s8.qacc q2, q7
    ee.vld.128.ip q5, a6, 16                // C1
    ee.vmulas.s8.qacc q1, q5
    ee.vld.128.ip q7, a6, -64               // CM1
    ee.vmulas.s8.qacc q4, q7
    ee.vadds.s8 q0, q0, q5
    movi.n a8, 3
    ee.srcmb.s8.qacc q5, a8, 0
    ee.vmin.s8 q5, q5, q0
    ee.zero.q q7
    ee.vsubs.s8 q7, q7, q0
    ee.vmax.s8 q5, q5, q7
    ee.andq q5, q5, q6
    ee.vadds.s8 q2, q2, q5
    ee.vsubs.s8 q3, q3, q5
    ee.vld.128.ip q7, a6, 0                 // FLIP
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    sub a5, a2, a3
    ee.vst.128.xp q2, a5, a3
    ee.vst.128.xp q3, a5, a3
    retw.n
9:
    movi.n a2, 0
    retw.n
    .size   h264_pie_deblock_chroma, .-h264_pie_deblock_chroma

// (pix, stride, params): chroma filter for bS 4, 16 samples along the edge
    .align  4
    .global h264_pie_deblock_chroma_strong
    .type   h264_pie_deblock_chroma_strong, @function
h264_pie_deblock_chroma_strong:
    entry   a1, 32
    addi a6, a4, 64
    ee.vld.128.ip q7, a6, -64               // FLIP
    sub a5, a2, a3
    sub a5, a5, a3
    ee.vld.128.xp q1, a5, a3
    ee.vld.128.xp q2, a5, a3
    ee.vld.128.xp q3, a5, a3
    ee.vld.128.xp q4, a5, a3
    ee.xorq q1, q1, q7
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    ee.xorq q4, q4, q7
    ee.vsubs.s8 q6, q2, q3
    ee.vsubs.s8 q7, q3, q2
    ee.vmax.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 16                // ALPHA
    ee.vcmp.lt.s8 q6, q6, q7
    ee.vld.128.ip q7, a6, 128               // BETA
    ee.vsubs.s8 q0, q1, q2
    ee.vsubs.s8 q5, q2, q1
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.vsubs.s8 q0, q4, q3
    ee.vsubs.s8 q5, q3, q4
    ee.vmax.s8 q0, q0, q5
    ee.vcmp.lt.s8 q0, q0, q7
    ee.andq q6, q6, q0
    ee.movi.32.a q6, a8, 0
    ee.movi.32.a q6, a9, 1
    ee.movi.32.a q6, a10, 2
    ee.movi.32.a q6, a11, 3
    or a8, a8, a9
    or a10, a10, a11
    or a8, a8, a10
    beqz a8, 9f
    ee.vld.128.ip q7, a6, -32               // C2
    ee.vld.128.ip q5, a6, -48               // C1
    movi.n a8, 2
    ee.mov.s8.qacc q7
    ee.vmulas.s8.qacc q1, q7
    ee.vmulas.s8.qacc q2, q5
    ee.vmulas.s8.qacc q4, q5
    ee.srcmb.s8.qacc q0, a8, 0
    ee.mov.s8.qacc q7
    ee.vmulas.s8.qacc q4, q7
    ee.vmulas.s8.qacc q3, q5
    ee.vmulas.s8.qacc q1, q5
    ee.srcmb.s8.qacc q5, a8, 0
    ee.xorq q0, q0, q2
    ee.andq q0, q0, q6
    ee.xorq q2, q2, q0
    ee.xorq q5, q5, q3
    ee.andq q5, q5, q6
    ee.xorq q3, q3, q5
    ee.vld.128.ip q7, a6, 0                 // FLIP
    ee.xorq q2, q2, q7
    ee.xorq q3, q3, q7
    sub a5, a2, a3
    ee.vst.128.xp q2, a5, a3
    ee.vst.128.xp q3, a5, a3
    retw.n
9:
    movi.n a2, 0
    retw.n
    .size   h264_pie_deblock_chroma_strong, .-h264_pie_deblock_chroma_strong

// (dst, a, b, stride): transposes 8 rows of 8 pixels at a and 8 at b to 8 rows of 16
    .align  4
    .global h264_pie_gather8x16
    .type   h264_pie_gather8x16, @function
h264_pie_gather8x16:
    entry   a1, 32
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q0, a6, 0
    ee.movi.32.q q0, a7, 1
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q0, a6, 2
    ee.movi.32.q q0, a7, 3
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q1, a6, 0
    ee.movi.32.q q1, a7, 1
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q1, a6, 2
    ee.movi.32.q q1, a7, 3
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q2, a6, 0
    ee.movi.32.q q2, a7, 1
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q2, a6, 2
    ee.movi.32.q q2, a7, 3
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q3, a6, 0
    ee.movi.32.q q3, a7, 1
    l32i.n a6, a3, 0
    l32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.q q3, a6, 2
    ee.movi.32.q q3, a7, 3
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q4, a6, 0
    ee.movi.32.q q4, a7, 1
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q4, a6, 2
    ee.movi.32.q q4, a7, 3
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q5, a6, 0
    ee.movi.32.q q5, a7, 1
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q5, a6, 2
    ee.movi.32.q q5, a7, 3
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q6, a6, 0
    ee.movi.32.q q6, a7, 1
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q6, a6, 2
    ee.movi.32.q q6, a7, 3
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q7, a6, 0
    ee.movi.32.q q7, a7, 1
    l32i.n a6, a4, 0
    l32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.q q7, a6, 2
    ee.movi.32.q q7, a7, 3
    ee.vzip.8 q0, q4
    ee.vzip.8 q1, q5
    ee.vzip.8 q2, q6
    ee.vzip.8 q3, q7
    ee.vzip.8 q0, q2
    ee.vzip.8 q4, q6
    ee.vzip.8 q1, q3
    ee.vzip.8 q5, q7
    ee.vzip.8 q0, q1
    ee.vzip.8 q2, q3
    ee.vzip.8 q4, q5
    ee.vzip.8 q6, q7
    ee.vzip.8 q0, q4
    ee.vzip.8 q1, q5
    ee.vzip.8 q2, q6
    ee.vzip.8 q3, q7
    ee.vst.128.ip q0, a2, 16
    ee.vst.128.ip q4, a2, 16
    ee.vst.128.ip q1, a2, 16
    ee.vst.128.ip q5, a2, 16
    ee.vst.128.ip q2, a2, 16
    ee.vst.128.ip q6, a2, 16
    ee.vst.128.ip q3, a2, 16
    ee.vst.128.ip q7, a2, 16
    retw.n
    .size   h264_pie_gather8x16, .-h264_pie_gather8x16

// (src, a, b, stride): the reverse of h264_pie_gather8x16
    .align  4
    .global h264_pie_scatter8x16
    .type   h264_pie_scatter8x16, @function
h264_pie_scatter8x16:
    entry   a1, 32
    ee.vld.128.ip q0, a2, 16
    ee.vld.128.ip q1, a2, 16
    ee.vld.128.ip q2, a2, 16
    ee.vld.128.ip q3, a2, 16
    ee.vld.128.ip q4, a2, 16
    ee.vld.128.ip q5, a2, 16
    ee.vld.128.ip q6, a2, 16
    ee.vld.128.ip q7, a2, 16
    ee.vzip.8 q0, q4
    ee.vzip.8 q1, q5
    ee.vzip.8 q2, q6
    ee.vzip.8 q3, q7
    ee.vzip.8 q0, q2
    ee.vzip.8 q4, q6
    ee.vzip.8 q1, q3
    ee.vzip.8 q5, q7
    ee.vzip.8 q0, q1
    ee.vzip.8 q2, q3
    ee.vzip.8 q4, q5
    ee.vzip.8 q6, q7
    ee.movi.32.a q0, a6, 0
    ee.movi.32.a q0, a7, 1
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q0, a6, 2
    ee.movi.32.a q0, a7, 3
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q1, a6, 0
    ee.movi.32.a q1, a7, 1
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q1, a6, 2
    ee.movi.32.a q1, a7, 3
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q2, a6, 0
    ee.movi.32.a q2, a7, 1
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q2, a6, 2
    ee.movi.32.a q2, a7, 3
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q3, a6, 0
    ee.movi.32.a q3, a7, 1
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q3, a6, 2
    ee.movi.32.a q3, a7, 3
    s32i.n a6, a3, 0
    s32i.n a7, a3, 4
    add.n a3, a3, a5
    ee.movi.32.a q4, a6, 0
    ee.movi.32.a q4, a7, 1
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q4, a6, 2
    ee.movi.32.a q4, a7, 3
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q5, a6, 0
    ee.movi.32.a q5, a7, 1
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q5, a6, 2
    ee.movi.32.a q5, a7, 3
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q6, a6, 0
    ee.movi.32.a q6, a7, 1
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q6, a6, 2
    ee.movi.32.a q6, a7, 3
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q7, a6, 0
    ee.movi.32.a q7, a7, 1
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    ee.movi.32.a q7, a6, 2
    ee.movi.32.a q7, a7, 3
    s32i.n a6, a4, 0
    s32i.n a7, a4, 4
    add.n a4, a4, a5
    retw.n
    .size   h264_pie_scatter8x16, .-h264_pie_scatter8x16

#endif  // CONFIG_IDF_TARGET_ESP32S3
