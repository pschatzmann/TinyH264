/*
 * ESP32-P4 PIE (128-bit SIMD) kernels: the ones of h264_pie.S, translated
 * instruction by instruction to the P4's instruction set, which is a close
 * relative of the ESP32-S3's. See there and h264_pie.h for what they do; a
 * change of one file belongs into the other one, too. This file assembles to
 * nothing on every other target.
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
 * Beware: the last operand of esp.srcmb.* is 1 here and 0 on the S3. On the P4
 * it selects saturation, and with 0 the result wraps around.
 *
 * Only a0-a5 and t3-t6 are used because the SIMD instructions can't address
 * the other caller-saved registers. Call from tasks only, never from an ISR.
 */
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif
#if defined(CONFIG_IDF_TARGET_ESP32P4)

// Constants. See h264_pie.h.
    .section .rodata.tinyh264_pie,"a"
    .balign 16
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

    .section .text.tinyh264_pie,"ax"

// (dst, src, src_stride, h, k): unaligned 32 pixels -> intermediate buffer
    .balign 4
    .global h264_pie_fetch32
    .type   h264_pie_fetch32, @function
h264_pie_fetch32:
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
    addi a2, a2, -32
1:
    esp.ld.128.usar.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.vld.128.xp q2, a1, a2
    esp.src.q q3, q0, q1
    esp.xorq q3, q3, q7
    esp.src.q q4, q1, q2
    esp.vst.128.ip q3, a0, 16
    esp.xorq q4, q4, q7
    esp.vst.128.ip q4, a0, 16
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_fetch32, .-h264_pie_fetch32

// (block, ref, ref_stride, h, k): sum of absolute differences, 16 pixels wide.
// Not a translation: unlike the S3, the P4 can compare and multiply unsigned
// bytes. |a - b| = max(a, b) - min(a, b)
    .balign 4
    .global h264_pie_sad16
    .type   h264_pie_sad16, @function
h264_pie_sad16:
    esp.vld.128.ip q6, a4, 0    // 1
    esp.zero.xacc
    addi a2, a2, -16
1:
    esp.ld.128.usar.ip q0, a1, 16
    esp.vld.128.xp q1, a1, a2
    esp.vld.128.ip q4, a0, 16
    esp.src.q q2, q0, q1
    addi    a3, a3, -1
    esp.vmax.u8 q3, q4, q2
    esp.vmin.u8 q5, q4, q2
    esp.vsub.u8 q3, q3, q5
    esp.vmulas.u8.xacc q3, q6
    bnez    a3, 1b
    esp.movx.r.xacc.l a0
    ret
    .size   h264_pie_sad16, .-h264_pie_sad16

// (dst, src, src_stride, h, k): unaligned 16 pixels -> intermediate buffer
    .balign 4
    .global h264_pie_fetch16
    .type   h264_pie_fetch16, @function
h264_pie_fetch16:
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
    addi a2, a2, -16
1:
    esp.ld.128.usar.ip q0, a1, 16
    esp.vld.128.xp q1, a1, a2
    esp.src.q q3, q0, q1
    esp.xorq q3, q3, q7
    esp.vst.128.ip q3, a0, 32
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_fetch16, .-h264_pie_fetch16

// (dst, src, src_stride, dst_stride, h): 16-pixel wide copy from unaligned source
    .balign 4
    .global h264_pie_copy16
    .type   h264_pie_copy16, @function
h264_pie_copy16:
    addi a2, a2, -16
1:
    esp.ld.128.usar.ip q0, a1, 16
    esp.vld.128.xp q1, a1, a2
    esp.src.q q2, q0, q1
    esp.vst.128.xp q2, a0, a3
    addi    a4, a4, -1
    bnez    a4, 1b
    ret
    .size   h264_pie_copy16, .-h264_pie_copy16

// (dst, src, src_stride, dst_stride, h): 8-pixel wide copy from unaligned source
    .balign 4
    .global h264_pie_copy8
    .type   h264_pie_copy8, @function
h264_pie_copy8:
    addi a2, a2, -16
1:
    esp.ld.128.usar.ip q0, a1, 16
    esp.vld.128.xp q1, a1, a2
    esp.src.q q2, q0, q1
    esp.vst.l.64.xp q2, a0, a3
    addi    a4, a4, -1
    bnez    a4, 1b
    ret
    .size   h264_pie_copy8, .-h264_pie_copy8

// (dst, src, h, k): horizontal luma filter, quarter position 1/4
    .balign 4
    .global h264_pie_h1
    .type   h264_pie_h1, @function
h264_pie_h1:
    esp.vld.128.ip q5, a3, 16
    esp.vld.128.ip q6, a3, 16
    esp.vld.128.ip q7, a3, 16
    esp.vld.128.ip q4, a3, 16
    li a5, 5
    li a4, 1
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc q0, q5
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.orq q2, q0, q0
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q5
    esp.srcmb.s8.qacc q3, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q3, q5
    esp.vmulas.s8.qacc q2, q5
    esp.srcmb.s8.qacc q3, a4, 1
    esp.vst.128.ip q3, a0, 32
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_h1, .-h264_pie_h1

// (dst, src, h, k): horizontal luma filter, quarter position 2/4
    .balign 4
    .global h264_pie_h2
    .type   h264_pie_h2, @function
h264_pie_h2:
    esp.vld.128.ip q5, a3, 16
    esp.vld.128.ip q6, a3, 16
    esp.vld.128.ip q7, a3, 16
    esp.vld.128.ip q4, a3, 16
    li a5, 5
    li a4, 1
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc q0, q5
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q5
    esp.srcmb.s8.qacc q3, a5, 1
    esp.vst.128.ip q3, a0, 32
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_h2, .-h264_pie_h2

// (dst, src, h, k): horizontal luma filter, quarter position 3/4
    .balign 4
    .global h264_pie_h3
    .type   h264_pie_h3, @function
h264_pie_h3:
    esp.vld.128.ip q5, a3, 16
    esp.vld.128.ip q6, a3, 16
    esp.vld.128.ip q7, a3, 16
    esp.vld.128.ip q4, a3, 16
    li a5, 5
    li a4, 1
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc q0, q5
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q7
    esp.orq q2, q0, q0
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q6
    esp.srci.2q q1, q0, 0
    esp.vmulas.s8.qacc q0, q5
    esp.srcmb.s8.qacc q3, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q3, q5
    esp.vmulas.s8.qacc q2, q5
    esp.srcmb.s8.qacc q3, a4, 1
    esp.vst.128.ip q3, a0, 32
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_h3, .-h264_pie_h3

// (dst, src, dst_stride, h, k): intermediate buffer -> unsigned pixels
    .balign 4
    .global h264_pie_out16
    .type   h264_pie_out16, @function
h264_pie_out16:
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
1:
    esp.vld.128.ip q0, a1, 32
    esp.xorq q0, q0, q7
    esp.vst.128.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_out16, .-h264_pie_out16

// (dst, src, dst_stride, h, k): intermediate buffer -> unsigned pixels
    .balign 4
    .global h264_pie_out8
    .type   h264_pie_out8, @function
h264_pie_out8:
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
1:
    esp.vld.128.ip q0, a1, 32
    esp.xorq q0, q0, q7
    esp.vst.l.64.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_out8, .-h264_pie_out8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 1/4
    .balign 4
    .global h264_pie_v1_16
    .type   h264_pie_v1_16, @function
h264_pie_v1_16:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q2, q5
    esp.srcmb.s8.qacc q0, t5, 1
    esp.xorq q0, q0, q1
    esp.vst.128.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v1_16, .-h264_pie_v1_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 2/4
    .balign 4
    .global h264_pie_v2_16
    .type   h264_pie_v2_16, @function
h264_pie_v2_16:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
    esp.xorq q0, q0, q1
    esp.vst.128.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v2_16, .-h264_pie_v2_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 3/4
    .balign 4
    .global h264_pie_v3_16
    .type   h264_pie_v3_16, @function
h264_pie_v3_16:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q3, q5
    esp.srcmb.s8.qacc q0, t5, 1
    esp.xorq q0, q0, q1
    esp.vst.128.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v3_16, .-h264_pie_v3_16

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 1/4
    .balign 4
    .global h264_pie_v1_8
    .type   h264_pie_v1_8, @function
h264_pie_v1_8:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q2, q5
    esp.srcmb.s8.qacc q0, t5, 1
    esp.xorq q0, q0, q1
    esp.vst.l.64.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v1_8, .-h264_pie_v1_8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 2/4
    .balign 4
    .global h264_pie_v2_8
    .type   h264_pie_v2_8, @function
h264_pie_v2_8:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
    esp.xorq q0, q0, q1
    esp.vst.l.64.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v2_8, .-h264_pie_v2_8

// (dst, src, dst_stride, h, k): vertical luma filter, quarter position 3/4
    .balign 4
    .global h264_pie_v3_8
    .type   h264_pie_v3_8, @function
h264_pie_v3_8:
    esp.vld.128.ip q5, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q4, a4, 16
    li a5, 5
    li t3, 32
    li t4, -128
    li t5, 1
1:
    esp.vld.128.xp q0, a1, t3
    esp.vld.128.xp q1, a1, t3
    esp.mov.s8.qacc q4
    esp.vmulas.s8.qacc.ld.xp q2, a1, t3, q0, q5
    esp.vmulas.s8.qacc.ld.xp q3, a1, t3, q1, q6
    esp.vmulas.s8.qacc.ld.xp q0, a1, t3, q2, q7
    esp.vmulas.s8.qacc.ld.xp q1, a1, t4, q3, q7
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q1, a4, 0
    esp.srcmb.s8.qacc q0, a5, 1
// average with the neighboring full pixel
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q3, q5
    esp.srcmb.s8.qacc q0, t5, 1
    esp.xorq q0, q0, q1
    esp.vst.l.64.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_v3_8, .-h264_pie_v3_8

// (dst, src, dst_stride, h, k): dst = average(dst, src), src stride 16
    .balign 4
    .global h264_pie_avg16
    .type   h264_pie_avg16, @function
h264_pie_avg16:
    esp.vld.128.ip q5, a4, 0
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
    li a5, 1
1:
    esp.vld.128.ip q0, a0, 0
    esp.vld.128.ip q1, a1, 16
    esp.xorq q0, q0, q7
    esp.mov.s8.qacc q5
    esp.xorq q1, q1, q7
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q1, q5
    esp.srcmb.s8.qacc q0, a5, 1
    esp.xorq q0, q0, q7
    esp.vst.128.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_avg16, .-h264_pie_avg16

// (dst, src, dst_stride, h, k): dst = average(dst, src), src stride 16
    .balign 4
    .global h264_pie_avg8
    .type   h264_pie_avg8, @function
h264_pie_avg8:
    esp.vld.128.ip q5, a4, 0
    addi a5, a4, 64
    esp.vld.128.ip q7, a5, 0
    li a5, 1
1:
    esp.vld.l.64.ip q0, a0, 0
    esp.vld.128.ip q1, a1, 16
    esp.xorq q0, q0, q7
    esp.mov.s8.qacc q5
    esp.xorq q1, q1, q7
    esp.vmulas.s8.qacc q0, q5
    esp.vmulas.s8.qacc q1, q5
    esp.srcmb.s8.qacc q0, a5, 1
    esp.xorq q0, q0, q7
    esp.vst.l.64.xp q0, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_avg8, .-h264_pie_avg8

// (tmp, src, rows, k): horizontal 6-tap sums, 8 columns, int16, not rounded. src holds plain unsigned pixels
    .balign 4
    .global h264_pie_jh8
    .type   h264_pie_jh8, @function
h264_pie_jh8:
    esp.vld.128.ip q7, a3, 0
    li a5, 0
1:
    esp.vld.128.ip q0, a1, 32
    esp.zero.q q1
    esp.vzip.8 q0, q1
    esp.zero.qacc 
    esp.vsmulas.s16.qacc q0, q7, 0
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 1
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 2
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 2
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 1
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 0
    esp.srcmb.s16.qacc q2, a5, 1
    esp.vst.128.ip q2, a0, 16
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_jh8, .-h264_pie_jh8

// (tmp, src, rows, k): same for 16 columns. Columns 8..15 go to tmp + 336 (= 21 rows x 16 bytes)
    .balign 4
    .global h264_pie_jh16
    .type   h264_pie_jh16, @function
h264_pie_jh16:
    esp.vld.128.ip q7, a3, 0
    li a5, 0
    li a4, 336
    add a4, a0, a4
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q2, a1, 16
    esp.zero.q q1
    esp.zero.q q3
    esp.vzip.8 q0, q1
    esp.vzip.8 q2, q3
    esp.orq q4, q1, q1
    esp.zero.qacc 
    esp.vsmulas.s16.qacc q0, q7, 0
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 1
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 2
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 2
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 1
    esp.srci.2q q1, q0, 1
    esp.vsmulas.s16.qacc q0, q7, 0
    esp.srcmb.s16.qacc q5, a5, 1
    esp.vst.128.ip q5, a0, 16
    esp.zero.qacc 
    esp.vsmulas.s16.qacc q4, q7, 0
    esp.srci.2q q2, q4, 1
    esp.vsmulas.s16.qacc q4, q7, 1
    esp.srci.2q q2, q4, 1
    esp.vsmulas.s16.qacc q4, q7, 2
    esp.srci.2q q2, q4, 1
    esp.vsmulas.s16.qacc q4, q7, 2
    esp.srci.2q q2, q4, 1
    esp.vsmulas.s16.qacc q4, q7, 1
    esp.srci.2q q2, q4, 1
    esp.vsmulas.s16.qacc q4, q7, 0
    esp.srcmb.s16.qacc q5, a5, 1
    esp.vst.128.ip q5, a4, 16
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_jh16, .-h264_pie_jh16

// (dst, tmp, dst_stride, h, k): vertical 6-tap over the sums of jh8/jh16: center position "j", 8 columns, unsigned pixels
    .balign 4
    .global h264_pie_jv8
    .type   h264_pie_jv8, @function
h264_pie_jv8:
    esp.vld.128.ip q7, a4, 16
    esp.vld.128.ip q6, a4, 16
    esp.vld.128.ip q5, a4, 16
    esp.zero.q q4
    li a5, 10
    li t3, -80
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.mov.s16.qacc q6
    esp.vsmulas.s16.qacc.ld.incp q2, a1, q0, q7, 0
    esp.vsmulas.s16.qacc.ld.incp q3, a1, q1, q7, 1
    esp.vsmulas.s16.qacc.ld.incp q0, a1, q2, q7, 2
    esp.vsmulas.s16.qacc.ld.incp q1, a1, q3, q7, 2
    esp.vsmulas.s16.qacc q0, q7, 1
    esp.vsmulas.s16.qacc q1, q7, 0
    add a1, a1, t3
    esp.srcmb.s16.qacc q2, a5, 1
    esp.vmin.s16 q2, q2, q5
    esp.vmax.s16 q2, q2, q4
    esp.vunzip.8 q2, q3
    esp.vst.l.64.xp q2, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_jv8, .-h264_pie_jv8

// (dst, src, dst_stride, h, w): bilinear chroma, 8 columns; w = int8 {A, B, C, D weights, 32, -128}. Reads h + 1 rows of 9 pixels
    .balign 4
    .global h264_pie_chroma8
    .type   h264_pie_chroma8, @function
h264_pie_chroma8:
    esp.vldbc.8.ip q4, a4, 1
    esp.vldbc.8.ip q5, a4, 1
    esp.vldbc.8.ip q6, a4, 1
    esp.vldbc.8.ip q7, a4, 1
    addi t3, a4, 1
    li a5, 6
    esp.vld.128.ip q0, a1, 32
    esp.orq q1, q0, q0
    esp.zero.q q3
    esp.srci.2q q3, q1, 0
1:
    esp.vldbc.8.ip q3, a4, 0
    esp.vld.128.ip q2, a1, 32
    esp.mov.s8.qacc q3
    esp.vmulas.s8.qacc q0, q4
    esp.vmulas.s8.qacc q1, q5
    esp.orq q0, q2, q2
    esp.orq q1, q2, q2
    esp.srci.2q q3, q1, 0
    esp.vmulas.s8.qacc q0, q6
    esp.vmulas.s8.qacc q1, q7
    esp.vldbc.8.ip q3, t3, 0
    esp.srcmb.s8.qacc q2, a5, 1
    esp.xorq q2, q2, q3
    esp.vst.l.64.xp q2, a0, a2
    addi    a3, a3, -1
    bnez    a3, 1b
    ret
    .size   h264_pie_chroma8, .-h264_pie_chroma8

// (dst, src, blocks): copies blocks of 64 bytes, both aligned, upwards
    .balign 4
    .global h264_pie_copy_blocks64
    .type   h264_pie_copy_blocks64, @function
h264_pie_copy_blocks64:
1:
    esp.vld.128.ip q0, a1, 16
    esp.vld.128.ip q1, a1, 16
    esp.vld.128.ip q2, a1, 16
    esp.vld.128.ip q3, a1, 16
    esp.vst.128.ip q0, a0, 16
    esp.vst.128.ip q1, a0, 16
    esp.vst.128.ip q2, a0, 16
    esp.vst.128.ip q3, a0, 16
    addi    a2, a2, -1
    bnez    a2, 1b
    ret
    .size   h264_pie_copy_blocks64, .-h264_pie_copy_blocks64

// ---- Deblocking ------------------------------------------------------------
// pix is the first sample after the edge (q0), the rows across the edge are
// `stride` apart and aligned. params is a PieDeblockParams (h264_pie.h). The
// pixels are made signed by flipping the top bit, which cancels out in all
// sums. The filters return 0 if there was nothing to change. |a - b| saturates at 127, so the thresholds must not be above that.

// (pix, stride, params): luma filter for bS 1..3, 16 samples along the edge
    .balign 4
    .global h264_pie_deblock_luma
    .type   h264_pie_deblock_luma, @function
h264_pie_deblock_luma:
    addi a4, a2, 64
    esp.vld.128.ip q7, a4, 112  // FLIP
    sub a3, a0, a1
    sub a3, a3, a1
    sub a3, a3, a1
    esp.vld.128.xp q0, a3, a1
    esp.vld.128.xp q1, a3, a1
    esp.vld.128.xp q2, a3, a1
    esp.vld.128.xp q3, a3, a1
    esp.vld.128.xp q4, a3, a1
    esp.vld.128.xp q5, a3, a1
    esp.xorq q0, q0, q7
    esp.xorq q1, q1, q7
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    esp.xorq q4, q4, q7
    esp.xorq q5, q5, q7
    esp.vst.128.ip q0, a4, 80  // T0
    esp.vst.128.ip q5, a4, -256  // T5
    esp.vsub.s8 q6, q2, q3
    esp.vsub.s8 q7, q3, q2
    esp.vmax.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // ALPHA
    esp.vcmp.lt.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // BETA
    esp.vsub.s8 q0, q1, q2
    esp.vsub.s8 q5, q2, q1
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.vsub.s8 q0, q4, q3
    esp.vsub.s8 q5, q3, q4
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.vld.128.ip q0, a4, 240  // TC0
    esp.zero.q q5
    esp.vcmp.lt.s8 q5, q0, q5
    esp.notq q5, q5
    esp.andq q6, q6, q5
    esp.movi.32.a q6, t3, 0
    esp.movi.32.a q6, t4, 1
    esp.movi.32.a q6, t5, 2
    esp.movi.32.a q6, t6, 3
    or t3, t3, t4
    or t5, t5, t6
    or t3, t3, t5
    beqz t3, 9f
    esp.vst.128.ip q6, a4, -96  // T6
    esp.vld.128.ip q0, a4, 80  // T0
    esp.vsub.s8 q5, q0, q2
    esp.vsub.s8 q0, q2, q0
    esp.vmax.s8 q5, q5, q0
    esp.vcmp.lt.s8 q5, q5, q7
    esp.vld.128.ip q0, a4, 16  // T5
    esp.vsub.s8 q6, q0, q3
    esp.vsub.s8 q0, q3, q0
    esp.vmax.s8 q6, q6, q0
    esp.vcmp.lt.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // T6
    esp.andq q5, q5, q7
    esp.andq q6, q6, q7
    esp.vst.128.ip q5, a4, 16  // T7
    esp.vst.128.ip q6, a4, -272  // T8
    esp.vld.128.ip q0, a4, 48  // TC0
    esp.vsub.s8 q0, q0, q5
    esp.vsub.s8 q0, q0, q6
    esp.vld.128.ip q5, a4, 16  // C4
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q3, q5
    esp.vld.128.ip q6, a4, 16  // CM4
    esp.vmulas.s8.qacc q2, q6
    esp.vld.128.ip q5, a4, 16  // C1
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q6, a4, 192  // CM1
    esp.vmulas.s8.qacc q4, q6
    li t3, 3
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vmin.s8 q5, q5, q0
    esp.zero.q q6
    esp.vsub.s8 q6, q6, q0
    esp.vmax.s8 q5, q5, q6
    esp.andq q5, q5, q7
    esp.vst.128.ip q5, a4, -208  // T9
    li t3, 2
    esp.vld.128.ip q5, a4, 32  // C1
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q2, q5
    esp.vmulas.s8.qacc q3, q5
    esp.vld.128.ip q6, a4, 32  // C2
    esp.vld.128.ip q0, a4, -80  // T0
    esp.vmulas.s8.qacc q0, q6
    esp.vld.128.ip q6, a4, -64  // CM4
    esp.vmulas.s8.qacc q1, q6
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q0, a4, 256  // TC0
    esp.vmin.s8 q5, q5, q0
    esp.zero.q q6
    esp.vsub.s8 q6, q6, q0
    esp.vmax.s8 q5, q5, q6
    esp.vld.128.ip q7, a4, -176  // T7
    esp.andq q5, q5, q7
    esp.vadd.s8 q1, q1, q5
    esp.vld.128.ip q5, a4, 32  // C1
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q2, q5
    esp.vmulas.s8.qacc q3, q5
    esp.vld.128.ip q6, a4, 112  // C2
    esp.vld.128.ip q0, a4, -160  // T5
    esp.vmulas.s8.qacc q0, q6
    esp.vld.128.ip q6, a4, -64  // CM4
    esp.vmulas.s8.qacc q4, q6
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q0, a4, 272  // TC0
    esp.vmin.s8 q5, q5, q0
    esp.zero.q q6
    esp.vsub.s8 q6, q6, q0
    esp.vmax.s8 q5, q5, q6
    esp.vld.128.ip q7, a4, 16  // T8
    esp.andq q5, q5, q7
    esp.vadd.s8 q4, q4, q5
    esp.vld.128.ip q5, a4, -256  // T9
    esp.vadd.s8 q2, q2, q5
    esp.vsub.s8 q3, q3, q5
    esp.vld.128.ip q7, a4, 0  // FLIP
    esp.xorq q1, q1, q7
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    esp.xorq q4, q4, q7
    sub a3, a0, a1
    sub a3, a3, a1
    esp.vst.128.xp q1, a3, a1
    esp.vst.128.xp q2, a3, a1
    esp.vst.128.xp q3, a3, a1
    esp.vst.128.xp q4, a3, a1
    ret
9:
    li a0, 0
    ret
    .size   h264_pie_deblock_luma, .-h264_pie_deblock_luma

// (pix, stride, params): luma filter for bS 4, 16 samples along the edge
    .balign 4
    .global h264_pie_deblock_luma_strong
    .type   h264_pie_deblock_luma_strong, @function
h264_pie_deblock_luma_strong:
    addi a4, a2, 64
    esp.vld.128.ip q7, a4, 272  // FLIP
    slli a3, a1, 2
    sub a3, a0, a3
    esp.vld.128.xp q0, a3, a1
    esp.vld.128.xp q1, a3, a1
    esp.vld.128.xp q2, a3, a1
    esp.vld.128.xp q3, a3, a1
    esp.xorq q0, q0, q7
    esp.xorq q1, q1, q7
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    esp.vst.128.ip q0, a4, -160  // T10
    esp.vst.128.ip q1, a4, 16  // T0
    esp.vst.128.ip q2, a4, 16  // T1
    esp.vst.128.ip q3, a4, 16  // T2
    esp.vld.128.xp q4, a3, a1
    esp.vld.128.xp q5, a3, a1
    esp.vld.128.xp q6, a3, a1
    esp.vld.128.xp q0, a3, a1
    esp.xorq q4, q4, q7
    esp.xorq q5, q5, q7
    esp.xorq q6, q6, q7
    esp.xorq q0, q0, q7
    esp.vst.128.ip q4, a4, 16  // T3
    esp.vst.128.ip q5, a4, 16  // T4
    esp.vst.128.ip q6, a4, 96  // T5
    esp.vst.128.ip q0, a4, -32  // T11
    esp.vsub.s8 q0, q3, q4
    esp.vsub.s8 q7, q4, q3
    esp.vmax.s8 q0, q0, q7
    esp.vst.128.ip q0, a4, -304  // T9
    esp.vsub.s8 q0, q1, q3
    esp.vsub.s8 q1, q3, q1
    esp.vmax.s8 q1, q1, q0
    esp.vsub.s8 q0, q6, q4
    esp.vsub.s8 q6, q4, q6
    esp.vmax.s8 q6, q6, q0
    esp.vsub.s8 q0, q2, q3
    esp.vsub.s8 q7, q3, q2
    esp.vmax.s8 q0, q0, q7
    esp.vsub.s8 q2, q5, q4
    esp.vsub.s8 q7, q4, q5
    esp.vmax.s8 q2, q2, q7
    esp.vld.128.ip q7, a4, 304  // BETA
    esp.vcmp.lt.s8 q0, q0, q7
    esp.vcmp.lt.s8 q1, q1, q7
    esp.vcmp.lt.s8 q2, q2, q7
    esp.vcmp.lt.s8 q6, q6, q7
    esp.andq q0, q0, q2
    esp.vld.128.ip q7, a4, -320  // T9
    esp.vld.128.ip q2, a4, 272  // ALPHA
    esp.vcmp.lt.s8 q2, q7, q2
    esp.andq q0, q0, q2
    esp.movi.32.a q0, t3, 0
    esp.movi.32.a q0, t4, 1
    esp.movi.32.a q0, t5, 2
    esp.movi.32.a q0, t6, 3
    or t3, t3, t4
    or t5, t5, t6
    or t3, t3, t5
    beqz t3, 9f
    esp.vst.128.ip q0, a4, -224  // T6
    esp.vld.128.ip q2, a4, 240  // SC
    esp.vcmp.lt.s8 q2, q7, q2
    esp.andq q2, q2, q0
    esp.andq q1, q1, q2
    esp.andq q6, q6, q2
    esp.vst.128.ip q1, a4, 16  // T7
    esp.vst.128.ip q6, a4, -128  // T8
    esp.vld.128.ip q0, a4, 16  // T0
    esp.vld.128.ip q1, a4, 16  // T1
    esp.vld.128.ip q2, a4, 16  // T2
    esp.vld.128.ip q3, a4, 16  // T3
    esp.vld.128.ip q4, a4, -96  // T4
    esp.vld.128.ip q6, a4, -32  // C2
    esp.vld.128.ip q7, a4, 160  // C1
    li t3, 2
    esp.mov.s8.qacc q6
    esp.vmulas.s8.qacc q1, q6
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q4, q7
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q7, a4, -192  // T6
    esp.xorq q5, q5, q2
    esp.andq q5, q5, q7
    esp.xorq q5, q5, q2
    esp.vld.128.ip q7, a4, 32  // C4
    esp.mov.s8.qacc q7
    esp.vmulas.s8.qacc q1, q6
    esp.vmulas.s8.qacc q2, q6
    esp.vmulas.s8.qacc q3, q6
    esp.vld.128.ip q7, a4, 176  // C1
    esp.vmulas.s8.qacc q0, q7
    esp.vmulas.s8.qacc q4, q7
    li t4, 3
    esp.srcmb.s8.qacc q4, t4, 1
    esp.vld.128.ip q7, a4, 80  // T7
    esp.xorq q4, q4, q5
    esp.andq q4, q4, q7
    esp.xorq q5, q5, q4
    esp.vst.128.ip q5, a4, -256  // T12
    esp.mov.s8.qacc q6
    esp.vld.128.ip q7, a4, 176  // C1
    esp.vmulas.s8.qacc q0, q7
    esp.vmulas.s8.qacc q1, q7
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q3, q7
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q4, a4, 96  // T7
    esp.xorq q5, q5, q1
    esp.andq q5, q5, q4
    esp.xorq q5, q5, q1
    esp.vst.128.ip q5, a4, -304  // T13
    esp.vld.128.ip q5, a4, 256  // C4
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q1, q7
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q3, q7
    esp.vld.128.ip q5, a4, -176  // T10
    esp.vmulas.s8.qacc q5, q6
    esp.vld.128.ip q5, a4, 224  // C3
    esp.vmulas.s8.qacc q0, q5
    esp.srcmb.s8.qacc q5, t4, 1
    esp.xorq q5, q5, q0
    esp.andq q5, q5, q4
    esp.xorq q5, q5, q0
    esp.vld.128.ip q6, a4, -16  // T13
    esp.vld.128.ip q4, a4, -304  // T12
    esp.vld.128.ip q7, a4, 192  // FLIP
    esp.xorq q4, q4, q7
    esp.xorq q5, q5, q7
    esp.xorq q6, q6, q7
    sub a3, a0, a1
    sub a3, a3, a1
    sub a3, a3, a1
    esp.vst.128.xp q5, a3, a1
    esp.vst.128.xp q6, a3, a1
    esp.vst.128.xp q4, a3, a1
    esp.vld.128.ip q0, a4, -16  // T5
    esp.vld.128.ip q1, a4, -16  // T4
    esp.vld.128.ip q2, a4, -16  // T3
    esp.vld.128.ip q3, a4, -16  // T2
    esp.vld.128.ip q4, a4, -48  // T1
    esp.vld.128.ip q6, a4, -32  // C2
    esp.vld.128.ip q7, a4, 160  // C1
    li t3, 2
    esp.mov.s8.qacc q6
    esp.vmulas.s8.qacc q1, q6
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q4, q7
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q7, a4, -192  // T6
    esp.xorq q5, q5, q2
    esp.andq q5, q5, q7
    esp.xorq q5, q5, q2
    esp.vld.128.ip q7, a4, 32  // C4
    esp.mov.s8.qacc q7
    esp.vmulas.s8.qacc q1, q6
    esp.vmulas.s8.qacc q2, q6
    esp.vmulas.s8.qacc q3, q6
    esp.vld.128.ip q7, a4, 192  // C1
    esp.vmulas.s8.qacc q0, q7
    esp.vmulas.s8.qacc q4, q7
    li t4, 3
    esp.srcmb.s8.qacc q4, t4, 1
    esp.vld.128.ip q7, a4, 64  // T8
    esp.xorq q4, q4, q5
    esp.andq q4, q4, q7
    esp.xorq q5, q5, q4
    esp.vst.128.ip q5, a4, -256  // T12
    esp.mov.s8.qacc q6
    esp.vld.128.ip q7, a4, 192  // C1
    esp.vmulas.s8.qacc q0, q7
    esp.vmulas.s8.qacc q1, q7
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q3, q7
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vld.128.ip q4, a4, 80  // T8
    esp.xorq q5, q5, q1
    esp.andq q5, q5, q4
    esp.xorq q5, q5, q1
    esp.vst.128.ip q5, a4, -304  // T13
    esp.vld.128.ip q5, a4, 272  // C4
    esp.mov.s8.qacc q5
    esp.vmulas.s8.qacc q1, q7
    esp.vmulas.s8.qacc q2, q7
    esp.vmulas.s8.qacc q3, q7
    esp.vld.128.ip q5, a4, -192  // T11
    esp.vmulas.s8.qacc q5, q6
    esp.vld.128.ip q5, a4, 224  // C3
    esp.vmulas.s8.qacc q0, q5
    esp.srcmb.s8.qacc q5, t4, 1
    esp.xorq q5, q5, q0
    esp.andq q5, q5, q4
    esp.xorq q5, q5, q0
    esp.vld.128.ip q6, a4, -16  // T13
    esp.vld.128.ip q4, a4, -304  // T12
    esp.vld.128.ip q7, a4, 0  // FLIP
    esp.xorq q4, q4, q7
    esp.xorq q5, q5, q7
    esp.xorq q6, q6, q7
    mv a3, a0
    esp.vst.128.xp q4, a3, a1
    esp.vst.128.xp q6, a3, a1
    esp.vst.128.xp q5, a3, a1
    ret
9:
    li a0, 0
    ret
    .size   h264_pie_deblock_luma_strong, .-h264_pie_deblock_luma_strong

// (pix, stride, params): chroma filter for bS 1..3, 16 samples along the edge
    .balign 4
    .global h264_pie_deblock_chroma
    .type   h264_pie_deblock_chroma, @function
h264_pie_deblock_chroma:
    addi a4, a2, 64
    esp.vld.128.ip q7, a4, -64  // FLIP
    sub a3, a0, a1
    sub a3, a3, a1
    esp.vld.128.xp q1, a3, a1
    esp.vld.128.xp q2, a3, a1
    esp.vld.128.xp q3, a3, a1
    esp.vld.128.xp q4, a3, a1
    esp.xorq q1, q1, q7
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    esp.xorq q4, q4, q7
    esp.vsub.s8 q6, q2, q3
    esp.vsub.s8 q7, q3, q2
    esp.vmax.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // ALPHA
    esp.vcmp.lt.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // BETA
    esp.vsub.s8 q0, q1, q2
    esp.vsub.s8 q5, q2, q1
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.vsub.s8 q0, q4, q3
    esp.vsub.s8 q5, q3, q4
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.vld.128.ip q0, a4, 48  // TC0
    esp.zero.q q5
    esp.vcmp.lt.s8 q5, q0, q5
    esp.notq q5, q5
    esp.andq q6, q6, q5
    esp.movi.32.a q6, t3, 0
    esp.movi.32.a q6, t4, 1
    esp.movi.32.a q6, t5, 2
    esp.movi.32.a q6, t6, 3
    or t3, t3, t4
    or t5, t5, t6
    or t3, t3, t5
    beqz t3, 9f
    esp.vld.128.ip q7, a4, 16  // C4
    esp.mov.s8.qacc q7
    esp.vmulas.s8.qacc q3, q7
    esp.vld.128.ip q7, a4, 16  // CM4
    esp.vmulas.s8.qacc q2, q7
    esp.vld.128.ip q5, a4, 16  // C1
    esp.vmulas.s8.qacc q1, q5
    esp.vld.128.ip q7, a4, -64  // CM1
    esp.vmulas.s8.qacc q4, q7
    esp.vadd.s8 q0, q0, q5
    li t3, 3
    esp.srcmb.s8.qacc q5, t3, 1
    esp.vmin.s8 q5, q5, q0
    esp.zero.q q7
    esp.vsub.s8 q7, q7, q0
    esp.vmax.s8 q5, q5, q7
    esp.andq q5, q5, q6
    esp.vadd.s8 q2, q2, q5
    esp.vsub.s8 q3, q3, q5
    esp.vld.128.ip q7, a4, 0  // FLIP
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    sub a3, a0, a1
    esp.vst.128.xp q2, a3, a1
    esp.vst.128.xp q3, a3, a1
    ret
9:
    li a0, 0
    ret
    .size   h264_pie_deblock_chroma, .-h264_pie_deblock_chroma

// (pix, stride, params): chroma filter for bS 4, 16 samples along the edge
    .balign 4
    .global h264_pie_deblock_chroma_strong
    .type   h264_pie_deblock_chroma_strong, @function
h264_pie_deblock_chroma_strong:
    addi a4, a2, 64
    esp.vld.128.ip q7, a4, -64  // FLIP
    sub a3, a0, a1
    sub a3, a3, a1
    esp.vld.128.xp q1, a3, a1
    esp.vld.128.xp q2, a3, a1
    esp.vld.128.xp q3, a3, a1
    esp.vld.128.xp q4, a3, a1
    esp.xorq q1, q1, q7
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    esp.xorq q4, q4, q7
    esp.vsub.s8 q6, q2, q3
    esp.vsub.s8 q7, q3, q2
    esp.vmax.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 16  // ALPHA
    esp.vcmp.lt.s8 q6, q6, q7
    esp.vld.128.ip q7, a4, 128  // BETA
    esp.vsub.s8 q0, q1, q2
    esp.vsub.s8 q5, q2, q1
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.vsub.s8 q0, q4, q3
    esp.vsub.s8 q5, q3, q4
    esp.vmax.s8 q0, q0, q5
    esp.vcmp.lt.s8 q0, q0, q7
    esp.andq q6, q6, q0
    esp.movi.32.a q6, t3, 0
    esp.movi.32.a q6, t4, 1
    esp.movi.32.a q6, t5, 2
    esp.movi.32.a q6, t6, 3
    or t3, t3, t4
    or t5, t5, t6
    or t3, t3, t5
    beqz t3, 9f
    esp.vld.128.ip q7, a4, -32  // C2
    esp.vld.128.ip q5, a4, -48  // C1
    li t3, 2
    esp.mov.s8.qacc q7
    esp.vmulas.s8.qacc q1, q7
    esp.vmulas.s8.qacc q2, q5
    esp.vmulas.s8.qacc q4, q5
    esp.srcmb.s8.qacc q0, t3, 1
    esp.mov.s8.qacc q7
    esp.vmulas.s8.qacc q4, q7
    esp.vmulas.s8.qacc q3, q5
    esp.vmulas.s8.qacc q1, q5
    esp.srcmb.s8.qacc q5, t3, 1
    esp.xorq q0, q0, q2
    esp.andq q0, q0, q6
    esp.xorq q2, q2, q0
    esp.xorq q5, q5, q3
    esp.andq q5, q5, q6
    esp.xorq q3, q3, q5
    esp.vld.128.ip q7, a4, 0  // FLIP
    esp.xorq q2, q2, q7
    esp.xorq q3, q3, q7
    sub a3, a0, a1
    esp.vst.128.xp q2, a3, a1
    esp.vst.128.xp q3, a3, a1
    ret
9:
    li a0, 0
    ret
    .size   h264_pie_deblock_chroma_strong, .-h264_pie_deblock_chroma_strong

// (dst, a, b, stride): transposes 8 rows of 8 pixels at a and 8 at b to 8 rows of 16
    .balign 4
    .global h264_pie_gather8x16
    .type   h264_pie_gather8x16, @function
h264_pie_gather8x16:
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q0, a4, 0
    esp.movi.32.q q0, a5, 1
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q0, a4, 2
    esp.movi.32.q q0, a5, 3
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q1, a4, 0
    esp.movi.32.q q1, a5, 1
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q1, a4, 2
    esp.movi.32.q q1, a5, 3
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q2, a4, 0
    esp.movi.32.q q2, a5, 1
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q2, a4, 2
    esp.movi.32.q q2, a5, 3
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q3, a4, 0
    esp.movi.32.q q3, a5, 1
    lw a4, 0(a1)
    lw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.q q3, a4, 2
    esp.movi.32.q q3, a5, 3
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q4, a4, 0
    esp.movi.32.q q4, a5, 1
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q4, a4, 2
    esp.movi.32.q q4, a5, 3
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q5, a4, 0
    esp.movi.32.q q5, a5, 1
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q5, a4, 2
    esp.movi.32.q q5, a5, 3
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q6, a4, 0
    esp.movi.32.q q6, a5, 1
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q6, a4, 2
    esp.movi.32.q q6, a5, 3
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q7, a4, 0
    esp.movi.32.q q7, a5, 1
    lw a4, 0(a2)
    lw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.q q7, a4, 2
    esp.movi.32.q q7, a5, 3
    esp.vzip.8 q0, q4
    esp.vzip.8 q1, q5
    esp.vzip.8 q2, q6
    esp.vzip.8 q3, q7
    esp.vzip.8 q0, q2
    esp.vzip.8 q4, q6
    esp.vzip.8 q1, q3
    esp.vzip.8 q5, q7
    esp.vzip.8 q0, q1
    esp.vzip.8 q2, q3
    esp.vzip.8 q4, q5
    esp.vzip.8 q6, q7
    esp.vzip.8 q0, q4
    esp.vzip.8 q1, q5
    esp.vzip.8 q2, q6
    esp.vzip.8 q3, q7
    esp.vst.128.ip q0, a0, 16
    esp.vst.128.ip q4, a0, 16
    esp.vst.128.ip q1, a0, 16
    esp.vst.128.ip q5, a0, 16
    esp.vst.128.ip q2, a0, 16
    esp.vst.128.ip q6, a0, 16
    esp.vst.128.ip q3, a0, 16
    esp.vst.128.ip q7, a0, 16
    ret
    .size   h264_pie_gather8x16, .-h264_pie_gather8x16

// (src, a, b, stride): the reverse of h264_pie_gather8x16
    .balign 4
    .global h264_pie_scatter8x16
    .type   h264_pie_scatter8x16, @function
h264_pie_scatter8x16:
    esp.vld.128.ip q0, a0, 16
    esp.vld.128.ip q1, a0, 16
    esp.vld.128.ip q2, a0, 16
    esp.vld.128.ip q3, a0, 16
    esp.vld.128.ip q4, a0, 16
    esp.vld.128.ip q5, a0, 16
    esp.vld.128.ip q6, a0, 16
    esp.vld.128.ip q7, a0, 16
    esp.vzip.8 q0, q4
    esp.vzip.8 q1, q5
    esp.vzip.8 q2, q6
    esp.vzip.8 q3, q7
    esp.vzip.8 q0, q2
    esp.vzip.8 q4, q6
    esp.vzip.8 q1, q3
    esp.vzip.8 q5, q7
    esp.vzip.8 q0, q1
    esp.vzip.8 q2, q3
    esp.vzip.8 q4, q5
    esp.vzip.8 q6, q7
    esp.movi.32.a q0, a4, 0
    esp.movi.32.a q0, a5, 1
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q0, a4, 2
    esp.movi.32.a q0, a5, 3
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q1, a4, 0
    esp.movi.32.a q1, a5, 1
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q1, a4, 2
    esp.movi.32.a q1, a5, 3
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q2, a4, 0
    esp.movi.32.a q2, a5, 1
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q2, a4, 2
    esp.movi.32.a q2, a5, 3
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q3, a4, 0
    esp.movi.32.a q3, a5, 1
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q3, a4, 2
    esp.movi.32.a q3, a5, 3
    sw a4, 0(a1)
    sw a5, 4(a1)
    add a1, a1, a3
    esp.movi.32.a q4, a4, 0
    esp.movi.32.a q4, a5, 1
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q4, a4, 2
    esp.movi.32.a q4, a5, 3
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q5, a4, 0
    esp.movi.32.a q5, a5, 1
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q5, a4, 2
    esp.movi.32.a q5, a5, 3
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q6, a4, 0
    esp.movi.32.a q6, a5, 1
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q6, a4, 2
    esp.movi.32.a q6, a5, 3
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q7, a4, 0
    esp.movi.32.a q7, a5, 1
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    esp.movi.32.a q7, a4, 2
    esp.movi.32.a q7, a5, 3
    sw a4, 0(a2)
    sw a5, 4(a2)
    add a2, a2, a3
    ret
    .size   h264_pie_scatter8x16, .-h264_pie_scatter8x16

#endif  // CONFIG_IDF_TARGET_ESP32P4
