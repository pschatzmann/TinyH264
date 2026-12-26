#pragma once
#include "common/h264_frame.h"
#include "common/h264_intra_pred.h"
#include "common/h264_mb_info.h"
#include "common/h264_motion_default.h"  // MotionCompensation
#include "common/h264_tables.h"
#include "common/h264_transform.h"
#include "encoder/h264_bitwriter.h"
#include "encoder/h264_cavlc_encode.h"
#include "encoder/h264_forward_transform.h"
#include "encoder/h264_motion_estimation_default.h"

#include <stdint.h>
#include <stdlib.h>  // abs()

/*
 * Header-only. macroblock_layer() encoding for I_16x16 macroblocks only
 * (this encoder's first milestone - see the project README's "Encoding"
 * section for scope) - the encoder-side counterpart to
 * decoder/h264_macroblock.h's decodeMacroblockIntraWithType() I_16x16
 * branch. Every syntax element written here, and the order it's written
 * in, was checked directly against that function (this file's comments
 * cite the exact lines) - not re-derived from spec text alone - so this
 * project's own decoder (already pixel-exact-verified against real
 * ffmpeg) and real ffmpeg both parse the result. See
 * test/native/test_encode_iframe.cpp for that round-trip verification.
 *
 * Design choice worth calling out: mode decision (which of the 4 I_16x16
 * luma / 4 chroma prediction modes to use) is plain SAD (sum of absolute
 * differences) over the small, fixed candidate set - no rate-distortion
 * optimization, no Lagrangian cost weighing bits against distortion. This
 * matches the project's "simplicity/speed over compression ratio" design
 * center for this encoder (an embedded target, real-time budget) - see
 * the scoping discussion this milestone was built under. A future
 * milestone could add RDO if compression ratio becomes the priority.
 */

namespace tinyh264 {

/**
 * Everything one macroblock's encode needs that stays constant across
 * the whole slice/picture: the picture being reconstructed (== what a
 * real decoder would produce from this encoder's own bitstream - closed-
 * loop, so later macroblocks' intra prediction context matches exactly
 * what decoding this stream back would give), per-picture macroblock
 * metadata (shared MbInfoTable/MacroblockInfo types with the decoder),
 * and the *source* picture actually being encoded (plain plane
 * pointers/strides, read-only). Structurally mirrors decoder::
 * MbDecodeContext (same member names for the fields both need) so the
 * shared lumaNeighborNnz()/chromaNeighborNnz() templates
 * (common/h264_mb_info.h) work unchanged for either direction. Doesn't
 * hold a full Sps/Pps (decoder/h264_sps_pps.h) - this encoder always
 * writes a fixed, minimal PPS (see h264_sps_pps_writer.h), so the one
 * PPS field a macroblock encode actually needs (chroma_qp_index_offset)
 * is carried directly instead of pulling in the decode-side struct.
 */
struct MbEncodeContext {
  Frame* frame;
  MotionCompensation* motionComp = &defaultMotionCompensation();
  MotionEstimation* motionEst = &defaultMotionEstimation();
  MbInfoTable* mbInfo;
  int chromaQpIndexOffset;
  int sliceId;
  int mbX, mbY;

  const uint8_t* srcY;
  int srcStrideY;
  const uint8_t* srcU;
  const uint8_t* srcV;
  int srcStrideC;

  /**
   * The source of the current macroblock, copied by beginMb(): this gives it
   * the alignment SIMD needs, and it is used many times while the source
   * picture may be in slow memory.
   */
  alignas(16) uint8_t blockY[16 * 16];
  alignas(16) uint8_t blockU[8 * 8];
  alignas(16) uint8_t blockV[8 * 8];

  /// Moves on to another macroblock. Call before encoding it.
  void beginMb(int newMbX, int newMbY) {
    mbX = newMbX;
    mbY = newMbY;
    mbInfo->beginMb(mbX, mbY, sliceId);
    copyBlock(blockY, srcY, srcStrideY, 16);
    copyBlock(blockU, srcU, srcStrideC, 8);
    copyBlock(blockV, srcV, srcStrideC, 8);
  }

 private:
  void copyBlock(uint8_t* dst, const uint8_t* plane, int stride, int size) {
    const uint8_t* src = plane + (size_t)(mbY * size) * stride + mbX * size;
    for (int y = 0; y < size; y++, dst += size, src += stride) {
      copyPixels(dst, src, size);
    }
  }
};

/**
 * Sum of absolute differences between the 16x16 luma region already
 * written into `ctx.frame` at this macroblock's position and the source
 * picture at the same position - the mode-decision cost function.
 */
inline int sadLuma16x16(const MbEncodeContext& ctx, int limit = 0x7FFFFFFF) {
  return ctx.motionEst->sad16x16(ctx.blockY,
                                 ctx.frame->yRow(ctx.mbY * 16) + ctx.mbX * 16,
                                 ctx.frame->strideY, limit);
}

/**
 * Sum of |sample - block average| over one 4x4 *source* block - a cheap
 * mode-decision proxy that needs no prediction/neighbor context at all
 * (unlike sadLuma16x16(), which measures a specific candidate mode's
 * actual error). Used by shouldUseIntra4x4() below as a stand-in for
 * "how well would I_4x4's finer-grained, block-local prediction likely
 * do here", without the cost of actually running I_4x4's real,
 * progressively-dependent per-block prediction just to find out.
 */
inline int blockVarianceSad4x4(const uint8_t* src, int stride) {
  int sum = 0;
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 4; x++) sum += src[y * stride + x];
  int avg = (sum + 8) >> 4;
  int sad = 0;
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 4; x++) sad += abs((int)src[y * stride + x] - avg);
  return sad;
}

/**
 * Macroblock-level I_16x16-vs-I_4x4 decision (clause 7.3.5's `mb_type ==
 * 0` vs `1..24` choice for I-slices), run *before* either macroblock
 * encoder actually runs: I_16x16 predicts the whole 16x16 block at once
 * (cheap, coarse - a poor fit for detailed/edge-heavy content), I_4x4
 * predicts+codes each 4x4 block individually (finer-grained, better fit
 * for detail, but real extra signaling cost - up to 16 mode-flag/rem
 * codes plus per-block CAVLC framing overhead I_16x16 doesn't pay). This
 * is a fast, SAD-based heuristic, not full rate-distortion optimization
 * (consistent with this encoder's whole design center - see the file
 * header comment): `i16x16Sad` is the *real* SAD of I_16x16's actual
 * best-mode prediction (the caller already ran chooseIntra16x16Mode()
 * to get it, cheaply reusable rather than duplicating that search here);
 * the I_4x4 side uses blockVarianceSad4x4() summed over all 16 blocks as
 * a proxy, cheaper than running I_4x4's real per-block prediction search
 * just to decide whether to use it. `kI4x4Bias` accounts for I_4x4's
 * real extra bit cost - not empirically tuned against a rate-distortion
 * curve, a documented starting point (see
 * test/native/test_encode_i4x4.cpp for the "does this ever actually
 * choose I_4x4, and does it measurably help on detailed content" check
 * this was verified against).
 */
TINYH264_WARM bool shouldUseIntra4x4(const MbEncodeContext& ctx,
                               int i16x16Sad) {
  const int kI4x4Bias = 24;
  int totalVarSad = kI4x4Bias;
  for (int by = 0; by < 4 && totalVarSad < i16x16Sad; by++) {
    for (int bx = 0; bx < 4; bx++) {
      totalVarSad += blockVarianceSad4x4(ctx.blockY + by * 64 + bx * 4, 16);
    }
  }
  return totalVarSad < i16x16Sad;
}

/**
 * Sum of absolute differences between the 8x8 chroma samples at `rec` and the
 * macroblock's source (MbEncodeContext::blockU or blockV).
 */
inline int sadChroma8x8(const uint8_t* rec, int stride, const uint8_t* block) {
  int sad = 0;
  for (int y = 0; y < 8; y++, rec += stride, block += 8) {
    for (int x = 0; x < 8; x++) {
      int d = (int)rec[x] - block[x];
      sad += d < 0 ? -d : d;
    }
  }
  return sad;
}

/**
 * Chooses the I_16x16 luma prediction mode (clause 8.3.3) with lowest SAD
 * among the candidates actually valid given neighbor availability
 * (Vertical needs topAvail, Horizontal needs leftAvail, Plane needs both
 * - DC is always valid, it has an explicit "neither available" fallback
 * of 128, see predictIntra16x16() in h264_intra_pred.h). Leaves the
 * chosen mode's prediction actually written into `ctx.frame` (each
 * predictIntra16x16() call only reads neighbor samples, outside the
 * macroblock's own 16x16 target region, and only writes within it - see
 * that function's own body - so re-predicting with the winning mode
 * after trying every candidate is safe and needs no scratch buffer).
 * Its SAD is stored in `outSad`.
 */
TINYH264_WARM int chooseIntra16x16Mode(MbEncodeContext& ctx,
                                       bool leftAvail, bool topAvail,
                                       bool topLeftAvail, int* outSad) {
  int candidates[4];
  int nCand = 0;
  candidates[nCand++] = kI16Dc;
  if (topAvail) candidates[nCand++] = kI16Vertical;
  if (leftAvail) candidates[nCand++] = kI16Horizontal;
  if (topAvail && leftAvail) candidates[nCand++] = kI16Plane;

  int bestMode = kI16Dc, bestSad = 0x7FFFFFFF;
  for (int i = 0; i < nCand; i++) {
    predictIntra16x16(*ctx.frame, ctx.mbX, ctx.mbY, candidates[i], leftAvail,
                       topAvail, topLeftAvail);
    int sad = sadLuma16x16(ctx, bestSad);
    if (sad < bestSad) {
      bestSad = sad;
      bestMode = candidates[i];
    }
  }
  if (bestMode != candidates[nCand - 1]) {
    predictIntra16x16(*ctx.frame, ctx.mbX, ctx.mbY, bestMode, leftAvail,
                       topAvail, topLeftAvail);
  }
  *outSad = bestSad;
  return bestMode;
}

/**
 * Chooses the chroma prediction mode (clause 8.3.4) - one mode shared by
 * both Cb and Cr (clause 7.3.5.1's intra_chroma_pred_mode applies to
 * both planes identically), so SAD is summed across both planes for
 * each candidate before comparing. Same "leave the winner actually
 * predicted" approach as chooseIntra16x16Mode() above, run once per
 * plane.
 */
TINYH264_WARM int chooseChromaMode(MbEncodeContext& ctx, bool leftAvail,
                             bool topAvail, bool topLeftAvail) {
  int candidates[4];
  int nCand = 0;
  candidates[nCand++] = kChromaDc;
  if (topAvail) candidates[nCand++] = kChromaVertical;
  if (leftAvail) candidates[nCand++] = kChromaHorizontal;
  if (topAvail && leftAvail) candidates[nCand++] = kChromaPlane;

  int px = ctx.mbX * 8, py = ctx.mbY * 8;
  const int stride = ctx.frame->strideC;
  auto predict = [&](int mode) {
    predictIntraChromaPlane(ctx.frame->u(), stride, px, py, mode, leftAvail,
                             topAvail, topLeftAvail);
    predictIntraChromaPlane(ctx.frame->v(), stride, px, py, mode, leftAvail,
                             topAvail, topLeftAvail);
  };
  int bestMode = kChromaDc, bestSad = 0x7FFFFFFF;
  for (int i = 0; i < nCand; i++) {
    predict(candidates[i]);
    int sad = sadChroma8x8(ctx.frame->uRow(py) + px, stride, ctx.blockU) +
              sadChroma8x8(ctx.frame->vRow(py) + px, stride, ctx.blockV);
    if (sad < bestSad) {
      bestSad = sad;
      bestMode = candidates[i];
    }
  }
  if (bestMode != candidates[nCand - 1]) predict(bestMode);
  return bestMode;
}

/**
 * Transform and quantization of both chroma planes; their prediction is in
 * ctx.frame already. Sets mb.cbpChroma, and fills `chromaBlocks` and
 * `chromaDcGrid`, which are consumed later by writeChromaResidual().
 */
TINYH264_WARM void quantizeChroma(MbEncodeContext& ctx, MacroblockInfo& mb,
                                  int targetQp, int32_t chromaBlocks[2][4][16],
                                  int32_t chromaDcGrid[2][4]) {
  const int cQp = chromaQp(targetQp, ctx.chromaQpIndexOffset);
  const BlockQuantizer quantizer(cQp);
  const int stride = ctx.frame->strideC;
  bool acNonzero = false, dcNonzero = false;
  for (int plane = 0; plane < 2; plane++) {
    const uint8_t* src = plane == 0 ? ctx.blockU : ctx.blockV;
    const uint8_t* rec = (plane == 0 ? ctx.frame->uRow(ctx.mbY * 8)
                                     : ctx.frame->vRow(ctx.mbY * 8)) +
                         ctx.mbX * 8;
    int32_t* dc = chromaDcGrid[plane];
    for (int idx = 0; idx < 4; idx++) {
      int x = (idx & 1) * 4, y = (idx >> 1) * 4;
      int32_t* block = chromaBlocks[plane][idx];
      if (transformAndQuantize(src + y * 8 + x, 8, rec + y * stride + x, stride,
                               block, quantizer, true)) {
        acNonzero = true;
      }
      dc[idx] = block[0];
    }
    if ((dc[0] | dc[1] | dc[2] | dc[3]) != 0) {
      hadamard2x2(dc);
      if (quantizeChromaDC2x2(dc, cQp)) dcNonzero = true;
    }
  }
  /*
   * clause 9.2.1's cbpChroma convention: 0 = no chroma residual at all,
   * 1 = DC only, 2 = DC+AC (matches decodeMacroblockIntraWithType()'s
   * `mb.cbpChroma >= 1` / `>= 2` gates exactly).
   */
  mb.cbpChroma = acNonzero ? 2 : (dcNonzero ? 1 : 0);
}

/**
 * Chroma mode decision + transform/quantize for an I-slice macroblock
 * (clause 8.3.4/8.5.11 - identical for I_16x16 and I_NxN, since chroma
 * prediction/coding for intra macroblocks doesn't depend on the luma
 * mode at all) - phase 1 of 2, run *before* mb_type/coded_block_pattern
 * can be written (cbpChroma needs to be known first). Shared by
 * encodeMacroblockIntra16x16() and encodeMacroblockIntra4x4(). Fills
 * `mb.chromaPredMode`/`mb.cbpChroma`; `chromaBlocks`/`chromaDcGrid` are
 * caller-owned scratch, consumed later by writeChromaResidual().
 */
inline int quantizeChromaIntra(MbEncodeContext& ctx,
                                MacroblockInfo& mb, bool leftAvail,
                                bool topAvail, bool topLeftAvail,
                                int targetQp, int32_t chromaBlocks[2][4][16],
                                int32_t chromaDcGrid[2][4]) {
  int chromaMode = chooseChromaMode(ctx, leftAvail, topAvail, topLeftAvail);
  mb.chromaPredMode = (uint8_t)chromaMode;

  quantizeChroma(ctx, mb, targetQp, chromaBlocks, chromaDcGrid);
  return chromaMode;
}

/**
 * Writes chroma DC/AC residual CAVLC data and reconstructs into
 * ctx.frame - phase 2 of 2, run *after* mb_qp_delta (matching
 * decodeMacroblockIntraWithType()'s own field order). Shared the same
 * way as quantizeChromaIntra() above.
 */
TINYH264_WARM void writeChromaResidual(BitWriter& bw, MbEncodeContext& ctx,
                                       MacroblockInfo& mb, int targetQp,
                                       int32_t chromaBlocks[2][4][16],
                                       int32_t chromaDcGrid[2][4]) {
  if (mb.cbpChroma == 0) return;  // mb.nnz is 0 already
  int cQp = chromaQp(targetQp, ctx.chromaQpIndexOffset);
  /*
   * Chroma DC (2x2) has no zigzag scan (clause 8.5.11): the coefficients are
   * coded in raster order.
   */
  static const uint8_t kNoScan[4] = {0, 1, 2, 3};
  for (int plane = 0; plane < 2; plane++) {
    encodeResidualBlockCavlc(bw, -1, 4, chromaDcGrid[plane], kNoScan);
  }

  const int stride = ctx.frame->strideC;
  for (int plane = 0; plane < 2; plane++) {
    uint8_t* rec = (plane == 0 ? ctx.frame->uRow(ctx.mbY * 8)
                               : ctx.frame->vRow(ctx.mbY * 8)) +
                   ctx.mbX * 8;
    int32_t* dc = chromaDcGrid[plane];
    hadamard2x2(dc);
    dequantChromaDC2x2(dc, cQp);
    for (int idx = 0; idx < 4; idx++) {
      int cx = idx & 1, cy = idx >> 1;
      uint8_t* dst = rec + cy * 4 * stride + cx * 4;
      int count = 0;
      if (mb.cbpChroma >= 2) {
        int nA = chromaNeighborNnz(ctx, plane, cx, cy, -1, 0);
        int nB = chromaNeighborNnz(ctx, plane, cx, cy, 0, -1);
        count = encodeResidualBlockCavlc(bw, predictNc(nA, nB), 15,
                                         chromaBlocks[plane][idx],
                                         kZigZag4x4 + 1);
        mb.nnz[16 + plane * 4 + idx] = (uint8_t)count;
      }
      if (count == 0) {
        addDcResidual4x4(dst, stride, dc[idx]);
      } else {
        int32_t* block = chromaBlocks[plane][idx];
        dequant4x4(block, cQp, true);
        block[0] = dc[idx];
        idct4x4Add(dst, stride, block);
      }
    }
  }
}

/**
 * Encodes one I_16x16 macroblock (mb_type, intra_chroma_pred_mode,
 * mb_qp_delta, luma DC/AC residual, chroma DC/AC residual) into `bw`,
 * and reconstructs it into `ctx.frame`/`ctx.mbInfo` exactly as decoding
 * this same bitstream back would - the closed loop every real H.264
 * encoder needs so later macroblocks' (and later pictures', via
 * `ctx.frame`/`ctx.mbInfo` state a P-frame's `refFrame_` is built from)
 * intra/inter prediction context matches a real decoder's, not the
 * original source. `qpPrev` is the running QP entering this macroblock
 * (mirrors decodeMacroblockIntraWithType()'s `*qpY` in/out parameter);
 * returns the running QP after this macroblock's mb_qp_delta (always
 * coded for I_16x16 - see the `is16x16` term in
 * decodeMacroblockIntraWithType()'s mb_qp_delta condition). `mbTypeOffset`
 * is 0 for an I-slice macroblock (mb_type 1..24, clause 7.3.5) or 5 for
 * an Intra macroblock inside a P-slice (mb_type 6..29, clause 7.4.5's
 * "I-slice numbering + 5" convention) - see
 * Encoder::encodePFrame()'s Intra-fallback path
 * (h264_encoder.h) for the P-slice case. `lumaMode` is the result of
 * chooseIntra16x16Mode() if the caller just called it, i.e. the prediction is
 * in ctx.frame; with -1 it is called here.
 */
TINYH264_WARM int encodeMacroblockIntra16x16(BitWriter& bw,
                                             MbEncodeContext& ctx,
                                             int qpPrev, int targetQp,
                                             uint32_t mbTypeOffset = 0,
                                             int lumaMode = -1) {
  MacroblockInfo& mb = ctx.mbInfo->at(ctx.mbX, ctx.mbY);
  mb = MacroblockInfo();
  mb.type = kMbIntra16x16;

  bool leftAvail = ctx.mbInfo->leftAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);
  bool topAvail = ctx.mbInfo->topAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);
  bool topLeftAvail =
      ctx.mbInfo->topLeftAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);

  if (lumaMode < 0) {
    int sad;
    lumaMode = chooseIntra16x16Mode(ctx, leftAvail, topAvail, topLeftAvail, &sad);
  }
  mb.intra16x16PredMode = (uint8_t)lumaMode;

  // --- Luma transform/quantize (prediction already sits in ctx.frame) --
  const BlockQuantizer quantizer(targetQp);
  const int stride = ctx.frame->strideY;
  uint8_t* rec = ctx.frame->yRow(ctx.mbY * 16) + ctx.mbX * 16;
  int32_t lumaBlocks[16][16];  // quantized, except for the DC
  int32_t dcGrid[16];          // raster block-grid order (by*4+bx)
  bool anyAcNonzero = false;
  for (int blk = 0; blk < 16; blk++) {
    int bx = kBlk4x4X[blk], by = kBlk4x4Y[blk];
    if (transformAndQuantize(ctx.blockY + by * 64 + bx * 4, 16,
                             rec + by * 4 * stride + bx * 4, stride,
                             lumaBlocks[blk], quantizer, true)) {
      anyAcNonzero = true;
    }
    dcGrid[by * 4 + bx] = lumaBlocks[blk][0];
  }
  hadamard4x4(dcGrid);
  quantizeLumaDC4x4(dcGrid, targetQp);
  mb.cbpLuma = anyAcNonzero ? 15 : 0;

  // --- Chroma mode + transform/quantize --------------------------------
  int32_t chromaBlocks[2][4][16];  // [plane][blockIdx cy*2+cx][coeff]
  int32_t chromaDcGrid[2][4];      // [plane][cy*2+cx] raster
  int chromaMode = quantizeChromaIntra(ctx, mb, leftAvail, topAvail,
                                        topLeftAvail, targetQp, chromaBlocks,
                                        chromaDcGrid);

  // --- mb_type, intra_chroma_pred_mode ----------------------------------
  uint32_t idx = (uint32_t)lumaMode + 4u * mb.cbpChroma +
                 (mb.cbpLuma != 0 ? 12u : 0u);
  bw.ue(mbTypeOffset + 1 + idx);
  bw.ue((uint32_t)chromaMode);

  // --- mb_qp_delta: always coded for I_16x16 ----------------------------
  bw.se(targetQp - qpPrev);
  mb.qpY = (int8_t)targetQp;

  // --- Luma residual: DC block always coded, per-block AC gated on cbpLuma
  int bxA = lumaNeighborNnz(ctx, 0, 0, -1, 0);
  int bxB = lumaNeighborNnz(ctx, 0, 0, 0, -1);
  int nCdc = predictNc(bxA, bxB);
  encodeResidualBlockCavlc(bw, nCdc, 16, dcGrid, kZigZag4x4);

  /*
   * Re-run the (already-verified) inverse-Hadamard-then-dequant path so
   * ctx.frame ends up holding exactly what decoding this bitstream back
   * would produce - mirrors decodeMacroblockIntraWithType()'s own
   * dcBlock handling exactly, including the order (hadamard4x4() before
   * dequantLumaDC4x4(), not after): dcGrid here holds *quantized levels*
   * (post quantizeLumaDC4x4()), the same domain decode's dcBlock is in
   * right after its zigzag scatter from CAVLC - hadamard4x4() is self-
   * inverse so the same function undoes the forward transform, but
   * dequantLumaDC4x4()'s integer rounding is position-independent only
   * in the idealized (unrounded) math, not bit-exactly after it - the
   * order genuinely matters once rounding is involved, and this was a
   * real bug during development (silently omitting the hadamard4x4()
   * call entirely here reconstructed only the top-left block correctly,
   * since a Hadamard-domain impulse at position 0 - what a still-
   * quantized-but-not-yet-inverse-transformed DC block looks like for
   * any content - inverse-transforms to a uniform value everywhere, but
   * skipping that step left every other position's *quantized level*,
   * not a proper per-block spatial DC value, there).
   */
  hadamard4x4(dcGrid);
  dequantLumaDC4x4(dcGrid, targetQp);

  for (int blk = 0; blk < 16; blk++) {
    int bx = kBlk4x4X[blk], by = kBlk4x4Y[blk];
    int32_t dc = dcGrid[by * 4 + bx];
    uint8_t* dst = rec + by * 4 * stride + bx * 4;
    int count = 0;
    if (mb.cbpLuma != 0) {
      int nA = lumaNeighborNnz(ctx, bx, by, -1, 0);
      int nB = lumaNeighborNnz(ctx, bx, by, 0, -1);
      count = encodeResidualBlockCavlc(bw, predictNc(nA, nB), 15,
                                       lumaBlocks[blk], kZigZag4x4 + 1);
      mb.nnz[blk] = (uint8_t)count;
    }
    if (count == 0) {
      addDcResidual4x4(dst, stride, dc);
    } else {
      dequant4x4(lumaBlocks[blk], targetQp, true);
      lumaBlocks[blk][0] = dc;
      idct4x4Add(dst, stride, lumaBlocks[blk]);
    }
  }

  writeChromaResidual(bw, ctx, mb, targetQp, chromaBlocks, chromaDcGrid);

  return targetQp;
}

/**
 * Builds the inverse of kCbpIntra4x4 (h264_tables.h): given (cbpLuma,
 * cbpChroma), finds the coded_block_pattern ue(v) code to write. Linear
 * scan of the 48-entry table - cheap, once per I_NxN macroblock, and
 * avoids authoring/verifying a second, separately-transcribed inverse
 * table (a real transcription-error risk this project has cared about
 * elsewhere - see h264_rgb.h's shared yuvToRgb8() comment).
 */
inline uint32_t cbpCodeForIntra4x4(int cbpLuma, int cbpChroma) {
  uint8_t want = (uint8_t)(cbpLuma | (cbpChroma << 4));
  for (uint32_t i = 0; i < 48; i++) {
    if (kCbpIntra4x4[i] == want) return i;
  }
  return 0;  // unreachable: every (cbpLuma 0-15, cbpChroma 0-2) combination
             /*
              * appears exactly once in kCbpIntra4x4 (it's a bijection over
              * 48 = 16*3 values) - verified by test_encode_i4x4.cpp.
              */
}

/**
 * Chooses the Intra_4x4 prediction mode (clause 8.3.1.2) for one 4x4
 * luma block with lowest SAD among the candidates actually valid given
 * `n`'s neighbor availability - each of the 9 modes has its own real
 * precondition (not just "top and/or left", unlike I_16x16): Vertical/
 * DiagDownLeft/VerticalLeft need only top (DiagDownLeft's top-right and
 * VerticalLeft's top-right are auto-substituted by gatherNeighbors4x4()
 * when unavailable); Horizontal/HorizontalUp need only left;
 * DiagDownRight/VerticalRight/HorizontalDown need top *and* left *and*
 * the top-left corner sample specifically (all three read `topLeft`
 * directly, unlike the others); DC is always valid (has its own
 * per-availability fallback, see predictIntra4x4()). Selecting a mode
 * whose precondition isn't met would make predictIntra4x4() read
 * uninitialized `Neighbors4x4` fields - decodeMacroblockIntraWithType()
 * relies on `usePredicted`/mb_type signaling *never* producing such a
 * mode (see its own comment), an invariant an encoder has to uphold
 * itself since nothing else enforces it. `predictedMode` (from
 * predictIntra4x4Mode(), common/h264_mb_info.h) gets a small cost bias
 * - cheaper to signal (1 flag bit vs. flag+3 bits) - a modest, real
 * rate-awareness consistent with this encoder's SAD-not-full-RDO
 * design center. `block` is the source (stride 16). The winning prediction is
 * written to `dst`, the block's position in the reconstructed picture.
 */
TINYH264_HOT int chooseIntra4x4Mode(MotionEstimation& motionEst,
                                     uint8_t* dst, int stride,
                                     const Neighbors4x4& n,
                                     const uint8_t* block, int predictedMode) {
  static const uint8_t kOrder[9] = {
      kI4Dc,          kI4Vertical,       kI4Horizontal,
      kI4DiagDownLeft, kI4DiagDownRight, kI4VerticalRight,
      kI4HorizontalDown, kI4VerticalLeft, kI4HorizontalUp};
  unsigned usable = 1u << kI4Dc;
  if (n.haveTop) {
    usable |= 1u << kI4Vertical | 1u << kI4DiagDownLeft | 1u << kI4VerticalLeft;
  }
  if (n.haveLeft) usable |= 1u << kI4Horizontal | 1u << kI4HorizontalUp;
  if (n.haveTop && n.haveLeft && n.haveTopLeft) {
    usable |= 1u << kI4DiagDownRight | 1u << kI4VerticalRight |
              1u << kI4HorizontalDown;
  }

  typedef uint32_t __attribute__((may_alias)) Word;
  alignas(16) uint8_t source[16];  // without gaps between the lines
  for (int y = 0; y < 4; y++) {
    reinterpret_cast<Word*>(source)[y] =
        *reinterpret_cast<const Word*>(block + y * 16);
  }

  Intra4x4Predictor predictor(n);
  alignas(16) uint8_t pred[2][16];
  int current = 0;  // the other one contains the best prediction so far
  int bestMode = kI4Dc, bestCost = 0x7FFFFFFF;
  for (int i = 0; i < 9; i++) {
    const int mode = kOrder[i];
    if ((usable >> mode & 1) == 0) continue;
    predictor.predict(mode, pred[current]);
    int cost = mode == predictedMode ? 0 : 2;
    cost += motionEst.sad4x4(source, pred[current], bestCost - cost);
    if (cost < bestCost) {
      bestCost = cost;
      bestMode = mode;
      current ^= 1;
    }
  }
  const Word* best = reinterpret_cast<const Word*>(pred[current ^ 1]);
  for (int y = 0; y < 4; y++) *reinterpret_cast<Word*>(dst + y * stride) = best[y];
  return bestMode;
}

/**
 * Adds a quantized 4x4 block to the prediction at `dst`. The coefficients are
 * left as they are, because they still have to be written.
 */
TINYH264_HOT void reconstructLuma4x4(uint8_t* dst, int stride,
                                      const int32_t* quantized, int qp) {
  int32_t block[16];
  int32_t ac = 0;
  block[0] = quantized[0];
  for (int i = 1; i < 16; i++) ac |= block[i] = quantized[i];
  if (ac == 0) {  // only the DC: the same change for all pixels
    addDcResidual4x4(dst, stride,
                     block[0] * kNormAdjust4x4[qp % 6][0] * (1 << (qp / 6)));
    return;
  }
  dequant4x4(block, qp, false);
  idct4x4Add(dst, stride, block);
}

/**
 * Writes the luma coefficients of an Intra_4x4 or Inter macroblock (not
 * I_16x16) for the quadrants which have a bit set in mb.cbpLuma, and sets
 * mb.nnz, the context for later blocks.
 */
TINYH264_WARM void writeLumaResidual(BitWriter& bw, const MbEncodeContext& ctx,
                                     MacroblockInfo& mb,
                                     const int32_t lumaBlocks[16][16]) {
  for (int blk = 0; blk < 16; blk++) {
    if ((mb.cbpLuma >> (blk / 4) & 1) == 0) {
      mb.nnz[blk] = 0;
      continue;
    }
    int bx = kBlk4x4X[blk], by = kBlk4x4Y[blk];
    int nA = lumaNeighborNnz(ctx, bx, by, -1, 0);
    int nB = lumaNeighborNnz(ctx, bx, by, 0, -1);
    mb.nnz[blk] = (uint8_t)encodeResidualBlockCavlc(
        bw, predictNc(nA, nB), 16, lumaBlocks[blk], kZigZag4x4);
  }
}

/**
 * Encodes one I_NxN (Intra_4x4) macroblock - the encoder-side
 * counterpart of decodeMacroblockIntraWithType()'s `!is16x16` branch.
 * Unlike I_16x16 (whole-macroblock prediction, residual handled per-
 * block afterward), I_4x4 predicts, transforms/quantizes, *and
 * reconstructs* one 4x4 block at a time, strictly in kBlk4x4X/Y (Z-scan)
 * order - each later block's prediction context (both pixel neighbors,
 * via gatherNeighbors4x4(), and the predicted-mode derivation, via
 * predictIntra4x4Mode()) depends on *reconstructed* (prediction +
 * residual, not just prediction) samples/modes of earlier blocks within
 * the same macroblock, exactly matching decode order - so mode
 * decision, quantization, and reconstruction cannot be separated into
 * two passes the way I_16x16's whole-MB-at-once prediction allows.
 * coded_block_pattern (unlike I_16x16, where cbp is folded directly
 * into mb_type) still has to be *known* before mb_type/cbp can be
 * written, though - so this function still runs in two phases: phase 1
 * (this loop) predicts+quantizes+reconstructs all 16 blocks, storing
 * each one's quantized coefficients and chosen mode; phase 2 (after,
 * once cbpLuma is known) writes the actual bitstream syntax using the
 * stored per-block state. `mbTypeOffset` is 0 for an I-slice macroblock
 * (mb_type 0) or 5 for an Intra macroblock inside a P-slice (mb_type 5,
 * clause 7.4.5's "I-slice numbering + 5" convention) - see
 * encodeMacroblockIntra16x16()'s matching parameter and
 * Encoder::encodePFrame()'s Intra-fallback path (h264_encoder.h).
 */
TINYH264_WARM int encodeMacroblockIntra4x4(BitWriter& bw,
                                     MbEncodeContext& ctx,
                                     int qpPrev, int targetQp,
                                     uint32_t mbTypeOffset = 0) {
  MacroblockInfo& mb = ctx.mbInfo->at(ctx.mbX, ctx.mbY);
  mb = MacroblockInfo();
  mb.type = kMbIntra4x4;

  bool leftAvail = ctx.mbInfo->leftAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);
  bool topAvail = ctx.mbInfo->topAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);
  bool topLeftAvail =
      ctx.mbInfo->topLeftAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);
  bool topRightAvail =
      ctx.mbInfo->topRightAvailable(ctx.mbX, ctx.mbY, ctx.sliceId);

  int px0 = ctx.mbX * 16, py0 = ctx.mbY * 16;
  const BlockQuantizer quantizer(targetQp);
  const int stride = ctx.frame->strideY;
  int32_t lumaBlocks[16][16];  // fully quantized
  int cbpLuma = 0;

  // --- Phase 1: predict + quantize + reconstruct, block by block -------
  for (int blk = 0; blk < 16; blk++) {
    int bx = kBlk4x4X[blk], by = kBlk4x4Y[blk];
    int px = px0 + bx * 4, py = py0 + by * 4;

    Neighbors4x4 n = gatherNeighbors4x4(*ctx.frame, px, py, blk, leftAvail,
                                         topAvail, topLeftAvail, topRightAvail);
    int predicted = predictIntra4x4Mode(ctx, bx, by, leftAvail, topAvail);
    const uint8_t* src = ctx.blockY + by * 64 + bx * 4;
    uint8_t* dst = ctx.frame->yRow(py) + px;
    mb.intra4x4PredMode[blk] =
        (uint8_t)chooseIntra4x4Mode(*ctx.motionEst, dst, stride, n, src,
                                    predicted);

    // skipDC=false: unlike I_16x16, I_NxN has no separate Hadamard DC
    // transform (clause 8.5.6 only applies to Intra16x16)
    if (transformAndQuantize(src, 16, dst, stride, lumaBlocks[blk], quantizer,
                             false)) {
      cbpLuma |= 1 << (blk / 4);
      reconstructLuma4x4(dst, stride, lumaBlocks[blk], targetQp);
    }
  }

  /*
   * coded_block_pattern's luma nibble is one bit per 8x8 *quadrant*
   * (clause 9.2.1), not per individual 4x4 block - kBlk4x4X/Y groups
   * blocks 0-3/4-7/8-11/12-15 into quadrants 0-3 (blk/4), matching
   * decodeMacroblockIntraWithType()'s `int quadrant = blk / 4;` exactly.
   */
  mb.cbpLuma = (uint8_t)cbpLuma;

  // --- Chroma mode + transform/quantize (same as I_16x16's) ------------
  int32_t chromaBlocks[2][4][16];
  int32_t chromaDcGrid[2][4];
  int chromaMode = quantizeChromaIntra(ctx, mb, leftAvail, topAvail,
                                        topLeftAvail, targetQp, chromaBlocks,
                                        chromaDcGrid);

  // --- mb_type, per-block pred-mode signaling, intra_chroma_pred_mode --
  bw.ue(mbTypeOffset);  // mb_type = 0 (I_NxN), or +5 inside a P-slice
  for (int blk = 0; blk < 16; blk++) {
    int bx = kBlk4x4X[blk], by = kBlk4x4Y[blk];
    /*
     * Deterministic re-derivation, not a stored value: predictIntra4x4Mode()
     * only reads *earlier* blocks' mb.intra4x4PredMode entries (already
     * final by phase 1's end) plus mbInfo state that hasn't changed since
     * phase 1, so recomputing here gives byte-identical results to the
     * phase-1 call at strictly lower cost than caching a 16-entry array.
     */
    int predicted = predictIntra4x4Mode(ctx, bx, by, leftAvail, topAvail);
    int mode = mb.intra4x4PredMode[blk];
    if (mode == predicted) {
      bw.flag(true);  // prev_intra4x4_pred_mode_flag
    } else {
      bw.flag(false);
      int rem = mode < predicted ? mode : mode - 1;
      bw.u((uint32_t)rem, 3);  // rem_intra4x4_pred_mode
    }
  }
  bw.ue((uint32_t)chromaMode);

  // --- coded_block_pattern -----------------------------------------------
  bw.ue(cbpCodeForIntra4x4(mb.cbpLuma, mb.cbpChroma));

  /*
   * --- mb_qp_delta: only coded if there's any residual to code (unlike
   * I_16x16, where it's unconditional) - matches
   * decodeMacroblockIntraWithType()'s `if (cbpLuma != 0 || cbpChroma != 0
   * || is16x16)` gate exactly. When neither is true, the running QP for
   * this macroblock simply doesn't change (mb.qpY stays qpPrev) - the
   * quantization work above already used targetQp throughout, but that's
   * harmless here: an all-zero residual dequantizes to all-zero at *any*
   * QP, so which QP was nominally used never shows up in this specific
   * (fully-zero) case. This matters once rate control varies QP
   * per-macroblock - see Encoder::encodeIFrame()'s qpRunning bookkeeping.
   */
  bool hasResidual = mb.cbpLuma != 0 || mb.cbpChroma != 0;
  int qpUsed = hasResidual ? targetQp : qpPrev;
  if (hasResidual) bw.se(targetQp - qpPrev);
  mb.qpY = (int8_t)qpUsed;

  writeLumaResidual(bw, ctx, mb, lumaBlocks);
  writeChromaResidual(bw, ctx, mb, targetQp, chromaBlocks, chromaDcGrid);

  return qpUsed;
}

}  // namespace tinyh264
