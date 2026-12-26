#pragma once
#include "common/h264_frame.h"
#include "common/h264_mv_predict.h"
#include "common/h264_tables.h"
#include "common/h264_transform.h"
#include "encoder/h264_bitwriter.h"
#include "encoder/h264_cavlc_encode.h"
#include "encoder/h264_forward_transform.h"
#include "encoder/h264_macroblock_encode.h"  // MbEncodeContext, quantizeChromaIntra-style
                                      /*
                                       * helpers, writeChromaResidual() (mode-
                                       * independent, reused as-is)
                                       */

#include <stdint.h>
#include <stdlib.h>  // abs()

/*
 * Header-only. P-slice (Inter) macroblock encoding - the encoder-side
 * counterpart to decoder/h264_macroblock_inter.h. First P-frame milestone
 * scope (mirroring how I_16x16-only came before I_4x4): every macroblock
 * is P_Skip, P_L0_16x16 (one 16x16 partition, one reference picture -
 * the single most-recently-encoded frame, no multi-reference yet), or an
 * Intra macroblock (I_16x16/I_4x4, reusing h264_macroblock_encode.h's
 * encoders directly with mbTypeOffset=5 - see shouldUseIntraInPSlice()
 * below and Encoder::encodePFrame(), h264_encoder.h, for the per-
 * macroblock decision) - no P_16x8/P_8x16/P_8x8 sub-partitioning yet.
 * Motion estimation only uses full pixels (see motionSearch()) - no sub-pel
 * refinement - consistent with this encoder's whole "correctness
 * and simplicity first, not maximal compression efficiency" design
 * center (see the Encoding wiki page).
 */

namespace tinyh264 {

/**
 * The part of the reference picture in which the motion search looks for the
 * current macroblock. Positions beyond the edge of the picture are handled the
 * same way as by the motion compensation, i.e. the edge pixels are repeated:
 * for that, the area is copied once, if it isn't too large.
 */
class SearchArea {
 public:
  SearchArea(const MbEncodeContext& ctx, const Frame& ref, int range)
      : ctx_(ctx), ref_(ref) {
    const int px = ctx.mbX * 16, py = ctx.mbY * 16;
    const int size = 16 + 2 * range;
    if (windowInside(ref.width, ref.height, px - range, py - range, size, size)) {
      center_ = ref.yRow(py) + px;
      stride_ = ref.strideY;
    } else if (range <= kMaxCopiedRange) {
      copyWindowClamped(ref.y(), ref.strideY, ref.width, ref.height, px - range,
                        py - range, size, size, copy_, kCopyStride);
      center_ = copy_ + range * kCopyStride + range;
      stride_ = kCopyStride;
    }
  }

  /// SAD of the macroblock and the reference picture at the offset (dx,dy).
  /// Only exact if it is below `limit`, see MotionEstimation.
  int sad(int dx, int dy, int limit) {
    if (center_ != nullptr) {
      return ctx_.motionEst->sad16x16(ctx_.blockY, at(dx, dy), stride_, limit);
    }
    const int x = ctx_.mbX * 16 + dx, y = ctx_.mbY * 16 + dy;
    if (windowInside(ref_.width, ref_.height, x, y, 16, 16)) {
      return ctx_.motionEst->sad16x16(ctx_.blockY, ref_.yRow(y) + x,
                                      ref_.strideY, limit);
    }
    copyWindowClamped(ref_.y(), ref_.strideY, ref_.width, ref_.height, x, y, 16,
                      16, copy_, 16);
    return ctx_.motionEst->sad16x16(ctx_.blockY, copy_, 16, limit);
  }

  /// True if all pixels can be accessed with at().
  bool direct() const { return center_ != nullptr; }
  const uint8_t* at(int dx, int dy) const { return center_ + dy * stride_ + dx; }
  int stride() const { return stride_; }

 private:
  static constexpr int kMaxCopiedRange = 8;
  static constexpr int kCopyStride = 16 + 2 * kMaxCopiedRange;

  const MbEncodeContext& ctx_;
  const Frame& ref_;
  const uint8_t* center_ = nullptr;
  int stride_ = 0;
  // The SIMD kernels read up to 16 bytes more than they need
  alignas(16) uint8_t copy_[kCopyStride * kCopyStride + 16];
};

/**
 * Sums of all 8x8 pixel blocks in two lines of the search area, 8 lines apart:
 * together they give the sums of the 4 quarters of each 16x16 candidate in one
 * line. The next line is calculated from the previous one.
 */
class CandidateSums {
 public:
  static constexpr int kMaxRange = 16;

  /// For the candidates in line `dy`, the first line of the search.
  CandidateSums(const SearchArea& area, int range, int dy)
      : area_(area), range_(range), width_(16 + 2 * range), dy_(dy) {
    for (int half = 0; half < 2; half++) {
      for (int x = 0; x < width_; x++) columns_[half][x] = 0;
      for (int y = 0; y < 8; y++) {
        const uint8_t* row = area.at(-range, dy + half * 8 + y);
        for (int x = 0; x < width_; x++) columns_[half][x] += row[x];
      }
    }
    sumRows();
  }

  /// Moves on to the next line.
  void nextLine() {
    const uint8_t* row0 = area_.at(-range_, dy_);
    const uint8_t* row8 = area_.at(-range_, dy_ + 8);
    const uint8_t* row16 = area_.at(-range_, dy_ + 16);
    for (int x = 0; x < width_; x++) {
      const int middle = row8[x];
      columns_[0][x] = (uint16_t)(columns_[0][x] + middle - row0[x]);
      columns_[1][x] = (uint16_t)(columns_[1][x] + row16[x] - middle);
    }
    dy_++;
    sumRows();
  }

  /// A value the SAD of the candidate `dx` in this line can't be below:
  /// |sum(a) - sum(b)| <= sum(|a - b|), for each quarter.
  inline __attribute__((always_inline)) int minimumSad(
      int dx, const int* blockSums) const {
    const uint16_t* top = &sums_[0][dx + range_];
    const uint16_t* bottom = &sums_[1][dx + range_];
    return abs(blockSums[0] - top[0]) + abs(blockSums[1] - top[8]) +
           abs(blockSums[2] - bottom[0]) + abs(blockSums[3] - bottom[8]);
  }

 private:
  inline __attribute__((always_inline)) void sumRows() {
    for (int half = 0; half < 2; half++) {
      const uint16_t* columns = columns_[half];
      uint16_t* sums = sums_[half];
      int sum = 0;
      for (int x = 0; x < 8; x++) sum += columns[x];
      sums[0] = (uint16_t)sum;
      for (int x = 8; x < width_; x++) {
        sum += columns[x] - columns[x - 8];
        sums[x - 7] = (uint16_t)sum;
      }
    }
  }

  const SearchArea& area_;
  const int range_, width_;
  int dy_;
  uint16_t columns_[2][16 + 2 * kMaxRange];
  uint16_t sums_[2][16 + 2 * kMaxRange];
};

/// A candidate of the motion search, integer pixels.
struct MotionCandidate {
  int dx = 0, dy = 0;
  int sad = 0;
  int cost = 0;  ///< sad, plus a bit for longer vectors
};

/**
 * Which search motionSearch() uses: `Exhaustive` (the default) finds the best
 * match within the range, see exhaustiveSearch(), `Fast` usually does, see
 * diamondSearch(). Set with TinyH264Encoder::setMotionSearchAlgorithm().
 */
enum class MotionSearchAlgorithm { Exhaustive, Fast };

/**
 * Classic Diamond Search (Zhu & Ma, 2000) - checks ~15-30 candidates on
 * typical content instead of the (2*range+1)^2 of the exhaustive search, at
 * the cost of being a *local* search: it can settle on a locally-good match
 * that isn't the true global-best SAD (data-dependent - see the Optimizations
 * wiki page). The cost function is the same.
 *
 * Starts at (0,0), as real content usually has small frame-to-frame motion,
 * and compares the center with the 8 positions at a distance of 2 (|dx| + |dy|).
 * If one is better, it becomes the new center and this is repeated. In the end
 * the 4 direct neighbors are checked, which the larger steps may have missed.
 *
 * It is limited to 2*range+1 steps, more than it can take to reach the edge.
 */
TINYH264_HOT_ENCODER MotionCandidate diamondSearch(SearchArea& area, int range) {
  static const int8_t kLarge[8][2] = {{0, -2}, {0, 2},  {-1, -1}, {1, -1},
                                      {-1, 1}, {1, 1},  {-2, 0},  {2, 0}};
  static const int8_t kSmall[4][2] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}};

  MotionCandidate best;
  best.sad = best.cost = area.sad(0, 0, 0x7FFFFFFF);
  auto check = [&](int dx, int dy) {
    if (dx < -range || dx > range || dy < -range || dy > range) return;
    int length = abs(dx) + abs(dy);
    int sad = area.sad(dx, dy, best.cost - length);
    if (sad + length < best.cost) {
      best.dx = dx;
      best.dy = dy;
      best.sad = sad;
      best.cost = sad + length;
    }
  };

  int cx = 0, cy = 0;
  int previousX = 0, previousY = 1000;  // the center before
  for (int i = 0; i < 2 * range + 1; i++) {
    for (int k = 0; k < 8; k++) {
      int dx = cx + kLarge[k][0], dy = cy + kLarge[k][1];
      // Was already checked around the previous center, and wasn't better
      int distance = abs(dx - previousX) + abs(dy - previousY);
      if (distance == 0 || distance == 2) continue;
      check(dx, dy);
    }
    if (best.dx == cx && best.dy == cy) break;
    previousX = cx;
    previousY = cy;
    cx = best.dx;
    cy = best.dy;
  }
  for (int k = 0; k < 4; k++) check(cx + kSmall[k][0], cy + kSmall[k][1]);
  return best;
}

/**
 * Integer-pel full search over +/-range pixels, SAD-based with a light bias
 * toward smaller displacement (cheaper mvd_l0 to signal, and real motion in
 * typical content is usually small frame-to-frame). Of several candidates with
 * the same cost (0,0) is preferred, then the first one from top to bottom and
 * left to right.
 *
 * The result is the same as comparing all candidates, but only few need it:
 * the diamond search gives a good first match, and CandidateSums quickly rules
 * out most of the others, because they can't be better.
 */
TINYH264_HOT_ENCODER MotionCandidate exhaustiveSearch(const MbEncodeContext& ctx,
                                               SearchArea& area, int range) {
  MotionCandidate best = diamondSearch(area, range);
  if (best.dx == 0 && best.dy == 0 && best.sad == 0) return best;
  int blockSums[4] = {0, 0, 0, 0};
  for (int y = 0; y < 16; y++) {
    const uint8_t* row = ctx.blockY + y * 16;
    for (int x = 0; x < 8; x++) {
      blockSums[y >> 3 << 1] += row[x];
      blockSums[(y >> 3 << 1) + 1] += row[x + 8];
    }
  }

  auto check = [&](int dx, int dy, int minimum) {
    // A candidate before the best one also wins with the same cost
    int length = abs(dx) + abs(dy);
    bool before = (best.dx != 0 || best.dy != 0) &&
                  (dy < best.dy || (dy == best.dy && dx < best.dx) ||
                   (dx == 0 && dy == 0));
    int limit = best.cost - length + (before ? 1 : 0);
    if (minimum >= limit) return;
    int sad = area.sad(dx, dy, limit);
    if (sad < limit) {
      best.dx = dx;
      best.dy = dy;
      best.sad = sad;
      best.cost = sad + length;
    }
  };

  if (area.direct() && range <= CandidateSums::kMaxRange) {
    CandidateSums sums(area, range, -range);
    for (int dy = -range; dy <= range; dy++) {
      for (int dx = -range; dx <= range; dx++) {
        int minimum = sums.minimumSad(dx, blockSums);
        if (minimum <= best.cost) check(dx, dy, minimum);
      }
      if (dy < range) sums.nextLine();
    }
  } else {
    for (int dy = -range; dy <= range; dy++) {
      for (int dx = -range; dx <= range; dx++) check(dx, dy, 0);
    }
  }
  return best;
}

/**
 * Finds the motion vector of the current macroblock and writes it to `outMv`,
 * in quarter-pel units (the search uses full pixels, so the low 2 bits are
 * always 0 - sub-pel refinement is a natural future improvement, not
 * implemented yet). Returns its SAD, without the bias for its length. `range`
 * is the largest offset in each direction, see
 * TinyH264Encoder::setMotionSearchRange(). Motion beyond it still gets coded,
 * just with a larger residual.
 *
 * Not inlined, so that SearchArea is only on the stack during the search.
 */
__attribute__((noinline)) TINYH264_WARM int motionSearch(
    const MbEncodeContext& ctx, const Frame& ref, int16_t* outMv, int range,
    MotionSearchAlgorithm algorithm) {
  SearchArea area(ctx, ref, range);
  MotionCandidate best = algorithm == MotionSearchAlgorithm::Fast
                             ? diamondSearch(area, range)
                             : exhaustiveSearch(ctx, area, range);
  outMv[0] = (int16_t)(best.dx * 4);
  outMv[1] = (int16_t)(best.dy * 4);
  return best.sad;
}

/**
 * Intra-vs-Inter fallback decision for one non-skip macroblock in a
 * P-slice (clause 7.3.5's mb_type >= 5 case) - a fast, SAD-based
 * heuristic (not full RDO, same design center as
 * h264_macroblock_encode.h's shouldUseIntra4x4()), run only after
 * P_Skip has already been ruled out (a genuine zero-bit skip is never
 * worse than either alternative, so it's checked first and short-
 * circuits this decision entirely - see Encoder::encodePFrame()).
 * `intraSad` is I_16x16's real best-mode SAD (the caller already ran
 * chooseIntra16x16Mode() to get it - see the same reasoning in
 * shouldUseIntra4x4()'s own comment for why reusing it here is cheap);
 * `interSad` is P_16x16's real best-match SAD from motionSearch().
 * `kInterFavorMargin` deliberately biases *toward* keeping Inter unless
 * Intra is clearly better: real video content usually favors Inter
 * (temporal redundancy is normally stronger than spatial), so an
 * unbiased "whichever SAD is lower" comparison would flip to Intra on
 * marginal differences that don't actually pay for Intra's typically-
 * larger signaling cost, and would needlessly break the `interCoded`
 * neighbor chain P_16x16 macroblocks' own MV prediction relies on for
 * their surrounding macroblocks. The margin exists to make this trigger
 * mainly on genuine motion-search failures (scene cuts, content
 * entering/leaving the search range, occlusion) - not tuned against a
 * rate-distortion curve, a documented starting point (see
 * test/native/test_encode_pslice_intra_fallback.cpp for the "does this
 * actually trigger on a real scene cut, and does skipping it hurt
 * quality" check this was verified against).
 */
inline bool shouldUseIntraInPSlice(int intraSad, int interSad) {
  const int kInterFavorMargin = 128;
  return intraSad + kInterFavorMargin < interSad;
}

/**
 * Motion-compensates a 16x16 macroblock (luma + both chroma planes) from
 * `ref` into `ctx.frame` at the current macroblock position - the
 * encoder-side counterpart of decoder/h264_macroblock_inter.h's
 * motionCompensatePartition(), specialized to a single whole-MB
 * partition (this milestone's only shape) and a fixed refIdx of 0
 * (single-reference-frame scope). Goes through the same
 * MotionCompensation classes (h264_motion.h) - the same interpolation
 * code the decoder uses, so a chosen integer-pel MV (fracX=fracY=0 at
 * the luma level; chroma can still land on a sub-pel position for an
 * odd integer luma MV, per clause 8.4.1.4's unit conversion, so the
 * chroma bilinear path still runs for real) reconstructs bit-identically
 * to what decoding this bitstream back would give.
 */
inline void motionCompensate16x16(MbEncodeContext& ctx,
                                   const Frame& ref, int16_t mvX,
                                   int16_t mvY) {
  int px = ctx.mbX * 16, py = ctx.mbY * 16;
  ctx.motionComp->luma(ctx.frame->yRow(py) + px, ctx.frame->strideY, ref, px, py,
                 16, 16, mvX, mvY);
  int cpx = ctx.mbX * 8, cpy = ctx.mbY * 8;
  ctx.motionComp->chroma(ctx.frame->uRow(cpy) + cpx, ctx.frame->strideC, ref.u(),
                    ref.strideC, ref.width / 2, ref.height / 2, cpx, cpy, 8,
                    8, mvX, mvY);
  ctx.motionComp->chroma(ctx.frame->vRow(cpy) + cpx, ctx.frame->strideC, ref.v(),
                    ref.strideC, ref.width / 2, ref.height / 2, cpx, cpy, 8,
                    8, mvX, mvY);
}

/**
 * Motion-compensates the current macroblock at (mvX,mvY) and computes its
 * full P_L0_16x16 residual (luma 4x4 transform/quantize for all 16
 * blocks, chroma via quantizeChroma()) into caller-provided storage,
 * without writing any bitstream - the "residual computation" half of what
 * used to be one monolithic encodeMacroblockInter16x16(). Fills `mb`
 * (type=kMbInter, mv/refIdx via fillPartitionMv(), cbpLuma/cbpChroma) and
 * `lumaBlocks`/`chromaBlocks`/`chromaDcGrid` with the real quantized
 * coefficients - not a throwaway trial - so a caller that already needs
 * this MV's residual for a skip check (see wouldHaveZeroResidual() below)
 * can hand the *same* computed result straight to finishInterMacroblock()
 * instead of paying for motion compensation and the full transform/
 * quantize pass a second time. Returns whether the residual is entirely
 * zero (both luma and chroma - the hadamard2x2()-mixed chroma DC block
 * means this can't be determined from any single 4x4 block in isolation).
 * Leaves the motion-compensated prediction sitting in ctx.frame as a side
 * effect (needed by whichever caller runs next either way: real residual
 * reconstruction if non-zero, or the skip's own final state if zero).
 */
TINYH264_WARM bool computeInterResidual(MbEncodeContext& ctx,
                                  const Frame& ref, int16_t mvX,
                                  int16_t mvY, int targetQp, MacroblockInfo& mb,
                                  int32_t lumaBlocks[16][16],
                                  int32_t chromaBlocks[2][4][16],
                                  int32_t chromaDcGrid[2][4]) {
  mb = MacroblockInfo();
  mb.type = kMbInter;
  fillPartitionMv(mb, 0, 0, 4, 4, mvX, mvY, 0);

  motionCompensate16x16(ctx, ref, mvX, mvY);

  const BlockQuantizer quantizer(targetQp);
  const int stride = ctx.frame->strideY;
  const uint8_t* rec = ctx.frame->yRow(ctx.mbY * 16) + ctx.mbX * 16;
  int cbpLuma = 0;
  for (int blk = 0; blk < 16; blk++) {
    int x = kBlk4x4X[blk] * 4, y = kBlk4x4Y[blk] * 4;
    if (transformAndQuantize(ctx.blockY + y * 16 + x, 16, rec + y * stride + x,
                             stride, lumaBlocks[blk], quantizer, false)) {
      cbpLuma |= (1 << (blk / 4));
    }
  }
  mb.cbpLuma = (uint8_t)cbpLuma;

  quantizeChroma(ctx, mb, targetQp, chromaBlocks, chromaDcGrid);

  return mb.cbpLuma == 0 && mb.cbpChroma == 0;
}

/**
 * Checks whether motion-compensating the current macroblock with
 * (mvX,mvY) and quantizing the resulting residual at `qp` would produce
 * an all-zero residual - used by the encoder's P-slice loop to decide
 * whether a macroblock whose motion-estimated best MV happens to equal
 * the *inferred* P_Skip MV (see skipMv() above) can actually be skipped
 * (skip always means "zero residual", so this check is what makes that
 * valid rather than just plausible). A thin wrapper around
 * computeInterResidual() that discards the computed mb/blocks - kept for
 * callers that only need the yes/no answer (see
 * test/native/test_encode_pslice_intra_fallback.cpp); Encoder::
 * encodePFrame() itself calls computeInterResidual() directly instead, so
 * it can reuse the computed residual via finishInterMacroblock() rather
 * than recomputing it from scratch when the answer turns out to be "no".
 */
inline bool wouldHaveZeroResidual(MbEncodeContext& ctx,
                                   const Frame& ref, int16_t mvX,
                                   int16_t mvY, int qp) {
  MacroblockInfo throwawayMb;
  int32_t throwawayLuma[16][16];
  int32_t throwawayChroma[2][4][16];
  int32_t throwawayChromaDc[2][4];
  return computeInterResidual(ctx, ref, mvX, mvY, qp, throwawayMb,
                               throwawayLuma, throwawayChroma,
                               throwawayChromaDc);
}

/**
 * Writes one P_L0_16x16 macroblock's bitstream (mb_type, mvd_l0, cbp,
 * mb_qp_delta, luma/chroma residual) and reconstructs it into ctx.frame,
 * from a residual already computed by computeInterResidual() for the same
 * (mvX,mvY) - the "bitstream writing" half of what used to be one
 * monolithic encodeMacroblockInter16x16() (see that function, now just a
 * thin compute-then-finish wrapper, and computeInterResidual()'s own
 * comment for why this split exists). `mb` is copied into
 * ctx.mbInfo->at(ctx.mbX, ctx.mbY) as-is (its cbpLuma/cbpChroma/mv/refIdx
 * were already set by computeInterResidual()); only qpY/nnz are filled in
 * here, since those depend on whether this macroblock actually has
 * residual to code. Returns the running QP after this macroblock (see the
 * mb_qp_delta gating note below - same "only coded if there's residual"
 * rule as I_4x4, not I_16x16's unconditional one).
 */
TINYH264_WARM int finishInterMacroblock(BitWriter& bw, MbEncodeContext& ctx,
                                  const MacroblockInfo& computedMb,
                                  int32_t lumaBlocks[16][16],
                                  int32_t chromaBlocks[2][4][16],
                                  int32_t chromaDcGrid[2][4], int16_t mvX,
                                  int16_t mvY, int qpPrev, int targetQp) {
  MacroblockInfo& mb = ctx.mbInfo->at(ctx.mbX, ctx.mbY);
  mb = computedMb;

  // --- mb_type, ref_idx_l0, mvd_l0 ---------------------------------------
  bw.ue(kPL0_16x16);
  /*
   * ref_idx_l0: decodeRefIdx() reads zero bits when numActiveRefs <= 1
   * (this milestone's only case, single-reference) - nothing to write.
   */
  int16_t predMv[2];
  predictMvGeneral(ctx, 0, 0, 4, 4, /*curRefIdx=*/0, -1, predMv);
  bw.se(mvX - predMv[0]);
  bw.se(mvY - predMv[1]);

  // --- coded_block_pattern (Inter uses kCbpInter, not kCbpIntra4x4) -----
  uint32_t cbpCode = 0;
  {
    uint8_t want = (uint8_t)(mb.cbpLuma | (mb.cbpChroma << 4));
    for (uint32_t i = 0; i < 48; i++) {
      if (kCbpInter[i] == want) {
        cbpCode = i;
        break;
      }
    }
  }
  bw.ue(cbpCode);

  /*
   * --- mb_qp_delta: only if there's residual (same gate as I_4x4, not
   * I_16x16's unconditional one - decodeMacroblockInter() never has an
   * `is16x16`-style override).
   */
  bool hasResidual = mb.cbpLuma != 0 || mb.cbpChroma != 0;
  int qpUsed = hasResidual ? targetQp : qpPrev;
  if (hasResidual) bw.se(targetQp - qpPrev);
  mb.qpY = (int8_t)qpUsed;

  // --- Luma residual ----------------------------------------------------
  writeLumaResidual(bw, ctx, mb, lumaBlocks);
  const int stride = ctx.frame->strideY;
  uint8_t* rec = ctx.frame->yRow(ctx.mbY * 16) + ctx.mbX * 16;
  for (int blk = 0; blk < 16; blk++) {
    if (mb.nnz[blk] != 0) {
      reconstructLuma4x4(
          rec + kBlk4x4Y[blk] * 4 * stride + kBlk4x4X[blk] * 4, stride,
          lumaBlocks[blk], targetQp);
    }
  }

  writeChromaResidual(bw, ctx, mb, targetQp, chromaBlocks, chromaDcGrid);

  return qpUsed;
}

/**
 * Encodes one P_L0_16x16 macroblock: motion compensation, residual
 * transform/quantize/CAVLC (the residual side mirrors
 * encodeMacroblockIntra4x4()'s luma loop closely - full per-4x4-block
 * transform, no Hadamard DC special-case, since that only applies to
 * Intra16x16 - and reuses quantizeChroma()/writeChromaResidual() for
 * chroma). A thin wrapper around computeInterResidual() +
 * finishInterMacroblock() (see each one's own comment) for callers that
 * don't already have a computed residual to reuse - Encoder::
 * encodePFrame() calls the two split halves directly instead, to avoid
 * recomputing a residual it may have already computed via
 * wouldHaveZeroResidual()'s skip check. Returns the running QP after this
 * macroblock.
 */
inline int encodeMacroblockInter16x16(BitWriter& bw,
                                       MbEncodeContext& ctx,
                                       const Frame& ref,
                                       int16_t mvX, int16_t mvY, int qpPrev,
                                       int targetQp) {
  MacroblockInfo mb;
  int32_t lumaBlocks[16][16];
  int32_t chromaBlocks[2][4][16];
  int32_t chromaDcGrid[2][4];
  computeInterResidual(ctx, ref, mvX, mvY, targetQp, mb, lumaBlocks,
                        chromaBlocks, chromaDcGrid);
  return finishInterMacroblock(bw, ctx, mb, lumaBlocks, chromaBlocks,
                                chromaDcGrid, mvX, mvY, qpPrev, targetQp);
}

/**
 * Determines the MV a decoder would infer for a P_Skip macroblock at
 * the current position (clause 8.4.1.1) - the encoder-side counterpart
 * of decoder/h264_macroblock_inter.h's decodePSkipMacroblock(), factored
 * out so the encoder can check "does my motion-estimated best MV match
 * what skip would give for free" without duplicating the zero-mv rule.
 */
inline void skipMv(const MbEncodeContext& ctx, int16_t* outMv) {
  MvNeighbor a = mvNeighborAt(ctx, -1, 0);
  MvNeighbor b = mvNeighborAt(ctx, 0, -1);
  bool zeroMv =
      (!a.available || !b.available)
          ? true
          : ((a.interCoded && a.refIdx == 0 && a.mv[0] == 0 && a.mv[1] == 0) ||
             (b.interCoded && b.refIdx == 0 && b.mv[0] == 0 && b.mv[1] == 0));
  if (zeroMv) {
    outMv[0] = outMv[1] = 0;
  } else {
    predictMvGeneral(ctx, 0, 0, 4, 4, 0, -1, outMv);
  }
}

/**
 * Encodes a P_Skip macroblock: no macroblock_layer() syntax at all
 * (clause 7.3.5 - a skip is signaled purely by mb_skip_run in the slice
 * data, handled by the caller, Encoder::encodePFrame()) - just motion-
 * compensates with the inferred skipMv() and marks the macroblock's
 * state for future neighbor lookups, mirroring decodePSkipMacroblock()
 * exactly (always refIdx 0, no residual).
 */
inline void encodeMacroblockPSkip(MbEncodeContext& ctx,
                                   const Frame& ref, int qp) {
  MacroblockInfo& mb = ctx.mbInfo->at(ctx.mbX, ctx.mbY);
  mb = MacroblockInfo();
  mb.type = kMbPSkip;
  mb.qpY = (int8_t)qp;

  int16_t mv[2];
  skipMv(ctx, mv);
  fillPartitionMv(mb, 0, 0, 4, 4, mv[0], mv[1], 0);
  motionCompensate16x16(ctx, ref, mv[0], mv[1]);
}

}  // namespace tinyh264
