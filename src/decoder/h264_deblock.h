#pragma once
#include "common/h264_frame.h"
#include "common/h264_mb_info.h"
#include "common/h264_transform.h"
#include "decoder/h264_deblock_pie.h"  // EdgeFilter
#include "decoder/h264_macroblock.h"  // kInvBlk4x4
#include "decoder/h264_sps_pps.h"
#include "h264_config.h"  // TINYH264_HOT

#include <stdint.h>
#include <stdlib.h>  // abs()

/*
 * Header-only. In-loop deblocking filter, ITU-T H.264 clause 8.7. The sample
 * filters are in h264_deblock_filter.h and h264_deblock_pie.h. Table values
 * (alpha/beta/tC0) cross-checked against FFmpeg's
 * libavcodec/h264_loopfilter.c rather than transcribed from memory (same
 * rationale as h264_cavlc_tables.h / h264_tables.h).
 *
 * Boundary-strength derivation (8.7.2.1) covers all of Baseline's cases:
 * bS 4 (macroblock-boundary edges) / 3 (internal edges) whenever either
 * side is Intra-coded, bS 2 when either side has coded residual, and bS 1
 * (motion vector difference >= 4 quarter-samples) / 0 (identical motion,
 * no filtering) for Inter/P_Skip macroblocks - see boundaryStrength().
 */

namespace tinyh264 {

/**
 * The part of boundaryStrength() that depends on the motion: 1 if the 4x4
 * blocks use different reference pictures or motion vectors that differ by a
 * full sample or more, else 0.
 */
inline int motionStrength(const MacroblockInfo& p, int pBlk,
                          const MacroblockInfo& q, int qBlk) {
  if (p.refIdx[pBlk] != q.refIdx[qBlk]) return 1;
  int dx = p.mv[pBlk][0] - q.mv[qBlk][0];
  int dy = p.mv[pBlk][1] - q.mv[qBlk][1];
  if (dx < 0) dx = -dx;
  if (dy < 0) dy = -dy;
  return (dx >= 4 || dy >= 4) ? 1 : 0;
}

/**
 * Boundary strength (bS) between two 4x4 luma blocks p (before the edge)
 * and q (after it), clause 8.7.2.1: 4/3 (isMbEdge picks which) if either
 * side is Intra, else 2 if either side has coded residual (nnz > 0), else
 * 1 if the two sides use different reference pictures OR their motion
 * vectors differ by >= 4 quarter-samples in either component, else 0 (no
 * filtering). Comparing refIdx values directly (rather than the actual
 * referenced picture identity) is exact, not an approximation, given this
 * decoder's other simplifications: ref_pic_list_modification() reordering
 * is rejected as unsupported (h264_slice_header.h), so within one
 * picture refIdx N always maps to the same stored reference picture
 * across every slice of that picture - reference lists only change at
 * picture boundaries. Reused verbatim for the co-located chroma edge (see
 * deblockPicture()'s chroma section) since clause 8.7.2.1 derives bS from
 * luma properties even when the filter being applied is chroma's.
 */
inline int boundaryStrength(const MacroblockInfo& p, int pBlk,
                             const MacroblockInfo& q, int qBlk,
                             bool isMbEdge) {
  if (p.isIntra() || q.isIntra()) return isMbEdge ? 4 : 3;
  if (p.nnz[pBlk] > 0 || q.nnz[qBlk] > 0) return 2;
  return motionStrength(p, pBlk, q, qBlk);
}

/**
 * Whether the macroblock-boundary edge between `mb` (at mbX,mbY) and its
 * neighbor (at neighborX,neighborY) should be filtered at all, per clause
 * 8.7's disable_deblocking_filter_idc handling: 0 = filter normally, 1 =
 * never filter this MB's edges (caller skips this whole macroblock before
 * even calling this function - see deblockPicture()), 2 = filter internal
 * edges but skip the MB boundary specifically when the neighbor is in a
 * different slice.
 */
inline bool mbEdgeFilterable(const MacroblockInfo& mb, uint8_t mbSliceId,
                              const MbInfoTable& mbInfo, int neighborX,
                              int neighborY) {
  if (mb.disableDeblockIdc == 1) return false;
  if (mb.disableDeblockIdc == 2) {
    return mbInfo.sliceIdAt(neighborX, neighborY) == (int)mbSliceId;
  }
  return true;
}

/// All bS values of an edge at once, to test them for "nothing to do".
inline bool anyStrength(const uint8_t* bS) {
  return (bS[0] | bS[1] | bS[2] | bS[3]) != 0;
}

/**
 * Filters the edges of one direction of a macroblock, luma or chroma. bS is
 * indexed [edge][segment]. The luma edges 1 and 3 have no chroma counterpart.
 */
struct DeblockEdges {
  uint8_t bS[4][4];

  /**
   * Derives bS for the macroblock `mb`. `neighbor` is the macroblock on the
   * other side of edge 0, or nullptr if that edge is not to be filtered.
   * `vertical`: vertical edges (neighbor = left), otherwise horizontal ones.
   * Returns false if all of them are 0.
   */
  bool derive(const MacroblockInfo& mb, const MacroblockInfo* neighbor,
              bool vertical) {
    if (mb.isIntra()) {
      setEdge(0, neighbor != nullptr ? 4 : 0);
      for (int edge = 1; edge < 4; edge++) setEdge(edge, 3);
      return true;
    }
    bool any = false;
    // ELV1's shortcut: one motion vector and no residual -> no inner edges.
    bool inner = true;
    if (mb.uniformMotion) {
      int coded = 0;
      for (int i = 0; i < 16; i++) coded |= mb.nnz[i];
      inner = coded != 0;
    }
    for (int edge = 0; edge < 4; edge++) {
      if (edge == 0 ? neighbor == nullptr : !inner) {
        setEdge(edge, 0);
        continue;
      }
      if (edge == 0 && neighbor->isIntra()) {
        setEdge(0, 4);
        any = true;
        continue;
      }
      const MacroblockInfo& p = edge == 0 ? *neighbor : mb;
      const bool uniform = p.uniformMotion && mb.uniformMotion;
      const int motion = uniform && edge == 0 ? motionStrength(p, 0, mb, 0) : 0;
      for (int g = 0; g < 4; g++) {
        int pEdge = (edge - 1) & 3;
        int qBlk = vertical ? kInvBlk4x4[g][edge] : kInvBlk4x4[edge][g];
        int pBlk = vertical ? kInvBlk4x4[g][pEdge] : kInvBlk4x4[pEdge][g];
        int strength =
            uniform ? ((p.nnz[pBlk] | mb.nnz[qBlk]) != 0 ? 2 : motion)
                    : boundaryStrength(p, pBlk, mb, qBlk, edge == 0);
        bS[edge][g] = (uint8_t)strength;
        any = any || strength != 0;
      }
    }
    return any;
  }

 private:
  void setEdge(int edge, int strength) {
    for (int g = 0; g < 4; g++) bS[edge][g] = (uint8_t)strength;
  }
};

/**
 * Filters one macroblock row in place (part of clause 8.7's outer loop:
 * every macroblock in raster order, each MB's left then top edges - vertical
 * edges before horizontal, per spec - luma before chroma). The rows must be
 * filtered from top to bottom. Besides the row itself this changes the last 3
 * luma and the last chroma line of the row above, so the row below must have
 * been reconstructed before (its intra prediction uses the unfiltered last
 * line), but isn't accessed. `mbInfo` supplies both
 * the per-macroblock coding state (mb_type, nnz, mv, qpY) boundaryStrength()
 * needs and the per-slice bookkeeping mbEdgeFilterable() needs for
 * disable_deblocking_filter_idc == 2.
 */
TINYH264_WARM void deblockMbRow(Frame& frame, MbInfoTable& mbInfo,
                                const Pps& pps, int mbY) {
  const int mbWidth = mbInfo.mbWidth();
  const int strideY = frame.strideY, strideC = frame.strideC;
  const int chromaOff = pps.chromaQpIndexOffset;
  EdgeFilter filter;

  for (int mbX = 0; mbX < mbWidth; mbX++) {
    const MacroblockInfo& mb = mbInfo.at(mbX, mbY);
    if (mb.disableDeblockIdc == 1) continue;
    uint8_t mySliceId = (uint8_t)mbInfo.sliceIdAt(mbX, mbY);

    const int alphaOff = mb.alphaC0OffsetDiv2 * 2;
    const int betaOff = mb.betaOffsetDiv2 * 2;
    const int qp = mb.qpY;
    const int cqp = chromaQp(qp, chromaOff);

    const MacroblockInfo* left =
        mbX > 0 && mbEdgeFilterable(mb, mySliceId, mbInfo, mbX - 1, mbY)
            ? &mbInfo.at(mbX - 1, mbY)
            : nullptr;
    const MacroblockInfo* top =
        mbY > 0 && mbEdgeFilterable(mb, mySliceId, mbInfo, mbX, mbY - 1)
            ? &mbInfo.at(mbX, mbY - 1)
            : nullptr;

    uint8_t* luma = frame.yRow(mbY * 16) + mbX * 16;
    uint8_t* u = frame.uRow(mbY * 8) + mbX * 8;
    uint8_t* v = frame.vRow(mbY * 8) + mbX * 8;
    const DeblockThresholds inner(qp, alphaOff, betaOff);
    const DeblockThresholds innerC(cqp, alphaOff, betaOff);

    /*
     * Vertical edges (filtering along the rows), then horizontal ones. bS
     * is derived per 4x4 *segment* of an edge, since Inter macroblocks can
     * have different coefficients/motion per 4x4 block along it.
     *
     * Chroma: MB-boundary edge + one internal edge per direction (4:2:0,
     * 4x4 chroma transform blocks in an 8x8 area). Reuses the bS of the
     * co-located *luma* edge (clause 8.7.2.1 defines bS from luma
     * properties even when filtering chroma). Chroma MB height/width (8)
     * is exactly half luma's (16), so each of the 4 luma segments along an
     * edge maps 1:1 to a 2-sample chroma segment - *all four* bS values are
     * used, not just every other one (see FFmpeg's h264_loop_filter_chroma:
     * 4 groups x inner_iters=2). Uses the chroma QP, averaged with the
     * neighbor's chroma QP. Luma and chroma are independent planes, so it
     * doesn't matter that both are done per direction here.
     */
    for (int direction = 0; direction < 2; direction++) {
      const bool vertical = direction == 0;
      const MacroblockInfo* neighbor = vertical ? left : top;
      DeblockEdges edges;
      if (!edges.derive(mb, neighbor, vertical)) continue;

      const int across = vertical ? 1 : strideY;
      const int acrossC = vertical ? 1 : strideC;

      if (anyStrength(edges.bS[0])) {
        const DeblockThresholds outer((qp + neighbor->qpY + 1) >> 1,
                                      alphaOff, betaOff);
        if (outer.active()) {
          filter.luma(luma, strideY, vertical, edges.bS[0], outer);
        }
        const DeblockThresholds outerC(
            (cqp + chromaQp(neighbor->qpY, chromaOff) + 1) >> 1, alphaOff,
            betaOff);
        if (outerC.active()) {
          filter.chroma(u, v, strideC, vertical, edges.bS[0], outerC);
        }
      }
      if (inner.active()) {
        for (int edge = 1; edge < 4; edge++) {
          if (!anyStrength(edges.bS[edge])) continue;
          filter.luma(luma + edge * 4 * across, strideY, vertical,
                      edges.bS[edge], inner);
        }
      }
      if (innerC.active() && anyStrength(edges.bS[2])) {
        filter.chroma(u + 4 * acrossC, v + 4 * acrossC, strideC, vertical,
                      edges.bS[2], innerC);
      }
    }
  }
}

/**
 * Filters an entire picture in place, after all of its slices have been
 * reconstructed.
 */
inline void deblockPicture(Frame& frame, MbInfoTable& mbInfo, const Pps& pps) {
  for (int mbY = 0; mbY < mbInfo.mbHeight(); mbY++) {
    deblockMbRow(frame, mbInfo, pps, mbY);
  }
}

}  // namespace tinyh264
