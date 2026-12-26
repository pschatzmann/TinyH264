#pragma once
#include "common/h264_transform.h"
#include "h264_config.h"

#include <stdint.h>
#include <stdlib.h>  // abs()

/*
 * Header-only. The sample filters of the deblocking filter (clause 8.7.2.3 and
 * 8.7.2.4) and their tables. EdgeFilterCpp filters whole macroblock edges with
 * them; h264_deblock_pie.h has the SIMD counterpart.
 */

namespace tinyh264 {

/// alpha threshold (Table 8-16), indexed by indexA = Clip3(0,51,qPav+FilterOffsetA).
static const uint8_t kDeblockAlpha[52] = {
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    4,  4,  5,  6,  7,  8,  9,  10, 12, 13, 15, 17, 20, 22, 25, 28,
    32, 36, 40, 45, 50, 56, 63, 71, 80, 90, 101, 113, 127, 144, 162, 182,
    203, 226, 255, 255,
};
/// beta threshold (Table 8-16), indexed by indexB = Clip3(0,51,qPav+FilterOffsetB).
static const uint8_t kDeblockBeta[52] = {
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    2,  2,  2,  3,  3,  3,  3,  4,  4,  4,  6,  6,  7,  7,  8,  8,
    9,  9,  10, 10, 11, 11, 12, 12, 13, 13, 14, 14, 15, 15, 16, 16,
    17, 17, 18, 18,
};
/**
 * tC0 (Table 8-17), indexed [indexA][bS], bS 0..3 (bS==0 never used - no
 * filtering at all; bS==4 uses the separate "strong" filter below, not
 * this table).
 */
static const int8_t kDeblockTc0[52][4] = {
    {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0},
    {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0},
    {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0},
    {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0}, {-1, 0, 0, 0},
    {-1, 0, 0, 0}, {-1, 0, 0, 1}, {-1, 0, 0, 1}, {-1, 0, 0, 1},
    {-1, 0, 0, 1}, {-1, 0, 1, 1}, {-1, 0, 1, 1}, {-1, 1, 1, 1},
    {-1, 1, 1, 1}, {-1, 1, 1, 1}, {-1, 1, 1, 1}, {-1, 1, 1, 2},
    {-1, 1, 1, 2}, {-1, 1, 1, 2}, {-1, 1, 1, 2}, {-1, 1, 2, 3},
    {-1, 1, 2, 3}, {-1, 2, 2, 3}, {-1, 2, 2, 4}, {-1, 2, 3, 4},
    {-1, 2, 3, 4}, {-1, 3, 3, 5}, {-1, 3, 4, 6}, {-1, 3, 4, 6},
    {-1, 4, 5, 7}, {-1, 4, 5, 8}, {-1, 4, 6, 9}, {-1, 5, 7, 10},
    {-1, 6, 8, 11}, {-1, 6, 8, 13}, {-1, 7, 10, 14}, {-1, 8, 11, 16},
    {-1, 9, 12, 18}, {-1, 10, 13, 20}, {-1, 11, 15, 23}, {-1, 13, 17, 25},
};

/**
 * Clip3(lo, hi, v) as defined by clause 5.8, used throughout the filter
 * for both index/threshold clamping and sample-delta clamping.
 */
inline int clip3(int lo, int hi, int v) { return v < lo ? lo : (v > hi ? hi : v); }

/**
 * Filters one line of luma samples at consecutive `step` offsets from
 * `pix` (pix[-1*step]=p0, pix[0]=q0), clause 8.7.2.3 (bS<4, "Filtering
 * process for edges with bS less than 4") and 8.7.2.4 (bS==4, the
 * stronger "Filtering process for edges with bS equal to 4"). Gets the
 * full p1/p2 adjustments that filterEdgeChroma() below does not, since
 * only luma evaluates the ap/aq conditions for extending the filter to a
 * second sample on each side.
 */
inline void filterEdgeLuma(uint8_t* pix, int step, int bS, int alpha,
                            int beta, int tc0) {
  int p0 = pix[-1 * step], q0 = pix[0];
  if (abs(p0 - q0) >= alpha) return;
  int p1 = pix[-2 * step], q1 = pix[1 * step];
  if (abs(p1 - p0) >= beta || abs(q1 - q0) >= beta) return;
  int p2 = pix[-3 * step], q2 = pix[2 * step];

  if (bS < 4) {
    bool ap = abs(p2 - p0) < beta;
    bool aq = abs(q2 - q0) < beta;
    int tc = tc0 + (ap ? 1 : 0) + (aq ? 1 : 0);
    int delta = clip3(-tc, tc, ((q0 - p0) * 4 + (p1 - q1) + 4) >> 3);
    pix[-1 * step] = clip255(p0 + delta);
    pix[0] = clip255(q0 - delta);
    if (ap) {
      pix[-2 * step] = (uint8_t)(p1 + clip3(-tc0, tc0,
                                             (p2 + ((p0 + q0 + 1) >> 1) -
                                              2 * p1) >>
                                                 1));
    }
    if (aq) {
      pix[1 * step] = (uint8_t)(q1 + clip3(-tc0, tc0,
                                            (q2 + ((p0 + q0 + 1) >> 1) -
                                             2 * q1) >>
                                                1));
    }
  } else {
    bool ap = abs(p2 - p0) < beta;
    bool aq = abs(q2 - q0) < beta;
    bool strongCond = abs(p0 - q0) < ((alpha >> 2) + 2);
    if (ap && strongCond) {
      int p3 = pix[-4 * step];
      pix[-1 * step] = (uint8_t)((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
      pix[-2 * step] = (uint8_t)((p2 + p1 + p0 + q0 + 2) >> 2);
      pix[-3 * step] = (uint8_t)((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
    } else {
      pix[-1 * step] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
    }
    if (aq && strongCond) {
      int q3 = pix[3 * step];
      pix[0] = (uint8_t)((q2 + 2 * q1 + 2 * q0 + 2 * p0 + p1 + 4) >> 3);
      pix[1 * step] = (uint8_t)((q2 + q1 + q0 + p0 + 2) >> 2);
      pix[2 * step] = (uint8_t)((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
    } else {
      pix[0] = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
    }
  }
}

/**
 * Filters one line of chroma samples (one plane, Cb or Cr) at consecutive
 * `step` offsets from `pix`, clause 8.7.2.3/8.7.2.4's chromaEdgeFlag==1
 * case: only p0/q0 are ever modified (chroma has no p1/p2 "ap/aq"
 * strong-filter extension), and the bS==4 case always uses the simple
 * two-tap average rather than luma's 3-sample "strong" filter.
 */
inline void filterEdgeChroma(uint8_t* pix, int step, int bS, int alpha,
                              int beta, int tc0) {
  int p0 = pix[-1 * step], p1 = pix[-2 * step];
  int q0 = pix[0], q1 = pix[1 * step];
  if (abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
    return;

  if (bS < 4) {
    int tc = tc0 + 1;
    int delta = clip3(-tc, tc, ((q0 - p0) * 4 + (p1 - q1) + 4) >> 3);
    pix[-1 * step] = clip255(p0 + delta);
    pix[0] = clip255(q0 - delta);
  } else {
    pix[-1 * step] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
    pix[0] = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
  }
}

/// The thresholds of one edge: alpha/beta plus the tC0 row (indexed by bS).
struct DeblockThresholds {
  int alpha, beta;
  const int8_t* tc0;

  DeblockThresholds(int qpAvg, int alphaOff, int betaOff) {
    int indexA = clip3(0, 51, qpAvg + alphaOff);
    alpha = kDeblockAlpha[indexA];
    beta = kDeblockBeta[clip3(0, 51, qpAvg + betaOff)];
    tc0 = kDeblockTc0[indexA];
  }
  /// Nothing can be below a threshold of 0: the filter would do nothing.
  bool active() const { return alpha != 0 && beta != 0; }
};

/**
 * Filters one macroblock edge, consisting of 4 segments with their own bS.
 * `across` is the step across the edge, `along` the one along it.
 */
TINYH264_HOT void filterLumaEdge(uint8_t* pix, int across, int along,
                            const uint8_t* bS, const DeblockThresholds& t) {
  for (int g = 0; g < 4; g++) {
    if (bS[g] == 0) {
      pix += 4 * along;
      continue;
    }
    int tc0 = t.tc0[bS[g] & 3];
    for (int i = 0; i < 4; i++, pix += along) {
      filterEdgeLuma(pix, across, bS[g], t.alpha, t.beta, tc0);
    }
  }
}

/// Chroma counterpart of filterLumaEdge(): 2 samples per segment.
TINYH264_HOT void filterChromaEdge(uint8_t* pix, int across, int along,
                              const uint8_t* bS, const DeblockThresholds& t) {
  for (int g = 0; g < 4; g++) {
    if (bS[g] == 0) {
      pix += 2 * along;
      continue;
    }
    int tc0 = t.tc0[bS[g] & 3];
    for (int i = 0; i < 2; i++, pix += along) {
      filterEdgeChroma(pix, across, bS[g], t.alpha, t.beta, tc0);
    }
  }
}

/// Portable filter for whole macroblock edges.
struct EdgeFilterCpp {
  /**
   * Filters a 16 sample long luma edge. `vertical`: it runs along the rows'
   * start (across = 1), otherwise it is horizontal.
   */
  void luma(uint8_t* pix, int stride, bool vertical, const uint8_t* bS,
                   const DeblockThresholds& t) {
    filterLumaEdge(pix, vertical ? 1 : stride, vertical ? stride : 1, bS, t);
  }
  /// The same for the 8 sample long edges of both chroma planes.
  void chroma(uint8_t* u, uint8_t* v, int stride, bool vertical,
                     const uint8_t* bS, const DeblockThresholds& t) {
    filterChromaEdge(u, vertical ? 1 : stride, vertical ? stride : 1, bS, t);
    filterChromaEdge(v, vertical ? 1 : stride, vertical ? stride : 1, bS, t);
  }
};

}  // namespace tinyh264
