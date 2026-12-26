#pragma once
#include "common/h264_frame.h"
#include "common/h264_mb_info.h"
#include "common/h264_tables.h"
#include "h264_config.h"

#include <stdint.h>
#include <string.h>
#ifdef TINYH264_DEBUG_MB
#include <stdio.h>
#endif

/*
 * Header-only. Intra prediction, ITU-T H.264 clause 8.3. Operates directly
 * on the reconstructed pixels already sitting in the Frame buffer (raster
 * decode order guarantees any neighbor this code reads has already been
 * fully reconstructed - see h264_mb_info.h for why the luma 4x4 top-right
 * exception set {3,7,11,13,15} needs no separate bookkeeping).
 */

namespace tinyh264 {

/**
 * Intra_4x4 prediction modes (clause 8.3.1.2, Table 8-2). The nine
 * directional/DC modes for a single 4x4 luma block; see predictIntra4x4().
 */
enum Intra4x4PredMode {
  kI4Vertical = 0,
  kI4Horizontal = 1,
  kI4Dc = 2,
  kI4DiagDownLeft = 3,
  kI4DiagDownRight = 4,
  kI4VerticalRight = 5,
  kI4HorizontalDown = 6,
  kI4VerticalLeft = 7,
  kI4HorizontalUp = 8,
};

/**
 * Intra_16x16 prediction modes (clause 8.3.3, Table 7-11's mb_type
 * decomposition); see predictIntra16x16().
 */
enum Intra16x16PredMode {
  kI16Vertical = 0,
  kI16Horizontal = 1,
  kI16Dc = 2,
  kI16Plane = 3,
};

/**
 * intra_chroma_pred_mode values (clause 8.3.4, Table 8-5); see
 * predictIntraChromaPlane().
 */
enum IntraChromaPredMode {
  kChromaDc = 0,
  kChromaHorizontal = 1,
  kChromaVertical = 2,
  kChromaPlane = 3,
};

/**
 * Luma 4x4 blocks whose "top-right" neighbor is never available, because
 * (raster decode order within the MB, plus right-neighbor-MB never being
 * decoded yet) it can't be - see h264_mb_info.h header comment.
 */
inline bool blk4x4TopRightAlwaysUnavailable(int blkIdx) {
  return blkIdx == 3 || blkIdx == 7 || blkIdx == 11 || blkIdx == 13 ||
         blkIdx == 15;
}

// --- 4x4 luma prediction --------------------------------------------------

/**
 * Reconstructed-sample neighborhood for one 4x4 luma block: the 4 left,
 * top, and top-right samples plus the single top-left corner sample, and
 * which of them are actually available (clause 6.4.9 neighbor
 * derivation). Built by gatherNeighbors4x4(), consumed by
 * predictIntra4x4().
 */
struct Neighbors4x4 {
  bool haveLeft = false, haveTop = false, haveTopLeft = false,
       haveTopRight = false;
  uint8_t left[4] = {0};       // left[y]
  uint8_t top[4] = {0};        // top[x]
  uint8_t topRight[4] = {0};   // top[4+x], substituted if unavailable
  uint8_t topLeft = 0;
};

/**
 * Gathers the Neighbors4x4 for luma 4x4 block `blkIdx` at pixel position
 * (px,py), given the enclosing macroblock's edge availability. Handles
 * both purely-local neighbors (already reconstructed earlier blocks
 * within this same macroblock) and cross-macroblock neighbors, plus the
 * clause 8.3.1.2.1 top-right substitution (repeat the last top sample)
 * when the true top-right neighbor doesn't exist.
 */
inline Neighbors4x4 gatherNeighbors4x4(const Frame& f, int px, int py,
                                        int blkIdx, bool mbLeftAvail,
                                        bool mbTopAvail, bool mbTopLeftAvail,
                                        bool mbTopRightAvail) {
  Neighbors4x4 n;
  int bx = kBlk4x4X[blkIdx], by = kBlk4x4Y[blkIdx];

  n.haveLeft = (bx > 0) || mbLeftAvail;
  n.haveTop = (by > 0) || mbTopAvail;
  n.haveTopLeft = (bx > 0 && by > 0) || (bx == 0 && by > 0 && mbLeftAvail) ||
                  (bx > 0 && by == 0 && mbTopAvail) ||
                  (bx == 0 && by == 0 && mbTopLeftAvail);

  if (blk4x4TopRightAlwaysUnavailable(blkIdx)) {
    n.haveTopRight = false;
  } else if (by == 0) {
    n.haveTopRight = (bx == 3) ? mbTopRightAvail : mbTopAvail;
  } else {
    n.haveTopRight = true;  // local, already decoded (see header comment)
  }

  if (n.haveLeft) {
    for (int i = 0; i < 4; i++) n.left[i] = f.yRow(py + i)[px - 1];
  }
  if (n.haveTop) {
    const uint8_t* row = f.yRow(py - 1);
    for (int i = 0; i < 4; i++) n.top[i] = row[px + i];
  }
  if (n.haveTopLeft) {
    n.topLeft = f.yRow(py - 1)[px - 1];
  }
  if (n.haveTopRight) {
    const uint8_t* row = f.yRow(py - 1);
    for (int i = 0; i < 4; i++) n.topRight[i] = row[px + 4 + i];
  } else if (n.haveTop) {
    for (int i = 0; i < 4; i++) n.topRight[i] = n.top[3];
  }
  return n;
}

/**
 * Calculates the prediction of one 4x4 luma block for any of the nine
 * Intra_4x4 modes (clause 8.3.1.2). The diagonal modes only use averages of 2
 * or 3 samples in a row along the edge from the bottom left to the top right,
 * so these are calculated once for all of them; the encoder tries every mode.
 * The caller must not ask for a mode whose neighbors are not available, only
 * kI4Dc handles that (the syntax guarantees it for the decoder, clause
 * 8.3.1.1).
 */
class Intra4x4Predictor {
 public:
  explicit Intra4x4Predictor(const Neighbors4x4& n) : n_(n) {}

  /// Writes the prediction to pred[y * 4 + x].
  inline __attribute__((always_inline)) void predict(int mode, uint8_t* pred) {
    if (mode >= kI4DiagDownLeft && !haveAverages_) calculateAverages();
    const uint8_t* a2 = average2_;
    const uint8_t* a3 = average3_;
    switch (mode) {
      case kI4Vertical:
        for (int y = 0; y < 4; y++) setRow(pred, y, n_.top);
        break;
      case kI4Horizontal:
        for (int y = 0; y < 4; y++) fillRow(pred, y, n_.left[y]);
        break;
      case kI4Dc: {
        const uint8_t dc = dcValue();
        for (int y = 0; y < 4; y++) fillRow(pred, y, dc);
        break;
      }
      case kI4DiagDownLeft:
        for (int y = 0; y < 4; y++) setRow(pred, y, a3 + 5 + y);
        break;
      case kI4DiagDownRight:
        for (int y = 0; y < 4; y++) setRow(pred, y, a3 + 3 - y);
        break;
      case kI4VerticalRight:
        setRow(pred, 0, a2 + 4);
        setRow(pred, 1, a3 + 3);
        setRow(pred, 2, a2 + 3);
        setRow(pred, 3, a3 + 2);
        pred[8] = a3[2];
        pred[12] = a3[1];
        break;
      case kI4HorizontalDown:
        for (int y = 0; y < 4; y++) {
          pred[y * 4] = a2[3 - y];
          pred[y * 4 + 1] = a3[3 - y];
          pred[y * 4 + 2] = a2[4 - y];
          pred[y * 4 + 3] = a3[4 - y];
        }
        pred[2] = a3[4];
        pred[3] = a3[5];
        break;
      case kI4VerticalLeft:
        setRow(pred, 0, a2 + 5);
        setRow(pred, 1, a3 + 5);
        setRow(pred, 2, a2 + 6);
        setRow(pred, 3, a3 + 6);
        break;
      case kI4HorizontalUp: {
        const uint8_t last = n_.left[3];
        pred[0] = a2[2];
        pred[1] = a3[1];
        pred[2] = pred[4] = a2[1];
        pred[3] = pred[5] = a3[0];
        pred[6] = pred[8] = a2[0];
        pred[7] = pred[9] = (uint8_t)((n_.left[2] + 3 * last + 2) >> 2);
        pred[10] = pred[11] = last;
        fillRow(pred, 3, last);
        break;
      }
    }
  }

 private:
  static inline __attribute__((always_inline)) void setRow(
      uint8_t* pred, int y, const uint8_t* src) {
    for (int x = 0; x < 4; x++) pred[y * 4 + x] = src[x];
  }
  static inline __attribute__((always_inline)) void fillRow(uint8_t* pred,
                                                            int y, uint8_t v) {
    for (int x = 0; x < 4; x++) pred[y * 4 + x] = v;
  }

  uint8_t dcValue() const {
    int top = n_.top[0] + n_.top[1] + n_.top[2] + n_.top[3];
    int left = n_.left[0] + n_.left[1] + n_.left[2] + n_.left[3];
    if (n_.haveTop && n_.haveLeft) return (uint8_t)((top + left + 4) >> 3);
    if (n_.haveTop) return (uint8_t)((top + 2) >> 2);
    if (n_.haveLeft) return (uint8_t)((left + 2) >> 2);
    return 128;
  }

  void calculateAverages() {
    // left[3..0], top left, top[0..3], top right[0..3], and the last repeated
    uint8_t edge[14];
    for (int i = 0; i < 4; i++) {
      edge[i] = n_.left[3 - i];
      edge[5 + i] = n_.top[i];
      edge[9 + i] = n_.topRight[i];
    }
    edge[4] = n_.topLeft;
    edge[13] = n_.topRight[3];
    for (int i = 0; i < 12; i++) {
      average2_[i] = (uint8_t)((edge[i] + edge[i + 1] + 1) >> 1);
      average3_[i] =
          (uint8_t)((edge[i] + 2 * edge[i + 1] + edge[i + 2] + 2) >> 2);
    }
    haveAverages_ = true;
  }

  const Neighbors4x4& n_;
  bool haveAverages_ = false;
  uint8_t average2_[12] = {};  ///< of the edge samples i and i + 1
  uint8_t average3_[12] = {};  ///< of i, i + 1 (twice) and i + 2
};

/**
 * Predicts and writes one 4x4 luma block at pixel position (px,py), see
 * Intra4x4Predictor. The caller adds the residual on top afterward.
 */
TINYH264_WARM void predictIntra4x4(Frame& f, int px, int py, int mode,
                             const Neighbors4x4& n) {
  uint8_t pred[16];
  Intra4x4Predictor(n).predict(mode, pred);
  for (int y = 0; y < 4; y++) {
    uint8_t* row = f.yRow(py + y) + px;
    for (int x = 0; x < 4; x++) row[x] = pred[y * 4 + x];
  }
}

/*
 * --- Generic block DC/Vertical/Horizontal/Plane, shared by 16x16 luma and
 *     8x8 chroma (which don't have the 4x4's quirky diagonal modes) ------
 */

/**
 * Writes the Plane mode prediction of a size x size block (clause 8.3.3.4 for
 * 16x16 luma, 8.3.4.4 for 8x8 chroma - same formula, different rounding
 * constants), given top[]/left[] with `size` entries each, and topLeft.
 */
inline void predictPlane(uint8_t* dst, int stride, int size, const uint8_t* top,
                         const uint8_t* left, uint8_t topLeft) {
  const int half = size / 2;
  int H = half * (top[size - 1] - topLeft);
  int V = half * (left[size - 1] - topLeft);
  for (int i = 0; i < half - 1; i++) {
    H += (i + 1) * (top[half + i] - top[half - 2 - i]);
    V += (i + 1) * (left[half + i] - left[half - 2 - i]);
  }
  int b, c;
  if (size == 16) {
    b = (5 * H + 32) >> 6;
    c = (5 * V + 32) >> 6;
  } else {  // size == 8 (chroma)
    b = (17 * H + 16) >> 5;
    c = (17 * V + 16) >> 5;
  }
  int rowStart = 16 * (top[size - 1] + left[size - 1]) - (half - 1) * (b + c) + 16;
  for (int y = 0; y < size; y++, dst += stride, rowStart += c) {
    int v = rowStart;
    for (int x = 0; x < size; x++, v += b) {
      int pixel = v >> 5;
      if ((pixel & ~255) != 0) pixel = pixel < 0 ? 0 : 255;
      dst[x] = (uint8_t)pixel;
    }
  }
}

/// Sum of `count` samples.
inline int sumOfSamples(const uint8_t* p, int count) {
  int sum = 0;
  for (int i = 0; i < count; i++) sum += p[i];
  return sum;
}

/// Fills a w x h block, w a multiple of 4, dst and stride aligned to 4.
inline void fillBlock(uint8_t* dst, int stride, int w, int h, int value) {
  typedef uint32_t __attribute__((may_alias)) Word;
  const uint32_t word = (uint32_t)value * 0x01010101u;
  for (int y = 0; y < h; y++, dst += stride) {
    for (int x = 0; x < w; x += 4) *reinterpret_cast<Word*>(dst + x) = word;
  }
}

/// Copies the row of w samples above a block into each of its h rows. Same
/// requirements as fillBlock().
inline void copyRowAbove(uint8_t* dst, int stride, int w, int h) {
  typedef uint32_t __attribute__((may_alias)) Word;
  for (int x = 0; x < w; x += 4) {
    const uint32_t word = *reinterpret_cast<const Word*>(dst + x - stride);
    uint8_t* out = dst + x;
    for (int y = 0; y < h; y++, out += stride) *reinterpret_cast<Word*>(out) = word;
  }
}

// --- 16x16 luma prediction ------------------------------------------------

/**
 * Predicts and writes a whole 16x16 luma macroblock (clause 8.3.3, the
 * four Intra_16x16 modes), reading the macroblock's actual top/left
 * neighbor availability directly (unlike 4x4, which relies on
 * mode-signaling constraints, 16x16 DC handles unavailable neighbors
 * explicitly since kI16Dc doesn't have that same guarantee at the whole-MB
 * level for the topAvail-only/leftAvail-only/neither cases).
 */
TINYH264_WARM void predictIntra16x16(Frame& f, int mbX, int mbY, int mode,
                               bool leftAvail, bool topAvail,
                               bool topLeftAvail) {
  const int stride = f.strideY;
  uint8_t* dst = f.yRow(mbY * 16) + mbX * 16;
  const uint8_t* top = dst - stride;
  uint8_t left[16] = {0};
  if (leftAvail)
    for (int i = 0; i < 16; i++) left[i] = dst[i * stride - 1];

  switch (mode) {
    case kI16Vertical:
      copyRowAbove(dst, stride, 16, 16);
      break;
    case kI16Horizontal:
      for (int y = 0; y < 16; y++) fillBlock(dst + y * stride, stride, 16, 1, left[y]);
      break;
    case kI16Plane:
      predictPlane(dst, stride, 16, top, left, topLeftAvail ? top[-1] : 0);
      break;
    case kI16Dc:
    default: {
      int dc = 128;
      if (topAvail && leftAvail) {
        dc = (sumOfSamples(top, 16) + sumOfSamples(left, 16) + 16) >> 5;
      } else if (topAvail) {
        dc = (sumOfSamples(top, 16) + 8) >> 4;
      } else if (leftAvail) {
        dc = (sumOfSamples(left, 16) + 8) >> 4;
      }
      fillBlock(dst, stride, 16, 16, dc);
      break;
    }
  }
}

// --- Chroma (8x8 per plane, 4:2:0) prediction ------------------------------

/**
 * Predicts and writes one 8x8 chroma plane (Cb or Cr) for a macroblock,
 * clause 8.3.4 (the four chroma prediction modes). Takes a raw plane
 * pointer rather than a Frame, since it's called once per plane (u and
 * v) with otherwise-identical arguments. The DC mode (clause 8.3.4.1)
 * computes each of the four 4x4 quadrants' DC value independently rather
 * than one 8x8-wide average - see the FFmpeg-cross-checked formulas
 * inline below for exactly which neighbor samples each quadrant uses
 * (this is the code that had a bottom-right-quadrant bug, since fixed:
 * when both top and left are available, the bottom-right quadrant's DC
 * is the combined average of top[4..7] AND left[4..7], not one side
 * alone - matching FFmpeg's pred8x8_dc/h264pred_template.c).
 */
TINYH264_WARM void predictIntraChromaPlane(uint8_t* plane, int stride, int px,
                                     int py, int mode, bool leftAvail,
                                     bool topAvail, bool topLeftAvail) {
  uint8_t* dst = plane + py * stride + px;
  const uint8_t* top = dst - stride;
  uint8_t left[8] = {0};
  if (leftAvail)
    for (int i = 0; i < 8; i++) left[i] = dst[i * stride - 1];

  switch (mode) {
    case kChromaVertical:
      copyRowAbove(dst, stride, 8, 8);
      break;
    case kChromaHorizontal:
      for (int y = 0; y < 8; y++) fillBlock(dst + y * stride, stride, 8, 1, left[y]);
      break;
    case kChromaPlane:
      predictPlane(dst, stride, 8, top, left, topLeftAvail ? top[-1] : 0);
      break;
    case kChromaDc:
    default: {
      // Each 4x4 quadrant has its own DC value, clause 8.3.4.1
      int topLeft = 128, topRight = 128, bottomLeft = 128, bottomRight = 128;
      int t0 = 0, t1 = 0, l0 = 0, l1 = 0;
      if (topAvail) {
        t0 = sumOfSamples(top, 4);
        t1 = sumOfSamples(top + 4, 4);
      }
      if (leftAvail) {
        l0 = sumOfSamples(left, 4);
        l1 = sumOfSamples(left + 4, 4);
      }
      if (topAvail && leftAvail) {
        topLeft = (t0 + l0 + 4) >> 3;
        topRight = (t1 + 2) >> 2;
        bottomLeft = (l1 + 2) >> 2;
        bottomRight = (t1 + l1 + 4) >> 3;
      } else if (topAvail) {
        topLeft = bottomLeft = (t0 + 2) >> 2;
        topRight = bottomRight = (t1 + 2) >> 2;
      } else if (leftAvail) {
        topLeft = topRight = (l0 + 2) >> 2;
        bottomLeft = bottomRight = (l1 + 2) >> 2;
      }
      fillBlock(dst, stride, 4, 4, topLeft);
      fillBlock(dst + 4, stride, 4, 4, topRight);
      fillBlock(dst + 4 * stride, stride, 4, 4, bottomLeft);
      fillBlock(dst + 4 * stride + 4, stride, 4, 4, bottomRight);
      break;
    }
  }
}

}  // namespace tinyh264
