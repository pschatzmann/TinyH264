#pragma once
#include <stddef.h>
#include <stdint.h>

namespace tinyh264 {

/**
 * MSB-first bitstream reader over a single NAL unit's RBSP (Raw Byte
 * Sequence Payload - emulation-prevention bytes already stripped, see
 * NalUnit in h264_nal.h). Implements the elementary descriptors the H.264
 * syntax tables are written in terms of (clause 7.2, Table 7-1):
 * u(n), ue(v), se(v), plus the byte-alignment and end-of-data helpers
 * (more_rbsp_data(), rbsp_trailing_bits()) needed to walk a whole slice.
 * Every parser in this library (SPS/PPS, slice header, macroblock layer,
 * CAVLC residuals) is built directly on top of this class.
 */
class BitReader {
 public:
  /**
   * Wraps `size` bytes at `data` (not copied/owned - caller must keep the
   * buffer alive for the BitReader's lifetime) for reading from bit 0.
   */
  BitReader(const uint8_t* data, size_t size)
      : data_(data), size_(size) {}

  /**
   * u(n): reads the next n bits (0 <= n <= 32) as an unsigned integer,
   * MSB first, per clause 7.2's bit string parsing.
   */
  __attribute__((always_inline)) uint32_t u(int n) {
    if (n <= 0) return 0;
    uint32_t val = peek32() >> (32 - n);
    skip(n);
    return val;
  }

  /**
   * The next 32 bits, MSB first, without consuming them. Bits past the end
   * of the buffer read as 0.
   */
  __attribute__((always_inline)) uint32_t peek32() const {
    size_t pos = bitPos_ >> 3;
    int shift = (int)(bitPos_ & 7);
    if (pos + 5 <= size_) {
      const uint8_t* p = data_ + pos;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
      // This CPU can load unaligned words, but GCC doesn't make use of it.
      typedef uint32_t __attribute__((may_alias)) Word;
      uint32_t w = __builtin_bswap32(*reinterpret_cast<const Word*>(p));
#else
      uint32_t w = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                   ((uint32_t)p[2] << 8) | p[3];
#endif
      return shift ? (w << shift) | (p[4] >> (8 - shift)) : w;
    }
    uint64_t w = 0;
    for (size_t i = 0; i < 5; i++) {
      w = (w << 8) | (pos + i < size_ ? data_[pos + i] : 0);
    }
    return (uint32_t)(w >> (8 - shift));
  }

  /// Consumes n bits; sets error() if that runs past the end of the buffer.
  __attribute__((always_inline)) void skip(int n) {
    bitPos_ += (size_t)n;
    if (bitPos_ > size_ * 8) {
      bitPos_ = size_ * 8;
      error_ = true;
    }
  }

  /// Number of leading zero bits of v (32 for 0).
  static int leadingZeros(uint32_t v) {
#if defined(__GNUC__) || defined(__clang__)
    return v ? __builtin_clz(v) : 32;
#else
    int n = 0;
    while (n < 32 && !(v & 0x80000000u)) {
      v <<= 1;
      n++;
    }
    return n;
#endif
  }

  /**
   * u(1) read as a bool - convenience for the many one-bit "_flag" syntax
   * elements (e.g. entropy_coding_mode_flag, frame_mbs_only_flag).
   */
  bool flag() { return u(1) != 0; }

  /**
   * ue(v): Exp-Golomb unsigned integer, ITU-T H.264 clause 9.1. Used
   * throughout the syntax for values with no fixed range (e.g. seq/pic
   * parameter set ids, mb_type, coded_block_pattern, and indirectly by
   * se() for signed residuals).
   */
  uint32_t ue() {
    uint32_t bits = peek32();
    int zeros = leadingZeros(bits);
    if (zeros < 16) {  // the whole code word is in `bits`
      skip(2 * zeros + 1);
      return error_ ? 0 : (bits >> (31 - 2 * zeros)) - 1;
    }
    skip(zeros + 1);
    if (zeros >= 32 || error_) {
      error_ = true;
      return 0;
    }
    uint32_t info = u(zeros);
    return error_ ? 0 : ((1u << zeros) - 1) + info;
  }

  /**
   * se(v): Exp-Golomb signed integer, clause 9.1.1 (the "mapping of ue(v)
   * to se(v)" table: codeNum k maps to +ceil(k/2) for odd k, -k/2 for
   * even k). Used for mb_qp_delta, mvd, and other signed residuals.
   */
  int32_t se() {
    uint32_t k = ue();
    int32_t v = (int32_t)((k + 1) >> 1);
    return (k & 1) ? v : -v;
  }

  /**
   * True if the read position is currently on a byte boundary (bit 0 of
   * the current byte).
   */
  bool byteAligned() const { return (bitPos_ & 7) == 0; }

  /**
   * Advances the read position to the start of the next byte if not
   * already aligned. Used before byte-oriented syntax like I_PCM sample
   * data (clause 7.3.5, `while( !byte_aligned() )`).
   */
  void byteAlign() {
    bitPos_ = (bitPos_ + 7) & ~(size_t)7;
  }

  /*
   * clause 7.2 more_rbsp_data(): true if there is another syntax element
   * before the rbsp_trailing_bits() (stop bit + zero padding) at the end
   * of the buffer.
   * Callers (e.g. the residual block parser, the macroblock loop's
   * end-of-slice check) use this instead of a raw end-of-buffer test so
   * the trailing stop bit itself is never misparsed as data.
   */
  bool moreRbspData() {
    size_t curBit = bitPos_;
    if (curBit >= size_ * 8) return false;
    if (stopBitIndex_ < 0) stopBitIndex_ = (long)findStopBitIndex();
    if (stopBitIndex_ < 0) return false;
    return (long)curBit < stopBitIndex_;
  }

  /// Total number of bits consumed so far from the start of the buffer.
  size_t bitsConsumed() const { return bitPos_; }
  /// Index of the byte the next bit will be read from (0-based).
  size_t bytePos() const { return bitPos_ >> 3; }
  /// The underlying RBSP buffer pointer (not owned).
  const uint8_t* data() const { return data_; }
  /// Size in bytes of the underlying RBSP buffer.
  size_t size() const { return size_; }

  /**
   * Set when a read has run past the end of the buffer (truncated /
   * corrupt NAL). Callers should abandon the current slice/frame when
   * this is set, since all subsequently-read values are meaningless.
   */
  bool error() const { return error_; }

 private:
  /**
   * Index (bit offset from start, MSB-first numbering) of the
   * rbsp_stop_one_bit: the last '1' bit in the buffer. Returns -1 if the
   * buffer is all zero (malformed). Computed lazily and cached on first
   * moreRbspData() call, since it requires a backward scan from the end
   * of the buffer.
   */
  size_t findStopBitIndex() const {
    size_t last = size_;
    while (last > 0 && data_[last - 1] == 0) last--;
    if (last == 0) return (size_t)-1;
    uint8_t b = data_[last - 1];
    int lsbPos = 0;  // position of the lowest set bit, counted from LSB=0
    for (int i = 0; i < 8; i++) {
      if (b & (1u << i)) {
        lsbPos = i;
        break;
      }
    }
    return (last - 1) * 8 + (7 - lsbPos);
  }

  const uint8_t* data_;
  size_t size_;
  size_t bitPos_ = 0;  // next bit to read, from the start of the buffer
  bool error_ = false;
  long stopBitIndex_ = -1;  // cached, computed on first moreRbspData() call
};

}  // namespace tinyh264
