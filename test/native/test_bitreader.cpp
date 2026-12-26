// Desktop-only unit test for BitReader. Build/run via test/native/run.sh.
#include <cassert>
#include <cstdio>
#include "../../src/decoder/h264_bitreader.h"

using tinyh264::BitReader;

static void test_u() {
  // 1011 0110 -> u(1)=1 u(3)=011=3 u(4)=0110=6
  uint8_t data[] = {0xB6};
  BitReader br(data, 1);
  assert(br.u(1) == 1);
  assert(br.u(3) == 3);
  assert(br.u(4) == 6);
  assert(!br.error());
}

static void test_ue() {
  /*
   * Exp-Golomb codes for 0,1,2,3,4 concatenated:
   * 0 -> 1
   * 1 -> 010
   * 2 -> 011
   * 3 -> 00100
   * 4 -> 00101
   * bitstream: 1 010 011 00100 00101  (17 bits) padded to 3 bytes with zeros
   * 1 010011 00100001 01000000
   */
  uint8_t data[] = {0b10100110, 0b01000010, 0b10000000};
  BitReader br(data, 3);
  assert(br.ue() == 0);
  assert(br.ue() == 1);
  assert(br.ue() == 2);
  assert(br.ue() == 3);
  assert(br.ue() == 4);
  assert(!br.error());
}

static void test_se() {
  // se(v) codeNum->value: 0->0,1->1,2->-1,3->2,4->-2
  uint8_t data[] = {0b10100110, 0b01000010, 0b10000000};
  BitReader br(data, 3);
  assert(br.se() == 0);
  assert(br.se() == 1);
  assert(br.se() == -1);
  assert(br.se() == 2);
  assert(br.se() == -2);
}

static void test_more_rbsp_data() {
  /*
   * RBSP: one byte 0xA0 = 1010 0000, then stop bit is bit index 1 (the last
   * '1'). After consuming 2 bits, more_rbsp_data() should be false.
   */
  uint8_t data[] = {0xA0};
  BitReader br(data, 1);
  assert(br.moreRbspData() == true);
  br.u(2);  // consume "10"
  assert(br.moreRbspData() == false);
}

static void test_error_on_overrun() {
  uint8_t data[] = {0xFF};
  BitReader br(data, 1);
  br.u(8);
  assert(!br.error());
  br.u(1);  // past end
  assert(br.error());
}

/// u()/ue()/skip() against a plain bit-by-bit reader, over random data.
static void test_against_bitwise_reader() {
  uint32_t rng = 1;
  auto next = [&]() { return (rng = rng * 1664525u + 1013904223u) >> 8; };
  for (int round = 0; round < 3000; round++) {
    uint8_t data[24];
    size_t size = 1 + next() % sizeof(data);
    // AND of several values: long runs of zeros, i.e. long ue(v) codes
    for (size_t i = 0; i < size; i++) {
      data[i] = (uint8_t)next();
      for (int k = round % 4; k > 0; k--) data[i] &= (uint8_t)next();
    }
    size_t pos = 0;
    auto bit = [&](size_t p) -> uint32_t {
      return p < size * 8 ? (data[p / 8] >> (7 - p % 8)) & 1u : 0u;
    };
    BitReader br(data, size);
    while (true) {
      uint32_t want = 0;
      size_t end;
      bool isUe = next() & 1;
      int n = (int)(next() % 33);
      if (isUe) {
        size_t zeros = 0;
        while (zeros < 32 && pos + zeros < size * 8 && !bit(pos + zeros)) zeros++;
        end = zeros < 32 ? pos + 2 * zeros + 1 : size * 8 + 1;
        if (end <= size * 8) {
          for (size_t i = 0; i <= zeros; i++) want = (want << 1) | bit(pos + zeros + i);
          want--;
        }
      } else {
        end = pos + (size_t)n;
        for (int i = 0; i < n; i++) want = (want << 1) | bit(pos + (size_t)i);
      }
      uint32_t got = isUe ? br.ue() : br.u(n);
      assert(got == want);
      assert(br.error() == (end > size * 8));
      if (br.error()) break;
      pos = end;
      assert(br.bitsConsumed() == pos);
      assert(br.byteAligned() == (pos % 8 == 0));
    }
  }
}

int main() {
  test_against_bitwise_reader();
  test_u();
  test_ue();
  test_se();
  test_more_rbsp_data();
  test_error_on_overrun();
  printf("test_bitreader: all tests passed\n");
  return 0;
}
