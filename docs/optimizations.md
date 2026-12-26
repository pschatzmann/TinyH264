# Optimizations

What was done to make the decoder and the encoder fast, with measurements, and
what was tried or considered but not used. You don't need this to use the
library: the defaults are the fastest ones for each chip, except for the
encoder's [motion search](encoding.md#speed).

## Decoding

### Results

Compared with the version before (commit `f106c67`), with typical video clips of
different sizes:

| Chip | Speedup | CIF (352x288), before | CIF, now |
|---|---|---|---|
| ESP32-S3 | 6.9 to 8.8 | 247.8 ms | 29.8 ms |
| ESP32-P4 | 4.7 to 6.3 | 84.4 ms | 14.4 ms |
| RP2350 | 4.9 to 5.7 | 421.0 ms | 73.6 ms |
| RP2040 | 3.8 | 90.1 ms (QCIF) | 23.9 ms (QCIF) |
| ESP32 | 3.4 to 3.7 | 278.5 ms | 74.4 ms |
| STM32H750 | 2.9 to 3.5 | 54.0 ms | 15.3 ms |

See the [decoder comparison](decoder-comparison.md) for all numbers and how they
were measured. The decoded pictures are identical to ffmpeg's.

Several ideas and most of the SIMD kernels come from
[ELV1](https://github.com/emresurucu/ELV1), a video codec designed for the
ESP32-S3.

### On all chips

- **Motion compensation in blocks.** This was by far the largest cost. The
  position of a block is checked once, instead of limiting the coordinates of
  every sample. The pixels are only copied if the block really crosses the edge
  of the picture.
- **Reference pictures are swapped, not copied.** Copying took 1.9 ms per QCIF
  picture in PSRAM.
- **Tables for CAVLC decoding.** The decoder looks at 32 bits at once and uses
  small tables, instead of comparing bit by bit. The compiler creates the tables
  from the arrays of the H.264 specification.
- **Less deblocking work.** The filter strengths are calculated once for
  brightness and color. Edges inside of blocks with a single motion vector and no
  differences are skipped.
- **Shortcuts in the transform** for blocks that are empty or only have a DC
  value.
- **No `memcpy()` or `memset()` for a few bytes.** GCC turns small loops into such
  calls, and on the ESP32 these process single bytes. This took 7 to 8% of the
  time.

### On some chips

The table shows how much longer decoding takes without each of them:

| Optimization | ESP32-S3 | ESP32-P4 | RP2350 | RP2040 | ESP32 | STM32H750 |
|---|---|---|---|---|---|---|
| Fast motion compensation | 1.6-1.9x | 1.5-1.8x | 1.2x | 1.1x | 1.2x | 1.1x |
| Work memory, with PSRAM | 1.1-1.2x | 1.0-1.2x | 1.4x | - | 1.1-1.2x | - |
| Code in RAM | 2.0-2.4x | - | 2.0-2.2x | 1.6x | 1.2x | - |

- **Fast motion compensation** is SIMD on the ESP32-S3
  (`src/common/h264_pie.S`) and ESP32-P4 (`src/common/h264_pie_p4.S`, a
  translation of the former). ELV1's kernels are exact for positions between two
  pixels in one direction. Those in both directions and for color are new, as
  ELV1 rounds them differently than H.264. The other chips process 2 to 4 pixels
  at a time in 32-bit registers (`src/common/h264_motion_word.h`). The DSP
  instructions of the Cortex-M4, M7 and M33 save about 6% on the RP2350.
- **SIMD deblocking** (ESP32-S3, ESP32-P4; not in the table) processes 16 samples
  at a time. On the ESP32-S3 the filter takes about 40% less time.
- **[Work memory](decoding.md#work-memory)**
  (`src/decoder/h264_row_window.h`): blocks are decoded and filtered in internal
  RAM, and each finished line is written to the PSRAM once. The filter is one
  row of blocks behind, because the prediction needs unfiltered neighbors. On
  the RP2350 these writes also bypass the cache, which would read the lines
  before they are overwritten.
- **[Code in RAM](memory-budget.md#code-in-ram)**: code in flash and data in PSRAM
  share a bus, and on the RP2350 also a cache of 16 KB. The ESP32-S3 and RP2350
  have all important functions in RAM, the ESP32 and RP2040 only the innermost
  loops because they have less room. On the RP2040 the others would save another
  6%, but need 30 KB more. On the ESP32-P4 it isn't worth it: having the SIMD
  kernels in RAM saved 1.5% at most.

### What is left

On the ESP32-S3 no single part takes most of the time any more. About a quarter
is spent waiting for the PSRAM. Not done:

- **Deblocking and output on the second core.** This is about 30% of the time. It
  needs a task, synchronization and one more row in the work memory.
- **DMA for writing to the PSRAM**, which takes 12 to 14% of the time.

### Adding a motion compensation

Derive a class from `MotionCompensation` (`src/common/h264_motion.h`), e.g. for
another chip with SIMD instructions, and pass it as the second template argument
of `TinyH264Decoder` or `TinyH264Encoder`:

```cpp
TinyH264Decoder<StdAllocator<uint8_t>, MyMotionCompensation> decoder;
```

See [Decoding](decoding.md#selecting-the-motion-compensation) for the existing
classes. To check yours, add it to `test/native/test_motion_comp.cpp`, which
compares each class with the formulas of the H.264 specification. Code that only
runs on the chip can be checked with `examples/SimdUnitTests`.

## Encoding

### Motion search

The encoder compares each block of 16x16 pixels with different positions in the
previous picture. The default checks all 289 positions within 8 pixels, which
takes most of the time. Measured on the ESP32-S3
(`examples/EncodeSyntheticFrame`, QCIF):

| Range | Algorithm | Average | Slowest P picture |
|---|---|---|---|
| 8 | `Exhaustive` (default) | 486647 us (2.1 fps) | 584823 us |
| 4 | `Exhaustive` | 241217 us (4.1 fps) | 256509 us |
| 8 | `Fast` | 177094 us (5.6 fps) | 206981 us |
| 4 | `Fast` | 172003 us (5.8 fps) | 206974 us |

- **`Fast`** is a diamond search: it starts in the center, moves to the best of 8
  neighbors at a distance of 2 pixels while that improves the result, and finally
  checks the 4 direct neighbors. It can end at a position that is only the best
  one nearby, so the output may be larger. It is always correct.
- **The range** matters for `Exhaustive`, where the effort grows with its square.
  `Fast` usually stops after a few steps anyway.

### Other improvements

- **One check per position.** Whether a position is inside of the picture is
  checked once and not for each pixel. This made P pictures 2.5 times as fast on
  the ESP32 and RP2040 (from 1.82 s to 0.73 s).
- **No duplicate work.** To find out if a block can be skipped, its differences
  are calculated and transformed. The result used to be thrown away and
  calculated again if it couldn't. This was the case for most blocks, and now
  saves 39 to 48% of the motion compensations.
- **The optimizations of the decoder** help the encoder only a little, as it
  spends its time elsewhere: about 6% on the RP2350, 5% on the ESP32-P4, 3% on
  the ESP32 and RP2040, 2.5% on the STM32H750.

On the STM32H750, `Fast` and the removed duplicate work together reduced the
average from 88616 us to 21461 us (46.6 fps), which is 4.1 times as fast.

### Not used

- **ESP-DSP and CMSIS-DSP.** Neither has a function for the sum of absolute
  differences, which is what the motion search needs. The closest ones only use
  SIMD for 8-bit data on the ESP32-S3, or on a Cortex-M4 and above.
- **Own SIMD kernels for the motion search.** Not done yet. On the ESP32-S3 and
  ESP32-P4 this would be the next step, as for the decoder.
- **PPA of the ESP32-P4.** This unit scales, rotates and converts pictures in
  hardware. It could do the color conversion and `setScaleFactor()`, except for
  RGB666. It wouldn't make the codec itself faster, and is limited by the speed of
  the PSRAM. Not tried yet.
- **The other hardware of the ESP32-P4:** its [H.264
  encoder](encoding.md#hardware-encoder-esp32-p4) is used. There is no hardware
  decoder on any ESP32 chip. The camera interface (ISP) only processes raw sensor
  data, before anything this library does.
