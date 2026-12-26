# Encoding

```cpp
#include <TinyH264Encoder.h>

using namespace tinyh264;

// width, height (multiples of 16) and optionally the keyframe interval
TinyH264Encoder<> encoder(176, 144, 25);
uint8_t bitstream[16384];

void setup() {
  encoder.setMaxDimension(176, 144);  // the size of the picture buffers
  encoder.setQp(26);                  // 0-51, lower is better quality
}

void encode(const uint8_t *y, const uint8_t *u, const uint8_t *v) {
  size_t size = encoder.encodeFrame(y, u, v, bitstream, sizeof(bitstream));
  if (size == 0) {
    // see "Errors"
  }
  // send or store bitstream[0..size)
}
```

Call `encodeFrame()` once per picture, in order. The result is one or more
complete NAL units in the Annex B format, which any H.264 decoder can read. The
encoder decides on its own between I pictures (complete) and P pictures
(differences to the previous one).

## Settings

| Method | Meaning | Default |
|---|---|---|
| `setSize(width, height)` | picture size, instead of the constructor | - |
| `setMaxDimension(width, height)` | size of the picture buffers, see [Memory budget](memory-budget.md) | 320x240 |
| `setKeyframeInterval(n)` | an I picture every `n` pictures; 0 is only when necessary | 0 |
| `setQp(qp)` | quality from 0 (best) to 51; -1 is [rate control](#rate-control) | -1 |
| `setTargetBitrate(bps, fps)` | bit rate for rate control | none |
| `setMotionSearchRange(pixels)` | see [Speed](#speed) | 8 |
| `setMotionSearchAlgorithm(algorithm)` | see [Speed](#speed) | `Exhaustive` |
| `setAllOptimizationsActive(on)` | see [Speed](#speed) | off |
| `setStride(strideY, strideC)` | bytes per row of the Y and of the U and V planes | no padding |
| `setPackedStride(stride)` | the same for RGB and YUV 4:2:2 input | no padding |
| `setUseHardware(on)` | see [Hardware encoder](#hardware-encoder-esp32-p4) | on |

You need at least a size, and either `setQp()` or `setTargetBitrate()`.

The first picture is always an I picture, and so is the first one after a change
of the size. Set a keyframe interval if receivers join later or data can get
lost: they can only start or recover at an I picture. There is no method to
request one at a specific time.

## RGB and YUV 4:2:2 input

If a camera or display buffer doesn't deliver YUV 4:2:0 planes, use one of these
instead of `encodeFrame()`:

```cpp
encoder.encodeFrameRgb888(rgb, bitstream, sizeof(bitstream));     // 3 bytes: R, G, B
encoder.encodeFrameRgb666(rgb666, bitstream, sizeof(bitstream));  // 3 bytes, upper 6 bits used
encoder.encodeFrameRgb565(rgb565, bitstream, sizeof(bitstream));  // uint16_t
encoder.encodeFrameYuv422(yuyv, bitstream, sizeof(bitstream));    // Y0 U Y1 V, e.g. OV2640, OV7670
```

They convert the picture first (BT.601, limited range), which needs a buffer of
the size of one picture. It is allocated on the first use. The conversion
typically costs less than 1 dB of quality.

## Rate control

With a fixed QP, the size of the pictures depends on their content. To get a
certain bit rate instead:

```cpp
encoder.setTargetBitrate(300000, 25.0);  // 300 kbit/s at 25 pictures per second
encoder.setQp(-1);                       // the default
```

After each picture the encoder increases the QP if the picture was too large, or
decreases it if it was too small, in limited steps. It doesn't look ahead, so it
needs some pictures to reach the target. `lastQp()` returns the QP of the last
picture.

## Speed

Most of the time is spent on searching where each block was in the previous
picture. There are two ways to make this faster:

```cpp
encoder.setMotionSearchAlgorithm(MotionSearchAlgorithm::Fast);
encoder.setMotionSearchRange(4);
```

- **`Fast`** checks 15 to 30 positions per block instead of all 289. It may miss
  the best one, which makes the output somewhat larger. On the ESP32-S3 it is
  2.8 times as fast. `setAllOptimizationsActive(true)` currently does the same,
  and will include similar options if some are added.
- **A smaller range** is about 2 times as fast with 4 instead of 8 pixels, but
  only with `Exhaustive`. Faster movements aren't found and need more data.

The stream is correct in all cases. See
[Optimizations](optimizations.md#encoding) for the measurements.

## Performance

Measured with `examples/EncodeSyntheticFrame`: QCIF,
one I picture followed by 3 P pictures, with rate control and the default
(exhaustive) motion search.

| Board | Average | Fastest picture | Slowest picture |
|---|---|---|---|
| ESP32 | 600503 us (1.7 fps) | 256325 us | 721200 us |
| ESP32-S3 | 486647 us (2.1 fps) | 205299 us | 584823 us |
| ESP32-S3, fast motion search | 177094 us (5.6 fps) | 151597 us | 206981 us |
| ESP32-P4, software | 136026 us (7.4 fps) | 27687 us | 174451 us |
| **ESP32-P4, hardware** (fixed QP 26) | **964 us (1037 fps)** | 949 us | 1001 us |
| RP2040* | 401440 us (2.5 fps) | 122553 us | 499529 us |
| RP2350* | 808982 us (1.2 fps) | 303344 us | 983456 us |
| STM32H750* | 88616 us (11.3 fps) | 15744 us | 114245 us |
| STM32H750*, fast motion search | 21461 us (46.6 fps) | 15528 us | 24322 us |

\* Built with the `-O3` option of the board menu. Why the RP2350 is slower than
the RP2040 here hasn't been investigated; it ran at 150 MHz instead of 200 MHz.

The table is from before the latest optimizations, which make the software
encoder another 2 to 6% faster. `setAllOptimizationsActive(true)` selects the
fast motion search.

For live video, use the hardware encoder of the ESP32-P4 or a fast Cortex-M7. The
slower chips are still good enough for time-lapse recordings, wildlife cameras,
or sending single pictures to an image analysis.

## Hardware encoder (ESP32-P4)

The ESP32-P4 has an H.264 encoder in hardware, which is about 140 times as fast
as the software: 1037 pictures per second for QCIF. `TinyH264Encoder` uses it
automatically if

- the sketch is compiled for a **chip revision before 3.0**. Later revisions
  work differently and aren't supported; they use the software.
- **a fixed QP is set** with `setQp()`. The hardware has no rate control, so with
  `setTargetBitrate()` alone the software is used.

`TinyH264Encoder<>::hardwareAvailable()` tells whether the program was compiled
with hardware support. `setUseHardware(false)` selects the software.

In hardware mode:

- `setKeyframeInterval()` sets the interval of the hardware.
- `setTargetBitrate()`, `setMotionSearchRange()`, `setMotionSearchAlgorithm()`
  and `setAllOptimizationsActive()` return `false`, because they only affect the
  software.
- If the hardware fails, the encoder logs a warning and uses the software from
  then on. The first failure can take about 1 second.

Tested on revision 1.3: all pictures of `examples/EncodeDecodeRoundTrip` were
decoded with a PSNR of 48.9 to 52.5 dB. `examples/EncodeSyntheticFrame` runs
hardware and software one after the other.

The driver is `src/encoder/h264_hw_encoder_p4.h`. If you prefer Espressif's own
one, see [codec-h264-ESP32P4](https://github.com/pschatzmann/codec-h264-ESP32P4)
(VGA at about 70 fps). The [investigation](esp32-p4-hardware-encoder-investigation.md)
describes a bug that took long to find.

## Memory and motion compensation

The template arguments are the same as those of the decoder: the allocator, e.g.
for [PSRAM](decoding.md#pictures-in-psram), and the
[motion compensation](decoding.md#selecting-the-motion-compensation).

```cpp
TinyH264Encoder<PSRAMAllocator<uint8_t>> encoder;
```

`begin()` allocates the memory in advance and `end()` releases it, see
[Memory budget](memory-budget.md#when-memory-is-allocated).

## Errors

`encodeFrame()` and its variants return 0 if

- the output buffer is too small,
- the size isn't set, isn't a multiple of 16, or exceeds `setMaxDimension()`,
- neither a QP nor a bit rate is set,
- there isn't enough memory.

The [log](logging.md) tells which one it was.

## How it encodes

The encoder is kept simple in order to be fast. It uses only a part of what the
Baseline Profile offers:

- **I pictures:** blocks of 16x16 or 4x4 pixels, whichever predicts better.
  Offering both makes the files 10 to 18% smaller than 16x16 alone.
- **P pictures:** blocks of 16x16 with a movement in full pixels from the
  previous picture, or skipped blocks. Blocks that don't match are coded like in
  an I picture. This matters most when the scene changes: one test picture
  needed 356 bytes at 48.1 dB instead of 8571 bytes at 34.0 dB.
- The decisions are based on the sum of absolute differences and not on a full
  optimization of size and quality.

Not implemented: smaller blocks and fractions of pixels for movements, and
several reference pictures. x264 therefore creates smaller files.

The output is compared with ffmpeg's decoder in `test/native`. A sequence of 10
pictures at QP 26 is identical to the encoder's own reconstruction; so are I
pictures from QP 18. At QP 0 and 10 a few pixels differ by 1.
