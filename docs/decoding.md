# Decoding

```cpp
#include <TinyH264Decoder.h>

using namespace tinyh264;

TinyH264Decoder<> decoder;   // <> = pictures in the regular heap

void onFrame(TinyH264Decoder<> &decoder, void *userData) {
  // use the picture here, see "Accessing pixel data"
}

void setup() {
  decoder.setMaxDimension(176, 144);  // the largest picture you expect
  decoder.setCallback(onFrame);
}

void feed(const uint8_t *annexBData, size_t size) {
  decoder.write(annexBData, size);   // calls onFrame() once per decoded picture
  if (decoder.hasError()) {
    // see "Errors"
  }
}
```

Everything is in the namespace `tinyh264`.

## Feeding data

`write()` takes one or more complete NAL units in the Annex B format, i.e. with
the start codes `00 00 01` or `00 00 00 01`, e.g. from an SD card, the network
or a camera module. It decodes them all before it returns. A NAL unit must not
be split over two calls, and can't be larger than `H264_MAX_NAL_SIZE` (32 KB by
default).

The decoder allocates its memory when it decodes the first picture. Call
`begin()` in `setup()` if you want to do this earlier and check for a failure
there; it returns `false` if there isn't enough. `end()` releases everything.
Afterwards the same object can be used for another stream.

## Picture size

`setMaxDimension(width, height)` sets the size of the picture buffers. Call it
before decoding starts. A stream with larger pictures is rejected as
`kUnsupported`. The default is `H264_MAX_WIDTH` x `H264_MAX_HEIGHT` (320x240),
which you can also change with a `#define` before the `#include`.

`width()` and `height()` are always multiples of 16, as H.264 codes blocks of
this size. If the video has another size, the picture contains a few additional
rows or columns at the bottom or right: a 320x180 video is decoded as 320x192.
The decoder reads the cropping information of the stream but doesn't apply it.

## Reference pictures

P pictures are predicted from earlier ones, which the decoder must keep. By
default it keeps up to `H264_MAX_REF_FRAMES` (3), like ffmpeg's default preset.
Each needs a full picture buffer (38 KB for QCIF). If your stream needs fewer,
save the memory:

```cpp
decoder.setMaxRefFrames(1);  // before the first write()
```

To find out how many a stream needs:

```sh
ffmpeg -i your.264 -c copy -bsf:v trace_headers -f null - 2>&1 | grep max_num_ref_frames
```

A stream that needs more than allowed is rejected as `kUnsupported`. For more
than 3, also `#define H264_MAX_REF_FRAMES` before the `#include`.

## Accessing pixel data

The following is available in the callback. A picture consists of three planes with 8 bits per sample: Y
(brightness) in full resolution, and U (Cb) and V (Cr) with the colors in half
the width and height. This is ffmpeg's `yuv420p`.

| Method | Result | Buffer size for the whole picture |
|---|---|---|
| `y()`, `u()`, `v()` | pointers to the planes, no copy | - |
| `getY(x, y)`, `getU(x, y)`, `getV(x, y)` | a single sample | - |
| `toRGB565(dst, capacity)` | 16-bit color | `width * height` values of type `uint16_t` |
| `toRGB666(dst, capacity)` | 3 bytes per pixel, 6 bits used in each | `width * height * 3` bytes |
| `toRGB888(dst, capacity)` | 3 bytes per pixel: R, G, B | `width * height * 3` bytes |
| `toYUV420(dst, capacity)` | the three planes in one array | `width * height * 3 / 2` bytes |

### Planes

This is the fastest way, as nothing is copied or converted. `strideY()` and
`strideUV()` are the number of bytes from one row to the next:

```cpp
uint8_t luma = decoder.y()[py * decoder.strideY() + px];
uint8_t cb   = decoder.u()[(py / 2) * decoder.strideUV() + (px / 2)];
```

`getY()`, `getU()` and `getV()` do the same for one sample; all three take the
position in the full picture. They don't check it.

The three planes are separate allocations, so they don't follow each other in
memory. Use `toYUV420()` to get them as one block (Y, then U, then V, without
padding), e.g. to write them to a file.

### RGB565

```cpp
static uint16_t rgb[176 * 144];
if (decoder.toRGB565(rgb, 176 * 144) == 0) {
  // the buffer is too small, nothing was written
}
```

The second argument is the size of the buffer in elements, not in bytes. The
result is the number of elements written. The other `to...()` methods work the
same way.

**Byte order:** by default the two bytes of each value are swapped, because SPI
displays such as the ILI9341 or ST7789 expect the high byte first. Call
`setByteSwap(false)` if your display library already swaps them, or if you
calculate with the values. Wrong colors are usually caused by this setting.

### RGB666 and RGB888

RGB888 has the byte order R, G, B like ffmpeg's `rgb24`. RGB666 is the same with
the lowest 2 bits of each byte cleared, as expected by displays with an 18-bit
interface, e.g. the ILI9488.

All RGB formats use the BT.601 conversion for limited range, which is what most
encoders expect. Compared with ffmpeg, RGB565 differs by at most 1 step per
color, RGB888 by at most 3 of 255.

### Converting in tiles

All `to...()` methods can also convert a part of the picture, so that you don't
need a buffer for all of it. The arguments are the position and size of the
part, then the buffer:

```cpp
static uint16_t tile[32 * 32];
decoder.toRGB565(64, 32, 32, 32, tile, 32 * 32);  // 32x32 pixels at (64, 32)
```

The position must be even, because two pixels share one color sample. This isn't
checked. `examples/DecodeToDisplay` draws a picture in horizontal bands this
way.

### Scaling the output

`setScaleFactor()` scales the output of all `to...()` methods, e.g. to decode a
small picture and fill a larger display:

```cpp
decoder.setScaleFactor(1.25f);     // 256x192 -> 320x240
static uint16_t rgb[320 * 240];
decoder.toRGB565(rgb, 320 * 240);
```

Use `widthScaled()` and `heightScaled()` for the size of the buffer. For tiles,
position and size refer to the scaled picture. `width()`, `height()` and the
planes don't change.

Scaling selects the nearest pixel and doesn't interpolate, so factors that
aren't integers look blocky. The scaled size is rounded to even numbers.

## Timing

`write()` decodes as fast as possible. To play a video at the right speed,
wait until the time of the picture:

```cpp
uint32_t startMs;

void onFrame(TinyH264Decoder<> &decoder, void *userData) {
  uint32_t t = decoder.presentationTimeMs();  // since the first picture
  if (t == 0) startMs = millis();
  while (millis() - startMs < t) delay(1);
  // show the picture
}
```

It is calculated from the number of the picture and the frame rate of the
stream, `fps()`. Many streams don't contain a frame rate, and `fps()` is 0
then. Set one with `setDefaultFps(25)`; otherwise the time is always 0.

## Errors

`write()` returns the status, which is also available as `lastStatus()`.
`hasError()` is true for the last three:

| Status | Meaning |
|---|---|
| `kFrameReady` | a picture was decoded (inside the callback, or from `decodeNext()`) |
| `kNeedMoreData` | everything was processed, continue with the next data |
| `kUnsupported` | the stream uses a feature this decoder doesn't have (see [Scope](scope.md)), or exceeds the picture size or number of reference pictures |
| `kError` | the data is damaged, incomplete, or a NAL unit is too large |
| `kAllocationError` | not enough memory |

`write()` stops at the first error. `decodeNext()` continues with the next NAL
unit of the same data, one per call and without calling the callback; it returns
`kFrameReady` for a picture. Pictures that depend on the damaged one will show
errors until the next I picture. The [log](logging.md) tells the exact reason.

### Allocation failure handling

Running out of memory doesn't crash. The allocators of this library return
`nullptr` instead of throwing `std::bad_alloc`, which would end the program on
the many microcontroller toolchains that disable exceptions. Each allocation is
checked, and a failure is reported as `kAllocationError` (or `false` from
`begin()`). If you write your own allocator, it must also return `nullptr`; see
`src/StdAllocator.h`.

## Pictures in PSRAM

The first template argument is the allocator for the picture buffers:

```cpp
TinyH264Decoder<PSRAMAllocator<uint8_t>> decoder;
```

| Allocator | Memory |
|---|---|
| `StdAllocator` | the regular heap (default) |
| `PSRAMAllocatorESP32` | PSRAM of an ESP32 chip |
| `PSRAMAllocatorRP2350` | PSRAM of an RP2350 board (arduino-pico core) |
| `PSRAMAllocator` | whichever of the last two fits the chip |

They are included automatically. PSRAM must be enabled in the board menu. Then
larger pictures are possible, e.g. `setMaxDimension(640, 480)`. See
`examples/DecodeFromProgmemPSRAM`.

### Work memory

PSRAM is slow. If the pictures are there, the decoder keeps the rows of blocks
it is working on in internal RAM and writes finished lines to the picture once.
This is the default on the ESP32, ESP32-S3, ESP32-P4 and RP2350:

| Maximum width | Internal RAM |
|---|---|
| 176 (QCIF) | 16 KB |
| 352 (CIF) | 32 KB |
| 640 (VGA) | 59 KB |

On the ESP32 chips decoding takes 11 to 18% less time this way (only 2% for QCIF
on the ESP32-P4), on the RP2350 26 to 31% less. If there isn't enough internal
RAM, the decoder works without it. The third template argument selects it:

| Class | Memory |
|---|---|
| `DefaultWorkMemory` | internal RAM on the chips above, otherwise none |
| `WorkMemoryHeap` | the regular heap, for other boards with external RAM |
| `WorkMemoryNone` | none, to save the RAM |

```cpp
TinyH264Decoder<PSRAMAllocator<uint8_t>, DefaultMotionCompensation,
                WorkMemoryNone> decoder;
```

For any other memory, derive a class from `WorkMemory`
(`src/common/h264_work_memory.h`).

## Selecting the motion compensation

The second template argument is the class that does the motion compensation, the
most expensive part of decoding. The default, `DefaultMotionCompensation`, is
the fastest one for the chip, so you normally don't need to change it:

| Class | Chips | Implementation |
|---|---|---|
| `MotionCompensationS3` | ESP32-S3 | SIMD |
| `MotionCompensationP4` | ESP32-P4 | SIMD |
| `MotionCompensationWord` | all other little endian chips | 2 to 4 pixels at a time in 32-bit registers, with DSP instructions on the Cortex-M4, M7 and M33 |
| `MotionCompensationCpp` | all | plain C++ |

```cpp
TinyH264Decoder<StdAllocator<uint8_t>, MotionCompensationCpp> decoder;
```

The decoded pictures are the same with all of them. See
[Optimizations](optimizations.md#adding-a-motion-compensation) for how to add
your own.
