# Memory budget

How much memory `TinyH264Decoder` and `TinyH264Encoder` need, and what fits on
which board.

## Reducing it

The defaults allow pictures of 320x240 with 3 reference pictures, which needs
about 500 KB. That is too much for most boards without PSRAM. To reduce it:

1. **`setMaxDimension(width, height)`** with the size you really need. Works for
   decoder and encoder.
2. **`setMaxRefFrames(1)`** for the decoder, if the stream uses only one
   reference picture (encode it with `-x264-params ref=1`; the streams of
   `TinyH264Encoder` always use one).
3. **PSRAM**, if the board has it, see
   [Pictures in PSRAM](decoding.md#pictures-in-psram). The same allocators work
   for `TinyH264Encoder`.

Call the first two before decoding or encoding starts. The compile-time defaults
are in `src/h264_config.h` and can be changed with a `#define` before the
`#include`.

## What is needed

| What | Size | Where |
|---|---|---|
| Decoder object | 34 KB | static |
| Encoder object | 33 KB | static |
| Picture buffer | 1.5 bytes per pixel | allocator |
| Block table | 0.52 bytes per pixel | allocator |
| Work memory, only with PSRAM | 16 KB for a width of 176, 32 KB for 352, 59 KB for 640 | internal RAM |
| RGB or YUV 4:2:2 input of the encoder | one more picture buffer | allocator |
| Hot code | see [below](#code-in-ram) | internal RAM |

- "Allocator" is the regular heap by default, or PSRAM.
- Most of the objects' size is a buffer for one NAL unit, `H264_MAX_NAL_SIZE`
  (32 KB). It can be smaller for small pictures, but it must hold the largest
  one of the stream.
- The decoder needs one picture buffer plus one per reference picture. The
  encoder always needs two.
- The block table is part of the [work memory](decoding.md#work-memory) if there
  is one.

Heap needed for picture buffers and block table:

| Maximum size | Decoder with 1 reference, or encoder | Decoder with 3 references |
|---|---|---|
| 176x144 (QCIF) | 87 KB | 161 KB |
| 256x192 | 169 KB | 313 KB |
| 320x240 (QVGA) | 264 KB | 489 KB |
| 352x288 (CIF) | 348 KB | 645 KB |
| 640x480 (VGA) | 1055 KB | 1955 KB |

The Y, U and V planes of a picture are allocated separately. The largest block
is therefore only 1 byte per pixel, which helps if WiFi or Bluetooth have
fragmented the heap.

### Code in RAM

On some chips, the functions that need the most time are placed in RAM, because
flash is too slow:

| Chip | RAM for code | Decoding time without it |
|---|---|---|
| ESP32-S3 | 47 KB | 2.0 to 2.4 times as long |
| RP2350 | 45 KB | 2.0 to 2.2 times as long |
| RP2040 | 17 KB | 1.6 times as long |
| ESP32 | 14 KB | 1.2 times as long |

`#define TINYH264_NO_IRAM` before the `#include` turns it off.

On the ESP32 this uses the separate instruction RAM, which can't hold pictures
anyway. A sketch with WiFi, classic Bluetooth, decoder and encoder has about 6 KB
of its 128 KB left. If the linker reports that `iram0_0_seg` overflowed, use
`TINYH264_NO_IRAM`.

## What fits on which board

For decoding with one reference picture:

| Board | Largest size | How do we know |
|---|---|---|
| ESP32 | 256x192 | runs (`examples/DecodeToDisplay`), leaves about 110 KB |
| ESP32-S3 without PSRAM | 256x192 | estimated |
| ESP32, ESP32-S3 or ESP32-P4 with PSRAM | at least 640x480 | runs, larger sizes not tested |
| RP2040 (Pico) | 240x160 | estimated; 176x144 runs and leaves about 111 KB |
| RP2350 (Pico 2) | 352x288 | runs |
| RP2350 with PSRAM | at least 640x480 | runs with 8 MB PSRAM, larger sizes not tested |
| STM32H750 | 352x288 | runs |

- **Leave some memory free.** 320x240 fits an ESP32 on paper, but failed in
  practice once a display library was added.
- With PSRAM, the speed is the limit and not the memory, see
  [Performance](../README.md#performance).
- **Decoder and encoder together** need the sum of both. An ESP32 can do this
  for 176x144 (`examples/EncodeDecodeRoundTrip`). An RP2040 can't, but 128x96
  works.
- **The STM32H750 has only 128 KB of flash.** Decoder or encoder fit, but not
  both: `examples/EncodeDecodeRoundTrip` is about 11 KB too large. The library
  always compiles itself with `-O3`, by a `#pragma` at the end of
  `src/h264_config.h`. With `-Os` instead, the example takes 67 KB and works.
  How much slower that is wasn't measured.

## When memory is allocated

Both classes allocate their buffers when they process the first picture, and keep
them. Nothing is allocated per picture.

Call `begin()` to allocate them earlier, e.g. in `setup()`. It returns `false` if
there isn't enough memory. `begin(true)` of the encoder includes the buffer for
RGB and YUV 4:2:2 input. `end()` releases everything and resets the object.

If there isn't enough memory, nothing crashes: the decoder reports
`kAllocationError`, and `encodeFrame()` returns 0. See
[Allocation failure handling](decoding.md#allocation-failure-handling).
