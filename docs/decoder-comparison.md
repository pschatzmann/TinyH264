# Decoder comparison

How fast TinyH264 decodes compared with two other software decoders for
microcontrollers, measured on the ESP32-S3. TinyH264 alone was also measured on
the [ESP32](#esp32), [ESP32-P4](#esp32-p4), [RP2350](#rp2350),
[RP2040](#rp2040) and [STM32H750](#stm32h750).

| Library | Decodes | Implementation |
|---|---|---|
| TinyH264, original | H.264 Baseline | portable C++ (commit `f106c67`, before the optimizations) |
| TinyH264, optimized | H.264 Baseline | C++ and SIMD (ESP32-S3, ESP32-P4), see [Optimizations](optimizations.md#decoding) |
| [codec-h264-ESP32S3](https://github.com/pschatzmann/codec-h264-ESP32S3) | H.264 Baseline | Arduino version of Espressif's `esp_h264`; precompiled, without SIMD instructions in the decoder |
| [ELV1](https://github.com/emresurucu/ELV1) | **its own format, not H.264** | C++ and ESP32-S3 SIMD |

ELV1 can't play H.264: videos have to be converted with its PC encoder first.
It is included because TinyH264's SIMD kernels are mostly taken from it, and
because it shows what the chip can do when the format is designed for it.

## ESP32-S3

Average decoding time per picture, on one core:

| Library | QCIF 176x144 | CIF 352x288 | CIF, high quality | VGA 640x480 |
|---|---|---|---|---|
| TinyH264, original | 66.0 ms (15.2 fps) | 247.8 ms (4.0 fps) | 318.3 ms (3.1 fps) | 686.1 ms (1.5 fps) |
| codec-h264-ESP32S3 | 35.5 ms (28.2 fps) | 121.1 ms (8.3 fps) | 168.1 ms (6.0 fps) | 285.1 ms (3.5 fps) |
| **TinyH264, optimized** | **9.0 ms (111.0 fps)** | **29.8 ms (33.5 fps)** | **46.0 ms (21.7 fps)** | **77.7 ms (12.9 fps)** |
| ELV1 (other format) | 6.1 ms (163.7 fps) | 19.2 ms (52.2 fps) | 29.0 ms (34.5 fps) | 46.4 ms (21.5 fps) |

- The optimized TinyH264 is 6.9 to 8.8 times as fast as the original.
- It is 3.7 to 4.1 times as fast as codec-h264-ESP32S3 on the same streams.
- ELV1 is another 1.5 to 1.7 times as fast, at the same picture quality and
  with 36 to 47% fewer bits.

The slowest picture matters for smooth playback. It is usually the I picture
at the start:

| Library | QCIF | CIF | CIF, high quality | VGA |
|---|---|---|---|---|
| TinyH264, original | 88 ms | 326 ms | 416 ms | 859 ms |
| codec-h264-ESP32S3 | 44 ms | 151 ms | 208 ms | 359 ms |
| TinyH264, optimized | 20 ms | 66 ms | 86 ms | 132 ms |
| ELV1 | 18 ms | 53 ms | 83 ms | 108 ms |

### Variants

| Variant | QCIF | CIF | CIF, high quality | VGA |
|---|---|---|---|---|
| TinyH264 with `MotionCompensationCpp` (SIMD only for deblocking) | 15.6 ms | 56.7 ms | 74.4 ms | 149.7 ms |
| TinyH264 with `WorkMemoryNone` | 10.2 ms | 35.3 ms | 51.7 ms | 94.2 ms |
| TinyH264 with `-DTINYH264_NO_IRAM` | 21.7 ms | 62.1 ms | 96.2 ms | 152.5 ms |
| codec-h264-ESP32S3, `h264bsd` functions called directly | 33.5 ms | 113.4 ms | 160.2 ms | 262.0 ms |
| the same, with its second task on the other core | 35.6 ms | 118.5 ms | 167.2 ms | 258.5 ms |
| ELV1, deblocking and output on the other core | 5.4 ms | 16.2 ms | 25.2 ms | 36.8 ms |

All variants of TinyH264 are faster than codec-h264-ESP32S3. The
`H264Decoder` class of the latter, used in the tables above, copies every
picture once more, which costs 5 to 9%. TinyH264 only uses one core.

### Memory

Approximate, for the CIF stream. "Internal RAM" includes code that is placed
there and static data:

| Library | Internal RAM | PSRAM |
|---|---|---|
| TinyH264, original | 33 KB | 347 KB |
| TinyH264, optimized | 112 KB | 307 KB |
| the same, with `WorkMemoryNone` | 80 KB | 347 KB |
| codec-h264-ESP32S3 | 33 KB | 1187 KB (315 KB without the class) |
| ELV1, one core | 104 KB | 1826 KB |
| ELV1, two cores | 135 KB | 1826 KB |

- 47 KB of TinyH264's internal RAM are code; `-DTINYH264_NO_IRAM` moves it
  back to flash, which halves the speed. Another 32 KB are the
  [work memory](decoding.md#work-memory) (16 KB for QCIF, 59 KB for VGA).
- codec-h264-ESP32S3 allocates input and output buffers for VGA by default;
  they can be made smaller in its configuration.
- ELV1 always needs 12 pictures. For VGA that is 5.5 MB, compared with 1.0 MB
  for TinyH264. Its internal RAM depends on the maximum width, here 640.

### Which one to use

- **TinyH264** for H.264 from cameras, files or streams.
- **ELV1** if you control the content and can convert it beforehand, need more
  than about CIF at 30 fps, and have the PSRAM. It can't be used for live
  sources, as its encoder runs on a PC.
- **codec-h264-ESP32S3** has no speed advantage for decoding. Its encoder was
  not part of this comparison.

### How it was measured

- **Board:** ESP32-S3 at 240 MHz with 8 MB octal PSRAM at 80 MHz. Arduino core
  4.0.0 with its default settings (32 KB data cache, 16 KB instruction cache).
- **Versions:** codec-h264-ESP32S3 `fbcf51c`, ELV1 `1db3e9e`.
- **Time:** from the start of decoding to the finished YUV picture, averaged
  over all pictures including the I picture. No display output or color
  conversion. Stream and pictures are in PSRAM.
- **Correctness:** the output of every run was compared with a desktop decoder
  (ffmpeg for H.264, ELV1's own for ELV1) by a hash over all pictures. All
  matched, except the original TinyH264 on the high-quality stream: it had
  small errors below QP 12, which are fixed in the optimized version.

ELV1 can't decode the same files, so the same source was encoded for both
formats with matching PSNR:

| Stream | Source | Pictures | PSNR H.264 / ELV1 | Bit rate H.264 / ELV1 |
|---|---|---|---|---|
| QCIF | foreman | 60 | 39.8 / 39.8 dB | 227 / 134 kbit/s |
| CIF | foreman | 60 | 38.8 / 38.9 dB | 590 / 313 kbit/s |
| CIF, high quality | foreman | 60 | 42.4 / 42.4 dB | 1536 / 830 kbit/s |
| VGA | crew, scaled from 704x576 | 40 | 36.4 / 36.3 dB | 903 / 576 kbit/s |

The clips are from the [Xiph.org collection](https://media.xiph.org/video/derf/),
at 30 fps. The encoder settings were:

```
ffmpeg -i in.y4m -c:v libx264 -profile:v baseline -preset medium -refs 1 -g 250 -crf <19.57|21.62|16.15|27.91> out.264
elvenc in.y4m -q <22|24|17|24> -o out.elv
```

Keep in mind when reading the numbers:

- Speed depends on the content and the bit rate. Other clips will give other
  numbers, and the README's benchmark uses a much simpler one.
- ELV1 was built the way its player does it: `-O3`, with the decoder's code and
  tables in internal RAM. The player also uses DMA and larger caches, which
  this test didn't, so it is faster there.
- ELV1's encoder chooses what is cheap to decode on this chip. x264 doesn't,
  so part of the difference comes from the encoder and not from the decoder.

## ESP32

ESP32 revision 1.0 at 240 MHz with PSRAM, same streams and method. Only
TinyH264 was measured: codec-h264-ESP32S3 doesn't support this chip.

| Library | QCIF | CIF | CIF, high quality | VGA |
|---|---|---|---|---|
| TinyH264, original | 71.0 ms (14.1 fps) | 278.5 ms (3.6 fps) | 336.9 ms (3.0 fps) | 801.0 ms (1.2 fps) |
| **TinyH264, optimized** | **20.5 ms (48.7 fps)** | **74.4 ms (13.4 fps)** | **100.4 ms (10.0 fps)** | **218.0 ms (4.6 fps)** |
| with `MotionCompensationCpp` | 24.9 ms | 91.6 ms | 118.2 ms | 263.8 ms |
| with `WorkMemoryNone` | 23.3 ms | 87.6 ms | 115.6 ms | 258.9 ms |

The chip has no SIMD instructions, which is the main reason why it stays behind
the ESP32-S3.

## ESP32-P4

ESP32-P4 revision 3.2 at 400 MHz with PSRAM, same streams and method, on one
core. Only TinyH264 was measured.

| Library | QCIF | CIF | CIF, high quality | VGA |
|---|---|---|---|---|
| TinyH264, original | 20.0 ms (50.0 fps) | 84.4 ms (11.8 fps) | 104.6 ms (9.6 fps) | 235.8 ms (4.2 fps) |
| **TinyH264, optimized** | **3.8 ms (263.4 fps)** | **14.4 ms (69.5 fps)** | **22.0 ms (45.4 fps)** | **37.2 ms (26.9 fps)** |
| with `MotionCompensationCpp` | 6.4 ms | 25.3 ms | 33.4 ms | 66.4 ms |
| with `WorkMemoryNone` | 3.9 ms | 17.5 ms | 24.9 ms | 45.0 ms |

The optimized version is 4.7 to 6.3 times as fast as the original. The slowest
picture takes 9, 30, 38 and 53 ms.

## RP2350

RP2350B (Cortex-M33) at 150 MHz with 8 MB PSRAM at 75 MHz (RP2350B-Mini-A
board), same streams and method, on one core. Only TinyH264 was measured.

| Library | QCIF | CIF | CIF, high quality | VGA |
|---|---|---|---|---|
| TinyH264, original | 110.2 ms (9.1 fps) | 421.0 ms (2.4 fps) | 521.5 ms (1.9 fps) | 1145.2 ms (0.9 fps) |
| **TinyH264, optimized** | **20.1 ms (49.8 fps)** | **73.6 ms (13.6 fps)** | **97.2 ms (10.3 fps)** | **209.9 ms (4.8 fps)** |
| with `MotionCompensationCpp` | 24.3 ms | 90.0 ms | 114.3 ms | 253.8 ms |
| with `WorkMemoryNone` | 27.5 ms | 104.1 ms | 131.2 ms | 303.1 ms |
| with `-DTINYH264_NO_IRAM` | 44.2 ms | 147.2 ms | 205.5 ms | not measured |

The chip has enough internal RAM for CIF pictures, which is faster than PSRAM:

| Library, pictures in internal RAM | QCIF | CIF | CIF, high quality |
|---|---|---|---|
| TinyH264, original | 82.7 ms (12.1 fps) | 301.8 ms (3.3 fps) | 388.6 ms (2.6 fps) |
| **TinyH264, optimized** | **15.5 ms (64.4 fps)** | **55.3 ms (18.1 fps)** | **78.7 ms (12.7 fps)** |

## RP2040

Raspberry Pi Pico at 200 MHz (the default of the arduino-pico core), pictures
in internal RAM. Larger pictures than QCIF of these streams don't fit into its
264 KB.

| Library | QCIF |
|---|---|
| TinyH264, original | 90.1 ms (11.1 fps) |
| **TinyH264, optimized** | **24.1 ms (41.5 fps)** |
| with `MotionCompensationCpp` | 26.8 ms |
| with `-DTINYH264_NO_IRAM` | 38.2 ms |

## STM32H750

STM32H750 (Cortex-M7) at 480 MHz, pictures in internal RAM, STM32duino core
with its default settings. VGA doesn't fit into the internal RAM.

| Library | QCIF | CIF | CIF, high quality* |
|---|---|---|---|
| TinyH264, original | 13.8 ms (72.6 fps) | 54.0 ms (18.5 fps) | 69.9 ms (14.3 fps) |
| **TinyH264, optimized** | **4.4 ms (225.9 fps)** | **15.3 ms (65.4 fps)** | **23.7 ms (42.2 fps)** |
| with `MotionCompensationCpp` | 5.0 ms | 17.5 ms | 25.7 ms |

\* Only the first 43 of the 60 pictures, because the stream had to be loaded
into the RAM of the chip. Don't compare this column with the other chips.

The optimized code is larger: `examples/EncodeDecodeRoundTrip`, which contains
encoder and decoder, no longer fits into the 128 KB flash of this chip.
Each of them alone does.

## Simple clip

`examples/DecodeFromProgmem` contains a benchmark with a very simple QCIF clip
(3 gray pictures, decoded 30 times). Real videos take longer.

| Board | Average | Fastest picture | Slowest picture | Average before the optimizations |
|---|---|---|---|---|
| ESP32 | 5671 us (176 fps) | 4448 us | 13738 us | 20494 us |
| ESP32-S3 | 3407 us (294 fps) | 2276 us | 6472 us | 12182 us |
| ESP32-P4 | 860 us (1163 fps) | 498 us | 2332 us | 4720 us |
| RP2040 | 4015 us (249 fps) | 2435 us | 7193 us | 14552 us |
| RP2350 | 2552 us (392 fps) | 1605 us | 4418 us | 13224 us |
| STM32H750 | 626 us (1597 fps) | 450 us | 988 us | 2436 us |

## Other chips

Not measured with these streams. The optimized version was only compiled for the
STM32F407, STM32F723 and ESP32-C3. The original needed 13926 us per
picture of `examples/DecodeFromProgmem` on an STM32F723, and 280 us on a desktop
computer (Intel i7-4650U).
