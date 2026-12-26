# TinyH264

[![Arduino Library](https://img.shields.io/badge/Arduino-Library-blue.svg)](https://www.arduino.cc/reference/en/libraries/)
[![CMake](https://img.shields.io/badge/CMake-Supported-blue.svg)](https://cmake.org/)
[![IDF Component](https://img.shields.io/badge/IDF-Component-blue.svg)](https://github.com/pschatzmann/TinyH264)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-green.svg)](https://www.gnu.org/licenses/gpl-3.0)

An H.264 (Baseline Profile) video decoder and encoder for microcontrollers such
as the ESP32 family, the Raspberry Pi Pico and STM32.

- Decoder output bit-identical to ffmpeg's; conversion to RGB, scaling and tiles
- Encoder with fixed quality or target bit rate, from YUV or RGB
- SIMD on the ESP32-S3 and ESP32-P4, hardware encoding on the ESP32-P4
- Pictures in internal RAM or PSRAM
- Header-only C++17 without dependencies

## Performance

Decoding typical video clips, on one core:

| Board | QCIF 176x144 | CIF 352x288 | VGA 640x480 |
|---|---|---|---|
| ESP32 (PSRAM) | 49 fps | 13 fps | 4.6 fps |
| ESP32-S3 (PSRAM) | 111 fps | 34 fps | 13 fps |
| ESP32-P4 (PSRAM) | 263 fps | 70 fps | 27 fps |
| RP2040 | 42 fps | too large | too large |
| RP2350 (PSRAM) | 50 fps | 14 fps | 4.8 fps |
| RP2350 (internal RAM) | 64 fps | 18 fps | too large |
| STM32H750 | 226 fps | 65 fps | too large |

See the [decoder comparison](docs/decoder-comparison.md) for the details.

Encoding is much slower: at QCIF the software reaches 5.6 fps on an ESP32-S3 and
47 fps on an STM32H750, the hardware of the ESP32-P4 1037 fps. See
[Encoding](docs/encoding.md#performance).

## Installation

For Arduino, download the repository as a zip file and use *Sketch -> Include
Library -> Add .ZIP Library*, or clone it into your libraries folder. It can also
be used with
[CMake and ESP-IDF](docs/testing.md#using-the-library-in-other-projects).

## Documentation

- [Examples](examples): start with [DecodeFromProgmem](examples/DecodeFromProgmem)
- [Decoding](docs/decoding.md): how to use the decoder
- [Encoding](docs/encoding.md): how to use the encoder
- [Memory budget](docs/memory-budget.md): what fits on which board
- [Preparing input with ffmpeg](docs/preparing-input-with-ffmpeg.md)
- [Logging and troubleshooting](docs/logging.md)
- [Scope](docs/scope.md): supported H.264 features
- [Decoder comparison](docs/decoder-comparison.md)
- [Optimizations](docs/optimizations.md)
- [Testing](docs/testing.md)

## License

[GPL v3](LICENSE). Many of the SIMD kernels are from
[ELV1](https://github.com/emresurucu/ELV1) (MIT license).
