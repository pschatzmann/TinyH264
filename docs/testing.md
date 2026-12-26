# Testing

The decoder is tested with real streams from ffmpeg/x264: every pixel must be
the same as in ffmpeg's own output.

## Running the tests

From the root of the repository, on a desktop computer:

```sh
cmake -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

There are 36 tests in `test/native`. To run a single one without CMake, go to
that directory, as the tests read files from `assets`:

```sh
cd test/native
g++ -std=c++17 -O2 -I../../src test_decode_multiframe.cpp -o /tmp/t && /tmp/t
```

| Tests | Check |
|---|---|
| `test_decode_*` | decoded pictures against ffmpeg's: I and P pictures, with and without deblocking, several reference pictures, all partition sizes, high quality |
| `test_encode_*` | the encoder: decodes its output again; I and P pictures, rate control, color formats, settings |
| `test_motion_search_*` | range and algorithm of the motion search |
| `test_motion_comp` | the motion compensation classes against the formulas of the H.264 specification |
| `test_row_window` | decoding with and without the work memory gives the same pictures |
| `test_rgb*`, `test_yuv420`, `test_scale` | output formats, tiles and scaling |
| `test_bitreader`, `test_nal`, `test_sps_pps`, `test_slice_header`, `test_cavlc_tables` | the single layers of the format |
| `test_alloc_failure` | an allocator that fails on purpose: this must be reported and not crash |
| `test_public_api`, `test_lifecycle`, `test_max_dimension`, `test_logger_wiring` | the public classes |

## Tests on the chip

The SIMD code and the hardware encoder don't run on a desktop. These sketches
print the result to the serial monitor:

| Sketch | Checks |
|---|---|
| `examples/SimdUnitTests` | SIMD kernels of the ESP32-S3 and ESP32-P4 against the portable code. On other chips it checks their motion compensation |
| `examples/EncodeDecodeRoundTrip` | encoder and decoder together, by the PSNR of each picture |
| `examples/HwEncoderP4UnitTests` | the parts of the ESP32-P4 hardware encoder's driver |

## Test files

The streams in `test/native/assets` were created with the parameters in
[Preparing input with ffmpeg](preparing-input-with-ffmpeg.md), and the `.yuv`
files are ffmpeg's decoded output of them. Special ones:

| File | Purpose |
|---|---|
| `*_nodbf` | without deblocking filter (`-x264-params deblock=0`) |
| `multiref` | really uses several reference pictures (`-x264-params ref=3:me=umh:subme=8` and complex movement) |
| `subpart` | partitions smaller than 8x8, two slices per picture |
| `lowqp` | very high quality (QP 9) |

## Using the library in other projects

### CMake

```cmake
add_subdirectory(path/to/TinyH264)
target_link_libraries(your_target PRIVATE TinyH264::TinyH264)
```

The target adds the include path and requires C++17. The tests aren't built this
way; `-DTINYH264_BUILD_TESTS=ON` or `OFF` changes that.

### ESP-IDF

Copy or link the repository into the `components` directory of your project, or
add its path to the project's `CMakeLists.txt`:

```cmake
set(EXTRA_COMPONENT_DIRS "path/to/TinyH264")
```

Then add `REQUIRES TinyH264` to the component that uses it, and
`#include <TinyH264Decoder.h>` as usual. This was tested with ESP-IDF 6.2 on the
ESP32, before the SIMD code was added.
