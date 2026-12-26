# Scope

The library implements the part of the H.264 Baseline Profile that cameras and
common encoders use. Streams with other features are detected and rejected
(`kUnsupported`), not decoded incorrectly.

## Decoder

The output is identical to ffmpeg's, for brightness and color.

| Feature | Supported |
|---|---|
| Entropy coding | CAVLC. Not CABAC |
| Picture types | I and P. Not B, SP or SI |
| Blocks in I pictures | I_4x4, I_16x16, I_PCM. Not I_8x8 |
| Blocks in P pictures | all: 16x16, 16x8, 8x16 and 8x8 with 8x4, 4x8 and 4x4, skipped, and all types of I pictures |
| Motion vectors | quarter pixels, also beyond the edges of the picture |
| Reference pictures | up to `H264_MAX_REF_FRAMES` (3 by default, can be changed) with the default order and "sliding window" |
| Deblocking filter | complete |
| Color format | 4:2:0 with 8 bits |
| Slices | several per picture |

Not supported, by design:

- everything that needs the High Profile, such as the 8x8 transform and scaling
  lists
- weighted prediction
- explicit changes of the order of reference pictures, and explicit marking (MMCO).
  Common Baseline encoders don't need them
- flexible macroblock ordering and arbitrary slice order (FMO, ASO)
- interlaced video

Cropping is read but not applied, see [Picture size](decoding.md#picture-size).

## Encoder

`TinyH264Encoder` creates I pictures with blocks of 16x16 and 4x4, and P pictures
with blocks of 16x16, one reference picture and motion vectors in full pixels.
See [How it encodes](encoding.md#how-it-encodes).

On the ESP32-P4 it can use the
[hardware encoder](encoding.md#hardware-encoder-esp32-p4) instead, which only
supports a fixed QP.

## Containers

Only raw streams (Annex B) are read and written. For MP4 or AVI files, use the
`MuxerMP4`/`DemuxerMP4` or `MuxerAVI`/`DemuxerAVI` classes of
[AudioTools](https://github.com/pschatzmann/arduino-audio-tools). Prefer MP4:
H.264 in AVI files plays in VLC, ffplay and mpv, but not in a browser.
