# Preparing input with ffmpeg

The decoder supports a part of H.264 (see [Scope](scope.md)), so most videos have
to be converted first. This command works with any input ffmpeg can read:

```sh
ffmpeg -i input.mp4 -an \
  -vf scale=176:144 -pix_fmt yuv420p \
  -c:v libx264 -profile:v baseline \
  -x264-params ref=1 -g 25 \
  -f h264 output.264
```

| Option | Meaning |
|---|---|
| `-an` | no audio |
| `-vf scale=176:144` | the size of the pictures. It must not exceed the decoder's `setMaxDimension()` (320x240 by default). Use multiples of 16, otherwise the decoded picture has [additional rows or columns](decoding.md#picture-size) |
| `-pix_fmt yuv420p` | the only color format supported |
| `-profile:v baseline` | turns off everything the decoder doesn't support: B pictures, CABAC, the 8x8 transform and weighted prediction |
| `-x264-params ref=1` | one reference picture. This needs the least memory, together with `setMaxRefFrames(1)`; see below |
| `-g 25` | an I picture at least every 25 pictures. A smaller value makes the file larger, but a player recovers faster from lost data |
| `-f h264` | a raw stream (Annex B) instead of a container. The decoder can't read MP4 or MKV files |

## Reference pictures

The Baseline Profile doesn't limit their number to what the decoder supports.
Without `ref=1` it depends on the preset:

| `-preset` | Reference pictures | |
|---|---|---|
| `ultrafast` | 1 | |
| `fast` | 2 | |
| `medium` (default) | 3 | the decoder's default maximum |
| `slow` | 5 | needs a larger `H264_MAX_REF_FRAMES` |
| `slower` | 8 | " |
| `veryslow` | 16 | " |
| `placebo` | 16 | " |

More of them make the file a little smaller. See
[Reference pictures](decoding.md#reference-pictures) for how to check a file and
set the maximum.

## Quality and speed

`-crf 23` is the default quality; a higher number means a smaller file. Smaller
files are also faster to decode.

`-x264-params ref=1:deblock=0` turns off the deblocking filter. Decoding is
faster then, but the edges of the blocks become visible, mostly at low quality.
The decoder detects this automatically.

If a picture is larger than 32 KB, `#define H264_MAX_NAL_SIZE` with a larger
value before the `#include`, or let x264 split the pictures into smaller
units: `-x264-params ref=1:slice-max-size=30000`.

## Existing files

If a video is already in the Baseline Profile, it can be extracted without
converting it:

```sh
ffmpeg -i input.mp4 -an -c:v copy -bsf:v h264_mp4toannexb -f h264 output.264
```

To see the profile and size of a file:

```sh
ffprobe -v error -select_streams v -show_entries stream=profile,width,height input.mp4
```

It must be `Constrained Baseline` or `Baseline`.

## A test video

```sh
ffmpeg -f lavfi -i testsrc=size=176x144:rate=25:duration=2 \
  -pix_fmt yuv420p -c:v libx264 -profile:v baseline \
  -x264-params ref=1 -g 25 -f h264 test.264
```
