# dji-mp4-recover

Recover MP4 files from DJI drones that were corrupted by a sudden power loss
during recording.

## The problem

When a DJI drone runs out of battery (or is powered off) mid-flight, the
recording is cut short before the camera can write its MP4 index — the
**moov atom** — to the end of the file. Without it, the file is unplayable:

```
[mov,mp4,m4a,3gp,3g2,mj2 @ …] moov atom not found
```

The raw video data is completely intact. Only the index is missing.

## The solution

This script reconstructs the moov atom from scratch by:

1. Detecting DJI's proprietary mdat interleaving format (periodic `mijd`
   telemetry blocks mixed with H.264 video frames)
2. Scanning the raw data to locate every video frame boundary
3. Extracting H.264 codec parameters (SPS/PPS) from a healthy reference clip
4. Building a standards-compliant moov atom and writing a recovered MP4

The source file is **never modified**.

## Requirements

- Python 3.6 or later
- No third-party packages

## Usage

```sh
# Basic — requires a reference file from the same drone
python3 dji_mp4_recover.py CORRUPTED.MP4 -r HEALTHY.MP4

# Specify the output path
python3 dji_mp4_recover.py CORRUPTED.MP4 -r HEALTHY.MP4 -o RECOVERED.MP4

# Dry run: scan and report without writing anything
python3 dji_mp4_recover.py CORRUPTED.MP4 -r HEALTHY.MP4 --dry-run

# Verbose output
python3 dji_mp4_recover.py CORRUPTED.MP4 -r HEALTHY.MP4 -v
```

### What is a "reference file"?

DJI stores H.264 codec parameters (SPS/PPS) only in the moov atom, not inline
in the video data. So the script needs a healthy clip from the **same drone at
the same video settings** (resolution and frame rate must match) to copy those
parameters from. Any other clip from the same session works perfectly.

If you don't have one handy, check your SD card — as long as any other clip
from that session survived, you're set.

## Example output

```
Source:    DJI_0081.MP4
File size: 3.69 GB
Diagnosis: moov atom missing (mdat size=0 — classic DJI power-off signature).
           Recovery should be possible.

Scanning for video start…
Video data begins at file offset 79651 (77.8 KB into file)

Extracting codec parameters…
  Using reference file: DJI_0080.MP4
  Codec: avc1, 2720x1530, 59.94 fps

Scanning video frames…
  Total frames:    23,758
  Keyframes:       198
  Duration:        396.36s  (6m 36.4s)

Building moov atom…
  moov size: 279.8 KB

Writing DJI_0081_recovered.MP4…
Done.  3.69 GB written to:
  DJI_0081_recovered.MP4
```

## Tested cameras

| Camera | Resolution | FPS | Codec | Result |
|--------|-----------|-----|-------|--------|
| DJI Mini 4K | 2720×1530 | 59.94 | H.264 | ✅ Full recovery |

### Likely compatible (same interleaving format, untested)

- DJI Mini 2, Mini 3, Mini 3 Pro, Mini 4 Pro
- DJI Air 2, Air 2S, Air 3
- DJI Mavic 2, Mavic 3 series (H.264 modes)

If you test this on another model, please open an issue or PR to update this
table.

## Limitations

- **H.265 / HEVC is not yet supported.** Detection and a helpful error message
  are in place; recovery is planned. See the open issue tracker.
- **Audio** is not recovered. DJI drones record audio on a separate track;
  if the moov is missing, audio sample data is generally unrecoverable without
  significantly more complex analysis.
- The recovered file will not contain DJI's flight telemetry subtitle track.
  The raw telemetry data is preserved in the file, but re-indexing it requires
  additional work.

## How it works (technical)

DJI MP4 files use a specific mdat layout:

```
[ftyp atom]
[wide atom]
[mdat atom]  ← size field = 0 (extends to EOF) when recording is cut short
  [mijd block]     ← large DJI flight-info header (~79 KB)
  [meta block]     ← 250-byte periodic telemetry chunk
  [subtitle block] ← 256-byte subtitle chunk
  [video frames]   ← 59–60 H.264 AVCC frames
  [meta block]
  [subtitle block]
  [video frames]
  … repeats for the duration of the recording …
```

The script detects the video start by scanning for a run of at least 10
consecutive valid H.264 AVCC frames, then walks the entire mdat collecting
frame offsets and sizes. When the frame chain breaks (at a DJI metadata
block), it scans forward to find where video resumes and caches the skip
distance for subsequent blocks.

The reconstructed moov atom contains:
- **mvhd** — movie header with correct duration
- **trak/tkhd** — video track header with correct dimensions
- **stsd** — codec description copied from the reference file (includes
  the avcC box with SPS and PPS)
- **stts** — uniform frame timing (all frames = 1001 ticks @ 60 kHz)
- **stss** — keyframe index (IDR frames)
- **stsc** — one sample per chunk
- **stsz** — per-frame sample sizes
- **co64** — 64-bit chunk offsets pointing into the original mdat

## Contributing

Bug reports and pull requests are welcome. When filing an issue for an
unsupported camera model, please include:
- The camera model and firmware version
- Video settings (resolution, FPS, codec)
- The first 512 bytes of the file in hex (e.g. `xxd CORRUPTED.MP4 | head -32`)

## License

MIT
