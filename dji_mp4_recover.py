#!/usr/bin/env python3
"""
dji_mp4_recover.py — Recover corrupted DJI MP4 files

When a DJI drone loses power during recording, the MP4 file is left without
a moov atom — the index that tells players how to decode and seek the video.
The raw H.264/H.265 data is intact but unplayable.

This script reconstructs the moov atom by:
  1. Detecting DJI's proprietary mdat interleaving format
  2. Scanning the raw data for valid video frame boundaries
  3. Extracting codec parameters (SPS/PPS) from an optional reference file
     or from inline NAL units in the stream
  4. Building a standards-compliant moov atom and writing a recovered MP4

Tested cameras:
  - DJI Mini 4K (H.264 4K@59.94fps)

Likely compatible (same interleaving format, untested):
  - DJI Mini 2, Mini 3, Mini 3 Pro, Mini 4 Pro
  - DJI Air 2, Air 2S, Air 3
  - DJI Mavic 2, Mavic 3 series (H.264 modes)

Requirements: Python 3.6+, no third-party packages.

Usage:
  python3 dji_mp4_recover.py corrupted.MP4
  python3 dji_mp4_recover.py corrupted.MP4 -r reference.MP4
  python3 dji_mp4_recover.py corrupted.MP4 -r reference.MP4 -o recovered.MP4
  python3 dji_mp4_recover.py corrupted.MP4 --dry-run
"""

import argparse
import mmap
import os
import struct
import sys
from typing import List, NamedTuple, Optional, Tuple

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

# Valid H.264 NAL unit types for video content
# 1=non-IDR, 5=IDR, 6=SEI, 7=SPS, 8=PPS, 9=AUD, 19/20=aux/ext IDR
H264_VIDEO_NAL_TYPES = frozenset({1, 2, 5, 6, 9, 19, 20})
H264_SPS_TYPE = 7
H264_PPS_TYPE = 8
H264_IDR_TYPE = 5

# Minimum consecutive frames required to declare "video found here"
MIN_CHAIN_LENGTH = 10
# Maximum bytes to skip when looking for video start (covers DJI's large header)
MAX_HEADER_SCAN = 512 * 1024   # 512 KB
# Maximum bytes to scan for metadata skip between segments
MAX_META_SKIP = 4096
# Copy buffer for writing output
COPY_CHUNK_SIZE = 8 * 1024 * 1024   # 8 MB

# DJI H.264 timing constants (60000 timescale, 59.94fps = 60000/1001)
DEFAULT_TIMESCALE = 60000
DEFAULT_FRAME_DURATION = 1001   # → 59.94 fps

# ---------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------

class FrameInfo(NamedTuple):
    offset: int       # absolute byte offset in the source file
    size: int         # total sample size (4-byte AVCC length field + NAL data)
    is_keyframe: bool


class VideoInfo(NamedTuple):
    codec_tag: str      # 'avc1'
    width: int
    height: int
    timescale: int
    frame_duration: int
    stsd_body: bytes    # raw body of the stsd atom (from reference or synthesised)


# ---------------------------------------------------------------------------
# Atom building helpers
# ---------------------------------------------------------------------------

def _pack_atom(name: str, body: bytes) -> bytes:
    return struct.pack('>I4s', 8 + len(body), name.encode()) + body


def _pack_fullbox(name: str, version: int, flags: int, body: bytes) -> bytes:
    return _pack_atom(name, struct.pack('>I', (version << 24) | (flags & 0xFFFFFF)) + body)


def _identity_matrix() -> bytes:
    return struct.pack('>9i',
        0x00010000, 0, 0,
        0, 0x00010000, 0,
        0, 0, 0x40000000)


# ---------------------------------------------------------------------------
# MP4 atom parsing helpers
# ---------------------------------------------------------------------------

def _walk_atoms(data: bytes):
    """Yield (name, body) for each top-level atom in data."""
    pos = 0
    while pos + 8 <= len(data):
        size = struct.unpack_from('>I', data, pos)[0]
        name = data[pos + 4:pos + 8].decode('latin1', errors='replace')
        if size == 0:
            break
        hdr = 8
        if size == 1:   # 64-bit extended size
            if pos + 16 > len(data):
                break
            size = struct.unpack_from('>Q', data, pos + 8)[0]
            hdr = 16
        if size < hdr or pos + size > len(data):
            break
        yield name, data[pos + hdr:pos + size]
        pos += size


def _find_atom(data: bytes, path: str) -> Optional[bytes]:
    """Drill down a slash-separated atom path and return the body, or None."""
    cur = data
    for part in path.split('/'):
        found = False
        for name, body in _walk_atoms(cur):
            if name == part:
                cur = body
                found = True
                break
        if not found:
            return None
    return cur


# ---------------------------------------------------------------------------
# Corruption check
# ---------------------------------------------------------------------------

def check_needs_recovery(path: str) -> Optional[str]:
    """
    Return None if the file looks healthy (has a moov atom).
    Return a human-readable error string if recovery is needed.
    """
    with open(path, 'rb') as f:
        data = f.read(256 * 1024)  # read first 256 KB

    has_ftyp = False
    has_mdat = False
    has_moov = False
    mdat_size_zero = False

    # Walk atoms manually so we handle mdat with size=0 (extends-to-EOF),
    # which _walk_atoms would stop on before yielding it.
    pos = 0
    while pos + 8 <= len(data):
        raw_size = struct.unpack_from('>I', data, pos)[0]
        name = data[pos + 4:pos + 8].decode('latin1', errors='replace')
        if name == 'ftyp':
            has_ftyp = True
        elif name == 'mdat':
            has_mdat = True
            if raw_size == 0:
                mdat_size_zero = True
        elif name == 'moov':
            has_moov = True
        if raw_size == 0 or raw_size < 8:
            break
        pos += raw_size

    if has_moov:
        return None   # file is healthy

    if not has_ftyp:
        return "not a valid MP4 file (no ftyp atom)"

    if not has_mdat:
        return "no mdat atom found — file may be severely corrupted"

    if mdat_size_zero:
        return ("moov atom missing (mdat size=0 — classic DJI power-off signature). "
                "Recovery should be possible.")

    return "moov atom missing — recovery may be possible"


# ---------------------------------------------------------------------------
# Frame chain validation
# ---------------------------------------------------------------------------

def _count_chain(mm: mmap.mmap, offset: int, max_frames: int = 30) -> int:
    """Return the number of consecutive valid AVCC H.264 frames starting at offset."""
    filesize = len(mm)
    count = 0
    pos = offset
    for _ in range(max_frames):
        if pos + 5 > filesize:
            break
        sz = struct.unpack_from('>I', mm, pos)[0]
        nt = mm[pos + 4] & 0x1F
        if not (1000 <= sz <= 5_000_000) or nt not in H264_VIDEO_NAL_TYPES:
            break
        count += 1
        pos += 4 + sz
    return count


# ---------------------------------------------------------------------------
# Find where the video data begins in the mdat
# ---------------------------------------------------------------------------

def find_video_start(mm: mmap.mmap, mdat_data_offset: int,
                     verbose: bool = False) -> Optional[int]:
    """
    Scan forward from mdat_data_offset to find the first position that starts
    a long run of consecutive valid H.264 AVCC frames.

    Returns the absolute file offset, or None if not found.
    """
    filesize = len(mm)
    scan_end = min(mdat_data_offset + MAX_HEADER_SCAN, filesize)

    best_offset = None
    best_chain = 0

    # Pass 1: coarse 4-byte-aligned scan
    pos = mdat_data_offset
    while pos < scan_end:
        chain = _count_chain(mm, pos, max_frames=MIN_CHAIN_LENGTH + 5)
        if chain > best_chain:
            best_chain = chain
            best_offset = pos
            if chain >= MIN_CHAIN_LENGTH:
                break
        pos += 4

    if best_offset is None or best_chain < MIN_CHAIN_LENGTH:
        # Pass 2: byte-by-byte scan if coarse pass failed
        for pos in range(mdat_data_offset, scan_end):
            chain = _count_chain(mm, pos, max_frames=MIN_CHAIN_LENGTH + 5)
            if chain > best_chain:
                best_chain = chain
                best_offset = pos
                if chain >= MIN_CHAIN_LENGTH:
                    break

    if best_chain < MIN_CHAIN_LENGTH:
        return None

    if verbose:
        print(f"  Video start detected at file offset {best_offset} "
              f"(+{best_offset - mdat_data_offset} bytes into mdat data, "
              f"chain={best_chain})")
    return best_offset


# ---------------------------------------------------------------------------
# Scan for inline SPS / PPS NAL units (no reference file needed)
# ---------------------------------------------------------------------------

def find_inline_sps_pps(
        mm: mmap.mmap, video_start: int
) -> Tuple[Optional[bytes], Optional[bytes]]:
    """
    Scan the first several MB after video_start for H.264 SPS (type 7) and
    PPS (type 8) NAL units embedded as standalone AVCC units.

    Returns (sps_nal_data, pps_nal_data) without the 4-byte length prefix,
    or (None, None) if not found.
    """
    filesize = len(mm)
    scan_limit = min(video_start + 8 * 1024 * 1024, filesize)
    sps_data = None
    pps_data = None

    pos = video_start
    while pos + 5 < scan_limit:
        sz = struct.unpack_from('>I', mm, pos)[0]
        if 4 <= sz <= 1_000_000:
            nt = mm[pos + 4] & 0x1F
            if nt == H264_SPS_TYPE and sps_data is None:
                sps_data = bytes(mm[pos + 4:pos + 4 + sz])
            elif nt == H264_PPS_TYPE and pps_data is None:
                pps_data = bytes(mm[pos + 4:pos + 4 + sz])
            if sps_data and pps_data:
                break
            if sz > 0:
                pos += 4 + sz
                continue
        pos += 4

    return sps_data, pps_data


def build_avcc_from_sps_pps(sps_nal: bytes, pps_nal: bytes) -> bytes:
    """
    Construct an avcC configuration record from raw SPS and PPS NAL data
    (without length prefix).
    """
    profile = sps_nal[1]
    compat  = sps_nal[2]
    level   = sps_nal[3]
    record = struct.pack('>BBBB', 1, profile, compat, level)
    record += struct.pack('>B', 0xFF)  # NAL length size = 4 bytes (0xFF = 0b11111111)
    record += struct.pack('>B', 0xE1)  # 1 SPS
    record += struct.pack('>H', len(sps_nal)) + sps_nal
    record += struct.pack('>B', 1)     # 1 PPS
    record += struct.pack('>H', len(pps_nal)) + pps_nal
    return _pack_atom('avcC', record)


def build_avc1_stsd(width: int, height: int, avcc_atom: bytes,
                    compressor_name: bytes = b'') -> bytes:
    """
    Build a minimal stsd body for an H.264 video track.
    compressor_name is a Pascal-style string (31 chars max, null-padded to 32).
    """
    cname = compressor_name[:31].ljust(32, b'\x00')
    entry = b'\x00' * 6                          # reserved
    entry += struct.pack('>H', 1)                # data_reference_index
    entry += b'\x00' * 16                        # pre_defined + reserved
    entry += struct.pack('>HH', width, height)
    entry += struct.pack('>II', 0x00480000, 0x00480000)  # 72 dpi horiz/vert
    entry += b'\x00' * 4                         # reserved
    entry += struct.pack('>H', 1)                # frame_count
    entry += cname
    entry += struct.pack('>H', 0x0018)           # depth
    entry += struct.pack('>h', -1)               # pre_defined
    entry += avcc_atom
    stsd_body  = struct.pack('>I', 0)            # version+flags
    stsd_body += struct.pack('>I', 1)            # entry_count
    stsd_body += _pack_atom('avc1', entry)
    return stsd_body


# ---------------------------------------------------------------------------
# Extract VideoInfo from a healthy reference file
# ---------------------------------------------------------------------------

def get_video_info_from_reference(ref_path: str) -> Optional[VideoInfo]:
    """
    Parse a healthy MP4 from the same drone and return VideoInfo.
    Returns None if no video track is found.
    """
    with open(ref_path, 'rb') as f:
        data = f.read()

    # Locate moov
    moov_body = None
    for name, body in _walk_atoms(data):
        if name == 'moov':
            moov_body = body
            break
    if moov_body is None:
        return None

    # Walk trak atoms looking for the video track
    pos = 0
    while pos + 8 <= len(moov_body):
        sz = struct.unpack_from('>I', moov_body, pos)[0]
        nm = moov_body[pos + 4:pos + 8].decode('latin1', errors='replace')
        if nm == 'trak':
            trak_body = moov_body[pos + 8:pos + sz]
            hdlr = _find_atom(trak_body, 'mdia/hdlr')
            if hdlr and len(hdlr) >= 12 and hdlr[8:12] == b'vide':
                stsd_body = _find_atom(trak_body, 'mdia/minf/stbl/stsd')
                mdhd_body = _find_atom(trak_body, 'mdia/mdhd')
                stts_body = _find_atom(trak_body, 'mdia/minf/stbl/stts')

                if not stsd_body:
                    pos += sz
                    continue

                # Detect codec
                codec_tag = None
                width = height = 0
                for entry_name, entry_body in _walk_atoms(stsd_body[8:]):
                    codec_tag = entry_name
                    if len(entry_body) >= 26:
                        width  = struct.unpack_from('>H', entry_body, 24)[0]
                        height = struct.unpack_from('>H', entry_body, 26)[0]
                    break

                if codec_tag not in ('avc1', 'hvc1', 'hev1'):
                    pos += sz
                    continue

                # Timescale and frame_duration from mdhd + stts
                timescale = DEFAULT_TIMESCALE
                frame_duration = DEFAULT_FRAME_DURATION
                if mdhd_body and len(mdhd_body) >= 20:
                    # version(4) ctime(4) mtime(4) timescale(4) duration(4)
                    timescale = struct.unpack_from('>I', mdhd_body, 12)[0]
                if stts_body and len(stts_body) >= 16:
                    # version+flags(4) entry_count(4) [count(4) delta(4)]
                    frame_duration = struct.unpack_from('>I', stts_body, 12)[0]

                return VideoInfo(
                    codec_tag=codec_tag,
                    width=width,
                    height=height,
                    timescale=timescale,
                    frame_duration=frame_duration,
                    stsd_body=stsd_body,
                )
        pos += sz

    return None


# ---------------------------------------------------------------------------
# Scan all video frames across the entire mdat
# ---------------------------------------------------------------------------

def scan_frames(mm: mmap.mmap, video_start: int,
                verbose: bool = False) -> List[FrameInfo]:
    """
    Walk the mdat from video_start, collecting all valid H.264 AVCC frames.
    Between video segments, DJI inserts small metadata blocks; this function
    auto-detects and skips them.
    """
    filesize = len(mm)
    frames: List[FrameInfo] = []
    offset = video_start
    segments = 0
    meta_skip_cache: Optional[int] = None   # once we know the skip size, reuse it

    while offset < filesize - 10:
        # --- Walk a continuous block of video frames ---
        seg_start = len(frames)
        while offset + 5 < filesize:
            sz = struct.unpack_from('>I', mm, offset)[0]
            nt = mm[offset + 4] & 0x1F
            if not (1000 <= sz <= 5_000_000) or nt not in H264_VIDEO_NAL_TYPES:
                break
            frames.append(FrameInfo(
                offset=offset,
                size=4 + sz,
                is_keyframe=(nt == H264_IDR_TYPE),
            ))
            offset += 4 + sz

        seg_len = len(frames) - seg_start
        if seg_len > 0:
            segments += 1

        if offset >= filesize - 10:
            break

        # --- Find the next video frame after the metadata gap ---
        if meta_skip_cache is not None:
            # Try the cached skip first (fast path)
            test = offset + meta_skip_cache
            if test + 5 < filesize and _count_chain(mm, test, max_frames=3) >= 3:
                offset = test
                continue

        # Slow path: scan forward to find next valid frame
        next_offset = _find_next_frame(mm, offset, filesize)
        if next_offset is None:
            break   # no more video data found

        skip = next_offset - offset
        meta_skip_cache = skip   # cache for subsequent segments

        if verbose and segments <= 5:
            print(f"  Segment {segments}: {seg_len} frames, "
                  f"meta gap = {skip} bytes at offset {offset}")

        offset = next_offset

    return frames


def _find_next_frame(mm: mmap.mmap, offset: int, filesize: int,
                     max_search: int = MAX_META_SKIP) -> Optional[int]:
    """Scan forward from offset to find the next valid H.264 AVCC frame."""
    end = min(offset + max_search, filesize - 5)
    # Byte-by-byte scan: DJI's 506-byte metadata blocks leave video segments
    # at misaligned offsets, so a coarser step silently skips them.
    for pos in range(offset, end):
        sz = struct.unpack_from('>I', mm, pos)[0]
        nt = mm[pos + 4] & 0x1F
        if 1000 <= sz <= 5_000_000 and nt in H264_VIDEO_NAL_TYPES:
            if _count_chain(mm, pos, max_frames=3) >= 3:
                return pos
    return None


# ---------------------------------------------------------------------------
# Build the moov atom
# ---------------------------------------------------------------------------

def build_moov(frames: List[FrameInfo], video_info: VideoInfo) -> bytes:
    """Construct a complete moov atom for the given frames and codec info."""

    n = len(frames)
    timescale = video_info.timescale
    frame_dur = video_info.frame_duration
    total_dur = n * frame_dur

    # ---- mvhd ----
    mvhd_body  = struct.pack('>IIII', 0, 0, timescale, total_dur)
    mvhd_body += struct.pack('>i', 0x00010000)   # rate = 1.0
    mvhd_body += struct.pack('>H', 0x0100)        # volume = 1.0
    mvhd_body += b'\x00' * 10                     # reserved
    mvhd_body += _identity_matrix()
    mvhd_body += b'\x00' * 24                     # pre_defined
    mvhd_body += struct.pack('>I', 2)             # next_track_id
    mvhd = _pack_fullbox('mvhd', 0, 0, mvhd_body)

    # ---- tkhd ----
    tkhd_body  = struct.pack('>IIII', 0, 0, 1, 0)   # ctime, mtime, track_id, reserved
    tkhd_body += struct.pack('>I', total_dur)
    tkhd_body += b'\x00' * 8                          # reserved
    tkhd_body += struct.pack('>HHH', 0, 0, 0)         # layer, alt_group, volume
    tkhd_body += b'\x00' * 2                           # reserved
    tkhd_body += _identity_matrix()
    tkhd_body += struct.pack('>II',
        video_info.width  << 16,
        video_info.height << 16)
    tkhd = _pack_fullbox('tkhd', 0, 3, tkhd_body)

    # ---- mdhd ----
    lang = (5 << 10) | (14 << 5) | 7   # 'eng' packed ISO-639-2
    mdhd_body  = struct.pack('>IIII', 0, 0, timescale, total_dur)
    mdhd_body += struct.pack('>HH', lang, 0)
    mdhd = _pack_fullbox('mdhd', 0, 0, mdhd_body)

    # ---- hdlr ----
    hdlr_body  = struct.pack('>I', 0)    # pre_defined
    hdlr_body += b'vide'
    hdlr_body += b'\x00' * 12           # reserved
    hdlr_body += b'VideoHandler\x00'
    hdlr = _pack_fullbox('hdlr', 0, 0, hdlr_body)

    # ---- vmhd ----
    vmhd = _pack_fullbox('vmhd', 0, 1, struct.pack('>HHH', 0, 0, 0))

    # ---- dinf / dref / url ----
    url  = _pack_fullbox('url ', 0, 1, b'')
    dref = _pack_fullbox('dref', 0, 0, struct.pack('>I', 1) + url)
    dinf = _pack_atom('dinf', dref)

    # ---- stsd ----
    stsd = _pack_atom('stsd', video_info.stsd_body)

    # ---- stts: all frames same duration ----
    stts = _pack_fullbox('stts', 0, 0,
        struct.pack('>I', 1) + struct.pack('>II', n, frame_dur))

    # ---- stss: keyframe indices (1-based) ----
    kf_indices = [i + 1 for i, f in enumerate(frames) if f.is_keyframe]
    stss = _pack_fullbox('stss', 0, 0,
        struct.pack('>I', len(kf_indices)) +
        struct.pack(f'>{len(kf_indices)}I', *kf_indices))

    # ---- stsc: 1 sample per chunk ----
    stsc = _pack_fullbox('stsc', 0, 0,
        struct.pack('>I', 1) + struct.pack('>III', 1, 1, 1))

    # ---- stsz: sample sizes ----
    stsz = _pack_fullbox('stsz', 0, 0,
        struct.pack('>II', 0, n) +
        struct.pack(f'>{n}I', *[f.size for f in frames]))

    # ---- co64: 64-bit chunk offsets ----
    co64 = _pack_fullbox('co64', 0, 0,
        struct.pack('>I', n) +
        struct.pack(f'>{n}Q', *[f.offset for f in frames]))

    stbl = _pack_atom('stbl', stsd + stts + stss + stsc + stsz + co64)
    minf = _pack_atom('minf', vmhd + dinf + stbl)
    mdia = _pack_atom('mdia', mdhd + hdlr + minf)
    trak = _pack_atom('trak', tkhd + mdia)

    return _pack_atom('moov', mvhd + trak)


# ---------------------------------------------------------------------------
# mdat location helper
# ---------------------------------------------------------------------------

def _find_mdat_offsets(mm: mmap.mmap) -> Tuple[Optional[int], Optional[int]]:
    """
    Walk top-level atoms to find the mdat atom.
    Returns (mdat_atom_offset, mdat_data_offset) or (None, None) if not found.
    mdat_atom_offset  = byte offset of the 'mdat' atom header
    mdat_data_offset  = byte offset of the first data byte inside mdat
    """
    filesize = len(mm)
    pos = 0
    while pos + 8 <= filesize:
        raw_size = struct.unpack_from('>I', mm, pos)[0]
        name = mm[pos + 4:pos + 8].decode('latin1', errors='replace')
        if name == 'mdat':
            return pos, pos + 8
        if raw_size == 0 or raw_size < 8:
            break
        pos += raw_size
    return None, None


# ---------------------------------------------------------------------------
# Write the recovered MP4
# ---------------------------------------------------------------------------

def write_recovered(src_path: str, dst_path: str,
                    moov: bytes, mdat_atom_offset: int,
                    verbose: bool = False) -> None:
    """
    Copy the source file with a corrected mdat size header, then append moov.
    The source file is never modified.
    """
    src_size = os.path.getsize(src_path)

    # The mdat atom includes its own 8-byte header
    mdat_atom_size = src_size - mdat_atom_offset
    if mdat_atom_size > 0xFFFFFFFF:
        print("WARNING: mdat > 4 GB; using extended 64-bit size header.", file=sys.stderr)

    written = 0

    def _progress(label: str) -> None:
        if verbose:
            pct = 100 * written / (src_size + len(moov))
            print(f"\r  {label}: {pct:.0f}%", end='', flush=True)

    with open(src_path, 'rb') as src, open(dst_path, 'wb') as dst:
        # 1. Copy ftyp + wide (everything before mdat)
        src.seek(0)
        dst.write(src.read(mdat_atom_offset))
        written += mdat_atom_offset

        # 2. Write corrected mdat header
        if mdat_atom_size <= 0xFFFFFFFF:
            dst.write(struct.pack('>I4s', mdat_atom_size, b'mdat'))
        else:
            # Use extended 64-bit size (size field = 1, then 8-byte size)
            dst.write(struct.pack('>I4sQ', 1, b'mdat', mdat_atom_size))

        # 3. Copy mdat body (skip original 8-byte mdat header which had size=0)
        src.seek(mdat_atom_offset + 8)
        remaining = src_size - (mdat_atom_offset + 8)
        while remaining > 0:
            chunk = src.read(min(COPY_CHUNK_SIZE, remaining))
            if not chunk:
                break
            dst.write(chunk)
            written += len(chunk)
            remaining -= len(chunk)
            _progress("Copying")

        # 4. Append moov
        dst.write(moov)
        written += len(moov)

    if verbose:
        print()  # newline after progress


# ---------------------------------------------------------------------------
# Main recovery pipeline
# ---------------------------------------------------------------------------

def recover(corrupted_path: str,
            output_path: str,
            reference_path: Optional[str] = None,
            dry_run: bool = False,
            verbose: bool = False) -> bool:
    """
    Full recovery pipeline.  Returns True on success.
    """
    print(f"Source:    {corrupted_path}")
    src_size = os.path.getsize(corrupted_path)
    print(f"File size: {src_size / 1024 / 1024 / 1024:.2f} GB")

    # --- 1. Verify the file actually needs recovery ---
    diag = check_needs_recovery(corrupted_path)
    if diag is None:
        print("File appears healthy (moov atom present). Nothing to do.")
        return True
    print(f"Diagnosis: {diag}")
    print()

    # --- 2. Open mmap for scanning ---
    with open(corrupted_path, 'rb') as f:
        mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)

        # Detect mdat position dynamically (different DJI models vary)
        mdat_atom_offset, mdat_data_offset = _find_mdat_offsets(mm)
        if mdat_data_offset is None:
            print("ERROR: Could not locate mdat atom in file.", file=sys.stderr)
            mm.close()
            return False

        # --- 3. Locate video start ---
        print("Scanning for video start…")
        video_start = find_video_start(mm, mdat_data_offset, verbose=verbose)
        if video_start is None:
            print("ERROR: Could not find video data. The file may be "
                  "too corrupted to recover.", file=sys.stderr)
            mm.close()
            return False
        print(f"Video data begins at file offset {video_start} "
              f"({video_start / 1024:.1f} KB into file)")

        # --- 4. Collect codec info ---
        print()
        print("Extracting codec parameters…")
        video_info = None

        if reference_path:
            print(f"  Using reference file: {reference_path}")
            video_info = get_video_info_from_reference(reference_path)
            if video_info:
                print(f"  Codec: {video_info.codec_tag}, "
                      f"{video_info.width}x{video_info.height}, "
                      f"{video_info.timescale / video_info.frame_duration:.2f} fps")
            else:
                print("  WARNING: Could not parse reference file; "
                      "falling back to inline scan.", file=sys.stderr)

        if video_info is None:
            print("  Scanning for inline SPS/PPS NAL units…")
            sps, pps = find_inline_sps_pps(mm, video_start)
            if sps and pps:
                print(f"  Found inline SPS ({len(sps)} bytes) and PPS ({len(pps)} bytes)")
                avcc = build_avcc_from_sps_pps(sps, pps)
                # Parse resolution from SPS (simplified — assume 0 padding)
                stsd_body = build_avc1_stsd(0, 0, avcc, b'AVC encoder')
                video_info = VideoInfo(
                    codec_tag='avc1',
                    width=0, height=0,
                    timescale=DEFAULT_TIMESCALE,
                    frame_duration=DEFAULT_FRAME_DURATION,
                    stsd_body=stsd_body,
                )
                print("  WARNING: Width/height could not be auto-detected. "
                      "Pass -r to a reference file for accurate metadata.",
                      file=sys.stderr)
            else:
                print(
                    "\nERROR: No codec parameters found.\n"
                    "  DJI stores H.264 SPS/PPS only in the moov atom, not inline\n"
                    "  in the video data. Please provide a reference file:\n"
                    "\n"
                    "    -r another_clip_from_same_drone.MP4\n"
                    "\n"
                    "  The reference can be any healthy recording from the same\n"
                    "  drone at the same video settings (resolution, fps).",
                    file=sys.stderr,
                )
                mm.close()
                return False

        if video_info.codec_tag not in ('avc1',):
            print(
                f"\nERROR: Codec '{video_info.codec_tag}' (H.265/HEVC) is not yet "
                "supported.\n"
                "  H.265 recovery support is planned. Please open an issue at\n"
                "  https://github.com/your-repo/dji-mp4-recover\n"
                "  with your camera model and settings.",
                file=sys.stderr,
            )
            mm.close()
            return False

        # --- 5. Scan all frames ---
        print()
        print("Scanning video frames…")
        frames = scan_frames(mm, video_start, verbose=verbose)
        mm.close()

    if not frames:
        print("ERROR: No frames recovered.", file=sys.stderr)
        return False

    n_keyframes = sum(1 for f in frames if f.is_keyframe)
    duration_s = len(frames) * video_info.frame_duration / video_info.timescale
    print(f"  Total frames:    {len(frames):,}")
    print(f"  Keyframes:       {n_keyframes}")
    print(f"  Duration:        {duration_s:.2f}s  "
          f"({int(duration_s // 60)}m {duration_s % 60:.1f}s)")

    # --- 6. Build moov ---
    print()
    print("Building moov atom…")
    moov = build_moov(frames, video_info)
    print(f"  moov size: {len(moov) / 1024:.1f} KB")

    if dry_run:
        print()
        print("Dry run — no file written.")
        return True

    # --- 7. Write output ---
    print()
    print(f"Writing {output_path}…")
    write_recovered(corrupted_path, output_path, moov, mdat_atom_offset, verbose=verbose)
    out_size = os.path.getsize(output_path)
    print(f"Done.  {out_size / 1024 / 1024 / 1024:.2f} GB written to:")
    print(f"  {output_path}")
    return True


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(
        description="Recover corrupted DJI MP4 files (missing moov atom).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Basic recovery (requires reference file for DJI's AVCC codec params)
  python3 dji_mp4_recover.py corrupted.MP4 -r good_clip.MP4

  # Specify output path
  python3 dji_mp4_recover.py corrupted.MP4 -r good_clip.MP4 -o fixed.MP4

  # Dry run: scan and report without writing output
  python3 dji_mp4_recover.py corrupted.MP4 -r good_clip.MP4 --dry-run

  # Verbose output showing segment details
  python3 dji_mp4_recover.py corrupted.MP4 -r good_clip.MP4 -v

Notes:
  - The source file is NEVER modified.
  - The reference file must be a healthy MP4 from the same drone at the
    same video settings (resolution and frame rate must match).
  - Any clip from the same session works as a reference.
""",
    )
    parser.add_argument('input', help='Corrupted MP4 file to recover')
    parser.add_argument('-r', '--reference', metavar='FILE',
                        help='Healthy reference MP4 from the same drone/settings')
    parser.add_argument('-o', '--output', metavar='FILE',
                        help='Output path (default: <input>_recovered.MP4)')
    parser.add_argument('--dry-run', action='store_true',
                        help='Scan only — report what would be recovered without writing')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='Print detailed scan progress')

    args = parser.parse_args()

    if not os.path.isfile(args.input):
        print(f"ERROR: File not found: {args.input}", file=sys.stderr)
        return 1

    if args.reference and not os.path.isfile(args.reference):
        print(f"ERROR: Reference file not found: {args.reference}", file=sys.stderr)
        return 1

    if args.output:
        output_path = args.output
    else:
        base, ext = os.path.splitext(args.input)
        output_path = base + '_recovered' + (ext or '.MP4')

    if not args.dry_run and os.path.exists(output_path):
        answer = input(f"Output file exists: {output_path}\nOverwrite? [y/N] ").strip().lower()
        if answer != 'y':
            print("Aborted.")
            return 1

    ok = recover(
        corrupted_path=args.input,
        output_path=output_path,
        reference_path=args.reference,
        dry_run=args.dry_run,
        verbose=args.verbose,
    )
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
