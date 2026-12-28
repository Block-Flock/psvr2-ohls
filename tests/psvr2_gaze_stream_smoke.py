#!/usr/bin/env python3
"""Validate the portable PS VR2 native gaze shared-memory layout without hardware."""
import mmap
import os
import struct
import tempfile

MAGIC = b"PSVR2GZ0"
HEADER = struct.Struct("<8sIIIIIIQQ16s")
WIDTH, HEIGHT, FRAME_LEN, PIXEL_OFFSET = 400, 200, 80256, 256

def read_frame(mm, previous=0):
    if len(mm) < 64 + FRAME_LEN:
        raise ValueError("truncated gaze stream")
    magic, version, header_len, width, height, frame_len, pixel_offset, seq, timestamp, _ = HEADER.unpack_from(mm)
    if (magic, version, header_len, width, height, frame_len, pixel_offset) != (
        MAGIC, 1, 64, WIDTH, HEIGHT, FRAME_LEN, PIXEL_OFFSET
    ):
        raise ValueError("unsupported gaze stream header")
    if seq == 0 or seq & 1 or seq == previous:
        return None
    frame = mm[header_len:header_len + frame_len]
    seq2 = struct.unpack_from("<Q", mm, 32)[0]
    if seq != seq2:
        return None
    if frame[:2] != b"VI":
        return None
    return seq, timestamp, frame[PIXEL_OFFSET:]

def test():
    with tempfile.TemporaryFile() as file:
        file.truncate(64 + FRAME_LEN)
        with mmap.mmap(file.fileno(), 0) as mm:
            HEADER.pack_into(mm, 0, MAGIC, 1, 64, WIDTH, HEIGHT, FRAME_LEN, PIXEL_OFFSET, 0, 0, bytes(16))
            assert read_frame(mm) is None
            struct.pack_into("<Q", mm, 32, 1)
            mm[64:66] = b"VI"
            mm[64 + PIXEL_OFFSET:64 + FRAME_LEN] = bytes([123]) * (WIDTH * HEIGHT)
            assert read_frame(mm) is None
            struct.pack_into("<Q", mm, 40, 123456789)
            struct.pack_into("<Q", mm, 32, 2)
            result = read_frame(mm)
            assert result is not None
            seq, timestamp, pixels = result
            assert seq == 2 and timestamp == 123456789 and len(pixels) == 80000
            assert pixels[:8] == bytes([123]) * 8
            assert read_frame(mm, previous=2) is None
            mm[64] = 0
            assert read_frame(mm) is None
            print("PS VR2 gaze shared stream smoke test: OK")

if __name__ == "__main__":
    test()
