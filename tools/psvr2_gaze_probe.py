#!/usr/bin/env python3
"""Read-only diagnostic for experimental Monado PS VR2 400x200 VI mappings.

A VI packet is NOT proof of a usable PS VR2 eye-camera image. Only prints
metadata and aggregate pixel statistics; never saves raw image data.
"""
from __future__ import annotations

import argparse
import json
import mmap
import os
from pathlib import Path
import struct
import time

MAGIC = b"PSVR2GZ0"
HEADER = struct.Struct("<8sIIIIIIQQ16s")
LENGTH = 64 + 80256
PIXEL_OFFSET = 256
PIXEL_COUNT = 400 * 200


def parse_mapping(data: bytes | mmap.mmap, last_sequence: int = 0) -> dict | None:
    if len(data) < LENGTH:
        raise ValueError(f"Truncated mapping: {len(data)} bytes, expected at least {LENGTH}")
    magic, ver, header_size, width, height, frame_size, offset, seq, timestamp, _ = HEADER.unpack_from(data)
    if (magic, ver, header_size, width, height, frame_size, offset) != (
        MAGIC, 1, 64, 400, 200, 80256, PIXEL_OFFSET
    ):
        raise ValueError("Invalid PSVR2GZ0 header, geometry or protocol version")
    if not seq or seq & 1 or seq == last_sequence:
        return None
    frame = bytes(data[header_size:header_size + frame_size])
    if struct.unpack_from("<Q", data, 32)[0] != seq:
        return None  # Writer changed frame mid-read.
    if frame[:2] != b"VI":
        raise ValueError("Unexpected raw frame signature (not VI)")
    pixels = frame[offset:]
    if len(pixels) != PIXEL_COUNT:
        raise ValueError("Unexpected pixel payload length")
    lo, hi = min(pixels), max(pixels)
    count_low = sum(value <= 15 for value in pixels)
    mean = sum(pixels) / PIXEL_COUNT
    return {
        "sequence": seq,
        # Reversed SteamVR callback routes VI type 6 at byte 0x10 to its
        # 0x200100-byte shared gaze-image record. Length is independently
        # required; a matching type alone does not establish image provenance.
        "vi_type_le16_at_0x10": struct.unpack_from("<H", frame, 0x10)[0],
        "raw_record_size": len(frame),
        "declared_length_le32_at_0x04": struct.unpack_from("<I", frame, 4)[0],
        "matches_observed_toolkit_record_size": len(frame) == 0x200100,
        "timestamp_ns": timestamp,
        "age_ms": round(max(0, time.clock_gettime_ns(time.CLOCK_MONOTONIC) - timestamp) / 1e6, 2) if timestamp else None,
        "min": lo, "max": hi, "mean": round(mean, 2),
        "fraction_le_15": round(count_low / PIXEL_COUNT, 5),
        "distinct_values": len(set(pixels)),
        "mode5_like_dark": hi <= 15,
    }


def inspect_raw_record(path: Path) -> dict:
    """Report raw record metadata without saving or displaying pixels."""
    with path.open("rb") as f:
        data = f.read(0x200101)
    if len(data) < 256 or len(data) > 0x200100 or data[:2] != b"VI":
        raise ValueError("Invalid VI record signature or length")
    payload = data[256:]
    return {
        "raw_record_size": len(data),
        "declared_length_le32_at_0x04": struct.unpack_from("<I", data, 4)[0],
        "vi_type_le16_at_0x10": struct.unpack_from("<H", data, 0x10)[0],
        "header_le16_0x12_through_0x1a": list(struct.unpack_from("<5H", data, 0x12)),
        "header_le32_at_0x1c": struct.unpack_from("<I", data, 0x1c)[0],
        "payload_size_after_256": len(payload),
        "payload_min": min(payload) if payload else None,
        "payload_max": max(payload) if payload else None,
        "payload_distinct_values": len(set(payload)),
        "warning": "VI type, header fields and payload are not proof of an eye-image format",
    }


def inspect(path: Path, samples: int, timeout: float, interval: float) -> list[dict]:
    results: list[dict] = []
    deadline = time.monotonic() + timeout
    with path.open("rb") as f:
        with mmap.mmap(f.fileno(), length=0, access=mmap.ACCESS_READ) as mapping:
            if len(mapping) < LENGTH:
                raise ValueError("Short mapped file")
            last_seq = 0
            while len(results) < samples and time.monotonic() < deadline:
                value = parse_mapping(mapping, last_seq)
                if value is not None:
                    if last_seq and value["sequence"] > last_seq + 2:
                        value["skipped_frames"] = (value["sequence"] - last_seq) // 2 - 1
                    last_seq = value["sequence"]
                    results.append(value)
                else:
                    time.sleep(interval)
    return results


def self_test() -> None:
    import tempfile
    with tempfile.TemporaryFile() as f:
        f.truncate(LENGTH)
        with mmap.mmap(f.fileno(), 0) as m:
            HEADER.pack_into(m, 0, MAGIC, 1, 64, 400, 200, 80256, 256, 0, 0, bytes(16))
            assert parse_mapping(m) is None
            m[64:66] = b"VI"
            struct.pack_into("<I", m, 64 + 4, 80256)
            struct.pack_into("<H", m, 64 + 0x10, 6)
            m[320:LENGTH] = bytes([9]) * PIXEL_COUNT
            struct.pack_into("<Q", m, 32, 1)
            assert parse_mapping(m) is None
            struct.pack_into("<Q", m, 32, 2)
            got = parse_mapping(m)
            assert got and got["mode5_like_dark"] and got["max"] == 9
            assert got["vi_type_le16_at_0x10"] == 6
            assert got["raw_record_size"] == 80256
            assert got["declared_length_le32_at_0x04"] == 80256
            assert not got["matches_observed_toolkit_record_size"]
            assert parse_mapping(m, last_sequence=2) is None
            m[320] = 200
            got = parse_mapping(m)
            assert got and not got["mode5_like_dark"] and got["max"] == 200
            m[64] = ord("X")
            try:
                parse_mapping(m)
            except ValueError:
                pass
            else:
                raise AssertionError("bad VI signature accepted")
            m[64] = ord("V")
            m[0] = ord("X")
            try:
                parse_mapping(m)
            except ValueError:
                pass
            else:
                raise AssertionError("bad shared header accepted")
    with tempfile.NamedTemporaryFile() as f:
        f.write(b"VI" + bytes(14) + struct.pack("<H", 6) + bytes(238) + b"\x11\x22")
        f.flush()
        raw = inspect_raw_record(Path(f.name))
        assert raw["vi_type_le16_at_0x10"] == 6 and raw["raw_record_size"] == 258
        assert raw["payload_min"] == 17 and raw["payload_max"] == 34
    print("PSVR2 gaze probe self-tests: PASS")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--path", type=Path, default=Path(os.getenv("PSVR2_GAZE_SHARE_PATH", os.path.join(os.getenv("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"), "psvr2-gaze.bin"))))
    p.add_argument("--samples", type=int, default=8)
    p.add_argument("--timeout", type=float, default=8.0)
    p.add_argument("--interval", type=float, default=0.01)
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--raw-record", type=Path, help="summarize a captured raw VI record")
    args = p.parse_args()
    if args.self_test:
        self_test()
        return 0
    if args.raw_record is not None:
        print(json.dumps(inspect_raw_record(args.raw_record), indent=2))
        return 0
    if args.samples < 1 or args.timeout <= 0 or args.interval <= 0:
        p.error("samples, timeout and interval must be positive")
    samples = inspect(args.path, args.samples, args.timeout, args.interval)
    print(json.dumps({"samples": samples, "warning": "VI data is not verified to be eye-camera imagery"}, indent=2))
    return 0 if samples else 2


if __name__ == "__main__":
    raise SystemExit(main())
