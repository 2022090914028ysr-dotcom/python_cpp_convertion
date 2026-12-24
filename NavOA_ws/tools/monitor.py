#!/usr/bin/env python3
"""Read coherent six-channel scans from the RK3572 M8001 driver."""

import argparse
import errno
import json
import os
import struct
import sys

HEADER = struct.Struct("<IIQQQ")
CHANNEL = struct.Struct("<Q i II HH BBBBB 3x")
BUSES = (2, 2, 1, 1, 8, 8)
FRAME_SIZE = HEADER.size + len(BUSES) * CHANNEL.size
STAGES = {0: "OK", 1: "VENDOR", 2: "START", 3: "READ", 4: "STOP"}


def decode_scan(frame, diagnose=False):
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"Expected {FRAME_SIZE} bytes, received {len(frame)}")
    version, valid_mask, sequence, started, published = HEADER.unpack_from(frame)
    if version != 1:
        raise ValueError(f"Unsupported scan version {version}")
    rows = []
    for index, bus in enumerate(BUSES):
        offset = HEADER.size + index * CHANNEL.size
        (sample_ns, error, good, bad, distance, peak, confidence,
         checksum, stage, flags, vendor) = CHANNEL.unpack_from(frame, offset)
        valid = bool(valid_mask & (1 << index))
        row = {
            "channel": index + 1,
            "valid": valid,
            "sample_ns": sample_ns if valid else None,
            "distance_raw": distance if valid else None,
            "confidence": confidence if valid else None,
            "peak_raw": peak if valid else None,
            "stage": STAGES.get(stage, stage),
            "error": error,
            "retry_wait": bool(flags & 4),
        }
        if diagnose:
            row.update(
                i2c_controller=bus,
                error_name=errno.errorcode.get(-error) if error else None,
                good_count=good,
                error_count=bad,
                vendor=vendor if flags & 8 else None,
                checksum_raw=checksum if valid else None,
                timed_read=bool(flags & 1),
                checksum_verified=False if flags & 2 else None,
            )
        rows.append(row)
    return {
        "version": version,
        "scan_id": sequence,
        "started_ns": started,
        "published_ns": published,
        "valid_mask": valid_mask,
        "ok": valid_mask == 0x3F,
        "samples": rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/robit-m8001")
    parser.add_argument("--diagnose", action="store_true",
                        help="include per-channel counters and raw diagnostics")
    parser.add_argument("--count", type=int,
                        help="number of scans, or 0 for continuous output")
    args = parser.parse_args()
    count = args.count if args.count is not None else int(args.diagnose)
    if count < 0:
        parser.error("--count must be nonnegative")

    previous = None
    received = 0
    try:
        with open(args.device, "rb", buffering=0) as device:
            while count == 0 or received < count:
                frame = device.read(FRAME_SIZE)
                if not frame:
                    raise OSError("scan device closed")
                scan = decode_scan(frame, args.diagnose)
                sequence = scan["scan_id"]
                scan["missed_scans"] = sequence - previous - 1 if previous else None
                previous = sequence
                print(json.dumps(scan, separators=(",", ":")), flush=True)
                received += 1
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as exc:
        print(f"{args.device}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
