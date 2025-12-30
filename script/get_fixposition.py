#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Extract fixed-position GNSS solutions from offline data.
- Reads gnss/*.pb protobuf files.
- Filters GNSS messages where status indicates fixed (status == 4).
- Outputs txt to logs/pcd/fix_positions.txt with columns:
  ts x y z cov_x cov_y cov_z cov_xy cov_xz cov_yz
"""

import argparse
import re
import struct
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

GNSS_PROTO = "GnssMsg.proto"
COMMON_PROTO = "Common.proto"


def ensure_proto_modules() -> object:
    """Import GnssMsg_pb2, generating python files via protoc if needed."""
    try:
        import GnssMsg_pb2  # type: ignore

        return GnssMsg_pb2
    except ModuleNotFoundError:
        pass

    proto_root = Path(__file__).parent.parent / "protobuf"
    out_dir = Path(__file__).parent / "_proto_gen"
    out_dir.mkdir(parents=True, exist_ok=True)

    cmd = [
        "protoc",
        f"--proto_path={proto_root}",
        f"--python_out={out_dir}",
        str(proto_root / COMMON_PROTO),
        str(proto_root / GNSS_PROTO),
    ]
    try:
        subprocess.check_call(cmd)
    except Exception as e:
        raise RuntimeError(f"Failed to generate python protos with protoc: {e}") from e

    sys.path.insert(0, str(out_dir))
    import GnssMsg_pb2  # type: ignore

    return GnssMsg_pb2


def extract_timestamp_from_filename(filename: str) -> float:
    m = re.match(r"(\d+)_(\d+)", filename)
    if not m:
        return 0.0
    sec = int(m.group(1))
    nsec = int(m.group(2))
    return sec + nsec * 1e-9


def read_size_prefixed_messages(filepath: Path) -> List[bytes]:
    messages: List[bytes] = []
    with filepath.open("rb") as f:
        data = f.read()
    pos = 0
    n = len(data)
    while pos + 4 <= n:
        size = struct.unpack("<I", data[pos : pos + 4])[0]
        pos += 4
        if size == 0:
            break
        if pos + size > n:
            break
        messages.append(data[pos : pos + size])
        pos += size
    return messages


def is_chunk_file(filepath: Path) -> bool:
    return filepath.name.endswith("_chunk.pb")


def load_messages_from_file(filepath: Path) -> List[bytes]:
    if is_chunk_file(filepath):
        return read_size_prefixed_messages(filepath)
    return [filepath.read_bytes()]


def load_gnss_files(data_dir: Path) -> List[Path]:
    gnss_dir = data_dir / "gnss"
    if not gnss_dir.exists():
        return []
    files = list(gnss_dir.glob("*.pb"))
    files.sort(key=lambda p: extract_timestamp_from_filename(p.name))
    return files


def main():
    parser = argparse.ArgumentParser(description="Extract fixed GNSS positions from data directory.")
    parser.add_argument("--data-dir", type=Path, default=Path("../data"), help="Dataset root containing gnss/*.pb")
    parser.add_argument("--output", type=Path, default=Path("../logs/pcd/fix_positions.txt"), help="Output txt path")
    parser.add_argument("--plot", type=Path, default=Path("../logs/pcd/gnss_status.png"), help="Output status scatter plot")
    args = parser.parse_args()

    GnssMsg_pb2 = ensure_proto_modules()

    gnss_files = load_gnss_files(args.data_dir)
    if not gnss_files:
        raise FileNotFoundError(f"No gnss pb files found in {args.data_dir}/gnss")

    output_dir = args.output.parent
    output_dir.mkdir(parents=True, exist_ok=True)
    args.plot.parent.mkdir(parents=True, exist_ok=True)

    fixed_records: List[Tuple[float, float, float, float, float, float, float]] = []
    current_seg: List[Tuple[float, float, float, float, float, float]] = []
    status_records: List[Tuple[float, int]] = []
    for pb_file in gnss_files:
        msgs_raw = load_messages_from_file(pb_file)

        for raw_msg in msgs_raw:
            msg = GnssMsg_pb2.GnssMsg()
            msg.ParseFromString(raw_msg)
            status_records.append(
                (
                    msg.header.stamp.seconds + msg.header.stamp.nanos * 1e-9,
                    msg.pos_type,
                )
            )
            # pos_type 4: fixed (NARROW_INT)
            if msg.pos_type == 4:
                ts = msg.header.stamp.seconds + msg.header.stamp.nanos * 1e-9
                lat, lon, h = (list(msg.blh) + [0.0, 0.0, 0.0])[:3]
                cov = list(msg.blh_std)
                cov += [0.0] * (3 - len(cov))
                current_seg.append((ts, lat, lon, h, cov[0], cov[1], cov[2]))
            else:
                if current_seg:
                    # finalize current segment
                    best = min(current_seg, key=lambda x: x[4] + x[5] + x[6])
                    fixed_records.append(
                        (best[0], best[1], best[2], best[3], best[4], best[5], best[6])
                    )
                    current_seg = []

    # finalize tail segment
    if current_seg:
        best = min(current_seg, key=lambda x: x[4] + x[5] + x[6])
        fixed_records.append((best[0], best[1], best[2], best[3], best[4], best[5], best[6]))

    with args.output.open("w") as f:
        f.write(
            "# ts(sec) lat(rad) lon(rad) h(m) std_lat(m) std_lon(m) std_h(m)\n"
        )
        for rec in fixed_records:
            f.write(
                "{:.9f} {:.9f} {:.9f} {:.3f} {:.6f} {:.6f} {:.6f}\n".format(
                    rec[0], rec[1], rec[2], rec[3], rec[4], rec[5], rec[6]
                )
            )

    # Plot status vs timestamp
    if status_records:
        ts, status = zip(*status_records)
        plt.figure(figsize=(10, 4))
        plt.scatter(ts, status, s=4, c="tab:blue")
        plt.xlabel("Time (s)")
        plt.ylabel("Pos Type")
        plt.title("GNSS Solution Status Over Time")
        plt.grid(True, linestyle="--", linewidth=0.5)
        plt.tight_layout()
        plt.savefig(args.plot, dpi=200)
        plt.close()

    print(f"Saved {len(fixed_records)} fixed positions to {args.output}")
    if status_records:
        print(f"Saved status scatter plot to {args.plot}")


if __name__ == "__main__":
    main()
