#!/usr/bin/env python3
"""
Read IMU chunk files and export raw IMU readings.

Output columns:
  timestamp ba_x ba_y ba_z bg_x bg_y bg_z

Usage:
  python script/export_imu_bias_raw.py --data-dir ../data
  python script/export_imu_bias_raw.py --data-dir ../data --output build/logs/imu_raw.txt
"""

import argparse
import re
import struct
import subprocess
import sys
from pathlib import Path
from typing import Iterable, Iterator, List, Tuple


IMU_PROTO = "ImuMsg.proto"
COMMON_PROTO = "Common.proto"


def ensure_proto_modules() -> object:
    """Import ImuMsg_pb2, generating python files via protoc if needed."""
    try:
        import ImuMsg_pb2  # type: ignore

        return ImuMsg_pb2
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
        str(proto_root / IMU_PROTO),
    ]
    try:
        subprocess.check_call(cmd)
    except Exception as exc:
        raise RuntimeError(f"Failed to generate python protos with protoc: {exc}") from exc

    sys.path.insert(0, str(out_dir))
    import ImuMsg_pb2  # type: ignore

    return ImuMsg_pb2


def extract_timestamp_from_filename(filename: str) -> float:
    match = re.match(r"(\d+)_(\d+)", filename)
    if not match:
        return 0.0
    sec = int(match.group(1))
    nsec = int(match.group(2))
    return sec + nsec * 1e-9


def read_size_prefixed_messages(filepath: Path) -> List[bytes]:
    messages: List[bytes] = []
    with filepath.open("rb") as handle:
        data = handle.read()
    pos = 0
    total = len(data)
    while pos + 4 <= total:
        size = struct.unpack("<I", data[pos : pos + 4])[0]
        pos += 4
        if size == 0 or pos + size > total:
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


def load_imu_files(data_dir: Path) -> List[Path]:
    imu_dir = data_dir / "imu"
    if not imu_dir.exists():
        return []
    files = list(imu_dir.glob("*.pb"))
    files.sort(key=lambda p: extract_timestamp_from_filename(p.name))
    return files


def iter_imu_messages(
    paths: Iterable[Path], imu_module: object
) -> Iterator[Tuple[float, object, Path]]:
    for path in paths:
        for payload in load_messages_from_file(path):
            msg = imu_module.ImuMsg()
            msg.ParseFromString(payload)
            timestamp = 0.0
            if msg.HasField("header") and msg.header.HasField("stamp"):
                timestamp = msg.header.stamp.seconds + msg.header.stamp.nanos * 1e-9
            if timestamp == 0.0:
                timestamp = extract_timestamp_from_filename(path.name)
            yield timestamp, msg, path


def main() -> None:
    parser = argparse.ArgumentParser(description="Export raw IMU readings from chunk files.")
    parser.add_argument(
        "--data-dir",
        type=Path,
        default=Path("../data"),
        help="Dataset root containing imu/*.pb",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/logs/imu_raw.txt"),
        help="Output txt path.",
    )
    args = parser.parse_args()

    imu_module = ensure_proto_modules()
    imu_files = load_imu_files(args.data_dir)
    if not imu_files:
        raise SystemExit(f"No imu pb files found in {args.data_dir}/imu")

    args.output.parent.mkdir(parents=True, exist_ok=True)

    count = 0
    with args.output.open("w", encoding="utf-8") as out:
        out.write("# timestamp acc_x acc_y acc_z gyr_x gyr_y gyr_z\n")
        for timestamp, msg, _ in iter_imu_messages(imu_files, imu_module):
            acc = msg.linear_acceleration
            gyr = msg.angular_velocity
            out.write(
                f"{timestamp:.6f} {acc.x:.6f} {acc.y:.6f} {acc.z:.6f} "
                f"{gyr.x:.6f} {gyr.y:.6f} {gyr.z:.6f}\n"
            )
            count += 1

    print(f"Wrote {count} IMU samples to {args.output}")


if __name__ == "__main__":
    main()
