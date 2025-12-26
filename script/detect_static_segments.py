#!/usr/bin/env python3

"""Detect ≥10s stationary periods in a TUM-format trajectory."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

Point = Tuple[float, Tuple[float, float, float], Tuple[float, float, float, float]]


def parse_tum_trajectory(file_path: Path) -> List[Point]:
    """Parse timestamps, positions, and orientations from a TUM format trajectory file."""
    points: List[Point] = []
    with file_path.open("r", encoding="utf-8") as file:
        for idx, line in enumerate(file, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 8:
                print(f"Skipping line {idx}: expected at least 8 columns, got {len(parts)}")
                continue
            try:
                timestamp = float(parts[0])
                x, y, z = map(float, parts[1:4])
                qx, qy, qz, qw = map(float, parts[4:8])
            except ValueError:
                print(f"Skipping line {idx}: could not parse floats")
                continue
            points.append((timestamp, (x, y, z), (qx, qy, qz, qw)))

    points.sort(key=lambda p: p[0])
    return points


def euclidean_distance(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def average_position(points: Iterable[Point]) -> Tuple[float, float, float]:
    xs = ys = zs = 0.0
    count = 0
    for _, (x, y, z), _ in points:
        xs += x
        ys += y
        zs += z
        count += 1
    if count == 0:
        return 0.0, 0.0, 0.0
    return xs / count, ys / count, zs / count


def finalize_segment(points: List[Point], start_idx: int, end_idx: int, min_duration: float) -> Optional[dict]:
    """Create a stationary segment record when duration is long enough."""
    duration = points[end_idx][0] - points[start_idx][0]
    if duration < min_duration:
        return None
    center = average_position(points[start_idx : end_idx + 1])
    # Use the orientation at the segment start; orientation averaging is non-trivial.
    orientation = points[start_idx][2]
    return {
        "start": points[start_idx][0],
        "end": points[end_idx][0],
        "duration": duration,
        "position": center,
        "orientation": orientation,
    }


def detect_stationary_segments(points: List[Point], min_duration: float, threshold: float) -> List[dict]:
    """Find segments where displacement from the segment start stays within threshold."""
    if not points:
        return []

    segments: List[dict] = []
    start_idx = 0
    anchor = points[0][1]

    for i in range(1, len(points)):
        moved = euclidean_distance(points[i][1], anchor) > threshold
        if moved:
            maybe_segment = finalize_segment(points, start_idx, i - 1, min_duration)
            if maybe_segment:
                segments.append(maybe_segment)
            start_idx = i
            anchor = points[i][1]

    maybe_segment = finalize_segment(points, start_idx, len(points) - 1, min_duration)
    if maybe_segment:
        segments.append(maybe_segment)

    return segments


def format_segment(segment: dict) -> str:
    pos = segment["position"]
    return (
        f"{segment['start']:.3f} -> {segment['end']:.3f} "
        f"(dur {segment['duration']:.2f}s) "
        f"@ ({pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f})"
    )


def write_segments_tum(segments: List[dict], output_path: Path) -> None:
    """Write stationary segments as TUM-format lines sorted by timestamp."""
    segments = sorted(segments, key=lambda s: s["start"])
    lines = []
    for seg in segments:
        pos = seg["position"]
        qx, qy, qz, qw = seg["orientation"]
        lines.append(
            f"{seg['start']:.6f} {pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f} "
            f"{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}"
        )
    output_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Detect ≥10s stationary periods in a TUM trajectory file.")
    parser.add_argument(
        "-f",
        "--file",
        type=Path,
        default=Path("build/logs/traj.txt"),
        help="Path to TUM trajectory file (default: build/logs/traj.txt)",
    )
    parser.add_argument(
        "-d",
        "--duration",
        type=float,
        default=10.0,
        help="Minimum stationary duration in seconds (default: 10)",
    )
    parser.add_argument(
        "-t",
        "--threshold",
        type=float,
        default=0.02,
        help="Maximum allowed displacement in meters from the segment start (default: 0.02)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="Output file path. Defaults to <traj_dir>/<traj_stem>_static.txt",
    )

    args = parser.parse_args()

    if not args.file.exists():
        raise SystemExit(f"File not found: {args.file}")

    points = parse_tum_trajectory(args.file)
    if not points:
        raise SystemExit("No valid trajectory samples found.")

    segments = detect_stationary_segments(points, min_duration=args.duration, threshold=args.threshold)
    if not segments:
        print("No stationary segments found.")
        return

    output_path = args.output if args.output else args.file.with_name(f"{args.file.stem}_static.txt")
    write_segments_tum(segments, output_path)

    print(f"Detected {len(segments)} stationary segment(s), written to {output_path}")
    for seg in segments:
        print("  " + format_segment(seg))


if __name__ == "__main__":
    main()
