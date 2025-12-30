#!/usr/bin/env python3

"""
Compute a rigid transform between two TUM trajectories using selected indices,
then report coordinate differences after applying the transform.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np


@dataclass
class TrajPoint:
    ts: float
    pos: np.ndarray  # shape (3,)


def parse_tum(path: Path) -> List[TrajPoint]:
    points: List[TrajPoint] = []
    with path.open("r", encoding="utf-8") as file:
        for idx, line in enumerate(file, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 4:
                print(f"Skipping line {idx}: expected at least 4 columns, got {len(parts)}")
                continue
            try:
                ts = float(parts[0])
                x, y, z = map(float, parts[1:4])
            except ValueError:
                print(f"Skipping line {idx}: could not parse floats")
                continue
            points.append(TrajPoint(ts=ts, pos=np.array([x, y, z], dtype=float)))
    points.sort(key=lambda p: p.ts)
    return points


def parse_indices(text: str) -> List[int]:
    raw = text.replace(" ", "")
    if not raw:
        raise SystemExit("Index list is empty.")
    indices: List[int] = []
    for chunk in raw.split(","):
        if not chunk:
            continue
        try:
            value = int(chunk)
        except ValueError as exc:
            raise SystemExit(f"Invalid index '{chunk}'.") from exc
        if value < 1:
            raise SystemExit("Indices must be 1-based positive integers.")
        indices.append(value)
    if not indices:
        raise SystemExit("Index list is empty.")
    return indices


def kabsch(A: np.ndarray, B: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Compute R,t such that R*A + t ~= B (A,B: Nx3)."""
    if A.shape[0] < 3:
        raise SystemExit("At least 3 points are required to compute a rigid transform.")
    centroid_A = A.mean(axis=0)
    centroid_B = B.mean(axis=0)
    AA = A - centroid_A
    BB = B - centroid_B
    H = AA.T @ BB
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[2, :] *= -1
        R = Vt.T @ U.T
    t = centroid_B - R @ centroid_A
    return R, t


def build_sample(points: Sequence[TrajPoint], indices: Sequence[int]) -> np.ndarray:
    return np.stack([points[i - 1].pos for i in indices], axis=0)


def compute_stats(distances: Sequence[float]) -> Tuple[float, float, float]:
    if not distances:
        return 0.0, 0.0, 0.0
    mean = float(np.mean(distances))
    rms = math.sqrt(sum(d * d for d in distances) / len(distances))
    max_dist = float(max(distances))
    return mean, rms, max_dist


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Align two TUM trajectories using selected point indices and report differences."
    )
    parser.add_argument(
        "--source",
        type=Path,
        default=Path("build/logs/traj_251127_2_static.txt"),
        help="Source trajectory path (default: build/logs/traj_251127_2_static.txt)",
    )
    parser.add_argument(
        "--target",
        type=Path,
        default=Path("build/logs/traj_est_251127_2_static.txt"),
        help="Target trajectory path (default: build/logs/traj_est_251127_2_static.txt)",
    )
    parser.add_argument(
        "--indices",
        type=str,
        default="1,3,5,7,9",
        help="1-based indices used as corresponding points (default: 1,3,5,7,9)",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=0,
        help="Limit the number of rows reported (0 means no limit).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Optional output path for the report table.",
    )

    args = parser.parse_args()

    src_points = parse_tum(args.source)
    tgt_points = parse_tum(args.target)
    if not src_points or not tgt_points:
        raise SystemExit("No valid samples found in one of the files.")

    indices = parse_indices(args.indices)
    max_idx = max(indices)
    if len(src_points) < max_idx or len(tgt_points) < max_idx:
        raise SystemExit(
            f"Not enough points for indices {indices}. "
            f"source={len(src_points)} target={len(tgt_points)}"
        )

    A = build_sample(src_points, indices)
    B = build_sample(tgt_points, indices)
    R, t = kabsch(A, B)

    count = min(len(src_points), len(tgt_points))
    if args.limit > 0:
        count = min(count, args.limit)

    lines: List[str] = []
    header = (
        "Index | Src_ts       | Tgt_ts       | X_trans   | Y_trans   | Z_trans   "
        "| X_tgt     | Y_tgt     | Z_tgt     | dX      | dY      | dZ      | Dist"
    )
    sep = (
        "------+--------------+--------------+-----------+-----------+-----------"
        "+-----------+-----------+-----------+---------+---------+---------+---------"
    )
    lines.extend([header, sep])

    distances: List[float] = []
    for i in range(count):
        src = src_points[i].pos
        tgt = tgt_points[i].pos
        transformed = R @ src + t
        diff = transformed - tgt
        dist = math.sqrt(float(diff[0] ** 2 + diff[1] ** 2 + diff[2] ** 2))
        distances.append(dist)
        lines.append(
            f"{i + 1:<5d} | {src_points[i].ts:12.6f} | {tgt_points[i].ts:12.6f} | "
            f"{transformed[0]:9.4f} | {transformed[1]:9.4f} | {transformed[2]:9.4f} | "
            f"{tgt[0]:9.4f} | {tgt[1]:9.4f} | {tgt[2]:9.4f} | "
            f"{diff[0]:7.4f} | {diff[1]:7.4f} | {diff[2]:7.4f} | {dist:7.4f}"
        )

    mean_dist, rms_dist, max_dist = compute_stats(distances)
    lines.append("")
    lines.append("Transform:")
    lines.append("R =")
    lines.append(str(R))
    lines.append(f"t = {t}")
    lines.append("")
    lines.append(f"Mean 3D distance: {mean_dist:.4f} m")
    lines.append(f"RMS  3D distance: {rms_dist:.4f} m")
    lines.append(f"Max  3D distance: {max_dist:.4f} m")

    report = "\n".join(lines) + "\n"
    if args.output:
        args.output.write_text(report, encoding="utf-8")
        print(f"Wrote report to {args.output}")
    else:
        print(report, end="")


if __name__ == "__main__":
    main()
