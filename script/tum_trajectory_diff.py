#!/usr/bin/env python3
"""
Interpolate a SLAM TUM trajectory to ground-truth timestamps and write pose differences.

TUM format:
  timestamp tx ty tz qx qy qz qw

Modes:
  relative: T_error = inverse(T_gt) * T_slam
  field:    p_error = p_slam - p_gt, q_error = inverse(q_gt) * q_slam

Usage:
  python3 script/tum_trajectory_diff.py gt.tum slam.tum --mode relative
  python3 script/tum_trajectory_diff.py gt.tum slam.tum --mode field --output diff.tum
"""

from __future__ import annotations

import argparse
import bisect
import math
from pathlib import Path
from typing import List, NamedTuple

import numpy as np


class Pose(NamedTuple):
    ts: float
    pos: np.ndarray
    quat: np.ndarray  # qx, qy, qz, qw


def normalize_quat(quat: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(quat))
    if norm == 0.0:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return quat / norm


def quat_conjugate(quat: np.ndarray) -> np.ndarray:
    return np.array([-quat[0], -quat[1], -quat[2], quat[3]], dtype=float)


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return normalize_quat(
        np.array(
            [
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz,
            ],
            dtype=float,
        )
    )


def quat_to_rot(quat: np.ndarray) -> np.ndarray:
    qx, qy, qz, qw = normalize_quat(quat)
    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )


def slerp(q0: np.ndarray, q1: np.ndarray, ratio: float) -> np.ndarray:
    q0 = normalize_quat(q0)
    q1 = normalize_quat(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot

    if dot > 0.9995:
        return normalize_quat(q0 + ratio * (q1 - q0))

    dot = max(-1.0, min(1.0, dot))
    theta_0 = math.acos(dot)
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * ratio
    scale0 = math.sin(theta_0 - theta) / sin_theta_0
    scale1 = math.sin(theta) / sin_theta_0
    return normalize_quat(scale0 * q0 + scale1 * q1)


def read_tum(path: Path) -> List[Pose]:
    poses: List[Pose] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line_no, line in enumerate(handle, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 8:
                raise SystemExit(f"{path}:{line_no}: expected 8 TUM columns, got {len(parts)}")
            try:
                values = [float(part) for part in parts[:8]]
            except ValueError as exc:
                raise SystemExit(f"{path}:{line_no}: could not parse float values") from exc
            poses.append(
                Pose(
                    ts=values[0],
                    pos=np.array(values[1:4], dtype=float),
                    quat=normalize_quat(np.array(values[4:8], dtype=float)),
                )
            )
    poses.sort(key=lambda pose: pose.ts)
    return poses


def interpolate_pose(poses: List[Pose], ts: float) -> Pose | None:
    if not poses:
        return None
    if len(poses) == 1:
        if math.isclose(poses[0].ts, ts, rel_tol=0.0, abs_tol=1e-12):
            return poses[0]
        return None
    if ts < poses[0].ts or ts > poses[-1].ts:
        return None

    times = [pose.ts for pose in poses]
    idx = bisect.bisect_left(times, ts)
    if idx < len(poses) and math.isclose(poses[idx].ts, ts, rel_tol=0.0, abs_tol=1e-12):
        return poses[idx]
    if idx == 0 or idx == len(poses):
        return None

    prev_pose = poses[idx - 1]
    next_pose = poses[idx]
    span = next_pose.ts - prev_pose.ts
    if span <= 0.0:
        return None
    ratio = (ts - prev_pose.ts) / span
    pos = prev_pose.pos + ratio * (next_pose.pos - prev_pose.pos)
    quat = slerp(prev_pose.quat, next_pose.quat, ratio)
    return Pose(ts=ts, pos=pos, quat=quat)


def pose_difference(gt_pose: Pose, slam_pose: Pose, mode: str) -> Pose:
    q_error = quat_multiply(quat_conjugate(gt_pose.quat), slam_pose.quat)
    if mode == "field":
        p_error = slam_pose.pos - gt_pose.pos
    elif mode == "relative":
        p_error = quat_to_rot(gt_pose.quat).T @ (slam_pose.pos - gt_pose.pos)
    else:
        raise ValueError(f"Unsupported mode: {mode}")
    return Pose(ts=gt_pose.ts, pos=p_error, quat=q_error)


def format_pose(pose: Pose) -> str:
    values = [pose.ts, *pose.pos.tolist(), *pose.quat.tolist()]
    return " ".join(f"{value:.9f}" for value in values)


def default_output_path(gt_path: Path, mode: str) -> Path:
    suffix = gt_path.suffix or ".tum"
    return gt_path.with_name(f"{gt_path.stem}_{mode}_diff{suffix}")


def write_difference(gt_path: Path, slam_path: Path, output_path: Path, mode: str) -> int:
    gt_poses = read_tum(gt_path)
    slam_poses = read_tum(slam_path)
    if not gt_poses:
        raise SystemExit(f"No ground-truth poses found: {gt_path}")
    if not slam_poses:
        raise SystemExit(f"No SLAM poses found: {slam_path}")

    rows: List[str] = []
    for gt_pose in gt_poses:
        slam_pose = interpolate_pose(slam_poses, gt_pose.ts)
        if slam_pose is None:
            continue
        rows.append(format_pose(pose_difference(gt_pose, slam_pose, mode)))

    if not rows:
        raise SystemExit("No ground-truth timestamps overlap the SLAM trajectory time range.")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return len(rows)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Interpolate a SLAM TUM trajectory to ground-truth timestamps and write differences."
    )
    parser.add_argument("ground_truth", type=Path, help="Ground-truth TUM trajectory path.")
    parser.add_argument("slam", type=Path, help="SLAM TUM trajectory path.")
    parser.add_argument(
        "--mode",
        choices=("relative", "field"),
        default="relative",
        help="Difference mode. Default: relative.",
    )
    parser.add_argument("--output", type=Path, help="Output TUM trajectory path.")
    args = parser.parse_args()

    if not args.ground_truth.exists():
        raise SystemExit(f"Ground-truth trajectory not found: {args.ground_truth}")
    if not args.slam.exists():
        raise SystemExit(f"SLAM trajectory not found: {args.slam}")

    output_path = args.output or default_output_path(args.ground_truth, args.mode)
    written = write_difference(args.ground_truth, args.slam, output_path, args.mode)
    print(f"Wrote {output_path} ({written} rows, mode={args.mode}).")


if __name__ == "__main__":
    main()
