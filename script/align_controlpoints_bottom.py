#!/usr/bin/env python3

"""
Apply the base extrinsic transform to a TUM trajectory, swap XY, align to control points,
and report coordinate differences.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np


@dataclass
class Pose:
    ts: float
    pos: np.ndarray  # shape (3,)
    rot: np.ndarray  # shape (3, 3)


@dataclass
class TrajPoint:
    ts: float
    pos: np.ndarray  # shape (3,)


@dataclass
class ReportRow:
    ts: float
    transformed: np.ndarray  # shape (3,)
    ctrl: np.ndarray | None = None  # shape (3,)
    diff: np.ndarray | None = None  # shape (3,)
    dist: float | None = None


def parse_control_points(path: Path) -> List[np.ndarray]:
    points: List[np.ndarray] = []
    with path.open("r", encoding="utf-8") as file:
        for idx, line in enumerate(file, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.replace(",", " ").split()
            if len(parts) < 3:
                print(f"Skipping control line {idx}: expected 3 values, got {len(parts)}")
                continue
            try:
                n, e, h = map(float, parts[:3])
            except ValueError:
                print(f"Skipping control line {idx}: could not parse floats")
                continue
            points.append(np.array([n, e, h], dtype=float))
    return points


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert quaternion to rotation matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        return np.eye(3)
    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm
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


def parse_tum_poses(path: Path) -> List[Pose]:
    poses: List[Pose] = []
    warned = False
    with path.open("r", encoding="utf-8") as file:
        for idx, line in enumerate(file, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 4:
                print(f"Skipping traj line {idx}: expected at least 4 columns, got {len(parts)}")
                continue
            try:
                ts = float(parts[0])
                x, y, z = map(float, parts[1:4])
            except ValueError:
                print(f"Skipping traj line {idx}: could not parse floats")
                continue
            if len(parts) >= 8:
                try:
                    qx, qy, qz, qw = map(float, parts[4:8])
                except ValueError:
                    print(f"Skipping traj line {idx}: could not parse quaternion floats")
                    continue
                rot = quat_to_rot(qx, qy, qz, qw)
            else:
                if not warned:
                    print("Warning: no quaternion found; using identity rotation.")
                    warned = True
                rot = np.eye(3)
            poses.append(Pose(ts=ts, pos=np.array([x, y, z], dtype=float), rot=rot))
    poses.sort(key=lambda p: p.ts)
    return poses


def compute_base_extrinsic(gnss_extrinsic: np.ndarray, gnss_height: float, yaw_deg: float) -> np.ndarray:
    yaw = math.radians(yaw_deg)
    rot_la = np.array(
        [
            [math.cos(yaw), 0.0, math.sin(yaw)],
            [0.0, 1.0, 0.0],
            [-math.sin(yaw), 0.0, math.cos(yaw)],
        ],
        dtype=float,
    )
    return gnss_extrinsic + rot_la @ np.array([0.0, 0.0, -gnss_height], dtype=float)


def apply_base_transform(poses: Sequence[Pose], base_extrinsic: np.ndarray) -> List[TrajPoint]:
    output: List[TrajPoint] = []
    for pose in poses:
        base_pos = pose.pos + pose.rot @ base_extrinsic
        swapped = np.array([base_pos[1], base_pos[0], base_pos[2]], dtype=float)
        output.append(TrajPoint(ts=pose.ts, pos=swapped))
    return output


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


def skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0],
        ],
        dtype=float,
    )


def so3_exp(w: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(w))
    if theta < 1e-12:
        return np.eye(3) + skew(w)
    axis = w / theta
    k = skew(axis)
    return np.eye(3) + math.sin(theta) * k + (1.0 - math.cos(theta)) * (k @ k)


def refine_transform(
    A: np.ndarray,
    B: np.ndarray,
    R_init: np.ndarray,
    t_init: np.ndarray,
    max_iter: int,
    tol: float,
) -> Tuple[np.ndarray, np.ndarray, int, float]:
    """Iteratively refine R,t using Gauss-Newton on point-to-point residuals."""
    R = R_init.copy()
    t = t_init.copy()
    last_cost = float("inf")
    for iteration in range(1, max_iter + 1):
        J_blocks: List[np.ndarray] = []
        r_blocks: List[np.ndarray] = []
        cost = 0.0
        for p, q in zip(A, B):
            Rp = R @ p
            r = Rp + t - q
            cost += float(r @ r)
            J = np.hstack((-R @ skew(p), np.eye(3)))
            J_blocks.append(J)
            r_blocks.append(r)
        J_all = np.vstack(J_blocks)
        r_all = np.hstack(r_blocks)
        delta, *_ = np.linalg.lstsq(J_all, -r_all, rcond=None)
        w = delta[:3]
        v = delta[3:]
        R = R @ so3_exp(w)
        t = t + v
        if np.linalg.norm(delta) < tol or abs(last_cost - cost) < tol:
            return R, t, iteration, cost
        last_cost = cost
    return R, t, max_iter, last_cost


def compute_stats(distances: Sequence[float]) -> Tuple[float, float, float]:
    if not distances:
        return 0.0, 0.0, 0.0
    mean = float(np.mean(distances))
    rms = math.sqrt(sum(d * d for d in distances) / len(distances))
    max_dist = float(max(distances))
    return mean, rms, max_dist


def parse_vector(text: str) -> np.ndarray:
    parts = [p for p in text.replace(",", " ").split() if p]
    if len(parts) != 3:
        raise SystemExit("Expected 3 values for gnss extrinsic.")
    try:
        values = [float(p) for p in parts]
    except ValueError as exc:
        raise SystemExit("Invalid gnss extrinsic values.") from exc
    return np.array(values, dtype=float)


def write_transformed_points(
    points: Sequence[TrajPoint], R: np.ndarray, t: np.ndarray, path: Path
) -> None:
    lines: List[str] = []
    for pt in sorted(points, key=lambda item: item.ts):
        pos = R @ pt.pos + t
        lines.append(f"{pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f}")
    path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


def format_optional(value: float | None, width: int = 8, precision: int = 4) -> str:
    if value is None:
        return " " * width
    return f"{value:{width}.{precision}f}"


def parse_pairs(text: str, max_ctrl: int, max_meas: int) -> List[Tuple[int, int]]:
    pairs: List[Tuple[int, int]] = []
    raw = text.strip()
    if not raw:
        return pairs
    for chunk in raw.split(","):
        if not chunk.strip():
            continue
        if ":" not in chunk:
            raise SystemExit(f"Invalid pair '{chunk}'. Expected format like 1:1.")
        left, right = chunk.split(":", 1)
        try:
            ctrl_idx = int(left.strip())
            meas_idx = int(right.strip())
        except ValueError as exc:
            raise SystemExit(f"Invalid pair '{chunk}': not an integer index.") from exc
        if ctrl_idx < 1 or meas_idx < 1:
            raise SystemExit("Indices must be 1-based positive integers.")
        if ctrl_idx > max_ctrl or meas_idx > max_meas:
            raise SystemExit(
                f"Pair {ctrl_idx}:{meas_idx} out of range (ctrl={max_ctrl}, meas={max_meas})."
            )
        pairs.append((ctrl_idx, meas_idx))
    if len(pairs) < 3:
        raise SystemExit("At least 3 matched pairs are required.")
    return pairs


def match_pairs_by_distance(
    transformed: Sequence[np.ndarray],
    ctrls: Sequence[np.ndarray],
    threshold: float,
) -> List[Tuple[int, int, float]]:
    candidates: List[Tuple[float, int, int]] = []
    for meas_idx, pos in enumerate(transformed, 1):
        for ctrl_idx, ctrl in enumerate(ctrls, 1):
            dist = float(np.linalg.norm(pos - ctrl))
            if dist <= threshold:
                candidates.append((dist, ctrl_idx, meas_idx))
    candidates.sort(key=lambda item: item[0])
    used_ctrl: set[int] = set()
    used_meas: set[int] = set()
    pairs: List[Tuple[int, int, float]] = []
    for dist, ctrl_idx, meas_idx in candidates:
        if ctrl_idx in used_ctrl or meas_idx in used_meas:
            continue
        used_ctrl.add(ctrl_idx)
        used_meas.add(meas_idx)
        pairs.append((ctrl_idx, meas_idx, dist))
    return pairs


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Align TUM trajectory (after base transform + XY swap) to control points."
    )
    parser.add_argument(
        "--controls",
        type=Path,
        default=Path("build/logs/controlpoints_ground.txt"),
        help="Control points file (default: build/logs/controlpoints_ground.txt)",
    )
    parser.add_argument(
        "--traj",
        type=Path,
        default=Path("build/logs/traj_251127_2_static.txt"),
        help="TUM trajectory file (default: build/logs/traj_251127_2_static.txt)",
    )
    parser.add_argument(
        "--gnss-extrinsic",
        type=str,
        default="0.02267,-0.02329,0.09036",
        help="GNSS extrinsic (default: 0.02267,-0.02329,0.09036)",
    )
    parser.add_argument(
        "--gnss-height",
        type=float,
        default=0.27953,
        help="GNSS height in meters (default: 0.27953)",
    )
    parser.add_argument(
        "--yaw-deg",
        type=float,
        default=20.0,
        help="Yaw in degrees for base extrinsic (default: 20.0)",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=0,
        help="Limit the number of rows reported (0 means no limit).",
    )
    parser.add_argument(
        "--pairs",
        type=str,
        default="1:1,3:3,5:5",
        help="Manual matched pairs in ctrl:meas format (1-based), e.g. 1:1,3:5,7:9.",
    )
    parser.add_argument(
        "--match-threshold",
        type=float,
        default=0.6,
        help="Distance threshold for matching transformed measurements to controls (default: 1.0).",
    )
    parser.add_argument(
        "--max-iter",
        type=int,
        default=20,
        help="Maximum iterations for iterative refinement (default: 20).",
    )
    parser.add_argument(
        "--tol",
        type=float,
        default=1e-10,
        help="Convergence tolerance for iterative refinement (default: 1e-10).",
    )
    parser.add_argument(
        "--transformed-out",
        type=Path,
        default=Path("build/logs/meas_trans.txt"),
        help="Output path for transformed measurements (N E H per line).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Optional output path for the report table.",
    )

    args = parser.parse_args()

    ctrls = parse_control_points(args.controls)
    poses = parse_tum_poses(args.traj)
    if not ctrls or not poses:
        raise SystemExit("No valid points loaded from one of the files.")

    base_extrinsic = compute_base_extrinsic(parse_vector(args.gnss_extrinsic), args.gnss_height, args.yaw_deg)
    meas = apply_base_transform(poses, base_extrinsic)

    pairs = parse_pairs(args.pairs, len(ctrls), len(meas))
    if len(pairs) < 3:
        raise SystemExit("Please provide at least 3 matched pairs with --pairs.")

    A_seed = np.stack([meas[meas_idx - 1].pos for _, meas_idx in pairs], axis=0)
    B_seed = np.stack([ctrls[ctrl_idx - 1] for ctrl_idx, _ in pairs], axis=0)
    R_seed, t_seed = kabsch(A_seed, B_seed)

    transformed_all = [R_seed @ pt.pos + t_seed for pt in meas]
    matched = match_pairs_by_distance(transformed_all, ctrls, args.match_threshold)
    if len(matched) < 3:
        raise SystemExit("Not enough matched points within threshold to compute a transform.")

    A = np.stack([meas[meas_idx - 1].pos for _, meas_idx, _ in matched], axis=0)
    B = np.stack([ctrls[ctrl_idx - 1] for ctrl_idx, _, _ in matched], axis=0)
    R_init, t_init = kabsch(A, B)
    R, t, iters, final_cost = refine_transform(A, B, R_init, t_init, args.max_iter, args.tol)

    transformed_out = args.transformed_out
    write_transformed_points(meas, R, t, transformed_out)

    matched_by_meas_idx = {meas_idx: ctrl_idx for ctrl_idx, meas_idx, _ in matched}
    report_rows: List[ReportRow] = []

    lines: List[str] = []
    header = (
        "Timestamp      | Ctrl_N   | Ctrl_E   | Ctrl_H   | Trans_N  | Trans_E  | Trans_H  "
        "| dN      | dE      | dH      | Dist"
    )
    sep = (
        "---------------+----------+----------+----------+----------+----------+----------"
        "+---------+---------+---------+---------"
    )
    lines.extend([header, sep])

    distances: List[float] = []
    for meas_idx, pt in enumerate(meas, 1):
        transformed = R @ pt.pos + t
        ctrl_idx = matched_by_meas_idx.get(meas_idx)
        if ctrl_idx is None:
            report_rows.append(ReportRow(ts=pt.ts, transformed=transformed))
            continue

        ctrl = ctrls[ctrl_idx - 1]
        diff = transformed - ctrl
        dist = math.sqrt(float(diff[0] ** 2 + diff[1] ** 2 + diff[2] ** 2))
        distances.append(dist)
        report_rows.append(ReportRow(ts=pt.ts, transformed=transformed, ctrl=ctrl, diff=diff, dist=dist))

    report_rows.sort(key=lambda row: row.ts)
    report_count = len(report_rows) if args.limit <= 0 else min(len(report_rows), args.limit)

    for row in report_rows[:report_count]:
        ctrl = row.ctrl
        diff = row.diff
        transformed = row.transformed
        lines.append(
            f"{row.ts:13.6f} | "
            f"{format_optional(None if ctrl is None else float(ctrl[0]))} | "
            f"{format_optional(None if ctrl is None else float(ctrl[1]))} | "
            f"{format_optional(None if ctrl is None else float(ctrl[2]))} | "
            f"{transformed[0]:8.4f} | {transformed[1]:8.4f} | {transformed[2]:8.4f} | "
            f"{format_optional(None if diff is None else float(diff[0]), width=7)} | "
            f"{format_optional(None if diff is None else float(diff[1]), width=7)} | "
            f"{format_optional(None if diff is None else float(diff[2]), width=7)} | "
            f"{format_optional(row.dist, width=7)}"
        )

    mean_dist, rms_dist, max_dist = compute_stats(distances)
    lines.append("")
    lines.append("Base extrinsic:")
    lines.append(f"{base_extrinsic}")
    lines.append("")
    lines.append(f"Initial pairs: {len(pairs)}")
    lines.append(f"Matched pairs (threshold {args.match_threshold:.3f}): {len(matched)}")
    lines.append(f"Transformed output: {transformed_out}")
    lines.append("")
    lines.append("Transform:")
    lines.append("R =")
    lines.append(str(R))
    lines.append(f"t = {t}")
    lines.append("")
    lines.append(f"Refinement iterations: {iters}")
    lines.append(f"Final cost: {final_cost:.6e}")
    lines.append("")
    lines.append(f"Mean 3D distance: {mean_dist:.4f} m")
    lines.append(f"RMS  3D distance: {rms_dist:.4f} m")
    lines.append(f"Max  3D distance: {max_dist:.4f} m")

    if report_count < len(report_rows):
        lines.append(f"Reported first {report_count} of {len(report_rows)} transformed measurements.")

    report = "\n".join(lines) + "\n"
    if args.output:
        args.output.write_text(report, encoding="utf-8")
        print(f"Wrote report to {args.output}")
    else:
        print(report, end="")

    print(f"Wrote transformed measurements to {transformed_out}")


if __name__ == "__main__":
    main()
