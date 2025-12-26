#!/usr/bin/env python3

"""
Compute a rigid transform between traj_static points and control points when their orders correspond 1:1.
Tests two load modes (xyz and yxz) for traj_static, keeps the better result, and writes an obs-style report.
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


@dataclass
class MatchRow:
    idx: int
    ts: float
    ctrl: np.ndarray  # shape (3,)
    meas: np.ndarray  # shape (3,)
    dn: float
    de: float
    dh: float
    horiz: float
    dist3d: float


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
                x, y, z = map(float, parts[:3])
            except ValueError:
                print(f"Skipping control line {idx}: could not parse floats")
                continue
            points.append(np.array([x, y, z], dtype=float))
    return points


def parse_traj(path: Path, swap_xy: bool) -> List[TrajPoint]:
    """Parse TUM-style traj file; optionally swap X/Y on load (interpreting columns as y,x,z)."""
    traj: List[TrajPoint] = []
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
            if swap_xy:
                x, y = y, x
            traj.append(TrajPoint(ts=ts, pos=np.array([x, y, z], dtype=float)))
    traj.sort(key=lambda p: p.ts)
    return traj


def kabsch(A: np.ndarray, B: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Compute R,t such that R*A + t ~= B (A,B: Nx3)."""
    if A.shape[0] < 3:
        return np.eye(3), np.zeros(3)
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


def build_matches(traj: Sequence[TrajPoint], ctrls: Sequence[np.ndarray], R: np.ndarray, t: np.ndarray) -> List[MatchRow]:
    count = min(len(traj), len(ctrls))
    rows: List[MatchRow] = []
    for i in range(count):
        meas = R @ traj[i].pos + t
        ctrl = ctrls[i]
        dn = meas[0] - ctrl[0]
        de = meas[1] - ctrl[1]
        dh = meas[2] - ctrl[2]
        horiz = math.hypot(dn, de)
        dist3d = math.sqrt(dn * dn + de * de + dh * dh)
        rows.append(
            MatchRow(
                idx=i,
                ts=traj[i].ts,
                ctrl=ctrl,
                meas=meas,
                dn=dn,
                de=de,
                dh=dh,
                horiz=horiz,
                dist3d=dist3d,
            )
        )
    return rows


def summarize(rows: List[MatchRow]) -> dict:
    if not rows:
        return {
            "count": 0,
            "mean3d": None,
            "rms3d": None,
            "min3d": None,
            "max3d": None,
            "mean_dn": None,
            "mean_de": None,
            "mean_horiz": None,
            "mean_dh": None,
        }
    dists = [r.dist3d for r in rows]
    dn_abs = [abs(r.dn) for r in rows]
    de_abs = [abs(r.de) for r in rows]
    dh_abs = [abs(r.dh) for r in rows]
    horiz = [r.horiz for r in rows]
    rms3d = math.sqrt(sum(d * d for d in dists) / len(dists))
    return {
        "count": len(rows),
        "mean3d": float(np.mean(dists)),
        "rms3d": float(rms3d),
        "min3d": float(min(dists)),
        "max3d": float(max(dists)),
        "mean_dn": float(np.mean(dn_abs)),
        "mean_de": float(np.mean(de_abs)),
        "mean_horiz": float(np.mean(horiz)),
        "mean_dh": float(np.mean(dh_abs)),
    }


def format_row(row: MatchRow) -> str:
    return (
        f"{row.idx:<11} | {row.ctrl[0]:7.3f} | {row.ctrl[1]:6.3f} | {row.ctrl[2]:7.3f} | "
        f"{row.meas[0]:7.3f} | {row.meas[1]:6.3f} | {row.meas[2]:7.3f} | "
        f"{row.ts:14.3f} | {row.dn:6.3f} | {row.de:6.3f} | {row.horiz:11.3f} | {row.dh:5.3f} | {row.dist3d:6.3f}"
    )


def write_report(path: Path, rows: List[MatchRow], ctrls: Sequence[np.ndarray], used_swap: bool) -> None:
    lines: List[str] = []
    header = (
        "Point Index | Ctrl_N  | Ctrl_E | Ctrl_H  | Meas_N  | Meas_E | Meas_H  | Timestamp      "
        "| ΔN     | ΔE     | Horiz Err | ΔH    | 3D Dist"
    )
    sep = (
        "------------+---------+--------+---------+---------+--------+---------+----------------"
        "+--------+--------+-----------+-------+--------"
    )
    lines.extend([header, sep])
    for row in rows:
        lines.append(format_row(row))

    # Unmatched control points, if any
    for _ in range(len(rows), len(ctrls)):
        lines.append(
            f"{'-':<11} | {ctrls[_][0]:7.3f} | {ctrls[_][1]:6.3f} | {ctrls[_][2]:7.3f} | "
            f"{'-':>7} | {'-':>6} | {'-':>7} | {'-':>14} | {'-':>6} | {'-':>6} | {'-':>11} | {'-':>5} | {'-':>6}"
        )

    lines.append("")
    lines.append("Summary Statistics:")
    stats = summarize(rows)
    lines.append(f"  Count: {stats['count']}")
    if stats["count"] > 0:
        lines.append(f"  Mean 3D distance: {stats['mean3d']:.3f} m")
        lines.append(f"  RMS 3D distance: {stats['rms3d']:.3f} m")
        lines.append(f"  Min/Max 3D distance: {stats['min3d']:.3f} / {stats['max3d']:.3f} m")
        lines.append(f"  Mean |ΔN|: {stats['mean_dn']:.3f} m")
        lines.append(f"  Mean |ΔE|: {stats['mean_de']:.3f} m")
        lines.append(f"  Mean horizontal error: {stats['mean_horiz']:.3f} m")
        lines.append(f"  Mean |ΔH|: {stats['mean_dh']:.3f} m")
    lines.append(f"  Used XY swap: {'yes' if used_swap else 'no'}")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_transformed(traj: Sequence[TrajPoint], R: np.ndarray, t: np.ndarray, path: Path) -> None:
    """Save transformed measurements in TUM format (ts x y z qx qy qz qw) using unit quaternion."""
    lines: List[str] = []
    for tp in traj:
        pos = R @ tp.pos + t
        lines.append(
            f"{tp.ts:.6f} {pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f} 0 0 0 1"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def evaluate(traj: List[TrajPoint], ctrls: List[np.ndarray]) -> Tuple[np.ndarray, np.ndarray, List[MatchRow]]:
    if not traj or not ctrls:
        return np.eye(3), np.zeros(3), []
    count = min(len(traj), len(ctrls))
    A = np.stack([traj[i].pos for i in range(count)], axis=0)
    B = np.stack([ctrls[i] for i in range(count)], axis=0)
    R, t = kabsch(A, B)
    rows = build_matches(traj[:count], ctrls[:count], R, t)
    return R, t, rows


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compute rigid transform with ordered one-to-one traj_static and control points."
    )
    parser.add_argument(
        "-t",
        "--traj",
        type=Path,
        default=Path("build/logs/traj_static.txt"),
        help="Path to traj_static file (default: build/logs/traj_static.txt)",
    )
    parser.add_argument(
        "-c",
        "--controls",
        type=Path,
        default=Path("build/logs/controlpoints_ground.txt"),
        help="Path to control points file (default: build/logs/controlpoints_ground.txt)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="Output report path (default: <traj_dir>/<traj_stem>_obs.txt)",
    )
    parser.add_argument(
        "--transformed-out",
        type=Path,
        help="Output path for transformed measurements (TUM format ts x y z qx qy qz qw). "
        "Default: <traj_dir>/<traj_stem>_transformed.txt",
    )
    args = parser.parse_args()

    traj_xyz = parse_traj(args.traj, swap_xy=False)
    traj_yxz = parse_traj(args.traj, swap_xy=True)
    ctrls = parse_control_points(args.controls)

    if not traj_xyz or not ctrls:
        raise SystemExit("No points loaded from traj or control file.")

    R_xyz, t_xyz, rows_xyz = evaluate(traj_xyz, ctrls)
    R_yxz, t_yxz, rows_yxz = evaluate(traj_yxz, ctrls)

    def score(rows: List[MatchRow]) -> float:
        return summarize(rows)["mean3d"] if rows else float("inf")

    mean_xyz = score(rows_xyz)
    mean_yxz = score(rows_yxz)

    if mean_yxz < mean_xyz:
        R, t, rows, used_swap = R_yxz, t_yxz, rows_yxz, True
    else:
        R, t, rows, used_swap = R_xyz, t_xyz, rows_xyz, False

    output = args.output if args.output else args.traj.with_name(f"{args.traj.stem}_obs.txt")
    write_report(output, rows, ctrls, used_swap)

    transformed_out = (
        args.transformed_out if args.transformed_out else args.traj.with_name(f"{args.traj.stem}_transformed.txt")
    )
    write_transformed(traj_yxz if used_swap else traj_xyz, R, t, transformed_out)

    print(f"Wrote report with {len(rows)} matched point(s) to {output}")
    print("Estimated transform:")
    print("R =")
    print(R)
    print("t =", t)
    print(f"Mean 3D error: {score(rows):.3f} m (XY swap used: {used_swap})")
    print(f"Transformed measurements saved to {transformed_out}")


if __name__ == "__main__":
    main()
