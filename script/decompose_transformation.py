#!/usr/bin/env python3
import argparse
import re
import sys
from pathlib import Path

import numpy as np


def Rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=np.float64)


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=np.float64)


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)


def axis_angle_to_R(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=np.float64)
    norm = np.linalg.norm(axis)
    if norm == 0.0:
        return np.eye(3, dtype=np.float64)
    axis = axis / norm
    x, y, z = axis
    c = np.cos(angle)
    s = np.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ],
        dtype=np.float64,
    )


def parse_icp_data(text: str) -> np.ndarray:
    cleaned = re.sub(r"\[\s*\d{1,2}:\d{2}:\d{2}(?:\.\d+)?\s*\]", " ", text)
    numbers = re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", cleaned)
    values = [float(v) for v in numbers]
    if len(values) == 16:
        return np.array(values, dtype=np.float64).reshape(4, 4)
    if len(values) == 12:
        mat = np.array(values, dtype=np.float64).reshape(3, 4)
        return np.vstack([mat, np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)])
    if len(values) == 9:
        mat = np.array(values, dtype=np.float64).reshape(3, 3)
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = mat
        return T
    raise ValueError(f"Unsupported ICP data format: got {len(values)} numbers.")

def euler_zyx_from_R(R: np.ndarray):
    """
    Decompose R as: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    Returns (roll, pitch, yaw) in radians.
    """
    # Numerical safety
    if R.shape != (3, 3):
        raise ValueError("R must be 3x3")

    # pitch = asin(-R[2,0]) for ZYX
    # Use clip to avoid tiny numerical issues outside [-1,1]
    s = np.clip(-R[2, 0], -1.0, 1.0)
    pitch = np.arcsin(s)

    # Check gimbal lock (cos(pitch) ~ 0)
    cp = np.cos(pitch)
    eps = 1e-12
    if abs(cp) > eps:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw  = np.arctan2(R[1, 0], R[0, 0])
    else:
        # Gimbal lock: pitch ~= +-90 deg
        # yaw and roll are coupled; choose roll = 0, solve yaw from other terms
        roll = 0.0
        yaw = np.arctan2(-R[0, 1], R[1, 1])

    return roll, pitch, yaw


def yaw_tilt_from_R(R: np.ndarray):
    """
    Decompose R as: R = Rz(yaw) @ R_h(tilt, axis in XY plane).
    Returns (yaw, tilt, horizontal_axis).
    """
    if R.shape != (3, 3):
        raise ValueError("R must be 3x3")

    yaw = np.arctan2(R[1, 0], R[0, 0])
    R_no_yaw = Rz(-yaw) @ R

    z_axis = R_no_yaw[:, 2]
    horiz_norm = np.linalg.norm(z_axis[:2])
    tilt = np.arctan2(horiz_norm, z_axis[2])

    eps = 1e-12
    if horiz_norm < eps:
        axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        axis = np.array([-z_axis[1], z_axis[0], 0.0], dtype=np.float64) / horiz_norm

    return yaw, tilt, axis


def main():
    parser = argparse.ArgumentParser(description="Decompose ICP transformation matrix.")
    parser.add_argument("--icp", type=str, help="ICP data string (16/12/9 numbers).")
    parser.add_argument("--icp-file", type=Path, help="Text file containing ICP data.")
    args = parser.parse_args()

    icp_data = '''[17:15:05] 0.999999701977 0.000494721404 0.000568756310 -0.009897089563
-0.000494446373 0.999999761581 -0.000483518757 0.001658637426
-0.000568995427 0.000483237411 0.999999701977 0.004167944193
0.000000000000 0.000000000000 0.000000000000 1.000000000000'''

    icp_text = None
    if args.icp_file is not None:
        icp_text = args.icp_file.read_text(encoding="utf-8")
    elif args.icp is not None:
        icp_text = args.icp
    elif icp_data.strip():
        icp_text = icp_data
    elif not sys.stdin.isatty():
        icp_text = sys.stdin.read()

    if not icp_text:
        raise SystemExit("No ICP data provided. Use --icp, --icp-file, or paste into icp_data.")

    T = parse_icp_data(icp_text)


    # ----- split R, t -----
    R = T[:3, :3]
    t = T[:3, 3]

    # ----- Euler ZYX (yaw-pitch-roll) -----
    roll, pitch, yaw = euler_zyx_from_R(R)

    # ----- prints -----
    np.set_printoptions(precision=12, suppress=False)

    print("R =\n", R)
    print("\nt =\n", t.reshape(3, 1))

    print("\nEuler angles (ZYX, R = Rz(yaw)*Ry(pitch)*Rx(roll)):")
    print(f"roll  (x): {roll:.15f} rad  = {np.degrees(roll):.15f} deg")
    print(f"pitch (y): {pitch:.15f} rad  = {np.degrees(pitch):.15f} deg")
    print(f"yaw   (z): {yaw:.15f} rad  = {np.degrees(yaw):.15f} deg")

    yaw2, tilt, axis = yaw_tilt_from_R(R)
    print("\nYaw + horizontal-tilt decomposition (R = Rz(yaw) * R_h(tilt)):")
    print(f"yaw   (z): {yaw2:.15f} rad  = {np.degrees(yaw2):.15f} deg")
    print(f"tilt (h): {tilt:.15f} rad  = {np.degrees(tilt):.15f} deg")
    print(f"h-axis  : [{axis[0]:.6f}, {axis[1]:.6f}, {axis[2]:.6f}]")

    # ----- optional: verify reconstruction -----
    R_rec = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    err = np.linalg.norm(R_rec - R)
    print(f"\nReconstruction |R_rec - R|_F = {err:.3e}")

    R_rec2 = Rz(yaw2) @ axis_angle_to_R(axis, tilt)
    err2 = np.linalg.norm(R_rec2 - R)
    print(f"Reconstruction |Rz*Rh - R|_F = {err2:.3e}")

if __name__ == "__main__":
    main()
