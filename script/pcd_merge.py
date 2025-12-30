#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Merge per-frame PCDs under logs/pcd using poses.txt and lidar-imu extrinsics.
- Reads poses.txt (TUM format: ts x y z qx qy qz qw)
- Applies extrinsic R,T to transform lidar points to world frame
- Merges all point clouds, downsamples with voxel size 0.05, saves merged.pcd
"""

import argparse
import glob
import os
from pathlib import Path
from typing import List, Tuple

import numpy as np
import open3d as o3d
import yaml


def ts_str_to_ns(ts_str: str) -> int:
    ts_str = ts_str.strip()
    if not ts_str:
        raise ValueError("empty timestamp")
    sign = -1 if ts_str.startswith("-") else 1
    if sign < 0:
        ts_str = ts_str[1:]
    if "." in ts_str:
        sec_str, frac_str = ts_str.split(".", 1)
    else:
        sec_str, frac_str = ts_str, ""
    if not sec_str:
        sec_str = "0"
    frac_str = (frac_str + "000000000")[:9]
    return sign * (int(sec_str) * 1_000_000_000 + int(frac_str))


def load_poses(pose_path: Path) -> List[Tuple[int, np.ndarray, np.ndarray]]:
    poses = []
    with pose_path.open("r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) != 8:
                continue
            ts_ns = ts_str_to_ns(parts[0])
            pos = np.array([float(parts[1]), float(parts[2]), float(parts[3])], dtype=np.float64)
            q = np.array([float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])], dtype=np.float64)
            poses.append((ts_ns, pos, q))
    return poses


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    qx, qy, qz, qw = q
    return np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def load_extrinsic_from_yaml(cfg_path: Path) -> Tuple[np.ndarray, np.ndarray]:
    if not cfg_path.exists():
        raise FileNotFoundError(f"Config file not found: {cfg_path}")
    with cfg_path.open("r") as f:
        cfg = yaml.safe_load(f)
    extr = cfg.get("extrinsic", {})
    t_vals = extr.get("extrinsic_T", [])
    r_vals = extr.get("extrinsic_R", [])
    if len(t_vals) != 3 or len(r_vals) != 9:
        raise ValueError("extrinsic_T / extrinsic_R missing or invalid in yaml")
    t = np.array(t_vals, dtype=np.float64)
    R = np.array(r_vals, dtype=np.float64).reshape(3, 3)
    return R, t


def transform_cloud(pcd: o3d.geometry.PointCloud, R: np.ndarray, t: np.ndarray) -> o3d.geometry.PointCloud:
    pts = np.asarray(pcd.points)
    if pts.size == 0:
        return pcd
    pts_world = (R @ pts.T).T + t
    pcd_world = o3d.geometry.PointCloud()
    pcd_world.points = o3d.utility.Vector3dVector(pts_world)
    if pcd.has_colors():
        pcd_world.colors = pcd.colors
    if pcd.has_normals():
        pcd_world.normals = pcd.normals
    return pcd_world


def main():
    parser = argparse.ArgumentParser(description="Merge per-frame PCDs using poses and extrinsic.")
    parser.add_argument("--pcd-dir", type=Path, default=Path("../logs/pcd"), help="Directory containing per-frame PCDs and poses.txt")
    parser.add_argument("--pose", type=Path, default=Path("../logs/poses.txt"), help="Path to poses.txt (TUM format: ts x y z qx qy qz qw)")
    parser.add_argument("--config", type=Path, default=Path("../config/mid360test.yaml"), help="YAML config file containing extrinsic")
    parser.add_argument("--voxel", type=float, default=0.2, help="Voxel size for downsampling")
    parser.add_argument("--output", type=Path, default=Path("../logs/merged.pcd"), help="Output merged PCD path")
    args = parser.parse_args()

    pose_path = args.pose
    if not pose_path.exists():
        raise FileNotFoundError(f"poses.txt not found: {pose_path}")
    poses = load_poses(pose_path)
    if not poses:
        raise RuntimeError("No poses loaded.")

    R_extr, t_extr = load_extrinsic_from_yaml(args.config)

    # Map timestamp to pose
    pose_map = {ts_ns: (pos, quat_to_rotmat(q)) for ts_ns, pos, q in poses}

    pcd_files = sorted(glob.glob(str(args.pcd_dir / "*.pcd")))
    merged = o3d.geometry.PointCloud()
    missing_pose = 0

    for pcd_file in pcd_files:
        try:
            ts_ns = ts_str_to_ns(Path(pcd_file).stem)
        except ValueError:
            continue
        if ts_ns not in pose_map:
            missing_pose += 1
            continue

        pos, R_pose = pose_map[ts_ns]
        pcd = o3d.io.read_point_cloud(pcd_file)
        # Apply lidar->imu extrinsic first, then imu/world pose
        pcd = transform_cloud(pcd, R_extr, t_extr)
        pcd = transform_cloud(pcd, R_pose, pos)
        merged += pcd

    if missing_pose:
        print(f"Warning: skipped {missing_pose} frames without pose.")

    if len(merged.points) == 0:
        raise RuntimeError("Merged point cloud is empty.")

    merged = merged.voxel_down_sample(args.voxel)
    o3d.io.write_point_cloud(str(args.output), merged, write_ascii=False, compressed=False, print_progress=True)
    print(f"Saved merged cloud to {args.output} with {len(merged.points)} points.")


if __name__ == "__main__":
    main()
