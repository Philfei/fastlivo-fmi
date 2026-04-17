#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
读取轨迹文件，支持：
1) TUM 格式:
   timestamp tx ty tz qx qy qz qw
2) xyz/csv 格式:
   x,y,z
   或 x y z
   或仅 x,y

只使用 xy 坐标。

功能：
- 前 m 个点拟合第一条直线
- 后 n 个点拟合第二条直线
- 求两条拟合直线交点
- 以交点为起点，分别朝两组点所在方向构造向量
- 计算两个向量夹角（0~180 度）
- 输出点到直线距离误差
- 可选绘图
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np


def _parse_numbers(line: str):
    line = line.strip()
    if not line:
        return None

    if "," in line:
        parts = [p.strip() for p in line.split(",") if p.strip()]
    else:
        parts = line.split()

    if not parts:
        return None

    try:
        nums = [float(p) for p in parts]
    except ValueError:
        return None

    return nums


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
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


def parse_vector(text: str, label: str) -> np.ndarray:
    parts = [p for p in text.replace(",", " ").split() if p]
    if len(parts) != 3:
        raise ValueError(f"{label} 需要 3 个数值。")

    try:
        values = [float(p) for p in parts]
    except ValueError as exc:
        raise ValueError(f"{label} 包含非法数值。") from exc

    return np.array(values, dtype=float)


def transform_trajectory_xy(pos: np.ndarray,
                            rot: np.ndarray,
                            offset: np.ndarray,
                            swap_xy: bool) -> np.ndarray:
    compensated = pos + rot @ offset
    if swap_xy:
        return np.array([compensated[1], compensated[0]], dtype=float)
    return compensated[:2].copy()


def load_xy_auto(file_path: str,
                 offset: np.ndarray = None,
                 swap_xy: bool = True) -> np.ndarray:
    """
    自动识别并读取 xy 坐标。
    支持：
    - TUM: timestamp tx ty tz qx qy qz qw
    - xyz: x,y,z 或 x y z
    - xy: x,y 或 x y
    """
    points = []
    warned_identity_rotation = False
    warned_non_tum_offset = False

    if offset is None:
        offset = np.zeros(3, dtype=float)
    else:
        offset = np.asarray(offset, dtype=float)
        if offset.shape != (3,):
            raise ValueError("offset 必须是 3 维向量。")

    use_offset = bool(np.linalg.norm(offset) > 0.0)

    with open(file_path, "r", encoding="utf-8") as f:
        for line_num, raw_line in enumerate(f, start=1):
            line = raw_line.strip()

            if not line or line.startswith("#"):
                continue

            nums = _parse_numbers(line)
            if nums is None:
                raise ValueError(f"第 {line_num} 行无法解析为数值:\n{raw_line}")

            if len(nums) >= 8:
                # TUM: timestamp tx ty tz qx qy qz qw
                pos = np.array(nums[1:4], dtype=float)
                rot = quat_to_rot(nums[4], nums[5], nums[6], nums[7])
                xy = transform_trajectory_xy(pos, rot, offset, swap_xy)
                x, y = xy[0], xy[1]
            elif len(nums) >= 4:
                # timestamp x y z
                pos = np.array(nums[1:4], dtype=float)
                if use_offset and not warned_identity_rotation:
                    print(
                        "警告：检测到无四元数的时间戳轨迹，offset 将按单位旋转直接补偿。",
                        file=sys.stderr,
                    )
                    warned_identity_rotation = True
                xy = transform_trajectory_xy(pos, np.eye(3), offset, swap_xy)
                x, y = xy[0], xy[1]
            elif len(nums) >= 3:
                # xyz
                if use_offset and not warned_non_tum_offset:
                    print(
                        "警告：当前输入不是 TUM/时间戳轨迹，offset 仅对轨迹位姿生效，"
                        "xyz/xy 输入将忽略补偿。",
                        file=sys.stderr,
                    )
                    warned_non_tum_offset = True
                x, y = nums[0], nums[1]
            elif len(nums) >= 2:
                # xy
                if use_offset and not warned_non_tum_offset:
                    print(
                        "警告：当前输入不是 TUM/时间戳轨迹，offset 仅对轨迹位姿生效，"
                        "xyz/xy 输入将忽略补偿。",
                        file=sys.stderr,
                    )
                    warned_non_tum_offset = True
                x, y = nums[0], nums[1]
            else:
                raise ValueError(f"第 {line_num} 行字段数不足，无法提取 xy:\n{raw_line}")

            points.append([x, y])

    if not points:
        raise ValueError("文件中未读取到任何有效点。")

    return np.asarray(points, dtype=float)


def fit_line_pca(points: np.ndarray):
    """
    PCA / 总最小二乘拟合二维直线。
    返回：
        centroid: 直线上的中心点
        direction: 单位方向向量
    """
    if len(points) < 2:
        raise ValueError("拟合直线至少需要 2 个点。")

    centroid = points.mean(axis=0)
    centered = points - centroid
    cov = centered.T @ centered

    eigvals, eigvecs = np.linalg.eigh(cov)
    direction = eigvecs[:, np.argmax(eigvals)]
    direction = direction / np.linalg.norm(direction)

    return centroid, direction


def line_general_form(point: np.ndarray, direction: np.ndarray):
    """
    点向式转一般式:
        a x + b y + c = 0
    """
    dx, dy = direction
    x0, y0 = point

    a = -dy
    b = dx
    c = -(a * x0 + b * y0)

    return np.array([a, b, c], dtype=float)


def intersect_lines(line1: np.ndarray, line2: np.ndarray) -> np.ndarray:
    """
    求两条一般式直线交点。
    line = [a, b, c], 表示 a x + b y + c = 0
    """
    a1, b1, c1 = line1
    a2, b2, c2 = line2

    A = np.array([[a1, b1], [a2, b2]], dtype=float)
    b = np.array([-c1, -c2], dtype=float)

    det = np.linalg.det(A)
    if abs(det) < 1e-12:
        raise ValueError("两条拟合直线几乎平行，无法求交点。")

    return np.linalg.solve(A, b)


def orient_from_intersection(intersection: np.ndarray,
                             direction: np.ndarray,
                             points: np.ndarray) -> np.ndarray:
    """
    以交点为起点，确定直线方向朝向“该组点所在的一侧”。
    """
    rel = points - intersection
    proj = rel @ direction
    mean_proj = np.mean(proj)

    if abs(mean_proj) < 1e-12:
        idx = np.argmax(np.abs(proj))
        mean_proj = proj[idx]

    if mean_proj < 0:
        direction = -direction

    return direction / np.linalg.norm(direction)


def angle_between_vectors_0_180(v1: np.ndarray, v2: np.ndarray) -> float:
    v1 = v1 / np.linalg.norm(v1)
    v2 = v2 / np.linalg.norm(v2)

    dot = float(np.clip(np.dot(v1, v2), -1.0, 1.0))
    return math.degrees(math.acos(dot))


def direction_angle_deg(v: np.ndarray) -> float:
    return math.degrees(math.atan2(v[1], v[0]))


def point_to_line_distance(points: np.ndarray, line: np.ndarray) -> np.ndarray:
    """
    计算每个点到直线的垂距。
    line = [a,b,c], 表示 a x + b y + c = 0
    """
    a, b, c = line
    denom = math.hypot(a, b)
    dists = np.abs(points[:, 0] * a + points[:, 1] * b + c) / denom
    return dists


def error_stats(dists: np.ndarray):
    return {
        "mean": float(np.mean(dists)),
        "max": float(np.max(dists)),
        "rmse": float(np.sqrt(np.mean(dists ** 2))),
    }


def line_segment_for_plot(point: np.ndarray,
                          direction: np.ndarray,
                          ref_points: np.ndarray,
                          scale: float = 1.2):
    """
    为绘图生成一段足够长的拟合直线线段。
    """
    proj = (ref_points - point) @ direction
    lo = proj.min()
    hi = proj.max()
    span = hi - lo
    if span < 1e-9:
        span = 1.0

    lo -= scale * span
    hi += scale * span

    p1 = point + lo * direction
    p2 = point + hi * direction
    return np.vstack([p1, p2])


def maybe_plot(all_points: np.ndarray,
               first_pts: np.ndarray,
               last_pts: np.ndarray,
               c1: np.ndarray,
               d1: np.ndarray,
               c2: np.ndarray,
               d2: np.ndarray,
               inter: np.ndarray,
               v1: np.ndarray,
               v2: np.ndarray,
               out_path: str = None):
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8, 7))

    # 全部点
    ax.scatter(all_points[:, 0], all_points[:, 1], s=35, label="All points")

    # 前 m 点、后 n 点高亮
    ax.scatter(first_pts[:, 0], first_pts[:, 1], s=55, marker="o", label="First m points")
    ax.scatter(last_pts[:, 0], last_pts[:, 1], s=55, marker="s", label="Last n points")

    # 拟合直线
    seg1 = line_segment_for_plot(c1, d1, first_pts)
    seg2 = line_segment_for_plot(c2, d2, last_pts)
    ax.plot(seg1[:, 0], seg1[:, 1], linewidth=2.0, label="Fitted line 1")
    ax.plot(seg2[:, 0], seg2[:, 1], linewidth=2.0, label="Fitted line 2")

    # 交点
    ax.scatter(inter[0], inter[1], s=90, marker="x", label="Intersection")
    ax.text(inter[0], inter[1], "  I", fontsize=11)

    # 方向向量
    arrow_len_1 = max(np.linalg.norm(first_pts[-1] - first_pts[0]), 1.0) * 0.35
    arrow_len_2 = max(np.linalg.norm(last_pts[-1] - last_pts[0]), 1.0) * 0.35

    ax.annotate(
        "",
        xy=inter + arrow_len_1 * v1,
        xytext=inter,
        arrowprops=dict(arrowstyle="->", lw=2)
    )
    ax.annotate(
        "",
        xy=inter + arrow_len_2 * v2,
        xytext=inter,
        arrowprops=dict(arrowstyle="->", lw=2)
    )

    ax.text(*(inter + arrow_len_1 * v1 + np.array([0.02, 0.02])), "v1", fontsize=11)
    ax.text(*(inter + arrow_len_2 * v2 + np.array([0.02, 0.02])), "v2", fontsize=11)

    # 点编号
    for i, p in enumerate(all_points, start=1):
        ax.text(p[0] + 0.02, p[1] + 0.02, str(i), fontsize=9)

    ax.set_title("Fitted lines, points, intersection and direction vectors")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.axis("equal")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best")

    plt.tight_layout()

    if out_path:
        plt.savefig(out_path, dpi=220, bbox_inches="tight")
        print(f"[绘图已保存] {out_path}")

    plt.show()


def main():
    parser = argparse.ArgumentParser(
        description=(
            "读取轨迹文件（支持 TUM / xyz-csv），"
            "拟合前 m 个点和后 n 个点两条直线，"
            "按交点出发的两向量计算夹角，并输出点到直线的拟合误差。"
        )
    )
    parser.add_argument("input_file", type=str, help="输入轨迹文件路径")
    parser.add_argument("--m", type=int, required=True, help="前 m 个点")
    parser.add_argument("--n", type=int, required=True, help="后 n 个点")
    parser.add_argument(
        "--offset",
        type=str,
        default="0.01021,0.001666,0.205",
        help="位姿补偿向量 v，按 p' = p + R * v 计算，默认与 align_controlpoints_with_offset.py 一致。",
    )
    parser.add_argument(
        "--no-swap-xy",
        action="store_true",
        help="补偿后不交换 XY。默认行为与 align_controlpoints_with_offset.py 一致，会交换 XY。",
    )
    parser.add_argument("--plot", action="store_true", help="绘图显示结果")
    parser.add_argument("--save-plot", type=str, default="", help="保存绘图到文件，例如 result.png")

    args = parser.parse_args()

    path = Path(args.input_file)
    if not path.exists():
        print(f"错误：文件不存在: {path}", file=sys.stderr)
        sys.exit(1)

    if args.m < 2 or args.n < 2:
        print("错误：m 和 n 都必须至少为 2。", file=sys.stderr)
        sys.exit(1)

    try:
        offset = parse_vector(args.offset, "offset")
        points = load_xy_auto(
            str(path),
            offset=offset,
            swap_xy=not args.no_swap_xy,
        )
    except Exception as e:
        print(f"读取失败：{e}", file=sys.stderr)
        sys.exit(1)

    total = len(points)
    if args.m + args.n > total:
        print(
            f"错误：前 m 个点与后 n 个点总数超过文件总点数。"
            f" total={total}, m={args.m}, n={args.n}",
            file=sys.stderr,
        )
        sys.exit(1)

    first_pts = points[:args.m]
    last_pts = points[-args.n:]

    try:
        c1, d1 = fit_line_pca(first_pts)
        c2, d2 = fit_line_pca(last_pts)

        line1 = line_general_form(c1, d1)
        line2 = line_general_form(c2, d2)

        inter = intersect_lines(line1, line2)

        v1 = orient_from_intersection(inter, d1, first_pts)
        v2 = orient_from_intersection(inter, d2, last_pts)

        angle = angle_between_vectors_0_180(v1, v2)

        dist1 = point_to_line_distance(first_pts, line1)
        dist2 = point_to_line_distance(last_pts, line2)

        stats1 = error_stats(dist1)
        stats2 = error_stats(dist2)

    except Exception as e:
        print(f"计算失败：{e}", file=sys.stderr)
        sys.exit(1)

    a1, b1, c1_ = line1
    a2, b2, c2_ = line2

    print("=" * 72)
    print("两条拟合直线交点向量夹角计算结果")
    print("=" * 72)
    print(f"总点数: {total}")
    print(f"前 m 个点: m = {args.m}")
    print(f"后 n 个点: n = {args.n}")
    print(f"补偿 offset: ({offset[0]:.6f}, {offset[1]:.6f}, {offset[2]:.6f})")
    print(f"补偿后交换 XY: {'否' if args.no_swap_xy else '是'}")
    print()

    print("[第一条直线：前 m 个点拟合]")
    print(f"中心点: ({c1[0]:.6f}, {c1[1]:.6f})")
    print(f"方向向量(未定向): ({d1[0]:.6f}, {d1[1]:.6f})")
    print(f"一般式: {a1:.6f} * x + {b1:.6f} * y + {c1_:.6f} = 0")
    print("点到直线距离误差:")
    for i, d in enumerate(dist1, start=1):
        print(f"  前组点 {i:>2d}: {d:.6f}")
    print(f"  mean = {stats1['mean']:.6f}")
    print(f"  max  = {stats1['max']:.6f}")
    print(f"  rmse = {stats1['rmse']:.6f}")
    print()

    print("[第二条直线：后 n 个点拟合]")
    print(f"中心点: ({c2[0]:.6f}, {c2[1]:.6f})")
    print(f"方向向量(未定向): ({d2[0]:.6f}, {d2[1]:.6f})")
    print(f"一般式: {a2:.6f} * x + {b2:.6f} * y + {c2_:.6f} = 0")
    print("点到直线距离误差:")
    for i, d in enumerate(dist2, start=1):
        print(f"  后组点 {i:>2d}: {d:.6f}")
    print(f"  mean = {stats2['mean']:.6f}")
    print(f"  max  = {stats2['max']:.6f}")
    print(f"  rmse = {stats2['rmse']:.6f}")
    print()

    print("[交点]")
    print(f"交点: ({inter[0]:.6f}, {inter[1]:.6f})")
    print()

    print("[以交点为起点、朝点所在方向构造的向量]")
    print(f"向量1: ({v1[0]:.6f}, {v1[1]:.6f})")
    print(f"向量1方向角: {direction_angle_deg(v1):.6f} deg")
    print(f"向量2: ({v2[0]:.6f}, {v2[1]:.6f})")
    print(f"向量2方向角: {direction_angle_deg(v2):.6f} deg")
    print()

    print("[结果]")
    print(f"夹角(0~180 deg): {angle:.6f}")
    print("=" * 72)

    if args.plot or args.save_plot:
        maybe_plot(
            all_points=points,
            first_pts=first_pts,
            last_pts=last_pts,
            c1=c1,
            d1=d1,
            c2=c2,
            d2=d2,
            inter=inter,
            v1=v1,
            v2=v2,
            out_path=args.save_plot if args.save_plot else None,
        )


if __name__ == "__main__":
    main()
