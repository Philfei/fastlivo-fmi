#!/usr/bin/env python3
"""
Match control points and measurement points by nearest distance, report errors,
and draw an XY scatter plot using different colors for control points and
measurement points.
"""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
from matplotlib.backends import BackendFilter, backend_registry
import numpy as np


@dataclass(frozen=True)
class MatchedPair:
    control_index: int
    measurement_index: int
    control: np.ndarray
    measurement: np.ndarray


@dataclass(frozen=True)
class ErrorRow:
    control_index: int
    measurement_index: int
    control: np.ndarray
    measurement: np.ndarray
    delta: np.ndarray
    distance: float


def parse_points_file(path: Path) -> List[np.ndarray]:
    points: List[np.ndarray] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line_no, raw_line in enumerate(handle, 1):
            stripped = raw_line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.replace(",", " ").split()
            if len(parts) < 3:
                print(f"Skipping line {line_no} in {path}: expected at least 3 columns.")
                continue
            try:
                x, y, z = map(float, parts[:3])
            except ValueError:
                print(f"Skipping line {line_no} in {path}: invalid float values.")
                continue
            points.append(np.array([y, x, z], dtype=float))
    return points


def match_nearest_unique_pairs(
    controls: Sequence[np.ndarray],
    measurements: Sequence[np.ndarray],
) -> List[MatchedPair]:
    if not controls or not measurements:
        return []

    candidates: List[tuple[float, int, int]] = []
    for control_idx, control in enumerate(controls, 1):
        for measurement_idx, measurement in enumerate(measurements, 1):
            distance = float(np.linalg.norm(measurement - control))
            candidates.append((distance, control_idx, measurement_idx))

    candidates.sort(key=lambda item: item[0])
    used_controls: set[int] = set()
    used_measurements: set[int] = set()
    matched: List[MatchedPair] = []

    for _, control_idx, measurement_idx in candidates:
        if control_idx in used_controls or measurement_idx in used_measurements:
            continue
        used_controls.add(control_idx)
        used_measurements.add(measurement_idx)
        matched.append(
            MatchedPair(
                control_index=control_idx,
                measurement_index=measurement_idx,
                control=controls[control_idx - 1],
                measurement=measurements[measurement_idx - 1],
            )
        )
        if len(matched) == min(len(controls), len(measurements)):
            break

    matched.sort(key=lambda pair: pair.control_index)
    return matched


def compute_error_rows(matched_pairs: Sequence[MatchedPair]) -> List[ErrorRow]:
    rows: List[ErrorRow] = []
    for pair in matched_pairs:
        delta = pair.measurement - pair.control
        rows.append(
            ErrorRow(
                control_index=pair.control_index,
                measurement_index=pair.measurement_index,
                control=pair.control,
                measurement=pair.measurement,
                delta=delta,
                distance=float(np.linalg.norm(delta)),
            )
        )
    return rows


def compute_stats(rows: Sequence[ErrorRow]) -> tuple[float, float, float]:
    if not rows:
        return 0.0, 0.0, 0.0
    distances = np.array([row.distance for row in rows], dtype=float)
    mean_dist = float(np.mean(distances))
    rms_dist = math.sqrt(float(np.mean(np.square(distances))))
    max_dist = float(np.max(distances))
    return mean_dist, rms_dist, max_dist


def format_report(rows: Sequence[ErrorRow]) -> str:
    header = (
        "Pair | Ctrl | Meas | Ctrl_X   | Ctrl_Y   | Ctrl_Z   | Meas_X   | Meas_Y   | Meas_Z   "
        "| dX       | dY       | dZ       | Dist"
    )
    sep = (
        "-----+------+------+-" + "-" * 8 + "+-" + "-" * 8 + "+-" + "-" * 8 + "+-" + "-" * 8
        + "+-" + "-" * 8 + "+-" + "-" * 8 + "+-" + "-" * 9 + "+-" + "-" * 9 + "+-" + "-" * 9
        + "+-" + "-" * 8
    )
    lines = [header, sep]
    for pair_idx, row in enumerate(rows, 1):
        lines.append(
            f"{pair_idx:>4d} | "
            f"{row.control_index:>4d} | "
            f"{row.measurement_index:>4d} | "
            f"{row.control[0]:>8.3f} | {row.control[1]:>8.3f} | {row.control[2]:>8.3f} | "
            f"{row.measurement[0]:>8.3f} | {row.measurement[1]:>8.3f} | {row.measurement[2]:>8.3f} | "
            f"{row.delta[0]:>8.3f} | {row.delta[1]:>8.3f} | {row.delta[2]:>8.3f} | "
            f"{row.distance:>8.3f}"
        )

    mean_dist, rms_dist, max_dist = compute_stats(rows)
    lines.append("")
    lines.append(f"Matched pairs: {len(rows)}")
    lines.append(f"Mean distance: {mean_dist:.6f}")
    lines.append(f"RMS distance:  {rms_dist:.6f}")
    lines.append(f"Max distance:  {max_dist:.6f}")
    return "\n".join(lines)


def configure_matplotlib_backend(show_plt: bool) -> None:
    if not show_plt:
        matplotlib.use("Agg")
        return
    if os.environ.get("MPLBACKEND"):
        return
    if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
        return
    print("Warning: --show-plt requested but no display detected; using Agg backend.")
    matplotlib.use("Agg")


def is_interactive_backend(backend_name: str) -> bool:
    normalized = backend_name.casefold()
    interactive_backends = {
        name.casefold() for name in backend_registry.list_builtin(BackendFilter.INTERACTIVE)
    }
    return normalized in interactive_backends


def plot_xy_points(
    rows: Sequence[ErrorRow],
    output_path: Path,
    title: str,
    show_plt: bool,
) -> None:
    import matplotlib.pyplot as plt

    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        raise SystemExit("No matched pairs available for plotting.")

    fig, ax = plt.subplots(figsize=(9.0, 7.0))

    # 先画连接线
    for idx, row in enumerate(rows, 1):
        ax.plot(
            [row.control[0], row.measurement[0]],
            [row.control[1], row.measurement[1]],
            linestyle="--",
            linewidth=0.8,
            color="gray",
            alpha=0.7,
        )

        # 在中点附近标注匹配编号
        mid_x = 0.5 * (row.control[0] + row.measurement[0])
        mid_y = 0.5 * (row.control[1] + row.measurement[1])
        ax.text(
            mid_x,
            mid_y,
            str(idx),
            fontsize=8,
            ha="left",
            va="bottom",
            color="black",
        )

    # 再分别收集控制点和测量点
    control_xy = np.array([[row.control[0], row.control[1]] for row in rows], dtype=float)
    measurement_xy = np.array([[row.measurement[0], row.measurement[1]] for row in rows], dtype=float)

    # 控制点：红色叉号
    ax.scatter(
        control_xy[:, 0],
        control_xy[:, 1],
        marker="x",
        s=70,
        c="red",
        linewidths=1.6,
        label="Control Points",
    )

    # 测量点：蓝色实心圆点
    ax.scatter(
        measurement_xy[:, 0],
        measurement_xy[:, 1],
        marker="o",
        s=45,
        c="blue",
        edgecolors="black",
        linewidths=0.5,
        alpha=0.9,
        label="Measurement Points",
    )

    mean_dist, rms_dist, max_dist = compute_stats(rows)

    ax.set_title(title)
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.6, alpha=0.7)
    ax.legend(loc="best")

    ax.text(
        0.02,
        0.98,
        f"count={len(rows)}\nmean={mean_dist:.3f}\nrms={rms_dist:.3f}\nmax={max_dist:.3f}",
        transform=ax.transAxes,
        ha="left",
        va="top",
        bbox={"facecolor": "white", "alpha": 0.85, "edgecolor": "#666666"},
    )

    fig.tight_layout()
    fig.savefig(output_path, dpi=160)
    if show_plt:
        backend = matplotlib.get_backend()
        if not is_interactive_backend(backend):
            print(f"Interactive plot display skipped because backend '{backend}' is non-interactive.")
        else:
            try:
                plt.show()
            except Exception as exc:
                raise SystemExit(f"Failed to display plot: {exc}.") from exc
    plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Match control points and measurements by nearest distance and report errors."
    )
    parser.add_argument(
        "--controls",
        type=Path,
        default=Path("build/logs/controlpoints_ground2.txt"),
        help="Control points file with at least 3 columns (default: build/logs/controlpoints_ground2.txt).",
    )
    parser.add_argument(
        "--measurements",
        type=Path,
        default=Path("build/logs/meas_trans.txt"),
        help="Measurement points file with at least 3 columns (default: build/logs/meas_trans.txt).",
    )
    parser.add_argument(
        "--report-out",
        type=Path,
        help="Optional output path for the text report.",
    )
    parser.add_argument(
        "--plot-out",
        type=Path,
        default=Path("build/logs/controlpoint_error_xy.png"),
        help="Output path for the XY scatter plot.",
    )
    parser.add_argument(
        "--title",
        type=str,
        default="Control Points and Measurement Points (XY)",
        help="Plot title.",
    )
    parser.add_argument(
        "--show-plt",
        action="store_true",
        help="Display the plot window after saving the image when an interactive backend is available.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    configure_matplotlib_backend(args.show_plt)
    controls = parse_points_file(args.controls)
    measurements = parse_points_file(args.measurements)

    if not controls:
        raise SystemExit(f"No valid control points loaded from {args.controls}")
    if not measurements:
        raise SystemExit(f"No valid measurement points loaded from {args.measurements}")

    matched = match_nearest_unique_pairs(controls, measurements)
    if not matched:
        raise SystemExit("No matched pairs found.")

    rows = compute_error_rows(matched)
    report = format_report(rows)
    print(report)

    if args.report_out is not None:
        args.report_out.parent.mkdir(parents=True, exist_ok=True)
        args.report_out.write_text(report + "\n", encoding="utf-8")

    plot_xy_points(
        rows=rows,
        output_path=args.plot_out,
        title=args.title,
        show_plt=args.show_plt,
    )

    print(f"\nSaved plot to {args.plot_out}")
    if args.report_out is not None:
        print(f"Saved report to {args.report_out}")


if __name__ == "__main__":
    main()
