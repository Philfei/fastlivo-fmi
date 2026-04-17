#!/usr/bin/env python3
"""
Plot kappa_r and kappa_t time series from a cond log text file.

Usage:
  python script/plot_cond.py build/logs/cond.txt
  python script/plot_cond.py build/logs/cond.txt --output build/cond_plot.png
  python script/plot_cond.py build/logs/cond.txt --traj build/logs/traj.txt
"""

import argparse
from pathlib import Path
from typing import List, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import transforms


def parse_cond_file(path: Path) -> Tuple[List[float], List[List[float]], List[List[float]]]:
    times: List[float] = []
    kappa_r: List[List[float]] = [[], [], []]
    kappa_t: List[List[float]] = [[], [], []]
    first_time = None

    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue

            parts = stripped.split()
            if len(parts) < 7:
                continue

            try:
                values = [float(v) for v in parts[:7]]
            except ValueError:
                continue

            timestamp = values[0]
            if first_time is None:
                first_time = timestamp
            times.append(timestamp - first_time)

            for idx in range(3):
                kappa_r[idx].append(values[1 + idx])
                kappa_t[idx].append(values[4 + idx])

    return times, kappa_r, kappa_t


def parse_traj_z_file(path: Path) -> Tuple[List[float], List[List[float]]]:
    times: List[float] = []
    z_series: List[List[float]] = [[]]
    first_time = None

    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue

            parts = stripped.split()
            if len(parts) < 4:
                continue

            try:
                timestamp = float(parts[0])
                z_value = float(parts[3])
            except ValueError:
                continue

            if first_time is None:
                first_time = timestamp
            times.append(timestamp - first_time)
            z_series[0].append(z_value)

    return times, z_series


def plot_series(
    ax: plt.Axes,
    times: List[float],
    series: List[List[float]],
    label_prefix: str,
    line_style: str,
) -> None:
    labels = ["x", "y", "z"]
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c"]
    for idx, values in enumerate(series):
        if not values:
            continue
        ax.plot(
            times,
            values,
            label=f"{label_prefix} {labels[idx] if idx < len(labels) else f'axis {idx}'}",
            color=colors[idx % len(colors)],
            linewidth=1.2,
            linestyle=line_style,
        )


def add_tail_mean_lines(
    ax: plt.Axes,
    times: List[float],
    series: List[List[float]],
) -> List[float]:
    if not times:
        return []

    labels = ["x", "y", "z"]
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c"]
    x_min = times[0]
    x_max = times[-1]
    text_transform = transforms.blended_transform_factory(ax.transAxes, ax.transData)

    def format_mean(value: float) -> str:
        if abs(value) < 1.0:
            return f"{value:.2g}"
        return f"{value:.2f}"

    tail_means: List[float] = []
    for idx, values in enumerate(series):
        if not values:
            continue
        half = len(values) // 3 * 2
        tail = values[half:] if half < len(values) else values
        if not tail:
            continue
        mean_value = sum(tail) / len(tail)
        tail_means.append(mean_value)
        ax.plot(
            [x_min, x_max],
            [mean_value, mean_value],
            linestyle="--",
            color=colors[idx % len(colors)],
            linewidth=1.0,
            alpha=0.8,
        )
        ax.text(
            -0.02,
            mean_value,
            f"{labels[idx] if idx < len(labels) else f'axis {idx}'}={format_mean(mean_value)}",
            transform=text_transform,
            ha="left",
            va="center",
            color=colors[idx % len(colors)],
            fontsize=8,
            clip_on=False,
        )
    return tail_means


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot kappa_r and kappa_t from a cond log text file.")
    parser.add_argument("paths", nargs="+", type=Path, help="One or two cond log files.")
    parser.add_argument(
        "--traj",
        type=Path,
        help="Optional trajectory file. If provided, plot the z coordinate from column 4.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/cond_plot.png"),
        help="Path to save the plot image.",
    )
    parser.add_argument("--title", type=str, default="Condition number time series", help="Figure title.")
    args = parser.parse_args()

    if len(args.paths) not in (1, 2):
        raise SystemExit("Please provide one or two cond log files.")

    if not all(path.exists() for path in args.paths):
        missing = [str(path) for path in args.paths if not path.exists()]
        raise SystemExit(f"File not found: {', '.join(missing)}")
    if args.traj and not args.traj.exists():
        raise SystemExit(f"Trajectory file not found: {args.traj}")

    series_data = []
    for path in args.paths:
        times, kappa_r, kappa_t = parse_cond_file(path)
        if not times:
            raise SystemExit(f"No valid cond records found in {path}")
        series_data.append((path, times, kappa_r, kappa_t))

    traj_data = None
    if args.traj:
        traj_times, traj_z = parse_traj_z_file(args.traj)
        if not traj_times:
            raise SystemExit(f"No valid trajectory records found in {args.traj}")
        traj_data = (args.traj, traj_times, traj_z)

    subplot_count = 3 if traj_data else 2
    fig_height = 7.5 if traj_data else 6.0
    fig, axes = plt.subplots(nrows=subplot_count, ncols=1, figsize=(10.0, fig_height), sharex=True)
    fig.suptitle(args.title)
    line_styles = ["-", "--"]
    final_mean_kr = []
    final_mean_kt = []
    final_mean_z = []

    for idx, (path, times, kappa_r, kappa_t) in enumerate(series_data):
        label_prefix = path.stem or path.name
        line_style = line_styles[idx % len(line_styles)]
        plot_series(axes[0], times, kappa_r, label_prefix, line_style)
        plot_series(axes[1], times, kappa_t, label_prefix, line_style)
        final_mean_kr.append(add_tail_mean_lines(axes[0], times, kappa_r))
        final_mean_kt.append(add_tail_mean_lines(axes[1], times, kappa_t))

    if traj_data:
        traj_path, traj_times, traj_z = traj_data
        plot_series(axes[2], traj_times, traj_z, traj_path.stem or traj_path.name, "-")
        final_mean_z.append(add_tail_mean_lines(axes[2], traj_times, traj_z))

    print(f"final_mean_kappa_r(x,y,z): {final_mean_kr}")
    print(f"final_mean_kappa_t(x,y,z): {final_mean_kt}")
    if traj_data:
        print(f"final_mean_traj_z: {final_mean_z}")

    axes[0].set_title("kappa_r")
    axes[1].set_title("kappa_t")
    axes[0].set_ylabel("Value")
    axes[1].set_ylabel("Value")
    if traj_data:
        axes[2].set_title("traj z")
        axes[2].set_ylabel("Z")
        axes[2].set_xlabel("Time (s)")
    else:
        axes[1].set_xlabel("Time (s)")

    for ax in axes:
        ax.grid(True, linestyle=":", linewidth=0.8, alpha=0.6)
        ax.legend()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.95))
    fig.savefig(args.output, dpi=150)


if __name__ == "__main__":
    main()
