#!/usr/bin/env python3
"""
Plot bias_a and bias_g time series from a bias log text file.

Usage:
  python script/plot_biases.py build/logs/bias.txt
  python script/plot_biases.py build/logs/bias.txt --output build/bias_plot.png
"""

import argparse
from pathlib import Path
from typing import List, Optional, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import transforms


def parse_bias_file(
    path: Path,
) -> Tuple[List[float], List[List[float]], List[List[float]], Optional[List[List[float]]]]:
    times: List[float] = []
    bias_a: List[List[float]] = [[], [], []]
    bias_g: List[List[float]] = [[], [], []]
    gravity: Optional[List[List[float]]] = None
    has_g: Optional[bool] = None
    first_time = None
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith("#"):
                header_tokens = stripped.lstrip("#").strip().split()
                if header_tokens:
                    has_g = all(token in header_tokens for token in ("g_x", "g_y", "g_z"))
                    if has_g:
                        gravity = [[], [], []]
                continue
            parts = stripped.split()
            if len(parts) < 7:
                continue
            if has_g is None:
                has_g = len(parts) >= 10
                if has_g:
                    gravity = [[], [], []]
            if has_g and len(parts) < 10:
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
                bias_a[idx].append(values[1 + idx])
                bias_g[idx].append(values[4 + idx])
            if has_g and gravity is not None:
                for idx in range(3):
                    gravity[idx].append(float(parts[7 + idx]))
    return times, bias_a, bias_g, gravity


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
    label_prefix: str,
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
    parser = argparse.ArgumentParser(description="Plot bias_a and bias_g from a log text file.")
    parser.add_argument("paths", nargs="+", type=Path, help="One or two bias log files.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/bias_plot.png"),
        help="Path to save the plot image.",
    )
    parser.add_argument("--title", type=str, default="Bias time series", help="Figure title.")
    args = parser.parse_args()

    if len(args.paths) not in (1, 2):
        raise SystemExit("Please provide one or two bias log files.")

    if not all(path.exists() for path in args.paths):
        missing = [str(path) for path in args.paths if not path.exists()]
        raise SystemExit(f"File not found: {', '.join(missing)}")

    series_data = []
    for path in args.paths:
        times, bias_a, bias_g, gravity = parse_bias_file(path)
        if not times:
            raise SystemExit(f"No valid bias records found in {path}")
        series_data.append((path, times, bias_a, bias_g, gravity))

    has_gravity = any(gravity for _, _, _, _, gravity in series_data)
    subplot_count = 3 if has_gravity else 2
    fig_height = 7.5 if has_gravity else 6.0
    fig, axes = plt.subplots(nrows=subplot_count, ncols=1, figsize=(10.0, fig_height), sharex=True)
    fig.suptitle(args.title)
    line_styles = ["-", "--"]
    final_mean_g = []
    final_mean_ba = []
    final_mean_bg = []
    for idx, (path, times, bias_a, bias_g, gravity) in enumerate(series_data):
        # 转换单位
        bias_a_mg = bias_a.copy()
        for i in range(len(bias_a)):
            for j in range(len(bias_a[i])):
                bias_a_mg[i][j] *= 1000
        bias_g_deg_h = bias_g.copy()
        for i in range(len(bias_g)):
            for j in range(len(bias_g[i])):
                bias_g_deg_h[i][j] *= (180.0 / 3.1415926 * 3600.0)
        
        g_direct = None
        if gravity:
            g_direct = [[], []]
            for j in range(len(gravity[0])):
                g_norm = (gravity[0][j] ** 2 + gravity[1][j] ** 2 + gravity[2][j] ** 2) ** 0.5
                if g_norm == 0.0:
                    g_direct[0].append(0.0)
                    g_direct[1].append(0.0)
                else:
                    g_direct[0].append(gravity[0][j] / g_norm)
                    g_direct[1].append(gravity[1][j] / g_norm)

        label_prefix = path.stem or path.name
        line_style = line_styles[idx % len(line_styles)]
        plot_series(axes[0], times, bias_a_mg, label_prefix, line_style)
        plot_series(axes[1], times, bias_g_deg_h, label_prefix, line_style)
        if has_gravity and g_direct:
            plot_series(axes[2], times, g_direct, label_prefix, line_style)
        final_mean_ba_idx = add_tail_mean_lines(axes[0], times, bias_a_mg, label_prefix)
        final_mean_bg_idx = add_tail_mean_lines(axes[1], times, bias_g_deg_h, label_prefix)
        if has_gravity and g_direct:
            final_mean_g_idx = add_tail_mean_lines(axes[2], times, g_direct, label_prefix)

        final_mean_ba.append(final_mean_ba_idx)
        final_mean_bg.append(final_mean_bg_idx)
        if has_gravity and g_direct:
            final_mean_g.append(final_mean_g_idx)

    print(f"final_mean_ba(x,y,z): {final_mean_ba}")
    print(f"final_mean_bg(x,y,z): {final_mean_bg}")
    if has_gravity:
        print(f"final_mean_g(x,y): {final_mean_g}")

    axes[0].set_title("bias_a")
    axes[1].set_title("bias_g")
    axes[0].set_ylabel("Bias(mg)")
    axes[1].set_ylabel("Bias(deg/h)")
    if has_gravity:
        axes[2].set_title("g")
        axes[2].set_ylabel("g")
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
