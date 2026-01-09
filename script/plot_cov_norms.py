#!/usr/bin/env python3
"""
Plot covariance norm time series from a cov log file.

Usage:
  python script/plot_cov_norms.py build/logs/cov.txt
  python script/plot_cov_norms.py build/logs/cov.txt --mode 2 --output build/cov_norms.png
"""

import argparse
import math
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


DEFAULT_TITLE = "Covariance norms"


def build_group_indices(header_tokens: List[str]) -> Tuple[List[str], Dict[str, List[int]], int]:
    timestamp_idx = None
    group_indices: Dict[str, List[int]] = {}
    group_order: List[str] = []
    for idx, token in enumerate(header_tokens):
        token_lower = token.lower()
        if token_lower == "timestamp":
            timestamp_idx = idx
            continue
        if "_" not in token:
            continue
        group = token.split("_", 1)[0]
        if group not in group_indices:
            group_indices[group] = []
            group_order.append(group)
        group_indices[group].append(idx)
    if timestamp_idx is None:
        raise ValueError("Missing timestamp column in header.")
    return group_order, group_indices, timestamp_idx


def parse_cov_file(
    path: Path,
) -> Tuple[List[float], List[str], Dict[str, List[float]], Dict[str, List[List[float]]]]:
    times: List[float] = []
    group_order: List[str] = []
    group_indices: Dict[str, List[int]] = {}
    group_series: Dict[str, List[float]] = {}
    group_components: Dict[str, List[List[float]]] = {}
    first_time = None
    timestamp_idx = 0

    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith("#"):
                header_tokens = stripped.lstrip("#").strip().split()
                if header_tokens:
                    group_order, group_indices, timestamp_idx = build_group_indices(header_tokens)
                    group_series = {name: [] for name in group_order}
                    group_components = {
                        name: [[] for _ in range(len(group_indices[name]))] for name in group_order
                    }
                continue

            if not group_indices:
                raise ValueError("Header line not found; expected column definition at file start.")

            parts = stripped.split()
            if len(parts) <= timestamp_idx:
                continue
            try:
                values = [float(v) for v in parts]
            except ValueError:
                continue
            timestamp = values[timestamp_idx]
            if first_time is None:
                first_time = timestamp
            if timestamp - first_time < 1.0:
                continue
            times.append(timestamp - first_time)

            for name in group_order:
                indices = group_indices[name]
                if any(idx >= len(values) for idx in indices):
                    continue
                components = group_components[name]
                for comp_idx, value_idx in enumerate(indices):
                    components[comp_idx].append(values[value_idx])
                norm = math.sqrt(sum(values[idx] ** 2 for idx in indices))
                group_series[name].append(norm)

    return times, group_order, group_series, group_components


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot covariance norms from a cov log file.")
    parser.add_argument("path", type=Path, help="Path to cov log file.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/cov_norms.png"),
        help="Path to save the plot image.",
    )
    parser.add_argument(
        "--mode",
        type=int,
        choices=range(6),
        default=None,
        help="Select a cov group to plot: 0=R, 1=t, 2=v, 3=bg, 4=ba, 5=g (header order).",
    )
    parser.add_argument("--title", type=str, default=DEFAULT_TITLE, help="Plot title.")
    args = parser.parse_args()

    if not args.path.exists():
        raise SystemExit(f"File not found: {args.path}")

    try:
        times, group_order, group_series, group_components = parse_cov_file(args.path)
    except ValueError as exc:
        raise SystemExit(str(exc))

    if not times or not group_order:
        raise SystemExit(f"No valid cov records found in {args.path}")

    selected_groups = group_order
    if args.mode is not None:
        if args.mode >= len(group_order):
            raise SystemExit(
                f"Mode {args.mode} out of range. Available 0-{len(group_order) - 1}: {', '.join(group_order)}"
            )
        selected_groups = [group_order[args.mode]]

    fig, ax = plt.subplots(figsize=(10.0, 5.0))
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b"]
    if args.mode is None:
        for idx, name in enumerate(selected_groups):
            series = group_series.get(name, [])
            if not series:
                continue
            color = colors[group_order.index(name) % len(colors)]
            ax.plot(
                times[: len(series)],
                series,
                label=name,
                color=color,
                linewidth=1.2,
            )
    else:
        axis_labels = ["x", "y", "z"]
        group_name = selected_groups[0] if selected_groups else f"mode {args.mode}"
        components = group_components.get(group_name, [])
        for idx, series in enumerate(components):
            if not series:
                continue
            label = axis_labels[idx] if idx < len(axis_labels) else f"axis {idx}"
            ax.plot(
                times[: len(series)],
                series,
                label=label,
                color=colors[idx % len(colors)],
                linewidth=1.2,
            )

    title = args.title
    if args.mode is not None:
        group_name = selected_groups[0] if selected_groups else f"mode {args.mode}"
        if args.title == DEFAULT_TITLE:
            title = f"Covariance components ({group_name})"
        else:
            title = f"{args.title} ({group_name})"
    ax.set_title(title)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Cov")
    ax.grid(True, linestyle=":", linewidth=0.8, alpha=0.6)
    ax.legend()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)


if __name__ == "__main__":
    main()
