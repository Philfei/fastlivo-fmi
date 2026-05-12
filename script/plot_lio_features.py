#!/usr/bin/env python3
"""
Plot LIO feature counts and optional timing series from log files.

Usage:
  python script/plot_lio_features.py build/logs/LIO_no_omp.log
  python script/plot_lio_features.py log_a.log log_b.log --output build/lio_features_compare.png
  python script/plot_lio_features.py build/logs/LIO.log --timing-steps downsample_ms icp_ms
  python script/plot_lio_features.py build/logs/LIO.log --timing-steps all
"""

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


LEGACY_INFO_PATTERN = re.compile(
    r"\[\s*LIO\s*\]\s*features:\s*raw\s*(\d+)\s*->\s*down\s*(\d+)\s*->\s*effective\s*(\d+)",
    re.IGNORECASE,
)
ADAPTIVE_INFO_PATTERN = re.compile(
    r"\[\s*LIO\s*\]\s*features:\s*raw\s*(\d+)\s*->\s*state\s*(\d+)\s*/\s*map\s*(\d+)\s*->\s*effective\s*(\d+)",
    re.IGNORECASE,
)
DEBUG_PATTERN = re.compile(
    r"\[\s*LIO\s*\]\s*Raw feature num:\s*(\d+)\s*,\s*downsampled feature num:\s*(\d+)\s*,\s*effective feature num:\s*(\d+)",
    re.IGNORECASE,
)

FEATURE_COLORS: Dict[str, str] = {
    "raw": "#1f77b4",
    "state": "#ff7f0e",
    "map": "#9467bd",
    "effective": "#2ca02c",
}
LOG_COLORS: List[str] = ["#1f77b4", "#d62728"]
TimingMetric = Tuple[str, str, re.Pattern]
TIMING_METRICS: List[TimingMetric] = [
    ("IMU process", "imu_process_ms", re.compile(r"IMU process time:\s*([\d.]+)\s*ms")),
    ("Build voxel map", "build_voxel_map_ms", re.compile(r"Build voxel map.*time:\s*([\d.]+)\s*ms")),
    ("Downsample", "downsample_ms", re.compile(r"downsample time:\s*([\d.]+)\s*ms")),
    ("ICP", "icp_ms", re.compile(r"icp time:\s*([\d.]+)\s*ms")),
    ("Update map", "update_map_ms", re.compile(r"update map time:\s*([\d.]+)\s*ms")),
    ("Clear mem", "clear_mem_ms", re.compile(r"clear mem time:\s*([\d.]+)\s*ms")),
    ("Build residual", "build_residual_ms", re.compile(r"build residual time\s*([\d.]+)\s*ms")),
    ("EKF", "ekf_ms", re.compile(r"ekf time\s*([\d.]+)\s*ms")),
    (
        "State estimation total",
        "state_estimation_ms",
        re.compile(r"State estimation and mapping total time:\s*([\d.]+)\s*ms"),
    ),
    ("Frontend total", "frontend_ms", re.compile(r"Frontend total time:\s*([\d.]+)\s*ms")),
]
TIMING_METRIC_BY_KEY: Dict[str, TimingMetric] = {metric[1]: metric for metric in TIMING_METRICS}


def parse_features(path: Path) -> Tuple[List[int], List[int], List[Optional[int]], List[int]]:
    raw: List[int] = []
    state: List[int] = []
    map_counts: List[Optional[int]] = []
    effective: List[int] = []
    debug_raw: List[int] = []
    debug_state: List[int] = []
    debug_effective: List[int] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            match = ADAPTIVE_INFO_PATTERN.search(line)
            if match:
                raw.append(int(match.group(1)))
                state.append(int(match.group(2)))
                map_counts.append(int(match.group(3)))
                effective.append(int(match.group(4)))
                continue

            match = LEGACY_INFO_PATTERN.search(line)
            if match:
                raw.append(int(match.group(1)))
                state.append(int(match.group(2)))
                map_counts.append(None)
                effective.append(int(match.group(3)))
                continue

            match = DEBUG_PATTERN.search(line)
            if not match:
                continue
            debug_raw.append(int(match.group(1)))
            debug_state.append(int(match.group(2)))
            debug_effective.append(int(match.group(3)))

    if raw:
        return raw, state, map_counts, effective

    if debug_raw:
        print(
            f"Warning: no frame-level feature summary found in {path}, falling back to debug feature logs.",
            file=sys.stderr,
        )
        return debug_raw, debug_state, [None] * len(debug_raw), debug_effective

    return raw, state, map_counts, effective


def log_label(path: Path) -> str:
    return path.stem or path.name


def collect_timings(path: Path, metrics: Iterable[TimingMetric]) -> Dict[str, List[float]]:
    values: Dict[str, List[float]] = {key: [] for _, key, _ in metrics}
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            for _, key, pattern in metrics:
                match = pattern.search(line)
                if match:
                    values[key].append(float(match.group(1)))
    return values


def resolve_timing_steps(step_args: Optional[List[str]]) -> List[TimingMetric]:
    if not step_args:
        return []
    if "all" in step_args:
        return TIMING_METRICS

    seen = set()
    metrics: List[TimingMetric] = []
    for key in step_args:
        if key in seen:
            continue
        seen.add(key)
        metrics.append(TIMING_METRIC_BY_KEY[key])
    return metrics


def plot_feature_series(
    ax: plt.Axes,
    x_values: List[int],
    raw: List[int],
    state: List[int],
    map_counts: List[Optional[int]],
    effective: List[int],
    label_prefix: str,
    line_style: str,
    mode: int,
    log_color: str,
) -> None:
    if mode in (0, 3):
        ax.plot(
            x_values,
            raw,
            linestyle=line_style,
            color=FEATURE_COLORS["raw"] if mode == 3 else log_color,
            label=f"{label_prefix} raw",
        )
    if mode in (1, 3):
        ax.plot(
            x_values,
            state,
            linestyle=line_style,
            color=FEATURE_COLORS["state"] if mode == 3 else log_color,
            label=f"{label_prefix} state/down",
        )
    if mode in (3, 4):
        map_x = [x for x, value in zip(x_values, map_counts) if value is not None]
        map_y = [value for value in map_counts if value is not None]
        if map_y:
            ax.plot(
                map_x,
                map_y,
                linestyle=line_style,
                color=FEATURE_COLORS["map"] if mode == 3 else log_color,
                label=f"{label_prefix} map",
            )
    if mode in (2, 3):
        ax.plot(
            x_values,
            effective,
            linestyle=line_style,
            color=FEATURE_COLORS["effective"] if mode == 3 else log_color,
            label=f"{label_prefix} effective",
        )


def plot_timing_series(
    ax: plt.Axes,
    timing_values: Dict[str, List[float]],
    metrics: Iterable[TimingMetric],
    label_prefix: str,
    line_style: str,
) -> None:
    for label, key, _ in metrics:
        values = timing_values.get(key, [])
        if not values:
            continue
        x_values = list(range(1, len(values) + 1))
        ax.plot(x_values, values, linestyle=line_style, label=f"{label_prefix} {label}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot LIO feature counts and optional timing series from log files.")
    parser.add_argument("logs", nargs="+", type=Path, help="One or two log file paths.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/lio_features.png"),
        help="Path to save the plot image.",
    )
    parser.add_argument(
        "--mode",
        type=int,
        choices=(0, 1, 2, 3, 4),
        default=3,
        help="Plot mode: 0=raw, 1=state/down, 2=effective, 3=all, 4=map.",
    )
    parser.add_argument("--title", type=str, default="LIO feature counts", help="Plot title.")
    parser.add_argument(
        "--timing-steps",
        nargs="+",
        choices=["all"] + [key for _, key, _ in TIMING_METRICS],
        help="Optional timing steps to plot. Use 'all' or one or more metric keys.",
    )
    args = parser.parse_args()

    if len(args.logs) not in (1, 2):
        raise SystemExit("Please provide one or two log files.")

    logs = [path for path in args.logs if path.exists()]
    if len(logs) != len(args.logs):
        missing = [str(path) for path in args.logs if not path.exists()]
        raise SystemExit(f"Missing log file(s): {', '.join(missing)}")

    series = []
    for path in logs:
        raw, state, map_counts, effective = parse_features(path)
        if not raw:
            raise SystemExit(f"No feature records found in {path}.")
        series.append((path, raw, state, map_counts, effective))

    timing_metrics = resolve_timing_steps(args.timing_steps)
    timing_series = []
    if timing_metrics:
        has_timing_records = False
        for path in logs:
            timing_values = collect_timings(path, timing_metrics)
            if not any(timing_values.values()):
                print(f"Warning: no selected timing records found in {path}.", file=sys.stderr)
            else:
                has_timing_records = True
            timing_series.append((path, timing_values))
        if not has_timing_records:
            raise SystemExit("No selected timing records found in the provided log file(s).")

    subplot_count = 2 if timing_metrics else 1
    fig_height = 5.0 * subplot_count
    fig, axes = plt.subplots(nrows=subplot_count, figsize=(10.0, fig_height))
    if subplot_count == 1:
        axes = [axes]
    feature_ax = axes[0]
    line_styles = ["-", "--"]

    for idx, (path, raw, state, map_counts, effective) in enumerate(series):
        x_values = list(range(1, len(raw) + 1))
        plot_feature_series(
            feature_ax,
            x_values,
            raw,
            state,
            map_counts,
            effective,
            log_label(path),
            line_styles[idx],
            args.mode,
            LOG_COLORS[idx % len(LOG_COLORS)],
        )

    feature_ax.set_xlabel("Record index")
    feature_ax.set_ylabel("Feature count")
    feature_ax.set_title(args.title)
    feature_ax.grid(True, linestyle=":", linewidth=0.8, alpha=0.6)
    feature_ax.legend(ncol=2)

    if timing_metrics:
        timing_ax = axes[1]
        for idx, (path, timing_values) in enumerate(timing_series):
            plot_timing_series(timing_ax, timing_values, timing_metrics, log_label(path), line_styles[idx])
        timing_ax.set_xlabel("Record index")
        timing_ax.set_ylabel("Time (ms)")
        timing_ax.set_title("LIO timing")
        timing_ax.grid(True, linestyle=":", linewidth=0.8, alpha=0.6)
        timing_ax.legend(ncol=2)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)


if __name__ == "__main__":
    main()
