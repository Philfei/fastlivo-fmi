#!/usr/bin/env python3
"""
Plot timing metrics and system usage time series for a single LIO log file.

Usage:
  python script/plot_lio_metrics.py build/logs/LIO_20251215142403.log
  python script/plot_lio_metrics.py --output build/lio_metrics.png
"""

import argparse
import re
import statistics
import sys
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Tuple


def percentile(values: List[float], pct: float) -> float:
    values_sorted = sorted(values)
    if not values_sorted:
        raise ValueError("Empty values")
    if pct <= 0:
        return values_sorted[0]
    if pct >= 100:
        return values_sorted[-1]
    pos = (len(values_sorted) - 1) * (pct / 100.0)
    left = int(pos)
    right = min(left + 1, len(values_sorted) - 1)
    if left == right:
        return values_sorted[left]
    weight = pos - left
    return values_sorted[left] * (1.0 - weight) + values_sorted[right] * weight


MetricSpec = Tuple[str, str, re.Pattern]
LabelSpec = Tuple[str, str]

TIMING_METRICS: List[MetricSpec] = [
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

SYSTEM_USAGE_PATTERN = re.compile(
    r"cpu_usage:\s*([\d.]+)%\s*(?:\(max\s*[\d.]+%\))?\s*,\s*"
    r"mem_usage:\s*([\d.]+)GB/([\d.]+)GB\s*(?:\(max\s*[\d.]+GB\))?",
    re.IGNORECASE,
)
SYSTEM_TIME_PATTERN = re.compile(r"^(\d{2}:\d{2}:\d{2}\.\d+)")


STAT_FUNCS: Dict[str, Callable[[List[float]], float]] = {
    "mean": statistics.mean,
    "median": statistics.median,
    "min": min,
    "max": max,
    "p95": lambda values: percentile(values, 95.0),
}


def collect_timings(path: Path, metrics: Iterable[MetricSpec]) -> Dict[str, List[float]]:
    values: Dict[str, List[float]] = {key: [] for _, key, _ in metrics}
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            for _, key, pattern in metrics:
                match = pattern.search(line)
                if match:
                    values[key].append(float(match.group(1)))
    return values


def is_valid_system_usage(cpu: float, mem_used: float, mem_total: float) -> bool:
    if cpu <= 0.0 or cpu > 100.0:
        return False
    if mem_used <= 0.0 or mem_total <= 0.0:
        return False
    if mem_used > mem_total:
        return False
    return True


def parse_time_seconds(time_str: str) -> float:
    time_value = datetime.strptime(time_str, "%H:%M:%S.%f")
    return (
        time_value.hour * 3600
        + time_value.minute * 60
        + time_value.second
        + time_value.microsecond / 1e6
    )


def collect_system_usage_series(path: Path) -> Tuple[List[float], List[float], List[float]]:
    times: List[float] = []
    cpu_values: List[float] = []
    mem_values: List[float] = []
    first_time: Optional[float] = None
    last_time: Optional[float] = None
    rollover_offset = 0.0
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            match = SYSTEM_USAGE_PATTERN.search(line)
            if not match:
                continue
            time_match = SYSTEM_TIME_PATTERN.search(line)
            if not time_match:
                continue
            time_seconds = parse_time_seconds(time_match.group(1))
            if last_time is not None and time_seconds < last_time:
                rollover_offset += 86400.0
            time_seconds += rollover_offset
            last_time = time_seconds
            cpu = float(match.group(1))
            mem_used = float(match.group(2))
            mem_total = float(match.group(3))
            if not is_valid_system_usage(cpu, mem_used, mem_total):
                continue
            if first_time is None:
                first_time = time_seconds
            times.append(time_seconds - first_time)
            cpu_values.append(cpu)
            mem_values.append(mem_used)
    return times, cpu_values, mem_values


def summarize(values: List[float], stat: str) -> Optional[float]:
    if not values:
        return None
    return STAT_FUNCS[stat](values)


def build_stats(
    values: Dict[str, List[float]],
    stat: str,
    metrics: Iterable[LabelSpec],
) -> Dict[str, Optional[float]]:
    return {key: summarize(values.get(key, []), stat) for _, key in metrics}


def metrics_present(stats: Dict[str, Optional[float]], metrics: Iterable[LabelSpec]) -> bool:
    return any(stats.get(key) is not None for _, key in metrics)


def prompt_for_log() -> Path:
    repo_root = Path(__file__).resolve().parents[1]
    logs_dir = repo_root / "build" / "logs"
    if not logs_dir.exists():
        raise SystemExit(f"No log directory found at {logs_dir}. Provide a log path instead.")
    logs = sorted(logs_dir.glob("*.log"))
    if not logs:
        raise SystemExit(f"No log files found in {logs_dir}.")
    if not sys.stdin.isatty():
        raise SystemExit("No interactive input available; provide a log path.")

    print("Available log files:")
    for idx, path in enumerate(logs, 1):
        print(f"  [{idx}] {path.name}")

    return logs[prompt_index("Select the log index: ", len(logs)) - 1]


def prompt_index(prompt: str, max_value: int) -> int:
    while True:
        raw = input(prompt).strip()
        if not raw.isdigit():
            print(f"Please enter a number between 1 and {max_value}.")
            continue
        value = int(raw)
        if 1 <= value <= max_value:
            return value
        print(f"Please enter a number between 1 and {max_value}.")


def build_plot(
    ax,
    series_label: str,
    stats: Dict[str, Optional[float]],
    max_stats: Dict[str, Optional[float]],
    metrics: Iterable[LabelSpec],
    y_label: str,
    title: str,
) -> None:
    labels: List[str] = []
    values: List[float] = []
    max_extra: List[float] = []
    max_values: List[Optional[float]] = []
    missing: List[bool] = []

    for label, key in metrics:
        value = stats.get(key)
        labels.append(label)
        values.append(0.0 if value is None else value)
        max_value = max_stats.get(key)
        max_values.append(max_value)
        missing.append(value is None)
        max_extra.append(
            0.0 if value is None or max_value is None else max(0.0, max_value - value)
        )

    if not labels:
        return

    x = range(len(labels))
    width = 0.5
    bars = ax.bar(list(x), values, width, label=series_label)
    color = bars[0].get_facecolor()
    ax.bar(
        list(x),
        max_extra,
        width,
        bottom=values,
        color=color,
        alpha=0.35,
        hatch="//",
        edgecolor=color,
        label="Max extension",
    )

    ax.set_ylabel(y_label)
    ax.set_title(title)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels, rotation=25, ha="right")
    ax.grid(axis="y", linestyle="--", alpha=0.35)
    ax.legend()

    annotate_stat_labels(ax, bars, missing)
    annotate_max_labels(ax, bars, missing, max_values)


def build_system_usage_plot(
    ax,
    times: List[float],
    cpu_values: List[float],
    mem_values: List[float],
    title: str,
) -> None:
    if not times:
        return

    cpu_line = ax.plot(times, cpu_values, color="tab:blue", label="CPU usage (%)", linewidth=1.5)
    ax.set_ylabel("CPU usage (%)", color="tab:blue")
    ax.tick_params(axis="y", labelcolor="tab:blue")
    ax.set_xlabel("Time (s)")
    ax.set_title(title)
    ax.grid(axis="both", linestyle="--", alpha=0.35)

    mem_axis = ax.twinx()
    mem_line = mem_axis.plot(
        times, mem_values, color="tab:orange", label="Memory usage (GB)", linewidth=1.5
    )
    mem_axis.set_ylabel("Memory usage (GB)", color="tab:orange")
    mem_axis.tick_params(axis="y", labelcolor="tab:orange")

    lines = cpu_line + mem_line
    labels = [line.get_label() for line in lines]
    ax.legend(lines, labels, loc="upper left")


def annotate_stat_labels(ax, bars, missing: List[bool]) -> None:
    heights = [bar.get_height() for bar in bars]
    offset = max(heights + [1.0]) * 0.015
    for bar, is_missing in zip(bars, missing):
        height = bar.get_height()
        if is_missing:
            label = "n/a"
        else:
            label = f"{height:.2f}"
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            height + offset,
            label,
            ha="center",
            va="bottom",
            fontsize=8,
            rotation=0,
        )


def annotate_max_labels(
    ax,
    bars,
    missing: List[bool],
    max_values: List[Optional[float]],
) -> None:
    heights = [bar.get_height() for bar in bars]
    offset = max(heights + [1.0]) * 0.045
    for bar, is_missing, max_value in zip(bars, missing, max_values):
        if is_missing or max_value is None:
            continue
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            max_value + offset,
            f"max {max_value:.2f}",
            ha="center",
            va="bottom",
            fontsize=8,
            rotation=0,
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Plot LIO timing metrics and system usage time series for a single log file."
    )
    parser.add_argument("log", nargs="?", type=Path, help="Log file path to plot.")
    parser.add_argument(
        "--stat",
        choices=sorted(STAT_FUNCS.keys()),
        default="mean",
        help="Statistic to plot for each metric.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/lio_metrics.png"),
        help="Save the plot to a file instead of showing it.",
    )
    parser.add_argument(
        "--title",
        type=str,
        default="LIO metrics",
        help="Optional plot title override.",
    )
    args = parser.parse_args()

    if args.log is None:
        log_path = prompt_for_log()
    else:
        log_path = args.log

    if not log_path.exists():
        raise SystemExit(f"Log file does not exist: {log_path}")

    timing_labels = [(label, key) for label, key, _ in TIMING_METRICS]
    timing_values = collect_timings(log_path, TIMING_METRICS)
    timing_stats = build_stats(timing_values, args.stat, timing_labels)
    timing_max = build_stats(timing_values, "max", timing_labels)

    system_times, system_cpu, system_mem = collect_system_usage_series(log_path)

    plot_specs = []
    if metrics_present(timing_stats, timing_labels):
        plot_specs.append(
            (
                "timing",
                timing_labels,
                timing_stats,
                timing_max,
                f"{args.stat.upper()} (ms)",
                "Timing metrics",
            )
        )
    if system_times:
        plot_specs.append(("system_usage", system_times, system_cpu, system_mem, "System usage"))

    if not plot_specs:
        raise SystemExit("No timing or system metrics found in the selected log.")

    import matplotlib.pyplot as plt

    timing_count = len(timing_labels) if metrics_present(timing_stats, timing_labels) else 0
    fig_width = max(8.0, 0.9 * (timing_count or 8))
    fig_height = 5.0 * len(plot_specs)
    fig, axes = plt.subplots(nrows=len(plot_specs), figsize=(fig_width, fig_height))
    if len(plot_specs) == 1:
        axes = [axes]

    for ax, spec in zip(axes, plot_specs):
        if spec[0] == "system_usage":
            _, times, cpu_values, mem_values, subtitle = spec
            build_system_usage_plot(ax, times, cpu_values, mem_values, subtitle)
            continue
        _, metrics, stats, max_stats, y_label, subtitle = spec
        build_plot(ax, log_path.name, stats, max_stats, metrics, y_label, subtitle)

    if args.title:
        fig.suptitle(args.title)
        fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.95))
    else:
        fig.tight_layout()

    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.output, dpi=150)
        print(f"Saved plot to {args.output}")
    else:
        try:
            plt.show()
        except Exception as exc:
            raise SystemExit(f"Failed to display plot: {exc}. Use --output to save.") from exc


if __name__ == "__main__":
    main()
