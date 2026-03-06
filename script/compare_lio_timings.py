#!/usr/bin/env python3
"""
Compare timing metrics and system usage time series between two LIO log files.

Usage:
  python script/compare_lio_timings.py log1.log log2.log
  python script/compare_lio_timings.py --output timing_compare.png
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


def metrics_present(
    stats_a: Dict[str, Optional[float]],
    stats_b: Dict[str, Optional[float]],
    metrics: Iterable[LabelSpec],
) -> bool:
    return any(
        stats_a.get(key) is not None or stats_b.get(key) is not None for _, key in metrics
    )


def prompt_for_logs() -> Tuple[Path, Path]:
    repo_root = Path(__file__).resolve().parents[1]
    logs_dir = repo_root / "build" / "logs"
    if not logs_dir.exists():
        raise SystemExit(f"No log directory found at {logs_dir}. Provide log paths instead.")
    logs = sorted(logs_dir.glob("*.log"))
    if len(logs) < 2:
        raise SystemExit(f"Need at least two log files in {logs_dir}.")
    if not sys.stdin.isatty():
        raise SystemExit("No interactive input available; provide two log paths.")

    print("Available log files:")
    for idx, path in enumerate(logs, 1):
        print(f"  [{idx}] {path.name}")

    first = prompt_index("Select the first log index: ", len(logs))
    second = prompt_index("Select the second log index: ", len(logs))
    if first == second:
        raise SystemExit("Please choose two different log files.")
    return logs[first - 1], logs[second - 1]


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
    log_a: Path,
    log_b: Path,
    stats_a: Dict[str, Optional[float]],
    stats_b: Dict[str, Optional[float]],
    max_a: Dict[str, Optional[float]],
    max_b: Dict[str, Optional[float]],
    metrics: Iterable[LabelSpec],
    y_label: str,
    title: str,
) -> None:
    labels: List[str] = []
    values_a: List[float] = []
    values_b: List[float] = []
    max_extra_a: List[float] = []
    max_extra_b: List[float] = []
    max_values_a: List[Optional[float]] = []
    max_values_b: List[Optional[float]] = []
    missing_a: List[bool] = []
    missing_b: List[bool] = []

    for label, key in metrics:
        value_a = stats_a.get(key)
        value_b = stats_b.get(key)
        if value_a is None and value_b is None:
            continue
        labels.append(label)
        values_a.append(0.0 if value_a is None else value_a)
        values_b.append(0.0 if value_b is None else value_b)
        max_a_value = max_a.get(key)
        max_b_value = max_b.get(key)
        max_values_a.append(max_a_value)
        max_values_b.append(max_b_value)
        missing_a.append(value_a is None)
        missing_b.append(value_b is None)
        max_extra_a.append(
            0.0
            if value_a is None or max_a_value is None
            else max(0.0, max_a_value - value_a)
        )
        max_extra_b.append(
            0.0
            if value_b is None or max_b_value is None
            else max(0.0, max_b_value - value_b)
        )

    if not labels:
        return

    x = range(len(labels))
    width = 0.38
    bars_a = ax.bar([v - width / 2 for v in x], values_a, width, label=log_a.name)
    bars_b = ax.bar([v + width / 2 for v in x], values_b, width, label=log_b.name)
    color_a = bars_a[0].get_facecolor()
    color_b = bars_b[0].get_facecolor()
    ax.bar(
        [v - width / 2 for v in x],
        max_extra_a,
        width,
        bottom=values_a,
        color=color_a,
        alpha=0.35,
        hatch="//",
        edgecolor=color_a,
        label="Max extension",
    )
    ax.bar(
        [v + width / 2 for v in x],
        max_extra_b,
        width,
        bottom=values_b,
        color=color_b,
        alpha=0.35,
        hatch="//",
        edgecolor=color_b,
        label="_nolegend_",
    )

    ax.set_ylabel(y_label)
    ax.set_title(title)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels, rotation=25, ha="right")
    ax.grid(axis="y", linestyle="--", alpha=0.35)
    ax.legend()

    annotate_stat_labels(ax, bars_a, missing_a)
    annotate_stat_labels(ax, bars_b, missing_b)
    annotate_max_labels(ax, bars_a, missing_a, max_values_a)
    annotate_max_labels(ax, bars_b, missing_b, max_values_b)


def build_system_usage_plot(
    ax,
    log_a: Path,
    log_b: Path,
    times_a: List[float],
    cpu_a: List[float],
    mem_a: List[float],
    times_b: List[float],
    cpu_b: List[float],
    mem_b: List[float],
    title: str,
) -> None:
    if not times_a and not times_b:
        return

    cpu_line_a = ax.plot(
        times_a,
        cpu_a,
        color="tab:blue",
        label=f"{log_a.name} CPU (%)",
        linewidth=1.5,
    )
    cpu_line_b = ax.plot(
        times_b,
        cpu_b,
        color="tab:cyan",
        label=f"{log_b.name} CPU (%)",
        linewidth=1.5,
    )
    ax.set_ylabel("CPU usage (%)")
    ax.set_xlabel("Time (s)")
    ax.set_title(title)
    ax.grid(axis="both", linestyle="--", alpha=0.35)

    mem_axis = ax.twinx()
    mem_line_a = mem_axis.plot(
        times_a,
        mem_a,
        color="tab:orange",
        label=f"{log_a.name} Mem (GB)",
        linewidth=1.5,
        linestyle="--",
    )
    mem_line_b = mem_axis.plot(
        times_b,
        mem_b,
        color="tab:red",
        label=f"{log_b.name} Mem (GB)",
        linewidth=1.5,
        linestyle="--",
    )
    mem_axis.set_ylabel("Memory usage (GB)")

    lines = cpu_line_a + cpu_line_b + mem_line_a + mem_line_b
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
        description="Compare LIO timing metrics and system usage time series."
    )
    parser.add_argument("logs", nargs="*", type=Path, help="Two log file paths to compare.")
    parser.add_argument(
        "--stat",
        choices=sorted(STAT_FUNCS.keys()),
        default="mean",
        help="Statistic to plot for each metric.",
    )
    parser.add_argument("--output", type=Path, default='build/timing_comparison.png',help="Save the plot to a file instead of showing it.")
    parser.add_argument("--title", type=str, default='Comparison of LIO Timing Metrics', help="Optional plot title override.")
    args = parser.parse_args()

    if len(args.logs) == 2:
        log_a, log_b = args.logs
    elif len(args.logs) == 0:
        log_a, log_b = prompt_for_logs()
    else:
        raise SystemExit("Please provide two log files or run without arguments to select.")

    if not log_a.exists() or not log_b.exists():
        raise SystemExit("One or both log files do not exist.")

    timing_labels = [(label, key) for label, key, _ in TIMING_METRICS]
    timing_values_a = collect_timings(log_a, TIMING_METRICS)
    timing_values_b = collect_timings(log_b, TIMING_METRICS)
    timing_stats_a = build_stats(timing_values_a, args.stat, timing_labels)
    timing_stats_b = build_stats(timing_values_b, args.stat, timing_labels)
    timing_max_a = build_stats(timing_values_a, "max", timing_labels)
    timing_max_b = build_stats(timing_values_b, "max", timing_labels)

    system_times_a, system_cpu_a, system_mem_a = collect_system_usage_series(log_a)
    system_times_b, system_cpu_b, system_mem_b = collect_system_usage_series(log_b)

    stat_label = args.stat.upper() if args.stat != "p95" else "P95"

    plot_specs = []
    if metrics_present(timing_stats_a, timing_stats_b, timing_labels):
        plot_specs.append(
            (
                timing_labels,
                timing_stats_a,
                timing_stats_b,
                timing_max_a,
                timing_max_b,
                f"{stat_label} (ms)",
                "Timing metrics",
            )
        )
    if system_times_a or system_times_b:
        plot_specs.append(("system_usage", "System usage"))

    if not plot_specs:
        raise SystemExit("No timing or system metrics found in the selected logs.")

    import matplotlib.pyplot as plt

    fig_width = max(8.0, 0.9 * len(timing_labels))
    fig_height = 5.0 * len(plot_specs)
    fig, axes = plt.subplots(nrows=len(plot_specs), figsize=(fig_width, fig_height))
    if len(plot_specs) == 1:
        axes = [axes]

    for ax, spec in zip(axes, plot_specs):
        if spec[0] == "system_usage":
            build_system_usage_plot(
                ax,
                log_a,
                log_b,
                system_times_a,
                system_cpu_a,
                system_mem_a,
                system_times_b,
                system_cpu_b,
                system_mem_b,
                spec[1],
            )
            continue
        metrics, stats_a, stats_b, max_a, max_b, y_label, subtitle = spec
        build_plot(
            ax,
            log_a,
            log_b,
            stats_a,
            stats_b,
            max_a,
            max_b,
            metrics,
            y_label,
            subtitle,
        )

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
