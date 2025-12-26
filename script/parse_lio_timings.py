#!/usr/bin/env python3
"""
Parse LIO log files and report timing statistics for key stages.

Usage:
  python script/parse_lio_timings.py build/logs/LIO_20251215142403.log [...]
"""

import argparse
import re
import statistics
from collections import defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Tuple


METRIC_PATTERNS: List[Tuple[str, re.Pattern]] = [
    ("imu_process_ms", re.compile(r"IMU process time:\s*([\d.]+)\s*ms")),
    ("build_voxel_map_ms", re.compile(r"Build voxel map.*time:\s*([\d.]+)\s*ms")),
    ("downsample_ms", re.compile(r"downsample time:\s*([\d.]+)\s*ms")),
    ("icp_ms", re.compile(r"icp time:\s*([\d.]+)\s*ms")),
    ("update_map_ms", re.compile(r"update map time:\s*([\d.]+)\s*ms")),
    ("state_estimation_ms", re.compile(r"State estimation and mapping total time:\s*([\d.]+)\s*ms")),
    ("frontend_ms", re.compile(r"Frontend total time:\s*([\d.]+)\s*ms")),
    ("build_residual_ms", re.compile(r"build residual time\s*([\d.]+)\s*ms")),
    ("ekf_ms", re.compile(r"ekf time\s*([\d.]+)\s*ms")),
]


def collect_timings(paths: Iterable[Path]) -> Dict[str, List[float]]:
    values: Dict[str, List[float]] = defaultdict(list)
    for path in paths:
        with path.open("r", encoding="utf-8") as f:
            for line in f:
                for name, pattern in METRIC_PATTERNS:
                    match = pattern.search(line)
                    if match:
                        values[name].append(float(match.group(1)))
    return values


def summarize(values: List[float]) -> Tuple[int, float, float, float]:
    return len(values), min(values), statistics.mean(values), max(values)


def format_row(name: str, values: List[float]) -> str:
    count, min_v, mean_v, max_v = summarize(values)
    return f"{name:24s} {count:6d} {min_v:10.3f} {mean_v:10.3f} {max_v:10.3f}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Parse LIO timing metrics from log files.")
    parser.add_argument("logs", nargs="+", type=Path, help="Log file paths to parse.")
    args = parser.parse_args()

    paths = [p for p in args.logs if p.exists()]
    if not paths:
        raise SystemExit("No valid log files provided.")

    timing_values = collect_timings(paths)
    if not timing_values:
        raise SystemExit("No timing metrics found.")

    header = "Metric                   count       min       mean        max"
    sep = "-" * len(header)
    print(f"Parsed {len(paths)} file(s):")
    print(header)
    print(sep)
    for name, _ in METRIC_PATTERNS:
        if name not in timing_values:
            continue
        print(format_row(name, timing_values[name]))


if __name__ == "__main__":
    main()
