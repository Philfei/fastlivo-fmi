#!/usr/bin/env python3
"""
Plot LIO feature counts from log files.

Usage:
  python script/plot_lio_features.py build/logs/LIO_no_omp.log
  python script/plot_lio_features.py log_a.log log_b.log --output build/lio_features_compare.png
"""

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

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


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot LIO feature counts from log files.")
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

    fig, ax = plt.subplots(figsize=(10.0, 5.0))
    line_styles = ["-", "--"]

    for idx, (path, raw, state, map_counts, effective) in enumerate(series):
        x_values = list(range(1, len(raw) + 1))
        plot_feature_series(
            ax,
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

    ax.set_xlabel("Frame index")
    ax.set_ylabel("Feature count")
    ax.set_title(args.title)
    ax.grid(True, linestyle=":", linewidth=0.8, alpha=0.6)
    ax.legend(ncol=2)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)


if __name__ == "__main__":
    main()
