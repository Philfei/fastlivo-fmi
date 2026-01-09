#!/usr/bin/env python3
"""
Plot LIO feature counts from log files.

Usage:
  python script/plot_lio_features.py build/logs/LIO_no_omp.log
  python script/plot_lio_features.py log_a.log log_b.log --output build/lio_features_compare.png
"""

import argparse
import re
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


FEATURE_PATTERN = re.compile(
    r"\[\s*LIO\s*\]\s*features:\s*raw\s*(\d+)\s*->\s*down\s*(\d+)\s*->\s*effective\s*(\d+)",
    re.IGNORECASE,
)

FEATURE_COLORS: Dict[str, str] = {
    "raw": "#1f77b4",
    "down": "#ff7f0e",
    "effective": "#2ca02c",
}
LOG_COLORS: List[str] = ["#1f77b4", "#d62728"]


def parse_features(path: Path) -> Tuple[List[int], List[int], List[int]]:
    raw: List[int] = []
    down: List[int] = []
    effective: List[int] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            match = FEATURE_PATTERN.search(line)
            if not match:
                continue
            raw.append(int(match.group(1)))
            down.append(int(match.group(2)))
            effective.append(int(match.group(3)))
    return raw, down, effective


def log_label(path: Path) -> str:
    return path.stem or path.name


def plot_feature_series(
    ax: plt.Axes,
    x_values: List[int],
    raw: List[int],
    down: List[int],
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
            down,
            linestyle=line_style,
            color=FEATURE_COLORS["down"] if mode == 3 else log_color,
            label=f"{label_prefix} down",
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
        choices=(0, 1, 2, 3),
        default=3,
        help="Plot mode: 0=raw, 1=down, 2=effective, 3=all.",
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
        raw, down, effective = parse_features(path)
        if not raw:
            raise SystemExit(f"No feature records found in {path}.")
        series.append((path, raw, down, effective))

    fig, ax = plt.subplots(figsize=(10.0, 5.0))
    line_styles = ["-", "--"]

    for idx, (path, raw, down, effective) in enumerate(series):
        x_values = list(range(1, len(raw) + 1))
        plot_feature_series(
            ax,
            x_values,
            raw,
            down,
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
