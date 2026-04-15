#!/usr/bin/env python3
"""
Downsample a trajectory text file by keeping every Nth non-empty line.

Usage:
  python script/downsample_trajectory.py build/logs/traj.txt
  python script/downsample_trajectory.py build/logs/traj.txt --step 10
  python script/downsample_trajectory.py build/logs/traj.txt --output build/logs/traj_ds10.txt
"""

import argparse
from pathlib import Path


def default_output_path(path: Path, step: int) -> Path:
    if path.suffix:
        return path.with_name(f"{path.stem}_ds{step}{path.suffix}")
    return path.with_name(f"{path.name}_ds{step}")


def downsample_trajectory(input_path: Path, output_path: Path, step: int) -> None:
    kept = 0
    total = 0
    with input_path.open("r", encoding="utf-8", errors="ignore") as src, output_path.open(
        "w", encoding="utf-8"
    ) as dst:
        for line in src:
            if not line.strip():
                continue
            if total % step == 0:
                dst.write(line)
                kept += 1
            total += 1

    print(f"Wrote {output_path} (kept {kept} / {total} trajectory rows, step={step}).")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Downsample a trajectory file by keeping every Nth non-empty row."
    )
    parser.add_argument("trajectory", type=Path, help="Input trajectory file path.")
    parser.add_argument(
        "--step",
        type=int,
        default=10,
        help="Keep one row every N rows. Default: 10.",
    )
    parser.add_argument("--output", type=Path, help="Output trajectory file path.")
    args = parser.parse_args()

    if not args.trajectory.exists():
        raise SystemExit(f"Trajectory file not found: {args.trajectory}")
    if args.step <= 0:
        raise SystemExit("--step must be a positive integer.")

    output_path = args.output or default_output_path(args.trajectory, args.step)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    downsample_trajectory(args.trajectory, output_path, args.step)


if __name__ == "__main__":
    main()
