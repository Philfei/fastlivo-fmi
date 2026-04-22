#!/usr/bin/env python3
"""
Merge trajectory and condition logs by timestamp.

Output columns:
  1. shared timestamp
  2-4. traj.txt columns 2-4
  5. cond.txt column 2
  6. cond.txt column 5

Usage:
  python3 script/merge_traj_cond.py build/logs/traj.txt build/logs/cond.txt
  python3 script/merge_traj_cond.py build/logs/traj.txt build/logs/cond.txt --output build/logs/traj_cond.txt
"""

import argparse
from pathlib import Path
from typing import Dict, List, Tuple


def read_traj(path: Path) -> Dict[str, Tuple[str, str, str]]:
    rows: Dict[str, Tuple[str, str, str]] = {}
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 4:
                continue
            rows[parts[0]] = (parts[1], parts[2], parts[3])
    return rows


def read_cond(path: Path) -> Dict[str, Tuple[str, str]]:
    rows: Dict[str, Tuple[str, str]] = {}
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            if len(parts) < 5:
                continue
            rows[parts[0]] = (parts[1], parts[4])
    return rows


def default_output_path(traj_path: Path) -> Path:
    if traj_path.suffix:
        return traj_path.with_name(f"{traj_path.stem}_cond{traj_path.suffix}")
    return traj_path.with_name(f"{traj_path.name}_cond")


def merge_rows(
    traj_rows: Dict[str, Tuple[str, str, str]],
    cond_rows: Dict[str, Tuple[str, str]],
) -> List[str]:
    timestamps = sorted(set(traj_rows) & set(cond_rows), key=float)
    merged: List[str] = []
    start_ts = float(timestamps[0])
    for ts in timestamps:
        traj_xyz = traj_rows[ts]
        cond_vals = cond_rows[ts]
        merged.append(f"{float(ts) - start_ts} {traj_xyz[0]} {traj_xyz[1]} {traj_xyz[2]} {cond_vals[0]} {cond_vals[1]}")
    return merged


def main() -> None:
    parser = argparse.ArgumentParser(description="Merge traj.txt and cond.txt by timestamp.")
    parser.add_argument("traj", type=Path, help="Trajectory file path.")
    parser.add_argument("cond", type=Path, help="Condition file path.")
    parser.add_argument("--output", type=Path, help="Merged output file path.")
    args = parser.parse_args()

    if not args.traj.exists():
        raise SystemExit(f"Trajectory file not found: {args.traj}")
    if not args.cond.exists():
        raise SystemExit(f"Condition file not found: {args.cond}")

    traj_rows = read_traj(args.traj)
    cond_rows = read_cond(args.cond)
    merged = merge_rows(traj_rows, cond_rows)
    if not merged:
        raise SystemExit("No shared timestamps found between traj and cond files.")

    output_path = args.output or default_output_path(args.traj)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(merged) + "\n", encoding="utf-8")
    print(f"Wrote {output_path} ({len(merged)} rows).")


if __name__ == "__main__":
    main()
