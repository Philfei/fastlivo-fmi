#!/usr/bin/env python3
"""
Remove DBG lines from a log file and write a cleaned copy.

Usage:
  python script/strip_dbg_logs.py build/logs/LIO_no_omp.log
  python script/strip_dbg_logs.py build/logs/LIO_no_omp.log --output build/logs/LIO_no_omp_no_dbg.log
"""

import argparse
import re
from pathlib import Path


DBG_PATTERN = re.compile(r"\bDBG\b|\bDBG\[")


def default_output_path(path: Path) -> Path:
    if path.suffix:
        return path.with_name(f"{path.stem}_no_dbg{path.suffix}")
    return path.with_name(f"{path.name}_no_dbg")


def strip_dbg_lines(input_path: Path, output_path: Path) -> None:
    removed = 0
    kept = 0
    with input_path.open("r", encoding="utf-8", errors="ignore") as src, output_path.open(
        "w", encoding="utf-8"
    ) as dst:
        for line in src:
            if DBG_PATTERN.search(line):
                removed += 1
                continue
            dst.write(line)
            kept += 1
    print(f"Wrote {output_path} (kept {kept} lines, removed {removed} DBG lines).")


def main() -> None:
    parser = argparse.ArgumentParser(description="Remove DBG lines from a log file.")
    parser.add_argument("log", type=Path, help="Input log file path.")
    parser.add_argument("--output", type=Path, help="Output log path.")
    args = parser.parse_args()

    if not args.log.exists():
        raise SystemExit(f"Log file not found: {args.log}")

    output_path = args.output or default_output_path(args.log)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    strip_dbg_lines(args.log, output_path)


if __name__ == "__main__":
    main()
