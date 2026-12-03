#!/usr/bin/env python3
"""Route one KiCad board with a native Copperline build."""

import argparse
from pathlib import Path
import os
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path, help="input KiCad PCB")
    parser.add_argument("--router", type=Path, default=root / "build" /
                        ("router.exe" if os.name == "nt" else "router"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--memory-mb", type=int, default=400)
    parser.add_argument("--timeout", type=int, default=600)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    router = args.router.resolve()
    board = args.board.resolve()
    if not router.is_file():
        parser.error(f"router not found: {router}; build it or pass --router")
    if not board.is_file():
        parser.error(f"board not found: {board}")
    if min(args.threads, args.memory_mb, args.timeout) < 1:
        parser.error("--threads, --memory-mb and --timeout must be at least 1")

    output = (args.output or board.with_name(board.stem + ".routed.kicad_pcb")).resolve()
    report = (args.report or output.with_suffix(".report.json")).resolve()
    stdout_path = output.with_suffix(".stdout.txt").resolve()
    stderr_path = output.with_suffix(".stderr.txt").resolve()
    if len({board, router, output, report, stdout_path, stderr_path}) != 6:
        parser.error("input, router, output, report and logs must be distinct paths")

    command = [str(router), "route", str(board), "--json", "--no-board-echo",
               "--threads", str(args.threads), "--seed", str(args.seed),
               "--timeout", str(args.timeout), "--memory-budget-mb", str(args.memory_mb),
               "--time-stages", "--report", str(report), "--output", str(output)]
    try:
        with stdout_path.open("wb") as stdout, stderr_path.open("wb") as stderr:
            result = subprocess.run(command, stdout=stdout, stderr=stderr, check=False)
    except OSError as exc:
        parser.exit(1, f"route: {exc}\n")
    print(f"Router exit: {result.returncode}; logs: {stdout_path}, {stderr_path}",
          file=sys.stderr)
    return result.returncode if result.returncode >= 0 else 128 - result.returncode


if __name__ == "__main__":
    sys.exit(main())
