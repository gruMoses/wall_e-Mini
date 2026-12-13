#!/usr/bin/env python3
"""Post-drive engineering report for WALL-E ``arm_*.log`` / ``run_*.log`` files.

Usage:
    python3 tools/drive_report.py logs/arm_20261212_153905.log
    python3 tools/drive_report.py --latest 3 --logs-dir logs
    python3 tools/drive_report.py logs/arm_*.log --format json --out /tmp/report.json

Read-only: it streams each log and prints a Markdown scorecard (or JSON).
Exit code 0, or 2 when no log was found.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pi_app.diagnostics.drive_report import (  # noqa: E402
    analyze_drive_log, list_drive_logs, render_markdown,
)

DEFAULT_LOGS_DIR = Path(__file__).resolve().parents[1] / "logs"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("logs", nargs="*", help="log files to analyze")
    ap.add_argument("--latest", nargs="?", type=int, const=1, default=None, metavar="N",
                    help="analyze the newest N logs in --logs-dir (default 1)")
    ap.add_argument("--logs-dir", default=str(DEFAULT_LOGS_DIR))
    ap.add_argument("--format", choices=("md", "json"), default="md")
    ap.add_argument("--out", help="write the report here instead of stdout")
    ap.add_argument("--gsv", help="optional logs/gsv_*.jsonl for a per-band summary")
    ap.add_argument("--stride", type=int, default=1,
                    help="parse one plain tick in N (0 = automatic by file size)")
    args = ap.parse_args(argv)

    paths = [Path(p) for p in args.logs]
    if args.latest:
        paths += [Path(args.logs_dir) / e["name"] for e in list_drive_logs(args.logs_dir, args.latest)]
    if not paths:
        print("No logs given or found.", file=sys.stderr)
        return 2

    reports = []
    timings = []
    for p in paths:
        t0 = time.perf_counter()
        reports.append(analyze_drive_log(p, gsv_path=args.gsv, stride=args.stride or None))
        timings.append((p.name, time.perf_counter() - t0, p.stat().st_size))

    if args.format == "json":
        text = json.dumps(reports[0] if len(reports) == 1 else reports, indent=2)
    else:
        text = "# WALL-E drive reports\n\n" + "\n".join(render_markdown(r) for r in reports)
    if args.out:
        Path(args.out).write_text(text + "\n")
        print(f"Wrote {args.out}", file=sys.stderr)
    else:
        print(text)
    for name, dt, size in timings:
        print(f"{name}: {size / 1e6:.1f} MB in {dt:.2f} s", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
