#!/usr/bin/env python3
"""One pre-flight command for the garage-to-barn autonomy stack.

Runs the simulation suites in order and prints a single GO / NO-GO
scorecard. Exit 0 only when every enabled suite exits 0.

    python3 tools/run_all_sims.py
    python3 tools/run_all_sims.py --quick
    python3 tools/run_all_sims.py --suite full_mission --suite controller_hil
    python3 tools/run_all_sims.py --json-out /tmp/sims.json --md-out /tmp/sims.md

``--quick`` still runs every selected suite. The pre-flight corpus uses a
smaller Monte Carlo so a smoke check finishes sooner.

``tools/analyze_real_recordings.py`` is included only when that file is
present and the recordings directory exists. It is not a failure when it
is absent. Asking for ``--suite recordings`` when it cannot run is a failure.

Exit 2 on a bad invocation.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

_REPO = Path(__file__).resolve().parents[1]

# Same default the preflight harness uses when this flag is omitted.
DEFAULT_RECORDINGS = Path("/Users/kevinmoses/.gemini/antigravity/scratch/walle_recordings")

CORE_SUITES = (
    "preflight",
    "closed_loop",
    "full_mission",
    "controller_hil",
    "generalize_detour",
)
RECORDINGS_SUITE = "recordings"
SUITE_CHOICES = CORE_SUITES + (RECORDINGS_SUITE,)

Runner = Callable[[Sequence[str], Path], tuple[int, str, str]]


@dataclass
class SuiteRow:
    name: str
    passed: bool
    duration_s: float
    metric: str
    returncode: int


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run the WALL-E pre-flight simulation stack and print GO / NO-GO.",
    )
    parser.add_argument(
        "--suite",
        action="append",
        choices=SUITE_CHOICES,
        default=None,
        help="run one suite (repeat to run several). Default: all five, plus recordings when available",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="smaller preflight Monte Carlo; the other suites still run in full",
    )
    parser.add_argument(
        "--recordings-dir",
        type=Path,
        default=None,
        help="gate-pass recordings passed to preflight and, when present, the recordings analyzer",
    )
    parser.add_argument("--json-out", type=Path, default=None)
    parser.add_argument("--md-out", type=Path, default=None)
    return parser.parse_args(argv)


def analyzer_path(repo: Path) -> Path:
    return repo / "tools" / "analyze_real_recordings.py"


def resolve_recordings(args: argparse.Namespace) -> Path:
    if args.recordings_dir is not None:
        return Path(args.recordings_dir)
    return DEFAULT_RECORDINGS


def recordings_available(args: argparse.Namespace, repo: Path) -> bool:
    return analyzer_path(repo).is_file() and resolve_recordings(args).is_dir()


def selected_names(args: argparse.Namespace, repo: Path) -> list[str]:
    if args.suite:
        names: list[str] = []
        for name in args.suite:
            if name not in names:
                names.append(name)
        return names
    names = list(CORE_SUITES)
    if recordings_available(args, repo):
        names.append(RECORDINGS_SUITE)
    return names


def command_for(name: str, args: argparse.Namespace, repo: Path) -> list[str]:
    py = sys.executable
    tools = repo / "tools"
    if name == "preflight":
        cmd = [py, str(tools / "preflight_sim.py")]
        if args.recordings_dir is not None:
            cmd.extend(["--recordings-dir", str(args.recordings_dir)])
        if args.quick:
            cmd.extend([
                "--trials", "4",
                "--stile-extra", "0",
                "--latency-repeats", "2",
                "--max-recording-frames", "2",
            ])
        return cmd
    if name == "closed_loop":
        return [py, str(tools / "sim_closed_loop.py"), "--suite"]
    if name == "full_mission":
        return [py, str(tools / "sim_full_mission.py"), "--suite"]
    if name == "controller_hil":
        return [py, str(tools / "sim_controller_hil.py"), "--suite"]
    if name == "generalize_detour":
        return [py, str(tools / "sim_generalize_and_detour.py"), "--suite"]
    if name == RECORDINGS_SUITE:
        return [
            py,
            str(analyzer_path(repo)),
            "--recordings-dir",
            str(resolve_recordings(args)),
        ]
    raise ValueError(name)


def key_metric(name: str, text: str, returncode: int) -> str:
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if name == "preflight":
        for ln in reversed(lines):
            if ln.upper().startswith("VERDICT"):
                return " ".join(ln.split())
    for ln in reversed(lines):
        if "passed" in ln or ln.startswith("Detours"):
            return " ".join(ln.split())
    if lines:
        return " ".join(lines[-1].split())
    return f"exit {returncode}"


def format_scorecard(rows: Sequence[SuiteRow]) -> str:
    go = bool(rows) and all(row.passed for row in rows)
    headers = ("Suite", "Result", "Duration", "Metric")
    body = [
        (
            row.name,
            "PASS" if row.passed else "FAIL",
            f"{row.duration_s:.1f}s",
            row.metric,
        )
        for row in rows
    ]
    widths = [len(cell) for cell in headers]
    for record in body:
        for index, cell in enumerate(record):
            widths[index] = max(widths[index], len(cell))

    def line(cells: Sequence[str]) -> str:
        return "  ".join(cell.ljust(widths[i]) for i, cell in enumerate(cells)).rstrip()

    lines = [
        "PRE-FLIGHT SIMS  GO / NO-GO",
        "",
        line(headers),
        line(tuple("-" * width for width in widths)),
    ]
    lines.extend(line(record) for record in body)
    lines.append("")
    lines.append(f"VERDICT  {'GO' if go else 'NO-GO'}")
    return "\n".join(lines)


def format_markdown(rows: Sequence[SuiteRow]) -> str:
    go = bool(rows) and all(row.passed for row in rows)
    lines = [
        "# Pre-flight simulation scorecard",
        "",
        f"Verdict: **{'GO' if go else 'NO-GO'}**",
        "",
        "| Suite | Result | Duration | Metric |",
        "| --- | --- | --- | --- |",
    ]
    for row in rows:
        result = "PASS" if row.passed else "FAIL"
        metric = row.metric.replace("|", "/")
        lines.append(
            f"| {row.name} | {result} | {row.duration_s:.1f}s | {metric} |"
        )
    lines.append("")
    return "\n".join(lines)


def to_json(rows: Sequence[SuiteRow]) -> dict:
    go = bool(rows) and all(row.passed for row in rows)
    return {
        "verdict": "GO" if go else "NO-GO",
        "go": go,
        "suites": [
            {
                "name": row.name,
                "passed": row.passed,
                "result": "PASS" if row.passed else "FAIL",
                "duration_s": round(row.duration_s, 3),
                "metric": row.metric,
                "returncode": row.returncode,
            }
            for row in rows
        ],
    }


def _unavailable_recordings(args: argparse.Namespace, repo: Path) -> Optional[str]:
    if not analyzer_path(repo).is_file():
        return "analyze_real_recordings.py is not present"
    recordings = resolve_recordings(args)
    if not recordings.is_dir():
        return f"recordings dir is absent ({recordings})"
    return None


def run_plan(
    args: argparse.Namespace,
    repo: Path,
    runner: Runner,
) -> list[SuiteRow]:
    rows: list[SuiteRow] = []
    for name in selected_names(args, repo):
        if name == RECORDINGS_SUITE:
            reason = _unavailable_recordings(args, repo)
            if reason is not None:
                rows.append(SuiteRow(name, False, 0.0, reason, 1))
                continue
        argv = command_for(name, args, repo)
        started = time.perf_counter()
        try:
            code, out, err = runner(argv, repo)
        except Exception as exc:
            code, out, err = 1, "", f"{type(exc).__name__}: {exc}"
        duration = time.perf_counter() - started
        text = "\n".join(part for part in (out, err) if part)
        rows.append(SuiteRow(
            name=name,
            passed=code == 0,
            duration_s=duration,
            metric=key_metric(name, text, code),
            returncode=code,
        ))
    return rows


def subprocess_runner(argv: Sequence[str], cwd: Path) -> tuple[int, str, str]:
    print(f"\n=== {' '.join(argv)} ===", flush=True)
    proc = subprocess.Popen(
        list(argv),
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    chunks: list[str] = []
    assert proc.stdout is not None
    for line in proc.stdout:
        sys.stdout.write(line)
        sys.stdout.flush()
        chunks.append(line)
    return proc.wait(), "".join(chunks), ""


def _write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def main(argv: Optional[Sequence[str]] = None, runner: Optional[Runner] = None) -> int:
    args = parse_args(argv)
    repo = _REPO
    rows = run_plan(args, repo, runner or subprocess_runner)
    go = bool(rows) and all(row.passed for row in rows)
    print()
    print(format_scorecard(rows))
    if args.json_out is not None:
        _write(args.json_out, json.dumps(to_json(rows), indent=2) + "\n")
    if args.md_out is not None:
        _write(args.md_out, format_markdown(rows))
    return 0 if go else 1


if __name__ == "__main__":
    sys.exit(main())
