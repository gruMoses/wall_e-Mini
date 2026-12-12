#!/usr/bin/env python3
"""Offline signal and sky-obstruction analysis of the rover's GSV logs.

Reads one or more ``logs/gsv_YYYYMMDD.jsonl`` files written by
``pi_app/hardware/rtk_gsv.py`` (one JSON line per read; ``sats`` rows are
``[system, sv, elevation, azimuth, cn0, band, used]``) and prints:

1. Fix-quality transitions and a 15-minute timeline (fix, median C/N0,
   median L1-class / L5-class C/N0 above 60 deg, dual-band SVs >= 35 dB-Hz).
2. Elevation bucket x band: median / max C/N0.
3. Azimuth obstruction profile, 8 sectors, elevation 15-55 deg: median and
   p90 C/N0 of every tracked signal.
4. Per-epoch dual-band SV counts at 25 / 30 / 35 / 38 / 40 dB-Hz.

A "dual-band SV" is one satellite seen on both its L1-class band (GPS L1,
Galileo E1, BeiDou B1I, QZSS L1) and its L5-class band (GPS L5, Galileo
E5a, BeiDou B2a, QZSS L5), each with a C/N0 at or above the threshold.

Times are the Pi's local time from ``ts_iso`` (CST on the robot), so the
output does not depend on the time zone of the machine that runs this.

Usage:
    python3 tools/analyze_gsv.py logs/gsv_20261212.jsonl
    python3 tools/analyze_gsv.py logs/gsv_*.jsonl --start 09:00 --end 11:30
    python3 tools/analyze_gsv.py logs/gsv_2026121*.jsonl \\
        --compare "2026-12-11 13:34,2026-12-11 15:19" "2026-12-11 16:22,2026-12-11 17:06"

``--start`` / ``--end`` take ``HH:MM[:SS]`` (time of day, any date) or
``YYYY-MM-DD HH:MM[:SS]``. The end is exclusive. Standard library only.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime, time as dtime
from pathlib import Path

L1_CLASS = {"GPS": "L1", "GAL": "E1", "BDS": "B1I", "QZSS": "L1"}
L5_CLASS = {"GPS": "L5", "GAL": "E5a", "BDS": "B2a", "QZSS": "L5"}
# GLONASS L1 counts as L1-class for the C/N0 medians; it has no L5 partner.
L1_BANDS = set(L1_CLASS.items()) | {("GLO", "L1")}
L5_BANDS = set(L5_CLASS.items())

ELEVATION_BUCKETS = ((0, 15), (15, 30), (30, 45), (45, 60), (60, 91))
SECTORS = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
SECTOR_EL = (15, 55)
THRESHOLDS = (25, 30, 35, 38, 40)
TIMELINE_MIN = 15
DUAL_MIN_EL = 15
FIX_NAMES = {0: "none", 1: "GPS", 2: "DGPS", 4: "RTK fixed", 5: "RTK float", 6: "dead rec"}
_SYSTEM_ORDER = ("GPS", "GAL", "BDS", "GLO", "QZSS", "NAVIC")


@dataclass
class Sat:
    system: str
    sv: int
    el: int | None
    az: int | None
    cn0: int | None
    band: str
    used: int | None


@dataclass
class Epoch:
    t: datetime
    fix: int | None
    sats_used: int | None
    hdop: float | None
    diff_age_s: float | None
    sats: list[Sat] = field(default_factory=list)


# ---------------------------------------------------------------- loading


def parse_record(rec: dict) -> Epoch | None:
    """One JSONL record -> Epoch, or None when it has no usable time."""
    t = None
    iso = rec.get("ts_iso")
    if isinstance(iso, str):
        try:
            t = datetime.strptime(iso, "%Y-%m-%d %H:%M:%S")
        except ValueError:
            t = None
    if t is None and isinstance(rec.get("ts"), (int, float)):
        t = datetime.fromtimestamp(rec["ts"])
    if t is None:
        return None
    sats = []
    for row in rec.get("sats") or []:
        if not isinstance(row, list) or len(row) < 6:
            continue
        system, sv, el, az, cn0, band = row[:6]
        used = row[6] if len(row) > 6 else None
        if not isinstance(sv, int):
            continue
        sats.append(Sat(str(system), sv, _num(el), _num(az), _num(cn0), str(band), used))
    return Epoch(t=t, fix=_num(rec.get("fix")), sats_used=_num(rec.get("sats_used")),
                 hdop=rec.get("hdop"), diff_age_s=rec.get("diff_age_s"), sats=sats)


def _num(v):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def load_epochs(paths: list[Path]) -> tuple[list[Epoch], int]:
    """Read every file; returns (epochs sorted by time, malformed line count)."""
    epochs: list[Epoch] = []
    bad = 0
    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                try:
                    rec = json.loads(line)
                except json.JSONDecodeError:
                    bad += 1
                    continue
                ep = parse_record(rec) if isinstance(rec, dict) else None
                if ep is None:
                    bad += 1
                    continue
                epochs.append(ep)
    epochs.sort(key=lambda e: e.t)
    return epochs, bad


# ---------------------------------------------------------------- time filter


def parse_when(s: str) -> datetime | dtime:
    """``HH:MM[:SS]`` -> time of day; ``YYYY-MM-DD HH:MM[:SS]`` (or with a
    ``T``) -> datetime. Raises ValueError."""
    s = s.strip()
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M", "%Y-%m-%dT%H:%M:%S", "%Y-%m-%dT%H:%M"):
        try:
            return datetime.strptime(s, fmt)
        except ValueError:
            pass
    for fmt in ("%H:%M:%S", "%H:%M"):
        try:
            return datetime.strptime(s, fmt).time()
        except ValueError:
            pass
    raise ValueError(f"cannot read time {s!r}; use HH:MM[:SS] or YYYY-MM-DD HH:MM[:SS]")


def _after(t: datetime, bound) -> bool:
    return (t.time() if isinstance(bound, dtime) else t) >= bound


def _before(t: datetime, bound) -> bool:
    return (t.time() if isinstance(bound, dtime) else t) < bound


def filter_epochs(epochs: list[Epoch], start=None, end=None) -> list[Epoch]:
    return [e for e in epochs
            if (start is None or _after(e.t, start)) and (end is None or _before(e.t, end))]


# ---------------------------------------------------------------- statistics


def median(vals):
    return statistics.median(vals) if vals else None


def percentile(vals, p: float):
    """Nearest-rank percentile; None for an empty list."""
    if not vals:
        return None
    s = sorted(vals)
    k = max(1, math.ceil(p / 100.0 * len(s)))
    return s[k - 1]


def tracked(s: Sat) -> bool:
    return s.cn0 is not None and s.cn0 > 0


def band_label(s: Sat) -> str:
    return f"{s.system} {s.band}"


def elevation_bucket(el) -> int | None:
    if el is None:
        return None
    for i, (lo, hi) in enumerate(ELEVATION_BUCKETS):
        if lo <= el < hi:
            return i
    return None


def sector_of(az) -> int | None:
    """0 = N (337.5-22.5 deg), 1 = NE, ... 7 = NW."""
    if az is None:
        return None
    return int(((az % 360) + 22.5) // 45) % 8


def dual_band_cn0(ep: Epoch, min_el: float | None = None) -> list[tuple[int, int]]:
    """(L1-class C/N0, L5-class C/N0) for each SV tracked on both bands."""
    l1: dict[tuple[str, int], int] = {}
    l5: dict[tuple[str, int], int] = {}
    for s in ep.sats:
        if not tracked(s):
            continue
        if min_el is not None and (s.el is None or s.el < min_el):
            continue
        key = (s.system, s.sv)
        if L1_CLASS.get(s.system) == s.band:
            l1[key] = s.cn0
        elif L5_CLASS.get(s.system) == s.band:
            l5[key] = s.cn0
    return [(l1[k], l5[k]) for k in l1 if k in l5]


def dual_band_count(ep: Epoch, threshold: float, min_el: float | None = None) -> int:
    return sum(1 for a, b in dual_band_cn0(ep, min_el) if a >= threshold and b >= threshold)


def _fmt(v, nd=0) -> str:
    if v is None:
        return "-"
    if nd:
        return f"{v:.{nd}f}"
    if isinstance(v, float) and not v.is_integer():
        return f"{v:.1f}"   # a median between two values, e.g. 12.5
    return str(int(v))


def _fix_name(fix) -> str:
    return FIX_NAMES.get(fix, str(fix)) if fix is not None else "?"


def _band_sort_key(label: str):
    system, _, band = label.partition(" ")
    rank = _SYSTEM_ORDER.index(system) if system in _SYSTEM_ORDER else len(_SYSTEM_ORDER)
    l5 = (system, band) in L5_BANDS
    return (rank, l5, band)


# ---------------------------------------------------------------- reports


def fix_transitions(epochs: list[Epoch]) -> list[tuple[datetime, int | None, int | None]]:
    """(time, old fix, new fix) at the first epoch and at every change;
    the old fix of the first row is None."""
    out = []
    for i, e in enumerate(epochs):
        if i == 0:
            out.append((e.t, None, e.fix))
        elif e.fix != epochs[i - 1].fix:
            out.append((e.t, epochs[i - 1].fix, e.fix))
    return out


def timeline(epochs: list[Epoch], minutes: int = TIMELINE_MIN) -> list[dict]:
    bins: dict[datetime, list[Epoch]] = {}
    for e in epochs:
        start = e.t.replace(minute=(e.t.minute // minutes) * minutes, second=0, microsecond=0)
        bins.setdefault(start, []).append(e)
    rows = []
    for start in sorted(bins):
        eps = bins[start]
        fixes = Counter(e.fix for e in eps)
        all_cn0 = [s.cn0 for e in eps for s in e.sats if tracked(s)]
        hi_l1 = [s.cn0 for e in eps for s in e.sats
                 if tracked(s) and s.el is not None and s.el > 60 and (s.system, s.band) in L1_BANDS]
        hi_l5 = [s.cn0 for e in eps for s in e.sats
                 if tracked(s) and s.el is not None and s.el > 60 and (s.system, s.band) in L5_BANDS]
        rows.append({
            "start": start,
            "epochs": len(eps),
            "fix": fixes.most_common(1)[0][0],
            "fixed_pct": 100.0 * fixes.get(4, 0) / len(eps),
            "cn0_med": median(all_cn0),
            "hi_l1_med": median(hi_l1),
            "hi_l5_med": median(hi_l5),
            "dual35_med": median([dual_band_count(e, 35) for e in eps]),
        })
    return rows


def elevation_band_table(epochs: list[Epoch]) -> dict[str, list[tuple]]:
    """band label -> per elevation bucket (median, max, n) of C/N0."""
    acc: dict[str, list[list[int]]] = {}
    for e in epochs:
        for s in e.sats:
            if not tracked(s):
                continue
            b = elevation_bucket(s.el)
            if b is None:
                continue
            acc.setdefault(band_label(s), [[] for _ in ELEVATION_BUCKETS])[b].append(s.cn0)
    return {label: [(median(v), max(v) if v else None, len(v)) for v in cols]
            for label, cols in sorted(acc.items(), key=lambda kv: _band_sort_key(kv[0]))}


def azimuth_profile(epochs: list[Epoch], el_range=SECTOR_EL) -> list[tuple]:
    """Per sector: (name, median, p90, n) of C/N0 of every tracked signal
    with el_range[0] <= elevation < el_range[1]."""
    acc: list[list[int]] = [[] for _ in SECTORS]
    lo, hi = el_range
    for e in epochs:
        for s in e.sats:
            if not tracked(s) or s.el is None or not (lo <= s.el < hi):
                continue
            sec = sector_of(s.az)
            if sec is not None:
                acc[sec].append(s.cn0)
    return [(SECTORS[i], median(v), percentile(v, 90), len(v)) for i, v in enumerate(acc)]


def dual_band_counts(epochs: list[Epoch], thresholds=THRESHOLDS) -> dict[int, dict]:
    """threshold -> {median, min, max, p10, p90} of per-epoch counts."""
    out = {}
    for th in thresholds:
        counts = [dual_band_count(e, th) for e in epochs]
        out[th] = {
            "median": median(counts), "min": min(counts) if counts else None,
            "max": max(counts) if counts else None,
            "p10": percentile(counts, 10), "p90": percentile(counts, 90),
        }
    return out


def window_summary(epochs: list[Epoch]) -> dict:
    """The few numbers used to compare two windows."""
    fixes = Counter(e.fix for e in epochs)
    n = len(epochs)
    l1 = [s.cn0 for e in epochs for s in e.sats if tracked(s) and (s.system, s.band) in L1_BANDS]
    l5 = [s.cn0 for e in epochs for s in e.sats if tracked(s) and (s.system, s.band) in L5_BANDS]
    hi_l1 = [s.cn0 for e in epochs for s in e.sats
             if tracked(s) and s.el is not None and s.el > 60 and (s.system, s.band) in L1_BANDS]
    hi_l5 = [s.cn0 for e in epochs for s in e.sats
             if tracked(s) and s.el is not None and s.el > 60 and (s.system, s.band) in L5_BANDS]
    summary = {
        "epochs": n,
        "first": epochs[0].t if epochs else None,
        "last": epochs[-1].t if epochs else None,
        "fixed_pct": 100.0 * fixes.get(4, 0) / n if n else None,
        "sats_used_med": median([e.sats_used for e in epochs if e.sats_used is not None]),
        "hdop_med": median([e.hdop for e in epochs if isinstance(e.hdop, (int, float))]),
        "dual_tracked_med": median([len(dual_band_cn0(e, DUAL_MIN_EL)) for e in epochs]),
        "l1_med": median(l1),
        "l5_med": median(l5),
        "hi_l1_med": median(hi_l1),
        "hi_l5_med": median(hi_l5),
    }
    for th in THRESHOLDS:
        summary[f"dual{th}_med"] = median([dual_band_count(e, th) for e in epochs])
    return summary


# ---------------------------------------------------------------- printing


def print_report(epochs: list[Epoch], out=None) -> None:
    out = out or sys.stdout
    p = lambda *a: print(*a, file=out)  # noqa: E731
    if not epochs:
        p("No GSV epochs in the selected window.")
        return
    s = window_summary(epochs)
    p(f"GSV epochs: {s['epochs']}  {s['first']:%Y-%m-%d %H:%M:%S} .. {s['last']:%Y-%m-%d %H:%M:%S}")
    p(f"RTK fixed {s['fixed_pct']:.0f} %, sats used median {_fmt(s['sats_used_med'])}, "
      f"HDOP median {_fmt(s['hdop_med'], 2)}, dual-band SVs tracked above "
      f"{DUAL_MIN_EL} deg median {_fmt(s['dual_tracked_med'])}")

    p("")
    p("== Fix transitions ==")
    trans = fix_transitions(epochs)
    if len(trans) > 60:
        p(f"({len(trans)} transitions; first 30 and last 30)")
        trans = trans[:30] + trans[-30:]
    for i, (t, old, new) in enumerate(trans):
        before = "start" if i == 0 and old is None else _fix_name(old)
        p(f"  {t:%Y-%m-%d %H:%M:%S}  {before:>9} -> {_fix_name(new)}")

    p("")
    p(f"== {TIMELINE_MIN}-minute timeline ==")
    p(f"  {'start':16} {'n':>4} {'fix':>9} {'fixed%':>6} {'C/N0':>5} {'>60 L1':>6} {'>60 L5':>6} {'dual>=35':>8}")
    for r in timeline(epochs):
        p(f"  {r['start']:%Y-%m-%d %H:%M} {r['epochs']:>4} {_fix_name(r['fix']):>9} "
          f"{r['fixed_pct']:>6.0f} {_fmt(r['cn0_med']):>5} {_fmt(r['hi_l1_med']):>6} "
          f"{_fmt(r['hi_l5_med']):>6} {_fmt(r['dual35_med']):>8}")

    p("")
    p("== C/N0 by elevation and band (median/max dB-Hz) ==")
    heads = [f"{lo}-{min(hi, 90)}" for lo, hi in ELEVATION_BUCKETS]
    p(f"  {'band':10} " + " ".join(f"{h:>9}" for h in heads))
    for label, cells in elevation_band_table(epochs).items():
        p(f"  {label:10} " + " ".join(
            f"{(_fmt(m) + '/' + _fmt(x)) if n else '-':>9}" for m, x, n in cells))

    p("")
    p(f"== Azimuth profile, elevation {SECTOR_EL[0]}-{SECTOR_EL[1]} deg (all tracked signals) ==")
    p(f"  {'sector':6} {'median':>6} {'p90':>5} {'n':>6}")
    for name, med, p90, n in azimuth_profile(epochs):
        p(f"  {name:6} {_fmt(med):>6} {_fmt(p90):>5} {n:>6}")

    p("")
    p("== Dual-band SVs per epoch (both bands at or above the threshold) ==")
    p(f"  {'dB-Hz':>5} {'median':>6} {'p10':>4} {'p90':>4} {'min':>4} {'max':>4}")
    for th, d in dual_band_counts(epochs).items():
        p(f"  {th:>5} {_fmt(d['median']):>6} {_fmt(d['p10']):>4} {_fmt(d['p90']):>4} "
          f"{_fmt(d['min']):>4} {_fmt(d['max']):>4}")


COMPARE_ROWS = (
    ("epochs", "epochs", 0),
    ("RTK fixed %", "fixed_pct", 0),
    ("sats used (med)", "sats_used_med", 0),
    ("HDOP (med)", "hdop_med", 2),
    (f"dual-band >{DUAL_MIN_EL} deg", "dual_tracked_med", 0),
    ("L1-class C/N0", "l1_med", 0),
    ("L5-class C/N0", "l5_med", 0),
    (">60 deg L1 C/N0", "hi_l1_med", 0),
    (">60 deg L5 C/N0", "hi_l5_med", 0),
) + tuple((f"dual >= {th}", f"dual{th}_med", 0) for th in THRESHOLDS)


def print_compare(epochs: list[Epoch], windows: list[tuple[str, object, object]], out=None) -> None:
    out = out or sys.stdout
    p = lambda *a: print(*a, file=out)  # noqa: E731
    sums = [window_summary(filter_epochs(epochs, a, b)) for _, a, b in windows]
    p("== Compare (medians per epoch) ==")
    for (label, a, b) in windows:
        p(f"  {label}: {a} .. {b}")
    p(f"  {'':20} " + " ".join(f"{label:>10}" for label, _, _ in windows))
    for title, key, nd in COMPARE_ROWS:
        p(f"  {title:20} " + " ".join(f"{_fmt(s.get(key), nd) if s.get(key) is not None else '-':>10}"
                                       for s in sums))


def parse_window(s: str) -> tuple[object, object]:
    parts = s.split(",")
    if len(parts) != 2:
        raise ValueError(f"window {s!r} must be START,END")
    return parse_when(parts[0]), parse_when(parts[1])


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="+", type=Path, help="logs/gsv_*.jsonl files")
    ap.add_argument("--start", help="HH:MM[:SS] or 'YYYY-MM-DD HH:MM[:SS]' (inclusive)")
    ap.add_argument("--end", help="HH:MM[:SS] or 'YYYY-MM-DD HH:MM[:SS]' (exclusive)")
    ap.add_argument("--compare", nargs="+", metavar="START,END",
                    help="two or more windows to compare side by side")
    args = ap.parse_args(argv)
    try:
        start = parse_when(args.start) if args.start else None
        end = parse_when(args.end) if args.end else None
        windows = [(chr(ord("A") + i), *parse_window(w)) for i, w in enumerate(args.compare or [])]
    except ValueError as exc:
        ap.error(str(exc))
    if args.compare is not None and len(windows) < 2:
        ap.error("--compare needs at least two windows")
    missing = [str(f) for f in args.files if not f.exists()]
    if missing:
        ap.error("no such file: " + ", ".join(missing))

    epochs, bad = load_epochs(args.files)
    epochs = filter_epochs(epochs, start, end)
    if bad:
        print(f"(skipped {bad} malformed lines)")
    if windows:
        print_compare(epochs, windows)
    else:
        print_report(epochs)
    return 0


if __name__ == "__main__":
    sys.exit(main())
