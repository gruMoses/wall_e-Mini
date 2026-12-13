#!/usr/bin/env python3
"""Compile a manual teach-drive JSONL log (+ markers) into a validated route_v2 JSON file.

Pure Python + stdlib + pi_app.control.route_schema (no hardware, no depthai).
Supports both flat teach logs:
    {"ts": 1.0, "lat": 30.1, "lon": -95.2, "fix": 4, "heading_deg": 90.0}
and WALL-E's nested armed telemetry logs (arm_*.log):
    {"ts": 1.0, "gps": {"lat": 30.1, "lon": -95.2, "fix_quality": 4}, "imu": {"heading_deg": 90.0}}
with inline or sidecar (--markers) marker events:
    {"ts": 12.5, "marker": "GATE_STAGE", "gate_kind": "farm", "start_mode": "watch", "label": "red_gate"}

Safety:
- Emits a route_v2 JSON OBJECT (never a list), validated via parse_route_v2(),
  so legacy waypoint_nav.load_waypoints() fails closed.
- Loudly flags any non-RTK-Fixed (fix != 4) stretch inside a DRIVE_RTK leg and
  exits non-zero unless --allow-float is explicitly passed.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Optional, Sequence

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.route_schema import (  # noqa: E402
    BRIDGE_CROSS,
    DRIVE_RTK,
    ENTER_INDOOR,
    EXIT_INDOOR,
    GATE_PASS,
    ROUTE_VERSION,
    parse_route_v2,
)

EARTH_RADIUS_M = 6_371_000.0
VALID_MARKERS = frozenset({
    "START",
    "DOOR_CLEAR",
    "GATE_STAGE",
    "GATE_CLEAR",
    "BRIDGE_START",
    "BRIDGE_END",
    "BARN_STAGE",
    "STOP",
})


@dataclass(frozen=True)
class TeachSample:
    ts: float
    lat: Optional[float]
    lon: Optional[float]
    fix: int
    heading_deg: Optional[float]
    speed_mps: Optional[float] = None


@dataclass(frozen=True)
class TeachMarker:
    ts: float
    marker: str
    gate_kind: Optional[str] = None
    start_mode: Optional[str] = None
    label: str = ""


@dataclass(frozen=True)
class RtkGap:
    segment_id: str
    start_ts: float
    end_ts: float
    sample_count: int
    min_fix: int
    max_fix: int
    distance_m: float


@dataclass(frozen=True)
class BuildResult:
    route: dict[str, Any]
    rtk_gaps: tuple[RtkGap, ...]
    raw_points: int
    simplified_points: int
    warnings: tuple[str, ...]

    @property
    def rtk_ok(self) -> bool:
        return len(self.rtk_gaps) == 0


def _opt_float(v: Any) -> Optional[float]:
    if v is None or isinstance(v, bool):
        return None
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _opt_int(v: Any, default: int = 0) -> int:
    if v is None or isinstance(v, bool):
        return default
    try:
        return int(v)
    except (TypeError, ValueError):
        return default


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, l1, p2, l2 = (math.radians(v) for v in (lat1, lon1, lat2, lon2))
    dp = p2 - p1
    dl = l2 - l1
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return EARTH_RADIUS_M * 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _to_local_xy(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    cos0 = math.cos(math.radians(lat0))
    x = math.radians(lon - lon0) * EARTH_RADIUS_M * cos0
    y = math.radians(lat - lat0) * EARTH_RADIUS_M
    return x, y


def _point_segment_dist_m(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    dx = bx - ax
    dy = by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def simplify_track_m(
    points: Sequence[tuple[float, float]],
    epsilon_m: float = 0.15,
    min_spacing_m: float = 0.05,
) -> list[tuple[float, float]]:
    """Douglas-Peucker simplification in local tangent-plane metres."""
    pts = list(points)
    if len(pts) <= 2:
        return pts
    # Drop duplicate/near-stationary interior samples first (always keep first & last).
    filtered = [pts[0]]
    for pt in pts[1:-1]:
        if haversine_m(filtered[-1][0], filtered[-1][1], pt[0], pt[1]) >= min_spacing_m:
            filtered.append(pt)
    if haversine_m(filtered[-1][0], filtered[-1][1], pts[-1][0], pts[-1][1]) >= 1e-6 or len(filtered) == 1:
        filtered.append(pts[-1])
    if len(filtered) <= 2 or epsilon_m <= 0.0:
        return filtered

    lat0, lon0 = filtered[0]
    xy = [_to_local_xy(lat, lon, lat0, lon0) for lat, lon in filtered]

    keep = [False] * len(filtered)
    keep[0] = True
    keep[-1] = True
    stack = [(0, len(filtered) - 1)]
    while stack:
        lo, hi = stack.pop()
        if hi <= lo + 1:
            continue
        ax, ay = xy[lo]
        bx, by = xy[hi]
        best_i = -1
        best_d = -1.0
        for i in range(lo + 1, hi):
            d = _point_segment_dist_m(xy[i][0], xy[i][1], ax, ay, bx, by)
            if d > best_d:
                best_d = d
                best_i = i
        if best_d > epsilon_m and best_i > lo:
            keep[best_i] = True
            stack.append((lo, best_i))
            stack.append((best_i, hi))
    return [pt for pt, k in zip(filtered, keep) if k]


def parse_teach_jsonl(
    lines: Iterable[str],
    marker_lines: Optional[Iterable[str]] = None,
) -> tuple[list[TeachSample], list[TeachMarker]]:
    """Parse flat teach JSONL or nested arm_*.log JSONL plus optional sidecar markers."""
    samples: list[TeachSample] = []
    markers: list[TeachMarker] = []

    def _consume(raw_lines: Iterable[str]) -> None:
        for line in raw_lines:
            s = line.strip()
            if not s:
                continue
            try:
                obj = json.loads(s)
            except json.JSONDecodeError:
                continue
            if not isinstance(obj, dict):
                continue
            ts = _opt_float(obj.get("ts"))
            if ts is None:
                ts = _opt_float(obj.get("timestamp"))
            if ts is None:
                continue

            if "marker" in obj and obj["marker"] is not None:
                m = str(obj["marker"]).strip().upper()
                if m not in VALID_MARKERS:
                    raise ValueError(f"Unknown teach marker {m!r}; expected one of {sorted(VALID_MARKERS)}")
                markers.append(
                    TeachMarker(
                        ts=ts,
                        marker=m,
                        gate_kind=str(obj["gate_kind"]).strip().lower() if obj.get("gate_kind") else None,
                        start_mode=str(obj["start_mode"]).strip().lower() if obj.get("start_mode") else None,
                        label=str(obj.get("label") or "").strip(),
                    )
                )
                continue

            gps = obj.get("gps") if isinstance(obj.get("gps"), dict) else {}
            imu = obj.get("imu") if isinstance(obj.get("imu"), dict) else {}
            vesc = obj.get("vesc") if isinstance(obj.get("vesc"), dict) else {}

            lat = _opt_float(obj.get("lat") if "lat" in obj else gps.get("lat"))
            lon = _opt_float(obj.get("lon") if "lon" in obj else gps.get("lon"))
            fix_raw = obj.get("fix") if "fix" in obj else (
                obj.get("fix_quality") if "fix_quality" in obj else gps.get("fix_quality", gps.get("fix"))
            )
            fix = _opt_int(fix_raw, default=0)
            hdg = _opt_float(obj.get("heading_deg") if "heading_deg" in obj else imu.get("heading_deg"))
            spd = _opt_float(
                obj.get("speed_mps") if "speed_mps" in obj
                else vesc.get("actual_speed_mps", vesc.get("speed_mps"))
            )
            if lat is not None and lon is not None:
                samples.append(TeachSample(ts=ts, lat=lat, lon=lon, fix=fix, heading_deg=hdg, speed_mps=spd))

    _consume(lines)
    if marker_lines is not None:
        _consume(marker_lines)

    samples.sort(key=lambda r: r.ts)
    markers.sort(key=lambda m: m.ts)
    return samples, markers


def _nearest_sample(samples: Sequence[TeachSample], ts: float, require_fixed: bool = False) -> Optional[TeachSample]:
    pool = [s for s in samples if (s.fix == 4 if require_fixed else True) and s.lat is not None and s.lon is not None]
    if not pool:
        return None
    return min(pool, key=lambda s: abs(s.ts - ts))


def _scan_rtk_gaps(seg_id: str, stretch: Sequence[TeachSample]) -> list[RtkGap]:
    gaps: list[RtkGap] = []
    run: list[TeachSample] = []

    def _flush() -> None:
        if not run:
            return
        dist = 0.0
        for a, b in zip(run, run[1:]):
            if a.lat is not None and a.lon is not None and b.lat is not None and b.lon is not None:
                dist += haversine_m(a.lat, a.lon, b.lat, b.lon)
        fixes = [r.fix for r in run]
        gaps.append(
            RtkGap(
                segment_id=seg_id,
                start_ts=run[0].ts,
                end_ts=run[-1].ts,
                sample_count=len(run),
                min_fix=min(fixes),
                max_fix=max(fixes),
                distance_m=dist,
            )
        )
        run.clear()

    for s in stretch:
        if s.fix != 4:
            run.append(s)
        else:
            _flush()
    _flush()
    return gaps


def build_route_from_samples(
    samples: Sequence[TeachSample],
    markers: Sequence[TeachMarker],
    *,
    name: str = "taught_route",
    simplify_m: float = 0.15,
    created_iso: Optional[str] = None,
) -> BuildResult:
    """Compile sorted teach samples + markers into a validated route_v2 BuildResult."""
    if not samples:
        raise ValueError("Teach log contains no GPS samples")
    if created_iso is None:
        created_iso = _dt.datetime.now(_dt.timezone.utc).replace(microsecond=0).isoformat()

    segments: list[dict[str, Any]] = []
    rtk_gaps: list[RtkGap] = []
    warnings: list[str] = []
    raw_pts_total = 0
    simp_pts_total = 0

    def _next_id() -> str:
        return f"seg_{len(segments) + 1}"

    def _slice(t0: float, t1: float) -> list[TeachSample]:
        return [s for s in samples if t0 <= s.ts <= t1 and s.lat is not None and s.lon is not None]

    def _add_drive_rtk(t0: float, t1: float, label: str = "") -> Optional[dict[str, Any]]:
        nonlocal raw_pts_total, simp_pts_total
        stretch = _slice(t0, t1)
        if not stretch:
            return None
        seg_id = _next_id()
        gaps = _scan_rtk_gaps(seg_id, stretch)
        rtk_gaps.extend(gaps)
        pts = [(float(s.lat), float(s.lon)) for s in stretch]
        raw_pts_total += len(pts)
        simp = simplify_track_m(pts, epsilon_m=simplify_m)
        simp_pts_total += len(simp)
        wps = [
            {"lat": round(lat, 8), "lon": round(lon, 8), "name": (label if i == len(simp) - 1 else "")}
            for i, (lat, lon) in enumerate(simp)
        ]
        seg = {
            "id": seg_id,
            "type": DRIVE_RTK,
            "waypoints": wps,
            "arrive_heading_deg": None,
            "max_speed_byte": None,
            "arrival_radius_m": None,
        }
        segments.append(seg)
        return seg

    # If no markers are provided, emit a single DRIVE_RTK segment over the whole track.
    if not markers:
        _add_drive_rtk(samples[0].ts, samples[-1].ts, label="end")
    else:
        cursor_ts = samples[0].ts
        i = 0
        while i < len(markers):
            mk = markers[i]
            if mk.marker == "START":
                # Check if followed immediately by DOOR_CLEAR -> EXIT_INDOOR.
                if i + 1 < len(markers) and markers[i + 1].marker == "DOOR_CLEAR":
                    door = markers[i + 1]
                    segments.append({
                        "id": _next_id(),
                        "type": EXIT_INDOOR,
                        "start_ts": mk.ts,
                        "end_ts": door.ts,
                        "label": mk.label or door.label or "garage_exit",
                    })
                    cursor_ts = door.ts
                    i += 2
                    continue
                cursor_ts = mk.ts
                i += 1
                continue

            if mk.marker == "DOOR_CLEAR":
                segments.append({
                    "id": _next_id(),
                    "type": EXIT_INDOOR,
                    "start_ts": cursor_ts,
                    "end_ts": mk.ts,
                    "label": mk.label or "garage_exit",
                })
                cursor_ts = mk.ts
                i += 1
                continue

            if mk.marker == "GATE_STAGE":
                prev_drive = _add_drive_rtk(cursor_ts, mk.ts, label=f"{mk.label or 'gate'}_stage")
                st_sample = _nearest_sample(samples, mk.ts, require_fixed=True) or _nearest_sample(samples, mk.ts)
                if st_sample is None or st_sample.lat is None or st_sample.lon is None:
                    raise ValueError(f"No GPS sample near GATE_STAGE at ts={mk.ts}")
                stage_hdg = float(st_sample.heading_deg) if st_sample.heading_deg is not None else 0.0
                if st_sample.heading_deg is None:
                    warnings.append(f"GATE_STAGE at ts={mk.ts} missing heading_deg; defaulted to 0.0")
                gate_kind = mk.gate_kind or "farm"
                start_mode = mk.start_mode or ("operator" if gate_kind == "wire" else "watch")
                clear_lat: Optional[float] = None
                clear_lon: Optional[float] = None
                next_cursor = mk.ts
                if i + 1 < len(markers) and markers[i + 1].marker == "GATE_CLEAR":
                    cl = markers[i + 1]
                    cl_sample = _nearest_sample(samples, cl.ts, require_fixed=True) or _nearest_sample(samples, cl.ts)
                    if cl_sample is not None and cl_sample.lat is not None and cl_sample.lon is not None:
                        clear_lat = round(float(cl_sample.lat), 8)
                        clear_lon = round(float(cl_sample.lon), 8)
                    next_cursor = cl.ts
                    i += 2
                else:
                    i += 1
                if prev_drive is not None:
                    prev_drive["arrive_heading_deg"] = round(stage_hdg % 360.0, 2)
                segments.append({
                    "id": _next_id(),
                    "type": GATE_PASS,
                    "gate_kind": gate_kind,
                    "start_mode": start_mode,
                    "stage_lat": round(float(st_sample.lat), 8),
                    "stage_lon": round(float(st_sample.lon), 8),
                    "stage_heading_deg": round(stage_hdg % 360.0, 2),
                    "clear_lat": clear_lat,
                    "clear_lon": clear_lon,
                })
                cursor_ts = next_cursor
                continue

            if mk.marker == "GATE_CLEAR":
                warnings.append(f"Standalone GATE_CLEAR at ts={mk.ts} without preceding GATE_STAGE")
                cursor_ts = mk.ts
                i += 1
                continue

            if mk.marker == "BRIDGE_START":
                _add_drive_rtk(cursor_ts, mk.ts, label=f"{mk.label or 'bridge'}_start")
                end_ts = mk.ts
                if i + 1 < len(markers) and markers[i + 1].marker == "BRIDGE_END":
                    end_ts = markers[i + 1].ts
                    i += 2
                else:
                    warnings.append(f"BRIDGE_START at ts={mk.ts} missing matching BRIDGE_END")
                    i += 1
                deck = _slice(mk.ts, end_ts)
                deck_pts = simplify_track_m([(float(s.lat), float(s.lon)) for s in deck], epsilon_m=simplify_m)
                segments.append({
                    "id": _next_id(),
                    "type": BRIDGE_CROSS,
                    "label": mk.label or "bridge",
                    "waypoints": [{"lat": round(la, 8), "lon": round(lo, 8), "name": ""} for la, lo in deck_pts],
                })
                cursor_ts = end_ts
                continue

            if mk.marker == "BRIDGE_END":
                warnings.append(f"Standalone BRIDGE_END at ts={mk.ts} without preceding BRIDGE_START")
                cursor_ts = mk.ts
                i += 1
                continue

            if mk.marker == "BARN_STAGE":
                _add_drive_rtk(cursor_ts, mk.ts, label=mk.label or "barn_stage")
                end_ts = samples[-1].ts
                if i + 1 < len(markers) and markers[i + 1].marker == "STOP":
                    end_ts = markers[i + 1].ts
                    i += 2
                else:
                    i += 1
                segments.append({
                    "id": _next_id(),
                    "type": ENTER_INDOOR,
                    "start_ts": mk.ts,
                    "end_ts": end_ts,
                    "label": mk.label or "barn_entry",
                })
                cursor_ts = end_ts
                continue

            if mk.marker == "STOP":
                _add_drive_rtk(cursor_ts, mk.ts, label=mk.label or "stop")
                cursor_ts = mk.ts
                i += 1
                continue

            i += 1

        # Trailing outdoor track after last marker if meaningful samples remain (not after STOP/ENTER_INDOOR).
        last_marker = markers[-1].marker
        if last_marker not in ("STOP", "BARN_STAGE") and cursor_ts < samples[-1].ts:
            _add_drive_rtk(cursor_ts, samples[-1].ts, label="end")

    route_dict: dict[str, Any] = {
        "version": ROUTE_VERSION,
        "name": name,
        "created_iso": created_iso,
        "segments": segments,
    }
    # Validate directly against route_schema so RouteMission is guaranteed to accept it.
    parse_route_v2(route_dict)
    return BuildResult(
        route=route_dict,
        rtk_gaps=tuple(rtk_gaps),
        raw_points=raw_pts_total,
        simplified_points=simp_pts_total,
        warnings=tuple(warnings),
    )


def format_summary(res: BuildResult) -> str:
    lines = [
        f"Route: {res.route['name']} (version={res.route['version']}, segments={len(res.route['segments'])})",
        f"Waypoints: {res.raw_points} raw -> {res.simplified_points} simplified",
    ]
    for seg in res.route["segments"]:
        stype = seg["type"]
        if stype == DRIVE_RTK:
            lines.append(
                f"  {seg['id']}: {stype} ({len(seg['waypoints'])} wps, arrive_hdg={seg['arrive_heading_deg']})"
            )
        elif stype == GATE_PASS:
            lines.append(
                f"  {seg['id']}: {stype} ({seg['gate_kind']}, mode={seg['start_mode']}, hdg={seg['stage_heading_deg']} deg)"
            )
        else:
            lines.append(f"  {seg['id']}: {stype} (phase 2+)")
    if res.rtk_gaps:
        lines.append(f"RTK WARNINGS ({len(res.rtk_gaps)} non-Fixed gap(s)):")
        for g in res.rtk_gaps:
            lines.append(
                f"  {g.segment_id}: {g.sample_count} samples, {g.end_ts - g.start_ts:.1f}s, "
                f"{g.distance_m:.2f}m, fix={g.min_fix}..{g.max_fix}"
            )
    else:
        lines.append("RTK check: 100% RTK Fixed (fix=4) on all DRIVE_RTK segments")
    for w in res.warnings:
        lines.append(f"WARN: {w}")
    return "\n".join(lines)


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("teach_log", type=Path, help="Teach JSONL or arm_*.log file")
    p.add_argument("-o", "--output", type=Path, default=None, help="Output route_v2 JSON path")
    p.add_argument("--name", type=str, default=None, help="Route name (default: input stem)")
    p.add_argument("--markers", type=Path, default=None, help="Optional sidecar markers JSONL file")
    p.add_argument("--simplify-m", type=float, default=0.15, help="Douglas-Peucker epsilon in metres (default: 0.15)")
    p.add_argument("--allow-float", action="store_true", help="Allow non-RTK-Fixed (fix != 4) stretches in output")
    p.add_argument("--summary", action="store_true", help="Print human-readable route summary")
    p.add_argument("--validate", action="store_true", help="Validate only; do not require -o")
    args = p.parse_args(argv)

    if not args.teach_log.is_file():
        print(f"error: teach log not found: {args.teach_log}", file=sys.stderr)
        return 2
    if args.markers is not None and not args.markers.is_file():
        print(f"error: markers file not found: {args.markers}", file=sys.stderr)
        return 2

    marker_lines = args.markers.read_text(encoding="utf-8").splitlines() if args.markers else None
    samples, markers = parse_teach_jsonl(
        args.teach_log.read_text(encoding="utf-8").splitlines(),
        marker_lines=marker_lines,
    )
    res = build_route_from_samples(
        samples,
        markers,
        name=args.name or args.teach_log.stem,
        simplify_m=args.simplify_m,
    )
    if args.summary or not res.rtk_ok:
        print(format_summary(res))
    if not res.rtk_ok and not args.allow_float:
        print("error: non-RTK-Fixed stretch detected; re-teach or pass --allow-float", file=sys.stderr)
        return 1
    if args.output is not None and not args.validate:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(res.route, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
