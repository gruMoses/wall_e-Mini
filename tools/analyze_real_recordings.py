#!/usr/bin/env python3
"""Measure the real farm recordings with the gate and bridge analyzers.

Read-only. Does not import or change the live control loop. Bridge sessions
go through ``BridgeSupportAnalyzer.step`` (that owns the ``RollingSupportMap``).
Gate sessions (``electric_fence``, ``man_gate``, ``red_gate``, and any other
non-bridge label) go through ``build_bev``, ``analyze_gate_bev``,
``detect_cross_gap_rails`` and ``detect_cross_gap_mesh`` on every frame that
has a lane.

    python3 tools/analyze_real_recordings.py
    python3 tools/analyze_real_recordings.py --markdown-out /tmp/farm.md
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Sequence, TextIO

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.bridge_support import (  # noqa: E402
    OAK_D_LITE_INTRINSICS,
    BridgeSupportAnalyzer,
    CameraPose as BridgePose,
    SupportMapConfig,
    SupportVerdict,
)
from pi_app.control.gate_pass import (  # noqa: E402
    CameraPose as GatePose,
    GatePassConfig,
    GateVerdict,
    SurveyFrame,
    analyze_gate_bev,
    build_bev,
    camera_pose_from_gravity,
    detect_cross_gap_mesh,
    detect_cross_gap_rails,
    evaluate_survey,
    survey_side_margin_m,
)

DEFAULT_RECORDINGS = Path(
    "/Users/kevinmoses/.gemini/antigravity/scratch/walle_recordings/gate_recordings"
)

# Labels that use the bridge deck analyzer. Everything else with a session
# directory is a gate (bar gate, man gate, electric fence, or a new label).
BRIDGE_LABELS = frozenset({"bridge"})

_VERDICT_ORDER = (
    SupportVerdict.SAFE.value,
    SupportVerdict.STOP_HOLE.value,
    SupportVerdict.STOP_EDGE.value,
    SupportVerdict.STOP_OBSTACLE.value,
    SupportVerdict.STOP_UNSUPPORTED.value,
)
_STATUS_ORDER = (
    GateVerdict.OPEN.value,
    GateVerdict.PARTIAL.value,
    GateVerdict.CLOSED.value,
    GateVerdict.UNKNOWN.value,
)
_LABEL_ORDER = ("bridge", "electric_fence", "man_gate", "red_gate")


@dataclass
class FrameRow:
    seq: int
    t_rel_s: float
    parked: bool
    speed_mps: Optional[float]
    heading_deg: Optional[float]
    accel: Optional[tuple[float, float, float]]
    path: Path


@dataclass
class BridgeSession:
    name: str
    label: str
    n_rows: int
    errors: list[str] = field(default_factory=list)
    verdicts: dict[str, int] = field(default_factory=dict)
    deck_widths_m: list[float] = field(default_factory=list)
    left_clear_m: list[float] = field(default_factory=list)
    right_clear_m: list[float] = field(default_factory=list)
    latency_ms: list[float] = field(default_factory=list)

    @property
    def kind(self) -> str:
        return "bridge"


@dataclass
class GateSession:
    name: str
    label: str
    n_rows: int
    errors: list[str] = field(default_factory=list)
    statuses: dict[str, int] = field(default_factory=dict)
    clear_widths_m: list[float] = field(default_factory=list)
    gate_z_m: list[float] = field(default_factory=list)
    lanes: int = 0
    rails_across_gap: int = 0
    mesh_across_gap: int = 0
    latency_ms: list[float] = field(default_factory=list)
    survey: dict[str, Any] = field(default_factory=dict)

    @property
    def kind(self) -> str:
        return "gate"


@dataclass
class CorpusReport:
    recordings_dir: Path
    sessions: list[Any]
    skipped: list[tuple[str, str, str]] = field(default_factory=list)


def session_label(path: Path, meta: dict) -> str:
    """Prefer meta.json ``label``, else the suffix of ``YYYYMMDD_HHMMSS_<label>``."""
    raw = str(meta.get("label") or "").strip()
    if raw:
        return raw
    parts = path.name.split("_", 2)
    if len(parts) == 3 and len(parts[0]) == 8 and parts[0].isdigit() and len(parts[1]) == 6 and parts[1].isdigit():
        return parts[2]
    return path.name


def discover_sessions(recordings_dir: Path) -> list[Path]:
    """Session directories that have meta.json, frames.jsonl and frames/."""
    if not recordings_dir.is_dir():
        return []
    found: list[Path] = []
    for meta in sorted(recordings_dir.rglob("meta.json")):
        directory = meta.parent
        if (directory / "frames.jsonl").is_file() and (directory / "frames").is_dir():
            found.append(directory)
    return found


def _json_rows(path: Path) -> list[dict]:
    rows: list[dict] = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def _speed_mps(vesc: dict) -> Optional[float]:
    try:
        if vesc.get("speed_mps") is not None:
            return float(vesc["speed_mps"])
        left, right = vesc.get("left_mps"), vesc.get("right_mps")
        if left is None or right is None:
            return None
        return 0.5 * (float(left) + float(right))
    except (TypeError, ValueError):
        return None


def _is_parked(frame: dict) -> bool:
    """Same parked test as tools/preflight_sim.py."""
    imu = frame.get("imu") or {}
    if imu.get("stationary") is True:
        return True
    speed = _speed_mps(frame.get("vesc") or {})
    try:
        yaw = abs(float(imu.get("yaw_rate_dps") or 0.0))
    except (TypeError, ValueError):
        yaw = 99.0
    return speed is not None and abs(speed) < 0.05 and yaw < 3.0


def _accel(frame: dict) -> Optional[tuple[float, float, float]]:
    raw = (frame.get("imu") or {}).get("accel_mss")
    if raw is None or len(raw) < 3:
        return None
    try:
        return (float(raw[0]), float(raw[1]), float(raw[2]))
    except (TypeError, ValueError):
        return None


def _heading_deg(frame: dict) -> Optional[float]:
    raw = (frame.get("imu") or {}).get("heading_deg")
    if raw is None:
        return None
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value):
        return None
    return value


def load_frame_rows(session: Path) -> tuple[dict, list[FrameRow]]:
    meta = json.loads((session / "meta.json").read_text(encoding="utf-8"))
    if not isinstance(meta, dict):
        raise ValueError("meta.json is not an object")
    rows: list[FrameRow] = []
    for raw in _json_rows(session / "frames.jsonl"):
        seq = int(raw["seq"])
        try:
            t_rel = float(raw.get("t_rel_s"))
        except (TypeError, ValueError):
            t_rel = float("nan")
        if not math.isfinite(t_rel):
            try:
                t_rel = float(raw.get("ts"))
            except (TypeError, ValueError):
                t_rel = float(seq)
        rows.append(
            FrameRow(
                seq=seq,
                t_rel_s=t_rel,
                parked=_is_parked(raw),
                speed_mps=_speed_mps(raw.get("vesc") or {}),
                heading_deg=_heading_deg(raw),
                accel=_accel(raw),
                path=session / "frames" / f"{seq:04d}.npz",
            )
        )
    return meta, rows


def _intrinsics(meta: dict) -> tuple[float, float, float, float]:
    raw = meta.get("intrinsics")
    if isinstance(raw, (list, tuple)) and len(raw) >= 4:
        return tuple(float(v) for v in raw[:4])  # type: ignore[return-value]
    return tuple(float(v) for v in OAK_D_LITE_INTRINSICS)  # type: ignore[return-value]


def _decode_rgb(data: np.lib.npyio.NpzFile) -> Optional[np.ndarray]:
    if "rgb_jpeg" not in data.files or data["rgb_jpeg"].size == 0:
        return None
    import cv2

    buf = np.array(data["rgb_jpeg"], dtype=np.uint8, copy=True).reshape(-1)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def _load_depth_rgb(path: Path) -> tuple[np.ndarray, Optional[np.ndarray]]:
    with np.load(path, allow_pickle=False) as data:
        if "depth" not in data.files:
            raise KeyError("depth")
        depth = np.array(data["depth"], copy=True)
        rgb = _decode_rgb(data)
    return depth, rgb


def odom_step(prev: Optional[FrameRow], row: FrameRow) -> tuple[float, float, float]:
    """Wheel step into ``RollingSupportMap.warp``.

    ``dx`` is metres forward. ``dy`` is metres right (no lateral odometry on
    this robot, so it stays 0). ``dyaw`` is radians, positive for a left turn.
    Recorded ``heading_deg`` is a compass heading (clockwise positive), so a
    left turn is a negative compass delta. A gap longer than 2 s does not warp.
    """
    if prev is None:
        return 0.0, 0.0, 0.0
    dt = float(row.t_rel_s) - float(prev.t_rel_s)
    if not (0.0 < dt <= 2.0):
        return 0.0, 0.0, 0.0
    speed = 0.0 if row.speed_mps is None or not math.isfinite(row.speed_mps) else float(row.speed_mps)
    dx = speed * dt
    dyaw = 0.0
    if (
        prev.heading_deg is not None
        and row.heading_deg is not None
        and math.isfinite(prev.heading_deg)
        and math.isfinite(row.heading_deg)
    ):
        compass_delta = ((row.heading_deg - prev.heading_deg + 180.0) % 360.0) - 180.0
        dyaw = -math.radians(compass_delta)
    return dx, 0.0, dyaw


def _gate_pose(accel: Optional[tuple[float, float, float]], cfg: GatePassConfig) -> GatePose:
    if accel is None:
        return GatePose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0)
    return camera_pose_from_gravity(accel, cfg)


def _bridge_pose(accel: Optional[tuple[float, float, float]], gate_cfg: GatePassConfig) -> BridgePose:
    pose = _gate_pose(accel, gate_cfg)
    return BridgePose(
        height_m=float(pose.height_m),
        down_cam=tuple(pose.down_cam),  # type: ignore[arg-type]
        source=str(pose.source),
        tilt_deg=float(pose.tilt_deg),
    )


def _pct(values: Sequence[float], p: float) -> Optional[float]:
    if not values:
        return None
    return float(np.percentile(np.asarray(values, dtype=np.float64), p))


def _mmm(values: Sequence[float]) -> tuple[Optional[float], Optional[float], Optional[float]]:
    if not values:
        return None, None, None
    arr = np.asarray(values, dtype=np.float64)
    return float(np.min(arr)), float(np.median(arr)), float(np.max(arr))


def veto_flags(
    clear_width_m: float,
    rails_n: Optional[int],
    mesh_hit: Optional[bool],
    cfg: GatePassConfig,
) -> tuple[bool, bool]:
    """Which cross-gap veto would fire on a measured lane.

    Matches ``analyze_gate_bev``: only a lane at least ``min_clear_width_m``
    wide can be vetoed, rails win over mesh, and mesh runs only when the rail
    detector actually returned a count (RGB present and the lane in view).
    """
    if float(clear_width_m) + 1e-9 < float(cfg.min_clear_width_m):
        return False, False
    railed = rails_n is not None and int(rails_n) >= int(cfg.rail_min_count)
    meshed = (not railed) and rails_n is not None and mesh_hit is True
    return railed, meshed


def _lane(analysis: Any) -> Optional[tuple[float, float, float]]:
    x_l, x_r, z = analysis.x_left_m, analysis.x_right_m, analysis.gate_z_m
    if x_l is None or x_r is None or z is None:
        return None
    try:
        lane = (float(x_l), float(x_r), float(z))
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in lane) or lane[1] <= lane[0] or lane[2] <= 0.0:
        return None
    return lane


def analyze_bridge_session(
    session: Path,
    *,
    gate_cfg: GatePassConfig,
    support_cfg: Optional[SupportMapConfig] = None,
) -> BridgeSession:
    meta, rows = load_frame_rows(session)
    label = session_label(session, meta)
    out = BridgeSession(name=session.name, label=label, n_rows=len(rows))
    out.verdicts = {name: 0 for name in _VERDICT_ORDER}
    intr = _intrinsics(meta)
    analyzer = BridgeSupportAnalyzer(support_cfg if support_cfg is not None else SupportMapConfig())
    prev: Optional[FrameRow] = None
    for row in rows:
        try:
            depth, _rgb = _load_depth_rgb(row.path)
            pose = _bridge_pose(row.accel, gate_cfg)
            dx, dy, dyaw = odom_step(prev, row)
            t0 = time.perf_counter()
            _grid, report = analyzer.step(depth, intr, pose, dx=dx, dy=dy, dyaw=dyaw)
            out.latency_ms.append((time.perf_counter() - t0) * 1000.0)
        except Exception as exc:
            out.errors.append(f"{session.name}:{row.seq:04d}: {exc}")
            prev = row
            continue
        name = report.verdict.value if isinstance(report.verdict, SupportVerdict) else str(report.verdict)
        out.verdicts[name] = out.verdicts.get(name, 0) + 1
        if report.deck_width_m is not None and math.isfinite(float(report.deck_width_m)):
            out.deck_widths_m.append(float(report.deck_width_m))
        if report.min_left_edge_m is not None and math.isfinite(float(report.min_left_edge_m)):
            out.left_clear_m.append(float(report.min_left_edge_m))
        if report.min_right_edge_m is not None and math.isfinite(float(report.min_right_edge_m)):
            out.right_clear_m.append(float(report.min_right_edge_m))
        prev = row
    return out


def _parked_runs(items: Sequence[tuple[float, bool, SurveyFrame]]) -> list[list[tuple[float, bool, SurveyFrame]]]:
    runs: list[list[tuple[float, bool, SurveyFrame]]] = []
    current: list[tuple[float, bool, SurveyFrame]] = []
    for item in items:
        t_rel, parked, _frame = item
        if not parked:
            if current:
                runs.append(current)
                current = []
            continue
        if current and t_rel - current[-1][0] > 0.5:
            runs.append(current)
            current = []
        current.append(item)
    if current:
        runs.append(current)
    return runs


def judge_survey(
    frames: Sequence[SurveyFrame],
    cfg: GatePassConfig,
    *,
    parked: bool,
    n_source: int,
) -> dict[str, Any]:
    """Parked Survey verdict, plus the side-margin shortfall in centimetres.

    ``frames`` is the window (a parked run, or every frame when nothing was
    parked). Margin uses the same median OPEN lane as ``evaluate_survey``.
    A negative shortfall is surplus clearance.
    """
    ordered = list(frames)
    result, code, detail = evaluate_survey(ordered, cfg) if ordered else (None, "survey_too_few_frames", "no frames")
    opens = [
        f for f in ordered
        if f.status is GateVerdict.OPEN and f.x_left_m is not None and f.x_right_m is not None and f.gate_z_m is not None
    ]
    margin: Optional[float] = None
    if result is not None:
        margin = float(result.side_margin_m)
    elif opens:
        med_l = float(np.median([f.x_left_m for f in opens]))
        med_r = float(np.median([f.x_right_m for f in opens]))
        med_z = float(np.median([f.gate_z_m for f in opens]))
        margin, _drift = survey_side_margin_m(med_r - med_l, med_z, cfg)
        margin = float(margin)
    required = float(cfg.survey_side_margin_m)
    shortfall_cm: Optional[float] = None
    refused: Optional[bool] = None
    if margin is not None:
        shortfall_cm = (required - margin) * 100.0
        refused = margin + 1e-9 < required
        if refused:
            code_out = "margin_too_small" if code in (None, "margin_too_small") else code
        else:
            code_out = code
    else:
        code_out = code
    span = 0.0
    if len(ordered) >= 2:
        span = float(ordered[-1].frame_ts) - float(ordered[0].frame_ts)
    return {
        "parked": bool(parked),
        "n_window": len(ordered),
        "n_source": int(n_source),
        "span_s": span,
        "survey_code": code_out,
        "survey_detail": detail,
        "side_margin_m": margin,
        "required_margin_m": required,
        "shortfall_cm": shortfall_cm,
        "margin_refused": refused,
        "open_frames": len(opens),
        "headline": _survey_headline(parked, len(ordered), span, code_out, margin, required, shortfall_cm, refused),
    }


def _survey_headline(
    parked: bool,
    n_window: int,
    span_s: float,
    code: Optional[str],
    margin: Optional[float],
    required: float,
    shortfall_cm: Optional[float],
    refused: Optional[bool],
) -> str:
    where = f"{'parked' if parked else 'not parked'} {n_window} frames, {span_s:.1f} s"
    need_cm = required * 100.0
    if margin is None or shortfall_cm is None or refused is None:
        why = code or "no_survey"
        return f"REFUSE {why}; no OPEN lane to measure margin ({where})"
    side_cm = margin * 100.0
    if refused:
        extra = ""
        if code not in (None, "margin_too_small"):
            extra = f"; survey also {code}"
        return (
            f"REFUSE margin_too_small by {shortfall_cm:.1f} cm "
            f"(side {side_cm:.1f} cm, need {need_cm:.1f} cm{extra}; {where})"
        )
    if code not in (None, "margin_too_small"):
        return (
            f"REFUSE {code}; margin would PASS by {-shortfall_cm:.1f} cm "
            f"(side {side_cm:.1f} cm, need {need_cm:.1f} cm; {where})"
        )
    return (
        f"PASS side margin {side_cm:.1f} cm "
        f"(need {need_cm:.1f} cm, surplus {-shortfall_cm:.1f} cm; {where})"
    )


def _survey_for_rows(
    samples: Sequence[tuple[float, bool, Any]],
    cfg: GatePassConfig,
) -> dict[str, Any]:
    packed = [
        (t_rel, parked, SurveyFrame.from_analysis(t_rel, analysis))
        for t_rel, parked, analysis in samples
    ]
    runs = _parked_runs(packed)
    if runs:
        window = max(runs, key=lambda run: (len(run), -run[0][0]))
        parked = True
    else:
        window = packed
        parked = False
    frames = [item[2] for item in window]
    # evaluate_survey reads frame_ts span. Parked rows already carry t_rel.
    return judge_survey(frames, cfg, parked=parked, n_source=len(packed))


def analyze_gate_session(session: Path, *, cfg: GatePassConfig) -> GateSession:
    meta, rows = load_frame_rows(session)
    label = session_label(session, meta)
    out = GateSession(name=session.name, label=label, n_rows=len(rows))
    out.statuses = {name: 0 for name in _STATUS_ORDER}
    intr = _intrinsics(meta)
    samples: list[tuple[float, bool, Any]] = []
    for row in rows:
        try:
            depth, rgb = _load_depth_rgb(row.path)
            pose = _gate_pose(row.accel, cfg)
            t0 = time.perf_counter()
            bev = build_bev(depth, intr, pose, cfg, rgb_frame=rgb)
            analysis = analyze_gate_bev(bev, cfg)
            lane = _lane(analysis)
            rails_n: Optional[int] = None
            mesh_hit: Optional[bool] = None
            if lane is not None:
                out.lanes += 1
                x_l, x_r, z = lane
                rails_n = detect_cross_gap_rails(bev, cfg, z, x_l, x_r)
                mesh_hit = detect_cross_gap_mesh(bev, cfg, z, x_l, x_r)
            out.latency_ms.append((time.perf_counter() - t0) * 1000.0)
        except Exception as exc:
            out.errors.append(f"{session.name}:{row.seq:04d}: {exc}")
            continue
        status = analysis.status.value if isinstance(analysis.status, GateVerdict) else str(analysis.status)
        out.statuses[status] = out.statuses.get(status, 0) + 1
        if math.isfinite(float(analysis.clear_width_m)):
            out.clear_widths_m.append(float(analysis.clear_width_m))
        if analysis.gate_z_m is not None and math.isfinite(float(analysis.gate_z_m)):
            out.gate_z_m.append(float(analysis.gate_z_m))
        railed, meshed = veto_flags(float(analysis.clear_width_m), rails_n, mesh_hit, cfg)
        if railed:
            out.rails_across_gap += 1
        elif meshed:
            out.mesh_across_gap += 1
        samples.append((row.t_rel_s, row.parked, analysis))
    out.survey = _survey_for_rows(samples, cfg)
    return out


def analyze_corpus(
    recordings_dir: Path,
    *,
    progress: Optional[TextIO] = None,
    gate_cfg: Optional[GatePassConfig] = None,
    support_cfg: Optional[SupportMapConfig] = None,
) -> CorpusReport:
    cfg = gate_cfg if gate_cfg is not None else GatePassConfig()
    sessions_on_disk = discover_sessions(recordings_dir)
    report = CorpusReport(recordings_dir=recordings_dir, sessions=[])
    total = len(sessions_on_disk)
    for index, session in enumerate(sessions_on_disk, start=1):
        try:
            meta = json.loads((session / "meta.json").read_text(encoding="utf-8"))
            if not isinstance(meta, dict):
                meta = {}
        except Exception as exc:
            report.skipped.append((session.name, session.name, f"bad meta.json: {exc}"))
            continue
        label = session_label(session, meta)
        if progress is not None:
            print(f"[{index}/{total}] {label} {session.name}", file=progress, flush=True)
        try:
            if label in BRIDGE_LABELS:
                done = analyze_bridge_session(session, gate_cfg=cfg, support_cfg=support_cfg)
            else:
                done = analyze_gate_session(session, cfg=cfg)
        except Exception as exc:
            report.skipped.append((session.name, label, f"session failed: {exc}"))
            continue
        report.sessions.append(done)
        if progress is not None:
            print(
                f"    frames={done.n_rows - len(done.errors)}/{done.n_rows} errors={len(done.errors)}",
                file=progress,
                flush=True,
            )
    return report


def _fmt(value: Optional[float], digits: int = 2) -> str:
    if value is None or not math.isfinite(float(value)):
        return "n/a"
    return f"{float(value):.{digits}f}"


def _fmt_mmm(values: Sequence[float], unit: str = "m") -> str:
    lo, mid, hi = _mmm(values)
    return f"min {_fmt(lo)}  median {_fmt(mid)}  max {_fmt(hi)} {unit}  (n={len(values)})"


def _fmt_pct(values: Sequence[float], unit: str = "m") -> str:
    return (
        f"p10 {_fmt(_pct(values, 10))}  p50 {_fmt(_pct(values, 50))}  "
        f"p90 {_fmt(_pct(values, 90))} {unit}  (n={len(values)})"
    )


def _fmt_latency(values: Sequence[float]) -> str:
    if not values:
        return "n/a"
    return f"p50 {_fmt(_pct(values, 50), 1)}  p95 {_fmt(_pct(values, 95), 1)}  max {_fmt(max(values), 1)} ms"


def _counts(order: Sequence[str], counts: dict[str, int]) -> str:
    parts = [f"{name} {counts.get(name, 0)}" for name in order]
    extra = [f"{name} {n}" for name, n in sorted(counts.items()) if name not in order]
    return "  ".join(parts + extra)


def _group_key(label: str) -> tuple[int, str]:
    if label in _LABEL_ORDER:
        return (_LABEL_ORDER.index(label), label)
    return (len(_LABEL_ORDER), label)


def _groups(report: CorpusReport) -> list[tuple[str, list[Any]]]:
    buckets: dict[str, list[Any]] = {}
    for session in report.sessions:
        buckets.setdefault(session.label, []).append(session)
    ordered = []
    for label in sorted(buckets, key=_group_key):
        ordered.append((label, sorted(buckets[label], key=lambda s: s.name)))
    return ordered


def _extend_counts(total: dict[str, int], part: dict[str, int]) -> None:
    for key, value in part.items():
        total[key] = total.get(key, 0) + int(value)


def render_report(report: CorpusReport) -> str:
    """Crisp engineering report. Same text goes to the terminal and the markdown file."""
    n_frames = sum(s.n_rows for s in report.sessions)
    n_errors = sum(len(s.errors) for s in report.sessions)
    lines: list[str] = [
        "# Real farm corpus",
        "",
        f"Directory: `{report.recordings_dir}`",
        f"Sessions: {len(report.sessions)}    Frames listed: {n_frames}    Load errors: {n_errors}",
        "",
        "Bridge frames use `BridgeSupportAnalyzer.step` (`RollingSupportMap` warp, fuse, integrate).",
        "Gate frames use `build_bev` + `analyze_gate_bev` + `detect_cross_gap_rails` + `detect_cross_gap_mesh`.",
        "Survey is the longest contiguous parked run (wheel speed under 0.05 m/s, or `imu.stationary`).",
        "Side margin is `survey_side_margin_m` on the median OPEN lane. Shortfall is centimetres under the 20 cm floor.",
        "",
    ]
    if not report.sessions and not report.skipped:
        lines.append("No sessions found.")
        lines.append("")
    for label, group in _groups(report):
        kind = group[0].kind
        frame_n = sum(s.n_rows for s in group)
        err_n = sum(len(s.errors) for s in group)
        lines.append(f"## {label}  ({len(group)} sessions, {frame_n} frames, {err_n} errors)")
        lines.append("")
        if kind == "bridge":
            lines.extend(_render_bridge_group(group))
        else:
            lines.extend(_render_gate_group(group))
        lines.append("")
    if report.skipped:
        lines.append("## skipped")
        lines.append("")
        for name, label, reason in report.skipped:
            lines.append(f"- `{name}` ({label}): {reason}")
        lines.append("")
    return "\n".join(lines).rstrip() + "\n"


def _render_bridge_group(group: Sequence[BridgeSession]) -> list[str]:
    widths: list[float] = []
    lefts: list[float] = []
    rights: list[float] = []
    latency: list[float] = []
    verdicts: dict[str, int] = {name: 0 for name in _VERDICT_ORDER}
    for session in group:
        widths.extend(session.deck_widths_m)
        lefts.extend(session.left_clear_m)
        rights.extend(session.right_clear_m)
        latency.extend(session.latency_ms)
        _extend_counts(verdicts, session.verdicts)
    lines = [
        f"- Deck width: {_fmt_mmm(widths)}",
        f"- Left edge clearance: {_fmt_mmm(lefts)}",
        f"- Right edge clearance: {_fmt_mmm(rights)}",
        f"- Verdicts: {_counts(_VERDICT_ORDER, verdicts)}",
        f"- Latency: {_fmt_latency(latency)}",
        "",
    ]
    for session in group:
        lines.append(f"### {session.name}")
        lines.append("")
        analysed = session.n_rows - len(session.errors)
        lines.append(f"- Frames analysed: {analysed}/{session.n_rows}    errors: {len(session.errors)}")
        lines.append(f"- Deck width: {_fmt_mmm(session.deck_widths_m)}")
        lines.append(f"- Left edge clearance: {_fmt_mmm(session.left_clear_m)}")
        lines.append(f"- Right edge clearance: {_fmt_mmm(session.right_clear_m)}")
        lines.append(f"- Verdicts: {_counts(_VERDICT_ORDER, session.verdicts)}")
        lines.append(f"- Latency: {_fmt_latency(session.latency_ms)}")
        if session.errors:
            lines.append(f"- First error: {session.errors[0]}")
        lines.append("")
    return lines


def _render_gate_group(group: Sequence[GateSession]) -> list[str]:
    statuses: dict[str, int] = {name: 0 for name in _STATUS_ORDER}
    widths: list[float] = []
    zs: list[float] = []
    latency: list[float] = []
    rails = 0
    mesh = 0
    lanes = 0
    passed = 0
    refused = 0
    no_lane = 0
    for session in group:
        _extend_counts(statuses, session.statuses)
        widths.extend(session.clear_widths_m)
        zs.extend(session.gate_z_m)
        latency.extend(session.latency_ms)
        rails += session.rails_across_gap
        mesh += session.mesh_across_gap
        lanes += session.lanes
        flag = session.survey.get("margin_refused")
        code = session.survey.get("survey_code")
        if flag is True or code == "margin_too_small":
            refused += 1
        elif flag is False and code in (None, "margin_too_small"):
            passed += 1
        else:
            no_lane += 1
    lines = [
        f"- Frames: {_counts(_STATUS_ORDER, statuses)}",
        f"- clear_width_m: {_fmt_pct(widths)}",
        f"- gate_z_m: {_fmt_pct(zs)}",
        f"- rails_across_gap: {rails}    mesh_across_gap: {mesh}    lanes checked: {lanes}",
        f"- Survey margin: {passed} pass, {refused} refuse margin_too_small, {no_lane} other",
        f"- Latency: {_fmt_latency(latency)}",
        "",
    ]
    for session in group:
        lines.append(f"### {session.name}")
        lines.append("")
        analysed = session.n_rows - len(session.errors)
        lines.append(f"- Frames analysed: {analysed}/{session.n_rows}    errors: {len(session.errors)}")
        lines.append(f"- Frames: {_counts(_STATUS_ORDER, session.statuses)}")
        lines.append(f"- clear_width_m: {_fmt_pct(session.clear_widths_m)}")
        lines.append(f"- gate_z_m: {_fmt_pct(session.gate_z_m)}")
        lines.append(
            f"- rails_across_gap: {session.rails_across_gap}    "
            f"mesh_across_gap: {session.mesh_across_gap}    lanes checked: {session.lanes}"
        )
        headline = session.survey.get("headline") or "n/a"
        lines.append(f"- Survey: {headline}")
        lines.append(f"- Latency: {_fmt_latency(session.latency_ms)}")
        if session.errors:
            lines.append(f"- First error: {session.errors[0]}")
        lines.append("")
    return lines


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Measure real farm gate and bridge recordings.")
    parser.add_argument(
        "--recordings-dir",
        type=Path,
        default=DEFAULT_RECORDINGS,
        help=f"session root (default {DEFAULT_RECORDINGS})",
    )
    parser.add_argument(
        "--markdown-out",
        type=Path,
        default=None,
        help="also write the report to this path",
    )
    args = parser.parse_args(list(argv) if argv is not None else None)
    if not args.recordings_dir.is_dir():
        print(f"recordings dir not found: {args.recordings_dir}", file=sys.stderr)
        return 2
    report = analyze_corpus(args.recordings_dir, progress=sys.stderr)
    text = render_report(report)
    sys.stdout.write(text)
    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(text, encoding="utf-8")
        print(f"wrote {args.markdown_out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
