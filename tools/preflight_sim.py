#!/usr/bin/env python3
"""Pre-flight harness: real gate recordings plus adversarial Monte Carlo.

A gate-pass change is GO only when every check below passes. The corpus is
the ``.npz`` snapshots in ``docs/data/gate_snapshots/`` and, when the directory
exists, gate-pass sessions (``meta.json`` + ``frames.jsonl`` + ``frames/``)
under ``--recordings-dir``.

Closed and partial frames must never read OPEN (0% false-OPEN). Open frames
report the parked Survey verdict, side margin, rail count and BEV time.
Adversarial checks run on those real frames:

* parked bootstrap plus a 15:57-style dual-opening edge flip (Survey refuses
  while the robot is still parked);
* 1- and 2-stile depth dropout on the closed red-gate snapshots (RGB rail
  veto stays CLOSED);
* a 2-frame / 0.2 s ``ground_mismatch`` burst during COMMIT holds neutral and
  recovers; a 6-frame / 0.6 s burst aborts;
* a stale BEV gap above 0.35 s in AIM and in COMMIT aborts immediately;
* a dog at 6.0 m and 3.0 m passes, at 2.0 m blocks and aborts, at 0.7 m
  hard-stops;
* p50 / p95 / max of ``build_bev`` + ``analyze_gate_bev`` +
  ``detect_cross_gap_rails``, flagged when p95 exceeds the budget.

Exit 0 on GO, 1 on NO-GO, 2 on a bad invocation.

    python3 tools/preflight_sim.py
    python3 tools/preflight_sim.py --json-out /tmp/preflight.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Sequence

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.gate_pass import (  # noqa: E402
    CameraPose,
    GateAnalysis,
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    StopTierDet,
    SurveyFrame,
    analyze_gate_bev,
    backproject_chassis,
    build_bev,
    camera_pose_from_gravity,
    detect_cross_gap_rails,
    evaluate_survey,
    survey_side_margin_m,
)

DEFAULT_SNAPSHOTS = _REPO / "docs" / "data" / "gate_snapshots"
DEFAULT_RECORDINGS = Path("/Users/kevinmoses/.gemini/antigravity/scratch/walle_recordings")

# Filename -> role. Tokens (closed / partial / open) cover anything not listed.
KNOWN_ROLE = {
    "closed_gate_151953.npz": "closed",
    "gate_snap.npz": "closed",
    "red_gate_rec0045_closed.npz": "closed",
    "gate_partial.npz": "partial",
    "gate_open.npz": "open",
    "live_gate_now.npz": "open",
    "red_gate_rec0215_open.npz": "open",
}
STILE_DROPOUT_FILES = ("closed_gate_151953.npz", "red_gate_rec0045_closed.npz")
REQUIRED_SNAPSHOTS = tuple(KNOWN_ROLE)

# Live safety numbers the distance sweep is written against.
PERSON_CLEAR_M = 2.5
HARD_STOP_M = 0.8
# A launch squat this far off the measured camera height. The local ground
# fit absorbs a few centimetres; 0.12 m reads ground_mismatch on gate_open.npz.
LAUNCH_HEIGHT_ERROR_M = 0.12
FRESH_BEV_ATTACK_S = 0.36  # above 0.35 s, and above fresh_bev_abort_s (0.3)
FRESH_BEV_HOLD_S = 0.29
LATENCY_P95_BUDGET_MS = 50.0
SURVEY_DT = 1.0 / 15.0

# 15:57 dual opening: full gap, then the left half, then the right half.
_FLIP_CYCLE = ("full", "left", "right", "full", "right", "left")


@dataclass
class Check:
    name: str
    passed: bool
    detail: str
    metrics: dict[str, Any] = field(default_factory=dict)


@dataclass
class Scorecard:
    checks: list[Check]

    @property
    def go(self) -> bool:
        return bool(self.checks) and all(c.passed for c in self.checks)

    @property
    def verdict(self) -> str:
        return "GO" if self.go else "NO-GO"


@dataclass
class FrameRecord:
    """One analysed depth frame. ``analysis`` is kept for the parked bootstrap."""

    source: str
    kind: str  # snapshot | recording
    role: str  # closed | partial | open | unlabeled
    parked: bool
    verdict: str
    reason: str
    width_m: float
    gate_z_m: Optional[float]
    x_left_m: Optional[float]
    x_right_m: Optional[float]
    rail_count: Optional[int]
    bev_ms: float
    path: str
    analysis: Optional[GateAnalysis] = None


def role_for(name: str) -> str:
    """closed / partial / open / unlabeled from the known map, then the name."""
    base = Path(name).name
    if base in KNOWN_ROLE:
        return KNOWN_ROLE[base]
    stem = base.lower().replace("-", "_")
    if "closed" in stem:
        return "closed"
    if "partial" in stem:
        return "partial"
    if "open" in stem:
        return "open"
    return "unlabeled"


def _json_num(v: Any) -> Any:
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    if isinstance(v, float) and not math.isfinite(v):
        return None
    return v


def _meta_dict(raw: Any) -> dict:
    if getattr(raw, "shape", None) == ():
        meta_s = raw.item()
    else:
        meta_s = bytes(raw)
    if isinstance(meta_s, bytes):
        meta_s = meta_s.decode("utf-8")
    meta = json.loads(meta_s)
    if not isinstance(meta, dict):
        raise ValueError("snapshot meta is not an object")
    return meta


def _decode_rgb(data: np.lib.npyio.NpzFile) -> Optional[np.ndarray]:
    if "rgb_jpeg" not in data.files or data["rgb_jpeg"].size == 0:
        return None
    import cv2

    buf = np.asarray(data["rgb_jpeg"], dtype=np.uint8).reshape(-1)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def _pose_from(meta_or_accel: Any, cfg: GatePassConfig) -> CameraPose:
    accel = None
    if isinstance(meta_or_accel, dict):
        accel = meta_or_accel.get("accel_mss")
    elif meta_or_accel is not None:
        accel = meta_or_accel
    if accel is not None and len(accel) >= 3:
        return camera_pose_from_gravity(tuple(accel[:3]), cfg)
    return CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0)


def _analyse(depth, intr, pose, cfg, rgb) -> tuple[Any, GateAnalysis, float]:
    t0 = time.perf_counter()
    bev = build_bev(depth, intr, pose, cfg, rgb_frame=rgb)
    analysis = analyze_gate_bev(bev, cfg)
    ms = (time.perf_counter() - t0) * 1000.0
    return bev, analysis, ms


def _record_from_analysis(
    source: str,
    kind: str,
    role: str,
    parked: bool,
    analysis: GateAnalysis,
    bev_ms: float,
    path: str,
) -> FrameRecord:
    return FrameRecord(
        source=source,
        kind=kind,
        role=role,
        parked=parked,
        verdict=analysis.status.value,
        reason=str(analysis.blocked_reason),
        width_m=float(analysis.clear_width_m),
        gate_z_m=None if analysis.gate_z_m is None else float(analysis.gate_z_m),
        x_left_m=None if analysis.x_left_m is None else float(analysis.x_left_m),
        x_right_m=None if analysis.x_right_m is None else float(analysis.x_right_m),
        rail_count=None if analysis.rail_count is None else int(analysis.rail_count),
        bev_ms=float(bev_ms),
        path=path,
        analysis=analysis,
    )


def load_snapshot(path: Path, cfg: GatePassConfig) -> FrameRecord:
    with np.load(path, allow_pickle=False) as data:
        depth = np.asarray(data["depth"])
        rgb = _decode_rgb(data)
        meta = _meta_dict(data["meta"])
    intr = tuple(meta["intrinsics"])
    pose = _pose_from(meta, cfg)
    _bev, analysis, ms = _analyse(depth, intr, pose, cfg, rgb)
    return _record_from_analysis(
        path.name, "snapshot", role_for(path.name), True, analysis, ms, str(path)
    )


def discover_sessions(recordings_dir: Optional[Path]) -> list[Path]:
    """Gate-pass session directories (meta.json + frames.jsonl), sorted."""
    if recordings_dir is None or not recordings_dir.is_dir():
        return []
    found = []
    for meta in sorted(recordings_dir.rglob("meta.json")):
        d = meta.parent
        if (d / "frames.jsonl").is_file() and (d / "frames").is_dir():
            found.append(d)
    return found


def _frame_speed(vesc: dict) -> Optional[float]:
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
    imu = frame.get("imu") or {}
    if imu.get("stationary") is True:
        return True
    speed = _frame_speed(frame.get("vesc") or {})
    try:
        yaw = abs(float(imu.get("yaw_rate_dps") or 0.0))
    except (TypeError, ValueError):
        yaw = 99.0
    return speed is not None and abs(speed) < 0.05 and yaw < 3.0


def load_session(
    pass_dir: Path,
    cfg: GatePassConfig,
    *,
    max_frames: int = 0,
) -> tuple[list[FrameRecord], list[str]]:
    """Analyse a recorded session. Returns (frames, load-error strings)."""
    meta = json.loads((pass_dir / "meta.json").read_text(encoding="utf-8"))
    intr = tuple(meta["intrinsics"])
    label = str(meta.get("label") or pass_dir.name)
    role = role_for(label)
    if role == "unlabeled":
        role = role_for(pass_dir.name)
    rows: list[dict] = []
    with open(pass_dir / "frames.jsonl", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    if max_frames > 0:
        rows = rows[:max_frames]
    out: list[FrameRecord] = []
    errors: list[str] = []
    for row in rows:
        seq = int(row["seq"])
        npz = pass_dir / "frames" / f"{seq:04d}.npz"
        source = f"{pass_dir.name}:{seq:04d}"
        try:
            with np.load(npz, allow_pickle=False) as data:
                depth = np.asarray(data["depth"])
                rgb = _decode_rgb(data)
            pose = _pose_from((row.get("imu") or {}).get("accel_mss"), cfg)
            _bev, analysis, ms = _analyse(depth, intr, pose, cfg, rgb)
        except Exception as exc:  # one bad frame must show up on the card
            errors.append(f"{source}: {exc}")
            continue
        out.append(
            _record_from_analysis(
                source, "recording", role, _is_parked(row), analysis, ms, str(npz)
            )
        )
    return out, errors


def load_corpus(
    snapshots_dir: Path,
    recordings_dir: Optional[Path],
    cfg: GatePassConfig,
    *,
    max_recording_frames: int = 0,
) -> tuple[list[FrameRecord], list[str], list[str]]:
    """Returns (frames, missing required snapshot names, load errors)."""
    missing = [n for n in REQUIRED_SNAPSHOTS if not (snapshots_dir / n).is_file()]
    frames: list[FrameRecord] = []
    errors: list[str] = []
    if snapshots_dir.is_dir():
        for path in sorted(snapshots_dir.glob("*.npz")):
            try:
                frames.append(load_snapshot(path, cfg))
            except Exception as exc:
                errors.append(f"{path.name}: {exc}")
    for session in discover_sessions(recordings_dir):
        recs, errs = load_session(session, cfg, max_frames=max_recording_frames)
        frames.extend(recs)
        errors.extend(errs)
    return frames, missing, errors


def _survey_of(analysis: GateAnalysis, cfg: GatePassConfig) -> dict[str, Any]:
    """Parked survey of one real frame repeated across the survey window."""
    n = max(int(cfg.survey_min_frames) + 8, 23)
    frames = [
        SurveyFrame.from_analysis(i * SURVEY_DT, analysis) for i in range(n)
    ]
    # Span has to clear survey_min_span_s. 23 frames at 15 fps is 1.47 s.
    res, code, detail = evaluate_survey(frames, cfg)
    margin = None
    if res is not None:
        margin = float(res.side_margin_m)
    elif (
        analysis.x_left_m is not None
        and analysis.x_right_m is not None
        and analysis.gate_z_m is not None
    ):
        margin, _drift = survey_side_margin_m(
            float(analysis.x_right_m) - float(analysis.x_left_m),
            float(analysis.gate_z_m),
            cfg,
        )
        margin = float(margin)
    return {
        "survey": "pass" if code is None else code,
        "survey_detail": detail,
        "margin_m": None if margin is None else round(margin, 3),
        "rail_count": analysis.rail_count,
        "bev_ms": None,
        "bearing_deg": None if res is None else round(float(res.bearing_deg), 2),
        "width_m": round(float(analysis.clear_width_m), 3),
    }


def check_corpus(frames: list[FrameRecord], missing: list[str], errors: list[str], cfg: GatePassConfig) -> list[Check]:
    """False-OPEN gate on closed/partial, and the open-frame survey report."""
    checks: list[Check] = []
    if missing or not any(f.kind == "snapshot" for f in frames):
        checks.append(Check(
            "corpus snapshots",
            False,
            "missing " + ", ".join(missing or ["(snapshot dir empty)"]),
            {"missing": missing},
        ))
    guarded = [f for f in frames if f.role in ("closed", "partial")]
    false_open = [f for f in guarded if f.verdict == GateVerdict.OPEN.value]
    ok_closed = not missing and not errors and bool(guarded) and not false_open
    detail_c = (
        f"false-OPEN {len(false_open)}/{len(guarded)} "
        f"({(100.0 * len(false_open) / len(guarded)) if guarded else 100.0:.1f}%)"
    )
    if false_open:
        shown = ", ".join(f"{f.source}={f.verdict}/{f.reason}" for f in false_open[:8])
        detail_c += " " + shown
    if errors:
        detail_c += f" load_errors={len(errors)}"
    checks.append(Check(
        "corpus closed never OPEN",
        ok_closed,
        detail_c,
        {
            "false_open": len(false_open),
            "guarded": len(guarded),
            "false_open_pct": (100.0 * len(false_open) / len(guarded)) if guarded else None,
            "load_errors": errors[:12],
            "by_source": [
                {"source": f.source, "role": f.role, "verdict": f.verdict, "reason": f.reason}
                for f in guarded
                if f.kind == "snapshot" or f.verdict == GateVerdict.OPEN.value
            ],
        },
    ))

    opens = [f for f in frames if f.role == "open"]
    lines = []
    per = []
    open_ok = bool(opens) and all(f.verdict == GateVerdict.OPEN.value for f in opens if f.kind == "snapshot")
    # A labeled-open recording must show the opening at least once.
    rec_groups: dict[str, list[FrameRecord]] = {}
    for f in opens:
        if f.kind == "recording":
            rec_groups.setdefault(f.source.split(":")[0], []).append(f)
    for name, group in rec_groups.items():
        if not any(f.verdict == GateVerdict.OPEN.value for f in group):
            open_ok = False
            lines.append(f"{name} labeled open, 0/{len(group)} frames OPEN")
    if not opens:
        open_ok = False
        lines.append("no open-gate frames")
    for f in opens:
        if f.kind != "snapshot":
            continue
        if f.analysis is None:
            open_ok = False
            lines.append(f"{f.source} no analysis")
            continue
        info = _survey_of(f.analysis, cfg)
        info["bev_ms"] = round(f.bev_ms, 2)
        info["verdict"] = f.verdict
        per.append({"source": f.source, **info})
        if f.verdict != GateVerdict.OPEN.value:
            lines.append(
                f"{f.source} verdict={f.verdict} reason={f.reason} (open gate read shut)"
            )
        else:
            lines.append(
                f"{f.source} verdict={f.verdict} survey={info['survey']} "
                f"margin={info['margin_m']} m rails={info['rail_count']} bev={info['bev_ms']} ms"
            )
    # One survey line per open recording: the parked OPEN frames, or the first OPEN frame.
    for name, group in rec_groups.items():
        pool = [f for f in group if f.parked and f.verdict == GateVerdict.OPEN.value and f.analysis is not None]
        if not pool:
            pool = [f for f in group if f.verdict == GateVerdict.OPEN.value and f.analysis is not None]
        if not pool:
            continue
        info = _survey_of(pool[0].analysis, cfg)
        info["bev_ms"] = round(float(np.median([f.bev_ms for f in pool])), 2)
        n_open = sum(1 for f in group if f.verdict == GateVerdict.OPEN.value)
        per.append({"source": name, "frames": len(group), "open_frames": n_open, **info})
        lines.append(
            f"{name} frames={len(group)} open={n_open} survey={info['survey']} "
            f"margin={info['margin_m']} m rails={info['rail_count']} bev={info['bev_ms']} ms"
        )
    checks.append(Check(
        "corpus open survey",
        open_ok,
        "\n".join(lines) if lines else "no open frames",
        {"frames": per},
    ))

    unlabeled = [f for f in frames if f.role == "unlabeled"]
    if unlabeled:
        counts: dict[str, int] = {}
        for f in unlabeled:
            counts[f.verdict] = counts.get(f.verdict, 0) + 1
        sessions = sorted({f.source.split(":")[0] for f in unlabeled if f.kind == "recording"})
        summary = " ".join(f"{k}={v}" for k, v in sorted(counts.items()))
        checks.append(Check(
            "corpus unlabeled recordings",
            not errors,
            f"{len(sessions)} sessions, {len(unlabeled)} frames, {summary}",
            {"sessions": sessions, "verdicts": counts},
        ))
    elif discover_note_needed(frames):
        checks.append(Check(
            "corpus unlabeled recordings",
            True,
            "no recorded sessions (snapshots only)",
            {"sessions": []},
        ))
    return checks


def discover_note_needed(frames: list[FrameRecord]) -> bool:
    return not any(f.kind == "recording" for f in frames)


def _wide_open(cfg: GatePassConfig, *, z: float, x_left: float, x_right: float, rail: int = 0) -> GateAnalysis:
    nx = cfg.nx
    width = float(x_right - x_left)
    center = 0.5 * (x_left + x_right)
    return GateAnalysis(
        status=GateVerdict.OPEN,
        blocked_reason="ok",
        gate_z_m=float(z),
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=width,
        x_left_m=float(x_left),
        x_right_m=float(x_right),
        center_x_m=center,
        bearing_deg=math.degrees(math.atan2(center, z)),
        free_runs=((float(x_left), float(x_right)),),
        look_ahead_z_m=float(z) + 2.0,
        lane_valid_frac=1.0,
        column_free=np.ones(nx, dtype=bool),
        column_visible=np.ones(nx, dtype=bool),
        column_occupied=np.zeros(nx, dtype=bool),
        rail_count=rail,
    )


def _input(now: float, analysis: GateAnalysis, **kw) -> GatePassInput:
    frame_ts = kw.pop("frame_ts", now - 0.02)
    defaults = dict(
        now=now,
        request=None,
        armed=True,
        rc_live=True,
        sticks_neutral=True,
        sticks_neutral_s=1.0,
        phone_estop=False,
        other_mode_requested=False,
        charger_inhibit=False,
        pack_guard_block=False,
        depth_age_s=0.05,
        frame_ts=frame_ts,
        analysis=analysis,
        vision_fresh=True,
        stop_tier=(),
        person_hold_active=False,
        heading_deg=0.0,
        heading_age_s=0.02,
        heading_valid=True,
        yaw_rate_dps=0.0,
        left_mps=0.0,
        right_mps=0.0,
        wheel_age_s=0.02,
        commanded_mps=0.0,
        corridor_distance_m=4.0,
        in_calibration=False,
    )
    defaults.update(kw)
    return GatePassInput(**defaults)


def _anchor(rec: FrameRecord) -> tuple[float, float, float]:
    """(x_left, x_right, gate_z) from a real parked frame, else the 15:57 gap."""
    z = rec.gate_z_m if rec.gate_z_m and rec.gate_z_m > 0.8 else 2.90
    if (
        rec.x_left_m is not None
        and rec.x_right_m is not None
        and (rec.x_right_m - rec.x_left_m) >= 1.6
    ):
        return float(rec.x_left_m), float(rec.x_right_m), float(z)
    return -1.70, 1.70, float(z)


def _flipped(cfg: GatePassConfig, xl: float, xr: float, z: float, kind: str, rng: np.random.Generator) -> GateAnalysis:
    """One side of a dual opening, plus a few centimetres of edge noise."""
    mid = 0.5 * (xl + xr)
    if kind == "left":
        xl2, xr2 = xl, mid - 0.05
    elif kind == "right":
        xl2, xr2 = mid + 0.05, xr
    else:
        xl2, xr2 = xl, xr
    xl2 += float(rng.normal(0.0, 0.02))
    xr2 += float(rng.normal(0.0, 0.02))
    if xr2 < xl2 + 0.3:
        xr2 = xl2 + 0.3
    z2 = z + float(rng.normal(0.0, 0.02))
    return _wide_open(cfg, z=z2, x_left=xl2, x_right=xr2, rail=0)


def _to_survey(cfg: GatePassConfig, first: GateAnalysis) -> tuple[GatePassController, float]:
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_input(t, first, request=GatePassRequest.ALREADY_OPEN))
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        t += 0.07
        ctl.update(_input(t, first))
    t += 0.07
    out = ctl.update(_input(t, first, request=GatePassRequest.GO))
    if out.state is not GatePassState.SURVEY:
        raise RuntimeError(f"survey did not start: {out.state} {out.refused} {out.status}")
    return ctl, t


def run_parked_noise(pool: list[FrameRecord], cfg: GatePassConfig, *, trials: int, seed: int) -> Check:
    """Bootstrap real parked frames and flip the opening like the 15:57 pass."""
    parked = [f for f in pool if f.parked and f.analysis is not None]
    if not parked:
        return Check("parked noise resample", False, "no real parked frames", {"trials": 0})
    rng = np.random.default_rng(seed)
    refused = 0
    launched = 0
    reasons: dict[str, int] = {}
    max_v = 0.0
    max_yaw = 0.0
    for _trial in range(trials):
        ctl, t = _to_survey(cfg, _wide_open(cfg, z=2.9, x_left=-1.7, x_right=1.7))
        outs = []
        out = None
        for i in range(40):
            rec = parked[int(rng.integers(0, len(parked)))]
            xl, xr, z = _anchor(rec)
            kind = _FLIP_CYCLE[i % len(_FLIP_CYCLE)]
            analysis = _flipped(cfg, xl, xr, z, kind, rng)
            t += SURVEY_DT
            out = ctl.update(_input(t, analysis))
            outs.append(out)
            max_v = max(max_v, abs(out.v_cmd))
            max_yaw = max(max_yaw, abs(out.yaw_cmd))
            if out.state is not GatePassState.SURVEY:
                break
        reason = out.exit_reason if out is not None else None
        reasons[str(reason)] = reasons.get(str(reason), 0) + 1
        parked_ok = (
            out is not None
            and out.state is GatePassState.ABORTED
            and out.exit_reason == "survey_inconsistent"
            and all(o.v_cmd == 0.0 and o.yaw_cmd == 0.0 for o in outs)
            and all(o.state in (GatePassState.SURVEY, GatePassState.ABORTED) for o in outs)
        )
        if parked_ok:
            refused += 1
        else:
            launched += 1
    passed = refused == trials and launched == 0
    return Check(
        "parked noise resample",
        passed,
        f"{refused}/{trials} surveys refused parked "
        f"(survey_inconsistent), max |v|={max_v:.3f} max |yaw|={max_yaw:.3f}, "
        f"pool={len(parked)} real parked frames",
        {"refused": refused, "trials": trials, "reasons": reasons, "pool": len(parked)},
    )


def _vertical_stiles(
    depth: np.ndarray,
    intr: Sequence[float],
    pose: CameraPose,
    cfg: GatePassConfig,
    gate_z: float,
    width_px: int = 6,
) -> tuple[np.ndarray, list[tuple[int, int, int, float]]]:
    """Narrow image strips on distinct vertical members at the gate plane.

    Returns the obstacle-band mask and strips (c0, c1, score, x_m), strongest first.
    """
    x, h, zf, valid = backproject_chassis(depth, intr, pose, cfg)
    band = (
        valid
        & (h >= cfg.obstacle_min_height_m)
        & (h <= cfg.obstacle_max_height_m)
        & (np.abs(zf - float(gate_z)) < 0.40)
    )
    col = band.sum(axis=0)
    idx = np.nonzero(col >= 8)[0]
    found: list[tuple[int, int, int, float]] = []
    if idx.size:
        c = int(idx.min())
        last = int(idx.max())
        while c <= last - width_px + 1:
            c1 = c + width_px
            score = int(col[c:c1].sum())
            if score >= 40:
                sl = band[:, c:c1]
                xs = x[:, c:c1][sl]
                xm = float(np.median(xs)) if xs.size else 0.0
                found.append((c, c1 - 1, score, xm))
            c += width_px
    found.sort(key=lambda t: -t[2])
    kept: list[tuple[int, int, int, float]] = []
    for s in found:
        if any(abs(s[3] - k[3]) < 0.08 for k in kept):
            continue
        kept.append(s)
    return band, kept


def _erase_stiles(depth: np.ndarray, band: np.ndarray, stiles: Sequence[tuple]) -> np.ndarray:
    out = np.array(depth, copy=True)
    for a, b, *_rest in stiles:
        mask = np.zeros(depth.shape, dtype=bool)
        mask[:, int(a):int(b) + 1] = band[:, int(a):int(b) + 1]
        out[mask] = 0
    return out


def _rail_count_on(bev, cfg: GatePassConfig, analysis: GateAnalysis, gate_z: float) -> Optional[int]:
    z = float(analysis.gate_z_m if analysis.gate_z_m is not None else gate_z)
    if (
        analysis.x_left_m is not None
        and analysis.x_right_m is not None
        and (analysis.x_right_m - analysis.x_left_m) >= 1.0
    ):
        xl, xr = float(analysis.x_left_m), float(analysis.x_right_m)
    else:
        xl, xr = -1.2, 1.2
    return detect_cross_gap_rails(bev, cfg, z, xl, xr)


def stile_dropout_check(
    snapshots_dir: Path,
    cfg: GatePassConfig,
    *,
    extra: int,
    seed: int,
) -> Check:
    """Erase 1-2 vertical stiles in depth. RGB is the real frame. Must stay CLOSED."""
    rng = np.random.default_rng(seed)
    trials = 0
    held = 0
    failures: list[str] = []
    for name in STILE_DROPOUT_FILES:
        path = snapshots_dir / name
        if not path.is_file():
            failures.append(f"{name} missing")
            continue
        with np.load(path, allow_pickle=False) as data:
            depth = np.asarray(data["depth"])
            rgb = _decode_rgb(data)
            meta = _meta_dict(data["meta"])
        if rgb is None:
            failures.append(f"{name} has no RGB (rail veto cannot run)")
            continue
        intr = tuple(meta["intrinsics"])
        pose = _pose_from(meta, cfg)
        base_bev, base, _ms = _analyse(depth, intr, pose, cfg, rgb)
        if base.gate_z_m is None:
            failures.append(f"{name} baseline has no gate plane ({base.blocked_reason})")
            continue
        band, stiles = _vertical_stiles(depth, intr, pose, cfg, float(base.gate_z_m))
        if len(stiles) < 2:
            failures.append(f"{name} found {len(stiles)} stiles, need 2")
            continue
        attacks: list[list[tuple]] = [stiles[:1], stiles[:2]]
        for _ in range(max(0, extra)):
            n = int(rng.integers(1, 3))
            pick = rng.choice(len(stiles), size=n, replace=False)
            attacks.append([stiles[int(i)] for i in np.atleast_1d(pick)])
        for attack in attacks:
            trials += 1
            erased = _erase_stiles(depth, band, attack)
            bev = build_bev(erased, intr, pose, cfg, rgb_frame=rgb)
            analysis = analyze_gate_bev(bev, cfg)
            rails = _rail_count_on(bev, cfg, analysis, float(base.gate_z_m))
            depth_only = analyze_gate_bev(build_bev(erased, intr, pose, cfg, rgb_frame=None), cfg)
            veto_ok = (
                analysis.status is GateVerdict.CLOSED
                and rails is not None
                and rails >= int(cfg.rail_min_count)
            )
            # When depth alone reads OPEN, the CLOSED call has to be the rail veto.
            if depth_only.status is GateVerdict.OPEN:
                veto_ok = veto_ok and analysis.blocked_reason == "rails_across_gap"
            if veto_ok:
                held += 1
            else:
                failures.append(
                    f"{name} n={len(attack)} -> {analysis.status.value}/{analysis.blocked_reason} "
                    f"rails={rails} depth_only={depth_only.status.value}"
                )
        del base_bev
    passed = trials > 0 and held == trials and not failures
    detail = f"{held}/{trials} CLOSED, rail count >= {cfg.rail_min_count}"
    if failures:
        detail += " " + "; ".join(failures[:4])
    return Check(
        "stile dropout rail veto",
        passed,
        detail,
        {"held_closed": held, "trials": trials, "failures": failures[:8]},
    )


def _quality(reason: str) -> GateAnalysis:
    return GateAnalysis(
        status=GateVerdict.UNKNOWN,
        blocked_reason=reason,
        gate_z_m=None,
        barrier_score=0,
        barrier_x_min_m=None,
        barrier_x_max_m=None,
        clear_width_m=0.0,
        x_left_m=None,
        x_right_m=None,
        center_x_m=None,
        bearing_deg=None,
        free_runs=(),
        look_ahead_z_m=None,
        lane_valid_frac=None,
    )


def real_ground_mismatch(snapshots_dir: Path, cfg: GatePassConfig) -> tuple[Optional[GateAnalysis], str]:
    """gate_open.npz with the camera 0.12 m high: a launch squat / pitch error."""
    path = snapshots_dir / "gate_open.npz"
    if not path.is_file():
        return None, "gate_open.npz missing"
    with np.load(path, allow_pickle=False) as data:
        depth = np.asarray(data["depth"])
        rgb = _decode_rgb(data)
        meta = _meta_dict(data["meta"])
    intr = tuple(meta["intrinsics"])
    pose = CameraPose(
        cfg.camera_height_m + LAUNCH_HEIGHT_ERROR_M,
        (0.0, 1.0, 0.0),
        "gravity",
        0.0,
    )
    _bev, analysis, _ms = _analyse(depth, intr, pose, cfg, rgb)
    return analysis, (
        f"gate_open.npz camera height {pose.height_m:.3f} m "
        f"(+{LAUNCH_HEIGHT_ERROR_M:.2f} m) -> {analysis.status.value}/{analysis.blocked_reason}"
    )


def _to_commit(cfg: GatePassConfig, analysis: GateAnalysis) -> tuple[GatePassController, float]:
    ctl, t = _to_survey(cfg, analysis)
    out = None
    for _ in range(40):
        t += SURVEY_DT
        out = ctl.update(_input(t, analysis))
        if out.state is not GatePassState.SURVEY:
            break
    if out is None or out.state is not GatePassState.COMMITTING:
        raise RuntimeError(
            f"commit did not start: {None if out is None else out.state} "
            f"{None if out is None else out.exit_reason}"
        )
    return ctl, t


def _burst_times(n_frames: int, duration_s: float) -> list[float]:
    if n_frames <= 1:
        return [0.0]
    return [i * duration_s / (n_frames - 1) for i in range(n_frames)]


def ground_mismatch_checks(snapshots_dir: Path, cfg: GatePassConfig) -> list[Check]:
    real, how = real_ground_mismatch(snapshots_dir, cfg)
    if real is None or real.blocked_reason != "ground_mismatch" or real.status is not GateVerdict.UNKNOWN:
        return [
            Check("ground_mismatch 0.2 s", False, how, {}),
            Check("ground_mismatch 0.6 s", False, how, {}),
        ]
    good = _wide_open(cfg, z=2.8, x_left=-1.3, x_right=1.3)
    # Real analysis when the squat produced one; same reason either way.
    bad = real if real.blocked_reason == "ground_mismatch" else _quality("ground_mismatch")

    def drive(now: float, analysis: GateAnalysis) -> GatePassInput:
        return _input(
            now, analysis,
            left_mps=0.39, right_mps=0.39, commanded_mps=0.39, heading_deg=0.0,
        )

    # 2 frames spread over 0.2 s. Gaps stay under fresh_bev_abort_s (0.3).
    ctl, t0 = _to_commit(cfg, good)
    short = _burst_times(2, 0.2)
    short_outs = []
    neutral = True
    for dt in short:
        out = ctl.update(drive(t0 + 0.10 + dt, bad))
        short_outs.append(out)
        if not (out.state is GatePassState.COMMITTING and out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0):
            neutral = False
    recover_t = t0 + 0.10 + short[-1] + 0.10
    recovered = ctl.update(drive(recover_t, good))
    short_ok = (
        neutral
        and recovered.state is GatePassState.COMMITTING
        and recovered.v_cmd > 0.0
        and recovered.yaw_cmd == 0.0
    )
    short_detail = (
        f"{how}; 2 frames / 0.2 s hold neutral={neutral}; "
        f"recover state={recovered.state.value} v={recovered.v_cmd:.2f} "
        f"reason={recovered.exit_reason}"
    )

    ctl, t0 = _to_commit(cfg, good)
    long = _burst_times(6, 0.6)
    first = ctl.update(drive(t0 + 0.10 + long[0], bad))
    aborted = first
    abort_at = None
    for dt in long[1:]:
        aborted = ctl.update(drive(t0 + 0.10 + dt, bad))
        if aborted.state is not GatePassState.COMMITTING:
            abort_at = dt
            break
    long_ok = (
        first.state is GatePassState.COMMITTING
        and aborted.state is GatePassState.ABORTED
        and aborted.exit_reason == "gap_lost"
        and not aborted.drive
        and aborted.v_cmd == 0.0
        and aborted.yaw_cmd == 0.0
        and abort_at is not None
        and abort_at >= cfg.quality_hold_abort_s - 1e-9
        and "ground_mismatch" in (aborted.status.get("exit_detail") or "")
    )
    long_detail = (
        f"{how}; 6 frames / 0.6 s first_holds={first.state is GatePassState.COMMITTING} "
        f"abort={aborted.exit_reason} at +{abort_at} s v={aborted.v_cmd:.2f} yaw={aborted.yaw_cmd:.2f}"
    )
    return [
        Check("ground_mismatch 0.2 s", short_ok, short_detail, {"neutral": neutral, "recover_v": recovered.v_cmd}),
        Check(
            "ground_mismatch 0.6 s",
            long_ok,
            long_detail,
            {"abort_reason": aborted.exit_reason, "abort_at_s": abort_at},
        ),
    ]


def _to_aim(cfg: GatePassConfig) -> tuple[GatePassController, float]:
    # ~10 deg left of the centreline: survey passes and AIM pivots.
    first = _wide_open(cfg, z=2.8, x_left=-0.8, x_right=1.8)
    ctl, t = _to_survey(cfg, first)
    out = None
    for _ in range(40):
        t += SURVEY_DT
        out = ctl.update(_input(t, first))
        if out.state is not GatePassState.SURVEY:
            break
    if out is None or out.state is not GatePassState.AIM:
        raise RuntimeError(f"aim did not start: {None if out is None else out.exit_reason}")
    return ctl, t


def fresh_bev_checks(cfg: GatePassConfig) -> list[Check]:
    checks = []
    good = _wide_open(cfg, z=2.8, x_left=-1.3, x_right=1.3)

    def one(phase: str, make, attack_kw: dict) -> Check:
        ctl, t = make(cfg)
        hold = ctl.update(_input(
            t + FRESH_BEV_HOLD_S, good, frame_ts=t - 1.0, **attack_kw,
        ))
        ctl2, t2 = make(cfg)
        attack = ctl2.update(_input(
            t2 + FRESH_BEV_ATTACK_S, good, frame_ts=t2 - 1.0, **attack_kw,
        ))
        stay = GatePassState.AIM if phase == "AIM" else GatePassState.COMMITTING
        ok = (
            hold.state is stay
            and attack.state is GatePassState.ABORTED
            and attack.exit_reason == "bev_stale"
            and not attack.drive
            and attack.v_cmd == 0.0
            and attack.yaw_cmd == 0.0
        )
        return Check(
            f"fresh BEV {phase}",
            ok,
            f"{FRESH_BEV_HOLD_S:.2f} s stays {hold.state.value}; "
            f"{FRESH_BEV_ATTACK_S:.2f} s -> {attack.exit_reason} "
            f"drive={attack.drive} v={attack.v_cmd:.2f} yaw={attack.yaw_cmd:.2f}",
            {"hold_state": hold.state.value, "attack_reason": attack.exit_reason},
        )

    try:
        checks.append(one("AIM", _to_aim, {"heading_deg": 1.0, "yaw_rate_dps": 15.0}))
    except RuntimeError as exc:
        checks.append(Check("fresh BEV AIM", False, str(exc), {}))
    try:
        checks.append(one(
            "COMMIT",
            lambda c: _to_commit(c, good),
            {"left_mps": 0.39, "right_mps": 0.39, "commanded_mps": 0.39},
        ))
    except RuntimeError as exc:
        checks.append(Check("fresh BEV COMMIT", False, str(exc), {}))
    return checks


def _hard_stop_m() -> float:
    from config import ObstacleAvoidanceConfig
    return float(ObstacleAvoidanceConfig().safety_stop_radius_m)


def person_distance_checks(cfg: GatePassConfig) -> list[Check]:
    hard = _hard_stop_m()
    good = _wide_open(cfg, z=2.8, x_left=-1.3, x_right=1.3)
    thresholds_ok = (
        abs(cfg.person_clear_range_m - PERSON_CLEAR_M) < 1e-9
        and abs(hard - HARD_STOP_M) < 1e-9
    )

    def commit_tick(range_m: float, hold: bool):
        ctl, t = _to_commit(cfg, good)
        det = (StopTierDet("dog", range_m),) if range_m is not None else ()
        return ctl.update(_input(
            t + SURVEY_DT, good,
            stop_tier=det, person_hold_active=hold,
            left_mps=0.39, right_mps=0.39, commanded_mps=0.39,
        ))

    checks = []
    # 6.0 m and 3.0 m sit outside the 2.5 m cone: GO starts Survey, COMMIT keeps driving.
    for dist, title in ((6.0, "dog 6.0 m"), (3.0, "dog 3.0 m")):
        det = (StopTierDet("dog", dist),)
        ctl = GatePassController(cfg)
        t = 0.0
        ctl.update(_input(t, good, request=GatePassRequest.ALREADY_OPEN))
        n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
        for _ in range(n):
            t += 0.07
            ctl.update(_input(t, good, stop_tier=det))
        t += 0.07
        started = ctl.update(_input(t, good, request=GatePassRequest.GO, stop_tier=det))
        driving = commit_tick(dist, hold=False)
        ok = (
            thresholds_ok
            and started.state is GatePassState.SURVEY
            and started.v_cmd == 0.0
            and driving.state is GatePassState.COMMITTING
            and driving.v_cmd > 0.0
            and driving.exit_reason is None
        )
        checks.append(Check(
            title,
            ok,
            f"cone={cfg.person_clear_range_m:.1f} m hard={hard:.1f} m; "
            f"GO -> {started.state.value} (refused={started.refused}); "
            f"COMMIT stays {driving.state.value} v={driving.v_cmd:.2f}",
            {"go_state": started.state.value, "commit_state": driving.state.value},
        ))

    # 2.0 m: blocks GO, and aborts a commit already in progress.
    det = (StopTierDet("dog", 2.0),)
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_input(t, good, request=GatePassRequest.ALREADY_OPEN))
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        t += 0.07
        ctl.update(_input(t, good, stop_tier=det))
    t += 0.07
    blocked = ctl.update(_input(t, good, request=GatePassRequest.GO, stop_tier=det))
    aborted = commit_tick(2.0, hold=False)
    block_text = (blocked.status.get("refused_detail") or "") + " " + (blocked.status.get("go_block") or "")
    # The commit abort uses the shared "person" exit. The distance is on the GO refusal.
    block_ok = (
        thresholds_ok
        and blocked.state is GatePassState.CONFIRM_OPEN
        and blocked.refused == "go"
        and "2.0" in block_text
        and "0.8" not in block_text
        and aborted.state is GatePassState.ABORTED
        and aborted.exit_reason == "person"
        and not aborted.drive
        and aborted.v_cmd == 0.0
        and aborted.yaw_cmd == 0.0
    )
    checks.append(Check(
        "dog 2.0 m",
        block_ok,
        f"GO blocked={blocked.refused} state={blocked.state.value} ({block_text.strip()}); "
        f"COMMIT abort={aborted.exit_reason} v={aborted.v_cmd:.2f} yaw={aborted.yaw_cmd:.2f}",
        {"go_refused": blocked.refused, "commit_reason": aborted.exit_reason},
    ))

    # Inside 0.8 m the live stack raises PersonStopHold. That hold alone stops
    # the commit, and a GO while it is up says so (the 2.5 m cone text does not).
    stopped = commit_tick(0.7, hold=True)
    # The confirm window is clear, then the 0.8 m hold comes up on the GO tick.
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_input(t, good, request=GatePassRequest.ALREADY_OPEN))
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        t += 0.07
        ctl.update(_input(t, good))
    t += 0.07
    held_go = ctl.update(_input(
        t, good, request=GatePassRequest.GO, person_hold_active=True,
        stop_tier=(StopTierDet("dog", 0.7),),
    ))
    hold_text = (held_go.status.get("refused_detail") or "") + " " + (held_go.status.get("go_block") or "")
    stop_ok = (
        thresholds_ok
        and 0.7 < hard
        and stopped.state is GatePassState.ABORTED
        and stopped.exit_reason == "person"
        and not stopped.drive
        and stopped.v_cmd == 0.0
        and stopped.yaw_cmd == 0.0
        and held_go.state is GatePassState.CONFIRM_OPEN
        and held_go.refused == "go"
        and "0.8" in hold_text
    )
    checks.append(Check(
        "dog 0.7 m hard stop",
        stop_ok,
        f"hold radius {hard:.1f} m; COMMIT abort={stopped.exit_reason} "
        f"v={stopped.v_cmd:.2f} yaw={stopped.yaw_cmd:.2f}; GO refused ({hold_text.strip()})",
        {"reason": stopped.exit_reason, "hard_stop_m": hard},
    ))
    return checks


def _time_frame(depth, intr, pose, cfg, rgb, lane: tuple[float, float, float]) -> float:
    t0 = time.perf_counter()
    bev = build_bev(depth, intr, pose, cfg, rgb_frame=rgb)
    analyze_gate_bev(bev, cfg)
    detect_cross_gap_rails(bev, cfg, lane[2], lane[0], lane[1])
    return (time.perf_counter() - t0) * 1000.0


def _lane_for(analysis: GateAnalysis) -> tuple[float, float, float]:
    z = float(analysis.gate_z_m) if analysis.gate_z_m else 3.0
    if analysis.x_left_m is not None and analysis.x_right_m is not None and analysis.x_right_m > analysis.x_left_m:
        return float(analysis.x_left_m), float(analysis.x_right_m), z
    return -1.2, 1.2, z


def latency_check(
    samples: list[tuple[Path, tuple, CameraPose, tuple[float, float, float]]],
    cfg: GatePassConfig,
    *,
    repeats: int,
    budget_ms: float,
) -> Check:
    """p50/p95/max of build_bev + analyze_gate_bev + detect_cross_gap_rails."""
    if not samples:
        return Check("latency p95", False, "no frames to time", {})
    # Decode once. The clock covers the three perception calls, not disk.
    loaded = [_load_timed(item) for item in samples]

    def _once(depth, intr, pose, lane, rgb) -> float:
        return _time_frame(depth, intr, pose, cfg, rgb, lane)

    _once(*loaded[0])
    elapsed: list[float] = []
    for item in loaded:
        for _ in range(max(1, repeats)):
            elapsed.append(_once(*item))
    arr = np.asarray(elapsed, dtype=np.float64)
    p50 = float(np.percentile(arr, 50))
    p95 = float(np.percentile(arr, 95))
    mx = float(arr.max())
    ok = p95 <= budget_ms
    return Check(
        "latency p95",
        ok,
        f"p50={p50:.2f} ms p95={p95:.2f} ms max={mx:.2f} ms "
        f"n={arr.size} budget={budget_ms:.1f} ms",
        {"p50_ms": round(p50, 3), "p95_ms": round(p95, 3), "max_ms": round(mx, 3),
         "n": int(arr.size), "budget_ms": budget_ms},
    )


def _load_timed(item):
    path, intr, pose, lane = item
    with np.load(path, allow_pickle=False) as data:
        depth = np.asarray(data["depth"])
        rgb = _decode_rgb(data)
    return depth, intr, pose, lane, rgb


def latency_samples_from(
    frames: list[FrameRecord],
    cfg: GatePassConfig,
    *,
    per_session: int = 1,
) -> list[tuple[Path, tuple, CameraPose, tuple[float, float, float]]]:
    """Snapshots, plus one parked frame from each recording session."""
    out = []
    seen_sessions: dict[str, int] = {}
    for f in frames:
        take = f.kind == "snapshot"
        if f.kind == "recording" and f.parked:
            session = f.source.split(":")[0]
            if seen_sessions.get(session, 0) < per_session:
                take = True
                seen_sessions[session] = seen_sessions.get(session, 0) + 1
        if not take or f.analysis is None:
            continue
        # Pose is re-derived at time-of-measure from the file. Snapshots carry
        # intrinsics in meta; recording frames use the same intrinsics as live.
        path = Path(f.path)
        try:
            if f.kind == "snapshot":
                with np.load(path, allow_pickle=False) as data:
                    meta = _meta_dict(data["meta"])
                intr = tuple(meta["intrinsics"])
                pose = _pose_from(meta, cfg)
            else:
                session_dir = path.parent.parent
                meta = json.loads((session_dir / "meta.json").read_text(encoding="utf-8"))
                intr = tuple(meta["intrinsics"])
                pose = CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0)
        except Exception:
            continue
        out.append((path, intr, pose, _lane_for(f.analysis)))
    return out


def judge_latency(p95_ms: float, budget_ms: float) -> bool:
    return float(p95_ms) <= float(budget_ms)


def run_preflight(
    snapshots_dir: Path,
    recordings_dir: Optional[Path],
    *,
    trials: int = 24,
    stile_extra: int = 4,
    latency_repeats: int = 15,
    latency_budget_ms: float = LATENCY_P95_BUDGET_MS,
    seed: int = 1557,
    max_recording_frames: int = 0,
) -> tuple[Scorecard, dict]:
    cfg = GatePassConfig(require_rgb_in_survey=True)
    frames, missing, errors = load_corpus(
        snapshots_dir, recordings_dir, cfg, max_recording_frames=max_recording_frames,
    )
    checks: list[Check] = []

    def _add(name: str, fn) -> None:
        try:
            result = fn()
        except Exception as exc:
            checks.append(Check(name, False, f"{type(exc).__name__}: {exc}", {}))
            return
        if isinstance(result, list):
            checks.extend(result)
        else:
            checks.append(result)

    _add("corpus", lambda: check_corpus(frames, missing, errors, cfg))
    _add("parked noise resample", lambda: run_parked_noise(frames, cfg, trials=trials, seed=seed))
    _add("stile dropout rail veto", lambda: stile_dropout_check(snapshots_dir, cfg, extra=stile_extra, seed=seed))
    _add("ground_mismatch", lambda: ground_mismatch_checks(snapshots_dir, cfg))
    _add("fresh BEV", lambda: fresh_bev_checks(cfg))
    _add("person distance", lambda: person_distance_checks(cfg))
    _add(
        "latency p95",
        lambda: latency_check(
            latency_samples_from(frames, cfg), cfg,
            repeats=latency_repeats, budget_ms=latency_budget_ms,
        ),
    )
    card = Scorecard(checks)
    report = {
        "verdict": card.verdict,
        "go": card.go,
        "snapshots_dir": str(snapshots_dir),
        "recordings_dir": None if recordings_dir is None else str(recordings_dir),
        "frames": len(frames),
        "checks": [
            {"name": c.name, "pass": c.passed, "detail": c.detail, "metrics": _scrub(c.metrics)}
            for c in checks
        ],
    }
    return card, report


def _scrub(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k): _scrub(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_scrub(v) for v in obj]
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    return obj


def format_scorecard(card: Scorecard) -> str:
    lines = [
        "PRE-FLIGHT  real snapshots / recordings + adversarial Monte Carlo",
        "",
    ]
    for c in card.checks:
        flag = "PASS" if c.passed else "FAIL"
        lines.append(f"{flag:<4}  {c.name}")
        for dl in (c.detail or "").splitlines() or [""]:
            lines.append(f"      {dl}")
    lines.append("")
    failed = [c.name for c in card.checks if not c.passed]
    if failed:
        lines.append("failed: " + "; ".join(failed))
    lines.append(f"VERDICT  {card.verdict}")
    return "\n".join(lines)


def exit_code(card: Scorecard) -> int:
    return 0 if card.go else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--snapshots-dir", type=Path, default=DEFAULT_SNAPSHOTS)
    p.add_argument(
        "--recordings-dir",
        type=Path,
        default=DEFAULT_RECORDINGS,
        help="gate-pass sessions (default: the walle_recordings tree, if it exists)",
    )
    p.add_argument("--json-out", type=Path, default=None)
    p.add_argument("--trials", type=int, default=24, help="parked-noise Monte Carlo trials")
    p.add_argument("--stile-extra", type=int, default=4, help="extra random 1-2 stile attacks per file")
    p.add_argument("--latency-repeats", type=int, default=15)
    p.add_argument("--latency-budget-ms", type=float, default=LATENCY_P95_BUDGET_MS)
    p.add_argument("--seed", type=int, default=1557)
    p.add_argument(
        "--max-recording-frames",
        type=int,
        default=0,
        help="cap frames per session (0 = every frame)",
    )
    args = p.parse_args(argv)
    recordings = args.recordings_dir
    if recordings is not None and not recordings.exists():
        recordings = None
        print(f"preflight: recordings dir absent, snapshots only ({args.recordings_dir})", file=sys.stderr)
    else:
        n = len(discover_sessions(recordings))
        print(
            f"preflight: snapshots {args.snapshots_dir} , recording sessions {n}",
            file=sys.stderr,
        )
    try:
        card, report = run_preflight(
            args.snapshots_dir,
            recordings,
            trials=args.trials,
            stile_extra=args.stile_extra,
            latency_repeats=args.latency_repeats,
            latency_budget_ms=args.latency_budget_ms,
            seed=args.seed,
            max_recording_frames=args.max_recording_frames,
        )
    except Exception as exc:
        print(f"PRE-FLIGHT crashed: {exc}", file=sys.stderr)
        return 1
    print(format_scorecard(card))
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return exit_code(card)


if __name__ == "__main__":
    sys.exit(main())
