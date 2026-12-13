#!/usr/bin/env python3
"""Replay a recorded gate pass through the gate-pass stack, frame by frame.

Input: a pass directory written by the gate drive recorder
(``logs/gate_recordings/<session_id>/``, pi_app/hardware/gate_pass_recorder.py).
Each frame goes through ``build_bev`` -> ``analyze_gate_bev`` ->
``GatePassController.update`` (which runs its own ``GapDebouncer``), fed with
the recorded depth, RGB (sky filter), confidence, IMU heading / yaw rate and
VESC wheel speeds. The operator inputs the recording cannot hold are set to
"all clear": armed, RC live, sticks neutral, no person, no E-STOP.

Kevin drove these passes by hand, so the robot moves during WATCH and the
wheel speeds during COMMITTING are his, not the controller's: a
``robot_moved`` or ``stall`` exit says the drive differed, not that the
perception failed. ``--still-watch`` zeroes the wheel motion and holds the
heading until the controller enters COMMITTING (watch, SURVEY and AIM are
parked or in place), to test perception on a drive-up.

Examples:
    python3 tools/replay_gate_recording.py logs/gate_recordings/20261213_101500_red_gate
    python3 tools/replay_gate_recording.py <dir> --mode already_open --set ground_band_m=0.12
    python3 tools/replay_gate_recording.py <dir> --set survey_edge_tol_m=0.20 --frames
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.gate_pass import (  # noqa: E402
    CameraPose,
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    analyze_gate_bev,
    build_bev,
    camera_pose_from_gravity,
    camera_pose_with_pitch_deg,
    gate_pass_config_from,
)

SYNC_MAX_S = 0.5   # RGB / confidence used only within this of the depth frame (as live)


def _coerce(value: str) -> Any:
    low = value.lower()
    if low in ("true", "false"):
        return low == "true"
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value


def base_config() -> GatePassConfig:
    """The robot's gate-pass config (measured geometry applied), else the module default."""
    try:
        from config import config as app_cfg
        return gate_pass_config_from(getattr(app_cfg, "gate_pass", None))
    except Exception:
        return GatePassConfig()


def apply_overrides(cfg: GatePassConfig, pairs: list[str]) -> GatePassConfig:
    names = {f.name for f in dataclasses.fields(cfg)}
    kw: dict[str, Any] = {}
    for pair in pairs:
        if "=" not in pair:
            raise SystemExit(f"--set wants key=val, got {pair!r}")
        k, v = pair.split("=", 1)
        k = k.strip()
        if k not in names:
            raise SystemExit(f"unknown GatePassConfig field {k!r}")
        kw[k] = _coerce(v.strip())
    return dataclasses.replace(cfg, **kw) if kw else cfg


def load_recording(pass_dir: Path) -> tuple[dict, list[dict]]:
    meta = json.loads((pass_dir / "meta.json").read_text(encoding="utf-8"))
    frames = []
    with open(pass_dir / "frames.jsonl", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    return meta, frames


def load_frame(pass_dir: Path, seq: int, want_rgb: bool = True) -> tuple[np.ndarray, Any, Any]:
    with np.load(pass_dir / "frames" / f"{seq:04d}.npz", allow_pickle=False) as data:
        depth = np.asarray(data["depth"])
        conf = np.asarray(data["confidence"]) if "confidence" in data.files else None
        rgb = None
        if want_rgb and "rgb_jpeg" in data.files and data["rgb_jpeg"].size:
            try:
                import cv2
                rgb = cv2.imdecode(np.asarray(data["rgb_jpeg"], dtype=np.uint8), cv2.IMREAD_COLOR)
            except Exception:
                rgb = None
    return depth, rgb, conf


def latch_pose(
    frames: list[dict],
    cfg: GatePassConfig,
    pitch_deg: Optional[float],
    gravity_pose: bool = True,
) -> CameraPose:
    """Same rule as the live reader: mean of one still stretch >= 0.5 s and
    >= 5 samples within the first 2 s when gravity_pose is enabled, else level fallback."""
    if pitch_deg is not None:
        return camera_pose_with_pitch_deg(pitch_deg, cfg)
    if not gravity_pose:
        return camera_pose_from_gravity(None, cfg)
    run: list[tuple[float, list]] = []
    t0 = None
    for f in frames:
        t = f.get("ts")
        if t is None:
            continue
        t0 = t if t0 is None else t0
        if t - t0 > 2.0:
            break
        imu = f.get("imu") or {}
        a = imu.get("accel_mss")
        if imu.get("stationary") and a and all(v is not None for v in a):
            run.append((t, a))
            if len(run) >= 5 and run[-1][0] - run[0][0] >= 0.5:
                mean = [sum(s[1][i] for s in run) / len(run) for i in range(3)]
                return camera_pose_from_gravity(mean, cfg)
        else:
            run = []
    return camera_pose_from_gravity(None, cfg)


def _f(v: Any) -> Optional[float]:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _wheel_mps(vesc: dict) -> tuple[Optional[float], Optional[float]]:
    left, right = _f(vesc.get("left_mps")), _f(vesc.get("right_mps"))
    if left is not None and right is not None:
        return left, right
    speed = _f(vesc.get("speed_mps"))
    return (speed, speed) if speed is not None else (None, None)


def replay(pass_dir: Path, cfg: GatePassConfig, *, mode: str = "watch",
           pitch_deg: Optional[float] = None, intrinsics: Optional[list] = None,
           still_watch: bool = False, restart: bool = False, use_rgb: bool = True,
           corridor_m: Optional[float] = None, gravity_pose: bool = True, on_frame=None) -> dict:
    meta, frames = load_recording(pass_dir)
    intr = intrinsics or meta.get("intrinsics")
    if not intr:
        raise SystemExit("no intrinsics in meta.json; pass --intrinsics fx,fy,cx,cy")
    pose = latch_pose(frames, cfg, pitch_deg, gravity_pose=gravity_pose)
    ctl = GatePassController(cfg)
    start_req = GatePassRequest.ALREADY_OPEN if mode == "already_open" else GatePassRequest.WATCH

    transitions: list[dict] = []
    per_state: dict[str, dict] = {}
    attempts: list[dict] = []
    prev_state = ctl.state.value
    started = False
    cur_attempt: Optional[dict] = None

    def stat(state: str, key: str, v: Optional[float]) -> None:
        if v is None:
            return
        d = per_state.setdefault(state, {"frames": 0})
        lo, hi = d.get(key + "_min"), d.get(key + "_max")
        d[key + "_min"] = v if lo is None else min(lo, v)
        d[key + "_max"] = v if hi is None else max(hi, v)

    for f in frames:
        seq = int(f["seq"])
        now = _f(f.get("ts")) or 0.0
        frame_ts = _f(f.get("depth_ts")) or now
        depth, rgb, conf = load_frame(pass_dir, seq, want_rgb=use_rgb)
        rgb_ts, conf_ts = _f(f.get("rgb_ts")), _f(f.get("conf_ts"))
        rgb_use = rgb if (rgb is not None and rgb_ts is not None and abs(frame_ts - rgb_ts) <= SYNC_MAX_S) else None
        conf_use = conf if (conf is not None and (conf_ts is None or abs(frame_ts - conf_ts) <= SYNC_MAX_S)) else None

        hint = ctl.gate_search_hint_m
        committed = ctl.committed_remaining_m
        bev = build_bev(depth, intr, pose, cfg, rgb_frame=rgb_use, confidence_map=conf_use)
        analysis = analyze_gate_bev(bev, cfg, committed_distance_m=committed, track_gate_z_m=hint,
                                    rail_lane=ctl.commit_rail_lane)

        state_now = ctl.state
        req = None
        if not started or (restart and state_now is GatePassState.IDLE):
            req = start_req
        elif state_now is GatePassState.CONFIRM_OPEN:
            req = GatePassRequest.GO

        imu = f.get("imu") or {}
        heading = _f(imu.get("heading_deg"))
        left, right = _wheel_mps(f.get("vesc") or {})
        if still_watch and state_now is not GatePassState.COMMITTING:
            left = right = 0.0 if left is not None else None
            heading = ctl._seen_heading if (ctl._seen_heading is not None and heading is not None) else heading
        corr = corridor_m if corridor_m is not None else _f(f.get("corridor_m"))

        inp = GatePassInput(
            now=now, request=req, armed=True, rc_live=True, sticks_neutral=True,
            sticks_neutral_s=60.0, phone_estop=False, other_mode_requested=False,
            charger_inhibit=False, pack_guard_block=False,
            depth_age_s=max(0.0, now - frame_ts), frame_ts=frame_ts, analysis=analysis,
            vision_fresh=True, stop_tier=(), person_hold_active=False,
            heading_deg=heading, heading_age_s=0.0, heading_valid=heading is not None,
            yaw_rate_dps=_f(imu.get("yaw_rate_dps")), left_mps=left, right_mps=right,
            wheel_age_s=0.0, commanded_mps=0.0,
            corridor_distance_m=corr if corr is not None else 10.0, in_calibration=False,
        )
        out = ctl.update(inp)
        if req in (GatePassRequest.WATCH, GatePassRequest.ALREADY_OPEN):
            if out.refused:
                attempts.append({"seq": seq, "outcome": "REFUSED", "reason": out.refused})
            else:
                started = True
                cur_attempt = {"seq": seq, "outcome": None, "reason": None}
                attempts.append(cur_attempt)
        state = out.state.value
        if state != prev_state:
            transitions.append({"seq": seq, "t_rel_s": f.get("t_rel_s"), "from": prev_state,
                                "to": state, "reason": out.exit_reason})
            if cur_attempt is not None and state in ("COMPLETE", "ABORTED"):
                cur_attempt["outcome"] = state
                cur_attempt["reason"] = out.exit_reason
                cur_attempt["end_seq"] = seq
            prev_state = state
        d = per_state.setdefault(state, {"frames": 0})
        d["frames"] += 1
        stat(state, "ground_fit_frac", _f(bev.ground_fit_frac))
        stat(state, "valid_frac", _f(bev.valid_frac))
        stat(state, "clear_width_m", _f(analysis.clear_width_m))
        stat(state, "center_x_m", _f(analysis.center_x_m))
        stat(state, "gate_z_m", _f(analysis.gate_z_m))
        gaps = d.setdefault("gap_status", {})
        gaps[analysis.status.value] = gaps.get(analysis.status.value, 0) + 1
        if analysis.blocked_reason:
            br = d.setdefault("blocked_reason", {})
            br[analysis.blocked_reason] = br.get(analysis.blocked_reason, 0) + 1
        if on_frame is not None:
            on_frame(f, bev, analysis, out)

    if cur_attempt is not None and cur_attempt["outcome"] is None:
        cur_attempt["outcome"] = f"UNFINISHED ({ctl.state.value})"
    final = "NOT_STARTED"
    if attempts:
        final = attempts[-1]["outcome"]
    return {
        "session_id": meta.get("session_id"),
        "label": meta.get("label"),
        "frames": len(frames),
        "mode": mode,
        "pose": {"source": pose.source, "tilt_deg": round(float(pose.tilt_deg), 2)},
        "transitions": transitions,
        "per_state": per_state,
        "attempts": attempts,
        "result": final,
        "exit_reason": attempts[-1].get("reason") if attempts else None,
    }


def _fmt(v: Any) -> str:
    return "-" if v is None else (f"{v:.2f}" if isinstance(v, float) else str(v))


def print_summary(res: dict) -> None:
    print(f"{res['session_id']}  label={res['label']}  frames={res['frames']}  mode={res['mode']}  "
          f"pose={res['pose']['source']} tilt {res['pose']['tilt_deg']} deg")
    print("transitions:")
    for t in res["transitions"]:
        extra = f"  ({t['reason']})" if t["reason"] and t["to"] == "ABORTED" else ""
        print(f"  #{t['seq']:<4} t={_fmt(t['t_rel_s']):>6}s  {t['from']} -> {t['to']}{extra}")
    if not res["transitions"]:
        print("  (none)")
    print("per state:")
    keys = ("ground_fit_frac", "clear_width_m", "center_x_m", "gate_z_m")
    for state, d in res["per_state"].items():
        parts = [f"{k} {_fmt(d.get(k + '_min'))}..{_fmt(d.get(k + '_max'))}" for k in keys]
        gaps = " ".join(f"{k}:{v}" for k, v in sorted(d.get("gap_status", {}).items()))
        print(f"  {state:<16} n={d['frames']:<4} " + "  ".join(parts) + f"  [{gaps}]")
        if d.get("blocked_reason"):
            br = " ".join(f"{k}:{v}" for k, v in sorted(d["blocked_reason"].items()))
            print(f"  {'':<16} blocked: {br}")
    for a in res["attempts"]:
        print(f"attempt @#{a['seq']}: {a['outcome']}" + (f" ({a['reason']})" if a.get("reason") else ""))
    print(f"RESULT: {res['result']}" + (f" ({res['exit_reason']})" if res.get("exit_reason") else ""))


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("pass_dir", type=Path, help="logs/gate_recordings/<session_id>")
    p.add_argument("--mode", choices=("watch", "already_open"), default="watch")
    p.add_argument("--set", dest="overrides", action="append", default=[], metavar="KEY=VAL",
                   help="GatePassConfig override, repeatable")
    p.add_argument("--pitch-deg", type=float, default=None, help="force the camera pose pitch")
    p.add_argument("--intrinsics", type=str, default=None, help="fx,fy,cx,cy (default: meta.json)")
    p.add_argument("--corridor-m", type=float, default=None,
                   help="constant corridor distance (default: the recorded one)")
    p.add_argument("--still-watch", action="store_true",
                   help="zero wheel motion and heading change before COMMITTING")
    p.add_argument("--restart", action="store_true", help="re-issue the start request after each exit")
    p.add_argument("--no-rgb", action="store_true", help="skip the RGB sky filter")
    p.add_argument("--gravity-pose", action=argparse.BooleanOptionalAction, default=None,
                   help="enable/disable stationary gravity pose (default: config.gate_pass.gravity_pose_enabled)")
    p.add_argument("--frames", action="store_true", help="print one line per frame")
    p.add_argument("--json", action="store_true", help="print the summary as JSON")
    a = p.parse_args(argv)

    if not (a.pass_dir / "meta.json").is_file():
        print(f"not a gate recording: {a.pass_dir}", file=sys.stderr)
        return 2
    cfg = apply_overrides(base_config(), a.overrides)
    intr = [float(v) for v in a.intrinsics.split(",")] if a.intrinsics else None

    def per_frame(f, bev, an, out):
        print(f"#{f['seq']:<4} {out.state.value:<16} {an.status.value:<8} gf={bev.ground_fit_frac:.2f} "
              f"w={_fmt(_f(an.clear_width_m))} cx={_fmt(_f(an.center_x_m))} z={_fmt(_f(an.gate_z_m))} "
              f"{an.blocked_reason or ''}")

    gravity_pose = a.gravity_pose
    if gravity_pose is None:
        try:
            from config import config as app_cfg
            gravity_pose = bool(getattr(getattr(app_cfg, "gate_pass", None), "gravity_pose_enabled", False))
        except Exception:
            gravity_pose = False

    res = replay(a.pass_dir, cfg, mode=a.mode, pitch_deg=a.pitch_deg, intrinsics=intr,
                 still_watch=a.still_watch, restart=a.restart, use_rgb=not a.no_rgb,
                 corridor_m=a.corridor_m, gravity_pose=gravity_pose, on_frame=per_frame if a.frames else None)
    if a.json:
        print(json.dumps(res, indent=2, default=str))
    else:
        print_summary(res)
    return 0


if __name__ == "__main__":
    sys.exit(main())
