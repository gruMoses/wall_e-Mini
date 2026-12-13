#!/usr/bin/env python3
"""Replay WALL-E JSONL drive logs through TorqueGuard (shadow only).

Prints per-log motor-current / ERPM / pitch percentiles, load-slope stats,
and shadow event counts. ``--inject-faults`` splices synthetic STALL_SNAG,
IMPACT_BUMP, and ASYMMETRIC_DRAG episodes into a real trace and checks that
all three fire while the unmodified drive still has 0 alerts.

Usage (from repo root):
    python3 tools/analyze_torque_logs.py logs/arm_YYYYMMDD_HHMMSS.log
    python3 tools/analyze_torque_logs.py --inject-faults path/to/arm_*.log
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from pi_app.control.mapping import CENTER_OUTPUT_VALUE  # noqa: E402
from pi_app.control.torque_guard import (  # noqa: E402
    ASYMMETRIC_DRAG,
    IMPACT_BUMP,
    STALL_SNAG,
    TorqueGuard,
    TorqueGuardConfig,
)

NEUTRAL = CENTER_OUTPUT_VALUE


def _num(v):
    if v is None or isinstance(v, bool):
        return None
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    if math.isnan(x) or math.isinf(x):
        return None
    return x


def _motor_byte(v) -> int:
    """Drive byte from a log field. 0 is full reverse — do not treat it as missing."""
    n = _num(v)
    if n is None:
        return NEUTRAL
    return int(n)


def _pctile(vals: list[float], p: float) -> float | None:
    if not vals:
        return None
    s = sorted(vals)
    if len(s) == 1:
        return s[0]
    k = (p / 100.0) * (len(s) - 1)
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    if lo == hi:
        return s[lo]
    return s[lo] * (hi - k) + s[hi] * (k - lo)


def _fmt(v, nd=2) -> str:
    if v is None:
        return "n/a"
    return f"{v:.{nd}f}"


def iter_ticks(path: Path) -> list[dict]:
    ticks: list[dict] = []
    with path.open() as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(obj, dict):
                continue
            if obj.get("type") in ("session_header", "slow", "event"):
                continue
            if "motor" not in obj and "vesc" not in obj:
                continue
            ticks.append(obj)
    return ticks


def replay(ticks: list[dict], cfg: TorqueGuardConfig | None = None) -> dict:
    """Run ticks through a fresh TorqueGuard. Returns stats + events."""
    tg = TorqueGuard(cfg or TorqueGuardConfig())
    motor_a: list[float] = []
    rpm: list[float] = []
    pitch: list[float] = []
    speed: list[float] = []
    load_idx: list[float] = []
    armed_n = 0
    events: list[dict] = []
    for tk in ticks:
        ts = _num(tk.get("ts"))
        if ts is None:
            continue
        safety = tk.get("safety") or {}
        armed = bool(safety.get("armed")) if isinstance(safety, dict) else False
        if armed:
            armed_n += 1
        motor = tk.get("motor") or {}
        left = _motor_byte(motor.get("L"))
        right = _motor_byte(motor.get("R"))
        vesc = tk.get("vesc") if isinstance(tk.get("vesc"), dict) else {}
        imu = tk.get("imu") if isinstance(tk.get("imu"), dict) else {}
        pitch_deg = _num(imu.get("pitch_deg")) if imu else None
        rpm_plausible = bool(vesc.get("rpm_plausible", True))
        mode = str(tk.get("mode") or "MANUAL")
        ev = tg.update(
            ts, left, right, vesc, pitch_deg, armed, mode, rpm_plausible,
            sample_ts=ts,
        )
        if ev is not None:
            events.append(ev)
        for key in ("l_motor_a", "r_motor_a"):
            v = _num(vesc.get(key))
            if v is not None:
                motor_a.append(abs(v))
        for key in ("left_rpm", "right_rpm"):
            v = _num(vesc.get(key))
            if v is not None:
                rpm.append(v)
        if pitch_deg is not None:
            pitch.append(pitch_deg)
        v = _num(vesc.get("speed_mps"))
        if v is not None:
            speed.append(abs(v))
        st = tg.get_status()["load"]
        if st.get("load_index") is not None:
            load_idx.append(float(st["load_index"]))
    status = tg.get_status()
    return {
        "ticks": len(ticks),
        "armed_ticks": armed_n,
        "events": events,
        "status": status,
        "motor_a": motor_a,
        "rpm": rpm,
        "pitch": pitch,
        "speed": speed,
        "load_idx": load_idx,
    }


def _pct_block(vals: list[float], label: str) -> str:
    if not vals:
        return f"  {label}: n=0"
    return (
        f"  {label}: n={len(vals)}  p50={_fmt(_pctile(vals, 50))}  "
        f"p95={_fmt(_pctile(vals, 95))}  p99={_fmt(_pctile(vals, 99))}  "
        f"min={_fmt(min(vals))}  max={_fmt(max(vals))}"
    )


def render_log_report(path: Path, result: dict) -> str:
    lines = [
        f"=== {path.name} ===",
        f"  ticks={result['ticks']}  armed_ticks={result['armed_ticks']}",
        _pct_block(result["motor_a"], "|motor_a| A"),
        _pct_block(result["rpm"], "erpm"),
        _pct_block(result["speed"], "|speed_mps|"),
        _pct_block(result["pitch"], "pitch_deg"),
        _pct_block(result["load_idx"], "load_index"),
        f"  shadow events: {result['status']['events_total']}  "
        f"by_type={result['status']['events_by_type']}",
    ]
    for ev in result["events"]:
        lines.append(
            f"    ts={ev.get('ts')} {ev.get('type')} wheel={ev.get('wheel')} "
            f"I={ev.get('motor_a')} rpm={ev.get('rpm')} "
            f"cmd=L{ev.get('cmd_L')}/R{ev.get('cmd_R')}"
        )
    return "\n".join(lines)


def _copy_tick(tk: dict) -> dict:
    return json.loads(json.dumps(tk))


def _find_cruise_index(ticks: list[dict]) -> int | None:
    """First armed straight-cruise tick suitable for fault injection."""
    for i, tk in enumerate(ticks):
        safety = tk.get("safety") or {}
        if not (isinstance(safety, dict) and safety.get("armed")):
            continue
        motor = tk.get("motor") or {}
        vesc = tk.get("vesc") or {}
        lft = _num(motor.get("L"))
        rgt = _num(motor.get("R"))
        if lft is None or rgt is None:
            continue
        off_l, off_r = lft - NEUTRAL, rgt - NEUTRAL
        if abs(off_l) < 20 or abs(off_r) < 20:
            continue
        if abs(off_l - off_r) > 8:
            continue
        if (off_l > 0) != (off_r > 0):
            continue
        speed = _num(vesc.get("speed_mps"))
        rpm_l = _num(vesc.get("left_rpm"))
        rpm_r = _num(vesc.get("right_rpm"))
        if speed is None or abs(speed) < 0.5:
            continue
        if rpm_l is None or rpm_r is None:
            continue
        if abs(rpm_l) < 4000 or abs(rpm_r) < 4000:
            continue
        # Skip the first second of a log so launch-breakaway grace has ended
        # (0.60 s) before we splice a stall.
        if i >= 10 and i + 30 < len(ticks):
            return i
    return None


def inject_faults(ticks: list[dict]) -> tuple[list[dict], dict]:
    """Return (mutated ticks, expected injection timestamps by type)."""
    idx = _find_cruise_index(ticks)
    if idx is None:
        raise RuntimeError("no straight-cruise window found for fault injection")
    out = [_copy_tick(t) for t in ticks]
    marks: dict[str, float] = {}

    def _ts(i: int) -> float:
        return float(out[i]["ts"])

    # STALL_SNAG: 8 ticks of high current + near-zero eRPM, command held.
    stall_i = idx + 2
    marks[STALL_SNAG] = _ts(stall_i)
    for k in range(8):
        t = out[stall_i + k]
        vesc = dict(t.get("vesc") or {})
        vesc["l_motor_a"] = 28.0
        vesc["r_motor_a"] = 27.0
        vesc["left_rpm"] = 40.0
        vesc["right_rpm"] = 35.0
        vesc["speed_mps"] = 0.01
        t["vesc"] = vesc
        motor = dict(t.get("motor") or {})
        motor["L"] = max(int(motor.get("L") or NEUTRAL), NEUTRAL + 40)
        motor["R"] = max(int(motor.get("R") or NEUTRAL), NEUTRAL + 40)
        t["motor"] = motor
        t["safety"] = {"armed": True, "emergency": False}

    # IMPACT_BUMP: one setup tick at speed, then a spike + eRPM collapse.
    impact_i = idx + 12
    setup = out[impact_i]
    sv = dict(setup.get("vesc") or {})
    sv["l_motor_a"] = 4.0
    sv["r_motor_a"] = 4.0
    sv["left_rpm"] = 12000.0
    sv["right_rpm"] = 12000.0
    sv["speed_mps"] = 0.80
    setup["vesc"] = sv
    sm = dict(setup.get("motor") or {})
    sm["L"] = NEUTRAL + 80
    sm["R"] = NEUTRAL + 80
    setup["motor"] = sm
    setup["safety"] = {"armed": True, "emergency": False}

    hit = out[impact_i + 1]
    marks[IMPACT_BUMP] = float(hit["ts"])
    hv = dict(hit.get("vesc") or {})
    hv["l_motor_a"] = 32.0
    hv["r_motor_a"] = 30.0
    hv["left_rpm"] = 2500.0
    hv["right_rpm"] = 2600.0
    hv["speed_mps"] = 0.80
    hit["vesc"] = hv
    hm = dict(hit.get("motor") or {})
    hm["L"] = NEUTRAL + 80
    hm["R"] = NEUTRAL + 80
    hit["motor"] = hm
    hit["safety"] = {"armed": True, "emergency": False}

    # ASYMMETRIC_DRAG: 8 ticks of large L/R current imbalance, straight cmd.
    asym_i = idx + 16
    marks[ASYMMETRIC_DRAG] = _ts(asym_i)
    for k in range(8):
        t = out[asym_i + k]
        vesc = dict(t.get("vesc") or {})
        vesc["l_motor_a"] = 22.0
        vesc["r_motor_a"] = 3.0
        vesc["left_rpm"] = 8000.0
        vesc["right_rpm"] = 8200.0
        vesc["speed_mps"] = 0.55
        t["vesc"] = vesc
        t["motor"] = {"L": NEUTRAL + 50, "R": NEUTRAL + 50}
        t["safety"] = {"armed": True, "emergency": False}

    return out, marks


def verify_injections(result: dict, marks: dict) -> dict:
    """Confirm all 3 types fired, with latency from the injection start."""
    by_type: dict[str, list[dict]] = {t: [] for t in marks}
    for ev in result["events"]:
        kind = ev.get("type")
        if kind in by_type:
            by_type[kind].append(ev)
    report = {"ok": True, "latency_s": {}, "missing": []}
    for kind, t0 in marks.items():
        evs = by_type.get(kind) or []
        if not evs:
            report["ok"] = False
            report["missing"].append(kind)
            continue
        lat = float(evs[0]["ts"]) - float(t0)
        report["latency_s"][kind] = round(lat, 3)
        # Stall/asym need persist (~0.40 s); impact should be the next tick.
        if kind == IMPACT_BUMP and lat > 0.30:
            report["ok"] = False
            report["slow"] = report.get("slow", []) + [kind]
        if kind in (STALL_SNAG, ASYMMETRIC_DRAG) and lat > 0.80:
            report["ok"] = False
            report["slow"] = report.get("slow", []) + [kind]
    return report


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs", nargs="+", type=Path, help="arm_*.log / run_*.log JSONL files")
    p.add_argument("--inject-faults", action="store_true",
                   help="splice synthetic snag/bump/drag into the first usable log")
    p.add_argument("-o", "--output", type=Path, default=None,
                   help="write the full report to this path as well as stdout")
    args = p.parse_args(argv)

    chunks: list[str] = []
    cfg = TorqueGuardConfig()
    chunks.append("WALL-E TorqueGuard calibration replay (shadow-only)")
    chunks.append(
        f"thresholds: snag_I>={cfg.snag_current_a}A persist>={cfg.snag_persist_s}s "
        f"grace={cfg.launch_grace_s}s | impact I>={cfg.impact_current_a}A "
        f"dI>={cfg.impact_delta_a}A decel>={cfg.impact_decel_erpm_s:.0f} eRPM/s "
        f"speed>={cfg.impact_min_speed_mps} m/s | asym dI>={cfg.asym_diff_a}A "
        f"persist>={cfg.asym_persist_s}s"
    )
    chunks.append(
        "Dec 12 2026 baseline: moving |I| p50~1.6-4 A, p95~9-12 A, p99~14-22 A; "
        "1-2 tick launch/regen 22-38 A. Defaults must yield 0 false alerts "
        "on the three armed drives."
    )
    chunks.append("")

    total_fp = 0
    for path in args.logs:
        if not path.is_file():
            chunks.append(f"MISSING {path}")
            continue
        result = replay(iter_ticks(path), cfg)
        chunks.append(render_log_report(path, result))
        chunks.append("")
        total_fp += int(result["status"]["events_total"])

    chunks.append(f"Unmodified replay shadow alerts (all logs): {total_fp}")
    inject_ok = None
    if args.inject_faults:
        chunks.append("")
        chunks.append("--- --inject-faults ---")
        injected = False
        for path in args.logs:
            if not path.is_file():
                continue
            ticks = iter_ticks(path)
            try:
                mutated, marks = inject_faults(ticks)
            except RuntimeError as exc:
                chunks.append(f"  {path.name}: skip ({exc})")
                continue
            result = replay(mutated, cfg)
            ver = verify_injections(result, marks)
            injected = True
            chunks.append(f"  {path.name}: detected {result['status']['events_by_type']}")
            chunks.append(f"    latency_s={ver['latency_s']} missing={ver['missing']} ok={ver['ok']}")
            inject_ok = bool(ver["ok"]) if inject_ok is None else (inject_ok and ver["ok"])
            # One successful injection pass is enough for the self-check.
            break
        if not injected:
            chunks.append("  no log had a cruise window; inject-faults did not run")
            inject_ok = False

    text = "\n".join(chunks).rstrip() + "\n"
    sys.stdout.write(text)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    if args.inject_faults and inject_ok is False:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
