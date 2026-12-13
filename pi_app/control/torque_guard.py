"""Shadow-only VESC snag / bump / asymmetric-drag detector.

STRICT SHADOW MODE. This module NEVER cuts motors, never writes
``left_byte`` / ``right_byte``, never disarms, never raises e-stop, and
never touches a safety latch. ``log_only`` is forced True at runtime.
Enabling an active motor-cut later requires all three of:

  1. field shadow validation on real armed drives (zero false positives)
  2. an independent safety review by a second model
  3. Kevin's explicit approval

Do not wire a motor-cut path in ``Controller`` until those land.

Calibrated against the 2026-12-12 armed MANUAL drives
(``arm_20261212_153243.log``, ``arm_20261212_153905.log``,
``arm_20261212_154435.log``):

  moving |motor_a|  p50 ~1.6–4.0 A, p95 ~9–12 A, p99 ~14–22 A
  brief 1–2 tick launch / regen pulses 22–38 A for ~0.1–0.2 s
  |I_L|−|I_R| while straight: p95 ~8–12 A, never held ≥ 0.3 s
  |eRPM|/s "decel" at 10 Hz log sampling: p95 ~9–21 k, p99 ~20–30 k

Defaults sit above those transients and require persistence, so a replay
of those three logs yields 0 shadow alerts.

Hot path is stdlib-only, O(1) per tick, resilient to ``None`` / stale
VESC (accumulators reset). Missing IMU pitch skips grade normalisation
and does not reset the detectors.
"""
from __future__ import annotations

import logging
import math
import sys
from collections import deque
from pathlib import Path
from typing import Any, Optional

sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import TorqueGuardConfig, VescConfig
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.control.rpm_plausibility import byte_offset_to_erpm, erpm_to_wheel_mps

logger = logging.getLogger(__name__)

STALL_SNAG = "STALL_SNAG"
IMPACT_BUMP = "IMPACT_BUMP"
ASYMMETRIC_DRAG = "ASYMMETRIC_DRAG"
_EVENT_TYPES = (STALL_SNAG, IMPACT_BUMP, ASYMMETRIC_DRAG)

# Forced. There is no motor-cut method on this class.
SHADOW_ONLY = True

# Re-export: the single TorqueGuardConfig lives in config.py. Wheel-speed
# constants (max_erpm, poles, gearing, radius, ground scale) come from
# VescConfig — never duplicate them here.
__all__ = (
    "ASYMMETRIC_DRAG",
    "IMPACT_BUMP",
    "SHADOW_ONLY",
    "STALL_SNAG",
    "TorqueGuard",
    "TorqueGuardConfig",
)


def _f(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        x = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(x):
        return None
    return x


def _telem_get(telem: Any, *names: str) -> Any:
    """Read a field from a VescTelemetry-like object or a dict (log replay)."""
    if telem is None:
        return None
    for name in names:
        if isinstance(telem, dict):
            if name in telem:
                return telem[name]
        else:
            if hasattr(telem, name):
                return getattr(telem, name)
    return None


def _round(value: Optional[float], nd: int = 2) -> Optional[float]:
    if value is None:
        return None
    return round(float(value), nd)


class TorqueGuard:
    """Stateful shadow detector. Call :meth:`update` once per control tick.

    Returns the event dict when a new (post-cooldown) shadow alert fires,
    else ``None``. Motor commands are never an output of this class.
    """

    def __init__(self, cfg: TorqueGuardConfig | None = None, *,
                 vesc: Any = None, neutral: int = CENTER_OUTPUT_VALUE) -> None:
        self._cfg = cfg or TorqueGuardConfig()
        self._neutral = int(neutral)
        # Kinematics: VescConfig is the single source of truth. Never copy
        # max_erpm / poles / gearing / radius / ground scale onto TorqueGuardConfig.
        vesc = vesc if vesc is not None else VescConfig()
        self._max_erpm = int(getattr(vesc, "max_erpm", 20000))
        self._motor_poles = int(getattr(vesc, "motor_poles", 14))
        self._drive_gear_ratio = float(getattr(vesc, "drive_gear_ratio", 34.2857142857))
        self._wheel_radius_m = float(getattr(vesc, "wheel_radius_m", 0.18415))
        self._wheel_ground_scale = float(getattr(vesc, "wheel_ground_scale", 0.815))
        # HARD RULE: shadow only, regardless of the config bit.
        self._log_only = True
        if cfg is not None and bool(getattr(cfg, "log_only", True)) is False:
            logger.warning(
                "TorqueGuard: log_only=False ignored — shadow-only until field "
                "validation, an independent safety review, and Kevin's approval"
            )
        self._recent: deque[dict] = deque(maxlen=max(1, int(self._cfg.max_events)))
        self._counts: dict[str, int] = {t: 0 for t in _EVENT_TYPES}
        self._events_total: int = 0
        self._last_event: Optional[dict] = None
        self._last_fire_at: dict[str, float] = {}
        self._armed: bool = False
        self.reset()

    # ── Introspection ─────────────────────────────────────────────────────
    @property
    def enabled(self) -> bool:
        return bool(self._cfg.enabled)

    @property
    def log_only(self) -> bool:
        return True

    def reset(self, *, clear_events: bool = False) -> None:
        """Clear detection accumulators. Event history stays unless asked."""
        self._last_now: Optional[float] = None
        self._last_sample_ts: Optional[float] = None
        self._launch_start: dict[str, Optional[float]] = {"left": None, "right": None}
        self._cmd_sign: dict[str, int] = {"left": 0, "right": 0}
        self._stall_start: dict[str, Optional[float]] = {"left": None, "right": None}
        self._asym_start: Optional[float] = None
        self._prev_cmd: dict[str, Optional[int]] = {"left": None, "right": None}
        self._prev_i: dict[str, Optional[float]] = {"left": None, "right": None}
        self._prev_rpm: dict[str, Optional[float]] = {"left": None, "right": None}
        self._mean_a: Optional[float] = None
        self._mean_left_a: Optional[float] = None
        self._mean_right_a: Optional[float] = None
        self._peak_a: float = 0.0
        self._load_index: Optional[float] = None
        self._pitch_deg: Optional[float] = None
        self._grade_pct: Optional[float] = None
        if clear_events:
            self._recent.clear()
            self._counts = {t: 0 for t in _EVENT_TYPES}
            self._events_total = 0
            self._last_event = None
            self._last_fire_at = {}

    def get_status(self) -> dict:
        """JSON-serializable dashboard snapshot."""
        return {
            "enabled": bool(self._cfg.enabled),
            "available": True,
            "log_only": True,
            "active_cut_enabled": False,
            "shadow_only": True,
            "armed": bool(self._armed),
            "events_total": int(self._events_total),
            "events_by_type": dict(self._counts),
            "last_event": self._last_event,
            "recent_events": list(self._recent),
            "load": {
                "mean_motor_a": _round(self._mean_a),
                "peak_motor_a": _round(self._peak_a) if self._peak_a else 0.0,
                "left_mean_a": _round(self._mean_left_a),
                "right_mean_a": _round(self._mean_right_a),
                "load_index": _round(self._load_index),
                "pitch_deg": _round(self._pitch_deg, 2),
                "grade_pct": _round(self._grade_pct, 2),
            },
        }

    def get_tick_telem(self) -> dict:
        """Compact dict for JSONL ticks (future drive reports)."""
        last = self._last_event
        return {
            "log_only": True,
            "last": None if last is None else last.get("type"),
            "last_wheel": None if last is None else last.get("wheel"),
            "counts": dict(self._counts),
            "n_events": int(self._events_total),
            "mean_a": _round(self._mean_a),
            "peak_a": _round(self._peak_a) if self._peak_a else 0.0,
            "load_index": _round(self._load_index),
            "pitch_deg": _round(self._pitch_deg, 2),
        }

    # ── Core ──────────────────────────────────────────────────────────────
    def update(
        self,
        now: float,
        left_byte: int,
        right_byte: int,
        vesc_telem: Any,
        pitch_deg: Optional[float],
        armed: bool,
        mode: str,
        rpm_plausible: bool,
        sample_ts: Optional[float] = None,
    ) -> Optional[dict]:
        """Advance the detector. Returns a new shadow event or ``None``.

        Does not mutate ``left_byte`` / ``right_byte`` / ``armed``. The
        ``mode``, ``rpm_plausible`` and ``is_pivot`` fields are recorded on
        events only; they never feed a cut path.

        ``sample_ts`` is the monotonic time of the VESC snapshot in
        ``vesc_telem``. IMPACT_BUMP uses ``Δrpm / (sample_ts − prev)`` so a
        30 Hz control loop holding a 50 ms poll does not overstate
        deceleration. Omit it (or pass None) to default to ``now`` — every
        tick is then a fresh sample (offline log replay).
        """
        if not self._cfg.enabled:
            self._armed = bool(armed)
            return None

        try:
            now = float(now)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(now):
            return None

        if sample_ts is None:
            sample_ts = now
        else:
            try:
                sample_ts = float(sample_ts)
            except (TypeError, ValueError):
                sample_ts = now
            if not math.isfinite(sample_ts):
                sample_ts = now

        armed = bool(armed)
        was_armed = self._armed
        self._armed = armed
        if not armed:
            self.reset()
            return None
        if not was_armed:
            # Rising arm edge: start clean (keep prior session's event log).
            self.reset()
            self._armed = True

        parsed = self._parse_telem(vesc_telem)
        if parsed is None:
            self._reset_detection_state()
            return None

        i_l, i_r, rpm_l, rpm_r, speed_mps = parsed
        pitch = _f(pitch_deg)
        self._pitch_deg = pitch
        self._grade_pct = None if pitch is None else 100.0 * math.tan(math.radians(pitch))

        dt: Optional[float] = None
        if self._last_now is not None:
            dt = now - self._last_now
        if dt is not None and (dt <= 0.0 or dt > float(self._cfg.max_dt_s)):
            self._reset_detection_state()
            dt = None
        self._last_now = now

        left_byte = int(left_byte)
        right_byte = int(right_byte)
        off_l = left_byte - self._neutral
        off_r = right_byte - self._neutral

        self._update_load(dt, i_l, i_r, pitch)

        # Fresh VESC sample? Held/repeated sample_ts skips IMPACT_BUMP so
        # Δrpm is never divided by the 30 Hz tick_dt. Stall/drag still
        # accumulate on wall-clock ``now``.
        sample_dt: Optional[float] = None
        fresh_sample = False
        prev_sample = self._last_sample_ts
        if prev_sample is None:
            fresh_sample = True
        elif sample_ts > prev_sample:
            fresh_sample = True
            sample_dt = sample_ts - prev_sample
        elif sample_ts < prev_sample:
            # Time went backwards: drop the pairing, treat as a first sample.
            self._prev_cmd = {"left": None, "right": None}
            self._prev_i = {"left": None, "right": None}
            self._prev_rpm = {"left": None, "right": None}
            fresh_sample = True

        fired: list[dict] = []
        stall = self._detect_stall(now, off_l, off_r, i_l, i_r, rpm_l, rpm_r)
        if stall is not None:
            fired.append(stall)
        if fresh_sample:
            impact = self._detect_impact(
                now, sample_dt, off_l, off_r, i_l, i_r, rpm_l, rpm_r, speed_mps,
            )
            if impact is not None:
                fired.append(impact)
        asym = self._detect_asym(now, off_l, off_r, i_l, i_r)
        if asym is not None:
            fired.append(asym)

        if fresh_sample:
            self._last_sample_ts = sample_ts
            self._prev_cmd["left"] = off_l
            self._prev_cmd["right"] = off_r
            self._prev_i["left"] = i_l
            self._prev_i["right"] = i_r
            self._prev_rpm["left"] = rpm_l
            self._prev_rpm["right"] = rpm_r

        published: Optional[dict] = None
        mode_s = str(mode or "")
        pivot = (off_l > 0 and off_r < 0) or (off_l < 0 and off_r > 0)
        plausible = bool(rpm_plausible)
        for ev in fired:
            ev["mode"] = mode_s
            ev["ts"] = round(now, 3)
            ev["cmd_L"] = left_byte
            ev["cmd_R"] = right_byte
            ev["pitch_deg"] = _round(pitch, 2)
            ev["is_pivot"] = pivot
            ev["rpm_plausible"] = plausible
            if self._emit(now, ev):
                published = ev
        return published

    # ── Internals ─────────────────────────────────────────────────────────
    def _reset_detection_state(self) -> None:
        self._last_now = None
        self._last_sample_ts = None
        self._launch_start = {"left": None, "right": None}
        self._cmd_sign = {"left": 0, "right": 0}
        self._stall_start = {"left": None, "right": None}
        self._asym_start = None
        self._prev_cmd = {"left": None, "right": None}
        self._prev_i = {"left": None, "right": None}
        self._prev_rpm = {"left": None, "right": None}

    def _parse_telem(self, telem: Any) -> Optional[tuple]:
        if telem is None:
            return None
        i_l = _f(_telem_get(telem, "left_current_a", "l_motor_a"))
        i_r = _f(_telem_get(telem, "right_current_a", "r_motor_a"))
        rpm_l = _f(_telem_get(telem, "left_rpm"))
        rpm_r = _f(_telem_get(telem, "right_rpm"))
        speed = _f(_telem_get(telem, "speed_mps", "actual_speed_mps"))
        if i_l is None and i_r is None and rpm_l is None and rpm_r is None:
            return None
        if speed is None:
            rpms = [r for r in (rpm_l, rpm_r) if r is not None]
            if rpms:
                speed = erpm_to_wheel_mps(
                    sum(rpms) / len(rpms),
                    motor_poles=int(self._motor_poles),
                    drive_gear_ratio=float(self._drive_gear_ratio),
                    wheel_radius_m=float(self._wheel_radius_m),
                    ground_speed_scale=float(self._wheel_ground_scale),
                )
        return i_l, i_r, rpm_l, rpm_r, speed

    def _update_load(
        self,
        dt: Optional[float],
        i_l: Optional[float],
        i_r: Optional[float],
        pitch_deg: Optional[float],
    ) -> None:
        abs_l = abs(i_l) if i_l is not None else None
        abs_r = abs(i_r) if i_r is not None else None
        samples = [a for a in (abs_l, abs_r) if a is not None]
        if not samples:
            return
        inst = sum(samples) / len(samples)
        tau = max(float(self._cfg.load_ema_tau_s), 1e-3)
        if dt is None or self._mean_a is None:
            alpha = 1.0
        else:
            alpha = 1.0 - math.exp(-dt / tau)
            alpha = min(1.0, max(0.0, alpha))
        if self._mean_a is None:
            self._mean_a = inst
        else:
            self._mean_a += alpha * (inst - self._mean_a)
        if abs_l is not None:
            self._mean_left_a = abs_l if self._mean_left_a is None else (
                self._mean_left_a + alpha * (abs_l - self._mean_left_a)
            )
        if abs_r is not None:
            self._mean_right_a = abs_r if self._mean_right_a is None else (
                self._mean_right_a + alpha * (abs_r - self._mean_right_a)
            )
        peak_tau = max(float(self._cfg.peak_decay_tau_s), 1e-3)
        if dt is None:
            self._peak_a = max(self._peak_a, inst)
        else:
            self._peak_a = max(inst, self._peak_a * math.exp(-dt / peak_tau))
        grade_scale = 1.0
        if pitch_deg is not None:
            # Climbing (positive pitch on this robot) costs more current.
            climb = max(0.0, math.sin(math.radians(pitch_deg)))
            grade_scale = max(0.8, 1.0 + float(self._cfg.grade_gain) * climb)
        self._load_index = self._mean_a / grade_scale

    def _commanded(self, offset: int) -> bool:
        return abs(int(offset)) >= int(self._cfg.min_cmd_bytes)

    def _in_launch_grace(self, side: str, now: float, offset: int) -> bool:
        if not self._commanded(offset):
            self._launch_start[side] = None
            self._cmd_sign[side] = 0
            return False
        sign = 1 if offset > 0 else -1
        start = self._launch_start[side]
        if start is None or sign != self._cmd_sign[side]:
            self._launch_start[side] = now
            self._cmd_sign[side] = sign
            start = now
        return (now - start) < float(self._cfg.launch_grace_s)

    def _expected_erpm(self, offset: int) -> float:
        return byte_offset_to_erpm(float(offset), max_erpm=int(self._max_erpm))

    def _detect_stall(
        self,
        now: float,
        off_l: int,
        off_r: int,
        i_l: Optional[float],
        i_r: Optional[float],
        rpm_l: Optional[float],
        rpm_r: Optional[float],
    ) -> Optional[dict]:
        cfg = self._cfg
        tripped: list[str] = []
        detail: dict[str, dict] = {}
        for side, off, i, rpm in (
            ("left", off_l, i_l, rpm_l),
            ("right", off_r, i_r, rpm_r),
        ):
            in_grace = self._in_launch_grace(side, now, off)
            bad = False
            if (
                self._commanded(off)
                and not in_grace
                and i is not None
                and rpm is not None
            ):
                expected = self._expected_erpm(off)
                if (
                    abs(i) >= float(cfg.snag_current_a)
                    and abs(expected) >= 150.0
                    and abs(rpm) < float(cfg.snag_erpm_lag_frac) * abs(expected)
                ):
                    bad = True
                    detail[side] = {
                        "motor_a": _round(i, 2),
                        "rpm": _round(rpm, 1),
                        "expected_erpm": _round(expected, 1),
                    }
            if bad:
                if self._stall_start[side] is None:
                    self._stall_start[side] = now
                elif (now - self._stall_start[side]) >= float(cfg.snag_persist_s):
                    tripped.append(side)
            else:
                self._stall_start[side] = None
        if not tripped:
            return None
        wheel = "both" if len(tripped) == 2 else tripped[0]
        i_use = i_l if "left" in tripped else i_r
        rpm_use = rpm_l if "left" in tripped else rpm_r
        return {
            "type": STALL_SNAG,
            "wheel": wheel,
            "motor_a": _round(i_use, 2),
            "rpm": _round(rpm_use, 1),
            "detail": detail,
        }

    def _detect_impact(
        self,
        now: float,
        sample_dt: Optional[float],
        off_l: int,
        off_r: int,
        i_l: Optional[float],
        i_r: Optional[float],
        rpm_l: Optional[float],
        rpm_r: Optional[float],
        speed_mps: Optional[float],
    ) -> Optional[dict]:
        cfg = self._cfg
        if sample_dt is None or sample_dt <= 0.0 or sample_dt > float(cfg.impact_window_s):
            return None
        if speed_mps is None or abs(speed_mps) < float(cfg.impact_min_speed_mps):
            return None
        tripped: list[str] = []
        detail: dict[str, dict] = {}
        for side, off, i, rpm in (
            ("left", off_l, i_l, rpm_l),
            ("right", off_r, i_r, rpm_r),
        ):
            prev_off = self._prev_cmd[side]
            prev_i = self._prev_i[side]
            prev_rpm = self._prev_rpm[side]
            if (
                prev_off is None or prev_i is None or prev_rpm is None
                or i is None or rpm is None
            ):
                continue
            # Actively commanding in the same direction, not a stick release.
            if not self._commanded(off) or not self._commanded(prev_off):
                continue
            if (off > 0) != (prev_off > 0):
                continue
            if abs(off) + int(cfg.impact_cmd_release_tol) < abs(prev_off):
                continue
            d_i = abs(i) - abs(prev_i)
            decel = (abs(prev_rpm) - abs(rpm)) / sample_dt
            if (
                abs(i) >= float(cfg.impact_current_a)
                and d_i >= float(cfg.impact_delta_a)
                and decel >= float(cfg.impact_decel_erpm_s)
            ):
                tripped.append(side)
                detail[side] = {
                    "motor_a": _round(i, 2),
                    "delta_a": _round(d_i, 2),
                    "decel_erpm_s": _round(decel, 0),
                    "rpm": _round(rpm, 1),
                    "rpm_prev": _round(prev_rpm, 1),
                }
        if not tripped:
            return None
        wheel = "both" if len(tripped) == 2 else tripped[0]
        i_use = i_l if "left" in tripped else i_r
        return {
            "type": IMPACT_BUMP,
            "wheel": wheel,
            "motor_a": _round(i_use, 2),
            "speed_mps": _round(speed_mps, 3),
            "detail": detail,
        }

    def _detect_asym(
        self,
        now: float,
        off_l: int,
        off_r: int,
        i_l: Optional[float],
        i_r: Optional[float],
    ) -> Optional[dict]:
        cfg = self._cfg
        straight = (
            self._commanded(off_l)
            and self._commanded(off_r)
            and abs(off_l - off_r) <= int(cfg.straight_cmd_tol)
            and (off_l > 0) == (off_r > 0)
        )
        imb = None
        if straight and i_l is not None and i_r is not None:
            imb = abs(abs(i_l) - abs(i_r))
        if imb is not None and imb >= float(cfg.asym_diff_a):
            if self._asym_start is None:
                self._asym_start = now
            elif (now - self._asym_start) >= float(cfg.asym_persist_s):
                return {
                    "type": ASYMMETRIC_DRAG,
                    "wheel": "both",
                    "motor_a": _round(max(abs(i_l), abs(i_r)), 2),
                    "left_a": _round(i_l, 2),
                    "right_a": _round(i_r, 2),
                    "diff_a": _round(imb, 2),
                    "detail": {"diff_a": _round(imb, 2)},
                }
        else:
            self._asym_start = None
        return None

    def _emit(self, now: float, event: dict) -> bool:
        kind = str(event.get("type") or "")
        last = self._last_fire_at.get(kind)
        if last is not None and (now - last) < float(self._cfg.event_cooldown_s):
            return False
        self._last_fire_at[kind] = now
        if kind in self._counts:
            self._counts[kind] += 1
        self._events_total += 1
        self._last_event = event
        self._recent.append(event)
        return True
