"""Post-drive engineering report from one ``logs/arm_*.log`` or ``run_*.log``.

The logs are JSON lines written by ``pi_app/app/main.py``:

- one ``{"type": "session_header", ...}`` line (git_sha, git_dirty, config);
- control ticks (no ``type`` key, about 10 Hz): ``mode``, ``safety``,
  ``events`` (SafetyEvent names such as ``ARMED``, ``RC_STALE``,
  ``EMERGENCY_TRIGGERED``), ``gps``, ``heading_align``, ``vesc``, ``bms``,
  ``obstacle``, ``detections``, ``animals``, ``vision_stale``,
  ``vesc_pack_low_latched`` and, while a gate pass is on, ``gate_pass``;
- ``{"type": "slow", ...}`` lines: ``oak_camera_health``, ``gps_health``,
  ``imu_pipeline``;
- ``{"type": "event", "event": ...}`` lines: ``gate_pass``, ``rc_no_signal``,
  ``rc_signal_restored``, ``arm_midband_disarm``, ``pack_guard_mode_exit``.

The analyzer streams the file line by line and keeps only counters, extrema
and bounded reservoirs (quantiles are exact up to ``_RESERVOIR_N`` samples,
then sampled), so memory stays flat for a 478 MB run log. A malformed or
truncated line (the last line of a log cut by a power loss) counts in
``parse_errors`` and is skipped. Missing blocks in older logs give ``None``
or zero, never an exception.

Read-only: it never writes anything and never touches the robot.
"""

from __future__ import annotations

import json
import math
import os
import random
import re
from collections import Counter
from pathlib import Path
from typing import Any, Iterable, Optional

LOG_NAME_RE = re.compile(r"^(run|arm)_\d{8}_\d{6}\.log$")

# Thresholds behind the findings.
DIFF_SPIKE_S = 5.0              # LoRa corrections older than this = a spike
VERIFY_ERROR_ALERT_DEG = 15.0   # COG verifier disagreement that means a bad lock
FIXED_WARN_PCT = 80.0           # RTK Fixed share while armed
CELL_DELTA_WARN_MV = 50
VISION_STALE_WARN_PCT = 2.0
PERSON_STOP_RADIUS_M = 0.8      # Config.safety_stop_radius_m
STATIONARY_VESC_MPS = 0.05
STATIONARY_SOG_MPS = 0.1
MAX_PLAUSIBLE_MPS = 5.0         # a wheel speed above this is a bad frame
MAX_TICK_DT_S = 1.0             # armed ticks come at 10 Hz; a longer gap is a logging gap
HEARTBEAT_DT_S = 6.0            # disarmed ticks are a 5 s heartbeat (should_log_tick)
MIN_STATIONARY_SEGMENT = 5      # GPS epochs in a stationary segment before it counts
MAX_STATIONARY_SEGMENT = 3600   # bounded segment buffer (one hour at 1 Hz)
MAX_LINE_BYTES = 512 * 1024     # a longer line is corrupt: skipped, never parsed
MAX_KEYS = 64                   # distinct keys kept per free-form counter
OVERFLOW_KEY = "_other"

_RESERVOIR_N = 4096
_FIX_NAMES = {4: "fixed", 5: "float", 2: "dgps", 1: "single", 0: "nofix"}
_EARTH_R_M = 6371008.8


# ---------------------------------------------------------------------------
# Small streaming helpers
# ---------------------------------------------------------------------------

def _num(v: Any) -> Optional[float]:
    """A finite float, else None (bools are not numbers here)."""
    if v is None or isinstance(v, bool):
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _r(v: Optional[float], nd: int = 2) -> Optional[float]:
    return None if v is None else round(v, nd)


class _Stat:
    """Count, min, max, mean and reservoir quantiles in bounded memory."""

    __slots__ = ("n", "lo", "hi", "total", "last", "_res", "_rng")

    def __init__(self, seed: int = 0) -> None:
        self.n = 0
        self.lo: Optional[float] = None
        self.hi: Optional[float] = None
        self.total = 0.0
        self.last: Optional[float] = None
        self._res: list[float] = []
        self._rng = random.Random(seed)

    def add(self, v: Any) -> None:
        f = _num(v)
        if f is None:
            return
        self.n += 1
        self.total += f
        self.last = f
        self.lo = f if self.lo is None or f < self.lo else self.lo
        self.hi = f if self.hi is None or f > self.hi else self.hi
        if len(self._res) < _RESERVOIR_N:
            self._res.append(f)
        else:
            j = self._rng.randrange(self.n)
            if j < _RESERVOIR_N:
                self._res[j] = f

    @property
    def mean(self) -> Optional[float]:
        return self.total / self.n if self.n else None

    def q(self, p: float) -> Optional[float]:
        return quantile(self._res, p)


def quantile(values: Iterable[float], p: float) -> Optional[float]:
    """Linear-interpolated quantile, p in [0, 1]; None when empty."""
    s = sorted(values)
    if not s:
        return None
    if len(s) == 1:
        return s[0]
    k = (len(s) - 1) * p
    lo = int(math.floor(k))
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def _bump(c: Counter, key: Any, n: int = 1) -> None:
    """Counter increment with at most ``MAX_KEYS`` distinct keys; the rest
    land in ``OVERFLOW_KEY`` so a corrupt log cannot grow memory."""
    k = str(key)
    if k in c or len(c) < MAX_KEYS:
        c[k] += n
    else:
        c[OVERFLOW_KEY] += n


def _iter_lines(fh) -> Iterable[Optional[bytes]]:
    """Lines of a binary file; ``None`` for a line over ``MAX_LINE_BYTES``,
    which is drained in chunks and never held whole in memory."""
    while True:
        line = fh.readline(MAX_LINE_BYTES + 1)
        if not line:
            return
        if len(line) > MAX_LINE_BYTES:
            while line and not line.endswith(b"\n"):
                line = fh.readline(MAX_LINE_BYTES)
            yield None
            continue
        yield line


class _Counter:
    """Increase of a cumulative counter seen in many samples (restart-aware)."""

    __slots__ = ("first", "prev", "gain")

    def __init__(self) -> None:
        self.first: Optional[float] = None
        self.prev: Optional[float] = None
        self.gain = 0.0

    def add(self, v: Any) -> None:
        f = _num(v)
        if f is None:
            return
        if self.prev is None:
            self.first = f
        elif f >= self.prev:
            self.gain += f - self.prev
        else:               # reset (service restart): the new value is all new
            self.gain += f
        self.prev = f

    @property
    def value(self) -> int:
        return int(round(self.gain))


class _TorqueGuardTally:
    """Project 2 ``torque_guard`` tick block. ``n_events`` and ``counts``
    are cumulative (reset to 0 on a service restart), so the log's events
    are the restart-aware increase, never the sum over ticks."""

    def __init__(self) -> None:
        self.n_events = _Counter()
        self.counts: dict[str, _Counter] = {}
        self.peak_a = _Stat(21)
        self.load_index = _Stat(22)
        self.log_only: Optional[bool] = None
        self.ticks = 0

    def add(self, tg: dict) -> None:
        self.ticks += 1
        self.n_events.add(tg.get("n_events"))
        counts = tg.get("counts")
        if isinstance(counts, dict):
            for k, v in counts.items():
                k = str(k)
                if k not in self.counts:
                    if len(self.counts) >= MAX_KEYS:
                        continue
                    self.counts[k] = _Counter()
                    if self.ticks > 1:   # a key that appears mid-log counted up from 0
                        self.counts[k].add(0)
                self.counts[k].add(v)
        self.peak_a.add(tg.get("peak_a"))
        self.load_index.add(tg.get("load_index"))
        if isinstance(tg.get("log_only"), bool):
            self.log_only = tg["log_only"]

    def types(self) -> dict[str, int]:
        return {k: c.value for k, c in self.counts.items() if c.value}


def _enu(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Local east / north metres around (lat0, lon0); fine at yard scale."""
    e = math.radians(lon - lon0) * _EARTH_R_M * math.cos(math.radians(lat0))
    n = math.radians(lat - lat0) * _EARTH_R_M
    return e, n


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * _EARTH_R_M * math.asin(min(1.0, math.sqrt(a)))


def stationary_errors_cm(segment: list[tuple[float, float]]) -> list[float]:
    """Horizontal distance (cm) of each (lat, lon) from the segment's median
    point. The median, not the mean, so one jump does not move the centre."""
    if not segment:
        return []
    lat0 = quantile([p[0] for p in segment], 0.5)
    lon0 = quantile([p[1] for p in segment], 0.5)
    out = []
    for lat, lon in segment:
        e, n = _enu(lat, lon, lat0, lon0)
        out.append(math.hypot(e, n) * 100.0)
    return out


# ---------------------------------------------------------------------------
# Analyzer
# ---------------------------------------------------------------------------

def _auto_stride(size_bytes: int) -> int:
    """Tick stride for a fast pass over a huge log: every tick up to 64 MB,
    then one tick in N so a 478 MB log parses about 64 MB of ticks. Lines
    with events, slow records and event records are always parsed."""
    return max(1, int(size_bytes // (64 * 1024 * 1024)))


def analyze_drive_log(
    log_path: "str | Path",
    *,
    gsv_path: "str | Path | None" = None,
    stride: Optional[int] = 1,
) -> dict:
    """Stream one drive log and return a JSON-serializable report.

    ``stride``: parse one plain tick in N (``None`` = automatic by file
    size). Ticks that carry events, and every non-tick record, are always
    parsed; durations come from the timestamps, so they stay right; tick
    counts are of parsed ticks (``meta.stride`` says which).
    ``gsv_path``: an optional ``logs/gsv_*.jsonl`` for a per-band summary
    when the ticks carry no ``gps.gsv`` block.
    """
    path = Path(log_path)
    size = path.stat().st_size
    if stride is None:
        stride = _auto_stride(size)
    stride = max(1, int(stride))

    name = path.name
    m = LOG_NAME_RE.match(name)
    log_type = m.group(1) if m else ("arm" if name.startswith("arm_") else "run" if name.startswith("run_") else "unknown")

    header: dict = {}
    parse_errors = 0
    total_ticks = 0
    slow_records = 0
    event_records = 0
    tick_index = 0
    first_ts = last_ts = None
    first_iso = last_iso = None
    prev_ts: Optional[float] = None

    modes: Counter = Counter()
    armed_s = 0.0
    armed_ticks = 0
    vesc_dist_m = 0.0
    gps_dist_m = 0.0
    events_seen: Counter = Counter()

    # RTK / GPS
    fix_counts: Counter = Counter()
    fix_counts_armed: Counter = Counter()
    sats = _Stat(1)
    hdop = _Stat(2)
    diff_age = _Stat(3)
    diff_spike_count = 0
    diff_spike_s = 0.0
    in_spike = False
    last_gps_key = None
    last_fixed_pos: Optional[tuple[float, float]] = None
    seg: list[tuple[float, float]] = []
    seg_count = 0
    stat_err = _Stat(4)
    gsv_bands: dict[str, dict] = {}
    gsv_ticks = 0

    # Heading alignment
    ha_ever_locked = False
    ha_sources: Counter = Counter()
    ha_offset = _Stat(5)
    ha_relock = _Stat(6)
    ha_verify = _Stat(7)
    ha_verify_abs_max = 0.0
    ha_lock_changes: list[dict] = []
    prev_lock_key = None

    # Safety / perception
    emergency_ticks = 0
    rc_stale_ticks = 0
    rc_no_signal_events = 0
    person_stop_ticks = 0
    hold_events = 0
    hold_prev = False
    obstacle_stop_ticks = 0
    min_obstacle = _Stat(8)
    vision_stale_ticks = 0
    oak_reconnects = _Counter()
    imu_stall_restarts = _Counter()
    depth_stall_restarts = _Counter()
    oak_temp = _Stat(9)

    # Power / drivetrain
    l_bus_v = _Stat(10)
    r_bus_v = _Stat(11)
    l_fet = _Stat(12)
    r_fet = _Stat(13)
    l_motor = _Stat(14)
    r_motor = _Stat(15)
    max_abs_erpm = 0.0
    rpm_trips = _Counter()
    rpm_implausible_ticks = 0
    pack_low_ticks = 0
    bms_v = _Stat(16)
    bms_soc = _Stat(17)
    bms_delta = _Stat(18)
    bms_temp = _Stat(19)
    torque_events: Counter = Counter()     # torque_guard* event records
    torque_tick_events: Counter = Counter()  # explicit per-tick event lists
    tg_tally = _TorqueGuardTally()         # cumulative counters on the ticks

    # Gate pass
    gp_states: Counter = Counter()
    gp_width = _Stat(20)
    gp_exit: Counter = Counter()
    gp_watches = gp_attempts = gp_completions = gp_aborts = 0
    gp_prev_state = "IDLE"
    gp_seen = False
    gp_from_events = False

    def _dt(ts: Optional[float], cap: float = MAX_TICK_DT_S) -> float:
        if ts is None or prev_ts is None:
            return 0.0
        d = ts - prev_ts
        return d if 0.0 < d <= cap else 0.0

    def _close_segment() -> None:
        nonlocal seg, seg_count
        if len(seg) >= MIN_STATIONARY_SEGMENT:
            seg_count += 1
            for e in stationary_errors_cm(seg):
                stat_err.add(e)
        seg = []

    def _gate_transition(to_state: str, from_state: str, exit_reason: Any) -> None:
        nonlocal gp_watches, gp_attempts, gp_completions, gp_aborts
        if from_state == "IDLE" and to_state != "IDLE":
            gp_watches += 1
        # An attempt = the pass took the motors: the first SURVEY (a
        # re-survey after AIM comes from AIM, not from a watch state).
        if to_state == "SURVEY" and from_state in ("WATCHING_OPEN", "CONFIRM_OPEN"):
            gp_attempts += 1
        if to_state == "COMPLETE":
            gp_completions += 1
        if to_state == "ABORTED":
            gp_aborts += 1
            if exit_reason:
                _bump(gp_exit, exit_reason)
        elif to_state == "COMPLETE" and exit_reason:
            _bump(gp_exit, exit_reason)

    with open(path, "rb") as fh:
        for raw in _iter_lines(fh):
            if raw is None:
                parse_errors += 1
                continue
            if not raw.strip():
                continue
            is_plain_tick = not raw.startswith(b'{"type"') and b'"events": []' in raw
            if is_plain_tick and stride > 1:
                tick_index += 1
                if tick_index % stride:
                    continue
            try:
                d = json.loads(raw)
            except (ValueError, UnicodeDecodeError):
                parse_errors += 1
                continue
            if not isinstance(d, dict):
                parse_errors += 1
                continue

            rtype = d.get("type")
            if rtype == "session_header":
                header = d
                continue
            if rtype == "slow":
                slow_records += 1
                och = d.get("oak_camera_health") or {}
                oak_reconnects.add(och.get("reconnect_count"))
                imu_stall_restarts.add(och.get("imu_stall_restarts"))
                depth_stall_restarts.add(och.get("depth_stall_restarts"))
                oak_temp.add(och.get("chip_temp_c"))
                oak_temp.add((d.get("oak") or {}).get("chip_temp_c"))
                continue
            if rtype == "event":
                event_records += 1
                ev = str(d.get("event") or "")
                if ev == "rc_no_signal":
                    rc_no_signal_events += 1
                elif ev == "gate_pass":
                    gp_seen = gp_from_events = True
                    _gate_transition(str(d.get("to") or ""), str(d.get("from") or ""), d.get("exit_reason"))
                    an = d.get("analysis")
                    if isinstance(an, dict):
                        gp_width.add(an.get("clear_width_m"))
                elif ev.startswith("torque_guard"):
                    _bump(torque_events, d.get("kind") or d.get("reason") or ev)
                continue
            if rtype is not None:
                continue

            # ---- control tick ------------------------------------------------
            total_ticks += 1
            ts = _num(d.get("ts"))
            iso = d.get("ts_iso")
            if ts is not None:
                if first_ts is None:
                    first_ts, first_iso = ts, iso
                last_ts, last_iso = ts, iso
            dt = _dt(ts)
            dt_wall = _dt(ts, HEARTBEAT_DT_S)
            if ts is not None:
                prev_ts = ts

            mode = d.get("mode")
            _bump(modes, mode)
            safety = d.get("safety") or {}
            armed = bool(safety.get("armed"))
            if armed:
                armed_ticks += 1
                armed_s += dt
            evs = d.get("events") or []
            for e in evs:
                _bump(events_seen, e)
            if safety.get("emergency") or "EMERGENCY_TRIGGERED" in evs:
                emergency_ticks += 1
            if "RC_STALE" in evs:
                rc_stale_ticks += 1
            if d.get("vision_stale"):
                vision_stale_ticks += 1
            if d.get("vesc_pack_low_latched") or (d.get("vesc_pack_guard") or {}).get("latched"):
                pack_low_ticks += 1

            # ---- vesc
            v = d.get("vesc") or {}
            spd = _num(v.get("speed_mps"))
            if armed and spd is not None and abs(spd) <= MAX_PLAUSIBLE_MPS:
                vesc_dist_m += abs(spd) * dt
            lv, rv = _num(v.get("l_bus_v")), _num(v.get("r_bus_v"))
            if lv is not None:
                l_bus_v.add(lv)
            if rv is not None:
                r_bus_v.add(rv)
            lt, rt = _num(v.get("l_temp_c")), _num(v.get("r_temp_c"))
            if lt is not None:
                l_fet.add(lt)
            if rt is not None:
                r_fet.add(rt)
            l_motor.add(v.get("l_motor_a"))
            r_motor.add(v.get("r_motor_a"))
            for k in ("left_rpm", "right_rpm"):
                f = _num(v.get(k))
                if f is not None and abs(f) > max_abs_erpm:
                    max_abs_erpm = abs(f)
            rpm_trips.add(v.get("gate_trips"))
            if v.get("rpm_plausible") is False:
                rpm_implausible_ticks += 1

            # ---- bms (only a live link)
            b = d.get("bms") or {}
            if b.get("connected") and (_num(b.get("age_s")) or 0.0) < 30.0:
                bv = _num(b.get("voltage_v"))
                if bv is not None:
                    bms_v.add(bv)
                bms_soc.add(b.get("soc_pct"))
                bms_delta.add(b.get("cell_delta_mv"))
                bms_temp.add(b.get("temp_max_c"))

            tg = d.get("torque_guard")
            if isinstance(tg, dict):
                tg_tally.add(tg)
                # An explicit per-tick event list (never the int counters).
                tg_list = tg.get("events")
                if isinstance(tg_list, list):
                    for e in tg_list:
                        _bump(torque_tick_events, e.get("kind") or e.get("type") if isinstance(e, dict) else e)

            # ---- gps
            g = d.get("gps") or {}
            fix = g.get("fix")
            fix_i = int(fix) if _num(fix) is not None else 0
            if fix_i not in fix_counts and len(fix_counts) >= MAX_KEYS:
                fix_i = -1
            fix_counts[fix_i] += 1
            if armed:
                fix_counts_armed[fix_i] += 1
            da = _num(g.get("diff_age_s"))
            if da is not None and da >= DIFF_SPIKE_S:
                diff_spike_s += dt_wall
                if not in_spike:
                    diff_spike_count += 1
                in_spike = True
            else:   # fresh, or no reading: a later spike is a new one
                in_spike = False
            gps_key = (g.get("utc"), g.get("lat"), g.get("lon"))
            new_epoch = gps_key != last_gps_key and g.get("lat") is not None
            last_gps_key = gps_key
            if new_epoch:
                sats.add(g.get("sats"))
                hdop.add(g.get("hdop"))
                if da is not None and da > 0:
                    diff_age.add(da)
                lat, lon = _num(g.get("lat")), _num(g.get("lon"))
                sog = _num(g.get("sog_mps"))
                # Every speed we have must say still: a GPS SOG of exactly 0.0
                # while the wheels turn is not a stationary sample.
                speeds = []
                if spd is not None:
                    speeds.append(abs(spd) < STATIONARY_VESC_MPS)
                if sog is not None:
                    speeds.append(abs(sog) < STATIONARY_SOG_MPS)
                stationary = bool(speeds) and all(speeds)
                moving = not stationary
                if fix_i == 4 and lat is not None and lon is not None:
                    if last_fixed_pos is not None and moving:
                        step = _haversine_m(last_fixed_pos[0], last_fixed_pos[1], lat, lon)
                        if step < 20.0:   # a jump this big between epochs is a bad fix
                            gps_dist_m += step
                    last_fixed_pos = (lat, lon)
                    if stationary:
                        seg.append((lat, lon))
                        if len(seg) >= MAX_STATIONARY_SEGMENT:
                            _close_segment()
                    else:
                        _close_segment()
                else:
                    last_fixed_pos = None
                    _close_segment()
            gsv = g.get("gsv")
            if isinstance(gsv, dict) and isinstance(gsv.get("bands"), dict):
                gsv_ticks += 1
                for band, row in gsv["bands"].items():
                    if not isinstance(row, (list, tuple)) or len(row) < 3:
                        continue
                    if band not in gsv_bands and len(gsv_bands) >= MAX_KEYS:
                        continue
                    slot = gsv_bands.setdefault(band, {"n": _Stat(), "mean": _Stat(), "max": _Stat()})
                    slot["n"].add(row[0])
                    slot["mean"].add(row[1])
                    slot["max"].add(row[2])

            # ---- heading alignment
            h = d.get("heading_align") or {}
            if h.get("locked"):
                ha_ever_locked = True
                src = str(h.get("lock_source") or "unknown")
                _bump(ha_sources, src)
                ha_offset.add(h.get("offset_deg"))
                ha_relock.add(h.get("relock_count"))
                ve = _num(h.get("cog_verify_error_deg"))
                if ve is not None:
                    ha_verify.add(abs(ve))
                    ha_verify_abs_max = max(ha_verify_abs_max, abs(ve))
                key = (src, _r(_num(h.get("offset_deg")), 1))
                if key != prev_lock_key and len(ha_lock_changes) < 50:
                    ha_lock_changes.append({"ts_iso": iso, "source": src, "offset_deg": key[1]})
                prev_lock_key = key
            else:
                prev_lock_key = None

            # ---- obstacle / person stop
            ob = d.get("obstacle") or {}
            dist = _num(ob.get("distance_m"))
            if dist is not None and dist > 0:
                min_obstacle.add(dist)
            tsc = _num(ob.get("throttle_scale"))
            if (tsc is not None and tsc == 0.0) or (dist is not None and 0 < dist < PERSON_STOP_RADIUS_M):
                obstacle_stop_ticks += 1
            close = False
            for lst in (d.get("detections"), d.get("animals")):
                if isinstance(lst, list):
                    for det in lst:
                        z = _num(det.get("z_m")) if isinstance(det, dict) else None
                        if z is not None and 0 < z < PERSON_STOP_RADIUS_M:
                            close = True
            if close:
                person_stop_ticks += 1
            hold = bool((ob.get("person_stop_hold") or {}).get("active"))
            if hold and not hold_prev:
                hold_events += 1
            hold_prev = hold

            # ---- gate pass status (only logged while not IDLE)
            gp = d.get("gate_pass")
            if isinstance(gp, dict):
                gp_seen = True
                st = str(gp.get("state") or "IDLE")
                _bump(gp_states, st)
                gp_width.add(gp.get("clear_width_m"))
                if not gp_from_events and st != gp_prev_state:
                    _gate_transition(st, gp_prev_state, gp.get("exit_reason"))
                gp_prev_state = st
            elif not gp_from_events and gp_prev_state != "IDLE":
                gp_prev_state = "IDLE"

    _close_segment()

    # ---- assemble ---------------------------------------------------------
    duration_s = (last_ts - first_ts) if (first_ts is not None and last_ts is not None) else 0.0
    mode_total = sum(modes.values()) or 1

    def _fix_block(c: Counter) -> dict:
        n = sum(c.values())
        out = {}
        for q, nm in _FIX_NAMES.items():
            out[nm] = {"count": c.get(q, 0), "pct": _r(100.0 * c.get(q, 0) / n, 1) if n else None}
        other = n - sum(c.get(q, 0) for q in _FIX_NAMES)
        if other:
            out["other"] = {"count": other, "pct": _r(100.0 * other / n, 1)}
        return out

    n_armed_fix = sum(fix_counts_armed.values())
    fixed_pct_armed = (100.0 * fix_counts_armed.get(4, 0) / n_armed_fix) if n_armed_fix else None
    n_fix = sum(fix_counts.values())
    fixed_pct = (100.0 * fix_counts.get(4, 0) / n_fix) if n_fix else None

    gsv_summary = None
    if gsv_bands:
        gsv_summary = {
            band: {"sats_mean": _r(s["n"].mean, 1), "cn0_mean": _r(s["mean"].mean, 1),
                   "cn0_max": _r(s["max"].hi, 1)}
            for band, s in sorted(gsv_bands.items())
        }
    elif gsv_path is not None:
        gsv_summary = _gsv_file_summary(Path(gsv_path), first_ts, last_ts)

    est_distance = vesc_dist_m

    # Torque guard: the tick counters, the tick event lists and the event
    # records may all describe the same events, so take the largest count
    # per type, never the sum.
    tg_types: dict[str, int] = {}
    for src in (torque_events, torque_tick_events, tg_tally.types()):
        for k, n in src.items():
            tg_types[k] = max(n, tg_types.get(k, 0))
    tg_total = max(tg_tally.n_events.value, sum(tg_types.values()))
    report = {
        "meta": {
            "filename": name,
            "log_type": log_type,
            "file_size_bytes": size,
            "start_iso": first_iso,
            "end_iso": last_iso,
            "duration_s": _r(duration_s, 1),
            "git_sha": header.get("git_sha"),
            "git_dirty": header.get("git_dirty"),
            "total_ticks": total_ticks,
            "slow_records": slow_records,
            "event_records": event_records,
            "parse_errors": parse_errors,
            "stride": stride,
            "modes_pct": {k: _r(100.0 * c / mode_total, 1) for k, c in modes.most_common()},
            "armed_s": _r(armed_s, 1),
            "armed_ticks": armed_ticks,
            "est_distance_m": _r(est_distance, 1),
            "vesc_distance_m": _r(vesc_dist_m, 1),
            "gps_fixed_path_m": _r(gps_dist_m, 1),
            "events": dict(events_seen),
        },
        "rtk_gps": {
            "fix": _fix_block(fix_counts),
            "fixed_pct": _r(fixed_pct, 1),
            "fixed_pct_armed": _r(fixed_pct_armed, 1),
            "sats": {"min": sats.lo, "mean": _r(sats.mean, 1), "max": sats.hi},
            "hdop": {"median": _r(hdop.q(0.5)), "max": _r(hdop.hi)},
            "diff_age_s": {"median": _r(diff_age.q(0.5), 1), "p95": _r(diff_age.q(0.95), 1),
                           "max": _r(diff_age.hi, 1), "samples": diff_age.n},
            "diff_spike_count": diff_spike_count,
            "diff_spike_s": _r(diff_spike_s, 1),
            "stationary_fixed": {
                "cep50_cm": _r(stat_err.q(0.5), 1),
                "cep95_cm": _r(stat_err.q(0.95), 1),
                "max_cm": _r(stat_err.hi, 1),
                "samples": stat_err.n,
                "segments": seg_count,
            },
            "gsv_bands": gsv_summary,
        },
        "heading_align": {
            "ever_locked": ha_ever_locked,
            "lock_sources": dict(ha_sources),
            "offset_deg": {"min": _r(ha_offset.lo, 1), "max": _r(ha_offset.hi, 1),
                           "last": _r(ha_offset.last, 1)},
            "relock_count": int(ha_relock.hi or 0),
            "cog_verify_error_deg": {"median": _r(ha_verify.q(0.5), 1), "p95": _r(ha_verify.q(0.95), 1),
                                     "max": _r(ha_verify.hi, 1), "samples": ha_verify.n},
            "displacement_lock_used": ha_sources.get("displacement", 0) > 0,
            "large_verify_error": ha_verify_abs_max > VERIFY_ERROR_ALERT_DEG,
            "lock_changes": ha_lock_changes,
        },
        "safety_perception": {
            "emergency_ticks": emergency_ticks,
            "rc_stale_ticks": rc_stale_ticks,
            "rc_no_signal_events": rc_no_signal_events,
            "person_stop_ticks": person_stop_ticks,
            "person_stop_hold_events": hold_events,
            "obstacle_stop_ticks": obstacle_stop_ticks,
            "min_obstacle_distance_m": _r(min_obstacle.lo),
            "vision_stale_ticks": vision_stale_ticks,
            "vision_stale_pct": _r(100.0 * vision_stale_ticks / total_ticks, 2) if total_ticks else None,
            "oak_reconnects": oak_reconnects.value,
            "imu_stall_restarts": imu_stall_restarts.value,
            "depth_stall_restarts": depth_stall_restarts.value,
            "max_oak_temp_c": _r(oak_temp.hi, 1),
        },
        "power_drivetrain": {
            "bus_v": {"left_min": _r(l_bus_v.lo), "left_max": _r(l_bus_v.hi),
                      "right_min": _r(r_bus_v.lo), "right_max": _r(r_bus_v.hi)},
            "fet_temp_max_c": {"left": _r(l_fet.hi, 1), "right": _r(r_fet.hi, 1)},
            "motor_a": {
                "left": {"p50": _r(l_motor.q(0.5)), "p95": _r(l_motor.q(0.95)), "max": _r(l_motor.hi)},
                "right": {"p50": _r(r_motor.q(0.5)), "p95": _r(r_motor.q(0.95)), "max": _r(r_motor.hi)},
            },
            "max_abs_erpm": int(max_abs_erpm),
            "rpm_plausibility_trips": rpm_trips.value,
            "rpm_implausible_ticks": rpm_implausible_ticks,
            "pack_low_latched_ticks": pack_low_ticks,
            "bms": {"voltage_min": _r(bms_v.lo), "voltage_max": _r(bms_v.hi),
                    "soc_min_pct": _r(bms_soc.lo, 1), "cell_delta_max_mv": _r(bms_delta.hi, 0),
                    "temp_max_c": _r(bms_temp.hi, 1), "samples": bms_v.n},
            "torque_guard": {
                "events": tg_total,
                "types": tg_types,
                "ticks": tg_tally.ticks,
                "log_only": tg_tally.log_only,
                "peak_a": _r(tg_tally.peak_a.hi),
                "load_index_max": _r(tg_tally.load_index.hi, 3),
                "load_index_last": _r(tg_tally.load_index.last, 3),
            },
        },
        "gate_pass": {
            "seen": gp_seen,
            "states": dict(gp_states),   # ticks logged in each state
            "watches": gp_watches,
            "attempts": gp_attempts,
            "completions": gp_completions,
            "aborts": gp_aborts,
            "clear_width_m": {"min": _r(gp_width.lo), "max": _r(gp_width.hi)},
            "exit_reasons": dict(gp_exit),
        },
    }
    report["findings"] = build_findings(report)
    return report


def _gsv_file_summary(path: Path, t0: Optional[float], t1: Optional[float]) -> Optional[dict]:
    """Per-band C/N0 from a ``gsv_*.jsonl`` (rows ``[sys, sv, el, az, cn0,
    band, used]``) inside the log's time span. None when unreadable."""
    try:
        fh = open(path, "rb")
    except OSError:
        return None
    bands: dict[str, _Stat] = {}
    with fh:
        for raw in fh:
            try:
                d = json.loads(raw)
            except ValueError:
                continue
            ts = _num(d.get("ts")) if isinstance(d, dict) else None
            if ts is None or (t0 is not None and ts < t0) or (t1 is not None and ts > t1):
                continue
            for row in d.get("sats") or []:
                if isinstance(row, list) and len(row) >= 6:
                    bands.setdefault(str(row[5]), _Stat()).add(row[4])
    if not bands:
        return None
    return {b: {"signals": s.n, "cn0_mean": _r(s.mean, 1), "cn0_max": _r(s.hi, 1)}
            for b, s in sorted(bands.items())}


# ---------------------------------------------------------------------------
# Findings
# ---------------------------------------------------------------------------

def build_findings(r: dict) -> list[dict]:
    """ALERT first, then WARN, then OK lines for the clean subsystems."""
    alerts: list[dict] = []
    warns: list[dict] = []
    oks: list[dict] = []

    def add(sev: str, area: str, msg: str) -> None:
        {"ALERT": alerts, "WARN": warns, "OK": oks}[sev].append(
            {"severity": sev, "area": area, "message": msg})

    meta, rtk, ha = r["meta"], r["rtk_gps"], r["heading_align"]
    sp, pw, gp = r["safety_perception"], r["power_drivetrain"], r["gate_pass"]
    armed = (meta.get("armed_ticks") or 0) > 0

    # Heading
    heading_bad = False
    if ha["displacement_lock_used"]:
        heading_bad = True
        offs = ha["offset_deg"]
        add("ALERT", "heading",
            f"GPS heading locked by the displacement path (offset {offs['min']}..{offs['max']} deg). "
            "It froze a 57 deg error on 2026-12-12; gps_heading_align.displacement_lock_enabled must stay False.")
    if ha["large_verify_error"]:
        heading_bad = True
        add("ALERT", "heading",
            f"COG verifier disagreed with the locked heading by up to {ha['cog_verify_error_deg']['max']} deg "
            f"(> {VERIFY_ERROR_ALERT_DEG:.0f} deg): the heading offset was wrong for part of the drive.")
    if not heading_bad:
        if ha["ever_locked"]:
            add("OK", "heading", f"Heading lock clean ({', '.join(ha['lock_sources'])}; "
                f"verify max {ha['cog_verify_error_deg']['max']} deg).")
        else:
            add("OK", "heading", "Heading never locked to GPS (gyro-relative only).")

    # Safety
    safety_bad = False
    if sp["emergency_ticks"]:
        safety_bad = True
        add("ALERT", "safety", f"E-stop / emergency seen on {sp['emergency_ticks']} tick(s).")
    if pw["pack_low_latched_ticks"]:
        safety_bad = True
        add("ALERT", "power", f"Pack-low cutoff latched for {pw['pack_low_latched_ticks']} tick(s).")
    if sp["rc_stale_ticks"] or sp["rc_no_signal_events"]:
        safety_bad = True
        add("WARN", "rc", f"RC link: {sp['rc_stale_ticks']} RC_STALE tick(s), "
            f"{sp['rc_no_signal_events']} no-signal event(s).")
    vs = sp.get("vision_stale_pct")
    if vs is not None and vs > VISION_STALE_WARN_PCT:
        safety_bad = True
        add("WARN", "vision", f"Vision stale {vs}% of ticks (> {VISION_STALE_WARN_PCT:.0f}%).")
    if sp["imu_stall_restarts"] or sp["oak_reconnects"] or sp["depth_stall_restarts"]:
        safety_bad = True
        add("WARN", "oak", f"OAK reconnects {sp['oak_reconnects']}, IMU stall restarts "
            f"{sp['imu_stall_restarts']}, depth stall restarts {sp['depth_stall_restarts']}.")
    if not safety_bad:
        add("OK", "safety", "No e-stop, RC stale, pack-low or OAK restarts; vision fresh.")
    if sp["person_stop_hold_events"]:
        add("OK", "safety", f"Person stop hold engaged {sp['person_stop_hold_events']} time(s) "
            f"({sp['person_stop_ticks']} close-detection ticks).")

    # RTK
    rtk_bad = False
    if rtk["diff_spike_count"]:
        rtk_bad = True
        da = rtk["diff_age_s"]
        add("WARN", "rtk", f"LoRa corrections aged >= {DIFF_SPIKE_S:.0f} s {rtk['diff_spike_count']} time(s), "
            f"{rtk['diff_spike_s']} s total (diff_age median {da['median']} s, p95 {da['p95']} s, max {da['max']} s).")
    fpa = rtk.get("fixed_pct_armed")
    if armed and fpa is not None and fpa < FIXED_WARN_PCT:
        rtk_bad = True
        add("WARN", "rtk", f"RTK Fixed only {fpa}% of armed time (< {FIXED_WARN_PCT:.0f}%).")
    if not rtk_bad and rtk.get("fixed_pct") is not None:
        if armed:
            add("OK", "rtk", f"RTK Fixed {fpa}% of armed time, corrections fresh.")
        else:
            add("OK", "rtk", f"Not armed; corrections fresh, RTK Fixed {rtk['fixed_pct']}% of ticks.")

    # Power
    power_bad = False
    cd = pw["bms"].get("cell_delta_max_mv")
    if cd is not None and cd > CELL_DELTA_WARN_MV:
        power_bad = True
        add("WARN", "power", f"Cell spread reached {cd:.0f} mV (> {CELL_DELTA_WARN_MV} mV).")
    if pw["torque_guard"]["events"]:
        power_bad = True
        add("WARN", "drivetrain", f"Torque guard shadow events: {pw['torque_guard']['events']} "
            f"({', '.join(pw['torque_guard']['types'])}).")
    if pw["rpm_plausibility_trips"]:
        power_bad = True
        add("WARN", "drivetrain", f"RPM plausibility gate tripped {pw['rpm_plausibility_trips']} time(s).")
    if not power_bad:
        add("OK", "power", "Pack, cells and drivetrain clean.")

    if gp["seen"]:
        sev = "WARN" if gp["aborts"] else "OK"
        add(sev, "gate_pass", f"Gate pass: {gp['attempts']} attempt(s), {gp['completions']} complete, "
            f"{gp['aborts']} aborted ({', '.join(gp['exit_reasons']) or 'no exit reason'}).")

    if meta.get("parse_errors"):
        add("WARN", "log", f"{meta['parse_errors']} malformed line(s) skipped.")
    return alerts + warns + oks


# ---------------------------------------------------------------------------
# Listing and rendering
# ---------------------------------------------------------------------------

def list_drive_logs(logs_dir: "str | Path", limit: int = 50) -> list[dict]:
    """Valid ``arm_*.log`` / ``run_*.log`` regular files in ``logs_dir``,
    newest first (the name carries the start time). Symlinks are skipped."""
    base = Path(logs_dir)
    out = []
    try:
        it = os.scandir(base)
    except OSError:
        return []
    with it:
        for ent in it:
            if not LOG_NAME_RE.match(ent.name):
                continue
            try:
                if ent.is_symlink() or not ent.is_file(follow_symlinks=False):
                    continue
                st = ent.stat(follow_symlinks=False)
            except OSError:
                continue
            out.append({"name": ent.name, "log_type": ent.name.split("_", 1)[0],
                        "size_bytes": st.st_size, "mtime": round(st.st_mtime, 3)})
    out.sort(key=lambda e: (e["name"][4:], e["mtime"]), reverse=True)
    return out[: max(0, int(limit))]


def _fmt(v: Any, unit: str = "") -> str:
    if v is None:
        return "–"
    if isinstance(v, float):
        v = f"{v:g}"
    return f"{v}{unit}"


_ICON = {"ALERT": "🔴 ALERT", "WARN": "🟡 WARN", "OK": "🟢 OK"}


def render_markdown(report: dict) -> str:
    m, rtk, ha = report["meta"], report["rtk_gps"], report["heading_align"]
    sp, pw, gp = report["safety_perception"], report["power_drivetrain"], report["gate_pass"]
    L: list[str] = []
    L.append(f"## {m['filename']}")
    L.append("")
    L.append(f"{_fmt(m['start_iso'])} → {_fmt(m['end_iso'])} · {_fmt(m['duration_s'], ' s')} · "
             f"git `{_fmt(m['git_sha'])}`{' (dirty)' if m.get('git_dirty') else ''} · "
             f"{m['total_ticks']} ticks · armed {_fmt(m['armed_s'], ' s')} · "
             f"~{_fmt(m['est_distance_m'], ' m')} (GPS fixed path {_fmt(m['gps_fixed_path_m'], ' m')})")
    modes = ", ".join(f"{k} {v}%" for k, v in m["modes_pct"].items())
    L.append(f"Modes: {modes or '–'} · parse errors {m['parse_errors']}"
             + (f" · stride {m['stride']}" if m.get("stride", 1) > 1 else ""))
    L.append("")
    L.append("**Findings**")
    L.append("")
    for f in report["findings"]:
        L.append(f"- {_ICON.get(f['severity'], f['severity'])} **{f['area']}**: {f['message']}")
    L.append("")
    fx = rtk["fix"]
    L.append("| RTK / LoRa | |")
    L.append("|---|---|")
    L.append("| Fix | " + " · ".join(f"{k} {v['pct']}%" for k, v in fx.items() if v["count"]) + " |")
    L.append(f"| Fixed while armed | {_fmt(rtk['fixed_pct_armed'], '%')} |")
    L.append(f"| Sats min/mean/max | {_fmt(rtk['sats']['min'])} / {_fmt(rtk['sats']['mean'])} / {_fmt(rtk['sats']['max'])} |")
    L.append(f"| HDOP median/max | {_fmt(rtk['hdop']['median'])} / {_fmt(rtk['hdop']['max'])} |")
    da = rtk["diff_age_s"]
    L.append(f"| diff_age median/p95/max | {_fmt(da['median'], ' s')} / {_fmt(da['p95'], ' s')} / {_fmt(da['max'], ' s')} |")
    L.append(f"| Correction spikes ≥ {DIFF_SPIKE_S:g} s | {rtk['diff_spike_count']} ({_fmt(rtk['diff_spike_s'], ' s')}) |")
    sf = rtk["stationary_fixed"]
    L.append(f"| Stationary Fixed CEP50/95/max | {_fmt(sf['cep50_cm'], ' cm')} / {_fmt(sf['cep95_cm'], ' cm')} / "
             f"{_fmt(sf['max_cm'], ' cm')} (n={sf['samples']}, {sf['segments']} seg) |")
    if rtk.get("gsv_bands"):
        bands = " · ".join(f"{b} {v.get('cn0_mean')}" for b, v in rtk["gsv_bands"].items())
        L.append(f"| GSV mean C/N0 (dB-Hz) | {bands} |")
    L.append("")
    L.append("| Heading align | |")
    L.append("|---|---|")
    L.append(f"| Ever locked | {ha['ever_locked']} ({', '.join(f'{k}×{v}' for k, v in ha['lock_sources'].items()) or '–'}) |")
    o = ha["offset_deg"]
    L.append(f"| Offset min/max/last | {_fmt(o['min'], '°')} / {_fmt(o['max'], '°')} / {_fmt(o['last'], '°')} |")
    ve = ha["cog_verify_error_deg"]
    L.append(f"| COG verify err median/p95/max | {_fmt(ve['median'], '°')} / {_fmt(ve['p95'], '°')} / {_fmt(ve['max'], '°')} |")
    L.append(f"| Relocks | {ha['relock_count']} |")
    for c in ha.get("lock_changes", [])[:6]:
        L.append(f"| Lock @ {c['ts_iso']} | {c['source']} {_fmt(c['offset_deg'], '°')} |")
    L.append("")
    L.append("| Safety / perception | |")
    L.append("|---|---|")
    L.append(f"| Emergency / RC stale / no-signal | {sp['emergency_ticks']} / {sp['rc_stale_ticks']} / {sp['rc_no_signal_events']} |")
    L.append(f"| Person < 0.8 m ticks / hold events | {sp['person_stop_ticks']} / {sp['person_stop_hold_events']} |")
    L.append(f"| Obstacle stop ticks / min distance | {sp['obstacle_stop_ticks']} / {_fmt(sp['min_obstacle_distance_m'], ' m')} |")
    L.append(f"| Vision stale | {sp['vision_stale_ticks']} ({_fmt(sp['vision_stale_pct'], '%')}) |")
    L.append(f"| OAK reconnects / IMU stall / depth stall | {sp['oak_reconnects']} / {sp['imu_stall_restarts']} / {sp['depth_stall_restarts']} |")
    L.append(f"| Max OAK temp | {_fmt(sp['max_oak_temp_c'], ' °C')} |")
    L.append("")
    bv, ft, ma, bms = pw["bus_v"], pw["fet_temp_max_c"], pw["motor_a"], pw["bms"]
    L.append("| Power / drivetrain | |")
    L.append("|---|---|")
    L.append(f"| Bus V L / R | {_fmt(bv['left_min'])}–{_fmt(bv['left_max'])} / {_fmt(bv['right_min'])}–{_fmt(bv['right_max'])} V |")
    L.append(f"| FET max L / R | {_fmt(ft['left'], ' °C')} / {_fmt(ft['right'], ' °C')} |")
    L.append(f"| Motor A L p50/p95/max | {_fmt(ma['left']['p50'])} / {_fmt(ma['left']['p95'])} / {_fmt(ma['left']['max'])} |")
    L.append(f"| Motor A R p50/p95/max | {_fmt(ma['right']['p50'])} / {_fmt(ma['right']['p95'])} / {_fmt(ma['right']['max'])} |")
    L.append(f"| Max abs ERPM / RPM gate trips | {pw['max_abs_erpm']} / {pw['rpm_plausibility_trips']} |")
    L.append(f"| Pack-low latched ticks | {pw['pack_low_latched_ticks']} |")
    L.append(f"| BMS V / min SOC / max cell Δ / max temp | {_fmt(bms['voltage_min'])}–{_fmt(bms['voltage_max'])} V / "
             f"{_fmt(bms['soc_min_pct'], '%')} / {_fmt(bms['cell_delta_max_mv'], ' mV')} / {_fmt(bms['temp_max_c'], ' °C')} |")
    tg = pw["torque_guard"]
    tg_types = ", ".join(f"{k}×{v}" for k, v in tg["types"].items())
    L.append(f"| Torque guard events | {tg['events']}{f' ({tg_types})' if tg_types else ''} |")
    if tg.get("ticks"):
        L.append(f"| Torque guard peak A / load index max / last | {_fmt(tg['peak_a'])} / "
                 f"{_fmt(tg['load_index_max'])} / {_fmt(tg['load_index_last'])} |")
    if gp["seen"]:
        L.append("")
        L.append("| Gate pass | |")
        L.append("|---|---|")
        L.append(f"| Watches / attempts / complete / aborted | {gp['watches']} / {gp['attempts']} / {gp['completions']} / {gp['aborts']} |")
        L.append(f"| Clear width min/max | {_fmt(gp['clear_width_m']['min'], ' m')} / {_fmt(gp['clear_width_m']['max'], ' m')} |")
        L.append(f"| States | {', '.join(f'{k}×{v}' for k, v in gp['states'].items())} |")
        L.append(f"| Exit reasons | {', '.join(f'{k}×{v}' for k, v in gp['exit_reasons'].items()) or '–'} |")
    L.append("")
    return "\n".join(L)
