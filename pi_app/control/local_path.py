"""Replay Route Phase 2: indoor path and heading-lock run controllers (pure).

Two leg controllers for the parts of a route that cannot drive on RTK:

* ``LocalPathController`` drives an ``EXIT_INDOOR`` (garage out) or
  ``ENTER_INDOOR`` (barn in) leg on wheel odometry and gyro heading hold.
* ``LockRunController`` drives the short ``LOCK_RUN`` straight after the
  garage exit: wait for RTK Fixed, then creep straight while the GPS heading
  aligner collects Doppler COG epochs, until the heading is locked.

Like ``route_mission`` these own no hardware, import no config, never read a
clock (``now`` arrives in the input) and NEVER write a motor byte. Each tick
answers with a forward speed ``v_cmd`` in m/s, ``yaw_cmd = 0.0`` and a
``target_heading_deg`` for the caller's ImuSteeringCompensator. The
controller stays the only place that commands the tracks.

Frames
------
Headings are gyro degrees, clockwise-positive, in the same frame as the
``heading_deg`` the caller feeds in. Taught waypoints are metres in the PATH
frame: origin at the pose where the leg starts, +x along the plan's
``heading_deg``, +y to the right of it (so a clockwise-positive bearing is
``atan2(y, x)``). The controller dead-reckons its own pose in that frame from
the wheel distance and the gyro heading, so the replay does not depend on
where the odometry frame happens to sit after a boot.

Fail closed
-----------
Anything the controller cannot vouch for stops the leg with ``v_cmd = 0``
and an explicit ``exit_reason``: a missing charger-lead confirmation on an
``EXIT_INDOOR`` start, a BEV lane narrower than ``min_free_lane_m``, a
forward clearance under ``min_forward_clear_m``, an overhead clearance under
``obstacle_max_height_m`` (or not measured), stale BEV / odometry / heading,
odometry that does not move while speed is commanded (wheel stall or odom
fault), odometry past the target plus ``overshoot_cap_m``, and the leg
timeout. A start that fails a check is refused as ``ABORTED`` with
``start_refused:<reason>``.

An active person stop hold does not abort: the leg goes to ``HOLDING`` with
zero speed, and, like the route mission, it does not drive on by itself when
the hold clears. An operator RESUME is needed.

``LockRunController`` never asks for the GPS displacement lock. On
2026-12-12 the displacement lock froze a heading 57.3 degrees off after a
reverse and turn; the COG lock is the only path here, and every output
carries ``displacement_lock_enabled = False``.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

from pi_app.control.route_mission import _json_safe, _num
from pi_app.control.route_schema import ENTER_INDOOR, EXIT_INDOOR

# NMEA GGA fix quality 4 = RTK Fixed.
RTK_FIXED = 4
# The lock run never enables the displacement heading lock. Not a setting.
DISPLACEMENT_LOCK_ENABLED = False

INDOOR_KINDS: tuple[str, ...] = (EXIT_INDOOR, ENTER_INDOOR)


class LocalPathState(str, Enum):
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    HOLDING = "HOLDING"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


class LockRunState(str, Enum):
    IDLE = "IDLE"
    WAITING_RTK = "WAITING_RTK"
    DRIVING = "DRIVING"
    HOLDING = "HOLDING"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


class LegRequest(str, Enum):
    START = "start"
    RESUME = "resume"
    CANCEL = "cancel"


def _coerce_request(value: Any) -> Optional[LegRequest]:
    if value is None:
        return None
    if isinstance(value, LegRequest):
        return value
    try:
        return LegRequest(str(value).lower())
    except ValueError:
        return None


def _wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _wrap360(deg: float) -> float:
    return deg % 360.0


@dataclass(frozen=True)
class LegGuardConfig:
    """Limits both leg controllers share."""

    # BEV free lane: the 1.25 m door rule.
    min_free_lane_m: float = 1.25
    min_forward_clear_m: float = 1.0
    # Anything lower than this overhead (a door header, a shelf) is a hit.
    obstacle_max_height_m: float = 1.50
    # No overhead measurement counts as blocked.
    require_overhead_measurement: bool = True
    bev_stale_s: float = 0.5
    odom_stale_s: float = 0.5
    # Wheel distance may jitter back this much before it is a fault.
    odom_regress_tol_m: float = 0.05
    # Commanding speed for this long with less progress than
    # stall_min_progress_m is a wheel stall or a frozen odometry.
    stall_window_s: float = 1.5
    stall_min_progress_m: float = 0.05
    # Gyro heading this far off the target while driving: the heading hold
    # is not holding, stop.
    max_heading_error_deg: float = 35.0


@dataclass(frozen=True)
class LocalPathConfig(LegGuardConfig):
    speed_mps: float = 0.30
    min_speed_mps: float = 0.15
    # Ramp down to min_speed_mps over the last slow_zone_m of the path.
    slow_zone_m: float = 0.5
    arrive_tolerance_m: float = 0.05
    # Hard cap: odometry past distance_m + overshoot_cap_m aborts.
    overshoot_cap_m: float = 0.30
    # A plan longer than this is refused at construction.
    max_path_distance_m: float = 20.0
    waypoint_radius_m: float = 0.30
    # Straight path only: lateral drift beyond this aborts.
    max_cross_track_m: float = 0.35
    # The leg never pivots; start roughly on the taught heading.
    max_start_heading_error_deg: float = 15.0
    timeout_s: float = 90.0


@dataclass(frozen=True)
class LockRunConfig(LegGuardConfig):
    creep_speed_mps: float = 0.39
    max_lock_distance_m: float = 8.0
    rtk_wait_timeout_s: float = 60.0
    timeout_s: float = 120.0
    # Doppler COG epoch gates, the same as the aligner's default lock.
    cog_min_speed_mps: float = 0.30
    cog_max_spread_deg: float = 8.0
    cog_min_epochs: int = 6

    def __post_init__(self) -> None:
        if self.creep_speed_mps < self.cog_min_speed_mps:
            raise ValueError(
                "creep_speed_mps below cog_min_speed_mps: the run could never lock"
            )
        if self.cog_min_epochs < 2:
            raise ValueError("cog_min_epochs must be at least 2")


@dataclass(frozen=True)
class LocalPathPlan:
    """A taught indoor leg."""

    kind: str
    distance_m: float
    heading_deg: float
    # Optional (x, y) metres in the path frame (see the module docstring).
    waypoints: tuple[tuple[float, float], ...] = ()


# ----------------------------------------------------------------- guards


def _bev_fault(inp: Any, cfg: LegGuardConfig, now: float) -> Optional[str]:
    stamp = _num(inp.bev_stamp)
    if stamp is None or abs(now - stamp) > cfg.bev_stale_s:
        return "bev_stale"
    lane = _num(inp.free_lane_m)
    if lane is None:
        return "lane_unknown"
    if lane < cfg.min_free_lane_m:
        return "lane_too_narrow"
    fwd = _num(inp.forward_clear_m)
    if fwd is None:
        return "forward_unknown"
    if fwd < cfg.min_forward_clear_m:
        return "forward_blocked"
    over = _num(inp.overhead_clearance_m)
    if over is None:
        if cfg.require_overhead_measurement:
            return "overhead_unknown"
    elif over < cfg.obstacle_max_height_m:
        return "overhead_blocked"
    return None


def _heading(inp: Any) -> Optional[float]:
    heading = _num(inp.heading_deg)
    if heading is None or inp.heading_fresh is not True:
        return None
    return heading


class _OdomWatch:
    """Wheel distance: freshness, regression, stall and distance travelled."""

    def __init__(self, cfg: LegGuardConfig) -> None:
        self._cfg = cfg
        self.origin = 0.0
        self.last = 0.0
        self._ref_d = 0.0
        self._ref_t = 0.0

    @property
    def travelled(self) -> float:
        return self.last - self.origin

    def _read(self, now: float, inp: Any) -> tuple[Optional[str], float]:
        dist = _num(inp.odom_distance_m)
        stamp = _num(inp.odom_stamp)
        if dist is None or stamp is None:
            return "odom_missing", 0.0
        if abs(now - stamp) > self._cfg.odom_stale_s:
            return "odom_stale", 0.0
        return None, dist

    def start(self, now: float, inp: Any) -> Optional[str]:
        fault, dist = self._read(now, inp)
        if fault is not None:
            return fault
        self.origin = self.last = self._ref_d = dist
        self._ref_t = now
        return None

    def update(self, now: float, inp: Any, commanding: bool) -> tuple[Optional[str], float]:
        """(fault, distance gained this tick). ``commanding``: the last
        tick asked for forward speed, so the wheels should be moving now."""
        fault, dist = self._read(now, inp)
        if fault is not None:
            return fault, 0.0
        if dist < self.last - self._cfg.odom_regress_tol_m:
            return "odom_regressed", 0.0
        delta = max(0.0, dist - self.last)
        self.last = max(self.last, dist)
        if not commanding:
            self._ref_d, self._ref_t = self.last, now
        elif self.last - self._ref_d >= self._cfg.stall_min_progress_m:
            self._ref_d, self._ref_t = self.last, now
        elif now - self._ref_t > self._cfg.stall_window_s:
            return "odom_stall", delta
        return None, delta


# ------------------------------------------------------------ local path


@dataclass(frozen=True)
class LocalPathInput:
    now: float
    request: Optional[LegRequest] = None
    # EXIT_INDOOR only: the operator confirmed the charger lead is out.
    charger_lead_unplugged_confirmed: bool = False
    person_hold_active: bool = False
    # Cumulative wheel distance (m, forward-positive) and its sample time.
    odom_distance_m: Optional[float] = None
    odom_stamp: Optional[float] = None
    heading_deg: Optional[float] = None
    heading_fresh: bool = False
    bev_stamp: Optional[float] = None
    free_lane_m: Optional[float] = None
    forward_clear_m: Optional[float] = None
    # Height of the lowest thing above the lane.
    overhead_clearance_m: Optional[float] = None


@dataclass(frozen=True)
class LocalPathOutput:
    state: LocalPathState
    v_cmd: float
    yaw_cmd: float
    target_heading_deg: Optional[float]
    exit_reason: Optional[str] = None
    hold_reason: Optional[str] = None
    travelled_m: float = 0.0
    status: dict = field(default_factory=dict)


class LocalPathController:
    """Tick-driven odometry + gyro-hold driver for one indoor leg."""

    def __init__(self, plan: LocalPathPlan, cfg: Optional[LocalPathConfig] = None) -> None:
        self._cfg = cfg if cfg is not None else LocalPathConfig()
        self._plan = self._validate(plan)
        self._reset()

    def _validate(self, plan: LocalPathPlan) -> LocalPathPlan:
        if not isinstance(plan, LocalPathPlan):
            raise ValueError("LocalPathController needs a LocalPathPlan")
        if plan.kind not in INDOOR_KINDS:
            raise ValueError(f"plan.kind {plan.kind!r} is not one of {list(INDOOR_KINDS)}")
        dist = _num(plan.distance_m)
        if dist is None or not 0.0 < dist <= self._cfg.max_path_distance_m:
            raise ValueError(
                f"plan.distance_m must be in (0, {self._cfg.max_path_distance_m}]: "
                f"{plan.distance_m!r}"
            )
        if _num(plan.heading_deg) is None:
            raise ValueError(f"plan.heading_deg must be finite: {plan.heading_deg!r}")
        for i, wp in enumerate(plan.waypoints):
            if len(wp) != 2 or _num(wp[0]) is None or _num(wp[1]) is None:
                raise ValueError(f"plan.waypoints[{i}] must be a finite (x, y): {wp!r}")
        return plan

    def _reset(self) -> None:
        self._state = LocalPathState.IDLE
        self._odom = _OdomWatch(self._cfg)
        self._started_at: Optional[float] = None
        self._now: Optional[float] = None
        self._x = 0.0
        self._y = 0.0
        self._wp_index = 0
        self._target = float(self._plan.heading_deg) % 360.0
        self._v = 0.0
        self._exit_reason: Optional[str] = None
        self._hold_reason: Optional[str] = None
        self._refused: Optional[str] = None

    @property
    def state(self) -> LocalPathState:
        return self._state

    # --------------------------------------------------------------- output

    def _out(self, v: float = 0.0) -> LocalPathOutput:
        self._v = v if self._state is LocalPathState.RUNNING else 0.0
        target = self._target if self._state is not LocalPathState.IDLE else None
        return LocalPathOutput(
            state=self._state,
            v_cmd=self._v,
            yaw_cmd=0.0,
            target_heading_deg=target,
            exit_reason=self._exit_reason,
            hold_reason=self._hold_reason,
            travelled_m=self._odom.travelled,
            status=self.snapshot(),
        )

    def snapshot(self) -> dict:
        return _json_safe({
            "kind": self._plan.kind,
            "state": self._state.value,
            "distance_m": self._plan.distance_m,
            "travelled_m": round(self._odom.travelled, 3),
            "x_m": round(self._x, 3),
            "y_m": round(self._y, 3),
            "waypoint_index": self._wp_index,
            "waypoint_total": len(self._plan.waypoints),
            "target_heading_deg": self._target,
            "v_cmd": self._v,
            "exit_reason": self._exit_reason,
            "hold_reason": self._hold_reason,
            "refused": self._refused,
        })

    def _abort(self, reason: str) -> LocalPathOutput:
        self._state = LocalPathState.ABORTED
        self._exit_reason = reason
        self._hold_reason = None
        return self._out()

    def _complete(self) -> LocalPathOutput:
        self._state = LocalPathState.COMPLETE
        self._exit_reason = "complete"
        self._hold_reason = None
        return self._out()

    def _hold(self, reason: str) -> LocalPathOutput:
        self._state = LocalPathState.HOLDING
        self._hold_reason = reason
        return self._out()

    # -------------------------------------------------------------- the tick

    def tick(self, inp: LocalPathInput) -> LocalPathOutput:
        req = _coerce_request(inp.request)
        now = _num(inp.now)
        self._refused = None

        if self._state in (LocalPathState.COMPLETE, LocalPathState.ABORTED):
            if req is not LegRequest.START:
                return self._out()
            self._reset()

        if self._state is LocalPathState.IDLE:
            if req is not LegRequest.START:
                return self._out()
            return self._start(inp, now)

        # RUNNING or HOLDING.
        if req is LegRequest.CANCEL:
            return self._abort("cancel")
        if now is None:
            return self._abort("clock_invalid")
        self._now = now
        if now - self._started_at > self._cfg.timeout_s:
            return self._abort("timeout")
        fault, delta = self._odom.update(now, inp, self._v > 0.0)
        if fault is not None:
            return self._abort(fault)
        heading = _heading(inp)
        if heading is None:
            return self._abort("heading_stale")
        self._dead_reckon(delta, heading)

        travelled = self._odom.travelled
        if travelled > self._plan.distance_m + self._cfg.overshoot_cap_m:
            return self._abort("distance_cap")
        if travelled >= self._plan.distance_m - self._cfg.arrive_tolerance_m:
            return self._complete()

        if self._state is LocalPathState.HOLDING:
            if inp.person_hold_active:
                return self._hold("person_hold")
            if req is not LegRequest.RESUME:
                return self._hold("awaiting_resume")
            fault = _bev_fault(inp, self._cfg, now)
            if fault is not None:
                self._refused = f"resume_refused:{fault}"
                return self._hold("awaiting_resume")
            self._state = LocalPathState.RUNNING
            self._hold_reason = None

        if inp.person_hold_active:
            return self._hold("person_hold")
        fault = _bev_fault(inp, self._cfg, now)
        if fault is not None:
            return self._abort(fault)
        if not self._plan.waypoints and abs(self._y) > self._cfg.max_cross_track_m:
            return self._abort("cross_track")
        target = self._update_target()
        if abs(_wrap180(heading - target)) > self._cfg.max_heading_error_deg:
            return self._abort("heading_diverged")
        return self._out(self._speed(travelled))

    def _start(self, inp: LocalPathInput, now: Optional[float]) -> LocalPathOutput:
        def refuse(reason: str) -> LocalPathOutput:
            return self._abort(f"start_refused:{reason}")

        if now is None:
            return refuse("clock_invalid")
        # Strictly True: a truthy string or 1 is not a confirmation.
        if self._plan.kind == EXIT_INDOOR and inp.charger_lead_unplugged_confirmed is not True:
            return refuse("charger_lead_unplugged_not_confirmed")
        if inp.person_hold_active:
            return refuse("person_hold_active")
        fault = self._odom.start(now, inp)
        if fault is not None:
            return refuse(fault)
        heading = _heading(inp)
        if heading is None:
            return refuse("heading_stale")
        if abs(_wrap180(heading - self._plan.heading_deg)) > self._cfg.max_start_heading_error_deg:
            return refuse("start_heading_error")
        fault = _bev_fault(inp, self._cfg, now)
        if fault is not None:
            return refuse(fault)
        self._state = LocalPathState.RUNNING
        self._started_at = self._now = now
        target = self._update_target()
        if abs(_wrap180(heading - target)) > self._cfg.max_heading_error_deg:
            return refuse("heading_diverged")
        return self._out(self._speed(0.0))

    # ---------------------------------------------------------- steering

    def _dead_reckon(self, delta: float, heading: float) -> None:
        theta = math.radians(_wrap180(heading - self._plan.heading_deg))
        self._x += delta * math.cos(theta)
        self._y += delta * math.sin(theta)

    def _update_target(self) -> float:
        wps = self._plan.waypoints
        while self._wp_index < len(wps):
            wx, wy = wps[self._wp_index]
            dx, dy = wx - self._x, wy - self._y
            if math.hypot(dx, dy) > self._cfg.waypoint_radius_m:
                bearing = math.degrees(math.atan2(dy, dx))
                self._target = _wrap360(self._plan.heading_deg + bearing)
                break
            self._wp_index += 1
        # Past the last waypoint the last bearing holds.
        return self._target

    def _speed(self, travelled: float) -> float:
        cfg = self._cfg
        remaining = self._plan.distance_m - travelled
        if cfg.slow_zone_m <= 0.0 or remaining >= cfg.slow_zone_m:
            return cfg.speed_mps
        floor = min(cfg.min_speed_mps, cfg.speed_mps)
        return max(floor, cfg.speed_mps * remaining / cfg.slow_zone_m)


# --------------------------------------------------------------- lock run


@dataclass(frozen=True)
class LockRunInput:
    now: float
    request: Optional[LegRequest] = None
    person_hold_active: bool = False
    # GGA fix quality (4 = RTK Fixed) and whether the GPS sample is fresh.
    rtk_fix: Optional[int] = None
    gps_fresh: bool = False
    # One GPS epoch: its id/time, ground speed and Doppler course over ground.
    gps_epoch: Optional[float] = None
    gps_speed_mps: Optional[float] = None
    gps_cog_deg: Optional[float] = None
    # The heading aligner's verdict.
    heading_locked: bool = False
    odom_distance_m: Optional[float] = None
    odom_stamp: Optional[float] = None
    heading_deg: Optional[float] = None
    heading_fresh: bool = False
    bev_stamp: Optional[float] = None
    free_lane_m: Optional[float] = None
    forward_clear_m: Optional[float] = None
    overhead_clearance_m: Optional[float] = None


@dataclass(frozen=True)
class LockRunOutput:
    state: LockRunState
    v_cmd: float
    yaw_cmd: float
    target_heading_deg: Optional[float]
    # A qualifying COG epoch for the caller to feed to the heading aligner.
    cog_epoch: Optional[dict] = None
    cog_window_ready: bool = False
    cog_spread_deg: Optional[float] = None
    displacement_lock_enabled: bool = DISPLACEMENT_LOCK_ENABLED
    exit_reason: Optional[str] = None
    hold_reason: Optional[str] = None
    driven_m: float = 0.0
    status: dict = field(default_factory=dict)


def _cog_spread(cogs: Any) -> Optional[float]:
    """Max minus min deviation from the circular mean, degrees."""
    if not cogs:
        return None
    sx = sum(math.cos(math.radians(c)) for c in cogs)
    sy = sum(math.sin(math.radians(c)) for c in cogs)
    if math.hypot(sx, sy) < 1e-9:
        return 360.0
    mean = math.degrees(math.atan2(sy, sx))
    devs = [_wrap180(c - mean) for c in cogs]
    return max(devs) - min(devs)


class LockRunController:
    """Wait for RTK Fixed, then creep straight until the COG heading locks."""

    def __init__(self, cfg: Optional[LockRunConfig] = None) -> None:
        self._cfg = cfg if cfg is not None else LockRunConfig()
        self._reset()

    def _reset(self) -> None:
        self._state = LockRunState.IDLE
        self._odom = _OdomWatch(self._cfg)
        self._started_at: Optional[float] = None
        self._wait_started: Optional[float] = None
        self._target: Optional[float] = None
        self._window: deque = deque(maxlen=self._cfg.cog_min_epochs)
        self._last_epoch: Optional[float] = None
        self._epochs_fed = 0
        self._v = 0.0
        self._exit_reason: Optional[str] = None
        self._hold_reason: Optional[str] = None
        self._refused: Optional[str] = None

    @property
    def state(self) -> LockRunState:
        return self._state

    # --------------------------------------------------------------- output

    def _ready(self) -> bool:
        spread = _cog_spread(self._window)
        return (
            len(self._window) >= self._cfg.cog_min_epochs
            and spread is not None
            and spread <= self._cfg.cog_max_spread_deg
        )

    def _out(self, v: float = 0.0, cog_epoch: Optional[dict] = None) -> LockRunOutput:
        self._v = v if self._state is LockRunState.DRIVING else 0.0
        return LockRunOutput(
            state=self._state,
            v_cmd=self._v,
            yaw_cmd=0.0,
            target_heading_deg=self._target,
            cog_epoch=cog_epoch,
            cog_window_ready=self._ready(),
            cog_spread_deg=_cog_spread(self._window),
            displacement_lock_enabled=DISPLACEMENT_LOCK_ENABLED,
            exit_reason=self._exit_reason,
            hold_reason=self._hold_reason,
            driven_m=self._odom.travelled,
            status=self.snapshot(),
        )

    def snapshot(self) -> dict:
        return _json_safe({
            "state": self._state.value,
            "driven_m": round(self._odom.travelled, 3),
            "target_heading_deg": self._target,
            "cog_window": list(self._window),
            "cog_window_ready": self._ready(),
            "cog_epochs_fed": self._epochs_fed,
            "displacement_lock_enabled": DISPLACEMENT_LOCK_ENABLED,
            "v_cmd": self._v,
            "exit_reason": self._exit_reason,
            "hold_reason": self._hold_reason,
            "refused": self._refused,
        })

    def _abort(self, reason: str) -> LockRunOutput:
        self._state = LockRunState.ABORTED
        self._exit_reason = reason
        self._hold_reason = None
        return self._out()

    def _complete(self, reason: str) -> LockRunOutput:
        self._state = LockRunState.COMPLETE
        self._exit_reason = reason
        self._hold_reason = None
        return self._out()

    def _wait_rtk(self, now: float, reason: str) -> LockRunOutput:
        if self._state is not LockRunState.WAITING_RTK:
            self._wait_started = now
        self._state = LockRunState.WAITING_RTK
        self._hold_reason = reason
        # COG epochs must be consecutive driving epochs.
        self._window.clear()
        return self._out()

    def _hold(self, reason: str) -> LockRunOutput:
        self._state = LockRunState.HOLDING
        self._hold_reason = reason
        self._window.clear()
        return self._out()

    # -------------------------------------------------------------- the tick

    def tick(self, inp: LockRunInput) -> LockRunOutput:
        req = _coerce_request(inp.request)
        now = _num(inp.now)
        self._refused = None

        if self._state in (LockRunState.COMPLETE, LockRunState.ABORTED):
            if req is not LegRequest.START:
                return self._out()
            self._reset()

        if self._state is LockRunState.IDLE:
            if req is not LegRequest.START:
                return self._out()
            return self._start(inp, now)

        if req is LegRequest.CANCEL:
            return self._abort("cancel")
        if now is None:
            return self._abort("clock_invalid")
        if now - self._started_at > self._cfg.timeout_s:
            return self._abort("timeout")
        fault, _ = self._odom.update(now, inp, self._v > 0.0)
        if fault is not None:
            return self._abort(fault)
        heading = _heading(inp)
        if heading is None:
            return self._abort("heading_stale")
        if inp.heading_locked is True:
            return self._complete("heading_locked")
        if self._odom.travelled >= self._cfg.max_lock_distance_m:
            return self._abort("lock_distance_exceeded")

        if self._state is LockRunState.HOLDING:
            if inp.person_hold_active:
                return self._hold("person_hold")
            if req is not LegRequest.RESUME:
                return self._hold("awaiting_resume")
            self._hold_reason = None
            return self._wait_rtk(now, "resumed")

        if inp.person_hold_active:
            return self._hold("person_hold")

        rtk_ok = inp.rtk_fix == RTK_FIXED and inp.gps_fresh is True

        if self._state is LockRunState.WAITING_RTK:
            if not rtk_ok:
                if now - self._wait_started > self._cfg.rtk_wait_timeout_s:
                    return self._abort("rtk_wait_timeout")
                return self._out()
            fault = _bev_fault(inp, self._cfg, now)
            if fault is not None:
                return self._abort(fault)
            if self._target is None:
                self._target = _wrap360(heading)
            self._state = LockRunState.DRIVING
            self._hold_reason = None
            self._window.clear()
            return self._out(self._cfg.creep_speed_mps)

        # DRIVING.
        if not rtk_ok:
            return self._wait_rtk(now, "rtk_lost")
        fault = _bev_fault(inp, self._cfg, now)
        if fault is not None:
            return self._abort(fault)
        if abs(_wrap180(heading - self._target)) > self._cfg.max_heading_error_deg:
            return self._abort("heading_diverged")
        return self._out(self._cfg.creep_speed_mps, self._take_epoch(inp))

    def _start(self, inp: LockRunInput, now: Optional[float]) -> LockRunOutput:
        def refuse(reason: str) -> LockRunOutput:
            return self._abort(f"start_refused:{reason}")

        if now is None:
            return refuse("clock_invalid")
        if inp.person_hold_active:
            return refuse("person_hold_active")
        fault = self._odom.start(now, inp)
        if fault is not None:
            return refuse(fault)
        if _heading(inp) is None:
            return refuse("heading_stale")
        self._started_at = now
        if inp.heading_locked is True:
            return self._complete("already_locked")
        return self._wait_rtk(now, "waiting_rtk_fixed")

    def _take_epoch(self, inp: LockRunInput) -> Optional[dict]:
        """A new GPS epoch: keep it in the window and hand it to the caller
        if it qualifies; a slow or unreadable one breaks the run of epochs."""
        epoch = _num(inp.gps_epoch)
        if epoch is None or (self._last_epoch is not None and epoch <= self._last_epoch):
            return None
        self._last_epoch = epoch
        speed = _num(inp.gps_speed_mps)
        cog = _num(inp.gps_cog_deg)
        if speed is None or cog is None or speed < self._cfg.cog_min_speed_mps:
            self._window.clear()
            return None
        cog = _wrap360(cog)
        self._window.append(cog)
        self._epochs_fed += 1
        return {"epoch": epoch, "cog_deg": cog, "speed_mps": speed}
