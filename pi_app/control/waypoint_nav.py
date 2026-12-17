"""
Pure-logic waypoint navigation controller.

Heading frame: ``current_heading_deg`` and ``bearing_deg`` are both
clockwise-positive from north (see ``OakImuReader.read`` for the IMU contract),
so a positive signed heading error means "turn right" and ALIGN commands a
POSITIVE ``yaw_cmd`` (``mix_to_bytes``: +yaw = right).

State machine:
- IDLE: no active waypoint sequence -> (v=0, yaw=0)
- ALIGN: heading error too large to drive forward; pivot in place at a yaw
         command proportional to the error (at most pivot_yaw_cmd, with a
         pivot_yaw_min floor) until the error drops below align_threshold_deg
- DRIVE: drive forward with PID-based steering; fall back to ALIGN if the
         heading error exceeds recovery_threshold_deg
- ARRIVE: inside arrival_radius_m of the current target -> (v=0, yaw=0) before
          advancing to the next waypoint

compute() returns (v_cmd, yaw_cmd, state) as normalized floats in [-1, 1];
a mixer converts these into left/right motor bytes.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Optional

from pi_app.control.drive_math import skid_steer_mix

EARTH_RADIUS_M = 6_371_000.0


class NavState(str, Enum):
    IDLE = "IDLE"
    ALIGN = "ALIGN"
    DRIVE = "DRIVE"
    ARRIVE = "ARRIVE"


@dataclass
class Waypoint:
    lat: float
    lon: float
    name: str = ""


@dataclass
class NavStatus:
    active: bool = False
    waypoint_index: int = 0
    waypoint_total: int = 0
    waypoint_name: str = ""
    bearing_deg: float = 0.0
    distance_m: float = 0.0
    heading_error_deg: float = 0.0
    state: str = NavState.IDLE.value
    v_cmd: float = 0.0
    yaw_cmd: float = 0.0
    fix_quality: int = 0
    gps_stale: bool = False
    completed: bool = False
    timed_out_reason: Optional[str] = None


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Geodesic distance in metres between two (lat, lon) in degrees."""
    lat1, lon1, lat2, lon2 = (math.radians(v) for v in (lat1, lon1, lat2, lon2))
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return EARTH_RADIUS_M * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial bearing (0-360 CW from north) from point 1 to point 2."""
    lat1, lon1, lat2, lon2 = (math.radians(v) for v in (lat1, lon1, lat2, lon2))
    dlon = lon2 - lon1
    x = math.sin(dlon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return math.degrees(math.atan2(x, y)) % 360.0


def load_waypoints(path: str | Path) -> list[Waypoint]:
    """Load waypoints from a JSON file (list of {lat, lon, name?})."""
    data = json.loads(Path(path).read_text())
    return [
        Waypoint(lat=wp["lat"], lon=wp["lon"], name=wp.get("name", ""))
        for wp in data
    ]


def _heading_error_deg(target_bearing_deg: float, current_heading_deg: float) -> float:
    """Signed shortest-arc heading error in [-180, 180]."""
    return ((target_bearing_deg - current_heading_deg + 180.0) % 360.0) - 180.0


@dataclass
class WaypointNavConfig:
    arrival_radius_m: float = 1.0
    cruise_speed_byte: int = 40
    approach_speed_byte: int = 20
    slow_radius_m: float = 2.0
    min_rtk_quality: int = 4
    stale_timeout_s: float = 3.0
    align_threshold_deg: float = 12.0
    recovery_threshold_deg: float = 25.0
    # ALIGN pivot (2026-09-19: proportional). A fixed 0.5 pivot measured about
    # 74 deg/s in the field and carried 25-30 deg past the target, beyond
    # recovery_threshold_deg, so ALIGN and DRIVE traded places left-right in a
    # limit cycle. The pivot now scales with the error: full pivot_yaw_cmd at
    # pivot_full_error_deg and above, down to pivot_yaw_min near the window.
    pivot_yaw_cmd: float = 0.35
    pivot_yaw_min: float = 0.18
    pivot_full_error_deg: float = 90.0
    motor_deadband_byte: int = 12

    # Replay Route Phase 1 (2026-12-13). All default to legacy/disabled
    # behavior: 0.0 timeouts never fire (wait-forever, matching every
    # existing caller that never passes now_s/obstacle_blocked to compute()).
    rtk_lost_timeout_s: float = 0.0
    blocked_timeout_s: float = 0.0
    arrive_heading_tolerance_deg: float = 5.0


def mix_to_bytes(
    v_cmd: float,
    yaw_cmd: float,
    deadband_byte: int = 12,
    neutral: int = 126,
    half_range: int = 127,
) -> tuple[int, int]:
    """Convert normalized (v_cmd, yaw_cmd) commands into motor bytes.

    v_cmd: -1 (full reverse) to +1 (full forward), 0 = stop.
    yaw_cmd: -1 (full left / CCW) to +1 (full right / CW).

    Skid-steer mix:
      left  = v + yaw   (yaw > 0 turns right: spin left wheel faster)
      right = v - yaw
    Output raw is clamped to [-1, 1] per side, then scaled into the byte range.
    Deadband compensation ensures any non-zero command produces at least
    ``deadband_byte`` of offset from neutral so motors actually move.
    """
    left_raw = max(-1.0, min(1.0, v_cmd + yaw_cmd))
    right_raw = max(-1.0, min(1.0, v_cmd - yaw_cmd))
    speed_offset = (left_raw + right_raw) * 0.5 * half_range
    yaw_offset = (left_raw - right_raw) * 0.5 * half_range
    return skid_steer_mix(
        speed_offset,
        yaw_offset,
        neutral=neutral,
        min_output=0,
        max_output=255,
        deadband_byte=deadband_byte,
    )


class WaypointNavController:
    """State-machine waypoint navigator producing normalized drive commands."""

    def __init__(self, cfg: WaypointNavConfig, waypoints: list[Waypoint] | None = None) -> None:
        self._cfg = cfg
        self._waypoints = waypoints or []
        self._index = 0
        self._completed = False
        self._state: NavState = NavState.IDLE
        self._last_bearing_deg = 0.0
        self._last_distance_m = 0.0
        self._last_heading_error_deg = 0.0
        self._last_v_cmd = 0.0
        self._last_yaw_cmd = 0.0
        # Replay Route Phase 1.
        self._arrive_heading_deg: Optional[float] = None
        self._awaiting_arrive_heading = False
        self._rtk_lost_since: Optional[float] = None
        self._blocked_since: Optional[float] = None
        self._timed_out_reason: Optional[str] = None

    @property
    def waypoints(self) -> list[Waypoint]:
        return list(self._waypoints)

    @property
    def current_index(self) -> int:
        return self._index

    @property
    def completed(self) -> bool:
        return self._completed

    @property
    def state(self) -> NavState:
        return self._state

    @property
    def arrive_heading_deg(self) -> Optional[float]:
        return self._arrive_heading_deg

    @property
    def awaiting_arrive_heading(self) -> bool:
        """At the last waypoint, pivoting to ``arrive_heading_deg`` before completing."""
        return bool(self._awaiting_arrive_heading)

    @property
    def timed_out_reason(self) -> Optional[str]:
        """Machine-readable timeout reason from the most recent compute().

        None unless ``now_s`` was passed to ``compute()`` and a configured
        ``rtk_lost_timeout_s`` / ``blocked_timeout_s`` has elapsed.
        """
        return self._timed_out_reason

    def accepts_fix_quality(self, fix_quality: int) -> bool:
        """Return whether this fix quality is trusted for autonomous motion.

        DFRobot quality 4 is RTK fixed while 5 is RTK float, so the normal
        ``>= minimum`` interpretation is unsafe when the configured gate is 4.
        Preserve threshold semantics for other configured values.
        """
        required = self._cfg.min_rtk_quality
        if required == 4:
            return fix_quality == 4
        return fix_quality >= required

    def set_waypoints(
        self,
        wps: list[Waypoint],
        arrive_heading_deg: Optional[float] = None,
    ) -> None:
        self._waypoints = list(wps)
        self._index = 0
        self._completed = False
        self._state = NavState.IDLE
        self._arrive_heading_deg = arrive_heading_deg
        self._awaiting_arrive_heading = False
        self._rtk_lost_since = None
        self._blocked_since = None
        self._timed_out_reason = None

    def snapshot_mission(self) -> tuple:
        """Return everything a start request changes, for ``restore_mission``.

        A start request writes the cruise speed, the arrival radius and the
        route (``set_waypoints`` also resets the progress). If the request is
        then refused, the caller puts this snapshot back so that a refused
        request changes nothing, also for a mission that is running.
        If you add mission state to this class, add it here too.
        """
        return (
            list(self._waypoints),
            self._index,
            self._completed,
            self._state,
            self._cfg.cruise_speed_byte,
            self._cfg.arrival_radius_m,
            self._arrive_heading_deg,
            self._awaiting_arrive_heading,
            self._rtk_lost_since,
            self._blocked_since,
            self._timed_out_reason,
        )

    def restore_mission(self, snapshot: tuple) -> None:
        """Put back a ``snapshot_mission`` result."""
        (
            waypoints,
            self._index,
            self._completed,
            self._state,
            self._cfg.cruise_speed_byte,
            self._cfg.arrival_radius_m,
            self._arrive_heading_deg,
            self._awaiting_arrive_heading,
            self._rtk_lost_since,
            self._blocked_since,
            self._timed_out_reason,
        ) = snapshot
        self._waypoints = list(waypoints)

    def compute(
        self,
        lat: float,
        lon: float,
        fix_quality: int,
        gps_age_s: float,
        current_heading_deg: Optional[float] = None,
        *,
        now_s: Optional[float] = None,
        obstacle_blocked: bool = False,
    ) -> tuple[float, float, NavState]:
        """Compute (v_cmd, yaw_cmd, state).

        ``current_heading_deg`` must already be in the true-north frame;
        the controller is responsible for applying any GPS-derived offset
        (see ``GpsHeadingAligner``) before calling in.

        v_cmd and yaw_cmd are normalized floats in [-1, 1]. Returns zeros in
        IDLE/ARRIVE or whenever GPS is unusable.

        ``now_s`` and ``obstacle_blocked`` are optional (Replay Route Phase 1,
        2026-12-13). Neither is required: a caller that never passes them gets
        100% legacy behavior (``rtk_lost_timeout_s`` / ``blocked_timeout_s``
        default to 0.0, which never fires). When ``now_s`` is supplied, a
        continuous run of bad/stale GPS or ``obstacle_blocked=True`` is timed
        against the configured thresholds; ``timed_out_reason`` reports which
        one (if any) just fired.
        """
        cfg = self._cfg
        self._timed_out_reason = None

        if self._completed or not self._waypoints:
            return self._emit(NavState.IDLE, 0.0, 0.0)

        rtk_ok = (
            self.accepts_fix_quality(fix_quality)
            and gps_age_s <= cfg.stale_timeout_s
        )

        if now_s is not None:
            if rtk_ok:
                self._rtk_lost_since = None
            elif self._rtk_lost_since is None:
                self._rtk_lost_since = now_s

            if obstacle_blocked:
                if self._blocked_since is None:
                    self._blocked_since = now_s
            else:
                self._blocked_since = None

            if (
                cfg.rtk_lost_timeout_s > 0.0
                and self._rtk_lost_since is not None
                and (now_s - self._rtk_lost_since) >= cfg.rtk_lost_timeout_s
            ):
                self._timed_out_reason = "rtk_lost"
                return self._emit(self._state, 0.0, 0.0)

            if (
                cfg.blocked_timeout_s > 0.0
                and self._blocked_since is not None
                and (now_s - self._blocked_since) >= cfg.blocked_timeout_s
            ):
                self._timed_out_reason = "blocked"
                return self._emit(self._state, 0.0, 0.0)

        if not rtk_ok:
            return self._emit(self._state, 0.0, 0.0)

        if self._awaiting_arrive_heading:
            return self._pivot_to_arrive_heading(current_heading_deg)

        wp = self._waypoints[self._index]
        dist = haversine_m(lat, lon, wp.lat, wp.lon)
        brg = bearing_deg(lat, lon, wp.lat, wp.lon)
        self._last_bearing_deg = brg
        self._last_distance_m = dist

        if dist <= cfg.arrival_radius_m:
            self._index += 1
            if self._index >= len(self._waypoints):
                if self._arrive_heading_deg is not None:
                    # Hold position at the final waypoint; pivot to the gate
                    # heading before reporting completed (Replay Route Phase 1).
                    self._index -= 1
                    self._awaiting_arrive_heading = True
                    return self._pivot_to_arrive_heading(current_heading_deg)
                self._completed = True
                return self._emit(NavState.ARRIVE, 0.0, 0.0)
            wp = self._waypoints[self._index]
            dist = haversine_m(lat, lon, wp.lat, wp.lon)
            brg = bearing_deg(lat, lon, wp.lat, wp.lon)
            self._last_bearing_deg = brg
            self._last_distance_m = dist
            self._state = NavState.ALIGN

        if current_heading_deg is None:
            self._last_heading_error_deg = 0.0
            return self._emit(self._state if self._state != NavState.IDLE else NavState.ALIGN, 0.0, 0.0)

        err_signed = _heading_error_deg(brg, current_heading_deg)
        err_abs = abs(err_signed)
        self._last_heading_error_deg = err_signed

        if self._state in (NavState.IDLE, NavState.ARRIVE):
            self._state = NavState.ALIGN

        if self._state == NavState.ALIGN:
            if err_abs <= cfg.align_threshold_deg:
                self._state = NavState.DRIVE
            else:
                yaw = self._pivot_yaw_for_error(err_signed)
                return self._emit(NavState.ALIGN, 0.0, yaw)

        # DRIVE state
        if err_abs > cfg.recovery_threshold_deg:
            self._state = NavState.ALIGN
            yaw = self._pivot_yaw_for_error(err_signed)
            return self._emit(NavState.ALIGN, 0.0, yaw)

        v_cmd = self._forward_v_for_distance(dist)
        # yaw_cmd for DRIVE is left to the imu compensator (returned as 0 here).
        return self._emit(NavState.DRIVE, v_cmd, 0.0)

    def _pivot_yaw_for_error(self, err_signed: float) -> float:
        """Pivot yaw command for a signed heading error.

        Both frames are clockwise-positive: ``bearing_deg`` is CW from north and
        the IMU heading is CW-positive (see ``OakImuReader.read``). A positive
        ``err_signed`` therefore means the bearing is clockwise of the current
        heading, so the robot must turn RIGHT, and ``mix_to_bytes`` turns right
        on a POSITIVE ``yaw_cmd``.

        (Until 2026-09-19 this returned ``-pivot`` for a positive error. That
        was a compensator for the reader's inverted heading, not a mixer fact.)
        """
        cfg = self._cfg
        pivot_max = float(cfg.pivot_yaw_cmd)
        pivot_min = min(float(getattr(cfg, "pivot_yaw_min", pivot_max)), pivot_max)
        full_err = max(1.0, float(getattr(cfg, "pivot_full_error_deg", 90.0)))
        # Proportional pivot with a floor (2026-09-19): full speed only for a
        # large error, slowing as the window approaches so the robot can stop
        # inside align_threshold_deg instead of overshooting into a limit cycle.
        magnitude = pivot_max * min(1.0, abs(err_signed) / full_err)
        magnitude = max(pivot_min, min(pivot_max, magnitude))
        return magnitude if err_signed > 0 else -magnitude

    def _pivot_to_arrive_heading(
        self, current_heading_deg: Optional[float]
    ) -> tuple[float, float, NavState]:
        """Pivot in place to face ``arrive_heading_deg`` at the final waypoint.

        Called once the last waypoint's ``arrival_radius_m`` has been reached
        with an ``arrive_heading_deg`` target configured, on every tick until
        the heading error is within ``arrive_heading_tolerance_deg`` -- at
        which point the mission completes with an (ARRIVE, 0.0, 0.0) emit,
        matching the no-``arrive_heading_deg`` completion shape.
        """
        cfg = self._cfg
        if current_heading_deg is None:
            self._last_heading_error_deg = 0.0
            return self._emit(NavState.ALIGN, 0.0, 0.0)
        err_signed = _heading_error_deg(self._arrive_heading_deg, current_heading_deg)
        self._last_heading_error_deg = err_signed
        if abs(err_signed) <= cfg.arrive_heading_tolerance_deg:
            self._awaiting_arrive_heading = False
            self._completed = True
            return self._emit(NavState.ARRIVE, 0.0, 0.0)
        yaw = self._pivot_yaw_for_error(err_signed)
        return self._emit(NavState.ALIGN, 0.0, yaw)

    def _emit(self, state: NavState, v_cmd: float, yaw_cmd: float) -> tuple[float, float, NavState]:
        self._state = state
        self._last_v_cmd = v_cmd
        self._last_yaw_cmd = yaw_cmd
        return v_cmd, yaw_cmd, state

    def _forward_v_for_distance(self, dist_m: float) -> float:
        """Distance-based forward speed profile, returned as a normalized float.

        Byte speeds from config are scaled by 127 to get normalized magnitudes.
        """
        cfg = self._cfg
        if dist_m <= cfg.arrival_radius_m:
            return 0.0
        hi = cfg.cruise_speed_byte / 127.0
        lo = cfg.approach_speed_byte / 127.0
        if cfg.slow_radius_m <= cfg.arrival_radius_m:
            return hi
        if dist_m <= cfg.slow_radius_m:
            frac = (dist_m - cfg.arrival_radius_m) / (
                cfg.slow_radius_m - cfg.arrival_radius_m
            )
            return max(lo, lo + (hi - lo) * frac)
        return hi

    def get_status(self) -> NavStatus:
        wp = self._waypoints[self._index] if self._index < len(self._waypoints) else None
        return NavStatus(
            active=not self._completed and len(self._waypoints) > 0,
            waypoint_index=self._index,
            waypoint_total=len(self._waypoints),
            waypoint_name=wp.name if wp else "",
            bearing_deg=self._last_bearing_deg,
            distance_m=self._last_distance_m,
            heading_error_deg=self._last_heading_error_deg,
            state=self._state.value,
            v_cmd=self._last_v_cmd,
            yaw_cmd=self._last_yaw_cmd,
            completed=self._completed,
            timed_out_reason=self._timed_out_reason,
        )
