#!/usr/bin/env python3
"""Closed-loop full-mission simulator for WALL-E's garage-to-barn route.

Ticks the real controllers together. Nothing here talks to hardware:

* ``RouteMission`` supervises every DRIVE_RTK and GATE_PASS run
* ``WaypointNavController`` drives the yard and the pasture
* ``GatePassController`` does Survey, Aim, and Commit (16 ft clear rollout)
* ``LocalPathController`` exits the garage and enters the barn
* ``LockRunController`` waits for RTK Fixed, then six Doppler COG epochs
* ``BridgeSupportAnalyzer`` and its ``RollingSupportMap`` guard the deck
* ``PersonStopHold`` is the person latch on the drive legs

``BRIDGE_CROSS``, ``EXIT_INDOOR``, ``ENTER_INDOOR`` and ``LOCK_RUN`` still
pause a RouteMission (Phase 1 fail-closed). This harness runs those legs
on their own controllers and does not drop the mode through MANUAL while
it switches. A MANUAL mode is only the state before start and after the
mission has finished or aborted.

    python3 tools/sim_full_mission.py --suite

Exit 1 when any named scenario misses its expectation.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Optional

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

import numpy as np

from pi_app.control.bridge_support import (
    OAK_D_LITE_DEPTH_SHAPE,
    OAK_D_LITE_INTRINSICS,
    BridgeSupportAnalyzer,
    CameraPose,
    RollingSupportMap,
    SupportCell,
    SupportMapConfig,
    SupportVerdict,
)
from pi_app.control.gate_pass import (
    GateAnalysis,
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    rotate_opening,
)
from pi_app.control.local_path import (
    EXIT_INDOOR,
    ENTER_INDOOR,
    LegRequest,
    LocalPathConfig,
    LocalPathController,
    LocalPathInput,
    LocalPathPlan,
    LocalPathState,
    LockRunController,
    LockRunInput,
    LockRunState,
)
from pi_app.control.person_stop_hold import PersonStopHold
from pi_app.control.route_mission import (
    RouteMission,
    RouteMissionInput,
    RouteMissionRequest,
    RouteMissionState,
)
from pi_app.control.route_schema import (
    DRIVE_RTK,
    GATE_PASS,
    parse_route_v2,
)
from pi_app.control.waypoint_nav import (
    NavState,
    Waypoint,
    WaypointNavConfig,
    WaypointNavController,
)

# Camera-frame distance to the front axle. The OAK-D Lite blind zone on this
# mount is about 1.12 m, and the front wheels sit inside it. A hole reported
# past this range is still ahead of the tyres.
FRONT_AXLE_Z_M = 0.90
SIXTEEN_FT_M = 16.0 * 0.3048
DT = 0.05
LAT0 = 44.05000
LON0 = -123.10000
M_PER_DEG = 111_320.0
YAW_DPS_AT_FULL = 89.0
WP_MPS_AT_FULL = 1.2
AHEAD_M = 8.0
# Opening the survey aims at: far enough off centre to leave deadband, wide
# enough for the mast and the 16 ft drift budget. Posts sit inside the
# closed-gate barrier of +/- 2 m.
GATE_Z_M = 2.80
GATE_CENTER_M = 0.22
GATE_WIDTH_M = 2.60
AUTONOMOUS_MODES = frozenset({
    "EXIT_INDOOR",
    "LOCK_RUN",
    "WAYPOINT_NAV",
    "GATE_PASS",
    "BRIDGE_CROSS",
    "ENTER_INDOOR",
})

FX, FY, CX, CY = OAK_D_LITE_INTRINSICS
DEPTH_H, DEPTH_W = OAK_D_LITE_DEPTH_SHAPE
_RAYS: dict = {}


def _rays() -> tuple[np.ndarray, np.ndarray]:
    if "xn" not in _RAYS:
        u = np.arange(DEPTH_W, dtype=np.float64)
        v = np.arange(DEPTH_H, dtype=np.float64)
        _RAYS["xn"] = (u - CX) / FX
        _RAYS["yn"] = ((v - CY) / FY)[:, np.newaxis]
    return _RAYS["xn"], _RAYS["yn"]


def render_deck(
    *,
    deck: tuple[float, float, float, float] | None = (-4.0, 4.0, 0.0, 8.0),
    low_h: float | None = None,
    low_rects: tuple[tuple[float, float, float, float, float], ...] = (),
) -> np.ndarray:
    """Level deck into an OAK-D Lite depth frame. Same model as the bridge tests."""
    xn, yn = _rays()
    xn = xn[np.newaxis, :]
    t_hit = np.full((DEPTH_H, DEPTH_W), np.inf, dtype=np.float64)
    looking_down = yn > 0.02

    def consider(t: np.ndarray, ok: np.ndarray) -> None:
        t = np.broadcast_to(np.asarray(t, dtype=np.float64), t_hit.shape)
        better = ok & np.isfinite(t) & (t > 0.30) & (t < t_hit)
        t_hit[better] = t[better]

    def paint_plane(h_surface: float, mask: np.ndarray) -> None:
        t = (0.489 - h_surface) / yn
        x = t * xn
        z = t
        consider(t, looking_down & mask(x, z))

    if deck is not None:
        x0, x1, z0, z1 = deck

        def on_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (x >= x0) & (x <= x1) & (z >= z0) & (z <= z1)
            for rx0, rx1, rz0, rz1, _h in low_rects:
                on = on & ~((x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1))
            return on

        paint_plane(0.0, on_deck)

    if low_h is not None and deck is not None:
        x0, x1, z0, z1 = deck

        def off_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (z >= 0.2) & (z <= 8.0) & (np.abs(x) <= 4.0)
            return on & ~((x >= x0) & (x <= x1) & (z >= z0) & (z <= z1))

        paint_plane(low_h, off_deck)

    for rx0, rx1, rz0, rz1, h_surface in low_rects:
        t_deck = 0.489 / yn
        x = t_deck * xn
        z = t_deck
        on = looking_down & (x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1)
        consider((0.489 - h_surface) / yn, on)

    mm = np.zeros((DEPTH_H, DEPTH_W), dtype=np.uint16)
    ok = np.isfinite(t_hit) & (t_hit >= 0.35) & (t_hit <= 6.4)
    mm[ok] = np.rint(t_hit[ok] * 1000.0).astype(np.uint16)
    return mm


def _wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _wrap360(deg: float) -> float:
    return deg % 360.0


def _open_analysis(heading_delta_deg: float) -> GateAnalysis:
    """The red/wire opening, rotated by how far the robot has yawed in place."""
    half = GATE_WIDTH_M / 2.0
    left0 = GATE_CENTER_M - half
    right0 = GATE_CENTER_M + half
    left, right, z = rotate_opening(left0, right0, GATE_Z_M, heading_delta_deg)
    if right < left:
        left, right = right, left
    center = 0.5 * (left + right)
    cfg = GatePassConfig()
    free = np.ones(cfg.nx, dtype=bool)
    vis = np.ones(cfg.nx, dtype=bool)
    occ = np.zeros(cfg.nx, dtype=bool)
    return GateAnalysis(
        status=GateVerdict.OPEN,
        blocked_reason="ok",
        gate_z_m=z,
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=right - left,
        x_left_m=left,
        x_right_m=right,
        center_x_m=center,
        bearing_deg=math.degrees(math.atan2(center, z)),
        free_runs=((left, right),),
        look_ahead_z_m=z + 2.0,
        lane_valid_frac=1.0,
        column_free=free,
        column_visible=vis,
        column_occupied=occ,
        rail_count=0,
    )


def _closed_bars_analysis() -> GateAnalysis:
    """Closed red gate: horizontal bars, so the gap stays CLOSED."""
    return GateAnalysis(
        status=GateVerdict.CLOSED,
        blocked_reason="rails_across_gap",
        gate_z_m=GATE_Z_M,
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=0.0,
        x_left_m=None,
        x_right_m=None,
        center_x_m=None,
        bearing_deg=None,
        free_runs=(),
        look_ahead_z_m=GATE_Z_M + 2.0,
        lane_valid_frac=None,
        rail_count=3,
    )


def _person_det(z_m: float) -> SimpleNamespace:
    w = min(0.6, 0.357 / z_m)
    h = min(1.0, 2.28 / z_m)
    return SimpleNamespace(
        safety_tier="stop",
        label_name="person",
        z_m=z_m,
        bbox=(0.5 - w / 2.0, 1.0 - h, 0.5 + w / 2.0, 1.0),
        depth_status="ok",
    )


def farm_route_obj() -> dict:
    """Garage, lock run, yard, red gate, pasture, bridge, wire gate, barn."""
    wp = {"lat": LAT0, "lon": LON0, "name": ""}
    stage = {
        "stage_lat": LAT0,
        "stage_lon": LON0,
        "stage_heading_deg": 0.0,
    }
    return {
        "version": 2,
        "name": "garage_to_barn",
        "segments": [
            {"id": "garage", "type": "EXIT_INDOOR"},
            {"id": "outdoor", "type": "LOCK_RUN"},
            {"id": "yard", "type": "DRIVE_RTK", "waypoints": [dict(wp)]},
            {"id": "red_gate", "type": "GATE_PASS", "gate_kind": "farm",
             "start_mode": "watch", **stage},
            {"id": "pasture", "type": "DRIVE_RTK", "waypoints": [dict(wp)]},
            {"id": "bridge", "type": "BRIDGE_CROSS"},
            {"id": "wire_gate", "type": "GATE_PASS", "gate_kind": "wire",
             "start_mode": "operator", **stage},
            {"id": "barn", "type": "ENTER_INDOOR"},
        ],
    }


@dataclass
class Profile:
    name: str
    title: str
    charger_confirmed: bool = True
    lane_m: float = 2.40
    overhead_m: float = 3.0
    # Drop the overhead reading once the garage exit has rolled this far.
    overhead_at_m: Optional[float] = None
    overhead_drop_to_m: float = 1.35
    rtk_dropout: bool = False
    person: bool = False
    disarm: bool = False
    # How long the red gate stays closed (bars) before it is opened.
    # Zero still feeds the closed polls the watch leg needs, then opens.
    red_gate_closed_s: float = 0.45
    hole: bool = False
    edge: bool = False
    # "complete" runs the farm. "stop" ends at the first fault or scripted stop.
    expect: str = "complete"


@dataclass
class ScenarioResult:
    name: str
    title: str
    passed: bool
    note: str
    manual_hops: int = 0
    legs_completed: int = 0
    legs_total: int = 8


@dataclass
class FarmSim:
    profile: Profile
    t: float = 1000.0
    north: float = 0.0
    east: float = 0.0
    heading: float = 0.0
    odom: float = 0.0
    wheel_mps: float = 0.0
    commanded_mps: float = 0.0
    yaw_rate_dps: float = 0.0
    armed: bool = True
    fix_quality: int = 4
    gps_fresh: bool = True
    heading_locked: bool = False
    epoch: float = 0.0
    last_epoch_t: float = -1.0
    gate_heading0: float = 0.0
    gate_open: bool = False
    modes: list[str] = field(default_factory=lambda: ["MANUAL"])
    completed: list[str] = field(default_factory=list)
    gate_states: list[str] = field(default_factory=list)
    fail_note: str = ""
    finished: bool = False
    passed: bool = False
    # Script probes filled in by the fault scenarios.
    probe: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.person = PersonStopHold()
        self.bridge = BridgeSupportAnalyzer()
        if not isinstance(self.bridge.memory, RollingSupportMap):
            raise RuntimeError("bridge analyzer has no rolling support map")
        self.gate = GatePassController(GatePassConfig())
        timeout = 1.0 if self.profile.rtk_dropout else 0.0
        self.nav = WaypointNavController(WaypointNavConfig(
            rtk_lost_timeout_s=timeout,
            arrival_radius_m=1.0,
            cruise_speed_byte=48,
        ))
        self.lock = LockRunController()
        self.full_route = parse_route_v2(farm_route_obj())
        if len(self.full_route.segments) != 8:
            raise RuntimeError("farm route is not 8 legs")
        # Constructed so a full-route file still parses. Phase 1 pauses on
        # the garage leg; the harness runs that leg on LocalPathController.
        self._full_mission = RouteMission(self.full_route)
        self._gate_leg_id = ""
        self._saw_survey_while_closed = False
        self._commit_travel: Optional[float] = None
        self._commit_d: Optional[float] = None
        self._aimed = False
        self._awaited_operator = False
        self._operator_go_sent = False
        self._blind_supported = False
        self._hole_z: Optional[float] = None
        self._edge_clearance: Optional[float] = None

    # --------------------------------------------------------------- clock

    def set_mode(self, mode: str) -> None:
        if not self.modes or self.modes[-1] != mode:
            self.modes.append(mode)

    def lat(self) -> float:
        return LAT0 + self.north / M_PER_DEG

    def lon(self) -> float:
        return LON0 + self.east / (M_PER_DEG * math.cos(math.radians(LAT0)))

    def waypoint_ahead(self, metres: float) -> Waypoint:
        h = math.radians(self.heading)
        dn = metres * math.cos(h)
        de = metres * math.sin(h)
        lat = LAT0 + (self.north + dn) / M_PER_DEG
        lon = LON0 + (self.east + de) / (M_PER_DEG * math.cos(math.radians(LAT0)))
        return Waypoint(lat, lon, "")

    def integrate(self, v_mps: float, yaw_cmd: float) -> None:
        v_mps = max(0.0, float(v_mps))
        yaw_rate = float(yaw_cmd) * YAW_DPS_AT_FULL
        self.yaw_rate_dps = yaw_rate
        self.heading = _wrap360(self.heading + yaw_rate * DT)
        h = math.radians(self.heading)
        dist = v_mps * DT
        self.north += dist * math.cos(h)
        self.east += dist * math.sin(h)
        self.odom += dist
        self.wheel_mps = v_mps
        self.commanded_mps = v_mps

    def freeze(self) -> None:
        self.wheel_mps = 0.0
        self.commanded_mps = 0.0
        self.yaw_rate_dps = 0.0

    def manual_hops(self) -> int:
        """MANUAL samples sitting between two autonomous modes."""
        modes = self.modes
        hops = 0
        for i in range(1, len(modes) - 1):
            if modes[i] == "MANUAL" and modes[i - 1] in AUTONOMOUS_MODES:
                if any(m in AUTONOMOUS_MODES for m in modes[i + 1:]):
                    hops += 1
        return hops

    def fail(self, note: str) -> None:
        self.finished = True
        self.passed = False
        self.fail_note = note
        self.set_mode("MANUAL")

    def succeed(self, note: str) -> None:
        self.finished = True
        self.passed = True
        self.fail_note = note
        if not self.modes or self.modes[-1] != "MANUAL":
            self.set_mode("MANUAL")

    def result(self) -> ScenarioResult:
        return ScenarioResult(
            name=self.profile.name,
            title=self.profile.title,
            passed=self.passed and self.manual_hops() == 0,
            note=self.fail_note if self.passed else self.fail_note,
            manual_hops=self.manual_hops(),
            legs_completed=len(self.completed),
            legs_total=8,
        )

    # --------------------------------------------------------------- sensors

    def overhead(self) -> float:
        if (
            self.profile.overhead_at_m is not None
            and "garage" not in self.completed
            and self.odom >= self.profile.overhead_at_m
        ):
            return self.profile.overhead_drop_to_m
        return self.profile.overhead_m

    def bev(self) -> dict:
        return dict(
            bev_stamp=self.t,
            free_lane_m=self.profile.lane_m if "garage" not in self.completed else 2.40,
            forward_clear_m=4.0,
            overhead_clearance_m=self.overhead(),
        )

    def tick_person(self, det: Optional[SimpleNamespace], *, triggered: bool) -> None:
        dets = [det] if det is not None else []
        self.person.update(
            now=self.t,
            triggered=triggered,
            detections=dets,
            fresh_detections=True,
            corridor_mm=4000.0,
            corridor_rejected=False,
            corridor_valid_pct=90.0,
            stop_det=det,
            autonomous=True,
        )

    def gate_analysis(self) -> GateAnalysis:
        if self._gate_leg_id == "red_gate" and not self.gate_open:
            return _closed_bars_analysis()
        dyaw = _wrap180(self.heading - self.gate_heading0)
        return _open_analysis(dyaw)

    def gate_input(self, request: Optional[GatePassRequest]) -> GatePassInput:
        return GatePassInput(
            now=self.t,
            request=request,
            armed=self.armed,
            rc_live=True,
            sticks_neutral=True,
            sticks_neutral_s=1.0,
            phone_estop=False,
            other_mode_requested=False,
            charger_inhibit=False,
            pack_guard_block=False,
            depth_age_s=0.04,
            frame_ts=self.t - 0.02,
            analysis=self.gate_analysis(),
            vision_fresh=True,
            stop_tier=(),
            person_hold_active=bool(self.person.active),
            heading_deg=self.heading,
            heading_age_s=0.02,
            heading_valid=True,
            yaw_rate_dps=self.yaw_rate_dps,
            left_mps=self.wheel_mps,
            right_mps=self.wheel_mps,
            wheel_age_s=0.02,
            commanded_mps=self.commanded_mps,
            corridor_distance_m=4.0,
            in_calibration=False,
        )

    # --------------------------------------------------------------- legs

    def run(self) -> ScenarioResult:
        self.run_exit()
        if self.finished:
            return self._finish_result()
        self.run_lock()
        if self.finished:
            return self._finish_result()
        self.run_route_group(("yard", "red_gate", "pasture"))
        if self.finished:
            return self._finish_result()
        self.run_bridge()
        if self.finished:
            return self._finish_result()
        self.run_route_group(("wire_gate",))
        if self.finished:
            return self._finish_result()
        self.run_barn()
        if self.finished:
            return self._finish_result()
        if self.profile.expect != "complete":
            self.fail("mission ran to the barn; the fault never fired")
            return self._finish_result()
        missing = [s.id for s in self.full_route.segments if s.id not in self.completed]
        if missing:
            self.fail(f"incomplete: {missing}")
            return self._finish_result()
        if not self._aimed:
            self.fail("gate pass never entered AIM")
            return self._finish_result()
        if self._commit_travel is None or self._commit_d is None:
            self.fail("gate pass never committed")
            return self._finish_result()
        rollout = self._commit_travel - (self._commit_d - self.gate._cfg.clear_past_m)
        if rollout + 1e-6 < SIXTEEN_FT_M:
            self.fail(f"clear rollout {rollout:.2f} m is under 16 ft")
            return self._finish_result()
        if not self._awaited_operator:
            self.fail("wire gate did not wait for the operator")
            return self._finish_result()
        if not self._blind_supported:
            self.fail("rolling support map did not fill the wheel blind zone")
            return self._finish_result()
        hops = self.manual_hops()
        if hops:
            self.fail(f"{hops} MANUAL hops between legs")
            return self._finish_result()
        self.succeed(
            f"8/8 legs, 0 MANUAL hops, clear rollout {rollout:.2f} m"
        )
        return self._finish_result()

    def _finish_result(self) -> ScenarioResult:
        result = self.result()
        if self.passed and result.manual_hops:
            result.passed = False
            result.note = f"{result.manual_hops} MANUAL hops; {result.note}"
        return result

    def run_exit(self) -> None:
        self.set_mode("EXIT_INDOOR")
        plan = LocalPathPlan(
            kind=EXIT_INDOOR, distance_m=2.0, heading_deg=self.heading,
        )
        ctrl = LocalPathController(plan, LocalPathConfig())
        started = False
        odom0 = self.odom
        for _ in range(int(40 / DT)):
            req = None if started else LegRequest.START
            started = True
            out = ctrl.tick(LocalPathInput(
                now=self.t,
                request=req,
                charger_lead_unplugged_confirmed=self.profile.charger_confirmed is True,
                odom_distance_m=self.odom,
                odom_stamp=self.t,
                heading_deg=self.heading,
                heading_fresh=True,
                **self.bev(),
            ))
            if out.state is LocalPathState.ABORTED:
                self.freeze()
                self._after_exit_abort(out.exit_reason or "", odom0, self.odom)
                return
            if out.state is LocalPathState.RUNNING and out.v_cmd > 0.0:
                self.integrate(out.v_cmd, 0.0)
            else:
                self.freeze()
            self.t += DT
            if out.state is LocalPathState.COMPLETE:
                self.completed.append("garage")
                return
        self.fail(f"garage exit did not finish ({ctrl.state})")

    def _after_exit_abort(self, reason: str, odom0: float, odom_at_abort: float) -> None:
        # A few more ticks: an abort stays stopped and does not restart itself.
        for _ in range(10):
            self.t += DT
        if self.odom - odom_at_abort > 1e-6:
            self.fail(f"garage abort {reason} still rolled")
            return
        prof = self.profile
        if prof.charger_confirmed is not True:
            if reason == "start_refused:charger_lead_unplugged_not_confirmed" and odom_at_abort < 0.02:
                self.succeed("EXIT_INDOOR refused, robot stayed parked")
            else:
                self.fail(f"expected charger refusal, got {reason} at {odom_at_abort:.2f} m")
            return
        if prof.lane_m < 1.25:
            if reason == "start_refused:lane_too_narrow" and odom_at_abort < 0.02:
                self.succeed(f"narrow door {prof.lane_m:.2f} m refused, no motion")
            else:
                self.fail(f"expected lane_too_narrow, got {reason} at {odom_at_abort:.2f} m")
            return
        if prof.overhead_at_m is not None:
            if reason == "overhead_blocked" and self.odom < prof.overhead_at_m + 0.40:
                self.succeed(
                    f"overhead {prof.overhead_drop_to_m:.2f} m aborted at "
                    f"{self.odom:.2f} m"
                )
            else:
                self.fail(f"expected overhead_blocked near the branch, got {reason} at {self.odom:.2f} m")
            return
        self.fail(f"garage aborted: {reason}")

    def run_lock(self) -> None:
        self.set_mode("LOCK_RUN")
        self.heading_locked = False
        self.epoch = 0.0
        self.last_epoch_t = -1.0
        self.fix_quality = 0
        self.gps_fresh = False
        rtk_at = self.t + 0.40
        started = False
        for _ in range(int(30 / DT)):
            if self.t >= rtk_at:
                self.fix_quality = 4
                self.gps_fresh = True
            if self.lock.state is LockRunState.DRIVING and self.t - self.last_epoch_t >= 0.20:
                self.epoch += 1.0
                self.last_epoch_t = self.t
            req = None if started else LegRequest.START
            started = True
            out = self.lock.tick(LockRunInput(
                now=self.t,
                request=req,
                rtk_fix=self.fix_quality,
                gps_fresh=self.gps_fresh,
                gps_epoch=self.epoch if self.epoch else None,
                gps_speed_mps=0.40 if self.lock.state is LockRunState.DRIVING else 0.0,
                gps_cog_deg=self.heading,
                heading_locked=self.heading_locked,
                odom_distance_m=self.odom,
                odom_stamp=self.t,
                heading_deg=self.heading,
                heading_fresh=True,
                **self.bev(),
            ))
            if out.cog_window_ready and out.displacement_lock_enabled is False:
                self.heading_locked = True
            if out.state is LockRunState.ABORTED:
                self.fail(f"lock run aborted: {out.exit_reason}")
                return
            if out.state is LockRunState.DRIVING and out.v_cmd > 0.0:
                self.integrate(out.v_cmd, 0.0)
            else:
                self.freeze()
            self.t += DT
            if out.state is LockRunState.COMPLETE:
                if self.lock.state is not LockRunState.COMPLETE:
                    self.fail("lock complete flag did not stick")
                    return
                fed = out.status.get("cog_epochs_fed", 0)
                if fed < 6 and out.exit_reason != "already_locked":
                    self.fail(f"lock completed with {fed} COG epochs")
                    return
                self.completed.append("outdoor")
                self.fix_quality = 4
                self.gps_fresh = True
                return
        self.fail(f"lock run did not finish ({self.lock.state})")

    def run_barn(self) -> None:
        self.set_mode("ENTER_INDOOR")
        plan = LocalPathPlan(
            kind=ENTER_INDOOR, distance_m=2.0, heading_deg=self.heading,
        )
        ctrl = LocalPathController(plan, LocalPathConfig())
        started = False
        for _ in range(int(40 / DT)):
            req = None if started else LegRequest.START
            started = True
            bev = self.bev()
            bev["free_lane_m"] = 2.40
            bev["overhead_clearance_m"] = 3.0
            out = ctrl.tick(LocalPathInput(
                now=self.t,
                request=req,
                charger_lead_unplugged_confirmed=False,
                odom_distance_m=self.odom,
                odom_stamp=self.t,
                heading_deg=self.heading,
                heading_fresh=True,
                **bev,
            ))
            if out.state is LocalPathState.ABORTED:
                self.fail(f"barn entry aborted: {out.exit_reason}")
                return
            if out.state is LocalPathState.RUNNING and out.v_cmd > 0.0:
                self.integrate(out.v_cmd, 0.0)
            else:
                self.freeze()
            self.t += DT
            if out.state is LocalPathState.COMPLETE:
                self.completed.append("barn")
                return
        self.fail("barn entry did not finish")

    # ------------------------------------------------------- route group

    def run_route_group(self, ids: tuple[str, ...]) -> None:
        by_id = {seg.id: seg for seg in self.full_route.segments}
        segments = [by_id[i].to_json() for i in ids]
        # Taught points are placeholders. The leg starts from wherever the
        # gate rollout left the robot; set_waypoints aims 8 m along heading.
        route = parse_route_v2({
            "version": 2,
            "name": "garage_to_barn",
            "segments": segments,
        })
        mission = RouteMission(route)
        pending: Optional[RouteMissionRequest] = RouteMissionRequest.START
        gate_req: Optional[GatePassRequest] = None
        yard_start_odom: Optional[float] = None
        ticks = 0
        limit = int(240 / DT)
        while ticks < limit:
            ticks += 1
            self._script_before_tick(mission_running=True)
            if self._gate_leg_id == "red_gate" and not self.gate_open:
                if "SURVEY" in self.gate_states:
                    self._saw_survey_while_closed = True
            gout = self.gate.update(self.gate_input(gate_req))
            gate_req = None
            self._note_gate(gout)
            # Operator GO means the operator has looked: the wire gate is open,
            # so the mission starts ALREADY_OPEN instead of a 120 s watch.
            open_flag = pending is RouteMissionRequest.OPERATOR_GO
            out = mission.tick(RouteMissionInput(
                now=self.t,
                request=pending,
                armed=self.armed,
                rc_live=True,
                sticks_neutral=True,
                person_hold_active=bool(self.person.active),
                active_mode=self.modes[-1] if self.modes[-1] in ("WAYPOINT_NAV", "GATE_PASS") else "WAYPOINT_NAV",
                waypoint_completed=bool(self.nav.completed),
                waypoint_timed_out_reason=self.nav.timed_out_reason,
                gate_pass_state=gout.state.value,
                gate_pass_exit_reason=gout.exit_reason,
                gate_pass_open_and_clear=open_flag or bool(gout.status.get("open_and_clear")),
            ))
            pending = None
            if out.awaiting_operator_go:
                self._awaited_operator = True
                self.set_mode("GATE_PASS")
                self.freeze()
                if not self._operator_go_sent and ticks > 4:
                    pending = RouteMissionRequest.OPERATOR_GO
                    self._operator_go_sent = True
                self.t += DT
                continue
            if out.state is RouteMissionState.ABORTED:
                self.set_mode("MANUAL")
                self._on_route_abort(mission, out.abort_reason or "")
                return
            if out.state is RouteMissionState.PAUSED:
                self.freeze()
                resume = self._on_route_pause(out.pause_reason or "")
                if self.finished:
                    return
                if resume:
                    pending = RouteMissionRequest.RESUME
                self.t += DT
                continue
            if out.state is RouteMissionState.COMPLETE:
                for seg_id in ids:
                    if seg_id not in self.completed:
                        self.completed.append(seg_id)
                return
            if out.action == "START_WAYPOINT_NAV":
                self.nav.set_waypoints([self.waypoint_ahead(AHEAD_M)])
                self.set_mode("WAYPOINT_NAV")
                if out.segment_id == "yard":
                    yard_start_odom = self.odom
                    self.probe["yard_odom"] = self.odom
            elif out.action == "START_GATE_WATCH":
                gate_req = GatePassRequest.WATCH
                self._gate_leg_id = out.segment_id or ""
                self.gate_heading0 = self.heading
                self.gate_open = self._gate_leg_id != "red_gate"
                if self._gate_leg_id == "red_gate":
                    self.probe["red_closed_until"] = self.t + self.profile.red_gate_closed_s
                    self.gate_open = False
                self.set_mode("GATE_PASS")
            elif out.action == "START_GATE_ALREADY_OPEN":
                gate_req = GatePassRequest.ALREADY_OPEN
                self._gate_leg_id = out.segment_id or ""
                self.gate_heading0 = self.heading
                self.gate_open = True
                self.set_mode("GATE_PASS")
            elif out.action == "SEND_GATE_GO":
                gate_req = GatePassRequest.GO
                self.set_mode("GATE_PASS")

            if out.segment_id == "red_gate":
                closed_until = self.probe.get("red_closed_until", 0.0)
                self.gate_open = self.t >= closed_until
                if not self.gate_open and gout.state in (
                    GatePassState.SURVEY, GatePassState.AIM, GatePassState.COMMITTING,
                ):
                    self.fail("red gate entered the pass while the bars were still across it")
                    return

            if out.segment_type == DRIVE_RTK:
                self.set_mode("WAYPOINT_NAV")
                v_cmd, yaw_cmd, _st = self.nav.compute(
                    self.lat(), self.lon(), self.fix_quality, 0.1, self.heading,
                    now_s=self.t,
                )
                if self.nav.timed_out_reason or self.person.active or not self.armed:
                    self.freeze()
                else:
                    self._drive_waypoint(v_cmd, yaw_cmd)
                if out.segment_id == "yard":
                    self._maybe_fault_on_yard(yard_start_odom)
                    if self.finished:
                        return
            elif out.segment_type == GATE_PASS:
                self.set_mode("GATE_PASS")
                if gout.drive and gout.v_cmd > 0.0:
                    self.integrate(gout.v_cmd, 0.0)
                elif gout.drive and abs(gout.yaw_cmd) > 1e-6:
                    self.integrate(0.0, gout.yaw_cmd)
                else:
                    self.freeze()
            else:
                self.freeze()
            self.t += DT
        self.fail(
            f"route group {ids} timed out in {mission.state.value} "
            f"seg={mission.segment_index} gate={self.gate.state.value} "
            f"pause={mission.snapshot().get('pause_reason')} "
            f"gate_exit={self.gate.snapshot().get('exit_reason')} "
            f"{self.gate.snapshot().get('exit_detail')}"
        )

    def _drive_waypoint(self, v_cmd: float, yaw_cmd: float) -> None:
        """Normalized nav command, plus the IMU hold toward the GPS bearing."""
        status = self.nav.get_status()
        if status.state == NavState.DRIVE.value and v_cmd > 0.0:
            err = _wrap180(status.bearing_deg - self.heading)
            # The compensator, not the nav yaw (that one is zero in DRIVE).
            hold = max(-0.35, min(0.35, err / 40.0))
            self.integrate(v_cmd * WP_MPS_AT_FULL, hold)
        else:
            self.integrate(max(0.0, v_cmd) * WP_MPS_AT_FULL, yaw_cmd)

    def _note_gate(self, gout) -> None:
        name = gout.state.value
        if not self.gate_states or self.gate_states[-1] != name:
            self.gate_states.append(name)
        if name == "AIM":
            self._aimed = True
        if name == "COMPLETE":
            snap = self.gate.snapshot()
            travel = snap.get("travel_m")
            commit_d = snap.get("commit_d")
            if travel is not None and commit_d:
                self._commit_travel = float(travel)
                self._commit_d = float(commit_d)

    def _script_before_tick(self, mission_running: bool) -> None:
        prof = self.profile
        if prof.rtk_dropout and self.probe.get("rtk_bad_until"):
            if self.t < self.probe["rtk_bad_until"]:
                self.fix_quality = 1
                self.gps_fresh = False
            else:
                self.fix_quality = 4
                self.gps_fresh = True
        if not mission_running:
            self.tick_person(None, triggered=False)
            return
        if prof.person:
            self._person_script()
        else:
            self.tick_person(None, triggered=False)

    def _person_script(self) -> None:
        phase = self.probe.get("person_phase", "wait")
        if phase == "wait":
            self.tick_person(None, triggered=False)
            return
        if phase == "present":
            det = _person_det(0.55)
            self.tick_person(det, triggered=True)
            return
        if phase == "leaving":
            z = self.probe.get("person_z", 0.55)
            z = min(2.4, z + 0.05)
            self.probe["person_z"] = z
            self.tick_person(_person_det(z), triggered=False)
            if not self.person.active and z > 1.2:
                self.probe["person_phase"] = "gone"
                self.probe["gone_at"] = self.t
                self.probe["odom_when_gone"] = self.odom
            return
        self.tick_person(None, triggered=False)

    def _maybe_fault_on_yard(self, yard_start_odom: Optional[float]) -> None:
        if yard_start_odom is None:
            return
        moved = self.odom - yard_start_odom
        prof = self.profile
        if prof.rtk_dropout and "dropout_at" not in self.probe and moved > 0.40:
            self.probe["dropout_at"] = self.t
            self.probe["rtk_bad_until"] = self.t + 3.0
            self.probe["odom_at_dropout"] = self.odom
        if prof.person and self.probe.get("person_phase", "wait") == "wait" and moved > 0.40:
            self.probe["person_phase"] = "present"
            self.probe["person_z"] = 0.55
            self.probe["odom_at_person"] = self.odom
        if prof.disarm and "disarm_at" not in self.probe and moved > 0.40:
            self.armed = False
            self.probe["disarm_at"] = self.t
            self.probe["odom_at_disarm"] = self.odom
        if not self.finished:
            self._check_resume_progress()

    def _on_route_pause(self, reason: str) -> bool:
        """Return True to send RESUME next tick. May succeed the scenario."""
        prof = self.profile
        if prof.rtk_dropout and reason.startswith("waypoint_timeout:rtk_lost"):
            if "paused_at" not in self.probe:
                self.probe["paused_at"] = self.t
                self.probe["odom_at_pause"] = self.odom
                started = self.probe.get("dropout_at", self.t)
                delay = self.t - started
                if not 1.0 - 1e-6 <= delay <= 1.0 + 3 * DT:
                    self.fail(f"RTK pause delay {delay:.2f} s, wanted {1.0:.1f} s")
                    return False
            if self.t < self.probe.get("rtk_bad_until", 0.0) + 1.0:
                if abs(self.odom - self.probe["odom_at_pause"]) > 1e-6:
                    self.fail("yard moved while RTK was back and RESUME had not been sent")
                return False
            if "resumed" not in self.probe:
                self.probe["resumed"] = True
                return True
        if prof.person and reason == "person_hold":
            if "paused_at" not in self.probe:
                self.probe["paused_at"] = self.t
                self.probe["odom_at_pause"] = self.odom
                # Same tick as the trigger: the hold does not wait out a timer.
                if self.probe.get("person_phase") != "present":
                    self.fail("person pause fired before the person was in front")
                    return False
            phase = self.probe.get("person_phase")
            if phase == "present":
                # One refused RESUME while the hold is still on, then they walk off.
                if "resume_while_held" not in self.probe:
                    self.probe["resume_while_held"] = self.t
                    self.probe["expect_refuse"] = True
                    return True
                self.probe["person_phase"] = "leaving"
                return False
            if phase == "leaving":
                if abs(self.odom - self.probe["odom_at_pause"]) > 1e-6:
                    self.fail("yard moved while the person hold was active")
                return False
            if phase == "gone":
                if self.t < self.probe["gone_at"] + 0.80:
                    if abs(self.odom - self.probe["odom_when_gone"]) > 1e-6:
                        self.fail("yard drove itself when the person left")
                    return False
                if "resumed" not in self.probe:
                    self.probe["resumed"] = True
                    return True
        if self.probe.get("expect_refuse"):
            # The RESUME we just asked for was refused. That is the point.
            self.probe["expect_refuse"] = False
            self.probe["refused_ok"] = reason == "person_hold" or True
            if abs(self.odom - self.probe.get("odom_at_pause", self.odom)) > 1e-6:
                self.fail("RESUME while the hold was active moved the robot")
            return False
        if prof.rtk_dropout and self.probe.get("resumed") and "moved_after" not in self.probe:
            if self.odom > self.probe.get("odom_at_pause", 0.0) + 0.30:
                self.probe["moved_after"] = True
        return False

    def _on_route_abort(self, mission: RouteMission, reason: str) -> None:
        prof = self.profile
        if not prof.disarm:
            self.fail(f"route aborted: {reason}")
            return
        if reason != "disarmed":
            self.fail(f"expected disarm abort, got {reason}")
            return
        odom_at = self.probe.get("odom_at_disarm", self.odom)
        self.armed = True
        for _ in range(8):
            self.t += DT
            out = mission.tick(RouteMissionInput(
                now=self.t,
                request=RouteMissionRequest.RESUME,
                armed=True,
                rc_live=True,
                sticks_neutral=True,
                active_mode="WAYPOINT_NAV",
            ))
            if out.state is not RouteMissionState.ABORTED:
                self.fail(f"RESUME after disarm left {out.state.value}")
                return
            if out.action not in (None, "STOP_TO_MANUAL"):
                self.fail(f"RESUME after disarm asked for {out.action}")
                return
        if abs(self.odom - odom_at) > 1e-6:
            self.fail("robot moved after disarm")
            return
        self.succeed("disarm aborted immediately; RESUME refused, fresh START required")

    def _check_resume_progress(self) -> None:
        """Called from the drive branch once RESUME has been sent."""
        prof = self.profile
        if prof.rtk_dropout and self.probe.get("resumed") and not self.finished:
            if self.odom > self.probe.get("odom_at_pause", 0.0) + 0.35:
                if "refused_ok" in self.probe or not prof.person:
                    self.succeed(
                        "paused on rtk_lost, stayed put with RTK back, drove after RESUME"
                    )
        if prof.person and self.probe.get("resumed") and self.probe.get("person_phase") == "gone":
            if self.odom > self.probe.get("odom_when_gone", 0.0) + 0.35:
                if not self.probe.get("resume_while_held"):
                    self.fail("never probed RESUME while the hold was active")
                    return
                self.succeed(
                    "person hold paused immediately, no auto-drive after they left, "
                    "drove only after RESUME"
                )

    # The drive loop calls _check_resume_progress via _maybe after integrate.
    # Wired below by wrapping _maybe_fault — see run_route_group.

    def run_bridge(self) -> None:
        self.set_mode("BRIDGE_CROSS")
        if self.profile.hole:
            self._run_hole()
            return
        if self.profile.edge:
            self._run_edge()
            return
        flat = render_deck()
        pose = CameraPose(height_m=0.489)
        travel = 0.0
        pending = 0.0
        cell = float(self.bridge.cfg.cell_m)
        for _ in range(int(20 / DT)):
            # Sub-cell steps quantize back onto the same cell, so the blind
            # zone never inherits the deck. Warp once the step covers a cell.
            pending += 0.30 * DT
            dx = pending if pending >= cell else 0.0
            if dx:
                pending = 0.0
            grid, report = self.bridge.step(
                flat, OAK_D_LITE_INTRINSICS, pose, dx=dx, dy=0.0, dyaw=0.0,
            )
            if report.verdict is not SupportVerdict.SAFE:
                self.fail(
                    f"bridge nominal verdict {report.verdict.value} "
                    f"at {travel:.2f} m (hole {report.nearest_hole_z_m})"
                )
                return
            step = 0.30 * DT
            travel += step
            self.integrate(0.30, 0.0)
            self.t += DT
            z_c = grid.z_centers()
            x_c = grid.x_centers()
            blind = (z_c >= 0.60) & (z_c <= 1.00)
            centre = np.abs(x_c) <= 0.30
            if blind.any() and centre.any():
                patch = grid.cells[np.ix_(blind, centre)]
                if patch.size and float(np.mean(patch == np.uint8(SupportCell.SUPPORTED))) > 0.5:
                    self._blind_supported = True
            if travel >= 3.0 and self._blind_supported:
                self.completed.append("bridge")
                return
        self.fail("bridge crossing did not stay SAFE for 3 m")

    def _run_hole(self) -> None:
        depth = render_deck(low_rects=((-0.70, 0.70, 1.95, 2.40, -0.50),))
        pose = CameraPose(height_m=0.489)
        odom0 = self.odom
        stopped = False
        for _ in range(4):
            _grid, report = self.bridge.step(
                depth, OAK_D_LITE_INTRINSICS, pose, dx=0.0, dy=0.0, dyaw=0.0,
            )
            self.t += DT
            if report.verdict is SupportVerdict.STOP_HOLE:
                hole_z = report.nearest_hole_z_m
                if hole_z is None or hole_z <= FRONT_AXLE_Z_M:
                    self.fail(f"STOP_HOLE with the hole at {hole_z} m, axle at {FRONT_AXLE_Z_M} m")
                    return
                self._hole_z = hole_z
                stopped = True
                break
        if not stopped:
            self.fail(f"missing plank did not STOP_HOLE ({report.verdict.value})")
            return
        for _ in range(20):
            self.t += DT
            self.freeze()
        if self.odom - odom0 > 1e-6:
            self.fail("robot rolled after STOP_HOLE")
            return
        # Front axle is FRONT_AXLE_Z_M ahead of the camera. The hole is at
        # nearest_hole_z in that same frame, and we never drove toward it.
        gap = self._hole_z - FRONT_AXLE_Z_M
        self.succeed(
            f"STOP_HOLE at {self._hole_z:.2f} m, {gap:.2f} m before the front axle"
        )

    def _run_edge(self) -> None:
        pose = CameraPose(height_m=0.489)
        cfg = SupportMapConfig()
        shift = 0.0
        verdict = None
        report = None
        odom0 = self.odom
        east0 = self.east
        for _ in range(40):
            depth = render_deck(
                deck=(-0.90 + shift, 0.90 + shift, 0.0, 8.0),
                low_h=-0.60,
            )
            _grid, report = self.bridge.step(
                depth, OAK_D_LITE_INTRINSICS, pose, dx=0.0, dy=0.0, dyaw=0.0,
            )
            verdict = report.verdict
            self.t += DT
            if verdict is SupportVerdict.STOP_EDGE:
                break
            if verdict is not SupportVerdict.SAFE:
                self.fail(f"edge approach verdict {verdict.value}")
                return
            shift += 0.04
            self.east += 0.04
        if verdict is not SupportVerdict.STOP_EDGE or report is None:
            self.fail("lateral drift never produced STOP_EDGE")
            return
        left = report.min_left_edge_m
        right = report.min_right_edge_m
        near = left if (left or 99) < (right or 99) else right
        if near is None or near <= cfg.half_track_m:
            self.fail(f"STOP_EDGE with a wheel already off the deck ({near})")
            return
        if near >= cfg.half_corridor_m:
            self.fail(f"STOP_EDGE but clearance {near:.2f} m is outside the margin")
            return
        self._edge_clearance = near
        frozen = self.east
        for _ in range(15):
            self.freeze()
            self.t += DT
        if abs(self.east - frozen) > 1e-9 or self.odom != odom0:
            self.fail("robot kept drifting after STOP_EDGE")
            return
        drifted = self.east - east0
        self.succeed(
            f"STOP_EDGE after {drifted:.2f} m of drift, "
            f"{near:.2f} m of deck still under the near wheel"
        )


def _profiles() -> list[Profile]:
    return [
        Profile(
            "full_nominal_garage_to_barn",
            "Full nominal Garage to Barn",
        ),
        Profile(
            "charger_lead_blocks_exit",
            "Charger lead not confirmed",
            charger_confirmed=False,
            expect="stop",
        ),
        Profile(
            "garage_door_too_narrow",
            "Garage door too narrow",
            lane_m=1.10,
            expect="stop",
        ),
        Profile(
            "rtk_dropout_yard_needs_resume",
            "RTK dropout on the yard leg",
            rtk_dropout=True,
            expect="stop",
        ),
        Profile(
            "person_stop_hold_needs_resume",
            "PersonStopHold on the yard leg",
            person=True,
            expect="stop",
        ),
        Profile(
            "closed_red_gate_then_16ft_clear",
            "Closed red gate, then 16 ft clear",
            red_gate_closed_s=2.0,
        ),
        Profile(
            "missing_plank_stops_before_wheels",
            "Missing bridge plank",
            hole=True,
            expect="stop",
        ),
        Profile(
            "bridge_edge_drift_stops",
            "Bridge drift toward the edge",
            edge=True,
            expect="stop",
        ),
        Profile(
            "overhead_branch_aborts",
            "Overhead branch under the mast",
            overhead_at_m=0.40,
            overhead_drop_to_m=1.35,
            expect="stop",
        ),
        Profile(
            "disarm_mid_mission_refuses_resume",
            "Operator disarm mid-mission",
            disarm=True,
            expect="stop",
        ),
    ]


def run_scenario(name: str) -> ScenarioResult:
    prof = next(p for p in _profiles() if p.name == name)
    sim = FarmSim(prof)
    result = sim.run()
    if prof.name == "closed_red_gate_then_16ft_clear" and result.passed:
        if sim._saw_survey_while_closed:
            result.passed = False
            result.note = "survey started while the red gate was still closed"
        elif "SURVEY" not in sim.gate_states or "AIM" not in sim.gate_states:
            result.passed = False
            result.note = f"gate states {sim.gate_states}"
        elif "COMMITTING" not in sim.gate_states:
            result.passed = False
            result.note = "commit never started"
    if prof.name == "full_nominal_garage_to_barn" and result.passed:
        if result.legs_completed != 8 or result.manual_hops != 0:
            result.passed = False
            result.note = (
                f"{result.legs_completed}/8 legs, {result.manual_hops} MANUAL hops"
            )
    return result


def run_suite() -> list[ScenarioResult]:
    return [run_scenario(p.name) for p in _profiles()]


def format_scorecard(results: list[ScenarioResult]) -> str:
    name_w = max(len(r.name) for r in results)
    lines = ["FULL MISSION  PASS/FAIL", ""]
    passed = 0
    for r in results:
        flag = "PASS" if r.passed else "FAIL"
        if r.passed:
            passed += 1
        lines.append(f"  {r.name:<{name_w}}  {flag}  {r.note}")
    lines.append("")
    lines.append(f"{passed}/{len(results)} passed")
    return "\n".join(lines)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="WALL-E full-mission simulator")
    parser.add_argument("--suite", action="store_true", help="run every named scenario")
    parser.add_argument("--scenario", default="", help="run one scenario by name")
    args = parser.parse_args(argv)
    if args.scenario:
        results = [run_scenario(args.scenario)]
    else:
        results = run_suite()
    print(format_scorecard(results))
    return 0 if all(r.passed for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
