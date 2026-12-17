"""LocalDetourPlanner wired into WAYPOINT_NAV (controller.py).

The planner's verdict becomes a speed cap and a heading target for the same
IMU hold, mix_to_bytes and safety stack as every waypoint tick. No grid, or a
grid older than 0.5 s, leaves the leg exactly as before. STOP_BLOCKED is
neutral on the same tick. Detour state never outlives its leg.
"""

from __future__ import annotations

import math
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

import pi_app.control.controller as controller_mod
from pi_app.control.controller import (
    DETOUR_CREEP_MPS,
    Controller,
    RCInputs,
)
from pi_app.control.local_detour import (
    MAST_CLEARANCE_M,
    DetourCell,
    LocalDetourConfig,
    make_grid,
    make_heights,
    stamp_rect,
)
from config import config as APP_CFG
from pi_app.control.mapping import CENTER_OUTPUT_VALUE as N
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.control.route_schema import BRIDGE_CROSS, ENTER_INDOOR, EXIT_INDOOR, LOCK_RUN
from pi_app.control.waypoint_nav import Waypoint, WaypointNavConfig, WaypointNavController
from pi_app.hardware.rtk_gps import GpsReading

HERE = (40.0, -74.0)
# ~111 m due north: a long straight DRIVE leg at bearing 0.
FAR = (40.001, -74.0)


class FakeMotor:
    def __init__(self):
        self.commands = []

    def set_tracks(self, left_byte, right_byte):
        self.commands.append((int(left_byte), int(right_byte)))

    def stop(self):
        self.commands.append((N, N))

    def get_telemetry(self):
        return None


class FakeRelay:
    def set_armed(self, armed):
        pass


class FakeShutdown:
    def schedule_shutdown(self, delay_seconds):
        pass


class FakeImu:
    """Heading fixed at ``heading``. Records every heading target."""

    def __init__(self, heading_deg=0.0):
        self.heading = heading_deg
        self.imu_reader = None
        self.targets = []

    def get_heading_deg(self):
        return self.heading

    def heading_age_s(self, now_s=None):
        return 0.02

    def get_status(self):
        return MagicMock(
            heading_deg=self.heading, yaw_rate_dps=0.0, is_available=True,
            heading_stale=False, pid_error_deg=0.0, pid_p=0.0, pid_i=0.0,
            pid_d=0.0, pid_correction=0.0,
        )

    def set_target_heading(self, target, *_a, **_k):
        self.targets.append(float(target))

    def reset_target_heading(self, *_a, **_k):
        pass

    def update(self, *_a, **_k):
        return None


def _gps(lat=HERE[0], lon=HERE[1], quality=4):
    return GpsReading(
        latitude=lat, longitude=lon, altitude_m=0.0, fix_quality=quality,
        satellites_used=12, hdop=0.8, diff_age_s=0.4, station_id=1,
        timestamp=time.monotonic(),
    )


def _drive(seg_id="yard", lat=FAR[0], lon=FAR[1]):
    return {
        "id": seg_id,
        "type": "DRIVE_RTK",
        "waypoints": [{"lat": lat, "lon": lon, "name": seg_id}],
        "arrive_heading_deg": None,
        "max_speed_byte": None,
        "arrival_radius_m": None,
    }


def _common(cmd) -> float:
    return 0.5 * (int(cmd.left_byte) + int(cmd.right_byte)) - N


class Rig:
    def __init__(self, *, heading=0.0):
        self.nav = WaypointNavController(
            WaypointNavConfig(), [Waypoint(lat=FAR[0], lon=FAR[1], name="far")]
        )
        self.motor = FakeMotor()
        self.imu = FakeImu(heading)
        self.ctrl = Controller(
            motor_driver=self.motor,
            arm_relay=FakeRelay(),
            shutdown_scheduler=FakeShutdown(),
            imu_compensator=self.imu,
            waypoint_nav=self.nav,
            obstacle_avoidance=ObstacleAvoidanceController(APP_CFG.obstacle_avoidance),
        )
        self.ctrl.set_obstacle_data(8.0, 0.02)
        self.ctrl.set_vision_freshness_getter(
            lambda: {"stale": False, "session_seen": True, "age_s": 0.02, "seq": 1}
        )
        self.ctrl._safety_state.is_armed = True
        self.ctrl._gps_reading = _gps()
        self.cfg = self.ctrl.detour_grid_config
        self.ch3 = 1900
        self.ch1 = self.ch2 = 1500
        self.pos = HERE

    def grid(self, *boxes, fill=DetourCell.FREE):
        """boxes: (x, z, w, d, h, kind)."""
        cells = make_grid(self.cfg, fill)
        heights = make_heights(self.cfg)
        for x, z, w, d, h, kind in boxes:
            stamp_rect(cells, self.cfg, x_m=x, z_m=z, width_m=w, depth_m=d,
                       height_m=h, kind=kind, heights_m=heights)
        return cells, heights

    def feed(self, cells=None, heights=None, *, age_s=0.0, living=(), cross=None):
        self.ctrl.set_route_bev(
            3.0, 6.0, 2.5, stamp_mono_s=time.monotonic() - age_s,
            detour_cells=cells, detour_heights_m=heights,
            living_ranges_m=living, robot_cross_m=cross,
        )

    def tick(self):
        self.ctrl._gps_reading = _gps(*self.pos)
        self.ctrl._obstacle_age_s = 0.02
        rc = RCInputs(
            ch1_us=self.ch1, ch2_us=self.ch2, ch3_us=self.ch3, ch4_us=1000, ch5_us=1000,
            last_update_mono_s=time.monotonic(),
        )
        return self.ctrl.process(rc)

    def start_nav(self):
        assert self.ctrl.activate_waypoint_nav() is None

    def drive_until(self, pred, limit=15, **feed):
        out = None
        for _ in range(limit):
            if feed:
                self.feed(**feed)
            out = self.tick()
            if pred(out):
                return out
        return out


WHEELBARROW = (0.0, 3.5, 0.70, 1.40, 0.80, "solid")


def _cruise_bytes(rig_kwargs=None, *, enabled=True, feed_grid=True):
    rig = Rig(**(rig_kwargs or {}))
    rig.ctrl.waypoint_detour_enabled = enabled
    rig.start_nav()
    last = None
    for _ in range(12):
        if feed_grid:
            cells, heights = rig.grid()
            rig.feed(cells, heights)
        last = rig.tick()
    return rig, last


# -- legacy behaviour is untouched -------------------------------------------


def test_no_grid_and_clear_grid_match_the_legacy_leg():
    legacy_rig, legacy = _cruise_bytes(enabled=False, feed_grid=False)
    nogrid_rig, nogrid = _cruise_bytes(feed_grid=False)
    clear_rig, clear = _cruise_bytes(feed_grid=True)
    assert (legacy[0].left_byte, legacy[0].right_byte) == (nogrid[0].left_byte, nogrid[0].right_byte)
    assert (legacy[0].left_byte, legacy[0].right_byte) == (clear[0].left_byte, clear[0].right_byte)
    assert _common(legacy[0]) > 30  # cruise, not creep
    assert nogrid[2]["detour_state"] == "NO_BEV"
    assert clear[2]["detour_state"] == "CLEAR"
    assert clear[2]["detour_offset_m"] == 0.0
    # The clear leg steers to the waypoint bearing, same as legacy.
    assert clear_rig.imu.targets[-1] == pytest.approx(legacy_rig.imu.targets[-1])


def test_stale_bev_never_starts_a_detour():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    for _ in range(6):
        rig.feed(cells, heights, age_s=0.6)
        cmd, _ev, telem = rig.tick()
    assert telem["detour_state"] == "NO_BEV"
    assert telem["detour_reason"] == "bev_missing_or_stale"
    assert rig.ctrl._detour_engaged is False
    # Legacy cruise: the obstacle layer, not the planner, owns this case.
    assert _common(cmd) > 30


def test_mast_clearance_cannot_be_lowered():
    rig = Rig()
    assert rig.ctrl.detour_grid_config.obstacle_max_height_m >= MAST_CLEARANCE_M
    with pytest.raises(ValueError):
        LocalDetourConfig(obstacle_max_height_m=1.30)


# -- DETOUR_LEFT / DETOUR_RIGHT ----------------------------------------------


def test_wheelbarrow_detours_at_creep_through_the_imu_target():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    cmd, _ev, telem = rig.drive_until(
        lambda o: o[2].get("detour_state") in ("DETOUR_LEFT", "DETOUR_RIGHT"),
        cells=cells, heights=heights,
    )
    state = telem["detour_state"]
    assert state in ("DETOUR_LEFT", "DETOUR_RIGHT")
    offset = telem["detour_offset_m"]
    assert 0.0 < abs(offset) <= 1.5
    assert (offset > 0) == (state == "DETOUR_RIGHT")
    assert telem["waypoint_detour"]["detour_state"] == state
    # Heading target is the waypoint bearing (0) plus the pursuit offset,
    # on the side of the detour.
    target = rig.imu.targets[-1]
    rel = (target + 180.0) % 360.0 - 180.0
    assert rel != 0.0
    assert (rel > 0) == (state == "DETOUR_RIGHT")
    assert abs(rel) <= controller_mod.DETOUR_MAX_HEADING_DEG + 1e-6
    # Every byte came out of the mixer at no more than creep forward.
    creep_bytes = rig.ctrl._route_mps_to_norm(DETOUR_CREEP_MPS) * 127.0
    for _ in range(5):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        assert _common(cmd) <= creep_bytes + 1.0
        # Turning toward the detour side (left > right for a right detour),
        # or a pivot that way while the nav aligns.
        if state == "DETOUR_RIGHT":
            assert cmd.left_byte >= cmd.right_byte
        else:
            assert cmd.left_byte <= cmd.right_byte
    assert rig.motor.commands, "no command reached the motor driver"


def test_detour_status_reaches_route_telemetry():
    rig = Rig()
    assert rig.ctrl.start_route_mission(
        {"version": 2, "name": "yard", "segments": [_drive()]}
    )[0]
    cells, heights = rig.grid(WHEELBARROW)
    _cmd, _ev, telem = rig.drive_until(
        lambda o: o[2].get("detour_state") in ("DETOUR_LEFT", "DETOUR_RIGHT"),
        cells=cells, heights=heights,
    )
    route = telem["route_mission"]
    assert route["detour_state"] in ("DETOUR_LEFT", "DETOUR_RIGHT")
    assert route["detour_reason"].startswith("detour_")
    assert route["detour_offset_m"] != 0.0
    status = rig.ctrl.get_route_mission_status()
    assert status["detour_state"] == route["detour_state"]


def test_dead_reckoned_cross_track_feeds_the_planner():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(
        lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights,
    )
    assert rig.ctrl._detour_engaged
    # 0.5 m/s at 30 deg right of the reference line for 0.2 s.
    rig.ctrl._detour_ref_deg = 0.0
    rig.ctrl._detour_cross_m = 0.0
    rig.ctrl._actual_speed_mps = 0.5
    rig.ctrl._detour_last_mono = 100.0
    rig.ctrl._detour_note_motion(100.2, 30.0)
    assert rig.ctrl._detour_cross_m == pytest.approx(0.5 * 0.2 * 0.5, abs=1e-6)


# -- STOP_BLOCKED ------------------------------------------------------------


def _drive_then(rig, cells, heights, setup=None, **feed):
    """Drive at cruise on a clear grid, then feed ``cells``. Returns the tick."""
    rig.start_nav()
    clear, ch = rig.grid()
    for _ in range(10):
        rig.feed(clear, ch)
        cmd, _ev, _t = rig.tick()
    assert _common(cmd) > 10, "leg never drove"
    if setup is not None:
        setup()
    rig.feed(cells, heights, **feed)
    return rig.tick()


@pytest.mark.parametrize(
    "boxes, reason_prefix",
    [
        # Fallen tree across the whole corridor.
        ([(0.0, 3.0, 5.0, 0.5, 0.6, "solid")], "both_sides_blocked"),
        # Overhead branch at 1.35 m across the corridor: below the mast.
        ([(0.0, 3.0, 5.0, 0.3, 1.35, "solid")], "both_sides_blocked"),
        # Goat on the path.
        ([(0.0, 4.0, 0.5, 0.8, 0.8, "living")], "living"),
        # Corridor too narrow: posts leave 0.9 m, the robot needs 1.25 m.
        ([(-1.5, 3.0, 2.1, 0.4, 1.0, "solid"), (1.5, 3.0, 2.1, 0.4, 1.0, "solid")],
         "both_sides_blocked"),
    ],
)
def test_stop_blocked_is_neutral_on_the_same_tick(boxes, reason_prefix):
    rig = Rig()
    cells, heights = rig.grid(*boxes)
    cmd, _ev, telem = _drive_then(rig, cells, heights)
    assert telem["detour_state"] == "STOP_BLOCKED"
    assert str(telem["detour_reason"]).startswith(reason_prefix)
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert rig.motor.commands[-1] == (N, N)


def test_canopy_above_the_mast_is_not_a_stop():
    rig = Rig()
    cells, heights = rig.grid((0.0, 3.0, 5.0, 0.3, 1.80, "solid"))
    _cmd, _ev, telem = _drive_then(rig, cells, heights)
    assert telem["detour_state"] == "CLEAR"


def test_person_detection_within_range_stops_even_on_a_clear_grid():
    rig = Rig()
    cells, heights = rig.grid()
    cmd, _ev, telem = _drive_then(rig, cells, heights, setup=lambda: rig.ctrl.set_person_detections(
        [SimpleNamespace(x_m=0.4, z_m=2.0, depth_status="ok")]
    ))
    assert telem["detour_state"] == "STOP_BLOCKED"
    assert telem["detour_reason"] == "living_within_2.5m"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)


def test_unranged_person_fails_closed():
    rig = Rig()
    cells, heights = rig.grid()
    cmd, _ev, telem = _drive_then(rig, cells, heights, setup=lambda: rig.ctrl.set_person_detections(
        [SimpleNamespace(x_m=0.0, z_m=0.0, depth_status="vetoed")]
    ))
    assert telem["detour_state"] == "STOP_BLOCKED"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)


def test_stale_bev_mid_detour_stops():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    rig.feed(cells, heights, age_s=0.6)
    cmd, _ev, telem = rig.tick()
    assert telem["detour_state"] == "STOP_BLOCKED"
    assert telem["detour_reason"] == "bev_stale_mid_detour"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)


def test_stop_blocked_pauses_the_route_on_the_blocked_timeout(monkeypatch):
    monkeypatch.setattr(controller_mod, "ROUTE_LEG_BLOCKED_TIMEOUT_S", 0.05)
    rig = Rig()
    assert rig.ctrl.start_route_mission(
        {"version": 2, "name": "yard", "segments": [_drive()]}
    )[0]
    cells, heights = rig.grid((0.0, 3.0, 5.0, 0.5, 0.6, "solid"))
    pause = None
    for _ in range(40):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        route = telem.get("route_mission") or {}
        if route.get("state") == "PAUSED":
            pause = route.get("pause_reason")
            break
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
        time.sleep(0.01)
    assert pause == "waypoint_timeout:blocked"


# -- the unchanged safety stack still runs after the detour ------------------


def test_depth_stop_still_zeroes_forward_during_a_detour():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    # A person inside the 0.8 m stop reaches the controller as a corridor
    # range at or below stop_distance_m (forced upstream in the depth reader).
    rig.ctrl.set_obstacle_data(0.3, 0.02)
    rig.feed(cells, heights)
    cmd, _ev, telem = rig.tick()
    assert _common(cmd) <= 0.5
    assert telem["obstacle_throttle_scale"] == 0.0


def test_disarm_and_charger_inhibit_win_over_a_detour():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    rig.ctrl._charger_inhibit = True
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) == (N, N)


# -- reset on every exit -----------------------------------------------------


def _engaged_rig():
    rig = Rig()
    rig.start_nav()
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    return rig, cells, heights


def test_mode_exit_resets_the_detour():
    rig, cells, heights = _engaged_rig()
    rig.ctrl.deactivate_waypoint_nav()
    assert rig.ctrl._detour_engaged is False
    assert rig.ctrl._detour_status["detour_state"] == "IDLE"
    rig.feed(cells, heights)
    _cmd, _ev, telem = rig.tick()
    assert rig.ctrl._mode == "MANUAL"
    assert rig.ctrl._detour_engaged is False


def test_disarm_resets_the_detour():
    rig, cells, heights = _engaged_rig()
    rig.ch3 = 1000
    for _ in range(3):
        rig.feed(cells, heights)
        rig.tick()
    rig.ctrl._safety_state.is_armed = False
    rig.feed(cells, heights)
    rig.tick()
    assert rig.ctrl._detour_engaged is False
    assert rig.ctrl._detour_status["detour_state"] == "IDLE"
    assert rig.ctrl._detour_cross_m == 0.0


def test_route_pause_and_segment_change_reset_the_detour():
    rig = Rig()
    assert rig.ctrl.start_route_mission(
        {"version": 2, "name": "yard", "segments": [_drive("a"), _drive("b")]}
    )[0]
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    ok, _why = rig.ctrl.pause_route_mission()
    assert ok
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert rig.ctrl._detour_engaged is False
    assert (cmd.left_byte, cmd.right_byte) == (N, N)

    # A segment change drops it as well.
    rig.ctrl._detour_engaged = True
    rig.ctrl._detour_segment_index = 0
    rig.ctrl._apply_route_action(
        controller_mod.ACTION_START_WAYPOINT_NAV,
        {"waypoints": [{"lat": FAR[0], "lon": FAR[1], "name": "b"}]},
        time.monotonic(),
    )
    assert rig.ctrl._detour_engaged is False
    assert rig.ctrl._detour_segment_index is None


@pytest.mark.parametrize("mode", [BRIDGE_CROSS, "GATE_PASS", EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN])
def test_detour_is_never_allowed_outside_waypoint_nav(mode):
    rig = Rig()
    rig.ctrl._mode = mode
    assert rig.ctrl._detour_allowed() is False
    assert mode in controller_mod._DETOUR_FORBIDDEN_SEGMENTS


def test_stop_tier_goat_blocks_detour_to_neutral():
    rig, cells, heights = _engaged_rig()
    goat = SimpleNamespace(label_name="sheep", z_m=2.0, depth_status="ok")
    rig.ctrl.set_stop_tier_detections([goat])
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert rig.ctrl._detour_status["detour_state"] == "STOP_BLOCKED"

    # Unranged stop-tier animal also blocks (treated as 0 m).
    unranged = SimpleNamespace(label_name="sheep", z_m=None, depth_status="invalid")
    rig.ctrl.set_stop_tier_detections([unranged])
    rig.feed(cells, heights)
    cmd2, _ev2, _t2 = rig.tick()
    assert (cmd2.left_byte, cmd2.right_byte) == (N, N)
    assert rig.ctrl._detour_status["detour_state"] == "STOP_BLOCKED"


# -- a leg that ends mid-detour (2026-12-16) ---------------------------------
#
# waypoint_nav declares arrival at arrival_radius_m (1.0 m), so a leg can end
# with the robot still 0.2-1.0 m off the centreline beside the obstacle. The
# old code then started the next leg on the next tick and dropped the detour
# state with it. The beside-chassis stop must survive: the leg stops, a
# standalone run ends in MANUAL, a route pauses until the operator acts.


def _east(pt, metres):
    return (pt[0], pt[1] + metres / (111320.0 * math.cos(math.radians(pt[0]))))


def _south(pt, metres):
    return (pt[0] - metres / 111132.0, pt[1])


# 0.3 m short of FAR and 0.5 m right of the centreline: inside the 1.0 m
# arrival radius, not on the line.
OFF_LINE_AT_FAR = _east(_south(FAR, 0.3), 0.5)
MID = (40.0005, -74.0)
OFF_LINE_AT_MID = _east(_south(MID, 0.3), 0.5)
FAR2 = (40.002, -74.0)


def _gate_leg(seg_id="gate"):
    return {
        "id": seg_id, "type": "GATE_PASS", "gate_kind": "farm", "start_mode": "watch",
        "stage_lat": FAR[0], "stage_lon": FAR[1], "stage_heading_deg": 0.0,
        "clear_lat": None, "clear_lon": None,
    }


NEXT_LEGS = {
    "drive": _drive("b", lat=FAR2[0], lon=FAR2[1]),
    "gate": _gate_leg(),
    "enter_indoor": {"id": "in", "type": ENTER_INDOOR, "distance_m": 2.0, "heading_deg": 0.0},
    "exit_indoor": {"id": "out", "type": EXIT_INDOOR, "distance_m": 2.0, "heading_deg": 0.0},
    "bridge": {"id": "deck", "type": BRIDGE_CROSS, "distance_m": 4.0},
    "lock_run": {"id": "lock", "type": LOCK_RUN},
}


def _route_rig(*segments):
    rig = Rig()
    ok, why = rig.ctrl.start_route_mission(
        {"version": 2, "name": "yard", "segments": list(segments)},
        charger_lead_unplugged_confirmed=True,
    )
    assert ok, why
    return rig


def _engage(rig):
    cells, heights = rig.grid(WHEELBARROW)
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    return cells, heights


def _arrive_off_line(rig, cells, heights, pos=OFF_LINE_AT_FAR):
    """One tick at ``pos`` with the obstacle still beside the robot."""
    assert rig.ctrl._detour_engaged
    rig.pos = pos
    rig.feed(cells, heights, cross=0.5)
    return rig.tick()


def _route(telem):
    return telem.get("route_mission") or {}


def _assert_route_stranded(rig, cells, heights, ticks=15):
    for _ in range(ticks):
        rig.feed(cells, heights, cross=0.5)
        cmd, _ev, telem = rig.tick()
        route = _route(telem)
        assert route["state"] == "PAUSED"
        assert route["pause_reason"] == "detour_off_centreline"
        assert route["segment_index"] == 0
        assert route["completed_segments"] == []
        assert rig.ctrl._mode == "WAYPOINT_NAV"
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
        assert rig.motor.commands[-1] == (N, N)
        assert telem["detour_stranded"] == "arrived_off_centreline"
    return telem


@pytest.mark.parametrize("leg", sorted(NEXT_LEGS))
def test_mid_detour_arrival_never_starts_the_next_leg(leg):
    rig = _route_rig(_drive("a"), NEXT_LEGS[leg])
    cells, heights = _engage(rig)
    cmd, _ev, telem = _arrive_off_line(rig, cells, heights)
    # The arrival tick itself stops: neutral, pinned, no arrive pivot.
    assert telem["wp_completed"] is True
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert rig.motor.commands[-1] == (N, N)
    assert telem["detour_state"] == "STOP_BLOCKED"
    assert telem["detour_reason"] == "arrived_off_centreline"
    # Every later tick: the route is paused on segment 0, the next leg never
    # began, nothing moves, and no timer releases it.
    _assert_route_stranded(rig, cells, heights)
    if leg == "gate":
        assert rig.ctrl._gate_pass.state.value == "IDLE"


def test_mid_detour_arrival_with_an_arrive_heading_never_pivots():
    first = _drive("a", lat=FAR[0], lon=FAR[1])
    first["arrive_heading_deg"] = 90.0
    rig = _route_rig(first, _gate_leg())
    cells, heights = _engage(rig)
    cmd, _ev, telem = _arrive_off_line(rig, cells, heights)
    # The nav wants an in-place pivot to 90 deg here. Beside the obstacle that
    # would sweep the chassis corners into it.
    assert rig.nav._awaiting_arrive_heading is True
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    _assert_route_stranded(rig, cells, heights)


def test_intermediate_waypoint_keeps_the_detour_and_the_last_one_strands():
    multi = _drive("a")
    multi["waypoints"] = [
        {"lat": MID[0], "lon": MID[1], "name": "mid"},
        {"lat": FAR[0], "lon": FAR[1], "name": "far"},
    ]
    rig = _route_rig(multi, _gate_leg())
    cells, heights = _engage(rig)
    # Intermediate arrival mid-detour: same leg, the detour carries on.
    _cmd, _ev, telem = _arrive_off_line(rig, cells, heights, pos=OFF_LINE_AT_MID)
    assert rig.nav.current_index == 1
    assert rig.ctrl._detour_engaged
    assert getattr(rig.ctrl, "_detour_stranded", None) is None
    for _ in range(3):
        rig.feed(cells, heights, cross=0.5)
        _cmd, _ev, telem = rig.tick()
        assert _route(telem)["state"] == "RUNNING"
        assert _route(telem)["segment_index"] == 0
        assert rig.ctrl._detour_engaged
    # The leg's last waypoint, still off the line: stop and pause.
    cmd, _ev, telem = _arrive_off_line(rig, cells, heights)
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    _assert_route_stranded(rig, cells, heights)


def test_standalone_completion_with_stop_blocked_is_pinned_not_ramped():
    rig = Rig()
    rig.start_nav()
    cells, heights = _engage(rig)
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) != (N, N), "the detour never moved"
    # Same tick: the planner says STOP_BLOCKED (tree across) and the nav
    # declares arrival.
    tree, tree_h = rig.grid((0.0, 2.0, 5.0, 0.5, 0.6, "solid"))
    cmd, _ev, telem = _arrive_off_line(rig, tree, tree_h)
    assert telem["wp_completed"] is True
    assert rig.ctrl._mode == "MANUAL"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert rig.motor.commands[-1] == (N, N)
    assert rig.ctrl._detour_stranded == "arrived_off_centreline"


def test_standalone_mid_detour_completion_stops_then_manual_ramps_from_neutral():
    rig = Rig()
    rig.start_nav()
    cells, heights = _engage(rig)
    cmd, _ev, telem = _arrive_off_line(rig, cells, heights)
    assert rig.ctrl._mode == "MANUAL"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert telem["detour_stranded"] == "arrived_off_centreline"
    # The operator now holds both sticks forward: MANUAL is theirs, and the
    # first command ramps from neutral, never a jump to the stick.
    rig.ch1 = rig.ch2 = 1900
    prev = N
    for _ in range(5):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        assert telem["mode"] == "MANUAL"
        assert N <= cmd.left_byte <= prev + 3
        prev = cmd.left_byte
    # Still reported until a new start.
    assert telem["detour_stranded"] == "arrived_off_centreline"
    rig.nav.set_waypoints([Waypoint(lat=FAR2[0], lon=FAR2[1], name="far2")])
    rig.ch1 = rig.ch2 = 1500
    rig.start_nav()
    assert rig.ctrl._detour_stranded is None


def test_operator_stop_mid_detour_pins_then_ramps_from_neutral():
    rig = Rig()
    rig.start_nav()
    cells, heights = _engage(rig)
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) != (N, N)
    rig.ctrl.deactivate_waypoint_nav()
    rig.ch1 = rig.ch2 = 1900
    rig.feed(cells, heights)
    cmd, _ev, telem = rig.tick()
    assert telem["mode"] == "MANUAL"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    prev = N
    for _ in range(4):
        cmd, _ev, _t = rig.tick()
        assert N <= cmd.left_byte <= prev + 3
        prev = cmd.left_byte


def test_route_stick_override_mid_detour_aborts_pinned_then_ramps():
    rig = _route_rig(_drive("a"), _gate_leg())
    cells, heights = _engage(rig)
    rig.feed(cells, heights)
    cmd, _ev, _t = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) != (N, N)
    rig.ch1 = rig.ch2 = 1900
    for _ in range(6):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        if _route(telem).get("state") == "ABORTED":
            break
    assert _route(telem)["abort_reason"] == "stick_override"
    assert rig.ctrl._mode == "MANUAL"
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    prev = N
    for _ in range(4):
        cmd, _ev, telem = rig.tick()
        assert telem["mode"] == "MANUAL"
        assert N <= cmd.left_byte <= prev + 3
        prev = cmd.left_byte
    assert _route(telem)["segment_index"] == 0


def test_disarm_after_a_stranded_arrival_aborts_with_no_next_leg():
    rig = _route_rig(_drive("a"), NEXT_LEGS["drive"])
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    rig.ctrl._safety_state.is_armed = False
    rig.ch3 = 1000
    rig.feed(cells, heights)
    cmd, _ev, telem = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert _route(telem)["state"] == "ABORTED"
    assert _route(telem)["segment_index"] == 0
    assert rig.ctrl._mode == "MANUAL"


def test_phone_estop_after_a_stranded_arrival_aborts_with_no_next_leg():
    rig = _route_rig(_drive("a"), NEXT_LEGS["lock_run"])
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    rig.ctrl.set_operator_estop_getter(lambda: True)
    for _ in range(3):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert _route(telem)["state"] == "ABORTED"
    assert _route(telem)["abort_reason"] == "phone_estop"
    assert _route(telem)["segment_index"] == 0
    assert rig.ctrl._mode == "MANUAL"


def test_stranded_route_waits_for_resume_then_the_operator_decides():
    rig = _route_rig(_drive("a"), NEXT_LEGS["drive"])
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    _assert_route_stranded(rig, cells, heights, ticks=30)
    # An operator PAUSE on top changes nothing.
    assert rig.ctrl.pause_route_mission()[0]
    _assert_route_stranded(rig, cells, heights, ticks=2)
    # RESUME is the operator's act. The leg restarts from a clean detour
    # state; the area is clear and the robot is inside the radius, so the
    # route moves on to the next leg.
    ok, why = rig.ctrl.resume_route_mission()
    assert ok, why
    clear, ch = rig.grid()
    rig.feed(clear, ch)
    _cmd, _ev, telem = rig.tick()
    assert rig.ctrl._detour_stranded is None
    assert telem["detour_stranded"] is None
    for _ in range(4):
        rig.feed(clear, ch)
        _cmd, _ev, telem = rig.tick()
    assert _route(telem)["state"] == "RUNNING"
    assert _route(telem)["segment_index"] == 1


def test_resume_with_the_obstacle_still_beside_strands_again():
    rig = _route_rig(_drive("a"), _gate_leg())
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    _assert_route_stranded(rig, cells, heights, ticks=2)
    assert rig.ctrl.resume_route_mission()[0]
    for _ in range(4):
        rig.feed(cells, heights, cross=0.5)
        cmd, _ev, telem = rig.tick()
    # The restarted leg plans a detour around the same obstacle, is inside
    # the radius at once, and stops again.
    assert _route(telem)["state"] == "PAUSED"
    assert _route(telem)["pause_reason"] == "detour_off_centreline"
    assert _route(telem)["segment_index"] == 0
    assert (cmd.left_byte, cmd.right_byte) == (N, N)


def test_operator_pause_mid_detour_holds_and_resume_replans():
    rig = _route_rig(_drive("a"), _gate_leg())
    cells, heights = _engage(rig)
    assert rig.ctrl.pause_route_mission()[0]
    for _ in range(3):
        rig.feed(cells, heights)
        cmd, _ev, telem = rig.tick()
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert _route(telem)["state"] == "PAUSED"
    assert _route(telem)["pause_reason"] == "operator_pause"
    assert rig.ctrl._detour_engaged is False
    assert getattr(rig.ctrl, "_detour_stranded", None) is None
    assert rig.ctrl.resume_route_mission()[0]
    rig.drive_until(lambda o: rig.ctrl._detour_engaged, cells=cells, heights=heights)
    assert rig.ctrl._detour_engaged
    assert _route(rig.tick()[2])["state"] == "RUNNING"


def test_detour_that_gets_home_first_hands_over_normally():
    rig = _route_rig(_drive("a"), NEXT_LEGS["drive"])
    _engage(rig)
    # Back on the line with the obstacle behind: the detour ends.
    clear, ch = rig.grid()
    rig.feed(clear, ch, cross=0.05)
    _cmd, _ev, telem = rig.tick()
    assert rig.ctrl._detour_engaged is False
    assert telem["detour_state"] == "CLEAR"
    # Arrival on the line: the route takes the next leg, no pause.
    rig.pos = _south(FAR, 0.3)
    for _ in range(3):
        rig.feed(clear, ch)
        _cmd, _ev, telem = rig.tick()
    assert _route(telem)["state"] == "RUNNING"
    assert _route(telem)["segment_index"] == 1
    assert _route(telem)["completed_segments"] == ["a"]
    assert getattr(rig.ctrl, "_detour_stranded", None) is None


def test_detour_that_never_gets_home_ends_stopped_and_reported():
    rig = _route_rig(_drive("a"), NEXT_LEGS["bridge"])
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    telem = _assert_route_stranded(rig, cells, heights, ticks=60)
    # No spin, no creep: every motor command since the arrival was neutral.
    assert set(rig.motor.commands[-60:]) == {(N, N)}
    status = rig.ctrl.get_route_mission_status()
    assert status["pause_reason"] == "detour_off_centreline"


def _route_trace(monkeypatch, *, enabled):
    """Motor bytes of a 3-leg route with no detour, on a fixed 30 Hz clock."""
    clock = {"t": 1000.0}
    monkeypatch.setattr(time, "monotonic", lambda: clock["t"])
    rig = _route_rig(_drive("a"), NEXT_LEGS["drive"], _gate_leg())
    rig.ctrl.waypoint_detour_enabled = enabled
    clear, ch = rig.grid()
    trace = []
    for pos, n in ((HERE, 30), (_south(FAR, 0.3), 30), (_south(FAR2, 0.3), 30)):
        rig.pos = pos
        for _ in range(n):
            clock["t"] += 1.0 / 30.0
            if enabled:
                rig.feed(clear, ch)
            cmd, _ev, telem = rig.tick()
            trace.append((telem["mode"], cmd.left_byte, cmd.right_byte, rig.motor.commands[-1],
                          _route(telem).get("segment_index")))
    return trace


def test_no_detour_engaged_gives_the_same_motor_bytes_on_and_off(monkeypatch):
    off = _route_trace(monkeypatch, enabled=False)
    on = _route_trace(monkeypatch, enabled=True)
    assert on == off
    # The trace covers driving and both leg changes.
    assert {t[4] for t in off} >= {0, 1, 2}
    assert any((t[1], t[2]) != (N, N) for t in off)


# -- RESUME after a strand (Grok b88d1401) -----------------------------------


def _stranded_route():
    rig = _route_rig(_drive("a"), NEXT_LEGS["drive"])
    cells, heights = _engage(rig)
    _arrive_off_line(rig, cells, heights)
    _assert_route_stranded(rig, cells, heights, ticks=2)
    return rig, cells, heights


def test_a_refused_resume_keeps_the_latch_and_never_skips_the_leg():
    rig, cells, heights = _stranded_route()
    # The leg's restart is refused (stale GPS, vision, heading...). The nav
    # snapshot is restored with completed=True; the latch must survive it.
    rig.ctrl.waypoint_nav_activation_blocked = lambda: "gps_stale"
    # A stale grid from here on: nothing can re-engage a detour, so only the
    # latch holds the route.
    rig.feed(cells, heights, age_s=0.6)
    assert rig.ctrl.resume_route_mission()[0]
    for _ in range(10):
        cmd, _ev, telem = rig.tick()
        assert _route(telem)["segment_index"] == 0
        assert _route(telem)["completed_segments"] == []
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert _route(telem)["state"] == "PAUSED"
    assert _route(telem)["pause_reason"] == "detour_off_centreline"
    assert rig.ctrl._detour_stranded == "arrived_off_centreline"


@pytest.mark.parametrize("world", ["stop_blocked", "living", "no_grid", "stale_grid"])
def test_resume_inside_the_radius_needs_a_fresh_clear_to_hand_over(world):
    rig, cells, heights = _stranded_route()
    assert rig.ctrl.resume_route_mission()[0]
    tree, tree_h = rig.grid((0.0, 2.0, 5.0, 0.5, 0.6, "solid"))
    goat, goat_h = rig.grid((0.0, 2.0, 0.5, 0.8, 0.8, "living"))
    for _ in range(10):
        if world == "stop_blocked":
            rig.feed(tree, tree_h)
        elif world == "living":
            rig.feed(goat, goat_h)
        elif world == "stale_grid":
            rig.feed(cells, heights, age_s=0.6)
        cmd, _ev, telem = rig.tick()
        assert _route(telem)["segment_index"] == 0
        assert _route(telem)["completed_segments"] == []
        assert (cmd.left_byte, cmd.right_byte) == (N, N)
    assert _route(telem)["state"] == "PAUSED"
    assert _route(telem)["pause_reason"] == "detour_off_centreline"
    assert rig.ctrl._detour_stranded == "arrived_without_clear_after_strand"


def test_the_post_strand_guard_checks_one_arrival_only():
    rig, _cells, _heights = _stranded_route()
    assert rig.ctrl.resume_route_mission()[0]
    clear, ch = rig.grid()
    for _ in range(3):
        rig.feed(clear, ch)
        _cmd, _ev, telem = rig.tick()
    assert _route(telem)["segment_index"] == 1
    assert rig.ctrl._detour_arrival_guard is False
    # The next leg's arrival with no grid hands over as it always did.
    rig.pos = _south(FAR2, 0.3)
    for _ in range(3):
        _cmd, _ev, telem = rig.tick()
    assert _route(telem)["state"] == "COMPLETE"
