"""Replay Route Phase 1: the route_v2 schema and the RouteMission supervisor.

The safety claims under test:

* a route_v2 file is an OBJECT, so the legacy ``waypoint_nav.load_waypoints``
  cannot read one (fail closed), and a legacy waypoint LIST is not a route;
* a four-segment mission (drive, gate, drive, operator gate) reaches COMPLETE
  with ZERO hops through MANUAL, so the person stop hold never sees the mode
  it does not engage in;
* disarm, the phone E-STOP, CANCEL, a stale RC link and a stick override end
  a RUNNING route; a timeout, a gate abort, a person hold, the charger
  inhibit, the pack guard and the operator's PAUSE pause it;
* RESUME needs neutral sticks, an armed robot, a live RC link and no hold;
* EXIT_INDOOR refuses to start until the charger lead is confirmed, LOCK_RUN
  never enables the displacement lock, and BRIDGE_CROSS pauses on a deck stop;
* the module stays pure (no hardware, no config, no clock, no motor bytes).
"""

from __future__ import annotations

import ast
import json
import math
from pathlib import Path

import pytest

from pi_app.control.route_mission import (
    ACTION_HOLD_AUTONOMOUS,
    ACTION_SEND_GATE_GO,
    ACTION_START_BRIDGE_CROSS,
    ACTION_START_GATE_ALREADY_OPEN,
    ACTION_START_GATE_WATCH,
    ACTION_START_LOCAL_PATH,
    ACTION_START_LOCK_RUN,
    ACTION_START_WAYPOINT_NAV,
    ACTION_STOP_TO_MANUAL,
    AUTONOMOUS_START_ACTIONS,
    RouteMission,
    RouteMissionConfig,
    RouteMissionInput,
    RouteMissionRequest,
    RouteMissionState,
)
from pi_app.control.route_schema import (
    BRIDGE_CROSS,
    ENTER_INDOOR,
    EXECUTABLE_SEGMENT_TYPES,
    EXIT_INDOOR,
    LOCK_RUN,
    RouteSchemaError,
    RouteSegment,
    RouteV2,
    dump_route_v2,
    load_route_v2,
    parse_route_v2,
)
from pi_app.control.waypoint_nav import load_waypoints

# --------------------------------------------------------------- fixtures


def drive_seg(seg_id: str, n: int = 2, **over) -> dict:
    seg = {
        "id": seg_id,
        "type": "DRIVE_RTK",
        "waypoints": [
            {"lat": 44.0 + 0.0001 * i, "lon": -123.0 - 0.0001 * i, "name": f"wp{i}"}
            for i in range(n)
        ],
        "arrive_heading_deg": None,
        "max_speed_byte": None,
        "arrival_radius_m": None,
    }
    seg.update(over)
    return seg


def gate_seg(seg_id: str, start_mode: str = "watch", **over) -> dict:
    seg = {
        "id": seg_id,
        "type": "GATE_PASS",
        "gate_kind": "farm",
        "start_mode": start_mode,
        "stage_lat": 44.001,
        "stage_lon": -123.001,
        "stage_heading_deg": 97.5,
        "clear_lat": None,
        "clear_lon": None,
    }
    seg.update(over)
    return seg


def route_obj(segments: list, name: str = "garage_to_barn") -> dict:
    return {"version": 2, "name": name, "segments": segments}


def full_route() -> RouteV2:
    """Drive, watched gate, drive, operator gate."""
    return parse_route_v2(
        route_obj([
            drive_seg("seg_1"),
            gate_seg("seg_2", "watch"),
            drive_seg("seg_3"),
            gate_seg("seg_4", "operator"),
        ])
    )


class Rig:
    """A stand-in for the controller, waypoint nav and the gate pass.

    It carries out the mission's action the way the real stack would and then
    advances its own subsystems one tick, so the mission always reads the
    world as it was BEFORE its own action took effect.
    """

    def __init__(self, wp_ticks: int = 3, open_and_clear: bool = False) -> None:
        self.mode = "MANUAL"
        self.wp_ticks_needed = wp_ticks
        self.wp_ticks = 0
        self.wp_completed = False
        self.wp_timeout = None
        self.gate = "IDLE"
        self.gate_exit = None
        self.open_and_clear = open_and_clear
        self.t = 100.0
        self.modes: list[str] = []
        self.actions: list = []
        self.outs: list = []

    def tick(self, mission: RouteMission, request=None, dt: float = 0.033, **over):
        kw = dict(
            now=self.t,
            request=request,
            armed=True,
            rc_live=True,
            sticks_neutral=True,
            active_mode=self.mode,
            waypoint_completed=self.wp_completed,
            waypoint_timed_out_reason=self.wp_timeout,
            gate_pass_state=self.gate,
            gate_pass_exit_reason=self.gate_exit,
            gate_pass_open_and_clear=self.open_and_clear,
        )
        kw.update(over)
        out = mission.tick(RouteMissionInput(**kw))
        self._apply(out)
        self._progress()
        self.t += dt
        self.outs.append(out)
        self.actions.append(out.action)
        self.modes.append(self.mode)
        return out

    def run(self, mission: RouteMission, ticks: int, **over):
        out = None
        for _ in range(ticks):
            out = self.tick(mission, **over)
        return out

    def _apply(self, out) -> None:
        action = out.action
        payload = out.action_payload or {}
        if action == ACTION_START_WAYPOINT_NAV:
            self.mode = "WAYPOINT_NAV"
            self.wp_ticks = 0
            self.wp_completed = False
            self.wp_timeout = None
            self.gate = "IDLE"
            self.gate_exit = None
        elif action == ACTION_START_GATE_WATCH:
            self.mode = "GATE_PASS"
            self.gate = "WATCHING_CLOSED"
            self.gate_exit = None
            self.wp_completed = False
        elif action == ACTION_START_GATE_ALREADY_OPEN:
            self.mode = "GATE_PASS"
            self.gate = "CONFIRM_OPEN"
            self.gate_exit = None
            self.wp_completed = False
        elif action == ACTION_SEND_GATE_GO:
            if self.gate == "CONFIRM_OPEN":
                self.gate = "SURVEY"
        elif action == ACTION_HOLD_AUTONOMOUS:
            # Stay autonomous with zero drive; never a hop to MANUAL.
            if self.mode == "MANUAL":
                self.mode = "GATE_PASS"
        elif action == ACTION_START_LOCAL_PATH:
            self.mode = str(payload.get("kind") or "EXIT_INDOOR")
        elif action == ACTION_START_LOCK_RUN:
            self.mode = "LOCK_RUN"
        elif action == ACTION_START_BRIDGE_CROSS:
            self.mode = "BRIDGE_CROSS"
        elif action == ACTION_STOP_TO_MANUAL:
            self.mode = "MANUAL"
            self.gate = "IDLE"

    def _progress(self) -> None:
        if (
            self.mode == "WAYPOINT_NAV"
            and not self.wp_completed
            and self.wp_timeout is None
        ):
            self.wp_ticks += 1
            if self.wp_ticks >= self.wp_ticks_needed:
                self.wp_completed = True
        nxt = {
            "WATCHING_CLOSED": "WATCHING_OPEN",
            "WATCHING_OPEN": "SURVEY",
            "SURVEY": "COMMITTING",
            "COMMITTING": "COMPLETE",
        }.get(self.gate)
        if nxt is not None:
            self.gate = nxt
            if nxt == "COMPLETE":
                self.gate_exit = "complete"


# ----------------------------------------------------------------- schema


def test_valid_route_parses_with_typed_segments():
    route = full_route()
    assert route.version == 2
    assert route.name == "garage_to_barn"
    assert len(route) == 4
    assert [s.id for s in route.segments] == ["seg_1", "seg_2", "seg_3", "seg_4"]
    assert route.segments[0].waypoints[0].lat == pytest.approx(44.0)
    assert route.segments[1].gate_kind == "farm"
    assert route.segments[1].start_mode == "watch"
    assert route.segments[1].stage_heading_deg == pytest.approx(97.5)
    assert all(s.executable for s in route.segments)


def test_route_v2_round_trips_through_dump_and_parse():
    route = full_route()
    obj = dump_route_v2(route)
    assert isinstance(obj, dict)
    json.dumps(obj)  # JSON-safe
    assert parse_route_v2(obj) == route


def test_load_route_v2_reads_a_file(tmp_path):
    p = tmp_path / "garage_to_barn.json"
    p.write_text(json.dumps(route_obj([drive_seg("seg_1"), gate_seg("seg_2")])))
    route = load_route_v2(p)
    assert len(route) == 2
    assert route.segments[1].type == "GATE_PASS"


def test_legacy_load_waypoints_fails_closed_on_a_route_v2_file(tmp_path):
    """The point of the OBJECT shape: the old loader cannot read a route."""
    p = tmp_path / "route.json"
    p.write_text(json.dumps(route_obj([drive_seg("seg_1")])))
    with pytest.raises((TypeError, KeyError)):
        load_waypoints(p)


def test_a_legacy_waypoint_list_is_not_a_route_v2(tmp_path):
    legacy = [{"lat": 44.0, "lon": -123.0, "name": "a"}]
    p = tmp_path / "legacy.json"
    p.write_text(json.dumps(legacy))
    assert len(load_waypoints(p)) == 1          # still a valid legacy file
    with pytest.raises(RouteSchemaError):
        parse_route_v2(legacy)
    with pytest.raises(RouteSchemaError):
        load_route_v2(p)


def test_phase2_and_phase3_segments_parse_and_are_executable():
    """id + type is still a valid route. The mission supplies the safe defaults."""
    for seg_type in (EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN, BRIDGE_CROSS):
        route = parse_route_v2(route_obj([{"id": "seg_1", "type": seg_type}]))
        assert route.segments[0].type == seg_type
        assert route.segments[0].executable
        assert seg_type in EXECUTABLE_SEGMENT_TYPES
        assert parse_route_v2(dump_route_v2(route)) == route


BAD_ROUTES = {
    "list_not_object": [{"lat": 1.0, "lon": 2.0}],
    "not_a_mapping": "garage_to_barn",
    "wrong_version": route_obj([drive_seg("seg_1")]) | {"version": 1},
    "bool_version": route_obj([drive_seg("seg_1")]) | {"version": True},
    "no_name": {"version": 2, "segments": [drive_seg("seg_1")]},
    "blank_name": route_obj([drive_seg("seg_1")], name="   "),
    "no_segments": {"version": 2, "name": "r"},
    "empty_segments": route_obj([]),
    "segments_not_a_list": {"version": 2, "name": "r", "segments": {}},
    "segment_not_an_object": route_obj(["seg_1"]),
    "missing_id": route_obj([{"type": "DRIVE_RTK", "waypoints": []}]),
    "blank_id": route_obj([drive_seg("")]),
    "duplicate_ids": route_obj([drive_seg("seg_1"), gate_seg("seg_1")]),
    "unknown_type": route_obj([{"id": "seg_1", "type": "TELEPORT"}]),
    "unknown_route_key": route_obj([drive_seg("seg_1")]) | {"speed": 9},
    "unknown_segment_key": route_obj([drive_seg("seg_1", oops=1)]),
    "drive_without_waypoints": route_obj([drive_seg("seg_1", waypoints=[])]),
    "drive_waypoints_not_a_list": route_obj([drive_seg("seg_1", waypoints={})]),
    "waypoint_missing_lat": route_obj([drive_seg("seg_1", waypoints=[{"lon": -123.0}])]),
    "waypoint_lat_out_of_range": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": 91.0, "lon": -123.0}])]
    ),
    "waypoint_lon_out_of_range": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": 44.0, "lon": 181.0}])]
    ),
    "waypoint_lat_nan": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": float("nan"), "lon": -123.0}])]
    ),
    "waypoint_lon_inf": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": 44.0, "lon": float("inf")}])]
    ),
    "waypoint_lat_is_a_string": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": "44.0", "lon": -123.0}])]
    ),
    "waypoint_unknown_key": route_obj(
        [drive_seg("seg_1", waypoints=[{"lat": 44.0, "lon": -123.0, "alt": 7}])]
    ),
    "arrive_heading_nan": route_obj([drive_seg("seg_1", arrive_heading_deg=float("nan"))]),
    "arrive_heading_out_of_range": route_obj([drive_seg("seg_1", arrive_heading_deg=400.0)]),
    "speed_byte_zero": route_obj([drive_seg("seg_1", max_speed_byte=0)]),
    "speed_byte_too_high": route_obj([drive_seg("seg_1", max_speed_byte=200)]),
    "speed_byte_float": route_obj([drive_seg("seg_1", max_speed_byte=40.0)]),
    "arrival_radius_zero": route_obj([drive_seg("seg_1", arrival_radius_m=0.0)]),
    "arrival_radius_huge": route_obj([drive_seg("seg_1", arrival_radius_m=500.0)]),
    "gate_bad_kind": route_obj([gate_seg("seg_1", gate_kind="sliding")]),
    "gate_bad_start_mode": route_obj([gate_seg("seg_1", start_mode="auto")]),
    "gate_missing_stage_lat": route_obj(
        [{k: v for k, v in gate_seg("seg_1").items() if k != "stage_lat"}]
    ),
    "gate_missing_heading": route_obj(
        [{k: v for k, v in gate_seg("seg_1").items() if k != "stage_heading_deg"}]
    ),
    "gate_stage_heading_nan": route_obj([gate_seg("seg_1", stage_heading_deg=float("nan"))]),
    "gate_stage_lat_out_of_range": route_obj([gate_seg("seg_1", stage_lat=-91.0)]),
    "gate_half_clear_point": route_obj([gate_seg("seg_1", clear_lat=44.0)]),
    "gate_clear_lon_out_of_range": route_obj(
        [gate_seg("seg_1", clear_lat=44.0, clear_lon=-999.0)]
    ),
    "indoor_unknown_key": route_obj([{"id": "a", "type": "EXIT_INDOOR", "oops": 1}]),
    "indoor_distance_zero": route_obj([{"id": "a", "type": "EXIT_INDOOR", "distance_m": 0}]),
    "indoor_distance_huge": route_obj([{"id": "a", "type": "EXIT_INDOOR", "distance_m": 21}]),
    "indoor_bad_path_xy": route_obj([{"id": "a", "type": "ENTER_INDOOR", "path_xy": [[1.0]]}]),
    "lock_displacement_true": route_obj(
        [{"id": "a", "type": "LOCK_RUN", "displacement_lock_enabled": True}]
    ),
    "bridge_detour_true": route_obj(
        [{"id": "a", "type": "BRIDGE_CROSS", "detour_allowed": True}]
    ),
    "bridge_pivot_true": route_obj(
        [{"id": "a", "type": "BRIDGE_CROSS", "allow_in_place_pivot": True}]
    ),
    "bridge_waypoint_missing_lon": route_obj(
        [{"id": "a", "type": "BRIDGE_CROSS", "waypoints": [{"lat": 44.0}]}]
    ),
}


@pytest.mark.parametrize("case", sorted(BAD_ROUTES))
def test_invalid_routes_are_refused(case):
    with pytest.raises(RouteSchemaError):
        parse_route_v2(BAD_ROUTES[case])


def test_load_route_v2_refuses_broken_json_and_missing_files(tmp_path):
    p = tmp_path / "broken.json"
    p.write_text("{not json")
    with pytest.raises(RouteSchemaError):
        load_route_v2(p)
    with pytest.raises(RouteSchemaError):
        load_route_v2(tmp_path / "nope.json")


def test_valid_optional_fields_are_kept():
    route = parse_route_v2(
        route_obj([
            drive_seg("seg_1", arrive_heading_deg=-97.5, max_speed_byte=40,
                      arrival_radius_m=1.5),
            gate_seg("seg_2", clear_lat=44.002, clear_lon=-123.002),
        ]) | {"created_iso": "2026-12-13T12:00:00"}
    )
    seg = route.segments[0]
    assert seg.arrive_heading_deg == pytest.approx(-97.5)
    assert seg.max_speed_byte == 40
    assert seg.arrival_radius_m == pytest.approx(1.5)
    assert route.segments[1].clear_lat == pytest.approx(44.002)
    assert route.created_iso == "2026-12-13T12:00:00"
    assert parse_route_v2(dump_route_v2(route)) == route


# ------------------------------------------------------- the whole mission


def test_full_mission_completes_without_a_single_manual_hop():
    mission = RouteMission(full_route(), RouteMissionConfig())
    rig = Rig()

    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.segment_id == "seg_1"
    assert out.action_payload["waypoints"][0]["lat"] == pytest.approx(44.0)

    # Leg 1 -> watched gate -> leg 2, all without touching the sticks.
    for _ in range(40):
        out = rig.tick(mission)
        if out.awaiting_operator_go:
            break
    assert out.awaiting_operator_go, rig.actions
    assert out.segment_id == "seg_4"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    assert mission.state is RouteMissionState.RUNNING
    assert rig.mode != "MANUAL"

    # The operator-gated leg does not start without the press.
    for _ in range(5):
        out = rig.tick(mission)
        assert out.awaiting_operator_go
        assert out.action == ACTION_HOLD_AUTONOMOUS

    out = rig.tick(mission, request=RouteMissionRequest.OPERATOR_GO)
    assert out.action == ACTION_START_GATE_WATCH
    assert not out.awaiting_operator_go

    for _ in range(10):
        out = rig.tick(mission)
        if out.state is RouteMissionState.COMPLETE:
            break
    assert out.state is RouteMissionState.COMPLETE, (rig.actions, rig.modes)
    assert out.action == ACTION_STOP_TO_MANUAL
    assert out.status["completed_segments"] == ["seg_1", "seg_2", "seg_3", "seg_4"]
    assert out.pause_reason is None and out.abort_reason is None

    # THE invariant: MANUAL appears only on the tick that ends the route, and
    # STOP_TO_MANUAL is never emitted between two autonomous legs.
    stop_ticks = [i for i, a in enumerate(rig.actions) if a == ACTION_STOP_TO_MANUAL]
    assert stop_ticks == [len(rig.actions) - 1]
    assert rig.modes[:-1].count("MANUAL") == 0
    assert rig.modes[-1] == "MANUAL"
    # Every leg was started directly from inside autonomy.
    starts = [i for i, a in enumerate(rig.actions) if a in AUTONOMOUS_START_ACTIONS]
    assert len(starts) == 4
    for i in starts[1:]:
        assert rig.modes[i - 1] != "MANUAL"


def test_segment_boundary_starts_the_next_leg_on_the_same_tick():
    """The completing tick itself carries the next leg's start action."""
    mission = RouteMission(
        parse_route_v2(route_obj([drive_seg("seg_1"), gate_seg("seg_2")])),
        RouteMissionConfig(),
    )
    rig = Rig(wp_ticks=2)
    rig.tick(mission, request=RouteMissionRequest.START)
    out = None
    for _ in range(6):
        out = rig.tick(mission)
        if out.action == ACTION_START_GATE_WATCH:
            break
    assert out.action == ACTION_START_GATE_WATCH
    assert out.segment_id == "seg_2"
    assert out.state is RouteMissionState.RUNNING
    assert ACTION_STOP_TO_MANUAL not in rig.actions
    assert "MANUAL" not in rig.modes


def test_an_already_open_gate_starts_in_confirm_and_gets_a_relayed_go():
    mission = RouteMission(parse_route_v2(route_obj([gate_seg("seg_1")])))
    rig = Rig(open_and_clear=True)
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.action == ACTION_START_GATE_ALREADY_OPEN
    assert out.action_payload["already_open"] is True
    out = rig.tick(mission)
    assert out.action == ACTION_SEND_GATE_GO
    for _ in range(6):
        out = rig.tick(mission)
        if out.state is RouteMissionState.COMPLETE:
            break
    assert out.state is RouteMissionState.COMPLETE
    assert out.status["gate_go_sent"] == 1


def test_no_go_is_relayed_when_the_gate_is_not_open_and_clear():
    mission = RouteMission(parse_route_v2(route_obj([gate_seg("seg_1")])))
    rig = Rig(open_and_clear=False)
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.gate = "CONFIRM_OPEN"
    for _ in range(4):
        out = rig.tick(mission)
        assert out.action != ACTION_SEND_GATE_GO
    assert out.status["gate_go_sent"] == 0


# ------------------------------------------------------------ pause/resume


def _running_drive_mission(**cfg):
    mission = RouteMission(
        parse_route_v2(route_obj([drive_seg("seg_1"), drive_seg("seg_2")])),
        RouteMissionConfig(**cfg),
    )
    rig = Rig(wp_ticks=50)
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.tick(mission)
    assert mission.state is RouteMissionState.RUNNING
    return mission, rig


def test_waypoint_timeout_pauses_and_resume_restarts_the_leg():
    mission, rig = _running_drive_mission()
    rig.wp_timeout = "no_rtk_fix"
    out = rig.tick(mission)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "waypoint_timeout:no_rtk_fix"
    assert out.action == ACTION_HOLD_AUTONOMOUS

    # A paused mission keeps holding and never starts a leg by itself.
    for _ in range(3):
        out = rig.tick(mission)
        assert out.state is RouteMissionState.PAUSED
        assert out.action == ACTION_HOLD_AUTONOMOUS

    rig.wp_timeout = None
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.segment_id == "seg_1"
    assert out.pause_reason is None


@pytest.mark.parametrize("flag", [True, 1, "yes"])
def test_a_leg_ending_off_the_detour_line_pauses_instead_of_advancing(flag):
    """The completing tick with the detour still off the line starts nothing."""
    mission, rig = _running_drive_mission()
    rig.wp_completed = True
    out = rig.tick(mission, detour_off_centreline=flag)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "detour_off_centreline"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    assert out.segment_id == "seg_1"
    assert mission.snapshot()["completed_segments"] == []
    # No timer and no change in the world releases it: only RESUME.
    for _ in range(100):
        out = rig.tick(mission, detour_off_centreline=False)
        assert out.state is RouteMissionState.PAUSED
        assert out.action == ACTION_HOLD_AUTONOMOUS
        assert out.segment_id == "seg_1"
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.segment_id == "seg_1"


def test_detour_flag_defaults_off_and_the_leg_hands_over_as_before():
    mission, rig = _running_drive_mission()
    rig.wp_completed = True
    out = rig.tick(mission)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.segment_id == "seg_2"


def test_gate_abort_pauses_with_the_gate_reason():
    mission = RouteMission(parse_route_v2(route_obj([gate_seg("seg_1")])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.gate = "ABORTED"
    rig.gate_exit = "person_close"
    out = rig.tick(mission)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "gate_abort:person_close"
    assert out.action == ACTION_HOLD_AUTONOMOUS

    rig.gate = "IDLE"
    rig.gate_exit = None
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_GATE_WATCH


def test_a_gate_that_drops_back_to_idle_without_completing_fails_closed():
    mission = RouteMission(parse_route_v2(route_obj([gate_seg("seg_1")])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.tick(mission)                      # WATCHING_OPEN: the gate is live
    rig.gate = "IDLE"
    rig.gate_exit = "gap_lost"
    out = rig.tick(mission)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "gate_abort:gap_lost"


def test_operator_pause_then_resume():
    mission, rig = _running_drive_mission()
    out = rig.tick(mission, request=RouteMissionRequest.PAUSE)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "operator_pause"
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_WAYPOINT_NAV


@pytest.mark.parametrize(
    "flags,reason",
    [
        ({"person_hold_active": True}, "person_hold"),
        ({"charger_inhibit": True}, "charger_inhibit"),
        ({"pack_guard_block": True}, "pack_guard_block"),
    ],
)
def test_blocking_conditions_pause_a_running_route(flags, reason):
    mission, rig = _running_drive_mission()
    out = rig.tick(mission, **flags)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == reason
    assert out.action == ACTION_HOLD_AUTONOMOUS


def test_person_hold_pause_can_be_disabled_by_config():
    mission, rig = _running_drive_mission(pause_on_person_hold=False)
    out = rig.tick(mission, person_hold_active=True)
    assert out.state is RouteMissionState.RUNNING


def test_segment_timeout_pauses_when_configured():
    mission, rig = _running_drive_mission(segment_timeout_s=1.0)
    out = rig.run(mission, 40)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "segment_timeout"


@pytest.mark.parametrize(
    "flags,refusal",
    [
        ({"sticks_neutral": False}, "sticks_not_neutral"),
        ({"person_hold_active": True}, "person_hold_active"),
        ({"charger_inhibit": True}, "charger_inhibit"),
        ({"pack_guard_block": True}, "pack_guard_block"),
    ],
)
def test_resume_is_refused_until_it_is_safe(flags, refusal):
    mission, rig = _running_drive_mission()
    rig.tick(mission, request=RouteMissionRequest.PAUSE)
    out = rig.tick(mission, request=RouteMissionRequest.RESUME, **flags)
    assert out.state is RouteMissionState.PAUSED
    assert out.status["refused"] == f"resume_refused:{refusal}"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    # And it resumes once the condition clears.
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING


def test_a_stick_override_while_paused_does_not_abort():
    mission, rig = _running_drive_mission()
    rig.tick(mission, request=RouteMissionRequest.PAUSE)
    out = rig.tick(mission, sticks_neutral=False)
    assert out.state is RouteMissionState.PAUSED
    assert out.abort_reason is None


# ----------------------------------------------------------------- aborts


@pytest.mark.parametrize(
    "flags,request_,reason",
    [
        ({"armed": False}, None, "disarmed"),
        ({"phone_estop": True}, None, "phone_estop"),
        ({"rc_live": False}, None, "rc_link_lost"),
        ({"sticks_neutral": False}, None, "stick_override"),
        ({}, RouteMissionRequest.CANCEL, "cancel"),
    ],
)
def test_running_route_aborts_cleanly(flags, request_, reason):
    mission, rig = _running_drive_mission()
    out = rig.tick(mission, request=request_, **flags)
    assert out.state is RouteMissionState.ABORTED
    assert out.abort_reason == reason
    assert out.action == ACTION_STOP_TO_MANUAL
    assert out.pause_reason is None
    assert rig.mode == "MANUAL"


@pytest.mark.parametrize(
    "flags,request_,reason",
    [
        ({"armed": False}, None, "disarmed"),
        ({"phone_estop": True}, None, "phone_estop"),
        ({"rc_live": False}, None, "rc_link_lost"),
        ({}, RouteMissionRequest.CANCEL, "cancel"),
    ],
)
def test_paused_route_aborts_on_the_hard_blocks_too(flags, request_, reason):
    mission, rig = _running_drive_mission()
    rig.tick(mission, request=RouteMissionRequest.PAUSE)
    out = rig.tick(mission, request=request_, **flags)
    assert out.state is RouteMissionState.ABORTED
    assert out.abort_reason == reason


def test_an_aborted_route_needs_a_fresh_start():
    mission, rig = _running_drive_mission()
    rig.tick(mission, armed=False)
    assert mission.state is RouteMissionState.ABORTED
    for req in (None, RouteMissionRequest.RESUME, RouteMissionRequest.OPERATOR_GO,
                RouteMissionRequest.PAUSE):
        out = rig.tick(mission, request=req)
        assert out.state is RouteMissionState.ABORTED
        assert out.action is None
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.RUNNING
    assert out.segment_index == 0
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.abort_reason is None


@pytest.mark.parametrize(
    "flags,refusal",
    [
        ({"armed": False}, "not_armed"),
        ({"rc_live": False}, "rc_link_stale"),
        ({"sticks_neutral": False}, "sticks_not_neutral"),
        ({"phone_estop": True}, "phone_estop"),
        ({"charger_inhibit": True}, "charger_inhibit"),
        ({"pack_guard_block": True}, "pack_guard_block"),
        ({"person_hold_active": True}, "person_hold_active"),
        ({"now": float("nan")}, "clock_invalid"),
    ],
)
def test_start_is_refused_when_it_is_not_safe(flags, refusal):
    mission = RouteMission(full_route())
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START, **flags)
    assert out.state is RouteMissionState.IDLE
    assert out.action is None
    assert out.status["refused"] == f"start_refused:{refusal}"
    assert rig.mode == "MANUAL"


def test_an_idle_mission_does_nothing_without_a_start():
    mission = RouteMission(full_route())
    rig = Rig()
    for req in (None, RouteMissionRequest.RESUME, RouteMissionRequest.PAUSE,
                RouteMissionRequest.OPERATOR_GO, RouteMissionRequest.CANCEL):
        out = rig.tick(mission, request=req)
        assert out.state is RouteMissionState.IDLE
        assert out.action is None
    assert rig.mode == "MANUAL"


# ------------------------------------------------------- phase 2 and phase 3


def indoor_seg(seg_id: str, kind: str = "EXIT_INDOOR", **over) -> dict:
    seg = {
        "id": seg_id,
        "type": kind,
        "distance_m": 2.0,
        "heading_deg": 90.0,
    }
    seg.update(over)
    return seg


def _exit_mission():
    return RouteMission(parse_route_v2(route_obj([indoor_seg("garage")])))


def test_exit_indoor_pauses_without_an_explicit_unplugged_confirm():
    mission = _exit_mission()
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "start_refused:charger_lead_unplugged_not_confirmed"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    assert ACTION_START_LOCAL_PATH not in rig.actions
    assert rig.mode != "MANUAL"
    # A truthy stand-in is not a confirmation, and RESUME does not sneak past it.
    for confirm in (1, "yes"):
        out = rig.tick(
            mission,
            request=RouteMissionRequest.RESUME,
            charger_lead_unplugged_confirmed=confirm,
        )
        assert out.state is RouteMissionState.PAUSED
        assert out.pause_reason == "start_refused:charger_lead_unplugged_not_confirmed"
        assert out.action == ACTION_HOLD_AUTONOMOUS
    assert ACTION_START_LOCAL_PATH not in rig.actions


def test_exit_indoor_starts_once_the_lead_is_confirmed_and_can_be_resumed():
    mission = _exit_mission()
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    out = rig.tick(
        mission,
        request=RouteMissionRequest.RESUME,
        charger_lead_unplugged_confirmed=True,
    )
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_LOCAL_PATH
    assert out.action_payload["kind"] == "EXIT_INDOOR"
    assert out.action_payload["distance_m"] == pytest.approx(2.0)
    assert out.action_payload["heading_deg"] == pytest.approx(90.0)
    assert out.action_payload["charger_lead_unplugged_confirmed"] is True
    assert rig.mode == "EXIT_INDOOR"

    out = rig.tick(
        mission,
        charger_lead_unplugged_confirmed=True,
        active_mode="EXIT_INDOOR",
        local_path_state="RUNNING",
    )
    assert out.state is RouteMissionState.RUNNING
    assert out.action is None

    out = rig.tick(
        mission,
        charger_lead_unplugged_confirmed=True,
        active_mode="EXIT_INDOOR",
        local_path_state="COMPLETE",
    )
    assert out.state is RouteMissionState.COMPLETE
    assert out.action == ACTION_STOP_TO_MANUAL
    assert out.status["completed_segments"] == ["garage"]
    assert rig.modes[:-1].count("MANUAL") == 0


def test_exit_indoor_confirm_is_latched_only_while_it_stays_true():
    """Unplugging again mid-leg pauses. The leg does not coast."""
    mission = _exit_mission()
    rig = Rig()
    rig.tick(
        mission,
        request=RouteMissionRequest.START,
        charger_lead_unplugged_confirmed=True,
    )
    out = rig.tick(
        mission,
        charger_lead_unplugged_confirmed=False,
        active_mode="EXIT_INDOOR",
        local_path_state="RUNNING",
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "start_refused:charger_lead_unplugged_not_confirmed"
    assert out.action == ACTION_HOLD_AUTONOMOUS


def test_enter_indoor_does_not_require_the_charger_confirm():
    mission = RouteMission(
        parse_route_v2(route_obj([
            indoor_seg("barn", "ENTER_INDOOR", distance_m=1.5, heading_deg=180.0,
                       path_xy=[[1.0, 0.0]]),
        ]))
    )
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_LOCAL_PATH
    assert out.action_payload["kind"] == "ENTER_INDOOR"
    assert out.action_payload["charger_lead_unplugged_confirmed"] is False
    assert out.action_payload["path_xy"] == [[1.0, 0.0]]
    assert rig.mode == "ENTER_INDOOR"
    out = rig.tick(mission, active_mode="ENTER_INDOOR", local_path_state="COMPLETE")
    assert out.state is RouteMissionState.COMPLETE
    assert out.status["completed_segments"] == ["barn"]


def test_lock_run_starts_with_the_displacement_lock_forced_off_and_completes_on_heading():
    mission = RouteMission(parse_route_v2(route_obj([{"id": "outdoor", "type": "LOCK_RUN"}])))
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_LOCK_RUN
    assert out.action_payload["displacement_lock_enabled"] is False
    assert rig.mode == "LOCK_RUN"

    out = rig.tick(
        mission,
        active_mode="LOCK_RUN",
        lock_run_state="DRIVING",
        displacement_lock_enabled=False,
    )
    assert out.state is RouteMissionState.RUNNING
    assert out.action is None

    out = rig.tick(
        mission,
        active_mode="LOCK_RUN",
        lock_run_state="DRIVING",
        lock_run_heading_locked=True,
        displacement_lock_enabled=False,
    )
    assert out.state is RouteMissionState.COMPLETE
    assert out.action == ACTION_STOP_TO_MANUAL
    assert out.status["completed_segments"] == ["outdoor"]


@pytest.mark.parametrize("reason", ["timeout", "rtk_wait_timeout", "cancel"])
def test_lock_run_pauses_on_timeout_or_abort(reason):
    mission = RouteMission(parse_route_v2(route_obj([{"id": "outdoor", "type": "LOCK_RUN"}])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    out = rig.tick(
        mission,
        active_mode="LOCK_RUN",
        lock_run_state="ABORTED",
        lock_run_exit_reason=reason,
        displacement_lock_enabled=False,
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == reason
    assert out.action == ACTION_HOLD_AUTONOMOUS
    # RESUME restarts the leg. It does not continue an aborted creep.
    out = rig.tick(mission, request=RouteMissionRequest.RESUME)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_LOCK_RUN
    assert out.action_payload["displacement_lock_enabled"] is False


def test_lock_run_pauses_if_the_displacement_lock_comes_back_on():
    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "outdoor", "type": "LOCK_RUN", "displacement_lock_enabled": False},
    ])))
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.action_payload["displacement_lock_enabled"] is False
    out = rig.tick(
        mission,
        active_mode="LOCK_RUN",
        lock_run_state="DRIVING",
        lock_run_heading_locked=True,
        displacement_lock_enabled=True,
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "displacement_lock_enabled"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    assert out.status["completed_segments"] == []


def test_bridge_cross_starts_with_no_detour_and_no_pivot_and_completes_when_clear():
    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 6.0,
         "waypoints": [{"lat": 44.05, "lon": -123.1, "name": ""}],
         "detour_allowed": False, "allow_in_place_pivot": False},
    ])))
    rig = Rig()
    out = rig.tick(mission, request=RouteMissionRequest.START)
    assert out.state is RouteMissionState.RUNNING
    assert out.action == ACTION_START_BRIDGE_CROSS
    assert out.action_payload["detour_allowed"] is False
    assert out.action_payload["allow_in_place_pivot"] is False
    assert out.action_payload["waypoints"][0]["lat"] == pytest.approx(44.05)
    assert rig.mode == "BRIDGE_CROSS"

    out = rig.tick(mission, active_mode="BRIDGE_CROSS", bridge_verdict="SAFE")
    assert out.state is RouteMissionState.RUNNING
    assert out.action is None

    out = rig.tick(
        mission,
        active_mode="BRIDGE_CROSS",
        bridge_verdict="SAFE",
        bridge_completed=True,
    )
    assert out.state is RouteMissionState.COMPLETE
    assert out.status["completed_segments"] == ["bridge"]


@pytest.mark.parametrize("verdict", ["STOP_HOLE", "STOP_EDGE", "STOP_OBSTACLE", "STOP_UNSUPPORTED"])
def test_bridge_cross_pauses_immediately_on_a_stop_verdict(verdict):
    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    out = rig.tick(mission, active_mode="BRIDGE_CROSS", bridge_verdict="SAFE")
    assert out.state is RouteMissionState.RUNNING
    out = rig.tick(mission, active_mode="BRIDGE_CROSS", bridge_verdict=verdict)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == verdict
    assert out.action == ACTION_HOLD_AUTONOMOUS
    # The stop is still there, so RESUME does not drive onto it.
    out = rig.tick(
        mission,
        request=RouteMissionRequest.RESUME,
        bridge_verdict=verdict,
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == verdict
    assert rig.actions.count(ACTION_START_BRIDGE_CROSS) == 1


def test_bridge_cross_refuses_to_start_onto_a_hole():
    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ])))
    rig = Rig()
    out = rig.tick(
        mission,
        request=RouteMissionRequest.START,
        bridge_verdict="STOP_HOLE",
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "STOP_HOLE"
    assert ACTION_START_BRIDGE_CROSS not in rig.actions


def test_bridge_cross_without_a_positive_distance_pauses():
    """No length, or a non-positive length, never starts a creep."""
    mission = RouteMission(parse_route_v2(route_obj([{"id": "bridge", "type": "BRIDGE_CROSS"}])))
    rig = Rig()
    out = rig.tick(
        mission, request=RouteMissionRequest.START, bridge_verdict="SAFE",
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "bridge_missing_distance"
    assert out.action == ACTION_HOLD_AUTONOMOUS
    assert ACTION_START_BRIDGE_CROSS not in rig.actions

    zero = RouteMission(RouteV2(
        name="deck",
        segments=(RouteSegment(id="bridge", type=BRIDGE_CROSS, distance_m=0.0),),
    ))
    rig = Rig()
    out = rig.tick(zero, request=RouteMissionRequest.START, bridge_verdict="SAFE")
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "bridge_missing_distance"
    assert ACTION_START_BRIDGE_CROSS not in rig.actions


def test_bridge_cross_pauses_on_an_in_place_pivot_or_a_detour():
    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    out = rig.tick(
        mission,
        active_mode="BRIDGE_CROSS",
        bridge_verdict="SAFE",
        bridge_pivot=True,
    )
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "bridge_pivot"

    mission = RouteMission(parse_route_v2(route_obj([
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ])))
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    out = rig.tick(
        mission,
        active_mode="BRIDGE_CROSS",
        bridge_verdict="SAFE",
        bridge_detour=True,
    )
    assert out.pause_reason == "bridge_detour"
    assert out.action == ACTION_HOLD_AUTONOMOUS


def test_indoor_and_bridge_teach_fields_round_trip():
    route = parse_route_v2(route_obj([
        indoor_seg(
            "garage", "EXIT_INDOOR",
            label="garage_exit", start_ts=1.5, end_ts=4.0,
            path_xy=[[0.0, 0.0], [2.0, 0.1]],
        ),
        {"id": "outdoor", "type": "LOCK_RUN", "label": "lock",
         "displacement_lock_enabled": False},
        {"id": "deck", "type": "BRIDGE_CROSS", "label": "creek",
         "distance_m": 3.0, "detour_allowed": False, "allow_in_place_pivot": False,
         "waypoints": [{"lat": 44.05, "lon": -123.1, "name": "far"}]},
        indoor_seg("barn", "ENTER_INDOOR", label="barn_entry", start_ts=9.0, end_ts=12.0),
    ]))
    assert route.segments[0].start_ts == pytest.approx(1.5)
    assert route.segments[0].path_xy[1] == (2.0, 0.1)
    assert route.segments[1].displacement_lock_enabled is False
    assert route.segments[2].detour_allowed is False
    assert route.segments[2].allow_in_place_pivot is False
    assert parse_route_v2(dump_route_v2(route)) == route


def test_eight_leg_route_never_hops_through_manual():
    """Garage, lock, yard, red gate, pasture, bridge, wire gate, barn."""
    route = parse_route_v2(route_obj([
        indoor_seg("garage"),
        {"id": "outdoor", "type": "LOCK_RUN"},
        drive_seg("yard", n=1),
        gate_seg("red_gate", "watch"),
        drive_seg("pasture", n=1),
        {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 8.0},
        gate_seg("wire_gate", "operator"),
        indoor_seg("barn", "ENTER_INDOOR"),
    ]))
    mission = RouteMission(route)
    rig = Rig(wp_ticks=2)
    confirm = {"charger_lead_unplugged_confirmed": True}

    out = rig.tick(mission, request=RouteMissionRequest.START, **confirm)
    assert out.action == ACTION_START_LOCAL_PATH
    assert out.segment_id == "garage"
    out = rig.tick(mission, local_path_state="COMPLETE", active_mode="EXIT_INDOOR", **confirm)
    assert out.action == ACTION_START_LOCK_RUN
    assert out.action_payload["displacement_lock_enabled"] is False

    out = rig.tick(
        mission, lock_run_heading_locked=True, lock_run_state="DRIVING",
        active_mode="LOCK_RUN", displacement_lock_enabled=False,
    )
    assert out.action == ACTION_START_WAYPOINT_NAV
    assert out.segment_id == "yard"

    out = None
    for _ in range(8):
        out = rig.tick(mission)
        if out.action == ACTION_START_GATE_WATCH:
            break
    assert out.action == ACTION_START_GATE_WATCH
    assert out.segment_id == "red_gate"

    for _ in range(12):
        out = rig.tick(mission)
        if out.segment_id == "pasture" and out.action == ACTION_START_WAYPOINT_NAV:
            break
    assert out.segment_id == "pasture"

    for _ in range(8):
        out = rig.tick(mission)
        if out.action == ACTION_START_BRIDGE_CROSS:
            break
    assert out.action == ACTION_START_BRIDGE_CROSS
    assert out.action_payload["detour_allowed"] is False
    assert out.action_payload["allow_in_place_pivot"] is False

    out = rig.tick(mission, bridge_verdict="SAFE", bridge_completed=True, active_mode="BRIDGE_CROSS")
    assert out.awaiting_operator_go
    assert out.segment_id == "wire_gate"
    assert out.action == ACTION_HOLD_AUTONOMOUS

    out = rig.tick(mission, request=RouteMissionRequest.OPERATOR_GO)
    assert out.action == ACTION_START_GATE_WATCH

    for _ in range(12):
        out = rig.tick(mission)
        if out.action == ACTION_START_LOCAL_PATH and out.segment_id == "barn":
            break
    assert out.action == ACTION_START_LOCAL_PATH
    assert out.segment_id == "barn"
    assert out.action_payload["kind"] == "ENTER_INDOOR"

    out = rig.tick(mission, local_path_state="COMPLETE", active_mode="ENTER_INDOOR")
    assert out.state is RouteMissionState.COMPLETE
    assert out.action == ACTION_STOP_TO_MANUAL
    assert out.status["completed_segments"] == [
        "garage", "outdoor", "yard", "red_gate", "pasture", "bridge", "wire_gate", "barn",
    ]
    stop_ticks = [i for i, a in enumerate(rig.actions) if a == ACTION_STOP_TO_MANUAL]
    assert stop_ticks == [len(rig.actions) - 1]
    assert rig.modes[:-1].count("MANUAL") == 0
    starts = [i for i, a in enumerate(rig.actions) if a in AUTONOMOUS_START_ACTIONS]
    assert len(starts) == 8
    for i in starts[1:]:
        assert rig.modes[i - 1] != "MANUAL"


def test_a_leg_that_never_starts_pauses_instead_of_waiting_forever():
    mission = RouteMission(
        parse_route_v2(route_obj([drive_seg("seg_1")])),
        RouteMissionConfig(start_grace_s=0.5),
    )
    rig = Rig(wp_ticks=500)
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.mode = "MANUAL"                   # the controller refused the mode
    out = rig.run(mission, 30)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "waypoint_start_refused"


def test_a_gate_that_never_starts_pauses():
    mission = RouteMission(
        parse_route_v2(route_obj([gate_seg("seg_1")])),
        RouteMissionConfig(start_grace_s=0.5),
    )
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    rig.gate = "IDLE"                     # the gate refused the watch
    out = rig.run(mission, 30)
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "gate_start_refused"


def test_autonomy_lost_mid_leg_pauses():
    """FOLLOW_ME is not a route mode. MANUAL is not either."""
    mission, rig = _running_drive_mission()
    out = rig.tick(mission, active_mode="FOLLOW_ME")
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "autonomy_lost:FOLLOW_ME"
    assert out.action == ACTION_HOLD_AUTONOMOUS

    mission, rig = _running_drive_mission()
    out = rig.tick(mission, active_mode="MANUAL")
    assert out.state is RouteMissionState.PAUSED
    assert out.pause_reason == "autonomy_lost:MANUAL"


# ------------------------------------------------------------------ purity


def test_status_and_payloads_stay_json_safe():
    mission = RouteMission(full_route())
    rig = Rig()
    rig.tick(mission, request=RouteMissionRequest.START)
    for _ in range(30):
        out = rig.tick(mission)
        json.dumps(out.status)
        json.dumps(out.action_payload)
        assert out.action is None or isinstance(out.action, str)
        for value in out.status.values():
            assert not isinstance(value, float) or math.isfinite(value)


def test_output_carries_no_motor_command():
    mission = RouteMission(full_route())
    out = mission.tick(RouteMissionInput(now=1.0))
    for banned in ("v_cmd", "yaw_cmd", "left", "right", "drive", "byte"):
        assert not hasattr(out, banned)


@pytest.mark.parametrize(
    "module,allowed",
    [
        (
            "pi_app.control.route_mission",
            {"__future__", "math", "dataclasses", "enum", "typing",
             "pi_app", "pi_app.control", "pi_app.control.route_schema"},
        ),
        (
            "pi_app.control.route_schema",
            {"__future__", "json", "math", "dataclasses", "pathlib", "typing"},
        ),
    ],
)
def test_modules_stay_pure(module, allowed):
    import importlib

    mod = importlib.import_module(module)
    source = Path(mod.__file__).read_text()
    tree = ast.parse(source)
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name.split(".")[0] for alias in node.names)
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split(".")[0])
            imported.add(node.module)
    assert imported <= allowed, sorted(imported - allowed)
    for banned in ("time", "config", "depthai", "pi_app.hardware", "serial", "can",
                   "numpy", "RPi", "smbus2", "threading"):
        assert banned not in imported
    # No clock reads and no motor bytes anywhere in the source.
    for banned in ("monotonic", "time.time", "set_duty", "send_motor", "can0"):
        assert banned not in source
