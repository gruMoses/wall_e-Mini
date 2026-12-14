"""Route supervisor wired into the controller and the web API.

The controller is the only place that changes mode. RouteMission never
writes a motor byte. With no route started, waypoint completion still
returns to MANUAL. With a route started, DRIVE_RTK hands straight to
GATE_PASS and MANUAL appears only when the route is finished or aborted.
"""

from __future__ import annotations

import json
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

flask = pytest.importorskip("flask")

from config import OakWebViewerConfig  # noqa: E402
from pi_app.control.controller import Controller, RCInputs  # noqa: E402
from pi_app.control.gate_pass import GatePassOutput, GatePassRequest, GatePassState  # noqa: E402
from pi_app.control.mapping import CENTER_OUTPUT_VALUE  # noqa: E402
from pi_app.control.waypoint_nav import Waypoint, WaypointNavConfig, WaypointNavController  # noqa: E402
from pi_app.hardware.rtk_gps import GpsReading  # noqa: E402
from pi_app.web.oak_viewer import create_app  # noqa: E402

HERE = (40.0, -74.0)
FAR = (40.001, -74.0)


def _drive(seg_id="seg_drive", lat=HERE[0], lon=HERE[1], **over):
    seg = {
        "id": seg_id,
        "type": "DRIVE_RTK",
        "waypoints": [{"lat": lat, "lon": lon, "name": seg_id}],
        "arrive_heading_deg": None,
        "max_speed_byte": None,
        "arrival_radius_m": None,
    }
    seg.update(over)
    return seg


def _gate(seg_id="seg_gate"):
    return {
        "id": seg_id,
        "type": "GATE_PASS",
        "gate_kind": "farm",
        "start_mode": "watch",
        "stage_lat": HERE[0],
        "stage_lon": HERE[1],
        "stage_heading_deg": 90.0,
        "clear_lat": None,
        "clear_lon": None,
    }


def _route(segments, name="garage_to_barn"):
    return {"version": 2, "name": name, "segments": segments}


class FakeMotor:
    def __init__(self):
        self.commands = []

    def set_tracks(self, left_byte, right_byte):
        self.commands.append((left_byte, right_byte))

    def stop(self):
        self.commands.append(("stop", "stop"))

    def get_telemetry(self):
        return None


class FakeRelay:
    def set_armed(self, armed):
        pass


class FakeShutdown:
    def schedule_shutdown(self, delay_seconds):
        pass


class FakeImu:
    def __init__(self, heading_deg=0.0, age_s=0.02):
        self.heading = heading_deg
        self.age_s = age_s
        self.imu_reader = None

    def get_heading_deg(self):
        return self.heading

    def heading_age_s(self, now_s=None):
        return self.age_s

    def get_status(self):
        return MagicMock(
            heading_deg=self.heading,
            yaw_rate_dps=0.0,
            is_available=True,
            heading_stale=False,
            pid_error_deg=0.0,
            pid_p=0.0,
            pid_i=0.0,
            pid_d=0.0,
            pid_correction=0.0,
        )

    def set_target_heading(self, *_a, **_k):
        pass

    def reset_target_heading(self, *_a, **_k):
        pass

    def update(self, *_a, **_k):
        return None


class FakeGate:
    """Gate pass double the real controller loop can drive."""

    def __init__(self):
        self.state = GatePassState.IDLE
        self._exit_reason = None
        self.gate_search_hint_m = None
        self.requests = []

    @property
    def is_driving(self):
        return self.state in (GatePassState.SURVEY, GatePassState.AIM, GatePassState.COMMITTING)

    @property
    def committed_remaining_m(self):
        return None

    def force_abort(self, reason):
        if self.state in (GatePassState.IDLE, GatePassState.COMPLETE, GatePassState.ABORTED):
            return False
        self.state = GatePassState.ABORTED
        self._exit_reason = str(reason)
        return True

    def snapshot(self):
        return {"travel_m": 0.0, "commit_d": 0.0, "exit_reason": self._exit_reason}

    def update(self, inp):
        if self.state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            self.state = GatePassState.IDLE
        req = inp.request
        self.requests.append(req)
        if self.state is GatePassState.IDLE and req is GatePassRequest.WATCH:
            self.state = GatePassState.WATCHING_CLOSED
        elif self.state is GatePassState.WATCHING_CLOSED:
            self.state = GatePassState.SURVEY
        elif self.state is GatePassState.SURVEY:
            self.state = GatePassState.COMMITTING
        elif self.state is GatePassState.COMMITTING:
            self.state = GatePassState.COMPLETE
            self._exit_reason = "complete"
        drive = self.is_driving
        done = self.state is GatePassState.COMPLETE
        return GatePassOutput(
            state=self.state,
            drive=drive,
            v_cmd=0.2 if drive else 0.0,
            yaw_cmd=0.0,
            target_heading_deg=None,
            enter_gate_pass_mode=drive,
            exit_to_manual=done,
            exit_reason="complete" if done else None,
            refused=None,
            status={
                "state": self.state.value,
                "gap_status": None,
                "clear_width_m": None,
                "center_x_m": None,
                "gate_z_m": None,
                "open_and_clear": False,
                "exit_reason": "complete" if done else None,
                "blocked_reason": None,
                "lane_valid_frac": None,
                "seen_closed": self.state is not GatePassState.IDLE,
            },
        )


def _gps(lat, lon, quality=4):
    import time
    return GpsReading(
        latitude=lat, longitude=lon, altitude_m=0.0, fix_quality=quality,
        satellites_used=12, hdop=0.8, diff_age_s=0.4, station_id=1,
        timestamp=time.monotonic(),
    )


class Rig:
    def __init__(self, waypoints=None):
        self.nav = WaypointNavController(
            WaypointNavConfig(),
            list(waypoints or [Waypoint(lat=HERE[0], lon=HERE[1], name="here")]),
        )
        self.motor = FakeMotor()
        self.gate = FakeGate()
        self.ctrl = Controller(
            motor_driver=self.motor,
            arm_relay=FakeRelay(),
            shutdown_scheduler=FakeShutdown(),
            imu_compensator=FakeImu(),
            waypoint_nav=self.nav,
        )
        self.ctrl._gate_pass = self.gate
        self.ctrl._safety_state.is_armed = True
        self.ctrl._gps_reading = _gps(*HERE)
        # A frame timestamp after the request makes the gate warm-up finish
        # on the same tick, so the test does not wait 1.5 s.
        self.ctrl._gate_pass_result = {"frame_ts": 1e12, "analysis": {}}
        self.ch3 = 1900

    def tick(self, *, quality=4, lat=HERE[0], lon=HERE[1], ch4_us=1000):
        import time
        self.ctrl._gps_reading = _gps(lat, lon, quality)
        rc = RCInputs(
            ch1_us=1500, ch2_us=1500, ch3_us=self.ch3, ch4_us=ch4_us, ch5_us=1000,
            last_update_mono_s=time.monotonic(),
        )
        return self.ctrl.process(rc)

    def modes_until(self, pred, limit=20):
        modes = []
        last = {}
        for _ in range(limit):
            _cmd, _events, telem = self.tick()
            modes.append(telem["mode"])
            last = telem
            if pred(telem):
                break
        return modes, last


def test_no_route_waypoint_completion_still_returns_to_manual():
    """Standalone WAYPOINT_NAV is unchanged when no route exists."""
    rig = Rig()
    assert rig.ctrl._route_mission is None
    assert rig.ctrl.activate_waypoint_nav() is None
    _cmd, _events, telem = rig.tick()
    # Completion drops the mode after telemetry["mode"] is sampled, same as
    # every other WAYPOINT_NAV exit that happens inside the command.
    assert rig.ctrl._mode == "MANUAL"
    assert telem.get("wp_completed") is True
    assert "route_mission" not in telem


def test_start_waypoint_then_gate_with_no_manual_hop():
    rig = Rig()
    ok, reason = rig.ctrl.start_route_mission(_route([_drive(), _gate()]))
    assert ok and reason == "queued"
    modes, telem = rig.modes_until(
        lambda t: t.get("route_mission", {}).get("state") == "COMPLETE"
    )
    assert modes[0] == "WAYPOINT_NAV"
    assert "GATE_PASS" in modes
    assert modes.index("GATE_PASS") > modes.index("WAYPOINT_NAV")
    assert [m for m in modes if m == "MANUAL"] == ["MANUAL"]
    assert modes[-1] == "MANUAL"
    assert telem["route_mission"]["state"] == "COMPLETE"
    assert GatePassRequest.WATCH in rig.gate.requests
    # The leg boundary itself is not a MANUAL tick.
    boundary = modes.index("GATE_PASS")
    assert "MANUAL" not in modes[:boundary]


def test_segment_params_reach_waypoint_nav():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    route = _route([
        _drive(
            lat=FAR[0], lon=FAR[1],
            arrive_heading_deg=90.0,
            max_speed_byte=33,
            arrival_radius_m=2.5,
        )
    ])
    assert rig.ctrl.start_route_mission(route)[0] is True
    rig.tick(lat=HERE[0], lon=HERE[1])
    assert rig.nav.arrive_heading_deg == pytest.approx(90.0)
    assert rig.nav._cfg.cruise_speed_byte == 33
    assert rig.nav._cfg.arrival_radius_m == pytest.approx(2.5)
    assert rig.ctrl._mode == "WAYPOINT_NAV"
    # Config leaves both timeouts at 0 (standalone wait-forever). A route
    # leg must not inherit that.
    from pi_app.control.controller import (
        ROUTE_LEG_BLOCKED_TIMEOUT_S,
        ROUTE_LEG_RTK_LOST_TIMEOUT_S,
    )
    assert rig.nav._cfg.rtk_lost_timeout_s == pytest.approx(ROUTE_LEG_RTK_LOST_TIMEOUT_S)
    assert rig.nav._cfg.blocked_timeout_s == pytest.approx(ROUTE_LEG_BLOCKED_TIMEOUT_S)


def test_timeout_and_manual_override_pause_then_resume_and_disarm_aborts():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    rig.tick()  # START, mode becomes WAYPOINT_NAV
    rig.tick()  # the leg has been seen in WAYPOINT_NAV
    assert rig.ctrl._mode == "WAYPOINT_NAV"

    # Operator MANUAL (sticks still neutral): pause, hold, do not stay MANUAL.
    rig.ctrl.deactivate_waypoint_nav()
    cmd, _events, telem = rig.tick()
    status = telem["route_mission"]
    assert status["state"] == "PAUSED"
    assert status["pause_reason"].startswith("autonomy_lost")
    assert telem["mode"] != "MANUAL"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE
    assert rig.ctrl.resume_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert telem["mode"] == "WAYPOINT_NAV"

    # Waypoint RTK timeout pauses and holds. Resume continues the leg.
    # The loss already started a second ago, so the next compute fires it
    # without depending on how fast these ticks run.
    import time
    rig.nav._cfg.rtk_lost_timeout_s = 1.0
    rig.nav._rtk_lost_since = time.monotonic() - 5.0
    for _ in range(4):
        _cmd, _events, telem = rig.tick(quality=0)
        if telem["route_mission"]["state"] == "PAUSED":
            break
    assert telem["route_mission"]["state"] == "PAUSED"
    assert "waypoint_timeout" in telem["route_mission"]["pause_reason"]
    assert telem["mode"] != "MANUAL"
    assert telem["route_mission"]["action"] == "HOLD_AUTONOMOUS"
    hold, _events, telem = rig.tick(quality=0)
    assert hold.left_byte == CENTER_OUTPUT_VALUE
    assert hold.right_byte == CENTER_OUTPUT_VALUE
    rig.nav._cfg.rtk_lost_timeout_s = 0.0
    assert rig.ctrl.resume_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick(quality=4)
    assert telem["route_mission"]["state"] == "RUNNING"
    assert telem["mode"] == "WAYPOINT_NAV"

    # Disarm aborts. RESUME does not continue; a fresh START does.
    rig.ch3 = 1000
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "ABORTED"
    assert telem["route_mission"]["abort_reason"] == "disarmed"
    assert telem["mode"] == "MANUAL"
    rig.ctrl._safety_state.is_armed = False
    assert rig.ctrl.resume_route_mission()[0] is False
    rig.ctrl._safety_state.is_armed = True
    rig.ch3 = 1900
    assert rig.ctrl.resume_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "ABORTED"
    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert telem["mode"] == "WAYPOINT_NAV"


def test_operator_pause_and_stop():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))
    rig.tick()
    assert rig.ctrl.pause_route_mission("operator_pause") == (True, "queued")
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "operator_pause"
    assert telem["route_mission"]["pause_request_reason"] == "operator_pause"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert telem["mode"] != "MANUAL"
    assert rig.ctrl.stop_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "ABORTED"
    assert telem["mode"] == "MANUAL"
    # CANCEL stays queued while the mission object exists; it does not restart it.
    assert rig.ctrl.stop_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "ABORTED"


# ---------------------------------------------------------------- web API


def _web(ctrl=None, estop=None):
    app = create_app(
        None, OakWebViewerConfig(), controller=ctrl,
        estop_check=estop,
    )
    app.testing = True
    return app.test_client()


def _send(client, method, path, body=None, remote="192.168.84.31"):
    kw = {"environ_base": {"REMOTE_ADDR": remote}}
    if method != "GET":
        kw["json"] = body if body is not None else {}
    return client.open(path, method=method, **kw)


def test_route_http_invalid_route_fails_closed_and_valid_one_queues():
    rig = Rig()
    rig.ctrl._safety_state.is_armed = False
    client = _web(rig.ctrl)
    bad = _send(client, "POST", "/api/route/start", {"version": 2, "name": "x", "segments": []})
    assert bad.status_code == 409
    assert bad.get_json()["ok"] is False
    assert rig.ctrl._route_mission is None

    legacy = _send(client, "POST", "/api/route/start", [{"lat": 1, "lon": 2}])
    assert legacy.status_code == 400

    rig.ctrl._safety_state.is_armed = True
    good = _send(client, "POST", "/api/route/start", _route([_drive(lat=FAR[0], lon=FAR[1])]))
    assert good.status_code == 200
    body = good.get_json()
    assert body["ok"] is True and body["reason"] == "queued"
    assert body["route"]["route"] == "garage_to_barn"
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "RUNNING"

    status = _send(client, "GET", "/api/route/status")
    assert status.status_code == 200
    assert status.get_json()["available"] is True
    assert status.get_json()["armed"] is True

    paused = _send(client, "POST", "/api/route/pause", {"reason": "operator_pause"})
    assert paused.status_code == 200 and paused.get_json()["ok"] is True
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "PAUSED"

    resumed = _send(client, "POST", "/api/route/resume", {})
    assert resumed.status_code == 200
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "RUNNING"

    stopped = _send(client, "POST", "/api/route/stop", {})
    assert stopped.status_code == 200
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "ABORTED"


def test_route_list_returns_only_valid_route_v2_files(tmp_path, monkeypatch):
    from pi_app.web import oak_viewer
    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", tmp_path)
    (tmp_path / "good.json").write_text(json.dumps(_route([_drive()], name="good_route")))
    (tmp_path / "legacy.json").write_text(json.dumps([{"lat": 1.0, "lon": 2.0, "name": "a"}]))
    (tmp_path / "broken.json").write_text("{not json")
    client = _web(Controller(
        motor_driver=FakeMotor(), arm_relay=FakeRelay(), shutdown_scheduler=FakeShutdown(),
    ))
    resp = _send(client, "GET", "/api/route/list")
    assert resp.status_code == 200
    routes = resp.get_json()["routes"]
    assert [r["name"] for r in routes] == ["good_route"]
    assert routes[0]["segments"] == 1
    assert routes[0]["file"] == "good.json"


def test_route_posts_match_gate_pass_guards():
    rig = Rig()
    estop = {"on": False}
    client = _web(rig.ctrl, estop=lambda: estop["on"])
    public = _send(client, "POST", "/api/route/start", _route([_drive()]), remote="203.0.113.9")
    assert public.status_code == 403
    assert rig.ctrl._route_mission is None

    missing = _web(None)
    assert _send(missing, "GET", "/api/route/status").status_code == 503
    assert _send(missing, "POST", "/api/route/start", _route([_drive()])).status_code == 503

    estop["on"] = True
    refused = _send(client, "POST", "/api/route/start", _route([_drive()]))
    assert refused.status_code == 409
    assert refused.get_json()["reason"] == "phone_estop"
    assert rig.ctrl._route_mission is None
    # STOP is never refused for the latch (there is just no route yet).
    assert _send(client, "POST", "/api/route/stop", {}).status_code == 409


def test_legacy_nav_start_rejects_a_route_v2_object():
    from pi_app.web.waypoint_nav_ui import create_nav_blueprint
    app = flask.Flask(__name__)
    app.register_blueprint(create_nav_blueprint(controller=object()))
    app.testing = True
    client = app.test_client()
    resp = client.post(
        "/api/nav/start",
        json=_route([_drive()]),
        environ_base={"REMOTE_ADDR": "127.0.0.1"},
    )
    assert resp.status_code == 400
    assert "route_v2" in resp.get_json()["error"]


# ---------------------------------------------------------------- safety review


def test_person_hold_during_drive_rtk_pauses_until_operator_resume():
    """A PersonStopHold on a DRIVE_RTK leg pauses the route.

    Clearing the hold does not drive again. The operator has to RESUME.
    The gate is idle on this leg, so the feed must not depend on it.
    """
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    assert rig.ctrl.route_mission_active is False
    assert rig.ctrl.needs_person_stop_hold_feed() is False
    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    assert rig.ctrl.gate_pass_engaged is False
    assert rig.ctrl.needs_person_stop_hold_feed() is True

    rig.tick()
    assert rig.ctrl._mode == "WAYPOINT_NAV"
    assert rig.ctrl.route_mission_active is True
    assert rig.ctrl.gate_pass_engaged is False
    assert rig.ctrl.needs_person_stop_hold_feed() is True

    rig.ctrl.set_person_stop_hold_active(True)
    assert rig.ctrl.resume_route_mission() == (False, "person_hold_active")
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "person_hold"
    assert telem["mode"] != "MANUAL"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE

    rig.ctrl.set_person_stop_hold_active(False)
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE
    assert rig.motor.commands[-1] == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)

    assert rig.ctrl.resume_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert telem["mode"] == "WAYPOINT_NAV"


def test_main_feeds_person_hold_for_a_route_not_only_a_gate():
    """The control loop must refresh the hold while a route needs it."""
    from pathlib import Path
    src = (Path(__file__).resolve().parents[2] / "pi_app" / "app" / "main.py").read_text()
    assert "needs_person_stop_hold_feed()" in src
    # The hold read is not nested under the gate-pass-only analysis block.
    hold_at = src.index("needs_person_stop_hold_feed()")
    gate_at = src.index("controller.gate_pass_engaged:")
    assert hold_at > gate_at


def test_route_leg_uses_safe_timeouts_standalone_stays_zero():
    from pi_app.control.controller import (
        ROUTE_LEG_BLOCKED_TIMEOUT_S,
        ROUTE_LEG_RTK_LOST_TIMEOUT_S,
    )
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    assert rig.nav._cfg.rtk_lost_timeout_s == 0.0
    assert rig.nav._cfg.blocked_timeout_s == 0.0
    assert rig.ctrl.activate_waypoint_nav() is None
    assert rig.nav._cfg.rtk_lost_timeout_s == 0.0
    assert rig.nav._cfg.blocked_timeout_s == 0.0
    rig.ctrl.deactivate_waypoint_nav()

    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    rig.tick()
    assert rig.ctrl._mode == "WAYPOINT_NAV"
    assert rig.nav._cfg.rtk_lost_timeout_s == pytest.approx(ROUTE_LEG_RTK_LOST_TIMEOUT_S)
    assert rig.nav._cfg.blocked_timeout_s == pytest.approx(ROUTE_LEG_BLOCKED_TIMEOUT_S)


def test_route_leg_keeps_a_positive_configured_timeout():
    from types import SimpleNamespace
    from pi_app.control import controller as cmod

    ns = SimpleNamespace(rtk_lost_timeout_s=7.0, blocked_timeout_s=0.0)
    old = cmod.config.waypoint_nav
    object.__setattr__(cmod.config, "waypoint_nav", ns)
    try:
        rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
        assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
        rig.tick()
        assert rig.nav._cfg.rtk_lost_timeout_s == pytest.approx(7.0)
        assert rig.nav._cfg.blocked_timeout_s == pytest.approx(cmod.ROUTE_LEG_BLOCKED_TIMEOUT_S)
    finally:
        object.__setattr__(cmod.config, "waypoint_nav", old)


def test_route_supervisor_exception_pauses_and_writes_neutral():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    rig.tick()
    assert rig.ctrl._mode == "WAYPOINT_NAV"
    mission = rig.ctrl._route_mission
    real_tick = mission.tick

    def boom(_inp):
        raise RuntimeError("supervisor blew up")

    mission.tick = boom
    cmd, _events, telem = rig.tick()
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE
    assert rig.motor.commands[-1] == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "supervisor_error"

    mission.tick = real_tick
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE

    assert rig.ctrl.resume_route_mission() == (True, "queued")
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert telem["mode"] == "WAYPOINT_NAV"


def test_route_start_waypoint_exception_does_not_escape_process():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])

    def boom(_payload):
        raise RuntimeError("nav blew up")

    rig.ctrl._route_start_waypoint = boom
    assert rig.ctrl.start_route_mission(_route([_drive(lat=FAR[0], lon=FAR[1])]))[0]
    cmd, _events, telem = rig.tick()
    assert cmd.left_byte == CENTER_OUTPUT_VALUE
    assert cmd.right_byte == CENTER_OUTPUT_VALUE
    assert rig.motor.commands[-1] == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "supervisor_error"
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert cmd.left_byte == CENTER_OUTPUT_VALUE


def test_start_route_mission_refuses_a_live_route():
    rig = Rig(waypoints=[Waypoint(lat=FAR[0], lon=FAR[1], name="far")])
    first = _route([_drive(lat=FAR[0], lon=FAR[1])], name="first_route")
    second = _route([_drive(lat=FAR[0], lon=FAR[1])], name="second_route")
    assert rig.ctrl.start_route_mission(first) == (True, "queued")
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "RUNNING"
    assert rig.ctrl.get_route_mission_status()["route"] == "first_route"

    ok, reason = rig.ctrl.start_route_mission(second)
    assert ok is False and reason == "route_already_active"
    assert rig.ctrl.get_route_mission_status()["route"] == "first_route"
    assert rig.ctrl._route_mission.state.value == "RUNNING"

    assert rig.ctrl.pause_route_mission() == (True, "queued")
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "PAUSED"
    ok, reason = rig.ctrl.start_route_mission(second)
    assert ok is False and reason == "route_already_active"
    assert rig.ctrl.get_route_mission_status()["route"] == "first_route"

    assert rig.ctrl.stop_route_mission() == (True, "queued")
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["state"] == "ABORTED"
    assert rig.ctrl.start_route_mission(second) == (True, "queued")
    rig.tick()
    assert rig.ctrl.get_route_mission_status()["route"] == "second_route"
    assert rig.ctrl.get_route_mission_status()["state"] == "RUNNING"


# ------------------------------------------------- wave 4 safety review


def _pivot(left, right) -> bool:
    return (int(left) - CENTER_OUTPUT_VALUE) * (int(right) - CENTER_OUTPUT_VALUE) < 0


class _SafeDeck:
    """Bridge analyzer double. ``allow`` False means a stale frame must not be read."""

    def __init__(self):
        self.allow = True
        self.calls = 0

    def step(self, *_a, **_k):
        self.calls += 1
        if not self.allow:
            return None, SimpleNamespace(verdict=SimpleNamespace(value="SAFE"))
        return None, SimpleNamespace(verdict=SimpleNamespace(value="SAFE"))


def _feed_deck(ctrl, *, age_s: float = 0.0):
    import time
    if not isinstance(getattr(ctrl, "_bridge_analyzer", None), _SafeDeck):
        ctrl._bridge_analyzer = _SafeDeck()
    ctrl.set_bridge_depth(object(), timestamp_s=time.monotonic() - age_s)


def _arm_follow(ctrl):
    from config import FollowMeConfig
    from pi_app.control.follow_me import FollowMeController, PersonDetection
    ctrl._follow_me = FollowMeController(FollowMeConfig())
    ctrl.set_person_detections([
        PersonDetection(0.0, 3.0, 0.9, (0.4, 0.2, 0.6, 0.8)),
    ])


class _Gesture:
    phase_name = "IDLE"
    is_active = False

    def update(self, _hand):
        from pi_app.control.gesture_control import GestureEvent
        return GestureEvent.ACTIVATE

    def get_status(self):
        return {"event": "ACTIVATE"}

    def notify_external_deactivation(self):
        pass


def _assert_follow_blocked(rig, mode: str):
    """ch4, the web start, and the gesture all leave the leg alone."""
    _arm_follow(rig.ctrl)
    rig.ctrl._gesture = _Gesture()
    _cmd, _events, telem = rig.tick(ch4_us=1900)
    assert rig.ctrl._mode == mode
    assert rig.ctrl._mode != "FOLLOW_ME"
    assert rig.ctrl._safety_state.follow_me_active is False
    assert telem.get("follow_me_activation_blocked") in ("route_mission", "route_leg")
    assert rig.ctrl.activate_follow_me() is False
    assert rig.ctrl._mode == mode
    _cmd, _events, telem = rig.tick()
    gesture = telem.get("gesture") or {}
    assert gesture.get("event_reason") == "blocked_route"
    assert rig.ctrl._mode == mode
    assert rig.ctrl._mode != "FOLLOW_ME"


def test_follow_me_cannot_hijack_an_active_route_leg():
    """BRIDGE_CROSS, the indoor local path, and LOCK_RUN stay the route's."""
    bridge = Rig()
    _feed_deck(bridge.ctrl)
    assert bridge.ctrl.start_route_mission(_route([
        {"id": "deck", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ]))[0]
    bridge.tick()
    assert bridge.ctrl._mode == "BRIDGE_CROSS"
    assert bridge.ctrl.get_route_mission_status()["state"] == "RUNNING"
    _feed_deck(bridge.ctrl)
    _assert_follow_blocked(bridge, "BRIDGE_CROSS")
    assert bridge.ctrl.get_route_mission_status()["state"] == "RUNNING"

    indoor = Rig()
    import time
    indoor.ctrl.set_route_bev(3.0, 6.0, 2.5, stamp_mono_s=time.monotonic())
    assert indoor.ctrl.start_route_mission(
        _route([{"id": "garage", "type": "EXIT_INDOOR", "distance_m": 2.0, "heading_deg": 0.0}]),
        charger_lead_unplugged_confirmed=True,
    )[0]
    indoor.tick()
    assert indoor.ctrl._mode == "EXIT_INDOOR"
    assert indoor.ctrl.get_route_mission_status()["state"] == "RUNNING"
    indoor.ctrl.set_route_bev(3.0, 6.0, 2.5, stamp_mono_s=time.monotonic())
    _assert_follow_blocked(indoor, "EXIT_INDOOR")

    lock = Rig()
    assert lock.ctrl.start_route_mission(_route([
        {"id": "outdoor", "type": "LOCK_RUN"},
    ]))[0]
    lock.tick()
    assert lock.ctrl._mode == "LOCK_RUN"
    assert lock.ctrl.get_route_mission_status()["state"] == "RUNNING"
    _assert_follow_blocked(lock, "LOCK_RUN")

    # The mode string itself is enough when no mission object is installed.
    bare = Rig()
    _arm_follow(bare.ctrl)
    bare.ctrl._mode = "LOCAL_PATH"
    assert bare.ctrl.activate_follow_me() is False
    assert bare.ctrl._mode == "LOCAL_PATH"


def test_stale_bridge_depth_fails_closed_and_drop_clears_it():
    import time
    rig = Rig()
    ctrl = rig.ctrl
    assert type(ctrl._sense_lock) is type(threading.Lock())
    before = time.monotonic()
    ctrl.set_bridge_depth("frame")
    after = time.monotonic()
    assert before <= ctrl._bridge_depth_ts <= after
    assert not ctrl._bridge_depth_is_stale(100.0, 100.5)
    assert ctrl._bridge_depth_is_stale(100.0, 100.5 + 1e-9)
    ctrl.set_route_bev(1.0, 2.0, 3.0, stamp_mono_s=4.0)
    assert ctrl._route_bev_tuple()[0] == 4.0

    _feed_deck(ctrl)
    assert ctrl.start_route_mission(_route([
        {"id": "deck", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ]))[0]
    rig.tick()
    assert ctrl._mode == "BRIDGE_CROSS"
    _feed_deck(ctrl)
    _cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert ctrl._bridge_verdict == "SAFE"
    calls = ctrl._bridge_analyzer.calls
    ctrl._bridge_analyzer.allow = False
    ctrl.set_bridge_depth(object(), timestamp_s=time.monotonic() - 1.0)
    cmd, _events, telem = rig.tick()
    assert ctrl._bridge_analyzer.calls == calls
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "STOP_UNSUPPORTED"
    assert (cmd.left_byte, cmd.right_byte) == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    assert rig.motor.commands[-1] == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    assert ctrl._bridge_depth is None
    assert ctrl._bridge_depth_ts is None
    assert ctrl._bridge_verdict is None

    ctrl.set_bridge_depth(object(), timestamp_s=time.monotonic())
    ctrl._bridge_verdict = "SAFE"
    ctrl._drop_route_legs()
    assert ctrl._bridge_depth is None
    assert ctrl._bridge_depth_ts is None
    assert ctrl._bridge_verdict is None


def test_bridge_cross_post_slew_cannot_emit_an_opposite_track_pivot():
    """A pivot already in the slew state must not reach the motors on the deck."""
    import time
    rig = Rig()
    ctrl = rig.ctrl
    ctrl._slew_last_left = 40
    ctrl._slew_last_right = 210
    ctrl._slew_initialized = True
    ctrl._slew_seen_non_neutral = True
    ctrl._slew_last_update = time.monotonic()
    assert _pivot(40, 210)
    _feed_deck(ctrl)
    assert ctrl.start_route_mission(_route([
        {"id": "deck", "type": "BRIDGE_CROSS", "distance_m": 4.0},
    ]))[0]
    cmd, _events, telem = rig.tick()
    assert telem["mode"] == "BRIDGE_CROSS"
    assert not _pivot(cmd.left_byte, cmd.right_byte)
    assert not _pivot(*rig.motor.commands[-1])
    assert (cmd.left_byte, cmd.right_byte) != (40, 210)

    # Already on the deck: the limiter still holds the opposite pair (dt ~ 0)
    # and the post-slew strip is what the motors see.
    ctrl._slew_last_left = 40
    ctrl._slew_last_right = 210
    ctrl._slew_initialized = True
    ctrl._slew_seen_non_neutral = True
    ctrl._slew_last_update = time.monotonic()
    _feed_deck(ctrl)
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "RUNNING"
    assert not _pivot(cmd.left_byte, cmd.right_byte)
    assert not _pivot(ctrl._slew_last_left, ctrl._slew_last_right)
    assert rig.motor.commands[-1] == (cmd.left_byte, cmd.right_byte)
    assert cmd.left_byte >= CENTER_OUTPUT_VALUE
    assert cmd.right_byte > CENTER_OUTPUT_VALUE


def test_bridge_cross_without_distance_holds_neutral():
    rig = Rig()
    assert rig.ctrl.start_route_mission(_route([
        {"id": "deck", "type": "BRIDGE_CROSS"},
    ]))[0]
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert telem["route_mission"]["pause_reason"] == "bridge_missing_distance"
    assert (cmd.left_byte, cmd.right_byte) == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    assert rig.motor.commands[-1] == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
    cmd, _events, telem = rig.tick()
    assert telem["route_mission"]["state"] == "PAUSED"
    assert (cmd.left_byte, cmd.right_byte) == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)

    # The leg controller also refuses a creep if a bad length is installed
    # under it without the supervisor's pause.
    rig.ctrl._route_mission = None
    rig.ctrl._route_force_hold = False
    rig.ctrl._mode = "BRIDGE_CROSS"
    rig.ctrl._bridge_distance_m = None
    rig.ctrl._bridge_verdict = "SAFE"
    rig.ctrl._bridge_contract_ok = True
    rig.ctrl._bridge_completed = False
    rig.ctrl._slew_last_left = CENTER_OUTPUT_VALUE
    rig.ctrl._slew_last_right = CENTER_OUTPUT_VALUE
    cmd, _events, _telem = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)

    rig.ctrl._mode = "BRIDGE_CROSS"
    rig.ctrl._route_force_hold = False
    rig.ctrl._bridge_distance_m = 0.0
    rig.ctrl._bridge_verdict = "SAFE"
    rig.ctrl._bridge_contract_ok = True
    cmd, _events, _telem = rig.tick()
    assert (cmd.left_byte, cmd.right_byte) == (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
