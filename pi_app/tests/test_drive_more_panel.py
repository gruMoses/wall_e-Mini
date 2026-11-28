"""/drive MORE panel (2026-11-28): phone E-STOP ends autonomy, explicit
follow-me intent, the read-only /api/drive/robot status, and the page wiring."""

import re
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("flask")

from config import OakWebViewerConfig
from pi_app.web.oak_viewer import OakWebViewer, create_app
from pi_app.web.teleop import TeleopSession


class SpyController:
    def __init__(self, mode="MANUAL", activate_ok=True):
        self._mode = mode
        self.activate_ok = activate_ok
        self.activate_calls = 0
        self.deactivate_fm_calls = 0
        self.deactivate_nav_calls = 0

    def activate_follow_me(self):
        self.activate_calls += 1
        if self.activate_ok:
            self._mode = "FOLLOW_ME"
        return self.activate_ok

    def deactivate_follow_me(self):
        self.deactivate_fm_calls += 1
        if self._mode == "FOLLOW_ME":
            self._mode = "MANUAL"

    def deactivate_waypoint_nav(self):
        self.deactivate_nav_calls += 1
        if self._mode == "WAYPOINT_NAV":
            self._mode = "MANUAL"


def _client(ctrl, estop=False, recorder=None):
    app = create_app(recorder, OakWebViewerConfig(), controller=ctrl,
                     estop_check=lambda: estop)
    return app.test_client()


# -- phone E-STOP latch reaches the controller (tests in test_phone_estop_autonomy.py)

def test_viewer_registers_the_latch_with_the_controller():
    import inspect
    src = inspect.getsource(OakWebViewer._run)
    i = src.index("self._teleop_session = TeleopSession(")
    j = src.index('getattr(self._controller, "set_operator_estop_getter", None)')
    assert i < j and "set_getter(self._session_estopped)" in src[j:j + 200]


def test_session_estopped_reads_the_live_latch():
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    viewer = SimpleNamespace(_teleop_session=s)
    assert OakWebViewer._session_estopped(viewer) is False
    s.estop()
    assert OakWebViewer._session_estopped(viewer) is True
    assert OakWebViewer._session_estopped(SimpleNamespace(_teleop_session=None)) is False


# -- /api/follow_me explicit intent --------------------------------------------

def test_stop_intent_never_starts_follow_me():
    ctrl = SpyController(mode="MANUAL")
    r = _client(ctrl).post("/api/follow_me", json={"on": False})
    assert r.status_code == 200 and r.get_json()["action"] == "none"
    assert ctrl.activate_calls == 0 and ctrl._mode == "MANUAL"


def test_start_intent_never_stops_follow_me():
    ctrl = SpyController(mode="FOLLOW_ME")
    r = _client(ctrl).post("/api/follow_me", json={"on": True})
    assert r.status_code == 200 and r.get_json()["action"] == "none"
    assert ctrl.deactivate_fm_calls == 0 and ctrl._mode == "FOLLOW_ME"


def test_stop_is_not_refused_under_the_phone_estop_latch():
    ctrl = SpyController(mode="FOLLOW_ME")
    r = _client(ctrl, estop=True).post("/api/follow_me", json={"on": False})
    assert r.status_code == 200 and r.get_json()["action"] == "deactivated"
    assert ctrl._mode == "MANUAL"


def test_start_refused_under_the_phone_estop_latch():
    ctrl = SpyController(mode="MANUAL")
    r = _client(ctrl, estop=True).post("/api/follow_me", json={"on": True})
    assert r.status_code == 409 and ctrl.activate_calls == 0


def test_start_refused_during_a_waypoint_run():
    ctrl = SpyController(mode="WAYPOINT_NAV")
    r = _client(ctrl).post("/api/follow_me", json={"on": True})
    assert r.status_code == 409 and ctrl.activate_calls == 0
    assert ctrl._mode == "WAYPOINT_NAV"


def test_start_intent_activates_from_manual():
    ctrl = SpyController(mode="MANUAL")
    r = _client(ctrl).post("/api/follow_me", json={"on": True})
    assert r.status_code == 200 and r.get_json()["action"] == "activated"


def test_start_refusal_from_controller_is_reported():
    ctrl = SpyController(mode="MANUAL", activate_ok=False)
    r = _client(ctrl).post("/api/follow_me", json={"on": True})
    assert r.status_code == 400 and ctrl._mode == "MANUAL"


def test_bad_intent_type_is_400():
    ctrl = SpyController()
    r = _client(ctrl).post("/api/follow_me", json={"on": "yes"})
    assert r.status_code == 400 and ctrl.activate_calls == 0


def test_no_body_keeps_the_toggle():
    ctrl = SpyController(mode="MANUAL")
    c = _client(ctrl)
    assert c.post("/api/follow_me").get_json()["action"] == "activated"
    assert c.post("/api/follow_me").get_json()["action"] == "deactivated"


# -- /api/drive/robot ----------------------------------------------------------

def _telem(**kw):
    base = dict(timestamp=time.time(), mode="MANUAL", is_armed=True, emergency_active=False,
                charger_inhibit=False, follow_tracking=True,
                person_detections=[object(), object()],
                follow_target_z_m=2.345, follow_target_x_m=-0.1,
                netting_mute={"engaged": False}, gps_fix=5, gps_sats=29, gps_hdop=0.71,
                gps_diff_age_s=1.0, nav_state=None, wp_index=None, wp_total=None,
                wp_name=None, wp_distance_m=None)
    base.update(kw)
    return SimpleNamespace(**base)


def test_drive_robot_without_telemetry():
    body = _client(None).get("/api/drive/robot").get_json()
    assert body == {"available": False}


def test_drive_robot_fields():
    rec = SimpleNamespace(get_latest_telemetry=lambda: _telem())
    body = _client(SpyController(), estop=True, recorder=rec).get("/api/drive/robot").get_json()
    assert body["available"] and body["mode"] == "MANUAL" and body["is_armed"]
    assert body["phone_estop_latched"] is True
    assert body["follow"] == {"tracking": True, "num_persons": 2, "target_z_m": 2.35, "target_x_m": -0.1}
    assert body["gps"]["fix"] == 5 and body["gps"]["sats"] == 29
    assert body["age_s"] is not None and body["age_s"] < 5


def test_drive_robot_reports_the_controllers_live_mode():
    rec = SimpleNamespace(get_latest_telemetry=lambda: _telem(mode="MANUAL"))
    body = _client(SpyController(mode="FOLLOW_ME"), recorder=rec).get("/api/drive/robot").get_json()
    assert body["mode"] == "FOLLOW_ME"


# -- the page itself -----------------------------------------------------------

def _drive_html(tmp_path):
    from flask import Flask
    from pi_app.web.teleop import register_teleop
    app = Flask(__name__)
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    register_teleop(app, s, token="T0K", token_path=str(tmp_path / "tok"))
    return app.test_client().get("/drive?token=T0K").get_data(as_text=True)


def test_drive_page_has_the_more_panel(tmp_path):
    html = _drive_html(tmp_path)
    for needle in ('id="more-tab"', 'id="more"', 'id="c-mode"', "/api/drive/robot",
                   "/api/charger/mode", "/api/manual/netting_mute", "/api/nav/stop",
                   'data-cm="full"', "HOLD TO START FOLLOW-ME"):
        assert needle in html, needle


def test_drive_page_follow_me_posts_always_state_intent(tmp_path):
    html = _drive_html(tmp_path)
    posts = re.findall(r"post\('/api/follow_me',\s*([^)]*)\)", html)
    assert posts and all(p.strip() in ("{on: true}", "{on: false}") for p in posts), posts
    assert "fetch('/api/follow_me'" not in html


def test_opening_the_panel_releases_the_stick(tmp_path):
    html = _drive_html(tmp_path)
    assert "window.__stickRelease = function" in html
    assert "if (moreOpen()) return;" in html
    assert "if (moreOpen()) { window.__stickRelease(); return; }" in html
    open_fn = html[html.index("function setOpen(v)"):]
    open_fn = open_fn[:open_fn.index("$('more-tab').addEventListener")]
    assert open_fn.index("__stickRelease") < open_fn.index("classList.toggle('more-open'")
    assert "sendNeutral()" in open_fn


def test_stops_show_without_fresh_status_and_estop_cancels_the_hold(tmp_path):
    html = _drive_html(tmp_path)
    assert "stop.style.display = (stale || mode === 'FOLLOW_ME')" in html
    assert "navStop.style.display = (stale || mode === 'WAYPOINT_NAV')" in html
    assert "$('estop').addEventListener('pointerdown', function () { if (fmTmr) fmCancel(); });" in html


def test_dashboard_follow_button_states_intent():
    html = create_app(None, OakWebViewerConfig()).test_client().get("/").get_data(as_text=True)
    i = html.index("function toggleFollowMe()")
    seg = html[i:i + 600]
    assert "on: window.__dashMode !== 'FOLLOW_ME'" in seg
