"""Gate pass web routes and phone / dashboard controls (Phase 2).

GET /api/gate_pass and the three POSTs are local-peer only (403 for a
public peer and for a Tailscale Funnel request, with the controller never
called). The routes only queue: the controller re-checks every start gate on
its tick. CANCEL is never refused, not even under the phone E-STOP latch.
"""

from __future__ import annotations

import re
import time
from types import SimpleNamespace

import pytest

flask = pytest.importorskip("flask")

from config import OakWebViewerConfig  # noqa: E402
from pi_app.web import peer_guard as pg  # noqa: E402
from pi_app.web.oak_viewer import create_app  # noqa: E402

ROUTES = [
    ("GET", "/api/gate_pass", None),
    ("POST", "/api/gate_pass/watch", {}),
    ("POST", "/api/gate_pass/confirm_open", {"step": "already_open"}),
    ("POST", "/api/gate_pass/confirm_open", {"step": "go"}),
    ("POST", "/api/gate_pass/cancel", {}),
]


class FakeGateController:
    def __init__(self, answers=None, status=None):
        self.calls = []
        self.answers = answers or {}
        self.status = status or {"state": "IDLE", "gap_status": None, "go_allowed": False,
                                 "armed": True, "enabled": True, "mode": "MANUAL"}
        self._mode = "MANUAL"

    def _req(self, name):
        self.calls.append(name)
        return self.answers.get(name, (True, "queued"))

    def request_gate_pass_watch(self):
        return self._req("watch")

    def request_gate_pass_already_open(self, overhead_clear=False):
        return self._req("already_open+no_wire" if overhead_clear is True else "already_open")

    def request_gate_pass_confirm_open(self):
        return self._req("go")

    def request_gate_pass_cancel(self):
        return self._req("cancel")

    def get_gate_pass_status(self):
        return dict(self.status)

    def get_follow_me_refusal(self):
        return None


def _client(ctrl, estop=False, recorder=None):
    app = create_app(recorder, OakWebViewerConfig(), controller=ctrl,
                     estop_check=lambda: estop)
    app.testing = True
    return app.test_client()


def _send(client, method, path, body, remote="192.168.84.31", headers=None):
    kw = {"headers": headers or {}, "environ_base": {"REMOTE_ADDR": remote}}
    if method == "POST":
        kw["json"] = body
    return client.open(path, method=method, **kw)


# ---------------------------------------------------------------- peer guard


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_public_peer_refused_and_controller_untouched(method, path, body):
    ctrl = FakeGateController()
    pg._limiter = pg._WarnLimiter()
    resp = _send(_client(ctrl), method, path, body, remote="203.0.113.7")
    assert resp.status_code == 403
    assert resp.get_json()["error"] == "local network only"
    assert ctrl.calls == []


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_funnel_and_public_forwarded_client_refused(method, path, body):
    ctrl = FakeGateController()
    for headers in ({pg.FUNNEL_HEADER: "?1", "X-Forwarded-For": "100.70.1.2"},
                    {"X-Forwarded-For": "198.51.100.4"}):
        resp = _send(_client(ctrl), method, path, body, remote="127.0.0.1", headers=headers)
        assert resp.status_code == 403
    assert ctrl.calls == []


@pytest.mark.parametrize("method,path,body", ROUTES)
@pytest.mark.parametrize("remote,headers", [
    ("127.0.0.1", None),
    ("192.168.84.31", None),
    ("100.70.1.2", None),
    ("127.0.0.1", {"X-Forwarded-For": "100.70.1.2"}),   # tailscale serve
])
def test_local_peers_pass(method, path, body, remote, headers):
    resp = _send(_client(FakeGateController()), method, path, body, remote=remote, headers=headers)
    assert resp.status_code == 200


def test_endpoint_names():
    app = create_app(None, OakWebViewerConfig(), controller=FakeGateController())
    names = {r.endpoint for r in app.url_map.iter_rules()}
    assert {"api_gate_pass", "api_gate_pass_watch", "api_gate_pass_confirm_open",
            "api_gate_pass_cancel"} <= names


# ---------------------------------------------------------------- routes


def test_get_status():
    ctrl = FakeGateController(status={"state": "WATCHING_OPEN", "gap_status": "OPEN",
                                      "clear_width_m": 1.35, "go_allowed": False})
    body = _send(_client(ctrl), "GET", "/api/gate_pass", None).get_json()
    assert body["available"] is True
    assert body["state"] == "WATCHING_OPEN"
    assert body["clear_width_m"] == 1.35
    assert body["phone_estop_latched"] is False
    assert ctrl.calls == []


def test_get_status_without_controller_is_503():
    app = create_app(None, OakWebViewerConfig(), controller=None)
    resp = app.test_client().get("/api/gate_pass", environ_base={"REMOTE_ADDR": "127.0.0.1"})
    assert resp.status_code == 503


def test_each_post_calls_its_request():
    ctrl = FakeGateController()
    c = _client(ctrl)
    for path, body, call in (
        ("/api/gate_pass/watch", {}, "watch"),
        ("/api/gate_pass/confirm_open", {"step": "already_open"}, "already_open"),
        ("/api/gate_pass/confirm_open", {"step": "go"}, "go"),
        ("/api/gate_pass/cancel", {}, "cancel"),
    ):
        resp = _send(c, "POST", path, body)
        assert resp.status_code == 200, path
        d = resp.get_json()
        assert d["ok"] is True and d["reason"] == "queued"
        assert d["gate_pass"]["state"] == "IDLE"
        assert ctrl.calls[-1] == call


@pytest.mark.parametrize("body", [None, {}, {"step": "GO"}, {"step": True}, {"go": True}, []])
def test_confirm_open_needs_an_explicit_step(body):
    ctrl = FakeGateController()
    resp = _send(_client(ctrl), "POST", "/api/gate_pass/confirm_open", body)
    assert resp.status_code == 400
    assert ctrl.calls == []


@pytest.mark.parametrize("value,call", [
    (True, "already_open+no_wire"), (False, "already_open"), (1, "already_open"),
    ("true", "already_open"), (None, "already_open"),
])
def test_no_wire_above_needs_a_json_true(value, call):
    ctrl = FakeGateController()
    c = _client(ctrl)
    resp = _send(c, "POST", "/api/gate_pass/confirm_open", {"step": "already_open", "overhead_clear": value})
    assert resp.status_code == 200 and ctrl.calls == [call]
    _send(c, "POST", "/api/gate_pass/watch", {"overhead_clear": True})
    assert ctrl.calls[-1] == "watch"


def test_no_wire_above_button_asks_first():
    from pi_app.web.teleop import _DRIVE_HTML as html
    assert _button(html, "m-gp-nowire")[1] == "ALREADY OPEN, NO WIRE ABOVE"
    app = create_app(None, OakWebViewerConfig(), controller=FakeGateController())
    dash = app.test_client().get("/").get_data(as_text=True)
    assert _button(dash, "gate-btn-nowire")[1] == "ALREADY OPEN, NO WIRE ABOVE"
    for page in (html, dash):
        i = page.index("overhead_clear: true")
        assert "window.confirm(" in page[i - 420:i]


def test_refusal_is_409_with_the_reason():
    ctrl = FakeGateController(answers={"go": (False, "not_open"), "watch": (False, "disarm")})
    c = _client(ctrl)
    r = _send(c, "POST", "/api/gate_pass/confirm_open", {"step": "go"})
    assert r.status_code == 409 and r.get_json()["reason"] == "not_open"
    r = _send(c, "POST", "/api/gate_pass/watch", {})
    assert r.status_code == 409 and r.get_json()["reason"] == "disarm"


def test_phone_estop_refuses_starts_but_never_cancel():
    ctrl = FakeGateController()
    c = _client(ctrl, estop=True)
    for path, body in (("/api/gate_pass/watch", {}),
                       ("/api/gate_pass/confirm_open", {"step": "already_open"}),
                       ("/api/gate_pass/confirm_open", {"step": "go"})):
        r = _send(c, "POST", path, body)
        assert r.status_code == 409 and r.get_json()["reason"] == "phone_estop"
    assert ctrl.calls == []
    r = _send(c, "POST", "/api/gate_pass/cancel", {})
    assert r.status_code == 200
    assert ctrl.calls == ["cancel"]


def test_controller_error_is_500_not_a_crash():
    class Boom(FakeGateController):
        def request_gate_pass_watch(self):
            raise RuntimeError("x")
    r = _send(_client(Boom()), "POST", "/api/gate_pass/watch", {})
    assert r.status_code == 500


def test_real_controller_refuses_a_disarmed_start_and_queues_cancel():
    from pi_app.control.controller import Controller
    ctrl = Controller()
    c = _client(ctrl)
    r = _send(c, "POST", "/api/gate_pass/watch", {})
    assert r.status_code == 409 and r.get_json()["reason"] == "disarm"
    r = _send(c, "POST", "/api/gate_pass/confirm_open", {"step": "go"})
    assert r.status_code == 409
    r = _send(c, "POST", "/api/gate_pass/cancel", {})
    assert r.status_code == 200
    st = _send(c, "GET", "/api/gate_pass", None).get_json()
    assert st["state"] == "IDLE" and st["enabled"] is True and st["armed"] is False


def test_drive_robot_carries_gate_pass():
    t = SimpleNamespace(timestamp=time.time(), mode="MANUAL", is_armed=True,
                        emergency_active=False, charger_inhibit=False,
                        follow_tracking=False, person_detections=[],
                        follow_target_z_m=None, follow_target_x_m=None,
                        netting_mute=None, gps_fix=None, gps_sats=None,
                        gps_hdop=None, gps_diff_age_s=None)
    ctrl = FakeGateController(status={"state": "SURVEY", "go_allowed": False})
    body = _client(ctrl, recorder=SimpleNamespace(get_latest_telemetry=lambda: t)) \
        .get("/api/drive/robot").get_json()
    assert body["gate_pass"]["state"] == "SURVEY"


# ---------------------------------------------------------------- UI smoke


def _button(html, bid):
    m = re.search(r'<button[^>]*id="%s"[^>]*>([^<]*)</button>' % re.escape(bid), html)
    assert m, bid
    return m.group(0), m.group(1)


def test_drive_more_panel_has_the_gate_pass_card():
    from pi_app.web.teleop import _DRIVE_HTML as html
    assert "GATE PASS" in html
    tag, label = _button(html, "m-gp-watch")
    assert label == "WATCH GATE"
    tag, label = _button(html, "m-gp-go")
    assert label == "ALREADY OPEN: GO" and "disabled" in tag  # enabled only by status
    tag, label = _button(html, "m-gp-cancel")
    assert label == "STOP / CANCEL" and "disabled" not in tag
    _button(html, "m-gp-open")
    for s in ("/api/gate_pass/watch", "/api/gate_pass/cancel",
              "{step: 'go'}", "{step: 'already_open'}", "go_allowed",
              "ABORTED:", "'OPEN (' + num(w, 2) + ' m)'", "SURVEY", "AIM", "COMMITTING",
              "mode === 'GATE_PASS'"):
        assert s in html, s


def test_dashboard_has_the_gate_pass_panel():
    app = create_app(None, OakWebViewerConfig(), controller=FakeGateController())
    html = app.test_client().get("/").get_data(as_text=True)
    assert "Gate Pass" in html
    assert _button(html, "gate-btn-watch")[1] == "WATCH GATE"
    tag, label = _button(html, "gate-btn-go")
    assert label == "ALREADY OPEN: GO" and "disabled" in tag
    assert _button(html, "gate-btn-cancel")[1] == "STOP / CANCEL"
    assert "updateGatePass(JSON.parse(e.data).gate_pass)" in html
    for s in ("/api/gate_pass/confirm_open", "{step: 'go'}", "go_allowed", "ABORTED:"):
        assert s in html, s
