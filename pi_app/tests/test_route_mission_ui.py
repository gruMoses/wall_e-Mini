"""Phone route-mission page (GET /routes) and its registration on the viewer app."""

from __future__ import annotations

import json

import pytest

flask = pytest.importorskip("flask")

LOCAL = {"REMOTE_ADDR": "192.168.84.31"}


@pytest.fixture
def client():
    from pi_app.web import peer_guard as pg
    from pi_app.web.route_mission_ui import register_route_mission_ui_routes

    pg._limiter = pg._WarnLimiter()
    app = flask.Flask(__name__)
    register_route_mission_ui_routes(app)
    app.testing = True
    return app.test_client()


def test_routes_page_renders(client):
    resp = client.get("/routes", environ_base=LOCAL)
    assert resp.status_code == 200
    assert resp.content_type.startswith("text/html")
    html = resp.get_data(as_text=True)
    for s in (
        "START",
        "PAUSE",
        "RESUME",
        "STOP",
        "IDLE",
        "RUNNING",
        "PAUSED",
        "COMPLETE",
        "ABORTED",
        "/api/route/list",
        "/api/route/status",
        "/api/route/start",
        "/api/route/pause",
        "/api/route/resume",
        "/api/route/stop",
        'href="/drive"',
        'href="/teach"',
        "segment index",
        "mode",
        "Dry-Run Check",
        "/api/route/dry_run",
        "I have physically unplugged the charger lead & garage door is open",
        "charger_lead_unplugged_confirmed",
        "has_exit_indoor",
    ):
        assert s in html


def test_routes_page_refuses_public_peer(client):
    resp = client.get("/routes", environ_base={"REMOTE_ADDR": "203.0.113.7"})
    assert resp.status_code == 403
    assert resp.get_json()["error"] == "local network only"


def test_routes_page_refuses_funnel(client):
    resp = client.get(
        "/routes",
        environ_base={"REMOTE_ADDR": "127.0.0.1"},
        headers={"Tailscale-Funnel-Request": "?1"},
    )
    assert resp.status_code == 403


def test_routes_page_registered_in_create_app():
    from config import OakWebViewerConfig
    from pi_app.web.oak_viewer import create_app

    app = create_app(None, OakWebViewerConfig())
    rules = {rule.rule for rule in app.url_map.iter_rules()}
    assert "/routes" in rules
    assert "/api/teach/compile" in rules
    page = app.test_client().get("/")
    assert page.status_code == 200
    assert '<a href="/routes" class="nav-link">Routes</a>' in page.get_data(as_text=True)
    mission = app.test_client().get("/routes", environ_base=LOCAL)
    assert mission.status_code == 200
    html = mission.get_data(as_text=True)
    assert "START" in html
    assert "Dry-Run Check" in html
    assert "I have physically unplugged the charger lead & garage door is open" in html
    assert "/api/route/dry_run" in rules


def _exit_route():
    return {
        "version": 2,
        "name": "garage_out",
        "segments": [
            {"id": "garage", "type": "EXIT_INDOOR", "distance_m": 4.0},
            {"id": "yard", "type": "DRIVE_RTK", "waypoints": [
                {"lat": 44.05, "lon": -123.10, "name": "a"},
                {"lat": 44.0503, "lon": -123.10, "name": "b"},
            ]},
        ],
    }


def _drive_route():
    return {
        "version": 2,
        "name": "yard_only",
        "segments": [
            {"id": "yard", "type": "DRIVE_RTK", "waypoints": [
                {"lat": 44.05, "lon": -123.10, "name": "a"},
                {"lat": 44.0502, "lon": -123.10, "name": "b"},
            ]},
        ],
    }


def _full_route():
    stage = {"stage_lat": 44.05, "stage_lon": -123.10, "stage_heading_deg": 90.0}
    return {
        "version": 2,
        "name": "garage_to_barn",
        "segments": [
            {"id": "garage", "type": "EXIT_INDOOR", "distance_m": 2.0},
            {"id": "outdoor", "type": "LOCK_RUN"},
            {"id": "yard", "type": "DRIVE_RTK", "waypoints": [
                {"lat": 44.05, "lon": -123.10, "name": "a"},
                {"lat": 44.0501, "lon": -123.10, "name": "b"},
            ]},
            {"id": "red_gate", "type": "GATE_PASS", "gate_kind": "farm",
             "start_mode": "watch", **stage},
            {"id": "bridge", "type": "BRIDGE_CROSS", "distance_m": 8.0},
            {"id": "wire_gate", "type": "GATE_PASS", "gate_kind": "wire",
             "start_mode": "operator", **stage,
             "clear_lat": 44.0502, "clear_lon": -123.10},
            {"id": "barn", "type": "ENTER_INDOOR", "distance_m": 2.0},
        ],
    }


class _StartRec:
    """Accepts the one-argument start the controller has today."""

    def __init__(self):
        self.calls = []

    def start_route_mission(self, target):
        self.calls.append(target)
        return True, "queued"

    def get_route_mission_status(self):
        return {"state": "IDLE", "segment_index": None}


class _StartRecKw(_StartRec):
    def start_route_mission(self, target, charger_lead_unplugged_confirmed=False):
        self.calls.append((target, charger_lead_unplugged_confirmed))
        return True, "queued"


class _Boom:
    def __getattr__(self, name):
        def _no(*_a, **_k):
            raise AssertionError(f"endpoint touched controller.{name}")
        return _no


def _api_client(controller, routes_dir):
    from config import OakWebViewerConfig
    from pi_app.web import oak_viewer
    from pi_app.web.oak_viewer import create_app

    oak_viewer._ROUTE_DIR = routes_dir
    app = create_app(None, OakWebViewerConfig(), controller=controller)
    app.testing = True
    return app.test_client()


def _post(client, path, body):
    return client.post(path, json=body, environ_base=LOCAL)


def test_exit_indoor_start_requires_exact_unplugged_confirm(tmp_path, monkeypatch):
    from pi_app.web import oak_viewer

    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", tmp_path)
    (tmp_path / "garage_out.json").write_text(json.dumps(_exit_route()))
    rec = _StartRec()
    client = _api_client(rec, tmp_path)

    missing = _post(client, "/api/route/start", {"name": "garage_out"})
    assert missing.status_code == 400
    assert missing.get_json() == {"ok": False, "error": "charger_lead_unplugged_confirm_required"}

    truthy = _post(client, "/api/route/start", {
        "name": "garage_out", "charger_lead_unplugged_confirmed": "yes",
    })
    assert truthy.status_code == 400
    assert truthy.get_json()["error"] == "charger_lead_unplugged_confirm_required"

    number = _post(client, "/api/route/start", {
        "name": "garage_out", "charger_lead_unplugged_confirmed": 1,
    })
    assert number.status_code == 400
    assert rec.calls == []

    inline = _post(client, "/api/route/start", _exit_route())
    assert inline.status_code == 400
    assert rec.calls == []

    ok = _post(client, "/api/route/start", {
        "name": "garage_out", "charger_lead_unplugged_confirmed": True,
    })
    assert ok.status_code == 200
    assert ok.get_json()["ok"] is True
    assert ok.get_json()["reason"] == "queued"
    assert len(rec.calls) == 1
    assert rec.calls[0].name == "garage_out.json"

    sent = _exit_route()
    sent["charger_lead_unplugged_confirmed"] = True
    kw = _StartRecKw()
    client_kw = _api_client(kw, tmp_path)
    forwarded = _post(client_kw, "/api/route/start", sent)
    assert forwarded.status_code == 200
    target, confirmed = kw.calls[0]
    assert confirmed is True
    assert "charger_lead_unplugged_confirmed" not in target
    assert any(seg["type"] == "EXIT_INDOOR" for seg in target["segments"])


def test_drive_route_starts_without_unplugged_confirm(tmp_path, monkeypatch):
    from pi_app.web import oak_viewer

    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", tmp_path)
    rec = _StartRec()
    client = _api_client(rec, tmp_path)
    resp = _post(client, "/api/route/start", _drive_route())
    assert resp.status_code == 200
    assert resp.get_json()["ok"] is True
    assert rec.calls == [_drive_route()]


def test_dry_run_ready_route_and_rejects_bad_paths(tmp_path, monkeypatch):
    from pi_app.web import oak_viewer

    routes = tmp_path / "routes"
    routes.mkdir()
    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", routes)
    (routes / "yard_only.json").write_text(json.dumps(_drive_route()))
    (routes / "broken.json").write_text("{not json")
    (routes / "schema.json").write_text(json.dumps({"version": 2, "name": "x"}))
    outside = tmp_path / "secret_route_dry_run.json"
    outside.write_text(json.dumps(_drive_route()))
    (routes / "link.json").symlink_to(outside)

    boom = _Boom()
    client = _api_client(boom, routes)

    good = _post(client, "/api/route/dry_run", {"route": "yard_only.json"})
    assert good.status_code == 200
    body = good.get_json()
    assert body["ok"] is True
    assert body["verdict"] == "READY"
    assert body["warnings"] == []
    assert body["file"] == "yard_only.json"
    assert [leg["type"] for leg in body["legs"]] == ["DRIVE_RTK"]
    assert body["segment_sequence"] == ["DRIVE_RTK"]
    assert body["counts"] == {"indoor": 0, "bridge": 0, "gate": 0}
    assert body["total_distance_m"] == body["legs"][0]["distance_m"] > 0
    assert body["legs"][0]["action"] == "START_WAYPOINT_NAV"

    escape = _post(client, "/api/route/dry_run", {"route": "../secret_route_dry_run.json"})
    assert escape.status_code == 400
    assert escape.get_json()["error"] == "path_rejected"

    absolute = _post(client, "/api/route/dry_run", {"route": str(outside)})
    assert absolute.status_code == 400
    assert absolute.get_json()["error"] == "path_rejected"

    nested = _post(client, "/api/route/dry_run", {"route": "nested/yard_only.json"})
    assert nested.status_code == 400

    linked = _post(client, "/api/route/dry_run", {"route": "link.json"})
    assert linked.status_code == 400
    assert linked.get_json()["error"] == "path_rejected"

    invalid = _post(client, "/api/route/dry_run", {"route": "broken.json"})
    assert invalid.status_code == 400
    assert invalid.get_json() == {"ok": False, "error": "invalid_json"}

    schema = _post(client, "/api/route/dry_run", {"route": "schema.json"})
    assert schema.status_code == 400
    assert schema.get_json()["ok"] is False

    missing = _post(client, "/api/route/dry_run", {"route": "nope.json"})
    assert missing.status_code == 404

    public = client.post(
        "/api/route/dry_run",
        json={"route": "yard_only.json"},
        environ_base={"REMOTE_ADDR": "203.0.113.7"},
    )
    assert public.status_code == 403


def test_dry_run_walks_every_leg_and_flags_exit_indoor(tmp_path, monkeypatch):
    from pi_app.web import oak_viewer

    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", tmp_path)
    (tmp_path / "garage_to_barn.json").write_text(json.dumps(_full_route()))
    (tmp_path / "short.json").write_text(json.dumps({
        "version": 2,
        "name": "short_exit",
        "segments": [{"id": "garage", "type": "EXIT_INDOOR"}],
    }))
    client = _api_client(_Boom(), tmp_path)

    full = _post(client, "/api/route/dry_run", {"route": "garage_to_barn.json"}).get_json()
    assert full["ok"] is True
    assert full["verdict"] == "NEEDS_REVIEW"
    assert [leg["type"] for leg in full["legs"]] == [
        "EXIT_INDOOR", "LOCK_RUN", "DRIVE_RTK", "GATE_PASS", "BRIDGE_CROSS", "GATE_PASS", "ENTER_INDOOR",
    ]
    assert full["counts"] == {"indoor": 2, "bridge": 1, "gate": 2}
    assert full["total_distance_m"] >= 12.0
    assert "charger_lead_unplugged_required" in full["legs"][0]["safety_flags"]
    assert "operator_go_required" in full["legs"][5]["safety_flags"]
    assert any("charger lead" in w for w in full["warnings"])
    assert any("operator GO" in w for w in full["warnings"])
    assert not any(w.startswith("dry_run_stopped") for w in full["warnings"])

    listed = client.get("/api/route/list", environ_base=LOCAL).get_json()["routes"]
    by_file = {row["file"]: row for row in listed}
    assert by_file["garage_to_barn.json"]["has_exit_indoor"] is True
    assert by_file["short.json"]["has_exit_indoor"] is True

    short = _post(client, "/api/route/dry_run", {"route": "short.json"}).get_json()
    assert short["ok"] is True
    assert short["verdict"] == "NEEDS_REVIEW"
    assert any("distance_m" in w for w in short["warnings"])
    assert any(w.startswith("dry_run_stopped") for w in short["warnings"])
