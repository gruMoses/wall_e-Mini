"""Phone route-mission page (GET /routes) and its registration on the viewer app."""

from __future__ import annotations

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
    assert "START" in mission.get_data(as_text=True)
