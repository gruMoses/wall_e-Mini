"""Local-peer guard on the web control routes (pi_app/web/peer_guard.py,
docs/status_audit_2026-11-25.md section 2, item 3)."""

from __future__ import annotations

import logging
from unittest.mock import MagicMock

import pytest

flask = pytest.importorskip("flask")

from pi_app.web import peer_guard as pg  # noqa: E402


# ---------------------------------------------------------------- addresses


@pytest.mark.parametrize("addr", [
    "127.0.0.1", "127.8.9.10", "::1",
    "10.0.0.5", "172.16.0.1", "172.31.255.254", "192.168.84.23", "192.168.87.200",
    "100.64.0.1", "100.101.102.103", "100.127.255.254",
    "fd7a:115c:a1e0::1", "fe80::1", "fe80::1%wlan0", "fd00::2",
    "::ffff:192.168.86.4", "[::1]",
])
def test_allowed_addresses(addr):
    assert pg.address_allowed(addr)


@pytest.mark.parametrize("addr", [
    "8.8.8.8", "172.32.0.1", "172.15.255.255", "100.63.255.255", "100.128.0.1",
    "11.0.0.1", "192.169.0.1", "2001:4860:4860::8888", "::ffff:8.8.8.8",
    "", "not-an-ip", None, "192.168.1", "999.1.1.1",
])
def test_refused_addresses(addr):
    assert not pg.address_allowed(addr)


def test_check_peer_lan_ignores_forwarding_headers():
    # A LAN peer's headers are its own: they neither help nor hurt it.
    assert pg.check_peer("192.168.84.50", {"X-Forwarded-For": "8.8.8.8"})[0]
    assert pg.check_peer("192.168.84.50", {pg.FUNNEL_HEADER: "?1"})[0]
    assert not pg.check_peer("8.8.8.8", {"X-Forwarded-For": "192.168.84.50"})[0]


def test_check_peer_tailscale_serve():
    # tailscale serve: socket peer loopback, client in X-Forwarded-For.
    assert pg.check_peer("127.0.0.1", {"X-Forwarded-For": "100.88.1.2"}) == (True, "ok")
    assert pg.check_peer("127.0.0.1", {"X-Forwarded-For": "fd7a:115c:a1e0::9"})[0]
    assert pg.check_peer("127.0.0.1", {"X-Forwarded-For": "1.2.3.4, 100.88.1.2"})[0]
    ok, reason = pg.check_peer("127.0.0.1", {"X-Forwarded-For": "100.88.1.2, 1.2.3.4"})
    assert not ok and "1.2.3.4" in reason
    assert not pg.check_peer("127.0.0.1", {"X-Forwarded-For": "garbage"})[0]
    assert pg.check_peer("127.0.0.1", {})[0]
    assert pg.check_peer("127.0.0.1", None)[0]


def test_check_peer_funnel_refused():
    ok, reason = pg.check_peer("127.0.0.1", {pg.FUNNEL_HEADER: "?1", "X-Forwarded-For": "100.88.1.2"})
    assert not ok and "Funnel" in reason


def test_warn_limiter():
    lim = pg._WarnLimiter()
    assert lim.should_log("a", now=0.0)
    assert not lim.should_log("a", now=5.0)
    assert lim.should_log("b", now=5.0)
    assert lim.should_log("a", now=10.5)


# ---------------------------------------------------------------- routes

OAK_ROUTES = [
    ("POST", "/api/follow_me"),
    ("POST", "/api/follow_me/params"),
    ("POST", "/api/manual/netting_mute"),
    ("POST", "/api/charger/mode"),
    ("POST", "/api/charger/clear_fault"),
]
NAV_ROUTES = [
    ("POST", "/api/nav/waypoints"),
    ("POST", "/api/nav/load"),
    ("DELETE", "/api/nav/waypoints/test_route"),
    ("POST", "/api/nav/start"),
    ("POST", "/api/nav/stop"),
    ("POST", "/api/nav/skip"),
    ("POST", "/api/nav/go"),
]


@pytest.fixture
def oak_client():
    from config import OakWebViewerConfig
    from pi_app.web.oak_viewer import create_app

    controller = MagicMock()
    charge_manager = MagicMock()
    charge_manager.set_mode.return_value = (True, "ok")
    charge_manager.clear_fault.return_value = (True, "ok")
    charge_manager.get_status.return_value = {"mode": "hold"}
    app = create_app(None, OakWebViewerConfig(), controller=controller,
                     charge_manager=charge_manager)
    app.testing = True
    return app.test_client(), controller, charge_manager


@pytest.fixture
def nav_client(tmp_path, monkeypatch):
    from pi_app.web import waypoint_nav_ui

    monkeypatch.setattr(waypoint_nav_ui, "_ROUTES_DIR", tmp_path)
    controller = MagicMock()
    app = flask.Flask(__name__)
    app.register_blueprint(waypoint_nav_ui.create_nav_blueprint(controller=controller))
    app.testing = True
    return app.test_client(), controller


def _send(client, method, path, remote, headers=None):
    return client.open(path, method=method, json={"on": False, "mode": "hold"},
                       headers=headers or {}, environ_base={"REMOTE_ADDR": remote})


@pytest.mark.parametrize("method,path", OAK_ROUTES)
def test_oak_routes_refuse_public_peer(oak_client, method, path, caplog):
    client, controller, charge_manager = oak_client
    caplog.set_level(logging.WARNING, logger="pi_app.web.peer_guard")
    pg._limiter = pg._WarnLimiter()
    resp = _send(client, method, path, "203.0.113.7")
    assert resp.status_code == 403
    assert resp.get_json()["error"] == "local network only"
    assert controller.method_calls == []
    assert charge_manager.method_calls == []
    assert any("203.0.113.7" in r.getMessage() and path in r.getMessage() for r in caplog.records)


@pytest.mark.parametrize("method,path", OAK_ROUTES)
@pytest.mark.parametrize("remote,headers", [
    ("127.0.0.1", None),                                   # shell on the robot
    ("192.168.84.31", None),                               # phone on home Wi-Fi
    ("100.70.1.2", None),                                  # tailnet, direct to :8080
    ("127.0.0.1", {"X-Forwarded-For": "100.70.1.2"}),      # tailscale serve HTTPS
])
def test_oak_routes_pass_local_peers(oak_client, method, path, remote, headers):
    client, _, _ = oak_client
    resp = _send(client, method, path, remote, headers)
    assert resp.status_code != 403


@pytest.mark.parametrize("method,path", OAK_ROUTES)
def test_oak_routes_refuse_funnel(oak_client, method, path):
    client, _, _ = oak_client
    resp = _send(client, method, path, "127.0.0.1",
                 {pg.FUNNEL_HEADER: "?1", "X-Forwarded-For": "198.51.100.4"})
    assert resp.status_code == 403


def test_charger_mode_applies_for_local_peer_only(oak_client):
    client, _, charge_manager = oak_client
    assert _send(client, "POST", "/api/charger/mode", "8.8.8.8").status_code == 403
    charge_manager.set_mode.assert_not_called()
    assert _send(client, "POST", "/api/charger/mode", "192.168.84.31").status_code == 200
    charge_manager.set_mode.assert_called_once_with("hold")


@pytest.mark.parametrize("method,path", NAV_ROUTES)
def test_nav_routes_refuse_public_peer(nav_client, method, path):
    client, controller = nav_client
    resp = _send(client, method, path, "198.51.100.9")
    assert resp.status_code == 403
    assert controller.method_calls == []


@pytest.mark.parametrize("method,path", NAV_ROUTES)
def test_nav_routes_pass_local_peers(nav_client, method, path):
    client, _ = nav_client
    for remote, headers in (("192.168.86.10", None), ("127.0.0.1", {"X-Forwarded-For": "100.99.0.1"})):
        assert _send(client, method, path, remote, headers).status_code != 403


def test_get_routes_stay_open(oak_client, nav_client):
    client, _, _ = oak_client
    assert client.get("/api/charger", environ_base={"REMOTE_ADDR": "8.8.8.8"}).status_code == 200
    nclient, _ = nav_client
    assert nclient.get("/api/nav/waypoints", environ_base={"REMOTE_ADDR": "8.8.8.8"}).status_code == 200


def test_endpoint_names_unchanged(oak_client):
    client, _, _ = oak_client
    names = {r.endpoint for r in client.application.url_map.iter_rules()}
    assert {"api_follow_me_toggle", "api_charger_mode", "api_netting_mute"} <= names
