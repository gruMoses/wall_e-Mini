"""Bluetooth serial: pairing window and paired phones only (2026-12-19).

Kevin's decision: pairing is the lock. A new phone can pair only during a
2 minute window opened from the Drive page while the robot is disarmed;
only bonded phones get the serial link, with no key. Design:
docs/phone_bluetooth_link_design.md section 9. BlueZ and the sockets are
fakes here; the real chip is checked on the robot (section 9, checks).
"""

from __future__ import annotations

import json
import logging
import os
import shutil
import socket
import subprocess
import tempfile
import threading

import pytest

from pi_app.cli import spp_server as spp
from pi_app.io import bt_pairing as bp

ROBOT = "B8:27:EB:00:00:01"
PHONE = "AA:BB:CC:DD:EE:01"
STRANGER = "AA:BB:CC:DD:EE:99"


class FakeBluez:
    def __init__(self, devices=None, pairable=False, discoverable=False):
        self.address = ROBOT
        self.name = "hci0"
        self.props = {"Address": ROBOT, "Pairable": pairable, "Discoverable": discoverable,
                      "PairableTimeout": 0, "DiscoverableTimeout": 0, "Powered": True}
        self.devs = devices if devices is not None else []
        self.sets = []
        self.removed = []
        self.fail = False
        self.keys = set()

    def adapter_props(self):
        if self.fail:
            raise RuntimeError("org.freedesktop.DBus.Error.NoReply")
        return dict(self.props)

    def set_adapter(self, name, value):
        if self.fail:
            raise RuntimeError("org.freedesktop.DBus.Error.NoReply")
        self.sets.append((name, value))
        self.props[name] = value

    def devices(self):
        if self.fail:
            raise RuntimeError("org.freedesktop.DBus.Error.NoReply")
        return [dict(d) for d in self.devs]

    def remove_device(self, path):
        self.removed.append(path)
        self.devs = [d for d in self.devs if d["path"] != path]

    def stored_link_key(self, addr):
        return addr in self.keys


def dev(addr, paired=True, bonded=True, name="Pixel", **kw):
    d = {"Address": addr, "Alias": name, "Paired": paired, "Connected": False,
         "Blocked": False, "path": "/org/bluez/hci0/dev_" + addr.replace(":", "_")}
    if bonded is not None:
        d["Bonded"] = bonded
    d.update(kw)
    return d


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def window(devs=None, **kw):
    bz = FakeBluez(devs if devs is not None else [dev(PHONE)], **kw)
    clk = Clock()
    return bp.PairingWindow(bz, now_fn=clk), bz, clk


# -- the window -----------------------------------------------------------------

def test_start_closes_the_adapter_whatever_its_state():
    w, bz, clk = window(pairable=True, discoverable=True)
    w.start()
    assert bz.props["Pairable"] is False and bz.props["Discoverable"] is False
    assert not w.is_open()


def test_open_sets_bluez_own_timeouts_first_then_opens(caplog):
    w, bz, clk = window()
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        r = w.open()
    assert r["ok"] and r["window_open"] and r["remaining_s"] == 120
    assert bz.sets[:4] == [("PairableTimeout", 120), ("DiscoverableTimeout", 120),
                           ("Pairable", True), ("Discoverable", True)]
    assert "window OPEN for 120 s" in caplog.text


def test_window_closes_by_itself_on_time(caplog):
    w, bz, clk = window()
    w.open()
    clk.t += 119.0
    w.tick()
    assert w.is_open() and bz.props["Pairable"] is True
    clk.t += 1.0
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        w.tick()
    assert not w.is_open()
    assert bz.props["Pairable"] is False and bz.props["Discoverable"] is False
    assert "window CLOSED (time)" in caplog.text


def test_open_that_bluez_refuses_leaves_no_window():
    w, bz, clk = window()
    bz.fail = True
    r = w.open()
    assert r == {"ok": False, "error": "bluez", "detail": "org.freedesktop.DBus.Error.NoReply"}
    assert not w.is_open()


def test_bond_during_the_window_is_journaled(caplog):
    w, bz, clk = window(devs=[])
    w.start()
    w.open()
    bz.devs.append(dev(PHONE, name="Pixel 8"))
    clk.t += 1.0
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        w.tick()
    assert "phone BONDED: %s (Pixel 8)" % PHONE in caplog.text


def test_bond_outside_a_window_is_journaled_as_such(caplog):
    w, bz, clk = window(devs=[])
    w.start()
    bz.devs.append(dev(STRANGER, name="x"))
    clk.t += bp.BOND_SCAN_IDLE_S
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        w.tick()
    assert "BONDED OUTSIDE a pairing window: %s" % STRANGER in caplog.text


# -- the gate: bonded phones only -------------------------------------------------

def test_bonded_phone_is_accepted():
    w, bz, clk = window()
    assert w.check_peer(PHONE, ROBOT) == (True, "bonded")
    assert w.check_peer(PHONE.lower(), ROBOT.lower()) == (True, "bonded")


@pytest.mark.parametrize("d", [
    dev(PHONE, paired=True, bonded=False),      # a temporary ("no bonding") pairing
    dev(PHONE, paired=False, bonded=False),
    dev(PHONE, Blocked=True),
])
def test_paired_but_not_bonded_or_blocked_is_refused(d):
    w, bz, clk = window(devs=[d])
    assert w.check_peer(PHONE, ROBOT) == (False, "not_paired")


def test_unknown_peer_and_garbage_address_are_refused():
    w, bz, clk = window()
    assert w.check_peer(STRANGER, ROBOT) == (False, "not_paired")
    assert w.check_peer("not-an-address", ROBOT) == (False, "not_paired")


def test_without_the_bonded_property_the_stored_key_decides():
    w, bz, clk = window(devs=[dev(PHONE, bonded=None)])
    assert w.check_peer(PHONE, ROBOT) == (False, "not_paired")
    bz.keys.add(PHONE)
    assert w.check_peer(PHONE, ROBOT) == (True, "bonded")


def test_bluez_not_answering_refuses():
    w, bz, clk = window()
    bz.fail = True
    assert w.check_peer(PHONE, ROBOT) == (False, "bt_check_failed")


@pytest.mark.parametrize("local", [None, "B8:27:EB:00:00:02", "garbage"])
def test_link_on_another_or_unknown_local_adapter_is_refused(local):
    w, bz, clk = window()
    assert w.check_peer(PHONE, local) == (False, "bt_check_failed")


@pytest.mark.parametrize("flag", ["Pairable", "Discoverable"])
def test_adapter_open_outside_a_window_refuses_even_a_bonded_phone(flag, caplog):
    w, bz, clk = window()
    bz.props[flag] = True
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        assert w.check_peer(PHONE, ROBOT) == (False, "bt_open")
    assert "OPEN outside a pairing window" in caplog.text
    assert w.status()["open_outside_window"] is True


def test_tick_closes_an_adapter_found_open_and_links_come_back(caplog):
    w, bz, clk = window()
    bz.props["Discoverable"] = True        # e.g. bt_always_discoverable.sh at boot
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        w.tick()
        assert bz.props["Discoverable"] is False
        w.tick()
    assert "closed again" in caplog.text
    assert w.check_peer(PHONE, ROBOT) == (True, "bonded")


def test_during_a_window_a_bonded_phone_is_accepted_and_a_stranger_is_not():
    w, bz, clk = window()
    w.open()
    assert w.check_peer(PHONE, ROBOT) == (True, "bonded")
    assert w.check_peer(STRANGER, ROBOT) == (False, "not_paired")


# -- the relay: a refused link relays nothing ------------------------------------

class _Sock:
    """An accepted RFCOMM socket stand-in over a socketpair."""

    def __init__(self, s, local=ROBOT):
        self.s = s
        self.local = local

    level = 2

    def getsockname(self):
        return (self.local, 1)

    def getsockopt(self, level, opt, n):
        assert (level, opt) == (bp.SOL_BLUETOOTH, bp.BT_SECURITY)
        if self.level is None:
            raise OSError("no")
        return bytes([self.level, 0])

    def __getattr__(self, n):
        return getattr(self.s, n)


def _listener_spy():
    d = tempfile.mkdtemp(prefix="w", dir="/tmp")
    addr = os.path.join(d, "s")
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(addr)
    srv.listen(1)
    srv.settimeout(0.5)
    return srv, addr, d


@pytest.mark.parametrize("peer,devs,code", [
    (STRANGER, [dev(PHONE)], "not_paired"),
    (PHONE, [dev(PHONE, bonded=False)], "not_paired"),
])
def test_unbonded_peer_gets_one_refusal_line_and_nothing_is_relayed(peer, devs, code):
    w, bz, clk = window(devs=devs)
    phone, robot_side = socket.socketpair()
    srv, addr, d = _listener_spy()
    try:
        phone.sendall(b'{"type":"link","v":1}\n{"type":"arm","pid":"0123456789abcdef"}\n')
        assert spp.refuse_unless_bonded(w, _Sock(robot_side), (peer, 1)) is False
        phone.settimeout(2.0)
        got = b""
        while True:
            chunk = phone.recv(4096)
            if not chunk:
                break
            got += chunk
        assert [json.loads(x) for x in got.splitlines()] == [{"type": "error", "error": code}]
        with pytest.raises(socket.timeout):
            srv.accept()                      # the wall-e side never heard of it
    finally:
        phone.close(); srv.close(); os.unlink(addr); os.rmdir(d)


def test_bonded_peer_is_served_and_relayed_with_the_bonded_flag():
    w, bz, clk = window()
    phone, robot_side = socket.socketpair()
    assert spp.refuse_unless_bonded(w, _Sock(robot_side), (PHONE, 1)) is True
    srv, addr, d = _listener_spy()
    try:
        t = threading.Thread(target=spp.relay_client,
                             args=(robot_side, (PHONE, 1), b'{"type":"link","v":1}\n'),
                             kwargs={"addr": addr, "bonded": True}, daemon=True)
        t.start()
        srv.settimeout(2.0)
        up, _ = srv.accept()
        up.settimeout(2.0)
        f = up.makefile("rb")
        assert json.loads(f.readline()) == {"ev": "open", "addr": PHONE, "bonded": True}
        phone.close()
        t.join(timeout=3.0)
        up.close()
    finally:
        srv.close(); os.unlink(addr); os.rmdir(d)


def test_relay_never_claims_a_bond_by_default():
    assert "bonded" not in json.loads(spp.relay_open_line((PHONE, 1)))
    assert "bonded" not in json.loads(spp.relay_open_line((PHONE, 1), bonded="yes"))


def test_gate_connection_refuses_when_the_check_raises():
    class Boom:
        def check_peer(self, *a):
            raise RuntimeError("x")
    phone, robot_side = socket.socketpair()
    try:
        assert spp.gate_connection(Boom(), _Sock(robot_side), (PHONE, 1)) == (False, "bt_check_failed")
    finally:
        phone.close(); robot_side.close()


def test_relay_waits_for_the_adapter_and_closes_it_at_start():
    tries = []

    def cls(spec):
        tries.append(spec)
        if len(tries) < 3:
            raise LookupError("no adapter")
        return FakeBluez(pairable=True, discoverable=True)

    w = spp.open_pairing_window("hci1", bluez_cls=cls, sleep=lambda s: None)
    assert tries == ["hci1"] * 3
    assert w._bz.props["Pairable"] is False and w._bz.props["Discoverable"] is False
    assert spp.window_adapter_address(w) == ROBOT


# -- RFCOMM security ------------------------------------------------------------------

class _SecSock:
    def __init__(self, sticks=True):
        self.level = 1
        self.sticks = sticks

    def setsockopt(self, level, opt, val):
        assert (level, opt) == (bp.SOL_BLUETOOTH, bp.BT_SECURITY)
        if self.sticks:
            self.level = val[0]

    def getsockopt(self, level, opt, n):
        return bytes([self.level, 0])


def test_rfcomm_requires_an_encrypted_link_medium_level():
    s = _SecSock()
    assert bp.require_encryption(s) == bp.BT_SECURITY_MEDIUM == 2
    with pytest.raises(OSError):
        bp.require_encryption(_SecSock(sticks=False))


# -- control requests -----------------------------------------------------------------

def test_control_commands():
    w, bz, clk = window()
    assert bp.handle_ctl(w, {"cmd": "open"})["window_open"] is True
    st = bp.handle_ctl(w, {"cmd": "status"})
    assert st["phones"] == [{"addr": PHONE, "name": "Pixel", "connected": False}]
    assert bp.handle_ctl(w, {"cmd": "close", "why": "armed"})["window_open"] is False
    assert bp.handle_ctl(w, {"cmd": "forget", "addr": "nonsense"}) == {"ok": False, "error": "bad_addr"}
    assert bp.handle_ctl(w, {"cmd": "forget", "addr": PHONE}) == {"ok": True}
    assert bz.removed == ["/org/bluez/hci0/dev_" + PHONE.replace(":", "_")]
    assert bp.handle_ctl(w, {"cmd": "forget", "addr": PHONE})["error"] == "unknown_addr"
    assert bp.handle_ctl(w, {"cmd": "rm -rf"})["error"] == "bad_cmd"
    assert bp.handle_ctl(w, None)["error"] == "bad_request"


def test_close_without_a_window_touches_nothing():
    w, bz, clk = window()
    bp.handle_ctl(w, {"cmd": "close", "why": "armed"})
    assert bz.sets == []


def test_control_socket_round_trip_and_uid_checks():
    w, bz, clk = window()
    d = tempfile.mkdtemp(prefix="w", dir="/tmp")
    addr = os.path.join(d, "ctl")
    uid = {"v": 1000}
    srv = bp.CtlServer(lambda req: bp.handle_ctl(w, req), addr=addr,
                       allowed_uids=(0, 1000), uid_fn=lambda s: uid["v"])
    assert srv.start()
    try:
        r = bp.ctl_request({"cmd": "open"}, addr=addr, server_uids=(1000,),
                           uid_fn=lambda s: 1000)
        assert r["ok"] and r["window_open"]
        # The client trusts only a root server.
        r = bp.ctl_request({"cmd": "status"}, addr=addr, uid_fn=lambda s: 1000)
        assert r == {"ok": False, "error": "relay_unreachable"}
        # The server answers only root and the drive user.
        uid["v"] = 1234
        r = bp.ctl_request({"cmd": "close"}, addr=addr, server_uids=(1000,),
                           uid_fn=lambda s: 1000)
        assert r == {"ok": False, "error": "relay_unreachable"}
        assert w.is_open()
    finally:
        srv.stop()
        os.unlink(addr); os.rmdir(d)


def test_no_relay_is_unreachable():
    r = bp.ctl_request({"cmd": "status"}, addr="/tmp/does-not-exist-ctl", uid_fn=lambda s: 0)
    assert r == {"ok": False, "error": "relay_unreachable"}


# -- the drive side: never while armed, closed on arming -------------------------------

class Relay:
    def __init__(self):
        self.reqs = []
        self.open = False

    def __call__(self, req):
        self.reqs.append(req)
        if req["cmd"] == "open":
            self.open = True
        elif req["cmd"] == "close":
            self.open = False
        return {"ok": True, "window_open": self.open}


@pytest.mark.parametrize("armed,err", [(True, "armed"), (None, "robot_state_unknown")])
def test_window_never_opens_unless_known_disarmed(armed, err):
    relay = Relay()
    g = bp.PairingGate(lambda: armed, relay)
    assert g.open() == {"ok": False, "error": err, "armed": armed}
    assert relay.reqs == []


def test_window_opens_when_disarmed_and_closes_on_arming():
    relay, st = Relay(), {"armed": False}
    clk = Clock()
    g = bp.PairingGate(lambda: st["armed"], relay, now_fn=clk)
    assert g.open()["window_open"] is True
    g.tick()
    assert relay.open                     # disarmed: left alone
    st["armed"] = True
    g.tick()
    assert not relay.open
    assert relay.reqs[-1] == {"cmd": "close", "why": "armed"}


def test_armed_sweep_closes_a_window_this_process_did_not_open():
    relay, clk = Relay(), Clock()
    relay.open = True                     # opened before a wall-e restart
    g = bp.PairingGate(lambda: True, relay, now_fn=clk)
    g.tick()
    assert not relay.open
    n = len(relay.reqs)
    clk.t += 0.5
    g.tick()
    assert len(relay.reqs) == n           # no request storm while armed
    clk.t += bp.PairingGate.SWEEP_S
    g.tick()
    assert len(relay.reqs) == n + 1


def test_forget_needs_a_disarmed_robot():
    relay = Relay()
    assert bp.PairingGate(lambda: True, relay).forget(PHONE)["error"] == "armed"
    assert relay.reqs == []


# -- the routes in the drive process ------------------------------------------------

def _client(token="", armed=False, rc=(False, False)):
    """``armed``: what the robot's fresh telemetry says (pairing_armed_fn);
    a callable, or a value. ``rc``: the session's RC provider."""
    from flask import Flask
    from pi_app.web.teleop import TeleopSession, register_teleop
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False,
                      rc_state_provider=(lambda: rc) if rc is not None else None)
    armed_fn = armed if callable(armed) else (lambda: armed)
    relay = Relay()
    captured = {}
    app = Flask(__name__)
    d = tempfile.mkdtemp()
    old = os.environ.pop("WALL_E_TELEOP_TOKEN", None)
    if not token:
        os.environ["WALL_E_TELEOP_TOKEN"] = ""   # the key off, as run_main.sh does
    try:
        # phone_bt_link=False keeps the Bluetooth listener off; the gate is
        # built with register_teleop's own armed check through a hook.
        import pi_app.io.bt_pairing as mod
        real = mod.PairingGate

        def factory(armed_fn, *a, **k):
            captured["g"] = real(armed_fn, relay)
            captured["g"].start = lambda: None
            return captured["g"]
        mod.PairingGate = factory
        try:
            register_teleop(app, s, token=token, token_path=os.path.join(d, "t"),
                            phone_bt_link=True, pairing_armed_fn=armed_fn)
        finally:
            mod.PairingGate = real
    finally:
        os.environ.pop("WALL_E_TELEOP_TOKEN", None)
        if old is not None:
            os.environ["WALL_E_TELEOP_TOKEN"] = old
        shutil.rmtree(d, ignore_errors=True)
    return app.test_client(), s, relay, captured["g"]


@pytest.fixture
def no_listener(monkeypatch):
    from pi_app.web import phone_link as pl
    monkeypatch.setattr(pl.BtLinkListener, "start", lambda self: False)


def test_routes_open_status_close_and_forget(no_listener):
    c, s, relay, g = _client()
    assert c.get("/api/teleop/bt/pairing").get_json()["available"] is True
    r = c.post("/api/teleop/bt/pairing", json={"action": "open"}).get_json()
    assert r["ok"] and r["window_open"]
    r = c.post("/api/teleop/bt/pairing", json={"action": "close"}).get_json()
    assert r["ok"] and not r["window_open"]
    assert c.post("/api/teleop/bt/pairing", json={"action": "x"}).status_code == 400
    c.post("/api/teleop/bt/forget", json={"addr": PHONE})
    assert relay.reqs[-1] == {"cmd": "forget", "addr": PHONE}


def test_route_refuses_to_open_while_the_phone_session_is_armed(no_listener):
    c, s, relay, g = _client()
    ok, _ = s.arm(rc_in_hand=True, hold_ms=600, client_id="x")
    assert ok and s.armed
    r = c.post("/api/teleop/bt/pairing", json={"action": "open"}).get_json()
    assert r["error"] == "armed" and not relay.open


def test_route_refuses_while_rc_armed_or_unknown(no_listener):
    c, s, relay, g = _client(armed=True)
    assert c.post("/api/teleop/bt/pairing", json={"action": "open"}).get_json()["error"] == "armed"
    c, s, relay, g = _client(armed=None)
    assert c.post("/api/teleop/bt/pairing", json={"action": "open"}).get_json()["error"] \
        == "robot_state_unknown"


def test_window_closes_when_the_phone_session_arms(no_listener):
    c, s, relay, g = _client()
    c.post("/api/teleop/bt/pairing", json={"action": "open"})
    assert relay.open
    s.arm(rc_in_hand=True, hold_ms=600, client_id="x")
    g.tick()
    assert not relay.open


def test_routes_need_the_key_when_it_is_on(no_listener):
    c, s, relay, g = _client(token="test-token-not-real")
    assert c.get("/api/teleop/bt/pairing").status_code == 401
    assert c.post("/api/teleop/bt/pairing", json={"action": "open"}).status_code == 401
    assert c.post("/api/teleop/bt/forget", json={"addr": PHONE}).status_code == 401
    assert relay.reqs == []
    r = c.get("/api/teleop/bt/pairing", headers={"X-Teleop-Token": "test-token-not-real"})
    assert r.status_code == 200


def test_routes_are_home_network_and_tailnet_only(no_listener):
    c, s, relay, g = _client()
    r = c.post("/api/teleop/bt/pairing", json={"action": "open"},
               environ_base={"REMOTE_ADDR": "8.8.8.8"})
    assert r.status_code == 403 and relay.reqs == []
    r = c.post("/api/teleop/bt/forget", json={"addr": PHONE},
               environ_base={"REMOTE_ADDR": "8.8.8.8"})
    assert r.status_code == 403 and relay.reqs == []


def test_routes_without_the_bluetooth_link_say_off(tmp_path):
    from flask import Flask
    from pi_app.web.teleop import TeleopSession, register_teleop
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    app = Flask(__name__)
    register_teleop(app, s, token="T", token_path=str(tmp_path / "t"))
    r = app.test_client().get("/api/teleop/bt/pairing", headers={"X-Teleop-Token": "T"})
    assert r.get_json() == {"ok": False, "available": False, "error": "off"}


# -- adapter choice ----------------------------------------------------------------------

OBJS = {
    "/org/bluez": {"org.bluez.AgentManager1": {}},
    "/org/bluez/hci0": {bp.ADAPTER_IFACE: {"Address": "B8:27:EB:00:00:01"},
                        "org.bluez.GattManager1": {}, "org.bluez.LEAdvertisingManager1": {}},
    "/org/bluez/hci1": {bp.ADAPTER_IFACE: {"Address": "00:1A:7D:DA:71:13"},
                        "org.bluez.GattManager1": {}, "org.bluez.LEAdvertisingManager1": {}},
    "/org/bluez/hci0/dev_AA": {bp.DEVICE_IFACE: {}},
}


def test_adapter_choice_default_is_the_first_as_before():
    assert bp.pick_adapter(OBJS, "") == "/org/bluez/hci0"
    gatt = ("org.bluez.GattManager1", "org.bluez.LEAdvertisingManager1")
    assert bp.pick_adapter(OBJS, "", need=gatt) == "/org/bluez/hci0"


def test_adapter_choice_by_name_or_address():
    assert bp.pick_adapter(OBJS, "hci1") == "/org/bluez/hci1"
    assert bp.pick_adapter(OBJS, "00:1a:7d:da:71:13") == "/org/bluez/hci1"
    assert bp.pick_adapter(OBJS, "B8:27:EB:00:00:01") == "/org/bluez/hci0"


@pytest.mark.parametrize("spec", ["hci7", "00:00:00:00:00:00", "usb", "/org/bluez/hci0", "hci0;rm"])
def test_adapter_choice_that_matches_nothing_never_falls_back(spec):
    assert bp.pick_adapter(OBJS, spec) is None


def test_adapter_env_vars(monkeypatch):
    from pi_app.cli import ble_server
    assert spp.SPP_ADAPTER_ENV_VAR == "WALL_E_SPP_ADAPTER"
    assert ble_server.BLE_ADAPTER_ENV == "WALL_E_BLE_ADAPTER"
    monkeypatch.setenv("WALL_E_SPP_ADAPTER", " hci1 ")
    assert bp.adapter_spec_from_env("WALL_E_SPP_ADAPTER") == "hci1"
    monkeypatch.delenv("WALL_E_SPP_ADAPTER")
    assert bp.adapter_spec_from_env("WALL_E_SPP_ADAPTER") == ""


def test_bms_adapter_default_call_unchanged_and_selectable():
    from config import BmsConfig
    from pi_app.hardware.bms import bleak_client_kwargs
    cfg = BmsConfig()
    assert cfg.bms_adapter == ""
    assert bleak_client_kwargs(cfg) == {"timeout": cfg.bms_timeout_s}
    assert bleak_client_kwargs(BmsConfig(bms_adapter="hci1")) == \
        {"timeout": cfg.bms_timeout_s, "adapter": "hci1"}
    assert bleak_client_kwargs(BmsConfig(bms_adapter="AA:BB:CC:DD:EE:FF")) == \
        {"timeout": cfg.bms_timeout_s}


# -- the robot-only helpers' replacements --------------------------------------------------

def _repo(*p):
    return os.path.join(os.path.dirname(__file__), "..", "..", *p)


def test_new_agent_pairs_only_in_a_window_and_has_no_pin():
    src = open(_repo("bin", "bt_pair_agent.py")).read()
    assert '"NoInputNoOutput"' in src
    assert "Pairable" in src and "raise Rejected" in src
    assert "RequestPinCode" in src and "no PIN pairing" in src
    assert "pairable on" not in src and "discoverable-timeout 0" not in src


def test_installer_removes_the_always_open_helpers_and_has_an_undo():
    src = open(_repo("bin", "install_bt_pairing.sh")).read()
    assert "bt_always_discoverable.service" in src and "bt-pin-agent.service" in src
    assert "--undo" in src and "/var/backups/walle-bt-pairing" in src
    assert "cat " not in src                    # the old agent holds a PIN: never printed
    assert not os.path.exists(_repo("bin", "bt_always_discoverable.sh"))


# -- the page -------------------------------------------------------------------------------

NODE = shutil.which("node")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")


def _pure(expr):
    from pi_app.web.teleop import _DRIVE_HTML
    a = _DRIVE_HTML.index("/* PURE:begin")
    src = _DRIVE_HTML[a:_DRIVE_HTML.index("/* PURE:end */")]
    out = subprocess.run([NODE, "-e", src + "\nprocess.stdout.write(JSON.stringify(" + expr + "));"],
                         capture_output=True, text=True, timeout=20)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


@needs_node
def test_page_words_for_an_unpaired_phone():
    r = _pure("['not_paired','bt_open','bt_check_failed'].map(btRefusal)")
    assert r[0] == {"text": "This phone is not paired with the robot. Open PAIR A PHONE first",
                    "hold": True}
    assert r[1]["hold"] is False and r[2]["hold"] is False
    t = _pure("btOpenFailText('Open failed', new Error('Failed to open serial port.'))")
    assert t == ("Open failed: Failed to open serial port.. If this phone is not paired with "
                 "the robot, open PAIR A PHONE first.")


@needs_node
def test_page_pairing_card_states():
    base = {"ok": True, "available": True, "window_open": False, "open_outside_window": False,
            "phones": [{"addr": PHONE, "name": "Pixel <b>", "connected": True}]}
    r = _pure("[btPairView(null, 0), btPairView({available: false}, 0),"
              " btPairView(%s, 0), btPairView(%s, 0), btPairView(%s, 0), btPairView(%s, 30.2),"
              " btPairView(%s, 0)]" % (
                  json.dumps({**base, "armed": False}),
                  json.dumps({**base, "armed": True}),
                  json.dumps({**base, "armed": None}),
                  json.dumps({**base, "armed": False, "window_open": True, "remaining_s": 120}),
                  json.dumps({**base, "armed": False, "open_outside_window": True})))
    none, na, idle, armed, unknown, open_, outside = r
    assert none["badge"] == "NO ANSWER" and none["disabled"]
    assert na["badge"] == "N/A" and na["disabled"] and "wall-e-spp" in na["line"]
    assert idle["badge"] == "CLOSED" and not idle["disabled"] and idle["btn"] == "PAIR A PHONE"
    assert idle["line"] == "1 paired phone." and idle["forget"]
    assert idle["phones"] == [{"addr": PHONE, "label": "Pixel <b> · %s · connected" % PHONE}]
    assert armed["disabled"] and "Disarm to pair a phone." in armed["line"] and not armed["forget"]
    assert unknown["disabled"] and "unknown" in unknown["line"]
    assert open_["badge"] == "OPEN 90 s" and open_["btn"] == "CLOSE PAIRING" and not open_["disabled"]
    assert "Closes by itself in 90 s" in open_["line"]
    assert outside["badge"] == "OPEN!" and outside["disabled"]


@needs_node
def test_page_pairing_replies():
    r = _pure("[{ok: true}, {ok: false, error: 'armed'}, {ok: false, error: 'relay_unreachable'},"
              " {ok: false, error: 'weird'}].map(btPairReply)")
    assert r == ["OK", "Refused: disarm first",
                 "Refused: the Bluetooth helper (wall-e-spp) does not answer", "Refused: weird"]


def test_page_lists_phone_names_as_text_only():
    from pi_app.web.teleop import _DRIVE_HTML
    i = _DRIVE_HTML.index("/* Pairing window (2026-12-19")
    block = _DRIVE_HTML[i:_DRIVE_HTML.index("</script>", i)]
    assert "innerHTML" not in block and "l.textContent = p.label" in block
    assert "'X-Teleop-Token'" in block   # the key, if it is ever on, goes in a header


@needs_node
@pytest.mark.parametrize("hello", [
    {"type": "hello", "nonce": "ab" * 16, "v": 2, "paired": True},
])
def test_serial_page_answers_with_its_phone_id_only_and_comes_up(hello):
    from pi_app.tests import test_phone_link_refusal as R
    fake = R.SERIAL_FAKE.replace(
        "get writable() { return {getWriter: function () { return {write: function () { return Promise.resolve(); }",
        "get writable() { return {getWriter: function () { return {write: function (b) { __wrote.push(new TextDecoder().decode(b)); return Promise.resolve(); }")
    assert fake != R.SERIAL_FAKE
    fake = "var __wrote = [];\n" + fake % {
        "lines": json.dumps([json.dumps(hello), json.dumps({"type": "auth_ok", "pid": R.PID})]),
        "err": json.dumps(None)}
    r = R.run_page(fake, "var SPP = '00001101",
                   "TOKEN = ''; await run(500); return {wrote: __wrote, line: line('m-bt-line')};")
    sent = [json.loads(x) for x in "".join(r["wrote"]).splitlines()]
    assert {"type": "auth", "pid": R.PID} in sent
    assert all("mac" not in m for m in sent)


@needs_node
def test_serial_not_paired_refusal_shows_the_words_and_waits_for_a_tap():
    from pi_app.tests import test_phone_link_refusal as R
    r = R.run_serial([json.dumps({"type": "error", "error": "not_paired"})],
                     "An unknown system error has occurred.",
                     "await run(30000); return {line: line('m-bt-line'), opens: __opens};")
    assert r["line"] == ("This phone is not paired with the robot. Open PAIR A PHONE first."
                         " Tap CONNECT BLUETOOTH to try again.")
    assert r["opens"] == 1


# ===========================================================================
# Review fixes (2026-12-19, Opus review + Grok on f6f4b3a)
# ===========================================================================

# -- 1. unknown arm state closes and blocks the window --------------------------

class _Telem:
    def __init__(self, armed, ts):
        self.is_armed = armed
        self.ts_mono = ts


class _Rec:
    def __init__(self, t):
        self.t = t

    def get_latest_telemetry(self):
        if isinstance(self.t, Exception):
            raise self.t
        return self.t


def test_recorder_armed_state_is_none_when_stale_or_missing():
    from pi_app.web.teleop import make_recorder_armed_state
    clk = Clock()
    f = lambda rec: make_recorder_armed_state(rec, now_fn=clk)()
    assert f(_Rec(_Telem(False, clk.t - 0.2))) is False
    assert f(_Rec(_Telem(True, clk.t - 0.2))) is True
    assert f(_Rec(_Telem(False, clk.t - 1.5))) is None     # stale: NOT disarmed
    assert f(_Rec(None)) is None
    assert f(_Rec(RuntimeError("x"))) is None
    assert f(None) is None
    assert f(_Rec(_Telem(False, 0.0))) is None


def test_stale_telemetry_refuses_the_open(no_listener):
    from pi_app.web.teleop import make_recorder_armed_state
    clk = Clock()
    rec = _Rec(_Telem(False, clk.t - 5.0))       # RC-armed robot, telemetry frozen
    c, s, relay, g = _client(armed=make_recorder_armed_state(rec, now_fn=clk))
    r = c.post("/api/teleop/bt/pairing", json={"action": "open"}).get_json()
    assert r["error"] == "robot_state_unknown" and relay.reqs == []


def test_session_rc_state_alone_never_opens_a_window(no_listener):
    # The session's RC provider says (False, False) for stale telemetry; it is
    # not used: without the pairing armed function the state is unknown.
    from flask import Flask
    from pi_app.web.teleop import TeleopSession, register_teleop
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False,
                      rc_state_provider=lambda: (False, False))
    relay = Relay()
    holder = {}
    import pi_app.io.bt_pairing as mod
    real = mod.PairingGate
    mod.PairingGate = lambda armed_fn: holder.setdefault("g", real(armed_fn, relay))
    try:
        app = Flask(__name__)
        register_teleop(app, s, token="T", token_path=tempfile.mktemp(), phone_bt_link=True)
    finally:
        mod.PairingGate = real
    g = holder["g"]
    g.stop()
    assert g.open()["error"] == "robot_state_unknown"
    assert {"cmd": "open"} not in relay.reqs   # (its tick may send closes: unknown)


@pytest.mark.parametrize("state", [None, True, "garbage"])
def test_an_unknown_or_armed_state_closes_an_open_window(state):
    relay, st, clk = Relay(), {"a": False}, Clock()
    g = bp.PairingGate(lambda: st["a"], relay, now_fn=clk)
    g.open()
    assert relay.open
    st["a"] = state
    g.tick()
    assert not relay.open


def test_numpy_style_bools_count():
    class B:          # stands in for numpy.bool_ (not a bool subclass)
        def __init__(self, v): self.v = v
        def __bool__(self): return self.v
    B.__name__ = "bool_"
    relay = Relay()
    assert bp.PairingGate(lambda: B(False), relay).open()["ok"] is True


# -- 2. old helpers present: fail closed ----------------------------------------------

def test_legacy_agent_detection_with_fakes():
    no = lambda *a: "inactive" if a[0] == "is-active" else "disabled"
    assert bp.legacy_agent_present(exists=lambda p: False, systemctl=no) == (False, "")
    assert bp.legacy_agent_present(exists=lambda p: p == bp.OLD_AGENT_FILE, systemctl=no)[0]
    act = lambda *a: "active" if a[0] == "is-active" else "disabled"
    assert bp.legacy_agent_present(exists=lambda p: False, systemctl=act)[0]
    en = lambda *a: "inactive" if a[0] == "is-active" else "enabled"
    assert bp.legacy_agent_present(exists=lambda p: False, systemctl=en)[0]

    def boom(*a):
        raise OSError("systemctl hung")
    assert bp.legacy_agent_present(exists=lambda p: False, systemctl=boom)[0]


def test_old_agent_present_refuses_every_link_and_the_window(caplog):
    present = {"v": (True, "/usr/local/bin/bt_pin_agent.py exists")}
    bz = FakeBluez([dev(PHONE)])
    clk = Clock()
    w = bp.PairingWindow(bz, now_fn=clk, legacy_fn=lambda: present["v"])
    with caplog.at_level(logging.WARNING, logger="bt_pairing"):
        w.start()
    assert "OLD pairing agent is still installed" in caplog.text
    assert w.check_peer(PHONE, ROBOT) == (False, "bt_old_agent")
    assert w.open()["error"] == "old_agent" and not w.is_open()
    assert w.status()["old_agent"] is True
    present["v"] = (False, "")
    clk.t += bp.LEGACY_RECHECK_S
    w.tick()
    assert w.check_peer(PHONE, ROBOT) == (True, "bonded")


def test_legacy_check_that_raises_refuses():
    def boom():
        raise RuntimeError("x")
    w = bp.PairingWindow(FakeBluez([dev(PHONE)]), legacy_fn=boom)
    w.start()
    assert w.check_peer(PHONE, ROBOT) == (False, "bt_old_agent")


def test_relay_wires_the_legacy_check_by_default():
    w = spp.open_pairing_window("", bluez_cls=lambda spec: FakeBluez([dev(PHONE)]),
                                legacy_fn=lambda: (True, "fake"))
    assert w.check_peer(PHONE, ROBOT) == (False, "bt_old_agent")
    import inspect
    assert "legacy_fn or _pairing.legacy_agent_present" in inspect.getsource(spp.open_pairing_window)


# -- 3. clean slate at install ----------------------------------------------------------

BMS = "50:19:05:01:09:4E"


def test_clean_slate_removes_all_but_the_bms_and_prints_no_full_address():
    bz = FakeBluez([dev(PHONE, name="Pixel"), dev(STRANGER, name="Evil", bonded=False),
                    dev(BMS, name="JHB"), dev("11:22:33:44:55:66", paired=False, bonded=False)])
    out = []
    left = bp.clean_bonds(bz, [BMS.lower()], say=out.append)
    assert left == 1
    assert sorted(bz.removed) == sorted(["/org/bluez/hci0/dev_" + a.replace(":", "_")
                                          for a in (PHONE, STRANGER)])
    text = "\n".join(out)
    for a in (PHONE, STRANGER, BMS):
        assert a not in text
    assert "removed: Pixel ..:EE:01" in text and "kept (battery BMS): JHB ..:09:4E" in text


def test_list_bonds_removes_nothing():
    bz = FakeBluez([dev(PHONE)])
    assert bp.clean_bonds(bz, [], remove=False, say=lambda s: None) == 1
    assert bz.removed == []


def test_installer_clean_slate_keep_bonds_dropin_and_timeouts():
    src = open(_repo("bin", "install_bt_pairing.sh")).read()
    assert "--keep-bonds" in src and "clean-bonds --adapter" in src and "list-bonds" in src
    assert "BmsConfig().bms_mac_address" in src
    assert "systemctl show -p \"$prop\" --value wall-e-spp.service" in src
    # systemd cannot reset dependencies in a drop-in (robot 2026-12-19):
    # hard dependencies stop the install before anything changes.
    assert "for prop in Requires BindsTo Requisite" in src
    assert src.index("exit 1", src.index("for prop in Requires BindsTo Requisite")) \
        < src.index('mv -f "/etc/systemd/system/$u"')
    assert "bluetoothctl" in src
    for line in src.splitlines():
        code = line.split("#", 1)[0]
        if "bluetoothctl" in code and "btctl()" not in code:
            assert "timeout" in code or code.strip().startswith("btctl"), line
        if "python3 \"$HELPER\"" in code:
            assert code.strip().startswith("timeout"), line


# -- 4. FORGET drops the live link ------------------------------------------------------

def test_forget_closes_the_live_link_of_that_phone_at_once():
    w, bz, clk = window(devs=[dev(PHONE), dev(STRANGER)])
    links = spp.OpenLinks()
    w.on_forget = lambda addr: links.kick_peer(addr, "phone forgotten")
    a1, b1 = socket.socketpair()
    a2, b2 = socket.socketpair()
    links.add(1, b1, (PHONE.lower(), 1))
    links.add(2, b2, (STRANGER, 1))
    assert bp.handle_ctl(w, {"cmd": "forget", "addr": PHONE}) == {"ok": True}
    a1.settimeout(1.0)
    assert a1.recv(10) == b""                 # closed at once
    b2.sendall(b"x")
    assert a2.recv(10) == b"x"                # the other link is untouched
    for s_ in (a1, a2, b2):
        s_.close()


# -- 5. a repeated open never extends the window ------------------------------------------

def test_repeated_open_keeps_the_original_deadline():
    w, bz, clk = window()
    w.open()
    n = len(bz.sets)
    clk.t += 100.0
    r = bp.handle_ctl(w, {"cmd": "open"})
    assert r["ok"] and r["already_open"] and r["remaining_s"] == 20.0
    assert len(bz.sets) == n                  # BlueZ not touched
    clk.t += 20.0
    w.tick()
    assert not w.is_open()


# -- 6. a close can never be overtaken by an open in flight -------------------------------

def test_arming_while_the_open_is_in_flight_leaves_the_window_closed():
    st = {"a": False}

    class SlowRelay(Relay):
        def __call__(self, req):
            r = super().__call__(req)
            if req["cmd"] == "open":
                st["a"] = True                # the robot arms meanwhile
            return r
    relay = SlowRelay()
    g = bp.PairingGate(lambda: st["a"], relay)
    r = g.open()
    assert not relay.open and r["window_open"] is False
    assert relay.reqs[-1] == {"cmd": "close", "why": "armed"}


def test_close_waits_for_an_open_in_flight():
    gate_in = threading.Event()
    release = threading.Event()

    class BlockingRelay(Relay):
        def __call__(self, req):
            if req["cmd"] == "open":
                gate_in.set()
                release.wait(2.0)
            return super().__call__(req)
    relay = BlockingRelay()
    g = bp.PairingGate(lambda: False, relay)
    t = threading.Thread(target=g.open)
    t.start()
    assert gate_in.wait(2.0)
    c = threading.Thread(target=g.close, args=("drive page",))
    c.start()
    release.set()
    t.join(2.0); c.join(2.0)
    assert [r["cmd"] for r in relay.reqs] == ["open", "close"]
    assert not relay.open


# -- 7. the accepted socket's security level is read back ---------------------------------

@pytest.mark.parametrize("level", [0, 1, None])
def test_accepted_link_below_encrypted_or_unreadable_is_refused(level):
    w, bz, clk = window()
    phone, robot_side = socket.socketpair()
    try:
        sk = _Sock(robot_side)
        sk.level = level
        assert spp.gate_connection(w, sk, (PHONE, 1)) == (False, "bt_check_failed")
        sk.level = 2
        assert spp.gate_connection(w, sk, (PHONE, 1)) == (True, "bonded")
    finally:
        phone.close(); robot_side.close()


@needs_node
def test_page_words_for_the_old_agent():
    r = _pure("[btRefusal('bt_old_agent'), btPairView({available: true, armed: false, old_agent: true,"
              " phones: []}, 0), btPairReply({ok: false, error: 'old_agent'})]")
    assert "old pairing helper" in r[0]["text"] and r[0]["hold"] is False
    assert r[1]["badge"] == "OLD AGENT" and r[1]["disabled"]
    assert r[2] == "Refused: the old pairing helper is still installed"


# -- refusal close: the line arrives even with unread input (robot run 2026-12-19) --

def test_refusal_line_arrives_although_the_peer_already_sent_lines():
    phone, robot_side = socket.socketpair()
    try:
        phone.sendall(b'{"type":"link","v":1}\n{"type":"arm"}\n' * 50)
        spp.refuse_with_line(robot_side, "busy")
        phone.settimeout(2.0)
        got = b""
        while True:
            chunk = phone.recv(4096)
            if not chunk:
                break
            got += chunk
        assert [json.loads(x) for x in got.splitlines()] == [{"type": "error", "error": "busy"}]
    finally:
        phone.close()


def test_refusal_drain_is_bounded_and_tolerates_a_failing_shutdown():
    import time as _t

    class S:
        def __init__(self):
            self.sent, self.closed, self.reads = b"", False, 0

        def settimeout(self, t):
            pass

        def sendall(self, b):
            self.sent += b

        def shutdown(self, how):
            raise OSError("not supported")

        def recv(self, n):
            self.reads += 1
            _t.sleep(0.01)
            return b"x" * 10          # a peer that never stops sending

        def close(self):
            self.closed = True

    sk = S()
    t0 = _t.monotonic()
    spp.refuse_with_line(sk, "bt_old_agent", drain_s=0.2, background=False)
    assert _t.monotonic() - t0 < 0.5
    assert sk.closed and json.loads(sk.sent) == {"type": "error", "error": "bt_old_agent"}


def test_refusal_does_not_block_the_caller():
    import time as _t
    phone, robot_side = socket.socketpair()
    try:
        t0 = _t.monotonic()
        spp.refuse_with_line(robot_side, "not_paired")   # peer silent: drain runs out
        assert _t.monotonic() - t0 < 0.1
    finally:
        phone.close()


# -- SDP record without PyBluez's discoverable-only check (robot 2026-12-19) ----------
# Not faked honestly before: PyBluez 0.23 advertise_service checks the adapter
# flags (UP RUNNING PSCAN ISCAN) and the fakes had no adapter flags. A fake
# of that check would only restate the C source; what can be faked is the
# sdptool call that replaces it.

class _Run:
    def __init__(self, add_rc=0, add_out="Serial Port service registered", raise_on=None):
        self.calls, self.add_rc, self.add_out, self.raise_on = [], add_rc, add_out, raise_on

    def __call__(self, argv, **kw):
        import subprocess as sp
        self.calls.append(argv)
        assert kw.get("timeout")
        if self.raise_on and argv[1] == self.raise_on:
            raise sp.TimeoutExpired(argv, kw["timeout"])
        if argv[1] == "del":
            return sp.CompletedProcess(argv, 255, "Service Record not found.", "")
        return sp.CompletedProcess(argv, self.add_rc, self.add_out, "")


def test_sdp_record_replaces_its_own_handle_then_adds_serial_port():
    r = _Run()
    assert spp.register_sdp_record(3, run=r) is True
    assert r.calls == [["sdptool", "del", spp.SDP_HANDLE],
                       ["sdptool", "add", "--handle=" + spp.SDP_HANDLE, "--channel=3", "SP"]]


@pytest.mark.parametrize("run", [
    _Run(add_rc=255, add_out="Service Record registration failed."),
    _Run(add_rc=0, add_out=""),
    _Run(raise_on="add"),
])
def test_sdp_record_failure_is_reported_false(run):
    assert spp.register_sdp_record(1, run=run) is False


def test_relay_no_longer_uses_pybluez_advertise_and_backs_off_on_failure():
    import inspect
    src = inspect.getsource(spp.run_server)
    assert "advertise_service(" not in src
    assert "register_sdp_record(port)" in src and "time.sleep(SDP_FAIL_BACKOFF_S)" in src
    assert spp.SDP_FAIL_BACKOFF_S >= 30
