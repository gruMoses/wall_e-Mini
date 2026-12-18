"""Two-link phone stream (Wi-Fi + Bluetooth): pi_app/web/phone_link.py.

Design: docs/phone_bluetooth_link_design.md. The merge must keep the
TeleopSession's deadman (500 ms neutral, 5 s full disarm), its E-STOP latch
and its driver lock unchanged, applied to the merged stream.
"""

from __future__ import annotations

import json
import logging
import os
import socket
import tempfile
import threading

import pytest

from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.web import phone_link as pl
from pi_app.web.phone_link import (
    LINK_BT, LINK_WIFI, BtLinkConnection, PhoneLinkHub, bt_auth_mac,
)
from pi_app.web.teleop import (
    DEADMAN_DISARM_TIMEOUT_S, DEADMAN_TIMEOUT_S, TeleopSession, _DRIVE_HTML,
)

NEUTRAL = (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
PID = "0123456789abcdef"
TOKEN = "test-token-not-real"


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class Motor:
    def __init__(self):
        self.calls = []

    def __call__(self, left, right):
        self.calls.append((left, right))

    @property
    def last(self):
        return self.calls[-1] if self.calls else None


def make(**kw):
    clock = Clock()
    motor = Motor()
    s = TeleopSession(command_sink=motor, require_rc_arm=False, now_fn=clock, **kw)
    hub = PhoneLinkHub(s, now_fn=clock)
    hub.open_link(PID, LINK_WIFI, "ws-1")
    hub.open_link(PID, LINK_BT, "bt-1")
    return s, hub, motor, clock


class Phone:
    """The page: one sequence counter for every message."""

    def __init__(self):
        self.seq = 1

    def msg(self, mtype, **kw):
        m = {"type": mtype, "pid": PID, "seq": self.seq, "t": self.seq * 50.0}
        m.update(kw)
        self.seq += 1
        return m


def arm(hub, phone, link=LINK_WIFI):
    assert hub.handle(PID, link, phone.msg("arm", hold_ms=600)) == "armed"


# -- merge: newest sequence number wins, late copies are dropped -----------

def test_same_frame_on_both_links_runs_once():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    m = ph.msg("drive", left=0.5, right=0.5)
    assert hub.handle(PID, LINK_WIFI, dict(m)) == "accepted"
    assert hub.handle(PID, LINK_BT, dict(m)) == "late"
    st = hub.link_status(PID)
    assert st[LINK_WIFI]["won"] == 2 and st[LINK_BT]["late"] == 1
    assert st["last_winner"] == LINK_WIFI


def test_late_clump_of_forward_frames_never_overrides_a_newer_release():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    fwd = [ph.msg("drive", left=1.0, right=1.0) for _ in range(5)]
    release = ph.msg("drive", left=0.0, right=0.0)
    for m in fwd + [release]:
        clock.t += 0.066
        hub.handle(PID, LINK_WIFI, dict(m))
    s.tick()
    assert motor.last == NEUTRAL
    # The stalled Bluetooth link now delivers its old forward frames in a clump.
    clock.t += 0.05
    for m in fwd:
        assert hub.handle(PID, LINK_BT, dict(m)) == "late"
    s.tick()
    assert motor.last == NEUTRAL
    assert s._intent == (0.0, 0.0)


def test_bluetooth_carries_when_wifi_stalls():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    for i in range(30):   # 2 s, Wi-Fi dead, Bluetooth delivers everything
        clock.t += 0.066
        hub.handle(PID, LINK_BT, ph.msg("drive", left=0.3, right=0.3))
        assert s.tick() == "driving"
    assert s.armed and not s.link_hold
    assert hub.link_status(PID)[LINK_BT]["won"] >= 30


def test_old_frames_from_a_stalled_link_do_not_feed_the_deadman():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    sent = []
    for _ in range(5):
        clock.t += 0.05
        m = ph.msg("hb")
        sent.append(m)
        hub.handle(PID, LINK_WIFI, dict(m))
    # Both links now go quiet at the phone side (it stopped sending), but
    # Bluetooth delivers its stale copies of what Wi-Fi already delivered.
    t_last = clock.t
    for m in sent:
        clock.t += 0.1
        assert hub.handle(PID, LINK_BT, dict(m)) == "late"
    clock.t = t_last + DEADMAN_TIMEOUT_S + 0.01
    assert s.tick() == "deadman_paused"
    clock.t = t_last + DEADMAN_DISARM_TIMEOUT_S + 0.01
    assert s.tick() == "deadman_trip"
    assert not s.armed


def test_clump_after_both_links_stalled_cannot_drive_until_neutral():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    clock.t += 0.05
    hub.handle(PID, LINK_WIFI, ph.msg("drive", left=0.8, right=0.8))
    assert s.tick() == "driving"
    clock.t += 0.6   # both links silent past the 500 ms deadman
    assert s.tick() == "deadman_paused"
    assert motor.last == NEUTRAL
    # A clump of newer-but-old forward frames arrives late on Bluetooth.
    for _ in range(8):
        r = hub.handle(PID, LINK_BT, ph.msg("drive", left=0.8, right=0.8))
        assert r == "ignored_link_hold"
    s.tick()
    assert motor.last == NEUTRAL
    # Resume needs a heartbeat while held, then an explicit neutral stick.
    hub.handle(PID, LINK_BT, ph.msg("hb"))
    assert hub.handle(PID, LINK_BT, ph.msg("drive", left=0.0, right=0.0)) == "accepted"
    assert not s.link_hold


def test_deadman_numbers_unchanged():
    assert DEADMAN_TIMEOUT_S == 0.50
    assert DEADMAN_DISARM_TIMEOUT_S == 5.0


def test_bad_sequence_numbers_are_not_executed():
    s, hub, motor, clock = make()
    for bad in (None, -1, "7", True, 1.5, 2 ** 60):
        m = {"type": "arm", "pid": PID, "seq": bad, "hold_ms": 600}
        assert hub.handle(PID, LINK_WIFI, m) == "bad_seq"
    assert not s.armed


# -- E-STOP ----------------------------------------------------------------

@pytest.mark.parametrize("link", [LINK_WIFI, LINK_BT])
def test_estop_over_either_link_alone_sets_the_one_latch(link):
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    clock.t += 0.05
    hub.handle(PID, LINK_WIFI, ph.msg("drive", left=0.5, right=0.5))
    s.tick()
    assert hub.handle(PID, link, ph.msg("estop")) == "estop"
    # The controller's operator E-STOP getter reads this same flag
    # (oak_viewer._session_estopped -> set_operator_estop_getter).
    assert s.estop_latched and not s.armed
    assert motor.last == NEUTRAL


def test_estop_over_both_links_one_latch_and_journal_lines(caplog):
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    caplog.set_level(logging.WARNING)
    m = ph.msg("estop")
    hub.handle(PID, LINK_BT, dict(m))
    clock.t += 0.2
    hub.handle(PID, LINK_WIFI, dict(m))
    hub.handle(PID, LINK_WIFI, ph.msg("estop"))   # a repeat: no new line
    lines = [r.getMessage() for r in caplog.records if "E-STOP" in r.getMessage()]
    assert len(lines) == 2
    assert "latched (link bt" in lines[0]
    assert "also arrived via wifi, 200 ms after" in lines[1]
    assert s.estop_latched


def test_estop_with_an_old_sequence_number_still_stops():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    old = ph.msg("estop")
    hub.handle(PID, LINK_WIFI, ph.msg("hb"))   # newer message won first
    assert hub.handle(PID, LINK_BT, old) == "estop"
    assert s.estop_latched


def test_a_late_clear_can_never_undo_a_newer_estop(caplog):
    s, hub, motor, clock = make()   # bench session: no RC, two-tap clear
    ph = Phone()
    arm(hub, ph)
    clear = ph.msg("clear_estop")
    estop = ph.msg("estop")
    hub.handle(PID, LINK_WIFI, estop)
    assert hub.handle(PID, LINK_BT, clear) == "late"
    assert s.estop_latched


def test_clear_estop_logs_and_keeps_rc_gate(caplog):
    rc = {"v": (True, False)}
    clock = Clock()
    s = TeleopSession(command_sink=Motor(), rc_state_provider=lambda: rc["v"],
                      require_rc_arm=False, now_fn=clock)
    hub = PhoneLinkHub(s, now_fn=clock)
    hub.open_link(PID, LINK_BT, "bt-1")
    ph = Phone()
    caplog.set_level(logging.WARNING)
    hub.handle(PID, LINK_BT, ph.msg("estop"))
    s.tick()
    assert hub.handle(PID, LINK_BT, ph.msg("clear_estop")) == "cycle_rc_ch3"
    assert s.estop_latched
    rc["v"] = (False, False); s.tick()
    rc["v"] = (True, False); s.tick()
    assert hub.handle(PID, LINK_BT, ph.msg("clear_estop")) == "cleared"
    text = caplog.text
    assert "clear refused" in text and "E-STOP cleared (link bt)" in text


# -- links opening and closing ----------------------------------------------

def test_closing_one_link_keeps_the_session_last_link_disarms():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph)
    hub.close_link(PID, "ws-1")
    assert s.armed
    clock.t += 0.05
    hub.handle(PID, LINK_BT, ph.msg("hb"))
    assert s.tick() == "driving"
    hub.close_link(PID, "bt-1")
    assert not s.armed and s.tripped_reason == "driver_left"


def test_one_phone_is_one_driver_across_links():
    s, hub, motor, clock = make()
    ph = Phone()
    arm(hub, ph, LINK_WIFI)
    assert s.is_driver(pl.phone_client_id(PID))
    other = "fedcba9876543210"
    hub.open_link(other, LINK_WIFI, "ws-2")
    r = hub.handle(other, LINK_WIFI, {"type": "drive", "pid": other, "seq": 1,
                                      "left": 1.0, "right": 1.0})
    assert r == "not_driver"


def test_link_status_and_summary(caplog):
    s, hub, motor, clock = make()
    ph = Phone()
    caplog.set_level(logging.WARNING)
    arm(hub, ph)
    for _ in range(4):
        m = ph.msg("hb")
        clock.t += 0.1
        hub.handle(PID, LINK_WIFI, dict(m))
        hub.handle(PID, LINK_BT, dict(m))
    clock.t += 0.7   # a gap over 500 ms on both
    hub.handle(PID, LINK_BT, ph.msg("hb"))
    st = hub.link_status(PID)
    assert st[LINK_BT]["up"] and st[LINK_BT]["open"]
    assert st[LINK_BT]["gaps_over_500"] == 1
    assert st[LINK_WIFI]["age_ms"] == 700
    clock.t += 10.0
    hub.handle(PID, LINK_BT, ph.msg("hb"))
    assert "phone links (phone %s" % PID in caplog.text
    assert "bt open:" in caplog.text


# -- Bluetooth handshake gate ------------------------------------------------

def bt_conn(token=TOKEN, nonce="ab" * 16, clock=None):
    s, hub, motor, clk = make()
    hub.close_link(PID, "bt-1")
    c = BtLinkConnection(hub, token, "bt-9", peer_addr="AA:BB:CC:DD:EE:FF",
                         now_fn=clock or clk, nonce_fn=lambda: nonce)
    return s, hub, c, clk


def auth_line(nonce="ab" * 16, pid=PID, token=TOKEN):
    return json.dumps({"type": "auth", "pid": pid, "mac": bt_auth_mac(token, nonce, pid)})


def test_bt_good_handshake_opens_the_link():
    s, hub, c, clk = bt_conn()
    hello = json.loads(c.start()[0])
    assert hello["type"] == "hello" and hello["nonce"] == "ab" * 16
    assert c.feed_line('{"type":"link","v":1}') == []
    out = c.feed_line(auth_line())
    assert json.loads(out[0]) == {"type": "auth_ok", "pid": PID}
    assert hub.link_status(PID)[LINK_BT]["open"]
    ph = Phone()
    c.feed_line(json.dumps(ph.msg("arm", hold_ms=600)))
    assert s.armed


def test_bt_nothing_counts_before_the_handshake():
    s, hub, c, clk = bt_conn()
    c.start()
    ph = Phone()
    c.feed_line(json.dumps(ph.msg("arm", hold_ms=600)))
    c.feed_line(json.dumps(ph.msg("estop")))
    assert not s.armed and not s.estop_latched
    assert not hub.link_status(PID)[LINK_BT]["open"]


@pytest.mark.parametrize("bad", [
    lambda: auth_line(token="wrong"),
    lambda: auth_line(nonce="cd" * 16),          # a replay of another session
    lambda: json.dumps({"type": "auth", "pid": PID, "mac": ""}),
    lambda: json.dumps({"type": "auth", "pid": "NOT-A-PID", "mac": "00"}),
])
def test_bt_bad_auth_is_refused_and_closed(bad):
    s, hub, c, clk = bt_conn()
    c.start()
    out = c.feed_line(bad())
    assert json.loads(out[0])["error"] == "unauthorized"
    assert c.closed and not c.authed
    ph = Phone()
    assert c.feed_line(json.dumps(ph.msg("arm", hold_ms=600))) == []
    assert not s.armed


def test_bt_refused_outright_when_the_token_is_off():
    s, hub, c, clk = bt_conn(token="")
    out = c.start()
    assert json.loads(out[0])["error"] == "bt_needs_token"
    assert c.closed


def test_bt_handshake_times_out():
    s, hub, c, clk = bt_conn()
    c.start()
    clk.t += pl.BT_AUTH_TIMEOUT_S - 0.1
    assert not c.expired()
    clk.t += 0.2
    assert c.expired() and c.closed


def test_bt_frames_for_another_phone_are_ignored():
    s, hub, c, clk = bt_conn()
    c.start()
    c.feed_line(auth_line())
    other = {"type": "arm", "pid": "fedcba9876543210", "seq": 1, "hold_ms": 600}
    c.feed_line(json.dumps(other))
    assert not s.armed
    # ...but an E-STOP on an authenticated connection is never refused.
    c.feed_line(json.dumps({"type": "estop", "pid": "fedcba9876543210", "seq": 2}))
    assert s.estop_latched


def test_bt_close_after_auth_releases_the_driver():
    s, hub, c, clk = bt_conn()
    c.start()
    c.feed_line(auth_line())
    hub.close_link(PID, "ws-1")   # Wi-Fi gone already
    c.feed_line(json.dumps(Phone().msg("arm", hold_ms=600)))
    assert s.armed
    c.close()
    assert not s.armed


def test_page_matches_the_server_hmac_and_tags_every_message():
    # The page's formula and the server's must agree.
    assert "'walle-bt-v1|' + m.nonce + '|' + PID" in _DRIVE_HTML
    assert pl.BT_HMAC_LABEL == "walle-bt-v1"
    # Every message gets the phone id and one sequence counter.
    assert "o.pid = PID;" in _DRIVE_HTML and "o.seq = seq++;" in _DRIVE_HTML
    # E-STOP is repeated on every link until a status shows the latch.
    assert "estopRepeat = setInterval(function() { send({type:'estop'}); }, 100);" in _DRIVE_HTML
    assert "if (m.estop_latched) estopAcked();" in _DRIVE_HTML
    # Web Serial over Bluetooth RFCOMM to the SPP service.
    assert "allowedBluetoothServiceClassIds: [SPP]" in _DRIVE_HTML
    assert "00001101-0000-1000-8000-00805f9b34fb" in _DRIVE_HTML
    # Joystick timing unchanged: heartbeat 100 ms, drive 66 ms.
    assert "send({type:'hb'}); }, 100);" in _DRIVE_HTML
    assert "setInterval(driveTick, 66);" in _DRIVE_HTML


# -- the relay listener end to end (Linux only: abstract socket, SO_PEERCRED)

@pytest.mark.skipif(not hasattr(socket, "SO_PEERCRED"), reason="Linux only")
def test_listener_end_to_end_over_a_unix_socket():
    s, hub, motor, clock = make()
    hub.close_link(PID, "bt-1")
    addr = "\0wall_e_phone_link_test_%d" % os.getpid()
    lst = pl.BtLinkListener(hub, TOKEN, lambda pid: {"armed": s.armed}, addr=addr)
    assert lst.start()
    try:
        c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        c.connect(addr)
        c.settimeout(2.0)
        f = c.makefile("rwb", buffering=0)
        f.write(b'{"ev":"open","addr":"AA:BB"}\n{"type":"link","v":1}\n')
        hello = json.loads(f.readline())
        mac = bt_auth_mac(TOKEN, hello["nonce"], PID)
        f.write((json.dumps({"type": "auth", "pid": PID, "mac": mac}) + "\n").encode())
        assert json.loads(f.readline())["type"] == "auth_ok"
        f.write((json.dumps(Phone().msg("arm", hold_ms=600)) + "\n").encode())
        st = json.loads(f.readline())
        assert st["type"] == "status"
        c.close()
    finally:
        lst.stop()


# -- the Wi-Fi WebSocket keeps the old path for an untagged page -------------

def test_ws_untagged_messages_still_use_the_old_dispatch():
    from pi_app.web.teleop import _dispatch_ws
    s = TeleopSession(command_sink=Motor(), require_rc_arm=False)
    _dispatch_ws(s, {"type": "arm", "hold_ms": 600}, "ws-x")
    assert s.armed
    _dispatch_ws(s, {"type": "estop"}, "ws-x")
    assert s.estop_latched


def test_register_teleop_returns_the_hub(tmp_path):
    from flask import Flask
    from pi_app.web.teleop import register_teleop
    s = TeleopSession(command_sink=Motor(), require_rc_arm=False)
    hub = register_teleop(Flask(__name__), s, token="T", token_path=str(tmp_path / "t"))
    assert isinstance(hub, PhoneLinkHub)
