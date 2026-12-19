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
        self.hub = None   # the robot hub whose statuses a live Phone hears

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
    clock.hub = hub
    hub.open_link(PID, LINK_WIFI, "ws-1")
    hub.open_link(PID, LINK_BT, "bt-1")
    return s, hub, motor, clock


class Phone:
    """The page: one sequence counter for every message, ``t`` from its own
    monotonic clock (performance.now(), ms), which runs ``offset_s`` behind
    the robot's and ``rate`` times as fast.

    Round-trip age bound: a ``live`` phone hears a status from the robot's
    hub every STATUS_PERIOD_S (robot time) while it sends, with no downlink
    delay, and tags each frame with the newest status counter (``sc``) and
    how long it has held it on its own clock (``sh``, ms, floored)."""

    STATUS_PERIOD_S = 0.2

    def __init__(self, clock=None, offset_s=-37.0, rate=1.0, pid=PID, live=True):
        self.seq = 1
        self.clock = clock
        self.offset_s = offset_s
        self.rate = rate
        self.pid = pid
        self.live = live
        self.sc = None
        self.sc_at_ms = None
        self._last_rx = None

    def receive_status(self, sc=None):
        """A status arrives now (``sc`` given, or stamped by the hub now)."""
        if sc is None:
            sc = self.clock.hub.stamp_status(self.pid)
        self.sc = sc
        self.sc_at_ms = self.t_ms()
        self._last_rx = self.clock.t if self.clock is not None else None

    def t_ms(self):
        if self.clock is None:
            return self.seq * 50.0
        return (self.clock.t * self.rate + self.offset_s) * 1000.0

    def msg(self, mtype, **kw):
        if (self.live and self.clock is not None and self.clock.hub is not None
                and (self._last_rx is None
                     or self.clock.t - self._last_rx >= self.STATUS_PERIOD_S - 1e-9)):
            self.receive_status()
        m = {"type": mtype, "pid": self.pid, "seq": self.seq, "t": self.t_ms()}
        if self.sc is not None:
            m["sc"] = self.sc
            m["sh"] = max(0, int(self.t_ms() - self.sc_at_ms))
        m.update(kw)
        self.seq += 1
        return m


def arm(hub, phone, link=LINK_WIFI):
    assert hub.handle(PID, link, phone.msg("arm", hold_ms=600)) == "armed"


# -- merge: newest sequence number wins, late copies are dropped -----------

def test_same_frame_on_both_links_runs_once():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    m = ph.msg("drive", left=0.5, right=0.5)
    assert hub.handle(PID, LINK_WIFI, dict(m)) == "accepted"
    assert hub.handle(PID, LINK_BT, dict(m)) == "late"
    st = hub.link_status(PID)
    assert st[LINK_WIFI]["won"] == 2 and st[LINK_BT]["late"] == 1
    assert st["last_winner"] == LINK_WIFI


def test_late_clump_of_forward_frames_never_overrides_a_newer_release():
    s, hub, motor, clock = make()
    ph = Phone(clock)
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
    ph = Phone(clock)
    arm(hub, ph)
    for i in range(30):   # 2 s, Wi-Fi dead, Bluetooth delivers everything
        clock.t += 0.066
        hub.handle(PID, LINK_BT, ph.msg("drive", left=0.3, right=0.3))
        assert s.tick() == "driving"
    assert s.armed and not s.link_hold
    assert hub.link_status(PID)[LINK_BT]["won"] >= 30


def test_old_frames_from_a_stalled_link_do_not_feed_the_deadman():
    s, hub, motor, clock = make()
    ph = Phone(clock)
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
    ph = Phone(clock)
    arm(hub, ph)
    clock.t += 0.05
    hub.handle(PID, LINK_WIFI, ph.msg("drive", left=0.8, right=0.8))
    assert s.tick() == "driving"
    clock.t += 0.6   # both links silent past the 500 ms deadman
    assert s.tick() == "deadman_paused"
    assert motor.last == NEUTRAL
    # A clump of fresh forward frames: the link hold refuses them.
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
    # Absent: refused. A wrong type or range is malformed at the edge
    # (second review): dropped and counted, never executed.
    m = {"type": "arm", "pid": PID, "hold_ms": 600}
    assert hub.handle(PID, LINK_WIFI, m) == "bad_seq"
    for bad in (-1, "7", True, 1.5, 2 ** 60):
        m = {"type": "arm", "pid": PID, "seq": bad, "hold_ms": 600}
        assert hub.handle(PID, LINK_WIFI, m) == "malformed"
    assert not s.armed


# -- E-STOP ----------------------------------------------------------------

@pytest.mark.parametrize("link", [LINK_WIFI, LINK_BT])
def test_estop_over_either_link_alone_sets_the_one_latch(link):
    s, hub, motor, clock = make()
    ph = Phone(clock)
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
    ph = Phone(clock)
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
    ph = Phone(clock)
    arm(hub, ph)
    old = ph.msg("estop")
    hub.handle(PID, LINK_WIFI, ph.msg("hb"))   # newer message won first
    assert hub.handle(PID, LINK_BT, old) == "estop"
    assert s.estop_latched


def test_a_late_clear_can_never_undo_a_newer_estop(caplog):
    s, hub, motor, clock = make()   # bench session: no RC, two-tap clear
    ph = Phone(clock)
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
    clock.hub = hub
    hub.open_link(PID, LINK_BT, "bt-1")
    ph = Phone(clock)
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
    ph = Phone(clock)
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
    ph = Phone(clock)
    arm(hub, ph, LINK_WIFI)
    assert s.is_driver(pl.phone_client_id(PID))
    other = "fedcba9876543210"
    hub.open_link(other, LINK_WIFI, "ws-2")
    r = hub.handle(other, LINK_WIFI, Phone(clock, pid=other).msg(
        "drive", left=1.0, right=1.0))
    assert r == "not_driver"


def test_link_status_and_summary(caplog):
    s, hub, motor, clock = make()
    ph = Phone(clock)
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


# -- Bluetooth serial handshake gate -----------------------------------------
# Since 2026-12-19 (Kevin: pairing is the lock) the serial link's gate is the
# root relay's word that the peer is a bonded phone (``bonded``), not the
# drive key. These tests used to pin the HMAC answer with the key; they now
# pin the bond gate, with the key on and off.

def bt_conn(token=TOKEN, nonce="ab" * 16, clock=None, bonded=True):
    s, hub, motor, clk = make()
    hub.close_link(PID, "bt-1")
    c = BtLinkConnection(hub, token, "bt-9", peer_addr="AA:BB:CC:DD:EE:FF",
                         now_fn=clock or clk, nonce_fn=lambda: nonce, bonded=bonded)
    return s, hub, c, clk


def auth_line(pid=PID):
    return json.dumps({"type": "auth", "pid": pid})


def test_bt_good_handshake_opens_the_link():
    s, hub, c, clk = bt_conn()
    hello = json.loads(c.start()[0])
    assert hello["type"] == "hello" and hello["v"] == 2 and hello["paired"] is True
    assert c.feed_line('{"type":"link","v":1}') == []
    out = c.feed_line(auth_line())
    assert json.loads(out[0]) == {"type": "auth_ok", "pid": PID}
    assert hub.link_status(PID)[LINK_BT]["open"]
    ph = Phone(clk)
    c.feed_line(json.dumps(ph.msg("arm", hold_ms=600)))
    assert s.armed


def test_bt_nothing_counts_before_the_handshake():
    s, hub, c, clk = bt_conn()
    c.start()
    ph = Phone(clk)
    c.feed_line(json.dumps(ph.msg("arm", hold_ms=600)))
    c.feed_line(json.dumps(ph.msg("estop")))
    assert not s.armed and not s.estop_latched
    assert not hub.link_status(PID)[LINK_BT]["open"]


@pytest.mark.parametrize("bad", [
    lambda: json.dumps({"type": "auth"}),
    lambda: json.dumps({"type": "auth", "pid": "NOT-A-PID"}),
    lambda: json.dumps({"type": "auth", "pid": 12345}),
])
def test_bt_bad_auth_is_refused_and_closed(bad):
    s, hub, c, clk = bt_conn()
    c.start()
    out = c.feed_line(bad())
    assert json.loads(out[0])["error"] == "unauthorized"
    assert c.closed and not c.authed
    ph = Phone(clk)
    assert c.feed_line(json.dumps(ph.msg("arm", hold_ms=600))) == []
    assert not s.armed


@pytest.mark.parametrize("token", ["", TOKEN])
def test_bt_not_bonded_is_refused_whatever_the_key(token):
    s, hub, c, clk = bt_conn(token=token, bonded=False)
    out = c.start()
    assert json.loads(out[0]) == {"type": "error", "error": "not_paired"}
    assert c.closed
    ph = Phone(clk)
    assert c.feed_line(auth_line()) == []
    c.feed_line(json.dumps(ph.msg("arm", hold_ms=600)))
    c.feed_line(json.dumps(ph.msg("estop")))
    assert not s.armed and not s.estop_latched and not c.authed


@pytest.mark.parametrize("token", ["", TOKEN])
def test_bt_bonded_is_accepted_with_the_wifi_key_off_and_on(token):
    s, hub, c, clk = bt_conn(token=token)
    assert json.loads(c.start()[0])["type"] == "hello"
    assert json.loads(c.feed_line(auth_line())[0]) == {"type": "auth_ok", "pid": PID}
    hub.close_link(PID, "ws-1")
    c.feed_line(json.dumps(Phone(clk).msg("arm", hold_ms=600)))
    assert s.armed


def test_bt_an_old_pages_mac_is_ignored_the_bond_decides():
    s, hub, c, clk = bt_conn()
    c.start()
    out = c.feed_line(json.dumps({"type": "auth", "pid": PID, "mac": "0" * 64}))
    assert json.loads(out[0])["type"] == "auth_ok"
    s2, hub2, c2, _ = bt_conn(bonded=False)
    c2.start()
    good = bt_auth_mac(TOKEN, "ab" * 16, PID)   # the old right answer opens nothing
    assert c2.feed_line(json.dumps({"type": "auth", "pid": PID, "mac": good})) == []
    assert not c2.authed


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
    c.feed_line(json.dumps(Phone(clk).msg("arm", hold_ms=600)))
    assert s.armed
    c.close()
    assert not s.armed


def test_page_answers_the_serial_hello_without_a_key_and_tags_every_message():
    # Serial since 2026-12-19: the page answers with its phone id only.
    assert "writeLine({type: 'auth', pid: PID});" in _DRIVE_HTML
    assert "'walle-bt-v1|'" not in _DRIVE_HTML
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
    lst = pl.BtLinkListener(hub, TOKEN, lambda pid, link=None: {"armed": s.armed}, addr=addr,
                            bond_uids=(0, os.getuid()))
    assert lst.start()
    try:
        c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        c.connect(addr)
        c.settimeout(2.0)
        f = c.makefile("rwb", buffering=0)
        f.write(b'{"ev":"open","addr":"AA:BB","bonded":true}\n{"type":"link","v":1}\n')
        hello = json.loads(f.readline())
        assert hello["type"] == "hello"
        f.write((json.dumps({"type": "auth", "pid": PID}) + "\n").encode())
        assert json.loads(f.readline())["type"] == "auth_ok"
        f.write((json.dumps(Phone(clock).msg("arm", hold_ms=600)) + "\n").encode())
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


# ===========================================================================
# 2026-12-17 review fixes
# ===========================================================================

# -- 1. age filter: a backlog of seconds-old frames never drives -------------

def _drive_fresh(hub, s, clock, ph, secs, left=0.6, link=LINK_WIFI):
    for _ in range(int(secs / 0.066)):
        clock.t += 0.066
        hub.handle(PID, link, ph.msg("drive", left=left, right=left))
        s.tick()


def test_review_backlog_hb_neutral_forward_all_seconds_old_never_drives():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    _drive_fresh(hub, s, clock, ph, 1.0)
    assert s.tick() == "driving"
    # Both links stall. The phone keeps sending for 2.5 s: heartbeats, the
    # operator releases the stick, then pushes forward again.
    backlog = []
    for i in range(38):
        clock.t += 0.066
        backlog.append(ph.msg("hb"))
        if i < 10:
            backlog.append(ph.msg("drive", left=0.6, right=0.6))
        elif i < 15:
            backlog.append(ph.msg("drive", left=0.0, right=0.0))
        else:
            backlog.append(ph.msg("drive", left=0.9, right=0.9))
        s.tick()
    assert s.link_hold and motor.last == NEUTRAL
    # Then the phone goes quiet (in the metal box), and 1 s later the
    # backlog arrives in order, in one clump, on both links.
    clock.t += 1.0
    for m in backlog:
        hub.handle(PID, LINK_BT, dict(m))
        hub.handle(PID, LINK_WIFI, dict(m))
        assert s.tick() in ("deadman_paused",)
    assert motor.last == NEUTRAL and s.link_hold
    # None of it fed the deadman: full disarm 5 s after the last fresh frame.
    clock.t += DEADMAN_DISARM_TIMEOUT_S - 2.0
    assert s.tick() == "deadman_trip"
    assert hub.link_status(PID)[LINK_BT]["too_old"] > 0


def test_review_backlog_with_a_fresh_forward_tail_still_cannot_drive():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    _drive_fresh(hub, s, clock, ph, 0.5)
    backlog = []
    for i in range(38):   # 2.5 s stall, the phone still sending
        clock.t += 0.066
        backlog.append(ph.msg("hb"))
        backlog.append(ph.msg("drive", left=0.0 if 10 <= i < 15 else 0.9,
                              right=0.0 if 10 <= i < 15 else 0.9))
        s.tick()
    clock.t += 0.05   # the clump lands just after the last frame was sent
    results = [hub.handle(PID, LINK_BT, dict(m)) for m in backlog]
    s.tick()
    # The old neutral did not release the hold; the fresh tail is forward,
    # which the hold refuses. The operator must release the stick.
    assert "too_old" in results
    assert motor.last == NEUTRAL and s.link_hold


def test_review_steadily_late_frames_are_not_executed():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    _drive_fresh(hub, s, clock, ph, 1.0, left=0.0)
    # From now every frame arrives 300 ms after it was sent.
    pending = []
    for _ in range(20):
        clock.t += 0.066
        pending.append((clock.t + 0.30, ph.msg("drive", left=0.7, right=0.7)))
        while pending and pending[0][0] <= clock.t:
            hub.handle(PID, LINK_WIFI, pending.pop(0)[1])
        s.tick()
    assert motor.last == NEUTRAL
    assert s.link_hold   # nothing fresh for 500 ms
    assert hub.link_status(PID)[LINK_WIFI]["too_old"] > 0


def test_review_old_neutral_stops_but_does_not_feed_the_deadman():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    _drive_fresh(hub, s, clock, ph, 0.3)
    old_neutral = ph.msg("drive", left=0.0, right=0.0)
    clock.t += 0.4
    assert hub.handle(PID, LINK_BT, old_neutral) == "accepted_stale_neutral"
    assert s._intent == (0.0, 0.0)
    clock.t += 0.15   # 0.55 s after the last fresh frame
    assert s.tick() == "deadman_paused"


def test_review_first_frame_after_a_status_is_accepted():
    s, hub, motor, clock = make()
    ph = Phone(clock, offset_s=-1234.5)
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "armed"
    # A reloaded page: new phone id; it heard one status first.
    other = "00112233445566ff"
    hub.open_link(other, LINK_WIFI, "ws-new")
    ph2 = Phone(clock, offset_s=+99.0, pid=other)
    s.disarm()
    assert hub.handle(other, LINK_WIFI, ph2.msg("arm", hold_ms=600)) == "armed"


@pytest.mark.parametrize("rate", [1.0002, 0.9998])
def test_review_clock_rate_difference_does_not_drop_fresh_frames(rate):
    s, hub, motor, clock = make()
    ph = Phone(clock, rate=rate)
    arm(hub, ph)
    for _ in range(1800):   # 180 s at 10 Hz, 200 ppm clock difference
        clock.t += 0.1
        hub.handle(PID, LINK_WIFI, ph.msg("hb"))
    st = hub.link_status(PID)[LINK_WIFI]
    assert st["too_old"] == 0
    assert st["max_age_ms"] <= 15
    assert s.armed


def test_review_age_counters_in_status_and_journal(caplog):
    s, hub, motor, clock = make()
    ph = Phone(clock)
    caplog.set_level(logging.WARNING)
    arm(hub, ph)
    old = ph.msg("hb")
    clock.t += 0.6
    assert hub.handle(PID, LINK_BT, old) == "too_old"
    st = hub.link_status(PID)[LINK_BT]
    assert st["too_old"] == 1
    clock.t += 10.0
    hub.handle(PID, LINK_WIFI, ph.msg("hb"))
    assert "1 too old" in caplog.text


def test_review_frame_without_a_status_counter_is_old():
    s, hub, motor, clock = make()
    m = {"type": "arm", "pid": PID, "seq": 1, "t": 5.0, "hold_ms": 600}
    assert hub.handle(PID, LINK_WIFI, m) == "too_old"
    assert not s.armed


def test_review_stale_limit_is_under_the_deadman():
    assert pl.STALE_FRAME_S <= DEADMAN_TIMEOUT_S
    assert pl.STALE_FRAME_S == 0.25


# -- 2. one-shot messages: disarm always runs; page repeats disarm, speed ----

def test_review_disarm_with_an_older_sequence_number_still_disarms():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    disarm = ph.msg("disarm")          # sent on Bluetooth only
    hub.handle(PID, LINK_WIFI, ph.msg("hb"))   # newer heartbeat wins first
    assert hub.handle(PID, LINK_BT, disarm) == "disarm"
    assert not s.armed


def test_review_old_disarm_still_disarms():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    d = ph.msg("disarm")
    clock.t += 3.0
    hub.handle(PID, LINK_WIFI, ph.msg("hb"))
    assert hub.handle(PID, LINK_BT, d) == "disarm"
    assert not s.armed


def test_review_page_repeats_disarm_and_speed_until_status():
    assert "disarmRepeat = setInterval(function() { send({type:'disarm'}); }, 100);" in _DRIVE_HTML
    assert "if (!m.armed && !m.link_hold) disarmAcked();" in _DRIVE_HTML
    assert "if (speedWant != null && m.speed_level === speedWant) speedAcked();" in _DRIVE_HTML
    assert "if (lastSt.armed) startDisarm();" in _DRIVE_HTML
    # t is the page's monotonic clock, never the wall clock.
    assert "if (o.t == null) o.t = performance.now();" in _DRIVE_HTML
    assert "Date.now()" not in _DRIVE_HTML


# -- 7. sequence bound, mac shape ---------------------------------------------

def test_review_estop_with_a_huge_sequence_number_does_not_brick_the_phone():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    bad = ph.msg("estop")
    bad["seq"] = 2 ** 53
    assert hub.handle(PID, LINK_BT, bad) == "estop"
    assert s.estop_latched
    s.clear_estop()
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "armed"


def test_review_sequence_jump_bound():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    ph.seq += pl.SEQ_SLACK + 10
    assert hub.handle(PID, LINK_WIFI, ph.msg("hb")) == "bad_seq"
    clock.t += 60.0          # a long silence allows a long jump
    assert hub.handle(PID, LINK_WIFI, ph.msg("hb")) == "hb"


def test_review_non_ascii_mac_is_refused_cleanly():
    # The MAC is checked on BLE only since 2026-12-19 (serial: the bond).
    s, hub, motor, clk = make()
    c = BtLinkConnection(hub, TOKEN, "ble-9", link=pl.LINK_BLE, now_fn=clk,
                         nonce_fn=lambda: "ab" * 16, relay_mono=clk.t)
    c.start()
    c.feed_line(json.dumps({"type": "link", "pn": "cd" * 16}))
    out = c.feed_line(json.dumps({"type": "auth", "pid": PID, "mac": "é" * 64}))
    assert json.loads(out[0])["error"] == "unauthorized"
    assert c.closed


# -- 5. status pump -------------------------------------------------------------

def test_review_status_pump_survives_one_failed_send_and_closes_after_the_bound():
    sent, closed = [], []
    ok = {"v": True}

    def send(lines):
        if ok["v"]:
            sent.extend(lines)
        return ok["v"]

    p = pl.StatusPump(lambda: True, lambda: {"armed": True}, send,
                      lambda: closed.append(1))
    p.step(0.0)
    ok["v"] = False
    p.step(0.2)          # one failure: dropped, pump goes on
    ok["v"] = True
    p.step(0.4)
    assert len(sent) == 2 and not closed
    ok["v"] = False
    t = 1.0
    while t < 1.0 + pl.BT_STATUS_FAIL_CLOSE_S + 0.3:
        p.step(t)
        t += 0.2
    assert closed == [1] and p.closed


# -- WebSocket binding and close, over a real WebSocket ----------------------

def _ws_server(token="wstok"):
    pytest.importorskip("flask_sock")
    simple_websocket = pytest.importorskip("simple_websocket")
    from flask import Flask
    from werkzeug.serving import make_server
    from pi_app.web.teleop import register_teleop
    app = Flask(__name__)
    s = TeleopSession(command_sink=Motor(), require_rc_arm=False)
    with tempfile.TemporaryDirectory() as d:
        hub = register_teleop(app, s, token=token, token_path=os.path.join(d, "t"))
    srv = make_server("127.0.0.1", 0, app, threaded=True)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = "ws://127.0.0.1:%d/ws/drive?token=%s" % (srv.server_port, token)
    return s, hub, srv, url, simple_websocket


def _wait(cond, timeout=3.0):
    import time as _t
    end = _t.monotonic() + timeout
    while _t.monotonic() < end:
        if cond():
            return True
        _t.sleep(0.02)
    return False


def _ws_phone(ws):
    """A page on a real WebSocket: its first tagged frame binds the phone id,
    then it takes the status counter from the first status that has one."""
    import time as _t
    ph = Phone(live=False)
    ph.t_ms = lambda: _t.monotonic() * 1000.0
    ws.send(json.dumps(ph.msg("hb")))      # too old (no counter yet): binds the pid
    end = _t.monotonic() + 3.0
    while _t.monotonic() < end:
        st = json.loads(ws.receive(timeout=2))
        if st.get("type") == "status" and st.get("sc") is not None:
            ph.sc = st["sc"]
            ph.sc_at_ms = ph.t_ms()
            return ph
    raise AssertionError("no status with a counter")


def test_review_real_websocket_binds_a_phone_and_close_respects_other_links():
    s, hub, srv, url, sw = _ws_server()
    try:
        import time as _t
        ws = sw.Client.connect(url)
        ph = _ws_phone(ws)
        ws.send(json.dumps(ph.msg("arm", hold_ms=600)))
        assert _wait(lambda: s.armed)
        st = json.loads(ws.receive(timeout=2))
        while st.get("type") != "status" or "links" not in st:
            st = json.loads(ws.receive(timeout=2))
        assert st["links"]["wifi"]["open"] and st["is_driver"]
        # A Bluetooth link of the same phone is open: closing the WebSocket
        # must not disarm.
        hub.open_link(PID, LINK_BT, "bt-x")
        ws.close()
        assert _wait(lambda: not hub.link_status(PID)[LINK_WIFI]["open"])
        assert s.armed
        hub.close_link(PID, "bt-x")
        assert not s.armed and s.tripped_reason == "driver_left"
    finally:
        srv.shutdown()


def test_review_real_websocket_close_of_the_only_link_disarms():
    s, hub, srv, url, sw = _ws_server()
    try:
        import time as _t
        ws = sw.Client.connect(url)
        ph = _ws_phone(ws)
        ws.send(json.dumps(ph.msg("arm", hold_ms=600)))
        assert _wait(lambda: s.armed)
        ws.close()
        assert _wait(lambda: not s.armed)
        assert s.tripped_reason == "driver_left"
    finally:
        srv.shutdown()


@pytest.mark.skipif(not hasattr(socket, "SO_PEERCRED"), reason="Linux only")
def test_review_listener_caps_connections_and_closes_an_idle_link(monkeypatch):
    import time as _t
    monkeypatch.setattr(pl, "BT_IDLE_CLOSE_S", 0.6)
    s = TeleopSession(command_sink=Motor(), require_rc_arm=False)
    hub = PhoneLinkHub(s)
    addr = "\0wall_e_phone_link_cap_%d" % os.getpid()
    lst = pl.BtLinkListener(hub, TOKEN, lambda pid, link=None: {"armed": s.armed}, addr=addr,
                            bond_uids=(0, os.getuid()))
    assert lst.start()
    socks = []
    try:
        for _ in range(pl.BT_LISTENER_MAX_CONNS):
            c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            c.connect(addr)
            c.settimeout(2.0)
            c.sendall(b'{"ev":"open","addr":"AA","bonded":true}\n')
            assert b"hello" in c.recv(4096)
            socks.append(c)
        extra = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        extra.connect(addr)
        extra.settimeout(2.0)
        assert extra.recv(4096) == b""          # refused
        extra.close()
        for c in socks:
            c.close()
        # Idle close after the handshake.
        _t.sleep(0.3)
        c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        c.connect(addr)
        c.settimeout(3.0)
        f = c.makefile("rwb", buffering=0)
        f.write(b'{"ev":"open","addr":"AA","bonded":true}\n')
        hello = json.loads(f.readline())
        assert hello["type"] == "hello"
        f.write((json.dumps({"type": "auth", "pid": PID}) + "\n").encode())
        assert json.loads(f.readline())["type"] == "auth_ok"
        t0 = _t.monotonic()
        while f.readline():          # statuses, then EOF on the idle close
            assert _t.monotonic() - t0 < 3.0
        assert _t.monotonic() - t0 >= 0.5
        c.close()
    finally:
        lst.stop()


# ===========================================================================
# 2026-12-17 second review: round-trip age bound, edge validation
# ===========================================================================

def _drive_live(hub, s, clock, ph, secs, left=0.5, link=LINK_WIFI):
    """A live link: the phone hears a status every 0.2 s, frames land at once."""
    out = []
    for _ in range(int(round(secs / 0.066))):
        clock.t += 0.066
        if ph._last_rx is None or clock.t - ph._last_rx >= Phone.STATUS_PERIOD_S:
            ph.receive_status()
        out.append(hub.handle(PID, link, ph.msg("drive", left=left, right=left)))
        s.tick()
    return out


@pytest.mark.parametrize("phone_clock_runs", [False, True])
def test_rt_suspended_phone_can_arm_and_drive_within_one_status_period(phone_clock_runs):
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    ph.receive_status()
    arm(hub, ph)
    assert "accepted" in _drive_live(hub, s, clock, ph, 1.0)
    # Android suspends the page for 2 minutes. performance.now() may stop
    # (phone_clock_runs False) or run on; no status reaches the page.
    clock.t += 120.0
    if not phone_clock_runs:
        ph.offset_s -= 120.0
    s.tick()
    assert not s.armed                       # the deadman disarmed it
    # Woken, before any new status: frames carry the old counter.
    assert hub.handle(PID, LINK_WIFI, ph.msg("hb")) == "too_old"
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "too_old"
    assert not s.armed
    # One status period later a status arrives (no reload, same phone id).
    clock.t += Phone.STATUS_PERIOD_S
    ph.receive_status()
    clock.t += 0.02
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "armed"
    clock.t += 0.05
    hub.handle(PID, LINK_WIFI, ph.msg("drive", left=0.0, right=0.0))
    res = _drive_live(hub, s, clock, ph, 0.5)
    assert res[-1] == "accepted" and s.tick() == "driving"


@pytest.mark.parametrize("downlink_delay_s", [2.0, 0.0])
def test_rt_standing_two_second_queue_never_becomes_acceptable(downlink_delay_s):
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    ph.receive_status()
    arm(hub, ph)
    hub.handle(PID, LINK_WIFI, ph.msg("drive", left=0.0, right=0.0))
    # From now on every frame lands 2 s after the phone sent it (a standing
    # queue), for 60 s; statuses reach the phone after downlink_delay_s.
    up, down = [], []
    results = []
    next_status = clock.t
    end = clock.t + 60.0
    while clock.t < end:
        clock.t += 0.033
        if clock.t >= next_status:
            down.append((clock.t + downlink_delay_s, hub.stamp_status(PID)))
            next_status += 0.2
        while down and down[0][0] <= clock.t:
            ph.receive_status(down.pop(0)[1])
        up.append((clock.t + 2.0, ph.msg("hb")))
        up.append((clock.t + 2.0, ph.msg("drive", left=0.8, right=0.8)))
        while up and up[0][0] <= clock.t:
            results.append(hub.handle(PID, LINK_WIFI, up.pop(0)[1]))
        s.tick()
        assert motor.last == NEUTRAL or motor.last is None
    assert results and set(results) == {"too_old"}
    assert not s.armed                       # nothing fed the deadman
    assert hub.link_status(PID)[LINK_WIFI]["max_age_ms"] == 0


def test_rt_counter_the_robot_never_sent_is_old():
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    sc = hub.stamp_status(PID)
    ph.receive_status((sc + 7) % pl.STATUS_COUNTER_MOD)   # never sent
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "too_old"
    ph.receive_status(sc)
    assert hub.handle(PID, LINK_WIFI, ph.msg("arm", hold_ms=600)) == "armed"


def test_rt_replayed_old_frame_with_a_once_valid_counter_is_old():
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    ph.receive_status()
    arm(hub, ph)
    clock.t += 0.05
    fwd = ph.msg("drive", left=0.9, right=0.9)
    assert hub.handle(PID, LINK_WIFI, dict(fwd)) == "accepted"
    # The same frame replayed later: late by sequence number.
    clock.t += 3.0
    assert hub.handle(PID, LINK_BT, dict(fwd)) == "late"
    # Replayed with a newer sequence number: the counter is still in the
    # ring but 3 s old, so the bound is over 0.25 s.
    r = dict(fwd); r["seq"] = ph.seq + 5
    assert hub.handle(PID, LINK_BT, r) == "too_old"
    # After the ring moved on the counter is unknown, whatever the hold says.
    for _ in range(pl.STATUS_RING + 1):
        hub.stamp_status(PID)
    r2 = dict(fwd); r2["seq"] = ph.seq + 6; r2["sh"] = 2900
    assert hub.handle(PID, LINK_BT, r2) == "too_old"
    assert hub.link_status(PID)[LINK_BT]["too_old"] == 2


@pytest.mark.parametrize("sh", [-1, pl.STATUS_HOLD_MAX_MS + 1, 10 ** 6])
def test_rt_implausible_hold_is_old(sh):
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    ph.receive_status()
    m = ph.msg("arm", hold_ms=600)
    m["sh"] = sh
    assert hub.handle(PID, LINK_WIFI, m) == "too_old"
    assert not s.armed


def test_rt_hold_longer_than_the_time_since_the_status_is_old():
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    ph.receive_status()
    clock.t += 0.1
    m = ph.msg("arm", hold_ms=600)
    m["sh"] = 400            # claims 400 ms since a status sent 100 ms ago
    assert hub.handle(PID, LINK_WIFI, m) == "too_old"


def test_rt_bound_is_age_plus_downlink():
    s, hub, motor, clock = make()
    ph = Phone(clock, live=False)
    sc = hub.stamp_status(PID)
    clock.t += 0.08                     # downlink 80 ms
    ph.receive_status(sc)
    clock.t += 0.15                     # the page holds it 150 ms, then sends
    m = ph.msg("arm", hold_ms=600)
    clock.t += 0.03                     # uplink 30 ms
    assert hub.handle(PID, LINK_WIFI, m) == "armed"
    assert hub.link_status(PID)[LINK_WIFI]["max_age_ms"] in (110, 111)


def test_rt_status_counter_wraps_and_ring_is_bounded():
    s, hub, motor, clock = make()
    hub._phones[PID].next_sc = pl.STATUS_COUNTER_MOD - 2
    seen = [hub.stamp_status(PID) for _ in range(4)]
    assert seen == [pl.STATUS_COUNTER_MOD - 2, pl.STATUS_COUNTER_MOD - 1, 0, 1]
    for _ in range(500):
        hub.stamp_status(PID)
    assert len(hub._phones[PID].status_sent) == pl.STATUS_RING


def test_rt_status_rate_keeps_the_hold_well_under_its_limit():
    # 5 statuses a second per link: the hold stays near 200 ms, far under
    # the 1 s limit, so the status period only delays a woken phone.
    assert pl.BT_STATUS_HZ == 5.0
    assert 1000.0 / pl.BT_STATUS_HZ * 3 < pl.STATUS_HOLD_MAX_MS


def test_rt_page_waits_for_a_status_before_arm_and_tags_frames():
    # Fourth review: arm also counts the BLE relay's counter; BLE statuses
    # no longer feed the hub's counter (their own space).
    assert ("if (!armReady(performance.now(), Math.max(scAt, bleScAt))) "
            "{ renderArm(); return; }") in _DRIVE_HTML
    assert "armEl.textContent = 'WAITING FOR ROBOT STATUS';" in _DRIVE_HTML
    assert "o.sh = Math.max(0, Math.floor(performance.now() - scAt));" in _DRIVE_HTML
    assert ("if (link !== 'ble' && scTake(m.sc, scCur, scAt, statusAt[link]))"
            in _DRIVE_HTML)


# -- 3. every field checked once at the edge --------------------------------

def test_edge_old_neutral_with_a_string_time_is_malformed_not_an_exception():
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    m = ph.msg("drive", left=0.0, right=0.0)
    m["t"] = "12"
    clock.t += 0.6
    assert hub.handle(PID, LINK_WIFI, m) == "malformed"
    assert hub.link_status(PID)[LINK_WIFI]["malformed"] == 1


@pytest.mark.parametrize("field,value", [
    ("left", "0.5"), ("left", float("nan")), ("right", True), ("right", [1]),
    ("t", "x"), ("t", float("inf")), ("sc", -1), ("sc", 1 << 16), ("sc", "3"),
    ("sh", "10"), ("sh", True), ("seq", "5"), ("hold_ms", "600"),
    ("rc_in_hand", "yes"), ("level", 7), ("level", "x" * 100),
])
def test_edge_every_field_is_typed(field, value):
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    for mtype, extra in (("drive", {"left": 0.3, "right": 0.3}),
                         ("arm", {"hold_ms": 600, "rc_in_hand": False}),
                         ("speed", {"level": "fast"}), ("hb", {})):
        m = ph.msg(mtype, **extra)
        if field not in m and field not in ("t", "sc", "sh", "seq"):
            continue
        m[field] = value
        assert hub.handle(PID, LINK_WIFI, m) == "malformed", (mtype, field)


def test_edge_unknown_type_and_non_dict_are_malformed():
    s, hub, motor, clock = make()
    assert hub.handle(PID, LINK_WIFI, {"type": "fly", "seq": 1}) == "malformed"
    assert hub.handle(PID, LINK_WIFI, ["hb"]) == "malformed"
    assert hub.handle(PID, LINK_WIFI, None) == "malformed"


@pytest.mark.parametrize("mtype", ["estop", "disarm"])
def test_edge_a_stop_with_garbage_fields_still_stops(mtype):
    s, hub, motor, clock = make()
    ph = Phone(clock)
    arm(hub, ph)
    m = {"type": mtype, "pid": PID, "seq": "x", "t": "y", "sc": "z", "sh": [1]}
    assert hub.handle(PID, LINK_BT, m) == mtype
    assert not s.armed
    if mtype == "estop":
        assert s.estop_latched


def test_edge_normalize_frame_values():
    f = pl.normalize_frame({"type": "drive", "seq": 3.0, "left": 2.0, "right": -7,
                            "sc": 9, "sh": 12.5, "t": 1})
    assert f == {"type": "drive", "seq": 3, "t": 1.0, "sc": 9, "sh": 12.5,
                 "left": 1.0, "right": -1.0}
    assert pl.normalize_frame({"type": "arm", "seq": 1, "hold_ms": -5}) is None
