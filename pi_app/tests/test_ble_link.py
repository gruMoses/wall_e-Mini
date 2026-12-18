"""BLE phone link (2026-12-17): frames, the GATT bridge, the third link.

Design: docs/phone_bluetooth_link_design.md section 6. Nothing here needs a
Bluetooth adapter: the bridge (pi_app/cli/ble_server.py) is driven with
bytes, and its upstream is a socketpair served by the real wall-e listener
code (phone_link.BtLinkListener._serve) feeding a real PhoneLinkHub.
"""

from __future__ import annotations

import json
import shutil
import socket
import subprocess
import threading
import time

import pytest

from pi_app.cli import ble_server as B
from pi_app.cli import spp_server as spp
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.io import ble_link_proto as P
from pi_app.web import phone_link as pl
from pi_app.web.teleop import (
    DEADMAN_TIMEOUT_S, TeleopSession, _DRIVE_HTML,
)

NEUTRAL = (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
PID = "0123456789abcdef"
TOKEN = "test-token-not-real"
NODE = shutil.which("node")


# -- 1. frame encoding --------------------------------------------------------

FRAMES = [
    {"type": "hb", "seq": 1, "t": 1234.7, "sc": 77, "sh": 13},
    {"type": "drive", "seq": 2, "t": 1300.0, "sc": 65535, "sh": 1019,
     "left": 0.25, "right": -1.0},
    {"type": "drive", "seq": 3, "t": 0.0, "sc": 0, "sh": 0, "left": 0.0, "right": 0.0},
    {"type": "arm", "seq": 4, "t": 9.9, "sc": 5, "sh": 40, "hold_ms": 600, "rc_in_hand": True},
    {"type": "arm", "seq": 5, "t": 9.9, "sc": 5, "sh": 40, "hold_ms": 50000},
    {"type": "disarm", "seq": 6, "t": 10.0, "sc": 5, "sh": 44},
    {"type": "estop", "seq": 4294967295, "t": 4294967295.0},
    {"type": "clear_estop", "seq": 8, "t": 11.0, "sc": 9, "sh": 8},
    {"type": "speed", "seq": 9, "t": 12.0, "sc": 9, "sh": 8, "level": "fast"},
]


def _expect(m):
    """What decode_frame should give back for an encoded ``m``."""
    out = {"type": m["type"], "seq": m["seq"], "t": float(int(m["t"]))}
    if "sc" in m:
        out["sc"] = m["sc"]
        b = min(255, m["sh"] // 4)
        out["sh"] = 10 ** 6 if b == 255 else b * 4
    if m["type"] == "drive":
        out["left"], out["right"] = m["left"], m["right"]
    if m["type"] == "arm":
        out["hold_ms"] = m["hold_ms"]
        out["rc_in_hand"] = bool(m.get("rc_in_hand"))
    if m["type"] == "speed":
        out["level"] = m["level"]
    return out


@pytest.mark.parametrize("m", FRAMES)
def test_frame_round_trip_and_fits_the_smallest_mtu(m):
    data = P.encode_frame(m)
    assert len(data) <= P.MAX_PACKET == 23 - 3
    assert P.decode_frame(data) == _expect(m)


def test_estop_and_disarm_are_told_apart_from_a_drive_in_one_packet():
    kinds = {P.decode_frame(P.encode_frame(m))["type"] for m in FRAMES}
    assert {"estop", "disarm", "drive", "hb"} <= kinds
    assert P.encode_frame(FRAMES[6])[0] == 5 and P.encode_frame(FRAMES[5])[0] == 4


def test_a_saturated_hold_reads_as_too_long():
    m = dict(FRAMES[0], sh=5000)
    assert P.decode_frame(P.encode_frame(m))["sh"] > pl.STATUS_HOLD_MAX_MS


@pytest.mark.parametrize("bad", [b"", b"\x01" * 16, b"\x01" * 18, b"\x09" + b"\x00" * 16])
def test_bad_frames_raise_frame_error(bad):
    with pytest.raises(P.FrameError):
        P.decode_frame(bad)


def test_notifications_fit_the_smallest_mtu_and_round_trip():
    st = {"armed": True, "estop_latched": False, "estop_clear_gated": True,
          "link_hold": True, "has_driver": True, "is_driver": True,
          "rc_state": [True, False], "speed_level": "normal", "speed_cap": 0.6,
          "tripped_reason": "deadman", "heartbeat_age_ms": 123, "echo_ts": 98765.4,
          "battery_v": 48.27, "deadman_ms": 500, "sc": 4242, "links": {"x": 1}}
    pk = [P.encode_hello(0xBEEF, "ab" * 16), P.encode_auth_ok(0xBEEF),
          P.encode_error(0xBEEF, "busy"), P.encode_status(0xBEEF, st)]
    assert all(len(p) <= P.MAX_PACKET for p in pk)
    d = P.decode_notify(pk[3])
    assert d["armed"] and d["link_hold"] and d["is_driver"] and not d["estop_latched"]
    assert d["rc_state"] == [True, False] and d["speed_level"] == "normal"
    assert d["tripped_reason"] == "deadman" and d["heartbeat_age_ms"] == 123
    assert d["echo_ts"] == 98765 and d["battery_v"] == 48.27 and d["sc"] == 4242
    assert d["speed_cap"] == 0.6 and d["deadman_ms"] == 500 and d["tag"] == 0xBEEF
    assert P.decode_notify(pk[0]) == {"type": "hello", "tag": 0xBEEF, "nonce": "ab" * 16}
    assert P.decode_notify(pk[2])["error"] == "busy"
    empty = P.decode_notify(P.encode_status(1, {}))
    assert empty["sc"] is None and empty["battery_v"] is None and empty["rc_state"] is None


def test_auth_parts_reassemble_in_order_only():
    mac = pl.bt_auth_mac(TOKEN, "cd" * 16, PID)
    parts = P.auth_parts(PID, mac)
    assert len(parts) == 3 and all(len(p) <= P.MAX_PACKET for p in parts)
    a = P.AuthAssembler()
    assert a.feed(parts[0]) is None and a.feed(parts[1]) is None
    assert a.feed(parts[2]) == (PID, mac)
    a = P.AuthAssembler()
    assert a.feed(parts[1]) is None          # out of order: ignored
    assert a.feed(parts[0]) is None and a.feed(parts[2]) is None   # gap: restart
    assert [a.feed(p) for p in parts][-1] == (PID, mac)


# -- 1b. the page's JavaScript twin -----------------------------------------

def _pure_src() -> str:
    a = _DRIVE_HTML.index("/* PURE:begin")
    b = _DRIVE_HTML.index("/* PURE:end */")
    return _DRIVE_HTML[a:b]


def run_js(body: str):
    src = _pure_src() + "\nconst __r = (function(){" + body + "})();\n" \
        "process.stdout.write(JSON.stringify(__r));\n"
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=20)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")


@needs_node
def test_js_frames_decode_in_python():
    got = run_js("return %s.map(bleEncodeFrame);" % json.dumps(FRAMES))
    for m, arr in zip(FRAMES, got):
        assert bytes(arr) == P.encode_frame(m), m
        assert P.decode_frame(bytes(arr)) == _expect(m)


@needs_node
def test_js_frame_without_a_counter_and_unencodable_frames():
    r = run_js("return [bleEncodeFrame({type:'hb', seq:3, t:5}),"
               " bleEncodeFrame({type:'fly', seq:3}), bleEncodeFrame({type:'hb'}),"
               " bleEncodeFrame({type:'hb', seq: 4294967296})];")
    d = P.decode_frame(bytes(r[0]))
    assert "sc" not in d and "sh" not in d
    assert r[1:] == [None, None, None]


@needs_node
def test_js_decodes_python_notifications():
    st = {"armed": True, "estop_latched": True, "rc_state": [False, True],
          "speed_level": "fast", "tripped_reason": "estop", "echo_ts": 5.0,
          "battery_v": 47.5, "deadman_ms": 500, "sc": 7, "speed_cap": 1.0,
          "heartbeat_age_ms": None}
    pk = [P.encode_hello(7, "0f" * 16), P.encode_auth_ok(7), P.encode_error(7, "unauthorized"),
          P.encode_status(7, st), P.encode_status(9, {})]
    got = run_js("return %s.map(bleDecodeNotify);" % json.dumps([list(p) for p in pk]))
    assert got == [P.decode_notify(p) for p in pk]


@needs_node
def test_js_handshake_packets_match():
    mac = pl.bt_auth_mac(TOKEN, "ab" * 16, PID)
    r = run_js("return [bleAuthParts(%s, %s), bleLinkFrame(0xBEEF)];"
               % (json.dumps(PID), json.dumps(mac)))
    assert [bytes(x) for x in r[0]] == P.auth_parts(PID, mac)
    assert bytes(r[1]) == P.encode_link(0xBEEF)


@needs_node
def test_js_three_link_indicator_keeps_the_one_second_rule():
    r = run_js(
        "return ["
        " linkView(5000, 4500, 0, 0, 0),"
        " linkView(5000, 0, 0, 0, 4800),"
        " linkView(5000, 4500, 4600, 0, 4800),"
        " linkView(5000, 4500, 0, 0, 3900),"     # BLE silent for over 1 s
        " linkView(5000, 0, 4800, 0, 4900),"
        " linkView(5000, 3000, 3000, 0, 3999),"  # all silent: down, overlay
        " linkView(5000, 4500, 4500, 0)"         # old callers: no BLE argument
        "];")
    assert [v["name"] for v in r] == ["WIFI", "BLE", "WIFI+BT+BLE", "WIFI", "BT+BLE",
                                      "LINK DOWN", "WIFI+BT"]
    assert r[5]["overlay"] is True and r[5]["connected"] is False


@needs_node
def test_js_backoff_is_bounded():
    assert run_js("return [0,1,2,3,4,10].map(bleBackoffMs);") == [500, 1000, 2000, 4000, 5000, 5000]


def test_page_ble_wiring():
    # Every message goes out on BLE too, through the same coalescing queue.
    assert "if (window.__bleSend) window.__bleSend(o, btKind(o));" in _DRIVE_HTML
    assert "queue = btQueuePush(queue, {kind: kind, bytes: b});" in _DRIVE_HTML
    assert "rx.writeValueWithoutResponse(data)" in _DRIVE_HTML
    # Handshake with response, statuses into the one handler.
    assert "rx.writeValueWithResponse(new Uint8Array(bleLinkFrame(tag)))" in _DRIVE_HTML
    assert "window.__onStatus(m, 'ble');" in _DRIVE_HTML
    assert "if (m.compact) m = Object.assign({}, lastSt, m);" in _DRIVE_HTML
    # Separate controls for BLE and serial.
    assert 'id="m-ble-btn"' in _DRIVE_HTML and 'id="m-bt-btn"' in _DRIVE_HTML
    # Same UUIDs as the robot.
    for u in (P.SERVICE_UUID, P.RX_UUID, P.TX_UUID):
        assert u in _DRIVE_HTML


# -- 2. the bridge against the real wall-e listener code --------------------

class Rig:
    """Bridge -> socketpair -> BtLinkListener._serve -> PhoneLinkHub -> session."""

    def __init__(self, token=TOKEN):
        self.motor = []
        self.s = TeleopSession(command_sink=lambda l, r: self.motor.append((l, r)),
                               require_rc_arm=False)
        self.hub = pl.PhoneLinkHub(self.s)
        self.listener = pl.BtLinkListener(
            self.hub, token,
            lambda pid: {"armed": self.s.armed, "estop_latched": self.s.estop_latched,
                         "link_hold": self.s.link_hold, "sc": self.hub.stamp_status(pid)})
        self.notes = []
        self.lock = threading.Lock()
        self.n = 0
        self.bridge = B.BleBridge(self._notify, self._connect)

    def _notify(self, data):
        with self.lock:
            self.notes.append(bytes(data))

    def _connect(self):
        a, b = socket.socketpair()
        self.n += 1
        threading.Thread(target=self.listener._serve, args=(b, "relay%d" % self.n),
                         daemon=True).start()
        return a

    def wait(self, pred, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for n in self.notes:
                    try:
                        d = P.decode_notify(n)
                    except P.FrameError:
                        continue
                    if pred(d):
                        return d
            time.sleep(0.01)
        return None


class BlePhone:
    def __init__(self, rig, key="/org/bluez/hci0/dev_11_22_33_44_55_66", tag=0x1234, pid=PID):
        self.rig, self.key, self.tag, self.pid = rig, key, tag, pid
        self.seq = 1
        self.sc = None
        self.sc_at = None

    def link(self):
        self.rig.bridge.on_write(self.key, P.encode_link(self.tag))
        return self.rig.wait(lambda d: d["type"] == "hello" and d["tag"] == self.tag)

    def auth(self, token=TOKEN):
        hello = self.link()
        assert hello is not None
        for part in P.auth_parts(self.pid, pl.bt_auth_mac(token, hello["nonce"], self.pid)):
            self.rig.bridge.on_write(self.key, part)
        return self.rig.wait(lambda d: d["type"] in ("auth_ok", "error") and d["tag"] == self.tag)

    def take_status(self):
        d = self.rig.wait(lambda d: d["type"] == "status" and d["tag"] == self.tag
                          and d["sc"] is not None)
        assert d is not None
        self.sc, self.sc_at = d["sc"], time.monotonic()
        return d

    def send(self, mtype, **kw):
        m = {"type": mtype, "seq": self.seq, "t": time.monotonic() * 1000.0}
        if self.sc is not None:
            m["sc"] = self.sc
            m["sh"] = int((time.monotonic() - self.sc_at) * 1000.0)
        m.update(kw)
        self.seq += 1
        self.rig.bridge.on_write(self.key, P.encode_frame(m))


def _until(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_bridge_handshake_then_arm_drive_and_estop_over_ble_alone():
    rig = Rig()
    ph = BlePhone(rig)
    assert ph.auth()["type"] == "auth_ok"
    assert rig.hub.link_status(PID)["ble"]["open"]
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("drive", left=0.0, right=0.0)
    ph.send("drive", left=0.4, right=0.4)
    assert _until(lambda: rig.s._intent == (0.4, 0.4))
    ph.send("estop")
    assert _until(lambda: rig.s.estop_latched and not rig.s.armed)
    # The phone's repeat stops on a status that shows the latch.
    assert rig.wait(lambda d: d["type"] == "status" and d["estop_latched"]) is not None
    assert rig.hub.link_status(PID)["ble"]["won"] >= 3


def test_bridge_disarm_over_ble_alone():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("disarm")
    assert _until(lambda: not rig.s.armed)


def test_bridge_nothing_counts_before_authentication():
    rig = Rig()
    ph = BlePhone(rig)
    assert ph.link() is not None
    ph.sc, ph.sc_at = 0, time.monotonic()
    ph.send("arm", hold_ms=600)
    ph.send("estop")
    sess = rig.bridge.sessions[ph.key]
    assert sess.dropped_before_auth == 2
    time.sleep(0.2)
    assert not rig.s.armed and not rig.s.estop_latched
    assert not rig.hub.link_status(PID)["ble"]["open"]


def test_bridge_bad_token_is_refused_and_closed():
    rig = Rig()
    ph = BlePhone(rig)
    d = ph.auth(token="wrong")
    assert d["type"] == "error" and d["error"] == "unauthorized"
    assert _until(lambda: ph.key not in rig.bridge.sessions)


def test_bridge_refused_when_the_token_is_off():
    rig = Rig(token="")
    ph = BlePhone(rig)
    rig.bridge.on_write(ph.key, P.encode_link(ph.tag))
    d = rig.wait(lambda d: d["type"] == "error")
    assert d["error"] == "bt_needs_token"


def test_bridge_wall_e_not_listening_leaves_nothing_behind():
    def refuse():
        raise ConnectionRefusedError("no listener")
    br = B.BleBridge(lambda d: None, refuse)
    br.on_write("/dev_A", P.encode_link(1))
    assert br.sessions == {} and br.table._conns == {}


def test_bridge_silent_ble_link_stops_the_robot_and_a_disconnect_closes_it():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("drive", left=0.0, right=0.0)
    ph.send("drive", left=0.5, right=0.5)
    assert _until(lambda: rig.s._intent == (0.5, 0.5))
    rig.s.tick()
    # The link goes silent (phone out of range, no disconnect yet).
    time.sleep(DEADMAN_TIMEOUT_S + 0.1)
    assert rig.s.tick() == "deadman_paused"
    assert rig.motor[-1] == NEUTRAL
    time.sleep(0.6)
    assert not rig.hub.link_status(PID)["ble"]["up"]
    # BlueZ reports the central gone: the session and the hub link close,
    # and with no other link the driver is released (full disarm).
    rig.bridge.on_disconnect(ph.key)
    assert _until(lambda: not rig.hub.link_status(PID)["ble"]["open"])
    assert not rig.s.armed


def test_bridge_frames_carry_the_session_pid_not_the_packet():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    assert rig.bridge.sessions[ph.key].pid == PID


# -- 3. slots: the SPP relay's rules on BLE too ------------------------------

class FakeUp:
    def __init__(self):
        self.sent = []
        self.closed = False

    def sendall(self, data):
        if self.closed:
            raise OSError("closed")
        self.sent.append(data)

    def recv(self, n):
        return b""

    def shutdown(self, how):
        pass

    def close(self):
        self.closed = True


def _fake_bridge(clock):
    notes = []
    ups = []

    def connect():
        u = FakeUp()
        ups.append(u)
        return u
    br = B.BleBridge(notes.append, connect, now_fn=lambda: clock[0], start_reader=False)
    return br, notes, ups


def test_ble_outsiders_cannot_evict_a_phone_in_its_handshake():
    clock = [0.0]
    br, notes, ups = _fake_bridge(clock)
    br.on_write("/phone", P.encode_link(1))
    for i in range(8):            # outsiders connect every 50 ms
        clock[0] += 0.05
        br.on_write("/x%d" % i, P.encode_link(100 + i))
    assert "/phone" in br.sessions
    busy = [P.decode_notify(n) for n in notes]
    assert any(d["error"] == "busy" for d in busy)
    # The phone authenticates; its slot is safe from then on.
    br.sessions["/phone"].on_line(json.dumps({"type": "hello", "nonce": "ab" * 16}))
    br.sessions["/phone"].pid = PID
    br.sessions["/phone"].on_line(json.dumps({"type": "auth_ok", "pid": PID}))
    for i in range(20):
        clock[0] += 0.3
        br.on_write("/y%d" % i, P.encode_link(200 + i))
        br.reap()
    assert "/phone" in br.sessions and br.sessions["/phone"].authed


def test_ble_one_slot_only_an_authenticated_phone_can_hold():
    clock = [0.0]
    br, notes, ups = _fake_bridge(clock)
    for i in range(10):
        clock[0] += 2.0
        br.on_write("/u%d" % i, P.encode_link(i))
    assert len(br.sessions) == spp.MAX_UNAUTH < spp.MAX_CLIENTS


def test_ble_unauthenticated_session_lives_five_seconds():
    clock = [0.0]
    br, notes, ups = _fake_bridge(clock)
    br.on_write("/u", P.encode_link(1))
    clock[0] = spp.UNAUTH_MAX_S - 0.1
    br.reap()
    assert "/u" in br.sessions
    clock[0] = spp.UNAUTH_MAX_S + 0.1
    br.reap()
    assert "/u" not in br.sessions and ups[0].closed


def test_ble_relink_from_the_same_central_replaces_its_session():
    clock = [0.0]
    br, notes, ups = _fake_bridge(clock)
    br.on_write("/p", P.encode_link(1))
    clock[0] += 0.2
    br.on_write("/p", P.encode_link(2))
    assert ups[0].closed and br.sessions["/p"].tag == 2
    assert json.loads(ups[1].sent[0]) == {"ev": "open", "addr": "p", "link": "ble"}


def test_device_addr_from_the_bluez_path():
    assert B.device_addr("/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF") == "AA:BB:CC:DD:EE:FF"


def test_wall_e_listener_names_the_ble_link():
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    hub = pl.PhoneLinkHub(s)
    c = pl.BtLinkConnection(hub, TOKEN, "relay9", link=pl.LINK_BLE, nonce_fn=lambda: "ab" * 16)
    c.start()
    c.feed_line(json.dumps({"type": "auth", "pid": PID,
                            "mac": pl.bt_auth_mac(TOKEN, "ab" * 16, PID)}))
    st = hub.link_status(PID)
    assert st["ble"]["open"] and not st["bt"]["open"]
    with pytest.raises(ValueError):
        pl.BtLinkConnection(hub, TOKEN, "x", link=pl.LINK_WIFI)
    assert pl.LINKS == ("wifi", "bt", "ble")
