"""BLE phone link, version 2 (2026-12-17, round-3 review).

Design and threat model: docs/phone_bluetooth_link_design.md section 6.
Nothing here needs a Bluetooth adapter. The transport is modelled as it is:
several centrals on one GATT server; each central's READ returns only its
own mailbox (BlueZ passes the reading device to ReadValue); every write the
phone makes can be sniffed by an attacker when link encryption is off (the
tests assume it is off, the worst case). The bridge's upstream is a
socketpair served by the real wall-e listener code
(phone_link.BtLinkListener._serve) feeding a real PhoneLinkHub.
"""

from __future__ import annotations

import json
import secrets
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
from pi_app.web.teleop import DEADMAN_TIMEOUT_S, TeleopSession, _DRIVE_HTML

NEUTRAL = (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
PID = "0123456789abcdef"
TOKEN = "test-token-not-real"
NODE = shutil.which("node")
KEY = bytes(range(32))


# -- 1. packets -----------------------------------------------------------------

FRAMES = [
    {"type": "hb", "seq": 1, "sc": 77, "sh": 13},
    {"type": "drive", "seq": 2, "sc": 65535, "sh": 1019, "left": 0.25, "right": -1.0},
    {"type": "drive", "seq": 3, "sc": 0, "sh": 0, "left": 0.0, "right": 0.0},
    {"type": "arm", "seq": 4, "sc": 5, "sh": 40, "hold_ms": 600, "rc_in_hand": True},
    {"type": "arm", "seq": 5, "sc": 5, "sh": 40, "hold_ms": 50000},
    {"type": "disarm", "seq": 6, "sc": 5, "sh": 44},
    {"type": "estop", "seq": 4294967295},
    {"type": "clear_estop", "seq": 8, "sc": 9, "sh": 8},
    {"type": "speed", "seq": 9, "sc": 9, "sh": 8, "level": "fast"},
]


def _expect(m):
    out = {"type": m["type"], "seq": m["seq"]}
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
def test_frame_round_trip_with_mac_fits_20_bytes(m):
    data = P.encode_frame(m, KEY)
    assert len(data) == P.FRAME_LEN == 19 <= P.MAX_PACKET
    assert P.decode_frame(data, KEY) == _expect(m)


def test_frame_mac_is_checked():
    data = bytearray(P.encode_frame(FRAMES[1], KEY))
    with pytest.raises(P.FrameError, match="mac"):
        P.decode_frame(bytes(data), bytes(32))          # another key
    data[3] ^= 1                                       # one bit of seq
    with pytest.raises(P.FrameError, match="mac"):
        P.decode_frame(bytes(data), KEY)


def test_estop_and_disarm_are_their_own_kind():
    assert P.encode_frame(FRAMES[6], KEY)[0] == 5 and P.encode_frame(FRAMES[5], KEY)[0] == 4


def test_a_saturated_hold_reads_as_too_long():
    m = dict(FRAMES[0], sh=5000)
    assert P.decode_frame(P.encode_frame(m, KEY), KEY)["sh"] > pl.STATUS_HOLD_MAX_MS


def test_mailbox_packets_fit_and_round_trip():
    st = {"armed": True, "link_hold": True, "is_driver": True, "rc_state": [True, False],
          "speed_level": "normal", "tripped_reason": "deadman", "heartbeat_age_ms": 123,
          "battery_v": 48.27, "sc": 4242, "links": {"x": 1}, "echo_ts": 5.0}
    pk = [P.encode_hello("ab" * 16), P.encode_auth_ok(KEY), P.encode_error("busy"),
          P.encode_status(st, KEY, 777)]
    assert [len(p) for p in pk] == [17, 7, 2, 18]
    d = P.decode_read(pk[3], KEY)
    assert d["mac_ok"] and d["armed"] and d["link_hold"] and not d["estop_latched"]
    assert d["sc"] == 4242 and d["rx_seq"] == 777 and d["battery_v"] == 48.27
    assert d["tripped_reason"] == "deadman" and d["rc_state"] == [True, False]
    assert P.decode_read(pk[3], bytes(32))["mac_ok"] is False
    assert P.decode_read(pk[1], KEY)["mac_ok"] and not P.decode_read(pk[1], bytes(32))["mac_ok"]
    assert P.decode_read(b"") == {"type": "empty"}


def test_link_and_auth_parts():
    np = bytes(range(16))
    assert P.parse_link(P.encode_link(np)) == np.hex()
    assert len(P.encode_link(np)) == 18
    with pytest.raises(P.FrameError):
        P.parse_link(bytes([0x10, 1]) + np)             # version 1 refused
    mac = P.ble_auth_mac(TOKEN, "cd" * 16, "ef" * 16, PID)
    parts = P.auth_parts(PID, mac)
    assert len(parts) == 3 and all(len(x) <= 20 for x in parts)
    a = P.AuthAssembler()
    assert [a.feed(x) for x in parts][-1] == (PID, mac)


def test_keys_depend_on_both_nonces():
    k = P.session_key(TOKEN, "aa" * 16, "bb" * 16, PID)
    assert k != P.session_key(TOKEN, "aa" * 16, "cc" * 16, PID)
    assert k != P.session_key(TOKEN, "dd" * 16, "bb" * 16, PID)
    assert P.ble_auth_mac(TOKEN, "aa" * 16, "bb" * 16, PID) != k.hex()


def test_encryption_is_on_by_default(monkeypatch):
    monkeypatch.delenv(B.BLE_ENCRYPT_ENV, raising=False)
    assert B.encryption_required()
    rx, tx = B.rx_tx_flags(True)
    assert "encrypt-write" in rx and "encrypt-read" in tx
    assert "notify" not in tx                    # no notifications at all
    monkeypatch.setenv(B.BLE_ENCRYPT_ENV, "0")
    assert not B.encryption_required()


# -- 1b. the page's JavaScript twin -----------------------------------------------

def _pure_src() -> str:
    a = _DRIVE_HTML.index("/* PURE:begin")
    b = _DRIVE_HTML.index("/* PURE:end */")
    return _DRIVE_HTML[a:b]


def run_js(body: str):
    src = _pure_src() + "\n(async function(){" + body + "})().then(function(r){" \
        "process.stdout.write(JSON.stringify(r));});\n"
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=20)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")


@needs_node
def test_js_frames_with_mac_decode_in_python():
    got = run_js("var key = %s; var out = [];"
                 "for (const o of %s) { const b = bleEncodeBody(o);"
                 " out.push(b.concat(await bleMac6(key, 'F', b))); } return out;"
                 % (json.dumps(list(KEY)), json.dumps(FRAMES)))
    for m, arr in zip(FRAMES, got):
        assert bytes(arr) == P.encode_frame(m, KEY), m
        assert P.decode_frame(bytes(arr), KEY) == _expect(m)


@needs_node
def test_js_keys_and_auth_match_python():
    r = run_js("return await bleKeys(%s, %s, %s, %s);"
               % tuple(json.dumps(x) for x in (TOKEN, "aa" * 16, "bb" * 16, PID)))
    assert bytes(r["key"]) == P.session_key(TOKEN, "aa" * 16, "bb" * 16, PID)
    assert r["authHex"] == P.ble_auth_mac(TOKEN, "aa" * 16, "bb" * 16, PID)
    parts = run_js("return bleAuthParts(%s, %s);" % (json.dumps(PID), json.dumps(r["authHex"])))
    assert [bytes(x) for x in parts] == P.auth_parts(PID, r["authHex"])
    np = list(range(16))
    assert bytes(run_js("return bleLinkFrame(%s);" % json.dumps(np))) == P.encode_link(bytes(np))


@needs_node
def test_js_parses_and_verifies_python_mailbox_packets():
    st = {"armed": True, "estop_latched": True, "rc_state": [False, True],
          "speed_level": "fast", "tripped_reason": "estop", "battery_v": 47.5, "sc": 7}
    pk = [P.encode_hello("0f" * 16), P.encode_error("unauthorized"), P.encode_auth_ok(KEY),
          P.encode_status(st, KEY, 300), P.encode_status({}, KEY, 0), b""]
    got = run_js(
        "var key = %s; var out = [];"
        "for (const a of %s) { const m = bleParseRead(a);"
        " if (m.mac) { const p = m.type === 'status' ? 'S' : 'A';"
        "  m.mac_ok = bleSameBytes(await bleMac6(key, p, m.body), m.mac);"
        "  m.bad_key_ok = bleSameBytes(await bleMac6(new Array(32).fill(0), p, m.body), m.mac);"
        "  delete m.body; delete m.mac; }"
        " out.push(m); } return out;" % (json.dumps(list(KEY)), json.dumps([list(p) for p in pk])))
    for p, g in zip(pk, got):
        exp = P.decode_read(p, KEY)
        if "mac_ok" in exp:
            assert g.pop("bad_key_ok") is False
        assert g == exp


@needs_node
def test_js_page_answers_one_hello_only_in_its_own_handshake():
    r = run_js(
        "var st = {phase: 'link', answered: false}; var acts = [];"
        "function step(m) { var x = bleHandshake(st, m); st = x.st; acts.push(x.act); }"
        "step({type:'hello', nonce:'aa'}); step({type:'hello', nonce:'bb'});"   # a second HELLO
        "step({type:'auth_ok'});"
        "st = {phase:'up', answered:true};"
        "step({type:'hello', nonce:'cc'}); step({type:'error', error:'unauthorized'});"
        "step({type:'auth_ok'});"
        "return acts;")
    assert r == ["answer", "none", "check_auth_ok", "none", "none", "none"]


@needs_node
def test_js_switch_off_attack_never_changes_the_saved_choice():
    # An ERROR "unauthorized" during the page's own handshake means: retry.
    r = run_js("return [bleHandshake({phase:'link', answered:false}, {type:'error', error:'unauthorized'}),"
               " bleHandshake({phase:'auth', answered:true}, {type:'error', error:'unauthorized'}),"
               " bleHandshake({phase:'off', answered:false}, {type:'error', error:'unauthorized'})];")
    assert [x["act"] for x in r] == ["retry", "retry", "none"]
    # In the BLE module only the CONNECT / DISCONNECT button writes the
    # saved choice.
    a = _DRIVE_HTML.index("/* BLE link (2026-12-17")
    mod = _DRIVE_HTML[a:_DRIVE_HTML.index("</script>", a)]
    handler = mod[mod.index("$('m-ble-btn').addEventListener('click'"):]
    assert mod.count("wanted = false;") == handler.count("wanted = false;") == 1
    assert mod.count("wanted = true;") == handler.count("wanted = true;") == 1
    assert mod.count("save()") - 1 == handler.count("save()")   # minus the definition


@needs_node
def test_js_status_freshness_needs_a_new_counter_and_recent_frames():
    r = run_js("return [bleStatusFresh({sc: 5, rx_seq: 100}, 4, 110),"
               " bleStatusFresh({sc: 5, rx_seq: 100}, 5, 110),"        # same status read again
               " bleStatusFresh({sc: 6, rx_seq: 40}, 5, 110),"         # robot lost our frames
               " bleStatusFresh({sc: 6, rx_seq: 65530}, 5, 10),"       # wrap
               " bleStatusFresh({sc: null, rx_seq: 0}, 5, 0)];")
    assert r == [True, False, False, True, False]


@needs_node
def test_js_three_link_indicator_keeps_the_one_second_rule():
    r = run_js(
        "return ["
        " linkView(5000, 4500, 0, 0, 0), linkView(5000, 0, 0, 0, 4800),"
        " linkView(5000, 4500, 4600, 0, 4800), linkView(5000, 4500, 0, 0, 3900),"
        " linkView(5000, 0, 4800, 0, 4900), linkView(5000, 3000, 3000, 0, 3999),"
        " linkView(5000, 4500, 4500, 0)];")
    assert [v["name"] for v in r] == ["WIFI", "BLE", "WIFI+BT+BLE", "WIFI", "BT+BLE",
                                      "LINK DOWN", "WIFI+BT"]
    assert r[5]["overlay"] is True and r[5]["connected"] is False


@needs_node
def test_js_backoff_is_bounded():
    assert run_js("return [0,1,2,3,4,10].map(bleBackoffMs);") == [500, 1000, 2000, 4000, 5000, 5000]


def test_page_ble_wiring():
    assert "if (window.__bleSend) window.__bleSend(o, btKind(o));" in _DRIVE_HTML
    assert "queue = btQueuePush(queue, {kind: kind, body: b, seq: o.seq & 0xffff});" in _DRIVE_HTML
    assert "rx.writeValueWithoutResponse(data)" in _DRIVE_HTML
    assert "tx.readValue()" in _DRIVE_HTML and "startNotifications" not in _DRIVE_HTML.split(
        "/* BLE link (2026-12-17")[1].split("</script>")[0]
    assert "window.__onStatus(m, 'ble');" in _DRIVE_HTML
    assert 'id="m-ble-btn"' in _DRIVE_HTML and 'id="m-bt-btn"' in _DRIVE_HTML
    for u in (P.SERVICE_UUID, P.RX_UUID, P.TX_UUID):
        assert u in _DRIVE_HTML


# -- 2. the air: several centrals, the bridge, the real wall-e listener ----------

class Rig:
    """Centrals -> bridge -> socketpair -> BtLinkListener._serve -> hub -> session."""

    def __init__(self, token=TOKEN):
        self.motor = []
        self.s = TeleopSession(command_sink=lambda l, r: self.motor.append((l, r)),
                               require_rc_arm=False)
        self.hub = pl.PhoneLinkHub(self.s)
        self.listener = pl.BtLinkListener(
            self.hub, token,
            lambda pid, link: {"armed": self.s.armed, "estop_latched": self.s.estop_latched,
                               "link_hold": self.s.link_hold})
        self.n = 0
        self.bridge = B.BleBridge(self._connect)
        self.sniffed = []          # (central, bytes) of every write: encryption off

    def _connect(self):
        a, b = socket.socketpair()
        a.settimeout(B.UPSTREAM_SEND_TIMEOUT_S)
        self.n += 1
        threading.Thread(target=self.listener._serve, args=(b, "relay%d" % self.n),
                         daemon=True).start()
        return a

    def write(self, central, data):
        self.sniffed.append((central, bytes(data)))
        self.bridge.on_write(central, data)

    def read(self, central):
        return self.bridge.on_read(central)

    def wait_read(self, central, pred, key=None, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            d = P.decode_read(self.read(central), key)
            if pred(d):
                return d
            time.sleep(0.01)
        return None


class BlePhone:
    """The page over BLE: its own connection (BlueZ device path)."""

    def __init__(self, rig, central="/org/bluez/hci0/dev_11_22_33_44_55_66", pid=PID,
                 token=TOKEN):
        self.rig, self.central, self.pid, self.token = rig, central, pid, token
        self.seq = 1
        self.sc = None
        self.sc_at = None
        self.key = None
        self.np = None
        self.sent = []

    def link(self):
        self.np = secrets.token_bytes(16)
        self.rig.write(self.central, P.encode_link(self.np))
        return self.rig.wait_read(self.central, lambda d: d["type"] in ("hello", "error"))

    def auth(self):
        hello = self.link()
        assert hello is not None and hello["type"] == "hello"
        nr = hello["nonce"]
        self.key = P.session_key(self.token, nr, self.np.hex(), self.pid)
        for part in P.auth_parts(self.pid, P.ble_auth_mac(self.token, nr, self.np.hex(), self.pid)):
            self.rig.write(self.central, part)
        return self.rig.wait_read(self.central, lambda d: d["type"] in ("auth_ok", "error"),
                                  key=self.key)

    def take_status(self):
        d = self.rig.wait_read(self.central, lambda d: d["type"] == "status"
                               and d["sc"] is not None and d["mac_ok"], key=self.key)
        assert d is not None
        self.sc, self.sc_at = d["sc"], time.monotonic()
        return d

    def frame(self, mtype, **kw):
        m = {"type": mtype, "seq": self.seq}
        if self.sc is not None:
            m["sc"] = self.sc
            m["sh"] = int((time.monotonic() - self.sc_at) * 1000.0)
        m.update(kw)
        self.seq += 1
        return P.encode_frame(m, self.key)

    def send(self, mtype, **kw):
        data = self.frame(mtype, **kw)
        self.sent.append(data)
        self.rig.write(self.central, data)


def _until(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_handshake_then_arm_drive_estop_over_ble_alone():
    rig = Rig()
    ph = BlePhone(rig)
    d = ph.auth()
    assert d["type"] == "auth_ok" and d["mac_ok"]
    assert rig.hub.link_status(PID)["ble"]["open"]
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("drive", left=0.0, right=0.0)
    ph.send("drive", left=0.4, right=0.4)
    assert _until(lambda: rig.s._intent == (0.4, 0.4))
    ph.send("estop")
    assert _until(lambda: rig.s.estop_latched and not rig.s.armed)
    assert rig.wait_read(ph.central, lambda d: d["type"] == "status" and d["estop_latched"]
                         and d["mac_ok"], key=ph.key) is not None


def test_disarm_over_ble_alone():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("disarm")
    assert _until(lambda: not rig.s.armed)


def test_relay_attack_end_to_end_fails_at_authentication():
    """Round-3 attack 1: the attacker copies the phone's LINK onto his own
    connection, hopes the phone answers his HELLO, and replays the answer."""
    rig = Rig()
    ph = BlePhone(rig)
    atk = "/org/bluez/hci0/dev_66_66_66_66_66_66"
    hello_p = ph.link()
    # The attacker sniffed the phone's LINK and sends it on his connection.
    rig.write(atk, rig.sniffed[-1][1])
    hello_a = rig.wait_read(atk, lambda d: d["type"] == "hello")
    assert hello_a["nonce"] != hello_p["nonce"]
    # The phone reads only its own mailbox: never the attacker's HELLO.
    assert P.decode_read(rig.read(ph.central)) == hello_p
    # The phone answers ITS hello; the attacker sniffs and replays the parts.
    nr = hello_p["nonce"]
    ph.key = P.session_key(TOKEN, nr, ph.np.hex(), PID)
    parts = P.auth_parts(PID, P.ble_auth_mac(TOKEN, nr, ph.np.hex(), PID))
    for part in parts:
        rig.write(ph.central, part)
    for part in parts:
        rig.write(atk, part)
    d = rig.wait_read(atk, lambda d: d["type"] == "error")
    assert d["error"] == "unauthorized"
    assert not (atk in rig.bridge.sessions and rig.bridge.sessions[atk].authed)
    # The phone is in, and only its own connection carries its link.
    assert rig.wait_read(ph.central, lambda d: d["type"] == "auth_ok", key=ph.key)["mac_ok"]
    assert rig.hub.link_status(PID)["ble"]["open"]
    # The attacker's mailbox never holds a status.
    time.sleep(0.5)
    assert P.decode_read(rig.read(atk))["type"] != "status"
    # His connection is muted: another LINK on it is refused. (Fourth
    # review: no address cool-down any more; a new connection gets a slot.)
    rig.write(atk, P.encode_link(secrets.token_bytes(16)))
    assert P.decode_read(rig.read(atk)) == {"type": "error", "error": "busy"}
    assert atk not in rig.bridge.sessions


def test_forged_frame_with_right_seq_and_counter_but_no_key_is_dropped():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    ph.send("arm", hold_ms=600)
    assert _until(lambda: rig.s.armed)
    ph.send("drive", left=0.0, right=0.0)
    # Injected into the phone's own connection: the next sequence number and
    # the fresh status counter, but no key.
    forged = P.encode_frame({"type": "drive", "seq": ph.seq, "sc": ph.sc, "sh": 10,
                             "left": 1.0, "right": 1.0}, secrets.token_bytes(32))
    rig.write(ph.central, forged)
    sess = rig.bridge.sessions[ph.central]
    assert sess.bad_mac == 1
    time.sleep(0.1)
    assert rig.s._intent == (0.0, 0.0)
    # The real phone's next frame (same seq) still works.
    ph.send("drive", left=0.3, right=0.3)
    assert _until(lambda: rig.s._intent == (0.3, 0.3))


def test_replay_of_a_captured_session_on_a_new_session_is_dropped():
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    ph.send("arm", hold_ms=600)
    ph.send("drive", left=0.0, right=0.0)
    ph.send("drive", left=0.9, right=0.9)
    assert _until(lambda: rig.s._intent == (0.9, 0.9))
    captured = list(ph.sent)
    ph.send("disarm")
    assert _until(lambda: not rig.s.armed)
    # The phone reconnects (new BLE connection: new path): a new session key.
    rig.bridge.on_disconnect(ph.central)
    ph2 = BlePhone(rig, central="/org/bluez/hci0/dev_11_22_33_44_55_77")
    assert ph2.auth()["type"] == "auth_ok"
    for data in captured:
        rig.write(ph2.central, data)
    assert rig.bridge.sessions[ph2.central].bad_mac == len(captured)
    time.sleep(0.1)
    assert not rig.s.armed


def test_switch_off_attack_does_not_reach_the_phone():
    """Round-3 attack 2: LINK + a bad AUTH on the attacker's connection."""
    rig = Rig()
    ph = BlePhone(rig)
    ph.auth()
    ph.take_status()
    atk = "/org/bluez/hci0/dev_66_66_66_66_66_66"
    rig.write(atk, P.encode_link(secrets.token_bytes(16)))
    rig.wait_read(atk, lambda d: d["type"] == "hello")
    for part in P.auth_parts(PID, "00" * 32):
        rig.write(atk, part)
    assert rig.wait_read(atk, lambda d: d["type"] == "error")["error"] == "unauthorized"
    # The phone's mailbox still holds its own verified statuses.
    d = rig.wait_read(ph.central, lambda d: d["type"] == "status", key=ph.key)
    assert d["mac_ok"] and ph.central in rig.bridge.sessions


def test_nothing_counts_before_authentication():
    rig = Rig()
    ph = BlePhone(rig)
    ph.link()
    ph.key, ph.sc, ph.sc_at = secrets.token_bytes(32), 0, time.monotonic()
    ph.send("arm", hold_ms=600)
    ph.send("estop")
    assert rig.bridge.sessions[ph.central].dropped_before_auth == 2
    time.sleep(0.2)
    assert not rig.s.armed and not rig.s.estop_latched


def test_bad_token_is_refused_and_the_connection_muted():
    # Fourth review: was "..._and_cooled_down" (address cool-down, removed).
    rig = Rig()
    ph = BlePhone(rig, token="wrong")
    assert ph.auth()["error"] == "unauthorized"
    assert _until(lambda: ph.central not in rig.bridge.sessions)
    # Another LINK on the same connection: refused.
    assert ph.link() == {"type": "error", "error": "busy"}
    assert ph.central not in rig.bridge.sessions


def test_refused_when_the_token_is_off():
    rig = Rig(token="")
    ph = BlePhone(rig)
    assert ph.link() == {"type": "error", "error": "bt_needs_token"}


def test_silent_ble_link_stops_the_robot_and_a_disconnect_closes_it():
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
    time.sleep(DEADMAN_TIMEOUT_S + 0.1)
    assert rig.s.tick() == "deadman_paused"
    assert rig.motor[-1] == NEUTRAL
    time.sleep(0.6)
    assert not rig.hub.link_status(PID)["ble"]["up"]
    rig.bridge.on_disconnect(ph.central)
    assert _until(lambda: not rig.hub.link_status(PID)["ble"]["open"])
    assert not rig.s.armed


# -- 3. slots without the wall-e side (fake upstream, fake clock) ------------------

class FakeUp:
    def __init__(self, block=None):
        self.sent = []
        self.closed = False
        self.block = block

    def sendall(self, data):
        if self.block is not None:
            self.block.wait()          # a hung wall-e: never returns
        if self.closed:
            raise OSError("closed")
        self.sent.append(data)

    def recv(self, n):
        if self.block is not None:
            self.block.wait()
        return b""

    def shutdown(self, how):
        pass

    def close(self):
        self.closed = True


def _fake_bridge(clock, block=None, threads=False):
    ups = []

    def connect():
        u = FakeUp(block)
        ups.append(u)
        return u
    br = B.BleBridge(connect, now_fn=lambda: clock[0], start_threads=threads)
    return br, ups


def _link(br, central, clock):
    br.on_connected(central)
    br.on_write(central, P.encode_link(secrets.token_bytes(16)))
    return P.decode_read(br.on_read(central))


def test_staggered_relink_loop_cannot_keep_the_phone_out():
    """Round-3 attack 3: two attacker centrals re-send LINK every 0.99 s,
    staggered, so both unauthenticated slots always looked younger than 1 s."""
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    atk = ["/dev_A1", "/dev_A2"]
    br.on_connected(atk[0]); br.on_connected(atk[1])
    next_link = {atk[0]: 0.0, atk[1]: 0.5}
    phone_in = None
    attempt = 0
    phone_next = 2.0
    fails = 0
    while clock[0] < 30.0 and phone_in is None:
        clock[0] = round(clock[0] + 0.01, 3)
        for a in atk:
            if clock[0] >= next_link[a]:
                br.on_write(a, P.encode_link(secrets.token_bytes(16)))
                next_link[a] = clock[0] + 0.99
        if clock[0] >= phone_next:
            attempt += 1
            central = "/dev_P%d" % attempt        # each page try: a new connection
            d = _link(br, central, clock)
            if central in br.sessions:
                phone_in = clock[0]
            else:
                assert d == {"type": "error", "error": "busy"}
                br.on_disconnect(central)
                fails += 1
                phone_next = clock[0] + min(5.0, 0.5 * 2 ** fails)
        br.reap()
    assert phone_in is not None and phone_in < 10.0, (phone_in, attempt)


def test_second_link_on_one_connection_is_refused_and_muted():
    # Fourth review: was "..._and_cooled_down". The mute belongs to the
    # connection; a new connection (same address) is admitted at once.
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    assert _link(br, "/dev_X", clock)["type"] != "error" and "/dev_X" in br.sessions
    clock[0] = 0.5
    br.on_write("/dev_X", P.encode_link(secrets.token_bytes(16)))
    assert "/dev_X" not in br.sessions and ups[0].closed
    assert P.decode_read(br.on_read("/dev_X")) == {"type": "error", "error": "busy"}
    clock[0] = 2.0
    br.on_write("/dev_X", P.encode_link(secrets.token_bytes(16)))   # same connection
    assert "/dev_X" not in br.sessions
    # A missed disconnect does not lock the device path for ever.
    clock[0] = 2.0 + B.RELINK_MUTE_S + 0.1
    br.on_write("/dev_X", P.encode_link(secrets.token_bytes(16)))
    assert "/dev_X" in br.sessions
    br.on_disconnect("/dev_X")
    clock[0] += 0.1
    _link(br, "/dev_X", clock)
    assert "/dev_X" in br.sessions


def test_slot_age_counts_from_the_ble_connection():
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    br.on_connected("/dev_A")
    br.on_connected("/dev_B")
    clock[0] = 3.0
    # LINK only (no new Connected signal): the connections are from t=0.
    br.on_write("/dev_A", P.encode_link(secrets.token_bytes(16)))   # 3 s old, not young
    br.on_write("/dev_B", P.encode_link(secrets.token_bytes(16)))
    clock[0] = 3.1
    _link(br, "/dev_P", clock)
    assert "/dev_P" in br.sessions    # evicted A although its LINK was 0.1 s ago


def test_one_slot_only_an_authenticated_phone_can_hold():
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    for i in range(10):
        clock[0] += 2.0
        _link(br, "/dev_u%d" % i, clock)
    assert len(br.sessions) == spp.MAX_UNAUTH < spp.MAX_CLIENTS


def test_unauthenticated_session_lives_five_seconds():
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    _link(br, "/dev_u", clock)
    clock[0] = spp.UNAUTH_MAX_S - 0.1
    br.reap()
    assert "/dev_u" in br.sessions
    clock[0] = spp.UNAUTH_MAX_S + 0.1
    br.reap()
    assert "/dev_u" not in br.sessions and ups[0].closed


def test_reads_are_per_central():
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    _link(br, "/dev_P", clock)
    br.sessions["/dev_P"].on_line(json.dumps({"type": "hello", "nonce": "ab" * 16}))
    assert P.decode_read(br.on_read("/dev_P"))["type"] == "hello"
    assert br.on_read("/dev_other") == b""


def test_wall_e_not_listening_leaves_nothing_behind():
    def refuse():
        raise ConnectionRefusedError("no listener")
    br = B.BleBridge(refuse)
    br.on_write("/dev_A", P.encode_link(bytes(16)))
    assert br.sessions == {} and br.table._conns == {}
    assert P.decode_read(br.on_read("/dev_A"))["error"] == "busy"


def test_hung_wall_e_never_blocks_the_main_loop():
    """Round-3 item 4: a wall-e that stops reading must not freeze the GLib
    loop (every on_write / on_read runs there)."""
    clock = [0.0]
    hang = threading.Event()
    br, ups = _fake_bridge(clock, block=hang, threads=True)
    try:
        t0 = time.monotonic()
        _link(br, "/dev_P", clock)
        sess = br.sessions["/dev_P"]
        sess.authed, sess.key_bytes, sess.pid = True, KEY, PID   # as if authenticated
        for i in range(B.UPSTREAM_QUEUE + 20):
            br.on_write("/dev_P", P.encode_frame({"type": "hb", "seq": i + 1}, KEY))
            br.on_read("/dev_P")
        assert time.monotonic() - t0 < 0.5
        assert sess.closed                       # queue full: closed, not stuck
        assert "/dev_P" not in br.sessions
        # The loop goes on serving other centrals.
        _link(br, "/dev_Q", clock)
        assert "/dev_Q" in br.sessions
    finally:
        hang.set()


def test_real_socket_send_timeout_closes_the_session():
    a, b = socket.socketpair()                   # b is never read: a hung wall-e
    a.settimeout(0.2)
    sess = B.BleSession("/dev_P", "P", "ab" * 16, a, lambda: None, lambda s: None)
    sess.start()
    big = {"type": "x", "pad": "y" * 60000}
    t0 = time.monotonic()
    while not sess.closed and time.monotonic() - t0 < 5.0:
        sess._send_up(big)
        time.sleep(0.01)
    assert sess.closed
    b.close()


def test_device_addr_from_the_bluez_path():
    assert B.device_addr("/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF") == "AA:BB:CC:DD:EE:FF"


def test_wall_e_side_needs_the_phone_nonce_and_names_the_link():
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    hub = pl.PhoneLinkHub(s)
    c = pl.BtLinkConnection(hub, TOKEN, "relay9", link=pl.LINK_BLE, nonce_fn=lambda: "ab" * 16,
                            relay_mono=time.monotonic())
    c.start()
    # Without the phone nonce even a v1-correct answer is refused.
    c.feed_line(json.dumps({"type": "link", "v": 1}))
    out = c.feed_line(json.dumps({"type": "auth", "pid": PID,
                                  "mac": pl.bt_auth_mac(TOKEN, "ab" * 16, PID)}))
    assert json.loads(out[0])["error"] == "unauthorized"
    c = pl.BtLinkConnection(hub, TOKEN, "relay10", link=pl.LINK_BLE, nonce_fn=lambda: "ab" * 16,
                            relay_mono=time.monotonic())
    c.start()
    c.feed_line(json.dumps({"type": "link", "v": 2, "pn": "cd" * 16}))
    out = c.feed_line(json.dumps({"type": "auth", "pid": PID,
                                  "mac": P.ble_auth_mac(TOKEN, "ab" * 16, "cd" * 16, PID)}))
    ok = json.loads(out[0])
    assert ok["type"] == "auth_ok"
    assert bytes.fromhex(ok["key"]) == P.session_key(TOKEN, "ab" * 16, "cd" * 16, PID)
    st = hub.link_status(PID)
    assert st["ble"]["open"] and not st["bt"]["open"]
    assert pl.LINKS == ("wifi", "bt", "ble")


# -- 4. fourth review: read-stamped age bound (design 6.5b) -----------------------

def _authed_session(clock, key=KEY):
    up = FakeUp()
    sess = B.BleSession("/org/bluez/hci0/dev_11_22_33_44_55_66", "P", "ab" * 16, up,
                        lambda: None, lambda s: None, start_threads=False,
                        now_fn=lambda: clock[0])
    sess.start()
    sess.authed, sess.key_bytes, sess.pid = True, key, PID
    return sess, up


def _hub_status(sess, **kw):
    st = {"type": "status", "armed": True, "estop_latched": False}
    st.update(kw)
    sess.on_line(json.dumps(st))


def _last_up(up):
    return json.loads(up.sent[-1].decode().strip())


def _ble_hub():
    clock = [100.0]
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    hub = pl.PhoneLinkHub(s, now_fn=lambda: clock[0])
    hub.open_link(PID, pl.LINK_BLE, "relay1")
    return s, hub


@pytest.mark.parametrize("ci_ms", [30, 50])
def test_polled_mailbox_at_the_worst_phase_is_not_old(ci_ms):
    """Statuses from the hub at 5 Hz, reads at 5 Hz, phase such that the
    status is 199 ms old when read. Stamped at production (the old bound)
    every frame would be over 250 ms; stamped at the read it is only the
    downlink of that read plus the uplink."""
    ci = ci_ms / 1000.0
    clock = [0.0]
    sess, up = _authed_session(clock)
    s, hub = _ble_hub()
    seq = 1
    worst = 0.0
    for k in range(25):
        t0 = k * 0.2
        clock[0] = t0
        _hub_status(sess)                       # the hub's status, stamped t0
        clock[0] = t0 + 0.199                   # read: the status is 199 ms old
        d = P.decode_read(sess.read(), KEY)
        assert d["type"] == "status" and d["mac_ok"]
        got_at = clock[0] + ci + 0.010          # downlink: one interval + stack
        for hold in (0.0, 0.05, 0.1, 0.15):     # frames built later on the same counter
            built = got_at + hold
            clock[0] = built + ci + 0.010       # uplink
            sess.write(P.encode_frame({"type": "hb", "seq": seq, "sc": d["sc"],
                                       "sh": int(hold * 1000)}, KEY))
            seq += 1
            m = _last_up(up)
            assert "ab" in m and m["ab"] <= 2 * ci + 0.02 + 0.004 + 1e-9, m
            worst = max(worst, m["ab"])
            # The old way (time since the hub built the status) would be old:
            assert clock[0] - t0 - hold > pl.STALE_FRAME_S
            # The hub executes it (same clock; 1 ms relay -> hub).
            r = hub.handle(PID, pl.LINK_BLE, dict(m), now=clock[0] + 0.001)
            assert r == "hb", r
    assert worst <= pl.STALE_FRAME_S
    assert hub.link_status(PID, now=clock[0])["ble"]["too_old"] == 0


def test_relay_bound_validity_rules():
    clock = [10.0]
    sess, up = _authed_session(clock)
    _hub_status(sess)
    clock[0] = 10.05
    sc = P.decode_read(sess.read(), KEY)["sc"]
    s, hub = _ble_hub()

    seq = [0]

    def send(sc_, sh_ms, at):
        clock[0] = at
        seq[0] += 1
        sess.write(P.encode_frame({"type": "hb", "seq": seq[0], "sc": sc_, "sh": sh_ms}, KEY))
        return _last_up(up)

    # Fresh: 100 ms after the read, held 60 ms.
    assert abs(send(sc, 60, 10.15)["ab"] - 0.04) < 1e-6
    # Unknown counter (never served on this connection): no bound, OLD.
    m = send((sc + 1000) % 65536, 0, 10.16)
    assert "ab" not in m and sess.too_old == 1
    assert hub.handle(PID, pl.LINK_BLE, m, now=10.161) == "too_old"
    # A hold longer than the time since the read: OLD.
    assert "ab" not in send(sc, 400, 10.20)
    # A saturated hold (255 x 4 ms): OLD.
    assert "ab" not in send(sc, 5000, 10.20)
    # A frame that really is late: 300 ms on the way.
    m = send(sc, 0, 10.05 + 0.30)
    assert m["ab"] > pl.STALE_FRAME_S
    assert hub.handle(PID, pl.LINK_BLE, m, now=10.351) == "too_old"


def test_counter_from_another_connection_is_unknown():
    clock = [10.0]
    a, up_a = _authed_session(clock)
    b, up_b = _authed_session(clock)
    a._next_rc, b._next_rc = 100, 30000
    _hub_status(a)
    _hub_status(b)
    sc_a = P.decode_read(a.read(), KEY)["sc"]
    P.decode_read(b.read(), KEY)
    clock[0] = 10.05
    b.write(P.encode_frame({"type": "hb", "seq": 1, "sc": sc_a, "sh": 10}, KEY))
    assert "ab" not in _last_up(up_b)
    a.write(P.encode_frame({"type": "hb", "seq": 1, "sc": sc_a, "sh": 10}, KEY))
    assert "ab" in _last_up(up_a)


def test_read_ring_overflow_makes_the_oldest_counter_unknown():
    clock = [10.0]
    sess, up = _authed_session(clock)
    _hub_status(sess)
    first = P.decode_read(sess.read(), KEY)["sc"]
    for i in range(B.READ_RING - 1):
        clock[0] += 0.001
        sess.read()
    sess.write(P.encode_frame({"type": "hb", "seq": 1, "sc": first, "sh": 0}, KEY))
    assert "ab" in _last_up(up)                 # still in the ring
    sess.read()                                  # one more: the first falls out
    sess.write(P.encode_frame({"type": "hb", "seq": 2, "sc": first, "sh": 0}, KEY))
    assert "ab" not in _last_up(up)


def test_every_read_gets_its_own_counter_but_only_while_the_hub_is_fresh():
    clock = [10.0]
    sess, up = _authed_session(clock)
    _hub_status(sess, estop_latched=True)
    r1 = P.decode_read(sess.read(), KEY)
    clock[0] += 0.1
    r2 = P.decode_read(sess.read(), KEY)
    assert r1["sc"] != r2["sc"] and r2["estop_latched"] and r2["mac_ok"]
    # The wall-e side goes quiet: the same bytes again, no new counter, so
    # the page does not count it as a fresh status (bleStatusFresh).
    clock[0] += B.HUB_STATUS_FRESH_S + 0.01
    raw = sess.read()
    assert P.decode_read(raw, KEY)["sc"] == r2["sc"]
    assert sess.read() == raw


def test_hub_takes_the_relay_bound_only_for_ble():
    s, hub = _ble_hub()
    hub.open_link(PID, pl.LINK_WIFI, "ws1")
    # BLE without a bound: OLD. With a bound from the future (relay clock
    # ahead): OLD. With a fresh bound plus transit: runs.
    assert hub.handle(PID, pl.LINK_BLE, {"type": "hb", "seq": 1}, now=100.0) == "too_old"
    assert hub.handle(PID, pl.LINK_BLE, {"type": "hb", "seq": 2, "ab": 0.01, "at": 100.5},
                      now=100.0) == "too_old"
    assert hub.handle(PID, pl.LINK_BLE, {"type": "hb", "seq": 3, "ab": 0.1, "at": 99.9},
                      now=100.0) == "hb"
    assert hub.handle(PID, pl.LINK_BLE, {"type": "hb", "seq": 4, "ab": 0.2, "at": 99.9},
                      now=100.0) == "too_old"          # 0.2 + 0.1 transit
    # Wi-Fi ignores ab/at: it has no counter of the hub's ring, so OLD.
    assert hub.handle(PID, pl.LINK_WIFI, {"type": "hb", "seq": 5, "ab": 0.0, "at": 100.0},
                      now=100.0) == "too_old"
    # Serial too.
    hub.open_link(PID, pl.LINK_BT, "bt1")
    assert hub.handle(PID, pl.LINK_BT, {"type": "hb", "seq": 6, "ab": 0.0, "at": 100.0},
                      now=100.0) == "too_old"


@pytest.mark.parametrize("offset,ok", [(None, False), (0.0, True), (-0.5, True),
                                       (0.05, False), (-3.0, False)])
def test_ble_relay_must_share_the_hosts_monotonic_clock(offset, ok):
    """offset: the relay's clock minus the hub's, at the open line."""
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    hub = pl.PhoneLinkHub(s)
    now = time.monotonic()
    c = pl.BtLinkConnection(hub, TOKEN, "relay1", link=pl.LINK_BLE, now_fn=lambda: now,
                            relay_mono=None if offset is None else now + offset)
    out = json.loads(c.start()[0])
    assert (out["type"] == "hello") is ok and c.closed is (not ok)


def test_ble_open_line_carries_the_relay_clock():
    clock = [42.5]
    sess, up = _authed_session(clock)
    ev = json.loads(up.sent[0].decode())
    assert ev == {"ev": "open", "addr": "P", "link": "ble", "mono": 42.5}


# -- 5. fourth review: no device from BlueZ, address-spoof loop ------------------

def test_no_device_option_is_refused_and_counted(caplog):
    assert B.central_key({}) is None
    assert B.central_key({"device": ""}) is None
    assert B.central_key({"device": "unknown"}) is None
    assert B.central_key(None) is None
    assert B.central_key({"device": "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF"}) == \
        "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF"
    br = B.BleBridge(lambda: FakeUp(), start_threads=False)
    with caplog.at_level("ERROR", logger="wall_e_ble"):
        for _ in range(5):
            br.refuse_no_device("write")
        br.refuse_no_device("read")
    assert br.no_device == 6
    assert sum("without a device" in r.getMessage() for r in caplog.records) == 1
    assert br.sessions == {} and br.table._conns == {}
    # The D-Bus glue refuses before the bridge is touched.
    src = open(B.__file__).read()
    assert 'options.get("device", "unknown")' not in src
    assert src.count('raise dbus.exceptions.DBusException("org.bluez.Error.NotAuthorized")') == 2


def test_address_spoof_loop_cannot_keep_the_phone_out():
    """Fourth review: an attacker sends with the phone's address (so the
    same BlueZ device path), fails a handshake, disconnects, again and
    again. Before, each failure put the address on a 5 s cool-down and the
    phone, coming back on that address, was refused for as long as he went
    on. Now the phone's own connection is admitted at once."""
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    path = "/org/bluez/hci0/dev_11_22_33_44_55_66"     # the phone's address
    phone_in = None
    for i in range(100):
        # The attacker's connection, from the phone's address.
        clock[0] = round(clock[0] + 0.05, 3)
        br.on_connected(path)
        br.on_write(path, P.encode_link(secrets.token_bytes(16)))
        assert path in br.sessions
        br.sessions[path].on_line(json.dumps({"type": "error", "error": "unauthorized"}))
        br.on_disconnect(path)
        if i == 10:
            # The phone connects between two attacker rounds.
            clock[0] = round(clock[0] + 0.05, 3)
            br.on_connected(path)
            br.on_write(path, P.encode_link(secrets.token_bytes(16)))
            assert path in br.sessions
            phone_in = clock[0]
            br.on_disconnect(path)
    assert phone_in is not None


# -- 6. final review: a missed BlueZ disconnect ---------------------------------

@pytest.mark.parametrize("reconnect_signal", [True, False])
def test_missed_disconnect_does_not_lock_the_phone_out(reconnect_signal):
    """The phone's connection fails its handshake (or is reaped), BlueZ's
    disconnect signal is lost, the phone reconnects on the same device path.
    Its new LINK must start a fresh slot age: before, the old first_seen
    made it look over 5 s old and the reaper killed it within 0.5 s."""
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    path = "/org/bluez/hci0/dev_11_22_33_44_55_66"
    br.on_connected(path)
    _link(br, path, clock)
    clock[0] = spp.UNAUTH_MAX_S + 0.1
    br.reap()                                    # no answer in time: closed
    assert path not in br.sessions
    # (the disconnect signal never arrives)
    clock[0] = 20.0
    if reconnect_signal:
        br.on_connected(path)                    # Connected=True: a new connection
    br.on_write(path, P.encode_link(secrets.token_bytes(16)))
    assert path in br.sessions
    sess = br.sessions[path]
    for _ in range(4):                           # 2 s of reaper ticks
        clock[0] += 0.5
        br.reap()
    assert path in br.sessions and not sess.closed
    # It authenticates and stays.
    sess.on_line(json.dumps({"type": "auth_ok", "pid": None, "key": "00" * 32}))
    clock[0] += 10.0
    br.reap()
    assert path in br.sessions


def test_connected_signal_on_a_live_session_starts_over():
    clock = [0.0]
    br, ups = _fake_bridge(clock)
    path = "/org/bluez/hci0/dev_11_22_33_44_55_66"
    _link(br, path, clock)
    clock[0] = 1.0
    br.on_connected(path)                        # a disconnect was missed
    assert path not in br.sessions and ups[0].closed
    assert br.first_seen[path] == 1.0 and path not in br.linked
    _link(br, path, clock)
    assert path in br.sessions
