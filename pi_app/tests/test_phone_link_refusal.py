"""A refused Bluetooth link shows the robot's reason on its card (2026-12-18).

Live on 2026-12-18 the robot refused every Bluetooth link (drive token off,
``bt_needs_token``) but the serial card showed the browser's error for the
close ("Link lost: An unknown system error has occurred.") and the BLE card
retried and ended on Chrome's GATT error. These tests run the real serial
and BLE card scripts of the Drive page under node, with fake Web Serial and
Web Bluetooth objects and a virtual clock, and the robot side through the
real relays and the real wall-e listener. Design:
docs/phone_bluetooth_link_design.md sections 3.4, 6.5a, 6.7.
"""

from __future__ import annotations

import json
import os
import shutil
import socket
import subprocess
import tempfile
import threading

import pytest

from pi_app.cli import spp_server as spp
from pi_app.io import ble_link_proto as P
from pi_app.web import phone_link as pl
from pi_app.web.teleop import TeleopSession, _DRIVE_HTML

NODE = shutil.which("node")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")
PID = "0123456789abcdef"

TEXT = {
    "bt_needs_token": "Robot refused: its drive key is switched off",
    "unauthorized": "Robot refused: wrong drive key on this phone",
    "busy": "Robot refused: another phone holds the link",
}


def _pure_src() -> str:
    a = _DRIVE_HTML.index("/* PURE:begin")
    return _DRIVE_HTML[a:_DRIVE_HTML.index("/* PURE:end */")]


def _module(marker: str) -> str:
    i = _DRIVE_HTML.index(marker)
    a = _DRIVE_HTML.rindex("<script>", 0, i) + len("<script>")
    return _DRIVE_HTML[a:_DRIVE_HTML.index("</script>", i)]


# A browser stand-in: DOM elements by id, storage, a virtual clock for
# setTimeout / setInterval / performance.now. run(ms) advances the clock in
# 10 ms steps and lets promises settle between steps.
HARNESS = r"""
var __els = {};
var document = {hidden: false, getElementById: function (id) {
  return __els[id] || (__els[id] = {textContent: '', className: '', disabled: false, _l: {},
    addEventListener: function (t, f) { this._l[t] = f; }});
}};
var window = globalThis;
window.__updateConnected = function () {};
window.__onStatus = function () {};
var __store = {'walle-bt-wanted': '1', 'walle-ble-wanted': '1'};
var localStorage = {getItem: function (k) { return k in __store ? __store[k] : null; },
                    setItem: function (k, v) { __store[k] = String(v); }};
var TOKEN = 'test-token-not-real', PID = '%(pid)s';
var bleSc = null, bleScAt = 0;
var statusAt = {wifi: 0, bt: 0, ble: 0};
var __now = 1000, __timers = [], __tid = 0;
Object.defineProperty(globalThis, 'performance', {value: {now: function () { return __now; }}, configurable: true});
globalThis.setTimeout = function (f, ms) { var id = ++__tid; __timers.push({id: id, at: __now + (ms || 0), f: f}); return id; };
globalThis.clearTimeout = function (id) { __timers = __timers.filter(function (t) { return t.id !== id; }); };
globalThis.setInterval = function (f, ms) {
  var id = ++__tid;
  var t = {id: id, at: __now + ms, f: function () { t.at = __now + ms; __timers.push(t); f(); }};
  __timers.push(t); return id;
};
function linkUp(name) { return statusAt[name] > 0 && performance.now() - statusAt[name] < 1000; }
var __settle = function () { return new Promise(function (r) { setImmediate(r); }); };
async function run(ms) {
  var end = __now + ms;
  while (__now < end) {
    __now += 10;
    var due = __timers.filter(function (t) { return t.at <= __now; });
    __timers = __timers.filter(function (t) { return t.at > __now; });
    for (var i = 0; i < due.length; i++) due[i].f();
    for (var j = 0; j < 4; j++) await __settle();
  }
}
function line(id) { return document.getElementById(id).textContent; }
function tap(id) { document.getElementById(id)._l.click(); }
""" % {"pid": PID}

SERIAL_FAKE = r"""
var __opens = 0, __lines = %(lines)s, __err = %(err)s;
var __port = {
  getInfo: function () { return {bluetoothServiceClassId: '00001101-0000-1000-8000-00805f9b34fb'}; },
  open: function () { __opens++; return Promise.resolve(); },
  close: function () { return Promise.resolve(); },
  get writable() { return {getWriter: function () { return {write: function () { return Promise.resolve(); }, releaseLock: function () {}}; }}; },
  get readable() {
    var parts = __lines.map(function (l) { return new TextEncoder().encode(l + '\n'); }), n = 0;
    return {getReader: function () { return {
      read: function () {
        if (n < parts.length) return Promise.resolve({done: false, value: parts[n++]});
        return __err ? Promise.reject(new Error(__err)) : Promise.resolve({done: true});
      },
      cancel: function () { return Promise.resolve(); }, releaseLock: function () {}}; }};
  }
};
Object.defineProperty(globalThis, 'navigator', {configurable: true, value: {serial: {
  getPorts: function () { return Promise.resolve([__port]); },
  requestPort: function () { return Promise.resolve(__port); }}}});
"""

BLE_FAKE = r"""
var __connects = 0, __answer = %(answer)s, __mailbox = [], __failConnect = false;
var __rx = {
  writeValueWithResponse: function (v) { if (v[0] === 0x10) __mailbox = __answer; return Promise.resolve(); },
  writeValueWithoutResponse: function () { return Promise.resolve(); }
};
var __tx = {readValue: function () { var b = new Uint8Array(__mailbox); return Promise.resolve(new DataView(b.buffer)); }};
var __dev = {name: 'walle', addEventListener: function () {}, removeEventListener: function () {},
  gatt: {connected: false,
    connect: function () { __connects++; __mailbox = [];
      if (__failConnect) return Promise.reject(new Error('GATT operation failed for unknown reason.'));
      this.connected = true;
      return Promise.resolve({getPrimaryService: function () { return Promise.resolve({
        getCharacteristic: function (u) { return Promise.resolve(u.indexOf('5a1e0002') === 0 ? __rx : __tx); }}); }}); },
    disconnect: function () { this.connected = false; }}};
Object.defineProperty(globalThis, 'navigator', {configurable: true, value: {bluetooth: {
  getDevices: function () { return Promise.resolve([__dev]); },
  requestDevice: function () { return Promise.resolve(__dev); }}}});
"""


def run_page(fake: str, module_marker: str, script: str):
    src = (_pure_src() + HARNESS + fake + _module(module_marker) +
           "\n(async function () {" + script + "})().then(function (r) {"
           " process.stdout.write(JSON.stringify(r)); process.exit(0); });\n")
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


def run_serial(lines, err, script):
    fake = SERIAL_FAKE % {"lines": json.dumps(lines), "err": json.dumps(err)}
    return run_page(fake, "var SPP = '00001101", script)


def run_ble(code, script):
    fake = BLE_FAKE % {"answer": json.dumps(list(P.encode_error(code)))}
    return run_page(fake, "/* BLE link (2026-12-17", script)


# -- the page's words ---------------------------------------------------------

@needs_node
def test_refusal_words_and_which_ones_hold():
    src = _pure_src() + "\nprocess.stdout.write(JSON.stringify(" \
        "['bt_needs_token','unauthorized','busy','__proto__','x'].map(btRefusal)));"
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=20)
    r = json.loads(out.stdout)
    assert [x["text"] for x in r[:3]] == [TEXT["bt_needs_token"], TEXT["unauthorized"], TEXT["busy"]]
    assert [x["hold"] for x in r] == [True, True, False, False, False]
    assert r[3]["text"] == r[4]["text"] == "Robot refused the link"


# -- serial: the robot's answer line, then the close ---------------------------

@needs_node
@pytest.mark.parametrize("code", ["bt_needs_token", "unauthorized"])
def test_serial_refusal_shows_the_reason_not_the_close_error_and_stops(code):
    # As live: the refusal line arrives, then the read fails as the robot
    # closes the link.
    r = run_serial(['SRV:HELLO ver=2 sn=x', json.dumps({"type": "error", "error": code})],
                   "An unknown system error has occurred.",
                   "await run(30000); return {line: line('m-bt-line'), opens: __opens,"
                   " btn: document.getElementById('m-bt-btn').textContent,"
                   " wanted: localStorage.getItem('walle-bt-wanted')};")
    assert r["line"] == TEXT[code] + ". Tap CONNECT BLUETOOTH to try again."
    assert r["opens"] == 1                       # no retry storm
    assert r["btn"] == "CONNECT BLUETOOTH" and r["wanted"] == "0"


@needs_node
def test_serial_busy_shows_the_reason_and_retries():
    r = run_serial([json.dumps({"type": "error", "error": "busy"})],
                   "An unknown system error has occurred.",
                   "await run(1000); var l = line('m-bt-line'); await run(9000);"
                   " return {line: l, opens: __opens};")
    assert r["line"] == TEXT["busy"] + ". Retrying every 3 s."
    assert r["opens"] >= 3


@needs_node
def test_serial_radio_fault_keeps_its_error_and_retries():
    r = run_serial([], "An unknown system error has occurred.",
                   "await run(1000); var l = line('m-bt-line'); await run(9000);"
                   " return {line: l, opens: __opens};")
    assert r["line"] == "Link lost: An unknown system error has occurred."
    assert r["opens"] >= 3


# -- BLE: the refusal in the mailbox --------------------------------------------

@needs_node
@pytest.mark.parametrize("code", ["bt_needs_token", "unauthorized"])
def test_ble_refusal_retries_slowly_and_disconnect_stops_it(code):
    # A faked refusal must not switch BLE off: slow retries, never a stop,
    # and never a storm. DISCONNECT BLE stays available and ends them.
    r = run_ble(code,
                "await run(60000); var a = {line: line('m-ble-line'), n: __connects,"
                " btn: document.getElementById('m-ble-btn').textContent,"
                " wanted: localStorage.getItem('walle-ble-wanted')};"
                " tap('m-ble-btn'); var n0 = __connects; await run(120000);"
                " a.after_off = __connects - n0; a.wanted_off = localStorage.getItem('walle-ble-wanted');"
                " a.btn_off = document.getElementById('m-ble-btn').textContent; return a;")
    assert r["line"] == TEXT[code] + ". Trying again every 30 s."
    assert 2 <= r["n"] <= 3                      # load, then one per 30 s
    assert r["btn"] == "DISCONNECT BLE" and r["wanted"] == "1"
    assert r["after_off"] == 0 and r["wanted_off"] == "0"
    assert r["btn_off"] == "CONNECT BLE"


@needs_node
def test_ble_radio_errors_do_not_replace_the_refusal_until_an_attempt_gets_past_it():
    hello = json.dumps(list(P.encode_hello("ab" * 16)))
    r = run_ble("bt_needs_token",
                "await run(1000); __failConnect = true; await run(65000);"
                " var a = {line: line('m-ble-line'), n: __connects};"
                " __failConnect = false; __answer = %s; await run(31000);"
                " a.line2 = line('m-ble-line'); return a;" % hello)
    assert r["line"] == TEXT["bt_needs_token"] + ". Trying again every 30 s."
    assert r["n"] <= 4
    assert not r["line2"].startswith("Robot refused")   # the robot took the link


@needs_node
def test_ble_busy_shows_the_reason_and_retries_with_backoff():
    r = run_ble("busy", "await run(400); var l = line('m-ble-line'); await run(30000);"
                        " return {line: l, n: __connects};")
    assert r["line"] == TEXT["busy"] + ". Retrying."
    assert r["n"] >= 5


# -- the robot side: the refusal is sent, then the session ends -----------------

def _relay_to_listener(token, first=b'{"type":"link","v":1}\n', bonded=False, peer_uid=None):
    """phone socket <-> spp.relay_client <-> real BtLinkListener._serve."""
    s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
    listener = pl.BtLinkListener(pl.PhoneLinkHub(s), token, lambda pid, link: {})
    d = tempfile.mkdtemp(prefix="w", dir="/tmp")
    addr = os.path.join(d, "s")
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(addr)
    srv.listen(1)
    phone, robot_side = socket.socketpair()
    t = threading.Thread(target=spp.relay_client, args=(robot_side, ("AA:BB", 1), first),
                         kwargs={"addr": addr, "bonded": bonded}, daemon=True)
    t.start()
    up, _ = srv.accept()
    threading.Thread(target=listener._serve, args=(up, "relay1"),
                     kwargs={"peer_uid": peer_uid}, daemon=True).start()
    phone.settimeout(5.0)

    def cleanup():
        phone.close(); srv.close(); os.unlink(addr); os.rmdir(d)
    return phone, t, cleanup


def _read_to_eof(sock):
    got = b""
    while True:
        chunk = sock.recv(4096)
        if not chunk:
            return got
        got += chunk


# Serial since 2026-12-19: the bond is the gate, not the drive key. These two
# tests used to pin the key refusals over serial (bt_needs_token,
# unauthorized); serial now refuses an unbonded peer with not_paired,
# whatever the key, and takes a bonded one without a key.

@pytest.mark.parametrize("token", ["", "test-token-not-real"])
def test_serial_relay_delivers_not_paired_then_closes(token):
    phone, t, cleanup = _relay_to_listener(token)
    try:
        got = _read_to_eof(phone)          # EOF: the session ended
        assert [json.loads(x) for x in got.splitlines()] == \
            [{"type": "error", "error": "not_paired"}]
        t.join(timeout=3.0)
        assert not t.is_alive()
    finally:
        cleanup()


@pytest.mark.parametrize("token", ["", "test-token-not-real"])
def test_serial_relay_bonded_phone_gets_in_without_a_key(token):
    phone, t, cleanup = _relay_to_listener(token, bonded=True, peer_uid=0)
    try:
        f = phone.makefile("rb")
        assert json.loads(f.readline())["type"] == "hello"
        phone.sendall((json.dumps({"type": "auth", "pid": PID}) + "\n").encode())
        assert json.loads(f.readline()) == {"type": "auth_ok", "pid": PID}
    finally:
        cleanup()


def test_serial_bonded_claim_from_a_non_root_relay_is_refused():
    phone, t, cleanup = _relay_to_listener("", bonded=True, peer_uid=1000)
    try:
        got = _read_to_eof(phone)
        assert [json.loads(x) for x in got.splitlines()] == \
            [{"type": "error", "error": "not_paired"}]
    finally:
        cleanup()


def test_page_maps_every_ble_error_packet():
    # The page's parser (bleParseRead) and the relay's packet agree for each code.
    for code in TEXT:
        pkt = P.encode_error(code)
        assert len(pkt) == 2 and pkt[0] == 0x83
        assert "%d: '%s'" % (pkt[1], code) in _DRIVE_HTML


@needs_node
def test_ble_old_refusal_gives_way_to_the_real_fault_and_the_normal_backoff():
    # Refused once, then the robot is unreachable (GATT errors): after two
    # tries without a fresh refusal the card shows the real fault and the
    # retries go back to the normal backoff (at most 5 s apart).
    r = run_ble("bt_needs_token",
                "await run(1000); __failConnect = true; await run(95000);"
                " var a = {line: line('m-ble-line')}; var n0 = __connects;"
                " await run(20000); a.in20s = __connects - n0; return a;")
    assert r["line"] == "Connect failed: GATT operation failed for unknown reason."
    assert r["in20s"] >= 4


@needs_node
def test_ble_refusal_on_every_try_keeps_its_text_for_five_minutes():
    r = run_ble("bt_needs_token",
                "var seen = []; for (var i = 0; i < 30; i++) { await run(10000);"
                " seen.push(line('m-ble-line')); } return {seen: seen, n: __connects};")
    want = TEXT["bt_needs_token"] + ". Trying again every 30 s."
    assert set(r["seen"]) == {want}
    assert 10 <= r["n"] <= 12                    # one try per 30 s, no storm
