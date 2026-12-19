"""Drive key on everywhere (2026-12-19).

The /drive page shell loads without the key (a home-screen app opens plain
/drive and cannot send it); everything that reads state or acts still needs
it. The page asks for the key once per page load, drops a refused key, and
offers a button after that. Tests use a fixed fake key and a tmp token path:
no real key is read or written.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import types

import pytest

from pi_app.web.teleop import TeleopSession, _DRIVE_HTML

KEY = "T0K"
NODE = shutil.which("node")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")

POST_ROUTES = [
    ("/api/teleop/session/arm", {"hold_ms": 600}),
    ("/api/teleop/session/disarm", {}),
    ("/api/teleop/session/estop", {}),
    ("/api/teleop/session/clear_estop", {}),
    ("/api/teleop/session/speed", {"level": "low"}),
    ("/api/teleop/session/drive", {"left": 0.0, "right": 0.0}),
]
GET_ROUTES = ["/api/teleop/session/status", "/api/teleop/camera/frame"]


def _sink(left, right):
    pass


class _FakeSock:
    """Stands in for flask_sock.Sock: keeps the WebSocket handlers."""
    last = None

    def __init__(self, app):
        self.routes = {}
        _FakeSock.last = self

    def route(self, path):
        def deco(fn):
            self.routes[path] = fn
            return fn
        return deco


class _FakeWs:
    def __init__(self):
        self.sent = []
        self.closed = False

    def send(self, data):
        self.sent.append(json.loads(data))

    def receive(self):
        return None   # the phone closes at once

    def close(self):
        self.closed = True


def _app(tmp_path, monkeypatch, token=KEY, env_off=False):
    from flask import Flask
    from pi_app.web.teleop import register_teleop
    mod = types.ModuleType("flask_sock")
    mod.Sock = _FakeSock
    monkeypatch.setitem(sys.modules, "flask_sock", mod)
    if env_off:
        monkeypatch.setenv("WALL_E_TELEOP_TOKEN", "")
    app = Flask(__name__)
    s = TeleopSession(command_sink=_sink, require_rc_arm=False)
    register_teleop(app, s, token=token, token_path=str(tmp_path / "tok"),
                    frame_source=lambda: b"\xff\xd8jpeg\xff\xd9")
    return app, _FakeSock.last


# -- server -----------------------------------------------------------------

def test_page_shell_loads_without_the_key(tmp_path, monkeypatch):
    app, _ = _app(tmp_path, monkeypatch)
    r = app.test_client().get("/drive")
    assert r.status_code == 200
    body = r.get_data(as_text=True)
    assert body == _DRIVE_HTML          # the fixed shell, nothing per robot
    assert KEY not in body


def test_rest_routes_still_refuse_without_the_key(tmp_path, monkeypatch):
    app, _ = _app(tmp_path, monkeypatch)
    c = app.test_client()
    for url, body in POST_ROUTES:
        assert c.post(url, json=body).status_code == 401, url
        assert c.post(url + "?token=wrong", json=body).status_code == 401, url
    for url in GET_ROUTES:
        assert c.get(url).status_code == 401, url
        assert c.get(url, headers={"X-Teleop-Token": "wrong"}).status_code == 401, url


def test_rest_routes_accept_the_key(tmp_path, monkeypatch):
    app, _ = _app(tmp_path, monkeypatch)
    c = app.test_client()
    for url, body in POST_ROUTES:
        assert c.post(url + "?token=" + KEY, json=body).status_code != 401, url
    for url in GET_ROUTES:
        assert c.get(url + "?token=" + KEY).status_code == 200, url
        assert c.get(url, headers={"X-Teleop-Token": KEY}).status_code == 200, url


@pytest.mark.parametrize("path", ["/ws/drive", "/ws/camera"])
def test_websockets_refuse_without_the_key(tmp_path, monkeypatch, path):
    app, sock = _app(tmp_path, monkeypatch)
    for q in ("", "?token=wrong"):
        ws = _FakeWs()
        with app.test_request_context(path + q):
            sock.routes[path](ws)
        assert ws.sent == [{"type": "error", "error": "unauthorized"}]
        assert ws.closed


def test_drive_websocket_accepts_the_key(tmp_path, monkeypatch):
    app, sock = _app(tmp_path, monkeypatch)
    ws = _FakeWs()
    with app.test_request_context("/ws/drive?token=" + KEY):
        sock.routes["/ws/drive"](ws)
    assert ws.sent[0]["type"] == "hello"
    assert not any(m.get("type") == "error" for m in ws.sent)


def test_auth_off_changes_nothing(tmp_path, monkeypatch):
    app, sock = _app(tmp_path, monkeypatch, token="", env_off=True)
    c = app.test_client()
    assert c.get("/drive").status_code == 200
    for url in GET_ROUTES:
        assert c.get(url).status_code == 200, url
    ws = _FakeWs()
    with app.test_request_context("/ws/drive"):
        sock.routes["/ws/drive"](ws)
    assert ws.sent[0]["type"] == "hello"


def test_run_main_switches_the_key_off_again():
    # Kevin, 2026-12-19 afternoon: the Wi-Fi drive key goes back OFF (it was
    # on for one morning); Bluetooth serial is gated by pairing instead.
    from pathlib import Path
    text = (Path(__file__).resolve().parents[2] / "run_main.sh").read_text()
    assert '\nexport WALL_E_TELEOP_TOKEN=""\n' in text
    assert "Kevin, 2026-12-19" in text


# -- page logic (node) ------------------------------------------------------

def _pure_src() -> str:
    a = _DRIVE_HTML.index("/* PURE:begin")
    return _DRIVE_HTML[a:_DRIVE_HTML.index("/* PURE:end */")]


JS_STORE = r"""
function mkStore(v) {
  var s = {v: v, sets: [], dels: 0};
  s.get = function () { return s.v; };
  s.set = function (x) { s.v = x; s.sets.push(x); };
  s.del = function () { s.v = null; s.dels++; };
  return s;
}
function mkAsk(answers) {
  var a = {asked: [], answers: answers.slice()};
  a.fn = function (msg) { a.asked.push(msg); return a.answers.length ? a.answers.shift() : null; };
  return a;
}
"""


def run_js(body: str):
    src = _pure_src() + JS_STORE + "\nconst __r = (function(){" + body + "})();\n" \
        "process.stdout.write(JSON.stringify(__r));\n"
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=20)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


@needs_node
def test_kept_key_is_used_without_asking():
    r = run_js("var s = mkStore('abc'), a = mkAsk([]);"
               "var k = driveKeyStart(null, s, a.fn);"
               "return [k.key, k.asked, a.asked.length];")
    assert r == ["abc", False, 0]


@needs_node
def test_first_start_asks_once_and_keeps_the_key():
    r = run_js("var s = mkStore(null), a = mkAsk([' abc ']);"
               "var k = driveKeyStart(null, s, a.fn);"
               "return [k.key, k.asked, a.asked.length, s.v];")
    assert r == ["abc", True, 1, "abc"]


@needs_node
def test_blank_url_key_is_not_kept():
    r = run_js("var s = mkStore('old'), a = mkAsk([]);"
               "var k = driveKeyStart('', s, a.fn);"
               "return [k.key, s.sets.length, a.asked.length];")
    assert r == ["", 0, 0]


@needs_node
def test_refusal_drops_the_key_and_asks_once_with_a_reason():
    r = run_js("var s = mkStore('bad'), a = mkAsk(['good']);"
               "var act = driveKeyRefused('bad', false, s, a.fn);"
               "return [act, s.v, s.dels, a.asked];")
    assert r[0] == "reload"
    assert r[1] == "good" and r[2] == 1
    assert len(r[3]) == 1 and r[3][0].startswith("Wrong drive key")
    assert "token" not in r[3][0].lower()


@needs_node
def test_refusal_of_a_missing_key_says_so():
    r = run_js("var s = mkStore(''), a = mkAsk([null]);"
               "var act = driveKeyRefused('', false, s, a.fn);"
               "return [act, a.asked[0]];")
    assert r[0] == "manual"
    assert r[1].startswith("This robot needs its drive key")


@needs_node
def test_blank_answer_after_a_refusal_is_not_kept():
    r = run_js("var out = [];"
               "['', '   ', null].forEach(function (ans) {"
               "  var s = mkStore('bad'), a = mkAsk([ans]);"
               "  out.push([driveKeyRefused('bad', false, s, a.fn), s.v, s.sets.length]); });"
               "return out;")
    assert r == [["manual", None, 0]] * 3


@needs_node
def test_no_second_automatic_prompt_in_one_page_load():
    # The first-start prompt was the one: a refusal then only offers the button.
    r = run_js("var s = mkStore(null), a = mkAsk(['wrong']);"
               "var k = driveKeyStart(null, s, a.fn);"
               "var act = driveKeyRefused(k.key, k.asked, s, a.fn);"
               "return [act, a.asked.length, s.v];")
    assert r == ["manual", 1, None]


@needs_node
def test_button_entry_keeps_a_key_and_ignores_blank():
    r = run_js("var s = mkStore(null), a = mkAsk(['', 'good']);"
               "var first = driveKeyEnter(s, a.fn);"
               "var v1 = s.v;"
               "var second = driveKeyEnter(s, a.fn);"
               "return [first, v1, second, s.v];")
    assert r == [False, None, True, "good"]


def test_page_wires_the_refusal_and_the_button():
    h = _DRIVE_HTML
    assert "if (m.type === 'error') { onKeyRefused(); return; }" in h
    assert 'id="ov-key">ENTER DRIVE KEY</button>' in h
    assert "driveKeyEnter(KEY_STORE, askKey)" in h
    # A new key reloads plain /drive, so an old ?token= in the URL cannot win.
    assert "location.replace(location.pathname)" in h
    assert "Teleop token" not in h
