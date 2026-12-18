"""SPP server relay of the Drive page's Bluetooth link (2026-12-17).

The relay forwards a JSON-speaking RFCOMM client byte for byte to the wall-e
process (pi_app/web/phone_link.py) and never writes the command file.
"""

from __future__ import annotations

import json
import os
import socket
import tempfile
import threading

from pi_app.cli import spp_server as spp


def test_relay_on_by_default_and_switchable(monkeypatch):
    monkeypatch.delenv(spp.SPP_RELAY_ENV_VAR, raising=False)
    assert spp.relay_enabled()
    monkeypatch.setenv(spp.SPP_RELAY_ENV_VAR, "0")
    assert not spp.relay_enabled()


def test_relay_line_detection():
    assert spp.is_relay_line('{"type":"link","v":1}')
    assert spp.is_relay_line('  {"type":"hb"}')
    assert not spp.is_relay_line("CMD2:1;2;3;4;x;y")
    assert not spp.is_relay_line("V1:0.1;0.1;1")
    assert not spp.is_relay_line("PING")


def test_relay_open_line_names_the_peer():
    d = json.loads(spp.relay_open_line(("AA:BB:CC:DD:EE:FF", 1)))
    assert d == {"ev": "open", "addr": "AA:BB:CC:DD:EE:FF"}


def test_relay_address_matches_the_listener():
    from pi_app.web import phone_link
    assert spp.PHONE_LINK_ADDR == phone_link.BT_LINK_ADDR


def test_relay_pumps_both_ways_and_writes_no_command_file(monkeypatch, tmp_path):
    monkeypatch.setenv(spp.SPP_CONTROL_ENV_VAR, "1")   # even with the old gate on
    shared = tmp_path / "cmd.json"
    monkeypatch.setattr(spp, "SHARED_OVERRIDE_PATH", str(shared))
    d = tempfile.mkdtemp(prefix="w", dir="/tmp")
    addr = os.path.join(d, "s")
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(addr)
    srv.listen(1)
    phone, robot_side = socket.socketpair()
    t = threading.Thread(target=spp.relay_client,
                         args=(robot_side, ("AA:BB", 1), b'{"type":"link","v":1}\n'),
                         kwargs={"addr": addr}, daemon=True)
    t.start()
    up, _ = srv.accept()
    up.settimeout(2.0)
    f = up.makefile("rb")
    assert json.loads(f.readline()) == {"ev": "open", "addr": "AA:BB"}
    assert json.loads(f.readline()) == {"type": "link", "v": 1}
    phone.sendall(b'{"type":"hb","pid":"0123456789abcdef","seq":1}\n')
    assert json.loads(f.readline())["type"] == "hb"
    up.sendall(b'{"type":"hello","nonce":"00"}\n')
    phone.settimeout(2.0)
    assert b"hello" in phone.recv(1024)
    phone.close()
    t.join(timeout=3.0)
    assert not t.is_alive()
    assert not shared.exists()
    up.close(); srv.close()
    os.unlink(addr); os.rmdir(d)


def test_relay_without_listener_just_returns():
    phone, robot_side = socket.socketpair()
    spp.relay_client(robot_side, ("AA", 1), b"{}\n", addr="/tmp/does-not-exist-sock")
    phone.close(); robot_side.close()
