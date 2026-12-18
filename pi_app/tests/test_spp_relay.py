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


# -- 2026-12-17 review: slots, eviction, auth mark, sendall ------------------

def test_conn_table_outsider_cannot_hold_the_phone_out():
    t = spp.ConnTable()
    assert t.admit("x1", 0.0) == (True, [])
    assert t.admit("x2", 0.1) == (True, [])
    # The phone connects: the oldest unauthenticated connection that is at
    # least MIN_EVICT_AGE_S old goes.
    ok, ev = t.admit("phone", 1.2)
    assert ok and ev == ["x1"]
    t.mark_authed("phone")
    # The outsider reconnects again and again: only his own connections go.
    for i in range(20):
        ok, ev = t.admit("y%d" % i, 1.0 + i)
        assert ok and "phone" not in ev
    assert "phone" not in t.expired(100.0)


def test_conn_table_unauthenticated_lifetime():
    t = spp.ConnTable()
    t.admit("a", 0.0)
    t.admit("b", 0.0)
    t.mark_authed("b")
    assert t.expired(spp.UNAUTH_MAX_S - 0.1) == []
    assert t.expired(spp.UNAUTH_MAX_S + 0.1) == ["a"]


def test_conn_table_bench_mode_has_no_lifetime():
    t = spp.ConnTable(unauth_max_s=None)
    t.admit("a", 0.0)
    assert t.expired(1e6) == []


def test_conn_table_full_of_authenticated_phones_refuses():
    t = spp.ConnTable()
    for k in ("p1", "p2", "p3"):
        assert t.admit(k, 0.0)[0]
        t.mark_authed(k)
    assert t.admit("x", 1.0) == (False, [])


def test_conn_table_one_slot_only_authenticated_can_hold():
    t = spp.ConnTable()
    for i in range(10):
        t.admit("u%d" % i, float(i))
    unauth = [k for k, v in t._conns.items() if not v[1]]
    assert len(unauth) == spp.MAX_UNAUTH < spp.MAX_CLIENTS


def test_conn_table_outsiders_cannot_evict_a_phone_in_its_handshake():
    """Second review: two outsider connections opened while the phone runs
    its handshake used to evict it as the oldest unauthenticated one; a loop
    repeated that for ever. Now a connection younger than MIN_EVICT_AGE_S is
    never evicted, and the outsider is refused instead."""
    assert spp.MIN_EVICT_AGE_S == 1.0
    t = spp.ConnTable()
    now = 0.0
    attempts = 0
    # The outsider loops: a new connection every 50 ms, for 5 rounds of a
    # phone that needs 400 ms to authenticate.
    for rnd in range(5):
        phone = "phone%d" % rnd
        ok, ev = t.admit(phone, now)
        if not ok:
            # Both unauthenticated slots held by young outsiders: the page
            # retries after 0.5 s; by then they are evictable.
            now += 0.5
            ok, ev = t.admit(phone, now)
        assert ok, rnd
        t_auth = now + 0.4
        while now < t_auth:
            now += 0.05
            attempts += 1
            ok2, ev2 = t.admit("x%d" % attempts, now)
            assert phone not in ev2
        t.mark_authed(phone)
        t.remove(phone)   # the page reloads: the next round starts over
    assert attempts > 30


def test_conn_table_refusal_evicts_nothing():
    t = spp.ConnTable()
    t.admit("a", 0.0)
    t.admit("b", 0.5)
    assert t.admit("c", 0.6) == (False, [])
    assert set(t._conns) == {"a", "b"}
    assert t.admit("c", 1.1) == (True, ["a"])


def test_conn_table_has_no_address_cool_down():
    """Fourth review: the round-3 address cool-down is gone (it replaced
    test_conn_table_failed_address_cools_down). An attacker who uses the
    phone's address and fails handshakes in a loop must not keep the phone
    out: admission never looks at an address."""
    t = spp.ConnTable()
    assert not hasattr(t, "penalize") and not hasattr(t, "cooling")
    now = 0.0
    phone_in = None
    for i in range(200):
        # Attacker: a connection "from the phone's address", a failed
        # handshake (the wall-e side closes it), again.
        ok, ev = t.admit("atk%d" % i, now)
        t.remove("atk%d" % i)
        now += 0.05
        if i == 20:
            ok, ev = t.admit("phone", now)
            assert ok
            phone_in = now
            t.mark_authed("phone")
    assert phone_in is not None and "phone" in t._conns


def test_conn_table_age_counts_from_the_transport_connection():
    t = spp.ConnTable()
    t.admit("x1", 5.0, opened=0.0)          # connected at 0, admitted at 5
    t.admit("x2", 5.0, opened=0.0)
    ok, ev = t.admit("phone", 5.1)
    assert ok and ev == ["x1"]


class _ChoppySock:
    """send() takes at most 3 bytes, like a congested RFCOMM socket."""

    def __init__(self, peer):
        self.peer = peer

    def send(self, data):
        return self.peer.send(data[:3])

    def sendall(self, data):
        self.peer.sendall(data)

    def recv(self, n):
        return self.peer.recv(n)

    def shutdown(self, how):
        self.peer.shutdown(how)


def test_relay_down_pump_delivers_everything_and_marks_auth():
    d = tempfile.mkdtemp(prefix="w", dir="/tmp")
    addr = os.path.join(d, "s")
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(addr)
    srv.listen(1)
    phone, robot_side = socket.socketpair()
    authed = []
    t = threading.Thread(target=spp.relay_client,
                         args=(_ChoppySock(robot_side), ("AA", 1), b'{"type":"link"}\n'),
                         kwargs={"addr": addr, "on_auth": lambda: authed.append(1)},
                         daemon=True)
    t.start()
    up, _ = srv.accept()
    big = (json.dumps({"type": "auth_ok", "pid": "x"}) + "\n" + "{" + "a" * 5000 + "}\n").encode()
    up.sendall(big)
    phone.settimeout(2.0)
    got = b""
    while len(got) < len(big):
        got += phone.recv(65536)
    assert got == big
    assert authed
    phone.close()
    t.join(timeout=3.0)
    up.close(); srv.close()
    os.unlink(addr); os.rmdir(d)
