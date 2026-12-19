#!/usr/bin/env python3
import os
import signal
import socket
import sys
import json
import time
from pathlib import Path
from typing import Optional

# NOTE: ``import bluetooth`` (pybluez) is deliberately deferred into
# ``run_server()`` so this module stays importable on dev/CI hosts without
# pybluez. That lets the control-output gate below (and its tests) be exercised
# without a Bluetooth stack.

try:
    from pi_app.io.bt_proto import parse_cmd2, accept_cmd2, parse_v1, floats_to_bytes
    from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_OUTPUT, MIN_OUTPUT
    from pi_app.app import phone_override as _phone_override
    from pi_app.io import bt_pairing as _pairing
except ModuleNotFoundError:
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from pi_app.io.bt_proto import parse_cmd2, accept_cmd2, parse_v1, floats_to_bytes  # type: ignore
    from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_OUTPUT, MIN_OUTPUT  # type: ignore
    from pi_app.app import phone_override as _phone_override  # type: ignore
    from pi_app.io import bt_pairing as _pairing  # type: ignore

SPP_UUID = "00001101-0000-1000-8000-00805F9B34FB"

# Shared override file that ``pi_app/app/main.py`` polls on a 600 ms freshness
# window and feeds straight into ``controller.process(bt_override_bytes=...)``
# (main.py:435,527 -> controller.py:827). Writing here is equivalent to
# commanding the tracks whenever RC has the robot armed.
SHARED_OVERRIDE_PATH = "/tmp/wall_e_bt_latest.json"

# Opt-in gate for the SPP -> motor-override channel. Default OFF.
#
# With the gate OFF (the default) the SPP server still accepts connections and
# parses / ACKs / logs commands for bench diagnostics, but it does NOT write the
# shared override file — so Bluetooth SPP data cannot reach
# ``controller.process`` or the motors. This retires the historical
# "uncoordinated third writer" of the override file: the RC transmitter (via the
# Arduino, the safety authority) and the session-gated web teleop
# (``pi_app/web/teleop.py`` — arming ceremony, latched e-stop, 250 ms deadman,
# speed cap, stale guard) remain the only two writers that can command motion.
#
# Set ``WALL_E_SPP_CONTROL_ENABLED=1`` to re-enable the legacy Android/BT
# bench-drive path. That path bypasses the entire web-teleop session-safety
# layer and is gated only by RC arming + the 600 ms file-freshness fallback, so
# enable it only for supervised bench testing.
SPP_CONTROL_ENV_VAR = "WALL_E_SPP_CONTROL_ENABLED"
_TRUTHY = {"1", "true", "yes", "on"}


def control_output_enabled() -> bool:
    """Return True only if the SPP -> motor-override channel is explicitly enabled."""
    return os.environ.get(SPP_CONTROL_ENV_VAR, "").strip().lower() in _TRUTHY


def write_control_override(left_byte: int, right_byte: int, *,
                           path: str = SHARED_OVERRIDE_PATH,
                           now=time.time,
                           now_mono=time.monotonic) -> bool:
    """Write the shared motor-override file consumed by ``main.py``.

    Returns ``True`` if the file was written. Returns ``False`` — writing
    nothing — when the SPP control channel is disabled (the default), which is
    the mechanism that keeps Bluetooth SPP data from reaching the motors. Write
    errors are swallowed and reported as ``False``.
    """
    if not control_output_enabled():
        return False
    try:
        # Atomic replace (phone_override.atomic_write_json): the main loop
        # must never read a half-written file.
        _phone_override.atomic_write_json(path, {
                "left_byte": int(left_byte),
                "right_byte": int(right_byte),
                # main.py judges freshness on the monotonic stamp and the
                # boot ID (pi_app/app/phone_override.py); the epoch is for
                # people.
                "last_update_mono_s": now_mono(),
                "boot_id": _phone_override.BOOT_ID,
                "last_update_epoch_s": now(),
            })
        return True
    except Exception as e:
        print(f"Error writing shared file: {e}", flush=True)
        return False


def ints_to_bytes(left_i: int, right_i: int):
    DEAD_BAND_INT = 20
    TOP_SNAP_INT = 950

    def map_one(v: int) -> int:
        if v < -1000: v = -1000
        if v > 1000: v = 1000
        if v >= TOP_SNAP_INT: return MAX_OUTPUT
        if v <= -TOP_SNAP_INT: return MIN_OUTPUT
        if -DEAD_BAND_INT <= v <= DEAD_BAND_INT: return CENTER_OUTPUT_VALUE
        if v > 0:
            upper_span = MAX_OUTPUT - CENTER_OUTPUT_VALUE
            mapped = CENTER_OUTPUT_VALUE + int(round((v / 1000.0) * upper_span))
        else:
            lower_span = CENTER_OUTPUT_VALUE
            mapped = CENTER_OUTPUT_VALUE - int(round((abs(v) / 1000.0) * lower_span))
        return max(MIN_OUTPUT, min(MAX_OUTPUT, mapped))

    return map_one(left_i), map_one(right_i)


# Relay of the Drive page's Bluetooth link (2026-12-17,
# docs/phone_bluetooth_link_design.md). A connection whose first line is
# JSON (``{...}``) is the Drive page over Web Serial. This server does not
# parse or judge it: it forwards the bytes both ways to the wall-e process
# (``pi_app/web/phone_link.py``), which runs the handshake and feeds the one
# drive session. Since 2026-12-19 a connection gets here only from a bonded
# phone over an encrypted link (``gate_connection``); the open line then says
# ``"bonded": true`` and the wall-e side needs no key (section 9 of the
# design). Nothing from this path touches the command file.
# Set WALL_E_SPP_RELAY_ENABLED=0 to turn the relay off.
SPP_RELAY_ENV_VAR = "WALL_E_SPP_RELAY_ENABLED"
PHONE_LINK_ADDR = "\0wall_e_phone_link"   # phone_link.BT_LINK_ADDR
# Connection slots (2026-12-17 review). Anyone in radio range can pair and
# connect, so an unauthenticated connection must never keep the phone out:
#   * at most MAX_CLIENTS connections in all;
#   * at most MAX_UNAUTH of them unauthenticated, so one slot can only ever
#     be held by a connection that passed the token handshake;
#   * a new connection evicts the OLDEST unauthenticated one when it would
#     break either limit (never an authenticated one);
#   * an unauthenticated connection lives at most UNAUTH_MAX_S (the wall-e
#     side's 3 s handshake limit plus margin for the relay set-up). This
#     covers the old line protocol too, unless WALL_E_SPP_CONTROL_ENABLED is
#     set for a supervised bench test.
#   * (second review, 2026-12-17) a connection younger than MIN_EVICT_AGE_S
#     is never evicted: it may be the real phone in its handshake (a few
#     hundred ms). A newcomer that finds every unauthenticated slot held by
#     such young connections is refused; the page retries. Before this, two
#     outsider connections opened during the phone's handshake evicted it as
#     the oldest unauthenticated one, and a loop could repeat that for ever.
# An outsider who reconnects in a loop can still delay the phone by up to
# MIN_EVICT_AGE_S per attempt, as radio jamming can; he cannot hold it out.
MAX_CLIENTS = 3
MAX_UNAUTH = 2
UNAUTH_MAX_S = 5.0
MIN_EVICT_AGE_S = 1.0
# An age always counts from the transport connection (the RFCOMM accept
# here; the BLE connection in ble_server.py), never from a later message on
# it. A connection whose handshake failed (bad answer, or no answer in time)
# is closed by the wall-e side.
# Fourth review (2026-12-17): the address cool-down of round 3 is gone. An
# attacker can send with the phone's Bluetooth address and fail a handshake
# on purpose; the cool-down then kept the PHONE out, for as long as he
# repeated it. No rule here depends on an address. Cycling fresh
# connections to hold the unauthenticated slots stays possible; it is
# equivalent to jamming (docs/phone_bluetooth_link_design.md 6.4).


class ConnTable:
    """Who holds a slot, and who must go. Pure bookkeeping, thread-safe."""

    def __init__(self, *, max_total: int = MAX_CLIENTS, max_unauth: int = MAX_UNAUTH,
                 unauth_max_s: Optional[float] = UNAUTH_MAX_S,
                 min_evict_age_s: float = MIN_EVICT_AGE_S) -> None:
        import threading
        self._lock = threading.Lock()
        self._max_total = max_total
        self._max_unauth = max_unauth
        self._unauth_max_s = unauth_max_s
        self._min_evict_age_s = min_evict_age_s
        self._conns = {}   # key -> [opened, authed]

    def admit(self, key, now: float, *, opened: Optional[float] = None):
        """Return ``(admitted, keys_to_evict)`` for a new connection.

        ``opened`` is when the transport connection was made (default now):
        the age that protects a young connection counts from there. Evicts
        the oldest
        unauthenticated connections that are at least ``min_evict_age_s``
        old, as far as the limits need. When that is not enough the
        newcomer is refused and nothing is evicted.
        """
        opened = now if opened is None else min(opened, now)
        with self._lock:
            unauth = sorted((v[0], k) for k, v in self._conns.items()
                            if not v[1] and now - v[0] >= self._min_evict_age_s)
            n_unauth = sum(1 for v in self._conns.values() if not v[1])
            total = len(self._conns)
            evict = []
            while unauth and (n_unauth + 1 > self._max_unauth
                              or total + 1 > self._max_total):
                _, k = unauth.pop(0)
                evict.append(k)
                n_unauth -= 1
                total -= 1
            if n_unauth + 1 > self._max_unauth or total + 1 > self._max_total:
                return False, []   # slots held by phones or young handshakes
            for k in evict:
                del self._conns[k]
            self._conns[key] = [opened, False]
            return True, evict

    def mark_authed(self, key) -> None:
        with self._lock:
            if key in self._conns:
                self._conns[key][1] = True

    def remove(self, key) -> None:
        with self._lock:
            self._conns.pop(key, None)

    def expired(self, now: float):
        if self._unauth_max_s is None:
            return []
        with self._lock:
            return [k for k, v in self._conns.items()
                    if not v[1] and now - v[0] > self._unauth_max_s]


AUTH_OK_MARK = b'"auth_ok"'   # the wall-e side's handshake answer to the phone
AUTH_FAIL_MARK = b'"unauthorized"'   # its refusal


def relay_enabled() -> bool:
    return os.environ.get(SPP_RELAY_ENV_VAR, "1").strip().lower() in _TRUTHY


def is_relay_line(line: str) -> bool:
    return line.lstrip().startswith("{")


def relay_open_line(client_info, bonded: bool = False) -> bytes:
    """First line to the wall-e process. ``bonded`` only when
    ``PairingWindow.check_peer`` passed for this connection (2026-12-19):
    the wall-e side then takes the serial link without a key."""
    addr = client_info[0] if isinstance(client_info, (tuple, list)) and client_info else client_info
    ev = {"ev": "open", "addr": str(addr)}
    if bonded is True:
        ev["bonded"] = True
    return (json.dumps(ev) + "\n").encode("utf-8")


def refusal_line(code: str) -> bytes:
    """What an RFCOMM peer that failed the pairing check gets (the page shows it)."""
    return (json.dumps({"type": "error", "error": str(code)}) + "\n").encode("utf-8")


# Adapter for the serial link (2026-12-19): an hci name or an adapter
# address. Empty: the first adapter BlueZ lists (hci0 on the robot today).
SPP_ADAPTER_ENV_VAR = "WALL_E_SPP_ADAPTER"


def relay_client(client_sock, client_info, first_bytes: bytes,
                 addr: str = PHONE_LINK_ADDR, on_auth=None, on_fail=None,
                 bonded: bool = False) -> None:
    """Pump bytes between the RFCOMM client and the wall-e process until either closes."""
    import socket
    import threading
    up = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        up.connect(addr)
    except OSError as e:
        print(f"Relay: wall-e not listening ({e}); closing {client_info}", flush=True)
        up.close()
        return
    print(f"Relay: {client_info} -> wall-e phone link", flush=True)
    done = threading.Event()

    def down_pump():
        try:
            while not done.is_set():
                data = up.recv(4096)
                if not data:
                    break
                if on_auth is not None and AUTH_OK_MARK in data:
                    on_auth()
                if on_fail is not None and AUTH_FAIL_MARK in data:
                    on_fail()
                client_sock.sendall(data)
        except Exception:
            pass
        finally:
            done.set()
            for sk in (client_sock, up):
                try:
                    sk.shutdown(2)
                except Exception:
                    pass

    t = threading.Thread(target=down_pump, name="SppRelayDown", daemon=True)
    t.start()
    try:
        up.sendall(relay_open_line(client_info, bonded=bonded) + first_bytes)
        while not done.is_set():
            data = client_sock.recv(1024)
            if not data:
                break
            up.sendall(data)
    except Exception:
        pass
    finally:
        done.set()
        try:
            up.shutdown(2)
        except Exception:
            pass
        t.join(timeout=2.0)
        up.close()
        print(f"Relay: {client_info} closed", flush=True)


def run_server() -> int:
    try:
        import bluetooth  # pybluez
    except Exception:
        print("PyBluez not installed. Install with: sudo apt-get install -y python3-bluez", file=sys.stderr)
        raise

    if control_output_enabled():
        print(f"SPP control output ENABLED ({SPP_CONTROL_ENV_VAR}=1) — "
              f"Bluetooth commands will drive the motors when RC is armed", flush=True)
    else:
        print(f"SPP control output DISABLED (default; set {SPP_CONTROL_ENV_VAR}=1 to enable) — "
              f"commands are parsed/ACKed/logged but will NOT reach the motors", flush=True)

    import logging
    logging.basicConfig(level=logging.INFO, format="%(message)s")

    # Paired phones only (2026-12-19, docs/phone_bluetooth_link_design.md
    # section 9): this process is the only one that talks to BlueZ. It owns
    # the pairing window, checks every connection's bond before a byte is
    # relayed, and answers the drive process on a local control socket.
    window = open_pairing_window(_pairing.adapter_spec_from_env(SPP_ADAPTER_ENV_VAR))
    ctl = _pairing.CtlServer(lambda req: _pairing.handle_ctl(window, req),
                             allowed_uids=_pairing.drive_user_uids())
    if not ctl.start():
        print("Pairing control socket did not start: PAIR A PHONE will not work", flush=True)

    server_sock = bluetooth.BluetoothSocket(bluetooth.RFCOMM)
    try:
        level = _pairing.require_encryption(server_sock)
    except Exception as e:
        # Fail closed: without link encryption the bond check could be met
        # by anyone who copies a paired phone's address.
        print(f"RFCOMM encryption could not be required ({e}); not listening", flush=True)
        return 2
    print(f"RFCOMM link security level {level} (encrypted link required)", flush=True)
    server_sock.bind((window_adapter_address(window), bluetooth.PORT_ANY))
    server_sock.listen(MAX_CLIENTS)
    port = server_sock.getsockname()[1]
    # Not bluetooth.advertise_service: PyBluez 0.23 refuses unless the
    # adapter is UP, RUNNING, PSCAN and ISCAN (discoverable), which it is
    # now only during a pairing window ("no advertisable device", robot
    # 2026-12-19 12:01). sdptool talks to bluetoothd's SDP server directly.
    if not register_sdp_record(port):
        # Fail closed and slowly: no record, no service. Wait here so
        # systemd's restart (5 s) does not loop on the adapter.
        print(f"SDP record could not be registered; Bluetooth serial is OFF. "
              f"Retrying in {SDP_FAIL_BACKOFF_S:.0f} s (process exit, systemd restart)",
              flush=True)
        try:
            server_sock.close()
        except Exception:
            pass
        time.sleep(SDP_FAIL_BACKOFF_S)
        return 2
    print(f"SPP server listening on RFCOMM channel {port} (UUID {SPP_UUID}, "
          f"SDP record {SDP_HANDLE})", flush=True)

    should_run = True

    def on_sigint(_s, _f):
        nonlocal should_run
        should_run = False

    signal.signal(signal.SIGINT, on_sigint)

    import itertools
    import threading
    table = ConnTable(unauth_max_s=None if control_output_enabled() else UNAUTH_MAX_S)
    links = OpenLinks()
    # FORGET on the card closes that phone's live link at once (fix 4).
    window.on_forget = lambda addr: links.kick_peer(addr, "phone forgotten")
    ids = itertools.count(1)
    print(f"Phone link relay {'ENABLED' if relay_enabled() else 'DISABLED'} "
          f"({SPP_RELAY_ENV_VAR})", flush=True)

    def kick(key, why):
        links.kick(key, why)
        table.remove(key)

    def reaper():
        while should_run:
            now = time.monotonic()
            for key in table.expired(now):
                kick(key, f"not authenticated within {UNAUTH_MAX_S:.0f} s")
            time.sleep(0.5)

    threading.Thread(target=reaper, name="SppReaper", daemon=True).start()

    def pairing_monitor():
        while should_run:
            try:
                window.tick()
            except Exception as e:
                print(f"Pairing monitor error: {e}", flush=True)
            time.sleep(1.0)

    threading.Thread(target=pairing_monitor, name="SppPairing", daemon=True).start()

    def serve(key, client_sock, client_info):
        try:
            _serve_client(client_sock, client_info,
                          on_auth=lambda: table.mark_authed(key), bonded=True)
        finally:
            links.pop(key)
            table.remove(key)

    while should_run:
        try:
            client_sock, client_info = server_sock.accept()
        except Exception:
            continue
        if not refuse_unless_bonded(window, client_sock, client_info):
            continue
        key = next(ids)
        admitted, evict = table.admit(key, time.monotonic())
        for old in evict:
            kick(old, "evicted for a new connection (unauthenticated)")
        if not admitted:
            print(f"Busy (all slots authenticated): refusing {client_info}", flush=True)
            refuse_with_line(client_sock, "busy")
            continue
        links.add(key, client_sock, client_info)
        threading.Thread(target=serve, args=(key, client_sock, client_info),
                         name="SppClient", daemon=True).start()

    try:
        server_sock.close()
    except Exception:
        pass
    return 0


# SDP record of the serial service (2026-12-19). A fixed handle, so a
# restart replaces its own record instead of piling up new ones; sdptool
# registers it as persistent (it stays until bluetoothd restarts or it is
# deleted). Class Serial Port (0x1101), the class the page's port chooser
# filters on.
SDP_HANDLE = "0x1A1E0"
SDP_FAIL_BACKOFF_S = 60.0


def register_sdp_record(channel: int, *, run=None, timeout_s: float = 10.0) -> bool:
    """Replace our SDP record with one for ``channel``. True when sdptool
    says it registered. Any error, a timeout or an odd answer: False."""
    import subprocess
    run = run or subprocess.run
    try:
        run(["sdptool", "del", SDP_HANDLE], capture_output=True, text=True,
            timeout=timeout_s)   # "not found" on a first start: fine
        r = run(["sdptool", "add", "--handle=" + SDP_HANDLE, "--channel=%d" % int(channel), "SP"],
                capture_output=True, text=True, timeout=timeout_s)
    except Exception as e:
        print(f"sdptool failed: {e}", flush=True)
        return False
    out = ((r.stdout or "") + (r.stderr or "")).strip()
    if r.returncode != 0 or "registered" not in out:
        print(f"sdptool add refused (rc {r.returncode}): {out[:200]}", flush=True)
        return False
    return True


def open_pairing_window(spec: str, *, retry_s: float = 5.0, bluez_cls=None,
                        sleep=time.sleep, legacy_fn=None):
    """The PairingWindow on the chosen adapter, closed at start. Waits for
    BlueZ and the adapter (nothing is served before)."""
    bluez_cls = bluez_cls or _pairing.BluezDbus
    legacy_fn = legacy_fn or _pairing.legacy_agent_present
    while True:
        try:
            bz = bluez_cls(spec)
            break
        except Exception as e:
            print(f"Bluetooth adapter {spec or '(first)'} not available ({e}); "
                  f"retrying in {retry_s:.0f} s", flush=True)
            sleep(retry_s)
    print(f"Serial link on adapter {bz.name} {bz.address} "
          f"({SPP_ADAPTER_ENV_VAR}={spec or 'unset'})", flush=True)
    window = _pairing.PairingWindow(bz, legacy_fn=legacy_fn)
    window.start()
    return window


def window_adapter_address(window) -> str:
    return window.adapter_address


def gate_connection(window, client_sock, client_info):
    """``(True, "bonded")`` only for a bonded peer on our adapter while the
    adapter is not open outside a pairing window. Any doubt: refused."""
    try:
        peer = client_info[0] if isinstance(client_info, (tuple, list)) else client_info
    except Exception:
        return False, _pairing.REFUSE_CHECK
    if not _pairing.accepted_security_ok(client_sock):
        print(f"Link from {peer}: security level below encrypted or unreadable", flush=True)
        return False, _pairing.REFUSE_CHECK
    try:
        local = client_sock.getsockname()
        local = local[0] if isinstance(local, (tuple, list)) else local
    except Exception:
        local = None
    try:
        return window.check_peer(str(peer), local)
    except Exception as e:
        print(f"Pairing check failed for {client_info}: {e}", flush=True)
        return False, _pairing.REFUSE_CHECK


class OpenLinks:
    """The served RFCOMM sockets, by connection key, with their peer address."""

    def __init__(self) -> None:
        import threading
        self._lock = threading.Lock()
        self._socks = {}   # key -> (sock, peer address upper-case)

    def add(self, key, sock, client_info) -> None:
        peer = client_info[0] if isinstance(client_info, (tuple, list)) else client_info
        with self._lock:
            self._socks[key] = (sock, str(peer).upper())

    def pop(self, key):
        with self._lock:
            v = self._socks.pop(key, None)
        return None if v is None else v[0]

    def kick(self, key, why) -> None:
        sk = self.pop(key)
        if sk is not None:
            print(f"Closing connection {key}: {why}", flush=True)
            _hard_close(sk)

    def kick_peer(self, addr, why) -> int:
        addr = str(addr).upper()
        with self._lock:
            keys = [k for k, (_, p) in self._socks.items() if p == addr]
        for k in keys:
            self.kick(k, why)
        return len(keys)


def refuse_unless_bonded(window, client_sock, client_info) -> bool:
    """True: the peer passed ``gate_connection`` and may be served. False:
    it gets one refusal line and the connection is closed
    (``refuse_with_line``); nothing it sent is relayed or parsed."""
    ok, why = gate_connection(window, client_sock, client_info)
    if ok:
        return True
    print(f"Refusing {client_info}: {why} (nothing relayed)", flush=True)
    refuse_with_line(client_sock, why)
    return False


# Refusal close (robot test 2026-12-19): closing a socket with unread input
# can reset the connection and throw away the refusal line just sent (seen
# on Linux with a Unix socketpair: ECONNRESET instead of the line). So: send
# the line, shut down the write side, read and DISCARD the peer's input for
# at most REFUSE_DRAIN_S (never parsed, never relayed), then close. On a
# background thread, so the accept loop never waits; at most
# REFUSE_MAX_DRAINS at once, beyond that a plain close.
REFUSE_DRAIN_S = 0.3
REFUSE_MAX_DRAINS = 8
_drains = {"n": 0}
_drains_lock = None


def refuse_with_line(sk, code: str, *, drain_s: float = REFUSE_DRAIN_S,
                     background: bool = True) -> None:
    import threading
    global _drains_lock
    if _drains_lock is None:
        _drains_lock = threading.Lock()
    try:
        sk.settimeout(1.0)
        sk.sendall(refusal_line(code))
    except Exception:
        pass
    try:
        sk.shutdown(1)   # SHUT_WR: the peer reads the line, then EOF
    except Exception:
        pass             # tolerated: still drain and close

    def drain():
        try:
            end = time.monotonic() + drain_s
            while True:
                left = end - time.monotonic()
                if left <= 0:
                    break
                try:
                    sk.settimeout(min(left, 0.1))
                    if not sk.recv(4096):
                        break    # peer closed
                except socket.timeout:
                    continue
                except Exception as e:
                    # PyBluez raises BluetoothError("timed out") on a timeout.
                    if "timed out" in str(e):
                        continue
                    break
        finally:
            try:
                sk.close()
            except Exception:
                pass
            with _drains_lock:
                _drains["n"] -= 1

    with _drains_lock:
        if _drains["n"] >= REFUSE_MAX_DRAINS:
            full = True
        else:
            full = False
            _drains["n"] += 1
    if full:
        _hard_close(sk)
        return
    if background:
        threading.Thread(target=drain, name="SppRefuse", daemon=True).start()
    else:
        drain()


def _hard_close(sk) -> None:
    try:
        sk.shutdown(2)   # wakes a thread blocked in recv
    except Exception:
        pass
    try:
        sk.close()
    except Exception:
        pass


def _serve_client(client_sock, client_info, on_auth=None, on_fail=None,
                  bonded: bool = False) -> None:
    expected_nonce = "demo_nonce"
    log_path = "/home/pi/bt_traffic.log"
    should_run = True
    # A silent client is dropped after 30 s. The Drive page sends at least
    # 10 lines a second. (Slots and the unauthenticated limit: ConnTable.)
    try:
        client_sock.settimeout(30.0)
    except Exception:
        pass
    if True:
        print(f"Client connected: {client_info}")
        try:
            with open(log_path, "a", buffering=1) as lf:
                lf.write(f"client_connected {client_info}\n")
        except Exception:
            pass
        last_seq = None
        pending_cmd2: str = ""
        try:
            # Try V2 protocol first (with nonce)
            client_sock.send(f"SRV:HELLO ver=2 sn={expected_nonce}\n".encode("utf-8"))
            buf = ""
            while should_run:
                data = client_sock.recv(1024)
                if not data:
                    break
                buf += data.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if is_relay_line(line) and relay_enabled():
                        relay_client(client_sock, client_info,
                                     (line + "\n" + buf).encode("utf-8"),
                                     on_auth=on_auth, on_fail=on_fail,
                                     bonded=bonded)
                        return
                    line = line.strip()
                    if not line:
                        continue
                    # Reassemble fragmented CMD2 lines that span newlines
                    if line.startswith("CMD2:"):
                        if pending_cmd2:
                            pending_cmd2 += line
                        else:
                            pending_cmd2 = line
                        # We consider a CMD2 complete when it has at least 5 semicolons after the prefix
                        # (left;right;seq;ts;nonce;hmac)
                        if pending_cmd2.count(";") < 5:
                            continue
                        line_to_parse = pending_cmd2
                        pending_cmd2 = ""
                    else:
                        if pending_cmd2:
                            pending_cmd2 += line
                            if pending_cmd2.count(";") < 5:
                                continue
                            line_to_parse = pending_cmd2
                            pending_cmd2 = ""
                        else:
                            line_to_parse = line

                    # Try V2 protocol first
                    cmd = parse_cmd2(line_to_parse)
                    if cmd is not None:
                        ok, reason = accept_cmd2(cmd, last_seq)
                        if ok:
                            last_seq = cmd.seq
                            client_sock.send(f"ACK2:{cmd.seq};ok\n".encode("utf-8"))
                            print(f"V2 OK  seq={cmd.seq} left_i={cmd.left_i} right_i={cmd.right_i}", flush=True)

                            # Convert to bytes for Wall-E app compatibility
                            left_byte, right_byte = ints_to_bytes(cmd.left_i, cmd.right_i)
                            print(f"V2 DEBUG: Converted {cmd.left_i},{cmd.right_i} -> {left_byte},{right_byte}", flush=True)

                            # Forward to the shared motor-override file ONLY when
                            # the SPP control channel is explicitly enabled
                            # (default OFF). See write_control_override /
                            # SPP_CONTROL_ENV_VAR above: this used to be an
                            # uncoordinated THIRD writer of the override file
                            # (bypassing the web-teleop session-safety layer);
                            # it is now retired to a supervised, opt-in
                            # bench-test path.
                            if write_control_override(left_byte, right_byte):
                                print(f"Wrote to shared file: L={left_byte} R={right_byte}", flush=True)
                            else:
                                print(f"SPP control disabled ({SPP_CONTROL_ENV_VAR} unset) — "
                                      f"dropped L={left_byte} R={right_byte}", flush=True)
                        else:
                            client_sock.send(f"NAK2:{cmd.seq};code={reason}\n".encode("utf-8"))
                            print(f"V2 NAK seq={cmd.seq} reason={reason}", flush=True)
                    else:
                        # Try V1 protocol
                        v1_cmd = parse_v1(line_to_parse)
                        if v1_cmd is not None:
                            left_f, right_f, seq = v1_cmd
                            print(f"V1 OK  seq={seq} left_f={left_f} right_f={right_f}", flush=True)

                            # Convert floats to bytes for Wall-E app compatibility
                            left_byte, right_byte = floats_to_bytes(left_f, right_f)
                            print(f"V1 DEBUG: Converted {left_f},{right_f} -> {left_byte},{right_byte}", flush=True)

                            # Same default-OFF gate as the V2 path above.
                            if write_control_override(left_byte, right_byte):
                                print(f"V1 Wrote to shared file: L={left_byte} R={right_byte}", flush=True)
                            else:
                                print(f"V1 SPP control disabled ({SPP_CONTROL_ENV_VAR} unset) — "
                                      f"dropped L={left_byte} R={right_byte}", flush=True)
                        elif line_to_parse == "PING":
                            print("V1 PING received", flush=True)
                        elif line_to_parse.startswith("ARM:"):
                            print(f"V1 ARM command: {line_to_parse} (ignored for safety)", flush=True)
                        else:
                            print(f"Unknown command: {line_to_parse}", flush=True)

                    # Log successful commands
                    try:
                        with open(log_path, "a", buffering=1) as lf:
                            if cmd is not None and 'ok' in locals() and ok:
                                lf.write(f"CMD2 ok seq={cmd.seq} left={cmd.left_i} right={cmd.right_i}\n")
                            elif v1_cmd is not None:
                                left_f, right_f, seq = v1_cmd
                                lf.write(f"V1 ok seq={seq} left={left_f} right={right_f}\n")
                            elif line_to_parse == "PING":
                                lf.write("PING received\n")
                    except Exception:
                        pass
        except Exception as e:
            print(f"Client error: {e}")
        finally:
            try:
                client_sock.close()
            except Exception:
                pass
            print("Client disconnected")


if __name__ == "__main__":
    raise SystemExit(run_server())


