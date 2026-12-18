#!/usr/bin/env python3
import os
import signal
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
except ModuleNotFoundError:
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from pi_app.io.bt_proto import parse_cmd2, accept_cmd2, parse_v1, floats_to_bytes  # type: ignore
    from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_OUTPUT, MIN_OUTPUT  # type: ignore
    from pi_app.app import phone_override as _phone_override  # type: ignore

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
# (``pi_app/web/phone_link.py``), which runs the token handshake and feeds
# the one drive session. Nothing from this path touches the command file.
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
# Round-3 review: a connection whose handshake failed (bad answer, or no
# answer in time) is closed and its address cannot take an unauthenticated
# slot again for COOLDOWN_S. With MIN_EVICT_AGE_S this stops two outsiders
# from keeping both unauthenticated slots "young" for ever by re-opening
# them in turn. An age always counts from the transport connection (the
# RFCOMM accept here; the BLE connection in ble_server.py), never from a
# later message on it.
COOLDOWN_S = 5.0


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
        self._cool = {}    # address -> no unauthenticated slot until then

    def penalize(self, addr, now: float, secs: float = COOLDOWN_S) -> None:
        """A failed handshake: ``addr`` gets no unauthenticated slot for ``secs``."""
        if addr is None:
            return
        with self._lock:
            self._cool[addr] = max(self._cool.get(addr, 0.0), now + secs)

    def cooling(self, addr, now: float) -> bool:
        with self._lock:
            until = self._cool.get(addr)
            if until is None:
                return False
            if now >= until:
                del self._cool[addr]
                return False
            return True

    def admit(self, key, now: float, *, opened: Optional[float] = None, addr=None):
        """Return ``(admitted, keys_to_evict)`` for a new connection.

        ``opened`` is when the transport connection was made (default now):
        the age that protects a young connection counts from there. An
        address in its cool-down is refused. Evicts the oldest
        unauthenticated connections that are at least ``min_evict_age_s``
        old, as far as the limits need. When that is not enough the
        newcomer is refused and nothing is evicted.
        """
        if addr is not None and self.cooling(addr, now):
            return False, []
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


def relay_open_line(client_info) -> bytes:
    addr = client_info[0] if isinstance(client_info, (tuple, list)) and client_info else client_info
    return (json.dumps({"ev": "open", "addr": str(addr)}) + "\n").encode("utf-8")


def relay_client(client_sock, client_info, first_bytes: bytes,
                 addr: str = PHONE_LINK_ADDR, on_auth=None, on_fail=None) -> None:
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
        up.sendall(relay_open_line(client_info) + first_bytes)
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

    server_sock = bluetooth.BluetoothSocket(bluetooth.RFCOMM)
    server_sock.bind(("", bluetooth.PORT_ANY))
    server_sock.listen(MAX_CLIENTS)
    port = server_sock.getsockname()[1]
    bluetooth.advertise_service(
        server_sock,
        "WALL-E Control",
        service_id=SPP_UUID,
        service_classes=[SPP_UUID, bluetooth.SERIAL_PORT_CLASS],
        profiles=[bluetooth.SERIAL_PORT_PROFILE],
    )
    print(f"SPP server listening on RFCOMM channel {port} (UUID {SPP_UUID})")

    should_run = True

    def on_sigint(_s, _f):
        nonlocal should_run
        should_run = False

    signal.signal(signal.SIGINT, on_sigint)

    import itertools
    import threading
    table = ConnTable(unauth_max_s=None if control_output_enabled() else UNAUTH_MAX_S)
    socks = {}
    addrs = {}   # key -> peer Bluetooth address (cool-down after a failed handshake)
    socks_lock = threading.Lock()
    ids = itertools.count(1)
    print(f"Phone link relay {'ENABLED' if relay_enabled() else 'DISABLED'} "
          f"({SPP_RELAY_ENV_VAR})", flush=True)

    def kick(key, why):
        with socks_lock:
            sk = socks.pop(key, None)
        table.remove(key)
        if sk is not None:
            print(f"Closing connection {key}: {why}", flush=True)
            _hard_close(sk)

    def reaper():
        while should_run:
            now = time.monotonic()
            for key in table.expired(now):
                table.penalize(addrs.get(key), now)
                kick(key, f"not authenticated within {UNAUTH_MAX_S:.0f} s")
            time.sleep(0.5)

    threading.Thread(target=reaper, name="SppReaper", daemon=True).start()

    def serve(key, client_sock, client_info):
        try:
            _serve_client(client_sock, client_info,
                          on_auth=lambda: table.mark_authed(key),
                          on_fail=lambda: table.penalize(addrs.get(key), time.monotonic()))
        finally:
            with socks_lock:
                socks.pop(key, None)
                addrs.pop(key, None)
            table.remove(key)

    while should_run:
        try:
            client_sock, client_info = server_sock.accept()
        except Exception:
            continue
        key = next(ids)
        peer = client_info[0] if isinstance(client_info, (tuple, list)) and client_info else None
        admitted, evict = table.admit(key, time.monotonic(), addr=peer)
        for old in evict:
            kick(old, "evicted for a new connection (unauthenticated)")
        if not admitted:
            print(f"Busy (all slots authenticated): refusing {client_info}", flush=True)
            _hard_close(client_sock)
            continue
        with socks_lock:
            socks[key] = client_sock
            addrs[key] = peer
        threading.Thread(target=serve, args=(key, client_sock, client_info),
                         name="SppClient", daemon=True).start()

    try:
        server_sock.close()
    except Exception:
        pass
    return 0


def _hard_close(sk) -> None:
    try:
        sk.shutdown(2)   # wakes a thread blocked in recv
    except Exception:
        pass
    try:
        sk.close()
    except Exception:
        pass


def _serve_client(client_sock, client_info, on_auth=None, on_fail=None) -> None:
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
                                     on_auth=on_auth, on_fail=on_fail)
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


