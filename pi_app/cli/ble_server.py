#!/usr/bin/env python3
"""WALL-E BLE phone link: a GATT server that relays to the drive session.

Design and threat model: ``docs/phone_bluetooth_link_design.md`` section 6.
Root service ``wall-e-ble`` (``bin/wall-e-ble.service``), installed and
started by hand.

The Drive page (Web Bluetooth in Chrome) writes small binary packets to the
RX characteristic and READS its own mailbox from the TX characteristic
(``pi_app/io/ble_link_proto.py``, version 2). There are no notifications:
BlueZ 5.66 sends a notification to every subscribed central, the
AcquireNotify path included (``send_notification_to_devices`` in
``src/gatt-database.c``), so a HELLO or a status for the phone reached any
other central. ``ReadValue`` gets the reading central's device path, so each
central reads only what is meant for it.

For each phone this process opens one connection to the wall-e process's
relay listener (``phone_link.BtLinkListener``, the JSON line protocol of the
SPP relay, with ``"link": "ble"``). The wall-e side runs the token handshake
(robot nonce + phone nonce) and hands back the per-session key; this process
then checks the 6-byte MAC of every frame (constant time) and drops a bad
one, and MACs every status. Nothing here can arm or drive by itself, and it
never writes the command file.

Why a separate process: a D-Bus / GLib failure, a hang or a crash here
cannot stop the SPP relay or the drive session; it can be stopped on its own
to compare the transports; a wall-e auto-deploy restart does not drop it.
It never blocks its main loop on wall-e: frames go up through a bounded
queue and a writer thread with a send timeout.

It never disconnects a device, never scans, pairs, or changes an adapter
setting: the battery BMS link (the robot as BLE central, bleak in wall-e) is
a different connection and is untouched.
"""

from __future__ import annotations

import json
import logging
import os
import queue
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, Optional

try:
    from pi_app.io import ble_link_proto as P
    from pi_app.cli.spp_server import ConnTable, PHONE_LINK_ADDR, UNAUTH_MAX_S, COOLDOWN_S
except ModuleNotFoundError:
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from pi_app.io import ble_link_proto as P  # type: ignore
    from pi_app.cli.spp_server import (  # type: ignore
        ConnTable, PHONE_LINK_ADDR, UNAUTH_MAX_S, COOLDOWN_S)

logger = logging.getLogger("wall_e_ble")

BLE_ENABLED_ENV = "WALL_E_BLE_ENABLED"            # default on; 0 turns it off
BLE_ENCRYPT_ENV = "WALL_E_BLE_REQUIRE_ENCRYPTION"  # default ON (round-3 review)
_TRUTHY = {"1", "true", "yes", "on"}
UPSTREAM_SEND_TIMEOUT_S = 0.5   # a wall-e that does not read for this long: close
UPSTREAM_CONNECT_TIMEOUT_S = 0.5
UPSTREAM_QUEUE = 64             # lines waiting for wall-e; full: close
REAP_PERIOD_MS = 500


def _env_flag(name: str, default: str) -> bool:
    return os.environ.get(name, default).strip().lower() in _TRUTHY


def encryption_required() -> bool:
    """On unless WALL_E_BLE_REQUIRE_ENCRYPTION=0 (bench only)."""
    return _env_flag(BLE_ENCRYPT_ENV, "1")


def rx_tx_flags(encrypt: bool):
    """Characteristic flags. Encryption by default; Just Works only, since
    the robot's agent is NoInputNoOutput (the authenticated variants need a
    MITM-protected pairing it cannot do)."""
    rx = ["write", "write-without-response"]
    tx = ["read"]
    if encrypt:
        rx.append("encrypt-write")
        tx.append("encrypt-read")
    return rx, tx


def device_addr(path: str) -> str:
    """'/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF' -> 'AA:BB:CC:DD:EE:FF'."""
    tail = str(path).rsplit("/", 1)[-1]
    return tail[4:].replace("_", ":") if tail.startswith("dev_") else tail


def connect_wall_e(addr: str = PHONE_LINK_ADDR) -> socket.socket:
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(UPSTREAM_CONNECT_TIMEOUT_S)   # a hung listener's full backlog
    try:
        s.connect(addr)
    except OSError:
        s.close()
        raise
    s.settimeout(UPSTREAM_SEND_TIMEOUT_S)
    return s


class BleSession:
    """One phone (one BLE central) relayed to the wall-e process.

    ``mailbox`` is what this central reads next: HELLO, ERROR, AUTH_OK, then
    the newest status. Writes up to wall-e never block the caller: they go
    into a bounded queue that a writer thread sends with a timeout.
    """

    def __init__(self, key: str, addr: str, np_hex: str, upstream,
                 on_authed: Callable[[], None], on_closed: Callable[["BleSession"], None],
                 *, start_threads: bool = True) -> None:
        self.key = key
        self.addr = addr
        self.np = np_hex
        self._up = upstream
        self._on_authed = on_authed
        self._on_closed = on_closed
        self._q: "queue.Queue[Optional[bytes]]" = queue.Queue(maxsize=UPSTREAM_QUEUE)
        self._threads = start_threads
        self._auth = P.AuthAssembler()
        self._lock = threading.Lock()
        self.mailbox = b""
        self.pid: Optional[str] = None
        self.key_bytes: Optional[bytes] = None
        self.rx_seq = 0
        self.authed = False
        self.closed = False
        self.failed = False          # the handshake failed (cool-down)
        self.dropped_before_auth = 0
        self.bad_mac = 0
        self.bad_frames = 0

    # -- phone -> wall-e ----------------------------------------------------

    def start(self) -> None:
        if self._threads:
            threading.Thread(target=self._writer, name="BleUpW", daemon=True).start()
            threading.Thread(target=self._reader, name="BleUpR", daemon=True).start()
        self._send_up({"ev": "open", "addr": self.addr, "link": "ble"})
        self._send_up({"type": "link", "v": P.PROTO_VERSION, "pn": self.np})

    def write(self, data: bytes) -> None:
        if self.closed or not data:
            return
        k = data[0]
        if k == P.K_AUTH:
            if self.authed:
                return
            got = self._auth.feed(data)
            if got is not None:
                self.pid = got[0]
                self._send_up({"type": "auth", "pid": got[0], "mac": got[1]})
            return
        if k not in P.KINDS:
            self.bad_frames += 1
            return
        if not self.authed:
            # Nothing but the handshake before authentication.
            self.dropped_before_auth += 1
            return
        try:
            msg = P.decode_frame(data, self.key_bytes)
        except P.FrameError as e:
            if str(e) == "mac":
                self.bad_mac += 1
                if self.bad_mac in (1, 10, 100, 1000):
                    logger.warning("BLE phone %s: %d frames with a bad MAC dropped",
                                   self.addr, self.bad_mac)
            else:
                self.bad_frames += 1
            return
        msg["pid"] = self.pid
        self.rx_seq = msg["seq"] & 0xFFFF
        self._send_up(msg)

    def _send_up(self, obj) -> None:
        if self.closed:
            return
        data = (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")
        if not self._threads:
            try:
                self._up.sendall(data)
            except OSError:
                self.close("wall-e side not reachable")
            return
        try:
            self._q.put_nowait(data)
        except queue.Full:
            self.close("wall-e side not reading (queue full)")

    def _writer(self) -> None:
        while not self.closed:
            try:
                data = self._q.get(timeout=0.5)
            except queue.Empty:
                continue
            if data is None:
                return
            try:
                self._up.sendall(data)   # the socket has a send timeout
            except OSError:              # socket.timeout included
                self.close("wall-e side not reading (send timed out)")
                return

    # -- wall-e -> phone ----------------------------------------------------

    def on_line(self, line: str) -> None:
        line = line.strip()
        if not line.startswith("{"):
            return
        try:
            m = json.loads(line)
        except ValueError:
            return
        if not isinstance(m, dict):
            return
        t = m.get("type")
        try:
            if t == "hello":
                with self._lock:
                    self.mailbox = P.encode_hello(str(m.get("nonce", "")))
            elif t == "auth_ok":
                key = m.get("key")
                if m.get("pid") != self.pid or not isinstance(key, str) or len(key) != 64:
                    return
                self.key_bytes = bytes.fromhex(key)
                self.authed = True
                self._on_authed()
                logger.warning("BLE phone %s authenticated (phone %s)", self.addr, self.pid)
                with self._lock:
                    self.mailbox = P.encode_auth_ok(self.key_bytes)
            elif t == "error":
                with self._lock:
                    self.mailbox = P.encode_error(str(m.get("error", "")))
                self.failed = True
                self.close("refused by wall-e: %s" % m.get("error"))
            elif t == "status" and self.authed:
                with self._lock:
                    self.mailbox = P.encode_status(m, self.key_bytes, self.rx_seq)
        except (P.FrameError, ValueError):
            logger.exception("BLE mailbox encode failed")

    def read(self) -> bytes:
        with self._lock:
            return self.mailbox

    def _reader(self) -> None:
        buf = b""
        try:
            while not self.closed:
                try:
                    chunk = self._up.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, _, buf = buf.partition(b"\n")
                    self.on_line(line.decode("utf-8", "replace"))
                if len(buf) > 65536:
                    buf = b""
        except OSError:
            pass
        finally:
            self.close("wall-e side closed")

    def close(self, why: str = "") -> None:
        with self._lock:
            if self.closed:
                return
            self.closed = True
        logger.warning("BLE phone %s session closed%s", self.addr,
                       (": " + why) if why else "")
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        try:
            self._up.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self._up.close()
        except OSError:
            pass
        try:
            self._on_closed(self)
        except Exception:
            logger.exception("BLE session close hook failed")


class BleBridge:
    """Sessions per BLE central (BlueZ device path), with the SPP relay's
    slot rules (ConnTable): at most 3, at most 2 unauthenticated, an
    unauthenticated one lives 5 s, one younger than 1 s is never evicted.
    Round-3 review: the age counts from the BLE connection (first seen),
    one LINK per connection (a second one is refused and starts the
    cool-down), and an address whose handshake failed gets no
    unauthenticated slot for COOLDOWN_S."""

    def __init__(self, connect_upstream: Callable[[], object] = connect_wall_e, *,
                 now_fn: Callable[[], float] = time.monotonic,
                 table: Optional[ConnTable] = None, start_threads: bool = True) -> None:
        self._connect = connect_upstream
        self._now = now_fn
        self.table = table or ConnTable()
        self._lock = threading.RLock()
        self.sessions: Dict[str, BleSession] = {}
        self.first_seen: Dict[str, float] = {}
        self.linked: Dict[str, float] = {}       # key -> LINK time (this connection)
        self.last_words: Dict[str, bytes] = {}   # mailbox after a session closed
        self._threads = start_threads

    # -- BlueZ events -------------------------------------------------------

    def on_connected(self, key: str) -> None:
        with self._lock:
            self.first_seen.setdefault(key, self._now())

    def on_disconnect(self, key: str) -> None:
        self.close(key, "the central disconnected")
        with self._lock:
            self.first_seen.pop(key, None)
            self.linked.pop(key, None)
            self.last_words.pop(key, None)

    def on_read(self, key: str) -> bytes:
        with self._lock:
            sess = self.sessions.get(key)
            if sess is not None:
                return sess.read()
            return self.last_words.get(key, b"")

    def on_write(self, key: str, data: bytes) -> None:
        data = bytes(data)
        if not data:
            return
        self.on_connected(key)
        if data[0] == P.K_LINK:
            self._link(key, data)
            return
        with self._lock:
            sess = self.sessions.get(key)
        if sess is not None:
            sess.write(data)

    # -- sessions -----------------------------------------------------------

    def _link(self, key: str, data: bytes) -> None:
        now = self._now()
        addr = device_addr(key)
        try:
            np_hex = P.parse_link(data)
        except P.FrameError:
            return
        with self._lock:
            if key in self.linked:
                # A second LINK on the same connection: refused, the session
                # (if any) closed, the address cooled down.
                if key in self.sessions or now - self.linked[key] < COOLDOWN_S:
                    self.linked[key] = now
                    sess = self.sessions.pop(key, None)
                    self.table.remove(key)
                    self.table.penalize(addr, now)
                    self.last_words[key] = P.encode_error("busy")
                    logger.warning("BLE phone %s: second LINK on one connection, "
                                   "refused (cool-down %.0f s)", addr, COOLDOWN_S)
                    if sess is not None:
                        sess.close("second LINK")
                    return
            ok, evict = self.table.admit(key, now, opened=self.first_seen.get(key, now),
                                         addr=addr)
            self.linked[key] = now
        for k in evict:
            self.close(k, "evicted for a new connection (unauthenticated)")
        if not ok:
            logger.warning("BLE phone %s refused: slots busy or cooling down", addr)
            with self._lock:
                self.last_words[key] = P.encode_error("busy")
            return
        try:
            up = self._connect()
        except OSError as e:
            logger.warning("BLE phone %s: wall-e not listening (%s)", addr, e)
            with self._lock:
                self.table.remove(key)
                self.last_words[key] = P.encode_error("busy")
            return
        sess = BleSession(key, addr, np_hex, up,
                          on_authed=lambda: self.table.mark_authed(key),
                          on_closed=self._closed, start_threads=self._threads)
        with self._lock:
            self.sessions[key] = sess
            self.last_words.pop(key, None)
        logger.warning("BLE phone %s linked", addr)
        sess.start()

    def _closed(self, sess: BleSession) -> None:
        with self._lock:
            if self.sessions.get(sess.key) is sess:
                del self.sessions[sess.key]
                self.last_words[sess.key] = sess.read() if sess.failed else b""
            self.table.remove(sess.key)
            if sess.failed or not sess.authed:
                self.table.penalize(sess.addr, self._now())

    def close(self, key: str, why: str) -> None:
        with self._lock:
            sess = self.sessions.get(key)
        if sess is not None:
            sess.close(why)
        with self._lock:
            self.table.remove(key)

    def reap(self) -> None:
        for key in self.table.expired(self._now()):
            self.close(key, "not authenticated within %.0f s" % UNAUTH_MAX_S)


# ---------------------------------------------------------------------------
# BlueZ D-Bus glue (Linux, robot only). Not imported by the tests.
# ---------------------------------------------------------------------------

BLUEZ = "org.bluez"
GATT_MANAGER_IFACE = "org.bluez.GattManager1"
ADV_MANAGER_IFACE = "org.bluez.LEAdvertisingManager1"
GATT_SERVICE_IFACE = "org.bluez.GattService1"
GATT_CHRC_IFACE = "org.bluez.GattCharacteristic1"
ADV_IFACE = "org.bluez.LEAdvertisement1"
DBUS_OM_IFACE = "org.freedesktop.DBus.ObjectManager"
DBUS_PROP_IFACE = "org.freedesktop.DBus.Properties"
APP_PATH = "/org/wall_e/phonelink"
ADV_PATH = "/org/wall_e/phonelink/adv0"
ADV_RETRY_S = 60


def run_server() -> int:  # pragma: no cover - needs BlueZ
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    if not _env_flag(BLE_ENABLED_ENV, "1"):
        logger.warning("BLE phone link disabled (%s=0); idle", BLE_ENABLED_ENV)
        while True:
            time.sleep(3600)
    import dbus
    import dbus.exceptions
    import dbus.mainloop.glib
    import dbus.service
    from gi.repository import GLib

    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    loop = GLib.MainLoop()
    exit_code = {"v": 0}

    def fail(msg, code=2):
        logger.error(msg)
        exit_code["v"] = code
        loop.quit()

    om = dbus.Interface(bus.get_object(BLUEZ, "/"), DBUS_OM_IFACE)
    adapter_path = None
    for path, ifaces in om.GetManagedObjects().items():
        if GATT_MANAGER_IFACE in ifaces and ADV_MANAGER_IFACE in ifaces:
            adapter_path = path
            break
    if adapter_path is None:
        logger.error("no adapter with GattManager1 and LEAdvertisingManager1")
        return 2

    encrypt = encryption_required()
    bridge = BleBridge()

    class Characteristic(dbus.service.Object):
        def __init__(self, path, uuid, flags, service_path):
            self.path = path
            self.uuid = uuid
            self.flags = flags
            self.service_path = service_path
            dbus.service.Object.__init__(self, bus, path)

        def props(self):
            return {GATT_CHRC_IFACE: {
                "Service": dbus.ObjectPath(self.service_path),
                "UUID": self.uuid,
                "Flags": dbus.Array(self.flags, signature="s"),
            }}

        @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
        def GetAll(self, interface):
            return self.props()[GATT_CHRC_IFACE]

        @dbus.service.method(GATT_CHRC_IFACE, in_signature="aya{sv}")
        def WriteValue(self, value, options):
            if self.uuid != P.RX_UUID:
                raise dbus.exceptions.DBusException("org.bluez.Error.NotPermitted")
            try:
                bridge.on_write(str(options.get("device", "unknown")),
                                bytes(bytearray(value)))
            except Exception:
                logger.exception("BLE write handler failed")

        @dbus.service.method(GATT_CHRC_IFACE, in_signature="a{sv}", out_signature="ay")
        def ReadValue(self, options):
            # Per central: BlueZ passes the reading device (5.66 ReadValue
            # option "device"). Never anything for another central.
            data = b""
            if self.uuid == P.TX_UUID and int(options.get("offset", 0)) == 0:
                try:
                    data = bridge.on_read(str(options.get("device", "unknown")))
                except Exception:
                    logger.exception("BLE read handler failed")
            return dbus.Array(data, signature="y")

    class Service(dbus.service.Object):
        def __init__(self, path, uuid):
            self.path = path
            self.uuid = uuid
            self.chrcs = []
            dbus.service.Object.__init__(self, bus, path)

        def props(self):
            return {GATT_SERVICE_IFACE: {
                "UUID": self.uuid, "Primary": True,
                "Characteristics": dbus.Array([dbus.ObjectPath(c.path) for c in self.chrcs],
                                              signature="o"),
            }}

        @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
        def GetAll(self, interface):
            return self.props()[GATT_SERVICE_IFACE]

    class Application(dbus.service.Object):
        def __init__(self, services):
            self.services = services
            dbus.service.Object.__init__(self, bus, APP_PATH)

        @dbus.service.method(DBUS_OM_IFACE, out_signature="a{oa{sa{sv}}}")
        def GetManagedObjects(self):
            out = {}
            for s in self.services:
                out[dbus.ObjectPath(s.path)] = s.props()
                for c in s.chrcs:
                    out[dbus.ObjectPath(c.path)] = c.props()
            return out

    class Advertisement(dbus.service.Object):
        def __init__(self):
            dbus.service.Object.__init__(self, bus, ADV_PATH)

        @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
        def GetAll(self, interface):
            return {"Type": "peripheral",
                    "ServiceUUIDs": dbus.Array([P.SERVICE_UUID], signature="s"),
                    "LocalName": dbus.String("walle")}

        @dbus.service.method(ADV_IFACE)
        def Release(self):
            logger.warning("BLE advertisement released by BlueZ")

    svc = Service(APP_PATH + "/service0", P.SERVICE_UUID)
    rx_flags, tx_flags = rx_tx_flags(encrypt)
    rx = Characteristic(svc.path + "/rx", P.RX_UUID, rx_flags, svc.path)
    tx = Characteristic(svc.path + "/tx", P.TX_UUID, tx_flags, svc.path)
    svc.chrcs = [rx, tx]
    app = Application([svc])
    adv = Advertisement()

    def on_props(interface, changed, invalidated, path=None):
        # Track connection start (slot age) and end of the centrals we know.
        # Only bookkeeping: nothing here acts on a device.
        if interface != "org.bluez.Device1" or "Connected" not in changed:
            return
        key = str(path)
        if bool(changed["Connected"]):
            bridge.on_connected(key)
        elif key in bridge.first_seen or key in bridge.sessions:
            bridge.on_disconnect(key)

    bus.add_signal_receiver(on_props, dbus_interface=DBUS_PROP_IFACE,
                            signal_name="PropertiesChanged", arg0="org.bluez.Device1",
                            path_keyword="path")

    def on_bluez_owner(owner):
        if not owner:
            fail("bluetoothd went away; exiting so systemd starts a fresh registration", 3)

    bus.watch_name_owner(BLUEZ, on_bluez_owner)

    def reap():
        try:
            bridge.reap()
        except Exception:
            logger.exception("BLE reaper failed")
        return True

    GLib.timeout_add(REAP_PERIOD_MS, reap)

    gatt = dbus.Interface(bus.get_object(BLUEZ, adapter_path), GATT_MANAGER_IFACE)
    advm = dbus.Interface(bus.get_object(BLUEZ, adapter_path), ADV_MANAGER_IFACE)

    def register_adv():
        advm.RegisterAdvertisement(
            dbus.ObjectPath(ADV_PATH), {},
            reply_handler=lambda: logger.warning("BLE advertisement registered (%s)",
                                                 P.SERVICE_UUID),
            error_handler=lambda e: (logger.error(
                "BLE advertisement failed: %s; retry in %d s", e, ADV_RETRY_S),
                GLib.timeout_add_seconds(ADV_RETRY_S, lambda: (register_adv(), False)[1])))

    gatt.RegisterApplication(
        dbus.ObjectPath(APP_PATH), {},
        reply_handler=lambda: (logger.warning(
            "BLE GATT service registered on %s (encryption %s)", adapter_path,
            "required" if encrypt else "OFF"), register_adv()),
        error_handler=lambda e: fail("BLE GATT registration failed: %s" % e))

    try:
        loop.run()
    finally:
        for sess_key in list(bridge.sessions):
            bridge.close(sess_key, "service stopping")
    return exit_code["v"]


if __name__ == "__main__":
    raise SystemExit(run_server())
