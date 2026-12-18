#!/usr/bin/env python3
"""WALL-E BLE phone link: a GATT server that relays to the drive session.

Design: ``docs/phone_bluetooth_link_design.md`` section 6. Root service
``wall-e-ble`` (``bin/wall-e-ble.service``), installed and started by hand.

The Drive page (Web Bluetooth in Chrome) writes small binary frames to the
RX characteristic and gets notifications on the TX characteristic
(``pi_app/io/ble_link_proto.py``). This process does not judge them. For each
phone it opens one connection to the wall-e process's relay listener
(``phone_link.BtLinkListener``, the same Unix socket and the same JSON line
protocol the SPP relay uses, with ``"link": "ble"``), turns frames into JSON
lines and the wall-e side's JSON lines into notifications. The wall-e side
runs the token handshake and the hub; nothing here can arm or drive by
itself, and this process never writes the command file.

Why a separate process (not inside ``wall-e-spp``, not inside wall-e): a
D-Bus / GLib failure, a hang or a crash here cannot stop the SPP relay or
the drive session; it can be stopped on its own to compare the transports;
and a wall-e auto-deploy restart does not drop a BLE link.

Failure to register with BlueZ is logged and the process exits; systemd
retries after ``RestartSec``. Nothing else depends on it.

It never disconnects a device, never scans, pairs, or changes an adapter
setting: the battery BMS link (BLE central, bleak in wall-e) is untouched.
"""

from __future__ import annotations

import json
import logging
import os
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, Optional

try:
    from pi_app.io import ble_link_proto as P
    from pi_app.cli.spp_server import ConnTable, PHONE_LINK_ADDR, UNAUTH_MAX_S
except ModuleNotFoundError:
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from pi_app.io import ble_link_proto as P  # type: ignore
    from pi_app.cli.spp_server import ConnTable, PHONE_LINK_ADDR, UNAUTH_MAX_S  # type: ignore

logger = logging.getLogger("wall_e_ble")

BLE_ENABLED_ENV = "WALL_E_BLE_ENABLED"            # default on; 0 turns it off
BLE_ENCRYPT_ENV = "WALL_E_BLE_REQUIRE_ENCRYPTION"  # default off (see design doc)
_TRUTHY = {"1", "true", "yes", "on"}
UPSTREAM_SEND_TIMEOUT_S = 0.5
REAP_PERIOD_MS = 500


def _env_flag(name: str, default: str) -> bool:
    return os.environ.get(name, default).strip().lower() in _TRUTHY


def device_addr(path: str) -> str:
    """'/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF' -> 'AA:BB:CC:DD:EE:FF'."""
    tail = str(path).rsplit("/", 1)[-1]
    return tail[4:].replace("_", ":") if tail.startswith("dev_") else tail


def connect_wall_e(addr: str = PHONE_LINK_ADDR) -> socket.socket:
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        s.connect(addr)
    except OSError:
        s.close()
        raise
    return s


class BleSession:
    """One phone (one BLE central) relayed to the wall-e process.

    ``notify`` sends one notification packet; it may be called from the
    upstream reader thread (the D-Bus glue hops to the main loop).
    """

    def __init__(self, key: str, addr: str, tag: int, upstream,
                 notify: Callable[[bytes], None],
                 on_authed: Callable[[], None], on_closed: Callable[[], None]) -> None:
        self.key = key
        self.addr = addr
        self.tag = tag
        self._up = upstream
        self._notify = notify
        self._on_authed = on_authed
        self._on_closed = on_closed
        self._send_lock = threading.Lock()
        self._auth = P.AuthAssembler()
        self.pid: Optional[str] = None
        self.authed = False
        self.closed = False
        self.dropped_before_auth = 0
        self.bad_frames = 0

    # -- phone -> wall-e ----------------------------------------------------

    def start(self, *, reader: bool = True) -> None:
        self._send_up({"ev": "open", "addr": self.addr, "link": "ble"})
        self._send_up({"type": "link", "v": P.PROTO_VERSION})
        if reader and not self.closed:
            threading.Thread(target=self._reader, name="BleUp", daemon=True).start()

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
            # Nothing but the handshake before authentication (the wall-e
            # side drops it too; this keeps it off the socket).
            self.dropped_before_auth += 1
            return
        try:
            msg = P.decode_frame(data)
        except P.FrameError:
            self.bad_frames += 1
            return
        msg["pid"] = self.pid
        self._send_up(msg)

    def _send_up(self, obj) -> None:
        data = (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            with self._send_lock:
                self._up.sendall(data)
        except OSError:
            self.close("wall-e side not reachable")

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
                self._notify(P.encode_hello(self.tag, str(m.get("nonce", ""))))
            elif t == "auth_ok":
                if m.get("pid") != self.pid:
                    return
                self.authed = True
                self._on_authed()
                logger.warning("BLE phone %s authenticated (phone %s)", self.addr, self.pid)
                self._notify(P.encode_auth_ok(self.tag))
            elif t == "error":
                self._notify(P.encode_error(self.tag, str(m.get("error", ""))))
                self.close("refused by wall-e: %s" % m.get("error"))
            elif t == "status" and self.authed:
                self._notify(P.encode_status(self.tag, m))
        except (P.FrameError, ValueError):
            logger.exception("BLE notify encode failed")

    def _reader(self) -> None:
        buf = b""
        try:
            while not self.closed:
                chunk = self._up.recv(4096)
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
        if self.closed:
            return
        self.closed = True
        logger.warning("BLE phone %s session closed%s", self.addr,
                       (": " + why) if why else "")
        try:
            self._up.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self._up.close()
        except OSError:
            pass
        try:
            self._on_closed()
        except Exception:
            logger.exception("BLE session close hook failed")


class BleBridge:
    """Sessions per BLE central, with the SPP relay's slot rules (ConnTable):
    at most 3, at most 2 unauthenticated, an unauthenticated one lives 5 s,
    and one younger than 1 s is never evicted (second review 2026-12-17)."""

    def __init__(self, notify: Callable[[bytes], None],
                 connect_upstream: Callable[[], object] = connect_wall_e, *,
                 now_fn: Callable[[], float] = time.monotonic,
                 table: Optional[ConnTable] = None, start_reader: bool = True) -> None:
        self._notify = notify
        self._connect = connect_upstream
        self._now = now_fn
        self.table = table or ConnTable()
        self._lock = threading.RLock()
        self.sessions: Dict[str, BleSession] = {}
        self._start_reader = start_reader

    def on_write(self, key: str, data: bytes) -> None:
        data = bytes(data)
        if not data:
            return
        if data[0] == P.K_LINK:
            self._link(key, data)
            return
        with self._lock:
            sess = self.sessions.get(key)
        if sess is not None:
            sess.write(data)

    def _link(self, key: str, data: bytes) -> None:
        if len(data) != 4 or data[1] != P.PROTO_VERSION:
            return
        tag = data[2] | (data[3] << 8)
        self.close(key, "the phone linked again")
        with self._lock:
            ok, evict = self.table.admit(key, self._now())
        for k in evict:
            self.close(k, "evicted for a new connection (unauthenticated)")
        addr = device_addr(key)
        if not ok:
            logger.warning("BLE phone %s refused: all slots busy", addr)
            self._notify(P.encode_error(tag, "busy"))
            return
        try:
            up = self._connect()
        except OSError as e:
            logger.warning("BLE phone %s: wall-e not listening (%s)", addr, e)
            with self._lock:
                self.table.remove(key)
            return
        sess = BleSession(
            key, addr, tag, up, self._notify,
            on_authed=lambda: self.table.mark_authed(key),
            on_closed=lambda: self._forget(key))
        with self._lock:
            self.sessions[key] = sess
        logger.warning("BLE phone %s linked (tag %04x)", addr, tag)
        sess.start(reader=self._start_reader)

    def _forget(self, key: str) -> None:
        with self._lock:
            sess = self.sessions.get(key)
            if sess is not None and sess.closed:
                del self.sessions[key]
            self.table.remove(key)

    def close(self, key: str, why: str) -> None:
        with self._lock:
            sess = self.sessions.pop(key, None)
            self.table.remove(key)
        if sess is not None:
            sess.close(why)

    def on_disconnect(self, key: str) -> None:
        self.close(key, "the central disconnected")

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

    encrypt = _env_flag(BLE_ENCRYPT_ENV, "0")

    class Characteristic(dbus.service.Object):
        def __init__(self, path, uuid, flags, service_path):
            self.path = path
            self.uuid = uuid
            self.flags = flags
            self.service_path = service_path
            self.notifying = False
            self.on_write = None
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
            if self.on_write is None:
                return
            dev = str(options.get("device", "unknown"))
            try:
                self.on_write(dev, bytes(bytearray(value)))
            except Exception:
                logger.exception("BLE write handler failed")

        @dbus.service.method(GATT_CHRC_IFACE, in_signature="a{sv}", out_signature="ay")
        def ReadValue(self, options):
            return dbus.Array([], signature="y")

        @dbus.service.method(GATT_CHRC_IFACE)
        def StartNotify(self):
            self.notifying = True

        @dbus.service.method(GATT_CHRC_IFACE)
        def StopNotify(self):
            self.notifying = False

        @dbus.service.signal(DBUS_PROP_IFACE, signature="sa{sv}as")
        def PropertiesChanged(self, interface, changed, invalidated):
            pass

        def notify(self, data: bytes):
            if self.notifying:
                self.PropertiesChanged(GATT_CHRC_IFACE,
                                       {"Value": dbus.Array(data, signature="y")}, [])
            return False   # one-shot when called through GLib.idle_add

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
    rx_flags = ["write", "write-without-response"] + (["encrypt-write"] if encrypt else [])
    rx = Characteristic(svc.path + "/rx", P.RX_UUID, rx_flags, svc.path)
    tx = Characteristic(svc.path + "/tx", P.TX_UUID, ["notify"], svc.path)
    svc.chrcs = [rx, tx]
    app = Application([svc])
    adv = Advertisement()

    bridge = BleBridge(lambda data: GLib.idle_add(tx.notify, data))
    rx.on_write = bridge.on_write

    def on_props(interface, changed, invalidated, path=None):
        if interface == "org.bluez.Device1" and "Connected" in changed \
                and not bool(changed["Connected"]) and str(path) in bridge.sessions:
            bridge.on_disconnect(str(path))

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
            "required" if encrypt else "off"), register_adv()),
        error_handler=lambda e: fail("BLE GATT registration failed: %s" % e))

    try:
        loop.run()
    finally:
        for sess_key in list(bridge.sessions):
            bridge.close(sess_key, "service stopping")
    return exit_code["v"]


if __name__ == "__main__":
    raise SystemExit(run_server())
