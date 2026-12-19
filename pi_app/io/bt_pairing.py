"""Bluetooth serial: paired phones only, and a pairing window (2026-12-19).

Design: ``docs/phone_bluetooth_link_design.md`` section 9.

Kevin's decision (2026-12-19): pairing is the lock, as on commercial
products. No key for Bluetooth.

* The robot accepts a NEW phone only during a pairing window, opened on
  purpose from the Drive page over Wi-Fi, 120 s, closing by itself. BlueZ's
  own ``PairableTimeout`` / ``DiscoverableTimeout`` close it even if this
  code dies. Outside a window the adapter is neither pairable nor
  discoverable.
* Only a bonded phone (its link key stored by BlueZ) gets a serial link.

Who does what:

* ``wall-e-spp`` (root, ``pi_app/cli/spp_server.py``) is the only process
  that talks to BlueZ. It owns a ``PairingWindow`` and checks every RFCOMM
  connection with ``PairingWindow.check_peer`` before it relays a byte.
* The drive process (user pi) asks it over a local control socket
  (``CTL_ADDR``, one JSON line each way). ``PairingGate`` in the drive
  process refuses to open a window unless the robot is known to be
  disarmed, and closes the window when the robot arms.

Everything fails closed: BlueZ not answering, a property missing, an
unknown peer, a check that raises: the link is refused.

This module imports ``dbus`` only inside ``BluezDbus``, so it loads on a
development machine without it.
"""

from __future__ import annotations

import json
import logging
import os
import re
import socket
import struct
import threading
import time
from typing import Callable, Dict, Iterable, List, Optional, Tuple

logger = logging.getLogger("bt_pairing")

WINDOW_S = 120
# Local control socket of wall-e-spp (Linux abstract namespace).
CTL_ADDR = "\0wall_e_bt_ctl"
CTL_MAX_LINE = 1024

BLUEZ = "org.bluez"
ADAPTER_IFACE = "org.bluez.Adapter1"
DEVICE_IFACE = "org.bluez.Device1"
OM_IFACE = "org.freedesktop.DBus.ObjectManager"
PROPS_IFACE = "org.freedesktop.DBus.Properties"
DBUS_TIMEOUT_S = 2.0

# RFCOMM link security (linux/bluetooth.h). MEDIUM = the link must be
# encrypted, which needs a link key; an unauthenticated ("Just Works") key
# is enough. HIGH would need a key made with a passkey or a numeric
# comparison, which a NoInputNoOutput agent never produces, so no phone
# could connect.
SOL_BLUETOOTH = 274
BT_SECURITY = 4
BT_SECURITY_MEDIUM = 2

# Refusal codes sent to the page (it shows them in plain words).
REFUSE_NOT_PAIRED = "not_paired"
REFUSE_OPEN = "bt_open"
REFUSE_CHECK = "bt_check_failed"
REFUSE_OLD_AGENT = "bt_old_agent"

# The robot-only helpers this design replaces (bin/install_bt_pairing.sh moves
# them away). While the old accept-everything agent is there, a stranger could
# re-pair without bonding under a bonded phone's address, so every serial
# link is refused (fail closed).
OLD_AGENT_FILE = "/usr/local/bin/bt_pin_agent.py"
OLD_AGENT_UNIT = "bt-pin-agent.service"
LEGACY_RECHECK_S = 5.0


def _systemctl(*args) -> str:
    import subprocess
    out = subprocess.run(["systemctl", *args], capture_output=True, text=True, timeout=5)
    return (out.stdout or "").strip()


def legacy_agent_present(exists: Callable[[str], bool] = os.path.exists,
                         systemctl: Callable[..., str] = _systemctl) -> Tuple[bool, str]:
    """``(True, why)`` while the old accept-everything agent is installed,
    running or enabled. A check that fails counts as present."""
    try:
        if exists(OLD_AGENT_FILE):
            return True, OLD_AGENT_FILE + " exists"
        active = systemctl("is-active", OLD_AGENT_UNIT)
        if active in ("active", "activating", "reloading"):
            return True, OLD_AGENT_UNIT + " is " + active
        enabled = systemctl("is-enabled", OLD_AGENT_UNIT)
        if enabled.startswith("enabled") or enabled in ("static", "alias", "linked",
                                                        "linked-runtime", "indirect"):
            return True, OLD_AGENT_UNIT + " is " + enabled
        return False, ""
    except Exception as e:
        return True, "check failed (%s)" % e


def accepted_security_ok(sock) -> bool:
    """The accepted RFCOMM socket's security level, read back (Grok review):
    False when below MEDIUM or unreadable."""
    try:
        raw = sock.getsockopt(SOL_BLUETOOTH, BT_SECURITY, 2)
        level = raw[0] if isinstance(raw, (bytes, bytearray)) else int(raw) & 0xFF
        return level >= BT_SECURITY_MEDIUM
    except Exception:
        return False

_HCI_RE = re.compile(r"^hci[0-9]{1,3}$")
_ADDR_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")

# After a window closes, keep scanning for a new bond this long (a pairing
# that started near the end finishes a little later).
BOND_SCAN_AFTER_CLOSE_S = 30.0
BOND_SCAN_IDLE_S = 10.0
OPEN_WARN_EVERY_S = 60.0


def valid_addr(addr) -> bool:
    return isinstance(addr, str) and bool(_ADDR_RE.match(addr))


def valid_adapter_spec(spec) -> bool:
    """'' (default), an hci name (``hci1``) or an adapter address."""
    return isinstance(spec, str) and (spec == "" or bool(_HCI_RE.match(spec))
                                      or valid_addr(spec))


def pick_adapter(objects: dict, spec: str = "",
                 need: Iterable[str] = (ADAPTER_IFACE,)) -> Optional[str]:
    """The adapter object path for ``spec`` in a GetManagedObjects() result.

    ``spec`` empty: the first adapter that has every interface in ``need``,
    in the order BlueZ lists them (the behaviour before adapters were
    selectable). ``hciN``: that adapter. An address: the adapter with that
    address. None when nothing matches or the spec is malformed: the caller
    must not fall back to another adapter.
    """
    need = tuple(need)
    spec = (spec or "").strip()
    if not valid_adapter_spec(spec):
        return None
    cands = [p for p, ifs in objects.items() if all(i in ifs for i in need)]
    if not spec:
        return cands[0] if cands else None
    for p in cands:
        if _HCI_RE.match(spec):
            if str(p).rsplit("/", 1)[-1] == spec:
                return p
        else:
            a = objects[p].get(ADAPTER_IFACE, {}).get("Address")
            if a is not None and str(a).upper() == spec.upper():
                return p
    return None


def adapter_spec_from_env(var: str) -> str:
    """Read an adapter choice from the environment. A malformed value is
    reported and returned as is, so ``pick_adapter`` finds nothing (no
    silent fall back to the built-in chip)."""
    v = os.environ.get(var, "").strip()
    if v and not valid_adapter_spec(v):
        logger.error("%s=%r is not an hci name or an adapter address", var, v)
    return v


def require_encryption(sock) -> int:
    """Make a listening RFCOMM socket accept only encrypted links.

    Sets BT_SECURITY to MEDIUM and reads it back. Raises OSError when the
    level did not stick (the caller must then not listen at all)."""
    sock.setsockopt(SOL_BLUETOOTH, BT_SECURITY, struct.pack("BB", BT_SECURITY_MEDIUM, 0))
    raw = sock.getsockopt(SOL_BLUETOOTH, BT_SECURITY, 2)
    level = raw[0] if isinstance(raw, (bytes, bytearray)) else int(raw) & 0xFF
    if level < BT_SECURITY_MEDIUM:
        raise OSError("RFCOMM security level %d after setting %d" % (level, BT_SECURITY_MEDIUM))
    return level


# ---------------------------------------------------------------------------
# BlueZ over D-Bus (root, in wall-e-spp)
# ---------------------------------------------------------------------------

class BluezDbus:
    """The few BlueZ calls the window and the peer check need. One lock
    serialises them; every call has a timeout and raises on any error."""

    def __init__(self, spec: str = "") -> None:
        import dbus  # type: ignore
        self._dbus = dbus
        self._bus = dbus.SystemBus()
        self._lock = threading.Lock()
        with self._lock:
            path = pick_adapter(self._objects(), spec)
        if path is None:
            raise LookupError("no Bluetooth adapter matches %r" % (spec or "(first)"))
        self.path = str(path)
        self.name = self.path.rsplit("/", 1)[-1]
        self.address = str(self.adapter_props()["Address"]).upper()

    def _objects(self) -> dict:
        om = self._dbus.Interface(self._bus.get_object(BLUEZ, "/"), OM_IFACE)
        return om.GetManagedObjects(timeout=DBUS_TIMEOUT_S)

    def _props(self, path: str):
        return self._dbus.Interface(self._bus.get_object(BLUEZ, path), PROPS_IFACE)

    def adapter_props(self) -> dict:
        with self._lock:
            d = self._props(self.path).GetAll(ADAPTER_IFACE, timeout=DBUS_TIMEOUT_S)
        return {str(k): _plain(v) for k, v in d.items()}

    def set_adapter(self, name: str, value) -> None:
        v = (self._dbus.Boolean(value) if isinstance(value, bool)
             else self._dbus.UInt32(int(value)))
        with self._lock:
            self._props(self.path).Set(ADAPTER_IFACE, name, v, timeout=DBUS_TIMEOUT_S)

    def devices(self) -> List[dict]:
        with self._lock:
            objs = self._objects()
        out = []
        prefix = self.path + "/"
        for p, ifs in objs.items():
            p = str(p)
            if p.startswith(prefix) and DEVICE_IFACE in ifs:
                d = {str(k): _plain(v) for k, v in ifs[DEVICE_IFACE].items()}
                d["path"] = p
                out.append(d)
        return out

    def remove_device(self, path: str) -> None:
        with self._lock:
            ad = self._dbus.Interface(self._bus.get_object(BLUEZ, self.path), ADAPTER_IFACE)
            ad.RemoveDevice(self._dbus.ObjectPath(path), timeout=DBUS_TIMEOUT_S)

    def stored_link_key(self, addr: str) -> bool:
        """BlueZ's stored bond for ``addr`` (used only when the Bonded
        property is missing). Unreadable: False."""
        p = "/var/lib/bluetooth/%s/%s/info" % (self.address, addr.upper())
        try:
            with open(p, "r", encoding="utf-8", errors="replace") as f:
                return "[LinkKey]" in f.read()
        except OSError:
            return False


def _plain(v):
    """dbus-python values to plain Python (bool before int: dbus.Boolean is an int)."""
    tn = type(v).__name__
    if tn == "Boolean" or isinstance(v, bool):
        return bool(v)
    if isinstance(v, (int,)):
        return int(v)
    if isinstance(v, (str,)):
        return str(v)
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    return v


# ---------------------------------------------------------------------------
# The window and the peer check (pure logic over a BluezDbus-like object)
# ---------------------------------------------------------------------------

class PairingWindow:
    """State of the pairing window and the paired-phones-only check.

    ``bz`` needs: ``address``, ``adapter_props()``, ``set_adapter(name, v)``,
    ``devices()``, ``remove_device(path)``, ``stored_link_key(addr)``.
    Thread-safe.
    """

    def __init__(self, bz, *, window_s: float = WINDOW_S,
                 now_fn: Callable[[], float] = time.monotonic,
                 legacy_fn: Optional[Callable[[], Tuple[bool, str]]] = None) -> None:
        self._bz = bz
        # Old helper check (fix 2, 2026-12-19). None: no check (tests of
        # other parts); the relay always passes legacy_agent_present.
        self._legacy_fn = legacy_fn
        self._legacy = (False, "") if legacy_fn is None else (True, "not checked yet")
        self._legacy_at = float("-inf")
        self._legacy_warn_at = float("-inf")
        # Called with the address after a phone is forgotten (the relay
        # closes its live link at once).
        self.on_forget: Optional[Callable[[str], None]] = None
        self._window_s = float(window_s)
        self._now = now_fn
        self._lock = threading.RLock()
        self._deadline: Optional[float] = None
        self._closed_at = float("-inf")
        self._open_outside = False
        self._last_open_warn = float("-inf")
        self._bonds: Optional[Dict[str, str]] = None   # addr -> name
        self._last_scan = float("-inf")
        self._bluez_ok = True

    @property
    def adapter_address(self) -> str:
        return str(self._bz.address)

    # -- window -------------------------------------------------------------

    def is_open(self, now: Optional[float] = None) -> bool:
        now = self._now() if now is None else now
        with self._lock:
            return self._deadline is not None and now < self._deadline

    def _shut_adapter(self) -> None:
        self._bz.set_adapter("Discoverable", False)
        self._bz.set_adapter("Pairable", False)

    def _check_legacy(self, now: float, force: bool = False) -> bool:
        """True while the old agent is present (links refused). Re-checked
        every LEGACY_RECHECK_S; a journal line on each change and every 60 s."""
        if self._legacy_fn is None:
            return False
        if force or now - self._legacy_at >= LEGACY_RECHECK_S:
            self._legacy_at = now
            try:
                new = tuple(self._legacy_fn())
            except Exception as e:
                new = (True, "check failed (%s)" % e)
            if new[0] and (not self._legacy[0] or self._legacy[1] == "not checked yet"
                           or now - self._legacy_warn_at >= OPEN_WARN_EVERY_S):
                logger.warning("pairing: the OLD pairing agent is still installed (%s): EVERY "
                               "Bluetooth serial link is refused. Run "
                               "sudo bash bin/install_bt_pairing.sh", new[1])
                self._legacy_warn_at = now
            elif not new[0] and self._legacy[0]:
                logger.warning("pairing: old pairing agent gone; bonded phones accepted")
            self._legacy = new
        return bool(self._legacy[0])

    def start(self) -> None:
        """No window after a (re)start: close the adapter whatever its state."""
        self._check_legacy(self._now(), force=True)
        with self._lock:
            try:
                self._shut_adapter()
                logger.warning("pairing: adapter %s closed at start (not pairable, "
                               "not discoverable)", self._bz.address)
            except Exception as e:
                logger.error("pairing: could not close the adapter at start: %s", e)
            try:
                self._bonds = self._scan_bonds()
                self._last_scan = self._now()
                logger.warning("pairing: %d bonded phone(s) on %s", len(self._bonds),
                               self._bz.address)
            except Exception as e:
                logger.error("pairing: could not list bonded devices: %s", e)

    def open(self, now: Optional[float] = None) -> dict:
        now = self._now() if now is None else now
        with self._lock:
            if self._deadline is not None and now < self._deadline:
                # A repeat never extends the window (fix 5).
                return {"ok": True, "already_open": True, **self._brief(now)}
            if self._check_legacy(now):
                return {"ok": False, "error": "old_agent", **self._brief(now)}
            try:
                # Timeouts first: BlueZ itself closes the window if we die.
                self._bz.set_adapter("PairableTimeout", int(self._window_s))
                self._bz.set_adapter("DiscoverableTimeout", int(self._window_s))
                self._bz.set_adapter("Pairable", True)
                self._bz.set_adapter("Discoverable", True)
            except Exception as e:
                logger.error("pairing: window could not open: %s", e)
                try:
                    self._shut_adapter()
                except Exception:
                    pass
                self._deadline = None
                return {"ok": False, "error": "bluez", "detail": str(e)[:120]}
            self._deadline = now + self._window_s
            self._open_outside = False
            logger.warning("pairing: window OPEN for %.0f s on %s (from the Drive page)",
                           self._window_s, self._bz.address)
            return {"ok": True, **self._brief(now)}

    def close(self, now: Optional[float] = None, why: str = "request") -> dict:
        now = self._now() if now is None else now
        with self._lock:
            was_open = self._deadline is not None
            if not was_open:
                return {"ok": True, **self._brief(now)}   # nothing to do, no D-Bus
            self._deadline = None
            self._closed_at = now
            try:
                self._shut_adapter()
            except Exception as e:
                logger.error("pairing: window close (%s) failed at BlueZ: %s "
                             "(BlueZ's own %d s timeout still closes it)",
                             why, e, int(self._window_s))
                return {"ok": False, "error": "bluez", **self._brief(now)}
            logger.warning("pairing: window CLOSED (%s) on %s", why, self._bz.address)
            return {"ok": True, **self._brief(now)}

    def _brief(self, now: float) -> dict:
        rem = None
        if self._deadline is not None:
            rem = max(0.0, self._deadline - now)
        return {"window_open": self._deadline is not None and now < self._deadline,
                "remaining_s": None if rem is None else round(rem, 1),
                "window_s": int(self._window_s),
                "open_outside_window": self._open_outside,
                "adapter": self._bz.address}

    # -- periodic (about once a second, in the relay) ----------------------

    def tick(self, now: Optional[float] = None) -> None:
        now = self._now() if now is None else now
        with self._lock:
            if self._deadline is not None and now >= self._deadline:
                self.close(now, "time")
            try:
                props = self._bz.adapter_props()
                if not self._bluez_ok:
                    logger.warning("pairing: BlueZ answers again")
                self._bluez_ok = True
            except Exception as e:
                if self._bluez_ok:
                    logger.error("pairing: BlueZ does not answer (%s); Bluetooth links "
                                 "are refused until it does", e)
                self._bluez_ok = False
                return
            self._note_adapter(props, now, heal=True)
            self._check_legacy(now)
            recent = (self._deadline is not None
                      or now - self._closed_at < BOND_SCAN_AFTER_CLOSE_S)
            if recent or now - self._last_scan >= BOND_SCAN_IDLE_S:
                self._last_scan = now
                try:
                    self._diff_bonds(self._scan_bonds(), now)
                except Exception as e:
                    logger.error("pairing: could not list bonded devices: %s", e)

    def _note_adapter(self, props: dict, now: float, heal: bool) -> bool:
        """True when the adapter is open (pairable or discoverable) outside a
        window. Logs a warning, and with ``heal`` closes it."""
        open_now = bool(props.get("Pairable")) or bool(props.get("Discoverable"))
        if self._deadline is not None or not open_now:
            if self._open_outside and not open_now:
                logger.warning("pairing: adapter %s closed again; Bluetooth links "
                               "accepted again", self._bz.address)
                self._open_outside = False
            return False
        if not self._open_outside or now - self._last_open_warn >= OPEN_WARN_EVERY_S:
            logger.warning(
                "pairing: adapter %s is OPEN outside a pairing window (pairable=%s, "
                "discoverable=%s). Bluetooth links are refused until it is closed. "
                "Something else turns it on (bt_always_discoverable.sh?).",
                self._bz.address, bool(props.get("Pairable")),
                bool(props.get("Discoverable")))
            self._last_open_warn = now
        self._open_outside = True
        if heal:
            try:
                self._shut_adapter()
            except Exception as e:
                logger.error("pairing: could not close the adapter: %s", e)
        return True

    def _scan_bonds(self) -> Dict[str, str]:
        out = {}
        for d in self._bz.devices():
            a = str(d.get("Address", "")).upper()
            if valid_addr(a) and self._is_bonded(d, a):
                out[a] = str(d.get("Alias") or d.get("Name") or "")[:40]
        return out

    def _diff_bonds(self, bonds: Dict[str, str], now: float) -> None:
        old = self._bonds
        self._bonds = bonds
        if old is None:
            return
        for a in sorted(set(bonds) - set(old)):
            if self._deadline is not None or now - self._closed_at < BOND_SCAN_AFTER_CLOSE_S:
                logger.warning("pairing: phone BONDED: %s (%s)", a, bonds[a] or "no name")
            else:
                logger.warning("pairing: device BONDED OUTSIDE a pairing window: %s (%s)",
                               a, bonds[a] or "no name")
        for a in sorted(set(old) - set(bonds)):
            logger.warning("pairing: bond removed: %s (%s)", a, old[a] or "no name")

    def _is_bonded(self, d: dict, addr: str) -> bool:
        if d.get("Blocked") is True or d.get("Paired") is not True:
            return False
        if "Bonded" in d:
            return d.get("Bonded") is True
        # BlueZ without the Bonded property: the stored link key decides.
        try:
            return bool(self._bz.stored_link_key(addr))
        except Exception:
            return False

    # -- the gate ----------------------------------------------------------

    def check_peer(self, peer, local=None, now: Optional[float] = None) -> Tuple[bool, str]:
        """May this RFCOMM peer use the link? ``(True, "bonded")`` or
        ``(False, refusal code)``. Every doubt refuses."""
        now = self._now() if now is None else now
        try:
            if not valid_addr(peer):
                return False, REFUSE_NOT_PAIRED
            peer = peer.upper()
            if local is None or not valid_addr(str(local)) \
                    or str(local).upper() != str(self._bz.address).upper():
                logger.warning("pairing: link from %s on local address %r, not on %s: refused",
                               peer, local, self._bz.address)
                return False, REFUSE_CHECK
            with self._lock:
                if self._check_legacy(now):
                    return False, REFUSE_OLD_AGENT
                props = self._bz.adapter_props()
                if self._note_adapter(props, now, heal=False):
                    return False, REFUSE_OPEN
            for d in self._bz.devices():
                if str(d.get("Address", "")).upper() == peer:
                    if self._is_bonded(d, peer):
                        return True, "bonded"
                    return False, REFUSE_NOT_PAIRED
            return False, REFUSE_NOT_PAIRED
        except Exception as e:
            logger.error("pairing: could not check %s (%s): refused", peer, e)
            return False, REFUSE_CHECK

    # -- the card ----------------------------------------------------------

    def status(self, now: Optional[float] = None) -> dict:
        now = self._now() if now is None else now
        with self._lock:
            out = {"ok": True, **self._brief(now)}
            out["old_agent"] = bool(self._legacy[0])
        try:
            phones = []
            for d in self._bz.devices():
                a = str(d.get("Address", "")).upper()
                if valid_addr(a) and self._is_bonded(d, a):
                    phones.append({"addr": a,
                                   "name": str(d.get("Alias") or d.get("Name") or "")[:40],
                                   "connected": d.get("Connected") is True})
            out["phones"] = sorted(phones, key=lambda p: p["addr"])
        except Exception as e:
            out["phones"] = None
            out["phones_error"] = str(e)[:120]
        return out

    def forget(self, addr: str) -> dict:
        if not valid_addr(addr):
            return {"ok": False, "error": "bad_addr"}
        addr = addr.upper()
        try:
            for d in self._bz.devices():
                if str(d.get("Address", "")).upper() == addr:
                    self._bz.remove_device(d["path"])
                    logger.warning("pairing: phone FORGOTTEN: %s (%s)", addr,
                                   str(d.get("Alias") or d.get("Name") or "no name")[:40])
                    cb = self.on_forget
                    if cb is not None:
                        try:
                            cb(addr)
                        except Exception as e:
                            logger.error("pairing: closing the live link of %s failed: %s",
                                         addr, e)
                    return {"ok": True}
            return {"ok": False, "error": "unknown_addr"}
        except Exception as e:
            logger.error("pairing: forget %s failed: %s", addr, e)
            return {"ok": False, "error": "bluez"}


def handle_ctl(window: PairingWindow, req) -> dict:
    """One control request from the drive process."""
    if not isinstance(req, dict):
        return {"ok": False, "error": "bad_request"}
    cmd = req.get("cmd")
    if cmd == "status":
        return window.status()
    if cmd == "open":
        return window.open()
    if cmd == "close":
        why = req.get("why")
        why = why if isinstance(why, str) and re.match(r"^[a-z_ ]{1,24}$", why) else "request"
        return window.close(why=why)
    if cmd == "forget":
        return window.forget(req.get("addr"))
    return {"ok": False, "error": "bad_cmd"}


# ---------------------------------------------------------------------------
# Local control socket
# ---------------------------------------------------------------------------

def peer_uid(sock) -> Optional[int]:
    """The uid of the process at the other end of a Unix socket (Linux)."""
    if not hasattr(socket, "SO_PEERCRED"):
        return None
    try:
        creds = sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
        return struct.unpack("3i", creds)[1]
    except OSError:
        return None


def drive_user_uids(user: Optional[str] = None) -> Tuple[int, ...]:
    """Root and the drive process's user (``WALL_E_BT_CTL_USER``, default pi)."""
    user = user or os.environ.get("WALL_E_BT_CTL_USER", "pi")
    uids = [0]
    try:
        import pwd
        uids.append(pwd.getpwnam(user).pw_uid)
    except (KeyError, ImportError):
        logger.error("pairing control: user %r not found; only root may ask", user)
    return tuple(uids)


class CtlServer:
    """One JSON request line, one JSON answer line, then close."""

    def __init__(self, handler: Callable[[dict], dict], *, addr: str = CTL_ADDR,
                 allowed_uids: Iterable[int] = (0,),
                 uid_fn: Callable[[socket.socket], Optional[int]] = peer_uid) -> None:
        self._handler = handler
        self._addr = addr
        self._uids = tuple(allowed_uids)
        self._uid_fn = uid_fn
        self._sock: Optional[socket.socket] = None
        self._stop = threading.Event()

    def start(self) -> bool:
        try:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.bind(self._addr)
            s.listen(4)
        except OSError as e:
            logger.error("pairing control socket failed: %s", e)
            return False
        self._sock = s
        threading.Thread(target=self._loop, name="BtPairCtl", daemon=True).start()
        return True

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.2)
                continue
            try:
                self.serve_one(conn)
            except Exception:
                logger.exception("pairing control request failed")
            finally:
                try:
                    conn.close()
                except OSError:
                    pass

    def serve_one(self, conn) -> None:
        uid = self._uid_fn(conn)
        if uid is None or uid not in self._uids:
            logger.warning("pairing control: request from uid %s refused", uid)
            return
        conn.settimeout(1.0)
        buf = b""
        while b"\n" not in buf and len(buf) <= CTL_MAX_LINE:
            chunk = conn.recv(CTL_MAX_LINE)
            if not chunk:
                break
            buf += chunk
        line = buf.split(b"\n", 1)[0]
        try:
            req = json.loads(line.decode("utf-8")) if len(line) <= CTL_MAX_LINE else None
        except ValueError:
            req = None
        out = self._handler(req)
        conn.sendall((json.dumps(out) + "\n").encode("utf-8"))


def ctl_request(req: dict, *, addr: str = CTL_ADDR, timeout: float = 2.0,
                server_uids: Iterable[int] = (0,),
                uid_fn: Callable[[socket.socket], Optional[int]] = peer_uid) -> dict:
    """Ask wall-e-spp. Any failure: ``{"ok": False, "error": "relay_unreachable"}``.
    The answer counts only when the server is root (``server_uids``)."""
    s = None
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(addr)
        uid = uid_fn(s)
        if uid is None or uid not in tuple(server_uids):
            logger.error("pairing control: the server at the socket is uid %s, not root", uid)
            return {"ok": False, "error": "relay_unreachable"}
        s.sendall((json.dumps(req) + "\n").encode("utf-8"))
        buf = b""
        while b"\n" not in buf and len(buf) < 65536:
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
        out = json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))
        return out if isinstance(out, dict) else {"ok": False, "error": "relay_unreachable"}
    except (OSError, ValueError):
        return {"ok": False, "error": "relay_unreachable"}
    finally:
        if s is not None:
            try:
                s.close()
            except OSError:
                pass


# ---------------------------------------------------------------------------
# Drive-process side
# ---------------------------------------------------------------------------

class PairingGate:
    """The drive process's side: never opens a window unless the robot is
    known to be disarmed, and closes it when the robot arms.

    ``armed_fn()`` returns True (armed), False (disarmed) or None (unknown,
    e.g. stale telemetry). Only a known False opens a window or leaves one
    open; anything else closes it (fix 1). ``request_fn(req)`` asks
    wall-e-spp. Requests are serialised, so a close can never overtake an
    open in flight (fix 6).
    """

    TICK_S = 0.25
    SWEEP_S = 2.0

    def __init__(self, armed_fn: Callable[[], Optional[bool]],
                 request_fn: Callable[[dict], dict] = ctl_request, *,
                 now_fn: Callable[[], float] = time.monotonic) -> None:
        self._armed = armed_fn
        self._req = request_fn
        self._now = now_fn
        self._lock = threading.Lock()
        self._req_lock = threading.Lock()   # one request at a time (fix 6)
        self._believed_open = False
        self._last_sweep = float("-inf")
        self._stop = threading.Event()

    def _armed_state(self) -> Optional[bool]:
        try:
            a = self._armed()
        except Exception:
            logger.exception("pairing: armed state unreadable")
            return None
        return bool(a) if type(a).__name__ in ("bool", "bool_") else None   # numpy bool too

    def status(self) -> dict:
        r = dict(self._req({"cmd": "status"}))
        r["available"] = r.get("error") != "relay_unreachable"
        r["armed"] = self._armed_state()
        if r.get("window_open") is True:
            with self._lock:
                self._believed_open = True
        return r

    def open(self) -> dict:
        with self._req_lock:
            a = self._armed_state()
            if a is not False:
                why = "armed" if a else "robot_state_unknown"
                logger.warning("pairing: window not opened: %s", why)
                return {"ok": False, "error": why, "armed": a}
            with self._lock:
                self._believed_open = True   # before the request: an arm now closes it
            r = dict(self._req({"cmd": "open"}))
            r["armed"] = a
            # Armed (or unknown) while the open was in flight: shut it now.
            a2 = self._armed_state()
            if a2 is not False:
                self._close_locked("armed" if a2 else "state unknown")
                r["window_open"] = False
                r["armed"] = a2
            return r

    def _close_locked(self, why: str) -> dict:
        r = dict(self._req({"cmd": "close", "why": why}))
        if r.get("ok"):
            with self._lock:
                self._believed_open = False
        return r

    def close(self, why: str = "request") -> dict:
        with self._req_lock:
            return self._close_locked(why)

    def forget(self, addr) -> dict:
        if self._armed_state() is not False:
            return {"ok": False, "error": "armed"}
        if not valid_addr(addr):
            return {"ok": False, "error": "bad_addr"}
        return dict(self._req({"cmd": "forget", "addr": addr}))

    def tick(self, now: Optional[float] = None) -> None:
        """Not known disarmed: close a window we opened at once, and sweep
        every 2 s in case one was opened by an earlier run of this process."""
        now = self._now() if now is None else now
        a = self._armed_state()
        if a is False:
            return
        with self._lock:
            due = self._believed_open or now - self._last_sweep >= self.SWEEP_S
            if not due:
                return
            self._last_sweep = now
        self.close("armed" if a else "state unknown")

    def start(self) -> None:
        def loop():
            while not self._stop.is_set():
                try:
                    self.tick()
                except Exception:
                    logger.exception("pairing gate tick failed")
                self._stop.wait(self.TICK_S)
        threading.Thread(target=loop, name="BtPairGate", daemon=True).start()

    def stop(self) -> None:
        self._stop.set()


# ---------------------------------------------------------------------------
# Install-time helper (bin/install_bt_pairing.sh, root): clean slate
# ---------------------------------------------------------------------------

def short_addr(addr: str) -> str:
    """Only the last two bytes of an address go to the screen."""
    return "..:" + ":".join(str(addr).upper().split(":")[-2:])


def bonded_devices(bz) -> List[dict]:
    w = PairingWindow(bz)
    out = []
    for d in bz.devices():
        a = str(d.get("Address", "")).upper()
        if valid_addr(a) and (w._is_bonded(d, a) or d.get("Paired") is True):
            out.append(d)
    return out


def clean_bonds(bz, keep: Iterable[str] = (), *, remove: bool = True,
                say: Callable[[str], None] = print) -> int:
    """Remove every paired / bonded device on the adapter except ``keep``
    (the BMS). Prints names and the last two address bytes only. Returns how
    many are left."""
    keep = {str(k).upper() for k in keep if k}
    left = 0
    for d in bonded_devices(bz):
        a = str(d.get("Address", "")).upper()
        name = str(d.get("Alias") or d.get("Name") or "no name")[:40]
        if a in keep:
            say("  kept (battery BMS): %s %s" % (name, short_addr(a)))
            left += 1
        elif remove:
            bz.remove_device(d["path"])
            say("  removed: %s %s" % (name, short_addr(a)))
        else:
            say("  paired: %s %s" % (name, short_addr(a)))
            left += 1
    if remove:
        say("  %d paired device(s) left" % left)
    return left


def main(argv: Optional[List[str]] = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="install helper: list or remove bonds")
    ap.add_argument("action", choices=("list-bonds", "clean-bonds"))
    ap.add_argument("--adapter", default="")
    ap.add_argument("--keep", action="append", default=[])
    a = ap.parse_args(argv)
    try:
        bz = BluezDbus(a.adapter)
    except Exception as e:
        print("  BlueZ / adapter %r not available: %s" % (a.adapter or "(first)", e))
        return 2
    print("  adapter %s %s" % (bz.name, short_addr(bz.address)))
    clean_bonds(bz, a.keep, remove=(a.action == "clean-bonds"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
