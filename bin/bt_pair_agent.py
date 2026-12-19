#!/usr/bin/env python3
"""WALL-E Bluetooth pairing agent (2026-12-19).

Replaces the robot-only /usr/local/bin/bt_pin_agent.py. Installed by hand
with bin/install_bt_pairing.sh, as /usr/local/sbin/walle-bt-pair-agent
(design: docs/phone_bluetooth_link_design.md section 9).

* Capability NoInputNoOutput ("Just Works"), as before: the robot has no
  screen or keyboard.
* It confirms a pairing only while the device's adapter is pairable, that
  is during a pairing window opened from the Drive page. Outside a window
  it refuses. The kernel asks the agent, for example, when a device with a
  stored key's address tries to pair again.
* No PIN and no passkey: legacy PIN pairing is refused.
* A service connection is authorised only for a bonded device, or while a
  window is open.
* Any error while checking: refused.

It never changes an adapter setting, never scans, never restarts anything.
"""

import sys

import dbus
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib

BLUEZ = "org.bluez"
AGENT_PATH = "/walle/pair_agent"
CAPABILITY = "NoInputNoOutput"
PROPS = "org.freedesktop.DBus.Properties"


class Rejected(dbus.DBusException):
    _dbus_error_name = "org.bluez.Error.Rejected"


def log(msg):
    print(msg, flush=True)


class Agent(dbus.service.Object):
    def __init__(self, bus, path):
        super().__init__(bus, path)
        self._bus = bus

    def _prop(self, path, iface, name):
        obj = self._bus.get_object(BLUEZ, path)
        return dbus.Interface(obj, PROPS).Get(iface, name, timeout=2.0)

    def _window_open(self, device):
        try:
            adapter = str(device).rsplit("/", 1)[0]
            return bool(self._prop(adapter, "org.bluez.Adapter1", "Pairable"))
        except Exception as e:
            log("agent: cannot read Pairable for %s (%s): refusing" % (device, e))
            return False

    def _bonded(self, device):
        try:
            try:
                return bool(self._prop(device, "org.bluez.Device1", "Bonded"))
            except dbus.DBusException:
                return bool(self._prop(device, "org.bluez.Device1", "Paired"))
        except Exception as e:
            log("agent: cannot read the bond of %s (%s): refusing" % (device, e))
            return False

    def _pairing(self, what, device):
        if self._window_open(device):
            log("agent: %s for %s: accepted (pairing window open)" % (what, device))
            return
        log("agent: %s for %s: REFUSED (no pairing window)" % (what, device))
        raise Rejected("no pairing window")

    @dbus.service.method("org.bluez.Agent1", in_signature="", out_signature="")
    def Release(self):
        log("agent: released")

    @dbus.service.method("org.bluez.Agent1", in_signature="o", out_signature="s")
    def RequestPinCode(self, device):
        log("agent: PIN requested by %s: refused (no PIN pairing)" % device)
        raise Rejected("no PIN pairing")

    @dbus.service.method("org.bluez.Agent1", in_signature="o", out_signature="u")
    def RequestPasskey(self, device):
        log("agent: passkey requested by %s: refused" % device)
        raise Rejected("no passkey")

    @dbus.service.method("org.bluez.Agent1", in_signature="os", out_signature="")
    def DisplayPinCode(self, device, pincode):
        log("agent: DisplayPinCode for %s (not shown)" % device)

    @dbus.service.method("org.bluez.Agent1", in_signature="ouq", out_signature="")
    def DisplayPasskey(self, device, passkey, entered):
        pass

    @dbus.service.method("org.bluez.Agent1", in_signature="ou", out_signature="")
    def RequestConfirmation(self, device, passkey):
        self._pairing("RequestConfirmation", device)

    @dbus.service.method("org.bluez.Agent1", in_signature="o", out_signature="")
    def RequestAuthorization(self, device):
        self._pairing("RequestAuthorization", device)

    @dbus.service.method("org.bluez.Agent1", in_signature="os", out_signature="")
    def AuthorizeService(self, device, uuid):
        if self._bonded(device) or self._window_open(device):
            return
        log("agent: service %s for unbonded %s: REFUSED" % (uuid, device))
        raise Rejected("not bonded")

    @dbus.service.method("org.bluez.Agent1", in_signature="", out_signature="")
    def Cancel(self):
        log("agent: pairing cancelled")


def main():
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    Agent(bus, AGENT_PATH)
    mgr = dbus.Interface(bus.get_object(BLUEZ, "/org/bluez"), "org.bluez.AgentManager1")
    mgr.RegisterAgent(AGENT_PATH, CAPABILITY)
    mgr.RequestDefaultAgent(AGENT_PATH)
    log("agent: registered (%s); pairing only while a window is open" % CAPABILITY)
    GLib.MainLoop().run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
