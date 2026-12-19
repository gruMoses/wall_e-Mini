"""
Daly BMS Bluetooth service for WALL-E Mini.

Polls the JHB-R24TH-V1.3 BMS (Daly-app compatible) over BLE (bleak) in a background thread.
Thread-safe access to the latest battery state via get_state() / is_charging().

Fail-open charger inhibit: if the BMS has been unreachable for longer than
bms_timeout_s, is_charging() returns False so a lost BLE link never bricks
the robot.

Charge-detect debounce: is_charging() only reports True once pack current has
read above charge_detect_min_current_a for charge_detect_min_consecutive_polls
consecutive polls, so a single spurious positive-current sample (regen/noise
blip while driving) cannot latch a false charger-inhibit and stop the robot.

References:
  - bms_scan.py at repo root for the Daly wire protocol
  - config.BmsConfig for tunable parameters
"""

import asyncio
import copy
import logging
import re
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

logger = logging.getLogger(__name__)

# Daly BLE service UUID fragment (0xFFF0 family)
_DALY_SERVICE_UUID_FRAGMENT = "fff0"

# Daly command bytes (A5 40 <cmd> 08 00*8 <checksum>)
_DALY_CMD = {
    "soc":               bytes([0xA5, 0x40, 0x90, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7D]),
    "cell_voltage_range":bytes([0xA5, 0x40, 0x91, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7E]),
    "temp_range":        bytes([0xA5, 0x40, 0x92, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F]),
    "mosfet_status":     bytes([0xA5, 0x40, 0x93, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80]),
    "status":            bytes([0xA5, 0x40, 0x94, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x81]),
    "errors":            bytes([0xA5, 0x40, 0x98, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x85]),
}

# Daly 0x98 alarm bit layout: (byte_index, bit_number, label)
# Standard Daly Smart BMS protocol (verified against maland16/daly-bms-uart,
# python-daly-bms, and raw 0x98 response cross-checked against live BMS state).
# Pattern: even bit = Warning (L1), odd bit = Trip/Protection (L2)
# Daly 0x93 byte 0: the BMS's own charge/discharge classification.
_DALY_MODES = {0: "idle", 1: "charging", 2: "discharging"}

_DALY_0x98_ALARM_BITS: List[Tuple[int, int, str]] = [
    # Byte 0 — Voltage (bits 0-3: cell; bits 4-7: pack)
    (0, 0, "Cell OVP Warning"),    (0, 1, "Cell OVP Trip"),
    (0, 2, "Cell UVP Warning"),    (0, 3, "Cell UVP Trip"),
    (0, 4, "Pack OVP Warning"),    (0, 5, "Pack OVP Trip"),
    (0, 6, "Pack UVP Warning"),    (0, 7, "Pack UVP Trip"),
    # Byte 1 — Temperature (bits 0-3: charge; bits 4-7: discharge)
    (1, 0, "Charge OTP Warning"),  (1, 1, "Charge OTP Trip"),
    (1, 2, "Charge UTP Warning"),  (1, 3, "Charge UTP Trip"),
    (1, 4, "Discharge OTP Warning"), (1, 5, "Discharge OTP Trip"),
    (1, 6, "Discharge UTP Warning"), (1, 7, "Discharge UTP Trip"),
    # Byte 2 — Current (bits 0-3: OCP) + SOC (bits 4-7)
    (2, 0, "Charge OCP Warning"),  (2, 1, "Charge OCP Trip"),
    (2, 2, "Discharge OCP Warning"), (2, 3, "Discharge OCP Trip"),
    (2, 4, "SOC High Warning"),    (2, 5, "SOC High Trip"),
    (2, 6, "SOC Low Warning"),     (2, 7, "SOC Low Trip"),
    # Byte 3 — Differential alarms
    (3, 0, "Cell Voltage Diff Warning"), (3, 1, "Cell Voltage Diff Trip"),
    (3, 2, "Temp Sensor Diff Warning"),  (3, 3, "Temp Sensor Diff Trip"),
    # Byte 4 — Hardware / FET
    (4, 0, "Charge FET Failure"),
    (4, 1, "Discharge FET Failure"),
    (4, 2, "Cell Mismatch"),
]


@dataclass
class BmsState:
    """Latest snapshot of BMS telemetry.

    All numeric fields are None until the first successful poll.
    ``connected`` reflects the current BLE link status.
    """
    # Pack-level
    pack_voltage_v: Optional[float] = None
    pack_current_a: Optional[float] = None   # positive = charging, negative = discharging
    soc_pct: Optional[float] = None

    # Cell voltages (mV)
    cell_max_mv: Optional[int] = None
    cell_min_mv: Optional[int] = None
    cell_delta_mv: Optional[int] = None

    # Temperature (°C)
    temp_max_c: Optional[int] = None
    temp_min_c: Optional[int] = None

    # MOSFET / charger state
    charge_fet_on: Optional[bool] = None
    discharge_fet_on: Optional[bool] = None
    # Daly 0x93 byte 0: the BMS's own classification of the pack
    # ("idle" / "charging" / "discharging"). Daly 0x94 bytes 2 and 3: the
    # charger and load "connected" flags. Logged only (2026-09-25): the
    # charger inhibit follows current, so a full pack on the charger is not
    # inhibited. Whether this BMS sets the charger flag with 0 A on a full
    # pack is not yet verified on the robot.
    bms_mode: Optional[str] = None
    charger_connected: Optional[bool] = None
    load_connected: Optional[bool] = None

    # Pack info
    num_cells: Optional[int] = None
    cycle_count: Optional[int] = None

    # Active protection flags (list of human-readable names)
    error_flags: List[str] = field(default_factory=list)

    # Metadata
    last_update_epoch_s: float = 0.0
    connected: bool = False


@dataclass
class BmsLinkHealth:
    """Freshness of the BMS data, for telemetry and the journal only.

    ``state`` is ``"pending"`` (never polled, still inside ``bms_timeout_s``
    of the service start), ``"up"`` (last good poll inside ``bms_timeout_s``)
    or ``"dark"`` (no good poll for longer than ``bms_timeout_s``). While the
    link is dark, ``is_charging()`` fails open and the FET values in
    ``get_state()`` are the last polled values, not live ones.

    This is observation only: nothing reads it to decide motion.
    """
    state: str
    # Seconds since the last good poll; None if the BMS was never polled.
    data_age_s: Optional[float]
    # Seconds without a good poll (since the service start when never
    # polled); None unless state is "dark".
    dark_for_s: Optional[float]


def bleak_client_kwargs(cfg) -> dict:
    """BleakClient keyword arguments. ``adapter`` only when
    ``bms_adapter`` names one (2026-12-19), so the default call is the same
    as before. A value that is not an hci name is ignored with an error
    line (bleak takes names only)."""
    kw = {"timeout": cfg.bms_timeout_s}
    name = str(getattr(cfg, "bms_adapter", "") or "").strip()
    if name:
        if re.match(r"^hci[0-9]{1,3}$", name):
            kw["adapter"] = name
        else:
            logger.error("bms_adapter=%r is not an hci name; using the default adapter", name)
    return kw


class BmsService:
    """Threaded Daly BMS reader.

    Runs an asyncio event loop in a daemon thread and polls the BMS over BLE
    at the configured interval.  The main thread accesses state exclusively
    through ``get_state()`` and ``is_charging()``.

    Usage::

        svc = BmsService(config.bms)
        svc.start()

        state = svc.get_state()
        if svc.is_charging():
            ...

        svc.stop()
    """

    _BACKOFF_INITIAL_S: float = 5.0
    _BACKOFF_MAX_S: float = 60.0
    # Journal reminder interval while the link stays dark (check_link()).
    _DARK_REMINDER_S: float = 600.0

    def __init__(self, bms_config) -> None:
        """
        Args:
            bms_config: a ``BmsConfig`` instance (or any object with the same
                attributes: ``bms_mac_address``, ``bms_poll_interval_s``,
                ``bms_timeout_s``, ``charger_inhibit_enabled``).
        """
        self._cfg = bms_config
        self._state = BmsState()
        # Last logged Daly charger flag (None until the first 0x94 response).
        self._last_charger_flag: Optional[bool] = None
        # Last 0x98 flag set seen by the flag log (None until the first answer).
        self._last_logged_flags: Optional[Tuple[str, ...]] = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._poll_task: Optional[asyncio.Task] = None  # type: ignore[type-arg]
        # Monotonic timestamp of the last successful poll (0.0 = never polled)
        self._last_success_monotonic: float = 0.0
        # Charge-detect debounce: number of consecutive successful polls that
        # have read pack current above charge_detect_min_current_a with the
        # charge FET on. Reset to 0 on any non-charging-looking poll. Guarded
        # by self._lock alongside self._state (mutated on the BMS poll thread,
        # read from is_charging() on the main control-loop thread).
        self._consecutive_charge_polls: int = 0
        # Debounced verdict: True only once _consecutive_charge_polls has
        # reached charge_detect_min_consecutive_polls. This is what
        # is_charging() reports (subject to the fail-open checks below) —
        # a single spurious positive-current sample can no longer trip it.
        self._confirmed_charging: bool = False
        # Link-health bookkeeping for check_link() (main-loop thread only).
        # Monotonic time of the service object creation: a link that never
        # polls counts as dark bms_timeout_s after this.
        self._created_monotonic: float = time.monotonic()
        self._link_reported_dark: bool = False
        self._link_dark_reminder_at: float = 0.0

    # ------------------------------------------------------------------ #
    # Public API
    # ------------------------------------------------------------------ #

    def start(self) -> None:
        """Start the background polling thread (idempotent)."""
        if self._thread is not None:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run_loop, name="BmsService", daemon=True
        )
        self._thread.start()
        logger.info("BMS service started (MAC: %s)", self._cfg.bms_mac_address or "unset")

    def stop(self) -> None:
        """Stop the background thread and close the BLE connection."""
        self._stop_event.set()
        loop = self._loop
        if loop is not None and not loop.is_closed():
            task = self._poll_task
            if task is not None and not task.done():
                loop.call_soon_threadsafe(task.cancel)
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        logger.info("BMS service stopped")

    def get_state(self) -> BmsState:
        """Return a snapshot of the latest BMS telemetry (thread-safe)."""
        with self._lock:
            return copy.copy(self._state)

    def get_cell_reading(self) -> tuple:
        """(lowest cell V or None, poll id or None, age s or None) from ONE
        locked snapshot, for VescCanDriver.set_bms_cell_reading. Separate
        get_state() and get_last_poll_age_s() calls can tear: a poll that
        lands between them pairs the old cell with the new age (Grok 01a1ccba).
        """
        with self._lock:
            st = self._state
            last = self._last_success_monotonic
            cmv = st.cell_min_mv if st is not None else None
            pid = (st.last_update_epoch_s or None) if st is not None else None
        age = None if last == 0.0 else max(0.0, time.monotonic() - last)
        return ((cmv / 1000.0) if cmv is not None else None), pid, age

    def get_last_poll_age_s(self) -> Optional[float]:
        """Seconds since the last successful poll (monotonic), None if never.

        Used by the pack-low cell trigger (VescCanDriver.set_bms_cell_reading)
        to ignore old samples while the BLE link is dark.
        """
        last = self._last_success_monotonic
        if last == 0.0:
            return None
        return max(0.0, time.monotonic() - last)

    def is_charging(self) -> bool:
        """Return True only once the BMS has *confirmed* active charging.

        Charging is defined as: charge FET enabled AND pack current above
        ``charge_detect_min_current_a``, sustained across at least
        ``charge_detect_min_consecutive_polls`` consecutive successful polls.

        This debounce exists because a single momentary positive-current
        sample (regen / measurement noise on a near-full pack) is NOT a
        charger being connected — see the 2026-06-13 field incident where a
        one-off +1.3A blip during a full-speed FOLLOW_ME chase latched
        charger_inhibit for a full ~8s poll interval and stopped the robot
        dead. Any single non-charging-looking poll immediately resets the
        streak (and thus this returns False right away) — the debounce only
        delays the ON transition, never the OFF transition.

        Fail-open behaviour: if the BMS has been unreachable for longer than
        ``bms_timeout_s``, or has never been polled, this returns False so a
        stale / dropped BLE link never prevents the robot from driving.
        """
        if not self._cfg.charger_inhibit_enabled:
            return False

        # Fail-open: no data yet or data is too old
        elapsed = time.monotonic() - self._last_success_monotonic
        if self._last_success_monotonic == 0.0 or elapsed > self._cfg.bms_timeout_s:
            return False

        with self._lock:
            return self._confirmed_charging

    def get_link_health(self, now_monotonic: Optional[float] = None) -> BmsLinkHealth:
        """Return the freshness of the BMS data. No side effects.

        Uses the same staleness limit (``bms_timeout_s``) as the fail-open
        check in ``is_charging()``, so ``state == "dark"`` is exactly the
        condition in which the charger inhibit cannot engage.
        """
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        timeout = float(self._cfg.bms_timeout_s)
        last = self._last_success_monotonic
        if last == 0.0:
            silent_for = max(0.0, now - self._created_monotonic)
            if silent_for <= timeout:
                return BmsLinkHealth(state="pending", data_age_s=None, dark_for_s=None)
            return BmsLinkHealth(state="dark", data_age_s=None, dark_for_s=silent_for)
        age = max(0.0, now - last)
        if age > timeout:
            return BmsLinkHealth(state="dark", data_age_s=age, dark_for_s=age)
        return BmsLinkHealth(state="up", data_age_s=age, dark_for_s=None)

    def check_link(self, now_monotonic: Optional[float] = None) -> BmsLinkHealth:
        """``get_link_health()`` plus journal WARNINGs on the link edges.

        Call once per control-loop tick from one thread. Logs one WARNING
        when the link goes dark, one every ``_DARK_REMINDER_S`` while it
        stays dark, and one when a good poll arrives again. Observation
        only: it changes no inhibit and no guard.
        """
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        health = self.get_link_health(now)
        if health.state == "dark":
            if not self._link_reported_dark:
                self._link_reported_dark = True
                self._link_dark_reminder_at = now + self._DARK_REMINDER_S
                with self._lock:
                    last_epoch = self._state.last_update_epoch_s
                last_txt = (
                    time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(last_epoch))
                    if last_epoch > 0.0 else "never"
                )
                logger.warning(
                    "BMS link DARK: no good poll for %.0f s (last good poll %s). "
                    "The charger inhibit fails open and the discharge-FET value is stale.",
                    health.dark_for_s or 0.0,
                    last_txt,
                )
            elif now >= self._link_dark_reminder_at:
                self._link_dark_reminder_at = now + self._DARK_REMINDER_S
                logger.warning(
                    "BMS link still DARK after %.0f min. The charger inhibit fails open.",
                    (health.dark_for_s or 0.0) / 60.0,
                )
        elif health.state == "up" and self._link_reported_dark:
            self._link_reported_dark = False
            logger.warning("BMS link restored (good poll %.0f s ago).", health.data_age_s or 0.0)
        return health

    # ------------------------------------------------------------------ #
    # Background asyncio loop
    # ------------------------------------------------------------------ #

    def _run_loop(self) -> None:
        loop = asyncio.new_event_loop()
        self._loop = loop
        try:
            self._poll_task = loop.create_task(self._poll_forever())
            loop.run_until_complete(self._poll_task)
        except asyncio.CancelledError:
            # Normal shutdown path: task was cancelled by stop()
            pass
        except Exception:
            logger.exception("BMS event loop exited unexpectedly")
        finally:
            self._poll_task = None
            loop.close()
            self._loop = None

    async def _poll_forever(self) -> None:
        mac = self._cfg.bms_mac_address
        if not mac:
            logger.warning("BMS MAC address not configured — BMS service idle")
            return

        backoff = self._BACKOFF_INITIAL_S
        while not self._stop_event.is_set():
            try:
                await self._connect_and_poll(mac)
                backoff = self._BACKOFF_INITIAL_S  # reset on clean disconnect
            except Exception as exc:
                with self._lock:
                    self._state.connected = False
                logger.warning(
                    "BMS connection to %s failed: %s — retrying in %.0fs", mac, exc, backoff
                )
                await self._interruptible_sleep(backoff)
                backoff = min(backoff * 2.0, self._BACKOFF_MAX_S)

    async def _connect_and_poll(self, mac: str) -> None:
        """Connect to the BMS, subscribe to notifications, and poll until stop."""
        try:
            from bleak import BleakClient  # type: ignore
        except ImportError:
            logger.error(
                "bleak is not installed — install with: pip install bleak"
            )
            await self._interruptible_sleep(30.0)
            return

        logger.info("Connecting to Daly BMS at %s...", mac)
        async with BleakClient(mac, **bleak_client_kwargs(self._cfg)) as client:
            tx_char, rx_char = self._find_daly_chars(client)
            if tx_char is None or rx_char is None:
                logger.warning(
                    "Daly TX/RX characteristics not found on %s — "
                    "check BMS MAC and that it is advertising the 0xFFF0 service",
                    mac,
                )
                return

            logger.info(
                "Daly BMS connected — polling every %.0fs", self._cfg.bms_poll_interval_s
            )
            with self._lock:
                self._state.connected = True

            response_buf: bytearray = bytearray()
            response_event: asyncio.Event = asyncio.Event()

            def _notification_handler(sender, data):  # noqa: ANN001
                response_buf.extend(data)
                response_event.set()

            await client.start_notify(rx_char, _notification_handler)
            try:
                while not self._stop_event.is_set():
                    await self._do_poll(client, tx_char, response_buf, response_event)
                    await self._interruptible_sleep(self._cfg.bms_poll_interval_s)
            finally:
                try:
                    await client.stop_notify(rx_char)
                except Exception:
                    pass

    async def _do_poll(
        self,
        client,
        tx_char: str,
        buf: bytearray,
        event: asyncio.Event,
    ) -> None:
        """Issue all Daly queries and atomically update shared state."""

        async def send_recv(cmd_bytes: bytes, timeout: float = 3.0) -> bytes:
            buf.clear()
            event.clear()
            await client.write_gatt_char(tx_char, cmd_bytes, response=False)
            try:
                await asyncio.wait_for(event.wait(), timeout=timeout)
                # Brief settle to accumulate any trailing BLE packets
                await asyncio.sleep(0.2)
            except asyncio.TimeoutError:
                pass
            return bytes(buf)

        new = BmsState()
        new.connected = True
        answered = False   # True once any query returns a parsable frame

        # --- SOC: pack voltage, current, state of charge ---
        resp = await send_recv(_DALY_CMD["soc"])
        if len(resp) >= 13 and resp[2] == 0x90:
            p = resp[4:12]
            answered = True
            new.pack_voltage_v = struct.unpack(">H", p[0:2])[0] * 0.1
            current_raw = struct.unpack(">H", p[4:6])[0]
            new.pack_current_a = (current_raw - 30000) * 0.1
            new.soc_pct = struct.unpack(">H", p[6:8])[0] * 0.1

        # --- Cell voltage range ---
        resp = await send_recv(_DALY_CMD["cell_voltage_range"])
        if len(resp) >= 13 and resp[2] == 0x91:
            p = resp[4:12]
            answered = True
            max_mv = struct.unpack(">H", p[0:2])[0]
            min_mv = struct.unpack(">H", p[3:5])[0]
            new.cell_max_mv = max_mv
            new.cell_min_mv = min_mv
            new.cell_delta_mv = max_mv - min_mv

        # --- Temperature range ---
        resp = await send_recv(_DALY_CMD["temp_range"])
        if len(resp) >= 13 and resp[2] == 0x92:
            p = resp[4:12]
            answered = True
            new.temp_max_c = p[0] - 40
            new.temp_min_c = p[2] - 40

        # --- MOSFET / charger status ---
        resp = await send_recv(_DALY_CMD["mosfet_status"])
        if len(resp) >= 13 and resp[2] == 0x93:
            p = resp[4:12]
            answered = True
            new.bms_mode = _DALY_MODES.get(p[0], f"unknown_{p[0]}")
            new.charge_fet_on = bool(p[1])
            new.discharge_fet_on = bool(p[2])

        # --- Pack status: cell count, charger/load flags, cycle count ---
        resp = await send_recv(_DALY_CMD["status"])
        if len(resp) >= 13 and resp[2] == 0x94:
            p = resp[4:12]
            answered = True
            new.num_cells = p[0]
            new.charger_connected = bool(p[2])
            new.load_connected = bool(p[3])
            new.cycle_count = struct.unpack(">H", p[5:7])[0]

        # --- Active protection / error flags ---
        resp = await send_recv(_DALY_CMD["errors"])
        flags_answered = False
        if len(resp) >= 13 and resp[2] == 0x98:
            p = resp[4:12]
            answered = True
            flags_answered = True
            new.error_flags = [
                label
                for byte_idx, bit, label in _DALY_0x98_ALARM_BITS
                if byte_idx < len(p) and p[byte_idx] & (1 << bit)
            ]

        new.last_update_epoch_s = time.time()

        logger.info(
            "BMS poll: %.1fV %.1fA SOC=%.1f%% "
            "cells=[%s,%s]mV Δ%smV temp=[%s,%s]°C "
            "chgFET=%s disFET=%s cycles=%s errors=%s",
            new.pack_voltage_v or 0.0,
            new.pack_current_a or 0.0,
            new.soc_pct or 0.0,
            new.cell_min_mv, new.cell_max_mv, new.cell_delta_mv,
            new.temp_min_c, new.temp_max_c,
            new.charge_fet_on, new.discharge_fet_on,
            new.cycle_count,
            ", ".join(new.error_flags) if new.error_flags else "none",
        )

        # A trip, a FET failure or a cell mismatch is a fault: ERROR on every
        # poll. Level-1 warnings alone are an advisory: one WARNING per change
        # and one when they clear. This pack shows "Cell OVP Warning" from
        # 4.15 V per cell on every full charge and keeps it down to 4.05 V;
        # as an ERROR on every poll that was about 5000 lines a day, which hid
        # real faults (2026-12-05). A poll without a 0x98 answer changes
        # nothing here: its empty list is not "cleared".
        if flags_answered:
            flags = tuple(new.error_flags)
            if flags and not all(f.endswith("Warning") for f in flags):
                logger.error("BMS protection flags active: %s", ", ".join(flags))
            elif flags != self._last_logged_flags:
                if flags:
                    logger.warning(
                        "BMS warning flags active (advisory, no trip): %s", ", ".join(flags)
                    )
                elif self._last_logged_flags:
                    logger.warning(
                        "BMS flags cleared (were: %s)", ", ".join(self._last_logged_flags)
                    )
            self._last_logged_flags = flags

        # WARNING (the app drops INFO) on each change of the charger flag, so
        # an unplug/replug test shows up in the journal.
        if (
            new.charger_connected is not None
            and new.charger_connected != self._last_charger_flag
        ):
            logger.warning(
                "BMS charger flag: %s (mode %s, %.2f V, %.1f A, SOC %.0f%%)",
                "connected" if new.charger_connected else "disconnected",
                new.bms_mode,
                new.pack_voltage_v or 0.0,
                new.pack_current_a or 0.0,
                new.soc_pct or 0.0,
            )
            self._last_charger_flag = new.charger_connected

        # Charge-detect debounce: this poll "looks like charging" only when the
        # charge FET is on AND pack current exceeds the noise-rejecting
        # threshold. A single blip (e.g. +1.3A regen while driving) fails this
        # check and immediately resets the streak to 0, so is_charging() drops
        # back to False right away — only the ON transition is delayed.
        min_current = float(getattr(self._cfg, "charge_detect_min_current_a", 2.0))
        min_polls = max(1, int(getattr(self._cfg, "charge_detect_min_consecutive_polls", 2)))
        poll_looks_like_charging = bool(
            new.charge_fet_on
            and new.pack_current_a is not None
            and new.pack_current_a > min_current
        )

        # A poll where no query was answered is not a success: it would stamp
        # the link "up" while every value is None and hide a dark BMS
        # (2026-11-11 review). Keep the last good state; its age keeps growing.
        if not answered:
            if not getattr(self, "_silent_poll_warned", False):
                self._silent_poll_warned = True
                logger.warning("BMS poll: no query answered — not counted as a successful poll "
                               "(logged once until a poll is answered)")
            return
        self._silent_poll_warned = False

        with self._lock:
            self._state = new
            if poll_looks_like_charging:
                self._consecutive_charge_polls += 1
            else:
                self._consecutive_charge_polls = 0
            self._confirmed_charging = self._consecutive_charge_polls >= min_polls
            # Stamped under the same lock as the state, so get_cell_reading()
            # never pairs one poll's cell with another poll's age.
            self._last_success_monotonic = time.monotonic()

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #

    @staticmethod
    def _find_daly_chars(client) -> Tuple[Optional[str], Optional[str]]:
        """Return (tx_uuid, rx_uuid) for the Daly 0xFFF0 BLE service.

        Explicitly prefers fff2 for TX — the Daly BMS exposes both fff2 and
        fff3 as writable, but only responds to commands sent on fff2.
        """
        tx_char: Optional[str] = None
        rx_char: Optional[str] = None
        for service in client.services:
            if _DALY_SERVICE_UUID_FRAGMENT not in service.uuid.lower():
                continue
            write_chars = []
            for char in service.characteristics:
                props = char.properties
                if "write" in props or "write-without-response" in props:
                    write_chars.append(char.uuid)
                if rx_char is None and "notify" in props:
                    rx_char = char.uuid
            # Prefer fff2 (command TX); fff3 is writable but BMS ignores it
            for uuid in write_chars:
                if "fff2" in uuid.lower():
                    tx_char = uuid
                    break
            if tx_char is None and write_chars:
                tx_char = write_chars[0]
            if tx_char and rx_char:
                break
        return tx_char, rx_char

    async def _interruptible_sleep(self, seconds: float) -> None:
        """Sleep that wakes early when stop_event is set."""
        deadline = time.monotonic() + seconds
        while not self._stop_event.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            await asyncio.sleep(min(0.1, remaining))
