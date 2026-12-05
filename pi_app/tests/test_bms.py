"""
Tests for the Daly BMS service (pi_app/hardware/bms.py).

BLE (bleak) is mocked throughout so these tests run without hardware.
"""

import asyncio
import struct
import sys
import threading
import time
import types
import unittest
from dataclasses import dataclass
from typing import Optional
from unittest.mock import AsyncMock, MagicMock, patch

# ---------------------------------------------------------------------------
# Stub out bleak before importing bms so the module loads on any machine.
# ---------------------------------------------------------------------------
fake_bleak = types.ModuleType("bleak")


class _FakeBleakClient:
    """Minimal BleakClient shim used by tests that need protocol-level control."""

    def __init__(self, address, timeout=15):
        self.address = address
        self.services = []
        self.is_connected = True
        self._notify_handler = None

    async def __aenter__(self):
        return self

    async def __aexit__(self, *args):
        pass

    async def start_notify(self, char, handler):
        self._notify_handler = handler

    async def stop_notify(self, char):
        pass

    async def write_gatt_char(self, char, data, response=False):
        pass


fake_bleak.BleakClient = _FakeBleakClient
fake_bleak.BleakScanner = MagicMock()
sys.modules.setdefault("bleak", fake_bleak)

# Now import the module under test.
from pi_app.hardware.bms import BmsService, BmsState, _DALY_CMD  # noqa: E402


# ---------------------------------------------------------------------------
# Minimal BmsConfig stand-in
# ---------------------------------------------------------------------------

@dataclass
class _BmsCfg:
    enabled: bool = True
    bms_mac_address: str = "AA:BB:CC:DD:EE:FF"
    bms_poll_interval_s: float = 0.05
    bms_timeout_s: float = 30.0
    charger_inhibit_enabled: bool = True
    charge_detect_min_current_a: float = 2.0
    charge_detect_min_consecutive_polls: int = 2


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_daly_response(cmd_byte: int, payload: bytes) -> bytes:
    """Build a minimal Daly response frame: A5 01 <cmd> 08 <8-byte payload> <checksum>."""
    header = bytes([0xA5, 0x01, cmd_byte, 0x08])
    # Checksum is not validated in the parser, so zero is fine for tests.
    return header + payload + bytes([0x00])


def _soc_payload(
    voltage_raw: int = 370,   # 37.0 V  (×0.1)
    current_raw: int = 30100, # 10.0 A charging (30000 offset, ×0.1)
    soc_raw: int = 800,        # 80.0 %  (×0.1)
) -> bytes:
    """8-byte payload for SOC response (0x90)."""
    # Layout: voltage[2] gap[2] current[2] soc[2]
    return struct.pack(">HHHHxx", voltage_raw, 0, current_raw, soc_raw)[:8]


def _cell_range_payload(max_mv: int = 3850, min_mv: int = 3800) -> bytes:
    """8-byte payload for cell voltage range (0x91)."""
    # Layout: max_v[2] max_cell[1] min_v[2] min_cell[1] padding[2]
    buf = bytearray(8)
    struct.pack_into(">H", buf, 0, max_mv)
    buf[2] = 1
    struct.pack_into(">H", buf, 3, min_mv)
    buf[5] = 4
    return bytes(buf)


def _temp_payload(max_raw: int = 65, min_raw: int = 63) -> bytes:
    """8-byte payload for temperature range (0x92). raw = °C + 40."""
    buf = bytearray(8)
    buf[0] = max_raw
    buf[2] = min_raw
    return bytes(buf)


def _mosfet_payload(charge_on: bool = True, discharge_on: bool = True, mode: int = 0) -> bytes:
    """8-byte payload for MOSFET status (0x93).

    cb8d2f6 fix(bms): byte 0 is a mode enum (not a bitmask); charge FET on/off
    is at byte 1 and discharge FET on/off is at byte 2 (plain boolean).
    """
    buf = bytearray(8)
    # byte 0: mode enum (0 idle, 1 charging, 2 discharging)
    buf[0] = mode & 0xFF
    buf[1] = 0x01 if charge_on else 0x00
    buf[2] = 0x01 if discharge_on else 0x00
    return bytes(buf)


def _status_payload(num_cells: int = 8, cycles: int = 42, charger: int = 0, load: int = 0) -> bytes:
    """8-byte payload for pack status (0x94). Bytes 2/3: charger/load flags."""
    buf = bytearray(8)
    buf[0] = num_cells
    buf[2] = charger & 0xFF
    buf[3] = load & 0xFF
    struct.pack_into(">H", buf, 5, cycles)
    return bytes(buf)


def _all_responses(mosfet: bytes = None, status: bytes = None) -> dict:
    """A response for every polled Daly command, so no 3 s timeout fires."""
    return {
        "soc": _make_daly_response(0x90, _soc_payload()),
        "cell_voltage_range": _make_daly_response(0x91, _cell_range_payload()),
        "temp_range": _make_daly_response(0x92, _temp_payload()),
        "mosfet_status": mosfet or _make_daly_response(0x93, _mosfet_payload()),
        "status": status or _make_daly_response(0x94, _status_payload()),
        "errors": _make_daly_response(0x98, _errors_payload()),
    }


def _errors_payload(flags: int = 0) -> bytes:
    """8-byte payload for errors (0x98).

    ``flags`` is written directly into buf[0] (the voltage-alarm byte).
    cb8d2f6: command changed from 0x97 → 0x98; b3718aa: bit table corrected.
    """
    buf = bytearray(8)
    buf[0] = flags & 0xFF
    return bytes(buf)


# ---------------------------------------------------------------------------
# Unit tests: data parsing
# ---------------------------------------------------------------------------

class TestDalyParsing(unittest.TestCase):
    """Test that _do_poll correctly parses Daly response frames."""

    def _run_poll_with_responses(self, responses: dict) -> BmsState:
        """
        Run BmsService._do_poll() against synthetic responses and return
        the resulting BmsState.

        ``responses`` maps command name → bytes to feed as the notification.
        """
        cfg = _BmsCfg()
        svc = BmsService(cfg)

        async def run():
            buf = bytearray()
            event = asyncio.Event()

            # Fake write_gatt_char: immediately inject the response for the sent cmd
            _cmd_to_name = {v: k for k, v in _DALY_CMD.items()}

            async def fake_write(char, data, response=False):
                name = _cmd_to_name.get(bytes(data))
                if name and name in responses:
                    buf.clear()
                    buf.extend(responses[name])
                    event.set()
                else:
                    # No response configured — leave buf empty so timeout fires
                    pass

            client = MagicMock()
            client.write_gatt_char = fake_write

            await svc._do_poll(client, "fake-char", buf, event)

        asyncio.run(run())
        return svc.get_state()

    def test_soc_parsed(self):
        resp = _make_daly_response(0x90, _soc_payload(370, 30100, 800))
        state = self._run_poll_with_responses({"soc": resp})
        self.assertAlmostEqual(state.pack_voltage_v, 37.0, places=1)
        self.assertAlmostEqual(state.pack_current_a, 10.0, places=1)
        self.assertAlmostEqual(state.soc_pct, 80.0, places=1)

    def test_discharging_current_negative(self):
        # current_raw = 29900 → (29900 - 30000) * 0.1 = -10.0 A
        resp = _make_daly_response(0x90, _soc_payload(current_raw=29900))
        state = self._run_poll_with_responses({"soc": resp})
        self.assertAlmostEqual(state.pack_current_a, -10.0, places=1)

    def test_cell_voltage_range_parsed(self):
        resp = _make_daly_response(0x91, _cell_range_payload(3850, 3800))
        state = self._run_poll_with_responses({"cell_voltage_range": resp})
        self.assertEqual(state.cell_max_mv, 3850)
        self.assertEqual(state.cell_min_mv, 3800)
        self.assertEqual(state.cell_delta_mv, 50)

    def test_temperature_parsed(self):
        # raw 65 → 65-40 = 25°C, raw 63 → 23°C
        resp = _make_daly_response(0x92, _temp_payload(65, 63))
        state = self._run_poll_with_responses({"temp_range": resp})
        self.assertEqual(state.temp_max_c, 25)
        self.assertEqual(state.temp_min_c, 23)

    def test_mosfet_both_on(self):
        resp = _make_daly_response(0x93, _mosfet_payload(charge_on=True, discharge_on=True))
        state = self._run_poll_with_responses({"mosfet_status": resp})
        self.assertTrue(state.charge_fet_on)
        self.assertTrue(state.discharge_fet_on)

    def test_mosfet_charge_off(self):
        resp = _make_daly_response(0x93, _mosfet_payload(charge_on=False, discharge_on=True))
        state = self._run_poll_with_responses({"mosfet_status": resp})
        self.assertFalse(state.charge_fet_on)
        self.assertTrue(state.discharge_fet_on)

    def test_status_parsed(self):
        resp = _make_daly_response(0x94, _status_payload(num_cells=8, cycles=42))
        state = self._run_poll_with_responses({"status": resp})
        self.assertEqual(state.num_cells, 8)
        self.assertEqual(state.cycle_count, 42)

    def test_mode_byte_parsed(self):
        for code, name in ((0, "idle"), (1, "charging"), (2, "discharging"), (7, "unknown_7")):
            resp = _make_daly_response(0x93, _mosfet_payload(mode=code))
            state = self._run_poll_with_responses(_all_responses(mosfet=resp))
            self.assertEqual(state.bms_mode, name)
            self.assertTrue(state.charge_fet_on)
            self.assertTrue(state.discharge_fet_on)

    def test_charger_and_load_flags_parsed(self):
        resp = _make_daly_response(0x94, _status_payload(num_cells=10, cycles=7, charger=1, load=0))
        state = self._run_poll_with_responses(_all_responses(status=resp))
        self.assertIs(state.charger_connected, True)
        self.assertIs(state.load_connected, False)
        self.assertEqual(state.num_cells, 10)
        self.assertEqual(state.cycle_count, 7)

    def test_flags_stay_none_without_a_status_response(self):
        # A reply framed for another command is ignored by the parser (and,
        # unlike a missing reply, costs no 3 s timeout).
        wrong = _make_daly_response(0x90, _soc_payload())
        state = self._run_poll_with_responses(_all_responses(mosfet=wrong, status=wrong))
        self.assertIsNone(state.charger_connected)
        self.assertIsNone(state.load_connected)
        self.assertIsNone(state.bms_mode)

    def test_charger_flag_change_logs_a_warning_once_per_change(self):
        cfg = _BmsCfg()
        svc = BmsService(cfg)
        _cmd_to_name = {v: k for k, v in _DALY_CMD.items()}

        def poll(charger):
            responses = _all_responses(
                status=_make_daly_response(0x94, _status_payload(charger=charger))
            )

            async def run():
                buf = bytearray()
                event = asyncio.Event()

                async def fake_write(char, data, response=False):
                    name = _cmd_to_name.get(bytes(data))
                    if name and name in responses:
                        buf.clear()
                        buf.extend(responses[name])
                        event.set()

                client = MagicMock()
                client.write_gatt_char = fake_write
                await svc._do_poll(client, "fake-char", buf, event)

            asyncio.run(run())

        with self.assertLogs("pi_app.hardware.bms", level="WARNING") as captured:
            poll(1)
            poll(1)
            poll(0)
            poll(0)
            poll(1)
        lines = [r.getMessage() for r in captured.records if r.getMessage().startswith("BMS charger flag")]
        self.assertEqual(len(lines), 3)
        self.assertTrue(lines[0].startswith("BMS charger flag: connected"))
        self.assertTrue(lines[1].startswith("BMS charger flag: disconnected"))
        self.assertTrue(lines[2].startswith("BMS charger flag: connected"))

    def test_flag_log_warnings_once_per_change_and_trips_every_poll(self):
        # 2026-12-05: "Cell OVP Warning" (every full charge, 4.15 V down to
        # 4.05 V per cell) was an ERROR on every poll, about 5000 lines a day.
        svc = BmsService(_BmsCfg())
        _cmd_to_name = {v: k for k, v in _DALY_CMD.items()}

        def poll(flags, answer=True):
            responses = _all_responses()
            responses["errors"] = (
                _make_daly_response(0x98, _errors_payload(flags=flags))
                if answer
                # A frame for another command: ignored, and no 3 s timeout.
                else _make_daly_response(0x90, _soc_payload())
            )

            async def run():
                buf = bytearray()
                event = asyncio.Event()

                async def fake_write(char, data, response=False):
                    name = _cmd_to_name.get(bytes(data))
                    if name and name in responses:
                        buf.clear()
                        buf.extend(responses[name])
                        event.set()

                client = MagicMock()
                client.write_gatt_char = fake_write
                await svc._do_poll(client, "fake-char", buf, event)

            asyncio.run(run())

        cell_warn, cell_trip, pack_warn = 0b1, 0b10, 0b10000
        with self.assertLogs("pi_app.hardware.bms", level="WARNING") as captured:
            poll(0)                         # start with no flags: no line
            poll(cell_warn)                 # line 1 (warning)
            poll(cell_warn)
            poll(cell_warn)
            poll(cell_warn | pack_warn)     # line 2 (warning, the set changed)
            poll(0, answer=False)           # no 0x98 answer: not "cleared"
            poll(cell_warn | pack_warn)
            poll(0)                         # line 3 (cleared)
            poll(0)
            poll(cell_trip)                 # line 4 (error)
            poll(cell_trip)                 # line 5 (error, every poll)
            poll(cell_warn | cell_trip)     # line 6 (error: a trip is in the set)
            poll(cell_warn)                 # line 7 (warning: the trip is gone)
        lines = [
            (r.levelname, r.getMessage())
            for r in captured.records
            if r.getMessage().startswith(("BMS protection flags", "BMS warning flags", "BMS flags"))
        ]
        self.assertEqual(lines, [
            ("WARNING", "BMS warning flags active (advisory, no trip): Cell OVP Warning"),
            ("WARNING", "BMS warning flags active (advisory, no trip): Cell OVP Warning, Pack OVP Warning"),
            ("WARNING", "BMS flags cleared (were: Cell OVP Warning, Pack OVP Warning)"),
            ("ERROR", "BMS protection flags active: Cell OVP Trip"),
            ("ERROR", "BMS protection flags active: Cell OVP Trip"),
            ("ERROR", "BMS protection flags active: Cell OVP Warning, Cell OVP Trip"),
            ("WARNING", "BMS warning flags active (advisory, no trip): Cell OVP Warning"),
        ])

    def test_error_flags_parsed(self):
        # b3718aa fix(bms): alarm bit table was corrected; pattern is
        # even bit = Warning (L1), odd bit = Trip (L2).
        # Byte 0 bits: 0="Cell OVP Warning", 1="Cell OVP Trip",
        #              2="Cell UVP Warning", 3="Cell UVP Trip".
        # Use flags=0b0101 (bits 0+2) to trigger one OVP and one UVP warning.
        # The command byte is 0x98 (not 0x97 — also corrected in cb8d2f6).
        resp = _make_daly_response(0x98, _errors_payload(flags=0b0101))
        state = self._run_poll_with_responses({"errors": resp})
        self.assertIn("Cell OVP Warning", state.error_flags)
        self.assertIn("Cell UVP Warning", state.error_flags)

    def test_no_error_flags(self):
        # cb8d2f6: errors command is 0x98, not 0x97.
        resp = _make_daly_response(0x98, _errors_payload(flags=0))
        state = self._run_poll_with_responses({"errors": resp})
        self.assertEqual(state.error_flags, [])

    def test_partial_response_ignored(self):
        """A truncated response must not crash the parser; fields stay None."""
        state = self._run_poll_with_responses({"soc": b"\xA5\x01\x90\x08\x00"})
        # Voltage should remain None since the response was too short
        self.assertIsNone(state.pack_voltage_v)


# ---------------------------------------------------------------------------
# Unit tests: is_charging() logic
# ---------------------------------------------------------------------------

class TestIsCharging(unittest.TestCase):

    def _service(self, charger_inhibit_enabled=True, timeout_s=30.0,
                 min_current_a=2.0, min_consecutive_polls=2) -> BmsService:
        cfg = _BmsCfg(
            charger_inhibit_enabled=charger_inhibit_enabled,
            bms_timeout_s=timeout_s,
            charge_detect_min_current_a=min_current_a,
            charge_detect_min_consecutive_polls=min_consecutive_polls,
        )
        return BmsService(cfg)

    def _simulate_poll(self, svc: BmsService, charge_fet_on, pack_current_a) -> None:
        """Feed one synthetic poll result through the same debounce bookkeeping
        _do_poll() performs, without going through the real BLE/asyncio path.
        Mirrors the logic in BmsService._do_poll so these unit tests stay in
        sync with the production debounce behaviour.
        """
        min_current = svc._cfg.charge_detect_min_current_a
        min_polls = max(1, int(svc._cfg.charge_detect_min_consecutive_polls))
        looks_like_charging = bool(
            charge_fet_on and pack_current_a is not None and pack_current_a > min_current
        )
        with svc._lock:
            svc._state = BmsState(charge_fet_on=charge_fet_on, pack_current_a=pack_current_a)
            if looks_like_charging:
                svc._consecutive_charge_polls += 1
            else:
                svc._consecutive_charge_polls = 0
            svc._confirmed_charging = svc._consecutive_charge_polls >= min_polls
        svc._last_success_monotonic = time.monotonic()

    def test_false_when_inhibit_disabled(self):
        svc = self._service(charger_inhibit_enabled=False)
        # Even with a confirmed charging streak, inhibit is disabled entirely.
        self._simulate_poll(svc, True, 5.0)
        self._simulate_poll(svc, True, 5.0)
        self.assertFalse(svc.is_charging())

    def test_false_before_first_poll(self):
        """Fail-open: return False if BMS has never been polled."""
        svc = self._service()
        # _last_success_monotonic is 0.0 by default
        self.assertFalse(svc.is_charging())

    def test_false_when_data_stale(self):
        """Fail-open: return False if last poll was > bms_timeout_s ago."""
        svc = self._service(timeout_s=5.0)
        self._simulate_poll(svc, True, 5.0)
        self._simulate_poll(svc, True, 5.0)
        # Pretend last success was 10 seconds ago (> timeout_s=5)
        svc._last_success_monotonic = time.monotonic() - 10.0
        self.assertFalse(svc.is_charging())

    def test_true_when_charge_fet_on_and_positive_current_sustained(self):
        """Real charging: current above threshold on >=2 consecutive polls confirms."""
        svc = self._service()
        self._simulate_poll(svc, True, 3.5)
        self._simulate_poll(svc, True, 3.5)
        self.assertTrue(svc.is_charging())

    def test_single_poll_blip_does_not_confirm_charging(self):
        """CONFIRMED BUG regression: a single +current blip (e.g. +1.3A regen/noise
        while driving at full speed in FOLLOW_ME, 2026-06-13 field incident) must
        NOT trip is_charging() on its own — only a sustained streak may.
        """
        svc = self._service(min_current_a=2.0, min_consecutive_polls=2)
        # One-off spurious positive-current sample, charge FET happens to read on.
        self._simulate_poll(svc, True, 1.3)
        self.assertFalse(svc.is_charging())
        # Followed by the pack going back to discharging — streak resets, never latches.
        self._simulate_poll(svc, True, -50.0)
        self.assertFalse(svc.is_charging())

    def test_false_when_charge_fet_on_but_zero_current(self):
        """FET on but no current → standby, not charging."""
        svc = self._service()
        self._simulate_poll(svc, True, 0.0)
        self._simulate_poll(svc, True, 0.0)
        self.assertFalse(svc.is_charging())

    def test_false_when_charge_fet_on_but_discharging(self):
        svc = self._service()
        self._simulate_poll(svc, True, -2.0)
        self._simulate_poll(svc, True, -2.0)
        self.assertFalse(svc.is_charging())

    def test_false_when_charge_fet_off(self):
        svc = self._service()
        # Even sustained high "current" reading doesn't count without the FET on.
        self._simulate_poll(svc, False, 5.0)
        self._simulate_poll(svc, False, 5.0)
        self.assertFalse(svc.is_charging())

    def test_false_when_current_at_or_below_threshold(self):
        """Current must exceed the threshold strictly, not just meet it."""
        svc = self._service(min_current_a=2.0)
        self._simulate_poll(svc, True, 2.0)
        self._simulate_poll(svc, True, 2.0)
        self.assertFalse(svc.is_charging())

    def test_immediate_false_on_any_non_charging_poll(self):
        """The debounce only delays the ON transition; OFF is immediate even
        mid-streak — a real charger disconnect must not stay latched.
        """
        svc = self._service(min_consecutive_polls=3)
        self._simulate_poll(svc, True, 5.0)
        self._simulate_poll(svc, True, 5.0)
        # Streak not yet long enough to confirm (needs 3)
        self.assertFalse(svc.is_charging())
        # One non-charging-looking poll breaks the streak entirely
        self._simulate_poll(svc, True, 0.0)
        self.assertFalse(svc.is_charging())
        self._simulate_poll(svc, True, 5.0)
        self._simulate_poll(svc, True, 5.0)
        self.assertFalse(svc.is_charging())  # only 2 of 3 again
        self._simulate_poll(svc, True, 5.0)
        self.assertTrue(svc.is_charging())  # now 3 consecutive — confirmed

    def test_clears_after_timeout(self):
        """Charging → BMS drops → should revert to False after timeout."""
        svc = self._service(timeout_s=2.0)
        self._simulate_poll(svc, True, 3.0)
        self._simulate_poll(svc, True, 3.0)

        # Immediately after last success: still charging
        self.assertTrue(svc.is_charging())

        # Simulate no poll for > timeout
        svc._last_success_monotonic = time.monotonic() - 3.0
        self.assertFalse(svc.is_charging())


# ---------------------------------------------------------------------------
# Integration test: debounce driven through the real _do_poll() parsing path
# ---------------------------------------------------------------------------

class TestChargeDetectDebounceIntegration(unittest.TestCase):
    """Drive the debounce through the actual _do_poll() BLE-response parser
    (not the _simulate_poll shortcut above) so the SOC-payload current
    decoding and the debounce counter are both exercised together — this is
    the closest unit-level proxy for the real 2026-06-13 field poll sequence.
    """

    def _poll_once(self, svc: BmsService, current_raw: int, charge_fet_on: bool) -> None:
        async def run():
            buf = bytearray()
            event = asyncio.Event()
            _cmd_to_name = {v: k for k, v in _DALY_CMD.items()}
            responses = {
                "soc": _make_daly_response(0x90, _soc_payload(current_raw=current_raw)),
                "mosfet_status": _make_daly_response(
                    0x93, _mosfet_payload(charge_on=charge_fet_on, discharge_on=True)
                ),
            }

            async def fake_write(char, data, response=False):
                name = _cmd_to_name.get(bytes(data))
                if name and name in responses:
                    buf.clear()
                    buf.extend(responses[name])
                    event.set()

            client = MagicMock()
            client.write_gatt_char = fake_write
            await svc._do_poll(client, "fake-char", buf, event)

        asyncio.run(run())

    def test_single_blip_via_real_poll_path_does_not_confirm(self):
        """current_raw=30013 → (30013-30000)*0.1 = +1.3A, matching the field log."""
        cfg = _BmsCfg(charge_detect_min_current_a=2.0, charge_detect_min_consecutive_polls=2)
        svc = BmsService(cfg)

        self._poll_once(svc, current_raw=30013, charge_fet_on=True)  # +1.3A blip
        self.assertAlmostEqual(svc.get_state().pack_current_a, 1.3, places=1)
        self.assertFalse(svc.is_charging())

        # Pack goes back to a normal discharging reading — never latches.
        self._poll_once(svc, current_raw=29000, charge_fet_on=True)  # -100A discharging
        self.assertFalse(svc.is_charging())

    def test_sustained_charging_via_real_poll_path_confirms(self):
        cfg = _BmsCfg(charge_detect_min_current_a=2.0, charge_detect_min_consecutive_polls=2)
        svc = BmsService(cfg)

        self._poll_once(svc, current_raw=30100, charge_fet_on=True)  # +10A
        self.assertFalse(svc.is_charging())  # only 1 poll so far
        self._poll_once(svc, current_raw=30100, charge_fet_on=True)  # +10A again
        self.assertTrue(svc.is_charging())  # 2 consecutive — confirmed


# ---------------------------------------------------------------------------
# Unit tests: connection management
# ---------------------------------------------------------------------------

class TestConnectionManagement(unittest.TestCase):

    def test_start_stop(self):
        """BmsService starts and stops cleanly without hardware."""
        cfg = _BmsCfg(bms_mac_address="")  # Empty MAC → idle loop, no BLE attempt
        svc = BmsService(cfg)
        svc.start()
        time.sleep(0.05)
        svc.stop()
        self.assertIsNone(svc._thread)

    def test_idempotent_start(self):
        """Calling start() twice doesn't spawn a second thread."""
        cfg = _BmsCfg(bms_mac_address="")
        svc = BmsService(cfg)
        svc.start()
        t1 = svc._thread
        svc.start()
        t2 = svc._thread
        self.assertIs(t1, t2)
        svc.stop()

    def test_get_state_returns_copy(self):
        """get_state() must return a copy, not the live object."""
        cfg = _BmsCfg(bms_mac_address="")
        svc = BmsService(cfg)
        s1 = svc.get_state()
        s2 = svc.get_state()
        self.assertIsNot(s1, s2)

    def test_state_initially_none(self):
        cfg = _BmsCfg(bms_mac_address="")
        svc = BmsService(cfg)
        s = svc.get_state()
        self.assertIsNone(s.pack_voltage_v)
        self.assertIsNone(s.soc_pct)
        self.assertFalse(s.connected)


# ---------------------------------------------------------------------------
# Unit tests: clean shutdown (no "exited unexpectedly" on normal stop)
# ---------------------------------------------------------------------------

class TestCleanShutdown(unittest.TestCase):
    """Verify that stop() terminates the BMS thread without error log messages."""

    def test_stop_with_empty_mac_is_clean(self):
        """stop() on a service with no MAC configured must be silent and fast."""
        import logging as _logging
        cfg = _BmsCfg(bms_mac_address="")
        svc = BmsService(cfg)

        with self.assertLogs("pi_app.hardware.bms", level=_logging.DEBUG) as log_ctx:
            svc.start()
            time.sleep(0.05)
            svc.stop()

        # Thread must be reaped
        self.assertIsNone(svc._thread)
        # The "exited unexpectedly" message must not appear in any log record
        unexpected = [r for r in log_ctx.output if "exited unexpectedly" in r]
        self.assertEqual(
            unexpected, [],
            msg=f"Got unexpected-exit log(s): {unexpected}",
        )

    def test_stop_with_active_mac_is_clean(self):
        """stop() while the BLE loop is running (bleak mocked) must be clean and fast.

        Uses a real MAC address so _poll_forever enters its connect loop.  The
        fake BleakClient hangs inside __aenter__ long enough that stop() fires
        during the BLE wait; the task cancellation must unblock it cleanly.
        """
        import asyncio as _asyncio
        import logging as _logging

        # Make BleakClient block briefly inside __aenter__ so stop() races it.
        class _HangingBleakClient:
            def __init__(self, address, timeout=15):
                self.address = address
                self.services = []

            async def __aenter__(self):
                # Simulate a slow BLE connect — stop() will cancel us here.
                await _asyncio.sleep(10.0)
                return self

            async def __aexit__(self, *args):
                pass

        import sys as _sys
        import types as _types

        hanging_bleak = _types.ModuleType("bleak")
        hanging_bleak.BleakClient = _HangingBleakClient
        hanging_bleak.BleakScanner = MagicMock()

        original_bleak = _sys.modules.get("bleak")
        _sys.modules["bleak"] = hanging_bleak
        try:
            cfg = _BmsCfg(
                bms_mac_address="AA:BB:CC:DD:EE:FF",
                bms_poll_interval_s=0.05,
            )
            svc = BmsService(cfg)

            with self.assertLogs("pi_app.hardware.bms", level=_logging.DEBUG) as log_ctx:
                svc.start()
                # Give the thread time to enter the asyncio sleep inside __aenter__
                time.sleep(0.1)
                t0 = time.monotonic()
                svc.stop()
                elapsed = time.monotonic() - t0
        finally:
            if original_bleak is None:
                _sys.modules.pop("bleak", None)
            else:
                _sys.modules["bleak"] = original_bleak

        # Thread must be reaped
        self.assertIsNone(svc._thread)
        # Must finish well within 2 seconds
        self.assertLess(elapsed, 2.0, msg=f"stop() took {elapsed:.2f}s — too slow")
        # The "exited unexpectedly" message must not appear
        unexpected = [r for r in log_ctx.output if "exited unexpectedly" in r]
        self.assertEqual(
            unexpected, [],
            msg=f"Got unexpected-exit log(s): {unexpected}",
        )


# ---------------------------------------------------------------------------
# Integration test: controller charger inhibit
# ---------------------------------------------------------------------------

class TestLinkHealth(unittest.TestCase):
    """BmsService.get_link_health / check_link: data freshness, observation only.

    Field case (2026-11-08 and 2026-11-10): the BMS stopped advertising while
    the robot sat on the charger, the journal showed only the reconnect
    retries, and nothing said that the inhibit and the FET values were blind.
    """

    LOGGER = "pi_app.hardware.bms"

    def _service(self, timeout_s=30.0) -> BmsService:
        return BmsService(_BmsCfg(bms_timeout_s=timeout_s))

    def _good_poll(self, svc: BmsService, at: float) -> None:
        with svc._lock:
            svc._state = BmsState(discharge_fet_on=True, connected=True,
                                  last_update_epoch_s=time.time())
        svc._last_success_monotonic = at

    def test_pending_before_timeout_when_never_polled(self):
        svc = self._service()
        h = svc.get_link_health(svc._created_monotonic + 10.0)
        self.assertEqual(h.state, "pending")
        self.assertIsNone(h.data_age_s)
        self.assertIsNone(h.dark_for_s)

    def test_dark_after_timeout_when_never_polled(self):
        svc = self._service()
        h = svc.get_link_health(svc._created_monotonic + 31.0)
        self.assertEqual(h.state, "dark")
        self.assertIsNone(h.data_age_s)
        self.assertAlmostEqual(h.dark_for_s, 31.0, places=3)

    def test_up_with_age_after_a_good_poll(self):
        svc = self._service()
        t0 = svc._created_monotonic + 5.0
        self._good_poll(svc, t0)
        h = svc.get_link_health(t0 + 8.0)
        self.assertEqual(h.state, "up")
        self.assertAlmostEqual(h.data_age_s, 8.0, places=3)
        self.assertIsNone(h.dark_for_s)

    def test_dark_matches_the_fail_open_limit_of_is_charging(self):
        """'dark' is exactly the age at which is_charging() fails open."""
        svc = self._service(timeout_s=30.0)
        t0 = svc._created_monotonic + 5.0
        self._good_poll(svc, t0)
        self.assertEqual(svc.get_link_health(t0 + 30.0).state, "up")
        h = svc.get_link_health(t0 + 30.5)
        self.assertEqual(h.state, "dark")
        self.assertAlmostEqual(h.data_age_s, 30.5, places=3)
        self.assertAlmostEqual(h.dark_for_s, 30.5, places=3)

    def test_get_link_health_has_no_log_side_effect(self):
        svc = self._service()
        with self.assertRaises(AssertionError):
            with self.assertLogs(self.LOGGER, level="WARNING"):
                svc.get_link_health(svc._created_monotonic + 100.0)

    def test_check_link_warns_once_on_the_dark_edge(self):
        svc = self._service()
        t0 = svc._created_monotonic + 5.0
        self._good_poll(svc, t0)
        with self.assertLogs(self.LOGGER, level="WARNING") as ctx:
            for k in range(50):
                svc.check_link(t0 + 31.0 + k * 0.05)
        dark = [r for r in ctx.output if "DARK" in r]
        self.assertEqual(len(dark), 1, ctx.output)
        self.assertIn("fails open", dark[0])

    def test_check_link_reminds_while_dark_and_reports_restore(self):
        svc = self._service()
        t0 = svc._created_monotonic + 5.0
        self._good_poll(svc, t0)
        with self.assertLogs(self.LOGGER, level="WARNING") as ctx:
            svc.check_link(t0 + 31.0)                       # dark edge
            svc.check_link(t0 + 31.0 + 300.0)               # no reminder yet
            svc.check_link(t0 + 31.0 + 600.0)               # reminder
            self._good_poll(svc, t0 + 700.0)
            svc.check_link(t0 + 701.0)                      # restored edge
            svc.check_link(t0 + 702.0)                      # no repeat
        self.assertEqual(sum("BMS link DARK" in r for r in ctx.output), 1)
        self.assertEqual(sum("still DARK" in r for r in ctx.output), 1)
        self.assertEqual(sum("restored" in r for r in ctx.output), 1)

    def test_check_link_changes_no_inhibit(self):
        """Observation only: a dark link still reads as not charging (fail-open
        is unchanged; changing it is Kevin's decision)."""
        svc = self._service(timeout_s=5.0)
        with svc._lock:
            svc._confirmed_charging = True
        svc._last_success_monotonic = time.monotonic() - 10.0
        with self.assertLogs(self.LOGGER, level="WARNING"):
            self.assertEqual(svc.check_link().state, "dark")
        self.assertFalse(svc.is_charging())


class TestControllerChargerInhibit(unittest.TestCase):
    """Verify controller.set_charger_inhibit() blocks drive commands."""

    def setUp(self):
        import sys
        from pathlib import Path
        # Ensure wall_e-Mini/ is on sys.path so the real config.py is importable.
        repo_root = str(Path(__file__).resolve().parents[2])
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)

        from pi_app.control.controller import Controller, RCInputs
        from pi_app.control.mapping import CENTER_OUTPUT_VALUE

        self.Controller = Controller
        self.RCInputs = RCInputs
        self.NEUTRAL = CENTER_OUTPUT_VALUE

    def _make_rc(self, ch1=1700, ch2=1700):
        return self.RCInputs(
            ch1_us=ch1, ch2_us=ch2, ch3_us=1800,
            ch4_us=1500, ch5_us=1500,
            last_update_mono_s=time.monotonic(),
        )

    def test_charger_inhibit_blocks_motion(self):
        """When charger inhibit is active, motors must output neutral."""
        from pi_app.control.safety import SafetyParams

        # One-tick arm as setup (arm timing is in test_rc_arm_channel_failsafe).
        ctrl = self.Controller(safety_params=SafetyParams(arm_high_persist_s=0.0))
        # Arm the controller via safety channel
        rc_armed = self._make_rc()
        # Feed several cycles to arm
        for _ in range(3):
            rc_armed = self.RCInputs(
                ch1_us=1700, ch2_us=1700, ch3_us=1800,
                ch4_us=1500, ch5_us=1500,
                last_update_mono_s=time.monotonic(),
            )
            cmd, _, _ = ctrl.process(rc_armed)
        self.assertTrue(cmd.is_armed)

        ctrl.set_charger_inhibit(True)
        cmd, _, telem = ctrl.process(rc_armed)

        self.assertEqual(cmd.left_byte, self.NEUTRAL)
        self.assertEqual(cmd.right_byte, self.NEUTRAL)
        self.assertTrue(telem.get("charger_inhibit"))

    def test_charger_inhibit_cleared_allows_motion(self):
        """Clearing the charger inhibit flag restores normal operation.

        NOTE: charger_inhibit is now ALWAYS present in the telemetry dict
        (previously it only appeared while inhibiting — see 2026-06-13
        motor-cutout bug writeup — meaning downstream consumers had no way to
        ever see or log the RELEASED state). The contract changed from
        "key absent means not inhibiting" to "key present, value reflects
        current state" so visibility work (run log / SSE / FM recorder) has
        something to read every tick.
        """
        ctrl = self.Controller()
        ctrl.set_charger_inhibit(True)
        ctrl.set_charger_inhibit(False)

        rc = self._make_rc()
        cmd, _, telem = ctrl.process(rc)

        self.assertIn("charger_inhibit", telem)
        self.assertFalse(telem.get("charger_inhibit"))

    def test_fail_open_no_bms(self):
        """With no BMS configured, charger_inhibit stays False (fail-open)."""
        ctrl = self.Controller()
        # Default state: charger inhibit not set
        rc = self._make_rc()
        _, _, telem = ctrl.process(rc)
        self.assertFalse(telem.get("charger_inhibit", False))

    def test_charger_inhibit_present_by_default(self):
        """charger_inhibit must reach the telemetry dict on every tick, even
        when it has never been engaged (visibility fix — previously the key
        was entirely absent unless inhibit was True, so the run log / SSE /
        FM recorder had nothing to show for the RELEASED / never-engaged state).
        """
        ctrl = self.Controller()
        rc = self._make_rc()
        _, _, telem = ctrl.process(rc)
        self.assertIn("charger_inhibit", telem)
        self.assertFalse(telem["charger_inhibit"])

    def test_engage_transition_logs_one_line(self):
        """ENGAGE must log exactly one journald-visible line with the
        triggering current + charge_fet context (charger_inhibit was
        previously logged NOWHERE, which is why the field bug took a log
        deep-dive instead of a grep to diagnose).
        """
        ctrl = self.Controller()
        with self.assertLogs("pi_app.control.controller", level="WARNING") as log_ctx:
            ctrl.set_charger_inhibit(True, bms_current_a=1.3, charge_fet_on=True)
        engage_lines = [r for r in log_ctx.output if "ENGAGED" in r]
        self.assertEqual(len(engage_lines), 1)
        self.assertIn("1.3", engage_lines[0])

        # Calling again with the same value must NOT re-log (only transitions do).
        with self.assertRaises(AssertionError):
            with self.assertLogs("pi_app.control.controller", level="WARNING"):
                ctrl.set_charger_inhibit(True, bms_current_a=1.3, charge_fet_on=True)

    def test_release_transition_logs_one_line(self):
        ctrl = self.Controller()
        ctrl.set_charger_inhibit(True, bms_current_a=5.0, charge_fet_on=True)
        with self.assertLogs("pi_app.control.controller", level="WARNING") as log_ctx:
            ctrl.set_charger_inhibit(False, bms_current_a=-2.0, charge_fet_on=True)
        release_lines = [r for r in log_ctx.output if "RELEASED" in r]
        self.assertEqual(len(release_lines), 1)


class TestCellReadingAndSilentPoll(unittest.TestCase):
    """2026-11-11 review (Grok 01a1ccba and the wiring review): the pack guard
    reads the cell, the poll id and the age in ONE locked snapshot, and a
    poll where no query was answered is not a successful poll."""

    _SHORT = b"\xA5\x01"   # answers at once, parses as nothing (no 3 s timeout)

    def _poll(self, svc, responses: dict) -> None:
        async def run():
            buf = bytearray()
            event = asyncio.Event()
            by_cmd = {v: k for k, v in _DALY_CMD.items()}

            async def fake_write(char, data, response=False):
                name = by_cmd.get(bytes(data))
                buf.clear()
                buf.extend(responses.get(name, self._SHORT))
                event.set()

            client = MagicMock()
            client.write_gatt_char = fake_write
            await svc._do_poll(client, "fake-char", buf, event)

        asyncio.run(run())

    def test_cell_reading_is_one_snapshot(self):
        svc = BmsService(_BmsCfg())
        self.assertEqual(svc.get_cell_reading(), (None, None, None))
        self._poll(svc, {"cell_voltage_range": _make_daly_response(0x91, _cell_range_payload(3850, 3300))})
        v, pid, age = svc.get_cell_reading()
        self.assertAlmostEqual(v, 3.300, places=3)
        self.assertEqual(pid, svc.get_state().last_update_epoch_s)
        self.assertGreaterEqual(age, 0.0)
        self.assertLess(age, 5.0)

    def test_a_poll_with_no_answer_is_not_a_success(self):
        svc = BmsService(_BmsCfg())
        self._poll(svc, {"cell_voltage_range": _make_daly_response(0x91, _cell_range_payload(3850, 3300))})
        good_last = svc._last_success_monotonic
        good_pid = svc.get_state().last_update_epoch_s
        self.assertGreater(good_last, 0.0)
        with self.assertLogs("pi_app.hardware.bms", level="WARNING") as cm:
            self._poll(svc, {})                    # every query unanswered
            self._poll(svc, {})
        self.assertEqual(svc._last_success_monotonic, good_last)   # age keeps growing
        self.assertEqual(svc.get_state().last_update_epoch_s, good_pid)
        self.assertEqual(svc.get_state().cell_min_mv, 3300)          # last good state kept
        self.assertEqual(sum("no query answered" in m for m in cm.output), 1)   # once

    def test_an_answered_poll_with_no_flags_is_still_a_success(self):
        svc = BmsService(_BmsCfg())
        self._poll(svc, {"errors": _make_daly_response(0x98, _errors_payload(flags=0))})
        self.assertGreater(svc._last_success_monotonic, 0.0)


if __name__ == "__main__":
    unittest.main()
