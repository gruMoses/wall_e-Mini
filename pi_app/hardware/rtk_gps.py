"""
Threaded RTK GPS reader for DFRobot GNSS-RTK rover module (KIT0198).

Communicates via I2C using the DFRobot register protocol, vendored from
DFRobot_RTK_LoRa.py (DFRobot/DFRobot_RTK_LoRa,
https://raw.githubusercontent.com/DFRobot/DFRobot_RTK_LoRa/master/python/
raspberrypi/DFRobot_RTK_LoRa.py, fetched 2026-09-19). Runs on a background
daemon thread and exposes a thread-safe ``get_reading()`` API.

Receiver: Quectel LC29HDA behind an I2C co-processor at 0x20.

Optional per-satellite GSV logging from the full NMEA buffer (registers
89-92) lives in rtk_gsv.py; this thread steps it after each good position
poll (GpsConfig.gsv_logging_enabled, on since 2026-12-11; False turns it off).
"""

from __future__ import annotations

import logging
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import GpsConfig
from pi_app.hardware.rtk_gsv import (
    ALL_MODE_EXIT,
    ALL_MODE_REQUEST,
    ALL_MODE_STUCK_VALUES,
    REG_ALL_MODE,
    GsvBufferReader,
)

logger = logging.getLogger(__name__)

# DFRobot I2C register map (vendored from DFRobot_RTK_LoRa.py; see module
# docstring for the source URL). Registers not used here (LoRa transport
# config, 4G, etc.) are omitted.
_REG_YEAR_H = 0
_REG_YEAR_L = 1
_REG_MONTH = 2
_REG_DATE = 3
_REG_HOUR = 4
_REG_MINUTE = 5
_REG_SECOND = 6
_REG_LAT_1 = 7
_REG_LON_1 = 13
_REG_GPS_STATE = 19
_REG_USE_STAR = 20
_REG_HDOP_Z = 21
_REG_ALT_H = 23
_REG_SEP_H = 26
_REG_DIF_Z = 29
_REG_DIF_X = 30
_REG_DIFID_H = 31
_REG_DIFID_L = 32
_REG_I2C_ID = 50
_REG_DATA_FLUSH = 80
_REG_RMC_LEN = 83
_REG_RMC_ALL = 84
_REG_VTG_LEN = 87
_REG_VTG_ALL = 88
_REG_OPERATION = 93
_MODULE_LORA = 10

_KNOTS_TO_MPS = 0.514444


@dataclass(frozen=True)
class GpsReading:
    latitude: float
    longitude: float
    altitude_m: float
    fix_quality: int
    satellites_used: int
    hdop: float
    diff_age_s: float   # seconds since last RTK correction via LoRa
    station_id: int     # base station ID (0 = none)
    timestamp: float    # time.monotonic()
    # Added 2026-09-19 (Commit D). Defaulted so existing keyword-argument
    # construction (tests, gps_heading_align.py) keeps working unchanged.
    utc_iso: str | None = None          # None when the receiver reports year=0 (no fix yet)
    geoid_sep_m: float | None = None
    cog_deg: float | None = None        # course over ground; None when stationary/unavailable
    sog_mps: float | None = None        # speed over ground
    nmea_mode: str | None = None        # RMC/VTG mode indicator character (A/D/N/R/F/...)


def _nmea_checksum_valid(sentence: str) -> bool:
    """Validate a $...*HH NMEA sentence's XOR checksum."""
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    body, _, tail = sentence[1:].partition("*")
    cksum_str = tail.strip()[:2]
    if len(cksum_str) != 2:
        return False
    try:
        expected = int(cksum_str, 16)
    except ValueError:
        return False
    actual = 0
    for ch in body:
        actual ^= ord(ch)
    return actual == expected


def _nmea_fields(sentence: str, suffix: str) -> list[str]:
    """Validate checksum + sentence type, return the comma-split fields
    (field 0 is the talker+sentence id, e.g. "GNRMC"). Raises ValueError."""
    sentence = sentence.strip("\x00").strip()
    if not sentence:
        raise ValueError("empty sentence")
    if not _nmea_checksum_valid(sentence):
        raise ValueError(f"bad NMEA checksum: {sentence!r}")
    body = sentence[1:sentence.index("*")]
    fields = body.split(",")
    if not fields[0].endswith(suffix):
        raise ValueError(f"not a {suffix} sentence: {fields[0]!r}")
    return fields


def parse_rmc_sentence(sentence: str) -> tuple[float | None, float | None, str | None]:
    """Parse a $--RMC sentence into (cog_deg, sog_mps, mode).

    cog_deg/sog_mps are None when their field is empty (typically means the
    receiver is stationary / has no course solution). Raises ValueError on a
    bad checksum or a sentence that isn't RMC.
    """
    fields = _nmea_fields(sentence, "RMC")
    # 0=id 1=time 2=status 3=lat 4=N/S 5=lon 6=E/W 7=sog_knots 8=cog_deg
    # 9=date 10=magvar 11=magvar_dir [12=mode indicator, NMEA 2.3+]
    sog_str = fields[7] if len(fields) > 7 else ""
    cog_str = fields[8] if len(fields) > 8 else ""
    mode = fields[12].strip() or None if len(fields) > 12 else None
    sog_mps = float(sog_str) * _KNOTS_TO_MPS if sog_str.strip() else None
    cog_deg = float(cog_str) if cog_str.strip() else None
    return cog_deg, sog_mps, mode


def parse_vtg_sentence(sentence: str) -> tuple[float | None, float | None]:
    """Parse a $--VTG sentence into (cog_deg, sog_mps). Raises ValueError."""
    fields = _nmea_fields(sentence, "VTG")
    # 0=id 1=cog_true 2='T' 3=cog_mag 4='M' 5=sog_knots 6='N' 7=sog_kmh 8='K'
    cog_str = fields[1] if len(fields) > 1 else ""
    sog_str = fields[5] if len(fields) > 5 else ""
    cog_deg = float(cog_str) if cog_str.strip() else None
    sog_mps = float(sog_str) * _KNOTS_TO_MPS if sog_str.strip() else None
    return cog_deg, sog_mps


class RtkGpsReader:
    """Background RTK GPS reader following the ArduinoRCReader thread pattern."""

    _REOPEN_BACKOFF_S = 1.0
    _CONSECUTIVE_ERROR_LIMIT = 10
    # Exit owed by the check of register 92 at open (it read 0xAA).
    _OPEN_EXIT_RETRY_S = 1.0
    _OPEN_EXIT_GIVE_UP_S = 60.0
    # While the receiver is not found, try again this often (seconds).
    _DETECT_RETRY_S = 30.0
    _DETECT_LOG_EVERY = 10

    def __init__(self, config: GpsConfig, gsv_log_dir: Path | None = None) -> None:
        self._cfg = config
        self._reading: GpsReading | None = None
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        # Per-satellite GSV logging from the full NMEA buffer (rtk_gsv.py).
        # Stepped after each good position poll, with its own error
        # counters; None when disabled in config. gsv_log_dir None means no
        # JSONL file (the summary and journal lines still work).
        self._gsv: GsvBufferReader | None = None
        if getattr(config, "gsv_logging_enabled", False):
            self._gsv = GsvBufferReader(config, log_dir=gsv_log_dir)
        # Polls whose registers were read while a GSV request was open
        # (not published), and register 92 as read at the last open.
        self._gsv_held_polls: int = 0
        self._all_mode_at_open: int | None = None
        # Exit owed by the check at open (register 92 read 0xAA): since when,
        # the last attempt, and the attempt count. None when nothing is owed.
        self._open_exit_since: float | None = None
        self._open_exit_last_try: float | None = None
        self._open_exit_tries: int = 0

        # Epoch dedup (poll-rate aliasing fix): only publish once per unique
        # UTC second, even though we poll faster than the GPS updates.
        self._last_utc_key: tuple[int, ...] | None = None
        self._epoch_count: int = 0

        # Health / observability.
        self._reconnect_count: int = 0
        self._poll_error_count: int = 0
        self._consecutive_i2c_errors: int = 0
        self._rmc_errors: int = 0
        self._last_poll_ok_t: float | None = None
        self._last_mode_value: int | None = None

    @staticmethod
    def detect(bus: int = 1, addr: int = 0x20, max_attempts: int = 3) -> bool:
        """Return True if the DFRobot RTK rover is present on I2C.

        Retries twice beyond the first attempt (``max_attempts=3`` total) --
        a cold I2C bus or a receiver still booting can fail the very first
        probe. Every failed attempt is logged with the exception text.
        """
        for attempt in range(1, max_attempts + 1):
            try:
                import smbus2
                b = smbus2.SMBus(bus)
                try:
                    data = b.read_i2c_block_data(addr, _REG_I2C_ID, 1)
                    return data[0] == addr
                finally:
                    b.close()
            except Exception as exc:
                logger.warning(
                    "RTK GPS detect() attempt %d/%d failed: %s", attempt, max_attempts, exc
                )
        return False

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._read_loop, name="RtkGpsReader", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None

    def get_reading(self) -> GpsReading | None:
        with self._lock:
            return self._reading

    def get_health(self) -> dict:
        """Reconnect/poll-error counters, last-poll age, RMC error count,
        and the last-read operation-mode register value (93)."""
        with self._lock:
            last_ok = self._last_poll_ok_t
            health = {
                "reconnect_count": self._reconnect_count,
                "poll_error_count": self._poll_error_count,
                "consecutive_i2c_errors": self._consecutive_i2c_errors,
                "last_poll_age_s": (
                    round(time.monotonic() - last_ok, 2) if last_ok is not None else None
                ),
                "rmc_errors": self._rmc_errors,
                "mode_register_value": self._last_mode_value,
                "all_mode_register_at_open": self._all_mode_at_open,
                "open_exit_owed": self._open_exit_since is not None,
            }
        if self._gsv is not None:
            health["gsv_held_polls"] = self._gsv_held_polls
            health.update(self._gsv.health())
        else:
            health["gsv_state"] = "off"
        return health

    def get_gsv_summary(self) -> dict | None:
        """Compact per-band C/N0 summary of the last GSV read, with its age
        (rtk_gsv.summarize). None when GSV is off or no read has landed."""
        if self._gsv is None:
            return None
        return self._gsv.get_summary()

    def _gsv_tick(self, i2c, addr: int, poll_ok: bool) -> float:
        """GSV work after the position poll. Never raises; returns the
        seconds spent, which the loop takes off its wait. A GSV problem
        never touches the position counters (_consecutive_i2c_errors,
        _poll_error_count)."""
        if self._gsv is None:
            return 0.0
        try:
            if not poll_ok:
                self._gsv.on_position_error(self._epoch_count)
                # An open request keeps trying its exit write (at most once
                # per second), even while the position polls fail.
                self._gsv.service_exit(i2c, addr)
                return 0.0
            with self._lock:
                reading = self._reading
                last_epoch_t = self._last_poll_ok_t
            return self._gsv.step(
                i2c, addr, epoch_count=self._epoch_count,
                last_epoch_t=last_epoch_t, reading=reading,
                may_start=self._open_exit_since is None,
            )
        except Exception:
            logger.debug("RTK GPS GSV step failed", exc_info=True)
            return 0.0

    # -- Worker thread -------------------------------------------------------

    def _try_open(self, smbus2, bus: int, addr: int):
        """Open the bus, check the device ID and set LoRa mode.

        Returns the open SMBus, or None on any failure (the bus is closed
        first). One attempt, no sleeping.
        """
        try:
            i2c = smbus2.SMBus(bus)
        except Exception as exc:
            logger.debug("RTK GPS: cannot open I2C bus %d: %s", bus, exc)
            return None
        try:
            dev_id = i2c.read_i2c_block_data(addr, _REG_I2C_ID, 1)
            if dev_id[0] != addr:
                logger.debug("RTK device ID mismatch: expected 0x%02X, got 0x%02X",
                             addr, dev_id[0])
                i2c.close()
                return None
            self._ensure_lora_mode(i2c, addr)
        except Exception as exc:
            logger.debug("RTK GPS init failed: %s", exc)
            try:
                i2c.close()
            except Exception:
                pass
            return None
        logger.warning("RTK GPS initialised on I2C bus %d addr 0x%02X", bus, addr)
        self._check_all_data_mode(i2c, addr)
        return i2c

    def _check_all_data_mode(self, i2c, addr: int) -> None:
        """Check of register 92 at each bus open (startup and the ten-error
        reopen), with GSV on or off. Read-only, except when it reads 0xAA:
        that is the host's request byte, which a chip nobody commanded never
        shows, so an earlier run left it in "all data mode"; then the exit
        (3) is written and confirmed by a read-back outside {0x55, 0xAA},
        retried once per second for up to _OPEN_EXIT_GIVE_UP_S. 0x55 (the
        co-processor's "ready" status, which a healthy chip may show) and
        every other value write nothing. A failed read is tried again at the
        next open. Never raises; never fails the open."""
        try:
            value = i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)[0]
        except Exception as exc:
            logger.warning("RTK GPS: register 92 read at open failed (%s); read again at "
                           "the next open", exc)
            return
        with self._lock:
            self._all_mode_at_open = value
        logger.warning("RTK GPS: register 92 (full-NMEA-buffer mode) reads 0x%02X at open",
                       value)
        if value != ALL_MODE_REQUEST:
            return
        if self._gsv is not None and self._gsv.exit_owed():
            logger.warning("RTK GPS: register 92 reads 0xAA at open while this process's "
                           "GSV request is open; its exit retry handles it")
            return
        logger.warning("RTK GPS: register 92 reads 0xAA (a host request) at open: an earlier "
                       "run left the chip in full-buffer mode; writing 3 to leave it")
        if self._open_exit_since is None:
            self._open_exit_since = time.monotonic()
            self._open_exit_tries = 0
        self._try_open_exit(i2c, addr, force=True)

    def _try_open_exit(self, i2c, addr: int, force: bool = False) -> None:
        """The exit owed by the check at open: write 3, read back; done when
        the read-back is outside {0x55, 0xAA}. Once per
        _OPEN_EXIT_RETRY_S, for up to _OPEN_EXIT_GIVE_UP_S, also across a
        bus reopen. Never raises."""
        if self._open_exit_since is None:
            return
        now = time.monotonic()
        if (not force and self._open_exit_last_try is not None
                and now - self._open_exit_last_try < self._OPEN_EXIT_RETRY_S):
            return
        if now - self._open_exit_since > self._OPEN_EXIT_GIVE_UP_S:
            logger.error("RTK GPS: exit at open not confirmed after %.0f s (%d attempts); "
                         "no further writes to register 92 until the next open",
                         self._OPEN_EXIT_GIVE_UP_S, self._open_exit_tries)
            self._open_exit_since = None
            return
        self._open_exit_last_try = now
        self._open_exit_tries += 1
        try:
            i2c.write_i2c_block_data(addr, REG_ALL_MODE, [ALL_MODE_EXIT])
            readback = i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)[0]
        except Exception as exc:
            readback, why = None, f"I2C error: {exc}"
        else:
            why = f"register 92 reads 0x{readback:02X}"
        if readback is not None and readback not in ALL_MODE_STUCK_VALUES:
            logger.warning("RTK GPS: exit at open confirmed after %d attempt(s); register 92 "
                           "now reads 0x%02X", self._open_exit_tries, readback)
            self._open_exit_since = None
            return
        if self._open_exit_tries == 1 or self._open_exit_tries % 10 == 0:
            logger.warning("RTK GPS: exit at open not confirmed (%s), attempt %d; retrying "
                           "every %.0f s for up to %.0f s", why, self._open_exit_tries,
                           self._OPEN_EXIT_RETRY_S, self._OPEN_EXIT_GIVE_UP_S)

    def _reopen_bus(self, smbus2, bus: int, addr: int, i2c):
        """Close and reopen the SMBus (the ten-error path, and once after a
        GSV stall). An owed GSV exit gets a forced attempt before the close
        and right after the reopen; then the check of register 92 at open
        runs again. Returns (bus, stopped)."""
        if self._gsv is not None:
            self._gsv.exit_now(i2c, addr)
        try:
            i2c.close()
        except Exception:
            pass
        if self._stop_event.wait(self._REOPEN_BACKOFF_S):
            return i2c, True
        try:
            i2c = smbus2.SMBus(bus)
            with self._lock:
                self._reconnect_count += 1
                self._consecutive_i2c_errors = 0
            logger.warning("RTK GPS: I2C bus reopened")
        except Exception:
            logger.exception("RTK GPS: failed to reopen I2C bus")
            return i2c, False
        if self._gsv is not None:
            self._gsv.exit_now(i2c, addr)
        self._check_all_data_mode(i2c, addr)
        return i2c, False

    def _read_loop(self) -> None:
        try:
            import smbus2
        except ImportError:
            logger.error("smbus2 not installed — RTK GPS reader cannot start")
            return

        bus = self._cfg.i2c_bus
        addr = self._cfg.i2c_addr
        interval = 1.0 / max(self._cfg.poll_hz, 0.1)

        # The service can start while I2C bus 1 is locked (docs/i2c_bus_guard.md
        # unlocks it later). Keep trying to find the receiver instead of
        # giving up for the life of the process. One attempt per
        # _DETECT_RETRY_S, so a stuck bus is not hammered. Log the first
        # failure, then one line every _DETECT_LOG_EVERY failures.
        i2c = None
        failures = 0
        while i2c is None and not self._stop_event.is_set():
            i2c = self._try_open(smbus2, bus, addr)
            if i2c is not None:
                break
            failures += 1
            if failures == 1 or failures % self._DETECT_LOG_EVERY == 0:
                logger.warning(
                    "RTK GPS not found on I2C bus %d addr 0x%02X (%d failed "
                    "attempts); retrying every %.0f s",
                    bus, addr, failures, self._DETECT_RETRY_S,
                )
            if self._stop_event.wait(self._DETECT_RETRY_S):
                return
        if i2c is None:
            return
        if failures:
            logger.warning("RTK GPS found after %d failed attempts", failures)

        try:
            while not self._stop_event.is_set():
                poll_ok = False
                try:
                    self._poll(i2c, addr)
                    with self._lock:
                        self._consecutive_i2c_errors = 0
                    poll_ok = True
                except Exception:
                    with self._lock:
                        self._consecutive_i2c_errors += 1
                        self._poll_error_count += 1
                        consecutive = self._consecutive_i2c_errors
                    logger.warning(
                        "RTK GPS poll error (%d consecutive)", consecutive, exc_info=True
                    )
                    if consecutive >= self._CONSECUTIVE_ERROR_LIMIT:
                        logger.warning(
                            "RTK GPS: %d consecutive I2C errors — closing and reopening bus",
                            consecutive,
                        )
                        i2c, stopped = self._reopen_bus(smbus2, bus, addr, i2c)
                        if stopped:
                            break
                # GSV: after the position poll and outside its try, so a GSV
                # problem never counts toward the bus reopen. Its time comes
                # off the wait (0 when GSV is off or idle).
                gsv_spent = self._gsv_tick(i2c, addr, poll_ok)
                # An exit owed by the check at open (register 92 read 0xAA):
                # once per second, good or failed poll, up to 60 s.
                self._try_open_exit(i2c, addr)
                if self._gsv is not None and self._gsv.take_reopen_request(self._epoch_count):
                    logger.warning(
                        "RTK GPS: no position epoch after a GSV stall — closing and reopening bus"
                    )
                    i2c, stopped = self._reopen_bus(smbus2, bus, addr, i2c)
                    if stopped:
                        break
                if self._stop_event.wait(max(0.0, interval - gsv_spent)):
                    break
        finally:
            if self._gsv is not None:
                self._gsv.close(i2c, addr)
            try:
                i2c.close()
            except Exception:
                pass

    def _ensure_lora_mode(self, i2c, addr: int) -> None:
        """Read register 93 first; write MODULE_LORA (10) only on mismatch;
        read back and log the confirmed mode at WARNING (the app installs
        no logging handler, so INFO is dropped — this must reach journalctl)."""
        current = i2c.read_i2c_block_data(addr, _REG_OPERATION, 1)[0]
        with self._lock:
            self._last_mode_value = current
        if current == _MODULE_LORA:
            logger.warning("RTK GPS: already in LoRa mode (register 93 = %d)", current)
            return
        i2c.write_i2c_block_data(addr, _REG_OPERATION, [_MODULE_LORA])
        time.sleep(1.0)
        confirmed = i2c.read_i2c_block_data(addr, _REG_OPERATION, 1)[0]
        with self._lock:
            self._last_mode_value = confirmed
        if confirmed == _MODULE_LORA:
            logger.warning("RTK GPS: LoRa mode confirmed (register 93 = %d)", confirmed)
        else:
            logger.warning(
                "RTK GPS: LoRa mode write did not take — register 93 reads %d after write",
                confirmed,
            )

    def _poll(self, i2c, addr: int) -> None:
        # Register 32 (DIFID_L) is read FIRST, then registers 0-31 as one
        # block, so the two halves of station_id (DIFID_H at 31, DIFID_L at
        # 32) cannot tear across two I2C transactions landing on either
        # side of a device-side register update.
        difid_l = i2c.read_i2c_block_data(addr, _REG_DIFID_L, 1)[0]
        raw = i2c.read_i2c_block_data(addr, 0, 32)

        if self._gsv is not None and self._gsv.request_open():
            # Hold: a GSV request is open (between the 0xAA request and a
            # good exit write), and the vendor code does not show that the
            # position registers stay valid in "all data mode". The reads
            # above still run, so bus errors still count; nothing is
            # published, no RMC/VTG is read, and the UTC key is not used up,
            # so the first poll after the exit publishes the current epoch.
            # The held reading ages through its timestamp.
            with self._lock:
                self._gsv_held_polls += 1
            return

        utc_key = (
            raw[_REG_YEAR_H], raw[_REG_YEAR_L], raw[_REG_MONTH], raw[_REG_DATE],
            raw[_REG_HOUR], raw[_REG_MINUTE], raw[_REG_SECOND],
        )
        if utc_key == self._last_utc_key:
            # Same epoch as the last publish (5 Hz poll vs. ~1 Hz GPS
            # update) -- publishing again would just alias the same fix
            # under a newer timestamp. The data-flush register (80) is
            # deliberately NOT used for this gate: it did not reliably
            # correspond to a genuinely new epoch.
            return
        self._last_utc_key = utc_key
        self._epoch_count += 1

        lat = self._parse_lat(raw)
        lon = self._parse_lon(raw)
        quality = raw[_REG_GPS_STATE]
        sats = raw[_REG_USE_STAR]
        hdop = raw[_REG_HDOP_Z] + raw[_REG_HDOP_Z + 1] / 100.0
        alt = self._parse_alt(raw)
        sep = self._parse_sep(raw)
        diff_age = raw[_REG_DIF_Z] + raw[_REG_DIF_X] / 100.0
        station_id = raw[_REG_DIFID_H] * 256 + difid_l
        utc_iso = self._format_utc(raw)

        cog_deg = sog_mps = nmea_mode = None
        cog_every = max(1, int(self._cfg.cog_read_every))
        if self._cfg.read_nmea_sentences and (self._epoch_count % cog_every == 0):
            cog_deg, sog_mps, nmea_mode = self._read_course_speed(i2c, addr)

        with self._lock:
            prev_quality = self._reading.fix_quality if self._reading is not None else None
        if prev_quality is not None and prev_quality != quality:
            logger.warning(
                "RTK GPS fix_quality %d -> %d (utc=%s sats=%d hdop=%.2f "
                "diff_age_s=%.1f station_id=%d)",
                prev_quality, quality, utc_iso, sats, hdop, diff_age, station_id,
            )

        reading = GpsReading(
            latitude=lat,
            longitude=lon,
            altitude_m=alt,
            fix_quality=quality,
            satellites_used=sats,
            hdop=hdop,
            diff_age_s=diff_age,
            station_id=station_id,
            timestamp=time.monotonic(),
            utc_iso=utc_iso,
            geoid_sep_m=sep,
            cog_deg=cog_deg,
            sog_mps=sog_mps,
            nmea_mode=nmea_mode,
        )
        with self._lock:
            self._reading = reading
            self._last_poll_ok_t = time.monotonic()

    def _read_course_speed(self, i2c, addr: int) -> tuple[float | None, float | None, str | None]:
        """Read course/speed over ground: RMC primary, VTG as a course/speed
        fallback when RMC's course field is empty. Never raises -- any
        failure increments self._rmc_errors (RMC only) and is logged, and
        the main position read is unaffected either way."""
        cog_deg = sog_mps = mode = None
        try:
            rmc = self._read_gnss_sentence(i2c, addr, _REG_RMC_LEN, _REG_RMC_ALL)
            if rmc:
                cog_deg, sog_mps, mode = parse_rmc_sentence(rmc)
        except Exception:
            with self._lock:
                self._rmc_errors += 1
            logger.debug("RTK GPS RMC read/parse failed", exc_info=True)
            return None, None, None

        if cog_deg is None:
            try:
                vtg = self._read_gnss_sentence(i2c, addr, _REG_VTG_LEN, _REG_VTG_ALL)
                if vtg:
                    vtg_cog, vtg_sog = parse_vtg_sentence(vtg)
                    if vtg_cog is not None:
                        cog_deg = vtg_cog
                    if sog_mps is None and vtg_sog is not None:
                        sog_mps = vtg_sog
            except Exception:
                logger.debug("RTK GPS VTG fallback read/parse failed", exc_info=True)

        return cog_deg, sog_mps, mode

    @staticmethod
    def _read_gnss_sentence(i2c, addr: int, reg_len: int, reg_all: int) -> str:
        """Mirrors DFRobot_RTK_LoRa.get_gnss_message()'s I2C-mode loop: read
        the 1-byte length from reg_len, then for each 32-byte chunk write
        the running byte offset back to reg_len and read the chunk from
        reg_all."""
        length = i2c.read_i2c_block_data(addr, reg_len, 1)[0]
        if length == 0:
            return ""
        len1, len2 = divmod(length, 32)
        chunks: list[int] = []
        writelen = 0
        for num in range(len1 + 1):
            read_len = len2 if num == len1 else 32
            if read_len == 0:
                break
            i2c.write_i2c_block_data(addr, reg_len, [writelen & 0xFF])
            chunk = i2c.read_i2c_block_data(addr, reg_all, read_len)
            chunks.extend(chunk)
            writelen += read_len
            time.sleep(0.001)
        time.sleep(0.01)
        return "".join(chr(b) for b in chunks)

    @staticmethod
    def _format_utc(raw: list[int]) -> str | None:
        year = raw[_REG_YEAR_H] * 256 + raw[_REG_YEAR_L]
        if year == 0:
            return None
        month, date = raw[_REG_MONTH], raw[_REG_DATE]
        hour, minute, second = raw[_REG_HOUR], raw[_REG_MINUTE], raw[_REG_SECOND]
        return f"{year:04d}-{month:02d}-{date:02d}T{hour:02d}:{minute:02d}:{second:02d}Z"

    @staticmethod
    def _parse_lat(raw: list[int]) -> float:
        dd = raw[_REG_LAT_1]
        mm = raw[_REG_LAT_1 + 1]
        mmmmm = raw[_REG_LAT_1 + 2] * 65536 + raw[_REG_LAT_1 + 3] * 256 + raw[_REG_LAT_1 + 4]
        direction = chr(raw[_REG_LAT_1 + 5])
        deg = dd + mm / 60.0 + mmmmm / 100000.0 / 60.0
        return -deg if direction == "S" else deg

    @staticmethod
    def _parse_lon(raw: list[int]) -> float:
        ddd = raw[_REG_LON_1]
        mm = raw[_REG_LON_1 + 1]
        mmmmm = raw[_REG_LON_1 + 2] * 65536 + raw[_REG_LON_1 + 3] * 256 + raw[_REG_LON_1 + 4]
        direction = chr(raw[_REG_LON_1 + 5])
        deg = ddd + mm / 60.0 + mmmmm / 100000.0 / 60.0
        return -deg if direction == "W" else deg

    @staticmethod
    def _parse_alt(raw: list[int]) -> float:
        h = raw[_REG_ALT_H]
        sign = 1.0
        if h & 0x80:
            h &= 0x7F
            sign = -1.0
        return (h * 256 + raw[_REG_ALT_H + 1] + raw[_REG_ALT_H + 2] / 100.0) * sign

    @staticmethod
    def _parse_sep(raw: list[int]) -> float:
        """Geoid separation (registers 26-28) -- same sign/scale shape as
        _parse_alt (registers 23-25)."""
        h = raw[_REG_SEP_H]
        sign = 1.0
        if h & 0x80:
            h &= 0x7F
            sign = -1.0
        return (h * 256 + raw[_REG_SEP_H + 1] + raw[_REG_SEP_H + 2] / 100.0) * sign
