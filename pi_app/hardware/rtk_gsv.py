"""
Per-satellite signal logging (NMEA GSV) from the RTK rover's full NMEA buffer.

Why: docs/rtk_float_investigation.md (2.3a, 3) and docs/rtk_test_plan_2026-11-25.md
section 8 item 1. Per-satellite C/N0 with the NMEA 4.10+ signal ID shows
whether the rover tracks one band or two (L1 against L5) and how strong
each band is.

Protocol (vendored from DFRobot_RTK_LoRa, the same source as rtk_gps.py:
python/raspberrypi/DFRobot_RTK_LoRa.py ``get_gnss_len()`` / ``get_all_gnss()``,
and src/DFRobot_RTK_LoRa.cpp ``getGnssLen()`` / ``getAllGnss()``):

1. Write 0xAA to register 92 (REG_ALL_MODE), twice, 1 ms apart (the Python
   driver writes it twice; the Arduino driver comments it "enter all data
   mode").
2. Poll register 92: 0x55 means the buffer is ready (the vendor then reads
   92 once more), 0xFF means no data. The vendor polls every 100 ms and
   gives up after about 2 s.
3. Read registers 89-90 (REG_ALL_LEN_H/L): the buffer length, big-endian.
4. For each 32-byte chunk: write the running byte offset (2 bytes,
   big-endian) to register 89, then read the chunk from register 91
   (REG_ALL). The vendor sleeps 1 ms after the write and after the read.
5. Write 3 to register 92. Only the Arduino driver does this (after every
   read); the Python driver never leaves the mode. It is done here so the
   co-processor is not left in "all data mode".

So this read WRITES register 92 (0xAA, then 3), not only the offset
register. That is a co-processor mode write. GpsConfig.gsv_logging_enabled
was False until Kevin turned it on (2026-12-11); the first run is the
one-time probe of the test plan, parked and disarmed, with the journal
watched. False turns it off.

Exit write (Grok reviews of 7488e96 and 749c1ee): from just before the
first 0xAA write, an exit is owed until a write of 3 to register 92 is
CONFIRMED by a read-back outside {0x55, 0xAA} (3 itself is not required:
the idle value is not known). A failed write, a failed read-back or a
read-back of 0x55/0xAA keep it owed. The exit is tried at once after a read
or a failure, then at most once per second on every tick (good or failed
position poll, also after GSV turns off), before the bus is closed and
right after it is reopened, and at service stop. The check of register 92
at each bus open (read-only unless it reads 0xAA) lives in RtkGpsReader.

Position hold: while an exit is owed, RtkGpsReader still reads the
position registers (so bus errors still count), but publishes no new
GpsReading and reads no RMC/VTG; the vendor code does not show that the
position registers stay valid in "all data mode". The reading ages, and
consumers see that through its timestamp. To keep the hold short, a
request starts only right after a new epoch, and once the buffer is ready
the whole buffer is read in one step. A typical hold is 0.5-1.2 s. The
hold is capped at ``_HOLD_CAP_S`` (10 s): past that, positions are
published again (holding GPS forever is worse), GSV turns off, the exit
keeps being retried, and one error line goes to the journal.

Bus safety (the bus is shared with the X1202 gauge; docs/i2c_bus_guard.md):
the work runs in the GPS reader thread after the position poll, never in
the control loop; the reader takes the GSV time off its wait. GSV errors
have their own counters, never the position read's bus-reopen counter. On
any failure the interval doubles (up to 5 min). GSV turns off until the
next service restart, with one journal line, after ``_DISABLE_AFTER``
failures in a row, after ``_POSITION_ERRORS_DISABLE`` position-poll errors
in one request window (from the request until the first epoch after its
exit; the count resets after a clean request), after the hold cap, or when
no new position epoch arrives within ``_STALL_S`` after a confirmed exit.
A stall is treated as a bus fault, also after GSV turned off: the exit is
sent again, and if the next epoch still does not come within
``_STALL_REOPEN_S``, RtkGpsReader closes and reopens the bus once.

Signal ID to band table (NMEA 0183 v4.11 GSV signal IDs, as tabulated in
gpsd's "NMEA Revealed", https://gpsd.gitlab.io/gpsd/NMEA.html, read
2026-11-25). The LC29HDA tracks GPS/QZSS L1 C/A + L5, Galileo E1 + E5a,
BeiDou B1I + B2a, GLONASS L1 and NavIC L5 (Quectel product page). Not
verified on this rover's firmware: its actual signal ID values.
"""

from __future__ import annotations

import json
import logging
import re
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

logger = logging.getLogger(__name__)

# DFRobot I2C registers for the full NMEA buffer (see module docstring).
REG_ALL_LEN_H = 89   # length high byte; also the offset-write register (2 bytes)
REG_ALL_LEN_L = 90   # length low byte (read together with 89)
REG_ALL = 91         # buffer data, read in chunks of up to 32 bytes
REG_ALL_MODE = 92    # request / ready handshake
ALL_MODE_REQUEST = 0xAA
ALL_MODE_READY = 0x55
ALL_MODE_NO_DATA = 0xFF
ALL_MODE_EXIT = 3    # Arduino driver, after every read
_CHUNK = 32

# Talker ID -> short system code. GB is NMEA 4.11, BD the older BeiDou
# talker; PQ is Quectel's own QZSS talker (gpsd: "Quectel quirk").
TALKER_SYSTEM = {
    "GP": "GPS", "GL": "GLO", "GA": "GAL", "GB": "BDS", "BD": "BDS",
    "GQ": "QZSS", "PQ": "QZSS", "QZ": "QZSS", "GI": "NAVIC", "GN": "GNSS",
}
# GSA system ID field (NMEA 4.11).
SYSTEM_ID = {1: "GPS", 2: "GLO", 3: "GAL", 4: "BDS", 5: "QZSS", 6: "NAVIC"}
SYSTEM_NAME = {
    "GPS": "GPS", "GLO": "GLONASS", "GAL": "Galileo", "BDS": "BeiDou",
    "QZSS": "QZSS", "NAVIC": "NavIC", "GNSS": "GNSS",
}
_SYSTEM_ORDER = ("GPS", "GAL", "BDS", "GLO", "QZSS", "NAVIC", "GNSS")

# NMEA 4.11 signal ID -> band label, per system. Signal 0 means "all
# signals" and maps to "all"; an ID missing from the table maps to
# "sig<hex>"; a sentence without a signal ID field maps to "unknown".
SIGNAL_BANDS: dict[str, dict[int, str]] = {
    # 1 L1 C/A, 2 L1 P(Y), 3 L1 M, 4 L2 P(Y), 5 L2C-M, 6 L2C-L, 7 L5-I, 8 L5-Q
    "GPS": {1: "L1", 2: "L1P", 3: "L1M", 4: "L2P", 5: "L2C", 6: "L2C", 7: "L5", 8: "L5"},
    # 1 L1 C/A, 2 L1 P, 3 L2 C/A, 4 L2 P
    "GLO": {1: "L1", 2: "L1P", 3: "L2", 4: "L2P"},
    # 1 E5a, 2 E5b, 3 E5a+b, 4 E6-A, 5 E6-BC, 6 L1-A, 7 L1-BC (E1)
    "GAL": {1: "E5a", 2: "E5b", 3: "E5ab", 4: "E6", 5: "E6", 6: "E1", 7: "E1"},
    # 1 B1I, 2 B1Q, 3 B1C, 4 B1A, 5 B2-a, 6 B2-b, 7 B2 a+b, 8 B3I, 9 B3Q,
    # A B3A, B B2I, C B2Q. Note: B (11) is B2I (BeiDou-2, 1207 MHz), not B2a.
    "BDS": {1: "B1I", 2: "B1Q", 3: "B1C", 4: "B1A", 5: "B2a", 6: "B2b", 7: "B2ab",
            8: "B3I", 9: "B3Q", 10: "B3A", 11: "B2I", 12: "B2Q"},
    # 1 L1 C/A, 2 L1C(D), 3 L1C(P), 4 LIS, 5 L2C-M, 6 L2C-L, 7 L5-I, 8 L5-Q,
    # 9 L6D, A L6E
    "QZSS": {1: "L1", 2: "L1C", 3: "L1C", 4: "L1S", 5: "L2C", 6: "L2C", 7: "L5", 8: "L5",
             9: "L6", 10: "L6"},
    # 1 L5-SPS, 2 S-SPS, 3 L5-RS, 4 S-RS, 5 L1-SPS
    "NAVIC": {1: "L5", 2: "S", 3: "L5", 4: "S", 5: "L1"},
}
# Bands the journal line always shows for these systems (0 when absent),
# so a missing second band is visible.
_JOURNAL_BANDS = {
    "GPS": ("L1", "L5"), "GAL": ("E1", "E5a"), "BDS": ("B1I", "B2a"), "GLO": ("L1",),
}

# One sentence: $<id>,<fields>*HH. The id is a 2-letter talker plus a
# 3-letter type, or a proprietary id ($P...). A fragment cut at the buffer
# end has no *HH and does not match.
_SENTENCE_RE = re.compile(r"\$([A-Z][A-Z0-9]{1,9}),([^$*\r\n]*)\*([0-9A-Fa-f]{2})")


def band_for(system: str, signal_id: int | None) -> str:
    """Band label for a system and NMEA 4.11 signal ID (see SIGNAL_BANDS)."""
    if signal_id is None:
        return "unknown"
    if signal_id == 0:
        return "all"
    table = SIGNAL_BANDS.get(system)
    if table is None:
        return "unknown"
    return table.get(signal_id, f"sig{signal_id:X}")


@dataclass(frozen=True)
class GsvSatellite:
    system: str               # short code, see TALKER_SYSTEM
    sv: int
    elevation_deg: int | None
    azimuth_deg: int | None
    cn0_dbhz: int | None      # None when the satellite is in view but not tracked
    band: str
    signal_id: int | None


@dataclass
class NmeaBufferScan:
    sentence_counts: dict[str, int] = field(default_factory=dict)  # e.g. {"GSV": 17}
    bad: int = 0              # checksum failures, malformed GSV/GSA, cut fragments
    gsv_count: int = 0
    gsv_with_signal_id: int = 0
    gsv_talkers: dict[str, int] = field(default_factory=dict)  # e.g. {"GP": 2, "GA": 2}
    satellites: list[GsvSatellite] = field(default_factory=list)
    used: dict[str, set[int]] | None = None  # from GSA; None when the buffer has no GSA

    @property
    def has_signal_ids(self) -> bool | None:
        if self.gsv_count == 0:
            return None
        return self.gsv_with_signal_id > 0


def _int_or_none(s: str) -> int | None:
    s = s.strip()
    if not s:
        return None
    try:
        return int(s)
    except ValueError:
        return None


def _checksum_ok(sentence_id: str, body: str, hh: str) -> bool:
    c = 0
    for ch in sentence_id:
        c ^= ord(ch)
    c ^= ord(",")
    for ch in body:
        c ^= ord(ch)
    return c == int(hh, 16)


def parse_gsv_fields(talker: str, fields: list[str]) -> tuple[list[GsvSatellite], bool]:
    """Parse the fields of one GSV sentence (after the sentence id).

    Layout: total, number, in view, then (sv, elevation, azimuth, C/N0)
    groups, then (NMEA 4.10+) one signal ID field. Returns (satellites,
    has_signal_id_field). Raises ValueError on a malformed sentence.
    Empty elevation/azimuth/C/N0 fields are kept as None.
    """
    if len(fields) < 3:
        raise ValueError("GSV too short")
    rest = fields[3:]
    extra = len(rest) % 4
    if extra == 0:
        sig_field = None
    elif extra == 1:
        sig_field = rest[-1].strip()
        rest = rest[:-1]
    else:
        raise ValueError(f"GSV has {len(rest)} fields after the header")
    signal_id = None
    if sig_field:
        try:
            signal_id = int(sig_field, 16)
        except ValueError:
            signal_id = None
    system = TALKER_SYSTEM.get(talker, talker)
    band = band_for(system, signal_id) if sig_field is not None else "unknown"
    sats: list[GsvSatellite] = []
    for i in range(0, len(rest), 4):
        sv = _int_or_none(rest[i])
        if sv is None:
            continue
        sats.append(GsvSatellite(
            system=system,
            sv=sv,
            elevation_deg=_int_or_none(rest[i + 1]),
            azimuth_deg=_int_or_none(rest[i + 2]),
            cn0_dbhz=_int_or_none(rest[i + 3]),
            band=band,
            signal_id=signal_id,
        ))
    return sats, sig_field is not None


def parse_gsa_fields(talker: str, fields: list[str]) -> tuple[str | None, set[int]]:
    """Parse the fields of one GSA sentence (after the sentence id):
    mode, fix type, 12 SV slots, PDOP, HDOP, VDOP, then (NMEA 4.11) the
    system ID. Returns (system or None, used SVs). Raises ValueError."""
    if len(fields) < 14:
        raise ValueError("GSA too short")
    svs = {v for v in (_int_or_none(f) for f in fields[2:14]) if v is not None}
    system = None
    if len(fields) >= 18 and fields[17].strip():
        try:
            system = SYSTEM_ID.get(int(fields[17].strip(), 16))
        except ValueError:
            system = None
    if system is None and talker != "GN":
        system = TALKER_SYSTEM.get(talker)
    return system, svs


def scan_nmea_buffer(text: str) -> NmeaBufferScan:
    """Find every checksum-valid sentence in the buffer text; parse GSV and
    GSA. Bad checksums, malformed GSV/GSA and fragments cut at either end
    of the buffer are counted in ``bad`` and dropped. Satellites are
    de-duplicated on (system, band, sv), the last copy wins."""
    scan = NmeaBufferScan()
    matched = 0
    by_key: dict[tuple[str, str, int], GsvSatellite] = {}
    used: dict[str, set[int]] = {}
    saw_gsa = False
    for m in _SENTENCE_RE.finditer(text):
        matched += 1
        sid, body, hh = m.group(1), m.group(2), m.group(3)
        if not _checksum_ok(sid, body, hh):
            scan.bad += 1
            continue
        # Standard ids are talker (2) + type (3); "PQ" is Quectel's QZSS
        # talker, any other $P... id is proprietary (for example $PQTMxxx).
        if len(sid) == 5 and (sid[:2] in TALKER_SYSTEM or not sid.startswith("P")):
            talker, stype = sid[:2], sid[2:]
        else:
            talker, stype = "", sid
        fields = body.split(",")
        if stype == "GSV":
            try:
                sats, has_sig = parse_gsv_fields(talker, fields)
            except ValueError:
                scan.bad += 1
                continue
            scan.gsv_count += 1
            scan.gsv_talkers[talker] = scan.gsv_talkers.get(talker, 0) + 1
            if has_sig:
                scan.gsv_with_signal_id += 1
            for s in sats:
                by_key[(s.system, s.band, s.sv)] = s
        elif stype == "GSA":
            try:
                system, svs = parse_gsa_fields(talker, fields)
            except ValueError:
                scan.bad += 1
                continue
            saw_gsa = True
            if system is not None:
                used.setdefault(system, set()).update(svs)
        scan.sentence_counts[stype] = scan.sentence_counts.get(stype, 0) + 1
    # Sentence starts that never became a full sentence (cut at the end of
    # the buffer, or torn by a buffer update between chunks).
    scan.bad += max(0, text.count("$") - matched)
    scan.satellites = list(by_key.values())
    scan.used = used if saw_gsa else None
    return scan


def _system_rank(system: str) -> int:
    try:
        return _SYSTEM_ORDER.index(system)
    except ValueError:
        return len(_SYSTEM_ORDER)


def summarize(sats: list[GsvSatellite]) -> dict:
    """Compact per-band summary for the per-tick log:
    {"in_view": n, "bands": {"GPS L1": [count with C/N0, mean, max], ...}}.
    A satellite counts only with a C/N0 above 0. A band with no such
    satellite is left out (absent means 0)."""
    groups: dict[tuple[str, str], list[int]] = {}
    for s in sats:
        if s.cn0_dbhz is not None and s.cn0_dbhz > 0:
            groups.setdefault((s.system, s.band), []).append(s.cn0_dbhz)
    bands = {}
    for system, band in sorted(groups, key=lambda k: (_system_rank(k[0]), k[1])):
        vals = groups[(system, band)]
        bands[f"{system} {band}"] = [len(vals), round(sum(vals) / len(vals), 1), max(vals)]
    in_view = len({(s.system, s.sv) for s in sats})
    return {"in_view": in_view, "bands": bands}


def format_journal_line(summary: dict, reading=None) -> str:
    """One readable line, for example
    ``GSV (sats with C/N0, mean dB-Hz): GPS L1 9 (38) L5 4 (33); Galileo E1 7 (40) E5a 6 (36); ...; fix 5, 31 used, diff 1.0 s``.
    GPS, Galileo, BeiDou and GLONASS always show their L1 and L5-class
    bands (0 when absent)."""
    bands = summary.get("bands", {})
    per_system: dict[str, dict[str, list]] = {}
    for key, val in bands.items():
        system, _, band = key.partition(" ")
        per_system.setdefault(system, {})[band] = val
    parts = []
    systems = list(_JOURNAL_BANDS) + sorted(
        (s for s in per_system if s not in _JOURNAL_BANDS), key=_system_rank)
    for system in systems:
        found = per_system.get(system, {})
        order = list(_JOURNAL_BANDS.get(system, ())) + sorted(
            b for b in found if b not in _JOURNAL_BANDS.get(system, ()))
        items = []
        for band in order:
            val = found.get(band)
            items.append(f"{band} {val[0]} ({val[1]:.0f})" if val else f"{band} 0")
        parts.append(f"{SYSTEM_NAME.get(system, system)} " + " ".join(items))
    line = "GSV (sats with C/N0, mean dB-Hz): " + "; ".join(parts)
    if reading is not None:
        line += (f"; fix {reading.fix_quality}, {reading.satellites_used} used, "
                 f"diff {reading.diff_age_s:.1f} s")
    return line


def build_jsonl_record(scan: NmeaBufferScan, reading, *, length: int, read_ms: float,
                       span_ms: float, wall_ts: float) -> dict:
    """One line of logs/gsv_YYYYMMDD.jsonl. ``sats`` rows are
    [system, sv, elevation, azimuth, cn0, band, used]; ``used`` is 1/0 from
    GSA, or null when the buffer has no GSA for that system."""
    rows = []
    for s in sorted(scan.satellites, key=lambda s: (_system_rank(s.system), s.band, s.sv)):
        used = None
        if scan.used is not None and s.system in scan.used:
            used = 1 if s.sv in scan.used[s.system] else 0
        rows.append([s.system, s.sv, s.elevation_deg, s.azimuth_deg, s.cn0_dbhz, s.band, used])
    return {
        "ts": round(wall_ts, 3),
        "ts_iso": datetime.fromtimestamp(wall_ts).strftime("%Y-%m-%d %H:%M:%S"),
        "utc": getattr(reading, "utc_iso", None),
        "fix": getattr(reading, "fix_quality", None),
        "sats_used": getattr(reading, "satellites_used", None),
        "hdop": round(reading.hdop, 2) if reading is not None else None,
        "diff_age_s": round(reading.diff_age_s, 2) if reading is not None else None,
        "station_id": getattr(reading, "station_id", None),
        "bytes": length,
        "read_ms": round(read_ms, 1),
        "span_ms": round(span_ms),
        "sentences": scan.sentence_counts,
        "bad": scan.bad,
        "sig_ids": scan.has_signal_ids,
        "gsv_talkers": scan.gsv_talkers,
        "sats": rows,
    }


class GsvJsonlWriter:
    """Appends one compact JSON line per read to <log_dir>/gsv_YYYYMMDD.jsonl
    (local date, like the run logs; pruned with them after 7 days by
    log_gating.cleanup_old_logs)."""

    def __init__(self, log_dir: Path) -> None:
        self._dir = Path(log_dir)

    def path_for(self, wall_ts: float) -> Path:
        return self._dir / f"gsv_{datetime.fromtimestamp(wall_ts).strftime('%Y%m%d')}.jsonl"

    def write(self, record: dict, wall_ts: float) -> None:
        path = self.path_for(wall_ts)
        with open(path, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(record, separators=(",", ":")) + "\n")


_IDLE = "idle"
_WAIT_READY = "waiting"
_DISABLED = "disabled"

# Register 92 values that mean the chip is still in the full-buffer
# handshake ("all data mode"): 0xAA is the request the host writes, 0x55
# the co-processor's "ready" answer. An exit write counts only when a
# read-back shows a value outside this set (3 is not required: the idle
# value is not known). 0xFF ("no data") is left out: it could also be a
# power-on value.
ALL_MODE_STUCK_VALUES = (ALL_MODE_REQUEST, ALL_MODE_READY)


class GsvBufferReader:
    """Rate-limited read of the full NMEA buffer, stepped by RtkGpsReader's
    thread after each position poll. ``step()`` never raises and returns
    the seconds it spent. See the module docstring for the exit write, the
    position hold and the guards."""

    _FIRST_READ_DELAY_S = 5.0    # after the first step, so position settles first
    _MIN_EVERY_S = 1.0
    _MAX_INTERVAL_S = 300.0      # backoff cap
    _DISABLE_AFTER = 6           # failures in a row -> off until restart
    _READY_TIMEOUT_S = 2.5       # vendor: 21 polls of 100 ms
    _READY_MAX_POLLS = 25
    _VENDOR_PRE_READ_SLEEP_S = 0.1  # vendor: between the length and the chunks
    _START_AFTER_EPOCH_S = 0.3   # start only right after a new epoch
    _STALL_S = 3.0               # no epoch this long after a request -> stall
    _STALL_REOPEN_S = 2.0        # then a bus reopen if still no epoch
    _POSITION_ERRORS_DISABLE = 2 # position poll errors in one request window -> off
    _EXIT_RETRY_S = 1.0          # exit write retry rate
    _EXIT_LOG_EVERY = 30         # journal every Nth unconfirmed exit (plus the first)
    _HOLD_CAP_S = 10.0           # longest position hold for one request
    _JOURNAL_EVERY_S = 300.0

    def __init__(self, cfg, *, log_dir: Path | None = None,
                 clock=time.monotonic, sleep=time.sleep, wall_clock=time.time) -> None:
        self._clock = clock
        self._sleep = sleep
        self._wall = wall_clock
        self._base_every = max(self._MIN_EVERY_S, float(cfg.gsv_read_every_s))
        self._interval = self._base_every
        self._max_bytes = max(_CHUNK, int(cfg.gsv_max_bytes))
        self._budget_s = float(cfg.gsv_read_budget_s)
        self._writer = GsvJsonlWriter(log_dir) if log_dir is not None else None
        self._lock = threading.Lock()

        self._state = _IDLE
        self._next_due: float | None = None
        # Exit owed (a request was sent and register 92 is not confirmed
        # out of the handshake yet), when that hold began, and whether the
        # hold cap has released the positions.
        self._exit_pending = False
        self._request_t = 0.0
        self._hold_released = False
        self._last_exit_try: float | None = None
        self._exit_failures = 0
        self._last_exit_readback: int | None = None
        self._exit_announced = False
        self._mode_before: int | None = None
        self._epoch = 0
        self._guard_since: float | None = None
        self._guard_epoch = 0
        self._reopen_due: float | None = None
        self._reopen_epoch = 0
        self._window_errors = 0
        self._stall_handled = False  # the stall path runs once per process
        self._reset_read()

        self._reads_ok = 0
        self._failures = 0
        self._consecutive_failures = 0
        self._last_error: str | None = None
        self._last_read_ms: float | None = None
        self._last_bytes: int | None = None
        self._write_errors = 0
        self._position_errors = 0
        self._announced = False
        self._last_journal_t: float | None = None
        self._summary: dict | None = None
        self._summary_t: float | None = None

    # -- public, any thread ------------------------------------------------

    def get_summary(self) -> dict | None:
        with self._lock:
            summary, t = self._summary, self._summary_t
        if summary is None:
            return None
        return {"age_s": round(self._clock() - t, 1), **summary}

    def health(self) -> dict:
        with self._lock:
            return {
                "gsv_state": self._state,
                "gsv_request_open": self._exit_pending,
                "gsv_hold_released": self._hold_released,
                "gsv_reads": self._reads_ok,
                "gsv_failures": self._failures,
                "gsv_interval_s": self._interval,
                "gsv_last_read_ms": self._last_read_ms,
                "gsv_last_bytes": self._last_bytes,
                "gsv_last_error": self._last_error,
                "gsv_position_errors": self._position_errors,
                "gsv_exit_failures": self._exit_failures,
                "gsv_last_exit_readback": self._last_exit_readback,
            }

    # -- GPS reader thread only ---------------------------------------------

    def exit_owed(self) -> bool:
        """A request was sent and its exit is not confirmed yet."""
        return self._exit_pending

    def request_open(self) -> bool:
        """True while RtkGpsReader must hold position publishing: an exit is
        owed and the hold cap has not passed. Past _HOLD_CAP_S the hold is
        released (once, loudly), GSV turns off, and the exit keeps being
        retried."""
        if not self._exit_pending or self._hold_released:
            return False
        if self._clock() - self._request_t > self._HOLD_CAP_S:
            self._release_hold()
            return False
        return True

    def step(self, i2c, addr: int, *, epoch_count: int, last_epoch_t: float | None,
             reading, may_start: bool = True) -> float:
        """Work after a successful position poll. ``may_start`` False keeps
        a new request from starting (RtkGpsReader's exit at open is owed)."""
        self._epoch = epoch_count
        if (self._state == _DISABLED and not self._exit_pending
                and self._guard_since is None):
            return 0.0
        t0 = self._clock()
        try:
            self._step(i2c, addr, t0, epoch_count, last_epoch_t, reading, may_start)
        except Exception as exc:
            # No more I/O this tick; the exit is retried from the next tick.
            self._fail(f"I2C error: {exc}", i2c=None, addr=addr)
        return self._clock() - t0

    def on_position_error(self, epoch_count: int) -> None:
        """The position poll failed this tick: abort an open request with no
        I/O here (the exit is retried by service_exit). Errors inside one
        request window (from the request until the first epoch after its
        exit) are counted; _POSITION_ERRORS_DISABLE of them turn GSV off.
        The window count resets after a clean request."""
        self._epoch = epoch_count
        if self._state == _DISABLED:
            return
        if self._state == _WAIT_READY or self._exit_pending or self._guard_since is not None:
            self._window_errors += 1
            with self._lock:
                self._position_errors += 1
        if self._state == _WAIT_READY:
            self._fail("position poll error during a GSV request", i2c=None, addr=0)
        if self._state != _DISABLED and self._window_errors >= self._POSITION_ERRORS_DISABLE:
            self._disable(f"{self._window_errors} position poll errors in one GSV request window")

    def service_exit(self, i2c, addr: int) -> None:
        """Rate-limited exit retry (once per _EXIT_RETRY_S); for ticks whose
        position poll failed. Never raises."""
        if self._exit_pending:
            self.request_open()  # applies the hold cap
            self._attempt_exit(i2c, addr)

    def exit_now(self, i2c, addr: int) -> None:
        """Forced exit attempt if one is owed: before the bus is closed,
        right after it is reopened, and at service stop."""
        if self._exit_pending:
            self._attempt_exit(i2c, addr, force=True)

    close = exit_now

    def take_reopen_request(self, epoch_count: int) -> bool:
        """True once when a stall's bus reopen is due and no epoch came."""
        if self._reopen_due is None:
            return False
        if epoch_count > self._reopen_epoch:
            self._reopen_due = None
            return False
        if self._clock() >= self._reopen_due:
            self._reopen_due = None
            return True
        return False

    # -- internals -----------------------------------------------------------

    def _reset_read(self) -> None:
        self._t_start = 0.0
        self._ready_polls = 0
        self._busy_s = 0.0

    def _set_state(self, state: str) -> None:
        with self._lock:
            self._state = state

    def _step(self, i2c, addr, now, epoch_count, last_epoch_t, reading, may_start) -> None:
        if self._exit_pending and self._state != _WAIT_READY:
            self.request_open()  # applies the hold cap
            self._attempt_exit(i2c, addr, now=now)
        # Stall guard, armed by a confirmed exit and kept through a
        # disable: a new epoch must arrive within _STALL_S.
        if self._guard_since is not None:
            if epoch_count > self._guard_epoch:
                self._guard_since = None
                self._window_errors = 0  # a clean request window
            elif now - self._guard_since > self._STALL_S:
                self._on_stall(i2c, addr, now)
                return
        if self._state == _DISABLED:
            return
        if self._exit_pending and self._state == _IDLE:
            return  # the last request is not closed yet
        if self._state == _IDLE:
            if self._guard_since is not None or not may_start:
                return
            if self._next_due is None:
                self._next_due = now + self._FIRST_READ_DELAY_S
                return
            if now < self._next_due:
                return
            if last_epoch_t is None or now - last_epoch_t > self._START_AFTER_EPOCH_S:
                return
            self._start(i2c, addr, now)
        elif self._state == _WAIT_READY:
            self._check_ready(i2c, addr, now, reading)

    def _open_hold(self, now: float) -> None:
        self._exit_pending = True
        self._request_t = now
        self._hold_released = False

    def _start(self, i2c, addr, now) -> None:
        t0 = self._clock()
        self._reset_read()
        self._t_start = now
        self._window_errors = 0
        if self._mode_before is None:
            self._mode_before = i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)[0]
        self._open_hold(now)
        i2c.write_i2c_block_data(addr, REG_ALL_MODE, [ALL_MODE_REQUEST])
        self._sleep(0.001)
        i2c.write_i2c_block_data(addr, REG_ALL_MODE, [ALL_MODE_REQUEST])
        self._busy_s += self._clock() - t0
        self._set_state(_WAIT_READY)

    def _check_ready(self, i2c, addr, now, reading) -> None:
        t0 = self._clock()
        value = i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)[0]
        self._ready_polls += 1
        if value != ALL_MODE_READY:
            self._busy_s += self._clock() - t0
            if value == ALL_MODE_NO_DATA:
                self._fail("co-processor reports no data (register 92 = 0xFF)",
                           i2c=i2c, addr=addr)
            elif (self._ready_polls >= self._READY_MAX_POLLS
                  or now - self._t_start > self._READY_TIMEOUT_S):
                self._fail(f"buffer not ready after {now - self._t_start:.1f} s "
                           f"(register 92 = 0x{value:02X})", i2c=i2c, addr=addr)
            return
        i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)  # the vendor reads it once more
        raw = i2c.read_i2c_block_data(addr, REG_ALL_LEN_H, 2)
        self._busy_s += self._clock() - t0
        length = (raw[0] << 8) | raw[1]
        if length == 0 or length > self._max_bytes:
            self._fail(f"implausible buffer length {length} bytes (cap {self._max_bytes})",
                       i2c=i2c, addr=addr)
            return
        # The whole buffer in this step: positions are held while the
        # request is open, so a short request beats a sliced one. The
        # vendor's 0.1 s pause counts against the budget.
        t1 = self._clock()
        self._sleep(self._VENDOR_PRE_READ_SLEEP_S)
        buf = bytearray()
        offset = 0
        while offset < length:
            if self._busy_s + (self._clock() - t1) > self._budget_s:
                self._busy_s += self._clock() - t1
                self._fail(f"over budget: {self._busy_s * 1000:.0f} ms for {offset} of "
                           f"{length} bytes", i2c=i2c, addr=addr)
                return
            n = min(_CHUNK, length - offset)
            i2c.write_i2c_block_data(addr, REG_ALL_LEN_H, [(offset >> 8) & 0xFF, offset & 0xFF])
            self._sleep(0.001)
            chunk = i2c.read_i2c_block_data(addr, REG_ALL, n)
            if len(chunk) != n:
                raise ValueError(f"short chunk: {len(chunk)} of {n} bytes at {offset}")
            buf.extend(chunk)
            offset += n
            self._sleep(0.001)
        self._busy_s += self._clock() - t1
        self._finish(i2c, addr, buf, length, reading)

    def _finish(self, i2c, addr, buf: bytearray, length: int, reading) -> None:
        self._attempt_exit(i2c, addr, force=True)
        end = self._clock()
        read_ms = self._busy_s * 1000.0
        span_ms = (end - self._t_start) * 1000.0
        scan = scan_nmea_buffer(bytes(buf).decode("latin-1"))
        logger.debug("RTK GPS GSV: %d bytes, %.0f ms of bus work over %.0f ms",
                     length, read_ms, span_ms)
        if not self._announced:
            self._announced = True
            counts = ", ".join(f"{k} {v}" for k, v in sorted(scan.sentence_counts.items()))
            if scan.gsv_count:
                talkers = ", ".join(f"{k or '?'} {v}" for k, v in sorted(scan.gsv_talkers.items()))
                gsv = ("GSV yes (talkers " + talkers + "), "
                       + ("with signal IDs" if scan.has_signal_ids
                          else "without signal IDs (band unknown)"))
            else:
                gsv = "GSV no (the buffer carries no GSV sentences)"
            mode = f"0x{self._mode_before:02X}" if self._mode_before is not None else "unread"
            logger.warning(
                "RTK GPS full NMEA buffer (registers 89-92): %d bytes, %.0f ms of bus work, "
                "request open %.0f ms; sentences %s; bad %d; %s; register 92 read %s before "
                "the first request",
                length, read_ms, span_ms, counts or "none", scan.bad, gsv, mode,
            )
        if scan.gsv_count == 0:
            self._fail("the buffer has no GSV sentences", i2c=None, addr=addr)
            return
        summary = summarize(scan.satellites)
        wall = self._wall()
        with self._lock:
            self._reads_ok += 1
            self._consecutive_failures = 0
            self._interval = self._base_every
            self._last_read_ms = round(read_ms, 1)
            self._last_bytes = length
            self._summary, self._summary_t = summary, end
            self._state = _IDLE
        self._next_due = end + self._interval
        self._reset_read()
        if self._writer is not None:
            try:
                self._writer.write(build_jsonl_record(
                    scan, reading, length=length, read_ms=read_ms, span_ms=span_ms,
                    wall_ts=wall), wall)
            except Exception as exc:
                self._write_errors += 1
                if self._write_errors == 1:
                    logger.warning("RTK GPS GSV: cannot write the JSONL log: %s", exc)
        if self._last_journal_t is None or end - self._last_journal_t >= self._JOURNAL_EVERY_S:
            self._last_journal_t = end
            logger.warning("%s", format_journal_line(summary, reading))

    def _attempt_exit(self, i2c, addr, *, now: float | None = None, force: bool = False) -> bool:
        """Write 3 to register 92 and read it back, if an exit is owed. The
        exit counts only when the read-back shows a value outside
        ALL_MODE_STUCK_VALUES; a failed write, a failed read-back or 0x55 /
        0xAA keep it owed. Then the stall guard starts. Unforced attempts
        are limited to one per _EXIT_RETRY_S. Never raises."""
        if not self._exit_pending:
            return True
        if i2c is None:
            return False
        now = self._clock() if now is None else now
        if (not force and self._last_exit_try is not None
                and now - self._last_exit_try < self._EXIT_RETRY_S):
            return False
        self._last_exit_try = now
        try:
            i2c.write_i2c_block_data(addr, REG_ALL_MODE, [ALL_MODE_EXIT])
        except Exception as exc:
            self._exit_not_confirmed(f"write failed: {exc}")
            return False
        try:
            readback = i2c.read_i2c_block_data(addr, REG_ALL_MODE, 1)[0]
        except Exception as exc:
            self._exit_not_confirmed(f"read-back failed: {exc}")
            return False
        with self._lock:
            self._last_exit_readback = readback
        if readback in ALL_MODE_STUCK_VALUES:
            self._exit_not_confirmed(f"register 92 still reads 0x{readback:02X}")
            return False
        with self._lock:
            prior = self._exit_failures
            self._exit_pending = False
            self._exit_failures = 0
        released = self._hold_released
        self._hold_released = False
        if not self._stall_handled:
            # A re-sent exit after a stall does not re-arm the guard.
            self._guard_since, self._guard_epoch = self._clock(), self._epoch
        if prior or released or not self._exit_announced:
            self._exit_announced = True
            logger.warning("RTK GPS GSV: exit confirmed (3 written to register 92%s); "
                           "register 92 now reads 0x%02X",
                           f", after {prior} unconfirmed attempts" if prior else "", readback)
        else:
            logger.debug("RTK GPS GSV: exit confirmed; register 92 reads 0x%02X", readback)
        return True

    def _exit_not_confirmed(self, why: str) -> None:
        with self._lock:
            self._exit_failures += 1
            n = self._exit_failures
        if n == 1 or n % self._EXIT_LOG_EVERY == 0:
            held = ("positions published again (hold cap passed)" if self._hold_released
                    else "positions held")
            logger.warning("RTK GPS GSV: exit not confirmed (%s), %d in a row; %s, "
                           "retrying every %.0f s", why, n, held, self._EXIT_RETRY_S)

    def _release_hold(self) -> None:
        """The exit was not confirmed within _HOLD_CAP_S: holding GPS any
        longer is worse than publishing. Publish again, GSV off, keep
        retrying the exit."""
        self._hold_released = True
        rb = (f"0x{self._last_exit_readback:02X}" if self._last_exit_readback is not None
              else "unread")
        logger.error(
            "RTK GPS GSV: register 92 not confirmed out of full-buffer mode %.0f s after the "
            "request (last read-back %s, %d unconfirmed exits). Positions are published "
            "again although the registers may be unreliable; GSV is off until the next "
            "service restart; the exit is retried every %.0f s.",
            self._HOLD_CAP_S, rb, self._exit_failures, self._EXIT_RETRY_S)
        if self._state != _DISABLED:
            self._disable(f"exit not confirmed within {self._HOLD_CAP_S:.0f} s")

    def _on_stall(self, i2c, addr, now) -> None:
        """No epoch within _STALL_S after a confirmed exit: a bus fault.
        Send the exit again (a new hold, with its cap), turn GSV off, and
        ask for one bus reopen if the next epoch does not come within
        _STALL_REOPEN_S. Runs once per process, also after a disable."""
        self._guard_since = None
        self._stall_handled = True
        self._open_hold(now)
        self._attempt_exit(i2c, addr, now=now, force=True)
        self._reopen_due, self._reopen_epoch = now + self._STALL_REOPEN_S, self._epoch
        reason = (f"no new position epoch within {self._STALL_S:g} s after a GSV request; "
                  f"exit sent again, bus reopen in {self._STALL_REOPEN_S:g} s if the next "
                  "epoch does not come")
        if self._state != _DISABLED:
            self._disable(reason)
        else:
            with self._lock:
                self._last_error = reason
            logger.warning("RTK GPS GSV: %s (GSV already off)", reason)

    def _fail_counts(self, reason: str) -> None:
        with self._lock:
            self._failures += 1
            self._consecutive_failures += 1
            self._last_error = reason
            self._interval = min(self._interval * 2.0, self._MAX_INTERVAL_S)

    def _fail(self, reason: str, *, i2c, addr: int) -> None:
        """Count a failure and back off. ``i2c`` None means no I/O now (the
        exit, if owed, is retried from the next tick)."""
        if i2c is not None:
            self._attempt_exit(i2c, addr, force=True)
        self._fail_counts(reason)
        now = self._clock()
        self._reset_read()
        self._set_state(_IDLE)
        self._next_due = now + self._interval
        with self._lock:
            consecutive = self._consecutive_failures
            interval = self._interval
        if consecutive >= self._DISABLE_AFTER:
            self._disable(f"{consecutive} failed reads in a row, last: {reason}")
        else:
            logger.warning("RTK GPS GSV: read failed (%s), %d in a row; next try in %.0f s",
                           reason, consecutive, interval)

    def _disable(self, reason: str) -> None:
        """GSV off until restart. An owed exit keeps its retries, and an
        armed stall guard stays armed."""
        self._set_state(_DISABLED)
        with self._lock:
            self._last_error = reason
        logger.warning("RTK GPS GSV: reading disabled until the next service restart (%s)", reason)
