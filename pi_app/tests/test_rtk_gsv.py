"""Tests for per-satellite GSV logging from the RTK rover's full NMEA buffer
(pi_app/hardware/rtk_gsv.py, 2026-11-25): GSV/GSA parsing for every talker
with and without NMEA 4.10+ signal IDs, bad checksums and cut buffers, the
signal-ID band table, the register 89-92 read protocol, the rate limit
and backoff, the exit write and its retries, the position hold while a
request is open, the stall guard and its bus reopen, the check of
register 92 at open, and that a GSV failure never touches the position
reading or the bus-reopen counter.

No I2C hardware: a fake bus serves the position block (FakeI2C from
test_rtk_gps.py) plus the full-buffer registers, and a fake clock stands in
for time so bus time and the budget are deterministic.
"""
import json
import os
import sys
import time
import types
import unittest
from types import SimpleNamespace

from config import GpsConfig
from pi_app.app.log_gating import build_log_obj, cleanup_old_logs
from pi_app.hardware.rtk_gps import RtkGpsReader
from pi_app.hardware.rtk_gsv import (
    GsvBufferReader,
    band_for,
    format_journal_line,
    scan_nmea_buffer,
    summarize,
)
from pi_app.tests.test_rtk_gps import FakeI2C, make_block
from pi_app.tests.test_log_fields import _base_kwargs


def _nmea(body: str) -> str:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"${body}*{c:02X}\r\n"


# An LC29HDA-like epoch in NMEA 4.11: one GSV sequence per signal, with the
# signal ID as the last field; GSA with the system ID as the last field.
EPOCH_411 = "".join(_nmea(b) for b in [
    "GNGGA,153000.000,4807.0380,N,01131.0000,E,5,31,0.7,545.4,M,46.9,M,1.0,3335",
    "GNRMC,153000.000,A,4807.0380,N,01131.0000,E,0.01,,251126,,,F,V",
    "GNGSA,A,3,02,05,12,25,,,,,,,,,1.2,0.7,1.0,1",
    "GNGSA,A,3,65,66,,,,,,,,,,,1.2,0.7,1.0,2",
    "GNGSA,A,3,03,07,,,,,,,,,,,1.2,0.7,1.0,3",
    # GPS L1 C/A (1): 02 and 05 and 12 tracked, 15 in view but not tracked
    "GPGSV,1,1,04,02,45,123,38,05,30,210,41,12,67,045,45,15,12,300,,1",
    # GPS L5-Q (8)
    "GPGSV,1,1,02,05,30,210,33,25,20,100,30,8",
    # GLONASS L1 (1)
    "GLGSV,1,1,02,65,40,050,35,66,22,120,31,1",
    # Galileo E1 = L1-BC (7), E5a (1)
    "GAGSV,1,1,03,03,55,080,42,07,35,250,39,13,10,330,25,7",
    "GAGSV,1,1,02,03,55,080,40,07,35,250,36,1",
    # BeiDou B1I (1) and B2a (5)
    "GBGSV,1,1,02,19,60,140,37,20,25,200,34,1",
    "GBGSV,1,1,01,19,60,140,35,5",
    # QZSS L1 (1) and L5 (7)
    "GQGSV,1,1,01,193,62,150,40,1",
    "GQGSV,1,1,01,193,62,150,38,7",
    "GNVTG,,T,,M,0.01,N,0.02,K,F",
])

# The same receiver on NMEA 4.03: no signal ID field, BD talker for BeiDou.
EPOCH_403 = "".join(_nmea(b) for b in [
    "GNGGA,153000.000,4807.0380,N,01131.0000,E,5,20,0.7,545.4,M,46.9,M,1.0,3335",
    "GPGSV,1,1,04,02,45,123,38,05,30,210,41,12,67,045,45,15,12,300,",
    "BDGSV,1,1,02,19,60,140,37,20,25,200,34",
])

NO_GSV = "".join(_nmea(b) for b in [
    "GNGGA,153000.000,4807.0380,N,01131.0000,E,5,20,0.7,545.4,M,46.9,M,1.0,3335",
    "GNRMC,153000.000,A,4807.0380,N,01131.0000,E,0.01,,251126,,,F,V",
])


class FakeClock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt

    sleep = advance


class FakeRoverBus(FakeI2C):
    """FakeI2C (position block, registers 0-32 and 93) plus the full-buffer
    registers 89-92. Every full-buffer transaction advances the fake clock
    by ``txn_s`` (bus time). ``exit_fail_left`` exit writes (3 to 92) raise
    before one succeeds; after an accepted exit write register 92 reads
    ``after_exit_value`` (sticky: set it to 0x55 or 0xAA for a chip that
    stays in the mode). ``readback_fail_left`` reads of 92 outside a request
    raise. ``events`` records exit attempts for order checks."""

    def __init__(self, payload: str, *, clock=None, txn_s=0.0, ready_after=1,
                 ready_value=0x55, report_len=None, fail_regs=(), block=None,
                 exit_fail_left=0, all_mode=3, after_exit_value=3, readback_fail_left=0):
        super().__init__(block if block is not None else make_block())
        self.payload = payload.encode("latin-1")
        self.clock = clock
        self.txn_s = txn_s
        self.ready_after = ready_after
        self.ready_value = ready_value
        self.report_len = report_len
        self.fail_regs = set(fail_regs)
        self.exit_fail_left = exit_fail_left
        self.all_mode = all_mode
        self.after_exit_value = after_exit_value
        self.readback_fail_left = readback_fail_left
        self.requested = False
        self.ready_polls = 0
        self.all_offset = 0
        self.exits_ok = 0
        self.events: list[str] = []

    def _txn(self):
        if self.clock is not None:
            self.clock.advance(self.txn_s)

    def read_i2c_block_data(self, addr, reg, n):
        if reg in (89, 90, 91, 92):
            self.reads.append((reg, n))
            self._txn()
            if reg in self.fail_regs:
                raise OSError(121, "Remote I/O error")
            if reg == 92:
                if not self.requested:
                    if self.readback_fail_left > 0:
                        self.readback_fail_left -= 1
                        raise OSError(121, "Remote I/O error")
                    return [self.all_mode]
                self.ready_polls += 1
                return [self.ready_value] if self.ready_polls >= self.ready_after else [0x00]
            if reg == 89:
                length = len(self.payload) if self.report_len is None else self.report_len
                return [(length >> 8) & 0xFF, length & 0xFF][:n]
            if reg == 91:
                return list(self.payload[self.all_offset:self.all_offset + n])
        return super().read_i2c_block_data(addr, reg, n)

    def write_i2c_block_data(self, addr, reg, data):
        if reg in (89, 92):
            self.writes.append((reg, list(data)))
            self._txn()
            if reg == 92 and list(data) == [3]:
                self.events.append("exit_try")
                if self.exit_fail_left > 0 or reg in self.fail_regs:
                    self.exit_fail_left = max(0, self.exit_fail_left - 1)
                    raise OSError(121, "Remote I/O error")
                self.requested = False
                self.all_mode = self.after_exit_value
                self.exits_ok += 1
                self.on_exit()
                return
            if reg in self.fail_regs:
                raise OSError(121, "Remote I/O error")
            if reg == 92:
                if list(data) == [0xAA]:
                    self.requested, self.ready_polls = True, 0
                    self.on_request()
            else:
                self.all_offset = (data[0] << 8) | data[1]
            return
        super().write_i2c_block_data(addr, reg, data)

    def on_request(self):
        pass

    def on_exit(self):
        pass

    def gsv_reads(self):
        return [r for r in self.reads if r[0] in (89, 90, 91, 92)]

    def gsv_writes(self):
        return [w for w in self.writes if w[0] in (89, 90, 91, 92)]

    def exit_tries(self):
        return sum(1 for w in self.writes if w == (92, [3]))


def _gsv_reader(clock, *, every=10.0, budget=1.0, max_bytes=4096, log_dir=None) -> GsvBufferReader:
    cfg = GpsConfig(gsv_logging_enabled=True, gsv_read_every_s=every,
                    gsv_read_budget_s=budget, gsv_max_bytes=max_bytes)
    r = GsvBufferReader(cfg, log_dir=log_dir, clock=clock, sleep=clock.sleep,
                        wall_clock=lambda: 1_795_000_000.0)
    r._FIRST_READ_DELAY_S = 0.0
    return r


_READING = SimpleNamespace(fix_quality=5, satellites_used=31, hdop=0.7, diff_age_s=1.0,
                           station_id=3335, utc_iso="2026-11-25T15:30:00Z")


class Ticker:
    """Drives GsvBufferReader.step() like RtkGpsReader's 5 Hz loop: each
    tick is 0.2 s and the receiver has a new epoch every 5 ticks (1 Hz).
    Like RtkGpsReader, an epoch is published only while no request is open;
    a held epoch is published on the first tick after the exit."""

    def __init__(self, reader, bus, clock, *, epochs=True, tick_s=0.2):
        self.reader, self.bus, self.clock = reader, bus, clock
        self.epochs = epochs
        self.tick_s = tick_s
        self.rx_epoch = 1
        self.epoch = 1
        self.last_epoch_t = clock()
        self.k = 0
        self.spent: list[float] = []
        self.held_ticks = 0

    def tick(self, n=1):
        for _ in range(n):
            self.clock.advance(self.tick_s)
            self.k += 1
            if self.epochs and self.k % 5 == 0:
                self.rx_epoch += 1
            if self.reader.request_open():
                self.held_ticks += 1
            elif self.rx_epoch > self.epoch:
                self.epoch = self.rx_epoch
                self.last_epoch_t = self.clock()
            self.spent.append(self.reader.step(
                self.bus, 0x20, epoch_count=self.epoch,
                last_epoch_t=self.last_epoch_t, reading=_READING))

    def until(self, pred, max_ticks=500):
        for _ in range(max_ticks):
            if pred():
                return True
            self.tick()
        return pred()


# --- parsing ---------------------------------------------------------------


class TestBandTable(unittest.TestCase):
    def test_brief_mappings(self):
        self.assertEqual(band_for("GPS", 1), "L1")
        self.assertEqual(band_for("GPS", 7), "L5")
        self.assertEqual(band_for("GPS", 8), "L5")
        self.assertEqual(band_for("GAL", 1), "E5a")
        self.assertEqual(band_for("GAL", 7), "E1")
        self.assertEqual(band_for("BDS", 1), "B1I")
        self.assertEqual(band_for("BDS", 5), "B2a")
        self.assertEqual(band_for("QZSS", 1), "L1")
        self.assertEqual(band_for("QZSS", 7), "L5")
        self.assertEqual(band_for("GLO", 1), "L1")

    def test_beidou_b_is_b2i_per_nmea_411(self):
        self.assertEqual(band_for("BDS", 0xB), "B2I")

    def test_missing_zero_and_unmapped(self):
        self.assertEqual(band_for("GPS", None), "unknown")
        self.assertEqual(band_for("GPS", 0), "all")
        self.assertEqual(band_for("GPS", 0xD), "sigD")
        self.assertEqual(band_for("GNSS", 1), "unknown")


class TestScanBuffer(unittest.TestCase):
    def _bands(self, scan):
        return {(s.system, s.band, s.sv) for s in scan.satellites}

    def test_all_talkers_with_signal_ids(self):
        scan = scan_nmea_buffer(EPOCH_411)
        self.assertEqual(scan.gsv_count, 9)
        self.assertTrue(scan.has_signal_ids)
        self.assertEqual(scan.bad, 0)
        bands = self._bands(scan)
        for key in [("GPS", "L1", 2), ("GPS", "L1", 15), ("GPS", "L5", 25),
                    ("GLO", "L1", 65), ("GAL", "E1", 13), ("GAL", "E5a", 3),
                    ("BDS", "B1I", 20), ("BDS", "B2a", 19), ("QZSS", "L1", 193),
                    ("QZSS", "L5", 193)]:
            self.assertIn(key, bands)
        self.assertEqual(scan.sentence_counts["GSV"], 9)
        self.assertEqual(scan.sentence_counts["GGA"], 1)
        self.assertEqual(scan.sentence_counts["GSA"], 3)
        self.assertEqual(scan.used["GPS"], {2, 5, 12, 25})
        self.assertEqual(scan.used["GLO"], {65, 66})

    def test_without_signal_ids_band_unknown(self):
        scan = scan_nmea_buffer(EPOCH_403)
        self.assertEqual(scan.gsv_count, 2)
        self.assertFalse(scan.has_signal_ids)
        self.assertEqual({s.band for s in scan.satellites}, {"unknown"})
        self.assertIn(("BDS", "unknown", 19), self._bands(scan))
        self.assertIsNone(scan.used)  # no GSA in this buffer

    def test_missing_fields_are_none(self):
        scan = scan_nmea_buffer(_nmea("GPGSV,1,1,02,07,,,,09,10,,22,1"))
        by_sv = {s.sv: s for s in scan.satellites}
        self.assertIsNone(by_sv[7].elevation_deg)
        self.assertIsNone(by_sv[7].azimuth_deg)
        self.assertIsNone(by_sv[7].cn0_dbhz)
        self.assertEqual(by_sv[9].elevation_deg, 10)
        self.assertIsNone(by_sv[9].azimuth_deg)
        self.assertEqual(by_sv[9].cn0_dbhz, 22)

    def test_zero_satellite_gsv_with_and_without_signal(self):
        scan = scan_nmea_buffer(_nmea("GPGSV,1,1,00,1") + _nmea("GLGSV,1,1,00"))
        self.assertEqual(scan.gsv_count, 2)
        self.assertEqual(scan.satellites, [])

    def test_bad_checksum_dropped(self):
        good = _nmea("GPGSV,1,1,01,02,45,123,38,1")
        ok = _nmea("GAGSV,1,1,01,03,55,080,42,7")
        bad = ok[:-4] + ("11" if ok[-4:-2] != "11" else "22") + "\r\n"
        scan = scan_nmea_buffer(good + bad)
        self.assertEqual(scan.gsv_count, 1)
        self.assertEqual(scan.bad, 1)
        self.assertEqual({s.system for s in scan.satellites}, {"GPS"})

    def test_truncated_buffer_drops_the_cut_sentence(self):
        text = EPOCH_411
        cut = text[: text.index("$GBGSV") + 20]  # first BeiDou GSV cut mid-way
        scan = scan_nmea_buffer(cut)
        self.assertNotIn("BDS", {s.system for s in scan.satellites})
        self.assertIn("GAL", {s.system for s in scan.satellites})
        self.assertEqual(scan.bad, 1)

    def test_garbage_and_nul_bytes(self):
        text = "\x00\x00\xff" + _nmea("GPGSV,1,1,01,02,45,123,38,1") + "\x00$GP\xffGSV,1*55"
        scan = scan_nmea_buffer(text)
        self.assertEqual(scan.gsv_count, 1)
        self.assertGreaterEqual(scan.bad, 1)

    def test_malformed_group_dropped(self):
        scan = scan_nmea_buffer(_nmea("GPGSV,1,1,02,02,45,123,38,05,30"))
        self.assertEqual(scan.gsv_count, 0)
        self.assertEqual(scan.bad, 1)

    def test_duplicate_satellite_counted_once(self):
        s = _nmea("GPGSV,1,1,01,02,45,123,38,1")
        scan = scan_nmea_buffer(s + s)
        self.assertEqual(len(scan.satellites), 1)

    def test_quectel_pq_talker_and_proprietary_sentences(self):
        text = (_nmea("PQGSV,1,1,01,193,62,150,40,1")
                + _nmea("PQTMEPE,2,1.0,1.0,2.0,1.4,2.4"))
        scan = scan_nmea_buffer(text)
        self.assertEqual(scan.satellites[0].system, "QZSS")
        self.assertEqual(scan.sentence_counts.get("PQTMEPE"), 1)

    def test_gn_talker_is_mixed_unknown_band(self):
        scan = scan_nmea_buffer(_nmea("GNGSV,1,1,01,02,45,123,38,1"))
        self.assertEqual(scan.satellites[0].system, "GNSS")
        self.assertEqual(scan.satellites[0].band, "unknown")


class TestSummaryAndJournal(unittest.TestCase):
    def test_summary_shape(self):
        s = summarize(scan_nmea_buffer(EPOCH_411).satellites)
        self.assertEqual(set(s), {"in_view", "bands"})
        self.assertEqual(s["bands"]["GPS L1"], [3, 41.3, 45])  # 15 has no C/N0
        self.assertEqual(s["bands"]["GPS L5"], [2, 31.5, 33])
        self.assertEqual(s["bands"]["BDS B2a"], [1, 35.0, 35])
        self.assertEqual(list(s["bands"])[:2], ["GPS L1", "GPS L5"])
        # in view: unique (system, sv): GPS 02 05 12 15 25, GLO 65 66,
        # GAL 03 07 13, BDS 19 20, QZSS 193
        self.assertEqual(s["in_view"], 13)

    def test_zero_cn0_not_counted(self):
        s = summarize(scan_nmea_buffer(_nmea("GPGSV,1,1,01,02,45,123,00,1")).satellites)
        self.assertEqual(s["bands"], {})
        self.assertEqual(s["in_view"], 1)

    def test_journal_line_shows_missing_second_band(self):
        text = (_nmea("GPGSV,1,1,01,02,45,123,38,1")
                + _nmea("GBGSV,1,1,01,19,60,140,37,1"))
        line = format_journal_line(summarize(scan_nmea_buffer(text).satellites), _READING)
        self.assertIn("GPS L1 1 (38) L5 0", line)
        self.assertIn("BeiDou B1I 1 (37) B2a 0", line)
        self.assertIn("Galileo E1 0 E5a 0", line)
        self.assertTrue(line.endswith("fix 5, 31 used, diff 1.0 s"))

    def test_journal_line_full_epoch(self):
        line = format_journal_line(summarize(scan_nmea_buffer(EPOCH_411).satellites))
        self.assertTrue(line.startswith("GSV (sats with C/N0, mean dB-Hz): GPS L1 3 (41) L5 2 (32)"))
        self.assertIn("QZSS L1 1 (40) L5 1 (38)", line)


# --- the read protocol and its guards --------------------------------------


class TestReadProtocol(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

    def _run_one_read(self, bus, reader=None, **kw):
        reader = reader or _gsv_reader(self.clock, **kw)
        t = Ticker(reader, bus, self.clock)
        self.assertTrue(t.until(lambda: (reader.get_summary() is not None
                                         or reader.health()["gsv_failures"] > 0)
                                and not reader.request_open()))
        return reader, t

    def test_happy_path_writes_only_registers_92_and_89(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, txn_s=0.002)
        reader, _ = self._run_one_read(bus)
        n = len(EPOCH_411)
        self.assertEqual(reader.health()["gsv_reads"], 1)
        self.assertEqual({reg for reg, _ in bus.writes}, {89, 92})
        self.assertEqual(bus.writes[0], (92, [0xAA]))
        self.assertEqual(bus.writes[1], (92, [0xAA]))
        self.assertEqual(bus.writes[-1], (92, [3]))
        offsets = [(d[0] << 8) | d[1] for reg, d in bus.writes if reg == 89]
        self.assertEqual(offsets, list(range(0, n, 32)))
        sizes = [k for reg, k in bus.reads if reg == 91]
        self.assertEqual(sum(sizes), n)
        self.assertTrue(all(k == 32 for k in sizes[:-1]))
        self.assertIn((89, 2), bus.reads)  # length read
        self.assertEqual(bus.reads[-1], (92, 1))  # read-back after the exit
        s = reader.get_summary()
        self.assertEqual(s["bands"]["GAL E5a"], [2, 38.0, 40])
        self.assertIn("age_s", s)
        h = reader.health()
        self.assertEqual(h["gsv_last_bytes"], n)
        self.assertFalse(h["gsv_request_open"])

    def test_no_reads_from_position_registers(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        self._run_one_read(bus)
        self.assertEqual([r for r in bus.reads if r[0] not in (89, 90, 91, 92)], [])

    def test_request_is_short_and_starts_right_after_an_epoch(self):
        bus = FakeRoverBus(EPOCH_411 * 2, clock=self.clock, txn_s=0.002)
        start_lag = []
        bus.on_request = lambda: start_lag.append(self.clock() - t.last_epoch_t)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1 and not reader.request_open())
        self.assertLessEqual(start_lag[0], 0.31)
        # Request on one tick, ready and the whole 1.5 KB buffer on the
        # next: the hold covers one tick.
        self.assertEqual(t.held_ticks, 1)
        self.assertLess(max(t.spent), reader._budget_s + 0.15)

    def test_rate_limit(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader, t = self._run_one_read(bus)
        strobes = lambda: sum(1 for w in bus.writes if w == (92, [0xAA]))
        self.assertEqual(strobes(), 2)
        t.tick(45)  # 9 s
        self.assertEqual(strobes(), 2)
        t.tick(15)  # past 10 s, and at an epoch
        self.assertEqual(strobes(), 4)

    def test_no_start_while_position_not_flowing(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock, epochs=False)
        t.last_epoch_t = None  # no epoch yet
        t.tick(20)
        t.last_epoch_t = self.clock() - 1.0  # the last epoch is not fresh
        t.tick(20)
        self.assertEqual(bus.writes, [])
        self.assertEqual(bus.gsv_reads(), [])

    def test_implausible_length_skipped(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, report_len=5000)
        reader, _ = self._run_one_read(bus)
        h = reader.health()
        self.assertEqual(h["gsv_failures"], 1)
        self.assertIn("implausible", h["gsv_last_error"])
        self.assertEqual([r for r in bus.reads if r[0] == 91], [])
        self.assertEqual(bus.writes[-1], (92, [3]))
        self.assertEqual(h["gsv_interval_s"], 20.0)

    def test_zero_length_skipped(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, report_len=0)
        reader, _ = self._run_one_read(bus)
        self.assertEqual(reader.health()["gsv_failures"], 1)

    def test_no_data_ff(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, ready_value=0xFF)
        reader, _ = self._run_one_read(bus)
        self.assertIn("0xFF", reader.health()["gsv_last_error"])

    def test_not_ready_times_out(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, ready_after=10_000)
        reader, t = self._run_one_read(bus)
        self.assertIn("not ready", reader.health()["gsv_last_error"])
        polls = sum(1 for r in bus.reads if r == (92, 1))
        self.assertLessEqual(polls, 16)
        self.assertLessEqual(t.held_ticks, 14)  # about 2.6 s of hold at most

    def test_over_budget_aborts(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, txn_s=0.02)
        reader, t = self._run_one_read(bus, budget=0.3)
        h = reader.health()
        self.assertEqual(h["gsv_reads"], 0)
        self.assertIn("over budget", h["gsv_last_error"])
        chunk_reads = sum(1 for r in bus.reads if r[0] == 91)
        self.assertLess(chunk_reads * 32, len(EPOCH_411))
        self.assertFalse(reader.request_open())
        n_io = len(bus.reads) + len(bus.writes)
        t.tick(5)
        self.assertEqual(len(bus.reads) + len(bus.writes), n_io)  # backed off

    def test_buffer_without_gsv_is_a_failure(self):
        bus = FakeRoverBus(NO_GSV, clock=self.clock)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            reader, _ = self._run_one_read(bus)
        self.assertTrue(any("GSV no" in m for m in cm.output))
        self.assertEqual(reader.health()["gsv_failures"], 1)
        self.assertIsNone(reader.get_summary())

    def test_startup_line_and_journal_line(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            self._run_one_read(bus)
        text = "\n".join(cm.output)
        self.assertIn("GSV yes (talkers GA 2, GB 2, GL 1, GP 2, GQ 2), with signal IDs", text)
        self.assertIn("register 92 read 0x03 before the first request", text)
        self.assertIn("exit confirmed (3 written to register 92); register 92 now reads 0x03", text)
        self.assertIn("GSV (sats with C/N0, mean dB-Hz): GPS L1 3 (41)", text)

    def test_startup_line_without_signal_ids(self):
        bus = FakeRoverBus(EPOCH_403, clock=self.clock)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            self._run_one_read(bus)
        self.assertTrue(any("without signal IDs" in m for m in cm.output))
        self.assertTrue(any("talkers BD 1, GP 1" in m for m in cm.output))

    def test_journal_line_every_5_minutes_only(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader, t = self._run_one_read(bus)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="DEBUG") as cm:
            t.tick(60)  # a second read lands, under 5 min after the first
        self.assertEqual(reader.health()["gsv_reads"], 2)
        self.assertFalse(any("GSV (sats" in m for m in cm.output))
        self.assertFalse(any("exit confirmed (3" in m and "WARNING" in m for m in cm.output))
        reader._last_journal_t -= 300.0
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.tick(60)
        self.assertTrue(any("GSV (sats" in m for m in cm.output))

    def test_jsonl_line(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            bus = FakeRoverBus(EPOCH_411, clock=self.clock)
            reader = _gsv_reader(self.clock, log_dir=d)
            self._run_one_read(bus, reader=reader)
            files = os.listdir(d)
            self.assertEqual(len(files), 1)
            self.assertRegex(files[0], r"^gsv_\d{8}\.jsonl$")
            with open(os.path.join(d, files[0])) as fh:
                lines = fh.read().splitlines()
        self.assertEqual(len(lines), 1)
        rec = json.loads(lines[0])
        for key in ("ts", "ts_iso", "utc", "fix", "sats_used", "diff_age_s", "bytes",
                    "read_ms", "sentences", "bad", "sig_ids", "gsv_talkers", "sats"):
            self.assertIn(key, rec)
        self.assertEqual(rec["fix"], 5)
        self.assertEqual(rec["sats_used"], 31)
        self.assertTrue(rec["sig_ids"])
        self.assertEqual(rec["gsv_talkers"]["GP"], 2)
        rows = {(r[0], r[1], r[5]): r for r in rec["sats"]}
        self.assertEqual(rows[("GPS", 2, "L1")], ["GPS", 2, 45, 123, 38, "L1", 1])
        self.assertEqual(rows[("GPS", 15, "L1")], ["GPS", 15, 12, 300, None, "L1", 0])
        self.assertEqual(rows[("BDS", 19, "B2a")][6], None)  # no BeiDou GSA


class TestExitWrite(unittest.TestCase):
    """The exit write (3 to register 92) closes a request only when it
    succeeds (Grok review of 7488e96, must-fix)."""

    def setUp(self):
        self.clock = FakeClock()

    def test_exit_fails_once_then_is_retried(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, exit_fail_left=1)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.until(lambda: reader.health()["gsv_reads"] == 1)
            self.assertTrue(reader.request_open())  # the first exit failed
            self.assertEqual(reader.health()["gsv_exit_failures"], 1)
            t.tick(4)  # 0.8 s: inside the 1 s retry limit
            self.assertEqual(bus.exit_tries(), 1)
            self.assertTrue(reader.request_open())
            t.tick(2)
        self.assertEqual(bus.exit_tries(), 2)
        self.assertFalse(reader.request_open())
        self.assertEqual(reader.health()["gsv_exit_failures"], 0)
        text = "\n".join(cm.output)
        self.assertIn("exit not confirmed (write failed: [Errno 121] Remote I/O error), "
                      "1 in a row; positions held", text)
        self.assertIn("exit confirmed (3 written to register 92, after 1 unconfirmed "
                      "attempts); register 92 now reads 0x03", text)

    def test_failed_exit_never_clears_the_request_and_the_hold_is_capped(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, fail_regs={91})
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_failures"] == 1)
        bus.exit_fail_left = 10_000
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.tick(40)  # 8 s
        self.assertTrue(reader.request_open())
        tries = bus.exit_tries()
        self.assertGreaterEqual(tries, 7)
        self.assertLessEqual(tries, 9)  # about one per second
        self.assertEqual(sum("exit not confirmed" in m for m in cm.output), 1)
        self.assertEqual(sum(1 for w in bus.writes if w == (92, [0xAA])), 2)  # no new request
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.tick(15)  # past the 10 s cap
        self.assertFalse(reader.request_open())  # positions published again
        self.assertTrue(reader.exit_owed())
        h = reader.health()
        self.assertEqual(h["gsv_state"], "disabled")
        self.assertTrue(h["gsv_hold_released"])
        self.assertTrue(any(m.startswith("ERROR") and "not confirmed out of full-buffer mode"
                            in m for m in cm.output))
        before = bus.exit_tries()
        t.tick(25)  # 5 s
        self.assertGreaterEqual(bus.exit_tries() - before, 4)  # still retried

    def test_sticky_55_readback_holds_then_caps_then_confirms(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, after_exit_value=0x55)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1)
        self.assertTrue(reader.request_open())  # write ACKed, read-back 0x55
        self.assertEqual(reader.health()["gsv_last_exit_readback"], 0x55)
        t.until(lambda: not reader.request_open(), max_ticks=60)
        self.assertLess(t.held_ticks, 56)  # released by the 10 s cap
        self.assertTrue(reader.exit_owed())
        self.assertEqual(reader.health()["gsv_state"], "disabled")
        bus.after_exit_value = 0x00  # the chip leaves the mode (any value but 0x55/0xAA)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.tick(6)
        self.assertFalse(reader.exit_owed())
        self.assertTrue(any("exit confirmed" in m and "register 92 now reads 0x00" in m
                            for m in cm.output))

    def test_sticky_aa_readback_is_not_confirmed(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, after_exit_value=0xAA)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1)
        self.assertTrue(reader.exit_owed())
        self.assertTrue(reader.request_open())
        self.assertEqual(reader.health()["gsv_last_exit_readback"], 0xAA)

    def test_readback_throws_keeps_exit_owed(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_state"] == "waiting")
        bus.readback_fail_left = 2
        t.tick()  # ready, read, exit write ACKed, read-back raises
        self.assertTrue(reader.request_open())
        self.assertEqual(reader.health()["gsv_exit_failures"], 1)
        t.tick(5)  # one retry, read-back raises again
        self.assertTrue(reader.request_open())
        self.assertEqual(reader.health()["gsv_exit_failures"], 2)
        t.tick(5)
        self.assertFalse(reader.request_open())
        self.assertEqual(bus.exit_tries(), 3)

    def test_retries_continue_after_disable(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, fail_regs={91}, exit_fail_left=10_000)
        reader = _gsv_reader(self.clock)
        reader._POSITION_ERRORS_DISABLE = 1
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_failures"] == 1)
        reader.on_position_error(t.epoch)  # just after a request: counts, disables
        self.assertEqual(reader.health()["gsv_state"], "disabled")
        self.assertTrue(reader.request_open())
        before = bus.exit_tries()
        t.tick(15)  # 3 s
        self.assertGreaterEqual(bus.exit_tries() - before, 2)
        bus.exit_fail_left = 0
        t.tick(6)
        self.assertFalse(reader.request_open())
        n_io = len(bus.reads) + len(bus.writes)
        t.tick(50)
        self.assertEqual(len(bus.reads) + len(bus.writes), n_io)  # disabled and closed: silent

    def test_service_exit_is_rate_limited_and_exit_now_is_not(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, exit_fail_left=10_000)
        reader = _gsv_reader(self.clock)
        reader._open_hold(self.clock())
        reader.service_exit(bus, 0x20)
        reader.service_exit(bus, 0x20)
        self.assertEqual(bus.exit_tries(), 1)
        reader.exit_now(bus, 0x20)
        reader.close(bus, 0x20)
        self.assertEqual(bus.exit_tries(), 3)
        self.assertTrue(reader.request_open())
        self.clock.advance(1.0)
        reader.service_exit(bus, 0x20)
        self.assertEqual(bus.exit_tries(), 4)

    def test_i2c_error_no_more_io_that_tick_exit_next_tick(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, fail_regs={91})
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_failures"] == 1)
        self.assertIn("I2C error", reader.health()["gsv_last_error"])
        self.assertEqual(bus.reads[-1][0], 91)  # the failing chunk read was the last I/O
        self.assertTrue(reader.request_open())
        t.tick()
        self.assertEqual(bus.writes[-1], (92, [3]))
        self.assertFalse(reader.request_open())

    def test_position_error_aborts_without_io(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, ready_after=3)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_state"] == "waiting")
        n_io = len(bus.reads) + len(bus.writes)
        reader.on_position_error(t.epoch)
        self.assertEqual(len(bus.reads) + len(bus.writes), n_io)
        self.assertEqual(reader.health()["gsv_failures"], 1)
        self.assertTrue(reader.request_open())
        reader.service_exit(bus, 0x20)  # what RtkGpsReader does on that tick
        self.assertEqual(bus.writes[-1], (92, [3]))
        self.assertFalse(reader.request_open())


class TestBackoffAndDisable(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

    def test_interval_doubles_to_cap(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, report_len=9999)
        reader = _gsv_reader(self.clock)
        reader._DISABLE_AFTER = 100
        t = Ticker(reader, bus, self.clock)
        seen = []
        for _ in range(7):
            n = reader.health()["gsv_failures"]
            t.until(lambda: reader.health()["gsv_failures"] > n, max_ticks=2000)
            seen.append(reader.health()["gsv_interval_s"])
        self.assertEqual(seen, [20.0, 40.0, 80.0, 160.0, 300.0, 300.0, 300.0])

    def test_success_resets_interval(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, report_len=9999)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_failures"] == 1)
        bus.report_len = None
        t.until(lambda: reader.health()["gsv_reads"] == 1, max_ticks=2000)
        self.assertEqual(reader.health()["gsv_interval_s"], 10.0)

    def test_disabled_after_six_failures_then_silent(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, report_len=9999)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.until(lambda: reader.health()["gsv_state"] == "disabled", max_ticks=10_000)
        self.assertEqual(reader.health()["gsv_failures"], 6)
        self.assertEqual(sum("disabled until the next service restart" in m for m in cm.output), 1)
        self.assertFalse(reader.request_open())
        n_io = len(bus.reads) + len(bus.writes)
        t.tick(3000)  # 10 min
        self.assertEqual(len(bus.reads) + len(bus.writes), n_io)
        self.assertEqual(t.spent[-1], 0.0)

    def test_two_position_errors_in_one_window_disable(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, ready_after=3)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        reader.on_position_error(t.epoch)  # idle, no request around it: not counted
        self.assertEqual(reader.health()["gsv_position_errors"], 0)
        t.until(lambda: reader.health()["gsv_state"] == "waiting")
        reader.on_position_error(t.epoch)  # aborts the request; exit owed
        self.assertNotEqual(reader.health()["gsv_state"], "disabled")
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            reader.on_position_error(t.epoch)  # same window
        self.assertEqual(reader.health()["gsv_state"], "disabled")
        self.assertTrue(any("2 position poll errors in one GSV request window" in m
                            for m in cm.output))
        self.assertTrue(reader.request_open())
        t.tick()
        self.assertEqual(bus.writes[-1], (92, [3]))  # the owed exit still goes out
        self.assertFalse(reader.request_open())

    def test_position_errors_in_separate_windows_do_not_disable(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock, ready_after=3)
        reader = _gsv_reader(self.clock, every=1.0)
        t = Ticker(reader, bus, self.clock)
        for _ in range(4):
            t.until(lambda: reader.health()["gsv_state"] == "waiting", max_ticks=2000)
            reader.on_position_error(t.epoch)
            reader.service_exit(bus, 0x20)  # exit confirmed, guard armed
            t.until(lambda: reader._guard_since is None, max_ticks=20)  # clean: epoch came
        h = reader.health()
        self.assertEqual(h["gsv_position_errors"], 4)
        self.assertNotEqual(h["gsv_state"], "disabled")

    def test_disable_keeps_an_armed_stall(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1 and not reader.request_open())
        reader._disable("test")
        t.epochs = False
        exits = bus.exit_tries()
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.tick(20)  # 4 s
        self.assertTrue(any("no new position epoch" in m and "GSV already off" in m
                            for m in cm.output))
        self.assertEqual(bus.exit_tries(), exits + 1)
        self.clock.advance(2.1)
        self.assertTrue(reader.take_reopen_request(t.epoch))
        t.tick(30)
        self.assertEqual(bus.exit_tries(), exits + 1)  # the stall path ran once

    def test_budget_counts_the_vendor_pause(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)  # no bus time: sleeps only
        reader = _gsv_reader(self.clock, budget=0.12)  # 0.1 s pause + 46 ms of sleeps
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_failures"] == 1)
        self.assertIn("over budget", reader.health()["gsv_last_error"])
        clock2 = FakeClock()
        bus2 = FakeRoverBus(EPOCH_411, clock=clock2)
        reader2 = _gsv_reader(clock2, budget=0.2)
        t2 = Ticker(reader2, bus2, clock2)
        t2.until(lambda: reader2.health()["gsv_reads"] == 1)
        self.assertGreater(reader2.health()["gsv_last_read_ms"], 100.0)

    def test_stall_after_request_resends_exit_and_asks_one_reopen(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1 and not reader.request_open())
        t.epochs = False  # position freezes after the exit
        exits = bus.exit_tries()
        with self.assertLogs("pi_app.hardware.rtk_gsv", level="WARNING") as cm:
            t.until(lambda: reader.health()["gsv_state"] == "disabled", max_ticks=40)
        self.assertTrue(any("no new position epoch" in m for m in cm.output))
        self.assertEqual(bus.exit_tries(), exits + 1)  # exit sent again
        self.assertFalse(reader.request_open())
        self.assertFalse(reader.take_reopen_request(t.epoch))
        self.clock.advance(2.1)
        self.assertTrue(reader.take_reopen_request(t.epoch))
        self.assertFalse(reader.take_reopen_request(t.epoch))  # once

    def test_stall_reopen_cancelled_by_an_epoch(self):
        bus = FakeRoverBus(EPOCH_411, clock=self.clock)
        reader = _gsv_reader(self.clock)
        t = Ticker(reader, bus, self.clock)
        t.until(lambda: reader.health()["gsv_reads"] == 1 and not reader.request_open())
        t.epochs = False
        t.until(lambda: reader.health()["gsv_state"] == "disabled", max_ticks=40)
        self.clock.advance(2.1)
        self.assertFalse(reader.take_reopen_request(t.epoch + 1))


# --- integration with RtkGpsReader -----------------------------------------


class _EpochBus(FakeRoverBus):
    """Each block read of registers 0-31 is a new UTC second (a new epoch),
    unless ``frozen``."""

    frozen = False

    def read_i2c_block_data(self, addr, reg, n):
        if reg == 0 and n == 32 and not self.frozen:
            self.block[6] = (self.block[6] + 1) % 60
            if self.block[6] == 0:
                self.block[5] = (self.block[5] + 1) % 60
        return super().read_i2c_block_data(addr, reg, n)


def _gps_reader(**kw) -> RtkGpsReader:
    kw.setdefault("read_nmea_sentences", False)
    return RtkGpsReader(GpsConfig(gsv_logging_enabled=True, **kw))


class TestRtkGpsReaderIntegration(unittest.TestCase):
    def test_default_config_gsv_on_and_off_switch(self):
        # On by default since 2026-12-11 (Kevin); False still turns it fully off.
        self.assertTrue(GpsConfig().gsv_logging_enabled)
        self.assertEqual(GpsConfig().gsv_read_every_s, 10.0)
        reader = RtkGpsReader(GpsConfig(gsv_logging_enabled=False, read_nmea_sentences=False))
        self.assertIsNone(reader._gsv)
        self.assertEqual(reader.get_health()["gsv_state"], "off")
        self.assertIsNone(reader.get_gsv_summary())
        self.assertEqual(reader._gsv_tick(object(), 0x20, True), 0.0)

    def test_gsv_failure_never_touches_position(self):
        bus = _EpochBus(EPOCH_411, fail_regs={89, 90, 91, 92})
        reader = _gps_reader()
        reader._gsv._FIRST_READ_DELAY_S = 0.0
        published = []
        for _ in range(12):
            reader._poll(bus, 0x20)
            published.append(reader.get_reading().utc_iso)
            reader._gsv._next_due = 0.0  # retry every tick
            spent = reader._gsv_tick(bus, 0x20, True)
            self.assertGreaterEqual(spent, 0.0)
        self.assertEqual(len(set(published)), 12)  # every epoch published
        h = reader.get_health()
        self.assertEqual(h["gsv_state"], "disabled")
        self.assertEqual(h["gsv_failures"], 6)
        self.assertEqual(h["poll_error_count"], 0)
        self.assertEqual(h["consecutive_i2c_errors"], 0)
        self.assertEqual(h["reconnect_count"], 0)
        self.assertEqual(h["gsv_held_polls"], 0)  # the request never opened

    def test_hold_while_request_open_no_publish_no_rmc_vtg(self):
        bus = _EpochBus(EPOCH_411)
        bus.sentences = {83: "x" * 40, 87: "y" * 30}
        reader = _gps_reader(read_nmea_sentences=True)
        reader._gsv._open_hold(time.monotonic())  # a request is open
        reader._poll(bus, 0x20)
        reader._poll(bus, 0x20)
        self.assertIsNone(reader.get_reading())
        self.assertEqual([r for r in bus.reads if r[0] in (83, 84, 87, 88)], [])
        self.assertEqual({r[0] for r in bus.reads}, {0, 32})  # position block still read
        self.assertEqual(reader.get_health()["gsv_held_polls"], 2)
        reader._gsv.exit_now(bus, 0x20)  # the exit succeeds
        self.assertFalse(reader._gsv.request_open())
        reader._poll(bus, 0x20)
        reading = reader.get_reading()
        self.assertIsNotNone(reading)
        self.assertEqual(reading.utc_iso, "2026-09-19T12:00:03Z")  # the current epoch

    def test_frozen_utc_reading_goes_stale_through_its_timestamp(self):
        from unittest import mock
        bus = FakeRoverBus(EPOCH_411)  # UTC never changes
        reader = _gps_reader()
        now = [500.0]
        fake_time = SimpleNamespace(monotonic=lambda: now[0], sleep=time.sleep)
        with mock.patch("pi_app.hardware.rtk_gps.time", fake_time):
            reader._poll(bus, 0x20)
            first = reader.get_reading()
            for _ in range(20):
                now[0] += 0.2
                reader._poll(bus, 0x20)
        self.assertIs(reader.get_reading(), first)
        self.assertEqual(first.timestamp, 500.0)
        self.assertGreater(now[0] - reader.get_reading().timestamp, 3.0)

    def test_open_check_normal_value_reads_once_logs_writes_nothing(self):
        for flag in (False, True):
            bus = FakeRoverBus(EPOCH_411, all_mode=3)
            reader = RtkGpsReader(GpsConfig(gsv_logging_enabled=flag, read_nmea_sentences=False))
            with self.assertLogs("pi_app.hardware.rtk_gps", level="WARNING") as cm:
                reader._check_all_data_mode(bus, 0x20)
            self.assertEqual(bus.gsv_reads(), [(92, 1)])
            self.assertEqual(bus.gsv_writes(), [])
            self.assertTrue(any("reads 0x03 at open" in m for m in cm.output))
            self.assertEqual(reader.get_health()["all_mode_register_at_open"], 3)

    def test_open_check_55_writes_nothing(self):
        for flag in (False, True):
            bus = FakeRoverBus(EPOCH_411, all_mode=0x55)
            reader = RtkGpsReader(GpsConfig(gsv_logging_enabled=flag, read_nmea_sentences=False))
            reader._check_all_data_mode(bus, 0x20)
            self.assertEqual(bus.gsv_writes(), [])
            self.assertFalse(reader.get_health()["open_exit_owed"])

    def test_open_check_aa_writes_and_confirms(self):
        for flag in (False, True):
            bus = FakeRoverBus(EPOCH_411, all_mode=0xAA)
            reader = RtkGpsReader(GpsConfig(gsv_logging_enabled=flag, read_nmea_sentences=False))
            with self.assertLogs("pi_app.hardware.rtk_gps", level="WARNING") as cm:
                reader._check_all_data_mode(bus, 0x20)
            self.assertEqual(bus.gsv_writes(), [(92, [3])])
            self.assertEqual(bus.gsv_reads(), [(92, 1), (92, 1)])  # check, read-back
            self.assertFalse(reader.get_health()["open_exit_owed"])
            self.assertTrue(any("exit at open confirmed after 1 attempt(s); register 92 now "
                                "reads 0x03" in m for m in cm.output))

    def test_open_check_aa_sticky_retries_each_second_then_gives_up(self):
        from unittest import mock
        bus = FakeRoverBus(EPOCH_411, all_mode=0xAA, after_exit_value=0x55)
        reader = RtkGpsReader(GpsConfig(read_nmea_sentences=False))  # flag off
        now = [100.0]
        fake_time = SimpleNamespace(monotonic=lambda: now[0], sleep=time.sleep)
        with mock.patch("pi_app.hardware.rtk_gps.time", fake_time):
            reader._check_all_data_mode(bus, 0x20)
            self.assertTrue(reader.get_health()["open_exit_owed"])
            reader._try_open_exit(bus, 0x20)  # same second: rate-limited
            self.assertEqual(bus.exit_tries(), 1)
            with self.assertLogs("pi_app.hardware.rtk_gps", level="WARNING") as cm:
                for _ in range(140):  # 70 s in 0.5 s steps
                    now[0] += 0.5
                    reader._try_open_exit(bus, 0x20)
        tries = bus.exit_tries()
        self.assertGreaterEqual(tries, 59)
        self.assertLessEqual(tries, 62)
        self.assertFalse(reader.get_health()["open_exit_owed"])
        self.assertTrue(any(m.startswith("ERROR") and "not confirmed after 60 s" in m
                            for m in cm.output))
        reader._try_open_exit(bus, 0x20)
        self.assertEqual(bus.exit_tries(), tries)  # no further writes

    def test_open_check_aa_failed_write_retried_then_confirmed(self):
        from unittest import mock
        bus = FakeRoverBus(EPOCH_411, all_mode=0xAA, exit_fail_left=2)
        reader = RtkGpsReader(GpsConfig(read_nmea_sentences=False))
        now = [100.0]
        fake_time = SimpleNamespace(monotonic=lambda: now[0], sleep=time.sleep)
        with mock.patch("pi_app.hardware.rtk_gps.time", fake_time):
            reader._check_all_data_mode(bus, 0x20)
            for _ in range(3):
                now[0] += 1.0
                reader._try_open_exit(bus, 0x20)
        self.assertEqual(bus.exit_tries(), 3)
        self.assertFalse(reader.get_health()["open_exit_owed"])

    def test_open_check_aa_while_gsv_request_open_leaves_it_to_gsv(self):
        bus = FakeRoverBus(EPOCH_411, all_mode=0xAA)
        reader = _gps_reader()
        reader._gsv._open_hold(time.monotonic())
        reader._check_all_data_mode(bus, 0x20)
        self.assertEqual(bus.gsv_writes(), [])
        self.assertFalse(reader.get_health()["open_exit_owed"])

    def test_open_check_ff_and_read_error_write_nothing(self):
        bus = FakeRoverBus(EPOCH_411, all_mode=0xFF)
        reader = RtkGpsReader(GpsConfig(read_nmea_sentences=False))
        reader._check_all_data_mode(bus, 0x20)
        self.assertEqual(bus.gsv_writes(), [])
        bus = FakeRoverBus(EPOCH_411, fail_regs={92})
        reader._check_all_data_mode(bus, 0x20)  # must not raise
        self.assertEqual(bus.gsv_writes(), [])

    def test_owed_open_exit_blocks_a_new_gsv_request(self):
        bus = _EpochBus(EPOCH_411)
        reader = _gps_reader()
        reader._gsv._FIRST_READ_DELAY_S = 0.0
        reader._open_exit_since = time.monotonic()
        for _ in range(5):
            reader._poll(bus, 0x20)
            reader._gsv_tick(bus, 0x20, True)
        self.assertEqual(bus.gsv_writes(), [])
        reader._open_exit_since = None
        for _ in range(3):
            reader._poll(bus, 0x20)
            reader._gsv_tick(bus, 0x20, True)
        self.assertIn((92, [0xAA]), bus.gsv_writes())

    def test_position_error_tick_tries_the_owed_exit(self):
        bus = _EpochBus(EPOCH_411)
        reader = _gps_reader()
        self.assertEqual(reader._gsv_tick(bus, 0x20, False), 0.0)
        self.assertEqual(bus.gsv_reads() + bus.gsv_writes(), [])  # nothing owed: no I/O
        reader._gsv._open_hold(time.monotonic())
        reader._gsv_tick(bus, 0x20, False)
        self.assertEqual(bus.exit_tries(), 1)
        self.assertFalse(reader._gsv.request_open())


class TestReadLoop(unittest.TestCase):
    """The real thread with a fake smbus2."""

    def setUp(self):
        self._had = "smbus2" in sys.modules
        self._orig = sys.modules.get("smbus2")

    def tearDown(self):
        if self._had:
            sys.modules["smbus2"] = self._orig
        else:
            sys.modules.pop("smbus2", None)

    def _install(self, bus):
        class _Bus:
            def __init__(self, n):
                pass

            def read_i2c_block_data(self, addr, reg, n):
                if reg == 50:
                    return [addr]
                return bus.read_i2c_block_data(addr, reg, n)

            def write_i2c_block_data(self, addr, reg, data):
                bus.write_i2c_block_data(addr, reg, data)

            def close(self):
                bus.events.append("close")

        mod = types.ModuleType("smbus2")
        mod.SMBus = _Bus
        sys.modules["smbus2"] = mod

    def _run(self, bus, pred, *, timeout=5.0, setup=None, linger=0.0, **cfg):
        self._install(bus)
        cfg.setdefault("gsv_logging_enabled", True)
        cfg.setdefault("read_nmea_sentences", False)
        reader = RtkGpsReader(GpsConfig(poll_hz=50.0, gsv_read_every_s=1.0, **cfg))
        if reader._gsv is not None:
            reader._gsv._FIRST_READ_DELAY_S = 0.0
        if setup is not None:
            setup(reader)
        reader.start()
        try:
            deadline = time.monotonic() + timeout
            while not pred(reader) and time.monotonic() < deadline:
                time.sleep(0.02)
            ok = pred(reader)
            if ok and linger:
                time.sleep(linger)
            return reader, ok
        finally:
            reader.stop()

    def test_reads_land_in_the_loop(self):
        reader, ok = self._run(_EpochBus(EPOCH_411),
                               lambda r: r.get_gsv_summary() is not None)
        self.assertTrue(ok)
        h = reader.get_health()
        self.assertEqual(h["poll_error_count"], 0)
        self.assertEqual(h["reconnect_count"], 0)
        self.assertIn("GPS L1", reader.get_gsv_summary()["bands"])
        self.assertGreater(h["gsv_held_polls"], 0)

    def test_failing_gsv_leaves_position_counters_alone(self):
        bus = _EpochBus(EPOCH_411, fail_regs={89, 90, 91, 92})
        reader, ok = self._run(bus, lambda r: r.get_health()["gsv_failures"] >= 1)
        self.assertTrue(ok)
        h = reader.get_health()
        self.assertEqual(h["poll_error_count"], 0)
        self.assertEqual(h["consecutive_i2c_errors"], 0)
        self.assertEqual(h["reconnect_count"], 0)
        self.assertIsNotNone(reader.get_reading())

    def test_flag_off_touches_92_once_and_nothing_else(self):
        bus = _EpochBus(EPOCH_411)
        reader, _ = self._run(bus, lambda r: False, timeout=0.4, gsv_logging_enabled=False)
        self.assertIsNotNone(reader.get_reading())
        self.assertEqual(bus.gsv_reads(), [(92, 1)])  # the open check
        self.assertEqual(bus.gsv_writes(), [])

    def test_flag_off_55_at_open_writes_nothing(self):
        bus = _EpochBus(EPOCH_411, all_mode=0x55)
        reader, _ = self._run(bus, lambda r: False, timeout=0.4, gsv_logging_enabled=False)
        self.assertEqual(bus.gsv_writes(), [])
        self.assertEqual(bus.gsv_reads(), [(92, 1)])

    def test_flag_off_aa_at_open_writes_once_and_confirms(self):
        bus = _EpochBus(EPOCH_411, all_mode=0xAA)
        reader, _ = self._run(bus, lambda r: False, timeout=0.4, gsv_logging_enabled=False)
        self.assertEqual(bus.gsv_writes(), [(92, [3])])
        self.assertEqual(bus.gsv_reads(), [(92, 1), (92, 1)])
        self.assertFalse(reader.get_health()["open_exit_owed"])
        self.assertIsNotNone(reader.get_reading())  # flag off: no hold

    def test_flag_off_read_failure_at_open_rechecked_after_a_reopen(self):
        class _FlakyBus(_EpochBus):
            pos_fail_left = 10

            def read_i2c_block_data(self, addr, reg, n):
                if reg == 32 and self.pos_fail_left > 0:
                    self.pos_fail_left -= 1
                    raise OSError(121, "Remote I/O error")
                return super().read_i2c_block_data(addr, reg, n)

        bus = _FlakyBus(EPOCH_411, readback_fail_left=1)  # the read at open fails
        reader, ok = self._run(
            bus, lambda r: r.get_health()["reconnect_count"] >= 1
            and r.get_health()["all_mode_register_at_open"] is not None,
            timeout=4.0, gsv_logging_enabled=False,
            setup=lambda r: setattr(r, "_REOPEN_BACKOFF_S", 0.05))
        self.assertTrue(ok)
        self.assertEqual(bus.gsv_reads(), [(92, 1), (92, 1)])  # failed, then re-checked
        self.assertEqual(bus.gsv_writes(), [])
        self.assertEqual(reader.get_health()["all_mode_register_at_open"], 3)

    def test_stuck_chip_exit_retried_through_disable_and_reopen(self):
        """After 0xAA the position polls raise until an exit write succeeds,
        and the first five exit writes fail. The exit keeps being retried
        (on failed ticks, before each close, after each reopen) while GSV
        is disabled; once it lands, positions come back."""

        class _StuckBus(_EpochBus):
            stuck = False

            def on_request(self):
                self.stuck = True

            def on_exit(self):
                self.stuck = False

            def read_i2c_block_data(self, addr, reg, n):
                if self.stuck and reg in (0, 32):
                    raise OSError(121, "Remote I/O error")
                return super().read_i2c_block_data(addr, reg, n)

        bus = _StuckBus(EPOCH_411, ready_after=10_000, exit_fail_left=5)

        def setup(reader):
            reader._REOPEN_BACKOFF_S = 0.05
            reader._gsv._EXIT_RETRY_S = 0.5
            reader._gsv._POSITION_ERRORS_DISABLE = 1

        reader, ok = self._run(
            bus, lambda r: bus.exits_ok >= 1 and r.get_reading() is not None
            and not r._gsv.request_open() and r.get_health()["last_poll_age_s"] is not None
            and r.get_health()["last_poll_age_s"] < 0.2,
            timeout=8.0, setup=setup)
        self.assertTrue(ok)
        h = reader.get_health()
        self.assertEqual(h["gsv_state"], "disabled")
        self.assertGreaterEqual(h["reconnect_count"], 1)
        self.assertFalse(h["gsv_request_open"])
        # Every close while the request was open came right after an exit try.
        tries = [i for i, ev in enumerate(bus.events) if ev == "exit_try"]
        first_ok = tries[5]  # five failed, the sixth succeeded
        for i, ev in enumerate(bus.events[:first_ok]):
            if ev == "close":
                self.assertEqual(bus.events[i - 1], "exit_try")
        self.assertIn("close", bus.events[:first_ok])

    def test_stall_after_request_reopens_the_bus_once(self):
        class _FreezeBus(_EpochBus):
            def on_request(self):
                self.frozen = True  # UTC stops at the first request

        bus = _FreezeBus(EPOCH_411)

        def setup(reader):
            reader._REOPEN_BACKOFF_S = 0.05
            reader._gsv._STALL_S = 0.2
            reader._gsv._STALL_REOPEN_S = 0.2

        reader, ok = self._run(bus, lambda r: r.get_health()["reconnect_count"] >= 1,
                               timeout=5.0, setup=setup, linger=0.8)
        self.assertTrue(ok)
        h = reader.get_health()
        self.assertEqual(h["reconnect_count"], 1)
        self.assertEqual(h["gsv_state"], "disabled")
        self.assertGreaterEqual(bus.exit_tries(), 2)  # the exit was sent again
        self.assertEqual(h["poll_error_count"], 0)


# --- run log and pruning ----------------------------------------------------


class TestRunLog(unittest.TestCase):
    def test_gps_block_gsv_default_none(self):
        obj = build_log_obj(**_base_kwargs())
        self.assertIn("gsv", obj["gps"])
        self.assertIsNone(obj["gps"]["gsv"])

    def test_gps_block_carries_summary(self):
        summary = {"age_s": 3.2, **summarize(scan_nmea_buffer(EPOCH_411).satellites)}
        obj = build_log_obj(**_base_kwargs(gps_gsv=summary))
        self.assertEqual(obj["gps"]["gsv"]["bands"]["GPS L5"], [2, 31.5, 33])
        self.assertEqual(obj["gps"]["gsv"]["age_s"], 3.2)
        self.assertLess(len(json.dumps(obj["gps"]["gsv"])), 400)  # compact

    def test_old_gsv_jsonl_pruned(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as d:
            old = Path(d) / "gsv_20261101.jsonl"
            new = Path(d) / "gsv_20261125.jsonl"
            old.write_text("{}\n")
            new.write_text("{}\n")
            past = time.time() - 8 * 24 * 3600
            os.utime(old, (past, past))
            cleanup_old_logs(Path(d), days=7)
            self.assertFalse(old.exists())
            self.assertTrue(new.exists())


if __name__ == "__main__":
    unittest.main()
