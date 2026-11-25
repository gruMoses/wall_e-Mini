# RTK GPS module (DFRobot KIT0198)

This document describes the register map and read protocol
`pi_app/hardware/rtk_gps.py` uses, and the fields it now logs
(2026-09-19, Commit D of the logging audit).

## Hardware

The receiver is a DFRobot GNSS-RTK rover kit (KIT0198): a Quectel LC29HDA
GNSS module behind an I2C co-processor at address `0x20`. The reader
talks to the co-processor's register interface, not the LC29HDA directly.

## Source of the register map

The register map and the chunked-sentence read protocol are vendored from
DFRobot's own Python driver:
`DFRobot/DFRobot_RTK_LoRa`, file
`python/raspberrypi/DFRobot_RTK_LoRa.py`
(<https://github.com/DFRobot/DFRobot_RTK_LoRa>). `pi_app/hardware/rtk_gps.py`
reimplements the relevant registers directly against `smbus2` rather than
importing the vendor file, so it stays dependency-light and testable
without the vendor package installed.

## Register map (the subset this driver uses)

| Register(s) | Field | Notes |
|---|---|---|
| 0-1 | UTC year (hi, lo) | `year = reg0*256 + reg1`; `0` means no time fix yet |
| 2 | UTC month | |
| 3 | UTC date | |
| 4 | UTC hour | |
| 5 | UTC minute | |
| 6 | UTC second | Used to dedupe polls onto GPS epochs — see below |
| 7-12 | Latitude | `dd`, `mm`, 3-byte `mmmmm` (big-endian), direction char (`N`/`S`) |
| 13-18 | Longitude | Same shape as latitude, direction char `E`/`W` |
| 19 | Fix quality | `0`=invalid, `1`=GPS, `2`=DGPS, `4`=RTK fixed, `5`=RTK float |
| 20 | Satellites used | |
| 21-22 | HDOP | integer + fractional/100 |
| 23-25 | Altitude | sign in high bit of byte 23; `(h*256 + reg24 + reg25/100) * sign` |
| 26-28 | Geoid separation | Same sign/scale shape as altitude (23-25) |
| 29-30 | Differential age (s) | integer + fractional/100 |
| 31-32 | Station ID | `reg31*256 + reg32`; read register 32 **before** the 0-31 block (see below) |
| 50 | I2C device ID | readback for `detect()`; should equal the bus address |
| 80 | Data-flush flag | vendor "new data available" flag — **not used for gating** here (see below) |
| 83, 84 | RMC sentence length / data | see "Sentence read protocol" |
| 87, 88 | VTG sentence length / data | course/speed fallback when RMC's course field is empty |
| 89-92 | Full NMEA buffer: length (89-90), data (91), request/ready (92) | GSV logging only, off by default; see "Per-satellite signals" below |
| 93 | Operation mode | `10` = LoRa. Written only when it does not already read `10`; read back to confirm |

## Read order: register 32 before 0-31

Station ID splits across two registers: the high byte (31) sits inside
the single 32-byte block read (registers 0-31), and the low byte (32)
needs a separate transaction (`read_i2c_block_data` on this bus caps a
block read at 32 bytes). Reading 32 **first**, then the 0-31 block,
keeps the pair from tearing across a device-side register update that
lands between the two reads.

## Sentence read protocol (RMC, VTG)

The RMC and VTG NMEA sentences are read through a length register and a
chunked data register (83/84 for RMC, 87/88 for VTG), mirroring the
vendor driver's `get_gnss_message()` I2C-mode branch exactly:

1. Read the length register (1 byte) — the sentence's total length.
2. For each 32-byte chunk: write the running byte offset back to the
   *length* register (it is overloaded as an offset-write register in
   this direction), then read that many bytes from the *data* register.
3. Concatenate the chunks and decode each byte as a character.

`pi_app.hardware.rtk_gps.RtkGpsReader._read_gnss_sentence()` implements
this loop; `parse_rmc_sentence()` / `parse_vtg_sentence()` are pure
functions (checksum-validated) that turn the resulting string into
`(cog_deg, sog_mps, mode)` / `(cog_deg, sog_mps)`.

## Publishing: every fix quality, deduped on UTC second

Two behavior changes from before this commit:

- **Every fix quality is published.** The reader no longer drops
  low-quality epochs itself; `WaypointNavController.accepts_fix_quality()`
  and `GpsHeadingAligner`'s `fix_quality != min_fix_quality` check already
  gate on quality where it matters for control, so a blanket reader-side
  drop only hid low-quality fixes from anything else that might want to
  see them (e.g. troubleshooting, this logging work).
- **Polling (5 Hz) and publishing (once per GPS epoch) are separate.**
  The receiver updates at roughly 1 Hz; polling at the old 1 Hz rate and
  gating a publish on the data-flush register (80) aliased against the
  receiver's own update cadence -- ticks could double-publish the same
  epoch or miss one. The reader now polls at `GpsConfig.poll_hz` (default
  5 Hz) and publishes a new `GpsReading` only when the UTC second
  (registers 0-6) changes from the last publish. The data-flush register
  is not read at all for this gate.

## Course and speed over ground

`GpsReading.cog_deg` / `.sog_mps` / `.nmea_mode` come from the RMC
sentence, read every `GpsConfig.cog_read_every` epochs (default: every
epoch). When RMC's course field is empty (a common "stationary" signal),
the reader falls back to VTG for course and speed. A parse or checksum
failure never breaks the position read — it increments `rmc_errors`
(visible in `get_health()`) and leaves `cog_deg`/`sog_mps`/`nmea_mode` at
`None` for that epoch.

`cog_deg` and `sog_mps` feed the heading lock. The controller passes them
to `GpsHeadingAligner.update_cog()` on each GPS epoch (`Controller.process`
in `pi_app/control/controller.py`). The lock needs RTK fixed, forward manual
intent, enough speed, and a low yaw rate; see `docs/gps_heading_alignment.md`.
The fields are also logged.

## Health

`RtkGpsReader.get_health()` returns `reconnect_count`,
`poll_error_count`, `consecutive_i2c_errors`, `last_poll_age_s`,
`rmc_errors`, and `mode_register_value` (the raw value last read from
register 93). Ten or more consecutive I2C errors close and reopen the bus
with a short backoff, matching the pattern the OAK-D supervisor already
uses (`pi_app/hardware/oak_depth.py`).

## Logging

See `docs/logging_troubleshooting.md`'s "Log format (2026-09-19)" section
for where these fields land in the structured log: the per-tick `gps`
block gets `utc`/`cog_deg`/`sog_mps`/`nmea_mode`/`geoid_sep_m`/`age_s`;
the 1 Hz slow line gets the whole `get_health()` dict as `gps_health`; and
every fix-quality transition is logged separately at WARNING with UTC,
satellite count, HDOP, differential age, and station ID.

## Per-satellite signals: GSV from the full NMEA buffer (2026-11-25)

Why: `docs/rtk_float_investigation.md` 2.3a and `docs/rtk_test_plan_2026-11-25.md`
section 8 item 1. C/N0 per satellite with the NMEA 4.10+ signal ID shows
whether the rover tracks one band or two (GPS L1 against L5, Galileo E1
against E5a, BeiDou B1I against B2a) and how strong each one is.

Code: `pi_app/hardware/rtk_gsv.py` (protocol, parser, band table, outputs),
stepped by `RtkGpsReader` after each good position poll. Config:
`GpsConfig.gsv_logging_enabled` (default **False**), `gsv_read_every_s`
(10 s), `gsv_max_bytes` (4096), `gsv_read_budget_s` (1.0 s).

WARNING: The read writes register 92. It is a co-processor mode write, not
only an offset write. Enable it the first time as the one-time probe, on
Kevin's word, with the robot disarmed.

Protocol, from the vendor's `get_gnss_len()` / `get_all_gnss()` (Python)
and `getGnssLen()` / `getAllGnss()` (Arduino):

1. Write `0xAA` to register 92, twice ("enter all data mode").
2. Read register 92 until it is `0x55` (ready); `0xFF` means no data. Give
   up after 2.5 s.
3. Read registers 89-90: the buffer length, big-endian. A length of 0 or
   above `gsv_max_bytes` is skipped.
4. Per 32-byte chunk: write the offset (2 bytes) to register 89, read the
   chunk from register 91.
5. Write `3` to register 92 (the Arduino driver does this after each
   read; the Python driver does not).

Open request and exit write (Grok review of 7488e96). A request is open
from just before the first `0xAA` write until a write of `3` to register 92
succeeds. A failed exit write never closes it. The exit is tried at once
after a read or a failure, then at most once per second on every tick (good
or failed position poll, and also after GSV turns off), before the bus is
closed and right after it is reopened, and at service stop. Each success
reads register 92 back; the first one, and one after failures, go to the
journal.

Position hold. While a request is open the reader still reads the position
registers (bus errors still count), but publishes no new `GpsReading` and
reads no RMC/VTG: the vendor code does not show that the position registers
stay valid in "all data mode". The held reading ages through its timestamp,
as in any other stall (waypoint nav: 3 s stale limit). To keep the hold
short, a request starts only within 0.3 s of a new epoch, and once the
buffer is ready the whole buffer is read in one step. A typical hold is
0.5-1.2 s; a failing request (not ready for 2.5 s) holds for about 3 s.
Run the probe parked, not during a waypoint run.

Check at open (flag on or off). Each bus open reads register 92 once. Only
if it reads `0x55` (ready) or `0xAA` (request), the chip was left in "all
data mode" by an earlier run: the reader writes `3` once, reads back and
logs it. Any other value (`0xFF` included, which could be a power-on value)
writes nothing. With the flag off this read, and that conditional write,
are the only access to registers 89-92. The value is in `gps_health` as
`all_mode_register_at_open`.

Bus safety. The work runs in the GPS thread after the position poll, never
in the control loop; its time comes off the tick's wait. GSV errors have
their own counters; they never count toward the ten-error bus reopen. Each
failure doubles the interval (up to 5 min). GSV turns off until the next
service restart, with one journal line, after six failures in a row, after
two position-poll errors during or just after an open request, or when no
new position epoch arrives within 3 s after a request closes. That last
case is treated as a bus fault: the exit is sent again, and if the next
epoch still does not come within 2 s, the reader closes and reopens the bus
once.

Bus time. At the Pi's 100 kHz, one 32-byte chunk is about 3.6 ms of bus
traffic plus the vendor's 2 ms of sleeps. A typical 1.5-2.2 KB buffer takes
0.17-0.25 s of bus traffic (0.27-0.4 s with the sleeps, plus the vendor's
0.1 s pause before the chunks); the 4 KB cap takes about 0.46 s (0.75 s).
The thread is busy that long in one step; positions are held then anyway.

Band table: NMEA 0183 v4.11 signal IDs (gpsd, "NMEA Revealed"). GPS 1 = L1,
7/8 = L5; Galileo 7 = E1, 1 = E5a; BeiDou 1 = B1I, 5 = B2a, B (11) = B2I;
QZSS 1 = L1, 7/8 = L5; GLONASS 1 = L1; NavIC 1/3 = L5. Signal 0 is "all";
an ID not in the table is `sig<hex>`; a sentence without a signal ID is
`unknown`. Talkers GP, GL, GA, GB and BD, GQ and PQ, GI; GN is `GNSS`
(band unknown). GSA (with the 4.11 system ID) marks the satellites used.

Outputs:

- Run log, per tick: `gps.gsv` = `{"age_s", "in_view", "bands": {"GPS L1":
  [count with C/N0, mean, max], ...}}`. It changes only when a read lands.
  A band that is missing has 0 satellites with C/N0. `null` when GSV is off.
- Slow line: `gps_health.gsv_state` (`off`, `idle`, `waiting`,
  `disabled`), `gsv_request_open`, `gsv_reads`, `gsv_failures`,
  `gsv_interval_s`, `gsv_last_read_ms` (bus work of the last read),
  `gsv_last_bytes`, `gsv_last_error`, `gsv_position_errors`,
  `gsv_exit_failures`, `gsv_held_polls`, and (always)
  `all_mode_register_at_open`.
- `logs/gsv_YYYYMMDD.jsonl`: one line per read, pruned after 7 days with
  the run logs. Keys: `ts`, `ts_iso`, `utc`, `fix`, `sats_used`, `hdop`,
  `diff_age_s`, `station_id`, `bytes`, `read_ms`, `span_ms`, `sentences`
  (count per type), `bad`, `sig_ids`, `gsv_talkers` (GSV count per talker),
  and `sats`: rows of `[system, sv,
  elevation, azimuth, cn0, band, used]` (`used` is 1/0 from GSA, `null`
  without GSA for that system).
- Journal (`journalctl -u wall-e | grep GSV`): one line after the first
  read (buffer size, sentence types, "GSV yes/no" with the GSV talkers,
  with or without signal IDs, the value of register 92 before the first
  request), then every
  5 min a line such as `GSV (sats with C/N0, mean dB-Hz): GPS L1 9 (38) L5
  4 (33); Galileo E1 7 (40) E5a 6 (36); BeiDou B1I 8 (37) B2a 0; GLONASS L1
  6 (35); fix 5, 31 used, diff 1.0 s`.

Reading the JSONL, for example the mean C/N0 per band over a day:

```bash
python3 -c 'import json,sys,collections as c
d=c.defaultdict(list)
for l in open(sys.argv[1]):
    for s in json.loads(l)["sats"]:
        if s[4]: d[s[0]+" "+s[5]].append(s[4])
for k,v in sorted(d.items()): print(k, len(v), round(sum(v)/len(v),1))' logs/gsv_20261126.jsonl
```

Not known until the probe on the robot: whether the buffer carries GSV at
all, whether it has signal IDs (the NMEA version of this firmware), its
real length (the Arduino driver drops reads of 2200 bytes or more, so the
co-processor buffer may cut the last GSV sentences), the idle value of
register 92, whether "all data mode" pauses the position registers (the
hold covers it; the stall guard turns GSV off if position does not come
back), and whether GSV uses per-constellation talkers (GP, GA, GB, ...) or
the combined GN talker. A GN-only GSV carries no system, so it is logged as
`GNSS unknown` and cannot answer L1 against L5; the first-read journal line
lists the talkers.
