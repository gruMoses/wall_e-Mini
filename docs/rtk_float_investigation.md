# RTK float investigation (2026-09-19)

The rover reported RTK float (fix quality 5) and never RTK fixed (4) until 15:27 on this date; the seven JSON logs on the Pi before that (oldest 2026-07-30) contain no epoch with quality 4 (section 2.1). Kevin has seen a fix in the past. This document gives the hardware identity, the evidence, the ranked causes, the decisive test, and the base-station checklist. A 13-agent research pass produced the causes; a Grok cross-check corrected one of them.

## 1. Hardware

- Kit: DFRobot Gravity GNSS-RTK High Precision Positioning Kit with LoRa, SKU KIT0198 (US 915 MHz variant for Texas). Rover: Quectel LC29HDA behind a DFRobot I2C co-processor at address 0x20 (`pi_app/hardware/rtk_gps.py`). Base: Quectel LC29HBS. Radio: Semtech LLCC68, 22 dBm.
- Bands: GPS/QZSS L1 C/A + L5; GLONASS L1 only; Galileo E1 + E5a; BDS B1I + B2a. Spec: 5 cm + 1 ppm; convergence < 10 s; range up to 1.5 km in the open.
- Base: on the barn roof, about 100 yards (90 m) from the yard. Kevin plugged it in without configuration. Power-cycle history unknown. The base has only a power LED; its state is invisible from the robot.
- The rover LED shows the fix state: 1 Hz blink = state 5, steady = state 4, off = other.

## 2. Evidence (robot parked, disarmed)

| Item | Value | Meaning |
|---|---|---|
| Fix quality | 5 continuously since 12:01; 1 (no corrections) from 11:12 to 12:01 | Corrections started when the robot moved at 12:01 |
| Satellites used | 28–36; HDOP 0.5–0.87 | The code solution is healthy; this says nothing about carrier-phase quality or L5 |
| Differential age | 1.0 s on 119 of 120 epochs, 2.0 s on 1 | Some correction message arrives each second |
| Station id | 3335 | RTCM 1005/1006 from the base decodes |
| Raw `$GNGGA` (register 81/82) | `...,5,30,0.71,38.075,M,-23.838,M,1.0,3335*57` | The receiver itself reports quality 5; the driver decode is correct |
| Raw `$GNRMC` | `...,0.067,076.52,190926,,,F,V*24` | Course 076.52°, speed 0.067 kn, mode F = RTK float; course and speed are available every epoch |
| Register 93 (operation) | 10 | LoRa mode confirmed |
| Register 94 (LoRa serial baud index) | 4 | 19,200 baud between the LoRa radio and the receiver; the air rate is not visible from the rover |
| Register 113 (connect state) | 0 | Meaning undocumented in LoRa mode |
| OAK-D Lite USB link | 480 Mb/s (USB 2) | No USB 3 harmonic near L1/L5 |

### 2.1 First fix, 15:27 (after this document was started)

Kevin drove the robot about 23 m west of its usual parking spot and stopped at 15:07. At 15:27:34, after 20 minutes stationary, the rover reported quality 4 for the first time in any log. It fell back to 5 at 15:27:49, fixed again at 15:34:30, fell to 5 at 15:47:08, and fixed at 15:47:18; it then held 4 with `$GNRMC` mode R, course 324.1, position scatter about 1 cm. Conclusions: the base, the link and the rover can produce a fixed solution; the convergence time (20 minutes against a specification of under 10 seconds) and the drop-outs say the corrections or the carrier-phase quality are marginal, which points at causes 1, 2 and 4 in section 3; the old parking spot never fixed in hours, so it is worse (obstruction, multipath, or LoRa margin) than the new one. The short-baseline test in section 4 and the base checklist in section 5 stay the next steps; the GPS heading aligner can now lock during a straight manual run for the first time.

### 2.2 Fixes happen mostly near sunset (2026-11-08)

The journal (`journalctl -u wall-e | grep fix_quality`) has 32 transitions to quality 4 from 2026-09-19 to 2026-11-08, on 6 days. All of them occur between about 3 hours before and 1 hour after local sunset. None occurs at midday.

CAUTION: The journal is not complete. Its `fix_quality` lines start at 17:57 CDT on 2026-09-19. Section 2.1 records an earlier fix on that day, at 15:27 CDT: 3 h 55 min before sunset, with the sun at about 47°. The daily PV total for 2026-09-19 was 11.2 kWh, which is a normal sunny day for this array. The position was different (23 m west of the usual parking spot). Thus a fix in strong daylight is possible at some spots. The table below does not include that episode.

The fixed share of the time in quality 4 or 5:

| Time relative to sunset | Fixed | Float | Fixed share | Days |
|---|---|---|---|---|
| −5 h to −3 h | 0 min | 347 min | 0 % | 5 |
| −3 h to −2 h | 30 min | 210 min | 12 % | 5 |
| −2 h to −1 h | 53 min | 229 min | 19 % | 8 |
| −1 h to 0 h | 147 min | 196 min | 43 % | 7 |
| 0 h to +1 h | 102 min | 23 min | 82 % | 4 |

The fix window follows sunset across the dates, not the clock time and not the GPS sidereal repeat. Examples: 2026-09-19, fixes 17:58–19:54 CDT, sunset 19:22. 2026-11-07, fixes 16:40–17:59 CST, sunset 17:30. In float, the differential age stays 1.0 s and station id 3335 decodes, with 23–37 satellites. The drive of 2026-11-08, 12:36–14:35, stayed in float the whole time.

2026-11-24 (sunset about 17:25 CST, not in the table): three daytime fixed episodes, each parked in the open and stationary: 14:58–15:02 at a spot about 80 m from the later one, then (the robot moved between 15:30 and 16:03) 16:03–16:09 and 16:10–16:22 at the second spot. About 22 min in total (−2.5 h to −1 h), 32–38 satellites. The fix dropped 4 s after a drive started (16:22:40). From 16:27 the robot was parked under the deck: float through sunset and the hour after, 26–33 satellites, corrections still every 1.0 s, and the float position wandered about 4 m while the robot stood still. The deck blocks the sky, so that time says nothing about the sunset window. At 18:47 it went back to within 3.5 m of the afternoon spot: float with 24–27 satellites, then **fixed at 19:04:04** (1 h 40 min after sunset, 27 satellites), held until the drive in (dropped at 19:20:55, 13 s into the drive, as the differential age went 2–3 s). These are the first fixes since the journal start of 2026-11-12 (the robot was in the garage until 11-23). PV that day (dashboard history): battery at 98–100 % all day, so PV only followed the load, 25–500 W. All four fixes started at PV below 120 W (19:04 at 0 W). But 15:02–16:03 stayed float at PV 38–224 W, so there is no clean threshold. For the PV-off test, this spot is the best control: three fixes in one day, all within about 3.5 m.

Interpretation: a cause that moves with the sun lowers the carrier-phase quality in daylight. Leading suspect: switching noise from the solar power system, radiated by the panel wiring, which stops when production stops. Grok (session `01a1bd0d-4321-7511-a27f-ffcb05efc136`) objects that the step from 43 % to 82 % at sunset is sharper than the fall of PV output, so heat or solar radio noise can also fit. Sampling bias is possible too: the robot is often stationary in the evening.

Layout (Kevin, 2026-11-08): the base antenna is on top of the metal barn roof. The base unit is under it, with a gap, so the sun does not heat it directly. The inverter and charge equipment are in a steel shipping container (conex) below. The PV array is a ground mount, about 20 (unit not stated) from the antenna and the base, lower than both. The base gets its power from the container solar system. Thus noise can also reach the base through its supply (conducted), not only through the air. The container battery ran flat on 2026-11-04 (dark 03:29–07:07). That restarted the base and its survey-in, so RTK coordinates recorded before that date (waypoints) can have an offset. The container shields the equipment itself, but not the cables that leave it: the PV string wiring to the ground mount can radiate the MPPT switching noise. If the cause is solar noise, the base is the more probable victim (it is closer than the rover). A base with bad observations still sends corrections every second, which agrees with the evidence.

### 2.3 Stationary rover against PV power (2026-11-07)

On 2026-11-07 the robot stood disarmed, wheels at 0 rpm, at one spot from 12:22 to 17:59 (`arm_20261107_121745.log`; the spot is about 72 m east and 8 m south of the 12:17 start position). Corrections arrived the whole time (differential age 1.0 s). PV power is from the dashboard history (`/api/solar/history` on the home-auto Pi, 1-minute samples, 48 hours only).

| Time (CST) | PV power | Rover |
|---|---|---|
| 12:20–13:20 | 2.2–2.5 kW | float, 23–30 satellites |
| 13:30–15:20 | about 600 W (battery full, PV curtailed to the load) | float, 27–35 satellites |
| 15:30–16:30 | 500 W falling to 120 W | float, 34–39 satellites, HDOP 0.4–0.5 |
| 16:40 | about 100 W | **fixed** |
| 16:40–17:58 | 100 W falling to 0 W | fixed, with 4 short drops to float |
| 17:59 | 0 W | robot moved; the session ended |

Sunset was 17:30. The battery inverter carried about 600 W of AC load all evening while the rover held the fix. Thus the AC side of the inverter is not the noise source. If solar is the cause, the source is the PV side: the MPPT and the PV string wiring.

This day removes two explanations: the robot did not move (no sampling bias), and the spot did not change. It does not separate PV power from sun elevation: both are low at 16:40 (the sun was at about 9°). The step at 13:30 (2.4 kW to 600 W, still float for 3 hours) shows that the noise, if it is the cause, does not scale simply with power. A curtailed MPPT still switches. On 2026-11-08 (overcast, PV 200–400 W at midday) the rover stayed float, so a threshold must be below about 150 W.

Counter-evidence: the 2026-09-19 fix at 15:27 CDT (sections 2.1 and 2.2) occurred on a sunny day, at a different spot. The dashboard keeps only 48 hours of PV power, so the PV power at that time is not known here. Solar Assistant keeps a longer history. If the PV power was high at 15:27 on 2026-09-19, then PV noise is not the full cause: at most it removes the last margin at a marginal spot.

Satellite geometry (multipath from the metal roof) repeats about 4 minutes earlier each day. The journal fix times moved with sunset instead: 2026-09-19 at 16:58 CST, 2026-11-07 at 16:40 CST. A sidereal repeat would have moved them about 3 hours earlier over those 49 days. The two spots are different, so this comparison is weaker than a comparison at one spot. It still argues against fixed multipath geometry as the cause of the window.

Separate observation (2026-11-08): the robot stood disarmed within about 12 m of the 2026-11-07 spot from 13:03 to 14:24, and the corrections stopped (quality 2, differential age 0, 19–24 satellites). They came back at 14:24. At the garage area (about 70 m west) there are no corrections either. The cause (LoRa link, base power, or a base restart) is not known yet. A base restart starts a new survey-in, which changes the reference position.

Second opinion: Grok session `01a1bd64-c194-7123-bf11-03ff1cd48f16` agreed with a PV-only test and supplied the curtailment objection, the off-on-off sequence and the base-power check below.

Decisive test (Kevin runs it, clear day, near solar noon). For 2026-11-25 this design is replaced by `docs/rtk_test_plan_2026-11-25.md`: with the battery full, PV is already curtailed to about 70 W, so the plan pushes PV up with a load and keeps PV-off as the control.

1. Park the robot at the 2026-11-07 spot. Do not move it during the test.
2. The base gets its power from the container solar system, so the inverter must stay on during the test (step 3 keeps it on).
3. Stop the PV input and keep the inverter on to supply the load from the battery. CAUTION: Do not open a DC disconnect under load unless it is load-break rated. A DC arc at string voltage does not stop like an AC arc. The safer sequence: disable PV charging in the inverter menu if it has that control. Or let the battery fill (PV then curtails to the load) and open a load-break-rated PV switch.
4. Keep the PV input off for 20–30 minutes. Then turn it on again. Do the off-on cycle two times.
5. Result: a fix within a few minutes of PV off, and float within about a minute of PV on, means PV noise. The sun's elevation and the temperature do not change that fast.
6. If the rover stays float with PV off, restart the rover one time with PV still off (a filter can stay bad after the noise stops). If it is still float, move the base antenna off the roof or run the base on a battery away from the array for one midday hour. That separates roof multipath from inverter noise.

Do not swap the base to a power bank as a first test (Grok session `01a1bd74-8f67-7620-b6d9-b728f30cdc6d`). The swap restarts the base and its survey-in. A boost converter at 5 V is not a quiet supply. A float result removes nothing, because the PV wiring still radiates. The PV-off test covers both the conducted and the radiated path, and the base stays powered.

Monitor options (2026-11-08). The base has no data port outside the case (inside there is header P1, section 2.6): the DFRobot wiki lists only Type-C power, a 5–10 V terminal, the SMA antenna connector and a power LED. Radio facts from the wiki: Semtech LLCC68, 915 MHz, 22 dBm, "pre-configured", and one base serves several rovers. Spreading factor, bandwidth, sync word, channel and framing are not documented. Order (Grok session `01a1bd79-cdaa-7d51-a49e-e51e3ac13d3a`):

1. The robot is the free monitor. It logs fix, satellites and differential age while parked and disarmed (verified in `arm_20261107_121745.log`). Park it at the 2026-11-07 spot on clear days and join its log to `pv_power`. It shows correlation, not the mechanism.
2. A receive-only 915 MHz listener (an ESP32 board with an SX1262 radio) on Wi-Fi, in channel-activity or RSSI mode, logged beside `pv_power`. It needs no decode to tell whether the base is on the air. Bursts present with a dead differential age at the robot means the base transmits and the robot does not use it. No bursts means the base radio or its power. Board (picked 2026-11-08, Grok session `01a1bd7f-f62e-71f3-9005-ff44f9cb313c`): Heltec WiFi LoRa 32 V3, US915. WARNING: The firmware must never call a transmit function; a transmitter on 915 MHz can jam the base link. The V3 needs Vext on (active low) and the RF switch set to receive (SX1262 DIO2), or it hears nothing.
3. Decode the link with the same listener: find the frequency by RSSI, then try spreading factor, bandwidth and sync word until packets decode, and look for RTCM3 frames (preamble 0xD3). If that works, the RTCM stream shows base restarts (a changed 1005 coordinate), the byte rate, and (with MSM4 or MSM7) the base's signal strength. The decoded stream can also feed a home-built rover (any dual-band RTK module). Risk: an unknown framing or frequency hopping. CAD and RSSI see only the frequency, spreading factor and bandwidth that are programmed, so the search is a sweep (902–928 MHz, SF5–SF11, BW 125/250/500 kHz, both sync words, both IQ settings). An implicit header, a custom sync word or hopping can stop the decode while CAD still fires. If the sweep finds nothing, the next tool is a USB SDR waterfall, not another LoRa board.
4. A second KIT0198-US is the plug-and-play rover. The wiki suggests that one base serves any number of rovers, and DFRobot confirmed on 2026-11-18 that a rover from another kit hears this base (section 2.5). Never re-pair the robot's rover to another base.

### 2.3a PV load test (2026-11-25): PV noise does not break a held fix

Plan: `docs/rtk_test_plan_2026-11-25.md`. The robot stood disarmed at the 2026-11-24 afternoon spot (3.3 m from it) from about 09:10, at about 6 h before sunset (17:25). The battery was full from 10:06, so PV followed the load. Loads switched from the dashboard: Container Dehumidifier (Hubitat 404, 5 min start delay) and North and South Barn Lights (422, 423); the lights alone took PV from 39 W to 810 W in 15 s, the three together to 1.25-1.34 kW. Data: robot journal and run logs, dashboard PV history.

| Time (CST) | PV | Rover |
|---|---|---|
| 09:26-10:06 | 1.2-2.1 kW (battery charging) | float |
| 10:06-11:11 | 40-110 W (quiet) | float for 65 min, then **fixed at 11:11:05** (27 satellites) |
| 11:16:28-11:31:36, Noisy 1 | 0.81-1.33 kW | fixed for 12 min (one 4 s float at 11:26:33), float at 11:28:25 |
| 11:31:36 | loads off | fixed 8 s later (11:31:44) |
| 11:33:21-11:35:38 | 70 W (quiet) | float, then fixed (two short flips) |
| 11:41:31-11:56:31, Noisy 2 | 0.91-1.34 kW | **fixed on 100 % of 180 samples** |

Result, by the rule in the plan: PV noise rejected as the cause of losing a fix (the rover stayed fixed through Noisy 2 and through 12 of 15 min of Noisy 1, and it lost the fix once in quiet). Not tested: PV noise against getting a fix (acquisition). The only acquisition samples are the morning (40 min float at 1.2-2 kW) and the quiet hour that followed (65 min to the first fix): one sample each. The PV-off control was not run.

Interpretation: this is the first fix at midday in the record (section 2.2 has none earlier than 3 h before sunset). Every fix needs a long stationary wait (17-65 min on 2026-11-24 and today), and the robot is mostly parked in the evening. That makes slow ambiguity resolution plus sampling bias (cause 2 in the test plan; causes 1 and 2 in section 3: thin correction epochs, L1-only) the leading explanation, and PV noise a weak one. Next: log per-satellite C/N0 and signal ids (GSV) from the rover, and keep a park-and-wait table (time from standstill to fix, at any hour).

### 2.3b Spectrum at the rover antenna (2026-11-25): no GNSS self-jamming; the robot raises the 915 MHz floor

Instrument: TinySA Ultra+ ZS407 (firmware 1.4-200) on a Raspberry Pi 3B `tinysa` (Wi-Fi WHITE ROCK ROAD, 192.168.84.139, user `tiny`, key login from the Mac). Tool `/home/tiny/tinysa.py` (`scan START STOP [POINTS] [RBW] --avg N --csv FILE`), sweeps saved in `/home/tiny/sweeps/`. LNA on, ultra auto, spur rejection on: without it the Ultra shows its own spurs at 1602.84 MHz and 1160-1191 MHz. Antenna: a small whip right above the rover's GNSS antenna, mostly clear sky; robot disarmed. The robot was switched off at its main switch for the OFF sweeps (16:42) and back on at 16:47.

| Band (RBW auto, 450 points) | Robot ON (16:40) | Robot OFF (16:42) |
|---|---|---|
| 1100-1700 MHz | -110.5 dBm | -110.5 dBm |
| GPS L1 / E1, 1565-1586 | -124.3 | -124.6 |
| GLONASS L1, 1595-1610 | -124.7 | -124.8 |
| BeiDou B1I, 1555-1565 | -124.2 | -124.1 |
| L5 / E5a, 1164-1190 | -114.9 | -115.1 |
| 900-930 MHz (LoRa) | -111.5 (again -111.8 at 16:47) | -115.8 |

No point more than 6 dB above the floor in any GNSS band, robot on or off. The L1 floor is about -171 dBm/Hz (about 47 kHz RBW), within about 3 dB of thermal noise, so the robot does not raise the GNSS noise at the antenna by more than about 1 dB. Strong self-jamming is ruled out as the cause of float (weaker effects stay possible; the rover's own C/N0 would show them).

In 900-930 MHz the robot ON adds narrow carriers at 904.0, 916.0 and 928.1 MHz (about -90 dBm, a comb about 12.03 MHz apart) and raises the floor by about 4 dB. They are gone with the robot off and back after it restarted. The base's LoRa is at 915.01 MHz (a burst caught at 914.9 MHz, -96 dBm, with the robot off). So the robot's own electronics take some margin off its correction link. That fits the about 10 % late corrections at the parking spot (section 2.3a) and makes the link a stronger suspect than the GNSS band. Isolation, 17:11-17:13 (Kevin's OK): with `wall-e` stopped for 60 s (OAK stream, CAN traffic and the control loop off; everything still powered) the comb stayed the same (904 -89.7, 916 -90.2, 928 -91.6 dBm against -90.2/-91.0/-91.4 running; floor -112.8 against -111.8). So the source is hardware that is powered whenever the main switch is on: Pi 5, VESCs, X1202 / buck converters, Arduino and shield, rover board, BMS, or the idle OAK. Next: hold the TinySA antenna about 5 cm from each part (the level rises near the source). Logger: `/home/tiny/comb_watch.py SECONDS LABEL` (about one sweep a second; survives a TinySA USB reset). Note: the Pi 3B runs under-voltage with the TinySA on its USB (`throttled=0x50000`; the TinySA dropped off USB once at 17:06); use a stronger supply or a powered hub.

### 2.3c The base is loud in the garage; the rover hears nothing there (2026-11-25 evening)

TinySA (whip antenna, LNA on, spur rejection on) in the garage, robot parked inside on the charger. From 17:49:59 to 17:53:05 (7 rows, 30 s of max-hold sweeps of 914.5-915.5 MHz each) the base's bursts at 915.0 MHz peaked at -88.7 to -90.7 dBm, in 33-40 % of sweeps, over a floor of -121.4 to -121.9 dBm: about 31 dB above the floor, far more than an SF5 / 500 kHz LoRa receiver needs. In the same garage the robot had no corrections at all: from 17:43:52 to 08:36 (14.8 h, 10,682 status lines) every line was quality 2 with a correction age of 0. The comb read 904 -95.5, 916 -92.2, 928 -90.7 dBm, band floor -110.6 dBm; L1 floor -124.4 dBm, L5 -114.8 dBm.

So in the garage the path from the barn is not the limit: the rover's own reception is (its LoRa antenna, cable or connector, the receiver, or the robot's own 915 MHz noise next to it). Caveats: the TinySA and the rover antenna were not at the same spot, the whip is not the rover's antenna, and the TinySA log covers 3.5 minutes only. The logger hung at 17:53: the TinySA's USB console stopped taking data (the Pi 3B under-voltage, `throttled=0x50000`), and a serial write without a timeout blocked for the night. The driver now sets a write timeout (`/home/tiny/tinysa.py`); the TinySA needs a replug or its power button to answer again.

Next, cheapest first: (1) TinySA antenna next to the rover's LoRa antenna in the garage, robot on, then off: if the bursts stay at about -90 dBm and the rover still hears nothing, the receiver side is at fault; (2) check the rover's LoRa antenna connector and cable; (3) swap in the second kit's rover radio (DFRobot, 11-18) at the same spot.

### 2.3d Outside, TinySA on the robot (2026-11-26 late morning): the charger raises the 915 MHz floor; the robot does not

Kevin drove the robot out of the garage at 11:05 to the open charging spot. The TinySA rode on the robot, its whip on the robot but not right at the LoRa antenna. The TinySA Pi ran on its own battery bank (`throttled=0x0`, no USB drop). One row about every 16 s (15 s of max-hold sweeps of 914.5-915.5 MHz, then one 900-930 MHz sweep), 11:08:23 to 11:38. Data: `/home/tiny/sweeps/rover_ant_run2.log`. The 11:04 CSV was lost when the Pi lost power at 11:07; the script now syncs each row to disk.

| Time (CST) | State | LoRa bursts, max: median (range) | Floor at 915.0 MHz | Comb 904 / 916 / 928, median | 900-930 floor | Rover |
|---|---|---|---|---|---|---|
| 11:08-11:16 | robot on, charger off | -81.5 dBm (-87 to -70) | -121.5 to -122.4 | -91 / -90 / -90 | -110.3 to -111.0 | float, **fixed at 11:11:54** |
| 11:16:11-11:20:15 | charger plug ON (hold charge) | -81.4 (-84 to -63) | -104.4, settling to -108.8 | -90 / -90 / -89 | -104.9 to -107.7 | fixed, corrections 1 s old |
| 11:20:19-11:22:18 | robot main switch off, charger on | -81.7 (-83 to -71) | -108.2 to -108.7 | -102 / -101 / -103 | -108.8 to -110.2 | off |
| 11:22:18-11:31:30 | robot on, charger on | -82.1 (-85 to -79) | -108.3 to -109.8 | -90 / -90 / -89 | -106.7 to -107.8 | float, corrections 1 s old on 102 of 103 lines |
| 11:31:40 on | charger unplugged from the robot (Kevin) | -82.2 (-84 to -81) | -122.4 to -122.7 | -90 / -91 / -89 | -110.7 to -111.6 | float, 1 s |

1. The charger is a 915 MHz noise source. While it charges, the floor in the LoRa channel rises 13-18 dB (from -122 to -104...-110 dBm) and the 900-930 MHz floor 4-6 dB. It started 3 s after "Charger plug ON" (11:16:11), ended within 15 s of the unplug, and did not change with the robot switched off. Outside it cost the rover nothing: the floor stayed about 25 dB under the bursts, the fix held, corrections kept arriving 1 s old. It cannot explain the garage night either: there the charger ran about 16 min every 3 h, and the floor read -121.5 dBm with it off.
2. The comb at 904.0, 916.0 and 928.1 MHz is the robot: it fell 10-18 dB with the main switch off and came back with it on. It sits 1 MHz or more from the 500 kHz LoRa channel (914.76-915.26 MHz), and the floor at 915.0 MHz was the same with the robot on or off (-108.2 to -109.8 dBm, charger on both times). At this antenna spacing the robot's own noise does not reach the correction channel. The +4 dB in 2.3b was the 900-930 MHz floor, not the channel.
3. Outside, the bursts read a median of -82 dBm (single sweeps up to -63), against -88.7 to -90.7 dBm in the garage (another spot, the evening before): about 7 dB more. The burst level did not change with the charger or the robot on or off. The rover went from no corrections at all in the garage to corrections on every line outside.
4. First corrections at 11:06:13, within 45 s of leaving the garage; fixed at 11:11:54, 5.7 min later. That is the fastest fix in the record (17-65 min in 2.3a). The receiver had tracked 16-21 satellites in the garage for hours, so only the corrections were missing.

So the rover's LoRa reception is the suspect, not the robot's noise and not the charger. A whip in the garage hears the base 31 dB above the floor while the rover hears nothing, and about 7 dB more signal outside is enough for it. That points at a large loss in the rover's chain (antenna, cable, connector, the radio) or at the antenna's place on the robot. It also fits the thin margin at the parking spot (about 10 % late corrections, 2.3a). Kevin's call (2026-11-26): the garage test is dropped. The garage is far from the base and indoors, and RTK only matters outside. If corrections drop outside, far from the barn, check the rover's LoRa antenna connector and cable first, then the second kit's radio. Optional: a clip-on ferrite on the charger lead, since the charger noise takes 13-18 dB of the link margin whenever it charges.

### 2.3e GNSS-band noise: charger, motors and OAK USB 3 (2026-11-26 midday and afternoon)

Same spot outside, robot disarmed except for the drive. The TinySA whip lay right over the rover's GNSS antenna. Logger `gnss_watch.py`: one row about every 4.5 s, with the median floor per band from three 1555-1610 MHz sweeps (B1I 1555-1565, L1/E1 1565-1586, G1 1595-1610), two 1164-1190 MHz sweeps (L5/E5a) and one 914.5-915.5 MHz sweep (the LoRa channel at this spot). Data: `/home/tiny/sweeps/gnss_20261126_*.csv` and `wide_usb2.csv` / `wide_usb3.csv`. The TinySA stopped answering at 12:45:28 (USB write timeouts) and came back only after Kevin power-cycled it at about 15:29, so there are no rows between those times.

| Window (CST) | State | L1 floor (max) | B1I / G1 floor | L5 floor (max) | 915 MHz floor | Rover |
|---|---|---|---|---|---|---|
| 12:20-12:32:58 | USB 2, charger off | -118.3 (-110.3) | -118.1 / -118.5 | -115.4 (-107.8) | -124.8 | 29 sats median (27-30), fixed on 138 of 155 lines; fixed to float at 12:31:33 |
| 12:32:58-12:38:23 | charger ON (plug ON, hold charge) | -118.1 (-109.8) | -117.9 / -118.3 | -114.2 (-102.0) | -119.8 | 29 sats median (26-29), float to fixed at 12:35:09 while it charged, fixed on 39 of 65 |
| 12:38:23-12:43:51 | charger off again | -118.3 (-110.5) | -118.3 / -118.5 | -115.4 (-104.9) | -125.0 | 28 sats median (27-29), fixed on 40 of 66 |
| 12:43:51-12:44:17 | Kevin drove in MANUAL | -118.3 (-111.8) | -118.2 / -118.3 (G1 max -110.4) | -115.2 (-108.3) | -122.3 | 28 sats, float, corrections 1 s old |
| 15:15-15:24:16 | USB 2 (TinySA dead) | - | - | - | - | 33 sats median (29-36), float on 111 of 111 lines |
| 15:24:36-15:33:34 | **OAK on USB 3** (15:24:17 on) | -118.2 (-111.1) | -118.1 / -118.7 | -115.0 (-107.6) | **-106.6** (-107.2 to -105.1) | **16 sats median (13-19), q2 on 107 of 107 lines, no corrections** |
| 15:33:42-15:41 | USB 2 again (restart) | -118.5 (-110.6) | -118.2 / -118.7 | -114.9 (-107.6) | -121.2 | 36 sats median (34-38), float, corrections 1 s old on 75 of 76 lines |

1. The charger does not hurt the GNSS bands. While it charges, L1, B1I and G1 move 0.2-0.3 dB, and the L5 floor 1.2 dB with peaks up to 6 dB. The rover kept 29 satellites and went from float back to fixed during the charge. At the GNSS antenna the charger raised the 915 MHz floor only about 5 dB (13-18 dB at the LoRa antenna, 2.3d).
2. The motors show nothing at this sensitivity. A short MANUAL drive (26 s, 6 rows) left every band at its floor and every max below the charger-off maxima, and the rover kept 28 satellites with corrections. The TinySA's floor is about -118 dBm per bin, well above the GNSS signals (about -130 dBm, under the thermal noise), so a small rise could hide under it. The rover's per-satellite C/N0 (GSV, branch `1f8706b`, not pushed) would measure it properly.
3. USB 3 jams the rover again, the same as 2026-11-06. The OAK negotiated USB 3 at 15:24:17 (it needed the USB-C plug flipped: on this cable the plug orientation picks the speed). The rover went from 36 satellites to 30, 21, 20, then 16 within 20 s, and from float with 1 s corrections to q2 with none. It stayed there for 9 min. Back on USB 2, it had 35 satellites, float and 1 s corrections 9 s after the OAK came up.
4. In the GNSS bands the TinySA sees no change with USB 3 (L1 -118.2 against -118.3/-118.5). What costs the rover half its satellites is below the TinySA's floor, the same limit as in finding 2.
5. USB 3 does make a broad hump at 900-975 MHz: +12 to +13 dB in the 25 MHz bins of the wide sweep, and at the GNSS antenna the 915 MHz channel floor rose 15-18 dB (-106.6 against -124.8 before and -121.2 after). Smaller rises at 650-700 MHz and 775-800 MHz (+3 to +8 dB); nothing above 1000 MHz down to the wide sweep's floor (about -108 to -112 dBm). So USB 3 hits the satellites and sits on the correction channel too. This test does not separate the two: the corrections may stop at the radio, or the receiver may drop corrections it cannot use with 16 satellites.

So `max_usb_speed = "HIGH"` stays. USB 3 (wanted for VIO, which costs a third of the depth frame rate on USB 2) would need a fix and then this same A/B before the cap moves: rover satellites, fix quality and correction age on USB 2, then USB 3, then USB 2 again. Candidates: a shielded USB 3 cable with ferrites at both ends, a shield over the OAK's hub and connector, and the GNSS and LoRa antennas farther from the hub (under 30 cm now).

### 2.3f Where the USB 3 noise comes out (2026-11-28 morning)

Same spot outside, robot disarmed, the old camera cable (no hub: the OAK is on a Pi USB 3 port; Kevin needs about 6 ft for a new cable, not bought yet, no ferrites yet). Kevin held the TinySA whip about 2 cm from four spots for 45-60 s each, first on USB 2, then on USB 3 (cap SUPER on the Pi only, under `.deploy_hold`; on at 10:51:53, back to `HIGH` at 11:42:45). Logger `sniff.py`: one row every 2-2.5 s, the median of one 600-1000 MHz sweep (400 points) per band, and the median of one 914.5-915.5 MHz sweep. Data: `/home/tiny/sweeps/sniff_20261128_1047.csv`. Medians in dBm:

| Spot | 900-975 MHz, USB 2 | USB 3 | Rise | 915 MHz floor, USB 2 | USB 3 | Rise |
|---|---|---|---|---|---|---|
| Camera, at the USB-C plug | -106.9 | -98.4 | **+8.5** | -124.2 | -115.2 | **+9.0** |
| Middle of the cable | -106.4 | -99.2 | **+7.2** | -123.7 | -116.3 | **+7.4** |
| Pi, at the USB-A plug | -96.4 | -94.7 | +1.7 | -113.8 | -110.4 | +3.4 |
| Over the GNSS antenna | -106.9 | -101.4 | +5.5 | -123.8 | -116.7 | +7.1 |

Rover: on USB 2 before the switch, 29 satellites median (27-30), RTK fixed on 60 of 92 lines, corrections 1 s old. On USB 3, 19 satellites after one minute, then 14 median (10-21) and q2 with no corrections on 592 of 593 lines for 50 min. Back on USB 2: float with 1 s corrections at once, 22-24 satellites in the first minute and rising.

1. The extra USB 3 noise comes out at the camera end and along the cable, not at the Pi. The Pi end is the loudest spot on both speeds (its own noise, about 10 dB above the rest at 915 MHz), but USB 3 adds only 2-3 dB there, against 7-9 dB at the camera and on the cable.
2. Camera and cable differ by about 1-2 dB, which is inside the error of a hand-held whip. So this test cannot say whether the camera's board or the cable and its plug radiate. The spot that would separate them (the camera body on the side away from the plug) was not done.
3. Next, when the new cable and the ferrites arrive: the same walk plus the body spot, then the outdoor USB 2 / USB 3 / USB 2 test of 2.3e. A better cable and ferrites help only if the cable and plug are the source. If the body spot reads as loud as the plug, the camera itself radiates, and the remedy is distance or a shield between the camera and the antennas.

The TinySA Pi lost power at 10:44:40 when the kit was moved (the battery-bank lead). It rebooted and the logger was restarted at 10:47:36. The camera spot on USB 2 was taken after that.

### 2.3g The new camera cord alone does not fix USB 3 (2026-12-05)

Kevin fitted the new camera cord: Tripp Lite U428-006, USB 3.2 Gen 1 (5 Gbps), USB-A to USB-C, 6 ft, one piece. The camera's link is 5 Gbps, so a Gen 2 cord would add nothing. No ferrites on it. It rained, so the robot stood under the house, not at the usual spot: fewer satellites than in the open, but RTK float with corrections. Robot disarmed for every restart. The TinySA Pi was off the network, so there was no sniff walk and no body spot. Cap `SUPER` on the Pi only, under `.deploy_hold`; both restarts with Kevin's word; `HIGH` restored and the hold lifted at 13:25.

| Window (CST) | State | Satellites | Fix | Corrections |
|---|---|---|---|---|
| 12:38:39-12:43:40 | USB 2, new cord | 27 median (24-29) | float on 61 of 61 lines | 5 s old median, up to 26 s |
| 12:45:00-13:18:51 | USB 2, new cord (cap `SUPER`, link still USB 2) | 26 median (21-30) | float on 402 of 406 | 2 s old or less on 399 of 406 |
| 13:19:16-13:24:27 | **USB 3** (link up 13:19:13) | **16 median (13-25)** | **q1 on 60 of 63** | **none from 13:19:31** |
| 13:25:05-13:53:10 | USB 2 again (restart 13:24:44) | 24-27 | q1 on every line | none |
| 13:53:14 on | USB 2, nothing changed | 27-29 | float | 1 s old |

1. The new cord alone does not fix USB 3. The satellites went 25, 22, 20, 19 in the first 15 s and the corrections stopped 18 s after the link came up, the same picture as 2.3e and 2.3f.
2. The plug orientation at the camera picks the speed with the new cord too. With the cap at `SUPER` the camera first came up `USB HIGH (cap SUPER)` on `usb 3-1`. After Kevin turned the USB-C plug over (13:18:58) it reconnected by itself in 14 s as `USB SUPER (cap SUPER)` on `usb 4-1`. So this was never a fault of the old cord. The plug is now in the USB 3 orientation again, and only the cap keeps USB 2.
3. The new cord works on USB 2: after the swap (12:26:29) the camera reconnected by itself in 30 s, detections 15 fps, depth 14 fps, latency 0.2 s.
4. Not explained: back on USB 2 the satellites returned in 10 s, but the corrections stayed away for 28 min (after 2.3e and 2.3f they returned in seconds). They returned by themselves at 13:53:14 (q2, then float 3 s later, 1 s old), 34 min after they stopped. Nothing happened on the robot at that time: no restart, no USB event, not moved, disarmed. The Pi's USB 3 port was idle through those 28 min (`Link:RxDetect`, not connected), so the Pi sent no USB 3 signal. So either the rover's correction radio needed that long to recover from the USB 3 noise, or the link from the base dropped out by itself in the same half hour (thin under the house, first row of the table; rain). The two are not separated: the barn listener (`lora-listener`) and the TinySA Pi were both off the network. For the next A/B, have the listener up first.
Second run the same afternoon, in the open (the rain had stopped; Kevin parked the robot outside, disarmed). Same cord, no ferrites, no TinySA, the barn listener still off the network. Cap `SUPER` on the Pi only under `.deploy_hold`, both restarts with Kevin's word, `HIGH` restored and the hold lifted at 14:42. The plug was already in the USB 3 orientation, so the camera came up `USB SUPER (cap SUPER)` straight from the restart.

| Window (CST) | State | Satellites | Fix | Corrections |
|---|---|---|---|---|
| 14:30:30-14:36:31 | USB 2 | 32 median (30-32) | float on 73 of 73 lines | 2 s old or less on 73 of 73 |
| 14:37:02-14:42:08 | **USB 3** (link up 14:36:59) | **27 median (24-29)** | **q2 on 58 of 62** | **none from 14:37:22** |
| 14:42:40-14:44:25 | USB 2 again (restart 14:42:24) | 32 median (30-32) | float on 22 of 22 | 1 s old on every line |

5. In the open the satellites hold much better with the new cord: 32 to 27, against 36 to 16 (2.3e) and 29 to 14 (2.3f) with the old cord. Under the house the same cord lost 26 to 16; the signals there are weaker to begin with.
6. The corrections still stop: float to q2 at 14:37:22, 23 s after the link came up, and none for the rest of the 5 min. The receiver still tracked 27 satellites, so this points to the correction radio link, where USB 3 raises the floor at 915 MHz (2.3e finding 5, 2.3f), and not to lost satellites. 2.3e could not separate the two. The cord alone is still not a fix: without corrections there is no RTK.
7. Back on USB 2 the corrections were there on the first status line, 4 s after the camera came up, as in 2.3e and 2.3f. So the 28 min wait of finding 4 is not a property of the cord or of USB 3. It stays unexplained; the thin link under the house is the likely part.
8. A lead, not separated: twice today the corrections were patchy in the minutes after the robot was parked (12:38-12:43 and 14:25-14:30: 5 s old median, up to 25 s) and steady at 1 s after the next `wall-e` restart (12:44, 14:30). It can be the restart or only the minutes after a move.
9. Next: the target is now the 915 MHz correction link. Ferrites on the cord at both ends (they act on the cable's common-mode current in that band), the LoRa antenna farther from the camera and the cord, and the body spot of 2.3f with the TinySA. Then this A/B again in the open, with the barn listener up. Pass: the corrections keep coming on USB 3. If the body spot is as loud as the plug, the camera radiates and the remedy is distance or a shield, not the cord.

### 2.3h Ferrites on the new cord: USB 3 keeps the corrections (2026-12-08)

Kevin fitted clip-on ferrites to the Tripp Lite cord of 2.3g (type and exact position not recorded here). The cord was not unplugged, so the plug stayed in the USB 3 orientation. Robot parked in the open, then disarmed with the arm switch down for both restarts (Kevin's go). Cap `SUPER` on the Pi only under `.deploy_hold`; `HIGH` restored and the hold lifted at 10:50. The TinySA Pi and the barn listener were off the network.

| Window (CST) | State | Satellites | Fix | Corrections |
|---|---|---|---|---|
| 10:23:31-10:44:16 | USB 2 | 28 median (25-30) | **fixed** on 245 of 249 lines, float on 4 | 2 s old or less on 249 of 249 |
| 10:44:42-10:49:43 | **USB 3** (link up 10:44:38, `5000M`) | **27 median (25-28)** | **fixed on 61 of 61** | **2 s old or less on 60 of 61** (one 3 s) |
| 10:50:25-10:52:31 | USB 2 again (restart 10:50:05) | 28 median (27-29) | fixed on 26 of 26 | 1 s old on every line |

1. With the ferrites the corrections kept coming on USB 3 for the whole 5 min and the fix stayed RTK fixed. Without them (2.3g, same cord, same orientation, in the open) the corrections stopped 23 s after the link came up. This is the first pass of the A/B since the jam was found on 2026-11-05.
2. The satellites drop by about one on USB 3 (28 to 27), against 5 with the bare new cord and 14 to 20 with the old cord.
3. The camera ran normally on USB 3: detections and depth at 15 fps, latency 0.20 s, no reconnect.
4. Caveat: the base link was stronger today (RTK fixed before the switch, against float on 2026-12-05). The test does not rule out that a stronger link rode through the same noise. A control on the same day (ferrites off, same spot, USB 3) would separate the two. A pass here is also only 5 min parked: no drive and no long soak on USB 3 yet.
5. Kevin made USB 3 the default the same day (`max_usb_speed = "SUPER"`), without the longer run or the control. Keep the ferrites on the cord. Watch the first drives on USB 3 (satellites, fix, correction age); `"HIGH"` is the fallback.

**First soak and first drive on USB 3 (2026-12-08, 11:00-12:48).** The default deployed at 11:00:07 (`USB SUPER (cap SUPER)`). The robot stayed parked at the test spot until 12:37, then Kevin drove about 36 m on RC (up to 1.3 m/s, 6 s of full reverse) and about 24 m in a 27 s FOLLOW_ME run. Charger plug off from 11:00 to 12:33:39, and off again from arming at 12:37:04.

| Window (CST) | Fix | Satellites |
|---|---|---|
| 10:50:25-11:29:14 (USB 2 until 11:00, then USB 3) | fixed | 22-30 |
| 11:29:19-11:39:16 | float | 22-26 |
| 11:39:21-11:58:35 | fixed | 22-27 |
| 11:58:40-12:30:41 | float (one 10 s fixed spell) | 20-28 |
| 12:30:46-12:37:12 | fixed | 23-28 |
| 12:37:17-12:47:49 (drive from 12:37:02, parked again from 12:42:39) | float | 25-29 |

1. No sign of the jam. Corrections came every second all along: 1 s old on 1232 of 1273 status lines, never more than 4 s, also during the drive. The satellites stayed in the 20s; the jam took them to 16.
2. The fix went to float 12 s into the drive, at full speed, and had not come back 10 min after parking. Parked, it also went to float for 10 min and for 31 min. That is the same midday flicker as on USB 2 before the jam work (2.3a: the first midday fix came only on 2026-11-25), and the charger was off. Not proven: no USB 2 run at this spot and hour to compare.
3. The GPS heading aligner locked during the drive (12:37:09, offset -102.2°, fix 4).
4. Camera through the drive: detections 15 fps, depth 12-15 fps, latency 0.15-0.21 s, no reconnect, never stale.

**USB 2 at the post-drive spot (2026-12-08 14:34-15:14, Kevin's go).** The robot stayed parked where the drive ended (12:42:39), disarmed, arm switch down. On USB 3 it had been float there for 1 h 51 min. Then 40 min on USB 2 (`/home/pi/usbab.sh` under `.deploy_hold`: USB 2 until 3 min of fix or 40 min, then back to USB 3; it came back `USB SUPER (cap SUPER)` at 15:15:20 and the hold was lifted).

| Window (CST) | State | Fix | Satellites | Corrections 1 s old |
|---|---|---|---|---|
| 12:42:43-14:34:10 | USB 3 | float on every line | median 29 (25-32) | 1282 of 1333 (max 4 s) |
| 14:34:42-15:14:45 | USB 2 | **float on all 161 samples** | median 31 (27-34) | 160 of 161 (max 3 s) |

1. USB 2 got no fix either, so USB 3 does not explain the float. Not the spot: the drive ended 1.3 m from where it started (GPS, first row of the first arm log against the last of the second), facing another way. Before the drive the fix was RTK fixed for 54 of 95 min on USB 3; it was lost 12 s into the drive and not regained in 2.5 h on either USB setting. That matches the slow ambiguity resolution of 2.3a (every fix needed a long stationary wait) more than a USB effect.
2. USB 3 still costs a little: about 2 satellites (median 29 against 31) and slightly fewer 1 s corrections (96 % against 99 %). Too small to explain a lost fix on its own; consistent with the one satellite in the table above.
3. Not covered: fix acquisition has taken 17-65 min (2.3a), so 40 min of USB 2 is not a full acquisition test. The charger plug cycled (on 14:39-14:44 and from 15:09) with the charger not connected to the robot.

**Drive and park on USB 3 (2026-12-09 16:27-17:51).** Kevin drove on RC from 16:27 to 16:30 (`arm_20261209_162658.log`, `arm_20261209_163014.log`), then the robot stayed parked and armed in the open, charger not connected (BMS).

| Window (CST) | Fix | Satellites | Corrections |
|---|---|---|---|
| 16:26:58-16:29:19 (leaving the garage area) | DGPS (2) | median 15 (12-22) | age 0 s, station 3335 |
| 16:29:19-17:23:08 (drive to 16:30, then parked) | float | median 27 (20-30) | 3 s old or less |
| 17:23:13-17:50:48 (parked) | **fixed** | median 25 (23-28) | 3 s old or less |

1. Fixed after 53 min parked in float, at about sunset (17:22), and held for 27 min; the fixed position stayed within 8 cm. The same sunset timing as 2.3a, and an acquisition time inside the 17-65 min seen there.
2. Corrections came every 1-3 s through the float, so this is not the USB 3 jam (that stops the corrections).

**3 ft cord, no ferrites, then ferrites (2026-12-10).** Kevin replaced the 6 ft cord with a 3 ft Tripp Lite (same series as 2.3g). The camera reconnected by itself at 15:41:15 as `USB SUPER (cap SUPER)`, link `5000M`, 15 fps, latency 0.18 s. No ferrites. He drove it out of the garage (15:45:10-15:45:50) and parked it in the open, disarmed, not moved after that. No restart, no `.deploy_hold`: USB 3 is the default. At about 17:25 he clipped the ferrites on with the camera running (the camera range read 0-0.5 m from 17:24:54 to 17:25:34 while he was at it; no reconnect). The charger plug cycled (on 17:00-17:05 and 17:20-17:26) with the charger not connected to the robot.

| Window (CST) | State | Satellites | Fix | Corrections 2 s old or less |
|---|---|---|---|---|
| 15:46:00-16:39:59 | 3 ft cord, no ferrites (satellites still rising from the garage until about 15:50) | 11 to 28 | float on every line | every line |
| 16:40:00-17:24:50 | 3 ft cord, no ferrites | median 27 (23-29) | **fixed on 71 of 537** (16:56:28-17:01:59 and 17:05:15-17:05:40) | 536 of 537 (max 3 s) |
| 17:10:00-17:24:50 | 3 ft cord, no ferrites (last 15 min before) | median 27 (26-29) | float | 178 of 178 |
| 17:25:40-17:32:10 | **3 ft cord with ferrites** | median 28 (26-29) | float | 78 of 78 |

1. The 3 ft cord does not jam the corrections without ferrites: 1 h 39 min at USB 3 in the open with corrections on every status line, and an RTK fix for about 6 min. The bare 6 ft cord lost the corrections 23 s after the link came up (2.3g).
2. The ferrites made no visible difference on the 3 ft cord: 27 to 28 satellites, within the drift of the hour before (16:55-17:05 also reached 28-29 without them). The receiver reports no signal strength, so the satellite count is the only measure; 7 min with ferrites is short.
3. Not separated: the base link strength on the day (no same-day 6 ft control, the barn listener not checked). The fix was float for most of the run; its one spell came shortly before sunset, as on 12-09.
4. Kept the ferrites on anyway: they cost nothing.

**How long a fix holds (2026-12-06 to 12-10, from the `RTK GPS fix_quality` journal lines).** Every fixed spell in the open, with what ended it:

| Fixed from (CST) | Held | Ended by |
|---|---|---|
| 12-06 17:22:11, 17:23:41 | 1.2 min, 0.6 min | nothing seen |
| 12-08 10:23:49 | 65.5 min | nothing seen (camera range steady at 2.08 m, nobody near) |
| 12-08 11:39:17 | 19.3 min | nothing seen (same) |
| 12-08 11:59:54 | 0.1 min | nothing seen |
| 12-08 12:30:42 | 6.5 min | the drive: float 12 s after arming |
| 12-09 17:23:10 | 28.2 min | the drive: float 5 s after arming |
| 12-10 16:56:24 | 5.5 min | something within about 1 m of the robot at 17:01:29-17:01:34 (camera range 0.86 m, satellites 27 to 23 for one line); float 25 s later |
| 12-10 17:05:11 | 0.5 min | nothing seen |
| 12-10 17:33:56 | 3.6 min | the drive back in: float 20 s after arming |

1. Every drive this week lost the fix within 5-20 s, and no fix came back while moving. Parked, the fix also drops with nobody near, and a new one takes 17-70 min. Corrections were 1 s old through all of it, and HDOP stayed 0.4-0.8.
2. So the fix is marginal: the rover only just resolves the carrier-phase ambiguities, and a small disturbance (motion, a body shading the antenna, a changing reflection) breaks it. This points back at causes 1, 2 and 4 of section 3 (thin correction epochs, L1-only, the rover antenna without a ground plane), not at USB 3 or the correction link timing. The robot's logs cannot separate them; the short-baseline test (section 4) or the antenna on a metal plate at the handlebars can.

**Untouched morning in the open (2026-12-11, 09:39-13:19).** Kevin drove the robot out at 09:38:40 and parked it, disarmed; he chose to leave it alone (nobody within 1.2 m of the camera the whole time, checked live). 3 ft cord, USB 3, ferrites on, charger plug off. Corrections 1 s old throughout, 23-29 satellites, HDOP 0.5-0.7.

| Window (CST) | Fixed | Spells |
|---|---|---|
| 09:39:34-09:50:29 | 0 % | float 11 min from parking (the fastest first fix this week) |
| 09:50-10:30 | 73 % | fixed 10.7, 17.4 and 7.9 min; losses back in 10 s to 2.3 min |
| 10:30-11:30 | 78 % | fixed up to 36.5 min (10:37:23-11:13:52); losses back in 2-5 min |
| 11:30-12:30 | 3 % | flapping at 11:32, fixed 1.3 min at 11:44:51, float from 11:46:07 |
| 12:30-13:19:33 | 0 % | float until Kevin armed at 13:19:33 (93 min in all) |

1. The fix drops with nobody near and nothing changing on the robot (10:21:41: camera range steady at 2.70 m, satellites 26-27).
2. A strong time-of-day effect at a fixed spot and a fixed robot state: good in the morning, gone from about 11:30. On 2026-12-08 (another spot) the fix was also good until 11:29 and flickered after; the fixes of 12-09 and 12-10 came near sunset. Midday float with good mornings and evenings is the pattern of 2.2 and 2.3a.
3. Not PV: the house battery was full from 10:00 and PV followed the load. PV was highest (up to 2 kW) from 09:45 to 10:30, while the fix was good, and from 11:30 it cycled 60-530 W exactly as it had from 11:00 to 11:30, while the fix was still good. Same rejection as 2.3a.
4. What changes at a fixed spot with the time of day is the sky: which satellites are up and how their signals reflect off the house and the robot. If the rover needs the satellites that also send the second band (L5/E5a; cause 2 of section 3), a midday shortage of them would do this. Test: the same spot at the same hours on another day. A GPS sky repeats about 4 min earlier each day, so if the bad window moves with it, the cause is the sky (geometry or multipath), not the robot or the base.

**Afternoon: near the base, then the antenna off the robot (2026-12-11, 13:19-18:38).** Same robot, cord and settings as the morning; disarmed except the moves; charger off.

| Window (CST) | Setup | Fix | Satellites |
|---|---|---|---|
| 13:34-15:19 | morning spot (3 m from it), antenna on the robot | float to 15:19:09 (float since 11:46, 3 h 33 min) | 26-31 |
| 15:19-15:32 | same | fixed, drops of 1-34 s | 26-28 |
| 15:32:07-15:34:42 | drive to the base: parked 87 m east of the morning spot (bearing 100°), the base is about 90 m from the yard | float 12 s after arming | |
| 15:34:42-16:20:30 | near the base, antenna on the robot | first fix 15:50:10 (15.5 min), held 4.3 min, float from 15:54:29 | 29-31 |
| 16:21:50-17:06:43 | near the base, **antenna off the robot** on Kevin's utility bed, sitting on wood and fiberglass (no metal) | first fix 16:35:48 (14 min), one 13 s drop, then **fixed 30 min without a drop** | 32-37 (median 35) |
| 17:06:48-18:37:51 | same spot, **antenna on a metal plate** (size not recorded) | 5 s drop as the plate went on, then **fixed on 1090 of 1090 lines (91 min)** | 27-33, setting after sunset |

Corrections were 2 s old or less on every line. Nobody was near the robot during the antenna runs; someone unknown stood at it at the morning spot at 14:48-14:54 (float before and after).

1. Off the robot the fix held 30 min, then 91 min on the plate; on the robot at the same spot 40 min earlier it held 4.3 min. The antenna saw 4-6 more satellites as soon as it left the robot (29-31 to 32-37). So the robot as an antenna mount is a large part of the fragile fix (cause 4 of section 3): its body shading and reflecting signals, its own noise, or both.
2. Caveat: the off-robot runs fell in the evening window, which is good anyway (the fix came back by itself at the morning spot at 15:19). The 4.3 min on the robot was also inside that window, 15:50-15:54, so the comparison mostly holds, but a same-hour repeat would settle it.
3. The first fix took about as long off the robot (14 min) as on it (15.5 min). Getting the first fix is slow either way; holding it is what the robot spoils.
4. Near the base with the antenna on the robot it was no better than the yard (4.3 min against 2-36 min that morning), so the 90 m distance and the radio link are not the limit.
5. Plate against bare wood: both held without a real drop, so this evening cannot separate them.
6. Next: mount the antenna high on the robot (the handlebars, Kevin's 2026-11-10 idea) on a metal plate, with the cord and the Pi below the plate, and repeat a parked hold test and a short drive. If it holds like today's off-robot runs, that is the fix; if not, the robot's noise (not its shape) is the suspect.

**Drive back in with the antenna on the plate, on top of the robot (2026-12-11 18:46-18:48).** Kevin put the plate with the antenna on top of the robot and drove from the base spot back to the garage on RC.

| Time (CST) | Fix | Notes |
|---|---|---|
| 18:46:38-18:48:01 | **fixed through the drive** | 72 m at up to 1.4 m/s, with stops; 30 satellites |
| 18:48:01 | float | near the end of the drive, by the buildings; parked 18:48:43 |
| 18:50:56 | DGPS, no corrections | in the garage, 16 s after the charger plug came on (18:50:40) |

1. The first drive this week that kept the fix: 83 s and 72 m. With the antenna in its usual place every drive lost it within 5-20 s (12-08 12:37, 12-09 17:51, 12-10 17:37, 12-11 15:32). Two of those were in the evening window too, so the time of day does not explain it.
2. With the off-robot runs above, this makes the antenna mount the main lever: higher, on a plate, clear of the robot. Build it at the handlebars (or on top) with a plate under the antenna and the cord and Pi below it.
3. The corrections stopped in the garage 16 s after the charger came on: the charger's 915 MHz noise of 2.3d, inside the garage where the link is thin (2.3c). Expected; no fix is needed there.

**GSV logging live; first per-satellite data (2026-12-11 and 12-12).** `gsv_logging_enabled = True` deployed (`4594bf1`). From the Pi logs:

- 2026-12-11 19:00:18, first open: register 92 read `0x00`, the exit read back `0x03` (confirmed), `bad: 0`, `sig_ids: True`. Bus work about 370-395 ms per read.
- 2026-12-12 09:09-11:11 CST, parked under a wooden deck and a black tarp (rain), about 6 m out from the garage charger spot, antenna on the metal plate raised to about handlebar height (Kevin; corrected 12-12, first written as "antenna in its usual place"): `fix=5` (float), `diff_age=1.0s`, 611 GSV epochs.

1. The rover tracks every dual-band signal: GPS L1 + L5, Galileo E1 + E5a, BeiDou B1I + B2a, and GLONASS L1. Median 12 dual-band satellites above 15°. Peaks under the deck: 49 dB-Hz B1I, 42 dB-Hz B2a, 43 dB-Hz L1, 40 dB-Hz L5 (open-sky values with the plate are in the next note). So the LNA is alive, and there is no severe broadband GNSS jamming at the rover.
2. The azimuth/elevation map shows a sharp shadow below about 72° elevation across NW-N-NE (azimuth about 290°-60°). GPS 4 and GAL 3 stayed at 14-26 dB-Hz until they cleared 72°. BDS 36 fell from 44-49 dB-Hz in the west to 13-21 dB-Hz in the north and north-east.
3. Result: a median of only 2 dual-band satellites at 35 dB-Hz or more per epoch (median 0 at 40 dB-Hz or more), although 28-30 satellites were used and HDOP was 0.83. The position solution has plenty of satellites; the carrier-phase fix has too few strong dual-band ones. The shadow is the deck and tarp overhead (and the house), not the robot: in the open at noon the same mount fixed within a minute (next note). `tools/analyze_gsv.py` prints these tables from `logs/gsv_*.jsonl`.

**Raised plate at handlebar height: under a deck, then in the open at midday; plate off and on (2026-12-12, 09:08-12:22).** Kevin raised the metal plate of 12-11 with the antenna on it above the robot, at about the height of the planned handlebar mount. Rain, so the morning was under cover. Disarmed except the moves; charger unplugged.

| Time (CST) | Where / antenna | Fix | Satellites |
|---|---|---|---|
| 09:09:27-11:50:38 | under a wooden deck and a black tarp, about 6 m out from the garage charger spot; raised plate | float for 2 h 41 min, never fixed; corrections 1 s throughout | 23-32 |
| 11:51:25 | moved about 15 m west, to within 2 m of the 12-11 morning spot (open) | first fix 11:51:58, about 30 s after parking (not a cold start: 2.7 h of corrections under the deck before) | 33 |
| 11:51:58-12:05:41 | open, raised plate | fixed on every line for 13.7 min, until the plate came off | 33-36 |
| 12:05:41-about 12:16 | open, plate removed, antenna in the same place | float 6.1 min, fixed 12:11:49, two short drops, fixed again 12:13:15 | 36-37 |
| about 12:16 | plate back on | no drop; fixed from 12:13:15 to at least 12:21:38 | 36 |

Signal strength, median change per satellite and band (the same satellites minutes apart, `logs/gsv_20261212.jsonl`):

| Elevation | Plate to no plate | No plate to plate again | Plate vs plate again | Signals |
|---|---|---|---|---|
| below 20° | -2.0 dB | +5.0 dB | +3.0 dB | 19-20 |
| 20-45° | -5.0 dB | +4.8 dB | 0.0 dB | 24 |
| 45° and up | -4.0 dB | +4.5 dB | -1.0 dB | 20 |

With the plate in the open, satellites at 45° or higher read (median, max): L1 48/51, L5 50/52, E1 45/49, E5a 48/51, B1I 44/49, B2a 48/51 dB-Hz.

1. The plate adds 4-5 dB to every satellite above 20°, and the loss comes back when the plate goes back on, so it is the plate and not the sky. Without it the fix took 6 min to return and dropped twice in the first minute. The antenna needs a ground plane: the handlebar mount must have a metal plate under the antenna.
2. With the plate the rover antenna gives 48-50 dB-Hz overhead, a healthy antenna. A new rover antenna is not needed (Kevin asked, 12-12).
3. It fixed at noon at the spot where the usual mount stayed float from 11:30 to 15:19 on 12-11 (12-08 also turned bad at 11:29). That argues against the sky explanation of the 12-11 morning note (item 4): the mount was the cause there too.
4. Under the deck and tarp it never fixed in 2 h 41 min. Wet wood and a tarp overhead cost too much signal; do not test there.
5. Still open: the slow first fix from a cold start in the open (11-15 min on 12-11), and the base end (tap on P1, 2.6), which matters only if the mount does not fix the fix.
6. Next: build the handlebar mount with a metal plate (this size or bigger) under the antenna and the cord and Pi below it; then a parked hold over a whole day and a drive.

Plate size (Kevin): 7 × 11.5 in (18 × 29 cm), antenna in the middle.

**Afternoon, same spot (2026-12-12, 12:13-14:16).** Nobody touched the robot between the changes.

| Time (CST) | Antenna | Fix |
|---|---|---|
| 12:13:15-13:13:51 | raised plate on the robot | fixed |
| 13:13:51 | plate taken off, antenna still raised on the robot | 6 s float, fixed again 13:13:57 |
| 13:14-13:58 | no plate | fixed the whole time |
| about 13:59 | antenna on the plate, moved about 2 m from the robot, 24 in (0.6 m) off the ground | fixed, no drop |

Fixed from 12:13:15 to at least 14:16 (2 h at midday) with one 6 s drop.

| Signal change, same satellites | below 20° | 20-45° | 45° and up |
|---|---|---|---|
| Plate off at 13:14 (5 min before vs 5 min after) | -3.5 dB | -4.3 dB | -5.0 dB |
| No plate to off the robot on the plate at 13:59 | +1.8 dB | +5.8 dB | +5.5 dB |
| On the robot with plate (12:45-13:13) vs off the robot with plate (14:00-14:16) | -3.8 dB | +1.3 dB | +2.0 dB |

1. The plate's 4-5 dB showed a second time. This time the fix held without the plate for 44 min: untouched, the noon margin was enough. The first plate-off (12:05) lost the fix while the antenna was handled.
2. Off the robot on the plate, satellites above 20° are 1-2 dB stronger than on the robot with the raised plate. The robot still costs a little, much less than the missing plate. Low satellites read about 4 dB weaker at 0.6 m, which is lower than the handlebar height, but that comparison spans an hour, so the sky changed too.
3. So the raised plate on the robot gets most of the gain; height helps the low satellites.

### 2.4 Listener results (2026-11-12)

The receive-only listener of option 2 is built: Heltec WiFi LoRa 32 V3,
firmware in `~/Documents/walle/heltec_lora_listener/` (outside this
repository). It runs on the outdoor Wi-Fi near the barn as
`lora-listener.local` (192.168.84.115), with a network console on port 23
and over-the-air updates. At boot it logs a 10 s summary of the base's
bursts.

Results:

1. The base is on the air. It sends a group of 9-10 short LoRa packets
   once per second (fixed 33.3 ms slots, about 263 ms per group), centred
   near 915.01 MHz. The level is about -68 dBm at the house and about
   -40 dBm near the barn (SNR about +9 dB). The listener hears this every
   second.
2. Radio settings: LoRa, SF5, 500 kHz, sync word 0x12, explicit header,
   CRC on. The packets decode with a valid LoRa CRC.
3. The payload is not plain RTCM3; the kit's own framing hides it. We do
   not try to read the payload. Ask DFRobot for the RTCM message set if it
   is needed (cause 2 in section 3).
4. The robot's logs agree: every drive of 2026-11-06 to 2026-11-08 shows
   reference station 3335 and a differential age of 1.0 s while
   corrections arrive. But corrections were missing for long stretches:
   87 % of the rows on 2026-11-07 evening, and 100 % while the robot is in
   the garage (2026-11-11 and 2026-11-12).

Conclusion: the base and its radio work. The weak point is reception at
the robot. Next checks: the rover's LoRa antenna (connected, vertical,
clear of the chassis and the battery), and a reception map. Carry the
listener (or log it next to the robot) where the robot drives, and
compare its burst count with the robot's differential age at the same
time. Bursts at the listener with a dead differential age at the robot
means the rover's antenna or radio.

A firmware defect in the first listener build hid all packets for a few
hours: the receive loop restarted the radio on every interrupt,
including "preamble detected". Version 1.2.0 raises the interrupt line
only for reception outcomes.

### 2.5 DFRobot answers (email of 2026-11-18)

Gmail thread `1a1d308576f000ad`. DFRobot technical support answered the
five questions of 2026-11-12:

1. A rover from a second KIT0198-US hears this base and can serve as a
   monitor; one base serves several rovers. The LoRa packet format and a
   way for a third-party receiver to get the RTCM: not public, escalated,
   they will follow up.
2. Base and rover are both L1/L5 (already in section 1). The RTCM message
   set, its rate, and whether L5/E5a observations are sent: not public,
   escalated. Cause 2 in section 3 stays open.
3. No configuration port is listed on the base. Whether the message set
   and survey-in or fixed position can be set: not public, escalated.
4. LoRa RSSI/SNR is not available over I2C or UART and is not planned.
   Use the differential age and the fix quality (the robot logs both).
   Closed: the listener stays the only RSSI source.
5. Range up to 1.5 km in the open. No antenna guidance beyond upright and
   clear of metal.

### 2.6 Inside the boards (DFRobot schematics, read 2026-11-19)

Sources: rover TEL0171 V1.0 (2024-05-09),
`https://img.dfrobot.com.cn/wiki/5ea64bf6cf1d8c7738ad2881/87f50e19ace99aae86a93d8d35a0f130.pdf`;
base TEL0169 V1.0 (2024-08-22), in the EU kit's zip
`https://dfimg.dfrobot.com/wiki/21144/KIT0198-EU_gnss-rtk-high-precision-rositioning-kit_schematics_v1.zip`
(also in `~/Downloads`). The LoRa radio is not on either board: it is a
separate module on a 4- or 6-pin connector, so the base board is probably
the same in the US kit. Confirm when the case is open.

Base (TEL0169): U1 Quectel LC29H(BS), U3 CS32L010 microcontroller (ChipSea),
U2 JW3651 buck to 3.3 V, USB-C and a 5-10 V input. The GNSS module's UART1
output (TXD1, pin 20) goes straight to the radio connector P3 and, through
R2 (0 ohm), to a 4-pin header **P1: 1 TX, 2 RX, 3 GND, 4 3V3**. P1 pin 2
carries the base's RTCM as it leaves the LC29H, before the radio module
frames it. P1 pin 1 reaches the LC29H's RXD1 through diode D1, in parallel
with the microcontroller (diode-AND, R9 pull-up). Test points: T4 1PPS,
T5 GNSS RESET_N, T2/T3 microcontroller SWD, T6 its reset. So the base does
have a data port inside the case; the "no data port" statements of
2026-11-08 meant the outside of the case.

A listen-only tap on P1 pin 2 and pin 3 gives the message set, the rate,
the L5/E5a content and the 1005 coordinate (questions 2 and 3 above)
without DFRobot. 3.3 V logic: use a 3.3 V adapter or an ESP32, never a 5 V
adapter, and do not power anything from P1 pin 4. The baud rate is not on
the schematic (the rover's radio link runs at 19,200, register 94). Writing
`$PQTMCFGSVIN` through pin 1 is possible, but the microcontroller may
configure the LC29H again at each boot; test whether a setting persists.
Opening the base restarts it and its survey-in, which shifts RTK
coordinates recorded before (waypoints).

Rover (TEL0171): U1 Quectel LC29H(DA), U2 APM32F103C8T6 microcontroller
(Geehy; the I2C co-processor at 0x20), U3 HM6245 3.3 V regulator, U4
RS2227 switch between UART and I2C (SW1), Q4/Q5 2N7002 shifters to the
Gravity port P3. The radio module plugs into **P1 "LoRa/4G": 1 TX, 2 RX,
3 GND, 4 3V3**, which goes to the microcontroller's USART2, not to the
GNSS module. The microcontroller relays the corrections on USART1 (PA9)
through diode D2 into the LC29H's RXD1 (pin 21, R19 pull-up). The LC29H's
TXD1 (pin 20) returns the full NMEA to PA10. No header is on these two
lines: tap at D2/R19 (the corrections the LC29H actually receives) and at
pin 20 (all NMEA, including GSV for C/N0). Test points: T2 1PPS,
T3 GNSS RESET_N, T8/T11 SWD, T4 the microcontroller's reset.

The test is faster and more certain with per-satellite carrier-to-noise density (C/N0) in the log, which the rover driver does not read yet (GSV sentences, possibly in `get_all_gnss()`, register 91). With C/N0, compare the midday value with the value near sunset, and compare satellites near the sun with satellites far from it (solar radio noise).

## 3. Ranked causes

1. HIGH. Incomplete correction epochs on the air. RTCM 1005 is about 20 bytes and keeps the differential age at 1 s by itself, while the MSM observation blocks (about 900 B/s for four constellations at MSM4) are truncated or dropped by a LoRa air rate set for range, not throughput (the LLCC68 goes down to 1.76 kb/s). Confirm with the short-baseline test (section 4) and by decoding the RTCM stream at the base output. Fix: raise the air rate (Emlid recommends about 9 kb/s for RTK), and cut the payload to GPS + Galileo, L1 + L5/E5a, MSM4 at 0.5–1 Hz, station coordinates at 0.1 Hz.
2. HIGH. L1-only intersection. GLONASS has no L5. If the base sends only L1/E1/B1I observations, or an antenna at either end is an L1-only patch, the rover resolves ambiguities on one frequency, which commonly ends in permanent float. 30+ satellites used is what four-constellation L1 tracking looks like. Confirm with per-satellite signal ids (GSV) from the full NMEA buffer or a UART tap; fix with L1/L5 antennas at both ends and an L5/E5a MSM set.
3. MEDIUM. Base coordinate not frozen. The LC29HBS default survey-in is 43,200 epochs (12 hours) and the base transmits while it surveys. CORRECTION from the Grok cross-check: a running mean moves the coordinate by about 0.3 mm per epoch after two hours, which cannot block a fix by itself; a frozen but wrong coordinate still gives quality 4. The only way this blocks a fix is an engine that restarts on each coordinate change. The fix is the same and takes five minutes at the base UART: freeze the coordinate (`$PQTMCFGSVIN` with a fixed position, or a 300-epoch survey-in that then locks). Do not wait 12 hours.
4. MEDIUM. Rover carrier-phase quality: GNSS antenna without a ground plane, multipath from the robot, broadband noise from the Pi, the VESCs and the BMS radio in the same enclosure. Satellite count and HDOP cannot show this. Confirm with the short-baseline test with the compute powered down.
5. MEDIUM. Base antenna sky view and multipath (metal roof, eaves). Confirm with the base's own NMEA on its UART and a sky photo.
6. LOW. Message set gaps (no 1230 with GLONASS MSM; infrequent 1005), MSM7 versus MSM4, receiver mode, or firmware. Confirm by decoding the RTCM stream.
7. RULED OUT. Driver decode (the raw GGA agrees with register 19). Packet loss at the parking spot (119/120 epochs on time). USB 3 interference (the OAK runs at USB 2). CORRECTION 2026-11-06: at USB 3 the OAK does jam the RTK GPS (10 to 11 satellites and no RTK, against 32 to 34 with float at USB 2). The OAK is capped at USB 2 since then. Re-tested 2026-11-26 with a TinySA (2.3e): the same loss within 20 s, and a +12 dB hump over 900-975 MHz on the correction channel.

The gates stay as they are: `WaypointNavConfig.min_rtk_quality = 4` and the aligner's `== 4` check are correct. Float is decimetre-to-metre accuracy and must not establish heading lock. Consequence: the GPS heading aligner has never locked, so the robot has run on gyro-only heading with no north reference since at least July. CORRECTION: the aligner has locked since then, first in the evening of 2026-09-19, when a waypoint run also succeeded. The heading is gyro-only whenever RTK is not fixed.

## 4. Decisive test: short baseline

WARNING: This test moves the robot. Kevin does it, and says when he starts.

1. Look at the rover LED. A 1 Hz blink confirms state 5 from the module itself.
2. Carry or drive the robot to within 5–10 m of the base antenna, with clear sky at both ends. If possible, power down the Pi, the OAK and the VESCs, or lift the GNSS antenna onto a metal disc away from the robot.
3. Wait 15 minutes. Watch the LED (or the dashboard `gps_fix`).
4. Result A: fixed near the base, float at the parking spot → baseline, link margin or robot noise. Raise the LoRa air rate; check the LoRa antennas; move the GNSS antenna onto a ground plane.
5. Result B: still float near the base → base configuration, base antenna, or the message set. Go to section 5.

## 5. Base-station checklist

1. Power LED on? When was it last power-cycled? Has it ever run for hours without interruption?
2. Photograph the sky from the antenna position. Note metal within 2 m, the roof, the eaves, and whether the antenna sits on a ground plane.
3. Confirm both LoRa antennas are screwed on, vertical, and clear of metal. Confirm both radios are the 915 MHz US variant.
4. Get a USB-TTL adapter on the base UART (LC29HBS). CAUTION: the port is header P1 inside the case (section 2.6: pin 2 is the LC29H's output, pin 3 GND, 3.3 V logic); this step needs the case open. Do it on a bench, never on the roof. Read `$PQTMVERNO` (firmware) and `$PQTMCFGSVIN,R` (survey-in mode and stored position). Log the transmitted 1005/1006 coordinate for several minutes: frozen or moving?
5. Freeze the coordinate: `$PQTMCFGSVIN,W,1,300,15,0,0,0` (300-epoch survey-in, then lock) or a fixed position. Save and power-cycle to confirm it persists.
6. Decode the RTCM stream (RTKLIB `str2str`, `pyrtcm`): list every message number and rate. Required: 1005 or 1006; MSM for each constellation in use; 1230 if GLONASS MSM is sent.
7. Size the stream against the radio: measure bytes per second; read the spreading factor, bandwidth and air rate at both ends; they must match, and the air rate must exceed the payload with margin.
8. Make it permanent: bolt the antenna, record the coordinate, give the base an always-on supply, and stop power-cycling it.
9. Rover side: put the GNSS antenna on a 100 mm metal ground plane, as far from the USB run, the VESCs and the Pi as the harness allows.

## 6. Software changes (in progress, branch fable-follow-fixes)

- Log every fix-quality transition at WARNING with UTC, satellites, HDOP, differential age and station id.
- Parse UTC and geoid separation from the bytes already read; read course and speed over ground from the RMC sentence (registers 83/84) and log them; do not feed them into control yet. DONE: the items are in `main`. `cog_deg` and `sog_mps` feed `GpsHeadingAligner.update_cog()` in `pi_app/control/controller.py`.
- Publish low-quality epochs instead of discarding them, so a fix loss is visible.
- Poll at 5 Hz and dedupe on the UTC second (the 1 Hz poll aliases against the 1 Hz output).
- Verify the LoRa-mode register instead of writing it blind; log at WARNING.
- Health counters and bus reopen on repeated I2C errors.

## 7. Sources

- DFRobot wiki KIT0198: https://wiki.dfrobot.com/kit0198-eu/ and https://wiki.dfrobot.com/GNSS_RTK_High_Precision_Positioning_Kit_SKU_KIT0198_EN
- DFRobot product page (US 915 MHz): https://www.dfrobot.com/product-2970.html
- Vendor library: https://github.com/DFRobot/DFRobot_RTK_LoRa
- Quectel forum, LC29HBS float to fixed: https://forums.quectel.com/t/float-rtk-mode-to-fixed-rtk-using-lc29hbs-and-lc29hda/37451
- RTCM MSM bandwidth reference: https://www.kalmixtech.com/blogs/blog/an002-rtcm-3-frame-structure-msm-reference

## Appendix: Technical Names

DFRobot, KIT0198, Gravity, Quectel, LC29HDA, LC29HBS, Semtech, LLCC68, LoRa, RTCM, MSM4, MSM7, RTK, GNSS, GPS, GLONASS, Galileo, BDS, QZSS, L1, L5, E1, E5a, B1I, B2a, HDOP, NMEA, `$GNGGA`, `$GNRMC`, `$GNVTG`, GSV, `$PQTMCFGSVIN`, `$PQTMVERNO`, RTKLIB, `str2str`, `pyrtcm`, Emlid, I2C, UART, USB-TTL, USB 2, USB 3, OAK-D Lite, VESC, BMS, Pi, `rtk_gps.py`, `min_rtk_quality`, survey-in, ground plane, Kevin, Grok.
