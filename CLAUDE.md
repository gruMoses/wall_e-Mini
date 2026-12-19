# WALL-E Mini — Codebase Guide

WALL-E is a real robot that can injure a person. The safety rules below are the point of this file.

## Safety

### Ask before the wheels can move (Kevin, 2026-11-14)
- Before any command that can spin the wheels, ask Kevin whether the wheels are blocked, and wait for his answer.
- This covers drive forward or back, a turn, any VESC command, engaging follow-me, and any test with wheel movement.
- Ask every time, even if he said so earlier in the session.
- Reason: the robot can drive over a person or through the garage door. Kevin has been hurt or nearly hurt before.

### Deploys and services
- A push to `main` reaches the robot within 5 minutes and restarts `wall-e` (not for `docs/` and root `*.md`). While the robot is disarmed, push without asking, also when Kevin is in the field, and tell him afterwards (Kevin, 2026-12-15). Reviews and the rules that need his word still apply.
- Stopping or killing a service on the robot needs Kevin's go-ahead in the same turn.

### Safety principle (Kevin, 2026-09-27) — apply to every motion change
- Human input can carry a little extra risk. Autonomous input must not cause human harm.
- MANUAL (RC sticks or phone): the operator stops the robot by letting go of the stick.
- FOLLOW_ME and WAYPOINT_NAV: the operator must take the remote out of a pocket and disarm, which takes much longer.
- So a MANUAL relaxation is acceptable (the creep floor, the MANUAL obstacle curve for netting over the lens). FOLLOW_ME and WAYPOINT_NAV keep every protection.
- The person/animal hard stop (0.8 m, `safety_stop_radius_m`) is absolute in every mode.
- The 0.8 m stop zeroes the forward part only; a pivot in place passes, in FOLLOW_ME too (Kevin judged it fine, 2026-11-08). Do not freeze the pivot during the stop without his word.
- Kevin removed the person/animal cap on the MANUAL obstacle curve (2026-09-27): it switched off the netting relief whenever the camera saw him but could not range him through the mesh. Do not add it back without his word.

### Person stop hold (2026-11-10, `pi_app/control/person_stop_hold.py`)
- In FOLLOW_ME and WAYPOINT_NAV the 0.8 m stop has memory: after a trigger, forward stays at zero until the same object is seen beyond 1.0 m (3 polls, then 5 polls of evidence). The corridor is never release evidence.
- Object lost for more than 0.6 s, or a second person/animal close: the hold becomes operator-only (arm switch off, FOLLOW_ME off and on, or stop and GO on the waypoint page).
- Since 2026-11-28 (Kevin; Grok 40778791, 397260b7; Opus review): one close person split by YOLO into two side-by-side full-height boxes is one object (no range, never seen-beyond, at most 2 merge polls per hold). A release on a person seen far away, or on time, was rejected: the camera cannot see low bodies within ~1.3 m or the front corners.
- The walk-up re-chain (`person_stop_hold_walkup_rechain`) stays False: a child moved to a front corner, or Kevin down in front with a helper at the nose, would be released. Do not turn it on without Kevin's word and a new independent review by a second model.
- A hold active at a change to MANUAL stays until the sticks are at neutral for 0.25 s. MANUAL engages no new hold (`person_stop_hold_in_manual = False`).
- Do not set `person_stop_hold_in_manual` to True, and do not add a timer release or a corridor release, without Kevin's word AND an independent safety review by a second model (Grok). Five reviews were needed (`docs/status_audit_2026-11-10.md` §9.4).
- Field-seen: 2026-11-24 (engaged on a carry-in and on a trigger, released on `seen_beyond` after 1 s and 3 s) and 2026-11-28 (split-merge holds). Still open: the supervised edge-case test (the operator-only state, a hold carried into MANUAL); Kevin starts it.

### Open safety items
- The pack-low motor cutoff is `voltage_shutdown_threshold_v = 44.0` in `config.py` and on the robot (the old 39.0 V was below the 40.0 V BMS trip and could never fire). Closed in code (`docs/status_audit_2026-11-25.md`); a real trip, the limp and the autonomous stop are not seen yet.
- The camera start hold's release is fixed in code (`3caa823`, `fd0a120`) but not yet seen on the stand with a held reverse stick and a held pivot.
- Blind depth (verified 2026-12-17, `logs/arm_20261217_171841.log`): at a gate at dusk `obstacle.depth_valid_pct` was 0.0-0.5 for 2 s (17:19:34-36) at 15 fps; a rejected corridor reads "clear", so the obstacle scale stayed 1.0. The blind-depth floor is on the robot since 2026-12-17 22:00 (`7727003`, Grok SHIP on the last pass): after 0.5 s blind the autonomous modes CRAWL (forward capped at 13 bytes, about 0.13 m/s; a crawl, not a stop, by Kevin's decision 2026-12-17), GATE_PASS aborts, MANUAL unchanged (`docs/blind_depth_floor.md`). Not yet seen on the real robot: cover the lens in FOLLOW_ME on the stand.
- The IMU-stall watchdog is not verified on a real stall. The new Arduino RC sketch (CRC-8 + 6-ch 100 ms no-signal timeout) was flashed and bench-verified on 2026-12-12 and reflashed on 2026-12-15: the 12-12 version read pulses up to 50 µs short and twitched the motors (107 times a minute at rest, now 0). Keep one `micros()` per interrupt for all channels, never one handler per channel; still open on the stand: physical lead-pull / USB-pull checks (`docs/rc_arduino_gps_wiring.md` §9.1 steps 5–8).

## Do not (each has cost a drive or nearly hurt someone)
- `gps_heading_align.displacement_lock_enabled` stays False. On 2026-12-12 15:39:17 the 0.8 m displacement lock froze a -102.3° offset (57.3° off) after a reverse and turn; 6-epoch Doppler COG is the default lock. Do not turn the displacement path back on without Kevin's word.
- IMU sign: if steering turns the wrong way, fix the sign at the reader and re-chalk. Never add a second inversion downstream (two compensating inversions made the D-term anti-damping, fixed 2026-09-19).
- `OakDetectionConfig.camera_fps = 15.0` is load-bearing. Never remove it without re-measuring `oak.det_latency_s` (latency was 0.80 s at 8 fps, 2026-09-20).
- Arms-up twitch latch (`POST /api/arms_up/twitch_test`): do not reuse it for the continuous back-up feature; that needs its own latch and its own independent safety review by a second model (Grok) (2026-09-22).
- Gate pass: never let the robot decide by itself that something at mast height (above 1.20 m) is only sky. Some gates have a wire there that neither stereo nor colour sees (Kevin, 2026-12-15). Only the operator's "NO WIRE ABOVE" start does that, for one pass; WATCH and routes never (`docs/gate_pass_design.md` 00a).
- Trail follow stays off (`trail_follow_enabled = False`, Kevin 2026-11-10). Do not turn it on before the field checks in `tools/odometry_analysis/README.md`, an independent safety review by a second model (Grok), and Kevin's approval.
- Do not propose again a ramp on the first command after re-arm (`snap_first_command`) or a charger latch / "charger unplugged" button. Kevin ruled both out on 2026-11-10.
- Netting mute is explicit only (phone button, armed, MANUAL, netting already in view). Do not add an automatic engage on depth + odometry: a missed close person, wheel slip or a pushed object passes the same test (2026-10-08). The 0.8 m stop and stale depth are never muted.
- Camera restarts (2026-12-15): `Pipeline.start()` in depthai 3.6.1 freezes every Python thread for about 0.8 s, sticks included. Keep the stop-first hold (`pi_app/control/camera_start_hold.py`). Never call depthai's device search (`getAllAvailableDevices`) while driving: 0.5 s freeze, read sysfs. Never use `Pipeline.run()`: it spins for the whole session. The hold must end in the control loop, with one neutral tick after the freeze, and the slew limiter's step away from neutral counts at most 0.1 s of a late tick: ended in the camera thread, the first tick after the freeze passed a held stick in one step (2026-12-17).
- Do not gate the OAK reader on `OakDepthReader.detect()` at startup again. With no reader, a camera absent at boot left MANUAL at full speed with no person stop; now the reader waits for it (`pi_app/app/oak_startup.py`), so MANUAL gets the stale-depth floor and FOLLOW_ME / WAYPOINT_NAV are refused until it connects (Kevin, 2026-11-25). Keep the first-packet gate too: MANUAL stays on that floor from each OAK session start (boot or reconnect) until the session's first detection packet, because fresh depth comes first and the stop tier has no live detections yet (`detections_unseen`, Grok 2026-11-25).
- Do not let MANUAL run above the stale floor on depth alone while person detections are stale (older than `vision_stale_s`, sequence stuck, or the freshness getter failing); the depth corridor and the frozen last list keep working under it (`Controller._detections_floor_reason`, Kevin, 2026-11-25).
- The `/drive` E-STOP latch must reach the controller (`set_operator_estop_getter`, read every tick by `_leave_autonomy_on_operator_estop`). In FOLLOW_ME / WAYPOINT_NAV the controller ignores the phone's override bytes, so before 2026-11-28 the phone E-STOP stopped neither. A one-shot stop on the press was not enough: a start that raced it ran on under the latch (Grok 7b62a761).
- Keep `_ramp_after_phone_override_ends` before `update_safety`: when the phone's last neutral goes stale, a held RC stick must ramp, not snap (Grok 9176eb9e); the ordering is what leaves the first command after a re-arm untouched.
- Do not make `get_person_detections()` return `[]` when the stream is stale. A stale close person must still force the stop; follow-me drops out on `get_detection_freshness()` instead (a stale list drove a 44 s left circle, 2026-09-25).
- The OAK runs at USB 3 (`max_usb_speed = "SUPER"`, Kevin 2026-12-08). The old cords jammed the RTK corrections within seconds at USB 3 (2026-11-05 to 12-05); the 6 ft Tripp Lite passed only with clip-on ferrites. The 3 ft Tripp Lite (fitted 2026-12-10) kept the corrections without ferrites too (`docs/rtk_float_investigation.md` 2.3e-2.3h). Keep the ferrites on anyway. USB 3 is permanent (Kevin, 2026-12-12): we are not going back to USB 2. If the corrections drop, check the cord and the ferrites; do not revert to `"HIGH"`.
- Do not restore `imu_source = "auto"` (opposite yaw-rate sign) or `oak_yaw_rate_scale` 0.46.
- `dterm_ema_alpha` is the weight of the OLD value (0.9 = about 0.2 s). Do not lower it toward 0.3: the heading-hold D term then passes gyro noise to the tracks and the RC drive twitches (2026-12-08). The capture wait after a turn must keep the raw rate; only the hold is filtered.
- Never bypass the slew limiter on a mode exit or a stop release: a held stick would jump to the motors.
- Never re-apply a heading target every tick in MANUAL (it dragged the robot back toward old headings, 2026-09-27).
- Do not capture the MANUAL heading-hold target while the robot still rotates (`manual_capture_max_yaw_rate_dps`, 2026-11-30): the robot coasts on and the hold drives it back (80 of 254 engagements that day). While a capture waits, the old target must never reach the PID: every path that ends the wait captures first (Grok db9763a5, f47f7ab9).
- `rc_map.pivot_scale` (0.5, 2026-11-30) slows RC MANUAL turns and keeps the turn radius. Below 0.5 the turn gets weaker as the sticks move apart, so it is clamped. Phone teleop is not scaled.
- Do not move the charger hold to the BMS percentage: it undercounts the idle drain by about 16 % and the pack walks down about 20 points a day (2026-11-16). No automatic full charge either: the robot flags, Kevin taps CHARGE FULL.
- Radio loss does not disarm (stand test 2026-12-17, wheels free; it contradicts the test of 2026-11-11). With the transmitter off, the receiver keeps sending pulses: ch1 and ch2 go to exactly 1500 µs, ch3 stays at 2000 µs, ch4 and ch5 stay near 1000 µs; the motors ramp to neutral in 0.33 s and the robot stays armed until the idle auto-disarm. So in FOLLOW_ME, WAYPOINT_NAV and gate pass a transmitter that is off, out of range or flat is not noticed, and the transmitter switches itself off after 15 minutes without input. Keep the phone Drive page open as the second stop in those modes. Do not use the remote's own failsafe setting (hold OK while switching on): a stored non-neutral throttle would drive the robot on a link loss while it stays armed. No software workaround; the remote will be replaced by phone-only control (Kevin, 2026-12-17). Details: `docs/rc_arduino_gps_wiring.md` section 9, finding 2.

## Incidents (details in `docs/known-issues-history.md`)
- 2026-12-12: GPS displacement heading lock froze -102.3° (57.3° off) after a reverse and turn; COG verifier corrected 5 min later. Displacement lock now off by default.
- 2026-09-20: FOLLOW_ME near-run-over; identity gates now never hide a closer range from the speed command.
- 2026-09-25: CAM_A stall; stale detections drove FOLLOW_ME in a left circle for 44 s.
- 2026-09-25: I2C bus 1 lock-up, GPS and UPS dark for 17 h (`docs/i2c_bus_guard.md`).
- 2026-09-27: Wi-Fi `no-secrets` block, robot off the network 36 min (`docs/wifi_watchdog.md`).
- 2026-10-04 to 10-08: OAK vision worker hung in depthai teardown for 4 days.
- 2026-11-03 to 11-10: UPS HAT (B) halts and flat-pack saga (`docs/ups_hat_b.md`).
- 2026-11-05: a held stick went neutral to full reverse in one tick after a stop release.
- 2026-11-05: HotRC CH3/CH4 hybrid-mode fault; arm channel fail-safe added.
- 2026-11-06 to 11-08: IMU stream stopped silently; heading frozen 38.8 h.
- 2026-11-08: one bad close frame released the 0.8 m stop for 0.66 s (led to the stop hold).
- 2026-11-22 and 11-25: a depthai XLINK error killed the depth stream alone; MANUAL on the stale floor for 25.6 h and 11.8 h (led to the depth stall watchdog, `docs/status_audit_2026-11-25.md` 0a).

## Architecture
Python control stack on a Raspberry Pi 5. Entry point `pi_app/app/main.py`: a fast control loop (about 30 Hz) plus an SSE web server on port 8080. Subsystems run in threads and share state through small dataclasses; the main loop reads the latest snapshots and publishes motor commands. Vision runs at 15 fps. All settings are in one frozen `Config` dataclass in `config.py` (repo root).

- Motors: VESC over CAN (`can0`) is the only drive path. Commands are bytes 0–254, 126 = stop. The VESC stops on its own after ~1 s without a command.
- RC: an Arduino streams the RC channels over USB. ch3 arms (held high; a toggle button on the remote, not a two-position switch), ch5 is the e-stop (it powers the Pi off), ch4 starts FOLLOW_ME. A stale RC link latches re-arm: ch3 must be held low for 0.2 s, then high. Every FOLLOW_ME exit latches ch4: held low 0.2 s, then a rising edge, before a restart (`3b92e4e`). Details: `docs/rc_arduino_gps_wiring.md`.
- RTK GPS: DFRobot KIT0198 rover (Quectel LC29HDA behind an I2C co-processor at 0x20; base LC29HBS on the barn roof, corrections over 915 MHz LoRa). Per-satellite GSV logging is live (`gsv_logging_enabled = True`, `pi_app/hardware/rtk_gsv.py`, `logs/gsv_YYYYMMDD.jsonl`; the register 92 check at open passed on 2026-12-11); analyze with `tools/analyze_gsv.py`. 2026-12-11: the antenna off the robot or on a metal plate held the fix 30-91 min against 4 min in its usual place, and on a plate on top it kept the fix through a 72 m drive; the mount is the main lever (`docs/rtk_float_investigation.md` 2.3h).
- Camera: OAK-D Lite for depth corridor, YOLOv8n person/animal detection and the onboard BMI270 IMU (no magnetometer). Geometry comes from the EEPROM via `OakDepthReader.get_intrinsics()`.
- Video: no video was recorded before 2026-12-17 (the encoder was skipped whenever hand tracking ran). Since then the encoder runs next to hand tracking (`oak_recording.video_with_gestures = True`) and the robot records whenever it is armed and moving; old sessions are pruned by size, free disk and age. Not yet seen: a real `video.mp4` from a drive, or the camera numbers while a session records.
- `oak-usb-capture.service` (root, `/opt/oak-usb-capture`) runs on the robot since 2026-12-17 to catch XLink stream faults. The first saved fault (2026-12-17 22:22:08) shows the Pi sending one release request twice; the camera answers both and then stops that stream. Likely cause: a race in libusb 1.0.26, which depthai bundles (`depthai.libs/libusb1-*.so`); fixed in libusb 1.0.27, in no depthai release up to 3.13.0. So the camera, the cord, heat and power are not the cause, and a depthai upgrade alone does not fix it (`docs/oak_disconnect_root_cause.md` 14). On 2026-12-18 14:45 the bundled libusb on the robot was replaced by a build of upstream 1.0.30 (Kevin's go; old file, build and undo in `/home/pi/libusb_fix/`, steps in section 15). A reinstall or upgrade of depthai puts 1.0.26 back, so repeat the swap after one. Verdict from 2026-12-28: before the swap there was one fault per 35 h. The service stays to catch a second fault; removing it stops a service and needs Kevin's go.
- Heading: gyro-integrated, clockwise-positive, relative to boot; GPS COG alignment can lock it to true north.
- Follow-me: direct pursuit only; a lost target pivots in place, then stops.
- Waypoint nav: ALIGN / DRIVE / ARRIVE; needs RTK fixed, a fresh heading and fresh vision to start.
- BMS: JHB-R24TH-V1.3 over BLE; feeds the charger inhibit. Fails open after 30 s BLE dropout.
- Charger plug: a Kasa EP10 (found by MAC) powers the charger; `ChargeManager` holds the pack near 50 % on rested cell voltage, charges full on Kevin's word, latches a fault on an unhealthy pack and flags cell spread (`docs/charger_plug.md`, 2026-11-16). Armed (`9f4b1c4`..`0ae2af1`, 2026-11-25): no charge starts while armed, PLUG ON included; a charge already running at the arm goes on and holds the robot through the inhibit until PLUG OFF. A charger lead connected with the plug OFF gives no inhibit.
- Pi power: a Geekworm X1202 board (2 cells) under the Pi. `walle-power` halts the Pi 5 s after the input goes off, and it keeps the cells near 3.75 V with charge bursts of 2 min (`--hold` in the unit, Kevin 2026-11-15); the board then cuts the 5 V and starts the Pi when the input returns. Stay-off gotcha: after a halt with the input present (ch5 e-stop, `poweroff`), or an input-off of about 5 s to 14 s, the Pi stays off until the input is off for 30 s (or the button on the board). The Pi 5 RTC has a cell since 2026-11-23 (official RPi RTC Battery, rechargeable ML2020, charged at 3.0 V by `dtparam=rtc_bbat_vchg=3000000` in `config.txt`); never charge a CR2032 there. The clock unit `walle-clock-floor` stays as the backup for a flat cell: without a correct clock at boot the system journal of a halted boot is lost. The sure record of a halt is `/var/lib/walle-power/events.jsonl`. Never make a 12 V lead with an XH 2-pin plug: it fits the 5 V outputs of the X1202 and the 5 V inputs of the shield; 12 V goes into the barrel jack (Kevin, 2026-11-15). Storage rule (Kevin, 2026-11-15): parked for more than 6 weeks, remove the two cells; the board takes 0.85 mA from them with all power off and has no low-voltage cutoff. Status: live on the robot and field-driven since 2026-11-24. The motors do not disturb the input. A charge burst with a full CPU load gives an input dip of approximately 0.1 s (the burst stops, no halt); with the usual load the burst is correct. The 12 V at the plug stays at 12.03 V or more, thus the limit is in the board, not in the converter (10 A, on a 5 A fuse). Kevin accepted this limit (2026-11-15); do not change the charge policy for it without his word. Go since 2026-11-15 (`docs/pi_power_architecture.md` 7.6). Barrel-plug retention: Kevin is not worried about it (2026-12-12); do not raise it as an open check. With the Pi off and the main switch on, the board charges the cells to full; Kevin accepts an occasional full charge (2026-11-15), so do not raise it as a warning. Before the summer of 2027: the load test with warm cells and the decision on a cell temperature sensor.
- Remote access (2026-11-25): Tailscale on the robot, node `walle`, `tailscale serve` HTTPS `https://walle.tail67f7fa.ts.net` to port 8080, tailnet only (never Funnel). Started with `--accept-dns=false` and no `--accept-routes`; keep both, or the auto-deploy DNS and the LAN devices can break. Installed by hand (`docs/phone_app_tailscale.md`).
- Phone Bluetooth link (2026-12-18, `docs/phone_bluetooth_link_design.md` section 7): the Drive page sends every command on Wi-Fi, Bluetooth serial and BLE, and the robot takes the first copy. The build is on `main`; `wall-e-spp` runs the serial relay and `wall-e-ble` (root, installed by hand; auto-deploy restarts neither) the BLE one. The drive token (drive key) is on since 2026-12-19 (Kevin): the `/drive` page shell loads without it and asks once; the WebSocket, `/api/teleop/*`, the camera and the Bluetooth handshakes need it. `WALL_E_TELEOP_TOKEN=""` switches it off, for bench work only. Both relays refuse every link while the drive token is off. Keep that refusal: Bluetooth reaches anyone in radio range and the pairing agent accepts everyone, so the token is the only gate. First test: a phone pairs, both choosers list "walle", and BLE connects while the BMS link is up (the chip's `lestates` list says it cannot; it does) without disturbing the BMS polling. Not yet seen: an authenticated Bluetooth link, its timing, E-STOP over Bluetooth alone. The E-STOP latch still needs an RC ch3 cycle to clear; phone-only control needs a phone-side clear first. Do not run another BLE test on the built-in chip without `btmon` recording and Kevin present: on 2026-12-19 repeated phone connects hung the Bluetooth controller, and after the next wall-e restart the BMS link stayed dark until the chip was reset (a reboot; `btmgmt power` off and on does not reset it and made it worse). `wall-e-ble` is disabled since the reboot of 2026-12-19 08:16; enable it only for a watched test. The chip does Wi-Fi, the BMS link, classic serial and BLE at once, and its `lestates` list says central plus peripheral is not supported (section 8). The E-STOP latch lives in memory only: a wall-e restart clears it.
- Robot Wi-Fi (2026-12-19, `docs/phone_link_20261217.md`, "Wi-Fi freezes on 2.4 GHz"): on "wwr outdoor" (2.4 GHz) in the garage the link freezes 0.5 to 2.9 s on a 33 s beat, 6 to 13 times per 10 minutes; on 5 GHz at the same spot, none in 15 minutes. Not scans, not power save, not Bluetooth, not the robot: the home dashboard's snapshot of the garage camera (Tapo C120, channel 6) every 33 s holds channel 6 busy around the garage (network session, 2026-12-19). Each freeze trips the 500 ms phone deadman. The robot is on 5 GHz (`preconfigured`) since 2026-12-19 08:16 by Kevin's choice and joins it by itself at boot. Separately, below -70 dBm wpa_supplicant scans every 30 s (`bgscan simple:30:-70:86400`), a 0.4 to 0.7 s gap each time.
- Root services in `bin/`: power watcher (`walle-power`; it replaced `walle-ups` on 2026-11-14; the old watcher's code was deleted on 2026-11-15, last commit with it `b0fc480`), I2C bus guard, Wi-Fi watchdog, auto-deploy. The power watcher and the I2C bus guard do not restart on auto-deploy; reinstall them by hand (`bin/install_walle_power.sh`).

## Tests
```bash
cd /home/pi/wall_e-Mini
python3 -m pytest pi_app/tests -q
```
Use pytest, not `unittest discover` (it collects zero cases from the pytest-style files). On the Mac, ignore `test_bms.py` (it hangs there) and expect the simulation files (`test_sim_*.py`, `test_run_all_sims.py`, `test_preflight_sim.py`) to run for tens of minutes; without them the suite takes about 2 minutes.

`pi_app/app/main.py` imports everything twice: in a `try`, and in the `except ModuleNotFoundError` branch that the robot runs. Add every new import to both. An import in the first branch only passes all tests on a development machine and crashes `wall-e` on the robot at first use (2026-12-17 21:55, five minutes of restart loop; `test_main_import_branches.py` now checks it). After an install, look at the journal for `Traceback` before you call it done.

## Deploy model
- `main` auto-deploys to the robot every 5 minutes (cron, `bin/auto_deploy.sh`, `docs/auto_deploy.md`).
- Arm guard: no pull while the robot reports armed; a held deploy lands within 5 minutes of disarm.
- A change only under `docs/` or to a root `*.md` pulls without a service restart. Any other change restarts `wall-e` if the smoke test passes (a failed smoke test rolls back).
- Kill switch: a `.deploy_hold` file in the repo root on the Pi holds all deploys.

## Docs index — read when
- `docs/known-issues-history.md`: before work on any subsystem with a past incident; full known-issues text, branches, the old field-test handoff.
- `docs/status_audit_2026-11-25.md`: before you plan work; open safety gaps in priority order, decisions waiting for Kevin. `docs/status_audit_2026-11-10.md` is the history behind it.
- `docs/subsystems-reference.md`: motor output, waypoint nav, BMS, logging detail.
- `docs/camera-calibration.md`: before you touch any camera geometry, FOV or height filter.
- `docs/follow-me-tuning.md`: before you change follow-me gains, speed, corridor or arms-up.
- `docs/imu-heading.md`, `docs/heading_tuning.md`, `docs/gps_heading_alignment.md`: before you change IMU, heading or ZUPT code.
- `docs/rc_arduino_gps_wiring.md`: RC, arming, Arduino sketch and flashing.
- `docs/x1202_power_watcher_design.md`, `docs/pi_power_architecture.md` (section 7): the X1202 power board, the `walle-power` watcher, bench results and open items. `docs/ups_hat_b.md` is the retired UPS HAT (B).
- `docs/i2c_bus_guard.md`, `docs/wifi_watchdog.md`: the root watchdog services.
- `docs/charger_plug.md`: before you change the charger plug, its hold, its health gates or its alerts. `docs/charger_plug_research_2026-11-16.md` has the measurements.
- `docs/depthai_upgrade.md`: depthai 3.6.1, IMU report types, VIO.
- `docs/auto_deploy.md`: the deploy script.
- `docs/oak_disconnect_root_cause.md`: before work on camera faults and disconnects.
- `docs/phone_link_20261217.md`: before work on phone control: the Wi-Fi failures of 2026-12-17, the phone E-STOP test, and the phone-only branches.
- `docs/phone_app_tailscale.md`: the phone app (drive page over Tailscale HTTPS), its settings and how to undo it.
- `docs/logging_troubleshooting.md`: log line formats.
- `docs/wheel_speed_scale_2026-11-10.md`: `wheel_ground_scale` 0.815; do not change one speed constant alone.
- `docs/drivetrain_reference.md`: before you change motors, gearing, wheels or the VESC motor config; motor constants, measured load and what a swap changes.
- `docs/NEXT_SESSION.md`: backlog and branch restore SHAs.
