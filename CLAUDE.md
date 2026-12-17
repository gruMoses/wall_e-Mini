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
- Camera restarts (2026-12-15): `Pipeline.start()` in depthai 3.6.1 freezes every Python thread for about 0.8 s, sticks included. Keep the stop-first hold (`pi_app/control/camera_start_hold.py`). Never call depthai's device search (`getAllAvailableDevices`) while driving: 0.5 s freeze, read sysfs. Never use `Pipeline.run()`: it spins for the whole session.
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
- Accepted residual risk: with the transmitter switched off, the receiver failsafe reads like switch-off on ch3, so the robot re-arms when the transmitter comes back with the switch up.

## Hardware facts the code does not show
Full architecture (subsystems, power board, GPS, BMS, remote access): `docs/architecture.md`.
- The VESC over CAN (`can0`) is the only drive path. Byte 126 is stop; the VESC stops on its own after about 1 s without a command.
- RC: ch3 arms (held high), ch5 is the e-stop and powers the Pi off, ch4 starts FOLLOW_ME.
- Never make a 12 V lead with an XH 2-pin plug: it fits the 5 V outputs of the X1202 and the 5 V inputs of the shield. 12 V goes into the barrel jack (Kevin, 2026-11-15).
- The Pi 5 RTC holds a rechargeable ML2020 charged at 3.0 V; never fit a CR2032 there.
- Tailscale serves the drive page tailnet only, never Funnel. Keep `--accept-dns=false` and no `--accept-routes`, or auto-deploy DNS and the LAN devices can break.
- The power watcher (`walle-power`) and the I2C bus guard do not restart on auto-deploy; reinstall them by hand (`bin/install_walle_power.sh`).
- Kevin accepted these, so do not raise them as open checks or warnings: the X1202 charge-burst input dip under full CPU load, an occasional full charge of the Pi cells, and barrel-plug retention. Parked more than 6 weeks: remove the two cells.

## Tests
```bash
cd /home/pi/wall_e-Mini
python3 -m pytest pi_app/tests -q
```
Use pytest, not `unittest discover` (it collects zero cases from the pytest-style files).

## Deploy model
- `main` auto-deploys to the robot every 5 minutes (cron, `bin/auto_deploy.sh`, `docs/auto_deploy.md`).
- Arm guard: no pull while the robot reports armed; a held deploy lands within 5 minutes of disarm.
- A change only under `docs/` or to a root `*.md` pulls without a service restart. Any other change restarts `wall-e` if the smoke test passes (a failed smoke test rolls back).
- Kill switch: a `.deploy_hold` file in the repo root on the Pi holds all deploys.

## Docs index — read when
- `docs/architecture.md`: before work that spans subsystems, threads or the main loop.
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
- `docs/phone_app_tailscale.md`: the phone app (drive page over Tailscale HTTPS), its settings and how to undo it.
- `docs/logging_troubleshooting.md`: log line formats.
- `docs/wheel_speed_scale_2026-11-10.md`: `wheel_ground_scale` 0.815; do not change one speed constant alone.
- `docs/drivetrain_reference.md`: before you change motors, gearing, wheels or the VESC motor config; motor constants, measured load and what a swap changes.
- `docs/NEXT_SESSION.md`: backlog and branch restore SHAs.
