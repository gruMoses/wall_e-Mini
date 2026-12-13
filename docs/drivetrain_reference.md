# Drive line reference (2026-12-13)

Everything the project knows about the motors, gearing, wheels and motor controllers, collected for the motor and gear purchase. Each fact says where it comes from. MEASURED = from logs or a tape. READ = from config, code or a VESC config backup. INFERRED = calculated from those.

Older analyses: `docs/gearing_memo.md` (2026-04, old 15000 eRPM numbers) and `docs/wheel_speed_scale_2026-11-10.md` (the 0.815 ground scale).

## 1. Short version

- Each side: one brushless motor with hall sensors, a 6:1 gearbox, a 14T to 20T chain stage, then a 10T to 40T chain stage to a 14.5 in wheel. 34.29:1 overall. Two motors, two VESCs over CAN.
- The motors are about 66 KV with 14 poles (7 pole pairs), 28 mΩ, 70 µH. Both are the same motor. The model name is not recorded anywhere.
- Top speed is 1.31 m/s on the ground at byte 254 (20000 eRPM). The motors are near full duty there (0.88 at 50 V), so the motor's voltage sets the ceiling, not only the software. A faster robot needs a lower reduction or a higher-KV motor.
- Torque is plentiful. Cruising uses about 4 A of motor current per side; the highest peaks are 56-76 A, for a fraction of a second. The VESC motor limit is about 98 A.
- There is no motor temperature sensor. Gearing up or a smaller motor makes this matter more.
- Plan (Kevin, 2026-12-13): remove the 6:1 planetaries (they are loud), drive the first chain stage straight from a new low-KV motor through a new sprocket on its shaft, and raise the top speed. Nothing is broken. Section 12 has the numbers for that layout.
- The sprocket tooth counts and the gearbox ratio are in one code comment only. They have never been counted. The wheel-speed math reads 23 % high against GPS, and a wrong tooth count is one of the explanations (section 8). Count the teeth when the drive is apart for the gear.

## 2. Drive line as recorded

| Part | Value | Source |
|---|---|---|
| Motor | brushless, 14 poles (7 pole pairs), hall sensors | READ: `VescConfig.motor_poles`; left VESC `si_motor_poles` 14; `foc_sensor_mode` 2 (hall) on both |
| Gearbox | 6:1 | READ: comment above `VescConfig.drive_gear_ratio` only |
| Chain stage 1 | 14T driving 20T (1.43:1) | READ: same comment only |
| Chain stage 2 | 10T driving 40T (4:1) | READ: same comment only |
| Overall | 34.2857:1 (motor turns per wheel turn) | READ: `VescConfig.drive_gear_ratio` |
| Wheel | 14.5 in label diameter, radius 0.18415 m | READ: `VescConfig.wheel_radius_m`; rolling radius never measured |
| Ground scale | 0.815 (±0.03) | MEASURED: 5 drives against GPS, `docs/wheel_speed_scale_2026-11-10.md` |
| Running gear | 2 driven wheels plus casters (Kevin, 2026-12-13); the one-sheet's "tracked rover" is wrong | Kevin |
| Wheel track (centre to centre) | 0.28 m in `pursuit_wheelbase_m` | READ; looks wrong next to the measured robot width of 0.848 m. Never measured |
| Robot width | 0.848 m | MEASURED: tape, 2026-12-12 |
| Robot mass | about 70 kg | READ: `docs/power_module_spec.md`; never weighed |
| Chain pitch, sprocket bores, keyways, shaft sizes | unknown | nothing recorded |
| Motor model, can size, shaft, mount | unknown | nothing recorded |
| Gearbox model, mount, shafts | unknown | nothing recorded |

Which shaft carries which sprocket (motor, gearbox, jackshaft, wheel) is not written down. The order above is the order in the comment.

## 3. Motors

Decoded from the full motor-config backups that `tools/vesc_battery_limits.py` saved before the 2026-11-11 write (`~/Documents/walle/vesc_backups/`, Mac; `/home/pi/vesc_backups/`, Pi). The 2026-11-11 write changed only battery fields, so the motor fields below are still live.

| Field | Left (CAN id 2) | Right (CAN id 1) | Meaning |
|---|---|---|---|
| `foc_motor_r` | 28.0 mΩ | 27.0 mΩ | phase resistance (from VESC motor detection) |
| `foc_motor_l` | 69.5 µH | 71.8 µH | phase inductance |
| `foc_motor_flux_linkage` | 11.88 mWb | 12.05 mWb | sets KV and torque per amp |
| KV (INFERRED from flux, 7 pole pairs) | 66 rpm/V | 65 rpm/V | |
| Torque per motor amp (INFERRED, 1.5 x pole pairs x flux) | 0.125 Nm/A | 0.126 Nm/A | at the motor shaft |
| `foc_sensor_mode` | 2 (hall) | 2 (hall) | halls below `foc_sl_erpm` 4000 eRPM (about 0.26 m/s), sensorless above |
| `m_motor_temp_sens_type` | 8 (disabled) | 8 (disabled) | no motor temperature; the logs read 0.0 °C |
| `l_current_max` / `l_current_min` | ±97.5 A | ±99.4 A | motor current limit (set by the VESC wizard) |
| `l_abs_current_max` | 146 A | 149 A | hard fault limit |
| `m_invert_direction` | 1 | 0 | mirror mounting |
| `si_motor_poles` / `si_gear_ratio` / `si_wheel_diameter` | 14 / 3.0 / 83 mm | 4 / 1.0 / 83 mm | display-only VESC Tool fields; wrong on both, the robot does not use them |

KV cross-check (MEASURED, `arm_20261213_114449.log`): full stick at 50.4 V gave 20,372 eRPM at duty 0.876. That is 2,910 motor rpm on 44.2 V applied, 66 rpm/V. The data only confirms KV x pole pairs; a 16-pole motor at 58 KV would read the same.

No current, power or temperature rating of the motor is recorded.

## 4. Motor controllers (VESC)

| Item | Value | Source |
|---|---|---|
| Hardware | `75_100_V2` both (75 V class) | READ: COMM_FW_VERSION, 2026-11-04 |
| Firmware | 6.05 both | same |
| Control | FOC, speed (RPM) mode over CAN: `CAN_PACKET_SET_RPM`, id `0x300 + can_id` | READ: `pi_app/hardware/vesc.py`, `docs/can_vesc.md` |
| Byte map | 0-254, 126 = stop, ±128 = ±`max_erpm` (20000) | READ: `VescCanDriver._byte_to_rpm` |
| VESC speed loop | `s_pid` kp 0.004, ki 0.004, kd 0.0001, ramp 25000 eRPM/s (about 1.6 m/s² on the ground) | READ: backup |
| Battery current | 15 A drive / -5 A regen per VESC (since 2026-11-11) | READ: `docs/battery_settings.md` part A |
| Battery cutoff | 44.2/41.6 V left, 45.1/42.5 V right (the right ADC reads about 1 V high) | same |
| Temperatures | FET start/end 85/100 °C; motor 85/100 °C (no sensor) | READ: backup |
| UUIDs | left `1d0031001551343037393236`, right `43003f001751343036383837` | memory note `project-vesc-hw-fw` |

## 5. Battery limits that cap the motors

- Pack: 13S, 7 Ah NMC (about 330 Wh), charger 54.6 V. Pack-low motor cutoff 44.0 V in software. BMS JHB-R24TH-V1.3, 40 A over-current.
- 15 A per VESC is about 700 W per side at 47 V. A larger motor gets no more power unless these limits rise, and the 7 Ah pack is small for more.
- More cells is not an easy lever: the main switch (Flipsky Anti-spark Switch Pro V3.0) is rated 14S / 60 V (`docs/fuse_plan_2026-11-15.md`), and the BMS, charger and Pi power board are all set for 13S.

## 6. Measured load (armed drives 2026-12-05 to 12-13)

51 armed sessions (the robot holds armed logs from 2026-12-05 on), 37 min moving, about 1.4 km. Per side, from the 10 Hz log samples (read on the Pi 2026-12-13, script in the session scratchpad):

| Quantity | Value |
|---|---|
| Motor current while moving | p50 3.8 A, p90 10.4 A, p99 18 A |
| Motor current peaks | 56-76 A in 9 sessions, each a fraction of a second (launches, pivots, bumps) |
| Straight-line cruise | 3-6 A per side; left and right within about 20 % on current and 1 % on eRPM |
| Battery current per VESC | highest 18.7 A drive, -7.9 A regen |
| Duty | reaches 0.94-0.95 at full stick in most sessions |
| Highest eRPM | 20,400 (the 20000 command plus overshoot) |
| VESC FET temperature | highest 39 °C |
| Lowest bus voltage | 45.3 V |

The TorqueGuard calibration on the 2026-12-12 drives (`TorqueGuardConfig` docstring) agrees: p50 1.6-4 A, p95 9-12 A, p99 14-22 A, launch and regen pulses 22-38 A for 0.1-0.2 s.

Both sides carried current and followed the command through the last drive in the logs (2026-12-13 11:45). Nothing there looks like a slipping or broken gear.

## 7. What limits speed and torque today

Ground speed per motor rpm (MEASURED, all constants and the 0.815 scale together): 1.310 m/s at 2,857 motor rpm, so 4.585e-4 m/s per motor rpm, or 2,181 motor rpm per m/s. This product is right even though nobody knows which constant carries the 23 % error.

Speed:

- Software ceiling: byte 254 = 20000 eRPM = 2,857 motor rpm = 1.31 m/s.
- Motor ceiling: about 0.95 x 66 x pack volts of motor rpm before load. 50 V: 3,135 rpm (1.44 m/s). 46.8 V: 2,935 rpm (1.35 m/s). 44 V: 2,760 rpm (1.27 m/s). So below about 46 V the robot cannot reach byte 254, and above it there is only about 10 % to spare.

Torque (INFERRED, rough; assumes 85 % efficiency through the gearbox and two chains):

- Push at the ground per motor amp: 0.125 Nm/A x 2,181 rpm per m/s x 2π/60 x 0.85 = about 24 N per amp per side.
- p99 (18 A per side) is about 870 N for the robot, more than its weight of about 690 N. Straight-line driving is limited by grip, not torque.
- The current goes into pivots (skid-steer scrub) and launches. Those are where a speed-for-torque trade shows up first.

## 8. Open questions to answer at the bench

Measure these while the drive is apart for the gear. Items 1-2 also settle the 23 % speed error.

1. Count the teeth on all four sprockets. The comment says 14, 20, 10, 40. A 40/8 in place of 40/10 would explain the whole 23 % error by itself.
2. Gearbox ratio: mark the input and output, turn the input by hand and count turns per output turn (6 expected).
3. Chain pitch (pin to pin: 0.25 in = #25, 0.375 in = #35, 0.5 in = #40; 8 mm = 05B or T8F) and chain width.
4. For each sprocket: bore, keyway or set screw, hub type. For each shaft: diameter, flats or key.
5. Motor: any label (model, KV), can diameter and length, shaft diameter and length, mounting bolt pattern, hall connector type, phase connector size.
6. Gearbox: any label, input bore or coupling, output shaft, mounting pattern. This decides which motors bolt on.
7. Wheel: rolling distance of 4 turns on a tape (`docs/wheel_speed_scale_2026-11-10.md` section 8). 4.63 m if the label radius is right, about 3.77 m if the tyre carries the whole error.
8. Wheel centre-to-centre across the robot (for `pursuit_wheelbase_m`).
9. Weigh the robot.

## 9. What a replacement motor needs

To bolt into the same gearbox and chain and keep the software almost unchanged:

- Brushless, sensored (halls). Follow-me, the gate pass creep (0.39 m/s) and the limp floor (0.33 m/s) all run near the hall-to-sensorless switch; sensorless starts at these speeds would be rough.
- A motor temperature sensor the VESC reads (NTC 10K or KTY84), wired to the VESC.
- Fits the gearbox input (shaft and mount), or comes with its own gearbox of the same ratio.
- KV for the top speed you want, at the 44 V cutoff with 10 % load margin (INFERRED; same gearing; 14 poles):

| Ground top speed | Motor rpm | Minimum KV | `max_erpm` at 14 poles |
|---|---|---|---|
| 1.31 m/s (today) | 2,857 | 76 | 20,000 |
| 1.5 m/s | 3,270 | 87 | 22,900 |
| 1.6 m/s | 3,490 | 93 | 24,400 |
| 1.8 m/s | 3,925 | 104 | 27,500 |

  Today's 66 KV is below the 76 needed for full speed on a low pack. That is why the robot slows as the pack drains.
- Power class: peaks of about 700 W per motor (the battery limit), cruise about 100-200 W. Higher speed at the same weight raises the current per newton: a motor 1.2 times faster needs 1.2 times the current for the same push (peaks about 91 A against the 98 A limit).
- Pole count: any, but it changes every eRPM threshold in `config.py` (section 11). Same 14 poles is the least work.
- Phase resistance near today's 28 mΩ or lower keeps the heat at the same current the same or lower.

## 10. Gearing changes with today's motor

Speed factor = old ratio / new ratio. Byte 254 speed assumes `max_erpm` stays 20000; the motor ceiling column is at 46.8 V (nominal). The current column scales today's 76 A peak.

| Change | Overall ratio | Speed factor | Byte 254 on the ground | Motor ceiling at 46.8 V | Peak motor current |
|---|---|---|---|---|---|
| Today (10T) | 34.29 | 1.00 | 1.31 m/s | 1.35 m/s | 76 A |
| 14T to 15T on stage 1 | 32.00 | 1.07 | 1.40 m/s | 1.44 m/s | 81 A |
| 10T to 11T on stage 2 | 31.17 | 1.10 | 1.44 m/s | 1.48 m/s | 84 A |
| 40T to 36T on stage 2 | 30.86 | 1.11 | 1.46 m/s | 1.50 m/s | 84 A |
| 14T to 16T on stage 1 | 30.00 | 1.14 | 1.50 m/s | 1.54 m/s | 87 A |
| 10T to 12T on stage 2 | 28.57 | 1.20 | 1.57 m/s | 1.62 m/s | 91 A |

If the tooth count turns out different (item 1 of section 8), recompute: the measured ground constant in section 7 stays valid only for the gearing that is on the robot now.

Heat in the motor goes with current squared: 1.2 times the current is 1.44 times the copper loss, with no temperature sensor today.

## 11. What changes after a motor or gearing change

Safety first (from `CLAUDE.md`):

- VESC motor detection spins the motors. Ask Kevin whether the wheels are blocked first, every time. Stopping `wall-e` for VESC Tool needs his go-ahead in the same turn.
- A new gearing makes every byte faster by the speed factor: the limp floor (32 bytes), the stale-depth floor, the gate pass creep (38 bytes), the netting caps, the follow-me approach slope and the arms-up twitch (22 bytes) all move in m/s. That is a motion change: Grok safety review and Kevin's approval before the push, and a push that restarts `wall-e`.

VESC (each side, wheels off the ground):

1. Run FOC motor detection and hall detection. Check R, L and flux linkage against the other side.
2. Set the motor current limits for the new motor. Keep part A battery limits (`docs/battery_settings.md` section 4.1).
3. Enable and set the motor temperature sensor and its derate (`l_temp_motor_start` / `_end`).
4. Set `si_motor_poles`, `si_gear_ratio` and `si_wheel_diameter` correctly on both, so VESC Tool's speed reads true.
5. Check the speed loop (`s_pid` gains, `s_pid_ramp_erpms_s`) on the stand. Its units are eRPM.
6. Read everything back with `tools/vesc_info.py`, and again after a VESC reboot (a failed flash store is silent).

`config.py`:

- `VescConfig`: `motor_poles`, `drive_gear_ratio`, `wheel_radius_m`, `max_erpm`; `wheel_ground_scale` stays until a new GPS or tape check.
- Values in eRPM that move with pole count or gearing: `rpm_plausibility_min_erpm` 150, `rpm_witness_min_erpm` 30, `twitch_max_still_erpm` 300, `TorqueGuardConfig.impact_decel_erpm_s` 28000, `slip_cmd_diff_per_byte` 53.3.
- Values in m/s per byte: `FollowMeConfig.speed_loop_mps_per_byte` (pinned by `test_wheel_ground_scale.py`), `trail_speed_scale_mps_per_byte`.
- Values in motor amps that move with torque per amp and gearing: `TorqueGuardConfig` `snag_current_a` 18, `impact_current_a` 24, `impact_delta_a` 16, `asym_diff_a` 12. Re-calibrate from new drives (`tools/analyze_torque_logs.py`).
- `pursuit_wheelbase_m` once the track is measured.

## 12. No gearbox: motor straight to the chain (Kevin, 2026-12-13)

Goal: quieter (the planetaries are the loud part) and faster. The new motor takes the place of motor plus gearbox and drives today's 20T through a new sprocket on its own shaft. That sprocket is the part to source; its tooth count (N) is a free choice.

Constant for this layout (INFERRED): without the 6:1 gearbox, 2,181 / 6 = 364 motor rpm per m/s on the ground with N = 14. This holds whatever the sprocket counts and the tyre really are, because the 2,181 is measured; it only assumes the gearbox is 6:1 (check by hand, section 8 item 2). With another N: 364 x 14 / N.

Minimum motor KV at the 44 V cutoff with 10 % load margin (KV >= rpm / 37.6):

| Ground top speed | N = 14 | N = 12 | N = 11 | N = 10 | N = 9 |
|---|---|---|---|---|---|
| 1.31 m/s (today) | 12.7 | 14.8 | 16.1 | 17.7 | 19.7 |
| 1.5 m/s | 14.5 | 16.9 | 18.4 | 20.3 | 22.5 |
| 1.6 m/s | 15.5 | 18.0 | 19.7 | 21.6 | 24.0 |
| 1.8 m/s | 17.4 | 20.3 | 22.1 | 24.3 | 27.1 |

So the motor is a low-KV, high-torque motor, about 15-25 KV at 13S: hub-motor or large torque-motor class, not the usual 60-200 KV outrunner. Set `max_erpm` = top speed x 364 x 14 / N x pole pairs.

Current cost of the speed (INFERRED): at the 10 % margin, today's drive is designed for about 1.14 m/s. For the same push, motor current goes up by 1.14 / target, offset by about 10 % less loss without the planetary. Today's 76 A peak becomes about 89 A at 1.5 m/s, 95 A at 1.6 m/s and 107 A at 1.8 m/s, against the VESC's 98 A limit. Above about 1.6 m/s the pivots get softer (the VESC limits the current) unless the VESC limit rises.

What the motor needs, beyond section 9:

- A shaft that carries a chain sprocket: keyed or D-flat, and bearings rated for the side pull of the chain. Today the gearbox output bearing takes that pull; a bare outrunner shaft may not. An outboard bearing or a short overhang fixes it.
- Peak torque at the shaft of roughly 40-50 Nm (about 95 A at 0.46 Nm/A for an 18 KV motor). The first chain stage already carries about 50 Nm from the gearbox today, so its chain load stays in the same range (times 14 / N for a smaller sprocket); check it once the chain size is known.
- Halls and a temperature sensor, as in section 9. The motor now turns about 6 times slower, so the hall-to-sensorless switch (`foc_sl_erpm`) and the `s_pid` gains need a fresh look on the stand.

Noise: the first chain stage also turns 6 times slower, which quiets it. A smaller N (9-10T) is noisier and wears the chain faster than 12-14T. A toothed belt (HTD) in place of the first chain stage is the quiet alternative if the chain is still loud.

### 12.1 Market check and the three ways to get there (2026-12-13)

Target chosen by Kevin: 1.6 m/s on the ground.

Web search for a shaft-output motor at 15-25 KV, 48 V, about 1 kW, with halls: none found as a catalog part. 48 V 1 kW BLDC motors are 2,000-4,200 rpm (about 45-90 KV): for example the ATO-D110BLD1000 (110 mm flange, 3,000 rpm rated, 4,200 no-load, 3.18 Nm, halls, 4.2 kg, IP54) and the Neoton CW110BLBT-05020 (110 mm, 1,050 W, 5 Nm at 2,000 rpm, halls). Low-KV robot torque motors (CubeMars RO100 KV55) are frameless and have no shaft. So a motor straight onto today's 20T is not practical.

| Option | What changes | Speed | Noise | Notes |
|---|---|---|---|---|
| A. Keep today's motors, replace the 6:1 planetary with a 5:1 toothed belt (HTD or GT) | belt, two pulleys, a bracket per side | factor 1.20: 1.57 m/s at byte 254, motor ceiling 1.62 m/s at 46.8 V, 1.52 m/s at 44 V | belt is the quiet option; the chain stays slow | no motor purchase, no VESC re-detection, same motors and thresholds; `drive_gear_ratio` 28.57. Size the belt for about 10 Nm peak at the small pulley (76 A x 0.125 Nm/A): a wide 5M or a two-stage belt. Peaks about 91 A |
| B. Industrial 110 mm BLDC, about 2,000 rpm rated (about 45-55 KV), one chain stage of about 4.5-5:1 onto the jackshaft | motor, motor sprocket (10-11T), a 44-50T sprocket in place of the 20T | 1.6 m/s with the KV table above (D/N = KV / 10.8) | no gearbox; chain at about 2,000 rpm | keyed shafts and bearings made for side load; heavier (about 4-6 kg each); check the peak torque reaches 15-18 Nm for today's pivot punch; VESC re-detection and the eRPM thresholds change |
| C. Hub motors as the wheels | wheels, axles, frame | any | quietest (no gears, no chain) | a redesign of the running gear |

Flipsky hobby motors (checked 2026-12-13, flipsky.net "hobby motors for esk8, ebike, efoil"): all 14 poles, hall sensored, 8-12 mm D, round or keyed shafts, no motor temperature sensor listed. The lowest KV is the 7070 at 110 KV (70 x 70 mm, 4200 W max, 100 A max, max torque about 9 Nm, about 101-108 USD); then the 80100 at 130 KV (17 Nm, 148 A, 12 mm shaft, 229 USD) and the 6354/6368/6374/6384/63100 at 140 KV. They turn faster per volt than today's 66 KV motor, so they need more reduction in front of the chain, not less: about 8:1 for the 7070 and 10:1 for a 140 KV motor (for 1.6 m/s at byte 254 with 5 % duty to spare at 46.8 V; `max_erpm` about 32,600 for the 7070). That is two belt stages. Today's pivot peaks would need about 7 Nm and 95 A from a 7070, near its 100 A maximum.

Option A gives the noise and speed goals without new motors. B is the route if new motors are wanted anyway. The tooth counts and the chain size (section 8) are still needed for either.

### 12.2 First plan: Flipsky 7070 110 KV, one belt, a bigger first-stage sprocket (Kevin, 2026-12-13; replaced by 12.3 the same day)

Kevin: change the chain gearing so one belt is enough. Per side:

motor (7070, 10 mm shaft) -> belt 16T to 64T (4:1, HTD 5M) -> new short shaft in two bearings (the 64T pulley and today's 14T) -> chain 14T to 40T (in place of today's 20T) -> jackshaft -> 10T to 40T as today -> wheel.

- The planetary's output bearings go away with it, so the new short shaft needs its own two bearings (pillow blocks or flange bearings).
- Front reduction (everything before the 10T/40T stage) goes from 8.57:1 (6 x 20/14) to 11.43:1 (4 x 40/14). Overall 45.71:1. The scaling is relative to today's front reduction, so it stays right whatever the 10T/40T and the tyre really are; it assumes the 6:1 and the 14T/20T counts (section 8, items 1-2).
- 15T to 60T is the same 4:1. Other pairs with the same result: belt 3:1 (16T to 48T) with chain 11T to 42T; belt 3.5:1 (16T to 56T) with chain 11T to 36T. The 4:1 belt keeps today's 14T and changes one sprocket only.
- Speed: 1.6 m/s at byte 254 with `max_erpm` about 32,600. The motor ceiling is 1.68 m/s at 46.8 V and 1.58 m/s at the 44 V cutoff.
- Torque: today's pivot peak needs about 7.1 Nm and 95 A from the 7070 (100 A maximum, about 9 Nm maximum). Pivots will run near the limit.
- Belt: esk8 drives use 12-15 mm HTD 5M; for about 9 Nm peak on a 16T pulley (about 700 N of belt pull) use 20-25 mm wide. A GT-profile belt is quieter than HTD if noise is still an issue.
- 40T sprocket size on the jackshaft (pitch diameter): #25 81 mm, #35 121 mm, #40 162 mm. Check the space and the chain pitch first.
- Temperature: the store text gives the hall lead as red 5V, white TEMP, black GND, yellow/green/blue HALL1-3, so the 7070 likely has a thermistor on the hall plug. Check its type on arrival and set the VESC motor temperature sensor (today type 8, disabled; logs read 0 C).

Chain-free layouts were weighed and dropped (Kevin, 2026-12-13): hub motors turn only about 90-120 rpm at 1.6 m/s and would need a very high-torque motor; belts all the way need a pulley of about 250-280 mm at each wheel. The chain stays at the wheel, where the torque and the dirt are.

Gearbox options were weighed and dropped (Kevin, 2026-12-13; he kept the belt): a worm box (typical worm boxes are rated to about 2,800 rpm input, against about 4,600 rpm for the 7070 at 1.6 m/s; high ratios lose roughly a third of the power as heat; they self-lock, so no pushing or coasting); a wheelchair gearmotor (mostly 24 V against the 48 V pack, often brushed, a whole new drive); a helical 8:1 servo planetary in place of today's 6:1, keeping both chains (still a gear mesh, so quieter rather than quiet; near its maximum input speed at top speed; needs an adapter plate for the outrunner and a 14T sprocket bored to the gearbox shaft). The belt is the quiet option.

Geared hub motors (L-faster, l-faster.com, read 2026-12-13): brushless hub motors with a 1:4 or 1:5 gearbox inside the wheel, 24-48 V, 5-16 in, including the 145/70-6 tyre (14.5 in, 368 mm, our size). One per side would replace the motor, gearbox, both chains and the jackshaft, and keep two driven wheels plus casters. Listed torque 24-90 Nm: 14 in LFD14G 60 Nm, 5-8 km/h at 36/48 V, 7.4 kg; 13 and 15 in UU13GG/UU15GG 90 Nm, 7.1-7.7 kg; 14.5 in LFD145G only 24 Nm. Not stated: peak or rated torque, hall sensors, a freewheel clutch (the motor must brake and reverse: the stops depend on it), waterproof rating. L-faster's cart kits use 24 V brushed gearmotors, not usable with the VESCs. Open (2026-12-13): geared hubs or the belt plan; the AliExpress cart stays unordered until L-faster answers.

Pivot current from the drive logs (all 68 `arm_*.log` on the Pi, read 2026-12-13, about 10 Hz, 38 of 39 pivots in MANUAL, surface not recorded). Wheel torque = motor amps x 3.64 Nm (0.125 Nm/A x 34.29 x 0.85). 39 pivots of 0.5 s or more: after the first 0.5 s, median 8 A, highest 14 A (about 51 Nm at a wheel); in the first 0.5 s, median 16 A, 90th percentile 26 A (about 95 Nm), highest 44 A (about 160 Nm). Straight driving: 99th percentile 19 A (about 69 Nm), highest 73 A (bumps and launches, about 266 Nm). So a 90 Nm hub covers every logged pivot once it turns and most starts; the hardest starts, launches and bumps would be slower. The "about 280 Nm per wheel" peak is a rare spike, not what a pivot needs. 10 Hz logging misses spikes shorter than about 0.1 s.

4WD (Kevin, 2026-12-13, not decided): he would steer the front wheels to avoid skid-steer ruts. Front steering gives up the pivot in place that follow-me's lost-target search, waypoint ALIGN and heading hold use, and needs a steering actuator, new control code and four VESCs. Two driven wheels plus casters do not scrub on arcs; the turf damage is from pivots and wheel spin.

Software after this change (section 11 applies): `motor_poles` stays 14; `drive_gear_ratio` 45.71; `max_erpm` about 32,600; every eRPM threshold times 1.33 (45.71 / 34.29) to mean the same speed; TorqueGuard amp thresholds times about 1.25 (torque per amp at the wheel drops to 0.80 of today), then recalibrate from new drives; `wheel_ground_scale` re-checked. Every byte becomes about 1.22 times faster in m/s, so this is a motion change with a safety review.

### 12.3 Chosen layout: 7070, one 5.6:1 belt, 10T onto today's 20T (Kevin, 2026-12-13)

Shaft and chain (Kevin's screenshot, 2026-12-13): the jackshaft is from a "Jackshaft Kit 5/8 in x 12 in, 40/41/420 chain" (Amazon, pinkhatcat, bought 2025-06-30): 5/8 in keyed shaft (3/16 in key), two 5/8 in pillow blocks, #40 chain. The tooth counts in `config.py` (6:1, 14T to 20T, 10T to 40T) stand (Kevin).

Why 12.2 changed: a #40 40T sprocket with a 5/8 in keyed bore is not a stock part (stock 40BS40 bores start at 3/4 in), and it is about 170 mm across on the jackshaft. Taking the extra reduction in the belt leaves the jackshaft, its 20T and today's chain untouched.

Per side:

motor (7070 110 KV, 10 mm D shaft) -> HTD 5M belt, 20 mm wide, 16T to 90T (5.625:1) -> new short shaft (a second copy of the same jackshaft kit: 5/8 in keyed shaft cut to length, two 5/8 in pillow blocks) carrying the 90T and the kit's 10T -> #40 chain 10T to today's 20T on the jackshaft -> 10T to 40T as today -> wheel.

- Front reduction 11.25:1 (5.625 x 20/10), against 8.57 today and 11.43 in 12.2. Overall 45.0:1.
- Speed: motor ceiling 1.71 m/s at 46.8 V, 1.61 m/s at the 44 V cutoff. 1.6 m/s at byte 254 with `max_erpm` about 32,100.
- Torque: today's pivot peak needs about 7.2 Nm and 97 A from the 7070 (100 A maximum). Same margin as 12.2.
- Belt: 16T pitch diameter 25.5 mm, 90T 143.2 mm. Belt pull at the pivot peak about 570 N. Centre distance motor to short shaft at least about 155 mm so 6 teeth stay in mesh on the 16T (wrap 135 degrees); 180-200 mm is better. Kevin: 200 mm or less fits. Belt 650-5M (130 teeth) gives C = 183 mm; slot the motor mount about +/-5 mm for tension. Other lengths: 640-5M 178 mm, 680-5M 199 mm. L = 2C + pi(D+d)/2 + (D-d)^2/(4C).
- Short shaft: about 41 Nm peak. Chain pull at the 10T (#40, pitch diameter 41.1 mm) about 2,000 N, the same as today's first chain stage. The 10T runs a little rougher than the 14T (chordal action); the chain speed is unchanged.
- 90T hub: 16 mm bore, 5 x 2.3 mm keyway, on a 15.875 mm shaft with a 3/16 in (4.76 mm) keyway. Mill a stepped key from 5 mm key stock (4.76 mm in the shaft, 5 mm in the hub); set screw over the key, threadlocker.
- 16T on the 7070's 10 mm D shaft: set screw on the flat, threadlocker.
- Mounting: the 7070 is an outrunner, so the whole can turns and only the shaft-end cap is fixed. Flipsky's photos show 4 tapped holes in that cap close around the bearing (roughly a 40-45 mm circle); Flipsky publishes no drawing, so measure on arrival. No stock bracket fits: stepper/servo L-brackets have a centre hole (73 mm for NEMA 34) that swallows the pattern, and esk8 mounts clamp to skateboard trucks. Bracket (Kevin, 2026-12-13): 6061 angle, 10 mm thick, 100 mm legs, 50 mm and 45 mm wide pieces (AliExpress, one per shopper). Mill per bracket: a shaft/bearing-boss clearance hole, 4 motor holes with the motor turned so they sit diagonally (about 32 mm span across the width), and slots in the base along the belt line. Motor axis at least about 48 mm above the base's inner face so the 70 mm can clears it by 3 mm. Route the phase and hall leads away from the can and guard it from grass and grit.
- Tension order: the plate bolts to the frame through slots parallel to the belt (about +/-5 mm, a jack screw helps). Set the chain first by sliding the short shaft in the pillow-block slots, then the belt by sliding the motor plate. Line up the 16T and 90T faces with a straightedge.
- Chain: the 10T takes about 2 links less than today's 14T on the same loop, so the short shaft sits about 12 mm further from the jackshaft than today's gearbox output, or take 2 links out (one link plus a half link if needed).

AliExpress cart (2026-12-13, not ordered; about 493 USD with shipping):
- Flipsky 7070 110 KV D shaft, 2-pack, FLIPSKY Official Store, item 3256809860713856.
- 2x HTD 5M 16T steel, 10 mm bore, 21 mm (20 mm belt), MULGE Hardware Store, item 3256806993368122.
- 2x HTD 5M 90T aluminium, 16 mm bore 5 x 2.3 mm keyway, 21 mm (20 mm belt), AJF Mechanical Transmission Parts Store, item 3256807682363846.
- 3x HTD 5M belt 650-5M, 20 mm, rubber (one spare), Yinsheng store (Choice), item 3256806894900285.
- 2x 6061 aluminium angle 10 x 100 mm, 50 mm and 45 mm wide (motor bracket blanks), JiangHe Store (Choice), item 3256809451539017.

Not in the cart: 2x the jackshaft kit (Amazon; Claude in Chrome cannot open amazon.com), 5 mm key stock.

Software after this change (section 11 applies): `drive_gear_ratio` 45.0; `max_erpm` about 32,100; eRPM thresholds times 1.31 (45.0 / 34.29); TorqueGuard amp thresholds times about 1.27, then recalibrate from new drives; `wheel_ground_scale` re-checked. Motion change: safety review and Kevin's approval before it deploys.

## 13. Sources

- `config.py` (`VescConfig`, `TorqueGuardConfig`, `FollowMeConfig`), `pi_app/hardware/vesc.py`, `pi_app/control/rpm_plausibility.py`.
- `docs/gearing_memo.md`, `docs/wheel_speed_scale_2026-11-10.md`, `docs/can_vesc.md`, `docs/battery_settings.md`, `docs/fuse_plan_2026-11-15.md`, `docs/stand_test_2026-11-11.md`, `docs/gate_pass_design.md`.
- VESC motor-config backups of 2026-11-11, decoded with `tools/vesc_info.py` (`decode_mcconf`).
- Armed drive logs on the robot, `logs/arm_20261205_*` to `arm_20261213_*`.
