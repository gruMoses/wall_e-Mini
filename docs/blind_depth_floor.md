# Blind-depth floor (2026-12-17)

Status: built on branch `feat/blind-depth-floor`. NOT installed. It waits for Kevin to see the replay numbers below and for an independent review by a second model.

## 1. The finding

On 2026-12-17 Kevin drove through a gate in MANUAL at dusk (sun at -0.1 degrees), at 0.31-0.45 m/s. From 17:19:34.2 to 17:19:36.0 the depth corridor had almost no valid pixels (`logs/arm_20261217_171841.log` on the robot):

- `obstacle.depth_valid_pct` 0.0-0.5, `obstacle.corridor_valid_pct` 0.0-2.1, `obstacle.corridor_support_px` 0-1,500 (about 7,000 in the seconds before).
- `oak.depth_fps` stayed 15 and `vision_stale` stayed False.
- `obstacle.throttle_scale` stayed 1.0.

Kevin walked 2.4 m ahead of the robot the whole time. His detection set the distance (2.3-2.5 m). The corridor itself saw nothing.

Kevin's decision: the autonomous modes slow to a crawl or stop when the corridor sees too little. MANUAL stays exactly as it is.

## 2. How it works today

### 2.1 The corridor (`OakDepthReader._poll_depth`)

- The corridor is the middle 50 % of the rows, cut to the robot's width (0.82 m) at each pixel's own depth. Pixels with depth 0 count as inside it.
- Person boxes are masked first: inside a box, pixels at or beyond (person range - 0.5 m) are set to 0. They then count as invalid.
- Valid = depth > `min_depth_mm` (350 mm).
- `corridor_valid_pct` = valid pixels / corridor pixels. `corridor_support_px` = valid pixels (before the speckle filter).
- The reading is REJECTED when `corridor_valid_pct < min_valid_pct` (8 %) or the valid pixels are fewer than the support floor, max(400, 2 % of the corridor) = about 1,400-2,000 px.
- An accepted reading is the k-th nearest valid depth, k = max(support floor, 5 % of the valid pixels). So the smallest obstacle the corridor can report at all is about 2,000 near pixels, in a corridor that is at least 8 % valid. Below that it cannot report an obstacle. That is the natural "too little to see with", and the rule uses it as is.
- A rejected reading gives distance inf. With no person or animal in view, the reader publishes inf as a fresh, CLEAR reading, and does NOT refresh the stats (`DepthStats` keeps the last accepted values). With a person or animal in view, the stop tier lowers the distance to that detection's range and the stats are refreshed.

### 2.2 The throttle scale (`ObstacleAvoidanceController.compute_throttle_scale`)

- Stale depth (age > 0.5 s): MANUAL 0.10 (`manual_stale_throttle_scale`), autonomous 0.0.
- Fresh: autonomous 1.0 beyond 1.5 m, linear to 0 at 0.4 m. MANUAL has its own curve with a 0.15 creep floor.
- Distance inf ("clear") gives 1.0 in every mode.
- `Controller._detections_floor_reason` caps the scale at the stale floor when detections are not live (first packet of a session in every mode; stale detections in MANUAL and GATE_PASS).
- The depth stall watchdog restarts the camera when no depth FRAMES arrive for 2 s. A blind corridor still delivers frames, so it never fires.
- The netting mute is MANUAL only and does not reach the autonomous modes.

### 2.3 What each autonomous mode does today with a blind corridor

| Mode | Today, corridor rejected for seconds |
|---|---|
| FOLLOW_ME | The followed person is always in view, so the distance is the person's range (finite). Scale 1.0 beyond 1.5 m. It drives on at full follow speed, blind beside and in front of the person. This is the 2026-12-13 16:12 case below. |
| WAYPOINT_NAV | Distance inf, scale 1.0: it drives at cruise speed, blind. No log has a WAYPOINT_NAV run in this window. |
| Route legs (EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN, BRIDGE_CROSS) | Same scale as WAYPOINT_NAV: blind = full speed. Never run in the logs. |
| GATE_PASS (SURVEY, AIM, COMMIT) | Aborts `corridor_unmeasured` on the FIRST tick the distance is inf (`GatePassController._driving_abort`). The BEV `low_valid` check (40 % valid, 20 % near-valid) holds neutral and aborts after 0.5 s. Only a person or animal beyond the 2.5 m cone makes the distance finite and hides a blind corridor from the corridor check. |

## 3. The data

### 3.1 What exists

- The fields `corridor_valid_pct` / `corridor_support_px` are logged since 2026-09-19 and 2026-10-08 (`log_gating.py`). But the robot keeps arm logs only from 2026-12-10 (66 files). Older logs on the Mac are two netting and RC-fault sessions; not used.
- Moving (wheel speed >= 0.10 m/s) in that window: MANUAL 41 min, FOLLOW_ME 60 s (2026-12-13 16:12-16:14), GATE_PASS 21 s (one full commit, 2026-12-13 13:57), WAYPOINT_NAV and route legs 0.
- So the autonomous data is thin. MANUAL driving stands in for what the camera sees on the same ground. It does not have the follow-me person mask.
- Logging catch: on a rejected poll with nobody in view, the stats in the log are the last ACCEPTED values. So a log line is counted blind when its distance is inf, or when the distance is finite and `corridor_valid_pct` < 8.
- Light is split by the sun's elevation at the robot (30.29 N, 95.29 W): day >= 15 degrees, low sun 5-15, dusk 5 to -6 (sunset and civil twilight), night below -6.

### 3.2 Distributions while moving

| Mode, light | Moving | Corridor blind | Measured valid % p5 / p25 / p50 | Support px p5 / p50 |
|---|---|---|---|---|
| MANUAL, day | 1,149 s | 1.7 % | 13.5 / 21.9 / 30.2 | 5,782 / 9,116 |
| MANUAL, low sun | 605 s | 3.1 % | 13.2 / 26.3 / 30.8 | 6,158 / 11,730 |
| MANUAL, dusk | 578 s | 3.6 % | 9.9 / 18.6 / 26.8 | 5,284 / 8,859 |
| MANUAL, night | 118 s | 47.7 % | 8.4 / 10.6 / 15.5 | 7,527 / 14,173 |
| FOLLOW_ME, low sun | 60 s | 13.6 % | 10.6 / 18.6 / 23.5 | 5,633 / 8,395 |
| GATE_PASS, day | 20 s | 0.0 % | 17.3 / 18.9 / 22.4 | 7,031 / 7,846 |

Share of moving time at dusk (MANUAL): blind 3.6 %, 8-10 % valid 4.9 %, 10-15 % 10.1 %, 15-20 % 13.0 %, 20-30 % 28.8 %, 30 % and more 39.6 %.

Blind stretches (consecutive blind log lines while moving): at dusk 45, of which 16 lasted 0.5 s or more and 1 lasted 2 s or more (longest 2.6 s, the gate of the finding). At night 34, 18 of 1 s or more, longest 7.9 s (9.4 m driven blind).

### 3.3 Where the blind stretches are

- Near the gate of the finding (GPS 30.29076, -95.29419): 8 of the 35 replay engagements (section 5) that started while moving were within about 5 m of it, and 4 more within 12 m. The gate is close by geometry: posts inside 0.35 m, dark bars.
- Facing a low sun: 2026-12-15 16:40, sun at 7 degrees, heading 224 degrees (the sun was at about 228 degrees). 7.3 s blind, 20 m east of the gate, nobody in view.
- Open ground at night: 2026-12-11 18:46-18:47 (sun -18 degrees), 38 s of a 60 s stretch blind at 0.65 m/s.
- Open ground at dusk: on 2026-12-15 17:05 (sun 2 degrees) the parked corridor sat at 8.0-8.5 % for minutes, right on the floor, with nothing in front.
- Netting over the lens reads as dense near depth, not blind. No engagement here is netting.

### 3.4 Before and after the stereo filter change of 2026-12-13

The confidence threshold 150 and left-right check 5 went live with `afbf116`; the first log with it is `arm_20261213_094906.log`. MANUAL, moving, median corridor valid % (blind share):

| Light | Before | After |
|---|---|---|
| Day | 34.8 % (1.1 %) | 27.1 % (2.2 %) |
| Low sun | 44.5 % (0.4 %) | 30.5 % (4.0 %) |
| Dusk | 43.9 % (2.5 %) | 24.4 % (3.9 %) |
| Night | 12.8 % (53 %) | 27.7 % (16 %, only 17 s) |

The filter cut the valid share by about a quarter in the day and by 30-45 % in low sun and at dusk, and the blind share rose. The routes are not the same before and after, so this is a trend, not a measurement. The filter is not changed here.

## 4. The rule

Code: `pi_app/control/blind_depth_floor.py`, applied in `Controller._apply_blind_depth_floor`. Config: `ObstacleAvoidanceConfig.blind_depth_*` in `config.py`.

1. BLIND sample: the corridor rejected its reading (its own 8 % / support floor, unchanged), or the quality sample is older than `stale_timeout_s`, or the quality read failed. Unknown is never clear.
2. ENGAGE after 0.5 s blind (`blind_depth_engage_s`), on a blind sample. A measured stretch shorter than 0.2 s (`blind_depth_gap_s`, 3 polls) does not restart the count, so a corridor that flickers (published as clear on most polls) still engages.
3. While engaged, in an autonomous mode, the obstacle scale is capped at 0.0 (`blind_depth_autonomous_scale`). It is a `min()` after every other law: the person stop, the stop hold, the stale floor and the detections floor are untouched, and whichever is stricter wins.
4. RELEASE when every sample for 0.5 s (`blind_depth_release_s`) is measured AND at least 10 % valid (`blind_depth_release_valid_pct`). Any blind or thin sample restarts the count. The release then ramps through the slew limiter like every other stop release.
5. MANUAL: the state is tracked (telemetry, and a robot blind for 0.5 s is stopped on its first autonomous tick), but the scale is never touched. A test replays 900 MANUAL ticks with a blind, a flickering and no corridor quality, and the motor bytes, the scale and the slew outputs are identical.

### 4.1 Why these numbers

- Stop, not crawl, in every autonomous mode: a blind corridor carries no more information than a stale one, and stale depth already stops the autonomous modes (0.0). A crawl would be autonomous motion on no evidence. The forward part only is removed: a pivot in place passes, as at the 0.8 m stop, so FOLLOW_ME can still turn toward Kevin.
- 0.5 s: the same budget the system already gives to "no depth at all" (`stale_timeout_s`). Blind travel before the stop: 0.66 m at FOLLOW_ME's top ground speed (1.31 m/s), 0.45 m at its usual 0.9 m/s, about 0.2 m at waypoint cruise and gate commit (0.4 m/s). A blink of 1-2 frames (67-133 ms) never reaches it.
- Floor: the corridor's own reject rule. It is the point where the reader already publishes "clear" for "unknown", and below it the corridor cannot report an obstacle at all. No new threshold.
- 10 % for 0.5 s to release: an open corridor at dusk can sit at 8.0-8.5 % for minutes. With release at 8 % the dusk replay engaged 29 times instead of 21.

### 4.2 GATE_PASS

The rule applies in GATE_PASS, with the same numbers. No exemption.

- The gate-pass design already demands a measured corridor on every driving tick: an inf distance aborts `corridor_unmeasured` on the first tick, before this rule could act. So the rule cannot break a pass that the design allows.
- It acts only when a person or animal beyond the 2.5 m cone makes the distance finite while the corridor is blind. It then stops forward, and the pass aborts on its own stall check about 0.8 s later.
- The one real commit in the logs (2026-12-13 13:57, daylight, open gate) had 19-27 % valid all the way; the rule would not have engaged.
- Finding, not changed here: at dusk the corridor goes blind between the posts of the gate of the finding. Without a person in view, today's `corridor_unmeasured` abort would end a COMMIT there on the first blind tick, rule or no rule.

### 4.3 Where the reason shows

- Telemetry and run log: `obstacle.blind_depth` (engaged, applied, blind_s, release_s, event, corridor_rejected, corridor_valid_pct of this poll, also on a rejected poll).
- Journal: "blind depth floor ENGAGED in FOLLOW_ME: corridor blind 0.5 s ..." and "blind depth floor released ...". At most one line per 2 s; changes in between are counted in the next line.
- Drive app, MORE panel status line (where the person stop hold already shows): "camera blind (depth N %): stopped until depth returns".
- Reader: `OakDepthReader.get_corridor_quality()` now writes the quality on every poll, also on a rejected one. Nothing else in the reader changes (the stats and the published distance are as before).

## 5. Replay

`tools/blind_depth/` (extract, analyze, replay), run on the robot over all 66 arm logs of 2026-12-10 to 12-17. One log line is one sample (lines are 0.1-0.25 s apart; the robot polls at 15 Hz), so times are good to about one line. The replay imports the real module.

| Mode, light | Moving | Engaged (moving) | Per minute | Held while moving | Longest |
|---|---|---|---|---|---|
| FOLLOW_ME, low sun | 60 s | 2 | 2.0 | 6.7 s (11 %) | 5.7 s |
| GATE_PASS, day + low sun | 21 s | 0 | 0 | 0 | - |
| WAYPOINT_NAV, route legs | 0 | - | - | - | - |
| MANUAL as proxy, day | 1,149 s | 10 | 0.52 | 18.6 s (1.6 %) | 5.9 s |
| MANUAL as proxy, low sun | 605 s | 7 | 0.69 | 24.3 s (4.0 %) | 7.3 s |
| MANUAL as proxy, dusk | 578 s | 11 | 1.14 | 28.4 s (4.9 %) | 154 s, mostly parked |
| MANUAL as proxy, night | 118 s | 5 | 2.54 | 71.0 s (60 %) | 38 s |

The longest three while moving:

1. 2026-12-11 18:46:37, night (sun -18 degrees), MANUAL at 0.65 m/s on open ground 60 m east of the gate, nobody in view. 38 s engaged, 37 s of it driving. The rule would have stopped after 0.32 m.
2. 2026-12-11 18:47:19, the same night drive, 0.98 m/s, 20 m east of the gate. 9.9 s.
3. 2026-12-15 16:39:59, low sun (7 degrees) straight ahead (heading 224 degrees), 0.83 m/s, 20 m east of the gate. 7.3 s. Then the gate of the finding, 2026-12-17 17:19:30, 7.3 s.

Every FOLLOW_ME engagement (the only FOLLOW_ME in the window):

- 2026-12-13 16:12:44.6, sun 12 degrees behind the robot, following Kevin at 2.4 m at 0.93 m/s. The corridor was 0.0-6 % valid for 2.4 s and again for 3.0 s; the robot drove 4.6 m with the corridor blind. The rule engages after 0.46 m and holds 5.7 s.
- 2026-12-13 16:13:27, 0.39 m/s, Kevin at 1.7 m; 1.7 s, ending as Kevin switched to MANUAL.

The finding replayed as FOLLOW_ME (`replay.py` trace): blind from 17:19:33.7 (two short blind lines before that are under the gap), engaged at 17:19:34.27 after 0.56 s and 0.2 m, the corridor measured again at 17:19:36.29, released at 17:19:37.84 (the corridor stayed at 8.4-10.9 % for 1.5 s at dusk before holding 10 %). Stopped for 3.6 s.

Sensitivity (MANUAL dusk, engagements per minute of driving): engage 0.3 s 1.45, 0.5 s 1.14, 1.0 s 0.42. Release at 8 %: 29 engagements, at 10 %: 21, at 12 %: 17 (but the 2026-12-15 dusk park then holds for 385 s).

## 6. What it means for a dusk FOLLOW_ME walk

Using MANUAL at dusk as the proxy: a stop about once a minute (1.14 a minute), typically 3 s, about 5 % of the walk. FOLLOW_ME also masks the followed person out of the corridor, which lowers the valid share further; on the one real FOLLOW_ME (low sun, not even dusk) the rule held 11 % of the walk, 2 stops in a minute. At night, autonomous driving is mostly stopped (60 % of the time). This is the price of "unknown is never clear" with today's stereo filter. It is a finding for Kevin, not something tuned away here.

## 7. What it does not cover

- A corridor that is measured but thin (8-15 % valid at dusk). The corridor then reports an obstacle only if it has about 2,000 valid near pixels. A real obstacle at 1 m with only 8 % of its pixels valid is at that edge.
- The rows outside the corridor band (below 0.28 m and above 0.71 m at 1 m range). Low objects and wires are the BEV's job in GATE_PASS and nobody's job in the other modes.
- The followed person's own box: masked from the corridor by design; the person stop covers the person.
- MANUAL: unchanged by decision.
- Not verified on the robot: no field run, no stand test. The replay uses log lines, not polls, and the FOLLOW_ME data is one minute in low sun. There is no WAYPOINT_NAV, route-leg or dusk FOLLOW_ME data.
- The stereo filter, `camera_fps`, the person stop, the stop hold and the netting mute are not changed.
