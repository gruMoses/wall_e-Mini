# Blind-depth floor (2026-12-17)

Status: built on branch `feat/blind-depth-crawl` (on top of `feat/blind-depth-floor`). NOT installed: it waits for an independent review by a second model.

Decisions (Kevin, 2026-12-17):

- The autonomous modes act when the corridor sees too little; MANUAL stays exactly as it is.
- The action is a CRAWL, not a stop. Asked "He is following you at dusk and his depth camera goes blind for a moment. What should he do?", Kevin answered "Slow to a crawl". The first build (`98f2704`) stopped; this branch replaces the stop with a crawl.

## 1. The finding

On 2026-12-17 Kevin drove through a gate in MANUAL at dusk (sun at -0.1 degrees), at 0.31-0.45 m/s. From 17:19:34.2 to 17:19:36.0 the depth corridor had almost no valid pixels (`logs/arm_20261217_171841.log` on the robot):

- `obstacle.depth_valid_pct` 0.0-0.5, `obstacle.corridor_valid_pct` 0.0-2.1, `obstacle.corridor_support_px` 0-1,500 (about 7,000 in the seconds before).
- `oak.depth_fps` stayed 15 and `vision_stale` stayed False.
- `obstacle.throttle_scale` stayed 1.0.

Kevin walked 2.4 m ahead of the robot the whole time. His detection set the distance (2.3-2.5 m). The corridor itself saw nothing.

Kevin's decision: the autonomous modes slow to a crawl when the corridor sees too little (see Status). MANUAL stays exactly as it is.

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

- Near the gate of the finding (GPS 30.29076, -95.29419): 8 of the 35 replay engagements of the first build that started while moving were within about 5 m of it, and 4 more within 12 m. The gate is close by geometry: posts inside 0.35 m, dark bars.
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

Code: `pi_app/control/blind_depth_floor.py`, applied in `Controller._apply_blind_depth_floor` and `Controller._blind_depth_cap_common`. Config: `ObstacleAvoidanceConfig.blind_depth_*` in `config.py`.

### 4.1 Each poll: blind, measured or thin

1. BLIND: the corridor rejected its reading (its own 8 % / support floor, unchanged) and the followed person does not explain it (4.3); or the quality sample is older than `stale_timeout_s`; or the quality read failed. Unknown is never clear.
2. MEASURED: accepted (or occupied by the person, 4.3) with an effective valid share of 10 % or more (`blind_depth_release_valid_pct`).
3. THIN: accepted or occupied, below 10 %.

### 4.2 Counting: a leaky bucket

- A bucket of seconds: blind time adds, measured time subtracts (`blind_depth_drain_rate` 1.0), thin time holds. It is capped at 0.5 s (`blind_depth_engage_s`).
- ENGAGE on a blind poll when the bucket is full. RELEASE on a measured poll when it is empty.
- Why a bucket: the first build restarted the blind count after any measured run of 0.2 s. A corridor that flickers 7 blind polls (0.47 s), 4 measured, again and again, is blind 64 % of the time and never engaged (review). With the bucket it engages in the second cycle: +0.47, -0.27, +0.33 = 0.53 s.
- Drain 1.0: the bucket fills when the corridor is blind more of the time than it is measured. A corridor measured at least every other poll still gives an obstacle reading at 7 Hz or more, and any measured poll that sees an obstacle acts at once.
- A blink of 1 or 2 frames (67-133 ms) never fills it; neither does a repeated 2-blind / 4-measured pattern (it drains as fast as it fills).
- No chatter: the hysteresis is the whole bucket (full to engage, empty to release) plus the level (blind under 8 %, measured from 10 %; 8-10 % holds). The cap means a 38 s blind stretch releases after 0.5 s of measured depth, not 38 s; a blind blink during the release delays it by its own length, it does not restart it.

### 4.3 The followed person

- The reader masks each person box (pixels at or beyond the person's range minus 0.5 m become 0) and those pixels then count as invalid in the corridor. A close person alone can push a good corridor under 8 %. The corridor's distance math and reject rule are NOT changed.
- New input: `masked_px`, the corridor pixels that had VALID depth (> `min_depth_mm`) before the mask and were zeroed by it, and `corridor_px`, the corridor's pixel count. The reader writes both with the other quality fields, under the same lock, on every poll (`OakDepthReader.get_corridor_quality()`).
- The rest of the corridor is `corridor_px - masked_px`. Its valid share is `rest_pct = support_px / rest`. A REJECTED poll is OCCUPIED (not blind) when `rest_pct` is at least 8 % (`min_valid_pct`, the corridor's own floor). Otherwise it is blind.
- Invariant: the reader counts `masked_px` and `corridor_px` on the same masked band, and a zeroed pixel (depth 0) is always inside the corridor, so `masked_px <= corridor_px` and `support_px <= corridor_px - masked_px`; counts that break it (or a negative count) make the poll BLIND, also an accepted one, never a clamp to "measured".
- Only pixels that had valid depth are taken out. A box pixel with no valid depth stays in the rest as invalid, so an area with no valid depth is never counted as seen. With dusk, low sun or a post around the person, the rest is itself mostly invalid and the poll stays blind.
- The person fills almost the whole corridor: the rest is then the corridor's invalid pixels plus whatever is beside the person. If the rest is under 8 % valid the poll is blind and the crawl applies, but at that range the person's own range sets the obstacle distance (the stop tier) and the 0.8 m stop zeroes forward, which is stricter. If every corridor pixel had valid depth and was the person (rest 0), there is no unseen area: occupied, and the person's range and the 0.8 m stop govern. Both are tested.
- Data (2026-12-13 16:12-16:14, the only FOLLOW_ME): Kevin at 2.3-2.6 m masked about 12,000-25,000 of a 40,000-66,000 px corridor. In the 16:12:44-49 blind stretch (sun 12 degrees behind the robot) the rest was 1.4-9.3 % valid: still blind, rightly. With Kevin close at 16:13:27 (1.5 m) the rest was 0.2-6.9 %: blind. Elsewhere the rest was 15-60 %. So by day the person does not make the rule engage, and the recorded FOLLOW_ME engagements are real blindness, not the person (5.2).
- Every masked person counts, not only the followed one: the mask covers every person with a range, and the stop tier covers each of them.

### 4.4 The action: a crawl

- While engaged, in an autonomous mode, the forward (common-mode) part of the command is the SMALLER of what the mode and every other law asked for and the crawl, `blind_depth_crawl_byte` = 13 bytes above neutral. A cap, never a boost: a forward below 13 bytes passes as is. The turn (differential) part passes, as at every obstacle law.
- Why 13: a blind MANUAL robot at full stick gets the stale-depth floor, `manual_stale_throttle_scale` 0.10 x 128 = 12.8, so 13 bytes; on the stand on 2026-12-17 full stick under that floor gave motor byte 139. So a blind autonomous robot is never faster than a blind MANUAL robot at full stick.
- It is a real crawl. Measured on the ground (VESC wheel speed, ground-scaled by `wheel_ground_scale`; MANUAL at 139/139 on 2026-12-12 15:39:49-50 and 2026-12-13 10:59:52-53): 0.13-0.14 m/s; median 0.133 m/s over 99 steady log lines at 13 bytes. The tracks turn from about 6 bytes (0.06 m/s), so 13 is well above what moves them (waypoint `motor_deadband_byte` is 12). Not measured by GPS.
- Everything stricter still wins: stale depth stops the autonomous modes (scale 0.0, the cap then has nothing to cut), and the detections floor, the 0.8 m person/animal stop and its hold, the camera start hold, the phone E-STOP and the route hold are untouched (tested).
- The entry is a normal slew decel ramp from the mode's speed down to the crawl (no hard stop). The release ramps through the slew limiter like every other release.
- FOLLOW_ME's speed loop takes the emitted (post-cap, post-slew) forward byte as its target, so it does not wind up against the crawl and does not surge after it. Tested with the real `FollowMeController` and a wheel-speed feedback: after 6 s at the crawl the correction stays under 1.5 bytes and the release never exceeds the free speed.

### 4.5 GATE_PASS

- The crawl (0.133 m/s) is above the pass's `stall_speed_mps` (0.117), so it would keep alive a pass that the stop (first build) ended through the stall check. So in GATE_PASS the engaged rule hands the pass `corridor_distance_m = None`, and the pass ends on its own `corridor_unmeasured` abort (one tick after the engagement; the floor's state is from the last tick). The crawl caps the ticks before it.
- An inf distance still aborts `corridor_unmeasured` on the first tick, as before. The BEV `low_valid` check is unchanged.
- A GO is refused while the rule is engaged (the same `_driving_abort` gate).
- The one real commit in the logs (2026-12-13 13:57, daylight, open gate) had 19-27 % valid all the way; the rule would not have engaged.

### 4.6 MANUAL

The state is tracked in every mode (telemetry, and a robot blind for 0.5 s in MANUAL crawls from its first autonomous tick), but MANUAL output never changes. A test replays 900 MANUAL ticks, including a 300-tick netting-mute episode, with a blind, a flickering, an occupied and no corridor quality, and with the rule disabled: the motor bytes, the scale and the slew outputs are identical, and the netting mute runs the same.

### 4.7 Where the reason shows

- Telemetry and run log: `obstacle.blind_depth` (engaged, applied, capped, crawl_byte, bucket_s, occupied, effective_pct, event, corridor_rejected, corridor_valid_pct and person_masked_px of this poll, also on a rejected poll).
- Journal: "blind depth floor ENGAGED in FOLLOW_ME: corridor blind (valid N %), forward capped to a crawl (13 bytes) until depth returns" and "blind depth floor released, crawl ends ...". At most one line per 2 s; changes in between are counted in the next line.
- Drive app, MORE panel status line: "camera blind (depth N %): crawling until depth returns".

## 5. Replay

`tools/blind_depth/` (extract, analyze, replay), run on the robot over all 66 arm logs of 2026-12-10 to 12-17. The replay imports the real module. Three streams:

- line: one sample per tick line (the first build's replay). Lines are 0.1-0.25 s apart and the robot polls at 15 Hz, so it sees only the last poll before each line.
- poll: the polls between lines rebuilt from the 1 Hz slow lines (`rej_d`: polls rejected with nobody in view, `recv_d`: all polls). Each second's unseen polls go into the gaps between its lines by length, and its unseen rejected polls next to the lines that saw a blind poll first. It added 2,650 rejected polls (6,775 of 158,072 polls against 4,125 of 96,848 lines). With a person in view a rejected poll is not in `rej_d`, so FOLLOW_ME stays line-level.
- mask: poll plus the person rule. The masked valid pixels are estimated per line from each logged detection: its box rows inside the band times its columns, times the valid share of its own depth ROI (`depth_valid_px / depth_roi_px`); the corridor size is `support_px / corridor_valid_pct`. An estimate: the real `masked_px` is logged from this branch on.

### 5.1 Results (moving at engagement; held = time engaged while moving)

| Mode, light | Moving | First build (stop, gap rule, line) | This build, line | This build, poll | This build, poll + person rule |
|---|---|---|---|---|---|
| FOLLOW_ME, low sun (the recorded minute) | 60 s | 2.0 / min, 11 % | 2.0 / min, 11.1 % | 2.0 / min, 11.3 % | 2.0 / min, 10.4 % |
| MANUAL as proxy, day | 1,149 s | 0.52 / min, 1.6 % | 0.47, 1.6 % | 0.47, 1.6 % | 0.37, 0.9 % |
| MANUAL as proxy, low sun | 605 s | 0.69 / min, 4.0 % | 0.69, 4.0 % | 0.89, 3.8 % | 0.79, 3.4 % |
| MANUAL as proxy, dusk | 578 s | 1.14 / min, 4.9 % | 1.04, 4.4 % | 1.14, 4.4 % | 1.04, 3.2 % |
| MANUAL as proxy, night | 118 s | 2.54 / min, 60 % | 4.06, 57 % | 2.54, 61 % | 2.54, 61 % |
| GATE_PASS, day + low sun | 21 s | 0 | 0 | 0 | 0 |

- The polls between lines change little: the blind time was already in the lines (the bucket integrates time, so the order of polls inside a second hardly matters). Night line-only shows more engagements (4.06) because the line sampling cut the long night stretches into pieces; the poll stream joins them again.
- The person rule cuts day and dusk held time by a third (Kevin was in view during much of the MANUAL driving) and leaves the night and the FOLLOW_ME engagements: those were blind beside the person too.
- FOLLOW_ME, every engagement (poll + person rule): 2026-12-13 16:12:44.8, following Kevin at 2.3 m at 0.85 m/s, sun 12 degrees behind the robot, 5.4 s engaged; 16:13:27.4, Kevin at 1.6 m, 0.34 m/s, 1.6 s, ending as Kevin switched to MANUAL. Both now crawl instead of stopping.
- The finding replayed (poll + person rule): Kevin at 2.4 m explained the 7-8 % polls from 17:19:33.0 (occupied); the corridor then went to 0-2 % with the rest invalid too; engaged at 17:19:34.50, released at 17:19:36.84 when it held 10 % again. 2.3 s at the crawl.

## 6. What it means for a dusk FOLLOW_ME walk

Using MANUAL at dusk as the proxy: a crawl about once a minute, typically 2-3 s, about 3-4 % of the walk. On the one real FOLLOW_ME (low sun) 2 crawls in a minute, 10 % of the walk. At night, autonomous driving is mostly at the crawl (61 % of the time). This is the price of "unknown is never clear" with today's stereo filter. It is a finding for Kevin, not something tuned away here.

## 7. What it does not cover

- Pivots and reverse: they still pass while blind (forward part only, as at the 0.8 m stop). A pivot sweeps the front corners, where the camera cannot see at all, blind or not.
- The corners and the low rows the camera never sees (low bodies within about 1.3 m, the front corners), with or without depth.
- A corridor that is measured but thin (8-15 % valid at dusk). It reports an obstacle only if it has about 2,000 valid near pixels.
- The rows outside the corridor band (below 0.28 m and above 0.71 m at 1 m range). Low objects and wires are the BEV's job in GATE_PASS and nobody's job in the other modes.
- Inside a person's box, only what the margin keeps (pixels nearer than the person's range minus 0.5 m); the person stop covers the person.
- BRIDGE_CROSS strips a pivot after the obstacle layer and the slew (`_bridge_strip_pivot`, on `main`): a scaled arc can become one track forward. This affects the crawl and the 0.8 m stop alike. Not changed here.
- MANUAL: unchanged by decision.
- Not verified on the robot: no field run, no stand test. The person rule in the replay uses an estimate of the masked pixels; the real value is logged from this branch on. The FOLLOW_ME data is one minute in low sun. There is no WAYPOINT_NAV, route-leg or dusk FOLLOW_ME data.
- The stereo filter, `camera_fps`, the person stop, the stop hold and the netting mute are not changed.
