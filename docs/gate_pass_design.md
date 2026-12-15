# Design: Gate Pass v1

Status: Phase 1 signed off (Opus and Grok, 2026-12-12). Phase 2 (section 10) wires it into the controller, the vision thread and the phone, on branch `gate-pass-v1`; it is not pushed and has not moved the robot. The robot geometry was tape-measured by Kevin on 2026-12-12 (section 0b); no Phase 2 geometry placeholder is left.

The robot drives itself through an open farm gate: straight through, slowly, and stops on the far side in MANUAL. The camera finds the opening in a bird's-eye grid built from the depth frame. The robot lines up while it can still see both posts, then holds its gyro heading and counts wheel distance through the part the camera cannot see.

Safety rules that apply here come from `CLAUDE.md`, "Safety principle (Kevin, 2026-09-27)": autonomous input must not cause human harm. GATE_PASS is an autonomous mode and keeps every protection FOLLOW_ME and WAYPOINT_NAV keep.

## 00. SURVEY -> AIM -> COMMIT replaces ALIGNING (2026-12-13)

This supersedes ALIGNING and its handoff everywhere below (sections 5, 8 and 9 still describe the old states as history). Why: ALIGNING judged the gate from single frames while moving. At 15:57 on 2026-12-13 a dual opening jittered between frames, and the pass launched and then aborted mid-drive. Deleted: `gate_track`, `lane_jump`, the moving `ground_mismatch` hold, `not_aligned`, the 3-poll handoff streak, the wide-gate handoff, and the single-frame `gap_lost` in COMMITTING. The six conditions come from the Grok Build safety review. Code: `GatePassController` and `evaluate_survey` in `pi_app/control/gate_pass.py`. Tests: `pi_app/tests/test_gate_pass_survey.py`.

- **SURVEY.** The robot is parked (v 0, yaw 0) for 1.5 s, 2.0 s at most, with at least 12 frames spanning 1.0 s. At least 80 % of ALL frames must be OPEN with both edges within 0.15 m and the gate distance within 0.30 m of the OPEN medians. A survey that fails is refused parked, with the reason in `exit_detail`.
  - Missing RGB fails closed (`survey_no_rgb`, live only: `require_rgb_in_survey`). Two rail-vetoed frames refuse.
  - The opening must lie inside the gate seen closed (WATCH).
  - Grok 1: each side keeps 0.20 m after `tan(3.0 + 2.5 deg) * (z + 1.13 m)` and 0.15 m edge tolerance.
  - Grok 6: `commit_d = z + 1.13 + 4.9 m`, refused over `max_commit_distance_m` (11.0) and never shortened.
  - Grok 2: a bearing over 20 deg is refused.
- **AIM.** At more than 3 deg off, the robot pivots in place on the IMU (v 0). It aborts on these:
  - the wrong sign (3 deg the wrong way);
  - runaway (turn above the bearing + 5 deg);
  - creep (mean wheel speed above 0.05 m/s);
  - no 1 deg of progress in 2 s;
  - timeout (8 s);
  - no fresh BEV frame for 0.3 s.

  After every pivot, the robot waits for the yaw rate to settle, then runs one parked re-survey. The re-survey must find the first opening rotated by the measured yaw: one lane inside the other within 0.30 m. It tracks that plane (`gate_search_hint_m`). If it is still over 3 deg off, the pass is refused.
- **COMMIT.** The heading is captured once, at a yaw rate of 3 deg/s or less. The robot then drives straight on the IMU hold for `commit_d`.
  - Grok 3: the frozen lane aborts on 2 of the last 3 frames with OCCUPIED or in-lane UNKNOWN cells. The RGB rail check runs on the frozen lane (`commit_rail_lane` -> `analyze_gate_bev(rail_lane=...)`), also 2 of 3. `low_valid`, `tilt` and `ground_mismatch` hold neutral and abort after 0.5 s.
  - Grok 5: no fresh BEV frame for 0.3 s aborts.
  - Grok 6: the stall timer starts when the slewed command crosses 0.117 m/s; the wheels must cross it within 0.8 s. Backstop: below it for 2.0 s while not holding.
- **Grok 4.** SURVEY, AIM and COMMIT are all "driving" (mode GATE_PASS). The 0.8 m stop, PersonStopHold, the 2.5 m cone, unknown range, the 1.50 m mast ceiling, the 1.0 m corridor and stale vision, depth, heading and odometry apply in all three. Every abort zeroes v and yaw.
- **Known limits.** Mind both of these when staging the robot.
  - The margin rule needs about 2.1 m of lane at 1.5 m and 2.35 m at 3.0 m. The 1.35 m field gate is always refused (`margin_too_small`); the 2.65 m red gate passes.
  - If the far post is outside the camera view in the first survey, the bearing undershoots. The one re-survey then refuses (`aim_not_converged`): the robot has turned but never driven. A fence about 15 deg off square loses its plane even in the tracked window.
- **Auto-record.** `GatePassAutoRecorder` (`pi_app/hardware/gate_pass_recorder.py`, wired in `oak_viewer.py`, `config.gate_pass.auto_record`) records every pass. It runs from the start request to 5 s after the end, labelled `auto_gate_pass`. It skips a pass while a manual recording runs or below 1 GB free. It only reads `get_gate_pass_status()`.

## 00a. Evening sky and "NO WIRE ABOVE" (2026-12-15)

**What went wrong.** At sunset an open 2.8 m gate read `too_narrow` (0.5 to 1.1 m), in 25 of 25 recorded frames. Blank sky gives stereo nothing to match, so it fills the hole with the distance of the gate posts (3.4 m), also between bare treetop twigs. That smear is 1.40 to 1.50 m high, just under the 1.50 m mast ceiling. The RGB sky mask removes the blank part. It keeps the part next to twigs, because a dark pixel is within 1 px.

**Why the robot may not decide this alone.** Some gates have a wire across at that height (Kevin, 2026-12-15). Stereo does not see a thin level wire: 2.5 mm at 3.4 m is 0.3 px, and it runs along the stereo baseline, so it gives no disparity. In an overexposed sky the colour picture can lose it too. A smear and a wire then look the same. The stereo confidence map does not separate them either.

**The rule.** The operator looks and starts with ALREADY OPEN, NO WIRE ABOVE (`{"step": "already_open", "overhead_clear": true}`, only a JSON true counts). For that one pass, a return that is at or above 1.20 m and within 7 px of masked sky is neither an obstacle nor proof of free space.
- GO stays a separate step.
- WATCH GATE and route gates never carry the statement: nobody looks at that moment.
- Below 1.20 m nothing changes. The RGB rail veto, the survey and every stop stay as they are.
- Every start sets the statement again, so no pass inherits it.

**Replay** of 23 recordings (about 600 frames). Without the statement, the grid is the same as before in every frame. With it, two runs change, both of the open gate on 2026-12-15 (0 % to 100 % OPEN, and 7 % to 37 %). Grok review 9f7417cf: ship, after two changes.

**Not fixed by this.**
- `low_valid` flicker at 17:08: usable depth closer than 6.5 m was 19 to 20 % of the picture, and the floor is 20 % (`min_near_valid_frac`). Do not lower the floor. Test the stereo confidence threshold first (150 since 2026-12-13).
- Thin posts: a T-post 5 m ahead, 1.5 m past the gate, had no depth of its own; the camera read the trees behind it. Look at the ground behind the gate before GO.

## 0. Review fixes folded into this spec (2026-12-12)

MUST-FIX, now the contract:

1. Three-state BEV cells (`UNKNOWN`, `FREE`, `OCCUPIED`). `FREE` needs valid depth evidence (ground or far returns in the driving envelope) and must not be occupied. A candidate lane with any `UNKNOWN` column is never `OPEN`. `corridor_distance_m` that is `None`, non-finite or rejected aborts `"corridor_unmeasured"` on that tick in `ALIGNING` / `COMMITTING`.
2. Tighter heading abort. Default `heading_abort_deg` is 3.0. `GatePassConfig.__post_init__` rejects a config whose max lateral drift at abort exceeds `(min_clear_width_m - robot_width_m) / 2`.
3. BEV stays active in `COMMITTING`. Abort the same tick if any still-visible column of the committed lane becomes `OCCUPIED` or `UNKNOWN`. `ALIGNING -> COMMITTING` needs 3 consecutive fresh polls that meet the handoff gate.
4. `obstacle_max_height_m` is a Phase 2 measurement (robot height including the GPS plate). 1.5 m is a placeholder. The replay tool must run at 1.0 m and 1.5 m.
5. Stall / collision compare measured wheel speed to configured `commit_speed_mps`, never to the last emitted `commanded_mps`. Reverse wheel speed or a sudden drop from moving aborts `"collision"`.
6. Phase 2 controller wiring uses `_is_autonomous_mode()` so `GATE_PASS` is included everywhere FOLLOW_ME / WAYPOINT_NAV are treated as autonomous (section 10).
7. Person-clear requires `vision_fresh` for the whole clear window. Stale vision never counts as `stop_tier=()`. A `"person"` abort zeroes yaw on that tick.
8. BEV x-origin is the chassis centreline (`camera_x_offset_m`). If `"go"` and an abort condition are both true on the same tick, abort wins (`ABORTED`, `drive=False`).

Phase 1 code review (Opus, 2026-12-12, of `d7d7ec3`), now the contract:

9. Far-free evidence follows the ray. A return frees the nearer cells on its own bearing only (bearing bins one image column wide), not the nearer cells of its x-column: a ray off the axis crosses other columns on its way out. Each cell records whether its centre bearing is inside the image (`BevGrid.in_fov`); a cell outside it is never `FREE`. Before this, a dark or shiny object with no depth return read OPEN at the gate plane and off the axis.
10. Every in-FOV cell from the nose to the gate plane must be `FREE` (`column_min_free_frac` 1.0, counted over in-FOV cells). The old rule let half of them be `UNKNOWN`.
11. The tick that enters ALIGNING drives, so it passes every driving abort first (corridor, depth, heading, odometry). In WATCHING_OPEN the start waits; on GO the pass aborts (abort beats GO).
12. COMMITTING drops the direct-return-at-the-gate-band rule (that band soon lies nearer than the nearest visible ground, about 1.1 m, so a clean pass aborted `"lane_blocked"` with 0.7 m to go, the rear still in the gateway) and checks every in-FOV cell out to the remaining travel. COMPLETE is checked before the lane.
13. `gate_track` keeps its reference for 0.5 s (it was refreshed every poll and never fired). Watch motion counts travel in both directions. GO outside CONFIRM_OPEN is refused. Geometry caches are bounded.

SHOULD-FIX, now the contract: `request` is a `GatePassRequest` enum; `analysis is None` in a driving state aborts `"depth_stale"`; ground floor stays 0.15 m; look-ahead `z_far = max(z_gate + look_ahead_past_gate_m, committed_distance_m)`.

## 0b. Robot measurements (Kevin, tape on the robot, 2026-12-12)

| Measurement | Value | Parameter |
|---|---|---|
| Total height with the GPS plate | 54.25 in = 1.378 m | `obstacle_max_height_m` = 1.50 (12.2 cm above the robot) |
| Camera to the rear of the chassis / mast | 44.5 in = 1.130 m | `camera_to_rear_m` = 1.13 |
| Camera lateral offset | 0.0 (centred) | `camera_x_offset_m` = 0.0 |
| Camera height off the ground | 19.25 in = 0.489 m | `camera_height_m` = 0.489 (the snapshot ground-plane fits gave 0.488-0.494 m) |
| Robot width | 33.375 in = 0.848 m | `GatePassConfig.robot_width_m` = 0.85. `ObstacleAvoidanceConfig.robot_width_m` (the corridor) stays 0.82 in this change |

With the measured width and rear, `heading_abort_deg` 3.0 fails the clearance check (drift 0.08 + tan 3.0 deg x 2.43 m = 0.207 m against a half-clearance of (1.25 - 0.85) / 2 = 0.200 m). It is now **2.5 deg** (drift 0.186 m, 0.014 m spare). `min_clear_width_m` stays 1.25 m, so the 1.35 m open red gate of the snapshots still passes. The 1.50 m ceiling keeps the 1.2 m line of the open snapshot as an obstacle (OPEN 1.35 m, section 3.3).

The values live in `config.GatePassConfig` and are also the defaults of `pi_app.control.gate_pass.GatePassConfig`; a test pins that the two agree.

## 1. Scope

### 1.1 In scope (v1)

- A straight-through farm gate: tubular steel (like the red 12 ft gate of the snapshots) or a welded-wire panel gate, hinged on a post, opened by a person.
- The robot is parked by the operator 2.0 m to 4.0 m in front of the gate, roughly facing it (within 20 degrees of the opening's centre).
- The opening, seen straight along the robot's heading, is at least `min_clear_width_m` = 1.25 m wide (robot 0.85 m, measured 2026-12-12, plus 0.20 m each side), from the robot's nose to `look_ahead_past_gate_m` = 2.0 m beyond the gate plane, at every height from `obstacle_min_height_m` to `obstacle_max_height_m`.
- Near-level ground: the camera's gravity tilt is at most 5 degrees and the ground ahead fits the camera pose (section 2.6).
- The robot ends on the far side, stopped, in MANUAL.

### 1.2 Not in scope (v1), with the hook for later

| Not in v1 | Why | Hook left in v1 |
|---|---|---|
| 2-wire electric fence "gates" (auto-detect that the wires are down) | Depth does not see a 4 mm wire reliably. The open snapshot shows a thin line at 1.2 m that is found over 0.6 m of a 1.35 m span and missed over the rest (section 3.3). | `analyze_gate_bev()` takes an optional `extra_blockers` mask (bool, same shape as the grid). A later RGB wire check ORs its cells in. v1 passes `None`. |
| S-curve repositioning (gate at an angle, jogged approach, inner fence in the way) | Needs path planning around obstacles and a larger blind-zone model. | `GateAnalysis` reports every free run, not only the chosen one (`free_runs`), so a planner can choose. v1 uses one straight lane only; a jog is PARTIAL. |
| Man gates with about 5 cm (2 in) of clearance each side | The heading-hold error budget (section 5.6) needs 0.215 m per side. A tight gate needs side sensors, a rolling costmap or a 2D LiDAR. | The robot-frame BEV grid is the costmap seed: `BevGrid` carries cell size and origin so a later rolling map can accumulate it with odometry. |
| Reverse through a gate, or a turn after the gate | No rear sensors (as in `docs/backup_pump_design.md`). | None. |
| Gates on a slope or a slope change at the gate | Height-above-ground is wrong when the ground ahead is not the ground under the robot. | `CameraPose` is a separate input; a later ground-plane fit can replace it. |

## 2. Robot-frame bird's-eye-view (BEV) occupancy grid

### 2.1 Input

- `depth_mm`: the raw CAM_A-aligned depth frame, `uint16`, 400 x 640, millimetres, 0 = invalid. Source: `OakDepthReader.get_latest_depth_frame()` (the same frame the corridor uses, before any person mask).
- `intrinsics`: `(fx, fy, cx, cy)` from `OakDepthReader.get_intrinsics(640, 400)`. Never from an FOV constant (`docs/camera-calibration.md`). This unit: fx 456.886, fy 456.939, cx 334.955, cy 198.709 (snapshot metadata).
- `pose`: `CameraPose` (section 2.2).

### 2.2 Camera pose

Frames. Camera frame RDF (x right, y down, z forward), as the OAK depth and the OAK IMU reports used since depthai 3.6.1 (`oak_depth.imu_report_names()` picks the reports that arrive in RDF). Level frame: `d` = unit "down" vector in camera coordinates; forward `f` = normalise(e_z - (e_z . d) d); right `r` = d x f. No Euler angles.

For a pixel (u, v) with depth z (m): `p = z * ((u - cx)/fx, (v - cy)/fy, 1)`.
- height above ground: `h = height_m - d . p`
- lateral, camera frame: `x_cam = r . p`
- lateral, chassis centreline: `x = x_cam + camera_x_offset_m`
- forward: `zf = f . p`

`camera_x_offset_m` is the camera's lateral offset from the chassis centreline, positive to the robot's right. The BEV x-origin is the chassis centreline, so a post on the robot's centreline is at x = 0 even if the camera sits off to one side. Default 0.0 until Kevin measures it (section 11). Tests shift a synthetic post by this offset and check the column.

Sources of `d`, in order:
1. Gravity. `d = -a / |a|` from the OAK accelerometer (`_ImuState.ax_mss, ay_mss, az_mss`; at rest it reads about -1 g on Y, i.e. it points up). Accepted only when: the mean over at least 0.5 s while the robot is stationary (wheel eRPM 0, `stationary` true), `| |a| - 9.81 | <= 0.5 m/s^2`, and the tilt (angle between `d` and +y) is at most `max_tilt_deg` = 5. Latched at the start of a watch (the robot stands still) and not updated while the wheels turn: the accelerometer then carries motion.
2. Fallback: `d = (0, 1, 0)` (camera level on the chassis) with `pose.source = "fallback"`. Used when gravity is not available or not accepted. Shown on the phone.

Height: `height_m` = `GatePassConfig.camera_height_m` = 0.489 m, measured by Kevin on 2026-12-12 (19.25 in). The snapshots measure 0.488-0.494 m (section 3.2). `ObstacleAvoidanceConfig.camera_height_m` (0.497 m) is not changed.

A tilt above 5 degrees gives status UNKNOWN ("tilt"), not the fallback: on a slope the chassis frame and the gravity frame disagree, and v1 does not decide which is right.

NOTE: v1 uses no IMU-to-CAM_A extrinsic. The BMI270 RDF axes are assumed parallel to CAM_A. The stand test (section 10, item 6) compares the gravity tilt with a ground-plane fit; they must agree within 1.5 degrees.

### 2.3 Grid

| Parameter | Value | Note |
|---|---|---|
| `cell_m` | 0.05 | |
| `x_min_m`, `x_max_m` | -3.0, +3.0 | 120 columns; column i covers [x_min + i*cell, x_min + (i+1)*cell) |
| `z_min_m`, `z_max_m` | 0.35, 6.0 | 113 rows; 0.35 m = `min_depth_mm` |
| `depth_min_mm`, `depth_max_mm` | 350, 6500 | pixels outside are invalid; 6500 leaves room for `zf` up to 6.0 m off-axis |
| `edge_mask_px` | 8 | the first and last 8 columns are dropped (stereo edge artefacts; section 3.3) |
| `obstacle_min_height_m` | 0.15 | grass, leaves and ground noise below; 0.10 and 0.20 gave the same verdicts (section 3.3). Kept at 0.15 m (review SHOULD-FIX). |
| `obstacle_max_height_m` | 1.50 | Measured 2026-12-12: robot with the GPS plate 1.378 m, plus 12.2 cm. The 1.2 m line in the open snapshot is inside this ceiling (section 3.3). The replay tool (`--max-height-m`) still runs 1.0 for comparison. |
| `cell_min_px` | 3 | |
| `cell_min_area_m2` | 2.0e-4 | metric area of the pixels in the cell; this is the distance-weighted obstacle support |
| `camera_x_offset_m` | 0.0 | measured 2026-12-12: centred |
| `robot_width_m` | 0.85 | measured 2026-12-12 (0.848 m); used by the heading-abort budget |

Three cell states (`BevCell`):

| State | Meaning |
|---|---|
| `UNKNOWN` | no valid driving-envelope evidence in this cell and no far return through it |
| `FREE` | valid depth evidence that the driving envelope is empty here: a ground return (`h < obstacle_min_height_m`, still above -0.5 m) in the cell, or a farther return on a bearing that crosses this cell whose hit height is `<= obstacle_max_height_m` (the ray passed through this cell in the envelope). A cell outside the camera's horizontal FOV is never `FREE`. |
| `OCCUPIED` | obstacle-band pixels (`obstacle_min_height_m <= h <= obstacle_max_height_m`) meet `cell_min_px` AND `cell_min_area_m2` |

`OCCUPIED` wins over `FREE`. Sky, trees and anything with `h > obstacle_max_height_m` do not occupy and do not prove `FREE`: a sky pixel's ray is above the robot at gate depth, so treating it as free evidence would mark a stereo hole in the opening as `OPEN`.

A cell is OCCUPIED when its obstacle-band pixel count is at least `cell_min_px` AND its metric area is at least `cell_min_area_m2`. The metric area of one pixel at depth z is `z^2 / (fx * fy)`. The area rule scales the speckle threshold with range: a 4 cm post 0.3 m tall is about 0.012 m^2 at any range (60 times the threshold), a 3 cm rail across a 5 cm cell is about 0.0015 m^2, and the near sky speckle of the partial snapshot (up to 18 px at 0.4 m) is at most 1.4e-5 m^2. A plain pixel count cannot do both: 6 px at 3 m (2.6e-4 m^2) is kept, 18 px at 0.4 m is noise. At 3 m the area rule needs at least 5 px per cell, so it, not `cell_min_px`, sets the floor beyond about 2.3 m.

CAUTION: a single thin wire (about 4 mm) is at the threshold. v1 does not claim to see wires (section 1.2).

Persons are NOT masked out of the BEV (the corridor masks them; the BEV must not). A person in the lane is an obstacle.

Structured holes are never `OPEN`. Zeroing a 1.25 m rectangle over the opening, or replacing those pixels with depths `< 0.35 m`, removes driving-envelope evidence. Those columns become `UNKNOWN`. `UNKNOWN` in the candidate lane is never `OPEN`. The replay tool `--stress-holes` and the unit tests both assert this on the real snapshots and on synthetic gates.

### 2.4 Algorithm (`build_bev`)

Vectorised NumPy, no Python loop over pixels:
1. Precompute per column `xn = (u - cx)/fx` and per row `yn = (v - cy)/fy` (float32, cached per intrinsics).
2. `z = depth_mm * 0.001` (float32); valid = depth in [350, 6500] and column not in the edge mask.
3. `h`, `x`, `zf` as in 2.2 (three broadcast multiply-adds each), with `x` on the chassis centreline.
4. keep_obs = valid & h in [min_h, max_h] & x in [x_min, x_max) & zf in [z_min, z_max).
5. keep_ground = valid & h in (-0.5, min_h) & x in range & zf in range.
6. keep_envelope = valid & h <= max_h & x in range (zf may exceed z_max: a far envelope return).
7. `flat = iz * nx + ix`; obstacle `count = bincount(flat[keep_obs])`; obstacle `area = bincount(flat[keep_obs], weights = z^2/(fx*fy))`.
8. `occupied = (count >= cell_min_px) & (area >= cell_min_area_m2)`.
9. Per bearing bin (`x_cam / zf`, one image column wide), the farthest envelope row (or `nz` if zf >= z_max). A cell gets far-free evidence when a bin across its bearing span has a hit in a farther row (range max by a sparse table). Cells whose centre bearing is outside the unmasked image are not in the FOV and get none. Ground counts > 0 get ground-free evidence.
10. Cell state: `OCCUPIED` if occupied; else `FREE` if far-free or ground-free; else `UNKNOWN`.
11. Quality numbers: `valid_frac` (valid pixels / all pixels) and `ground_fit_frac` (section 2.6).

### 2.5 Latency

- Measured on Kevin's Mac, 2026-12-12, level-frame variant (`d = (0,1,0)`): 0.83-0.88 ms per frame for the two-state probe (mean of 20 runs). Three-state adds ground/far bincounts in the same pass; budget unchanged.
- Phase 1 code, same Mac, `gate_open.npz`: `d7d7ec3` built in 4.3 ms and analysed in 0.5 ms (4.7-4.9 ms per frame in `--bench`). After the review (per-pixel direction coefficients cached per pose, one compaction to valid pixels, float32 keys cast once, two bincounts, sparse-table range max): build 2.0-2.6 ms, analyse 0.35-0.4 ms, `--bench` 2.2-2.6 ms per frame.
- The vector form with a tilted `d` adds three multiply-adds per pixel; not timed (the probe was blocked).
- Pi 5: NOT measured. Budget: 5 ms for `build_bev` + `analyze_gate_bev` at 15 fps. The replay tool (`--bench`) gives the number; run it on the Pi in Phase 2. If the budget fails: drop every second row (halves the cost; row pitch at 3 m is still 6.6 mm).
- Where it runs (Phase 2): in the vision thread right after the depth poll, only while a gate pass is wanted (`set_gate_pass_wanted(True)`), including the whole of `COMMITTING`. It costs nothing otherwise. The controller reads the latest `GateAnalysis` with the depth frame's timestamp.

### 2.6 Ground check

`ground_fit_frac`: of the valid pixels with v > cy + 40 and depth 0.5-3.0 m, the fraction with |h| < 0.06 m. Status is UNKNOWN ("ground_mismatch") below `min_ground_fit_frac` = 0.70. It catches a wrong height, a wrong pose, a lens covered at the bottom, or a slope change in the near field.

Measured: a RANSAC plane fit on these pixels puts 93-95 % within 3 cm of the plane (section 3.2). `ground_fit_frac` itself was not computed in the probe; the replay tool must report it, and 0.70 must be re-set from it if needed.

## 3. Measurements on the three snapshots (2026-12-12)

Files (Kevin's red tubular 12 ft gate, robot about 3 m away, parked; no person in view):
- `gate_snap.npz`: CLOSED
- `gate_partial.npz`: PARTIAL (leaf part open, straight lane blocked; NO-GO)
- `gate_open.npz`: OPEN (GO)

Each `.npz` has `depth` (uint16 400 x 640), `rgb_jpeg` and `meta` (JSON: `intrinsics`, `wall_time`, `persons`, `depth_stats`). No accelerometer is stored, so every number below uses the fallback pose unless it says "fit". Phase 2 copies the three files to `docs/data/gate_snapshots/` (a `docs/` path does not restart `wall-e` on deploy).

### 3.1 Depth quality

| | valid (350 mm to 65534) | rows 350-400 median | `corridor_near_px` (meta) |
|---|---|---|---|
| closed | 70.1 % | 1.279 m | 3 |
| partial | 84.2 % | 1.276 m | 86 |
| open | 84.8 % | 1.273 m | 11 |

Rows 0-200 (sky, trees) read mostly 22-37 m; they fall outside the grid.

### 3.2 Camera pose from a ground-plane fit (RANSAC, then SVD on the inliers within 3 cm)

| | inliers | camera height | pitch | roll |
|---|---|---|---|---|
| closed | 95 % | 0.488 m | -0.02 deg | 0.98 deg |
| partial | 93 % | 0.494 m | -0.13 deg | 1.13 deg |
| open | 95 % | 0.489 m | 0.01 deg | 1.09 deg |

The fallback pose (0.497 m, level) is within 9 mm and about 1.1 degrees. At |x| = 1.5 m, 1.1 degrees of roll is 2.9 cm of height: well inside the 0.15 m floor.

### 3.3 BEV and gap results (fallback pose, z_gate search 1.0-4.5 m, look-ahead z_gate + 2.0 m, FOV margin 2 degrees)

Baseline settings of section 2.3 (`edge_mask_px` 8, area 2e-4, min height 0.15, max height 1.5), two-state probe (occupied vs not). Phase 1 three-state replay must keep the three classes separate (CLOSED / PARTIAL / OPEN) and must not report OPEN on a structured hole. Widths may shrink by a cell relative to this table because `UNKNOWN` is no longer treated as free.

| | occupied cells | z_gate | barrier score | widest straight free run | its centre x | verdict at 1.25 m |
|---|---|---|---|---|---|---|
| closed | 851 | 3.18 m | 400 | 0.00 m | - | CLOSED |
| partial | 1208 | 3.13 m | 230 | 0.60 m (-1.60 to -1.00) | -1.30 m | PARTIAL |
| open | 843 | 3.13 m | 156 | 1.35 m (-1.55 to -0.20) | -0.87 m | OPEN, 0.10 m margin |

Sensitivity (widest run, closed / partial / open):

| Change from baseline | closed | partial | open |
|---|---|---|---|
| no area rule, no edge mask | 0.00 | 0.60 | 1.05 |
| area rule, no edge mask | 0.00 | 0.60 | 1.10 |
| area 1e-4 | 0.00 | 0.60 | 1.05 |
| area 4e-4 | 0.00 | 0.65 | 1.55 |
| min height 0.10 or 0.20 | 0.00 | 0.60 | 1.35 |
| max height 1.0 | 0.05 | 0.45 (z_gate jumps to 4.12) | 2.20 (-1.55 to +0.65, centre -0.45) |

What bounds the lanes (cells inspected one by one):
- Open, right edge at x = -0.20: a thin horizontal line at height 1.20-1.24 m, depth 3.20-3.25 m, image rows 95-99, columns 308-400 (x -0.20 to +0.40), 20-32 px per cell. It is at the gate plane and flat in depth. Most likely a wire across the gateway (the closed RGB shows a wire from post to post above the top rail). It is found over 0.6 m and missed further left, under which the free run passes. **Ask Kevin** (section 11). This is why `obstacle_max_height_m` is a Phase 2 measurement gate: 1.0 m ignores the line (OPEN 2.20 m); 1.5 m keeps it (OPEN 1.35 m). Do not pick a production ceiling until the robot height including the GPS plate is measured.
- Open, left edge at x = -1.55: the left post area, image columns 8-16, depth 2.2-2.3 m, height 0.26-0.58 m. The inner fence T-post is further out at x -1.70 to -1.80, depth 3.70-3.95 m (columns 125-132).
- Open, the open leaf: a diagonal band from about (x +1.4, z 3.1) at the hinge to (x +0.5...+0.9, z 5.9); the look-ahead to z_gate + 2.0 m catches it.
- Partial: the leaf crosses the centre between z 2.0 and 2.6 m (x -0.35 to +0.15, height 0.36-0.86 m) and continues to z 5.9 m. The only free run is 0.60 m at the left post.
- Partial near speckle: x about 0, depth 0.36-0.81 m, height 0.51-0.67 m, image rows 6-192 (sky), 3-18 px per cell. The area rule removes it; a count-only rule would block the lane at the nose.
- Closed: the barrier is a band at z 2.9-3.45 m across x -2.4 to +1.9 m. The band is 0.5 m deep, not 4 cm: depth noise at 3 m plus the field seen through the bars.

Conclusions:
1. The three classes separate at the baseline: 0.00 / 0.60 / 1.35 m against thresholds of 0.40 (CLOSED) and 1.25 (OPEN).
2. The OPEN margin is thin and depends on two things not yet known: the robot height (max height) and whether the 1.2 m line is a real wire. With a short robot (max height 1.0) the open lane is 2.20 m.
3. The edge mask and the area rule each move OPEN by 0.25 m. Both are kept; they only remove cells with measured artefact signatures.
4. One frame per class, one gate, one light. This is not a validation. Section 10 item 7 is.
5. Stereo dropout in the opening is the failure the two-state grid missed. Three-state cells close it: no evidence means `UNKNOWN`, and `UNKNOWN` is never `OPEN`.

NOT measured (the replay tool must produce them before the Grok review of Phase 1 closes): `ground_fit_frac` on each snapshot; timing of the tilted-pose variant; robustness to 15 % random pixel dropout (20 seeded runs per snapshot; each run keeps the verdict or fails closed to UNKNOWN "low_valid"; any other change, and any new OPEN, fails); `--stress-holes` on each snapshot (must not yield OPEN).

Dropout level (settled 2026-12-12): `min_valid_frac` stays 0.40 (fail-closed). The snapshots are 43-50 % valid (half sky), so 30 % dropout puts all three under 0.40; 15 % is the realistic level. Measured at 15 %, 20 seeds, both ceilings: partial and open keep their verdict and width on every seed; closed (42.9 % valid) fails closed to UNKNOWN "low_valid" on every seed (0.429 x 0.85 = 0.365). The open snapshot sits at 0.401 after 15 % dropout: it has no margin left above the gate.

## 4. Gap analysis (`analyze_gate_bev`)

Input: `BevGrid`, `GatePassConfig`, optional `extra_blockers`, optional `committed_distance_m`, optional `track_gate_z_m` (the caller passes `GatePassController.gate_search_hint_m`, which is None outside ALIGNING). Output: `GateAnalysis`. Pure; one call per depth frame.

1. Quality gates, in order (first failure gives UNKNOWN with that reason): `valid_frac < min_valid_frac` (0.40) "low_valid"; `pose_tilt_deg > max_tilt_deg` "tilt"; `ground_fit_frac < min_ground_fit_frac` "ground_mismatch".
2. Gate plane. Row score = occupied cells with |x| <= `gate_search_half_width_m` (2.0) per grid row; smooth with a box of 7 rows (0.35 m); `gate_z_m` = centre of the best row with z in [`gate_z_min_m` 1.5, `gate_z_max_m` 4.0]. `barrier_score` = the smoothed value. Below `min_gate_score` (20): UNKNOWN "no_gate_plane" (the robot does not know where the gate is). The barrier x-extent (`barrier_x_min_m`, `barrier_x_max_m`) is the span of occupied cells in rows z_gate +/- 0.175 m.
   - Tracked window (ALIGNING only, `track_gate_z_m` given): search z in [max(`z_min_m`, track - `gate_track_below_m` 0.5), min(`gate_z_max_m`, track + `gate_track_above_m` 0.3)] with the score floor `track_min_gate_score` (10). Near the gate only the posts are in view (a 1.35 m gate scores 12-14 at 1.25-1.30 m, 7 at 1.05 m), so the acquisition floor of 20 would lose it. The window is floored at `z_min_m`, not at `handoff_min_z_m`, so a gate nearer than 1.0 m is still reported and "not_aligned" can fire. Acquisition from IDLE / WATCHING_* / CONFIRM_OPEN keeps [1.5, 4.0] and 20. The tracked window changes only the plane search and the visibility depth (item 5); every column test below is the same.
3. Look-ahead: `z_far = gate_z_m + look_ahead_past_gate_m` (2.0). If `committed_distance_m` is finite and > 0: `z_far = max(z_far, committed_distance_m)`. If `z_far > z_max_m` (6.0): UNKNOWN "too_far".
4. Column state over rows z_min..z_far (extra_blockers ORed into occupied):
   - `OCCUPIED` / blocked: any cell in the range is `OCCUPIED`.
   - `FREE`: no occupied cell in the range, AND the column has driving-envelope evidence through to the gate (`max` FREE / far-evidence z >= `gate_z_m - 0.5`), AND a direct envelope return within `gate_z_m` +/- 0.4 m (not asked for in COMMITTING), AND of the in-FOV cells in [z_min, gate_z] (in COMMITTING [z_min, max(gate_z, remaining travel)]) at least `column_min_free_frac` (1.0: all of them) are `FREE`.
   - `UNKNOWN`: everything else (stereo hole, zeros, depths < 0.35 m, sky-only).
   A column that is not visible (step 5) is not free.
5. Visibility: a column is VISIBLE when its whole width is inside the image at depth `gate_z_m - 0.3` (acquisition) or at the posts, `gate_z_m` (tracked window), with a margin of `fov_margin_deg` (2). At 1.30 m the 0.3 m would cap the visible lane near 1.25 m; the nearer in-FOV cells of each column are still all checked by the near-field rule in item 4. Use the real asymmetric half-FOVs after the edge mask: left `atan((cx - edge)/fx)` (35.6 degrees), right `atan((W - edge - cx)/fx)` (33.0 degrees). A column that is not visible is not free.
6. Free runs: maximal runs of columns that are visible and `FREE`. `UNKNOWN` holes break a run. `free_runs` lists all of them (start, end in m). A run with an `UNKNOWN` column is not a free run.
7. Lane: among the runs at least `min_clear_width_m` wide, the one whose centre has the smallest |x|. Report `clear_width_m`, `x_left_m`, `x_right_m`, `center_x_m`, `lane_valid_frac` (FREE cells / cells in the lane rectangle [x_left, x_right] x [z_min, z_far]), and `bearing_deg = atan2(center_x_m, gate_z_m)`. With no such run, report the widest run for display. OPEN requires `lane_valid_frac >= lane_min_valid_frac` (1.0 of the *columns* in the run are `FREE` by construction; the cell fraction is reported).
8. Status:
   - OPEN: a lane exists, |`bearing_deg`| <= `max_lane_bearing_deg` (20), every column of the lane is `FREE` (no `UNKNOWN` hole), and `lane_valid_frac` meets the floor.
   - CLOSED: no lane, `barrier_score >= min_closed_score` (60), and the widest run < `closed_max_gap_m` (0.40).
   - PARTIAL: everything else with a gate plane ("too_narrow", "bearing", "jog", or "unknown_hole").
   - UNKNOWN: quality / plane failures above.
9. RGB cross-gap rail check (`detect_cross_gap_rails`, 2026-12-13). Only an OPEN candidate outside COMMITTING, and only with an RGB frame (`build_bev(rgb_frame=...)`, within 0.5 s of the depth frame). It can only turn OPEN into CLOSED "rails_across_gap"; with no RGB the result is depth-only and unchanged.
   - Why: on the red tubular gate (horizontal rails, 4 vertical stiles) stereo returns no depth on the horizontal tubes; the rails come back as invalid stripes with the pasture behind them far-valid. Depth sees only the 4 cm stiles, about 1.0-1.15 m apart, just under the 1.25 m lane. A frame that loses one stile merges two gaps: the closed gate read "OPEN (2.55 m)" in the field on 2026-12-13 (snapshot `closed_gate_151953.npz`: 5.7 % of pixels hit the gate). The stiles are not erased by the BEV filters: their returns thinned at random to 5 % still give occupied cells. They are lost whole, by stereo, in single frames.
   - Test: ROI = the lane's columns at the gate plane (inset 10 % each side) x the rows of heights 0.15-1.50 m from `gate_z - min(0.5, 0.15 gate_z)` to `gate_z + 0.3`. A pixel is on a bar when it is darker (or brighter) than BOTH the pixels `t` rows above and below (t = 6 cm at the plane) by `rail_contrast` (12 grey levels); a step edge (horizon, tree line) fails one side. Rows are scored on 16 px column blocks (each block >= `rail_block_cover` 0.6 of its columns, best of rows y-1..y+1) along sheared lines up to `rail_max_slope` (0.12). A bar is a run of rows where `rail_min_cover` (0.6) of the blocks hit, at least ~2 cm (2 rows) tall once the 2-row spread of the block test is taken off, so a 1 px fence wire is not one. CLOSED at `rail_min_count` (2) bars. The scale is run at the depth plane and at `gate_z_max_m` (4.0) over its own rows: a wrong near plane (1.9 m on a gate at 2.9 m) must not hide 6 px rails behind a 14 px probe.
   - Replay (fallback and IMU gravity pose, 257 depth-OPEN frames): every closed-gate frame that depth read OPEN is CLOSED with 3-6 bars (the 2026-12-13 snapshot with the rail returns and one stile removed; red-gate recording frames 44-49, the gate still closed at 10:38 and the plane misplaced at 1.9 m); every open-gate frame (snapshots and the 355-frame drive) stays OPEN with 0-1 bars. 0.5-2 ms on a Mac (median); not yet timed on the Pi 5.
   - Welded wire (`detect_cross_gap_mesh`, same day). Sheep/goat panels are 1 px wires on a regular pitch. Stereo drops them, and the 2 cm floor above is what keeps a single fence wire from counting as a rail, so the panel used to read OPEN. The mesh check looks for that pitch across the lane (horizontal wires, and the verticals when those repeat too). It can only turn OPEN into CLOSED (`mesh_across_gap`). No RGB, or the rail check off, leaves the depth verdict alone. It does not run on a lane that is already CLOSED, PARTIAL, or UNKNOWN.

Quantisation is conservative: a cell with any qualifying obstacle pixels is fully occupied, so the reported width is at most 0.10 m smaller than the true one, never larger.

### 4.1 Debounce (`GapDebouncer`)

Counts only FRESH polls: a new depth frame timestamp, frame age <= 0.2 s. A repeated frame changes nothing.
- SEEN_CLOSED: CLOSED on `closed_polls` (8, about 0.53 s at 15 fps) consecutive fresh polls. Latches the closed reference (`gate_z_m`, barrier x-extent).
- OPEN_AND_CLEAR: OPEN on `open_polls` (15, about 1.0 s) consecutive fresh polls, with `center_x_m` within 0.15 m of its running mean over those polls. Any non-OPEN poll resets the count to 0.
- In ALIGNING: `open_lost_polls` (3) consecutive non-OPEN fresh polls ends the pass ("gap_lost"). A single bad frame does not. `UNKNOWN` is non-OPEN.

## 5. State machine and safety

### 5.1 States

```
IDLE --watch--> WATCHING_CLOSED --SEEN_CLOSED--> WATCHING_OPEN --OPEN_AND_CLEAR + same gate + person clear--> ALIGNING
IDLE --already_open--> CONFIRM_OPEN --go (OPEN_AND_CLEAR + person clear, within 15 s)--> ALIGNING
ALIGNING --3 consecutive handoff polls--> COMMITTING --distance reached--> COMPLETE
any non-terminal state --abort--> ABORTED
COMPLETE / ABORTED --(next tick)--> IDLE, controller mode MANUAL
```

- IDLE, WATCHING_CLOSED, WATCHING_OPEN and CONFIRM_OPEN do not drive. The controller stays in MANUAL; the module outputs no motion. Any stick outside the auto-disarm deadband, disarm, or `cancel` ends the watch.
- The controller mode becomes `GATE_PASS` only on the tick that enters ALIGNING, and becomes `MANUAL` on the tick that leaves COMMITTING or aborts from a driving state.
- `go` is honoured only in CONFIRM_OPEN, and only when OPEN_AND_CLEAR and person-clear are true on that tick. There is no other path into ALIGNING.
- Abort precedence: if `go` and any abort condition are both true on the same tick, abort wins. Output is `ABORTED`, `drive=False`, `v_cmd=0`. `"person"` also forces `yaw_cmd=0` on that tick (every abort zeroes yaw; the person case is named so a test pins it).

`request` is `GatePassRequest` (`WATCH`, `ALREADY_OPEN`, `GO`, `CANCEL`) or `None`. Strings are accepted only by coercing to that enum.

### 5.2 Watch-for-open (default; Kevin's choice)

1. Kevin parks the robot 2-4 m in front of the closed gate, armed, sticks neutral, and taps **GATE: WATCH** in the `/drive` MORE panel.
2. Start gates (all must pass; else the request is refused with the reason, as for FOLLOW_ME): armed; RC live; sticks neutral for 0.5 s; no phone E-STOP latch; no charger inhibit; no pack guard block; depth fresh; detection stream fresh and `session_seen`; heading fresh; wheel telemetry fresh; no person stop hold active; mode MANUAL; not in calibration.
3. WATCHING_CLOSED until SEEN_CLOSED (timeout `watch_timeout_s` 120: ABORTED "watch_timeout").
4. Kevin opens the gate and walks out of view: **behind the robot**. The phone shows "OPEN 1.35 m, waiting for clear".
5. WATCHING_OPEN until all of these hold on one tick:
   - OPEN_AND_CLEAR;
   - same gate: |z_gate - closed z_gate| <= 0.5 m, and the lane lies inside the closed barrier's x-extent (the robot does not go through a gap beside the gate, for example over a down electric fence);
   - person clear (5.4) for `person_clear_s` (1.0) continuously;
   - the robot has not moved since SEEN_CLOSED: wheel distance < 0.05 m and heading change < 2 degrees (else ABORTED "robot_moved").
6. Then ALIGNING starts with no further tap. This is the only automatic start in the design.

### 5.3 "Already open: GO" (two steps)

1. Tap **GATE: ALREADY OPEN**: CONFIRM_OPEN (same start gates). The phone shows the live status.
2. **GO** is enabled only while OPEN_AND_CLEAR and person-clear are true. GO must come within `confirm_window_s` (15) of step 1, else ABORTED "confirm_timeout".
3. There is no closed reference, so the "same gate" rule does not apply. The operator's look at the gate replaces it. A robot never starts on a gate it has not seen closed without this GO.
4. A single-step GO from IDLE, WATCHING_*, ALIGNING or COMMITTING is refused. GO is not a start request.

### 5.4 Person / animal clear (before ALIGNING)

Clear means, over the last `person_clear_s` with `vision_fresh` true on every tick of that window: no stop-tier detection (person or any animal class, `OakDetectionConfig` stop tier) with a range below `person_clear_range_m` (2.5) or with an unknown range, anywhere in the frame; and no person stop hold active. Animals beyond 2.5 m do not block; a dog at 2 m does. Was 8.0 m / 2.0 s until 2026-12-13 (Kevin): a dog lying ~6 m away in the pasture refused GO and ended a pass. The creep is 0.39 m/s and stops in ~0.15 m; the 0.8 m hard stop and `PersonStopHold` are separate and unchanged. A GO refused for this, or for any other reason, now says why on the phone card (`go_block`, `refused_detail`).

`vision_fresh` is required for the whole window. A stale detection stream never counts as "no one there". Passing `stop_tier=()` while `vision_fresh=False` does not start the clear timer and does not keep it running; the timer resets. Phase 2 must pass the live freshness flag, not invent an empty list on stale.

This is strict on purpose: the robot cannot see a person beside its body once it is in the gate.

A `"person"` abort in ALIGNING or COMMITTING zeroes `yaw_cmd` and `v_cmd` on the same tick (`drive=False`). The 0.8 m stop already zeroes the forward part; this also kills the pivot so the robot does not spin toward the person.

### 5.5 ALIGNING (visual, the camera sees both posts)

- Speed: `creep_v_cmd` 0.30 (normalised, as `mix_to_bytes` with half range 127: 38 bytes, about 0.39 m/s on the ground at `wheel_ground_scale` 0.815). Never reverse.
- Steering: target bearing `bearing_deg` of the lane. |bearing| > `align_pivot_deg` (10): pivot in place, forward 0, yaw proportional as WAYPOINT_NAV ALIGN (`pivot_yaw_cmd` 0.35 max, 0.18 min). Otherwise creep with `yaw_cmd = clamp(k_bearing * bearing_deg, +/-0.15)`, `k_bearing` 0.015 per degree.
- Every fresh poll re-analyses with the tracked window (section 4 item 2): `gate_search_hint_m` starts at the `gate_z_m` that entered ALIGNING and moves to each fresh OPEN poll's `gate_z_m` once lane_jump and gate_track have passed. A non-OPEN poll does not move it; `open_lost_polls` caps that at 2 polls (about 8 cm of travel), inside the 0.5 m window.
- Every fresh poll re-analyses. Abort reasons specific to ALIGNING:
  - "gap_lost": 3 consecutive fresh non-OPEN polls, or the lane narrower than `min_clear_width_m`;
  - "lane_jump": |center_x change| > 0.25 m between consecutive fresh OPEN polls;
  - "gate_track": z_gate drops by more than odometry distance + 0.3 m, or by less than odometry distance - 0.3 m, between polls 0.5 s apart while creeping;
  - "align_timeout": `align_timeout_s` (20);
  - "not_aligned": z_gate < `handoff_min_z_m` (1.0) before the 3-poll handoff completes.
- Handoff to COMMITTING when **3 consecutive** fresh OPEN polls each satisfy: `gate_z_m <= handoff_z_m` (1.30), `|center_x_m| <= handoff_max_offset_m` (0.08), |bearing| <= 3 degrees, |yaw rate| <= 3 deg/s. One poll is not enough. A poll that misses the gate resets the streak to 0.
  - Why 1.30 m: at 1.30 m the half-FOV after the edge mask covers 0.93 m left and 0.84 m right (0.86 / 0.78 m with the 2 degree margin), so both posts of a 1.25 m opening (0.625 m) are still in view. Rendered approach (tests): a 1.35 m and a 1.5 m gate stay OPEN with the tracked window to about 1.15 m and hand off at a reported `gate_z_m` of 1.225 m (the post front face on the 5 cm grid).
  - Posts leaving the view early: a centred gate wider than about 1.55 m loses its right post before 1.30 m. The lane never extends past the visible columns, so a post out of view is never inside the lane; once the posts are gone the score drops under 10 and the pass ends "gap_lost" (a 2.4 m gate ends at about 1.7 m; tests pin both). v1 does not pass wide gates centred; that is a usability limit, not a safety one.
- Commit distance at handoff: `D = gate_z_m + camera_to_rear_m + clear_past_m` (0.5). If D > `max_commit_distance_m` (5.5), ABORTED "commit_too_long" before any blind travel. `camera_to_rear_m` = 1.13 m (measured 2026-12-12), so D = 1.225 + 1.13 + 0.5 = about 2.86 m at a typical handoff.
- `analysis is None` aborts `"depth_stale"` on this tick.

### 5.6 COMMITTING (blind at the sides; BEV still runs)

- Heading: frozen at the handoff heading. The module outputs `target_heading_deg` and `yaw_cmd` 0; the controller sets `imu_compensator.set_target_heading()` as WAYPOINT_NAV DRIVE does, and the existing IMU correction holds it. No per-tick re-capture (`CLAUDE.md`: never re-apply a heading target every tick in MANUAL; here it is set once). Phase 2 suppresses IMU heading-hold during ALIGNING (visual yaw only) and enables it only in COMMITTING.
- Speed: `creep_v_cmd`. Stall and collision compare the measured mean wheel speed to configured `commit_speed_mps` (0.39), never to the last emitted `commanded_mps`. `commanded_mps` on the input is ignored for these checks (Phase 2 may still send it for telemetry).
- Distance: integrate the signed mean of the measured left and right wheel speeds (`erpm_to_wheel_mps` with `wheel_ground_scale` 0.815) over the tick interval. Only forward counts. Wheel slip reads long, so the robot stops early (inside the gate at worst; nobody is hurt). A slide reads short: the time cap bounds it.
- BEV on every fresh depth frame, with `committed_distance_m` = remaining commit distance so `z_far = max(gate_z + 2.0, remaining)`. Abort `"lane_blocked"` the same tick if any still-visible column of the committed lane (`x_left_m`..`x_right_m` latched at handoff) is `OCCUPIED` or `UNKNOWN`. A column that has left the FOV is skipped (that is the blind zone). Columns still in the FOV are not allowed to become holes or obstacles.
- COMPLETE when distance >= D. Output neutral; the controller exits to MANUAL.
- Abort reasons specific to COMMITTING:
  - "heading_deviation": `|heading - target| > heading_abort_deg` (2.5);
  - "stall": measured mean wheel speed < `stall_ratio` (0.30) of `commit_speed_mps` for `stall_s` (0.5 s), including from the first COMMITTING tick (a start at 0 m/s that never moves);
  - "collision": reverse wheel speed (either side or the mean < 0) on any COMMITTING tick, including the first; or a sudden drop from moving (previous mean >= 0.5 * `commit_speed_mps` and current mean <= 0.2 * `commit_speed_mps`);
  - "commit_timeout": D / `commit_speed_mps` x 1.5 + 2 s, at most 16 s;
  - "lane_blocked": BEV check above;
  - "corridor_unmeasured" / "corridor_obstacle" / "depth_stale": section 5.7.
- Lateral error budget for a 1.25 m lane (0.20 m each side with the measured 0.85 m robot): handoff offset 0.08 m + heading error 2.5 degrees over 2.43 m (handoff_z 1.30 + camera_to_rear 1.13) = 0.08 + 0.106 = 0.186 m. 0.014 m spare. `GatePassConfig.__post_init__` computes `handoff_max_offset_m + tan(heading_abort_deg) * (handoff_z_m + camera_to_rear_m)` and rejects the config when that exceeds `(min_clear_width_m - robot_width_m) / 2`. With the measured geometry 3.0 degrees fails this check (0.207 m) and 2.5 passes. This is why v1 needs 1.25 m and does not do man gates.

### 5.7 Safety invariants (every state)

1. The 0.8 m person/animal hard stop (`safety_stop_radius_m`) and `PersonStopHold` stay active and unchanged. Gate pass reads them and never writes them. `main.py` passes `autonomous = mode != "MANUAL"`, so the hold treats GATE_PASS as autonomous with no change. A hold engaged during the pass stays when the mode returns to MANUAL until the sticks are neutral for 0.25 s (existing rule).
2. The front depth corridor and `ObstacleAvoidanceController.compute_throttle_scale(is_manual=False)` stay active in ALIGNING and COMMITTING, never muted. The netting mute is MANUAL only and stays so. The pass also aborts:
   - `"corridor_unmeasured"` when `corridor_distance_m` is `None`, non-finite, or otherwise rejected, on that tick in ALIGNING or COMMITTING;
   - `"corridor_obstacle"` when a finite corridor distance is below `corridor_abort_m` (1.0) in ALIGNING or COMMITTING.
   - CAUTION: the corridor ROI is the middle 50 % of rows. At 1.0 m it sees heights of about 0.28-0.71 m only. It is not a full-height guard in the blind zone; the live BEV in COMMITTING is, for columns still in the FOV.
3. The pass is ended (ABORTED, controller to MANUAL if it was driving) on the tick any of these is seen, in ALIGNING and COMMITTING, and also in the watch states where it applies. Abort wins over GO.

| Reason | Source (existing code) |
|---|---|
| "stick" | a stick outside the auto-disarm deadband (`_sticks_within_auto_disarm_deadband`) |
| "disarm" | `not safety_state.is_armed` |
| "phone_estop" | `_operator_estop_latched()` |
| "mode_change" | ch4 FOLLOW_ME edge, gesture, waypoint start, calibration, emergency |
| "rc_stale" | RC link not live |
| "depth_stale" | depth age > `obstacle_avoidance.stale_timeout_s` (0.5 s), or no fresh frame for 0.3 s in ALIGNING, or `analysis is None` in ALIGNING / COMMITTING |
| "vision_stale" | `_vision_is_stale()` or not `session_seen` |
| "heading_stale" | heading age > `waypoint_nav.heading_stale_s` (0.5 s), or `_imu_heading_valid_for_odometry()` false |
| "odometry_stale" | wheel telemetry older than 0.2 s, or RPM unavailable |
| "charger" | `_charger_inhibit` |
| "pack_guard" | `_pack_guard_autonomy_block()` not None |
| "person" | person stop hold active, or a stop-tier detection closer than `person_clear_range_m` or with an unknown range; yaw 0 on this tick |
| "gap_lost", "lane_jump", "gate_track", "not_aligned", "commit_too_long" | 5.5 |
| "heading_deviation", "stall", "collision", "lane_blocked" | 5.6 |
| "corridor_obstacle", "corridor_unmeasured" | invariant 2 |
| "align_timeout", "commit_timeout", "watch_timeout", "confirm_timeout" | timers |
| "robot_moved" | 5.2 item 5 |
| "operator_cancel" | phone CANCEL |

4. Every exit goes to MANUAL through the slew limiter at the MANUAL rates, like the WAYPOINT_NAV exits: this tick's target is the sticks (neutral when untouched). The slew limiter is never bypassed on the exit (`CLAUDE.md`: a held stick would jump to the motors).
5. GATE_PASS slew rates: the WAYPOINT_NAV rates (140 / 220 bytes per second). `_slew_rates_for_mode` today returns the MANUAL rates for an unknown mode; Phase 2 must add GATE_PASS via `_is_autonomous_mode()` / an explicit branch.
6. No reverse output in any state (`v_cmd >= 0`).
7. The module has no output that can mute, scale, release or bypass any safety layer. Its only outputs are the state, `v_cmd`, `yaw_cmd`, `target_heading_deg`, an exit reason and a status dict.
8. A start needs a fresh operator request each time. COMPLETE and ABORTED do not restart.
9. GPS is not used and not required.
10. Time is an input (`GatePassInput.now`). The module does not call `time.time()` or `time.monotonic()`. Callers pass a monotonic clock.

### 5.8 Operator UX

- `/drive` MORE panel (Kevin wants everything in the Drive app): **GATE: WATCH**, **GATE: ALREADY OPEN**, **GO** (enabled only when allowed), **CANCEL**. The E-STOP button stays where it is and works in every state.
- Live line, from SSE telemetry `gate_pass`: state; gap status `CLOSED / PARTIAL / OPEN / UNKNOWN`; clear width (m, 2 decimals); x centre; z_gate; the reason when not OPEN; "waiting for clear" with the blocking class; pose source ("gravity" or "fallback"); the last exit reason.
- `/debug` dashboard: the same fields plus, later, a BEV thumbnail.
- Refused requests show the reason on the phone, as the FOLLOW_ME refusal does.

## 6. Residual risks for the review

1. A person hidden behind the open leaf, beside the lane, is not seen and is passed at 0.2-1.0 m in the blind zone. The UX rule is "stand behind the robot". A person who steps into the lane in the blind zone is seen only by the corridor (middle heights) and the 0.8 m stop. Columns still in the FOV are now re-checked in COMMITTING; columns that have left the FOV are not.
2. Thin wires are not reliably seen (section 3.3). An electric wire across the opening at a height the robot can hit must be taken down by the operator. The production height ceiling waits on the robot-height measurement.
3. Single-frame evidence only (one gate, one light, one day). Dusk, sun into the lens, rain and welded-wire panels are untested.
4. The pose is assumed fixed after the watch latches it. A bump during ALIGNING changes the true pitch; at creep speed on a farm track this is expected to be small; the ground check (UNKNOWN) and "gap_lost" catch a large one.
5. Slope change beyond the gate (downhill) lowers obstacles behind the gate in the level frame. The tall leaf and posts are still seen; a low object behind the gate on a downhill may not be.

## 7. Comparison with existing modes

| | FOLLOW_ME | WAYPOINT_NAV | GATE_PASS |
|---|---|---|---|
| Start | ch4 edge / gesture | phone HOLD TO GO | watch (automatic after seen closed) or two-step GO |
| Needs RTK | no | yes | no |
| Speed | up to 1.61 m/s | cruise 40 bytes | 0.39 m/s (38 bytes) |
| Person stop + hold | yes | yes | yes |
| Corridor | yes | yes | yes, plus abort below 1.0 m and abort if unmeasured |
| Blind travel | pivot search | none | up to `max_commit_distance_m`, heading hold + wheel distance; BEV still runs on visible columns |

## 8. Parameters (`GatePassConfig`, Phase 1 defaults)

| Name | Default | Section |
|---|---|---|
| `cell_m` | 0.05 | 2.3 |
| `x_min_m`, `x_max_m` | -3.0, 3.0 | 2.3 |
| `z_min_m`, `z_max_m` | 0.35, 6.0 | 2.3 |
| `depth_min_mm`, `depth_max_mm` | 350, 6500 | 2.3 |
| `edge_mask_px` | 8 | 2.3 |
| `obstacle_min_height_m` | 0.15 | 2.3 |
| `obstacle_max_height_m` | 1.50 (measured robot 1.378 m + 12.2 cm) | 2.3 |
| `cell_min_px` | 3 | 2.3 |
| `cell_min_area_m2` | 2.0e-4 | 2.3 |
| `camera_height_m` | 0.489 (measured) | 2.2 |
| `camera_x_offset_m` | 0.0 (measured: centred) | 2.2 |
| `robot_width_m` | 0.85 (measured 0.848) | 5.6 |
| `max_tilt_deg` | 5.0 | 2.2 |
| `gravity_tolerance_mss` | 0.5 | 2.2 |
| `min_valid_frac` | 0.40 | 4 |
| `min_ground_fit_frac` | 0.70 | 2.6 |
| `ground_band_m` | 0.06 | 2.6 |
| `column_min_free_frac` | 1.0 (of in-FOV cells) | 4 |
| `lane_min_valid_frac` | 1.0 | 4 |
| `gate_search_half_width_m` | 2.0 | 4 |
| `gate_z_min_m`, `gate_z_max_m` | 1.5, 4.0 | 4 |
| `gate_smooth_rows` | 7 | 4 |
| `min_gate_score` | 20 | 4 |
| `gate_track_below_m`, `gate_track_above_m`, `track_min_gate_score` | 0.5, 0.3, 10 | 4, 5.5 |
| `min_closed_score` | 60 | 4 |
| `look_ahead_past_gate_m` | 2.0 | 4 |
| `fov_margin_deg` | 2.0 | 4 |
| `min_clear_width_m` | 1.25 | 4 |
| `closed_max_gap_m` | 0.40 | 4 |
| `max_lane_bearing_deg` | 20.0 | 4 |
| `closed_polls`, `open_polls`, `open_lost_polls` | 8, 15, 3 | 4.1 |
| `fresh_frame_max_age_s` | 0.2 | 4.1 |
| `open_center_tolerance_m` | 0.15 | 4.1 |
| `same_gate_z_tolerance_m` | 0.5 | 5.2 |
| `watch_timeout_s` | 120 | 5.2 |
| `confirm_window_s` | 15 | 5.3 |
| `person_clear_s`, `person_clear_range_m` | 1.0, 2.5 (2026-12-13; was 2.0, 8.0) | 5.4 |
| `creep_v_cmd` | 0.30 | 5.5 |
| `align_pivot_deg` | 10.0 | 5.5 |
| `pivot_yaw_max`, `pivot_yaw_min`, `pivot_full_error_deg` | 0.35, 0.18, 90.0 | 5.5 |
| `k_bearing`, `creep_yaw_max` | 0.015, 0.15 | 5.5 |
| `lane_jump_m` | 0.25 | 5.5 |
| `gate_track_tolerance_m` | 0.3 | 5.5 |
| `align_timeout_s` | 20 | 5.5 |
| `handoff_z_m`, `handoff_min_z_m` | 1.30, 1.00 | 5.5 |
| `handoff_max_offset_m`, `handoff_max_bearing_deg`, `handoff_max_yaw_rate_dps` | 0.08, 3.0, 3.0 | 5.5 |
| `handoff_polls` | 3 | 5.5 |
| `camera_to_rear_m` | 1.13 (measured) | 5.5 |
| `clear_past_m` | 0.5 | 5.5 |
| `max_commit_distance_m` | 5.5 | 5.5 |
| `heading_abort_deg` | 2.5 | 5.6 |
| `stall_ratio`, `stall_s` | 0.30, 0.5 | 5.6 |
| `commit_speed_mps` | 0.39 | 5.6 |
| `collision_moving_ratio` | 0.50 | 5.6 |
| `collision_drop_ratio` | 0.20 | 5.6 |
| `commit_timeout_max_s` | 16 | 5.6 |
| `corridor_abort_m` | 1.0 | 5.7 |
| `odometry_max_age_s` | 0.2 | 5.7 |
| `depth_stale_s` | 0.5 | 5.7 |
| `align_fresh_frame_s` | 0.3 | 5.7 |
| `heading_stale_s` | 0.5 | 5.7 |
| `moved_distance_m`, `moved_heading_deg` | 0.05, 2.0 | 5.2 |
| `sticks_neutral_required_s` | 0.5 | 5.2 |

`GatePassConfig.__post_init__` rejects: cell <= 0; min height >= max height; `min_clear_width_m` < robot width + 0.2; `handoff_z_m` <= `handoff_min_z_m`; `creep_v_cmd` outside (0, 0.4]; `max_commit_distance_m` > 6.0; any negative time; `heading_abort_deg` <= 0; `track_min_gate_score` outside [1, `min_gate_score`]; a negative tracked-window bound; and the geometric clearance budget:

```
half_clear = (min_clear_width_m - robot_width_m) / 2
travel = handoff_z_m + camera_to_rear_m
drift = handoff_max_offset_m + tan(radians(heading_abort_deg)) * travel
reject if drift > half_clear
```

A default config (2.5 deg, 1.25 m, 0.85 m, rear 1.13 m) passes. The same config with `heading_abort_deg=3.0` raises (0.207 m > 0.200 m).

## 9. Phase 1 contract (implementation target)

Three new files. Nothing else changes. stdlib + NumPy only; no import from `pi_app.hardware`, `config`, `depthai`, threading or `time`. Time is an input.

### 9.1 `pi_app/control/gate_pass.py`

```python
from __future__ import annotations
import enum, math
from dataclasses import dataclass, field
from typing import Optional, Sequence
import numpy as np

class BevCell(enum.IntEnum):
    UNKNOWN = 0; FREE = 1; OCCUPIED = 2

class GateVerdict(str, enum.Enum):
    UNKNOWN = "UNKNOWN"; CLOSED = "CLOSED"; PARTIAL = "PARTIAL"; OPEN = "OPEN"

class GatePassState(str, enum.Enum):
    IDLE = "IDLE"; WATCHING_CLOSED = "WATCHING_CLOSED"; WATCHING_OPEN = "WATCHING_OPEN"
    CONFIRM_OPEN = "CONFIRM_OPEN"; ALIGNING = "ALIGNING"; COMMITTING = "COMMITTING"
    COMPLETE = "COMPLETE"; ABORTED = "ABORTED"

class GatePassRequest(str, enum.Enum):
    WATCH = "watch"; ALREADY_OPEN = "already_open"; GO = "go"; CANCEL = "cancel"

@dataclass(frozen=True)
class GatePassConfig: ...            # every row of section 8, same names and defaults
    def __post_init__(self) -> None: ...  # includes the geometric heading-abort budget

@dataclass(frozen=True)
class CameraPose:
    height_m: float
    down_cam: tuple[float, float, float]   # unit vector, RDF camera frame
    source: str                            # "gravity" | "fallback"
    tilt_deg: float                        # angle between down_cam and +y

def camera_pose_from_gravity(accel_mean_mss: Optional[Sequence[float]],
                             cfg: GatePassConfig) -> CameraPose: ...
    # None, non-finite or |a| out of tolerance -> fallback (0,1,0), tilt 0.
    # Tilt above max_tilt_deg is returned as is (source "gravity");
    # analyze_gate_bev turns it into UNKNOWN "tilt".

@dataclass(frozen=True)
class BevGrid:
    cells: np.ndarray          # uint8 (nz, nx), BevCell; row 0 = z_min
    occupied: np.ndarray       # bool (nz, nx), convenience view of cells == OCCUPIED
    count: np.ndarray          # int32 (nz, nx)
    area_m2: np.ndarray        # float32 (nz, nx)
    cell_m: float; x_min_m: float; z_min_m: float; nx: int; nz: int
    valid_frac: float
    ground_fit_frac: float
    pose: CameraPose
    half_fov_left_deg: float   # after the edge mask
    half_fov_right_deg: float

def build_bev(depth_mm: np.ndarray, intrinsics: Sequence[float],
              pose: CameraPose, cfg: GatePassConfig) -> BevGrid: ...

@dataclass(frozen=True)
class GateAnalysis:
    status: GateVerdict
    blocked_reason: str              # "ok" | "low_valid" | "tilt" | "ground_mismatch" | "no_gate_plane" | "too_far" | "too_narrow" | "bearing" | "closed" | "unknown_hole"
    gate_z_m: Optional[float]
    barrier_score: int
    barrier_x_min_m: Optional[float]
    barrier_x_max_m: Optional[float]
    clear_width_m: float             # chosen lane, else widest run, else 0.0
    x_left_m: Optional[float]
    x_right_m: Optional[float]
    center_x_m: Optional[float]
    bearing_deg: Optional[float]
    free_runs: tuple[tuple[float, float], ...]
    look_ahead_z_m: Optional[float]
    lane_valid_frac: Optional[float] # FREE cells / cells in the chosen lane rectangle
    column_valid_frac: Optional[np.ndarray]  # (nx,) FREE-cell fraction per column over the look-ahead

def analyze_gate_bev(bev: BevGrid, cfg: GatePassConfig,
                     extra_blockers: Optional[np.ndarray] = None,
                     committed_distance_m: Optional[float] = None) -> GateAnalysis: ...

class GapDebouncer:
    def __init__(self, cfg: GatePassConfig) -> None: ...
    def reset(self) -> None: ...
    def update(self, analysis: GateAnalysis, frame_ts: float, now: float) -> None: ...
    seen_closed: bool                 # latched until reset
    closed_ref: Optional[GateAnalysis] # the analysis that completed SEEN_CLOSED
    open_and_clear: bool              # true only on the current streak
    open_streak: int; non_open_streak: int

@dataclass(frozen=True)
class StopTierDet:
    label: str
    range_m: Optional[float]          # None = unknown

@dataclass(frozen=True)
class GatePassInput:
    now: float
    request: Optional[GatePassRequest]
    armed: bool
    rc_live: bool
    sticks_neutral: bool              # within the auto-disarm deadband
    sticks_neutral_s: float           # how long
    phone_estop: bool
    other_mode_requested: bool        # FOLLOW_ME, waypoint, gesture, calibration, emergency
    charger_inhibit: bool
    pack_guard_block: bool
    depth_age_s: float
    frame_ts: Optional[float]         # timestamp of the frame `analysis` came from
    analysis: Optional[GateAnalysis]
    vision_fresh: bool                # detection stream fresh and session_seen
    stop_tier: tuple[StopTierDet, ...]
    person_hold_active: bool
    heading_deg: Optional[float]
    heading_age_s: float
    heading_valid: bool
    yaw_rate_dps: Optional[float]
    left_mps: Optional[float]         # measured, wheel_ground_scale applied
    right_mps: Optional[float]
    wheel_age_s: float
    commanded_mps: float              # telemetry only; stall/collision ignore it
    corridor_distance_m: Optional[float]
    in_calibration: bool

@dataclass(frozen=True)
class GatePassOutput:
    state: GatePassState
    drive: bool                       # True only in ALIGNING / COMMITTING
    v_cmd: float                      # 0 <= v_cmd <= creep_v_cmd
    yaw_cmd: float                    # |yaw_cmd| <= pivot_yaw_max
    target_heading_deg: Optional[float]   # set in COMMITTING only
    enter_gate_pass_mode: bool        # this tick entered ALIGNING
    exit_to_manual: bool              # this tick left ALIGNING / COMMITTING
    exit_reason: Optional[str]
    refused: Optional[str]            # a request refused this tick, with the reason
    status: dict                      # JSON-safe, for SSE / UI (section 5.8)

class GatePassController:
    def __init__(self, cfg: GatePassConfig) -> None: ...
    def update(self, inp: GatePassInput) -> GatePassOutput: ...
    def snapshot(self) -> dict: ...
    @property
    def state(self) -> GatePassState: ...
    @property
    def gate_search_hint_m(self) -> Optional[float]: ...  # track_gate_z_m for the next analysis; None outside ALIGNING
```

Invariants (each has a test):
- I1 `0 <= v_cmd <= cfg.creep_v_cmd`; `|yaw_cmd| <= cfg.pivot_yaw_max`; all finite.
- I2 `drive` False implies `v_cmd == 0` and `yaw_cmd == 0`.
- I3 `drive` True only in ALIGNING or COMMITTING.
- I4 An abort condition true on a tick gives that tick `drive` False, state ABORTED, `exit_to_manual` True when it was driving. No one-tick lag. GO on the same tick does not win.
- I5 ALIGNING is entered only from WATCHING_OPEN (debouncer `seen_closed` true in the same session, same-gate rule met) or from CONFIRM_OPEN on a "go" request. Never from IDLE, COMPLETE or ABORTED. A single-step GO without seen-closed is refused.
- I6 COMPLETE and ABORTED go to IDLE on the next tick; leaving IDLE needs a new request, and every request is checked against the start gates.
- I7 Distance in COMMITTING never exceeds `min(D, max_commit_distance_m)` by more than one tick of travel at the measured speed; D > cap aborts at the handoff.
- I8 Deterministic: the same input sequence gives the same outputs. No wall clock, no randomness, no globals.
- I9 `build_bev` and `analyze_gate_bev` do not modify their inputs; an all-zero, all-65535 or empty frame gives UNKNOWN, never an exception and never OPEN. A zeroed 1.25 m rectangle over an opening, or `< 0.35 m` depths there, is never OPEN.
- I10 A depth frame with a different shape than the cached intrinsics is accepted (the column/row vectors are rebuilt).
- I11 Non-finite or missing inputs (None heading, NaN speed) are treated as stale, which aborts in a driving state and refuses a start.

### 9.2 `tools/replay_gate_snapshots.py`

```
python3 tools/replay_gate_snapshots.py FILE.npz [FILE.npz ...]
    [--expect closed|partial|open ...]   # one per file, in order; exit 1 on a mismatch
    [--max-height-m M]                   # override obstacle_max_height_m (1.0 and 1.5)
    [--pitch-deg D]                      # pitch the fallback pose about camera x
    [--dropout P --seeds K]              # P of the valid pixels set to 0, K seeded runs (use 0.15);
                                         # exit 1 unless each run keeps the verdict or fails
                                         # closed to UNKNOWN "low_valid" (counted, printed)
    [--stress-holes]                     # zero a 1.25 m rectangle over the opening, and
                                         # separately write <0.35 m there; fail if either is OPEN
    [--ascii]                            # always-on compact BEV: # OCCUPIED, . FREE, ? UNKNOWN
    [--bench N]                          # median and p95 of N runs of build_bev + analyze
    [--set name=value ...]               # override GatePassConfig fields (sweeps)
    [--json]                             # one JSON object per file
```

- Loads with `np.load(path, allow_pickle=False)`. Keys: `depth` (uint16 2D), `meta` (JSON string with `intrinsics` [fx, fy, cx, cy]); optional `accel_mss` [ax, ay, az] in `meta` gives the gravity pose, otherwise the fallback.
- Prints per file: verdict, clear width, center offset, gate depth, per-lane valid %, `valid_frac`, `ground_fit_frac`, pose source and tilt, occupied cells, barrier score, every free run, blocked reason, build/analyze timing (ms), and a compact ASCII top-down BEV (`#` OCCUPIED, `.` FREE, `?` UNKNOWN).
- `--stress-holes` locates the opening from the un-punched analysis (chosen lane if present, else 1.25 m about x=0 at `gate_z_m`) and asserts both punched frames are not OPEN.
- Read-only. No hardware import. Runs on the Mac and on the Pi. Does not import `config`, `depthai` or `pi_app.hardware`.

### 9.3 `pi_app/tests/test_gate_pass.py` (pytest)

Synthetic scenes come from a small ray-caster in the test file: given intrinsics (this unit's), a `CameraPose` and a list of boxes (x0, x1, z0, z1, h0, h1), it renders the ground plane and the boxes into a uint16 depth frame (nearest hit per pixel; sky = 0). Gate parts: two posts 0.1 m wide, 1.5 m tall; a leaf of 6 rails 0.04 m high from 0.2 to 1.27 m; a closed leaf spans the posts; an open leaf is a set of short boxes along a line from the hinge.

Tests:
1. `GatePassConfig.__post_init__`: default config (3 deg, 1.25 m) is accepted; `heading_abort_deg=6.0` with 1.25 m / 0.82 m raises; 3 deg passes. Negative times, `creep_v_cmd` 0, min_clear too tight, also raise.
2. Projection: a single wall at z = 3.0 m across the frame lands in grid rows 3.0 +/- 0.05 m; a post at x = +1.0 m lands in column x 1.0 +/- 0.05 m; cx is not assumed to be W/2. `camera_x_offset_m=0.20` shifts that post by 0.20 m.
3. Height slice: a box 0-0.12 m tall is not occupied; 0.15-0.4 m is; a box entirely above `obstacle_max_height_m` is not. Ground floor stays 0.15 m.
4. Area rule: 18 px at 0.4 m (sky speckle) is not occupied; 6 px at 3.0 m is; 4 px at 3.0 m is not.
5. Edge mask: a column of pixels at u < 8 is ignored. A left post whose image column sits near `edge_mask_px` is not required to occupy (the mask may eat it); the test pins that u < 8 never occupies.
6. Pose: `camera_pose_from_gravity((0, -9.81, 0))` is level; a 3 degree pitch rotates a rendered scene back to the same grid (+/- 1 cell); |a| = 8.0 gives the fallback; 7 degrees tilt gives UNKNOWN "tilt".
7. Ground check: a frame rendered 0.15 m too high (wrong camera height) gives UNKNOWN "ground_mismatch".
8. Three-state holes: zero a 1.25 m rectangle over a synthetic OPEN opening -> not OPEN; write `< 0.35 m` in that rectangle -> not OPEN; all-zero frame -> UNKNOWN, never OPEN.
9. Classification on synthetic gates: closed -> CLOSED; a 0.6 m gap -> PARTIAL "too_narrow"; a 1.5 m gap -> OPEN with the width within 0.10 m below the truth and never above; an open leaf that swings into the lane 1.5 m behind the gate plane -> PARTIAL; a post 1.9 m behind the gate plane in the lane -> PARTIAL; the same post 2.3 m behind -> OPEN (outside the look-ahead). Tall grass below 0.15 m and sky noise above the ceiling do not occupy.
10. Visibility: a 1.5 m gap at x = 2.0 m (partly outside the FOV at the gate depth) is not OPEN; a lane with bearing 25 degrees is PARTIAL "bearing".
11. Quantisation: reported `clear_width_m` <= true width for 50 random gap positions and widths.
12. `extra_blockers` turns an OPEN lane into PARTIAL.
13. Robustness: all-zero, all-65535, 1x1 and NaN-free random frames give UNKNOWN or a valid analysis, never an exception, never OPEN on all-zero.
14. Debouncer: 7 CLOSED + 1 PARTIAL + 7 CLOSED does not latch SEEN_CLOSED; 8 in a row does; a repeated frame_ts does not count; 14 OPEN then 1 UNKNOWN resets the open streak; a 0.3 m center wobble blocks OPEN_AND_CLEAR.
15. State machine, happy path watch: IDLE -watch-> WATCHING_CLOSED -> (8 CLOSED) WATCHING_OPEN -> (15 OPEN, clear 2 s) ALIGNING -> (z_gate falling with odometry, 3 handoff polls) COMMITTING -> (distance D) COMPLETE -> IDLE; `enter_gate_pass_mode` and `exit_to_manual` each true on exactly one tick.
16. Already-open: "go" before OPEN_AND_CLEAR is refused; "go" after 15 s is refused (ABORTED "confirm_timeout"); "go" in IDLE is refused; a valid two-step GO enters ALIGNING. A single-step GO when the gate was never seen closed is refused.
17. Never auto-start without seen-closed: a watch that sees only OPEN never enters ALIGNING.
18. Same gate: OPEN with z_gate 1.0 m nearer than the closed reference, or a lane outside the closed barrier extent, does not start.
19. Person: a stop-tier detection at 7.9 m or with range None blocks the start and resets the 2 s clear timer; at 8.1 m it does not; a detection in ALIGNING or COMMITTING aborts "person" and that tick has `yaw_cmd==0`; `person_hold_active` aborts. `vision_fresh=False` with `stop_tier=()` never starts or holds the clear timer.
20. One test per abort reason in section 5.7 table, in ALIGNING and in COMMITTING: the tick it appears gives ABORTED, `drive` False, `exit_to_manual` True, and the reason string. Includes `corridor_unmeasured` on `None` and on `inf`, `depth_stale` on `analysis is None`, RC override / disarm / E-STOP, heading abort > 3°, distance cap and time cap.
21. Handoff: not centred at z_gate 0.99 m aborts "not_aligned"; D > 5.5 m aborts "commit_too_long" with no COMMITTING tick; one poll at the handoff gate does not commit, three consecutive do.
22. COMMITTING: distance from wheel speeds stops at D; reverse wheel speed aborts "collision" on the first tick too; stalled wheels for 0.5 s against `commit_speed_mps` abort "stall"; a sudden drop from ~`commit_speed_mps` to ~0 aborts "collision"; heading 3.1 degrees off aborts; the time cap aborts; a still-visible committed-lane column turning OCCUPIED or UNKNOWN aborts "lane_blocked" the same tick.
23. Abort beats simultaneous GO: CONFIRM_OPEN with GO and phone E-STOP on the same tick is ABORTED, `drive=False`.
24. Invariants I1-I3 and I8 checked on every output of a 2,000-tick randomised input sequence (seeded).
25. Snapshot regression: if `docs/data/gate_snapshots/*.npz` exist, the three files give CLOSED, PARTIAL and OPEN at the defaults (skipped when absent, with the reason printed).
26. Import hygiene: importing `pi_app.control.gate_pass` does not import `depthai`, `pi_app.hardware` or `config` (check `sys.modules`).
27. Tracked window: a rendered 1.35 m and 1.6 m gate at 1.30 m is OPEN with the hint and UNKNOWN "no_gate_plane" without it (acquisition keeps 1.5 m); with the hint a solid or no-depth object in the lane, or an all-zero frame, is still not OPEN, and a gate outside the window is not found.
28. End to end on rendered frames (closed loop: the wheels follow the command, the gate distance shrinks by the wheel travel, the caller passes the hint in ALIGNING and the remaining travel in COMMITTING): ALREADY_OPEN -> GO -> ALIGNING -> COMMITTING -> COMPLETE for a 1.35 m and a 1.5 m gate; the 3 polls up to the handoff are OPEN at <= 1.30 m. Edge cases: a 2.4 m gate whose posts leave the FOV aborts "gap_lost" before the handoff; a post that drops out of view never puts the lane past the FOV edge and the pass never commits; an object (solid or no depth) stepping into the lane 0.3 m before the handoff aborts "gap_lost" within 3 polls with no COMMITTING tick; a yaw-rate spike on the 2nd handoff-ready poll resets the streak and the commit comes on 3 fresh consecutive polls.
29. Dropout: 15 % random dropout on rendered closed / partial / open frames keeps the verdict or fails closed to UNKNOWN "low_valid"; never a new OPEN, never a wider lane.

Pass criteria for Phase 1: `python3 -m pytest pi_app/tests/test_gate_pass.py -q` is 100 % green, the replay tool reports the numbers listed as NOT measured in section 3.3 (including `--stress-holes` and `--max-height-m 1.0`), and Grok's adversarial review of the code finds no open safety defect. Phase 2 is not started until that review and Kevin's answers in section 11.

## 10. Phase 2 checklist (NOT to be built until Phase 1 and its review pass; Kevin's go)

Do not touch `pi_app/control/controller.py`, `pi_app/hardware/oak_depth.py` or `config.py` in Phase 1.

1. Config: `config.GatePassConfig` (`Config.gate_pass`) with `enabled = True` (Phase 2 brief, 2026-12-12): every run still needs the operator's tap while armed in MANUAL, and nothing starts by itself. Its measured geometry (section 0b) overrides the module dataclass defaults, which carry the same values.
2. Vision thread: `OakDepthReader.set_gate_pass_wanted()`; when wanted, `build_bev` + `analyze_gate_bev` after each depth poll, **including the whole of COMMITTING**, passing `track_gate_z_m=controller.gate_search_hint_m` (read under the same lock as the state) and in COMMITTING `committed_distance_m` = remaining travel; publish `(analysis, frame_ts)` under the lock; latch the gravity pose from the stationary accelerometer mean. Log the latency each minute.
3. Controller — introduce `_is_autonomous_mode()` and use it everywhere the code now lists FOLLOW_ME and WAYPOINT_NAV as the autonomous set. GATE_PASS is autonomous. The helper is `return self._mode in ("FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS")`. Wiring checklist (every row is a code site, not a comment):

   | Site | Today | Phase 2 |
   |---|---|---|
   | `_leave_autonomy_on_operator_estop` | `self._mode not in ("FOLLOW_ME", "WAYPOINT_NAV")` | `_is_autonomous_mode()`; phone E-STOP ends GATE_PASS on that tick |
   | `_leave_autonomy_if_pack_guarded` | same set | pack guard ends GATE_PASS on that tick |
   | `process()` command routing | `if WAYPOINT_NAV ... elif FOLLOW_ME ... else RC/phone` | `elif GATE_PASS:` feeds `GatePassController.update`, `mix_to_bytes(v_cmd, yaw_cmd)` |
   | `_slew_rates_for_mode` | unknown mode → MANUAL rates | GATE_PASS uses the WAYPOINT_NAV rates (140 / 220 B/s) |
   | vision-stale exit | FOLLOW_ME has `_leave_follow_me_if_vision_stale`; WAYPOINT_NAV has `_leave_waypoint_nav_if_unsafe` | GATE_PASS aborts `"vision_stale"` on that tick (module already does; controller must not keep commanding) |
   | disarm | WAYPOINT_NAV dropped when `not is_armed`; FOLLOW_ME via safety events | GATE_PASS dropped on disarm on that tick |
   | IMU heading hold | WAYPOINT_NAV ALIGN is visual; DRIVE holds heading | suppress IMU correction during ALIGNING (visual yaw only); set `set_target_heading` once at COMMITTING handoff and hold; never re-capture every tick |
   | `main.py` person-hold `autonomous=` | `mode != "MANUAL"` | already true for GATE_PASS; do not change it to an explicit two-mode list |
   | `_detections_floor_reason` | comments name FOLLOW_ME / WAYPOINT_NAV | GATE_PASS is autonomous: stale detections cap forward at 0 |
   | phone override bytes | ignored in FOLLOW_ME / WAYPOINT_NAV | ignored in GATE_PASS too |

   Grep test (required): list every `"WAYPOINT_NAV"` and `"FOLLOW_ME"` literal in `pi_app/` (controller, main, web). Fail when a new autonomous decision has no GATE_PASS / `_is_autonomous_mode()` branch. The test is the checklist, not a comment in this doc.

   Other controller work:
   - feed `GatePassInput` each tick before the command is computed; on `enter_gate_pass_mode` set the mode; on `exit_to_manual` set MANUAL with the exit reason in telemetry, like `waypoint_nav_exit_reason`;
   - command: `mix_to_bytes(v_cmd, yaw_cmd)` as WAYPOINT_NAV; in COMMITTING `set_target_heading(target_heading_deg)` once at the handoff; then the IMU correction (COMMITTING only), the obstacle scaling, charger, disarm, pack limit and the slew limiter, unchanged and in the same order;
   - the person stop, the corridor and the 0.8 m stop are not touched (diff review checks this);
   - pass `vision_fresh` as the real freshness flag; never synthesise `stop_tier=()` on stale to satisfy person-clear.
4. Web: `POST /api/gate_pass` (`watch`, `already_open`, `go`, `cancel`) under the existing control-route peer rule (local and tailnet only); `gate_pass` in SSE telemetry; the MORE panel buttons and status line.
5. Logging: one JSON event per state change with the analysis; the depth frame at SEEN_CLOSED, at the start and at the handoff saved as `.npz` in the same format as the snapshots (for replay).
6. Stand test (wheels off the ground; ask Kevin whether the wheels are blocked before any test that can spin them): gravity tilt vs ground fit within 1.5 degrees; Pi latency within 5 ms; each abort reason forced once (stick, disarm, phone E-STOP, ch4, unplug the OAK, charger, cancel) and the wheels go to neutral through the slew ramp; no motion in the watch states.
7. Log-only field run: the pass logic runs with motion disabled (`drive` forced False in the controller) at three gates, morning, midday and dusk, 20 closed/open cycles each. Pass: no OPEN while closed or partial; OPEN within 2 s of the gate fully open and Kevin behind the robot; record every UNKNOWN reason.
8. First powered pass: the 12 ft gate of the snapshots, a spotter at the hinge post outside the swing, Kevin with the RC behind the robot, `max_commit_distance_m` 3.5. Then the full value.
9. Grok safety review of the Phase 2 diff before each push that can move the robot. Tell Kevin before the push: it restarts `wall-e`.

### 10.1 Phase 2 as built (branch `gate-pass-v1`, 2026-12-12, not pushed)

Items 1-5 are built; 6-9 (stand test, log-only field run, first powered pass, Grok review of the diff) are still open. Where the build differs from the checklist above:

- Web: four routes instead of one, all `@local_peer_required` (GET included): `GET /api/gate_pass`, `POST /api/gate_pass/watch`, `POST /api/gate_pass/confirm_open` with an explicit `{"step": "already_open"}` or `{"step": "go"}` (anything else is 400), `POST /api/gate_pass/cancel` (never refused, not even under the phone E-STOP latch; the starts are). The `/drive` MORE panel and the dashboard both show the badge (IDLE / WATCHING / OPEN (w m) / ALIGNING / COMMITTING / COMPLETE / ABORTED:reason) and WATCH GATE, ALREADY OPEN, ALREADY OPEN: GO (enabled only on `go_allowed`) and STOP / CANCEL. `gate_pass` is in the SSE and in `/api/drive/robot`.
- Start warm-up: the BEV runs only while requested, so a WATCH / ALREADY_OPEN request reaches the module only once the reader has analysed a frame received after the request (1.5 s cap; then the module refuses it "depth_stale").
- Exits: COMPLETE ramps to the sticks through the slew at the MANUAL rates. Every abort pins the slew at neutral (the phone E-STOP / pack-guard stop): a MANUAL target is neutral, so the 0.8 m hard stop would not see it, and a DECEL ramp ran the creep one more tick. A held stick then ramps up from neutral. The start ramps from neutral at 140 B/s (no `snap_first_command` step).
- Pack guard: GATE_PASS ends on any block, the latch included (FOLLOW_ME / WAYPOINT_NAV keep ramping down on a latch).
- A ch4 FOLLOW_ME edge or a FOLLOW_ME gesture during a pass ends it ("mode_change") and does not start FOLLOW_ME. Web FOLLOW_ME / waypoint starts and the bench twitch are refused while a pass or watch runs.
- Pose: gravity from a still accelerometer mean (>= 0.5 s) in the first 2 s of each activation, else the level fallback; latched once. No factory calibration in the reader: no analysis (the pass sees stale depth).
- Not built: the `.npz` frames at SEEN_CLOSED / start / handoff (item 5). Each state change is one JSON event with the status.
- Grep test: `pi_app/tests/test_gate_pass_controller.py::TestAutonomousSetGuard` (AST): a set literal with FOLLOW_ME and WAYPOINT_NAV but not GATE_PASS fails, and a new single-mode check in `controller.py`, `main.py` or the web layer fails until it is reviewed and listed.

### 10.2 Phase 3: S-curve alignment planner (2026-12-12, report-only, not pushed)

`pi_app/control/gate_reposition.py` plans on the same BEV (no new projection): STRAIGHT_OK, REPOSITION_PLAN (quintic or dual-arc S-curve to a staging point on the gate centreline, `stage_standoff_m` 1.30 before the gate) or NO_GO with a reason. The whole swept footprint (width + 2 x `side_margin_m` 0.20, rear overhang 1.13 m) must miss every OCCUPIED cell, keep in-view UNKNOWN cells up to the gate plane under `max_unknown_frac` (0.02), and keep the swing over never-seen ground under `max_unobserved_swing_m` (0.30). A cell out of view now still counts as seen if the camera has it in view 0.30 m of travel before the body reaches it (the per-frame `recheck_plan` covers it).

- `GatePassConfig.reposition_enabled` is False. Off: v1 exactly (test pinned). On: the reader plans in the watch states and the status shows `reposition_verdict`, `reposition_reason`, `reposition_lateral_m`; no state drives the plan. A driving REPOSITIONING state needs Kevin's word and a Grok review.
- Finding: the rear 1.2 m ends beside the start pose, on ground no forward camera pose sees, so the blind swing equals the lateral shift. At 0.30 m the planner accepts about 0.30 m of offset; the +0.65 m gate of the sim is NO_GO `unobserved_swing` (it plans and clears only with the limit raised to 0.70, sim only).
- Sim and replay: `tools/sim_gate_pass.py` (rendered depth -> real BEV -> planner -> tracker, re-check every frame). Real snapshots: open and partial NO_GO `excess_offset` (gap centre -1.05 / -1.23 m), closed NO_GO.

## 11. Open items for Kevin

1. CLOSED (2026-12-12). Robot height with the GPS plate 1.378 m; `obstacle_max_height_m` 1.50. The 1.2 m line in the open snapshot blocks (OPEN 1.35 m). A planned handlebar mount that is taller needs a new measurement.
2. ANSWERED (Kevin, 2026-12-15). Some gates have a wire across above. The wire on the field gate opens with the gate. A wire must be down before a pass, and the robot does not decide that itself (section 00a).
3. CLOSED (2026-12-12). Camera to the rear 1.13 m; lateral offset 0.0; camera height 0.489 m; width 0.848 m (section 0b).
4. Accept the "stand behind the robot" rule and the person/animal clear range? Kevin set it to 2.5 m on 2026-12-13.
5. Accept the automatic start after seen-closed (watch mode) without a deadman, as chosen? Alternative: the phone shows GO when the gate is open, and the pass runs only while GO is held.

Design defects from the Phase 1 code review (2026-12-12):

6. CLOSED (2026-12-12). The handoff could not happen: the plane search was [1.5, 4.0] m only, so a real BEV never reported `gate_z_m <= handoff_z_m`. Fixed by the tracked window in ALIGNING (section 4 item 2, `gate_search_hint_m`) with its own score floor (10) and visibility at the posts; acquisition keeps 1.5 m and 20. The xfail test is now a passing test, with rendered end-to-end and edge-case tests (section 9.3 items 27-28).
7. CLOSED (2026-12-12). `min_valid_frac` stays 0.40 (fail-closed); the dropout check is 15 %, and a fall to UNKNOWN "low_valid" counts as fail-closed, not a change (section 3.3). Residual: the closed snapshot (42.9 % valid) is UNKNOWN under 15 % dropout, and the open one is at 0.401. A real half-sky frame a few points less valid than these reads UNKNOWN: watch mode then waits or times out. That is safe; Phase 2 field logs must record how often it happens.
8. Open. `gate_track` as specified (0.3 m over 0.5 s) catches a jump of the tracked plane, not a plane that stops moving: at 0.39 m/s a frozen plane drifts 0.2 m per window.

## Appendix: probe method (2026-12-12)

All numbers in section 3 come from NumPy probes run on Kevin's Mac against the three `.npz` files, read-only. Back-projection as in 2.2 with the fallback pose; the grid, the area rule and the gap finder as in 2.3 and 4, with the z_gate search to 4.5 m (4.0 in the spec; all three snapshots found z_gate between 3.08 and 3.18 m, so the result is the same). Ground plane: RANSAC (200 iterations on 4,000 sampled points, 3 cm threshold) over pixels below row cy + 40 at 0.5-3.0 m, then a least-squares refit on all inliers. The replay tool replaces these probes and must reproduce the section 3.3 class separation (CLOSED / PARTIAL / OPEN) within one cell (0.05 m) at the 1.5 m ceiling, and must not report OPEN under `--stress-holes`.
