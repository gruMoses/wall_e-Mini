# Design: Gate Pass v1

Status: DRAFT for adversarial review (Grok), 2026-12-12. Nothing is built. Phase 1 (section 9) is pure code, tests and an offline tool: it cannot move the robot. Phase 2 (section 10) wires it into the controller and needs Kevin's go after the Phase 1 review.

The robot drives itself through an open farm gate: straight through, slowly, and stops on the far side in MANUAL. The camera finds the opening in a bird's-eye grid built from the depth frame. The robot lines up while it can still see both posts, then holds its gyro heading and counts wheel distance through the part the camera cannot see.

Safety rules that apply here come from `CLAUDE.md`, "Safety principle (Kevin, 2026-09-27)": autonomous input must not cause human harm. GATE_PASS is an autonomous mode and keeps every protection FOLLOW_ME and WAYPOINT_NAV keep.

## 1. Scope

### 1.1 In scope (v1)

- A straight-through farm gate: tubular steel (like the red 12 ft gate of the snapshots) or a welded-wire panel gate, hinged on a post, opened by a person.
- The robot is parked by the operator 2.0 m to 4.0 m in front of the gate, roughly facing it (within 20 degrees of the opening's centre).
- The opening, seen straight along the robot's heading, is at least `min_clear_width_m` = 1.25 m wide (robot 0.82 m, `ObstacleAvoidanceConfig.robot_width_m`, plus 0.215 m each side), from the robot's nose to `look_ahead_past_gate_m` = 2.0 m beyond the gate plane, at every height from `obstacle_min_height_m` to `obstacle_max_height_m`.
- Near-level ground: the camera's gravity tilt is at most 5 degrees and the ground ahead fits the camera pose (section 2.6).
- The robot ends on the far side, stopped, in MANUAL.

### 1.2 Not in scope (v1), with the hook for later

| Not in v1 | Why | Hook left in v1 |
|---|---|---|
| 2-wire electric fence "gates" (auto-detect that the wires are down) | Depth does not see a 4 mm wire reliably. The open snapshot shows a thin line at 1.2 m that is found over 0.6 m of a 1.35 m span and missed over the rest (section 3.3). | `analyze_gate_bev()` takes an optional `extra_blockers` mask (bool, same shape as the grid). A later RGB wire check ORs its cells in. v1 passes `None`. |
| S-curve repositioning (gate at an angle, jogged approach, inner fence in the way) | Needs path planning around obstacles and a larger blind-zone model. | `GapAnalysis` reports every free run, not only the chosen one (`free_runs`), so a planner can choose. v1 uses one straight lane only; a jog is PARTIAL. |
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
- lateral: `x = r . p`
- forward: `zf = f . p`

Sources of `d`, in order:
1. Gravity. `d = -a / |a|` from the OAK accelerometer (`_ImuState.ax_mss, ay_mss, az_mss`; at rest it reads about -1 g on Y, i.e. it points up). Accepted only when: the mean over at least 0.5 s while the robot is stationary (wheel eRPM 0, `stationary` true), `| |a| - 9.81 | <= 0.5 m/s^2`, and the tilt (angle between `d` and +y) is at most `max_tilt_deg` = 5. Latched at the start of a watch (the robot stands still) and not updated while the wheels turn: the accelerometer then carries motion.
2. Fallback: `d = (0, 1, 0)` (camera level on the chassis) with `pose.source = "fallback"`. Used when gravity is not available or not accepted. Shown on the phone.

Height: `height_m` = `ObstacleAvoidanceConfig.camera_height_m` (0.497 m). The snapshots measure 0.488-0.494 m (section 3.2).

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
| `obstacle_min_height_m` | 0.15 | grass, leaves and ground noise below; 0.10 and 0.20 gave the same verdicts (section 3.3) |
| `obstacle_max_height_m` | robot height + 0.10 m; **robot height not measured** | 1.5 is the placeholder; it changes the OPEN result (section 3.3) |
| `cell_min_px` | 3 | |
| `cell_min_area_m2` | 2.0e-4 | metric area of the pixels in the cell |

A cell is OCCUPIED when its pixel count is at least `cell_min_px` AND its metric area is at least `cell_min_area_m2`. The metric area of one pixel at depth z is `z^2 / (fx * fy)`. The area rule scales the speckle threshold with range: a 4 cm post 0.3 m tall is about 0.012 m^2 at any range (60 times the threshold), a 3 cm rail across a 5 cm cell is about 0.0015 m^2, and the near sky speckle of the partial snapshot (up to 18 px at 0.4 m) is at most 1.4e-5 m^2. A plain pixel count cannot do both: 6 px at 3 m (2.6e-4 m^2) is kept, 18 px at 0.4 m is noise. At 3 m the area rule needs at least 5 px per cell, so it, not `cell_min_px`, sets the floor beyond about 2.3 m.

CAUTION: a single thin wire (about 4 mm) is at the threshold. v1 does not claim to see wires (section 1.2).

Persons are NOT masked out of the BEV (the corridor masks them; the BEV must not). A person in the lane is an obstacle.

### 2.4 Algorithm (`build_bev`)

Vectorised NumPy, no Python loop over pixels:
1. Precompute per column `xn = (u - cx)/fx` and per row `yn = (v - cy)/fy` (float32, cached per intrinsics).
2. `z = depth_mm * 0.001` (float32); valid = depth in [350, 6500] and column not in the edge mask.
3. `h`, `x`, `zf` as in 2.2 (three broadcast multiply-adds each).
4. keep = valid & h in [min_h, max_h] & x in [x_min, x_max) & zf in [z_min, z_max).
5. `flat = iz * nx + ix`; `count = bincount(flat)`; `area = bincount(flat, weights = z^2/(fx*fy))`.
6. `occupied = (count >= cell_min_px) & (area >= cell_min_area_m2)`.
7. Quality numbers: `valid_frac` (valid pixels / all pixels) and `ground_fit_frac` (section 2.6).

### 2.5 Latency

- Measured on Kevin's Mac, 2026-12-12, level-frame variant (`d = (0,1,0)`): 0.83-0.88 ms per frame for steps 1-6 (mean of 20 runs).
- The vector form with a tilted `d` adds three multiply-adds per pixel; not timed (the probe was blocked).
- Pi 5: NOT measured. Budget: 5 ms for `build_bev` + `analyze_gate_bev` at 15 fps. The replay tool (`--bench`) gives the number; run it on the Pi in Phase 2. If the budget fails: drop every second row (halves the cost; row pitch at 3 m is still 6.6 mm).
- Where it runs (Phase 2): in the vision thread right after the depth poll, only while a gate pass is wanted (`set_gate_pass_wanted(True)`), so it costs nothing otherwise. The controller reads the latest `GapAnalysis` with the depth frame's timestamp.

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

Baseline settings of section 2.3 (`edge_mask_px` 8, area 2e-4, min height 0.15, max height 1.5):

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
- Open, right edge at x = -0.20: a thin horizontal line at height 1.20-1.24 m, depth 3.20-3.25 m, image rows 95-99, columns 308-400 (x -0.20 to +0.40), 20-32 px per cell. It is at the gate plane and flat in depth. Most likely a wire across the gateway (the closed RGB shows a wire from post to post above the top rail). It is found over 0.6 m and missed further left, under which the free run passes. **Ask Kevin** (section 11).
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

NOT measured (the replay tool must produce them before the Grok review of Phase 1 closes): `ground_fit_frac` on each snapshot; timing of the tilted-pose variant; robustness to 30 % random pixel dropout (20 seeded runs per snapshot; the verdict must not change).

## 4. Gap analysis (`analyze_gate_bev`)

Input: `BevGrid`, `GatePassConfig`, optional `extra_blockers`. Output: `GapAnalysis`. Pure; one call per depth frame.

1. Quality gates, in order (first failure gives UNKNOWN with that reason): `valid_frac < min_valid_frac` (0.40) "low_valid"; `pose_tilt_deg > max_tilt_deg` "tilt"; `ground_fit_frac < min_ground_fit_frac` "ground_mismatch".
2. Gate plane. Row score = occupied cells with |x| <= `gate_search_half_width_m` (2.0) per grid row; smooth with a box of 7 rows (0.35 m); `z_gate_m` = centre of the best row with z in [`gate_z_min_m` 1.5, `gate_z_max_m` 4.0]. `barrier_score` = the smoothed value. Below `min_gate_score` (20): UNKNOWN "no_gate_plane" (the robot does not know where the gate is). The barrier x-extent (`barrier_x_min_m`, `barrier_x_max_m`) is the span of occupied cells in rows z_gate +/- 0.175 m.
3. Look-ahead: `z_far = z_gate + look_ahead_past_gate_m` (2.0). If `z_far > z_max_m` (6.0): UNKNOWN "too_far".
4. Projection: a column is BLOCKED when any cell in rows z_min..z_far is occupied (or set in `extra_blockers`). This is the straight lane along the robot's heading: an oblique approach narrows the projected gap, which is correct.
5. Visibility: a column is VISIBLE when its whole width is inside the image at depth `z_gate - 0.3`, with a margin of `fov_margin_deg` (2). Use the real asymmetric half-FOVs after the edge mask: left `atan((cx - edge)/fx)` (35.6 degrees), right `atan((W - edge - cx)/fx)` (33.0 degrees). A column that is not visible is not free.
6. Free runs: maximal runs of columns that are visible and not blocked. `free_runs` lists all of them (start, end in m).
7. Lane: among the runs at least `min_clear_width_m` wide, the one whose centre has the smallest |x|. Report `clear_width_m`, `x_left_m`, `x_right_m`, `x_center_m`, and `bearing_deg = atan2(x_center_m, z_gate_m)`. With no such run, report the widest run for display.
8. Status:
   - OPEN: a lane exists and |`bearing_deg`| <= `max_lane_bearing_deg` (20).
   - CLOSED: no lane, `barrier_score >= min_closed_score` (60), and the widest run < `closed_max_gap_m` (0.40).
   - PARTIAL: everything else with a gate plane ("too_narrow", "bearing", or "jog").

Quantisation is conservative: a cell with any qualifying pixels is fully occupied, so the reported width is at most 0.10 m smaller than the true one, never larger.

### 4.1 Debounce (`GapDebouncer`)

Counts only FRESH polls: a new depth frame timestamp, frame age <= 0.2 s. A repeated frame changes nothing.
- SEEN_CLOSED: CLOSED on `closed_polls` (8, about 0.53 s at 15 fps) consecutive fresh polls. Latches the closed reference (`z_gate_m`, barrier x-extent).
- OPEN_AND_CLEAR: OPEN on `open_polls` (15, about 1.0 s) consecutive fresh polls, with `x_center_m` within 0.15 m of its running mean over those polls. Any non-OPEN poll resets the count to 0.
- In ALIGNING: `open_lost_polls` (3) consecutive non-OPEN fresh polls ends the pass ("gap_lost"). A single bad frame does not.

## 5. State machine and safety

### 5.1 States

```
IDLE --watch--> WATCHING_CLOSED --SEEN_CLOSED--> WATCHING_OPEN --OPEN_AND_CLEAR + same gate + person clear--> ALIGNING
IDLE --already_open--> CONFIRM_OPEN --go (OPEN_AND_CLEAR + person clear, within 15 s)--> ALIGNING
ALIGNING --handoff--> COMMITTING --distance reached--> COMPLETE
any non-terminal state --abort--> ABORTED
COMPLETE / ABORTED --(next tick)--> IDLE, controller mode MANUAL
```

- IDLE, WATCHING_CLOSED, WATCHING_OPEN and CONFIRM_OPEN do not drive. The controller stays in MANUAL; the module outputs no motion. Any stick outside the auto-disarm deadband, disarm, or `cancel` ends the watch.
- The controller mode becomes `GATE_PASS` only on the tick that enters ALIGNING, and becomes `MANUAL` on the tick that leaves COMMITTING or aborts.
- `go` is honoured only in CONFIRM_OPEN, and only when OPEN_AND_CLEAR and person-clear are true on that tick. There is no other path into ALIGNING.

### 5.2 Watch-for-open (default; Kevin's choice)

1. Kevin parks the robot 2-4 m in front of the closed gate, armed, sticks neutral, and taps **GATE: WATCH** in the `/drive` MORE panel.
2. Start gates (all must pass; else the request is refused with the reason, as for FOLLOW_ME): armed; RC live; sticks neutral for 0.5 s; no phone E-STOP latch; no charger inhibit; no pack guard block; depth fresh; detection stream fresh and `session_seen`; heading fresh; wheel telemetry fresh; no person stop hold active; mode MANUAL; not in calibration.
3. WATCHING_CLOSED until SEEN_CLOSED (timeout `watch_timeout_s` 120: ABORTED "watch_timeout").
4. Kevin opens the gate and walks out of view: **behind the robot**. The phone shows "OPEN 1.35 m, waiting for clear".
5. WATCHING_OPEN until all of these hold on one tick:
   - OPEN_AND_CLEAR;
   - same gate: |z_gate - closed z_gate| <= 0.5 m, and the lane lies inside the closed barrier's x-extent (the robot does not go through a gap beside the gate, for example over a down electric fence);
   - person clear (5.4) for `person_clear_s` (2.0) continuously;
   - the robot has not moved since SEEN_CLOSED: wheel distance < 0.05 m and heading change < 2 degrees (else ABORTED "robot_moved").
6. Then ALIGNING starts with no further tap. This is the only automatic start in the design.

### 5.3 "Already open: GO" (two steps)

1. Tap **GATE: ALREADY OPEN**: CONFIRM_OPEN (same start gates). The phone shows the live status.
2. **GO** is enabled only while OPEN_AND_CLEAR and person-clear are true. GO must come within `confirm_window_s` (15) of step 1, else ABORTED "confirm_timeout".
3. There is no closed reference, so the "same gate" rule does not apply. The operator's look at the gate replaces it. A robot never starts on a gate it has not seen closed without this GO.

### 5.4 Person / animal clear (before ALIGNING)

Clear means, over the last `person_clear_s` with a fresh detection stream: no stop-tier detection (person or any animal class, `OakDetectionConfig` stop tier) with a range below `person_clear_range_m` (8.0) or with an unknown range, anywhere in the frame; and no person stop hold active. Goats in the field beyond 8 m do not block; a goat at 6 m does. This is strict on purpose: the robot cannot see a person beside its body once it is in the gate.

### 5.5 ALIGNING (visual, the camera sees both posts)

- Speed: `creep_v_cmd` 0.30 (normalised, as `mix_to_bytes` with half range 127: 38 bytes, about 0.39 m/s on the ground at `wheel_ground_scale` 0.815). Never reverse.
- Steering: target bearing `bearing_deg` of the lane. |bearing| > `align_pivot_deg` (10): pivot in place, forward 0, yaw proportional as WAYPOINT_NAV ALIGN (`pivot_yaw_cmd` 0.35 max, 0.18 min). Otherwise creep with `yaw_cmd = clamp(k_bearing * bearing_deg, +/-0.15)`, `k_bearing` 0.015 per degree.
- Every fresh poll re-analyses. Abort reasons specific to ALIGNING:
  - "gap_lost": 3 consecutive fresh non-OPEN polls, or the lane narrower than `min_clear_width_m`;
  - "lane_jump": |x_center change| > 0.25 m between consecutive fresh OPEN polls;
  - "gate_track": z_gate drops by more than odometry distance + 0.3 m, or by less than odometry distance - 0.3 m, between polls 0.5 s apart while creeping;
  - "align_timeout": `align_timeout_s` (20);
  - "not_aligned": z_gate < `handoff_min_z_m` (1.0) before the handoff.
- Handoff to COMMITTING when, on one fresh OPEN poll: `z_gate_m <= handoff_z_m` (1.30), |x_center_m| <= `handoff_max_offset_m` (0.08), |bearing| <= 3 degrees, |yaw rate| <= 3 deg/s.
  - Why 1.30 m: at 1.30 m the half-FOV covers 0.88-0.91 m each side, so both posts of a 1.25 m opening (0.625 m) are still in view. At 0.90 m they leave it.
- Commit distance at handoff: `D = z_gate_m + camera_to_rear_m + clear_past_m` (0.5). If D > `max_commit_distance_m` (5.5), ABORTED "commit_too_long" before any blind travel. `camera_to_rear_m` is NOT measured (placeholder 1.0; section 11).

### 5.6 COMMITTING (blind at the sides)

- Heading: frozen at the handoff heading. The module outputs `target_heading_deg` and `yaw_cmd` 0; the controller sets `imu_compensator.set_target_heading()` as WAYPOINT_NAV DRIVE does, and the existing IMU correction holds it. No per-tick re-capture (`CLAUDE.md`: never re-apply a heading target every tick in MANUAL; here it is set once).
- Speed: `creep_v_cmd`.
- Distance: integrate the signed mean of the measured left and right wheel speeds (`erpm_to_wheel_mps` with `wheel_ground_scale` 0.815) over the tick interval. Only forward counts. Wheel slip reads long, so the robot stops early (inside the gate at worst; nobody is hurt). A slide reads short: the time cap bounds it.
- COMPLETE when distance >= D. Output neutral; the controller exits to MANUAL.
- Abort reasons specific to COMMITTING: "heading_deviation" (|heading - target| > 6 degrees); "stall" (measured mean wheel speed < 30 % of commanded for 0.5 s); "commit_timeout" (D / 0.39 m/s x 1.5 + 2 s, at most 16 s).
- Lateral error budget for a 1.25 m lane (0.215 m each side): handoff offset 0.08 m + heading error 2 degrees over 2.3 m (gate plane plus body length) 0.08 m = 0.16 m. 0.055 m spare. This is why v1 needs 1.25 m and does not do man gates.

### 5.7 Safety invariants (every state)

1. The 0.8 m person/animal hard stop (`safety_stop_radius_m`) and `PersonStopHold` stay active and unchanged. Gate pass reads them and never writes them. `main.py` passes `autonomous = mode != "MANUAL"`, so the hold treats GATE_PASS as autonomous with no change. A hold engaged during the pass stays when the mode returns to MANUAL until the sticks are neutral for 0.25 s (existing rule).
2. The front depth corridor and `ObstacleAvoidanceController.compute_throttle_scale(is_manual=False)` stay active in ALIGNING and COMMITTING, never muted. The netting mute is MANUAL only and stays so. The pass also aborts ("corridor_obstacle") when the corridor distance is below `corridor_abort_m` (1.0) in ALIGNING or COMMITTING.
   - CAUTION: the corridor ROI is the middle 50 % of rows. At 1.0 m it sees heights of about 0.28-0.71 m only. It is not a full-height guard in the blind zone; the last BEV before the handoff is.
3. The pass is ended (ABORTED, controller to MANUAL) on the tick any of these is seen, in ALIGNING and COMMITTING, and also in the watch states where it applies:

| Reason | Source (existing code) |
|---|---|
| "stick" | a stick outside the auto-disarm deadband (`_sticks_within_auto_disarm_deadband`) |
| "disarm" | `not safety_state.is_armed` |
| "phone_estop" | `_operator_estop_latched()` |
| "mode_change" | ch4 FOLLOW_ME edge, gesture, waypoint start, calibration, emergency |
| "rc_stale" | RC link not live |
| "depth_stale" | depth age > `obstacle_avoidance.stale_timeout_s` (0.5 s), or no fresh frame for 0.3 s in ALIGNING |
| "vision_stale" | `_vision_is_stale()` or not `session_seen` |
| "heading_stale" | heading age > `waypoint_nav.heading_stale_s` (0.5 s), or `_imu_heading_valid_for_odometry()` false |
| "odometry_stale" | wheel telemetry older than 0.2 s, or RPM unavailable |
| "charger" | `_charger_inhibit` |
| "pack_guard" | `_pack_guard_autonomy_block()` not None |
| "person" | person stop hold active, or a stop-tier detection closer than `person_clear_range_m` or with an unknown range |
| "gap_lost", "lane_jump", "gate_track", "not_aligned", "commit_too_long" | 5.5 |
| "heading_deviation", "stall" | 5.6 |
| "corridor_obstacle" | invariant 2 |
| "align_timeout", "commit_timeout", "watch_timeout", "confirm_timeout" | timers |
| "robot_moved" | 5.2 item 5 |
| "operator_cancel" | phone CANCEL |

4. Every exit goes to MANUAL through the slew limiter at the MANUAL rates, like the WAYPOINT_NAV exits: this tick's target is the sticks (neutral when untouched). The slew limiter is never bypassed on the exit (`CLAUDE.md`: a held stick would jump to the motors).
5. GATE_PASS slew rates: the WAYPOINT_NAV rates (140 / 220 bytes per second). `_slew_rates_for_mode` today returns the MANUAL rates for an unknown mode; Phase 2 must add GATE_PASS.
6. No reverse output in any state (`v_cmd >= 0`).
7. The module has no output that can mute, scale, release or bypass any safety layer. Its only outputs are the state, `v_cmd`, `yaw_cmd`, `target_heading_deg`, an exit reason and a status dict.
8. A start needs a fresh operator request each time. COMPLETE and ABORTED do not restart.
9. GPS is not used and not required.

### 5.8 Operator UX

- `/drive` MORE panel (Kevin wants everything in the Drive app): **GATE: WATCH**, **GATE: ALREADY OPEN**, **GO** (enabled only when allowed), **CANCEL**. The E-STOP button stays where it is and works in every state.
- Live line, from SSE telemetry `gate_pass`: state; gap status `CLOSED / PARTIAL / OPEN / UNKNOWN`; clear width (m, 2 decimals); x centre; z_gate; the reason when not OPEN; "waiting for clear" with the blocking class; pose source ("gravity" or "fallback"); the last exit reason.
- `/debug` dashboard: the same fields plus, later, a BEV thumbnail.
- Refused requests show the reason on the phone, as the FOLLOW_ME refusal does.

## 6. Residual risks for the review

1. A person hidden behind the open leaf, beside the lane, is not seen and is passed at 0.2-1.0 m in the blind zone. The UX rule is "stand behind the robot". A person who steps into the lane in the blind zone is seen only by the corridor (middle heights) and the 0.8 m stop.
2. Thin wires are not reliably seen (section 3.3). An electric wire across the opening at a height the robot can hit must be taken down by the operator.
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
| Corridor | yes | yes | yes, plus abort below 1.0 m |
| Blind travel | pivot search | none | up to `max_commit_distance_m`, heading hold + wheel distance |

## 8. Parameters (`GatePassConfig`, Phase 1 defaults)

| Name | Default | Section |
|---|---|---|
| `cell_m` | 0.05 | 2.3 |
| `x_min_m`, `x_max_m` | -3.0, 3.0 | 2.3 |
| `z_min_m`, `z_max_m` | 0.35, 6.0 | 2.3 |
| `depth_min_mm`, `depth_max_mm` | 350, 6500 | 2.3 |
| `edge_mask_px` | 8 | 2.3 |
| `obstacle_min_height_m` | 0.15 | 2.3 |
| `obstacle_max_height_m` | 1.5 (placeholder until the robot height is measured) | 2.3 |
| `cell_min_px` | 3 | 2.3 |
| `cell_min_area_m2` | 2.0e-4 | 2.3 |
| `camera_height_m` | 0.497 | 2.2 |
| `max_tilt_deg` | 5.0 | 2.2 |
| `gravity_tolerance_mss` | 0.5 | 2.2 |
| `min_valid_frac` | 0.40 | 4 |
| `min_ground_fit_frac` | 0.70 | 2.6 |
| `ground_band_m` | 0.06 | 2.6 |
| `gate_search_half_width_m` | 2.0 | 4 |
| `gate_z_min_m`, `gate_z_max_m` | 1.5, 4.0 | 4 |
| `gate_smooth_rows` | 7 | 4 |
| `min_gate_score` | 20 | 4 |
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
| `person_clear_s`, `person_clear_range_m` | 2.0, 8.0 | 5.4 |
| `creep_v_cmd` | 0.30 | 5.5 |
| `align_pivot_deg` | 10.0 | 5.5 |
| `pivot_yaw_max`, `pivot_yaw_min`, `pivot_full_error_deg` | 0.35, 0.18, 90.0 | 5.5 |
| `k_bearing`, `creep_yaw_max` | 0.015, 0.15 | 5.5 |
| `lane_jump_m` | 0.25 | 5.5 |
| `gate_track_tolerance_m` | 0.3 | 5.5 |
| `align_timeout_s` | 20 | 5.5 |
| `handoff_z_m`, `handoff_min_z_m` | 1.30, 1.00 | 5.5 |
| `handoff_max_offset_m`, `handoff_max_bearing_deg`, `handoff_max_yaw_rate_dps` | 0.08, 3.0, 3.0 | 5.5 |
| `camera_to_rear_m` | 1.0 (placeholder, measure) | 5.5 |
| `clear_past_m` | 0.5 | 5.5 |
| `max_commit_distance_m` | 5.5 | 5.5 |
| `heading_deviation_deg` | 6.0 | 5.6 |
| `stall_ratio`, `stall_s` | 0.30, 0.5 | 5.6 |
| `commit_speed_mps` (for the time cap) | 0.39 | 5.6 |
| `commit_timeout_max_s` | 16 | 5.6 |
| `corridor_abort_m` | 1.0 | 5.7 |
| `odometry_max_age_s` | 0.2 | 5.7 |
| `moved_distance_m`, `moved_heading_deg` | 0.05, 2.0 | 5.2 |

`GatePassConfig.__post_init__` rejects: cell <= 0; min height >= max height; `min_clear_width_m` < robot width + 0.2; `handoff_z_m` <= `handoff_min_z_m`; `creep_v_cmd` outside (0, 0.4]; `max_commit_distance_m` > 6.0; any negative time.

## 9. Phase 1 contract (implementation target)

Three new files. Nothing else changes. stdlib + NumPy only; no import from `pi_app.hardware`, `config`, `depthai`, threading or time. Time is an input.

### 9.1 `pi_app/control/gate_pass.py`

```python
from __future__ import annotations
import enum, math
from dataclasses import dataclass, field
from typing import Optional, Sequence
import numpy as np

class GapStatus(str, enum.Enum):
    UNKNOWN = "UNKNOWN"; CLOSED = "CLOSED"; PARTIAL = "PARTIAL"; OPEN = "OPEN"

class GatePassState(str, enum.Enum):
    IDLE = "IDLE"; WATCHING_CLOSED = "WATCHING_CLOSED"; WATCHING_OPEN = "WATCHING_OPEN"
    CONFIRM_OPEN = "CONFIRM_OPEN"; ALIGNING = "ALIGNING"; COMMITTING = "COMMITTING"
    COMPLETE = "COMPLETE"; ABORTED = "ABORTED"

@dataclass(frozen=True)
class GatePassConfig: ...            # every row of section 8, same names and defaults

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
    occupied: np.ndarray       # bool (nz, nx), row 0 = z_min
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
class GapAnalysis:
    status: GapStatus
    reason: str                       # "ok" | "low_valid" | "tilt" | "ground_mismatch" | "no_gate_plane" | "too_far" | "too_narrow" | "bearing" | "closed"
    z_gate_m: Optional[float]
    barrier_score: int
    barrier_x_min_m: Optional[float]
    barrier_x_max_m: Optional[float]
    clear_width_m: float              # chosen lane, else widest run, else 0.0
    x_left_m: Optional[float]
    x_right_m: Optional[float]
    x_center_m: Optional[float]
    bearing_deg: Optional[float]
    free_runs: tuple[tuple[float, float], ...]
    look_ahead_z_m: Optional[float]

def analyze_gate_bev(bev: BevGrid, cfg: GatePassConfig,
                     extra_blockers: Optional[np.ndarray] = None) -> GapAnalysis: ...

class GapDebouncer:
    def __init__(self, cfg: GatePassConfig) -> None: ...
    def reset(self) -> None: ...
    def update(self, analysis: GapAnalysis, frame_ts: float, now: float) -> None: ...
    seen_closed: bool                 # latched until reset
    closed_ref: Optional[GapAnalysis] # the analysis that completed SEEN_CLOSED
    open_and_clear: bool              # true only on the current streak
    open_streak: int; non_open_streak: int

@dataclass(frozen=True)
class StopTierDet:
    label: str
    range_m: Optional[float]          # None = unknown

@dataclass(frozen=True)
class GatePassInputs:
    now: float
    request: Optional[str]            # "watch" | "already_open" | "go" | "cancel" | None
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
    analysis: Optional[GapAnalysis]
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
    commanded_mps: float              # last emitted forward speed, for the stall check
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

class GatePassStateMachine:
    def __init__(self, cfg: GatePassConfig) -> None: ...
    def update(self, inp: GatePassInputs) -> GatePassOutput: ...
    def snapshot(self) -> dict: ...
    @property
    def state(self) -> GatePassState: ...
```

Invariants (each has a test):
- I1 `0 <= v_cmd <= cfg.creep_v_cmd`; `|yaw_cmd| <= cfg.pivot_yaw_max`; all finite.
- I2 `drive` False implies `v_cmd == 0` and `yaw_cmd == 0`.
- I3 `drive` True only in ALIGNING or COMMITTING.
- I4 An abort condition true on a tick gives that tick `drive` False, state ABORTED, `exit_to_manual` True when it was driving. No one-tick lag.
- I5 ALIGNING is entered only from WATCHING_OPEN (debouncer `seen_closed` true in the same session, same-gate rule met) or from CONFIRM_OPEN on a "go" request. Never from IDLE, COMPLETE or ABORTED.
- I6 COMPLETE and ABORTED go to IDLE on the next tick; leaving IDLE needs a new request, and every request is checked against the start gates.
- I7 Distance in COMMITTING never exceeds `min(D, max_commit_distance_m)` by more than one tick of travel at the measured speed; D > cap aborts at the handoff.
- I8 Deterministic: the same input sequence gives the same outputs. No wall clock, no randomness, no globals.
- I9 `build_bev` and `analyze_gate_bev` do not modify their inputs; an all-zero, all-65535 or empty frame gives UNKNOWN, never an exception and never OPEN.
- I10 A depth frame with a different shape than the cached intrinsics is accepted (the column/row vectors are rebuilt).
- I11 Non-finite or missing inputs (None heading, NaN speed) are treated as stale, which aborts in a driving state and refuses a start.

### 9.2 `tools/replay_gate_snapshots.py`

```
python3 tools/replay_gate_snapshots.py FILE.npz [FILE.npz ...]
    [--expect closed|partial|open ...]   # one per file, in order; exit 1 on a mismatch
    [--ascii]                            # BEV map at 0.1 m (# occupied, . free, ' ' not visible)
    [--bench N]                          # median and p95 of N runs of build_bev + analyze (default 50)
    [--dropout P --seeds K]              # P of the valid pixels set to 0, K seeded runs; reports min/max width and any verdict change
    [--set name=value ...]               # override GatePassConfig fields (sweeps)
    [--json]                             # one JSON object per file
```

- Loads with `np.load(path, allow_pickle=False)`. Keys: `depth` (uint16 2D), `meta` (JSON string with `intrinsics` [fx, fy, cx, cy]); optional `accel_mss` [ax, ay, az] in `meta` gives the gravity pose, otherwise the fallback.
- Prints per file: valid_frac, ground_fit_frac, pose source and tilt, occupied cells, z_gate, barrier score, barrier x-extent, every free run, the chosen lane, status and reason, and timing.
- Read-only. No hardware import. Runs on the Mac and on the Pi.

### 9.3 `pi_app/tests/test_gate_pass.py` (pytest)

Synthetic scenes come from a small ray-caster in the test file: given intrinsics (this unit's), a `CameraPose` and a list of boxes (x0, x1, z0, z1, h0, h1), it renders the ground plane and the boxes into a uint16 depth frame (nearest hit per pixel; sky = 0). Gate parts: two posts 0.1 m wide, 1.5 m tall; a leaf of 6 rails 0.04 m high from 0.2 to 1.27 m; a closed leaf spans the posts; an open leaf is a set of short boxes along a line from the hinge.

Tests:
1. Projection: a single wall at z = 3.0 m across the frame lands in grid rows 3.0 +/- 0.05 m; a post at x = +1.0 m lands in column x 1.0 +/- 0.05 m; cx is not assumed to be W/2.
2. Height slice: a box 0-0.12 m tall is not occupied; 0.15-0.4 m is; a box entirely above `obstacle_max_height_m` is not.
3. Area rule: 18 px at 0.4 m (sky speckle) is not occupied; 6 px at 3.0 m is; 4 px at 3.0 m is not.
4. Edge mask: a column of pixels at u < 8 is ignored.
5. Pose: `camera_pose_from_gravity((0, -9.81, 0))` is level; a 3 degree pitch rotates a rendered scene back to the same grid (+/- 1 cell); |a| = 8.0 gives the fallback; 7 degrees tilt gives UNKNOWN "tilt".
6. Ground check: a frame rendered 0.15 m too high (wrong camera height) gives UNKNOWN "ground_mismatch".
7. Classification on synthetic gates: closed -> CLOSED; a 0.6 m gap -> PARTIAL "too_narrow"; a 1.5 m gap -> OPEN with the width within 0.10 m below the truth and never above; an open leaf that swings into the lane 1.5 m behind the gate plane -> PARTIAL; a post 1.9 m behind the gate plane in the lane -> PARTIAL; the same post 2.3 m behind -> OPEN (outside the look-ahead).
8. Visibility: a 1.5 m gap at x = 2.0 m (partly outside the FOV at the gate depth) is not OPEN; a lane with bearing 25 degrees is PARTIAL "bearing".
9. Quantisation: reported `clear_width_m` <= true width for 50 random gap positions and widths.
10. `extra_blockers` turns an OPEN lane into PARTIAL.
11. Robustness: all-zero, all-65535, 1x1 and NaN-free random frames give UNKNOWN or a valid analysis, never an exception, never OPEN on all-zero.
12. Debouncer: 7 CLOSED + 1 PARTIAL + 7 CLOSED does not latch SEEN_CLOSED; 8 in a row does; a repeated frame_ts does not count; 14 OPEN then 1 UNKNOWN resets the open streak; a 0.3 m x_center wobble blocks OPEN_AND_CLEAR.
13. State machine, happy path watch: IDLE -watch-> WATCHING_CLOSED -> (8 CLOSED) WATCHING_OPEN -> (15 OPEN, clear 2 s) ALIGNING -> (z_gate falling with odometry) COMMITTING -> (distance D) COMPLETE -> IDLE; `enter_gate_pass_mode` and `exit_to_manual` each true on exactly one tick.
14. Already-open: "go" before OPEN_AND_CLEAR is refused; "go" after 15 s is refused (ABORTED "confirm_timeout"); "go" in IDLE is refused; a valid "go" enters ALIGNING.
15. Never auto-start without seen-closed: a watch that sees only OPEN never enters ALIGNING.
16. Same gate: OPEN with z_gate 1.0 m nearer than the closed reference, or a lane outside the closed barrier extent, does not start.
17. Person: a stop-tier detection at 7.9 m or with range None blocks the start and resets the 2 s clear timer; at 8.1 m it does not; a detection in ALIGNING or COMMITTING aborts "person"; `person_hold_active` aborts.
18. One test per abort reason in section 5.7 table, in ALIGNING and in COMMITTING: the tick it appears gives ABORTED, `drive` False, `exit_to_manual` True, and the reason string.
19. Start gates: each start gate failing alone refuses "watch" and "already_open" with its reason.
20. Handoff: not centred at z_gate 0.99 m aborts "not_aligned"; D > 5.5 m aborts "commit_too_long" with no COMMITTING tick.
21. COMMITTING: distance from wheel speeds stops at D; reverse wheel speed does not add distance; stalled wheels for 0.5 s abort "stall"; heading 6.1 degrees off aborts; the time cap aborts.
22. Invariants I1-I3 and I8 checked on every output of a 2,000-tick randomised input sequence (seeded).
23. Snapshot regression: if `docs/data/gate_snapshots/*.npz` exist, the three files give CLOSED, PARTIAL and OPEN at the defaults (skipped when absent, with the reason printed).
24. Import hygiene: importing `pi_app.control.gate_pass` does not import `depthai`, `pi_app.hardware` or `config` (check `sys.modules`).

Pass criteria for Phase 1: all tests pass with `python3 -m pytest pi_app/tests -q` (whole suite, nothing else changed), the replay tool reports the numbers listed as NOT measured in section 3.3, and Grok's adversarial review of the code finds no open safety defect.

## 10. Phase 2 checklist (NOT to be built until Phase 1 and its review pass; Kevin's go)

1. Config: add `GatePassConfig` to `config.py` with `enabled = False`; map it to the module's dataclass. Measure and set `obstacle_max_height_m` (robot height with the GPS plate and any mast) and `camera_to_rear_m`.
2. Vision thread: `OakDepthReader.set_gate_pass_wanted()`; when wanted, `build_bev` + `analyze_gate_bev` after each depth poll; publish `(analysis, frame_ts)` under the lock; latch the gravity pose from the stationary accelerometer mean. Log the latency each minute.
3. Controller:
   - new mode string `GATE_PASS`; a helper `_is_autonomous_mode()` used everywhere the code now lists FOLLOW_ME and WAYPOINT_NAV: the phone E-STOP exit, the pack-guard exit, the vision-stale exit, `_slew_rates_for_mode`, the hold's `autonomous` flag, `_detections_floor_reason`. A test lists every `"WAYPOINT_NAV"` literal in `pi_app/` and fails when a new one has no GATE_PASS decision.
   - feed `GatePassInputs` each tick before the command is computed; on `enter_gate_pass_mode` set the mode; on `exit_to_manual` set MANUAL with the exit reason in telemetry, like `waypoint_nav_exit_reason`;
   - command: `mix_to_bytes(v_cmd, yaw_cmd)` as WAYPOINT_NAV; in COMMITTING `set_target_heading(target_heading_deg)` once at the handoff; then the IMU correction, the obstacle scaling, charger, disarm, pack limit and the slew limiter, unchanged and in the same order.
   - the person stop, the corridor and the 0.8 m stop are not touched (diff review checks this).
4. Web: `POST /api/gate_pass` (`watch`, `already_open`, `go`, `cancel`) under the existing control-route peer rule (local and tailnet only); `gate_pass` in SSE telemetry; the MORE panel buttons and status line.
5. Logging: one JSON event per state change with the analysis; the depth frame at SEEN_CLOSED, at the start and at the handoff saved as `.npz` in the same format as the snapshots (for replay).
6. Stand test (wheels off the ground; ask Kevin whether the wheels are blocked before any test that can spin them): gravity tilt vs ground fit within 1.5 degrees; Pi latency within 5 ms; each abort reason forced once (stick, disarm, phone E-STOP, ch4, unplug the OAK, charger, cancel) and the wheels go to neutral through the slew ramp; no motion in the watch states.
7. Log-only field run: the pass logic runs with motion disabled (`drive` forced False in the controller) at three gates, morning, midday and dusk, 20 closed/open cycles each. Pass: no OPEN while closed or partial; OPEN within 2 s of the gate fully open and Kevin behind the robot; record every UNKNOWN reason.
8. First powered pass: the 12 ft gate of the snapshots, a spotter at the hinge post outside the swing, Kevin with the RC behind the robot, `max_commit_distance_m` 3.5. Then the full value.
9. Grok safety review of the Phase 2 diff before each push that can move the robot. Tell Kevin before the push: it restarts `wall-e`.

## 11. Open items for Kevin

1. Robot height with the GPS plate (and the planned handlebar mount): sets `obstacle_max_height_m`. It decides whether the 1.2 m line in the open snapshot blocks (OPEN 1.35 m at a max height of 1.5; OPEN 2.20 m at 1.0).
2. Is there a wire across that gateway at about 1.2 m (post to post, above the top rail)? If it is an electric wire, it must be down before a pass.
3. Camera to the rear of the body, along the robot (for the commit distance), and any lateral offset of the camera from the centre line.
4. Accept the "stand behind the robot" rule and the 8 m person/animal clear range (a goat in the near field blocks the start)?
5. Accept the automatic start after seen-closed (watch mode) without a deadman, as chosen? Alternative: the phone shows GO when the gate is open, and the pass runs only while GO is held.

## Appendix: probe method (2026-12-12)

All numbers in section 3 come from NumPy probes run on Kevin's Mac against the three `.npz` files, read-only. Back-projection as in 2.2 with the fallback pose; the grid, the area rule and the gap finder as in 2.3 and 4, with the z_gate search to 4.5 m (4.0 in the spec; all three snapshots found z_gate between 3.08 and 3.18 m, so the result is the same). Ground plane: RANSAC (200 iterations on 4,000 sampled points, 3 cm threshold) over pixels below row cy + 40 at 0.5-3.0 m, then a least-squares refit on all inliers. The replay tool replaces these probes and must reproduce the section 3.3 baseline table within one cell (0.05 m).
