"""Gate-pass v1: bird's-eye gap finder and tick-driven state machine.

Pure Python + NumPy. No hardware I/O, no depthai, no config, no time.
Callers pass a monotonic clock on each tick. Phase 2 wires this into the
controller; this module cannot move the robot.
"""

from __future__ import annotations

import enum
import math
from collections import OrderedDict
from dataclasses import dataclass, replace
from typing import Any, Callable, Optional, Sequence

import numpy as np

G = 9.81
# Small LRU caches keyed by frame shape, intrinsics and pose. Bounded: the
# pose changes on every watch (gravity latch), so an unbounded dict would grow.
_CACHE_MAX = 4
_XN_YN_CACHE: "OrderedDict[tuple, tuple[np.ndarray, np.ndarray]]" = OrderedDict()
_PIXEL_COEFF_CACHE: "OrderedDict[tuple, tuple[np.ndarray, np.ndarray, np.ndarray]]" = OrderedDict()
_CELL_BIN_CACHE: "OrderedDict[tuple, tuple[np.ndarray, np.ndarray, np.ndarray]]" = OrderedDict()


def _cache_get(cache: OrderedDict, key: tuple, build: Callable[[], Any]) -> Any:
    hit = cache.get(key)
    if hit is not None:
        cache.move_to_end(key)
        return hit
    value = build()
    cache[key] = value
    while len(cache) > _CACHE_MAX:
        cache.popitem(last=False)
    return value


class BevCell(enum.IntEnum):
    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2


class GateVerdict(str, enum.Enum):
    UNKNOWN = "UNKNOWN"
    CLOSED = "CLOSED"
    PARTIAL = "PARTIAL"
    OPEN = "OPEN"


class GatePassState(str, enum.Enum):
    IDLE = "IDLE"
    WATCHING_CLOSED = "WATCHING_CLOSED"
    WATCHING_OPEN = "WATCHING_OPEN"
    CONFIRM_OPEN = "CONFIRM_OPEN"
    # Parked survey (also the re-survey after a pivot), in-place pivot, then
    # the straight committed drive. The pass owns the motors in these three.
    SURVEY = "SURVEY"
    AIM = "AIM"
    COMMITTING = "COMMITTING"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


class GatePassRequest(str, enum.Enum):
    WATCH = "watch"
    ALREADY_OPEN = "already_open"
    GO = "go"
    CANCEL = "cancel"


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _heading_delta_deg(a: float, b: float) -> float:
    return ((float(a) - float(b) + 180.0) % 360.0) - 180.0


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


@dataclass(frozen=True)
class GatePassConfig:
    cell_m: float = 0.05
    x_min_m: float = -3.0
    x_max_m: float = 3.0
    z_min_m: float = 0.35
    z_max_m: float = 6.0
    depth_min_mm: int = 350
    depth_max_mm: int = 6500
    # Valid far stereo ceiling for valid_frac only (never projected into BEV).
    # On OAK-D Lite (f*B ~ 33.75 m*px), real 1-2 px disparity pasture/trees
    # beyond 6.5 m report 6501..65000 mm while 0 = invalid and 65535 = saturated.
    depth_far_valid_max_mm: int = 65000
    edge_mask_px: int = 8
    obstacle_min_height_m: float = 0.15
    # Measured by Kevin, 2026-12-12 (tape on the robot): total height with the
    # GPS plate 54.25 in = 1.378 m; 1.50 m leaves 12.2 cm above it.
    obstacle_max_height_m: float = 1.50
    cell_min_px: int = 3
    cell_min_area_m2: float = 2.0e-4
    # Measured 2026-12-12: 19.25 in = 0.489 m (the snapshot ground-plane fits
    # gave 0.488-0.494 m).
    camera_height_m: float = 0.489
    # Measured 2026-12-12: the camera is on the chassis centreline.
    camera_x_offset_m: float = 0.0
    # Measured 2026-12-12: 33.375 in = 0.848 m. Gate pass only; the corridor
    # keeps ObstacleAvoidanceConfig.robot_width_m (0.82).
    robot_width_m: float = 0.85
    max_tilt_deg: float = 5.0
    gravity_tolerance_mss: float = 0.5
    min_valid_frac: float = 0.40
    # Minimum near-range [depth_min_mm, depth_max_mm] valid fraction required
    # before far (>6.5 m) stereo returns can contribute to valid_frac. Prevents
    # a near-blind/fogged camera with distant clutter from bypassing low_valid.
    min_near_valid_frac: float = 0.20
    # RGB textureless-sky filter for DepthAI PresetMode.DENSITY (2026-12-13):
    # masks ONLY upper-half bright, low-saturation, zero-gradient sky pixels
    # (luma >= sky_min_luma, sat <= sky_max_sat, 3x3 max grad <= sky_max_grad)
    # when open sky is present at the top border, keeping full 1.50 m mast
    # height protection intact while eliminating overcast-sky stereo noise.
    sky_filter_enabled: bool = True
    sky_min_luma: float = 200.0
    sky_max_sat: float = 60.0
    sky_max_grad: float = 4.0
    sky_top_border_min_frac: float = 0.05
    # Operator statement "no wire, rope or branch above" (build_bev
    # overhead_clear, 2026-12-15): stereo smears the depth of the gate posts
    # over blank sky and between treetop twigs, at the height of the mast.
    # Only with that statement, a return at or above this height and within
    # this window of masked sky is not an obstacle. Below it nothing changes.
    # Never automatic: some of Kevin's gates have a wire there, and a thin
    # wire is invisible in an overexposed sky.
    overhead_clear_min_height_m: float = 1.20
    overhead_clear_window_px: int = 15
    # BEV 3x3 isolated-speckle filter (2026-12-13): drops single isolated 5 cm
    # OCCUPIED cells with 0 occupied 8-neighbors AND fewer than keep_px depth
    # pixels, preserving all real posts, bars, wires, and standalone thin poles.
    bev_despeckle_enabled: bool = True
    bev_despeckle_keep_px: int = 5
    # Optional per-pixel DepthAI stereo confidenceMap ceiling (0=best, 255=worst).
    # 255 disables host confidence masking (hardware VPU confidenceThreshold still active).
    confidence_max: int = 255
    # Allow at most this many isolated PARTIAL speckle frames inside an OPEN
    # streak without resetting open_streak (CLOSED / UNKNOWN always reset).
    open_max_glitch_polls: int = 1
    # RGB cross-gap rail check (2026-12-13, closed red gate read OPEN 2.55 m).
    # Stereo returns no depth on horizontal tubes, so a closed bar gate shows
    # only its 4 cm stiles, ~1.1 m apart; one stile lost in a frame merges two
    # gaps into an "opening". An OPEN lane is turned CLOSED ("rails_across_gap")
    # when at least rail_min_count thin bars, each darker (or brighter) than
    # BOTH the rows above and below it by rail_contrast, cross rail_min_cover of
    # the lane width between obstacle_min_height_m and obstacle_max_height_m.
    # No RGB: depth-only, unchanged. It can only remove an OPEN, never add one.
    # Thin welded wire (sheep/goat panels) is a separate check,
    # detect_cross_gap_mesh: the same one-way OPEN -> CLOSED veto when a
    # periodic 1 px grid spans the lane. Wires under ~2 cm never become bars.
    rail_check_enabled: bool = True
    rail_min_count: int = 2
    # 0.60 / 0.60: on the 2026-12-12/13 frames every closed gate read OPEN by
    # depth showed >= 3 bars and every open gate <= 1 (docs/gate_pass_design.md 4.9).
    rail_min_cover: float = 0.60
    rail_contrast: float = 12.0
    rail_max_slope: float = 0.12
    rail_block_cover: float = 0.60
    rail_lane_inset_frac: float = 0.10
    rail_near_m: float = 0.5
    min_ground_fit_frac: float = 0.70
    ground_band_m: float = 0.06
    # Bounded per-frame local near-ground plane fit (2026-12-13): tracks
    # uneven farm dirt ruts/crowns up to max_tilt_deg (5.0 deg total from
    # vertical) while excluding obstacle-height pixels (h_nom > 0.12 m),
    # rejecting height slips (> local_ground_max_dh_m), and preserving chassis-
    # frame obstacle_max_height_m (1.50 m) mast clearance on every pixel.
    local_ground_fit_enabled: bool = True
    local_ground_max_dh_m: float = 0.05
    local_ground_max_tilt_deg: float = 5.0
    column_min_free_frac: float = 1.0
    lane_min_valid_frac: float = 1.0
    gate_search_half_width_m: float = 2.0
    gate_z_min_m: float = 1.5
    gate_z_max_m: float = 4.0
    gate_smooth_rows: int = 7
    min_gate_score: int = 20
    # analyze_gate_bev(track_gate_z_m=...) tracks a gate plane in
    # [last - below, last + above] (floored at z_min_m; analysis and replay
    # tools only, the parked survey does not track). Near the gate only the
    # posts are in view, so the tracked window has its own, lower, score floor.
    gate_track_below_m: float = 0.5
    gate_track_above_m: float = 0.3
    track_min_gate_score: int = 10
    min_closed_score: int = 60
    look_ahead_past_gate_m: float = 2.0
    fov_margin_deg: float = 2.0
    min_clear_width_m: float = 1.25
    closed_max_gap_m: float = 0.40
    max_lane_bearing_deg: float = 20.0
    closed_polls: int = 8
    open_polls: int = 15
    fresh_frame_max_age_s: float = 0.2
    open_center_tolerance_m: float = 0.15
    same_gate_z_tolerance_m: float = 0.5
    watch_timeout_s: float = 120.0
    confirm_window_s: float = 15.0
    # Gate-pass person/animal clear cone only (Kevin, 2026-12-13): 8.0 m
    # refused GO and aborted the pass on a dog lying ~6 m away in the pasture.
    # The creep is 0.39 m/s and stops in ~0.15 m. The 0.8 m hard stop,
    # PersonStopHold and the obstacle corridor are separate and unchanged.
    person_clear_s: float = 1.0
    person_clear_range_m: float = 2.5
    creep_v_cmd: float = 0.30
    # AIM pivot yaw (in place, v=0): pivot_yaw_min at a small error up to
    # pivot_yaw_max at pivot_full_error_deg.
    pivot_yaw_max: float = 0.35
    pivot_yaw_min: float = 0.18
    pivot_full_error_deg: float = 90.0
    # --- SURVEY -> AIM -> COMMIT (2026-12-13, replaces ALIGNING) -------------
    # ALIGNING judged the gate from single frames while moving; on 2026-12-13
    # 15:57 a dual opening jittered between frames and the pass launched and
    # then aborted mid-drive. Now the robot judges the opening parked, turns
    # in place, and drives one straight committed line. Grok Build safety
    # review: six conditions, each named below.
    #
    # SURVEY: parked (v=0, yaw=0) for survey_duration_s, at most survey_max_s.
    survey_duration_s: float = 1.5
    survey_max_s: float = 2.0
    survey_min_frames: int = 12
    # First to last survey frame: the frames must span the window.
    survey_min_span_s: float = 1.0
    # Fraction of ALL frames in the window (never an OPEN subset) that must be
    # OPEN with both edges within survey_edge_tol_m and gate_z within
    # survey_z_tol_m of the OPEN frames' medians.
    survey_consistent_frac: float = 0.80
    survey_edge_tol_m: float = 0.15
    survey_z_tol_m: float = 0.30
    # Parked: wheel mean speed above this, or a heading change above
    # moved_heading_deg, refuses "robot_moved".
    survey_max_wheel_mps: float = 0.05
    # This many rail-vetoed frames (RGB bars across the lane) refuse.
    survey_rail_veto_frames: int = 2
    # No RGB on an OPEN survey frame refuses ("survey_no_rgb"). False in the
    # module default so depth-only unit tests run; the live controller sets
    # it True (config.gate_pass.require_rgb_in_survey).
    require_rgb_in_survey: bool = False
    # Grok condition 1: each side must keep this much after the robot half
    # width, the aim + heading-abort drift and the edge tolerance.
    survey_side_margin_m: float = 0.20
    # AIM: pivot to the surveyed bearing when it is above aim_deadband_deg.
    aim_deadband_deg: float = 3.0
    # The pivot stops when the error is inside this (or crosses zero).
    aim_stop_deg: float = 1.0
    # Total yaw above |bearing| + this: runaway. Yaw the wrong way above
    # aim_wrong_way_deg: wrong sign.
    aim_overshoot_margin_deg: float = 5.0
    aim_wrong_way_deg: float = 3.0
    # A pivot must not become a drive.
    aim_max_wheel_mps: float = 0.05
    aim_timeout_s: float = 8.0
    # The error must shrink by 1 deg within this, or "aim_no_progress".
    aim_progress_s: float = 2.0
    # After the pivot, wait at most this for |yaw rate| <= aim_settle_dps.
    aim_settle_s: float = 1.5
    aim_settle_dps: float = 3.0
    # Re-surveys after a pivot (every pivot is re-surveyed); the re-survey
    # must find the first opening rotated by the measured yaw (one lane
    # inside the other within resurvey_edge_tol_m, gate within
    # same_gate_z_tolerance_m).
    max_resurveys: int = 1
    resurvey_edge_tol_m: float = 0.30
    # COMMIT: the heading is captured once, when |yaw rate| <= this.
    commit_capture_max_yaw_rate_dps: float = 3.0
    commit_settle_timeout_s: float = 1.5
    # Grok condition 5: no fresh BEV frame for this long in AIM or COMMIT.
    fresh_bev_abort_s: float = 0.3
    # Grok condition 3: low_valid / tilt / ground_mismatch hold neutral and
    # abort after this long (not on one frame, never "never").
    quality_hold_abort_s: float = 0.5
    # Grok condition 3: N of the last M fresh frames blocked (lane OCCUPIED /
    # in-lane UNKNOWN, or RGB rails across the gap) aborts.
    commit_block_n: int = 2
    commit_block_m: int = 3
    # Grok condition 6: the stall timer starts when the commanded speed
    # crosses stall_speed_mps (0.30 x 0.39); the wheels must cross it within
    # stall_window_s. Backstop without a commanded speed: below it for
    # commit_slow_max_s while not holding.
    stall_speed_mps: float = 0.117
    stall_window_s: float = 0.8
    commit_slow_max_s: float = 2.0
    # Measured 2026-12-12: camera to the rear of the chassis / mast, 44.5 in
    # = 1.130 m.
    camera_to_rear_m: float = 1.13
    # Rear bumper this far past the gate plane (~16 ft) so an outward-opening
    # farm gate swings clear. Red-gate field test 2026-12-13. The live BEV
    # commit corridor, the 0.8 m person/animal stop and obstacle_max_height_m
    # stay in force for the whole rollout.
    clear_past_m: float = 4.9
    # Grok condition 6: never truncated. 4.0 + 1.13 + 4.9 = 10.03 m fits;
    # a longer commit is refused parked.
    max_commit_distance_m: float = 11.0
    # Heading abort in COMMIT; with aim_deadband_deg it sets the drift budget
    # of the survey margin (condition 1).
    heading_abort_deg: float = 2.5
    commit_speed_mps: float = 0.39
    collision_moving_ratio: float = 0.50
    collision_drop_ratio: float = 0.20
    # Reverse wheel speed beyond this in COMMITTING is a collision. COMMIT
    # starts parked, where eRPM noise reads a few mm/s either way.
    collision_reverse_mps: float = 0.03
    # Caps the (distance / speed) * 1.5 + 2 s formula. 11 m at 0.39 m/s is
    # 44.3 s, so the cap stays above every legal commit, including the 16 ft
    # rollout.
    commit_timeout_max_s: float = 45.0
    corridor_abort_m: float = 1.0
    odometry_max_age_s: float = 0.2
    depth_stale_s: float = 0.5
    heading_stale_s: float = 0.5
    moved_distance_m: float = 0.05
    moved_heading_deg: float = 2.0
    sticks_neutral_required_s: float = 0.5
    # Phase 3 S-curve alignment planner (pi_app/control/gate_reposition.py).
    # Off: GatePassController behaves exactly as v1 and reports None for the
    # reposition_* status fields. On: the planner verdict is reported only;
    # no state drives the planned path.
    reposition_enabled: bool = False
    # Footprint: robot_width_m + 2 * side_margin_m wide (0.20 = the v1
    # per-side clearance of a 1.25 m lane), camera_to_rear_m behind the
    # camera, plus reposition_end_margin_m at both ends.
    side_margin_m: float = 0.20
    reposition_end_margin_m: float = 0.10
    # The staging point: on the gate centreline within align_x_tol_m and
    # align_heading_tol_deg (the v1 handoff gate), at least stage_standoff_m
    # (the v1 handoff_z_m) before the gate plane and min_stage_z_m ahead.
    align_x_tol_m: float = 0.08
    align_heading_tol_deg: float = 3.0
    stage_standoff_m: float = 1.30
    min_stage_z_m: float = 0.50
    # Straight shot when the gap centre is within this of the centreline.
    straight_x_tol_m: float = 0.08
    max_curvature_inv_m: float = 1.25
    max_path_heading_deg: float = 35.0
    # UNKNOWN cells in view, swept up to the gate plane / in-view swept cells.
    max_unknown_frac: float = 0.02
    # Swept area beyond the straight start envelope in cells no camera saw
    # (rear corner swing). The v1 pivot at a 20 deg bearing swings ~0.45 m.
    max_unobserved_swing_m: float = 0.30
    # A swept cell out of view now counts as seen when the camera has it in
    # view at least this much path travel before the footprint reaches it
    # (the per-frame re-check then sees it in time).
    reposition_see_ahead_m: float = 0.30
    reposition_gate_band_m: float = 0.20
    reposition_sample_m: float = 0.025
    reposition_max_lead_m: float = 1.0
    reposition_lead_step_m: float = 0.25
    reposition_min_shift_m: float = 0.8
    reposition_shift_step_m: float = 0.2
    reposition_bend_weight: float = 0.5
    reposition_clearance_weight: float = 2.0
    reposition_clearance_cap_m: float = 0.5
    reposition_swing_weight: float = 2.0
    # Dual-arc family: radii as multiples of 1 / max_curvature_inv_m, and
    # the diagonal heading in steps up to max_path_heading_deg.
    reposition_arc_radius_mults: tuple = (1.0, 1.5, 2.5)
    reposition_arc_phi_step_deg: float = 5.0
    # Bounded search: sweep at most this many candidates (cheapest geometry
    # first) and stop after this many pass.
    reposition_max_evals: int = 16
    reposition_enough_passing: int = 4
    # Tracker (compute_reposition_command). Speed is capped at 0.25 m/s.
    reposition_speed_mps: float = 0.20
    reposition_max_yaw_rate_dps: float = 15.0
    reposition_lookahead_m: float = 0.5
    reposition_max_cross_track_m: float = 0.15
    reposition_max_heading_error_deg: float = 20.0
    # turn_norm 1.0 in deg/s: the 0.70 deg/s per byte plant (follow-me
    # round 3) times 127 bytes.
    reposition_yaw_dps_per_norm: float = 89.0
    reposition_stage_tol_m: float = 0.05
    reposition_stage_overrun_m: float = 0.30

    def __post_init__(self) -> None:
        if self.cell_m <= 0.0:
            raise ValueError("cell_m must be > 0")
        if self.x_max_m <= self.x_min_m or self.z_max_m <= self.z_min_m:
            raise ValueError("BEV bounds are empty")
        if self.obstacle_min_height_m >= self.obstacle_max_height_m:
            raise ValueError("obstacle_min_height_m must be < obstacle_max_height_m")
        if self.min_clear_width_m < self.robot_width_m + 0.2:
            raise ValueError("min_clear_width_m is tighter than robot_width_m + 0.2")
        if not (0.0 < self.creep_v_cmd <= 0.4):
            raise ValueError("creep_v_cmd must be in (0, 0.4]")
        if self.max_commit_distance_m > 12.0:
            raise ValueError("max_commit_distance_m must be <= 12.0")
        if self.heading_abort_deg <= 0.0:
            raise ValueError("heading_abort_deg must be > 0")
        if self.robot_width_m <= 0.0:
            raise ValueError("robot_width_m must be > 0")
        if not (0.0 < self.column_min_free_frac <= 1.0):
            raise ValueError("column_min_free_frac must be in (0, 1]")
        if not (1 <= self.track_min_gate_score <= self.min_gate_score):
            raise ValueError("track_min_gate_score must be in [1, min_gate_score]")
        if self.gate_track_below_m < 0.0 or self.gate_track_above_m < 0.0:
            raise ValueError("gate_track_below_m / gate_track_above_m must be >= 0")
        if self.depth_far_valid_max_mm < self.depth_max_mm or self.depth_far_valid_max_mm >= 65535:
            raise ValueError("depth_far_valid_max_mm must be in [depth_max_mm, 65534]")
        if not (0.0 <= self.min_near_valid_frac <= self.min_valid_frac):
            raise ValueError("min_near_valid_frac must be in [0, min_valid_frac]")
        if self.local_ground_max_dh_m < 0.0 or not (0.0 <= self.local_ground_max_tilt_deg <= self.max_tilt_deg):
            raise ValueError("local_ground_max_dh_m must be >= 0 and local_ground_max_tilt_deg in [0, max_tilt_deg]")
        for name in (
            "watch_timeout_s",
            "confirm_window_s",
            "person_clear_s",
            "commit_timeout_max_s",
            "odometry_max_age_s",
            "depth_stale_s",
            "heading_stale_s",
            "fresh_frame_max_age_s",
            "sticks_neutral_required_s",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be >= 0")
        if (
            self.rail_min_count < 1
            or not (0.0 < self.rail_min_cover <= 1.0)
            or self.rail_contrast <= 0.0
            or not (0.0 <= self.rail_max_slope <= 0.5)
            or not (0.0 < self.rail_block_cover <= 1.0)
            or not (0.0 <= self.rail_lane_inset_frac < 0.5)
            or self.rail_near_m < 0.0
        ):
            raise ValueError("rail check bounds invalid")
        if not (0.0 < self.reposition_speed_mps <= 0.25):
            raise ValueError("reposition_speed_mps must be in (0, 0.25]")
        if not (0.0 <= self.max_unknown_frac <= 1.0):
            raise ValueError("max_unknown_frac must be in [0, 1]")
        if not (0.0 < self.reposition_sample_m <= self.cell_m):
            raise ValueError("reposition_sample_m must be in (0, cell_m]")
        if not (0.0 < self.max_path_heading_deg < 80.0):
            raise ValueError("max_path_heading_deg must be in (0, 80)")
        for name in (
            "side_margin_m",
            "reposition_end_margin_m",
            "min_stage_z_m",
            "stage_standoff_m",
            "max_unobserved_swing_m",
            "reposition_see_ahead_m",
            "reposition_max_lead_m",
            "reposition_gate_band_m",
            "straight_x_tol_m",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be >= 0")
        for name in (
            "align_x_tol_m",
            "align_heading_tol_deg",
            "max_curvature_inv_m",
            "reposition_lead_step_m",
            "reposition_arc_phi_step_deg",
            "reposition_max_evals",
            "reposition_enough_passing",
            "reposition_min_shift_m",
            "reposition_shift_step_m",
            "reposition_max_yaw_rate_dps",
            "reposition_lookahead_m",
            "reposition_max_cross_track_m",
            "reposition_max_heading_error_deg",
            "reposition_yaw_dps_per_norm",
        ):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"{name} must be > 0")
        half_clear = (self.min_clear_width_m - self.robot_width_m) / 2.0
        if half_clear <= 0.0:
            raise ValueError("min_clear_width_m must exceed robot_width_m")
        for name in (
            "survey_duration_s",
            "survey_max_s",
            "survey_edge_tol_m",
            "survey_z_tol_m",
            "aim_deadband_deg",
            "aim_stop_deg",
            "aim_timeout_s",
            "aim_progress_s",
            "aim_settle_s",
            "fresh_bev_abort_s",
            "quality_hold_abort_s",
            "stall_speed_mps",
            "stall_window_s",
            "commit_slow_max_s",
            "commit_speed_mps",
            "commit_settle_timeout_s",
        ):
            if not getattr(self, name) > 0.0:
                raise ValueError(f"{name} must be > 0")
        for name in (
            "survey_max_wheel_mps",
            "survey_side_margin_m",
            "aim_overshoot_margin_deg",
            "aim_wrong_way_deg",
            "aim_max_wheel_mps",
            "resurvey_edge_tol_m",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be >= 0")
        if self.survey_max_s < self.survey_duration_s:
            raise ValueError("survey_max_s must be >= survey_duration_s")
        if self.survey_min_span_s > self.survey_duration_s:
            raise ValueError("survey_min_span_s must be <= survey_duration_s")
        if self.survey_min_frames < 3:
            raise ValueError("survey_min_frames must be >= 3")
        if not (0.5 <= self.survey_consistent_frac <= 1.0):
            raise ValueError("survey_consistent_frac must be in [0.5, 1]")
        if self.survey_rail_veto_frames < 1:
            raise ValueError("survey_rail_veto_frames must be >= 1")
        if self.aim_stop_deg > self.aim_deadband_deg:
            raise ValueError("aim_stop_deg must be <= aim_deadband_deg")
        if self.aim_deadband_deg >= self.max_lane_bearing_deg:
            raise ValueError("aim_deadband_deg must be < max_lane_bearing_deg")
        if self.max_resurveys < 0:
            raise ValueError("max_resurveys must be >= 0")
        if not (1 <= self.commit_block_n <= self.commit_block_m):
            raise ValueError("commit_block_n must be in [1, commit_block_m]")
        if self.stall_speed_mps >= self.commit_speed_mps:
            raise ValueError("stall_speed_mps must be < commit_speed_mps")
        # The shortest legal commit (gate at gate_z_min_m) must fit; a longer
        # one is refused parked, never truncated (Grok condition 6).
        if self.gate_z_min_m + self.camera_to_rear_m + self.clear_past_m > self.max_commit_distance_m:
            raise ValueError("max_commit_distance_m cannot fit a gate at gate_z_min_m")

    @property
    def nx(self) -> int:
        return int(round((self.x_max_m - self.x_min_m) / self.cell_m))

    @property
    def nz(self) -> int:
        return int(round((self.z_max_m - self.z_min_m) / self.cell_m))


# Fields that config.GatePassConfig (the app config) overrides. The module
# never imports config; the caller passes config.config.gate_pass.
MEASURED_FIELDS = (
    "obstacle_max_height_m",
    "camera_to_rear_m",
    "camera_x_offset_m",
    "camera_height_m",
    "robot_width_m",
    "heading_abort_deg",
)


# Survey settings config.GatePassConfig also carries. The module default of
# require_rgb_in_survey is False (depth-only tests); the app config is True.
SURVEY_FIELDS = (
    "require_rgb_in_survey",
)


# Phase 3 planner settings config.GatePassConfig also carries (same defaults).
REPOSITION_FIELDS = (
    "reposition_enabled",
    "side_margin_m",
    "align_x_tol_m",
    "align_heading_tol_deg",
    "stage_standoff_m",
    "min_stage_z_m",
    "straight_x_tol_m",
    "max_curvature_inv_m",
    "max_path_heading_deg",
    "max_unknown_frac",
    "max_unobserved_swing_m",
    "reposition_speed_mps",
    "reposition_max_yaw_rate_dps",
    "reposition_max_cross_track_m",
)


def gate_pass_config_from(app_cfg: Any) -> GatePassConfig:
    """Module config with the app config's measured geometry applied.

    A missing attribute keeps the module default. __post_init__ still checks
    the result (a bad override raises).
    """
    kw: dict[str, Any] = {}
    for name in MEASURED_FIELDS:
        value = getattr(app_cfg, name, None)
        if value is not None:
            kw[name] = float(value)
    for name in REPOSITION_FIELDS:
        value = getattr(app_cfg, name, None)
        if value is not None:
            kw[name] = bool(value) if name == "reposition_enabled" else float(value)
    for name in SURVEY_FIELDS:
        value = getattr(app_cfg, name, None)
        if value is not None:
            kw[name] = bool(value)
    return GatePassConfig(**kw)


@dataclass(frozen=True)
class CameraPose:
    height_m: float
    down_cam: tuple[float, float, float]
    source: str
    tilt_deg: float


def camera_pose_from_gravity(
    accel_mean_mss: Optional[Sequence[float]],
    cfg: GatePassConfig,
) -> CameraPose:
    """Build a CameraPose from a stationary accelerometer mean.

    None, non-finite or |a| out of tolerance -> fallback (0, 1, 0), tilt 0.
    Tilt above max_tilt_deg is returned as-is with source "gravity";
    analyze_gate_bev turns it into UNKNOWN "tilt".
    """
    fallback = CameraPose(
        height_m=float(cfg.camera_height_m),
        down_cam=(0.0, 1.0, 0.0),
        source="fallback",
        tilt_deg=0.0,
    )
    if accel_mean_mss is None:
        return fallback
    try:
        ax, ay, az = (float(accel_mean_mss[0]), float(accel_mean_mss[1]), float(accel_mean_mss[2]))
    except (TypeError, ValueError, IndexError):
        return fallback
    if not (_finite(ax) and _finite(ay) and _finite(az)):
        return fallback
    mag = math.sqrt(ax * ax + ay * ay + az * az)
    if mag < 1e-6 or abs(mag - G) > cfg.gravity_tolerance_mss:
        return fallback
    d = (-ax / mag, -ay / mag, -az / mag)
    # Angle between down and +y.
    tilt = math.degrees(math.acos(_clamp(d[1], -1.0, 1.0)))
    return CameraPose(
        height_m=float(cfg.camera_height_m),
        down_cam=d,
        source="gravity",
        tilt_deg=float(tilt),
    )


def camera_pose_with_pitch_deg(pitch_deg: float, cfg: GatePassConfig) -> CameraPose:
    """Fallback pose pitched about camera +x (positive = nose down)."""
    rad = math.radians(float(pitch_deg))
    # Level d = (0, 1, 0). Nose-down pitch rotates +z toward +y, so d
    # leans toward -z: d = (0, cos, -sin) for nose down.
    d = (0.0, math.cos(rad), -math.sin(rad))
    tilt = abs(float(pitch_deg))
    source = "fallback" if abs(pitch_deg) < 1e-9 else "gravity"
    return CameraPose(
        height_m=float(cfg.camera_height_m),
        down_cam=d,
        source=source,
        tilt_deg=tilt,
    )


def _level_axes(pose: CameraPose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    d = np.asarray(pose.down_cam, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(d))
    if n < 1e-9:
        d = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    else:
        d = d / n
    ez = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    f = ez - float(np.dot(ez, d)) * d
    fn = float(np.linalg.norm(f))
    if fn < 1e-9:
        f = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    else:
        f = f / fn
    r = np.cross(d, f)
    rn = float(np.linalg.norm(r))
    if rn > 1e-9:
        r = r / rn
    return d, f, r


def _xn_yn(
    height: int, width: int, fx: float, fy: float, cx: float, cy: float
) -> tuple[np.ndarray, np.ndarray]:
    key = (int(height), int(width), float(fx), float(fy), float(cx), float(cy))

    def build() -> tuple[np.ndarray, np.ndarray]:
        u = np.arange(width, dtype=np.float32)
        v = np.arange(height, dtype=np.float32)
        xn = (u - np.float32(cx)) / np.float32(fx)
        yn = (v - np.float32(cy)) / np.float32(fy)
        return xn, yn

    return _cache_get(_XN_YN_CACHE, key, build)


def _pixel_coeffs(
    height: int,
    width: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    d: np.ndarray,
    f: np.ndarray,
    r: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Flat float32 per-pixel (d . ray, r . ray, f . ray) with ray = (xn, yn, 1).

    Then for depth z: h = height - z*cd, x_cam = z*cr, zf = z*cf. Cached per
    shape, intrinsics and pose; the pose is latched for a whole pass.
    """
    key = (
        int(height), int(width), float(fx), float(fy), float(cx), float(cy),
        tuple(float(v) for v in d), tuple(float(v) for v in f), tuple(float(v) for v in r),
    )

    def build() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        xn, yn = _xn_yn(height, width, fx, fy, cx, cy)

        def plane(a: np.ndarray) -> np.ndarray:
            p = (
                np.float32(a[0]) * xn[np.newaxis, :]
                + np.float32(a[1]) * yn[:, np.newaxis]
                + np.float32(a[2])
            )
            return np.ascontiguousarray(p, dtype=np.float32).ravel()

        return plane(d), plane(r), plane(f)

    return _cache_get(_PIXEL_COEFF_CACHE, key, build)


def _cell_bins(
    cfg: GatePassConfig, fx: float, cx: float, e0: int, nb: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per cell: in-FOV mask and its bearing-bin span as sparse-table indices.

    Bearing bin b of a ray with tan(bearing) t = x_cam / zf is
    floor(t * fx + cx - e0 + 0.5): for a level camera that is the image
    column u - e0. A cell is in the FOV when its centre bearing falls in an
    unmasked image column. The max over bins [b_lo, b_hi] is
    max(table[j, b_lo], table[j, b_hi - 2**j + 1]) with j = floor(log2(span));
    returns (in_fov (nz, nx), idx_a, idx_b) as flat indices into the table.
    """
    key = (
        cfg.nz, cfg.nx, float(cfg.cell_m), float(cfg.x_min_m), float(cfg.z_min_m),
        float(cfg.camera_x_offset_m), float(fx), float(cx), int(e0), int(nb),
    )

    def build() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        nz, nx = cfg.nz, cfg.nx
        zc = cfg.z_min_m + (np.arange(nz, dtype=np.float64)[:, np.newaxis] + 0.5) * cfg.cell_m
        xl = cfg.x_min_m + np.arange(nx, dtype=np.float64)[np.newaxis, :] * cfg.cell_m
        xl = xl - cfg.camera_x_offset_m
        xr = xl + cfg.cell_m
        shift = cx - e0 + 0.5

        def bin_of(x: np.ndarray) -> np.ndarray:
            return np.floor((x / zc) * fx + shift).astype(np.int64)

        b_c = bin_of(0.5 * (xl + xr))
        in_fov = (b_c >= 0) & (b_c < nb)
        b_lo = np.clip(bin_of(xl), 0, nb - 1)
        b_hi = np.maximum(np.clip(bin_of(xr), 0, nb - 1), b_lo)
        span = b_hi - b_lo + 1
        j = np.floor(np.log2(span)).astype(np.int64)
        idx_a = (j * nb + b_lo).ravel()
        idx_b = (j * nb + b_hi - (1 << j) + 1).ravel()
        return in_fov, idx_a, idx_b

    return _cache_get(_CELL_BIN_CACHE, key, build)


def _sparse_max_table(values: np.ndarray) -> np.ndarray:
    """Rows j = 0..: table[j, i] = max(values[i : i + 2**j]) (0 past the end)."""
    n = int(values.size)
    levels = max(1, int(n).bit_length())
    table = np.zeros((levels, n), dtype=values.dtype)
    table[0] = values
    for j in range(1, levels):
        step = 1 << (j - 1)
        table[j, : n - step] = np.maximum(table[j - 1, : n - step], table[j - 1, step:])
        table[j, n - step :] = table[j - 1, n - step :]
    return table


def _empty_grid(cfg: GatePassConfig, pose: CameraPose, half_l: float, half_r: float) -> "BevGrid":
    nz, nx = cfg.nz, cfg.nx
    cells = np.zeros((nz, nx), dtype=np.uint8)
    occupied = np.zeros((nz, nx), dtype=bool)
    count = np.zeros((nz, nx), dtype=np.int32)
    area = np.zeros((nz, nx), dtype=np.float32)
    direct = np.zeros((nz, nx), dtype=bool)
    return BevGrid(
        cells=cells,
        occupied=occupied,
        count=count,
        area_m2=area,
        direct=direct,
        cell_m=cfg.cell_m,
        x_min_m=cfg.x_min_m,
        z_min_m=cfg.z_min_m,
        nx=nx,
        nz=nz,
        valid_frac=0.0,
        ground_fit_frac=0.0,
        pose=pose,
        half_fov_left_deg=half_l,
        half_fov_right_deg=half_r,
        in_fov=np.ones((nz, nx), dtype=bool),
    )


@dataclass(frozen=True)
class BevGrid:
    cells: np.ndarray
    occupied: np.ndarray
    count: np.ndarray
    area_m2: np.ndarray
    direct: np.ndarray
    cell_m: float
    x_min_m: float
    z_min_m: float
    nx: int
    nz: int
    valid_frac: float
    ground_fit_frac: float
    pose: CameraPose
    half_fov_left_deg: float
    half_fov_right_deg: float
    # Cells whose centre bearing is inside the unmasked image. None = treat
    # every cell as in view (strictest).
    in_fov: Optional[np.ndarray] = None
    # For the cross-gap rail check: the RGB frame centre-cropped to the depth
    # aspect (a view, any resolution), the depth intrinsics (fx, fy, cx, cy)
    # and the depth (height, width). None = depth-only.
    rgb_aligned: Optional[np.ndarray] = None
    intrinsics: Optional[tuple] = None
    image_shape: Optional[tuple] = None

    def x_center_m(self, ix: int) -> float:
        return self.x_min_m + (int(ix) + 0.5) * self.cell_m

    def z_center_m(self, iz: int) -> float:
        return self.z_min_m + (int(iz) + 0.5) * self.cell_m


def _box_any(mask: np.ndarray, size: int) -> np.ndarray:
    """True where a size x size window (size odd) around a pixel has a True."""
    half = max(0, int(size) // 2)
    out = mask.astype(np.int32)
    for axis in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[axis] = (half + 1, half)
        c = np.cumsum(np.pad(out, pad, mode="constant"), axis=axis)
        n = mask.shape[axis]
        out = (np.take(c, np.arange(2 * half + 1, 2 * half + 1 + n), axis=axis)
               - np.take(c, np.arange(n), axis=axis) > 0).astype(np.int32)
    return out.astype(bool)


def compute_textureless_sky_mask(
    depth_shape: tuple[int, int],
    rgb_frame: Any,
    cfg: GatePassConfig,
) -> Optional[np.ndarray]:
    """Identify bright, low-saturation, textureless overcast sky in the upper half.

    Passive stereo in ``PresetMode.DENSITY`` hallucinates close depth (~2.5-3.5 m)
    on featureless white/overcast sky, which projects into the upper mast height
    band (1.2-1.5 m). Because passive stereo cannot match zero-gradient patches,
    filtering pixels where the 3x3 neighbourhood is bright, low-saturation, and
    textureless (and open sky appears along the top border) clears the phantom
    ceiling while preserving real overhead bars, branches, wires, and posts at
    the full ``obstacle_max_height_m`` (1.50 m) envelope.

    Works identically on BGR or RGB uint8 frames; returns a boolean mask of shape
    ``(dh // 2, dw)`` or ``None`` when no sky mask applies.
    """
    if not cfg.sky_filter_enabled or rgb_frame is None:
        return None
    arr = np.asarray(rgb_frame)
    if arr.ndim != 3 or arr.shape[2] < 3 or arr.size == 0:
        return None
    dh, dw = int(depth_shape[0]), int(depth_shape[1])
    rh, rw = int(arr.shape[0]), int(arr.shape[1])
    if dh < 8 or dw < 8 or rh < 8 or rw < 8:
        return None

    # Center-crop RGB to match depth aspect ratio (e.g. 640x480 -> 640x400).
    target_aspect = dw / float(dh)
    cur_aspect = rw / float(rh)
    if cur_aspect < target_aspect - 1e-3:
        crop_h = max(2, int(round(rw / target_aspect)))
        y0 = max(0, (rh - crop_h) // 2)
        cropped = arr[y0:y0 + crop_h, :, :3]
    elif cur_aspect > target_aspect + 1e-3:
        crop_w = max(2, int(round(rh * target_aspect)))
        x0 = max(0, (rw - crop_w) // 2)
        cropped = arr[:, x0:x0 + crop_w, :3]
    else:
        cropped = arr[:, :, :3]

    top_dh = dh // 2
    top_rh = cropped.shape[0] // 2
    if top_dh < 4 or top_rh < 4:
        return None
    top_rgb = cropped[:top_rh, :, :]
    if top_rgb.shape[0] != top_dh or top_rgb.shape[1] != dw:
        yi = np.linspace(0, top_rgb.shape[0] - 1, top_dh).astype(np.intp)
        xi = np.linspace(0, top_rgb.shape[1] - 1, dw).astype(np.intp)
        top_rgb = top_rgb[np.ix_(yi, xi)]

    f = top_rgb.astype(np.float32)
    luma = (f[:, :, 0] + f[:, :, 1] + f[:, :, 2]) * np.float32(1.0 / 3.0)
    sat = f.max(axis=2) - f.min(axis=2)
    gx = np.abs(np.diff(luma, axis=1, prepend=luma[:, :1]))
    gy = np.abs(np.diff(luma, axis=0, prepend=luma[:1, :]))
    grad = gx + gy

    # 3x3 max gradient + 5-point min luma: preserves a strict 1-2 px safety edge
    # around real overhead bars, branches, wires, and gate posts.
    pg = np.pad(grad, 1, mode="edge")
    g3 = np.maximum.reduce([
        pg[:-2, :-2], pg[:-2, 1:-1], pg[:-2, 2:],
        pg[1:-1, :-2], pg[1:-1, 1:-1], pg[1:-1, 2:],
        pg[2:, :-2], pg[2:, 1:-1], pg[2:, 2:],
    ])
    pl = np.pad(luma, 1, mode="edge")
    l5 = np.minimum.reduce([
        pl[:-2, 1:-1], pl[1:-1, :-2], pl[1:-1, 1:-1], pl[1:-1, 2:], pl[2:, 1:-1],
    ])
    sky = (
        (l5 >= np.float32(cfg.sky_min_luma))
        & (sat <= np.float32(cfg.sky_max_sat))
        & (g3 <= np.float32(cfg.sky_max_grad))
    )
    top_rows = min(4, top_dh)
    if float(np.count_nonzero(sky[:top_rows, :])) / float(top_rows * dw) < float(cfg.sky_top_border_min_frac):
        return None
    if not np.any(sky):
        return None
    return sky


def _rgb_crop_to_depth_aspect(depth_shape: tuple[int, int], rgb_frame: Any) -> Optional[np.ndarray]:
    """RGB centre-cropped to the depth aspect ratio (a view), or None.

    Same mapping as compute_textureless_sky_mask: the depth is aligned to the
    RGB camera, 640x480 RGB -> 640x400 depth drops 40 rows top and bottom.
    """
    if rgb_frame is None:
        return None
    arr = np.asarray(rgb_frame)
    if arr.ndim != 3 or arr.shape[2] < 3 or arr.size == 0:
        return None
    dh, dw = int(depth_shape[0]), int(depth_shape[1])
    rh, rw = int(arr.shape[0]), int(arr.shape[1])
    if dh < 8 or dw < 8 or rh < 8 or rw < 8:
        return None
    target_aspect = dw / float(dh)
    cur_aspect = rw / float(rh)
    if cur_aspect < target_aspect - 1e-3:
        crop_h = max(2, int(round(rw / target_aspect)))
        y0 = max(0, (rh - crop_h) // 2)
        return arr[y0:y0 + crop_h, :, :3]
    if cur_aspect > target_aspect + 1e-3:
        crop_w = max(2, int(round(rh * target_aspect)))
        x0 = max(0, (rw - crop_w) // 2)
        return arr[:, x0:x0 + crop_w, :3]
    return arr[:, :, :3]


def detect_cross_gap_rails(
    bev: "BevGrid",
    cfg: GatePassConfig,
    gate_z_m: float,
    x_left_m: float,
    x_right_m: float,
    far_plane: bool = True,
) -> Optional[int]:
    """Count horizontal bars crossing the lane in the RGB frame.

    far_plane False checks the given plane only (COMMITTING, where the plane
    is the frozen surveyed gate and a fence beyond it must not abort).

    None when there is no RGB, the check is off, or the lane is out of view.
    The ROI is the lane's image columns at the gate plane (inset by
    rail_lane_inset_frac per side) and the rows of obstacle_min_height_m to
    obstacle_max_height_m from gate_z - min(rail_near_m, 0.15 * gate_z) to
    gate_z + 0.3 m.

    A row pixel is a bar when it is darker (or brighter) than BOTH the pixels
    t rows above and below by rail_contrast, t ~ 6 cm at the gate. A step
    edge (horizon, tree line, grass to dirt) fails that on one side. Rows are
    scored in column blocks over a shear search up to rail_max_slope, so a
    gate seen at an angle still counts. A bar is a run of rows where
    rail_min_cover of the 16 px blocks have rail_block_cover of their columns
    on the bar, at least ~2 cm tall (a 1 px fence wire
    is too thin). Cost ~1-4 ms on the 640x400 frame.
    """
    rgb = bev.rgb_aligned
    if (
        not cfg.rail_check_enabled
        or rgb is None
        or bev.intrinsics is None
        or bev.image_shape is None
        or not (_finite(gate_z_m) and _finite(x_left_m) and _finite(x_right_m))
        or float(gate_z_m) <= 0.0
        or float(x_right_m) <= float(x_left_m)
    ):
        return None
    fx, fy, cx, cy = (float(v) for v in bev.intrinsics[:4])
    dh, dw = int(bev.image_shape[0]), int(bev.image_shape[1])
    gz = float(gate_z_m)
    d, f, r = _level_axes(bev.pose)
    inset = cfg.rail_lane_inset_frac * (float(x_right_m) - float(x_left_m))
    xs = (float(x_left_m) + inset, float(x_right_m) - inset)
    hs = (cfg.obstacle_min_height_m, cfg.obstacle_max_height_m)

    def project(x: float, h: float, z: float) -> Optional[tuple[float, float]]:
        p = (x - cfg.camera_x_offset_m) * r + (bev.pose.height_m - h) * d + z * f
        if p[2] <= 0.05:
            return None
        return cx + fx * float(p[0]) / float(p[2]), cy + fy * float(p[1]) / float(p[2])

    def row_band(z_gate: float) -> Optional[tuple[float, float]]:
        # The height band from just before the plane (stereo range error
        # grows with z) to just past it.
        near_m = min(cfg.rail_near_m, 0.15 * z_gate)
        vv: list[float] = []
        for z in (max(cfg.z_min_m, z_gate - near_m), z_gate + 0.3):
            for x in xs:
                for h in hs:
                    uv = project(x, h, z)
                    if uv is None:
                        return None
                    vv.append(uv[1])
        return min(vv), max(vv)

    # Columns: the lane's bearings at the gate plane.
    us: list[float] = []
    for x in xs:
        for h in hs:
            uv = project(x, h, gz)
            if uv is None:
                return None
            us.append(uv[0])
    # Bar scales: the gate plane found by depth, and the far end of the gate
    # window over its own rows. A wrong (near) plane must not hide rails
    # ~6 px thick at 3 m behind a 14 px probe (red-gate recording
    # 2026-12-13, frames 44-49).
    planes = sorted({gz, max(gz, cfg.gate_z_max_m)}) if far_plane else [gz]
    bands = [row_band(z) for z in planes]
    if any(b is None for b in bands):
        return None
    scales = [_rail_scale(fy, z) for z in planes]
    pad = max(t for t, _ in scales)
    u0 = max(0, int(math.ceil(min(us))))
    u1 = min(dw, int(math.floor(max(us))) + 1)
    v0 = max(pad, int(math.floor(min(b[0] for b in bands))))
    v1 = min(dh - pad, int(math.ceil(max(b[1] for b in bands))) + 1)
    if u1 - u0 < 24 or v1 - v0 < 6:
        return None

    # Column stride >= 2, at most ~160 columns: rails are horizontal, the row
    # resolution is what counts.
    stride = max(2, int(math.ceil((u1 - u0) / 160.0)))
    ch, cw = int(rgb.shape[0]), int(rgb.shape[1])
    rows = np.arange(v0 - pad, v1 + pad)
    cols = np.arange(u0, u1, stride)
    if (ch, cw) != (dh, dw):
        rows = np.clip(np.round(rows * (ch / float(dh))).astype(np.intp), 0, ch - 1)
        cols = np.clip(np.round(cols * (cw / float(dw))).astype(np.intp), 0, cw - 1)
        sub = rgb[np.ix_(rows, cols)]
    else:
        sub = rgb[v0 - pad:v1 + pad, u0:u1:stride]
    g = sub[:, :, :3].astype(np.float32).sum(axis=2)
    g *= np.float32(1.0 / 3.0)
    best = 0
    for (t, min_rows), (b_lo, b_hi) in zip(scales, bands):
        lo = max(0, int(math.floor(b_lo)) - v0)
        hi = min(v1 - v0, int(math.ceil(b_hi)) + 1 - v0)
        if hi - lo >= 6:
            best = max(best, _rail_count(g[lo:hi + 2 * pad], pad, t, min_rows, stride, cfg))
    return best


def _rail_scale(fy: float, z_m: float) -> tuple[int, int]:
    """(probe offset t, minimum bar height) in rows for rails at z_m.

    t ~ 6 cm: past both edges of a 4-5 cm tube. A bar must be >= ~2 cm
    tall (2 rows at least): a 1 px fence wire is not a rail.
    """
    return max(2, int(round(0.06 * fy / z_m))), max(2, int(round(0.02 * fy / z_m)))


def _rail_count(
    g: np.ndarray, pad: int, t: int, min_rows: int, stride: int, cfg: GatePassConfig
) -> int:
    """Bars in gray ROI g (rows padded by pad >= t, every stride-th column).
    See detect_cross_gap_rails."""
    n = g.shape[0] - 2 * pad
    c = g[pad:pad + n]
    up = g[pad - t:pad - t + n]
    dn = g[pad + t:pad + t + n]
    k = np.float32(cfg.rail_contrast)
    w = c.shape[1]
    # 8-column blocks. Each block takes its best of rows y-1, y, y+1, so a
    # rail drifting about a row across the block still counts.
    nb = max(3, w // 8)
    edges = np.linspace(0, w, nb + 1).astype(np.intp)
    widths = np.diff(edges).astype(np.float32)
    centers = (0.5 * (edges[:-1] + edges[1:]) - 0.5 * w) * float(stride)  # full-res px
    max_shift = cfg.rail_max_slope * float(np.abs(centers).max())
    slopes = np.linspace(-cfg.rail_max_slope, cfg.rail_max_slope, 2 * int(math.ceil(max_shift / 2.0)) + 1)
    # Row index of block b on the sheared line through row y: (slope, y, b).
    rr = (
        np.arange(n)[np.newaxis, :, np.newaxis]
        + np.round(slopes[:, np.newaxis] * centers[np.newaxis, :]).astype(np.intp)[:, np.newaxis, :]
    )
    in_roi = (rr >= 0) & (rr < n)
    flat = np.clip(rr, 0, n - 1) * nb + np.arange(nb)
    best = np.zeros(n, dtype=np.float32)
    for m in (np.minimum(up - c, dn - c) >= k, np.minimum(c - up, c - dn) >= k):
        cov = np.add.reduceat(m.astype(np.float32), edges[:-1], axis=1) / widths
        near = cov.copy()
        near[1:] = np.maximum(near[1:], cov[:-1])
        near[:-1] = np.maximum(near[:-1], cov[1:])
        hit = (near >= np.float32(cfg.rail_block_cover)).ravel()
        frac = (hit[flat] & in_roi).mean(axis=2, dtype=np.float32).max(axis=0)
        np.maximum(best, frac, out=best)

    count = 0
    run = 0
    for flag in (best >= np.float32(cfg.rail_min_cover)).tolist() + [False]:
        if flag:
            run += 1
            continue
        # The best-of-3-rows block test widens every run by 2 rows.
        if run - 2 >= min_rows:
            count += 1
        run = 0
    return count


# Welded-wire / sheep-panel mesh. A bar under ~2 cm is not a rail (the 1 px
# wire is rejected on purpose in _rail_scale). A shut panel is still a stack
# of those wires on a regular pitch, horizontal and, when the verticals are
# in the picture, vertical. Contrast, thinness and the pitch have to agree;
# grass, a horizon and a tree canopy do not.
_MESH_CONTRAST = 12.0
_MESH_BLOCK_PX = 16
_MESH_BLOCK_COVER = 0.34  # 2-of-5 broken strokes still fill a block
_MESH_MIN_SCORE = 0.55
_MESH_MIN_REACH = 0.62
_MESH_MIN_LINES = 4
_MESH_MIN_PITCH = 6
_MESH_MAX_PITCH = 52


def _lane_gray_bands(
    bev: "BevGrid",
    cfg: GatePassConfig,
    gate_z_m: float,
    x_left_m: float,
    x_right_m: float,
    far_plane: bool,
) -> Optional[list[np.ndarray]]:
    """Gray crops of the lane x the gate height band, one per depth plane.

    Each crop is the band plus 2 rows of margin (the thin-line test looks
    one pixel up and down). None when the rail check is off, there is no
    RGB, or the lane is out of view. Same lane inset and height limits as
    detect_cross_gap_rails.
    """
    rgb = bev.rgb_aligned
    if (
        not cfg.rail_check_enabled
        or rgb is None
        or bev.intrinsics is None
        or bev.image_shape is None
        or not (_finite(gate_z_m) and _finite(x_left_m) and _finite(x_right_m))
        or float(gate_z_m) <= 0.0
        or float(x_right_m) <= float(x_left_m)
    ):
        return None
    fx, fy, cx, cy = (float(v) for v in bev.intrinsics[:4])
    dh, dw = int(bev.image_shape[0]), int(bev.image_shape[1])
    gz = float(gate_z_m)
    d, f, r = _level_axes(bev.pose)
    inset = cfg.rail_lane_inset_frac * (float(x_right_m) - float(x_left_m))
    xs = (float(x_left_m) + inset, float(x_right_m) - inset)
    hs = (cfg.obstacle_min_height_m, cfg.obstacle_max_height_m)

    def project(x: float, h: float, z: float) -> Optional[tuple[float, float]]:
        p = (x - cfg.camera_x_offset_m) * r + (bev.pose.height_m - h) * d + z * f
        if p[2] <= 0.05:
            return None
        return cx + fx * float(p[0]) / float(p[2]), cy + fy * float(p[1]) / float(p[2])

    def row_band(z_gate: float) -> Optional[tuple[float, float]]:
        near_m = min(cfg.rail_near_m, 0.15 * z_gate)
        vv: list[float] = []
        for z in (max(cfg.z_min_m, z_gate - near_m), z_gate + 0.3):
            for x in xs:
                for hgt in hs:
                    uv = project(x, hgt, z)
                    if uv is None:
                        return None
                    vv.append(uv[1])
        return min(vv), max(vv)

    us: list[float] = []
    for x in xs:
        for hgt in hs:
            uv = project(x, hgt, gz)
            if uv is None:
                return None
            us.append(uv[0])
    planes = sorted({gz, max(gz, cfg.gate_z_max_m)}) if far_plane else [gz]
    bands = [row_band(z) for z in planes]
    if any(b is None for b in bands):
        return None
    pad = 2
    u0 = max(0, int(math.ceil(min(us))))
    u1 = min(dw, int(math.floor(max(us))) + 1)
    if u1 - u0 < 32:
        return None
    ch, cw = int(rgb.shape[0]), int(rgb.shape[1])
    sx = cw / float(dw)
    sy = ch / float(dh)
    out: list[np.ndarray] = []
    for b_lo, b_hi in bands:
        v0 = max(pad, int(math.floor(b_lo)))
        v1 = min(dh - pad, int(math.ceil(b_hi)) + 1)
        if v1 - v0 < 8:
            continue
        rows = np.arange(v0 - pad, v1 + pad)
        cols = np.arange(u0, u1)
        if (ch, cw) != (dh, dw):
            rows = np.clip(np.round(rows * sy).astype(np.intp), 0, ch - 1)
            cols = np.clip(np.round(cols * sx).astype(np.intp), 0, cw - 1)
            sub = rgb[np.ix_(rows, cols)]
        else:
            sub = rgb[v0 - pad:v1 + pad, u0:u1]
        g = sub[:, :, :3].astype(np.float32)
        g = (g[..., 0] + g[..., 1] + g[..., 2]) * np.float32(1.0 / 3.0)
        out.append(g)
    return out or None


def _hit_pair(g: np.ndarray, contrast: float) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """1 px dark ridges and 1 px bright ridges. Rows are g's rows minus the edge."""
    if g.shape[0] < 8 or g.shape[1] < 32:
        return None
    mid = g[1:-1]
    up = g[:-2]
    dn = g[2:]
    valid = np.isfinite(mid) & np.isfinite(up) & np.isfinite(dn)
    dark = np.minimum(up - mid, dn - mid)
    bright = np.minimum(mid - up, mid - dn)
    return valid & (dark >= np.float32(contrast)), valid & (bright >= np.float32(contrast))


def _block_fraction(hit: np.ndarray) -> Optional[np.ndarray]:
    """Fraction of each 16 px block that is a ridge pixel. Shape (rows, blocks)."""
    w = int(hit.shape[1])
    block = _MESH_BLOCK_PX
    edges = np.arange(0, w + block, block, dtype=np.intp)
    edges[-1] = w
    if edges.size >= 3 and int(edges[-1] - edges[-2]) < block // 2:
        edges = np.delete(edges, -2)
    widths = np.diff(edges).astype(np.float32)
    if int(widths.size) < 4:
        return None
    counts = np.add.reduceat(hit.astype(np.float32), edges[:-1], axis=1)
    return counts / widths


def _peaks_by_block(frac: np.ndarray) -> list[list[int]]:
    """Thin ridge rows in each block. A several-pixel bar is not a ridge."""
    n_rows, n_blocks = frac.shape
    by: list[list[int]] = [[] for _ in range(n_blocks)]
    if n_rows < 5:
        return by
    core = frac[1:-1]
    is_peak = (core >= np.float32(_MESH_BLOCK_COVER)) & (core >= frac[:-2]) & (core >= frac[2:])
    rows, blocks = np.nonzero(is_peak)
    scored: list[list[tuple[float, int]]] = [[] for _ in range(n_blocks)]
    for r, b in zip(rows.tolist(), blocks.tolist()):
        rr = int(r) + 1
        if rr < 2 or rr + 2 >= n_rows:
            continue
        s = float(frac[rr, b])
        if float(frac[rr - 2, b]) > 0.50 * s or float(frac[rr + 2, b]) > 0.50 * s:
            continue
        scored[b].append((s, rr))
    for b in range(n_blocks):
        scored[b].sort(reverse=True)
        by[b] = [rr for _s, rr in scored[b][:12]]
    return by


def _lattice_count(peaks: list[int]) -> int:
    """How many peaks sit on one pitch in [_MESH_MIN_PITCH, _MESH_MAX_PITCH]."""
    if len(peaks) < _MESH_MIN_LINES:
        return 0
    p = np.asarray(peaks, dtype=np.int32)
    gaps = np.diff(p)
    cands = gaps[(gaps >= _MESH_MIN_PITCH) & (gaps <= _MESH_MAX_PITCH)]
    if cands.size == 0:
        return 0
    best = 0
    for period in np.unique(cands):
        period_f = float(period)
        tol = max(2.0, 0.15 * period_f)
        origin = int(p[0])
        k = np.rint((p - origin) / period_f)
        err = np.abs((p - origin) - k * period_f)
        on = err <= tol
        n = len(set(int(v) for v in k[on]))
        if n > best:
            best = n
    return best


def _wire_rows(frac: np.ndarray, max_slope: float) -> list[int]:
    """Center-row of each straight thin wire that spans the lane.

    A wire may lean by max_slope (image rows per pixel). The blocks it
    crosses have to lie on that line, so a clump of leaves does not chain
    into a wire and a shut panel seen at a roll still does.
    """
    by = _peaks_by_block(frac)
    n_blocks = len(by)
    if n_blocks < 4:
        return []
    step = max(2.0, float(max_slope) * _MESH_BLOCK_PX + 1.0)
    need = max(4, int(math.ceil(_MESH_MIN_REACH * n_blocks)))
    found: list[tuple[float, int]] = []
    start_limit = max(1, int(n_blocks * 0.45))
    for b0 in range(start_limit):
        for r0 in by[b0]:
            picked_b = [b0]
            picked_r = [float(r0)]
            for b in range(b0 + 1, n_blocks):
                choices = by[b]
                if not choices:
                    continue
                # Predict from the line so far. A wide search jumps onto the
                # next wire once a block misses; the window stays a few pixels.
                last_b = picked_b[-1]
                skipped = b - last_b
                if len(picked_b) >= 2:
                    slope_est = (picked_r[-1] - picked_r[0]) / (picked_b[-1] - picked_b[0])
                    slope_est = float(max(-step, min(step, slope_est)))
                else:
                    slope_est = 0.0
                pred = picked_r[-1] + slope_est * skipped
                window = 2.5 + 1.5 * (skipped - 1)
                best = None
                best_d = window
                for r in choices:
                    d = abs(float(r) - pred)
                    if d <= best_d:
                        best_d = d
                        best = float(r)
                if best is None:
                    continue
                picked_b.append(b)
                picked_r.append(best)
            if len(picked_b) < need:
                continue
            if picked_b[-1] - picked_b[0] < need - 1:
                continue
            bb = np.asarray(picked_b, dtype=np.float64)
            rr = np.asarray(picked_r, dtype=np.float64)
            slope, intercept = np.polyfit(bb, rr, 1)
            if abs(float(slope)) > step:
                continue
            if float(np.max(np.abs(rr - (slope * bb + intercept)))) > 2.5:
                continue
            mid_b = 0.5 * float(n_blocks - 1)
            found.append((float(slope * mid_b + intercept), len(picked_b)))
    if not found:
        return []
    found.sort()
    rows: list[int] = []
    for row, _n in found:
        ir = int(round(row))
        if rows and ir - rows[-1] < 4:
            continue
        rows.append(ir)
    return rows


def _axis_lines(g: np.ndarray, max_slope: float) -> int:
    """Periodic thin lines across g (horizontal). 0 when there is no grid."""
    pair = _hit_pair(g, _MESH_CONTRAST)
    if pair is None:
        return 0
    best = 0
    for hit in pair:
        frac = _block_fraction(hit)
        if frac is None:
            continue
        best = max(best, _lattice_count(_wire_rows(frac, max_slope)))
        if best >= _MESH_MIN_LINES:
            return best
    return best


def _band_is_mesh(g: np.ndarray, max_slope: float) -> bool:
    """True when this gray band holds a periodic thin-wire grid.

    Four or more evenly spaced horizontal wires are a sheep panel (the
    verticals in that panel are a pixel wide and often only the frame).
    Three horizontals still count when the vertical wires repeat too.
    """
    h_n = _axis_lines(g, max_slope)
    if h_n >= _MESH_MIN_LINES:
        return True
    if h_n < 3:
        return False
    v_n = _axis_lines(np.ascontiguousarray(g.T), max_slope)
    return v_n >= 3


def detect_cross_gap_mesh(
    bev: "BevGrid",
    cfg: GatePassConfig,
    gate_z_m: float,
    x_left_m: float,
    x_right_m: float,
    far_plane: bool = True,
) -> Optional[bool]:
    """True when a thin welded-wire grid spans this lane in RGB.

    Sheep and goat panels are 1 px wires on a regular pitch. Stereo drops
    them, and detect_cross_gap_rails ignores a bar under ~2 cm, so a shut
    panel reads OPEN. This is the veto for that panel.

    None when there is no RGB, the rail check is off, or the lane is out of
    view: the caller leaves the depth verdict unchanged. The caller may use
    True only to turn OPEN into CLOSED (mesh_across_gap). It is not evidence
    that a lane is open.
    """
    bands = _lane_gray_bands(bev, cfg, gate_z_m, x_left_m, x_right_m, far_plane)
    if not bands:
        return None
    slope = float(cfg.rail_max_slope)
    for g in bands:
        if _band_is_mesh(g, slope):
            return True
    return False


def _fit_local_ground_pose(
    depth_u16: np.ndarray,
    valid: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    pose: CameraPose,
    cfg: GatePassConfig,
) -> CameraPose:
    """Bounded 2-pass lower-envelope near-ground plane fit on rows > cy + 40.

    Tracks uneven farm dirt ruts/crowns up to ``local_ground_max_tilt_deg``
    (<= ``max_tilt_deg`` total tilt from vertical — never stacks past it) while
    strictly rejecting height slips (> ``local_ground_max_dh_m``), low obstacles
    (>= ``obstacle_min_height_m``), walls, and closed gates. Falls back to
    ``pose`` on any check failure.
    """
    if not cfg.local_ground_fit_enabled or pose.tilt_deg > cfg.max_tilt_deg:
        return pose
    h_px, w_px = depth_u16.shape
    r0 = min(h_px - 1, int(cy) + 41)
    if r0 >= h_px - 4:
        return pose

    sub_valid = valid[r0::4, ::4]
    sub_z = depth_u16[r0::4, ::4].astype(np.float32) * np.float32(0.001)
    roi = sub_valid & (sub_z >= np.float32(0.5)) & (sub_z <= np.float32(3.0))
    n_roi = int(np.count_nonzero(roi))
    if n_roi < 40:
        return pose

    rr, cc = np.nonzero(roi)
    zz = sub_z[rr, cc].astype(np.float64)
    u = (cc * 4).astype(np.float64)
    v = (r0 + rr * 4).astype(np.float64)
    xx = (u - cx) * zz / fx
    yy = (v - cy) * zz / fy

    d0, _f0, _r0 = _level_axes(pose)
    h_nom = pose.height_m - (d0[0] * xx + d0[1] * yy + d0[2] * zz)
    static_fit = float(np.mean(np.abs(h_nom) < cfg.ground_band_m))
    if static_fit >= 0.95:
        return pose

    # If the close ground right in front of the wheels (0.5-1.8 m) already fits
    # the static pose (>= 90%), any deviation further out (2.0-3.0 m) is an
    # obstacle or curb on level ground, NOT a chassis rut tilt — do not refit.
    close_m = zz <= 1.8
    if int(np.count_nonzero(close_m)) >= 40:
        if float(np.mean(np.abs(h_nom[close_m]) < cfg.ground_band_m)) >= 0.90:
            return pose

    # Fit strictly on near ground (0.5-2.0 m) below obstacle_min_height_m
    # (h_nom <= min(0.12, obstacle_min_height_m - 0.03)) so low obstacles,
    # curbs, pallets, walls, and closed gates are excluded BEFORE fitting.
    h_ceil = min(0.12, float(cfg.obstacle_min_height_m) - 0.03)
    near = (zz <= 2.0) & (h_nom >= -0.20) & (h_nom <= h_ceil)
    if int(np.count_nonzero(near)) < 40:
        return pose
    X, Z, Y = xx[near], zz[near], yy[near]
    # Lower-envelope trim in 0.25 m depth strips: ground is the lowest surface
    # (largest camera-down Y), whereas obstacles sit above it (smaller Y).
    # Keep points at or below the 25th-percentile height (+0.04 m) per strip.
    keep = np.zeros(X.size, dtype=bool)
    z_bins = np.floor(Z * 4.0).astype(np.int32)
    for zb in np.unique(z_bins):
        bm = z_bins == zb
        if int(np.count_nonzero(bm)) < 8:
            continue
        # 75th percentile of Y == 25th percentile of height (lowest surface)
        y_floor = float(np.percentile(Y[bm], 75))
        keep[bm] = (Y[bm] >= y_floor - 0.04) & (Y[bm] <= y_floor + 0.05)
    if int(np.count_nonzero(keep)) < 40:
        return pose
    X, Z, Y = X[keep], Z[keep], Y[keep]

    A = np.column_stack((X, Z, np.ones_like(X)))
    try:
        coef = np.linalg.solve(A.T @ A, A.T @ Y)
    except np.linalg.LinAlgError:
        return pose
    inliers = np.abs(Y - (A @ coef)) <= 0.04
    if int(np.count_nonzero(inliers)) < 30:
        return pose
    Ai, Yi = A[inliers], Y[inliers]
    try:
        coef = np.linalg.solve(Ai.T @ Ai, Ai.T @ Yi)
    except np.linalg.LinAlgError:
        return pose

    a, b, c = float(coef[0]), float(coef[1]), float(coef[2])
    norm = math.sqrt(a * a + 1.0 + b * b)
    if not math.isfinite(norm) or norm < 1e-6:
        return pose
    d = (-a / norm, 1.0 / norm, -b / norm)
    height_m = c / norm
    if not (math.isfinite(height_m) and abs(height_m - pose.height_m) <= cfg.local_ground_max_dh_m):
        return pose
    # Enforce BOTH absolute tilt from vertical (0, 1, 0) AND relative tilt from
    # pose.down_cam <= local_ground_max_tilt_deg (<= max_tilt_deg): never stacks.
    abs_tilt_deg = math.degrees(math.acos(_clamp(d[1], -1.0, 1.0)))
    dot0 = _clamp(d[0] * float(d0[0]) + d[1] * float(d0[1]) + d[2] * float(d0[2]), -1.0, 1.0)
    rel_tilt_deg = math.degrees(math.acos(dot0))
    if abs_tilt_deg > cfg.local_ground_max_tilt_deg or rel_tilt_deg > cfg.local_ground_max_tilt_deg:
        return pose

    h_fit = height_m - (d[0] * xx + d[1] * yy + d[2] * zz)
    fit_frac = float(np.mean(np.abs(h_fit) < cfg.ground_band_m))
    if fit_frac < 0.60 or fit_frac <= static_fit + 0.01:
        return pose
    return CameraPose(
        height_m=height_m,
        down_cam=d,
        source="local_ground",
        tilt_deg=max(pose.tilt_deg, abs_tilt_deg),
    )


def build_bev(
    depth_mm: np.ndarray,
    intrinsics: Sequence[float],
    pose: CameraPose,
    cfg: GatePassConfig,
    *,
    rgb_frame: Any = None,
    confidence_map: Any = None,
    overhead_clear: bool = False,
) -> BevGrid:
    """Robot-frame three-state BEV from one depth frame. Does not modify inputs.

    ``overhead_clear`` True: the operator looked and said that nothing hangs
    across the opening at mast height. Returns next to masked sky, at or above
    ``overhead_clear_min_height_m``, then are neither an obstacle nor proof of
    free space. Needs the RGB sky mask; without it nothing changes.
    """
    fx, fy, cx, cy = (float(intrinsics[0]), float(intrinsics[1]), float(intrinsics[2]), float(intrinsics[3]))
    edge = max(0, int(cfg.edge_mask_px))
    # Half-FOVs after the edge mask; unknown until we know W.
    depth = np.asarray(depth_mm)
    if depth.ndim != 2 or depth.size == 0 or fx <= 1e-6 or fy <= 1e-6:
        return _empty_grid(cfg, pose, 0.0, 0.0)
    if depth.dtype != np.uint16:
        depth_u16 = np.clip(np.nan_to_num(depth, nan=0.0), 0, 65535).astype(np.uint16, copy=False)
    else:
        depth_u16 = depth
    h_px, w_px = int(depth_u16.shape[0]), int(depth_u16.shape[1])
    half_l = math.degrees(math.atan(max(0.0, (cx - edge) / fx)))
    half_r = math.degrees(math.atan(max(0.0, (w_px - edge - cx) / fx)))

    nz, nx = cfg.nz, cfg.nx
    n_cells = nz * nx
    if nx <= 0 or nz <= 0:
        return _empty_grid(cfg, pose, half_l, half_r)
    e0, e1 = (edge, w_px - edge) if (edge > 0 and w_px > 2 * edge) else (0, w_px)
    nb = e1 - e0

    # Valid pixels, compacted once: every later step works on ~half the frame.
    valid = (depth_u16 >= cfg.depth_min_mm) & (depth_u16 <= cfg.depth_max_mm)
    far_valid = (depth_u16 > cfg.depth_max_mm) & (depth_u16 <= cfg.depth_far_valid_max_mm)
    if e0 > 0:
        valid[:, :e0] = False
        valid[:, e1:] = False
        far_valid[:, :e0] = False
        far_valid[:, e1:] = False
    if confidence_map is not None and int(cfg.confidence_max) < 255:
        cm = np.asarray(confidence_map)
        if cm.shape == (h_px, w_px):
            cm_ok = cm <= int(cfg.confidence_max)
            valid &= cm_ok
            far_valid &= cm_ok
    sky_total_px = 0
    sky_mask = None
    if rgb_frame is not None and cfg.sky_filter_enabled:
        sky_mask = compute_textureless_sky_mask((h_px, w_px), rgb_frame, cfg)
        if sky_mask is not None:
            valid[:sky_mask.shape[0], :][sky_mask] = False
            far_valid[:sky_mask.shape[0], :][sky_mask] = False
            if e0 > 0:
                sky_total_px = int(np.count_nonzero(sky_mask[:, e0:e1]))
            else:
                sky_total_px = int(np.count_nonzero(sky_mask))
    idx = np.flatnonzero(valid)
    far_valid_px = int(np.count_nonzero(far_valid))
    denom = float(max(1, depth_u16.size - sky_total_px))
    # Near-range floor uses the full frame size so sky masking cannot shrink it.
    near_valid_frac = float(idx.size) / float(depth_u16.size)
    if idx.size == 0:
        return _empty_grid(cfg, pose, half_l, half_r)
    if near_valid_frac < cfg.min_near_valid_frac:
        valid_frac = near_valid_frac
    else:
        valid_frac = float(idx.size + far_valid_px) / denom

    base_pose = pose
    pose = _fit_local_ground_pose(depth_u16, valid, fx, fy, cx, cy, base_pose, cfg)
    d, f, rvec = _level_axes(pose)
    cd, cr, cf = _pixel_coeffs(h_px, w_px, fx, fy, cx, cy, d, f, rvec)
    z = np.ascontiguousarray(depth_u16).ravel()[idx].astype(np.float32)
    z *= np.float32(0.001)
    h = np.float32(pose.height_m) - z * cd[idx]
    x_cam = z * cr[idx]
    zf = z * cf[idx]

    # Ground fit: rows below cy + 40 (a suffix of the row-major idx), 0.5-3.0 m.
    s = int(np.searchsorted(idx, (int(cy) + 41) * w_px))
    z_roi = z[s:]
    roi = (z_roi >= np.float32(0.5)) & (z_roi <= np.float32(3.0))
    n_roi = int(np.count_nonzero(roi))
    if n_roi < 200:
        ground_fit_frac = 0.0
    else:
        on_ground = np.abs(h[s:]) < np.float32(cfg.ground_band_m)
        ground_fit_frac = float(np.count_nonzero(on_ground & roi)) / n_roi

    min_h = np.float32(cfg.obstacle_min_height_m)
    max_h = np.float32(cfg.obstacle_max_height_m)
    inv_cell = np.float32(1.0 / cfg.cell_m)
    # Mast-clearance envelope is conservative: if local ground fit tilted
    # downward ahead, keep any overhead pixel that is ALSO <= max_h in the
    # rigid chassis frame (base_pose) so mast clearance (1.50 m) is never weakened.
    if pose.source == "local_ground":
        d_base, f_base, r_base = _level_axes(base_pose)
        cd_base, _cr_b, _cf_b = _pixel_coeffs(h_px, w_px, fx, fy, cx, cy, d_base, f_base, r_base)
        h_chassis = np.float32(base_pose.height_m) - z * cd_base[idx]
        env = (h <= max_h) | (h_chassis <= max_h)
    else:
        env = h <= max_h
    if overhead_clear is True and sky_mask is not None:
        near_sky = np.zeros((h_px, w_px), dtype=bool)
        near_sky[:sky_mask.shape[0], :] = _box_any(sky_mask, int(cfg.overhead_clear_window_px) | 1)
        ignore = near_sky.ravel()[idx] & (h >= np.float32(cfg.overhead_clear_min_height_m))
        if pose.source == "local_ground":
            ignore &= h_chassis >= np.float32(cfg.overhead_clear_min_height_m)
        env = env & ~ignore
    gz = (zf - np.float32(cfg.z_min_m)) * inv_cell
    gx = (x_cam + np.float32(cfg.camera_x_offset_m - cfg.x_min_m)) * inv_cell

    # Masks are applied by sending rejected pixels to a sentinel slot past
    # the end, not by compressing arrays: fewer full passes.
    # Integer keys are built in float32 (exact below 2**24) and cast once.
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        # Far-free evidence along rays. An envelope return at range zf on
        # bearing bin b frees the cells nearer than it on that bearing, and
        # only those: a ray never crosses another column's nearer cells.
        bf = (x_cam / zf) * np.float32(fx) + np.float32(cx - e0 + 0.5)
        far_ok = env & (bf >= 0.0) & (bf < np.float32(nb)) & (gz >= 1.0)
        n_mark = nb * (nz + 1)
        mark_key = np.trunc(bf)
        mark_key *= np.float32(nz + 1)
        mark_key += np.trunc(np.minimum(gz, np.float32(nz)))
        mark = np.zeros(n_mark + 1, dtype=bool)
        mark[np.where(far_ok, mark_key, np.float32(n_mark)).astype(np.intp)] = True

        # One key per (cell, class): 0 obstacle band, 1 ground, 2 below -0.5 m
        # (envelope, so direct evidence only). Out of grid -> sentinel row.
        in_grid = env & (gx >= 0.0) & (gx < np.float32(nx)) & (gz >= 0.0) & (gz < np.float32(nz))
        key_f = np.trunc(gz)
        key_f *= np.float32(nx)
        key_f += np.trunc(gx)
        key_f *= np.float32(3.0)
        below_obs = h < min_h
        key_f += below_obs
        key_f += h <= np.float32(-0.5)
        key = np.where(in_grid, key_f, np.float32(3 * n_cells)).astype(np.intp)

    mark = mark[:n_mark].reshape(nb, nz + 1)
    # Farthest row index hit per bearing bin (0 when none); a cell is far-free
    # when the farthest hit over its bearing span lies in a farther row.
    far_k = np.where(mark.any(axis=1), nz - np.argmax(mark[:, ::-1], axis=1), 0)
    table = _sparse_max_table(far_k).ravel()
    in_fov, idx_a, idx_b = _cell_bins(cfg, fx, cx, e0, nb)
    span_max = np.maximum(table[idx_a], table[idx_b]).reshape(nz, nx)
    far_free = (span_max > np.arange(nz)[:, np.newaxis]) & in_fov

    # In-grid returns: obstacle count and metric area, ground and direct evidence.
    per_class = np.bincount(key, minlength=3 * n_cells + 3)[: 3 * n_cells].reshape(n_cells, 3)
    count = per_class[:, 0].astype(np.int32)
    obs_px = np.flatnonzero(in_grid & ~below_obs)
    z_obs = z[obs_px]
    z2 = np.bincount(key[obs_px] // 3, weights=z_obs * z_obs, minlength=n_cells)
    area = (z2 / (fx * fy)).astype(np.float32)
    ground_free = (per_class[:, 1] > 0).reshape(nz, nx)
    direct = per_class.any(axis=1).reshape(nz, nx)
    occupied = ((count >= int(cfg.cell_min_px)) & (area >= np.float32(cfg.cell_min_area_m2))).reshape(nz, nx)
    if cfg.bev_despeckle_enabled and np.any(occupied):
        occ_u8 = occupied.astype(np.uint8)
        p = np.pad(occ_u8, 1, mode="constant")
        nbrs = (
            p[:-2, :-2] + p[:-2, 1:-1] + p[:-2, 2:]
            + p[1:-1, :-2] + p[1:-1, 2:]
            + p[2:, :-2] + p[2:, 1:-1] + p[2:, 2:]
        )
        dense_single = count.reshape(nz, nx) >= int(cfg.bev_despeckle_keep_px)
        occupied = occupied & ((nbrs >= 1) | dense_single)

    free = (~occupied) & (far_free | ground_free)
    cells = np.zeros((nz, nx), dtype=np.uint8)
    cells[free] = int(BevCell.FREE)
    cells[occupied] = int(BevCell.OCCUPIED)

    rgb_aligned = (
        _rgb_crop_to_depth_aspect((h_px, w_px), rgb_frame) if cfg.rail_check_enabled else None
    )
    return BevGrid(
        cells=cells,
        occupied=occupied,
        count=count.reshape(nz, nx),
        area_m2=area.reshape(nz, nx),
        direct=direct,
        cell_m=cfg.cell_m,
        x_min_m=cfg.x_min_m,
        z_min_m=cfg.z_min_m,
        nx=nx,
        nz=nz,
        valid_frac=valid_frac,
        ground_fit_frac=ground_fit_frac,
        pose=pose,
        half_fov_left_deg=half_l,
        half_fov_right_deg=half_r,
        in_fov=in_fov,
        rgb_aligned=rgb_aligned,
        intrinsics=(fx, fy, cx, cy),
        image_shape=(h_px, w_px),
    )


def backproject_chassis(
    depth_mm: np.ndarray,
    intrinsics: Sequence[float],
    pose: CameraPose,
    cfg: GatePassConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (x, h, zf, valid) in chassis frame. Used by the replay puncher."""
    depth = np.asarray(depth_mm)
    fx, fy, cx, cy = (float(intrinsics[0]), float(intrinsics[1]), float(intrinsics[2]), float(intrinsics[3]))
    if depth.ndim != 2 or depth.size == 0:
        empty = np.zeros((0, 0), dtype=np.float32)
        return empty, empty, empty, np.zeros((0, 0), dtype=bool)
    if depth.dtype != np.uint16:
        depth_u16 = np.clip(np.nan_to_num(depth, nan=0.0), 0, 65535).astype(np.uint16, copy=False)
    else:
        depth_u16 = depth
    h_px, w_px = depth_u16.shape
    xn, yn = _xn_yn(h_px, w_px, fx, fy, cx, cy)
    z = depth_u16.astype(np.float32, copy=False) * np.float32(0.001)
    edge = max(0, int(cfg.edge_mask_px))
    valid = (depth_u16 >= cfg.depth_min_mm) & (depth_u16 <= cfg.depth_max_mm)
    if edge > 0 and w_px > 2 * edge:
        valid[:, :edge] = False
        valid[:, w_px - edge :] = False
    d, f, rvec = _level_axes(pose)
    px = z * xn[np.newaxis, :]
    py = z * yn[:, np.newaxis]
    pz = z
    h = np.float32(pose.height_m) - (
        np.float32(d[0]) * px + np.float32(d[1]) * py + np.float32(d[2]) * pz
    )
    x = (
        np.float32(rvec[0]) * px
        + np.float32(rvec[1]) * py
        + np.float32(rvec[2]) * pz
        + np.float32(cfg.camera_x_offset_m)
    )
    zf = np.float32(f[0]) * px + np.float32(f[1]) * py + np.float32(f[2]) * pz
    return x, h, zf, valid


@dataclass(frozen=True)
class GateAnalysis:
    status: GateVerdict
    blocked_reason: str
    gate_z_m: Optional[float]
    barrier_score: int
    barrier_x_min_m: Optional[float]
    barrier_x_max_m: Optional[float]
    clear_width_m: float
    x_left_m: Optional[float]
    x_right_m: Optional[float]
    center_x_m: Optional[float]
    bearing_deg: Optional[float]
    free_runs: tuple[tuple[float, float], ...]
    look_ahead_z_m: Optional[float]
    lane_valid_frac: Optional[float]
    column_valid_frac: Optional[np.ndarray] = None
    column_free: Optional[np.ndarray] = None
    column_visible: Optional[np.ndarray] = None
    column_occupied: Optional[np.ndarray] = None
    # Bars counted across the candidate OPEN lane (detect_cross_gap_rails).
    # None = not checked (no RGB, not an OPEN candidate, or COMMITTING).
    rail_count: Optional[int] = None

    @property
    def z_gate_m(self) -> Optional[float]:
        return self.gate_z_m

    @property
    def x_center_m(self) -> Optional[float]:
        return self.center_x_m

    @property
    def reason(self) -> str:
        return self.blocked_reason


def _unknown_analysis(
    reason: str,
    *,
    gate_z_m: Optional[float] = None,
    barrier_score: int = 0,
    look_ahead_z_m: Optional[float] = None,
    column_valid_frac: Optional[np.ndarray] = None,
    column_free: Optional[np.ndarray] = None,
    column_visible: Optional[np.ndarray] = None,
    column_occupied: Optional[np.ndarray] = None,
) -> GateAnalysis:
    return GateAnalysis(
        status=GateVerdict.UNKNOWN,
        blocked_reason=reason,
        gate_z_m=gate_z_m,
        barrier_score=int(barrier_score),
        barrier_x_min_m=None,
        barrier_x_max_m=None,
        clear_width_m=0.0,
        x_left_m=None,
        x_right_m=None,
        center_x_m=None,
        bearing_deg=None,
        free_runs=(),
        look_ahead_z_m=look_ahead_z_m,
        lane_valid_frac=None,
        column_valid_frac=column_valid_frac,
        column_free=column_free,
        column_visible=column_visible,
        column_occupied=column_occupied,
    )


def _z_to_iz(z_m: float, cfg: GatePassConfig) -> int:
    return int(np.clip(math.floor((z_m - cfg.z_min_m) / cfg.cell_m), 0, cfg.nz - 1))


def _runs_from_mask(mask: np.ndarray, cfg: GatePassConfig) -> list[tuple[int, int]]:
    """Inclusive [start_ix, end_ix] runs of True."""
    runs: list[tuple[int, int]] = []
    n = int(mask.size)
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j < n and mask[j]:
            j += 1
        runs.append((i, j - 1))
        i = j
    return runs


def _ix_to_x_left(ix: int, cfg: GatePassConfig) -> float:
    return cfg.x_min_m + ix * cfg.cell_m


def _ix_to_x_right(ix: int, cfg: GatePassConfig) -> float:
    return cfg.x_min_m + (ix + 1) * cfg.cell_m


def analyze_gate_bev(
    bev: BevGrid,
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
    committed_distance_m: Optional[float] = None,
    track_gate_z_m: Optional[float] = None,
    rail_lane: Optional[tuple] = None,
) -> GateAnalysis:
    """Classify the BEV (see _analyze_gate_bev_core).

    rail_lane: (x_left_m, x_right_m, gate_z_m) of the frozen surveyed lane in
    COMMITTING (`GatePassController.commit_rail_lane`). The RGB rail check
    then runs on that lane at that plane only, on every frame, whatever the
    verdict (Grok condition 3: the rail veto stays on in COMMIT).
    rail_count None = no RGB or the plane is out of view.
    """
    analysis = _analyze_gate_bev_core(
        bev, cfg, extra_blockers, committed_distance_m, track_gate_z_m
    )
    if rail_lane is None:
        return analysis
    try:
        x_l, x_r, z = (float(v) for v in rail_lane)
    except (TypeError, ValueError):
        return analysis
    if not (_finite(x_l) and _finite(x_r) and _finite(z)) or z < cfg.z_min_m:
        return replace(analysis, rail_count=None)
    rails = detect_cross_gap_rails(bev, cfg, z, x_l, x_r, far_plane=False)
    # COMMIT keeps the frozen lane. A wire grid there is the same one-way
    # veto as in survey: OPEN becomes CLOSED, and the rail window trips.
    # PARTIAL / CLOSED / UNKNOWN are not rewritten.
    mesh = detect_cross_gap_mesh(bev, cfg, z, x_l, x_r, far_plane=False)
    if mesh and analysis.status is GateVerdict.OPEN:
        count = int(cfg.rail_min_count) if rails is None else max(int(rails), int(cfg.rail_min_count))
        return replace(
            analysis,
            status=GateVerdict.CLOSED,
            blocked_reason="mesh_across_gap",
            rail_count=count,
        )
    return replace(analysis, rail_count=rails)


def _analyze_gate_bev_core(
    bev: BevGrid,
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
    committed_distance_m: Optional[float] = None,
    track_gate_z_m: Optional[float] = None,
) -> GateAnalysis:
    """Classify the BEV. UNKNOWN columns are never part of an OPEN lane.

    track_gate_z_m: a gate plane to track (replay and analysis tools; the
    parked survey uses the acquisition window). None = acquisition window
    [gate_z_min_m, gate_z_max_m]. Only the plane search and the visibility
    depth change; every column test is the same.
    """
    if bev.cells.size == 0 or bev.nx <= 0 or bev.nz <= 0:
        return _unknown_analysis("low_valid")
    if bev.valid_frac < cfg.min_valid_frac:
        return _unknown_analysis("low_valid")
    if bev.pose.tilt_deg > cfg.max_tilt_deg:
        return _unknown_analysis("tilt")
    if bev.ground_fit_frac < cfg.min_ground_fit_frac:
        return _unknown_analysis("ground_mismatch")

    occupied = bev.occupied
    if extra_blockers is not None:
        extra = np.asarray(extra_blockers, dtype=bool)
        if extra.shape == occupied.shape:
            occupied = occupied | extra

    x_centers = cfg.x_min_m + (np.arange(bev.nx) + 0.5) * cfg.cell_m
    z_centers = cfg.z_min_m + (np.arange(bev.nz) + 0.5) * cfg.cell_m
    in_search = np.abs(x_centers) <= cfg.gate_search_half_width_m
    if not np.any(in_search):
        return _unknown_analysis("no_gate_plane")
    row_score = occupied[:, in_search].sum(axis=1).astype(np.float64)
    k = max(1, int(cfg.gate_smooth_rows))
    kernel = np.ones(k, dtype=np.float64)
    smoothed = np.convolve(row_score, kernel, mode="same")
    tracking = _finite(track_gate_z_m) and float(track_gate_z_m) > 0.0
    if tracking:
        z_lo = max(cfg.z_min_m, float(track_gate_z_m) - cfg.gate_track_below_m)
        z_hi = min(cfg.gate_z_max_m, float(track_gate_z_m) + cfg.gate_track_above_m)
        score_floor = int(cfg.track_min_gate_score)
    else:
        z_lo, z_hi = cfg.gate_z_min_m, cfg.gate_z_max_m
        score_floor = int(cfg.min_gate_score)
    in_z = (z_centers >= z_lo) & (z_centers <= z_hi)
    committing = _finite(committed_distance_m) and float(committed_distance_m) > 0.0
    gate_z_m: Optional[float] = None
    barrier_score = 0
    barrier_x_min: Optional[float] = None
    barrier_x_max: Optional[float] = None
    if np.any(in_z):
        if tracking:
            # Softly discourage backward hops (z > track_gate_z_m) onto a swung-
            # open gate leaf behind the posts while giving full 1.0 weight to
            # advancing posts (z <= track_gate_z_m).
            qual = in_z & (smoothed >= score_floor)
            if np.any(qual):
                back_excess = np.maximum(0.0, z_centers - float(track_gate_z_m))
                back_span = max(0.1, float(cfg.gate_track_above_m))
                prox = np.maximum(0.50, 1.0 - 0.50 * back_excess / back_span)
                best = int(np.argmax(np.where(qual, smoothed * prox, -1.0)))
            else:
                best = int(np.argmax(np.where(in_z, smoothed, -1.0)))
        else:
            masked = np.where(in_z, smoothed, -1.0)
            best = int(np.argmax(masked))
        barrier_score = int(round(float(smoothed[best])))
        if barrier_score >= score_floor:
            gate_z_m = float(z_centers[best])
            band = 0.175
            band_lo = _z_to_iz(gate_z_m - band, cfg)
            band_hi = _z_to_iz(gate_z_m + band, cfg)
            occ_band = occupied[band_lo : band_hi + 1, :]
            if occ_band.any():
                cols = np.any(occ_band, axis=0)
                ix_occ = np.nonzero(cols)[0]
                barrier_x_min = float(_ix_to_x_left(int(ix_occ[0]), cfg))
                barrier_x_max = float(_ix_to_x_right(int(ix_occ[-1]), cfg))
    if gate_z_m is None:
        if not committing:
            return _unknown_analysis("no_gate_plane", barrier_score=barrier_score)
        gate_z_m = min(float(committed_distance_m), cfg.z_max_m - cfg.cell_m)

    z_far = gate_z_m + cfg.look_ahead_past_gate_m
    if committing:
        z_far = max(z_far, float(committed_distance_m))
    if z_far > cfg.z_max_m + 1e-9:
        if not committing:
            return _unknown_analysis(
                "too_far", gate_z_m=gate_z_m, barrier_score=barrier_score, look_ahead_z_m=z_far
            )
        z_far = cfg.z_max_m

    z0 = 0
    z1 = _z_to_iz(z_far - 1e-9, cfg)
    # Near-field check reaches the gate plane, and in COMMITTING the whole
    # remaining travel too.
    z_check = gate_z_m
    if committing:
        z_check = min(max(gate_z_m, float(committed_distance_m)), cfg.z_max_m - cfg.cell_m)
    z_gate_iz = _z_to_iz(z_check, cfg)
    need_iz = _z_to_iz(max(cfg.z_min_m, gate_z_m - 0.5), cfg)

    occ_range = occupied[z0 : z1 + 1, :]
    col_occupied = np.any(occ_range, axis=0) if occ_range.size else np.zeros(bev.nx, dtype=bool)

    free_cells = bev.cells == int(BevCell.FREE)
    if extra_blockers is not None and extra_blockers.shape == bev.cells.shape:
        free_cells = free_cells & ~np.asarray(extra_blockers, dtype=bool)
    col_max_free_iz = np.full(bev.nx, -1, dtype=np.int32)
    free_iz, free_ix = np.nonzero(free_cells)
    if free_iz.size:
        np.maximum.at(col_max_free_iz, free_ix, free_iz)

    # Of the cells from the nose to the gate plane that the camera can see,
    # column_min_free_frac (default all) must be FREE. An UNKNOWN cell there
    # is a hole: no depth, or a dark or shiny object that returns none.
    in_fov = bev.in_fov
    if in_fov is None or in_fov.shape != free_cells.shape:
        in_fov = np.ones_like(free_cells)
    near = free_cells[z0 : z_gate_iz + 1, :]
    near_fov = in_fov[z0 : z_gate_iz + 1, :]
    n_fov = near_fov.sum(axis=0)
    free_frac_near = np.where(
        n_fov > 0, (near & near_fov).sum(axis=0) / np.maximum(n_fov, 1), 0.0
    )

    # Visibility: whole column width inside FOV minus margin, at gate_z - 0.3 m
    # for acquisition and at the posts (gate_z) while tracking. Near the
    # handoff the 0.3 m would cut the view to about 1.25 m at 1.30 m; the
    # nearer cells are still checked by free_frac_near wherever they are in view.
    z_vis = max(cfg.z_min_m, gate_z_m if tracking else gate_z_m - 0.3)
    left_lim = -z_vis * math.tan(math.radians(max(0.0, bev.half_fov_left_deg - cfg.fov_margin_deg)))
    right_lim = z_vis * math.tan(math.radians(max(0.0, bev.half_fov_right_deg - cfg.fov_margin_deg)))
    x_lefts = cfg.x_min_m + np.arange(bev.nx) * cfg.cell_m
    x_rights = x_lefts + cfg.cell_m
    col_visible = (x_lefts >= left_lim) & (x_rights <= right_lim)

    band_lo = _z_to_iz(max(cfg.z_min_m, gate_z_m - 0.4), cfg)
    band_hi = _z_to_iz(min(cfg.z_max_m - cfg.cell_m, gate_z_m + 0.4), cfg)
    direct_band = bev.direct[band_lo : band_hi + 1, :]
    col_direct = np.any(direct_band, axis=0) if direct_band.size else np.zeros(bev.nx, dtype=bool)
    # Direct returns at the gate band guard a stereo hole in the opening
    # before the start. In COMMITTING that band soon lies nearer than the
    # nearest visible ground (about 1.1 m), so it cannot be asked for there;
    # the in-FOV cells out to the remaining travel are still all checked.
    col_free = (
        (~col_occupied)
        & col_visible
        & (col_direct | committing)
        & (col_max_free_iz >= need_iz)
        & (free_frac_near >= cfg.column_min_free_frac)
    )
    lane_cells = bev.cells[z0 : z1 + 1, :]
    if lane_cells.size:
        col_valid_frac = (lane_cells == int(BevCell.FREE)).mean(axis=0).astype(np.float64)
    else:
        col_valid_frac = np.zeros(bev.nx, dtype=np.float64)

    runs_ix = _runs_from_mask(col_free, cfg)
    free_runs: list[tuple[float, float]] = [
        (float(_ix_to_x_left(a, cfg)), float(_ix_to_x_right(b, cfg))) for a, b in runs_ix
    ]

    def _lane_from_run(a: int, b: int) -> tuple[float, float, float, float, Optional[float], Optional[float]]:
        x_l = float(_ix_to_x_left(a, cfg))
        x_r = float(_ix_to_x_right(b, cfg))
        width = x_r - x_l
        center = 0.5 * (x_l + x_r)
        bearing = math.degrees(math.atan2(center, gate_z_m))
        rect = bev.cells[z0 : z1 + 1, a : b + 1]
        if rect.size:
            lane_frac = float((rect == int(BevCell.FREE)).mean())
        else:
            lane_frac = 0.0
        return width, x_l, x_r, center, bearing, lane_frac

    chosen: Optional[tuple[int, int]] = None
    chosen_metrics = None
    min_abs_c = None
    for a, b in runs_ix:
        width, x_l, x_r, center, bearing, lane_frac = _lane_from_run(a, b)
        if width + 1e-9 < cfg.min_clear_width_m:
            continue
        if lane_frac + 1e-12 < cfg.lane_min_valid_frac and cfg.lane_min_valid_frac >= 1.0:
            # Columns in the run are FREE by construction; cell fraction may
            # be < 1 because look-ahead cells behind the gate can be UNKNOWN
            # while the column is still FREE (evidence to the gate, no occupy).
            # OPEN uses column FREE, not a 1.0 cell fraction. Report the cell
            # fraction; do not reject on it when lane_min_valid_frac is the
            # column floor (1.0 of FREE columns).
            pass
        ac = abs(center)
        if min_abs_c is None or ac < min_abs_c:
            min_abs_c = ac
            chosen = (a, b)
            chosen_metrics = (width, x_l, x_r, center, bearing, lane_frac)

    widest = None
    widest_w = -1.0
    for a, b in runs_ix:
        width, x_l, x_r, center, bearing, lane_frac = _lane_from_run(a, b)
        if width > widest_w:
            widest_w = width
            widest = (width, x_l, x_r, center, bearing, lane_frac)

    if chosen_metrics is not None:
        width, x_l, x_r, center, bearing, lane_frac = chosen_metrics
        if abs(bearing) <= cfg.max_lane_bearing_deg:
            # A closed bar gate whose stiles alone reached depth: rails seen
            # across the lane in RGB make it CLOSED. In COMMITTING the check
            # runs on the frozen surveyed lane instead (analyze_gate_bev
            # rail_lane).
            rails = None if committing else detect_cross_gap_rails(bev, cfg, gate_z_m, x_l, x_r)
            railed = rails is not None and rails >= int(cfg.rail_min_count)
            # Welded wire is thinner than a rail. Only an OPEN candidate can
            # become CLOSED, and only when RGB was actually checked (rails is
            # a count, including 0). None means no RGB or out of view.
            meshed = False
            if not railed and not committing and rails is not None:
                meshed = detect_cross_gap_mesh(bev, cfg, gate_z_m, x_l, x_r) is True
            if railed:
                verdict, why = GateVerdict.CLOSED, "rails_across_gap"
            elif meshed:
                verdict, why = GateVerdict.CLOSED, "mesh_across_gap"
            else:
                verdict, why = GateVerdict.OPEN, "ok"
            return GateAnalysis(
                status=verdict,
                blocked_reason=why,
                gate_z_m=gate_z_m,
                barrier_score=barrier_score,
                barrier_x_min_m=barrier_x_min,
                barrier_x_max_m=barrier_x_max,
                clear_width_m=width,
                x_left_m=x_l,
                x_right_m=x_r,
                center_x_m=center,
                bearing_deg=bearing,
                free_runs=tuple(free_runs),
                look_ahead_z_m=z_far,
                lane_valid_frac=lane_frac,
                column_valid_frac=col_valid_frac,
                column_free=col_free,
                column_visible=col_visible,
                column_occupied=col_occupied,
                rail_count=rails,
            )
        display = chosen_metrics
        reason = "bearing"
        status = GateVerdict.PARTIAL
    elif widest is not None:
        display = widest
        width = display[0]
        if (
            barrier_score >= int(cfg.min_closed_score)
            and width < cfg.closed_max_gap_m
        ):
            status = GateVerdict.CLOSED
            reason = "closed"
        elif width + 1e-9 < cfg.min_clear_width_m:
            status = GateVerdict.PARTIAL
            reason = "too_narrow"
        else:
            status = GateVerdict.PARTIAL
            reason = "unknown_hole"
    else:
        # No FREE run at all.
        display = (0.0, None, None, None, None, None)
        if barrier_score >= int(cfg.min_closed_score):
            status = GateVerdict.CLOSED
            reason = "closed"
        else:
            status = GateVerdict.PARTIAL
            reason = "unknown_hole"

    width, x_l, x_r, center, bearing, lane_frac = display
    return GateAnalysis(
        status=status,
        blocked_reason=reason,
        gate_z_m=gate_z_m,
        barrier_score=barrier_score,
        barrier_x_min_m=barrier_x_min,
        barrier_x_max_m=barrier_x_max,
        clear_width_m=float(width or 0.0),
        x_left_m=x_l,
        x_right_m=x_r,
        center_x_m=center,
        bearing_deg=bearing,
        free_runs=tuple(free_runs),
        look_ahead_z_m=z_far,
        lane_valid_frac=lane_frac,
        column_valid_frac=col_valid_frac,
        column_free=col_free,
        column_visible=col_visible,
        column_occupied=col_occupied,
    )


class GapDebouncer:
    def __init__(self, cfg: GatePassConfig) -> None:
        self._cfg = cfg
        self.seen_closed: bool = False
        self.closed_ref: Optional[GateAnalysis] = None
        self.open_and_clear: bool = False
        self.open_streak: int = 0
        self.non_open_streak: int = 0
        self._closed_streak: int = 0
        self._last_frame_ts: Optional[float] = None
        self._open_centers: list[float] = []
        self._open_runs: list[tuple[float, float]] = []

    def reset(self) -> None:
        self.seen_closed = False
        self.closed_ref = None
        self.open_and_clear = False
        self.open_streak = 0
        self.non_open_streak = 0
        self._closed_streak = 0
        self._last_frame_ts = None
        self._open_centers = []
        self._open_runs = []

    def update(self, analysis: GateAnalysis, frame_ts: float, now: float) -> None:
        if not _finite(frame_ts) or not _finite(now):
            return
        if self._last_frame_ts is not None and frame_ts == self._last_frame_ts:
            return
        if (now - frame_ts) > self._cfg.fresh_frame_max_age_s:
            return
        self._last_frame_ts = float(frame_ts)
        if analysis.status is GateVerdict.CLOSED:
            self._closed_streak += 1
            if self._closed_streak >= self._cfg.closed_polls:
                self.seen_closed = True
                self.closed_ref = analysis
        else:
            self._closed_streak = 0
        if analysis.status is GateVerdict.OPEN and analysis.center_x_m is not None:
            self.open_streak += 1
            self.non_open_streak = 0
            self._open_centers.append(float(analysis.center_x_m))
            if analysis.x_left_m is not None and analysis.x_right_m is not None:
                self._open_runs.append((float(analysis.x_left_m), float(analysis.x_right_m)))
            else:
                self._open_runs = []
            if len(self._open_centers) > self._cfg.open_polls:
                self._open_centers = self._open_centers[-self._cfg.open_polls :]
            if len(self._open_runs) > self._cfg.open_polls:
                self._open_runs = self._open_runs[-self._cfg.open_polls :]
            if self.open_streak >= self._cfg.open_polls:
                mean_c = sum(self._open_centers) / len(self._open_centers)
                max_dev = max(abs(c - mean_c) for c in self._open_centers)
                center_stable = max_dev <= self._cfg.open_center_tolerance_m
                # On wide open farm gates (>= 2.0 m), edge flicker on an open
                # leaf can shift the run midpoint by ~0.18-0.25 m even when a
                # >= 1.80 m common corridor stays 100% continuously clear.
                wide_common_ok = False
                if (
                    not center_stable
                    and max_dev <= 0.30
                    and len(self._open_runs) == len(self._open_centers)
                    and all((r - l) >= 2.0 for l, r in self._open_runs)
                ):
                    common_w = min(r for _, r in self._open_runs) - max(l for l, _ in self._open_runs)
                    wide_common_ok = common_w >= max(1.80, self._cfg.min_clear_width_m + 0.55)
                self.open_and_clear = bool(center_stable or wide_common_ok)
            else:
                self.open_and_clear = False
        elif (
            analysis.status is GateVerdict.PARTIAL
            and self.open_streak > 0
            and self.non_open_streak < int(self._cfg.open_max_glitch_polls)
        ):
            # Single isolated PARTIAL speckle frame inside an OPEN streak:
            # pause without resetting open_streak, but never assert open_and_clear
            # on the glitch frame itself.
            self.non_open_streak += 1
            self.open_and_clear = False
        else:
            self.open_streak = 0
            self.non_open_streak += 1
            self.open_and_clear = False
            self._open_centers = []
            self._open_runs = []


@dataclass(frozen=True)
class StopTierDet:
    label: str
    range_m: Optional[float]


@dataclass(frozen=True)
class GatePassInput:
    now: float
    request: Optional[GatePassRequest]
    armed: bool
    rc_live: bool
    sticks_neutral: bool
    sticks_neutral_s: float
    phone_estop: bool
    other_mode_requested: bool
    charger_inhibit: bool
    pack_guard_block: bool
    depth_age_s: float
    frame_ts: Optional[float]
    analysis: Optional[GateAnalysis]
    vision_fresh: bool
    stop_tier: tuple[StopTierDet, ...]
    person_hold_active: bool
    heading_deg: Optional[float]
    heading_age_s: float
    heading_valid: bool
    yaw_rate_dps: Optional[float]
    left_mps: Optional[float]
    right_mps: Optional[float]
    wheel_age_s: float
    commanded_mps: float
    corridor_distance_m: Optional[float]
    in_calibration: bool
    # Phase 3: the latest gate_reposition.RepositionPlan for this frame, or
    # None. Read only when cfg.reposition_enabled; report-only either way.
    reposition: Optional[Any] = None


@dataclass(frozen=True)
class GatePassOutput:
    state: GatePassState
    drive: bool
    v_cmd: float
    yaw_cmd: float
    target_heading_deg: Optional[float]
    enter_gate_pass_mode: bool
    exit_to_manual: bool
    exit_reason: Optional[str]
    refused: Optional[str]
    status: dict


def _coerce_request(value: Any) -> Optional[GatePassRequest]:
    if value is None:
        return None
    if isinstance(value, GatePassRequest):
        return value
    try:
        return GatePassRequest(str(value))
    except ValueError:
        return None


# Refusal and gap codes in words, for the phone card, the API and the journal.
REFUSAL_TEXT = {
    "disarm": "not armed",
    "disabled": "gate pass is disabled in config",
    "rc_stale": "RC link stale",
    "stick": "sticks not at neutral (hold them still 0.5 s)",
    "phone_estop": "phone E-STOP latched",
    "charger": "charger connected",
    "pack_guard": "pack guard block (battery)",
    "depth_stale": "depth stale (no fresh gate analysis)",
    "vision_stale": "camera detections stale",
    "heading_stale": "heading stale",
    "odometry_stale": "wheel odometry stale",
    "person": "person stop hold active",
    "mode_change": "another mode is active",
    "busy": "a gate pass is already running",
    "not_confirm_open": "tap ALREADY OPEN first",
    "not_open": "gate not seen open and clear yet",
    "cancel_pending": "a cancel is pending",
    "go": "GO refused",
}

GAP_REASON_TEXT = {
    "closed": "gate closed",
    "rails_across_gap": "rails across the gap",
    "mesh_across_gap": "welded wire across the gap",
    "too_narrow": "too narrow",
    "unknown_hole": "depth hole in the lane",
    "bearing": "opening too far to the side",
    "ground_mismatch": "ground_mismatch (no ground plane)",
    "low_valid": "too little depth",
    "tilt": "robot tilted",
    "no_gate_plane": "no gate found",
    "too_far": "gate too far",
}


def describe_refusal(code: Optional[str], status: Optional[dict] = None) -> Optional[str]:
    """Words for a refusal code. GO refusals use the live go_block reason."""
    if code is None:
        return None
    if isinstance(status, dict) and code in ("go", "not_open", "go_blocked"):
        detail = status.get("refused_detail") if code == "go" else None
        detail = detail or status.get("go_block")
        if detail:
            return str(detail)
    return REFUSAL_TEXT.get(str(code), str(code))


def describe_gap(analysis: Optional["GateAnalysis"], cfg: GatePassConfig) -> str:
    if analysis is None:
        return "no gate analysis (depth stale)"
    status = analysis.status.value if isinstance(analysis.status, enum.Enum) else str(analysis.status)
    reason = str(analysis.blocked_reason)
    text = GAP_REASON_TEXT.get(reason, reason)
    if reason == "too_narrow":
        text = f"too narrow, {analysis.clear_width_m:.2f} m < {cfg.min_clear_width_m:.2f} m"
    return f"gate not open ({status}: {text})"


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, enum.Enum):
        return value.value
    if isinstance(value, (int, np.integer)):
        return int(value)
    if isinstance(value, (float, np.floating)):
        v = float(value)
        return v if math.isfinite(v) else None
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    return str(value)


# Exit reasons of SURVEY / AIM / COMMITTING in words (status "exit_detail"
# carries the numbers). Every SURVEY and AIM reason ends the pass with the
# wheels parked or pivoting in place: nothing has driven forward.
EXIT_REASON_TEXT = {
    "survey_too_few_frames": "too few depth frames in the parked survey",
    "survey_not_open": "gate not OPEN in 80% of the survey frames",
    "survey_inconsistent": "opening not steady over the survey (edges or distance jump)",
    "survey_no_rgb": "no RGB frame for the rail check in the survey",
    "survey_not_same_gate": "the surveyed opening is not the gate seen closed",
    "rails_across_gap": "rails across the gap (RGB)",
    "mesh_across_gap": "welded wire across the gap (RGB)",
    "bearing_too_large": "opening too far to the side to aim",
    "margin_too_small": "opening too narrow for the aim and heading budget",
    "commit_too_long": "commit distance over the cap",
    "robot_moved": "robot moved during the parked survey",
    "aim_wrong_way": "pivot turned the wrong way",
    "aim_runaway": "pivot turned past the target",
    "aim_creep": "pivot crept forward or back",
    "aim_no_progress": "pivot made no progress",
    "aim_timeout": "pivot took too long",
    "aim_not_settled": "robot still turning after the pivot",
    "aim_not_converged": "still off the opening after the re-survey",
    "resurvey_mismatch": "re-survey found a different opening",
    "yaw_not_settled": "robot still turning at the commit",
    "bev_stale": "no fresh gate frame for 0.3 s",
    "gap_lost": "depth quality lost for 0.5 s",
    "lane_blocked": "something in the lane (2 of 3 frames)",
    "heading_deviation": "heading drifted past the abort limit",
    "stall": "wheels did not reach speed",
    "collision": "sudden stop or reverse (collision)",
    "commit_timeout": "commit took too long",
}

_QUALITY_REASONS = ("low_valid", "tilt", "ground_mismatch")


@dataclass(frozen=True)
class SurveyFrame:
    """One fresh analysed frame taken while parked."""

    frame_ts: float
    status: GateVerdict
    reason: str
    x_left_m: Optional[float]
    x_right_m: Optional[float]
    gate_z_m: Optional[float]
    rail_count: Optional[int]

    @classmethod
    def from_analysis(cls, frame_ts: float, a: GateAnalysis) -> "SurveyFrame":
        return cls(
            frame_ts=float(frame_ts),
            status=a.status,
            reason=str(a.blocked_reason),
            x_left_m=None if a.x_left_m is None else float(a.x_left_m),
            x_right_m=None if a.x_right_m is None else float(a.x_right_m),
            gate_z_m=None if a.gate_z_m is None else float(a.gate_z_m),
            rail_count=getattr(a, "rail_count", None),
        )


@dataclass(frozen=True)
class SurveyResult:
    """The opening as surveyed (camera frame, medians of the OPEN frames)."""

    x_left_m: float
    x_right_m: float
    gate_z_m: float
    center_x_m: float
    bearing_deg: float
    width_m: float
    side_margin_m: float
    drift_m: float
    commit_d_m: float
    frames: int
    consistent: int


def survey_side_margin_m(width_m: float, gate_z_m: float, cfg: GatePassConfig) -> tuple[float, float]:
    """(margin per side, drift) for a lane width_m wide at gate_z_m (Grok 1).

    The robot aims at the lane centre within aim_deadband_deg and holds the
    commit heading within heading_abort_deg. The rear passes the gate plane
    after gate_z + camera_to_rear; drift = tan(sum) * that. Each side keeps
    width/2 - robot/2 - drift - survey_edge_tol_m.
    """
    drift = math.tan(math.radians(cfg.aim_deadband_deg + cfg.heading_abort_deg)) * (
        float(gate_z_m) + cfg.camera_to_rear_m
    )
    margin = 0.5 * float(width_m) - 0.5 * cfg.robot_width_m - drift - cfg.survey_edge_tol_m
    return margin, drift


def rotate_opening(
    x_left_m: float, x_right_m: float, gate_z_m: float, yaw_deg: float
) -> tuple[float, float, float]:
    """The posts (x_left, z) and (x_right, z) seen after a clockwise turn of
    yaw_deg in place: (x_left', x_right', mean z'). A turn right moves the
    opening left in the image. The camera's offset from the pivot centre
    (<= ~0.1 m at 20 deg) is inside resurvey_edge_tol_m."""
    psi = math.radians(float(yaw_deg))
    c, s = math.cos(psi), math.sin(psi)
    z = float(gate_z_m)
    xl = float(x_left_m) * c - z * s
    zl = float(x_left_m) * s + z * c
    xr = float(x_right_m) * c - z * s
    zr = float(x_right_m) * s + z * c
    return xl, xr, 0.5 * (zl + zr)


def evaluate_survey(
    frames: Sequence[SurveyFrame],
    cfg: GatePassConfig,
    closed_ref: Optional[GateAnalysis] = None,
    expect: Optional[tuple[float, float, float]] = None,
) -> tuple[Optional[SurveyResult], Optional[str], str]:
    """Judge a parked survey. (result, None, "") or (None, code, detail).

    The 80 % rule counts ALL frames of the window in the denominator: an
    OPEN subset is never picked. Missing RGB on an OPEN frame (with
    require_rgb_in_survey) makes that frame not count. closed_ref: the gate
    seen closed (WATCH); the opening must lie inside it. expect: the first
    survey rotated by the measured pivot (re-survey).
    """
    n = len(frames)
    if n < int(cfg.survey_min_frames):
        return None, "survey_too_few_frames", f"{n} frames, need {int(cfg.survey_min_frames)}"
    span = frames[-1].frame_ts - frames[0].frame_ts
    if span + 1e-9 < cfg.survey_min_span_s:
        return None, "survey_too_few_frames", f"frames span {span:.2f} s, need {cfg.survey_min_span_s:.2f} s"
    rail_min = int(cfg.rail_min_count)
    railed_frames = [
        f for f in frames
        if f.reason in ("rails_across_gap", "mesh_across_gap")
        or (f.rail_count is not None and f.rail_count >= rail_min)
    ]
    railed = len(railed_frames)
    if railed >= int(cfg.survey_rail_veto_frames):
        if railed_frames and all(f.reason == "mesh_across_gap" for f in railed_frames):
            return None, "mesh_across_gap", f"welded wire across the gap in {railed} of {n} frames"
        return None, "rails_across_gap", f"rails across the gap in {railed} of {n} frames"
    opens = [
        f for f in frames
        if f.status is GateVerdict.OPEN
        and f.x_left_m is not None and f.x_right_m is not None and f.gate_z_m is not None
    ]
    need = cfg.survey_consistent_frac * n - 1e-9
    pct = int(round(cfg.survey_consistent_frac * 100))
    if len(opens) < need:
        return None, "survey_not_open", f"OPEN in {len(opens)} of {n} frames, need {pct}%"
    med_l = float(np.median([f.x_left_m for f in opens]))
    med_r = float(np.median([f.x_right_m for f in opens]))
    med_z = float(np.median([f.gate_z_m for f in opens]))
    steady = [
        f for f in opens
        if abs(f.x_left_m - med_l) <= cfg.survey_edge_tol_m + 1e-9
        and abs(f.x_right_m - med_r) <= cfg.survey_edge_tol_m + 1e-9
        and abs(f.gate_z_m - med_z) <= cfg.survey_z_tol_m + 1e-9
    ]
    good = [f for f in steady if f.rail_count is not None] if cfg.require_rgb_in_survey else steady
    if len(good) < need:
        if len(steady) >= need:
            return None, "survey_no_rgb", f"RGB rail check on {len(good)} of {n} frames, need {pct}%"
        lefts = [f.x_left_m for f in opens]
        rights = [f.x_right_m for f in opens]
        zs = [f.gate_z_m for f in opens]
        return None, "survey_inconsistent", (
            f"steady in {len(steady)} of {n} frames, need {pct}% "
            f"(left {min(lefts):+.2f}..{max(lefts):+.2f} m, right {min(rights):+.2f}..{max(rights):+.2f} m, "
            f"gate {min(zs):.2f}..{max(zs):.2f} m)"
        )
    width = med_r - med_l
    center = 0.5 * (med_l + med_r)
    bearing = math.degrees(math.atan2(center, med_z))
    if closed_ref is not None:
        ok = (
            closed_ref.gate_z_m is not None
            and closed_ref.barrier_x_min_m is not None
            and closed_ref.barrier_x_max_m is not None
            and abs(med_z - float(closed_ref.gate_z_m)) <= cfg.same_gate_z_tolerance_m
            and med_l >= float(closed_ref.barrier_x_min_m) - cfg.cell_m
            and med_r <= float(closed_ref.barrier_x_max_m) + cfg.cell_m
        )
        if not ok:
            return None, "survey_not_same_gate", (
                f"opening {med_l:+.2f}..{med_r:+.2f} m at {med_z:.2f} m is not the closed gate"
            )
    if expect is not None:
        # Same opening: one lane inside the other within the tolerance. An
        # edge the FOV cut off in the first survey can come into view after
        # the pivot (the lane grows); a jump to another gap fails both ways.
        el, er, ez = expect
        tol = cfg.resurvey_edge_tol_m
        inside_new = med_l <= el + tol and med_r >= er - tol
        inside_old = el <= med_l + tol and er >= med_r - tol
        if not (inside_new or inside_old) or abs(med_z - ez) > cfg.same_gate_z_tolerance_m:
            return None, "resurvey_mismatch", (
                f"re-survey {med_l:+.2f}..{med_r:+.2f} m at {med_z:.2f} m, "
                f"expected {el:+.2f}..{er:+.2f} m at {ez:.2f} m"
            )
    if abs(bearing) > cfg.max_lane_bearing_deg:
        return None, "bearing_too_large", (
            f"bearing {bearing:+.1f} deg, limit {cfg.max_lane_bearing_deg:g} deg"
        )
    margin, drift = survey_side_margin_m(width, med_z, cfg)
    if margin + 1e-9 < cfg.survey_side_margin_m:
        return None, "margin_too_small", (
            f"lane {width:.2f} m at {med_z:.2f} m leaves {margin:.2f} m per side after "
            f"{drift:.2f} m drift and {cfg.survey_edge_tol_m:.2f} m edge tolerance; "
            f"need {cfg.survey_side_margin_m:.2f} m"
        )
    commit_d = med_z + cfg.camera_to_rear_m + cfg.clear_past_m
    if commit_d > cfg.max_commit_distance_m + 1e-9:
        return None, "commit_too_long", (
            f"commit {commit_d:.2f} m over the {cfg.max_commit_distance_m:.2f} m cap (gate at {med_z:.2f} m)"
        )
    return SurveyResult(
        x_left_m=med_l,
        x_right_m=med_r,
        gate_z_m=med_z,
        center_x_m=center,
        bearing_deg=bearing,
        width_m=width,
        side_margin_m=margin,
        drift_m=drift,
        commit_d_m=commit_d,
        frames=n,
        consistent=len(good),
    ), None, ""


class GatePassController:
    def __init__(self, cfg: GatePassConfig) -> None:
        self._cfg = cfg
        self._state = GatePassState.IDLE
        self._debouncer = GapDebouncer(cfg)
        self._exit_reason: Optional[str] = None
        # The exit reason with its numbers (survey refusals, AIM aborts).
        self._exit_detail: Optional[str] = None
        self._refused: Optional[str] = None
        # The refusal in words, and why GO would be refused right now (None
        # = GO would be taken). Both are for the phone card and the journal.
        self._refused_detail: Optional[str] = None
        self._go_block: Optional[str] = None
        self._last_now: Optional[float] = None
        self._reposition: Optional[Any] = None
        self._reset_session()

    @property
    def state(self) -> GatePassState:
        return self._state

    @property
    def gate_search_hint_m(self) -> Optional[float]:
        """analyze_gate_bev(track_gate_z_m=...).

        The re-survey after a pivot (and the pivot itself): the first
        survey's gate plane rotated by the measured yaw. A fence seen
        10-20 deg off square spreads over more BEV rows than the 20-cell
        acquisition floor allows; the tracked window (track_min_gate_score)
        is built for that. None everywhere else: the watch and the first
        survey use the acquisition window [gate_z_min_m, gate_z_max_m].
        """
        if self._state not in (GatePassState.SURVEY, GatePassState.AIM):
            return None
        return self._resurvey_hint_z

    @property
    def committed_remaining_m(self) -> Optional[float]:
        """Remaining commit travel for analyze_gate_bev(committed_distance_m=...).

        None outside COMMITTING. Never below one cell, so the look-ahead
        keeps covering the nose until COMPLETE.
        """
        if self._state is not GatePassState.COMMITTING:
            return None
        return max(self._cfg.cell_m, self._commit_d - self._travel_m)

    @property
    def commit_rail_lane(self) -> Optional[tuple[float, float, float]]:
        """analyze_gate_bev(rail_lane=...) in COMMITTING: the surveyed lane
        at the surveyed gate plane, nearer by the travel. None elsewhere or
        once the plane is behind the nearest BEV row."""
        if self._state is not GatePassState.COMMITTING or self._commit_survey is None:
            return None
        sv = self._commit_survey
        z = sv.gate_z_m - self._travel_m
        if z < self._cfg.z_min_m:
            return None
        return (sv.x_left_m, sv.x_right_m, z)

    @property
    def is_driving(self) -> bool:
        """The pass owns the motors (mode GATE_PASS): SURVEY, AIM, COMMITTING."""
        return self._state in (GatePassState.SURVEY, GatePassState.AIM, GatePassState.COMMITTING)

    def force_abort(self, reason: str) -> bool:
        """End a running pass or watch now (the caller's own abort, e.g. a
        controller-level exit that already left the mode). It can only stop:
        it never starts, drives or releases anything. Returns True when a
        pass or watch was ended. IDLE, COMPLETE and ABORTED are unchanged.
        """
        if self._state in (GatePassState.IDLE, GatePassState.COMPLETE, GatePassState.ABORTED):
            return False
        self._state = GatePassState.ABORTED
        self._exit_reason = str(reason)
        self._exit_detail = None
        self._target_heading = None
        return True

    def snapshot(self) -> dict:
        return {
            "state": self._state.value,
            "seen_closed": self._debouncer.seen_closed,
            "open_and_clear": self._debouncer.open_and_clear,
            "open_streak": self._debouncer.open_streak,
            "travel_m": self._travel_m,
            "commit_d": self._commit_d,
            "exit_reason": self._exit_reason,
            "exit_detail": self._exit_detail,
            "resurveys": self._resurveys,
        }

    def _reset_session(self) -> None:
        self._debouncer.reset()
        self._watch_since: Optional[float] = None
        self._confirm_since: Optional[float] = None
        self._person_clear_since: Optional[float] = None
        self._seen_heading: Optional[float] = None
        self._watch_dist_m: float = 0.0
        self._last_fresh_ts: Optional[float] = None
        self._last_frame_ts: Optional[float] = None
        # SURVEY
        self._survey_since: Optional[float] = None
        self._survey_heading: Optional[float] = None
        self._survey_frames: list[SurveyFrame] = []
        self._first_survey: Optional[SurveyResult] = None
        self._first_survey_heading: Optional[float] = None
        self._resurveys: int = 0
        self._last_survey: Optional[SurveyResult] = None
        self._resurvey_hint_z: Optional[float] = None
        # AIM
        self._aim_since: Optional[float] = None
        self._aim_h0: Optional[float] = None
        self._aim_bearing: float = 0.0
        self._aim_target: Optional[float] = None
        self._aim_best_err: Optional[float] = None
        self._aim_best_since: Optional[float] = None
        self._aim_settle_since: Optional[float] = None
        # COMMITTING
        self._commit_survey: Optional[SurveyResult] = None
        self._commit_pending_since: Optional[float] = None
        self._commit_since: Optional[float] = None
        self._target_heading: Optional[float] = None
        self._commit_d: float = 0.0
        self._travel_m: float = 0.0
        self._lane_left: Optional[float] = None
        self._lane_right: Optional[float] = None
        self._hold_since: Optional[float] = None
        self._lane_window: list[bool] = []
        self._rail_window: list[bool] = []
        self._stall_since: Optional[float] = None
        self._slow_since: Optional[float] = None
        self._prev_mean_mps: Optional[float] = None

    def _output(
        self,
        *,
        drive: bool,
        v_cmd: float,
        yaw_cmd: float,
        enter: bool = False,
        exit_to_manual: bool = False,
        analysis: Optional[GateAnalysis] = None,
    ) -> GatePassOutput:
        if not drive:
            v_cmd = 0.0
            yaw_cmd = 0.0
        v_cmd = float(_clamp(v_cmd, 0.0, self._cfg.creep_v_cmd))
        yaw_cmd = float(_clamp(yaw_cmd, -self._cfg.pivot_yaw_max, self._cfg.pivot_yaw_max))
        if not math.isfinite(v_cmd):
            v_cmd = 0.0
        if not math.isfinite(yaw_cmd):
            yaw_cmd = 0.0
        # The IMU heading hold runs only while COMMITTING drives forward: not
        # in SURVEY (parked), AIM (raw pivot), the capture wait or a quality
        # hold (v=0 must stay neutral, not pivot on the hold's correction).
        if self._state is GatePassState.COMMITTING and drive and v_cmd > 0.0:
            target = self._target_heading
        else:
            target = None
        gap_status = None
        if analysis is not None:
            st = analysis.status
            gap_status = st.value if isinstance(st, enum.Enum) else str(st)
        sv = self._last_survey
        status = {
            "state": self._state.value,
            "gap_status": gap_status,
            "clear_width_m": None if analysis is None else _json_safe(analysis.clear_width_m),
            "center_x_m": None if analysis is None else _json_safe(analysis.center_x_m),
            "gate_z_m": None if analysis is None else _json_safe(analysis.gate_z_m),
            "blocked_reason": None if analysis is None else analysis.blocked_reason,
            "lane_valid_frac": None if analysis is None else _json_safe(analysis.lane_valid_frac),
            "exit_reason": self._exit_reason,
            "exit_detail": self._exit_detail,
            "seen_closed": self._debouncer.seen_closed,
            "open_and_clear": self._debouncer.open_and_clear,
            "refused_detail": self._refused_detail if self._refused is not None else None,
            "go_block": self._go_block,
            "rail_count": None if analysis is None else _json_safe(getattr(analysis, "rail_count", None)),
            "survey_frames": len(self._survey_frames) if self._state is GatePassState.SURVEY else None,
            "resurveys": self._resurveys,
            "survey_width_m": None if sv is None else round(sv.width_m, 3),
            "survey_gate_z_m": None if sv is None else round(sv.gate_z_m, 3),
            "survey_bearing_deg": None if sv is None else round(sv.bearing_deg, 2),
            "survey_side_margin_m": None if sv is None else round(sv.side_margin_m, 3),
        }
        status.update(self._reposition_status())
        return GatePassOutput(
            state=self._state,
            drive=bool(drive),
            v_cmd=v_cmd,
            yaw_cmd=yaw_cmd,
            target_heading_deg=target,
            enter_gate_pass_mode=bool(enter),
            exit_to_manual=bool(exit_to_manual),
            exit_reason=self._exit_reason,
            refused=self._refused,
            status=status,
        )

    def _reposition_status(self) -> dict:
        """Phase 3 planner verdict, report-only. None when reposition_enabled
        is False or no plan came with the frame. Never read by a transition."""
        rep = self._reposition if self._cfg.reposition_enabled else None
        verdict = getattr(rep, "verdict", None)
        return {
            "reposition_verdict": None if verdict is None else _json_safe(verdict),
            "reposition_reason": None if rep is None else _json_safe(getattr(rep, "reason", None)),
            "reposition_lateral_m": None if rep is None else _json_safe(getattr(rep, "lateral_m", None)),
        }

    def _abort(
        self, reason: str, inp: GatePassInput, was_driving: bool, detail: Optional[str] = None
    ) -> GatePassOutput:
        self._state = GatePassState.ABORTED
        self._exit_reason = reason
        self._exit_detail = detail or EXIT_REASON_TEXT.get(reason)
        self._target_heading = None
        self._last_now = inp.now
        return self._output(
            drive=False, v_cmd=0.0, yaw_cmd=0.0, exit_to_manual=was_driving, analysis=inp.analysis
        )

    def _heading_stale(self, inp: GatePassInput) -> bool:
        if not inp.heading_valid or inp.heading_deg is None or not _finite(inp.heading_deg):
            return True
        return (not _finite(inp.heading_age_s)) or inp.heading_age_s > self._cfg.heading_stale_s

    def _wheels_stale(self, inp: GatePassInput) -> bool:
        if inp.left_mps is None or inp.right_mps is None:
            return True
        if not _finite(inp.left_mps) or not _finite(inp.right_mps):
            return True
        return (not _finite(inp.wheel_age_s)) or inp.wheel_age_s > self._cfg.odometry_max_age_s

    def _person_blocking(self, inp: GatePassInput) -> bool:
        if inp.person_hold_active:
            return True
        if not inp.vision_fresh:
            return True
        for det in inp.stop_tier:
            r = det.range_m
            if r is None or not _finite(r) or float(r) < self._cfg.person_clear_range_m:
                return True
        return False

    def _person_block_text(self, inp: GatePassInput) -> Optional[str]:
        """Why _person_blocking is True, in words; None when it is False."""
        if inp.person_hold_active:
            return "person stop hold active (0.8 m stop)"
        if not inp.vision_fresh:
            return "camera detections stale"
        rng = self._cfg.person_clear_range_m
        nearest: Optional[StopTierDet] = None
        for det in inp.stop_tier:
            r = det.range_m
            if r is None or not _finite(r):
                return f"person/animal in view ({det.label or 'object'}, range unknown)"
            if float(r) < rng and (nearest is None or float(r) < float(nearest.range_m)):
                nearest = det
        if nearest is not None:
            return f"person/animal within {rng:g} m ({nearest.label or 'object'} at {float(nearest.range_m):.1f} m)"
        return None

    def _go_block_reason(self, inp: GatePassInput) -> Optional[str]:
        """Why a GO on this tick would be refused, in words; None = taken.

        Same tests as the CONFIRM_OPEN GO branch (gap open and clear, person
        clear for person_clear_s, an analysis). Driving aborts on the GO tick
        are not refusals: they end the pass with their own exit reason.
        """
        parts: list[str] = []
        analysis = inp.analysis
        deb = self._debouncer
        if analysis is None:
            parts.append(describe_gap(None, self._cfg))
        elif not deb.open_and_clear:
            if analysis.status is not GateVerdict.OPEN:
                parts.append(describe_gap(analysis, self._cfg))
            elif deb.open_streak < self._cfg.open_polls:
                parts.append(f"gate OPEN, confirming {deb.open_streak}/{self._cfg.open_polls} frames")
            else:
                parts.append("opening not steady (centre moving)")
        person = self._person_block_text(inp)
        if person is not None:
            parts.append(person)
        elif self._person_clear_since is None or (
            inp.now - self._person_clear_since
        ) < self._cfg.person_clear_s:
            waited = 0.0 if self._person_clear_since is None else inp.now - self._person_clear_since
            parts.append(f"person/animal clear {waited:.1f} of {self._cfg.person_clear_s:g} s")
        return "; ".join(parts) if parts else None

    def _update_person_clear(self, inp: GatePassInput) -> bool:
        if self._person_blocking(inp):
            self._person_clear_since = None
            return False
        if self._person_clear_since is None:
            self._person_clear_since = inp.now
        return (inp.now - self._person_clear_since) >= self._cfg.person_clear_s

    def _start_refusal(self, inp: GatePassInput) -> Optional[str]:
        if not inp.armed:
            return "disarm"
        if not inp.rc_live:
            return "rc_stale"
        if (not inp.sticks_neutral) or (
            not _finite(inp.sticks_neutral_s)
            or inp.sticks_neutral_s < self._cfg.sticks_neutral_required_s
        ):
            return "stick"
        if inp.phone_estop:
            return "phone_estop"
        if inp.charger_inhibit:
            return "charger"
        if inp.pack_guard_block:
            return "pack_guard"
        if (not _finite(inp.depth_age_s)) or inp.depth_age_s > self._cfg.depth_stale_s:
            return "depth_stale"
        if inp.analysis is None:
            return "depth_stale"
        if not inp.vision_fresh:
            return "vision_stale"
        if self._heading_stale(inp):
            return "heading_stale"
        if self._wheels_stale(inp):
            return "odometry_stale"
        if inp.person_hold_active:
            return "person"
        if inp.in_calibration or inp.other_mode_requested:
            return "mode_change"
        return None

    def _watch_abort(self, inp: GatePassInput) -> Optional[str]:
        if inp.phone_estop:
            return "phone_estop"
        if not inp.armed:
            return "disarm"
        if not inp.rc_live:
            return "rc_stale"
        if not inp.sticks_neutral:
            return "stick"
        if inp.charger_inhibit:
            return "charger"
        if inp.pack_guard_block:
            return "pack_guard"
        if inp.other_mode_requested or inp.in_calibration:
            return "mode_change"
        req = _coerce_request(inp.request)
        if req is GatePassRequest.CANCEL:
            return "operator_cancel"
        return None

    def _driving_abort(self, inp: GatePassInput) -> Optional[str]:
        """Every gate of SURVEY, AIM and COMMITTING (Grok condition 4): the
        2.5 m person cone, unknown range, the person stop hold, stale
        vision / depth / heading / odometry, the 1.0 m corridor, sticks,
        cancel, disarm, phone E-STOP. Every abort zeroes v and yaw."""
        reason = self._watch_abort(inp)
        if reason:
            return reason
        if not inp.vision_fresh:
            return "vision_stale"
        if self._heading_stale(inp):
            return "heading_stale"
        if self._wheels_stale(inp):
            return "odometry_stale"
        if (not _finite(inp.depth_age_s)) or inp.depth_age_s > self._cfg.depth_stale_s:
            return "depth_stale"
        if inp.analysis is None:
            return "depth_stale"
        if self._person_blocking(inp):
            return "person"
        corr = inp.corridor_distance_m
        if corr is None or not _finite(corr):
            return "corridor_unmeasured"
        if float(corr) < self._cfg.corridor_abort_m:
            return "corridor_obstacle"
        return None

    def _maybe_fresh(self, inp: GatePassInput) -> bool:
        if inp.analysis is None or inp.frame_ts is None or not _finite(inp.frame_ts):
            return False
        if self._last_frame_ts is not None and inp.frame_ts == self._last_frame_ts:
            return False
        if (inp.now - inp.frame_ts) > self._cfg.fresh_frame_max_age_s:
            return False
        self._last_frame_ts = float(inp.frame_ts)
        self._last_fresh_ts = inp.now
        self._debouncer.update(inp.analysis, float(inp.frame_ts), inp.now)
        return True

    def _same_gate(self, analysis: GateAnalysis) -> bool:
        ref = self._debouncer.closed_ref
        if ref is None or analysis.gate_z_m is None or ref.gate_z_m is None:
            return False
        if abs(analysis.gate_z_m - ref.gate_z_m) > self._cfg.same_gate_z_tolerance_m:
            return False
        if analysis.x_left_m is None or analysis.x_right_m is None:
            return False
        if ref.barrier_x_min_m is None or ref.barrier_x_max_m is None:
            return False
        slack = self._cfg.cell_m
        if analysis.x_left_m < ref.barrier_x_min_m - slack:
            return False
        if analysis.x_right_m > ref.barrier_x_max_m + slack:
            return False
        return True

    def _integrate_watch_motion(self, inp: GatePassInput) -> Optional[str]:
        if self._wheels_stale(inp) or self._heading_stale(inp):
            return "odometry_stale" if self._wheels_stale(inp) else "heading_stale"
        dt = 0.0 if self._last_now is None else max(0.0, inp.now - self._last_now)
        mean = 0.5 * (float(inp.left_mps) + float(inp.right_mps))
        # Either direction counts: a robot rolled back toward the operator has moved too.
        self._watch_dist_m += abs(mean) * dt
        if self._seen_heading is not None:
            if abs(_heading_delta_deg(float(inp.heading_deg), self._seen_heading)) > self._cfg.moved_heading_deg:
                return "robot_moved"
        if self._watch_dist_m > self._cfg.moved_distance_m:
            return "robot_moved"
        return None

    # -- SURVEY ---------------------------------------------------------------

    def _enter_survey(self, inp: GatePassInput, analysis: Optional[GateAnalysis], *, first: bool) -> GatePassOutput:
        self._state = GatePassState.SURVEY
        self._survey_since = inp.now
        self._survey_heading = float(inp.heading_deg)
        self._survey_frames = []
        self._last_now = inp.now
        return self._output(drive=True, v_cmd=0.0, yaw_cmd=0.0, enter=first, analysis=analysis)

    def _tick_survey(self, inp: GatePassInput, fresh: bool) -> GatePassOutput:
        cfg = self._cfg
        mean = 0.5 * (float(inp.left_mps) + float(inp.right_mps))
        turned = _heading_delta_deg(float(inp.heading_deg), float(self._survey_heading))
        if abs(mean) > cfg.survey_max_wheel_mps or abs(turned) > cfg.moved_heading_deg:
            return self._abort(
                "robot_moved", inp, True,
                f"robot moved during the parked survey ({mean:+.2f} m/s, {turned:+.1f} deg)",
            )
        if fresh and inp.frame_ts is not None and float(inp.frame_ts) >= float(self._survey_since):
            self._survey_frames.append(SurveyFrame.from_analysis(float(inp.frame_ts), inp.analysis))
        elapsed = inp.now - float(self._survey_since)
        frames = self._survey_frames
        ready = (
            elapsed + 1e-9 >= cfg.survey_duration_s
            and len(frames) >= int(cfg.survey_min_frames)
            and (frames[-1].frame_ts - frames[0].frame_ts) + 1e-9 >= cfg.survey_min_span_s
        )
        if not ready and elapsed + 1e-9 < cfg.survey_max_s:
            self._last_now = inp.now
            return self._output(drive=True, v_cmd=0.0, yaw_cmd=0.0, analysis=inp.analysis)
        resurvey = self._first_survey is not None
        expect = None
        closed_ref = None
        if resurvey:
            fs = self._first_survey
            yaw = _heading_delta_deg(float(inp.heading_deg), float(self._first_survey_heading))
            expect = rotate_opening(fs.x_left_m, fs.x_right_m, fs.gate_z_m, yaw)
        else:
            closed_ref = self._debouncer.closed_ref
        result, code, detail = evaluate_survey(frames, cfg, closed_ref=closed_ref, expect=expect)
        if result is None:
            return self._abort(code, inp, True, f"{EXIT_REASON_TEXT.get(code, code)}: {detail}")
        self._last_survey = result
        if not resurvey:
            self._first_survey = result
            self._first_survey_heading = float(self._survey_heading)
        if abs(result.bearing_deg) <= cfg.aim_deadband_deg:
            return self._enter_commit(inp, result)
        if resurvey or self._resurveys >= int(cfg.max_resurveys):
            return self._abort(
                "aim_not_converged", inp, True,
                f"{EXIT_REASON_TEXT['aim_not_converged']}: bearing {result.bearing_deg:+.1f} deg, "
                f"deadband {cfg.aim_deadband_deg:g} deg",
            )
        return self._enter_aim(inp, result)

    # -- AIM ------------------------------------------------------------------

    def _pivot_yaw(self, err_deg: float) -> float:
        cfg = self._cfg
        span = max(1e-6, cfg.pivot_full_error_deg)
        mag = cfg.pivot_yaw_min + (cfg.pivot_yaw_max - cfg.pivot_yaw_min) * min(1.0, abs(err_deg) / span)
        return math.copysign(mag, err_deg)

    def _enter_aim(self, inp: GatePassInput, result: SurveyResult) -> GatePassOutput:
        self._state = GatePassState.AIM
        self._aim_since = inp.now
        self._aim_h0 = float(inp.heading_deg)
        self._aim_bearing = float(result.bearing_deg)
        self._aim_target = (self._aim_h0 + self._aim_bearing) % 360.0
        self._aim_best_err = abs(self._aim_bearing)
        self._aim_best_since = inp.now
        self._aim_settle_since = None
        self._resurvey_hint_z = result.gate_z_m
        self._last_now = inp.now
        return self._output(
            drive=True, v_cmd=0.0, yaw_cmd=self._pivot_yaw(self._aim_bearing), analysis=inp.analysis
        )

    def _tick_aim(self, inp: GatePassInput, fresh: bool) -> GatePassOutput:
        cfg = self._cfg
        now = inp.now
        if self._last_fresh_ts is None or (now - self._last_fresh_ts) > cfg.fresh_bev_abort_s:
            return self._abort("bev_stale", inp, True)
        if (now - float(self._aim_since)) > cfg.aim_timeout_s:
            return self._abort("aim_timeout", inp, True)
        mean = 0.5 * (float(inp.left_mps) + float(inp.right_mps))
        if abs(mean) > cfg.aim_max_wheel_mps:
            return self._abort(
                "aim_creep", inp, True, f"{EXIT_REASON_TEXT['aim_creep']} ({mean:+.2f} m/s)"
            )
        heading = float(inp.heading_deg)
        turned = _heading_delta_deg(heading, float(self._aim_h0))
        fs = self._first_survey
        self._resurvey_hint_z = rotate_opening(fs.x_left_m, fs.x_right_m, fs.gate_z_m, turned)[2]
        sgn = 1.0 if self._aim_bearing >= 0.0 else -1.0
        if sgn * turned < -cfg.aim_wrong_way_deg:
            return self._abort(
                "aim_wrong_way", inp, True,
                f"{EXIT_REASON_TEXT['aim_wrong_way']} ({turned:+.1f} deg for {self._aim_bearing:+.1f} deg)",
            )
        if abs(turned) > abs(self._aim_bearing) + cfg.aim_overshoot_margin_deg:
            return self._abort(
                "aim_runaway", inp, True,
                f"{EXIT_REASON_TEXT['aim_runaway']} ({turned:+.1f} deg for {self._aim_bearing:+.1f} deg)",
            )
        err = _heading_delta_deg(float(self._aim_target), heading)
        if self._aim_settle_since is None:
            if abs(err) <= cfg.aim_stop_deg or sgn * err < 0.0:
                self._aim_settle_since = now
            else:
                if abs(err) < float(self._aim_best_err) - 1.0:
                    self._aim_best_err = abs(err)
                    self._aim_best_since = now
                elif (now - float(self._aim_best_since)) > cfg.aim_progress_s:
                    return self._abort(
                        "aim_no_progress", inp, True,
                        f"{EXIT_REASON_TEXT['aim_no_progress']} ({err:+.1f} deg left)",
                    )
                self._last_now = now
                return self._output(drive=True, v_cmd=0.0, yaw_cmd=self._pivot_yaw(err), analysis=inp.analysis)
        # Pivot done: neutral until the yaw rate settles, then re-survey.
        yr = inp.yaw_rate_dps
        if yr is not None and _finite(yr) and abs(float(yr)) <= cfg.aim_settle_dps:
            self._resurveys += 1
            return self._enter_survey(inp, inp.analysis, first=False)
        if (now - float(self._aim_settle_since)) > cfg.aim_settle_s:
            return self._abort("aim_not_settled", inp, True)
        self._last_now = now
        return self._output(drive=True, v_cmd=0.0, yaw_cmd=0.0, analysis=inp.analysis)

    # -- COMMITTING -------------------------------------------------------------

    def _enter_commit(self, inp: GatePassInput, result: SurveyResult) -> GatePassOutput:
        cfg = self._cfg
        self._state = GatePassState.COMMITTING
        self._commit_survey = result
        self._commit_d = float(result.commit_d_m)
        self._travel_m = 0.0
        self._commit_pending_since = inp.now
        self._commit_since = None
        self._target_heading = None
        half_corridor = 0.5 * cfg.robot_width_m + result.drift_m + 0.25
        self._lane_left = max(result.x_left_m, -half_corridor)
        self._lane_right = min(result.x_right_m, half_corridor)
        self._hold_since = None
        self._lane_window = []
        self._rail_window = []
        self._stall_since = None
        self._slow_since = None
        self._prev_mean_mps = None
        self._last_now = inp.now
        return self._tick_commit(inp, fresh=False)

    def _commit_motion_abort(self, inp: GatePassInput) -> Optional[str]:
        cfg = self._cfg
        left = float(inp.left_mps)
        right = float(inp.right_mps)
        mean = 0.5 * (left + right)
        rev = -abs(cfg.collision_reverse_mps)
        if left < rev or right < rev or mean < rev:
            return "collision"
        moving = cfg.collision_moving_ratio * cfg.commit_speed_mps
        dropped = cfg.collision_drop_ratio * cfg.commit_speed_mps
        if self._prev_mean_mps is not None and self._prev_mean_mps >= moving and mean <= dropped:
            return "collision"
        self._prev_mean_mps = mean
        thr = cfg.stall_speed_mps
        if mean >= thr:
            self._stall_since = None
            self._slow_since = None
            return None
        # Grok condition 6: the timer starts when the commanded speed crosses
        # the threshold (the slew ramp is not a stall); the wheels then have
        # stall_window_s to cross it too.
        cmd = float(inp.commanded_mps) if _finite(inp.commanded_mps) else 0.0
        if cmd >= thr:
            if self._stall_since is None:
                self._stall_since = inp.now
            elif (inp.now - self._stall_since) >= cfg.stall_window_s:
                return "stall"
        else:
            self._stall_since = None
        # Backstop when no commanded speed comes in: slow for too long.
        if self._slow_since is None:
            self._slow_since = inp.now
        elif (inp.now - self._slow_since) >= cfg.commit_slow_max_s:
            return "stall"
        return None

    def _commit_lane_blocked(self, analysis: GateAnalysis) -> bool:
        """The frozen lane has an OCCUPIED column, or a visible column that is
        not FREE (an in-lane UNKNOWN hole) on this frame."""
        if self._lane_left is None or self._lane_right is None:
            return False
        if analysis.column_free is None or analysis.column_visible is None:
            return True
        n = min(analysis.column_free.size, analysis.column_visible.size)
        for ix in range(n):
            x_l = _ix_to_x_left(ix, self._cfg)
            x_r = _ix_to_x_right(ix, self._cfg)
            if x_r <= self._lane_left or x_l >= self._lane_right:
                continue
            # An explicitly OCCUPIED obstacle inside our swept corridor MUST
            # abort even after z_vis shrinks below _lane_left/_lane_right.
            if (
                analysis.column_occupied is not None
                and ix < analysis.column_occupied.size
                and bool(analysis.column_occupied[ix])
            ):
                return True
            if not bool(analysis.column_visible[ix]):
                continue
            if not bool(analysis.column_free[ix]):
                return True
        return False

    def _tick_commit(self, inp: GatePassInput, fresh: bool) -> GatePassOutput:
        cfg = self._cfg
        now = inp.now
        analysis = inp.analysis
        if self._last_fresh_ts is None or (now - self._last_fresh_ts) > cfg.fresh_bev_abort_s:
            return self._abort("bev_stale", inp, True)
        if self._target_heading is None:
            # Capture the commit heading once, with the robot not turning.
            yr = inp.yaw_rate_dps
            if yr is not None and _finite(yr) and abs(float(yr)) <= cfg.commit_capture_max_yaw_rate_dps:
                self._target_heading = float(inp.heading_deg)
                self._commit_since = now
            else:
                if (now - float(self._commit_pending_since)) > cfg.commit_settle_timeout_s:
                    return self._abort("yaw_not_settled", inp, True)
                self._last_now = now
                return self._output(drive=True, v_cmd=0.0, yaw_cmd=0.0, analysis=analysis)
        dev = _heading_delta_deg(float(inp.heading_deg), float(self._target_heading))
        if abs(dev) > cfg.heading_abort_deg:
            return self._abort(
                "heading_deviation", inp, True,
                f"{EXIT_REASON_TEXT['heading_deviation']} ({dev:+.1f} deg, limit {cfg.heading_abort_deg:g})",
            )
        dt = 0.0 if self._last_now is None else max(0.0, now - self._last_now)
        mean = 0.5 * (float(inp.left_mps) + float(inp.right_mps))
        if mean > 0.0:
            self._travel_m += mean * dt
        timeout = min(
            cfg.commit_timeout_max_s,
            (self._commit_d / max(1e-6, cfg.commit_speed_mps)) * 1.5 + 2.0,
        )
        if self._commit_since is not None and (now - self._commit_since) > timeout:
            return self._abort("commit_timeout", inp, True)
        # Distance reached: stop now. Checked before the lane, because at
        # zero remaining travel the caller's analysis has no lane left.
        if self._travel_m >= self._commit_d:
            self._state = GatePassState.COMPLETE
            self._exit_reason = "complete"
            self._exit_detail = None
            self._last_now = now
            return self._output(
                drive=False, v_cmd=0.0, yaw_cmd=0.0, exit_to_manual=True, analysis=analysis
            )
        if fresh and analysis is not None:
            if analysis.status is GateVerdict.UNKNOWN and analysis.blocked_reason in _QUALITY_REASONS:
                if self._hold_since is None:
                    self._hold_since = now
            else:
                self._hold_since = None
                m = int(cfg.commit_block_m)
                self._lane_window = (self._lane_window + [self._commit_lane_blocked(analysis)])[-m:]
                rails = getattr(analysis, "rail_count", None)
                self._rail_window = (
                    self._rail_window + [rails is not None and rails >= int(cfg.rail_min_count)]
                )[-m:]
                n_lane = sum(self._lane_window)
                n_rail = sum(self._rail_window)
                if n_lane >= int(cfg.commit_block_n):
                    return self._abort(
                        "lane_blocked", inp, True,
                        f"{EXIT_REASON_TEXT['lane_blocked']}: {n_lane} of the last {len(self._lane_window)}",
                    )
                if n_rail >= int(cfg.commit_block_n):
                    return self._abort(
                        "rails_across_gap", inp, True,
                        f"rails across the gap in {n_rail} of the last {len(self._rail_window)} frames",
                    )
        if self._hold_since is not None:
            held = now - self._hold_since
            if held >= cfg.quality_hold_abort_s:
                return self._abort(
                    "gap_lost", inp, True,
                    f"{EXIT_REASON_TEXT['gap_lost']} ({analysis.blocked_reason if analysis else 'none'}, {held:.2f} s)",
                )
            # Neutral while the depth quality is back: no stall, no collision
            # (the stop is commanded) and the next motion check starts fresh.
            self._stall_since = None
            self._slow_since = None
            self._prev_mean_mps = None
            self._last_now = now
            return self._output(drive=True, v_cmd=0.0, yaw_cmd=0.0, analysis=analysis)
        motion = self._commit_motion_abort(inp)
        if motion:
            return self._abort(motion, inp, True)
        self._last_now = now
        return self._output(drive=True, v_cmd=cfg.creep_v_cmd, yaw_cmd=0.0, analysis=analysis)

    # -- tick -----------------------------------------------------------------

    def update(self, inp: GatePassInput) -> GatePassOutput:
        self._refused = None
        self._refused_detail = None
        self._go_block = None
        if self._state is not GatePassState.ABORTED:
            self._exit_reason = None
            self._exit_detail = None
        self._reposition = getattr(inp, "reposition", None) if self._cfg.reposition_enabled else None
        req = _coerce_request(inp.request)

        if self._state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            prev_reason = self._exit_reason if self._state is GatePassState.ABORTED else "complete"
            prev_detail = self._exit_detail if self._state is GatePassState.ABORTED else None
            self._state = GatePassState.IDLE
            self._reset_session()
            self._exit_reason = prev_reason
            self._exit_detail = prev_detail
            # Fall through as IDLE; a new request on this tick is allowed.

        if self._state is GatePassState.IDLE:
            if req is GatePassRequest.GO:
                self._refused = "go"
                self._refused_detail = "no gate pass running: tap ALREADY OPEN first"
            elif req in (GatePassRequest.WATCH, GatePassRequest.ALREADY_OPEN):
                refusal = self._start_refusal(inp)
                if refusal is not None:
                    self._refused = refusal
                    self._refused_detail = describe_refusal(refusal)
                else:
                    self._reset_session()
                    self._last_survey = None
                    self._watch_since = inp.now
                    self._seen_heading = float(inp.heading_deg) if inp.heading_deg is not None else None
                    self._maybe_fresh(inp)
                    if req is GatePassRequest.WATCH:
                        self._state = GatePassState.WATCHING_CLOSED
                    else:
                        self._state = GatePassState.CONFIRM_OPEN
                        self._confirm_since = inp.now
            self._last_now = inp.now
            return self._output(drive=False, v_cmd=0.0, yaw_cmd=0.0, analysis=inp.analysis)

        # Non-IDLE: abort beats GO. Check operator/global aborts first.
        was_driving = self.is_driving
        abort = self._driving_abort(inp) if was_driving else self._watch_abort(inp)
        if abort:
            return self._abort(abort, inp, was_driving)

        fresh = self._maybe_fresh(inp)
        analysis = inp.analysis
        person_clear = self._update_person_clear(inp)
        if req is GatePassRequest.GO and self._state is not GatePassState.CONFIRM_OPEN:
            self._refused = "go"  # GO is not a start request (5.3 item 4)
            self._refused_detail = f"GO is only for ALREADY OPEN (now {self._state.value})"
        if self._state in (GatePassState.CONFIRM_OPEN, GatePassState.WATCHING_OPEN):
            self._go_block = self._go_block_reason(inp)

        if self._state in (GatePassState.WATCHING_CLOSED, GatePassState.WATCHING_OPEN):
            if self._watch_since is not None and (inp.now - self._watch_since) > self._cfg.watch_timeout_s:
                return self._abort("watch_timeout", inp, False)
            moved = self._integrate_watch_motion(inp)
            if moved:
                return self._abort(moved, inp, False)
            if self._state is GatePassState.WATCHING_CLOSED:
                if self._debouncer.seen_closed:
                    self._state = GatePassState.WATCHING_OPEN
            elif (
                self._debouncer.open_and_clear
                and analysis is not None
                and self._same_gate(analysis)
                and person_clear
                # The pass takes the motors on the start tick, so every
                # driving gate must already hold; else keep waiting.
                and self._driving_abort(inp) is None
            ):
                return self._enter_survey(inp, analysis, first=True)
            self._last_now = inp.now
            return self._output(drive=False, v_cmd=0.0, yaw_cmd=0.0, analysis=analysis)

        if self._state is GatePassState.CONFIRM_OPEN:
            if self._confirm_since is not None and (inp.now - self._confirm_since) > self._cfg.confirm_window_s:
                return self._abort("confirm_timeout", inp, False)
            if req is GatePassRequest.GO:
                if self._debouncer.open_and_clear and person_clear and analysis is not None:
                    # Abort beats GO: a driving gate failing on the GO tick ends the pass.
                    blocked = self._driving_abort(inp)
                    if blocked:
                        return self._abort(blocked, inp, False)
                    return self._enter_survey(inp, analysis, first=True)
                self._refused = "go"
                self._refused_detail = self._go_block or "gate not open and clear"
            self._last_now = inp.now
            return self._output(drive=False, v_cmd=0.0, yaw_cmd=0.0, analysis=analysis)

        if self._state is GatePassState.SURVEY:
            return self._tick_survey(inp, fresh)
        if self._state is GatePassState.AIM:
            return self._tick_aim(inp, fresh)
        if self._state is GatePassState.COMMITTING:
            return self._tick_commit(inp, fresh)

        self._last_now = inp.now
        return self._output(drive=False, v_cmd=0.0, yaw_cmd=0.0, analysis=analysis)


# Names kept for the original contract aliases.
GapStatus = GateVerdict
GapAnalysis = GateAnalysis
GatePassInputs = GatePassInput
GatePassStateMachine = GatePassController
