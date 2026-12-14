"""Closed-loop plant, OAK-D stereo failures, and the full gate-pass suite."""

from __future__ import annotations

import numpy as np

from pi_app.control.controller import Controller
from pi_app.control.gate_pass import (
    GateVerdict,
    analyze_gate_bev,
    build_bev,
    camera_pose_with_pitch_deg,
)
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.control.waypoint_nav import mix_to_bytes
from tools.sim_closed_loop import (
    CAMERA_HEIGHT_M,
    CAMERA_TO_REAR_M,
    CLEAR_PAST_MIN_M,
    DT,
    FX,
    H,
    K,
    LAUNCH_S,
    MAST_M,
    MOTOR_DEADBAND_BYTE,
    W,
    WHEEL_GROUND_SCALE,
    WIDTH_M,
    Box,
    OakStereoRenderer,
    Scenario,
    WallePlant,
    _cfg,
    _deadband_off,
    _make_world,
    _slew_pair,
    default_scenarios,
    prism_clearance,
    run_suite,
)


def test_chassis_geometry_matches_the_tape():
    assert WIDTH_M == 0.848
    assert CAMERA_TO_REAR_M == 1.13
    assert CAMERA_HEIGHT_M == 0.489
    assert MAST_M == 1.50
    assert WHEEL_GROUND_SCALE == 0.815
    assert FX == 456.89
    assert abs(K[2] - 334.95) < 1e-6
    cfg = _cfg()
    assert cfg.robot_width_m == WIDTH_M
    assert cfg.camera_to_rear_m == CAMERA_TO_REAR_M
    assert cfg.obstacle_max_height_m == MAST_M
    assert cfg.require_rgb_in_survey is True
    assert len(default_scenarios()) >= 12


def test_vesc_deadband_and_slew_match_the_controller():
    assert _deadband_off(CENTER_OUTPUT_VALUE + 11) == 0.0
    assert _deadband_off(CENTER_OUTPUT_VALUE + MOTOR_DEADBAND_BYTE) == float(MOTOR_DEADBAND_BYTE)
    assert _deadband_off(CENTER_OUTPUT_VALUE - 11) == 0.0
    left, right = mix_to_bytes(0.05, 0.0, deadband_byte=MOTOR_DEADBAND_BYTE)
    assert abs(left - CENTER_OUTPUT_VALUE) >= MOTOR_DEADBAND_BYTE
    assert abs(right - CENTER_OUTPUT_VALUE) >= MOTOR_DEADBAND_BYTE
    # A small step uses the real slew helper, accel while leaving neutral.
    out_l, out_r = _slew_pair(126, 126, 160, 150, DT)
    expect_l = Controller._slew_toward_target(126, 160, 140.0 * DT, 220.0 * DT)
    expect_r = Controller._slew_toward_target(126, 150, 140.0 * DT, 220.0 * DT)
    assert (out_l, out_r) == (expect_l, expect_r)
    assert out_l < 160  # did not jump the whole way


def test_launch_kick_is_capped_and_lasts_a_fifth_of_a_second():
    plant = WallePlant(launch_pitch_deg=9.0, launch_yaw_deg=-9.0, seed=1)
    assert plant.launch_pitch_deg == 3.5
    assert plant.launch_yaw_deg == -3.0
    assert LAUNCH_S == 0.20
    plant._launched = True
    plant.moving_s = 0.10
    plant.v = 0.3
    # Mid-kick is the peak of the sine pulse, still inside the cap.
    assert abs(plant._pitch()) <= 3.5 + 1e-6


def test_closed_pipe_is_open_on_depth_and_closed_on_rgb():
    sc = Scenario("closed", "closed", seed=3, closed_gate=True)
    cfg = _cfg()
    plant = WallePlant(seed=3)
    world = _make_world(sc)
    pose = camera_pose_with_pitch_deg(0.0, cfg)
    depth, rgb, stats = OakStereoRenderer(rail_dropout=0.93, seed=3).render(
        plant, world.depth_boxes(set()), pose, 0.0,
    )
    assert depth.shape == (H, W) and depth.dtype == np.uint16
    assert rgb.shape == (H, W, 3) and rgb.dtype == np.uint8
    assert stats["rail_pixels"] > 1000
    assert stats["rail_dropout_frac"] >= 0.90
    assert stats["stile_pixels"] > 100
    bev = build_bev(depth, K, pose, cfg, rgb_frame=rgb)
    analysis = analyze_gate_bev(bev, cfg)
    bare = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=None), cfg)
    assert bare.status is GateVerdict.OPEN
    assert analysis.status is GateVerdict.CLOSED
    assert analysis.blocked_reason == "rails_across_gap"
    assert analysis.rail_count is not None and analysis.rail_count >= 2


def test_far_pasture_keeps_valid_frac_above_low_valid():
    sc = Scenario("far", "far", seed=2)
    cfg = _cfg()
    plant = WallePlant(seed=2)
    pose = camera_pose_with_pitch_deg(0.0, cfg)
    depth, rgb, stats = OakStereoRenderer(seed=2).render(
        plant, _make_world(sc).depth_boxes(set()), pose, 0.0,
    )
    assert stats["far_pixels"] > 500
    assert int((depth > 10000).sum()) > 500  # 10-30 m pasture, not a hole
    bev = build_bev(depth, K, pose, cfg, rgb_frame=rgb)
    analysis = analyze_gate_bev(bev, cfg)
    assert bev.valid_frac >= cfg.min_valid_frac
    assert analysis.blocked_reason != "low_valid"
    assert analysis.status is GateVerdict.OPEN


def test_branch_at_1_35_m_occupies_the_lane():
    sc = Scenario("branch", "branch", seed=8)
    cfg = _cfg()
    plant = WallePlant(seed=8)
    pose = camera_pose_with_pitch_deg(0.0, cfg)
    depth, rgb, _stats = OakStereoRenderer(seed=8).render(
        plant, _make_world(sc).depth_boxes(set()), pose, 0.0,
    )
    analysis = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=rgb), cfg)
    assert analysis.status is not GateVerdict.OPEN


def test_swept_prism_flags_contact_and_overhead_clearance():
    plant = WallePlant(seed=0)
    # Parked on a post: the mast prism intersects it.
    plant.z = 2.8
    post = Box(-0.05, 0.05, 0.0, 1.2, 2.78, 2.82, "solid", "post")
    hit = prism_clearance(plant, [post], [])
    assert hit.collision
    assert min(hit.left_cm, hit.right_cm) <= 0.0

    plant.z = 0.0
    branch = Box(-0.4, 0.4, 1.35, 1.42, -0.2, 0.2, "solid", "branch")
    over = prism_clearance(plant, [branch], [])
    assert over.collision
    assert over.overhead_cm < 0.0
    # 1.35 m branch under a 1.50 m mast is 15 cm of penetration.
    assert abs(over.overhead_cm - (1.35 - MAST_M) * 100.0) < 2.0

    # A gate post 1.4 m to the side is a positive clearance, not a hit.
    plant.z = 0.0
    side = Box(1.4, 1.44, 0.0, 1.4, 2.78, 2.82, "solid", "post_r")
    clear = prism_clearance(plant, [side], [])
    assert not clear.collision
    assert clear.right_cm > 50.0


def test_asymmetric_slip_yaws_and_the_hold_is_in_the_plant():
    straight = WallePlant(slip_left=0.0, slip_right=0.0, seed=1)
    slipped = WallePlant(slip_left=0.0, slip_right=0.12, seed=1)
    for plant in (straight, slipped):
        plant.actuator(0.30, 0.0, None, DT)
        # First command snaps, then the wheels come up.
        for _ in range(8):
            plant.step(DT)
    assert straight.v > 0.2
    assert abs(straight.heading_deg) < 1.0 or abs(straight.heading_deg - 360) < 1.0
    # More slip on the right slows that side, so the body yaws.
    assert abs(slipped.heading_deg) > abs(straight.heading_deg)


def test_suite_passes_with_no_collisions_and_no_false_opens():
    results = run_suite(default_scenarios())
    failed = [r for r in results if not r.passed]
    assert not failed, "; ".join(f"{r.name}: {r.detail}" for r in failed)
    assert all(not r.collision for r in results)
    assert sum(r.false_opens for r in results) == 0
    completes = [r for r in results if r.state == "COMPLETE"]
    assert len(completes) >= 6
    assert all(r.clear_past_m >= CLEAR_PAST_MIN_M for r in completes)
    by_name = {r.name: r for r in results}
    assert by_name["swing_leaf_mid_commit"].exit_reason in ("lane_blocked", "rails_across_gap")
    assert by_name["swing_leaf_mid_commit"].clear_past_m < 0.5
    assert by_name["near_animal_1_8m"].exit_reason == "person"
    assert by_name["pasture_dog_6m"].state == "COMPLETE"
    assert by_name["overhead_branch_1_35m"].state == "ABORTED"
    assert by_name["dual_opening_1557"].state == "ABORTED"
    assert by_name["closed_pipe_rgb_veto"].false_opens == 0
    assert by_name["closed_pipe_rgb_veto"].depth_would_open
    assert by_name["closed_pipe_rgb_veto"].saw_rails
    assert by_name["far_open_pasture"].low_valid_frames == 0
    assert by_name["open_pipe_offset_aim"].aimed
