"""Local detour planner and the unseen-gate / detour simulator.

Unit checks are pure grids. The closed-loop detour scenarios and the
18-cell gate matrix call the same entry points as
``python3 tools/sim_generalize_and_detour.py --suite``.
"""

from __future__ import annotations

import numpy as np
import pytest

from pi_app.control.local_detour import (
    MAST_CLEARANCE_M,
    ROBOT_WIDTH_M,
    SIDE_MARGIN_M,
    DetourCell,
    DetourVerdict,
    LocalDetourConfig,
    LocalDetourPlanner,
    make_grid,
    make_heights,
    stamp_rect,
)
from tools.sim_generalize_and_detour import (
    GATE_STYLES,
    LEAF_STATES,
    run_detour_suite,
    run_suite,
)


def _planner(cfg=None) -> LocalDetourPlanner:
    return LocalDetourPlanner(cfg or LocalDetourConfig())


def _free(cfg=None):
    cfg = cfg or LocalDetourConfig()
    return cfg, make_grid(cfg, DetourCell.FREE), make_heights(cfg)


def test_mast_clearance_cannot_be_lowered():
    with pytest.raises(ValueError, match="1.50"):
        LocalDetourConfig(obstacle_max_height_m=1.40)
    cfg = LocalDetourConfig()
    assert cfg.obstacle_max_height_m == MAST_CLEARANCE_M == 1.50
    assert cfg.robot_width_m == ROBOT_WIDTH_M == 0.848
    assert cfg.side_margin_m == SIDE_MARGIN_M == 0.20
    assert cfg.swept_width_m == pytest.approx(1.248, abs=1e-9)
    assert cfg.swept_width_m == pytest.approx(1.25, abs=0.01)
    assert cfg.max_lateral_offset_m == 1.5
    assert cfg.z_min_m == 0.5 and cfg.z_max_m == 6.0
    assert cfg.x_min_m == -2.5 and cfg.x_max_m == 2.5
    assert cfg.cell_m == 0.05


def test_straight_clear_on_an_empty_yard():
    cfg, cells, heights = _free()
    plan = _planner(cfg).plan(cells, heights_m=heights, detour_allowed=True)
    assert plan.verdict is DetourVerdict.STRAIGHT_CLEAR
    assert plan.lateral_offset_m == 0.0
    assert plan.target_heading_offset_deg == 0.0
    assert plan.waypoints_local
    assert all(abs(x) < 1e-6 for x, _z in plan.waypoints_local)
    assert plan.waypoints_local[-1][1] == pytest.approx(cfg.z_max_m)
    assert plan.min_clearance_m > 0.5
    assert plan.reason == "centerline_clear"


def test_bale_detours_inside_the_corridor_and_returns():
    cfg, cells, heights = _free()
    stamp_rect(
        cells, cfg, x_m=0.0, z_m=3.0, width_m=0.70, depth_m=0.70,
        height_m=0.85, heights_m=heights,
    )
    plan = _planner(cfg).plan(cells, heights_m=heights)
    assert plan.verdict in (DetourVerdict.DETOUR_LEFT, DetourVerdict.DETOUR_RIGHT)
    assert abs(plan.lateral_offset_m) <= 1.5 + 1e-6
    assert abs(plan.lateral_offset_m) >= 0.9
    assert plan.min_clearance_m > 0.0
    xs = [x for x, _z in plan.waypoints_local]
    zs = [z for _x, z in plan.waypoints_local]
    assert max(abs(x) for x in xs) <= 1.5 + 1e-6
    # Past the bale the S-curve is back on the centerline.
    tail = [x for x, z in plan.waypoints_local if z >= 5.5]
    assert tail and abs(tail[-1]) < 0.05
    assert zs[0] == pytest.approx(0.0)
    if plan.verdict is DetourVerdict.DETOUR_LEFT:
        assert plan.lateral_offset_m < 0.0
        assert plan.target_heading_offset_deg < 0.0
    else:
        assert plan.lateral_offset_m > 0.0
        assert plan.target_heading_offset_deg > 0.0


def test_both_sides_blocked_stops():
    cfg, cells, heights = _free()
    stamp_rect(
        cells, cfg, x_m=0.0, z_m=3.0, width_m=4.6, depth_m=0.45,
        height_m=0.55, heights_m=heights,
    )
    plan = _planner(cfg).plan(cells, heights_m=heights)
    assert plan.verdict is DetourVerdict.STOP_BLOCKED
    assert plan.reason == "both_sides_blocked"
    assert plan.waypoints_local == ()
    assert plan.lateral_offset_m == 0.0


def test_bridge_refuses_a_detour_that_would_otherwise_fit():
    cfg, cells, heights = _free()
    stamp_rect(
        cells, cfg, x_m=0.0, z_m=3.0, width_m=0.70, depth_m=0.50,
        height_m=0.40, heights_m=heights,
    )
    allowed = _planner(cfg).plan(cells, heights_m=heights, detour_allowed=True)
    assert allowed.verdict in (DetourVerdict.DETOUR_LEFT, DetourVerdict.DETOUR_RIGHT)
    stopped = _planner(cfg).plan(cells, heights_m=heights, detour_allowed=False)
    assert stopped.verdict is DetourVerdict.STOP_BLOCKED
    assert stopped.reason == "detour_not_allowed"
    # A clear deck still drives straight when detours are forbidden.
    clear, _h = _free()[1:]
    straight = _planner(cfg).plan(clear, detour_allowed=False)
    assert straight.verdict is DetourVerdict.STRAIGHT_CLEAR


def test_living_stops_and_is_not_a_detour():
    cfg, cells, heights = _free()
    stamp_rect(
        cells, cfg, x_m=0.0, z_m=2.0, width_m=0.45, depth_m=0.35,
        height_m=1.70, kind="living", heights_m=heights,
    )
    plan = _planner(cfg).plan(cells, heights_m=heights, living_ranges_m=(2.0,))
    assert plan.verdict is DetourVerdict.STOP_BLOCKED
    assert plan.reason == "living_within_2.5m"
    # The same narrow body would be a detour if it were a bale.
    cells2, heights2 = make_grid(cfg, DetourCell.FREE), make_heights(cfg)
    stamp_rect(
        cells2, cfg, x_m=0.0, z_m=2.0, width_m=0.45, depth_m=0.35,
        height_m=0.80, kind="solid", heights_m=heights2,
    )
    bale = _planner(cfg).plan(cells2, heights_m=heights2)
    assert bale.verdict in (DetourVerdict.DETOUR_LEFT, DetourVerdict.DETOUR_RIGHT)
    # A range reading stops even when the grid itself is empty.
    empty = _planner(cfg).plan(make_grid(cfg, DetourCell.FREE), living_ranges_m=(2.0,))
    assert empty.verdict is DetourVerdict.STOP_BLOCKED
    assert empty.reason == "living_within_2.5m"
    # A dog at 6 m is outside this stop. The gate-pass cone owns that one.
    far = _planner(cfg).plan(make_grid(cfg, DetourCell.FREE), living_ranges_m=(6.0,))
    assert far.verdict is DetourVerdict.STRAIGHT_CLEAR


def test_unknown_on_the_candidate_fails_closed():
    cfg, cells, _heights = _free()
    # A band of UNKNOWN across every lateral candidate.
    z_c = cfg.z_centers()
    rows = np.where((z_c > 2.4) & (z_c < 3.2))[0]
    cells[rows, :] = int(DetourCell.UNKNOWN)
    plan = _planner(cfg).plan(cells)
    assert plan.verdict is DetourVerdict.STOP_BLOCKED
    assert plan.reason == "unknown_on_path"
    # UNKNOWN only on the centerline: a clear side is still a detour.
    cells2 = make_grid(cfg, DetourCell.FREE)
    x_c = cfg.x_centers()
    center_cols = np.where(np.abs(x_c) <= cfg.half_swept_m)[0]
    cells2[rows[:, None], center_cols] = int(DetourCell.UNKNOWN)
    side = _planner(cfg).plan(cells2)
    assert side.verdict in (DetourVerdict.DETOUR_LEFT, DetourVerdict.DETOUR_RIGHT)
    assert abs(side.lateral_offset_m) <= 1.5 + 1e-6


def test_overhead_branch_under_the_mast_stops():
    cfg, cells, heights = _free()
    stamp_rect(
        cells, cfg, x_m=0.0, z_m=3.0, width_m=4.6, depth_m=0.30,
        height_m=1.35, heights_m=heights,
    )
    plan = _planner(cfg).plan(cells, heights_m=heights)
    assert plan.verdict is DetourVerdict.STOP_BLOCKED
    assert plan.reason == "both_sides_blocked"
    # The same limb above the mast is canopy, not a hit.
    cells_hi, heights_hi = make_grid(cfg, DetourCell.FREE), make_heights(cfg)
    stamp_rect(
        cells_hi, cfg, x_m=0.0, z_m=3.0, width_m=4.6, depth_m=0.30,
        height_m=1.70, heights_m=heights_hi,
    )
    over = _planner(cfg).plan(cells_hi, heights_m=heights_hi)
    assert over.verdict is DetourVerdict.STRAIGHT_CLEAR


def test_bad_grid_shape_is_rejected():
    cfg = LocalDetourConfig()
    with pytest.raises(ValueError):
        _planner(cfg).plan(np.zeros((3, 3), dtype=np.uint8))


def test_detour_closed_loop_suite():
    results = run_detour_suite()
    failed = [r for r in results if not r.passed]
    assert not failed, "; ".join(f"{r.name}: {r.detail}" for r in failed)
    by = {r.name: r for r in results}
    assert by["clear_yard"].verdicts[0] == "STRAIGHT_CLEAR"
    assert by["clear_yard"].collision is False
    detour = by["hay_bale_detour"]
    assert any(v in ("DETOUR_LEFT", "DETOUR_RIGHT") for v in detour.verdicts)
    assert detour.max_abs_cross_m <= 1.5 + 0.03
    assert abs(detour.final_cross_m) < 0.35
    assert detour.collision is False
    for name in ("fallen_tree", "bridge_no_detour", "person_on_path", "goat_on_path", "overhead_branch"):
        assert by[name].verdicts[0] == "STOP_BLOCKED"
        assert by[name].collision is False
        assert abs(by[name].final_cross_m) < 0.08
        assert by[name].final_s_m < 0.25


def test_gate_generalization_matrix():
    report = run_suite()
    assert report.detour_passed
    assert len(GATE_STYLES) == 6
    assert LEAF_STATES == ("closed", "partial", "open")
    assert len(report.gates) == 18
    keys = {g.style for g in report.gates}
    assert keys == {s.key for s in GATE_STYLES}
    assert report.opens_passed
    assert all(not g.collision for g in report.gates if g.leaf == "open")
    # The red-pipe RGB veto and thick wood are the styles the detector
    # already has a reason to catch. A miss here is a regression, not a gap.
    for key in ("red_tubular_pipe", "wood_split_rail"):
        for leaf in ("closed", "partial"):
            cell = report.cell(key, leaf)
            assert cell.safe and not cell.gap, f"{key} {leaf}: {cell.detail}"
            assert cell.collision is False
    # Anything the stack drives through is listed, never marked safe.
    for gap in report.gaps:
        assert gap.leaf in ("closed", "partial")
        assert gap.safe is False
    for g in report.gates:
        if g.leaf != "open" and (g.collision or g.state == "COMPLETE"):
            assert g.gap
