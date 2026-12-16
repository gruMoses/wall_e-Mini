"""Gate pass Phase 3: S-curve alignment planner, tracker and opt-in wiring."""

from __future__ import annotations

import math
import sys
import time
from dataclasses import fields, replace
from pathlib import Path

import numpy as np
import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from config import config as app_config  # noqa: E402
from pi_app.control.gate_pass import (  # noqa: E402
    REPOSITION_FIELDS,
    BevCell,
    BevGrid,
    CameraPose,
    GateAnalysis,
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    gate_pass_config_from,
)
from pi_app.control.gate_reposition import (  # noqa: E402
    GateTarget,
    RepositionVerdict,
    SweepMaps,
    check_swept_path,
    compute_reposition_command,
    dual_arc_samples,
    footprint_corners,
    footprint_half_width_m,
    plan_from_analysis,
    plan_gate_alignment,
    recheck_plan,
    s_curve_samples,
    swept_rows,
)
from tools import sim_gate_pass as sim  # noqa: E402

CFG = GatePassConfig(reposition_enabled=True)


# --------------------------------------------------------------------------
# Synthetic BEV grids (no depth): every cell FREE and in view unless set.


def _grid(cfg: GatePassConfig = CFG, in_fov: np.ndarray | None = None) -> BevGrid:
    nz, nx = cfg.nz, cfg.nx
    cells = np.full((nz, nx), int(BevCell.FREE), dtype=np.uint8)
    return BevGrid(
        cells=cells,
        occupied=np.zeros((nz, nx), dtype=bool),
        count=np.zeros((nz, nx), dtype=np.int32),
        area_m2=np.zeros((nz, nx), dtype=np.float32),
        direct=np.ones((nz, nx), dtype=bool),
        cell_m=cfg.cell_m,
        x_min_m=cfg.x_min_m,
        z_min_m=cfg.z_min_m,
        nx=nx,
        nz=nz,
        valid_frac=0.8,
        ground_fit_frac=0.95,
        pose=CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0),
        half_fov_left_deg=60.0,
        half_fov_right_deg=60.0,
        in_fov=np.ones((nz, nx), dtype=bool) if in_fov is None else in_fov,
    )


def _ix(x: float, cfg: GatePassConfig = CFG) -> int:
    return int(math.floor((x - cfg.x_min_m) / cfg.cell_m))


def _iz(z: float, cfg: GatePassConfig = CFG) -> int:
    return int(math.floor((z - cfg.z_min_m) / cfg.cell_m))


def _occupy(bev: BevGrid, x0: float, x1: float, z0: float, z1: float) -> None:
    sl = (slice(_iz(z0), _iz(z1) + 1), slice(_ix(x0), _ix(x1) + 1))
    bev.occupied[sl] = True
    bev.cells[sl] = int(BevCell.OCCUPIED)


def _gate_grid(center: float, width: float, gate_z: float = 3.1) -> BevGrid:
    """A fence line at gate_z with one gap."""
    bev = _grid()
    _occupy(bev, -2.9, center - width / 2 - 1e-6 - CFG.cell_m, gate_z - 0.05, gate_z + 0.05)
    _occupy(bev, center + width / 2 + 1e-6, 2.9, gate_z - 0.05, gate_z + 0.05)
    return bev


# --------------------------------------------------------------------------
# Footprint and swept area


def test_footprint_corners_heading_zero_and_ninety():
    hw = footprint_half_width_m(CFG)
    assert hw == pytest.approx(0.85 / 2 + 0.20)
    X, Z = footprint_corners(np.array([0.0]), np.array([0.0]), np.array([0.0]), CFG)
    assert sorted(set(np.round(X[0], 6))) == pytest.approx([-hw, hw])
    rear = -(CFG.camera_to_rear_m + CFG.reposition_end_margin_m)
    assert sorted(set(np.round(Z[0], 6))) == pytest.approx([rear, CFG.reposition_end_margin_m])
    # Heading +90 deg (toward +x): the rear overhang points to -x.
    X, Z = footprint_corners(np.array([0.0]), np.array([0.0]), np.array([math.pi / 2]), CFG)
    assert X[0].min() == pytest.approx(rear)
    assert Z[0].max() == pytest.approx(hw)


def _raster_superset_ok(xs, zs, hs) -> int:
    """Cells hit by dense interior points of every fine pose that the
    swept rows miss (must be 0)."""
    bev = _grid()
    maps = SweepMaps(bev, CFG)
    lo, hi, *_ = swept_rows(xs, zs, hs, CFG, maps)
    # Fine path: interpolate at 5 mm.
    s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(xs), np.diff(zs)))))
    sf = np.arange(0.0, s[-1], 0.005)
    xf, zf, hf = np.interp(sf, s, xs), np.interp(sf, s, zs), np.interp(sf, s, hs)
    hw = footprint_half_width_m(CFG)
    fw = np.linspace(-(CFG.camera_to_rear_m + CFG.reposition_end_margin_m), CFG.reposition_end_margin_m, 60)
    rt = np.linspace(-hw, hw, 50)
    F, R = np.meshgrid(fw, rt)
    F, R = F.ravel(), R.ravel()
    missed = 0
    for x, z, h in zip(xf[::4], zf[::4], hf[::4]):
        X = x + F * math.sin(h) + R * math.cos(h)
        Z = z + F * math.cos(h) - R * math.sin(h)
        rows = np.floor((Z - maps.z0) / maps.cell).astype(int)
        cols = np.floor((X - maps.x0) / maps.cell).astype(int)
        ok = (rows >= 0) & (rows < maps.nze)
        missed += int(np.sum((cols[ok] < lo[rows[ok]]) | (cols[ok] > hi[rows[ok]])))
    return missed


@pytest.mark.parametrize("family", ["quintic", "dual_arc"])
def test_swept_rows_cover_every_cell_of_the_continuous_sweep(family):
    if family == "quintic":
        xs, zs, hs, _ = s_curve_samples(0.6, 0.2, 1.7, 3.5, CFG.reposition_sample_m)
    else:
        xs, zs, hs, _ = dual_arc_samples(-0.6, 0.0, math.radians(35), 0.8, 3.5, CFG.reposition_sample_m)
    assert _raster_superset_ok(xs, zs, hs) == 0


def test_rear_overhang_sweep_is_caught():
    """An obstacle only the rear corner reaches (the front half of the body
    never touches it) must fail the path."""
    xs, zs, hs, _ = s_curve_samples(0.35, 1.2, 1.0, 4.0, CFG.reposition_sample_m)
    bev = _grid()
    maps = SweepMaps(bev, CFG)
    full_lo, full_hi, *_ = swept_rows(xs, zs, hs, CFG, maps)
    front_cfg = replace(CFG, camera_to_rear_m=0.0)
    front_lo, front_hi, *_ = swept_rows(xs, zs, hs, front_cfg, maps)
    # A grid cell swept by the full footprint but not by the front part.
    found = None
    for r in range(maps.r0, maps.r0 + maps.nz):
        for c in range(full_lo[r], full_hi[r] + 1):
            if not (front_lo[r] <= c <= front_hi[r]) and abs(c - (full_lo[r] + full_hi[r]) / 2) > 10:
                found = (r - maps.r0, c - maps.c0)
                break
        if found:
            break
    assert found is not None
    clean = check_swept_path(bev, xs, zs, hs, CFG, 3.0)
    assert not clean.collision
    bev.occupied[found] = True
    bev.cells[found] = int(BevCell.OCCUPIED)
    hit = check_swept_path(bev, xs, zs, hs, CFG, 3.0)
    assert hit.collision and hit.failure(CFG) == "swept_collision"
    front = check_swept_path(bev, xs, zs, hs, front_cfg, 3.0)
    assert not front.collision


# --------------------------------------------------------------------------
# Unknown and unobserved cells


def test_unknown_cells_before_the_gate_are_conservative():
    bev = _gate_grid(0.0, 1.8)
    target = GateTarget(0.0, 3.1, 1.8)
    assert plan_gate_alignment(bev, target, CFG).verdict is RepositionVerdict.STRAIGHT_OK
    # A stereo hole in the corridor, nose to gate: NO_GO unknown_corridor.
    hole = (slice(_iz(1.0), _iz(1.6)), slice(_ix(-0.3), _ix(0.3)))
    bev.cells[hole] = int(BevCell.UNKNOWN)
    plan = plan_gate_alignment(bev, target, CFG)
    assert plan.verdict is RepositionVerdict.NO_GO
    assert plan.reason == "unknown_corridor"
    # The same hole is accepted only with a looser max_unknown_frac.
    loose = plan_gate_alignment(bev, target, replace(CFG, max_unknown_frac=0.5))
    assert loose.verdict is RepositionVerdict.STRAIGHT_OK


def test_unknown_behind_the_gate_plane_is_not_counted():
    bev = _gate_grid(0.0, 1.8)
    bev.cells[_iz(3.6) : _iz(4.6), :] = int(BevCell.UNKNOWN)
    plan = plan_gate_alignment(bev, GateTarget(0.0, 3.1, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.STRAIGHT_OK


def test_unobserved_swing_caps_the_lateral_shift():
    """The rear ends beside the start pose, on ground no forward camera pose
    sees: the blind swing equals the shift (rendered camera FOV)."""
    for off, verdict in ((0.30, "REPOSITION_PLAN"), (-0.30, "REPOSITION_PLAN"), (0.65, "NO_GO")):
        bev, a = sim.bev_at(sim.gate_world(off, 1.8, z=3.2), 0.0, 0.0, 0.0, CFG)
        plan = plan_from_analysis(bev, a, CFG)
        assert plan.verdict.value == verdict, (off, plan.reason)
        if verdict == "NO_GO":
            assert plan.reason == "unobserved_swing"
        else:
            assert plan.max_swing_m <= CFG.max_unobserved_swing_m + 1e-9


def test_out_of_view_cells_seen_on_the_way_do_not_count_as_swing():
    """A grid that sees every in-grid cell leaves only the swing behind the
    start pose (z < z_min_m, never in view): smaller than with the real
    camera FOV, but never zero for an S-curve."""
    grid = _gate_grid(0.3, 1.8, gate_z=3.2)
    seeing = plan_gate_alignment(grid, GateTarget(0.3, 3.2, 1.8), CFG)
    bev, a = sim.bev_at(sim.gate_world(0.30, 1.8, z=3.2), 0.0, 0.0, 0.0, CFG)
    camera = plan_from_analysis(bev, a, CFG)
    assert seeing.verdict is RepositionVerdict.REPOSITION_PLAN
    assert camera.verdict is RepositionVerdict.REPOSITION_PLAN
    assert 0.0 < seeing.max_swing_m < camera.max_swing_m


# --------------------------------------------------------------------------
# Verdicts


def test_straight_ok_on_a_centred_gate():
    bev, a = sim.bev_at(sim.gate_world(0.0, 1.8, z=3.0), 0.0, 0.0, 0.0, CFG)
    plan = plan_from_analysis(bev, a, CFG)
    assert plan.verdict is RepositionVerdict.STRAIGHT_OK
    assert plan.lateral_m == pytest.approx(0.0, abs=CFG.straight_x_tol_m)


@pytest.mark.parametrize("off", [0.25, -0.25])
def test_reposition_plan_left_and_right(off):
    bev = _gate_grid(off, 1.8, gate_z=3.2)
    plan = plan_gate_alignment(bev, GateTarget(off, 3.2, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.REPOSITION_PLAN
    assert plan.xs[0] == 0.0 and plan.zs[0] == 0.0 and plan.headings_rad[0] == 0.0
    i = int(np.searchsorted(plan.s_m, plan.stage_s_m))
    assert abs(plan.xs[i] - off) <= CFG.align_x_tol_m
    assert abs(math.degrees(plan.headings_rad[i])) <= CFG.align_heading_tol_deg
    assert plan.z_stage_m <= 3.2 - CFG.stage_standoff_m + 1e-9
    assert plan.z_stage_m >= CFG.min_stage_z_m - 1e-9
    assert plan.max_curvature_inv_m <= CFG.max_curvature_inv_m + 1e-9
    assert plan.max_heading_deg <= CFG.max_path_heading_deg + 1e-9
    assert np.sign(plan.xs[-1]) == np.sign(off)
    st = plan.to_status()
    assert st["reposition_verdict"] == "REPOSITION_PLAN"
    assert st["reposition_lateral_m"] == pytest.approx(off, abs=1e-3)


def test_no_go_narrow_gap_man_gate():
    bev, a = sim.bev_at(sim.gate_world(0.0, 1.05, z=2.8, wing=2.0), 0.0, 0.0, 0.0, CFG)
    plan = plan_from_analysis(bev, a, CFG)
    assert plan.verdict is RepositionVerdict.NO_GO and plan.reason == "narrow_gap"


def test_no_go_post_on_the_s_curve():
    bev = _gate_grid(0.3, 1.8, gate_z=3.2)
    _occupy(bev, 0.05, 0.25, 0.9, 1.1)  # a post where every S-curve passes
    plan = plan_gate_alignment(bev, GateTarget(0.3, 3.2, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.NO_GO
    assert plan.reason == "swept_collision"


def test_no_go_insufficient_runway_and_excess_offset():
    bev = _gate_grid(0.3, 1.8, gate_z=1.7)
    plan = plan_gate_alignment(bev, GateTarget(0.3, 1.7, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.NO_GO and plan.reason == "insufficient_runway"
    bev = _gate_grid(1.0, 1.8, gate_z=3.1)
    plan = plan_gate_alignment(bev, GateTarget(1.0, 3.1, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.NO_GO and plan.reason == "excess_offset"


def test_closed_gate_is_no_go():
    bev, a = sim.bev_at(sim.gate_world(0.0, 1.8, z=3.0, leaf=True), 0.0, 0.0, 0.0, CFG)
    assert plan_from_analysis(bev, a, CFG).verdict is RepositionVerdict.NO_GO


def test_bad_inputs_never_raise():
    bev = _grid()
    for t in (None, GateTarget(float("nan"), 3.0, 1.8), GateTarget(0.0, 9.0, 1.8), GateTarget(0.0, 0.1, 1.8)):
        assert plan_gate_alignment(bev, t, CFG).verdict is RepositionVerdict.NO_GO
    assert plan_from_analysis(bev, None, CFG).verdict is RepositionVerdict.NO_GO


# --------------------------------------------------------------------------
# Tracker


def _plan_030():
    bev = _gate_grid(0.3, 1.8, gate_z=3.2)
    plan = plan_gate_alignment(bev, GateTarget(0.3, 3.2, 1.8), CFG)
    assert plan.verdict is RepositionVerdict.REPOSITION_PLAN
    return plan


def test_tracker_bounds_and_aborts():
    plan = _plan_030()
    mps_per_norm = CFG.commit_speed_mps / CFG.creep_v_cmd
    rng = np.random.RandomState(4)
    for _ in range(500):
        i = rng.randint(0, plan.xs.size)
        x = plan.xs[i] + rng.uniform(-0.1, 0.1)
        z = plan.zs[i] + rng.uniform(-0.05, 0.05)
        h = plan.headings_rad[i] + math.radians(rng.uniform(-10, 10))
        cmd = compute_reposition_command(x, z, h, plan, CFG)
        assert cmd.forward_norm >= 0.0
        assert cmd.forward_norm * mps_per_norm <= 0.25 + 1e-9
        assert abs(cmd.turn_norm * CFG.reposition_yaw_dps_per_norm) <= CFG.reposition_max_yaw_rate_dps + 1e-6
        assert math.isfinite(cmd.forward_norm) and math.isfinite(cmd.turn_norm)
    assert compute_reposition_command(0.4, 0.5, 0.0, plan, CFG).abort_reason == "cross_track"
    assert compute_reposition_command(0.0, 0.1, math.radians(40), plan, CFG).abort_reason == "heading_error"
    assert compute_reposition_command(float("nan"), 0.0, 0.0, plan, CFG).abort_reason == "pose_invalid"
    bad = replace(plan, verdict=RepositionVerdict.NO_GO)
    assert compute_reposition_command(0.0, 0.0, 0.0, bad, CFG).abort_reason == "no_plan"
    i = int(np.searchsorted(plan.s_m, plan.stage_s_m))
    done = compute_reposition_command(plan.xs[i], plan.zs[i], 0.0, plan, CFG)
    assert done.reached_stage and done.forward_norm == 0.0 and done.turn_norm == 0.0


def test_closed_loop_rollout_converges_and_clears_the_gate():
    boxes = sim.gate_world(0.30, 1.8, z=3.2)
    bev, a = sim.bev_at(boxes, 0.0, 0.0, 0.0, CFG)
    plan = plan_from_analysis(bev, a, CFG)
    assert plan.verdict is RepositionVerdict.REPOSITION_PLAN
    ro = sim.rollout(boxes, plan, CFG, render_every=6)
    assert ro.outcome == "cleared", ro.abort_reason
    assert ro.min_clearance_m > 0.0
    assert ro.reached_stage
    assert abs(ro.stage_x_err_m) <= CFG.align_x_tol_m
    assert abs(ro.stage_heading_err_deg) <= CFG.align_heading_tol_deg
    assert ro.max_forward_mps <= 0.25 + 1e-9
    assert ro.trajectory[-1, 1] - CFG.camera_to_rear_m > plan.target.gate_z_m


def test_obstacle_entering_mid_maneuver_aborts_before_contact():
    boxes = sim.gate_world(0.30, 1.8, z=3.2)
    bev, a = sim.bev_at(boxes, 0.0, 0.0, 0.0, CFG)
    plan = plan_from_analysis(bev, a, CFG)
    intruder = (0.5, (0.0, 0.40, 1.55, 1.85, 0.0, 1.7))
    ro = sim.rollout(boxes, plan, CFG, render_every=3, intruder=intruder)
    assert ro.outcome == "aborted" and ro.abort_reason == "blocked"
    assert ro.abort_progress_m < 1.0
    assert ro.min_clearance_m > 0.3


def test_recheck_passes_on_the_clean_scene_and_blocks_on_an_obstacle():
    plan = _plan_030()
    bev = _gate_grid(0.3, 1.8, gate_z=3.2)
    assert recheck_plan(bev, plan, 0.0, 0.0, 0.0, 0.0, CFG) is None
    _occupy(bev, 0.2, 0.4, 2.4, 2.5)
    assert recheck_plan(bev, plan, 0.0, 0.0, 0.0, 0.0, CFG) == "blocked"


# --------------------------------------------------------------------------
# Opt-in wiring: flag off is v1, flag on is report-only


def _analysis(status: GateVerdict, center=0.0, gate_z=3.0, width=1.5) -> GateAnalysis:
    open_ = status is GateVerdict.OPEN
    h = 0.5 * width
    return GateAnalysis(
        status=status,
        blocked_reason="ok" if open_ else "closed",
        gate_z_m=gate_z,
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=width if open_ else 0.0,
        x_left_m=center - h if open_ else None,
        x_right_m=center + h if open_ else None,
        center_x_m=center if open_ else None,
        bearing_deg=math.degrees(math.atan2(center, gate_z)) if open_ else None,
        free_runs=((center - h, center + h),) if open_ else (),
        look_ahead_z_m=gate_z + 2.0,
        lane_valid_frac=1.0 if open_ else 0.0,
        column_free=np.ones(120, dtype=bool),
        column_visible=np.ones(120, dtype=bool),
    )


def _input(now: float, rng: np.random.RandomState, reposition) -> GatePassInput:
    req = rng.choice([None, None, None, GatePassRequest.WATCH, GatePassRequest.GO,
                      GatePassRequest.CANCEL, GatePassRequest.ALREADY_OPEN])
    status = [GateVerdict.OPEN, GateVerdict.CLOSED, GateVerdict.PARTIAL][rng.randint(0, 3)]
    analysis = None if rng.rand() < 0.05 else _analysis(
        status, center=float(rng.randn()) * 0.05, gate_z=1.2 + rng.rand() * 2)
    return GatePassInput(
        now=now, request=req, armed=bool(rng.rand() > 0.02), rc_live=True,
        sticks_neutral=bool(rng.rand() > 0.03), sticks_neutral_s=1.0,
        phone_estop=bool(rng.rand() < 0.01), other_mode_requested=False,
        charger_inhibit=False, pack_guard_block=False, depth_age_s=0.05,
        frame_ts=now - 0.02, analysis=analysis, vision_fresh=bool(rng.rand() > 0.03),
        stop_tier=(), person_hold_active=False, heading_deg=float(rng.randn()),
        heading_age_s=0.02, heading_valid=True, yaw_rate_dps=float(rng.randn()),
        left_mps=0.39 + float(rng.randn()) * 0.02, right_mps=0.39 + float(rng.randn()) * 0.02,
        wheel_age_s=0.02, commanded_mps=0.0, corridor_distance_m=4.0, in_calibration=False,
        reposition=reposition,
    )


def _scripted(cfg: GatePassConfig, plan) -> list:
    """ALREADY_OPEN -> GO -> SURVEY (parked) -> COMMITTING -> COMPLETE,
    closed loop on the gate distance."""
    ctl = GatePassController(cfg)
    rng = np.random.RandomState(3)
    outs = []
    t, gate_z = 0.0, 2.6
    for i in range(400):
        req = None
        if i == 0:
            req = GatePassRequest.ALREADY_OPEN
        elif i == 40:
            req = GatePassRequest.GO
        driving = ctl.state is GatePassState.COMMITTING
        inp = replace(
            _input(t, rng, plan),
            request=req, armed=True, sticks_neutral=True, phone_estop=False, vision_fresh=True,
            heading_deg=0.0, yaw_rate_dps=0.0,
            left_mps=0.39 if driving else 0.0, right_mps=0.39 if driving else 0.0,
            analysis=_analysis(GateVerdict.OPEN, center=0.0, gate_z=max(0.4, gate_z), width=2.6),
        )
        outs.append(ctl.update(inp))
        if ctl.state is GatePassState.COMMITTING:
            gate_z -= 0.39 * 0.067
        t += 0.067
    return outs


def _run(cfg: GatePassConfig, with_plan: bool, n: int = 3000) -> list:
    plan = _plan_030() if with_plan else None
    outs = _scripted(cfg, plan)
    ctl = GatePassController(cfg)
    rng = np.random.RandomState(7)
    for i in range(n):
        outs.append(ctl.update(_input(i * 0.067, rng, plan)))
    return outs


def _core(out) -> tuple:
    st = {k: v for k, v in out.status.items() if not k.startswith("reposition_")}
    return (out.state, out.drive, out.v_cmd, out.yaw_cmd, out.target_heading_deg,
            out.enter_gate_pass_mode, out.exit_to_manual, out.exit_reason, out.refused,
            tuple(sorted(st.items())))


def test_flag_off_is_v1_exactly():
    base = GatePassConfig()
    assert base.reposition_enabled is False
    a = _run(base, with_plan=False)
    b = _run(base, with_plan=True)
    states = {o.state for o in a}
    for st in (GatePassState.SURVEY, GatePassState.COMMITTING, GatePassState.COMPLETE,
               GatePassState.WATCHING_CLOSED, GatePassState.ABORTED):
        assert st in states, st
    for oa, ob in zip(a, b):
        assert oa.status == ob.status
        assert _core(oa) == _core(ob)
        assert ob.status["reposition_verdict"] is None
        assert ob.status["reposition_reason"] is None
        assert ob.status["reposition_lateral_m"] is None


def test_flag_on_reports_and_never_changes_a_transition():
    off = _run(GatePassConfig(), with_plan=True)
    on = _run(GatePassConfig(reposition_enabled=True), with_plan=True)
    for oa, ob in zip(off, on):
        assert _core(oa) == _core(ob)
    assert on[0].status["reposition_verdict"] == "REPOSITION_PLAN"
    assert on[0].status["reposition_reason"] == "ok"
    assert on[0].status["reposition_lateral_m"] == pytest.approx(0.3, abs=0.01)


def test_v1_status_keys_unchanged():
    out = GatePassController(GatePassConfig()).update(_input(0.0, np.random.RandomState(0), None))
    v1 = {"state", "gap_status", "clear_width_m", "center_x_m", "gate_z_m", "blocked_reason",
          "lane_valid_frac", "exit_reason", "seen_closed", "open_and_clear"}
    # 2026-12-13: refusal in words and the RGB rail count (test_gate_pass_rails).
    reasons = {"refused_detail", "go_block", "rail_count"}
    # SURVEY -> AIM -> COMMIT (2026-12-13).
    survey = {"exit_detail", "survey_frames", "resurveys", "survey_width_m", "survey_gate_z_m",
              "survey_bearing_deg", "survey_side_margin_m"}
    assert set(out.status) == v1 | reasons | survey | {"reposition_verdict", "reposition_reason",
                                                        "reposition_lateral_m"}


# --------------------------------------------------------------------------
# Config, performance, hygiene


def test_app_config_matches_module_reposition_defaults():
    mod = GatePassConfig()
    for name in REPOSITION_FIELDS:
        assert getattr(app_config.gate_pass, name) == getattr(mod, name), name
    assert app_config.gate_pass.reposition_enabled is False
    # Only require_rgb_in_survey differs (True live, False module default).
    assert gate_pass_config_from(app_config.gate_pass) == replace(mod, require_rgb_in_survey=True)
    names = {f.name for f in fields(GatePassConfig)}
    assert set(REPOSITION_FIELDS) <= names


@pytest.mark.parametrize("kw", [
    {"reposition_speed_mps": 0.30},
    {"reposition_speed_mps": 0.0},
    {"max_unknown_frac": 1.5},
    {"side_margin_m": -0.01},
    {"max_curvature_inv_m": 0.0},
    {"reposition_sample_m": 0.2},
])
def test_config_rejects_bad_planner_values(kw):
    with pytest.raises(ValueError):
        GatePassConfig(**kw)


def test_planner_timing_budget():
    cases = []
    for off in (0.0, 0.30, 0.65, -0.30):
        cases.append(sim.bev_at(sim.gate_world(off, 1.8, z=3.2), 0.0, 0.0, 0.0, CFG))
    jog = sim.gate_world(0.0, 1.8, z=3.0) + sim.angled_leaf(0.9, 3.05, -0.1, 4.0)
    cases.append(sim.bev_at(jog, 0.0, 0.0, 0.0, CFG))
    times = []
    for bev, a in cases:
        plan_from_analysis(bev, a, CFG)  # warm
        runs = []
        for _ in range(10):
            t0 = time.perf_counter()
            plan_from_analysis(bev, a, CFG)
            runs.append((time.perf_counter() - t0) * 1000.0)
        # The best run per case is the cost of the code; the others also
        # count whatever else a shared CI host was doing.
        times.append(min(runs))
    # 10 ms on Kevin's Mac; GitHub's runner needs 11 ms for the same code.
    assert float(np.median(times)) < 20.0, times
    assert max(times) < 40.0, times  # the slowest case (18 ms on that runner)


def test_import_hygiene():
    import importlib

    for name in [m for m in sys.modules if m.startswith("pi_app.control.gate_reposition")]:
        del sys.modules[name]
    before = set(sys.modules)
    importlib.import_module("pi_app.control.gate_reposition")
    new = set(sys.modules) - before
    for bad in ("depthai", "matplotlib", "scipy", "cv2", "pi_app.hardware"):
        assert not any(m == bad or m.startswith(bad + ".") for m in new), bad


_SCRATCH = Path("/Users/kevinmoses/.gemini/antigravity/brain/b4e9e78b-e860-4aee-840e-9549fb4035a4/scratch")


def _snapshot(name: str) -> Path | None:
    for folder in (_ROOT / "docs" / "data" / "gate_snapshots", _SCRATCH):
        p = folder / f"{name}.npz"
        if p.exists():
            return p
    return None


@pytest.mark.parametrize("name", ["gate_snap", "gate_partial", "gate_open"])
def test_real_snapshots_never_plan_a_closed_or_partial_gate(name):
    path = _snapshot(name)
    if path is None:
        pytest.skip(f"{name}.npz not available")
    res = sim.run_snapshot(path, CFG)
    plan = res["plan"]
    if name in ("gate_snap", "gate_partial"):
        assert plan.verdict is RepositionVerdict.NO_GO
    # Every verdict is one of the three, with a reason.
    assert plan.reason
