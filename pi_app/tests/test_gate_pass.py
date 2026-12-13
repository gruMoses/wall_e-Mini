"""Phase 1 gate-pass: BEV, analysis, and the tick-driven controller."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from pi_app.control.gate_pass import (
    BevCell,
    CameraPose,
    GapDebouncer,
    GateAnalysis,
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    StopTierDet,
    analyze_gate_bev,
    build_bev,
    camera_pose_from_gravity,
    camera_pose_with_pitch_deg,
)

H, W = 400, 640
K = (456.8863220214844, 456.9386901855469, 334.9549865722656, 198.70880126953125)
FX, FY, CX, CY = K


def _cfg(**kw) -> GatePassConfig:
    return GatePassConfig(**kw)


def _level_pose(cfg: GatePassConfig | None = None) -> CameraPose:
    cfg = cfg or GatePassConfig()
    return CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0)


def _z_interval(coeff: np.ndarray, off: np.ndarray, lo: float, hi: float) -> tuple[np.ndarray, np.ndarray]:
    """z such that coeff * z + off is in [lo, hi)."""
    lo_s = lo - off
    hi_s = hi - off
    z_lo = np.full(coeff.shape, -np.inf)
    z_hi = np.full(coeff.shape, np.inf)
    pos = coeff > 1e-9
    neg = coeff < -1e-9
    z_lo[pos] = lo_s[pos] / coeff[pos]
    z_hi[pos] = hi_s[pos] / coeff[pos]
    z_lo[neg] = hi_s[neg] / coeff[neg]
    z_hi[neg] = lo_s[neg] / coeff[neg]
    tiny = ~pos & ~neg
    inside = tiny & (off >= lo) & (off < hi)
    z_lo[tiny] = np.where(inside[tiny], -np.inf, np.inf)
    z_hi[tiny] = np.where(inside[tiny], np.inf, -np.inf)
    return z_lo, z_hi


def render_scene(
    boxes: list[tuple[float, float, float, float, float, float]],
    pose: CameraPose | None = None,
    cfg: GatePassConfig | None = None,
    ground: bool = True,
) -> np.ndarray:
    """Ray-cast AABBs (x0,x1,z0,z1,h0,h1) plus an optional ground plane."""
    cfg = cfg or GatePassConfig()
    pose = pose or _level_pose(cfg)
    from pi_app.control.gate_pass import _level_axes

    d, f, r = _level_axes(pose)
    offset = cfg.camera_x_offset_m
    height = pose.height_m
    u = np.arange(W, dtype=np.float64)
    v = np.arange(H, dtype=np.float64)
    xn = (u - CX) / FX
    yn = (v - CY) / FY
    xn_g, yn_g = np.meshgrid(xn, yn)
    ddir = d[0] * xn_g + d[1] * yn_g + d[2]
    rdir = r[0] * xn_g + r[1] * yn_g + r[2]
    fdir = f[0] * xn_g + f[1] * yn_g + f[2]
    z_hit = np.full((H, W), np.inf)
    if ground:
        ok = ddir > 1e-6
        zg = np.where(ok, height / np.where(ok, ddir, 1.0), np.inf)
        zfg = zg * fdir
        good = ok & (zg > 0.2) & (zg < 6.5) & (zfg >= 0.2) & (zfg < 6.5)
        z_hit = np.where(good, zg, z_hit)
    zeros = np.zeros_like(xn_g)
    for x0, x1, z0, z1, h0, h1 in boxes:
        zx0, zx1 = _z_interval(rdir, zeros + offset, x0, x1)
        zz0, zz1 = _z_interval(fdir, zeros, z0, z1)
        # h = height - z * ddir in [h0, h1) => z * ddir in (height-h1, height-h0]
        zh0, zh1 = _z_interval(ddir, zeros, height - h1, height - h0)
        lo = np.maximum(np.maximum(zx0, zz0), zh0)
        hi = np.minimum(np.minimum(zx1, zz1), zh1)
        hit = (hi - lo) > 1e-6
        zc = np.where(hit, np.maximum(lo, 0.2), np.inf)
        z_hit = np.minimum(z_hit, zc)
    depth = np.zeros((H, W), dtype=np.uint16)
    ok = np.isfinite(z_hit) & (z_hit > 0.2) & (z_hit < 6.5)
    depth[ok] = np.clip(np.round(z_hit[ok] * 1000.0), 1, 6500).astype(np.uint16)
    return depth


def _posts(gap_m: float, z: float = 3.0, post_w: float = 0.12, height: float = 1.5):
    half = 0.5 * gap_m
    return [
        (-half - post_w, -half, z - 0.10, z + 0.10, 0.16, height),
        (half, half + post_w, z - 0.10, z + 0.10, 0.16, height),
    ]


def _wings(gap_m: float, z: float = 3.0) -> list:
    half = 0.5 * gap_m
    return [
        (-2.4, -half, z - 0.10, z + 0.10, 0.16, 1.4),
        (half, 2.4, z - 0.10, z + 0.10, 0.16, 1.4),
    ]


def _leaf(x0: float, x1: float, z: float = 3.0) -> list:
    return [(x0, x1, z - 0.08, z + 0.08, 0.16, 1.30)]


def closed_gate(z: float = 3.0) -> list:
    return _posts(1.6, z=z) + _wings(1.6, z=z) + _leaf(-0.80, 0.80, z=z)


def open_gate(gap_m: float = 1.6, z: float = 3.0) -> list:
    return _posts(gap_m, z=z) + _wings(gap_m, z=z)


def _bev(depth, pose=None, cfg=None):
    cfg = cfg or GatePassConfig()
    pose = pose or _level_pose(cfg)
    return build_bev(depth, K, pose, cfg)


def _analyze(depth, pose=None, cfg=None, extra=None, committed=None):
    cfg = cfg or GatePassConfig()
    bev = _bev(depth, pose, cfg)
    return bev, analyze_gate_bev(bev, cfg, extra_blockers=extra, committed_distance_m=committed)


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------


def test_config_heading_budget_measured_geometry():
    # Measured 2026-12-12: robot 0.85 m wide, camera 1.13 m from the rear.
    # Travel 1.30 + 1.13 = 2.43 m against 0.20 m half-clearance at 1.25 m:
    # 2.5 deg drifts 0.186 m (passes), 3.0 deg drifts 0.207 m (rejected).
    cfg = GatePassConfig()
    assert cfg.heading_abort_deg == 2.5
    assert cfg.robot_width_m == 0.85
    assert cfg.camera_to_rear_m == 1.13
    GatePassConfig(heading_abort_deg=2.5)
    with pytest.raises(ValueError, match="heading-abort"):
        GatePassConfig(heading_abort_deg=3.0)
    # The old 0.82 m / 1.0 m placeholder geometry still passes 3.0 deg.
    GatePassConfig(heading_abort_deg=3.0, robot_width_m=0.82, camera_to_rear_m=1.0)
    with pytest.raises(ValueError, match="heading-abort"):
        GatePassConfig(heading_abort_deg=6.0)
    with pytest.raises(ValueError):
        GatePassConfig(creep_v_cmd=0.0)
    with pytest.raises(ValueError):
        GatePassConfig(watch_timeout_s=-1.0)
    with pytest.raises(ValueError):
        GatePassConfig(min_clear_width_m=0.9, robot_width_m=0.82)


def test_config_default_drift_fits_half_clearance():
    cfg = GatePassConfig()
    half = (cfg.min_clear_width_m - cfg.robot_width_m) / 2.0
    travel = cfg.handoff_z_m + cfg.camera_to_rear_m
    drift = cfg.handoff_max_offset_m + math.tan(math.radians(cfg.heading_abort_deg)) * travel
    assert drift <= half


def test_config_measured_dimensions_2026_12_12():
    cfg = GatePassConfig()
    assert cfg.obstacle_max_height_m == pytest.approx(1.50)
    assert cfg.obstacle_max_height_m - 1.378 >= 0.12  # 54.25 in robot + margin
    assert cfg.camera_height_m == pytest.approx(0.489)
    assert cfg.camera_x_offset_m == 0.0
    assert cfg.min_clear_width_m == pytest.approx(1.25)  # today's 1.35 m gate passes


# ---------------------------------------------------------------------------
# BEV geometry
# ---------------------------------------------------------------------------


def test_projection_wall_and_post_land_in_right_cells():
    cfg = _cfg()
    wall = [(-2.0, 2.0, 2.95, 3.05, 0.2, 1.2)]
    depth = render_scene(wall, cfg=cfg)
    bev = _bev(depth, cfg=cfg)
    iz = int(round((3.0 - cfg.z_min_m) / cfg.cell_m))
    band = bev.occupied[iz - 1 : iz + 2, :]
    assert band.any()
    # Occupied rows cluster around 3.0 m.
    rows = np.nonzero(bev.occupied.any(axis=1))[0]
    z_occ = cfg.z_min_m + (rows + 0.5) * cfg.cell_m
    assert abs(float(np.median(z_occ)) - 3.0) <= 0.10

    post = [(0.95, 1.05, 2.9, 3.1, 0.2, 1.2)]
    depth = render_scene(post, cfg=cfg)
    bev = _bev(depth, cfg=cfg)
    cols = np.nonzero(bev.occupied.any(axis=0))[0]
    x_occ = cfg.x_min_m + (cols + 0.5) * cfg.cell_m
    assert abs(float(np.median(x_occ)) - 1.0) <= 0.10
    # cx is not W/2; a centred post is not assumed.
    assert abs(CX - W / 2) > 10.0


def test_camera_x_offset_shifts_post():
    cfg0 = _cfg(camera_x_offset_m=0.0)
    depth = render_scene([(0.95, 1.05, 2.9, 3.1, 0.2, 1.2)], cfg=cfg0)
    bev0 = build_bev(depth, K, _level_pose(cfg0), cfg0)
    cfg1 = _cfg(camera_x_offset_m=0.20)
    bev1 = build_bev(depth, K, _level_pose(cfg1), cfg1)
    cols0 = np.nonzero(bev0.occupied.any(axis=0))[0]
    cols1 = np.nonzero(bev1.occupied.any(axis=0))[0]
    x0 = cfg0.x_min_m + (float(np.median(cols0)) + 0.5) * cfg0.cell_m
    x1 = cfg1.x_min_m + (float(np.median(cols1)) + 0.5) * cfg1.cell_m
    assert x1 - x0 == pytest.approx(0.20, abs=0.06)


def test_height_slice_ground_floor_and_ceiling():
    cfg = _cfg()
    low = render_scene([(-1.0, 1.0, 2.9, 3.1, 0.0, 0.12)], cfg=cfg)
    mid = render_scene([(-1.0, 1.0, 2.9, 3.1, 0.16, 0.40)], cfg=cfg)
    high = render_scene([(-1.0, 1.0, 2.9, 3.1, 1.6, 2.2)], cfg=cfg)
    assert not _bev(low, cfg=cfg).occupied.any()
    assert _bev(mid, cfg=cfg).occupied.any()
    assert not _bev(high, cfg=cfg).occupied.any()


def test_area_rule_sky_speckle_vs_far_post():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = np.zeros((H, W), dtype=np.uint16)
    # 18 px at 0.4 m near image top (sky-like), same cell.
    u0, v0 = int(CX), 20
    for i in range(18):
        depth[v0 + (i % 6), u0 + (i // 6)] = 400
    bev = build_bev(depth, K, pose, cfg)
    # Those pixels may not even land in-grid (z=0.4 ~ z_min). Either way, not occupied.
    # Force a cluster at 0.4 m in-grid: z_min is 0.35, 0.4 is in.
    assert bev.occupied.sum() == 0 or bev.area_m2[bev.occupied].max() < cfg.cell_min_area_m2

    depth = np.zeros((H, W), dtype=np.uint16)
    v_mid = int(CY + 20)
    u_mid = int(CX)
    for i in range(6):
        depth[v_mid, u_mid + i] = 3000
    bev = build_bev(depth, K, pose, cfg)
    assert bev.occupied.any()

    depth = np.zeros((H, W), dtype=np.uint16)
    for i in range(4):
        depth[v_mid, u_mid + i] = 3000
    bev = build_bev(depth, K, pose, cfg)
    assert not bev.occupied.any()


def test_edge_mask_drops_first_8_columns():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = np.zeros((H, W), dtype=np.uint16)
    depth[:, :8] = 3000
    bev = build_bev(depth, K, pose, cfg)
    assert not bev.occupied.any()


def test_pose_gravity_and_tilt():
    cfg = _cfg()
    level = camera_pose_from_gravity((0.0, -9.81, 0.0), cfg)
    assert level.source == "gravity"
    assert level.tilt_deg == pytest.approx(0.0, abs=0.2)
    bad = camera_pose_from_gravity((0.0, -8.0, 0.0), cfg)
    assert bad.source == "fallback"
    depth = render_scene(closed_gate(), cfg=cfg)
    tilted = CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "gravity", 7.0)
    _bev_g, analysis = _analyze(depth, pose=tilted, cfg=cfg)
    assert analysis.status is GateVerdict.UNKNOWN
    assert analysis.blocked_reason == "tilt"


def test_3_deg_pitch_keeps_wall_row():
    cfg = _cfg()
    wall = [(-2.0, 2.0, 2.95, 3.05, 0.2, 1.2)]
    pose = camera_pose_with_pitch_deg(3.0, cfg)
    depth = render_scene(wall, pose=pose, cfg=cfg)
    bev = build_bev(depth, K, pose, cfg)
    rows = np.nonzero(bev.occupied.any(axis=1))[0]
    z_occ = cfg.z_min_m + (rows + 0.5) * cfg.cell_m
    assert abs(float(np.median(z_occ)) - 3.0) <= 0.10


def test_ground_mismatch_wrong_camera_height():
    cfg = _cfg()
    pose_wrong = CameraPose(cfg.camera_height_m + 0.15, (0.0, 1.0, 0.0), "fallback", 0.0)
    depth = render_scene(open_gate(), pose=_level_pose(cfg), cfg=cfg)
    _bev_g, analysis = _analyze(depth, pose=pose_wrong, cfg=cfg)
    assert analysis.status is GateVerdict.UNKNOWN
    assert analysis.blocked_reason == "ground_mismatch"


# ---------------------------------------------------------------------------
# Three-state holes and classification
# ---------------------------------------------------------------------------


def _punch_opening(depth, analysis, cfg, mode="zero"):
    from pi_app.control.gate_pass import backproject_chassis

    pose = _level_pose(cfg)
    x, _h, zf, valid = backproject_chassis(depth, K, pose, cfg)
    half = 0.5 * cfg.min_clear_width_m
    cx = float(analysis.center_x_m or 0.0)
    z_gate = float(analysis.gate_z_m or 3.0)
    mask = valid & (x >= cx - half) & (x < cx + half) & (zf >= z_gate - 0.55) & (zf < z_gate + 0.55)
    out = np.array(depth, copy=True)
    out[mask] = 0 if mode == "zero" else 200
    return out


def test_zeroed_rectangle_over_opening_is_not_open():
    cfg = _cfg()
    depth = render_scene(open_gate(1.6), cfg=cfg)
    _bev_g, analysis = _analyze(depth, cfg=cfg)
    assert analysis.status is GateVerdict.OPEN
    punched = _punch_opening(depth, analysis, cfg, "zero")
    _b2, a2 = _analyze(punched, cfg=cfg)
    assert a2.status is not GateVerdict.OPEN


def test_sub_min_depth_over_opening_is_not_open():
    cfg = _cfg()
    depth = render_scene(open_gate(1.6), cfg=cfg)
    _bev_g, analysis = _analyze(depth, cfg=cfg)
    punched = _punch_opening(depth, analysis, cfg, "near")
    _b2, a2 = _analyze(punched, cfg=cfg)
    assert a2.status is not GateVerdict.OPEN


def test_all_zero_frame_is_unknown_never_open():
    cfg = _cfg()
    depth = np.zeros((H, W), dtype=np.uint16)
    _bev_g, analysis = _analyze(depth, cfg=cfg)
    assert analysis.status is GateVerdict.UNKNOWN
    assert analysis.status is not GateVerdict.OPEN
    all_sat = np.full((H, W), 65535, dtype=np.uint16)
    _b2, a2 = _analyze(all_sat, cfg=cfg)
    assert a2.status is not GateVerdict.OPEN
    tiny = np.zeros((1, 1), dtype=np.uint16)
    bev = build_bev(tiny, K, _level_pose(cfg), cfg)
    a3 = analyze_gate_bev(bev, cfg)
    assert a3.status is not GateVerdict.OPEN


def test_synthetic_closed_partial_open():
    cfg = _cfg()
    _b, closed = _analyze(render_scene(closed_gate(), cfg=cfg), cfg=cfg)
    assert closed.status is GateVerdict.CLOSED
    _b, partial = _analyze(render_scene(open_gate(0.6), cfg=cfg), cfg=cfg)
    assert partial.status is GateVerdict.PARTIAL
    assert partial.blocked_reason == "too_narrow"
    _b, opened = _analyze(render_scene(open_gate(1.6), cfg=cfg), cfg=cfg)
    assert opened.status is GateVerdict.OPEN
    assert opened.clear_width_m <= 1.6 + 1e-9
    assert opened.clear_width_m >= 1.50 - 0.10


def test_leaf_in_look_ahead_is_partial_post_beyond_is_open():
    cfg = _cfg()
    in_lane = open_gate(1.6, z=3.0) + [(-0.2, 0.2, 4.4, 4.6, 0.2, 1.2)]
    _b, a = _analyze(render_scene(in_lane, cfg=cfg), cfg=cfg)
    assert a.status is GateVerdict.PARTIAL
    beyond = open_gate(1.6, z=3.0) + [(-0.2, 0.2, 5.3, 5.5, 0.2, 1.2)]
    _b, a2 = _analyze(render_scene(beyond, cfg=cfg), cfg=cfg)
    assert a2.status is GateVerdict.OPEN


def test_tall_grass_and_sky_do_not_occupy():
    cfg = _cfg()
    grass = open_gate(1.6) + [(-0.4, 0.4, 1.0, 1.2, 0.0, 0.12)]
    _b, a = _analyze(render_scene(grass, cfg=cfg), cfg=cfg)
    assert a.status is GateVerdict.OPEN
    # Sky: high pixels already 0 in the renderer; add a tall box above ceiling.
    sky = open_gate(1.6) + [(-0.4, 0.4, 2.0, 2.2, 1.6, 3.0)]
    _b, a2 = _analyze(render_scene(sky, cfg=cfg), cfg=cfg)
    assert a2.status is GateVerdict.OPEN


def test_visibility_and_bearing():
    cfg = _cfg()
    # Gap far to the right, partly out of FOV.
    boxes = _posts(1.6, z=3.0)
    # Shift posts to x ≈ 2.0 centre.
    shifted = []
    for x0, x1, z0, z1, h0, h1 in boxes:
        shifted.append((x0 + 2.0, x1 + 2.0, z0, z1, h0, h1))
    _b, a = _analyze(render_scene(shifted, cfg=cfg), cfg=cfg)
    assert a.status is not GateVerdict.OPEN


def test_extra_blockers_turn_open_into_partial():
    cfg = _cfg()
    depth = render_scene(open_gate(1.6), cfg=cfg)
    bev, a = _analyze(depth, cfg=cfg)
    assert a.status is GateVerdict.OPEN
    extra = np.zeros_like(bev.occupied)
    # Block the lane columns over the look-ahead.
    ix0 = int((a.x_left_m - cfg.x_min_m) / cfg.cell_m)
    ix1 = int((a.x_right_m - cfg.x_min_m) / cfg.cell_m)
    extra[:, ix0:ix1] = True
    a2 = analyze_gate_bev(bev, cfg, extra_blockers=extra)
    assert a2.status is not GateVerdict.OPEN


def test_quantisation_never_reports_wider_than_truth():
    cfg = _cfg()
    rng = np.random.RandomState(0)
    for _ in range(50):
        gap = 1.3 + rng.rand() * 0.8
        cx = (rng.rand() - 0.5) * 0.4
        half = 0.5 * gap
        boxes = [
            (cx - half - 0.1, cx - half, 2.95, 3.05, 0.16, 1.4),
            (cx + half, cx + half + 0.1, 2.95, 3.05, 0.16, 1.4),
        ]
        _b, a = _analyze(render_scene(boxes, cfg=cfg), cfg=cfg)
        if a.status is GateVerdict.OPEN:
            assert a.clear_width_m <= gap + 1e-9


def test_random_and_empty_frames_never_raise_or_open_on_zeros():
    cfg = _cfg()
    pose = _level_pose(cfg)
    for shape in ((H, W), (1, 1), (10, 10)):
        build_bev(np.zeros(shape, dtype=np.uint16), K, pose, cfg)
        build_bev(np.full(shape, 65535, dtype=np.uint16), K, pose, cfg)
    rng = np.random.RandomState(1)
    depth = rng.randint(0, 8000, size=(H, W), dtype=np.uint16)
    bev = build_bev(depth, K, pose, cfg)
    a = analyze_gate_bev(bev, cfg)
    assert a.status in GateVerdict
    zeros = build_bev(np.zeros((H, W), dtype=np.uint16), K, pose, cfg)
    assert analyze_gate_bev(zeros, cfg).status is not GateVerdict.OPEN


# ---------------------------------------------------------------------------
# Debouncer
# ---------------------------------------------------------------------------


def _closed_a(**kw):
    return GateAnalysis(
        status=GateVerdict.CLOSED,
        blocked_reason="closed",
        gate_z_m=3.0,
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=0.0,
        x_left_m=None,
        x_right_m=None,
        center_x_m=None,
        bearing_deg=None,
        free_runs=(),
        look_ahead_z_m=5.0,
        lane_valid_frac=None,
        **kw,
    )


def _open_a(center=0.0, gate_z=3.0, width=1.5, **kw):
    nx = GatePassConfig().nx
    col_free = kw.pop("column_free", np.ones(nx, dtype=bool))
    col_vis = kw.pop("column_visible", np.ones(nx, dtype=bool))
    col_occ = kw.pop("column_occupied", np.zeros(nx, dtype=bool))
    return GateAnalysis(
        status=GateVerdict.OPEN,
        blocked_reason="ok",
        gate_z_m=gate_z,
        barrier_score=80,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=width,
        x_left_m=center - width / 2,
        x_right_m=center + width / 2,
        center_x_m=center,
        bearing_deg=math.degrees(math.atan2(center, gate_z)),
        free_runs=((center - width / 2, center + width / 2),),
        look_ahead_z_m=gate_z + 2.0,
        lane_valid_frac=1.0,
        column_free=col_free,
        column_visible=col_vis,
        column_occupied=col_occ,
        **kw,
    )


def test_debouncer_closed_and_open_streaks():
    cfg = _cfg()
    d = GapDebouncer(cfg)
    now = 0.0
    for i in range(7):
        d.update(_closed_a(), frame_ts=i * 0.07, now=i * 0.07)
    assert not d.seen_closed
    d.update(_open_a(), frame_ts=7 * 0.07, now=7 * 0.07)  # PARTIAL-like break via OPEN
    d.update(
        GateAnalysis(
            status=GateVerdict.PARTIAL,
            blocked_reason="too_narrow",
            gate_z_m=3.0,
            barrier_score=40,
            barrier_x_min_m=-2.0,
            barrier_x_max_m=2.0,
            clear_width_m=0.6,
            x_left_m=-0.3,
            x_right_m=0.3,
            center_x_m=0.0,
            bearing_deg=0.0,
            free_runs=((-0.3, 0.3),),
            look_ahead_z_m=5.0,
            lane_valid_frac=1.0,
        ),
        frame_ts=8 * 0.07,
        now=8 * 0.07,
    )
    for i in range(7):
        d.update(_closed_a(), frame_ts=(9 + i) * 0.07, now=(9 + i) * 0.07)
    assert not d.seen_closed
    d.reset()
    for i in range(8):
        d.update(_closed_a(), frame_ts=i * 0.07, now=i * 0.07)
    assert d.seen_closed
    # Repeated frame_ts does not count.
    d.reset()
    for i in range(20):
        d.update(_closed_a(), frame_ts=1.0, now=1.0 + i)
    assert not d.seen_closed
    d.reset()
    for i in range(14):
        d.update(_open_a(center=0.0), frame_ts=i * 0.07, now=i * 0.07)
    assert not d.open_and_clear
    d.update(
        GateAnalysis(
            status=GateVerdict.UNKNOWN,
            blocked_reason="low_valid",
            gate_z_m=None,
            barrier_score=0,
            barrier_x_min_m=None,
            barrier_x_max_m=None,
            clear_width_m=0.0,
            x_left_m=None,
            x_right_m=None,
            center_x_m=None,
            bearing_deg=None,
            free_runs=(),
            look_ahead_z_m=None,
            lane_valid_frac=None,
        ),
        frame_ts=14 * 0.07,
        now=14 * 0.07,
    )
    assert d.open_streak == 0
    d.reset()
    for i in range(15):
        d.update(_open_a(center=0.0 if i < 8 else 0.35), frame_ts=i * 0.07, now=i * 0.07)
    assert not d.open_and_clear


# ---------------------------------------------------------------------------
# State machine
# ---------------------------------------------------------------------------


def _inp(now=0.0, **kw) -> GatePassInput:
    defaults = dict(
        now=now,
        request=None,
        armed=True,
        rc_live=True,
        sticks_neutral=True,
        sticks_neutral_s=1.0,
        phone_estop=False,
        other_mode_requested=False,
        charger_inhibit=False,
        pack_guard_block=False,
        depth_age_s=0.05,
        frame_ts=now - 0.02,
        analysis=_closed_a(),
        vision_fresh=True,
        stop_tier=(),
        person_hold_active=False,
        heading_deg=0.0,
        heading_age_s=0.02,
        heading_valid=True,
        yaw_rate_dps=0.0,
        left_mps=0.0,
        right_mps=0.0,
        wheel_age_s=0.02,
        commanded_mps=0.0,
        corridor_distance_m=4.0,
        in_calibration=False,
    )
    defaults.update(kw)
    return GatePassInput(**defaults)


def _step_watch_to_open(ctl: GatePassController, t0=0.0) -> float:
    cfg = ctl._cfg
    t = t0
    out = ctl.update(_inp(now=t, request=GatePassRequest.WATCH, analysis=_closed_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.WATCHING_CLOSED
    t += 0.07
    for i in range(cfg.closed_polls):
        out = ctl.update(_inp(now=t, analysis=_closed_a(), frame_ts=t - 0.02))
        t += 0.07
    assert ctl.state is GatePassState.WATCHING_OPEN
    return t


def test_watch_happy_path_to_complete():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    # OPEN, person clear, same gate.
    entered = 0
    exited = 0
    out = None
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        out = ctl.update(_inp(now=t, analysis=_open_a(center=0.0, gate_z=3.0), frame_ts=t - 0.02))
        entered += int(out.enter_gate_pass_mode)
        t += 0.07
    assert out.state is GatePassState.ALIGNING
    assert entered == 1
    # Creep in with falling z_gate, 3 handoff polls.
    z = 1.30
    for i in range(6):
        a = _open_a(center=0.0, gate_z=z)
        out = ctl.update(
            _inp(
                now=t,
                analysis=a,
                frame_ts=t - 0.02,
                yaw_rate_dps=0.0,
                left_mps=0.39,
                right_mps=0.39,
                heading_deg=0.0,
            )
        )
        t += 0.07
        z = max(1.05, z - 0.02)
        if out.state is GatePassState.COMMITTING:
            break
    assert out.state is GatePassState.COMMITTING
    assert out.drive
    # Drive D at 0.39 m/s.
    d = out.status.get("gate_z_m") or 1.3
    # travel from wheel speeds
    while out.state is GatePassState.COMMITTING:
        a = _open_a(center=0.0, gate_z=1.2)
        nx = cfg.nx
        col_free = np.ones(nx, dtype=bool)
        col_vis = np.ones(nx, dtype=bool)
        a = _open_a(
            center=0.0,
            gate_z=1.2,
            column_free=col_free,
            column_visible=col_vis,
            column_occupied=np.zeros(nx, dtype=bool),
        )
        out = ctl.update(
            _inp(
                now=t,
                analysis=a,
                frame_ts=t - 0.02,
                left_mps=0.39,
                right_mps=0.39,
                heading_deg=0.0,
                yaw_rate_dps=0.0,
            )
        )
        exited += int(out.exit_to_manual)
        t += 0.07
        if t > 40:
            break
    assert out.state is GatePassState.COMPLETE
    assert exited == 1
    assert not out.drive
    out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.IDLE


def test_already_open_two_step_go_and_refusals():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = 0.0
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.IDLE
    assert out.refused == "go"
    out = ctl.update(
        _inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=_open_a(), frame_ts=t - 0.02)
    )
    assert out.state is GatePassState.CONFIRM_OPEN
    t += 0.07
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_closed_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.CONFIRM_OPEN
    assert out.refused == "go"
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.ALIGNING
    assert out.enter_gate_pass_mode
    # New controller: GO after 15 s in CONFIRM_OPEN aborts.
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=_open_a(), frame_ts=t - 0.02))
    t = 16.0
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "confirm_timeout"


def test_watch_only_open_never_auto_starts():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.WATCH, analysis=_open_a(), frame_ts=t - 0.02))
    t += 0.07
    for _ in range(40):
        out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
        assert out.state in (
            GatePassState.WATCHING_CLOSED,
            GatePassState.WATCHING_OPEN,
            GatePassState.ABORTED,
        )
        assert out.state is not GatePassState.ALIGNING


def test_same_gate_rejects_nearer_or_outside_barrier():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    nearer = _open_a(center=0.0, gate_z=2.0)  # 1.0 m nearer than closed 3.0
    for _ in range(n):
        out = ctl.update(_inp(now=t, analysis=nearer, frame_ts=t - 0.02))
        t += 0.07
    assert out.state is GatePassState.WATCHING_OPEN
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    outside = _open_a(center=0.0, gate_z=3.0)
    outside = GateAnalysis(
        **{
            **outside.__dict__,
            "x_left_m": -3.0,
            "x_right_m": -1.6,
            "center_x_m": -2.3,
        }
    )
    for _ in range(n):
        out = ctl.update(_inp(now=t, analysis=outside, frame_ts=t - 0.02))
        t += 0.07
    assert out.state is GatePassState.WATCHING_OPEN


def test_person_clear_and_person_abort_zeroes_yaw():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    # The clear cone is person_clear_range_m (2.5 m since 2026-12-13, was 8.0).
    rng = cfg.person_clear_range_m
    det = StopTierDet("person", rng - 0.1)
    for _ in range(n):
        out = ctl.update(
            _inp(now=t, analysis=_open_a(), frame_ts=t - 0.02, stop_tier=(det,), vision_fresh=True)
        )
        t += 0.07
    assert out.state is GatePassState.WATCHING_OPEN
    # Unknown range blocks.
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    for _ in range(n):
        out = ctl.update(
            _inp(
                now=t,
                analysis=_open_a(),
                frame_ts=t - 0.02,
                stop_tier=(StopTierDet("person", None),),
            )
        )
        t += 0.07
    assert out.state is GatePassState.WATCHING_OPEN
    # Just past the cone does not block.
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    for _ in range(n):
        out = ctl.update(
            _inp(
                now=t,
                analysis=_open_a(),
                frame_ts=t - 0.02,
                stop_tier=(StopTierDet("goat", rng + 0.1),),
            )
        )
        t += 0.07
    assert out.state is GatePassState.ALIGNING
    # Person in ALIGNING aborts and zeroes yaw.
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.4, gate_z=2.5),
            frame_ts=t - 0.02,
            stop_tier=(StopTierDet("person", rng - 0.5),),
        )
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "person"
    assert out.yaw_cmd == 0.0
    assert out.v_cmd == 0.0
    assert not out.drive


def test_vision_fresh_false_never_clears_person_gate():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 4)
    for _ in range(n):
        out = ctl.update(
            _inp(
                now=t,
                analysis=_open_a(),
                frame_ts=t - 0.02,
                vision_fresh=False,
                stop_tier=(),
            )
        )
        t += 0.07
    assert out.state is GatePassState.WATCHING_OPEN
    assert out.state is not GatePassState.ALIGNING


def _drive_to(state: GatePassState, aligning=True) -> tuple[GatePassController, float]:
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    assert ctl.state is GatePassState.ALIGNING
    if state is GatePassState.ALIGNING:
        return ctl, t
    for _ in range(8):
        out = ctl.update(
            _inp(
                now=t,
                analysis=_open_a(center=0.0, gate_z=1.20),
                frame_ts=t - 0.02,
                yaw_rate_dps=0.0,
                heading_deg=0.0,
                left_mps=0.39,
                right_mps=0.39,
            )
        )
        t += 0.07
        if out.state is GatePassState.COMMITTING:
            return ctl, t
    raise AssertionError(f"did not reach COMMITTING, last {ctl.state}")


@pytest.mark.parametrize("phase", [GatePassState.ALIGNING, GatePassState.COMMITTING])
@pytest.mark.parametrize(
    "reason,kwargs",
    [
        ("stick", dict(sticks_neutral=False)),
        ("disarm", dict(armed=False)),
        ("phone_estop", dict(phone_estop=True)),
        ("mode_change", dict(other_mode_requested=True)),
        ("rc_stale", dict(rc_live=False)),
        ("depth_stale", dict(depth_age_s=0.9)),
        ("vision_stale", dict(vision_fresh=False)),
        ("heading_stale", dict(heading_valid=False)),
        ("odometry_stale", dict(left_mps=None, right_mps=None)),
        ("charger", dict(charger_inhibit=True)),
        ("pack_guard", dict(pack_guard_block=True)),
        ("person", dict(person_hold_active=True)),
        ("corridor_obstacle", dict(corridor_distance_m=0.4)),
        ("corridor_unmeasured", dict(corridor_distance_m=None)),
        ("operator_cancel", dict(request=GatePassRequest.CANCEL)),
    ],
)
def test_abort_reasons_in_driving_states(phase, reason, kwargs):
    ctl, t = _drive_to(phase)
    extra = dict(kwargs)
    base = dict(
        now=t,
        analysis=_open_a(center=0.0, gate_z=1.20),
        frame_ts=t - 0.02,
        heading_deg=0.0,
        left_mps=0.39,
        right_mps=0.39,
    )
    base.update(extra)
    out = ctl.update(_inp(**base))
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == reason
    assert not out.drive
    assert out.exit_to_manual


def test_analysis_none_aborts_depth_stale():
    ctl, t = _drive_to(GatePassState.ALIGNING)
    out = ctl.update(_inp(now=t, analysis=None, frame_ts=t - 0.02))
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "depth_stale"
    ctl, t = _drive_to(GatePassState.COMMITTING)
    out = ctl.update(_inp(now=t, analysis=None, frame_ts=t - 0.02))
    assert out.exit_reason == "depth_stale"


def test_corridor_inf_is_unmeasured():
    ctl, t = _drive_to(GatePassState.COMMITTING)
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=t - 0.02,
            corridor_distance_m=float("inf"),
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    assert out.exit_reason == "corridor_unmeasured"


def test_handoff_needs_three_polls_and_not_aligned():
    ctl, t = _drive_to(GatePassState.ALIGNING)
    a = _open_a(center=0.0, gate_z=1.20)
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.39, right_mps=0.39)
    )
    t += 0.07
    assert out.state is GatePassState.ALIGNING
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.39, right_mps=0.39)
    )
    t += 0.07
    assert out.state is GatePassState.ALIGNING
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.39, right_mps=0.39)
    )
    assert out.state is GatePassState.COMMITTING
    # Too close without being centred.
    ctl, t = _drive_to(GatePassState.ALIGNING)
    a = _open_a(center=0.20, gate_z=0.99)
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0)
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "not_aligned"


def test_commit_too_long_aborts_before_committing():
    cfg = _cfg(camera_to_rear_m=4.5, max_commit_distance_m=5.5, heading_abort_deg=1.0, handoff_max_offset_m=0.02)
    # 1 deg * travel may fail geometric budget. Build a config that passes budget
    # but D = 1.20 + 4.5 + clear_past (4.9) = 10.6 > the explicit 5.5 cap.
    # travel = 1.30+4.5=5.8, tan(0.5deg)*5.8+0.02 must be <= 0.215.
    cfg = GatePassConfig(
        camera_to_rear_m=4.5,
        heading_abort_deg=0.5,
        handoff_max_offset_m=0.02,
        max_commit_distance_m=5.5,
    )
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.WATCH, analysis=_closed_a(), frame_ts=t - 0.02))
    t += 0.07
    for _ in range(cfg.closed_polls):
        ctl.update(_inp(now=t, analysis=_closed_a(), frame_ts=t - 0.02))
        t += 0.07
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    assert ctl.state is GatePassState.ALIGNING
    a = _open_a(center=0.0, gate_z=1.20)
    out = None
    for _ in range(cfg.handoff_polls):
        out = ctl.update(
            _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.2, right_mps=0.2)
        )
        t += 0.07
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "commit_too_long"


def test_committing_stall_collision_heading_timeout_lane_blocked():
    ctl, t = _drive_to(GatePassState.COMMITTING)
    # Reverse on first committing tick of a fresh controller path: already in COMMITTING,
    # previous mean may be 0.39 from the handoff ticks. Reverse -> collision.
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=t - 0.02,
            left_mps=-0.2,
            right_mps=-0.2,
            heading_deg=0.0,
        )
    )
    assert out.exit_reason == "collision"
    assert not out.drive

    ctl, t = _drive_to(GatePassState.COMMITTING)
    # Stall against commit_speed_mps: sit at 0 for 0.5 s.
    out = None
    t_end = t + 0.80
    while t < t_end:
        out = ctl.update(
            _inp(
                now=t,
                analysis=_open_a(center=0.0, gate_z=1.2),
                frame_ts=t - 0.02,
                left_mps=0.0,
                right_mps=0.0,
                heading_deg=0.0,
            )
        )
        t += 0.07
        if out.state is GatePassState.ABORTED:
            break
    assert out.exit_reason == "stall"

    ctl, t = _drive_to(GatePassState.COMMITTING)
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=t - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=3.2,
        )
    )
    assert out.exit_reason == "heading_deviation"

    ctl, t = _drive_to(GatePassState.COMMITTING)
    # Sudden drop from moving to ~0: first establish motion, then drop.
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=t - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    t += 0.07
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=t - 0.02,
            left_mps=0.0,
            right_mps=0.0,
            heading_deg=0.0,
        )
    )
    assert out.exit_reason == "collision"

    ctl, t = _drive_to(GatePassState.COMMITTING)
    nx = GatePassConfig().nx
    col_free = np.zeros(nx, dtype=bool)
    col_vis = np.ones(nx, dtype=bool)
    a = _open_a(center=0.0, gate_z=1.2, width=1.5, column_free=col_free, column_visible=col_vis)
    out = ctl.update(
        _inp(
            now=t,
            analysis=a,
            frame_ts=t - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    assert out.exit_reason == "lane_blocked"

    # UNKNOWN visible column.
    ctl, t = _drive_to(GatePassState.COMMITTING)
    col_free = np.ones(nx, dtype=bool)
    # Punch the committed lane columns to not-free but still visible.
    a0 = _open_a(center=0.0, gate_z=1.2, width=1.5)
    # After handoff the lane was from the 1.20 m OPEN analysis (center 0, width 1.5).
    ix0 = int((a0.x_left_m - 0.05 - (-3.0)) / 0.05)
    ix1 = int((a0.x_right_m - (-3.0)) / 0.05)
    col_free[ix0:ix1] = False
    a = _open_a(center=0.0, gate_z=1.2, width=1.5, column_free=col_free, column_visible=np.ones(nx, dtype=bool))
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, left_mps=0.39, right_mps=0.39, heading_deg=0.0)
    )
    assert out.exit_reason == "lane_blocked"


def test_commit_timeout_jumps_ahead():
    ctl, t = _drive_to(GatePassState.COMMITTING)
    cfg = ctl._cfg
    timeout = min(
        cfg.commit_timeout_max_s,
        (ctl._commit_d / max(1e-6, cfg.commit_speed_mps)) * 1.5 + 2.0,
    )
    # _drive_to returns one step after commit_since.
    jump = t + timeout + 1.0
    out = ctl.update(
        _inp(
            now=jump,
            analysis=_open_a(center=0.0, gate_z=1.2),
            frame_ts=jump - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "commit_timeout"


def test_collision_on_first_committing_tick_with_reverse():
    """Reverse wheel speed on the first COMMITTING tick is collision, not stall."""
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = _step_watch_to_open(ctl)
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    a = _open_a(center=0.0, gate_z=1.20)
    for _ in range(cfg.handoff_polls - 1):
        ctl.update(
            _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.0, right_mps=0.0)
        )
        t += 0.07
    # Last handoff poll enters COMMITTING with 0 speed (no reverse yet).
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, yaw_rate_dps=0.0, heading_deg=0.0, left_mps=0.0, right_mps=0.0)
    )
    t += 0.07
    assert out.state is GatePassState.COMMITTING
    out = ctl.update(
        _inp(now=t, analysis=a, frame_ts=t - 0.02, left_mps=-0.1, right_mps=-0.1, heading_deg=0.0)
    )
    assert out.exit_reason == "collision"


def test_abort_beats_simultaneous_go():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=_open_a(), frame_ts=t - 0.02))
    t += 0.07
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    out = ctl.update(
        _inp(
            now=t,
            request=GatePassRequest.GO,
            analysis=_open_a(),
            frame_ts=t - 0.02,
            phone_estop=True,
        )
    )
    assert out.state is GatePassState.ABORTED
    assert not out.drive
    assert out.exit_reason == "phone_estop"


def test_start_gates_refuse_watch_and_already_open():
    cfg = _cfg()
    cases = [
        ("disarm", dict(armed=False)),
        ("rc_stale", dict(rc_live=False)),
        ("stick", dict(sticks_neutral=False)),
        ("phone_estop", dict(phone_estop=True)),
        ("charger", dict(charger_inhibit=True)),
        ("pack_guard", dict(pack_guard_block=True)),
        ("depth_stale", dict(analysis=None)),
        ("vision_stale", dict(vision_fresh=False)),
        ("heading_stale", dict(heading_valid=False)),
        ("odometry_stale", dict(left_mps=None)),
        ("person", dict(person_hold_active=True)),
        ("mode_change", dict(in_calibration=True)),
    ]
    for reason, kw in cases:
        for req in (GatePassRequest.WATCH, GatePassRequest.ALREADY_OPEN):
            ctl = GatePassController(cfg)
            out = ctl.update(_inp(now=0.0, request=req, **kw))
            assert out.state is GatePassState.IDLE
            assert out.refused == reason, (req, reason, out.refused)


def test_invariants_on_random_sequence():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    rng = np.random.RandomState(2)
    t = 0.0
    for i in range(2000):
        req = rng.choice([None, GatePassRequest.WATCH, GatePassRequest.GO, GatePassRequest.CANCEL, GatePassRequest.ALREADY_OPEN])
        status = list(GateVerdict)[int(rng.randint(0, len(GateVerdict)))]
        if status is GateVerdict.OPEN:
            analysis = _open_a(center=float(rng.randn()) * 0.1, gate_z=1.5 + rng.rand() * 2)
        elif status is GateVerdict.CLOSED:
            analysis = _closed_a()
        else:
            analysis = GateAnalysis(
                status=status,
                blocked_reason="too_narrow",
                gate_z_m=3.0,
                barrier_score=40,
                barrier_x_min_m=-2.0,
                barrier_x_max_m=2.0,
                clear_width_m=0.5,
                x_left_m=-0.25,
                x_right_m=0.25,
                center_x_m=0.0,
                bearing_deg=0.0,
                free_runs=((-0.25, 0.25),),
                look_ahead_z_m=5.0,
                lane_valid_frac=0.5,
            )
        if rng.rand() < 0.05:
            analysis = None
        out = ctl.update(
            _inp(
                now=t,
                request=req,
                analysis=analysis,
                frame_ts=t - 0.02 if rng.rand() > 0.1 else t - 1.0,
                armed=bool(rng.rand() > 0.05),
                rc_live=bool(rng.rand() > 0.05),
                sticks_neutral=bool(rng.rand() > 0.1),
                sticks_neutral_s=float(rng.rand()),
                phone_estop=bool(rng.rand() < 0.03),
                vision_fresh=bool(rng.rand() > 0.1),
                heading_deg=float(rng.randn()) * 5,
                left_mps=float(rng.randn()) * 0.2,
                right_mps=float(rng.randn()) * 0.2,
                corridor_distance_m=None if rng.rand() < 0.05 else 3.0,
            )
        )
        t += 0.05
        assert 0.0 <= out.v_cmd <= cfg.creep_v_cmd + 1e-12
        assert abs(out.yaw_cmd) <= cfg.pivot_yaw_max + 1e-12
        assert math.isfinite(out.v_cmd) and math.isfinite(out.yaw_cmd)
        if not out.drive:
            assert out.v_cmd == 0.0 and out.yaw_cmd == 0.0
        if out.drive:
            assert out.state in (GatePassState.ALIGNING, GatePassState.COMMITTING)


def test_import_hygiene():
    import ast

    import pi_app.control.gate_pass as mod

    tree = ast.parse(Path(mod.__file__).read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name.split(".")[0] for alias in node.names)
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split(".")[0])
            imported.add(node.module)
    assert "depthai" not in imported
    assert "config" not in imported
    assert "pi_app.hardware" not in imported
    assert "time" not in imported


@pytest.mark.parametrize("scene", ["closed", "partial", "open"])
def test_15_percent_dropout_keeps_verdict_or_fails_closed(scene):
    """15 % random pixel dropout (the replay expectation): same verdict, or
    UNKNOWN "low_valid" (min_valid_frac stays 0.40); never a new OPEN."""
    cfg = _cfg()
    boxes = {
        "closed": closed_gate(3.0),
        "partial": open_gate(0.6, z=3.0),
        "open": open_gate(1.6, z=3.0),
    }[scene]
    depth = render_scene(boxes, cfg=cfg)
    _b, base = _analyze(depth, cfg=cfg)
    valid = np.flatnonzero((depth >= cfg.depth_min_mm) & (depth <= cfg.depth_max_mm))
    for seed in range(10):
        rng = np.random.RandomState(seed)
        punched = depth.copy()
        punched.ravel()[rng.choice(valid, size=int(round(0.15 * valid.size)), replace=False)] = 0
        _b, a = _analyze(punched, cfg=cfg)
        if a.status is not base.status:
            assert a.status is GateVerdict.UNKNOWN and a.blocked_reason == "low_valid", (scene, seed, a.status)
        if a.status is GateVerdict.OPEN:
            assert a.clear_width_m <= base.clear_width_m + 1e-9


def test_snapshot_regression_if_present():
    root = Path(__file__).resolve().parents[2]
    folder = root / "docs" / "data" / "gate_snapshots"
    mapping = {
        "gate_snap.npz": GateVerdict.CLOSED,
        "gate_partial.npz": GateVerdict.PARTIAL,
        "gate_open.npz": GateVerdict.OPEN,
    }
    if not folder.exists():
        pytest.skip("docs/data/gate_snapshots missing")
    cfg = _cfg()
    pose = _level_pose(cfg)
    import json

    for name, want in mapping.items():
        path = folder / name
        if not path.exists():
            pytest.skip(f"{path} missing")
        data = np.load(path, allow_pickle=False)
        depth = data["depth"]
        meta = json.loads(data["meta"].item())
        bev = build_bev(depth, tuple(meta["intrinsics"]), pose, cfg)
        a = analyze_gate_bev(bev, cfg)
        assert a.status is want, (name, a.status, a.blocked_reason, a.clear_width_m)


# ---------------------------------------------------------------------------
# Review fixes (2026-12-12): ray-based free evidence, entry tick, commit end
# ---------------------------------------------------------------------------


def _dark(base: list, obj: tuple, cfg: GatePassConfig) -> np.ndarray:
    """Render base + obj, then zero the obj pixels: an object that returns no depth."""
    plain = render_scene(base, cfg=cfg)
    with_obj = render_scene(base + [obj], cfg=cfg)
    out = with_obj.copy()
    out[with_obj != plain] = 0
    return out


@pytest.mark.parametrize(
    "obj",
    [
        (-0.25, 0.25, 2.6, 2.9, 0.0, 1.0),  # at the gate plane, centre
        (-0.70, -0.30, 1.3, 1.7, 0.0, 1.0),  # off-axis, near
        (-0.25, 0.25, 1.9, 2.3, 0.0, 1.0),
        (0.20, 0.60, 2.0, 2.3, 0.0, 1.7),
    ],
)
def test_dark_object_in_lane_is_never_open(obj):
    """A black or shiny object with no depth return leaves UNKNOWN cells, never OPEN.

    Before the fix a far return in the same x-column freed every nearer cell
    of that column, though the ray crossed other columns; and half the near
    cells could be UNKNOWN. Both objects at the gate plane and off-axis read OPEN.
    """
    cfg = _cfg()
    base = open_gate(1.6, z=3.0)
    _b, a0 = _analyze(render_scene(base, cfg=cfg), cfg=cfg)
    assert a0.status is GateVerdict.OPEN
    _b, a = _analyze(_dark(base, obj, cfg), cfg=cfg)
    assert a.status is not GateVerdict.OPEN, (a.blocked_reason, a.x_left_m, a.x_right_m)


def test_far_return_frees_only_cells_on_its_own_bearing():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = np.zeros((H, W), dtype=np.uint16)
    u = int(CX + 0.3 * FX)  # bearing x/z = 0.3
    depth[int(CY) - 5, u] = 5000  # 5 m, above the ground floor, below the ceiling
    bev = build_bev(depth, K, pose, cfg)
    free = bev.cells == int(BevCell.FREE)
    z_c = 2.025  # a cell centre, away from cell edges
    iz = int(math.floor((z_c - cfg.z_min_m) / cfg.cell_m))
    on_ray = int(math.floor((0.3 * z_c - cfg.x_min_m) / cfg.cell_m))
    off_ray = int(math.floor((1.5 + 0.025 - cfg.x_min_m) / cfg.cell_m))  # the hit's x-column, nearer in
    assert free[iz, on_ray]
    assert not free[iz, off_ray]
    # Cells outside the camera FOV are never FREE.
    assert bev.in_fov is not None
    assert not free[~bev.in_fov].any()


def test_committing_clean_pass_never_lane_blocked_and_dark_object_is():
    """Through a clean open gate the live lane check holds to D; a hole in view aborts."""
    cfg = _cfg()
    ctl = GatePassController(cfg)
    ctl._lane_left, ctl._lane_right = -0.6, 0.6
    d = 1.30 + cfg.camera_to_rear_m + cfg.clear_past_m
    travel = 0.0
    while travel < d - 0.05:
        g = 1.30 - travel
        boxes = open_gate(1.35, z=g) if g > 0.3 else []
        _b, a = _analyze(render_scene(boxes, cfg=cfg), cfg=cfg, committed=d - travel)
        assert not ctl._commit_lane_blocked(a), (travel, a.blocked_reason)
        travel += 0.1
    # Half way, a no-depth object in the lane ahead.
    g = 1.30 - 0.5
    base = open_gate(1.35, z=g)
    dark = _dark(base, (-0.25, 0.25, 1.5, 1.8, 0.0, 1.0), cfg)
    _b, a = _analyze(dark, cfg=cfg, committed=d - 0.5)
    assert ctl._commit_lane_blocked(a)


def test_complete_wins_over_empty_analysis_at_distance():
    ctl, t = _drive_to(GatePassState.COMMITTING)
    ctl._travel_m = ctl._commit_d  # distance reached on this tick
    empty = GateAnalysis(
        status=GateVerdict.UNKNOWN, blocked_reason="no_gate_plane", gate_z_m=None, barrier_score=0,
        barrier_x_min_m=None, barrier_x_max_m=None, clear_width_m=0.0, x_left_m=None,
        x_right_m=None, center_x_m=None, bearing_deg=None, free_runs=(), look_ahead_z_m=None,
        lane_valid_frac=None,
    )
    out = ctl.update(
        _inp(now=t, analysis=empty, frame_ts=t - 0.02, left_mps=0.39, right_mps=0.39, heading_deg=0.0)
    )
    assert out.state is GatePassState.COMPLETE
    assert out.exit_reason == "complete"


@pytest.mark.parametrize(
    "reason,kwargs",
    [
        ("corridor_unmeasured", dict(corridor_distance_m=None)),
        ("corridor_obstacle", dict(corridor_distance_m=0.5)),
        ("depth_stale", dict(depth_age_s=0.9)),
        ("odometry_stale", dict(wheel_age_s=1.0)),
    ],
)
def test_start_tick_runs_the_driving_checks(reason, kwargs):
    """The tick that enters ALIGNING drives, so it must pass every driving abort first."""
    cfg = _cfg()
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    # Watch path: waits (no start, no abort) while the check fails, starts once it
    # holds. Stale odometry already ends a watch on its own (the moved guard).
    if reason != "odometry_stale":
        ctl = GatePassController(cfg)
        t = _step_watch_to_open(ctl)
        for _ in range(n):
            out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02, **kwargs))
            t += 0.07
            assert not out.drive
        assert out.state is GatePassState.WATCHING_OPEN
        out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        assert out.state is GatePassState.ALIGNING
    # Two-step GO: abort beats GO.
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=_open_a(), frame_ts=t - 0.02))
    t += 0.07
    for _ in range(n):
        ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02))
        t += 0.07
    out = ctl.update(
        _inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02, **kwargs)
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == reason
    assert not out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0
    assert not out.enter_gate_pass_mode


def test_watch_rolling_back_counts_as_moved():
    ctl = GatePassController(_cfg())
    t = _step_watch_to_open(ctl)
    out = None
    for _ in range(3):
        out = ctl.update(_inp(now=t, analysis=_closed_a(), frame_ts=t - 0.02, left_mps=-0.3, right_mps=-0.3))
        t += 0.07
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "robot_moved"


def test_gate_track_aborts_on_a_gate_jump():
    """z_gate must move with wheel travel; before the fix the 0.5 s reference never aged.

    With a 0.5 s window at 0.39 m/s the check catches a jump of the tracked
    plane (> 0.3 m against the wheels), not a plane that slowly stops moving.
    """
    # Robot stopped (wheels 0); after 0.5 s the gate plane reads 0.6 m nearer.
    ctl, t = _drive_to(GatePassState.ALIGNING)
    out = None
    for i in range(20):
        z = 3.0 if i < 8 else 2.4
        out = ctl.update(
            _inp(now=t, analysis=_open_a(gate_z=z), frame_ts=t - 0.02, left_mps=0.0, right_mps=0.0)
        )
        t += 0.07
        if out.state is GatePassState.ABORTED:
            break
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "gate_track"
    # Consistent approach: no abort.
    ctl, t = _drive_to(GatePassState.ALIGNING)
    z = 3.0
    for _ in range(20):
        out = ctl.update(
            _inp(now=t, analysis=_open_a(gate_z=z), frame_ts=t - 0.02, left_mps=0.39, right_mps=0.39)
        )
        t += 0.07
        z -= 0.39 * 0.07
    assert out.state is GatePassState.ALIGNING


def test_go_outside_confirm_open_is_refused():
    ctl = GatePassController(_cfg())
    t = _step_watch_to_open(ctl)
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.WATCHING_OPEN
    assert out.refused == "go"
    assert not out.drive


def test_geometry_caches_are_bounded():
    import pi_app.control.gate_pass as mod

    cfg = _cfg()
    depth = render_scene(open_gate(1.6), cfg=cfg)
    for i in range(12):
        pose = camera_pose_with_pitch_deg(0.2 * (i + 1), cfg)
        build_bev(depth, K, pose, cfg)
    assert len(mod._PIXEL_COEFF_CACHE) <= mod._CACHE_MAX
    assert len(mod._XN_YN_CACHE) <= mod._CACHE_MAX
    assert len(mod._CELL_BIN_CACHE) <= mod._CACHE_MAX


# ---------------------------------------------------------------------------
# Tracked search window: ALIGNING -> COMMITTING handoff on rendered frames
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("gap", [1.35, 1.6])
def test_rendered_gate_at_handoff_distance_is_open(gap):
    """At the handoff only the tracked window finds the gate; acquisition keeps 1.5 m."""
    cfg = _cfg()
    bev = _bev(render_scene(open_gate(gap, z=1.30), cfg=cfg), cfg=cfg)
    a = analyze_gate_bev(bev, cfg, track_gate_z_m=1.30)
    assert a.status is GateVerdict.OPEN, (a.blocked_reason, a.barrier_score)
    assert a.gate_z_m is not None and cfg.handoff_min_z_m <= a.gate_z_m <= cfg.handoff_z_m
    assert abs(a.center_x_m) <= cfg.handoff_max_offset_m
    assert a.clear_width_m <= gap + 1e-9
    acq = analyze_gate_bev(bev, cfg)
    assert acq.status is GateVerdict.UNKNOWN and acq.blocked_reason == "no_gate_plane"


def test_tracked_window_keeps_every_column_test():
    """The tracked window changes only the plane search: a hole is still not OPEN."""
    cfg = _cfg()
    base = open_gate(1.35, z=1.30)
    dark = _dark(base, (-0.20, 0.20, 0.95, 1.10, 0.0, 0.8), cfg)
    a = analyze_gate_bev(_bev(dark, cfg=cfg), cfg, track_gate_z_m=1.30)
    assert a.status is not GateVerdict.OPEN
    solid = render_scene(base + [(-0.20, 0.20, 0.95, 1.10, 0.0, 0.8)], cfg=cfg)
    a = analyze_gate_bev(_bev(solid, cfg=cfg), cfg, track_gate_z_m=1.30)
    assert a.status is not GateVerdict.OPEN
    # Low valid fraction still fails closed with a hint.
    a = analyze_gate_bev(_bev(np.zeros((H, W), dtype=np.uint16), cfg=cfg), cfg, track_gate_z_m=1.30)
    assert a.status is GateVerdict.UNKNOWN
    # A hint never reaches outside its window: a gate at 3 m is not found from 1.3 m.
    a = analyze_gate_bev(_bev(render_scene(open_gate(1.6, z=3.0), cfg=cfg), cfg=cfg), cfg, track_gate_z_m=1.30)
    assert a.status is GateVerdict.UNKNOWN and a.blocked_reason == "no_gate_plane"


def test_config_rejects_bad_track_window():
    with pytest.raises(ValueError):
        GatePassConfig(track_min_gate_score=0)
    with pytest.raises(ValueError):
        GatePassConfig(track_min_gate_score=25, min_gate_score=20)
    with pytest.raises(ValueError):
        GatePassConfig(gate_track_below_m=-0.1)


def _sim_pass(frame_at, g0=2.4, max_ticks=400, yaw_rate_at=None, cfg=None):
    """Closed loop on rendered frames, as Phase 2 will call the module.

    frame_at(g, state) gives the depth frame with the gate posts at true
    distance g. The caller passes `gate_search_hint_m` in ALIGNING and the
    remaining travel in COMMITTING. The wheels follow the commanded creep
    (0.39 m/s), and g shrinks by the wheel travel. Bearings stay near 0, so
    rotation is not modelled. Returns (controller, trace, last output).
    """
    cfg = _cfg() if cfg is None else cfg
    ctl = GatePassController(cfg)
    t, g, wheel = 0.0, g0, 0.0
    trace = []

    def analyse():
        bev = _bev(frame_at(g, ctl.state), cfg=cfg)
        committed = None
        if ctl.state is GatePassState.COMMITTING:
            committed = max(1e-3, ctl._commit_d - ctl._travel_m)
        return analyze_gate_bev(
            bev, cfg, committed_distance_m=committed, track_gate_z_m=ctl.gate_search_hint_m
        )

    out = ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=analyse(), frame_ts=t - 0.02))
    assert out.state is GatePassState.CONFIRM_OPEN
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for i in range(n + 1):
        t += 0.07
        req = GatePassRequest.GO if i == n else None
        out = ctl.update(_inp(now=t, request=req, analysis=analyse(), frame_ts=t - 0.02))
    assert out.state is GatePassState.ALIGNING, (out.state, out.exit_reason)
    trace.append((out.state, out.status.get("gate_z_m"), g, out))
    for k in range(max_ticks):
        t += 0.07
        g -= wheel * 0.07
        state_before = ctl.state
        a = analyse()
        yaw_rate = 0.0 if yaw_rate_at is None else yaw_rate_at(state_before, a)
        out = ctl.update(
            _inp(
                now=t, analysis=a, frame_ts=t - 0.02, heading_deg=0.0, yaw_rate_dps=yaw_rate,
                left_mps=wheel, right_mps=wheel,
            )
        )
        trace.append((out.state, a.gate_z_m, g, out, state_before, a))
        wheel = 0.39 if (out.drive and out.v_cmd > 0.0) else 0.0
        if out.state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            break
    return ctl, trace, out


def _gate_frame(gap):
    cache = {}

    def frame(g, _state):
        key = round(g, 4)
        if key not in cache:
            cfg = _cfg()
            cache[key] = render_scene(open_gate(gap, z=g) if g > 0.3 else [], cfg=cfg)
        return cache[key]

    return frame


def _handoff_tick(trace):
    for i, row in enumerate(trace[1:], start=1):
        if row[0] is GatePassState.COMMITTING and row[4] is GatePassState.ALIGNING:
            return i, row
    return None, None


@pytest.mark.parametrize("gap", [1.35, 1.5])
def test_end_to_end_aligning_committing_complete_on_rendered_frames(gap):
    """The pass reaches COMPLETE: tracked window to 1.30 m, 3-poll handoff, commit D."""
    cfg = _cfg()
    ctl, trace, out = _sim_pass(_gate_frame(gap))
    assert out.state is GatePassState.COMPLETE, (out.state, out.exit_reason)
    assert out.exit_to_manual and not out.drive
    i, row = _handoff_tick(trace)
    assert i is not None
    a = row[5]
    assert a.status is GateVerdict.OPEN
    assert cfg.handoff_min_z_m <= a.gate_z_m <= cfg.handoff_z_m
    # The 3 polls before and at the handoff were all OPEN at <= handoff_z_m.
    last3 = [r[5] for r in trace[i - 2 : i + 1]]
    assert all(x.status is GateVerdict.OPEN and x.gate_z_m <= cfg.handoff_z_m for x in last3)
    # Every ALIGNING poll was OPEN (no single-frame dropouts on a clean scene).
    aligning = [r for r in trace[1:] if r[4] is GatePassState.ALIGNING]
    assert all(r[5].status is GateVerdict.OPEN for r in aligning)
    # The commit ends behind the gate: posts (true z) + camera_to_rear + clear_past.
    assert ctl._commit_d <= cfg.max_commit_distance_m
    assert ctl._commit_d >= row[2] - 0.10 + cfg.camera_to_rear_m


def test_wide_gate_posts_leave_fov_early_aborts_gap_lost():
    """With wide_handoff disabled, a 2.4 m gap loses both posts near 2 m and fails closed."""
    cfg = _cfg(wide_handoff_enabled=False)
    _ctl, trace, out = _sim_pass(_gate_frame(2.4), g0=2.6, cfg=cfg)
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "gap_lost"
    assert not out.drive and out.v_cmd == 0.0 and out.exit_to_manual
    assert all(r[0] is not GatePassState.COMMITTING for r in trace)
    assert trace[-1][2] > cfg.handoff_z_m


@pytest.mark.parametrize("gap", [2.4, 2.7])
def test_wide_gate_fov_aware_handoff_completes_cleanly(gap):
    """Centered wide farm gates (>= 1.80 m) commit before posts leave OAK-D FOV and COMPLETE."""
    cfg = _cfg()
    ctl, trace, out = _sim_pass(_gate_frame(gap), g0=3.1, cfg=cfg)
    assert out.state is GatePassState.COMPLETE, (gap, out.state, out.exit_reason)
    assert out.exit_to_manual and not out.drive
    i, row = _handoff_tick(trace)
    assert i is not None
    a = row[5]
    assert a.status is GateVerdict.OPEN
    assert a.gate_z_m <= cfg.wide_handoff_z_m
    assert ctl._commit_d <= cfg.max_commit_distance_m


def _ground_mismatch_a(gate_z=2.5) -> GateAnalysis:
    return GateAnalysis(
        status=GateVerdict.UNKNOWN,
        blocked_reason="ground_mismatch",
        gate_z_m=gate_z,
        barrier_score=0,
        barrier_x_min_m=None,
        barrier_x_max_m=None,
        clear_width_m=0.0,
        x_left_m=None,
        x_right_m=None,
        center_x_m=None,
        bearing_deg=None,
        free_runs=(),
        look_ahead_z_m=None,
        lane_valid_frac=None,
    )


def test_wide_gate_16ft_rollout_commits_8_73_and_stops_for_corridor_obstacle():
    """A 2.7 m red-gate handoff rolls to 2.7 + 1.13 + 4.9 = 8.73 m.

    The live corridor check still aborts mid-rollout. Mast height stays 1.50 m.
    """
    cfg = GatePassConfig()
    assert cfg.clear_past_m == pytest.approx(4.9)
    assert cfg.max_commit_distance_m == pytest.approx(10.0)
    assert cfg.obstacle_max_height_m == pytest.approx(1.50)
    GatePassConfig(max_commit_distance_m=12.0)
    with pytest.raises(ValueError, match="max_commit_distance_m"):
        GatePassConfig(max_commit_distance_m=12.01)

    ctl, t = _drive_to(GatePassState.ALIGNING)
    a = _open_a(center=0.0, gate_z=2.7, width=2.7)
    out = None
    for _ in range(cfg.handoff_polls):
        out = ctl.update(
            _inp(
                now=t,
                analysis=a,
                frame_ts=t - 0.02,
                yaw_rate_dps=0.0,
                heading_deg=0.0,
                left_mps=0.39,
                right_mps=0.39,
            )
        )
        t += 0.07
    assert out.state is GatePassState.COMMITTING, (out.state, out.exit_reason)
    assert ctl._commit_d == pytest.approx(2.7 + 1.13 + 4.9)
    for _ in range(20):
        out = ctl.update(
            _inp(
                now=t,
                analysis=a,
                frame_ts=t - 0.02,
                yaw_rate_dps=0.0,
                heading_deg=0.0,
                left_mps=0.39,
                right_mps=0.39,
                corridor_distance_m=4.0,
            )
        )
        t += 0.07
        assert out.state is GatePassState.COMMITTING
    assert 0.0 < ctl._travel_m < ctl._commit_d
    out = ctl.update(
        _inp(
            now=t,
            analysis=a,
            frame_ts=t - 0.02,
            yaw_rate_dps=0.0,
            heading_deg=0.0,
            left_mps=0.39,
            right_mps=0.39,
            corridor_distance_m=0.5,
        )
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "corridor_obstacle"
    assert not out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0


def test_aligning_ground_mismatch_holds_neutral_then_gap_lost():
    """Two pasture-pitch frames do not abort. Half a second of them does.

    COMMITTING still aborts on the first ground_mismatch frame.
    """
    cfg = GatePassConfig()
    assert cfg.align_ground_mismatch_abort_s == pytest.approx(0.5)

    ctl, t = _drive_to(GatePassState.ALIGNING)
    for _ in range(2):
        out = ctl.update(
            _inp(
                now=t,
                analysis=_ground_mismatch_a(),
                frame_ts=t - 0.02,
                left_mps=0.39,
                right_mps=0.39,
                heading_deg=0.0,
            )
        )
        assert out.state is GatePassState.ALIGNING
        assert out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0
        t += 0.1
    out = ctl.update(
        _inp(
            now=t,
            analysis=_open_a(center=0.0, gate_z=2.5, width=1.5),
            frame_ts=t - 0.02,
            yaw_rate_dps=0.0,
            heading_deg=0.0,
            left_mps=0.39,
            right_mps=0.39,
        )
    )
    assert out.state is GatePassState.ALIGNING
    assert out.exit_reason is None
    assert out.v_cmd == pytest.approx(cfg.creep_v_cmd)
    assert out.yaw_cmd == 0.0

    ctl, t0 = _drive_to(GatePassState.ALIGNING)
    t = t0
    while (t - t0) < cfg.align_ground_mismatch_abort_s - 1e-9:
        out = ctl.update(
            _inp(
                now=t,
                analysis=_ground_mismatch_a(),
                frame_ts=t - 0.02,
                left_mps=0.39,
                right_mps=0.39,
                heading_deg=0.0,
            )
        )
        assert out.state is GatePassState.ALIGNING, (t - t0, out.exit_reason)
        assert out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0
        t += 0.1
    out = ctl.update(
        _inp(
            now=t0 + cfg.align_ground_mismatch_abort_s,
            analysis=_ground_mismatch_a(),
            frame_ts=t0 + cfg.align_ground_mismatch_abort_s - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "gap_lost"
    assert not out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0

    ctl, t = _drive_to(GatePassState.COMMITTING)
    out = ctl.update(
        _inp(
            now=t,
            analysis=_ground_mismatch_a(),
            frame_ts=t - 0.02,
            left_mps=0.39,
            right_mps=0.39,
            heading_deg=0.0,
        )
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "gap_lost"


def test_one_post_leaving_fov_never_widens_lane_past_view():
    """The right post drops out of view mid-approach: the lane stops at the FOV edge."""
    cfg = _cfg()
    gap = 1.35

    def frame(g, _state):
        boxes = open_gate(gap, z=g)
        if g < 1.8:
            boxes = [b for b in boxes if b[0] < 0.0]  # right post and wing gone
        return render_scene(boxes, cfg=cfg)

    _ctl, trace, out = _sim_pass(frame)
    for row in trace[1:]:
        a = row[5]
        if a.status is GateVerdict.OPEN and a.x_right_m is not None:
            ix = np.nonzero(a.column_free)[0]
            assert a.column_visible[ix].all()
            # Never past the right FOV edge at the posts (with the margin).
            right_lim = a.gate_z_m * math.tan(math.radians(33.0 - cfg.fov_margin_deg))
            assert a.x_right_m <= right_lim + 1e-6
    assert all(r[0] is not GatePassState.COMMITTING for r in trace), out.exit_reason
    assert out.state is GatePassState.ABORTED
    assert not out.drive and out.exit_to_manual


@pytest.mark.parametrize("dark", [False, True])
def test_obstacle_in_last_0_3_m_before_handoff_aborts(dark):
    """An object steps into the lane 0.3 m before the handoff: no COMMITTING, gap_lost."""
    cfg = _cfg()
    gap = 1.35
    appear_at = cfg.handoff_z_m + 0.075 + 0.30  # true post z when gate_z reads handoff + 0.3

    def frame(g, _state):
        base = open_gate(gap, z=g)
        if g > appear_at:
            return render_scene(base, cfg=cfg)
        obj = (-0.15, 0.15, g - 0.55, g - 0.40, 0.0, 0.6)
        if dark:
            return _dark(base, obj, cfg)
        return render_scene(base + [obj], cfg=cfg)

    _ctl, trace, out = _sim_pass(frame)
    assert all(r[0] is not GatePassState.COMMITTING for r in trace)
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "gap_lost"
    assert not out.drive and out.v_cmd == 0.0 and out.exit_to_manual
    # A dark hole is a lane loss: abort within open_lost_polls. A solid box
    # that sits on the ground reads ground_mismatch; ALIGNING holds neutral
    # and aborts once that has lasted align_ground_mismatch_abort_s.
    first = next(i for i, r in enumerate(trace[1:], start=1) if r[2] <= appear_at)
    held = trace[first:]
    if all(r[5].blocked_reason == "ground_mismatch" for r in held):
        assert (len(trace) - 1 - first) * 0.07 <= cfg.align_ground_mismatch_abort_s + 0.07
        assert all(
            r[3].v_cmd == 0.0 and r[3].yaw_cmd == 0.0
            for r in held
            if r[0] is GatePassState.ALIGNING
        )
    else:
        assert len(trace) - 1 - first <= cfg.open_lost_polls


def test_handoff_needs_three_consecutive_polls_on_rendered_frames():
    """A yaw-rate spike on the 2nd handoff-ready poll resets the streak; 3 fresh ones commit."""
    cfg = _cfg()
    seen = {"ready": 0, "spiked": False}

    def yaw_rate_at(state, a):
        if (
            state is GatePassState.ALIGNING
            and a.status is GateVerdict.OPEN
            and a.gate_z_m <= cfg.handoff_z_m
        ):
            seen["ready"] += 1
            if seen["ready"] == 2:
                seen["spiked"] = True
                return cfg.handoff_max_yaw_rate_dps + 1.0
        return 0.0

    _ctl, trace, out = _sim_pass(_gate_frame(1.35), yaw_rate_at=yaw_rate_at)
    assert seen["spiked"]
    assert out.state is GatePassState.COMPLETE, out.exit_reason
    i, row = _handoff_tick(trace)
    ready = [
        k for k, r in enumerate(trace[1:], start=1)
        if r[4] is GatePassState.ALIGNING
        and r[5].status is GateVerdict.OPEN
        and r[5].gate_z_m <= cfg.handoff_z_m
    ]
    first_ready = ready[0]
    # Without the spike the handoff is the 3rd ready poll; with it, at least 2 later.
    assert i >= first_ready + 4
    assert trace[i - 1][0] is GatePassState.ALIGNING and trace[i - 2][0] is GatePassState.ALIGNING


def test_gate_search_hint_only_in_aligning():
    cfg = _cfg()
    ctl = GatePassController(cfg)
    assert ctl.gate_search_hint_m is None
    t = _step_watch_to_open(ctl)
    assert ctl.gate_search_hint_m is None  # WATCHING_OPEN: acquisition window
    ctl, t = _drive_to(GatePassState.ALIGNING)
    assert ctl.gate_search_hint_m == pytest.approx(3.0)
    out = ctl.update(
        _inp(now=t, analysis=_open_a(gate_z=2.98), frame_ts=t - 0.02, left_mps=0.39, right_mps=0.39)
    )
    assert out.state is GatePassState.ALIGNING
    assert ctl.gate_search_hint_m == pytest.approx(2.98)
    # A non-OPEN poll does not move the window.
    ctl.update(_inp(now=t + 0.07, analysis=_closed_a(), frame_ts=t + 0.05, left_mps=0.39, right_mps=0.39))
    assert ctl.gate_search_hint_m == pytest.approx(2.98)
    ctl, t = _drive_to(GatePassState.COMMITTING)
    assert ctl.gate_search_hint_m is None


# ---------------------------------------------------------------------------
# RGB textureless-sky filter (keeps full 1.50 m mast height intact)
# ---------------------------------------------------------------------------


def _make_overcast_rgb(height: int = 480, width: int = 640) -> np.ndarray:
    """Synthetic 640x480 outdoor frame: flat white overcast sky above, dark ground below."""
    rgb = np.full((height, width, 3), 70, dtype=np.uint8)
    # Upper sky band in the center-cropped 400 px region (rows 40..135 in 480 px).
    rgb[:135, :, :] = 246
    return rgb


def test_textureless_sky_filter_clears_phantom_sky_at_full_mast_height():
    cfg = _cfg()
    assert cfg.obstacle_max_height_m == pytest.approx(1.50)
    pose = _level_pose(cfg)
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=cfg)
    # Inject DepthAI PresetMode.DENSITY overcast-sky artifact: rows 25..65
    # claiming z = 2.85 m -> y ~ 1.33..1.49 m (inside 1.50 m mast envelope!).
    depth_with_sky = depth.copy()
    depth_with_sky[25:65, 100:540] = 2850

    # Without RGB filter, phantom sky falsely closes the open gate.
    an_raw = analyze_gate_bev(build_bev(depth_with_sky, K, pose, cfg), cfg)
    assert an_raw.status is GateVerdict.CLOSED

    # With aligned 640x480 overcast RGB, full 1.50 m mast height sees OPEN cleanly.
    rgb = _make_overcast_rgb(480, 640)
    an_cln = analyze_gate_bev(build_bev(depth_with_sky, K, pose, cfg, rgb_frame=rgb), cfg)
    assert an_cln.status is GateVerdict.OPEN
    assert an_cln.clear_width_m >= 1.5


def test_textureless_sky_filter_preserves_dark_overhead_bar_at_mast_height():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=cfg)
    # Real overhead crossbar at z = 2.85 m, rows 42..56 (y ~ 1.38..1.46 m).
    depth[42:56, 80:560] = 2850
    rgb = _make_overcast_rgb(480, 640)
    # Dark bar in the center-cropped region (row + 40 in 640x480).
    rgb[82:96, 80:560, :] = 55

    an = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=rgb), cfg)
    assert an.status is GateVerdict.CLOSED


def test_textureless_sky_filter_preserves_white_overhead_bar_edges():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=cfg)
    # Pure white PVC pipe at z = 2.85 m (rows 42..56) with sharp shaded edges.
    depth[42:56, 80:560] = 2850
    rgb = _make_overcast_rgb(480, 640)
    # Top/bottom dark outline edges (gradient >> 4) even with a white interior.
    rgb[81:84, 80:560, :] = 120
    rgb[84:93, 80:560, :] = 245
    rgb[93:96, 80:560, :] = 110

    an = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=rgb), cfg)
    assert an.status is GateVerdict.CLOSED


def test_textureless_sky_filter_disabled_or_no_sky_border_noop():
    cfg_off = _cfg(sky_filter_enabled=False)
    pose = _level_pose(cfg_off)
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=cfg_off)
    depth[25:65, 100:540] = 2850
    rgb = _make_overcast_rgb(480, 640)
    an_off = analyze_gate_bev(build_bev(depth, K, pose, cfg_off, rgb_frame=rgb), cfg_off)
    assert an_off.status is GateVerdict.CLOSED

    # Indoor / dark-top scene (no sky at top border): bright white patch below is NOT masked.
    cfg_on = _cfg()
    rgb_indoor = np.full((480, 640, 3), 50, dtype=np.uint8)
    rgb_indoor[65:105, 100:540, :] = 246
    an_indoor = analyze_gate_bev(build_bev(depth, K, pose, cfg_on, rgb_frame=rgb_indoor), cfg_on)
    assert an_indoor.status is GateVerdict.CLOSED


def test_bev_despeckle_drops_isolated_3px_noise_keeps_poles_and_surfaces():
    cfg = _cfg()
    pose = _level_pose(cfg)
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=cfg)
    # Inject a tiny 2x2 (4 px) isolated mid-air stereo speckle right at gate center.
    depth_sp = depth.copy()
    depth_sp[195:197, 333:335] = 2900
    an_off = analyze_gate_bev(build_bev(depth_sp, K, pose, _cfg(bev_despeckle_enabled=False)), cfg)
    an_on = analyze_gate_bev(build_bev(depth_sp, K, pose, cfg), cfg)
    assert an_on.status is GateVerdict.OPEN
    assert an_on.clear_width_m >= 1.5
    # Verify a real thin vertical pole (dense >= 12 px) in the center is NEVER dropped!
    depth_pole = depth.copy()
    depth_pole[120:240, 332:337] = 2900  # 5 px wide x 120 px tall thin pole
    an_pole = analyze_gate_bev(build_bev(depth_pole, K, pose, cfg), cfg)
    assert an_pole.status is not GateVerdict.OPEN
    assert an_off.gate_z_m is not None


def test_gap_debouncer_tolerates_single_partial_glitch_resets_on_two_or_closed():
    cfg = _cfg(open_polls=10, open_max_glitch_polls=1)
    d = GapDebouncer(cfg)
    partial = GateAnalysis(
        status=GateVerdict.PARTIAL,
        blocked_reason="too_narrow",
        gate_z_m=3.0,
        barrier_score=40,
        barrier_x_min_m=-2.0,
        barrier_x_max_m=2.0,
        clear_width_m=0.8,
        x_left_m=-0.4,
        x_right_m=0.4,
        center_x_m=0.0,
        bearing_deg=0.0,
        free_runs=((-0.4, 0.4),),
        look_ahead_z_m=5.0,
        lane_valid_frac=1.0,
    )
    t = 0.0
    for _ in range(5):
        t += 0.07
        d.update(_open_a(center=0.0), frame_ts=t, now=t)
    assert d.open_streak == 5
    # 1 isolated PARTIAL glitch pauses without wiping open_streak.
    t += 0.07
    d.update(partial, frame_ts=t, now=t)
    assert d.open_streak == 5
    assert not d.open_and_clear
    # Next 5 OPEN frames complete the 10-poll streak!
    for _ in range(5):
        t += 0.07
        d.update(_open_a(center=0.0), frame_ts=t, now=t)
    assert d.open_and_clear
    # Two consecutive PARTIAL frames reset completely.
    t += 0.07
    d.update(partial, frame_ts=t, now=t)
    t += 0.07
    d.update(partial, frame_ts=t, now=t)
    assert d.open_streak == 0
    assert not d.open_and_clear
    # One CLOSED frame immediately resets.
    for _ in range(6):
        t += 0.07
        d.update(_open_a(center=0.0), frame_ts=t, now=t)
    t += 0.07
    d.update(_closed_a(), frame_ts=t, now=t)
    assert d.open_streak == 0


def test_build_bev_confidence_map_filters_low_confidence_pixels():
    pose = _level_pose()
    depth = render_scene(open_gate(gap_m=1.8, z=2.9), pose=pose, cfg=_cfg())
    # Inject a phantom obstacle band across the gate opening with poor VPU confidence (220).
    depth_noisy = depth.copy()
    depth_noisy[120:155, 160:480] = 2900
    conf = np.full((H, W), 40, dtype=np.uint8)
    conf[120:155, 160:480] = 220

    # At default confidence_max=255, confidence_map is pass-through -> CLOSED.
    an_pass = analyze_gate_bev(build_bev(depth_noisy, K, pose, _cfg(confidence_max=255), confidence_map=conf), _cfg())
    assert an_pass.status is GateVerdict.CLOSED

    # With confidence_max=160, the low-confidence phantom band is cleared -> OPEN.
    cfg_strict = _cfg(confidence_max=160)
    an_filt = analyze_gate_bev(build_bev(depth_noisy, K, pose, cfg_strict, confidence_map=conf), cfg_strict)
    assert an_filt.status is GateVerdict.OPEN
    assert an_filt.clear_width_m >= 1.5


def test_gap_debouncer_wide_open_gate_common_corridor_tolerates_edge_flicker():
    cfg = _cfg(open_polls=15)
    d = GapDebouncer(cfg)
    # Mirrors real 2026-12-13 wide open red gate: width 2.20..2.85 m, center
    # jitter +/-0.19 m due to far-post edge flicker, common clear corridor 2.10 m.
    frames = [
        (-1.55, 1.15),  # w=2.70, cx=-0.20
        (-1.35, 1.25),  # w=2.60, cx=-0.05
        (-1.00, 1.20),  # w=2.20, cx=+0.10
        (-1.55, 1.10),  # w=2.65, cx=-0.225
        (-1.55, 1.30),  # w=2.85, cx=-0.125
        (-1.25, 1.15),  # w=2.40, cx=-0.05
    ]
    for i in range(15):
        xl, xr = frames[i % len(frames)]
        w = xr - xl
        cx = 0.5 * (xl + xr)
        d.update(
            _open_a(width=w, center=cx),
            frame_ts=i * 0.07,
            now=i * 0.07,
        )
    assert d.open_and_clear


def test_aligning_lane_jump_allows_same_wide_opening_rejects_disjoint_jump():
    # Mirrors 2026-12-13 09:49:44 live pass: wide open gate [-1.55, +1.10]
    # (w=2.65, cx=-0.225) narrows on left when side T-post enters view ->
    # [-0.80, +1.05] (w=1.85, cx=+0.125). Overlap is 1.85 m >= 1.25 m -> stay ALIGNING.
    ctl, t = _drive_to(GatePassState.ALIGNING)
    out = ctl.update(
        _inp(now=t, analysis=_open_a(width=2.65, center=-0.225, gate_z=2.92), frame_ts=t - 0.02, left_mps=0.2, right_mps=0.2)
    )
    assert out.state is GatePassState.ALIGNING
    t += 0.07
    out = ctl.update(
        _inp(now=t, analysis=_open_a(width=1.85, center=+0.125, gate_z=2.90), frame_ts=t - 0.02, left_mps=0.2, right_mps=0.2)
    )
    assert out.state is GatePassState.ALIGNING
    # A genuinely disjoint jump (overlap < 1.25 m) still aborts as lane_jump.
    t += 0.07
    out = ctl.update(
        _inp(now=t, analysis=_open_a(width=1.30, center=+0.65, gate_z=2.88), frame_ts=t - 0.02, left_mps=0.2, right_mps=0.2)
    )
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "lane_jump"


def test_valid_frac_counts_far_pasture_preserves_zero_and_65535_fail_closed():
    cfg = _cfg()
    pose = _level_pose(cfg)
    # Build a valid open gate and replace upper open-horizon zeros with valid
    # 1-2 px disparity pasture/trees at 16.9 m and 33.75 m.
    depth = render_scene(open_gate(1.8, z=2.8), pose=pose, cfg=cfg)
    # Zero enough background so near-only valid_frac would be < 0.40, then fill
    # upper-horizon open space with 16900 mm / 33750 mm distant pasture.
    depth_pasture = depth.copy()
    far_rows = depth_pasture[:160, :] == 0
    depth_pasture[:160, :][far_rows] = 16900
    bev = build_bev(depth_pasture, K, pose, cfg)
    an = analyze_gate_bev(bev, cfg)
    assert bev.valid_frac >= 0.70
    assert an.status is GateVerdict.OPEN
    # Fail-closed checks: all zeros, all 65535 (saturated), all far-only, and 1% near + 99% far.
    for bad_val in (0, 65535, 16900):
        b = build_bev(np.full((H, W), bad_val, dtype=np.uint16), K, pose, cfg)
        assert b.valid_frac == 0.0
        a = analyze_gate_bev(b, cfg)
        assert a.status is GateVerdict.UNKNOWN and a.blocked_reason == "low_valid"

    d_near_blind = np.full((H, W), 20000, dtype=np.uint16)
    d_near_blind[396:, :] = 1150  # ~1% near ground + 99% far clutter -> must fail low_valid
    b_nb = build_bev(d_near_blind, K, pose, cfg)
    a_nb = analyze_gate_bev(b_nb, cfg, committed_distance_m=1.05)
    assert b_nb.valid_frac < cfg.min_valid_frac
    assert a_nb.status is GateVerdict.UNKNOWN and a_nb.blocked_reason == "low_valid"

    # Full upper-half overcast sky (50% masked) must NOT shrink the 20% near-range floor:
    # 12% near + 38% far + 50% sky still fails low_valid.
    rgb_half_sky = np.full((480, 640, 3), 70, dtype=np.uint8)
    rgb_half_sky[:240, :, :] = 246
    d_sky_blind = np.full((H, W), 20000, dtype=np.uint16)
    d_sky_blind[352:, :] = 1500  # 48/400 = 12% full frame (< 20% floor, but 24% of non-sky)
    b_sb = build_bev(d_sky_blind, K, pose, cfg, rgb_frame=rgb_half_sky)
    a_sb = analyze_gate_bev(b_sb, cfg)
    assert b_sb.valid_frac < cfg.min_valid_frac
    assert a_sb.status is GateVerdict.UNKNOWN and a_sb.blocked_reason == "low_valid"


def test_local_ground_fit_handles_rut_tilt_and_preserves_all_safety_guards():
    cfg = _cfg()
    pose_nom = _level_pose(cfg)
    # Render a real open gate tilted 3.5 deg pitch (farm dirt rut/crown) relative to nominal pose.
    pose_rut = camera_pose_with_pitch_deg(3.5, cfg)
    depth_rut = render_scene(open_gate(1.8, z=2.8), pose=pose_rut, cfg=cfg)

    # Without local ground fit, static nominal pose fails ground_mismatch.
    an_static = analyze_gate_bev(
        build_bev(depth_rut, K, pose_nom, _cfg(local_ground_fit_enabled=False)), cfg
    )
    assert an_static.status is GateVerdict.UNKNOWN
    assert an_static.blocked_reason == "ground_mismatch"

    # With bounded local ground fit, it tracks the 3.5 deg dirt plane and sees OPEN.
    bev_fit = build_bev(depth_rut, K, pose_nom, cfg)
    an_fit = analyze_gate_bev(bev_fit, cfg)
    assert bev_fit.pose.source == "local_ground"
    assert bev_fit.ground_fit_frac >= cfg.min_ground_fit_frac
    assert an_fit.status is GateVerdict.OPEN

    # Safety guard 1: low obstacles (0.15-0.19 m curbs/logs) on level AND tilted ground stay blocked.
    for tilt_t, h_list in [(0.0, (0.15, 0.17, 0.19)), (3.5, (0.16, 0.19)), (-3.5, (0.16, 0.19))]:
        p_t = camera_pose_with_pitch_deg(tilt_t, cfg)
        for h_obs in h_list:
            low_bar = [(-1.5, 1.5, 2.2, 3.0, 0.0, h_obs)]
            d_low = render_scene(open_gate(1.8, z=2.8) + low_bar, pose=p_t, cfg=cfg)
            an_low = analyze_gate_bev(build_bev(d_low, K, pose_nom, cfg), cfg)
            assert an_low.status is not GateVerdict.OPEN, (tilt_t, h_obs, an_low.status)

    # Safety guard 2: overhead bars at 1.35-1.45 m (mast height) stay blocked under +/-4.5 deg slopes.
    for tilt_t in (-4.5, 4.5):
        p_t = camera_pose_with_pitch_deg(tilt_t, cfg)
        d_oh = render_scene(open_gate(1.8, z=3.0), pose=p_t, cfg=cfg).copy()
        fx, fy, cx, cy = K
        v_lo = max(0, int(round(cy - (1.45 - cfg.camera_height_m) * fy / 3.0)))
        v_hi = max(v_lo + 1, int(round(cy - (1.35 - cfg.camera_height_m) * fy / 3.0)))
        d_oh[v_lo:v_hi, 80:560] = 3000
        an_oh = analyze_gate_bev(build_bev(d_oh, K, pose_nom, cfg), cfg)
        assert an_oh.status is not GateVerdict.OPEN, (tilt_t, an_oh.status)

    # Safety guard 3: tilt > max_tilt_deg (5.5 deg) and gravity+local stacking (4.9 + 5.1 = 10 deg) fail closed.
    d_55 = render_scene(open_gate(1.8, z=2.8), pose=camera_pose_with_pitch_deg(5.5, cfg), cfg=cfg)
    an_55 = analyze_gate_bev(build_bev(d_55, K, pose_nom, cfg), cfg)
    assert an_55.status is GateVerdict.UNKNOWN and an_55.blocked_reason == "ground_mismatch"

    pose_49 = camera_pose_with_pitch_deg(4.9, cfg)
    d_10 = render_scene(open_gate(1.8, z=3.5), pose=camera_pose_with_pitch_deg(10.0, cfg), cfg=cfg)
    an_10 = analyze_gate_bev(build_bev(d_10, K, pose_49, cfg), cfg)
    assert an_10.status is GateVerdict.UNKNOWN

    # Safety guard 4: pose.tilt_deg > max_tilt_deg MUST still fail "tilt".
    pose_bad_tilt = camera_pose_with_pitch_deg(8.0, cfg)
    an_tilt = analyze_gate_bev(build_bev(depth_rut, K, pose_bad_tilt, cfg), cfg)
    assert an_tilt.status is GateVerdict.UNKNOWN and an_tilt.blocked_reason == "tilt"


def test_wide_handoff_refuses_off_center_and_monitors_swept_commit_corridor():
    cfg = _cfg()
    ctl, t = _drive_to(GatePassState.ALIGNING)
    # Wide 2.4 m opening at z=2.4 m, but robot is off-center right (x_right = +0.55 < req_half ~0.92).
    off_center = _open_a(width=2.4, center=-0.65, gate_z=2.4)  # x_left=-1.85, x_right=+0.55
    inp = _inp(now=t, analysis=off_center, frame_ts=t - 0.02, yaw_rate_dps=0.0)
    assert not ctl._handoff_ready(inp, off_center)

    # Centered wide 2.4 m opening at z=2.4 m (x_left=-1.20, x_right=+1.20 >= req_half ~0.92) IS ready.
    centered = _open_a(width=2.4, center=0.0, gate_z=2.4)
    inp_ok = _inp(now=t, analysis=centered, frame_ts=t - 0.02, yaw_rate_dps=0.0)
    assert ctl._handoff_ready(inp_ok, centered)

    # High yaw rate still blocks wide handoff.
    inp_spin = _inp(now=t, analysis=centered, frame_ts=t - 0.02, yaw_rate_dps=6.0)
    assert not ctl._handoff_ready(inp_spin, centered)

    # Enter COMMITTING on a 2.6 m wide opening and verify swept-corridor monitoring:
    # obstacle at x=0.0 blocks, whereas distant edge flicker at x=-1.25 does not.
    for _ in range(cfg.handoff_polls):
        out = ctl.update(
            _inp(now=t, analysis=_open_a(width=2.6, center=0.0, gate_z=2.4), frame_ts=t - 0.02, yaw_rate_dps=0.0)
        )
        t += 0.07
    assert out.state is GatePassState.COMMITTING
    assert ctl._lane_left > -1.10 and ctl._lane_right < 1.10
    assert ctl._lane_left <= -0.75 and ctl._lane_right >= 0.75

    # Even when remaining <= 1.0 m shrinks column_visible inside _lane_right,
    # an explicitly OCCUPIED obstacle inside the swept corridor MUST block.
    pose_nom = _level_pose(cfg)
    for x0, x1, rem in ((0.46, 0.66, 1.0), (0.30, 0.42, 0.80)):
        d_obs = render_scene([(x0, x1, 0.95, 1.15, 0.0, 0.8)], pose=pose_nom, cfg=cfg)
        an_obs = analyze_gate_bev(build_bev(d_obs, K, pose_nom, cfg), cfg, committed_distance_m=rem)
        assert ctl._commit_lane_blocked(an_obs), (x0, x1, rem)


def test_aligning_creep_uses_imu_target_heading_and_pivot_stays_raw():
    cfg = _cfg()
    ctl, t = _drive_to(GatePassState.ALIGNING)
    # Creep (|bearing| <= align_pivot_deg): yaw_cmd == 0.0, smooth target_heading_deg.
    out1 = ctl.update(
        _inp(now=t, analysis=_open_a(center=0.20, gate_z=2.8), frame_ts=t - 0.02, heading_deg=100.0)
    )
    assert out1.state is GatePassState.ALIGNING
    assert out1.v_cmd == pytest.approx(cfg.creep_v_cmd)
    assert out1.yaw_cmd == 0.0
    assert out1.target_heading_deg is not None
    # Smoothly pulls toward new raw target (~100 + 8.1 = 108.1) with alpha=0.25.
    t += 0.07
    out2 = ctl.update(
        _inp(now=t, analysis=_open_a(center=0.40, gate_z=2.78), frame_ts=t - 0.02, heading_deg=100.0)
    )
    assert out2.yaw_cmd == 0.0
    assert out2.target_heading_deg > out1.target_heading_deg
    assert out2.target_heading_deg < 108.2
    # Pivot (|bearing| > align_pivot_deg): v_cmd == 0.0, raw yaw_cmd != 0, target_heading_deg is None.
    t += 0.07
    out_piv = ctl.update(
        _inp(now=t, analysis=_open_a(center=0.60, gate_z=2.76), frame_ts=t - 0.02, heading_deg=100.0)
    )
    assert out_piv.v_cmd == 0.0
    assert out_piv.yaw_cmd > 0.0
    assert out_piv.target_heading_deg is None
