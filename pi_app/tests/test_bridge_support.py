"""Synthetic OAK-D Lite depth tests for the bridge support map.

Depth is uint16 millimetres along the optical axis, the same model as
``gate_pass.build_bev``. Intrinsics are the measured 640x400 stereo pair,
whose bottom row meets a 0.489 m camera at about 1.12 m.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from pi_app.control.bridge_support import (
    MAST_CLEARANCE_M,
    OAK_D_LITE_DEPTH_SHAPE,
    OAK_D_LITE_INTRINSICS,
    BridgeSupportAnalyzer,
    CameraPose,
    RollingSupportMap,
    SupportCell,
    SupportMapConfig,
    SupportVerdict,
)

RECORDINGS = Path(
    "/Users/kevinmoses/.gemini/antigravity/brain/"
    "b4e9e78b-e860-4aee-840e-9549fb4035a4/scratch/bridge_recordings"
)

CAMERA_HEIGHT_M = 0.489
FX, FY, CX, CY = OAK_D_LITE_INTRINSICS
DEPTH_H, DEPTH_W = OAK_D_LITE_DEPTH_SHAPE


def _analyzer() -> BridgeSupportAnalyzer:
    return BridgeSupportAnalyzer(SupportMapConfig())


def _render(
    *,
    deck: tuple[float, float, float, float] | None = (-4.0, 4.0, 0.0, 8.0),
    low_h: float | None = None,
    low_rects: tuple[tuple[float, float, float, float, float], ...] = (),
    void_rects: tuple[tuple[float, float, float, float], ...] = (),
    faces: tuple[tuple[float, float, float, float, float], ...] = (),
) -> np.ndarray:
    """Ray-cast a level deck into an OAK-D Lite depth frame.

    ``deck`` is (x0, x1, z0, z1) at h = 0. ``low_rects`` are
    (x0, x1, z0, z1, h) planes below the deck. ``void_rects`` return 5 m
    instead of a surface. ``faces`` are vertical front faces
    (z, x0, x1, h0, h1). The nearest hit wins. Depth is optical-axis Z in mm.
    """
    u = np.arange(DEPTH_W, dtype=np.float64)
    v = np.arange(DEPTH_H, dtype=np.float64)
    xn = (u - CX) / FX
    yn = ((v - CY) / FY)[:, np.newaxis]
    xn = xn[np.newaxis, :]
    t_hit = np.full((DEPTH_H, DEPTH_W), np.inf, dtype=np.float64)

    def consider(t: np.ndarray, ok: np.ndarray) -> None:
        t = np.broadcast_to(t, t_hit.shape)
        better = ok & np.isfinite(t) & (t > 0.30) & (t < t_hit)
        t_hit[better] = t[better]

    looking_down = yn > 0.02

    def paint_plane(h_surface: float, mask: np.ndarray) -> None:
        t = (CAMERA_HEIGHT_M - h_surface) / yn
        x = t * xn
        z = t
        consider(t, looking_down & mask(x, z))

    if deck is not None:
        x0, x1, z0, z1 = deck

        def on_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (x >= x0) & (x <= x1) & (z >= z0) & (z <= z1)
            for rx0, rx1, rz0, rz1, _h in low_rects:
                on = on & ~((x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1))
            for rx0, rx1, rz0, rz1 in void_rects:
                on = on & ~((x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1))
            return on

        paint_plane(0.0, on_deck)

    if low_h is not None and deck is not None:
        x0, x1, z0, z1 = deck

        def off_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (z >= 0.2) & (z <= 8.0) & (np.abs(x) <= 4.0)
            on = on & ~((x >= x0) & (x <= x1) & (z >= z0) & (z <= z1))
            return on

        paint_plane(low_h, off_deck)

    for rx0, rx1, rz0, rz1, h_surface in low_rects:
        # Select rays by where they cross the deck plane (the opening), then
        # place the hit on the lower plane. The landing (x, z) is farther out
        # than the opening, so masking on the landing would miss the pit.
        t_deck = CAMERA_HEIGHT_M / yn
        x = t_deck * xn
        z = t_deck
        on = looking_down & (x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1)
        t_low = (CAMERA_HEIGHT_M - h_surface) / yn
        consider(t_low, on)

    for rx0, rx1, rz0, rz1 in void_rects:
        t_deck = CAMERA_HEIGHT_M / yn
        x = t_deck * xn
        z = t_deck
        on = looking_down & (x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1)
        consider(np.full_like(t_hit, 5.0), on)

    for z_face, x0, x1, h0, h1 in faces:
        h = CAMERA_HEIGHT_M - z_face * yn
        x = z_face * xn
        on = (x >= x0) & (x <= x1) & (h >= h0) & (h <= h1)
        consider(np.full_like(t_hit, z_face), on)

    mm = np.zeros((DEPTH_H, DEPTH_W), dtype=np.uint16)
    ok = np.isfinite(t_hit) & (t_hit >= 0.35) & (t_hit <= 6.4)
    mm[ok] = np.rint(t_hit[ok] * 1000.0).astype(np.uint16)
    return mm


def _report_for(depth: np.ndarray):
    analyzer = _analyzer()
    grid = analyzer.observe(depth, OAK_D_LITE_INTRINSICS, CameraPose(height_m=CAMERA_HEIGHT_M))
    return analyzer, grid, analyzer.analyze_corridor(grid)


def test_mast_clearance_cannot_be_lowered() -> None:
    with pytest.raises(ValueError):
        SupportMapConfig(obstacle_max_height_m=1.49)
    cfg = SupportMapConfig()
    assert cfg.obstacle_max_height_m >= MAST_CLEARANCE_M
    assert cfg.obstacle_max_height_m >= 1.50


def test_flat_ground_is_safe_and_wide() -> None:
    depth = _render(deck=(-4.0, 4.0, 0.0, 8.0))
    _analyzer_obj, grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.SAFE
    assert report.deck_width_m is not None and report.deck_width_m >= 2.0
    assert report.supported_frac >= 0.45
    assert grid.h_ground_m == pytest.approx(0.0, abs=0.03)
    # The deck under the bumper is not on this frame.
    near = grid.z_centers() < 1.0
    assert not np.any(grid.cells[near] == np.uint8(SupportCell.SUPPORTED))


def test_centered_bridge_deck_edges() -> None:
    depth = _render(deck=(-0.90, 0.90, 0.0, 8.0), low_h=-0.60)
    _analyzer_obj, grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.SAFE
    assert report.deck_width_m == pytest.approx(1.80, abs=0.16)
    assert report.lateral_center_offset_m == pytest.approx(0.0, abs=0.12)
    assert report.min_left_edge_m is not None and report.min_left_edge_m == pytest.approx(0.90, abs=0.16)
    assert report.min_right_edge_m is not None and report.min_right_edge_m == pytest.approx(0.90, abs=0.16)
    xs = grid.x_centers()
    edge = grid.cells == np.uint8(SupportCell.EDGE)
    assert np.any(edge[:, xs < -0.2])
    assert np.any(edge[:, xs > 0.2])
    hole = grid.cells == np.uint8(SupportCell.HOLE)
    assert np.any(hole[:, xs < -0.9])
    assert np.any(hole[:, xs > 0.9])


def test_drift_toward_left_edge_stops() -> None:
    # Deck still under the wheels (track is ±0.424 m) but inside the 0.574 m margin.
    depth = _render(deck=(-0.50, 1.30, 0.0, 8.0), low_h=-0.60)
    _analyzer_obj, _grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.STOP_EDGE
    assert report.min_left_edge_m is not None
    assert report.min_left_edge_m < SupportMapConfig().half_corridor_m
    assert report.min_left_edge_m > SupportMapConfig().half_track_m
    assert report.lateral_center_offset_m is not None and report.lateral_center_offset_m > 0.2


def test_drift_toward_right_edge_stops() -> None:
    depth = _render(deck=(-1.30, 0.50, 0.0, 8.0), low_h=-0.60)
    _analyzer_obj, _grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.STOP_EDGE
    assert report.min_right_edge_m is not None
    assert report.min_right_edge_m < SupportMapConfig().half_corridor_m
    assert report.min_right_edge_m > SupportMapConfig().half_track_m
    assert report.lateral_center_offset_m is not None and report.lateral_center_offset_m < -0.2


def test_missing_plank_ahead_stops_for_drop_and_void() -> None:
    dropped = _render(
        deck=(-3.0, 3.0, 0.0, 8.0),
        low_rects=((-0.70, 0.70, 1.95, 2.40, -0.50),),
    )
    _analyzer_obj, _grid, report = _report_for(dropped)
    assert report.verdict is SupportVerdict.STOP_HOLE
    assert report.nearest_hole_z_m == pytest.approx(2.0, abs=0.25)

    void = _render(
        deck=(-3.0, 3.0, 0.0, 8.0),
        void_rects=((-0.70, 0.70, 1.95, 2.40),),
    )
    _analyzer_obj, _grid, report = _report_for(void)
    assert report.verdict is SupportVerdict.STOP_HOLE
    assert report.nearest_hole_z_m == pytest.approx(2.0, abs=0.25)


def test_obstacle_inside_mast_clearance_stops() -> None:
    depth = _render(
        deck=(-3.0, 3.0, 0.0, 8.0),
        faces=((2.20, -0.25, 0.25, 0.0, 1.40),),
    )
    analyzer, grid, report = _report_for(depth)
    assert analyzer.cfg.obstacle_max_height_m >= 1.50
    assert report.verdict is SupportVerdict.STOP_OBSTACLE
    assert np.any(grid.cells == np.uint8(SupportCell.OBSTACLE))


def test_rolling_map_carries_support_and_hole_through_blind_zone() -> None:
    cfg = SupportMapConfig()
    analyzer = BridgeSupportAnalyzer(cfg)
    pose = CameraPose(height_m=CAMERA_HEIGHT_M)
    flat = _render(deck=(-3.0, 3.0, 0.0, 8.0))
    seen = analyzer.observe(flat, OAK_D_LITE_INTRINSICS, pose)
    memory = RollingSupportMap(cfg)
    memory.integrate(seen)
    memory.warp(0.80, 0.0, 0.0)
    fused = memory.fuse(analyzer.observe(flat, OAK_D_LITE_INTRINSICS, pose))
    z_c = fused.z_centers()
    x_c = fused.x_centers()
    blind = (z_c >= 0.60) & (z_c <= 1.00)
    centre = np.abs(x_c) <= 0.30
    patch = fused.cells[np.ix_(blind, centre)]
    assert patch.size > 0
    supported = patch == np.uint8(SupportCell.SUPPORTED)
    assert float(np.mean(supported)) > 0.8

    hole_depth = _render(
        deck=(-3.0, 3.0, 0.0, 8.0),
        low_rects=((-0.30, 0.30, 1.55, 1.80, -0.50),),
    )
    seen_hole = analyzer.observe(hole_depth, OAK_D_LITE_INTRINSICS, pose)
    assert np.any(seen_hole.cells == np.uint8(SupportCell.HOLE))
    memory = RollingSupportMap(cfg)
    memory.integrate(seen_hole)
    memory.warp(0.80, 0.0, 0.0)
    fused_hole = memory.fuse(analyzer.observe(flat, OAK_D_LITE_INTRINSICS, pose))
    blind_hole = fused_hole.cells[np.ix_(blind, centre)]
    assert np.any(blind_hole == np.uint8(SupportCell.HOLE))
    report = analyzer.analyze_corridor(fused_hole)
    assert report.verdict is SupportVerdict.STOP_HOLE


def test_all_zero_depth_fails_closed() -> None:
    depth = np.zeros(OAK_D_LITE_DEPTH_SHAPE, dtype=np.uint16)
    _analyzer_obj, grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.STOP_UNSUPPORTED
    assert np.all(grid.cells == np.uint8(SupportCell.UNKNOWN))
    assert report.supported_cells == 0


def test_recorded_frames_smoke() -> None:
    if not RECORDINGS.is_dir():
        pytest.skip("bridge recordings directory is absent")
    frames = sorted(RECORDINGS.glob("*/frames/*.npz"))
    if not frames:
        pytest.skip("bridge recordings directory has no npz frames")
    sample = frames[:3]
    meta_path = sample[0].parents[1] / "meta.json"
    intrinsics = OAK_D_LITE_INTRINSICS
    if meta_path.is_file():
        meta = json.loads(meta_path.read_text())
        raw = meta.get("intrinsics")
        if isinstance(raw, list) and len(raw) >= 4:
            intrinsics = tuple(float(v) for v in raw[:4])
    analyzer = _analyzer()
    pose = CameraPose(height_m=CAMERA_HEIGHT_M)
    for path in sample:
        with np.load(path) as blob:
            if "depth" not in blob.files:
                pytest.skip(f"{path.name} has no depth array")
            depth = np.array(blob["depth"])
        grid = analyzer.observe(depth, intrinsics, pose)
        report = analyzer.analyze_corridor(grid)
        assert grid.cells.shape == (analyzer.cfg.nz, analyzer.cfg.nx)
        assert report.verdict in set(SupportVerdict)
        assert 0.0 <= report.supported_frac <= 1.0
