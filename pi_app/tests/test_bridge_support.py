"""Synthetic OAK-D Lite depth tests for the bridge support map.

Depth is uint16 millimetres along the optical axis, the same model as
``gate_pass.build_bev``. Intrinsics are the measured 640x400 stereo pair,
whose bottom row meets a 0.489 m camera at about 1.12 m.
"""

from __future__ import annotations

import json
import math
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
    _level_axes,
)

RECORDINGS = Path(
    "/Users/kevinmoses/.gemini/antigravity/brain/"
    "b4e9e78b-e860-4aee-840e-9549fb4035a4/scratch/bridge_recordings"
)
# Kevin's three hand-driven crossings, 2026-12-13. Absent on CI.
FARM_RECORDINGS = Path(
    "/Users/kevinmoses/.gemini/antigravity/scratch/walle_recordings/gate_recordings"
)
FARM_SESSIONS = (
    "20261213_105833_bridge",
    "20261213_105917_bridge",
    "20261213_105950_bridge",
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
    slope: float = 0.0,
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

    # slope is dh/dz of the deck (a ramp). slope 0 is the old level deck.
    deck_denom = yn + slope
    on_ramp = deck_denom > 0.02

    def paint_plane(h_surface: float, mask: np.ndarray, *, along_ramp: bool) -> None:
        denom = deck_denom if along_ramp else yn
        t = (CAMERA_HEIGHT_M - h_surface) / denom
        x = t * xn
        z = t
        consider(t, (denom > 0.02) & mask(x, z))

    if deck is not None:
        x0, x1, z0, z1 = deck

        def on_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (x >= x0) & (x <= x1) & (z >= z0) & (z <= z1)
            for rx0, rx1, rz0, rz1, _h in low_rects:
                on = on & ~((x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1))
            for rx0, rx1, rz0, rz1 in void_rects:
                on = on & ~((x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1))
            return on

        paint_plane(0.0, on_deck, along_ramp=True)

    if low_h is not None and deck is not None:
        x0, x1, z0, z1 = deck

        def off_deck(x: np.ndarray, z: np.ndarray) -> np.ndarray:
            on = (z >= 0.2) & (z <= 8.0) & (np.abs(x) <= 4.0)
            on = on & ~((x >= x0) & (x <= x1) & (z >= z0) & (z <= z1))
            return on

        paint_plane(low_h, off_deck, along_ramp=False)

    for rx0, rx1, rz0, rz1, h_surface in low_rects:
        # Select rays by where they cross the deck plane (the opening), then
        # place the hit on the lower plane. The landing (x, z) is farther out
        # than the opening, so masking on the landing would miss the pit.
        t_deck = CAMERA_HEIGHT_M / deck_denom
        x = t_deck * xn
        z = t_deck
        on = on_ramp & (x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1)
        t_low = (CAMERA_HEIGHT_M - h_surface) / yn
        consider(t_low, on)

    for rx0, rx1, rz0, rz1 in void_rects:
        t_deck = CAMERA_HEIGHT_M / deck_denom
        x = t_deck * xn
        z = t_deck
        on = on_ramp & (x >= rx0) & (x <= rx1) & (z >= rz0) & (z <= rz1)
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


@pytest.mark.parametrize("edge_x", (-0.40, -0.35, 0.35, 0.40))
def test_side_drop_into_the_wheel_track_never_reads_safe(edge_x: float) -> None:
    """A deck edge inside the track used to demote to UNKNOWN and go SAFE.

    The wheel track reaches ±0.424 m. A drop at ±0.35 m or ±0.40 m covers
    less than 0.15 m of that track, so the nick was erased after edge
    marking and clearance fell back to half the visible deck. The other
    side is wide open on purpose: half of that deck is outside the margin,
    which is how the old bug returned SAFE.
    """
    if edge_x < 0.0:
        deck = (edge_x, edge_x + 2.0, 0.0, 8.0)
    else:
        deck = (edge_x - 2.0, edge_x, 0.0, 8.0)
    depth = _render(deck=deck, low_h=-0.60)
    _analyzer_obj, _grid, report = _report_for(depth)
    assert report.verdict in (SupportVerdict.STOP_EDGE, SupportVerdict.STOP_HOLE)
    cfg = SupportMapConfig()
    if edge_x < 0.0:
        near = report.min_left_edge_m
    else:
        near = report.min_right_edge_m
    if report.verdict is SupportVerdict.STOP_EDGE:
        assert near is not None
        assert near < cfg.half_corridor_m
        # The wheel is already past this drop. Clearance is the inboard face
        # of the nick, not the track boundary the demoted cells used to hide.
        assert near <= abs(edge_x) + cfg.cell_m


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


def _pose_pitch_roll(pitch_deg: float, roll_deg: float = 0.0) -> CameraPose:
    """Nose-down pitch and right-side-down roll, same composition as gate_pass."""
    pitch = math.radians(pitch_deg)
    roll = math.radians(roll_deg)
    down = (math.sin(roll), math.cos(roll) * math.cos(pitch), -math.sin(pitch))
    norm = math.sqrt(sum(v * v for v in down))
    down = tuple(v / norm for v in down)
    return CameraPose(
        height_m=CAMERA_HEIGHT_M,
        down_cam=down,
        source="gravity",
        tilt_deg=abs(pitch_deg),
    )


def _render_for_pose(pose: CameraPose, *, deck: tuple[float, float, float, float], hole_z: tuple[float, float] | None = None) -> np.ndarray:
    """Level world deck (h = 0) as seen by ``pose``. Optional cross-track pit."""
    d_hat, f_hat, r_hat = _level_axes(pose)
    u = np.arange(DEPTH_W, dtype=np.float64)
    v = np.arange(DEPTH_H, dtype=np.float64)
    xn = (u - CX) / FX
    yn = ((v - CY) / FY)[:, np.newaxis]
    xn = xn[np.newaxis, :]
    dot_d = d_hat[0] * xn + d_hat[1] * yn + d_hat[2]
    dot_r = r_hat[0] * xn + r_hat[1] * yn + r_hat[2]
    dot_f = f_hat[0] * xn + f_hat[1] * yn + f_hat[2]
    t_hit = np.full((DEPTH_H, DEPTH_W), np.inf)
    looking = dot_d > 0.02
    t = CAMERA_HEIGHT_M / dot_d
    x = t * dot_r
    z = t * dot_f
    x0, x1, z0, z1 = deck
    on = looking & (x >= x0) & (x <= x1) & (z >= z0) & (z <= z1)
    if hole_z is not None:
        hz0, hz1 = hole_z
        opening = on & (z >= hz0) & (z <= hz1) & (np.abs(x) <= 0.70)
        on = on & ~opening
        t_low = (CAMERA_HEIGHT_M - (-0.40)) / dot_d
        t_hit[opening] = t_low[opening]
    t_hit[on] = t[on]
    mm = np.zeros((DEPTH_H, DEPTH_W), dtype=np.uint16)
    ok = np.isfinite(t_hit) & (t_hit >= 0.35) & (t_hit <= 6.4)
    mm[ok] = np.rint(t_hit[ok] * 1000.0).astype(np.uint16)
    return mm


def test_ramped_deck_is_safe_and_a_hole_in_it_still_stops() -> None:
    # 8% grade: about 0.18 m of rise over the 2.2 m past the blind zone.
    # A flat h = 0 plane calls that an obstacle, then a hole on the way down.
    depth = _render(deck=(-2.0, 2.0, 0.0, 8.0), slope=0.08)
    _analyzer_obj, grid, report = _report_for(depth)
    assert report.verdict is SupportVerdict.SAFE
    assert grid.h_ground_m == pytest.approx(0.08 * grid.blind_zone_m, abs=0.06)

    dropped = _render(
        deck=(-2.0, 2.0, 0.0, 8.0),
        slope=0.08,
        low_rects=((-0.70, 0.70, 2.00, 2.45, -0.45),),
    )
    _analyzer_obj, _grid, report = _report_for(dropped)
    assert report.verdict is SupportVerdict.STOP_HOLE
    assert report.nearest_hole_z_m is not None and report.nearest_hole_z_m < 3.0


def test_pitch_jitter_on_a_level_deck_stays_safe() -> None:
    analyzer = _analyzer()
    for pitch in (0.0, 2.0, -2.0, 4.0, -3.0, 1.5, -0.5):
        pose = _pose_pitch_roll(pitch)
        depth = _render_for_pose(pose, deck=(-2.5, 2.5, 0.0, 8.0))
        _grid, report = analyzer.step(depth, OAK_D_LITE_INTRINSICS, pose)
        assert report.verdict is SupportVerdict.SAFE, pitch
    hole_pose = _pose_pitch_roll(3.0)
    depth = _render_for_pose(hole_pose, deck=(-2.5, 2.5, 0.0, 8.0), hole_z=(1.90, 2.35))
    _grid, report = analyzer.step(depth, OAK_D_LITE_INTRINSICS, hole_pose, dx=0.0)
    assert report.verdict is SupportVerdict.STOP_HOLE


def test_fake_roll_from_lateral_accel_does_not_open_a_hole() -> None:
    # 15 deg of roll with a level deck in the camera that actually took the
    # picture: the pose is a lie, the way a raw accelerometer is while braking
    # sideways. The deck plane has to absorb it.
    depth = _render(deck=(-2.5, 2.5, 0.0, 8.0))
    pose = _pose_pitch_roll(0.0, roll_deg=15.0)
    analyzer = _analyzer()
    _grid, report = analyzer.step(depth, OAK_D_LITE_INTRINSICS, pose)
    assert report.verdict is not SupportVerdict.STOP_HOLE
    assert report.verdict is not SupportVerdict.STOP_OBSTACLE


def test_plank_gap_is_not_a_hole_and_a_missing_plank_is() -> None:
    # One plank seam: 6 cm forward, the whole track. Stereo sees through it.
    seam = _render(
        deck=(-2.0, 2.0, 0.0, 8.0),
        void_rects=((-0.70, 0.70, 2.10, 2.16),),
    )
    _analyzer_obj, _grid, report = _report_for(seam)
    assert report.verdict is not SupportVerdict.STOP_HOLE

    # Longitudinal seam between boards, 6 cm wide and a metre long.
    slot = _render(
        deck=(-2.0, 2.0, 0.0, 8.0),
        void_rects=((0.10, 0.16, 1.60, 2.80),),
    )
    _analyzer_obj, _grid, report = _report_for(slot)
    assert report.verdict is not SupportVerdict.STOP_HOLE

    missing = _render(
        deck=(-2.0, 2.0, 0.0, 8.0),
        low_rects=((-0.55, 0.55, 2.00, 2.28, -0.20),),
    )
    _analyzer_obj, _grid, report = _report_for(missing)
    assert report.verdict is SupportVerdict.STOP_HOLE
    assert report.nearest_hole_z_m is not None and report.nearest_hole_z_m >= 1.5


def test_farm_bridge_recordings_are_mostly_not_false_holes() -> None:
    sessions = [FARM_RECORDINGS / name for name in FARM_SESSIONS]
    if not all(path.is_dir() for path in sessions):
        pytest.skip("farm bridge recordings are not on this machine")
    counts: dict[str, int] = {}
    widths: list[float] = []
    for path in sessions:
        meta = json.loads((path / "meta.json").read_text())
        intrinsics = tuple(float(v) for v in meta["intrinsics"][:4])
        frames = [json.loads(line) for line in (path / "frames.jsonl").read_text().splitlines() if line.strip()]
        analyzer = _analyzer()
        prev_t = None
        for frame in frames:
            imu = frame.get("imu") or {}
            pose = _pose_pitch_roll(float(imu.get("pitch_deg") or 0.0), float(imu.get("roll_deg") or 0.0))
            t_rel = float(frame["t_rel_s"])
            dt = 0.0 if prev_t is None else max(0.0, t_rel - prev_t)
            prev_t = t_rel
            dx = float((frame.get("vesc") or {}).get("speed_mps") or 0.0) * dt
            with np.load(path / "frames" / f"{int(frame['seq']):04d}.npz") as blob:
                depth = np.array(blob["depth"])
            _grid, report = analyzer.step(depth, intrinsics, pose, dx=dx)
            counts[report.verdict.value] = counts.get(report.verdict.value, 0) + 1
            if report.deck_width_m is not None:
                widths.append(report.deck_width_m)
    total = sum(counts.values())
    assert total == 704
    # These crossings were 63% STOP_HOLE and 15% STOP_OBSTACLE on a flat plane.
    assert counts.get("STOP_HOLE", 0) / total < 0.08
    assert counts.get("STOP_OBSTACLE", 0) / total < 0.10
    assert counts.get("SAFE", 0) > 400
    assert widths and float(np.median(widths)) > 1.50
