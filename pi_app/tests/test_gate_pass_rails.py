"""Red-gate field failures, 2026-12-13.

1. A closed horizontal-bar farm gate read "OPEN (2.55 m)". Stereo returns no
   depth on the horizontal tubes; only the 4 cm stiles reach the BEV, ~1.1 m
   apart, and a frame that loses one merges two gaps. The RGB cross-gap rail
   check (detect_cross_gap_rails) turns such an OPEN into CLOSED.
2. The gate-pass person/animal clear cone was 8.0 m: a dog lying ~6 m away
   refused GO and ended a pass. Now 2.5 m with a 1.0 s dwell. The 0.8 m hard
   stop, PersonStopHold and the obstacle height are not touched.
3. A refused GO said only "go". The refusal is now in words on the API and
   the /drive card (refused_detail, go_block, reason_text).
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from config import ObstacleAvoidanceConfig
from pi_app.control.gate_pass import (
    CameraPose,
    GatePassConfig,
    GatePassController,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    StopTierDet,
    analyze_gate_bev,
    backproject_chassis,
    build_bev,
    camera_pose_from_gravity,
    describe_refusal,
    detect_cross_gap_mesh,
    detect_cross_gap_rails,
)
from pi_app.tests.test_gate_pass import (
    CX,
    CY,
    FX,
    FY,
    H,
    K,
    W,
    _closed_a,
    _inp,
    _level_pose,
    _open_a,
    render_scene,
)

SNAPS = Path(__file__).resolve().parents[2] / "docs" / "data" / "gate_snapshots"


# ---------------------------------------------------------------- synthetic scenes

GATE_Z = 3.0
RAIL_HEIGHTS = (0.25, 0.45, 0.65, 0.85, 1.05, 1.25)


def _bar_gate(stiles_x=(-1.18, -0.40, 0.40, 1.18), z=GATE_Z) -> list:
    """Posts, fence wings and 4 cm stiles. The rails return no depth (as in
    the field), so they are not in the depth scene at all."""
    boxes = [
        (-1.32, -1.20, z - 0.10, z + 0.10, 0.16, 1.5),
        (1.20, 1.32, z - 0.10, z + 0.10, 0.16, 1.5),
        (-2.4, -1.32, z - 0.10, z + 0.10, 0.16, 1.4),
        (1.32, 2.4, z - 0.10, z + 0.10, 0.16, 1.4),
    ]
    for x in stiles_x:
        boxes.append((x - 0.02, x + 0.02, z - 0.02, z + 0.02, 0.16, 1.30))
    return boxes


def _v_of(h: float, z: float) -> float:
    return CY + (0.489 - h) * FY / z


def _u_of(x: float, z: float) -> float:
    return CX + x * FX / z


def _background_rgb(seed: int = 0) -> np.ndarray:
    """Pasture and tree texture with a sky / ground step at the horizon."""
    rng = np.random.RandomState(seed)
    g = rng.uniform(70, 170, size=(H, W)).astype(np.float32)
    # Mild blur: texture like grass and leaves, not single-pixel noise.
    g = (g + np.roll(g, 1, 0) + np.roll(g, 1, 1) + np.roll(g, -1, 0) + np.roll(g, -1, 1)) / 5.0
    g[: int(CY) - 40] = 225.0  # overcast sky above the tree line
    rgb = np.repeat(g[:, :, np.newaxis], 3, axis=2)
    rgb[int(CY) - 40:, :, 1] += 15.0  # greener below
    return np.clip(rgb, 0, 255).astype(np.uint8)


def _with_rails(rgb: np.ndarray, z=GATE_Z, x0=-1.2, x1=1.2, slope=0.0) -> np.ndarray:
    out = rgb.copy()
    u0, u1 = int(_u_of(x0, z)), int(_u_of(x1, z))
    for h in RAIL_HEIGHTS:
        top = _v_of(h + 0.022, z)
        bot = _v_of(h - 0.022, z)
        for u in range(max(0, u0), min(W, u1)):
            dv = slope * (u - 0.5 * (u0 + u1))
            a, b = int(round(top + dv)), int(round(bot + dv)) + 1
            out[max(0, a):max(0, b), u] = (40, 30, 120)  # dark red tube (BGR)
    return out


def _with_wire(rgb: np.ndarray, h=1.0, z=8.0) -> np.ndarray:
    """A 1 px fence wire far behind the opening, across the whole frame."""
    out = rgb.copy()
    out[int(round(_v_of(h, z)))] = (30, 30, 30)
    return out


def _an(depth, rgb=None, cfg=None, pose=None, committed=None):
    cfg = cfg or GatePassConfig()
    pose = pose or _level_pose(cfg)
    bev = build_bev(depth, K, pose, cfg, rgb_frame=rgb)
    return bev, analyze_gate_bev(bev, cfg, committed_distance_m=committed)


# ---------------------------------------------------------------- config and untouched safety


def test_defaults_clear_cone_and_untouched_safety_limits():
    cfg = GatePassConfig()
    assert cfg.person_clear_range_m == 2.5
    assert cfg.person_clear_s == 1.0
    assert cfg.rail_check_enabled is True
    # Not touched by this change (hard rule).
    assert cfg.obstacle_max_height_m == 1.50
    assert ObstacleAvoidanceConfig().safety_stop_radius_m == 0.8


@pytest.mark.parametrize("bad", [
    {"rail_min_count": 0}, {"rail_min_cover": 0.0}, {"rail_min_cover": 1.5},
    {"rail_contrast": 0.0}, {"rail_max_slope": 0.8}, {"rail_lane_inset_frac": 0.5},
    {"rail_block_cover": 0.0},
])
def test_rail_config_bounds(bad):
    with pytest.raises(ValueError):
        GatePassConfig(**bad)


# ---------------------------------------------------------------- (a) thin stiles survive the BEV filters


def test_sparse_thin_stiles_survive_bev_filters():
    """4 cm stiles thinned to 8 % of their returns stay OCCUPIED: the
    density, area and despeckle filters do not open the gate."""
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(), cfg=cfg)
    _b, full = _an(depth, cfg=cfg)
    assert full.status is not GateVerdict.OPEN
    x, h, zf, valid = backproject_chassis(depth, K, _level_pose(cfg), cfg)
    stile_px = np.flatnonzero((valid & (h > 0.15) & (np.abs(zf - GATE_Z) < 0.1) & (np.abs(x) < 1.19)).ravel())
    assert stile_px.size > 200
    for seed in range(6):
        rng = np.random.RandomState(seed)
        thin = depth.copy()
        drop = rng.choice(stile_px, size=int(0.92 * stile_px.size), replace=False)
        thin.ravel()[drop] = 0
        _b, a = _an(thin, cfg=cfg)
        assert a.status is not GateVerdict.OPEN, (seed, a.blocked_reason, a.clear_width_m)


# ---------------------------------------------------------------- (b) RGB rail check, synthetic


def test_lost_stile_reads_open_on_depth_and_closed_with_rails():
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)  # one stile lost
    _b, depth_only = _an(depth, cfg=cfg)
    assert depth_only.status is GateVerdict.OPEN  # the field failure
    assert depth_only.rail_count is None
    rgb = _with_rails(_background_rgb())
    _b, a = _an(depth, rgb=rgb, cfg=cfg)
    assert a.status is GateVerdict.CLOSED
    assert a.blocked_reason == "rails_across_gap"
    assert a.rail_count >= cfg.rail_min_count


@pytest.mark.parametrize("slope", [-0.08, 0.05])
def test_rails_seen_at_an_angle_still_count(slope):
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)
    _b, a = _an(depth, rgb=_with_rails(_background_rgb(1), slope=slope), cfg=cfg)
    assert a.status is GateVerdict.CLOSED and a.blocked_reason == "rails_across_gap"


def test_rgb_480_rows_is_centre_cropped_like_the_camera():
    """The OAK preview is 640x480 over 640x400 depth: 40 rows cropped each side."""
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)
    rgb400 = _with_rails(_background_rgb(2))
    rgb480 = np.zeros((480, W, 3), dtype=np.uint8)
    rgb480[40:440] = rgb400
    _b, a = _an(depth, rgb=rgb480, cfg=cfg)
    assert a.blocked_reason == "rails_across_gap"


def _with_welded_wire(rgb: np.ndarray, z=GATE_Z, x0=-1.15, x1=1.15) -> np.ndarray:
    """1 px sheep-panel grid. Horizontals are broken (2 of every 5 px), the
    way a thin wire drops out of the picture. Verticals are the other axis.
    Under the 2 cm rail floor on purpose."""
    out = rgb.copy()
    u0, u1 = int(round(_u_of(x0, z))), int(round(_u_of(x1, z)))
    u0, u1 = max(0, min(u0, u1)), min(W, max(u0, u1))
    color = np.array((40, 70, 36), dtype=np.uint8)
    hs = np.arange(0.28, 1.40, 0.10)
    vs = []
    for h in hs:
        v = int(round(_v_of(float(h), z)))
        if 0 <= v < H:
            vs.append(v)
            cols = np.arange(u0, u1)
            keep = cols[(cols % 5) < 2]
            out[v, keep] = color
    v_top, v_bot = (min(vs), max(vs)) if vs else (0, 0)
    for x in np.arange(x0, x1, 0.10):
        u = int(round(_u_of(float(x), z)))
        if 0 <= u < W and v_bot > v_top:
            rows = np.arange(v_top, v_bot + 1)
            keep = rows[(rows % 5) < 2]
            out[keep, u] = color
    return out


def _pasture_and_trees(seed: int = 0) -> np.ndarray:
    """Open pasture under a textured canopy. No periodic wire grid."""
    rgb = _background_rgb(seed)
    yy = np.linspace(0.0, 1.0, H, dtype=np.float32)[:, None]
    xx = np.linspace(0.0, 1.0, W, dtype=np.float32)[None, :]
    canopy = np.broadcast_to(yy < 0.58, (H, W))
    leaf_g = np.clip(28 + 16 * np.sin(28 * xx) + 12 * np.cos(19 * yy), 0, 90)
    out = rgb.copy()
    out[canopy, 0] = 18
    out[canopy, 1] = leaf_g[canopy].astype(np.uint8)
    out[canopy, 2] = 16
    return out


def test_welded_wire_vetoes_open_and_pasture_trees_stay_open():
    """A shut fine welded-wire panel reads OPEN on depth (wires under 2 cm
    and missing from stereo). The mesh veto turns that OPEN into CLOSED.
    Open pasture and a tree canopy do not, and a missing RGB frame does not
    change the depth verdict."""
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, 1.18)), cfg=cfg)
    _b, bare = _an(depth, cfg=cfg)
    assert bare.status is GateVerdict.OPEN and bare.rail_count is None

    wire = _with_welded_wire(_pasture_and_trees(0))
    bev, shut = _an(depth, rgb=wire, cfg=cfg)
    assert shut.status is GateVerdict.CLOSED
    assert shut.blocked_reason == "mesh_across_gap"
    assert detect_cross_gap_mesh(bev, cfg, shut.gate_z_m, shut.x_left_m, shut.x_right_m) is True

    for seed in range(4):
        scene = _with_wire(_pasture_and_trees(seed), h=1.05)
        _b, a = _an(depth, rgb=scene, cfg=cfg)
        assert a.status is GateVerdict.OPEN, (seed, a.blocked_reason, a.rail_count)
        assert a.rail_count == 0
        assert a.blocked_reason == "ok"

    _b, none = _an(depth, rgb=None, cfg=cfg)
    assert none.status is GateVerdict.OPEN and none.rail_count is None

    # Already shut on depth stays shut. The mesh check must not invent an OPEN.
    depth_shut = render_scene(_bar_gate(), cfg=cfg)
    _b, was_shut = _an(depth_shut, cfg=cfg)
    assert was_shut.status is not GateVerdict.OPEN
    _b, still = _an(depth_shut, rgb=wire, cfg=cfg)
    assert still.status is not GateVerdict.OPEN

    times = []
    lane = (shut.gate_z_m, shut.x_left_m, shut.x_right_m)
    for _ in range(12):
        t0 = time.perf_counter()
        detect_cross_gap_mesh(bev, cfg, *lane)
        times.append((time.perf_counter() - t0) * 1000.0)
    # The best run is the cost of the code; the median also counts whatever
    # else a shared CI host was doing. The limit was 3 ms, set on Kevin's Mac;
    # GitHub's runner needs 3.9 ms for the same code. This catches a check that
    # got much slower, it is not the Pi's latency budget.
    assert min(times) < 6.0, times


def test_open_gate_with_texture_horizon_and_fence_wire_stays_open():
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=()), cfg=cfg)  # leaf swung away
    _b, base = _an(depth, cfg=cfg)
    assert base.status is GateVerdict.OPEN
    for seed in range(4):
        rgb = _with_wire(_with_wire(_background_rgb(seed), h=1.0), h=0.6)
        _b, a = _an(depth, rgb=rgb, cfg=cfg)
        assert a.status is GateVerdict.OPEN, (seed, a.rail_count)
        assert a.rail_count == 0


def test_no_rgb_or_check_off_is_depth_only():
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)
    rgb = _with_rails(_background_rgb())
    _b, none = _an(depth, rgb=None, cfg=cfg)
    off_cfg = GatePassConfig(rail_check_enabled=False)
    _b, off = _an(depth, rgb=rgb, cfg=off_cfg)
    for a in (none, off):
        assert a.status is GateVerdict.OPEN and a.rail_count is None
        assert a.clear_width_m == none.clear_width_m


def test_rails_not_checked_in_committing():
    """In COMMITTING the gate plane is at or behind the nose; the live lane
    check (column_free / column_occupied) runs there, not the rail check."""
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)
    _b, a = _an(depth, rgb=_with_rails(_background_rgb()), cfg=cfg, committed=4.0)
    assert a.rail_count is None


def test_rail_check_is_fast():
    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(stiles_x=(-1.18, -0.40, 1.18)), cfg=cfg)
    bev = build_bev(depth, K, _level_pose(cfg), cfg, rgb_frame=_with_rails(_background_rgb()))
    times = []
    for lane in [(3.0, -1.2, 1.2), (2.0, -1.3, 1.3), (1.3, -0.7, 0.7)]:
        for _ in range(10):
            t0 = time.perf_counter()
            detect_cross_gap_rails(bev, cfg, *lane)
            times.append((time.perf_counter() - t0) * 1000.0)
    # ~0.5-2 ms on a Mac; generous here so a loaded Pi does not flake.
    assert float(np.median(times)) < 10.0, times


# ---------------------------------------------------------------- (b) real snapshots


cv2 = pytest.importorskip("cv2")


def _snap(name):
    path = SNAPS / name
    if not path.exists():
        pytest.skip(f"{path} missing")
    d = np.load(path, allow_pickle=False)
    meta = json.loads(d["meta"].item())
    rgb = cv2.imdecode(np.frombuffer(d["rgb_jpeg"].tobytes(), np.uint8), cv2.IMREAD_COLOR)
    return d["depth"], rgb, tuple(meta["intrinsics"]), meta


def _gravity(pitch_deg, roll_deg):
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return (9.81 * math.sin(r), -9.81 * math.cos(p) * math.cos(r), 9.81 * math.sin(p) * math.cos(r))


def _snap_an(depth, rgb, intr, pose=None, cfg=None):
    cfg = cfg or GatePassConfig()
    pose = pose or _level_pose(cfg)
    return analyze_gate_bev(build_bev(depth, intr, pose, cfg, rgb_frame=rgb), cfg)


@pytest.mark.parametrize("pitch,roll", [(0, 0), (-2, 0), (2, 0), (0, -2), (0, 2), (1, 1)])
def test_closed_gate_151953_is_never_open(pitch, roll):
    depth, rgb, intr, _m = _snap("closed_gate_151953.npz")
    cfg = GatePassConfig()
    pose = camera_pose_from_gravity(_gravity(pitch, roll), cfg)
    for frame in (rgb, None):
        a = _snap_an(depth, frame, intr, pose=pose)
        assert a.status is not GateVerdict.OPEN, (pitch, roll, frame is None, a.clear_width_m)


# Image columns of the hinge post and the two stiles in the 15:19:53 frame.
_HINGE = (110, 160)
_STILE_L = (284, 297)
_STILE_R = (448, 462)


def _cols(*spans):
    u = np.arange(W)[np.newaxis, :].repeat(H, axis=0)
    m = np.zeros((H, W), dtype=bool)
    for a, b in spans:
        m |= (u >= a) & (u <= b)
    return m


@pytest.mark.parametrize("kept", [(_HINGE, _STILE_L), (_HINGE, _STILE_R)])
def test_closed_gate_151953_with_a_lost_stile_reads_closed_with_rgb(kept):
    """The field failure on the real frame: drop the scattered rail returns
    and one stile. Depth alone reads OPEN; with the RGB frame, CLOSED."""
    depth, rgb, intr, _m = _snap("closed_gate_151953.npz")
    cfg = GatePassConfig()
    x, h, zf, valid = backproject_chassis(depth, intr, _level_pose(cfg), cfg)
    gate = valid & (h > 0.12) & (zf > 2.6) & (zf < 4.0) & (np.abs(x) < 2.0)
    lost = depth.copy()
    lost[gate & ~_cols(*kept)] = 0
    a0 = _snap_an(lost, None, intr)
    assert a0.status is GateVerdict.OPEN, a0.blocked_reason
    a = _snap_an(lost, rgb, intr)
    assert a.status is GateVerdict.CLOSED and a.blocked_reason == "rails_across_gap", a.rail_count


def test_recorded_closed_gate_false_open_is_closed_with_rgb():
    """Red-gate recording 10:38, frame 45: the gate still closed, depth put
    the plane at 1.9 m and read OPEN."""
    depth, rgb, intr, meta = _snap("red_gate_rec0045_closed.npz")
    cfg = GatePassConfig()
    pose = camera_pose_from_gravity(tuple(meta["accel_mss"]), cfg)
    assert _snap_an(depth, None, intr, pose=pose).status is GateVerdict.OPEN
    a = _snap_an(depth, rgb, intr, pose=pose)
    assert a.status is GateVerdict.CLOSED and a.blocked_reason == "rails_across_gap"


@pytest.mark.parametrize("name", ["live_gate_now.npz", "gate_open.npz", "red_gate_rec0215_open.npz"])
def test_open_gate_snapshots_stay_open_with_rgb(name):
    depth, rgb, intr, meta = _snap(name)
    cfg = GatePassConfig()
    pose = (
        camera_pose_from_gravity(tuple(meta["accel_mss"]), cfg)
        if "accel_mss" in meta else _level_pose(cfg)
    )
    a = _snap_an(depth, rgb, intr, pose=pose)
    assert a.status is GateVerdict.OPEN, (a.blocked_reason, a.rail_count)
    assert a.rail_count == 0


# ---------------------------------------------------------------- 2. clear cone 2.5 m, dwell 1.0 s


def _confirm_open(ctl, t=0.0):
    out = ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.CONFIRM_OPEN
    return t + 0.07


def _feed(ctl, t, n, dets, **kw):
    out = None
    for _ in range(n):
        out = ctl.update(_inp(now=t, analysis=_open_a(), frame_ts=t - 0.02, stop_tier=dets, **kw))
        t += 0.07
    return t, out


def test_dog_lying_6m_away_does_not_block_go():
    cfg = GatePassConfig()
    ctl = GatePassController(cfg)
    t = _confirm_open(ctl)
    dog = (StopTierDet("dog", 6.0),)
    t, out = _feed(ctl, t, cfg.open_polls + 2, dog)
    assert out.status["go_block"] is None
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02, stop_tier=dog))
    assert out.state is GatePassState.SURVEY and out.refused is None


def test_dog_at_2m_refuses_go_with_the_reason():
    cfg = GatePassConfig()
    ctl = GatePassController(cfg)
    t = _confirm_open(ctl)
    dog = (StopTierDet("dog", 2.0),)
    t, out = _feed(ctl, t, cfg.open_polls + 2, dog)
    assert out.status["go_block"] == "person/animal within 2.5 m (dog at 2.0 m)"
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02, stop_tier=dog))
    assert out.state is GatePassState.CONFIRM_OPEN
    assert out.refused == "go"
    assert out.status["refused_detail"] == "person/animal within 2.5 m (dog at 2.0 m)"


def test_dog_6m_does_not_end_the_pass_but_2m_does():
    cfg = GatePassConfig()
    ctl = GatePassController(cfg)
    t = _confirm_open(ctl)
    t, _ = _feed(ctl, t, cfg.open_polls + 2, ())
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.SURVEY
    t += 0.07
    out = ctl.update(_inp(now=t, analysis=_open_a(gate_z=2.95), frame_ts=t - 0.02,
                          stop_tier=(StopTierDet("dog", 6.0),)))
    assert out.state is GatePassState.SURVEY
    t += 0.07
    out = ctl.update(_inp(now=t, analysis=_open_a(gate_z=2.9), frame_ts=t - 0.02,
                          stop_tier=(StopTierDet("dog", 2.0),)))
    assert out.state is GatePassState.ABORTED and out.exit_reason == "person"
    assert not out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0


def test_clear_dwell_is_one_second():
    cfg = GatePassConfig()
    ctl = GatePassController(cfg)
    t = _confirm_open(ctl)
    t, _ = _feed(ctl, t, cfg.open_polls + 2, (StopTierDet("person", 1.5),))
    t, out = _feed(ctl, t, 5, ())  # 0.35 s clear
    assert out.status["go_block"].startswith("person/animal clear ")
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.refused == "go" and "of 1 s" in out.status["refused_detail"]
    t, out = _feed(ctl, t + 0.07, 12, ())  # > 1.0 s clear
    assert out.status["go_block"] is None
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=_open_a(), frame_ts=t - 0.02))
    assert out.state is GatePassState.SURVEY


# ---------------------------------------------------------------- 3. refusal reasons in words


def test_go_refusal_reasons_in_words():
    cfg = GatePassConfig()
    # GO with no pass running.
    out = GatePassController(cfg).update(_inp(now=0.0, request=GatePassRequest.GO))
    assert out.refused == "go"
    assert out.status["refused_detail"] == "no gate pass running: tap ALREADY OPEN first"
    # GO on a gate the rail check closed.
    ctl = GatePassController(cfg)
    t = _confirm_open(ctl)
    railed = _closed_a()
    railed = railed.__class__(**{**railed.__dict__, "blocked_reason": "rails_across_gap"})
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=railed, frame_ts=t - 0.02))
    assert out.refused == "go"
    assert out.status["refused_detail"].startswith("gate not open (CLOSED: rails across the gap)")
    # Too narrow, ground mismatch.
    narrow = _open_a(width=0.95)
    narrow = narrow.__class__(**{**narrow.__dict__, "status": GateVerdict.PARTIAL, "blocked_reason": "too_narrow"})
    t += 0.07
    out = ctl.update(_inp(now=t, analysis=narrow, frame_ts=t - 0.02))
    assert out.status["go_block"].startswith("gate not open (PARTIAL: too narrow, 0.95 m < 1.25 m)")
    gm = narrow.__class__(**{**narrow.__dict__, "status": GateVerdict.UNKNOWN, "blocked_reason": "ground_mismatch"})
    t += 0.07
    out = ctl.update(_inp(now=t, analysis=gm, frame_ts=t - 0.02))
    assert "ground_mismatch" in out.status["go_block"]
    # A start refused while disarmed.
    out = GatePassController(cfg).update(_inp(now=0.0, request=GatePassRequest.WATCH, armed=False))
    assert out.refused == "disarm" and out.status["refused_detail"] == "not armed"


def test_describe_refusal():
    assert describe_refusal(None) is None
    assert describe_refusal("disarm") == "not armed"
    assert describe_refusal("phone_estop") == "phone E-STOP latched"
    assert describe_refusal("something_new") == "something_new"
    st = {"go_block": "person/animal within 2.5 m (dog at 2.0 m)"}
    assert describe_refusal("go_blocked", st) == st["go_block"]
    assert describe_refusal("not_open", st) == st["go_block"]
    assert describe_refusal("not_open", {"go_block": None}) == "gate not seen open and clear yet"


# ---------------------------------------------------------------- controller and web


from pi_app.tests.test_gate_pass_controller import _GateBase  # noqa: E402


def _dog(z):
    return SimpleNamespace(label_name="dog", z_m=z, depth_status="ok")


class TestControllerGoReason(_GateBase):
    def _confirm(self, dog_z):
        self.c.set_stop_tier_detections([_dog(dog_z)])
        self.assertTrue(self.c.request_gate_pass_already_open()[0])
        for _ in range(25):
            self.tick(_open_a(gate_z=3.0, width=1.35))
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)
        return self.c.get_gate_pass_status()

    def test_dog_at_6m_go_allowed(self):
        st = self._confirm(6.0)
        self.assertIsNone(st["go_block"])
        self.assertTrue(st["go_allowed"])
        self.assertEqual(self.c.request_gate_pass_confirm_open(), (True, "queued"))

    def test_dog_at_2m_go_refused_with_words(self):
        st = self._confirm(2.0)
        self.assertFalse(st["go_allowed"])
        self.assertEqual(st["go_block"], "person/animal within 2.5 m (dog at 2.0 m)")
        self.assertEqual(self.c.request_gate_pass_confirm_open(), (False, "go_blocked"))
        self.assertEqual(describe_refusal("go_blocked", st), st["go_block"])

    def test_go_refused_on_the_tick_keeps_the_words(self):
        """A GO that races the dog onto the tick is refused by the module;
        the status and the journal carry the reason, not just "go"."""
        self._confirm(6.0)
        self.c._gate_pass_queue(GatePassRequest.GO)
        self.c.set_stop_tier_detections([_dog(2.0)])
        with self.assertLogs("pi_app.control.controller", level="WARNING") as logs:
            self.tick(_open_a(gate_z=3.0, width=1.35))
        st = self.c.get_gate_pass_status()
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)
        self.assertEqual(st["refused"], "go")
        self.assertEqual(st["refused_detail"], "person/animal within 2.5 m (dog at 2.0 m)")
        self.assertTrue(any("within 2.5 m" in m for m in logs.output), logs.output)


flask = pytest.importorskip("flask")

from config import OakWebViewerConfig  # noqa: E402
from pi_app.tests.test_gate_pass_web import FakeGateController, _client, _send  # noqa: E402


def test_api_returns_the_refusal_in_words():
    status = {"state": "CONFIRM_OPEN", "gap_status": "OPEN", "go_allowed": False,
              "go_block": "person/animal within 2.5 m (dog at 2.0 m)", "armed": True,
              "enabled": True, "mode": "MANUAL"}
    ctrl = FakeGateController(answers={"go": (False, "go_blocked"), "watch": (False, "disarm")},
                              status=status)
    c = _client(ctrl)
    r = _send(c, "POST", "/api/gate_pass/confirm_open", {"step": "go"})
    body = r.get_json()
    assert r.status_code == 409 and body["reason"] == "go_blocked"
    assert body["reason_text"] == "person/animal within 2.5 m (dog at 2.0 m)"
    assert body["gate_pass"]["go_block"] == status["go_block"]
    r = _send(c, "POST", "/api/gate_pass/watch", {})
    assert r.get_json()["reason_text"] == "not armed"
    r = _send(_client(ctrl, estop=True), "POST", "/api/gate_pass/confirm_open", {"step": "go"})
    assert r.get_json()["reason_text"] == "phone E-STOP latched"
    ok = _send(_client(FakeGateController()), "POST", "/api/gate_pass/watch", {}).get_json()
    assert ok["ok"] and ok["reason_text"] is None


def test_drive_card_shows_the_reason_prominently():
    from pi_app.web.teleop import _DRIVE_HTML as html
    assert 'id="m-gp-why"' in html and ".gp-why{" in html
    for s in ("refused_detail", "go_block", "d.reason_text", "$('m-gp-why').textContent = gateWhy(g)"):
        assert s in html, s


def test_dashboard_panel_shows_the_reason():
    from pi_app.web.oak_viewer import create_app
    app = create_app(None, OakWebViewerConfig(), controller=FakeGateController())
    html = app.test_client().get("/").get_data(as_text=True)
    assert 'id="gate-why"' in html
    for s in ("refused_detail", "go_block", "d.reason_text"):
        assert s in html, s
