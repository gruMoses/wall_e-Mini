#!/usr/bin/env python3
"""Unseen farm-gate stress suite and closed-loop obstacle detours.

Part A drives the real ``GatePassController`` (Survey, Aim, Commit) through
six gate styles the red-pipe tuning never saw, each one closed, cracked
open, and fully open. Stereo and RGB are rendered with the same OAK-D Lite
pinhole as ``tools/sim_closed_loop.py``. The scorecard is the controller's
actual verdicts. A style the rail check cannot see is a gap, not a pass.

Part B drives ``LocalDetourPlanner`` on a rolling path-frame BEV. The yard
is observed directly into that grid (Part A is the stereo mock). The body
is the taped chassis: 0.848 m wide, 0.20 m margin each side, mast 1.50 m,
camera 1.13 m ahead of the rear bumper.

    python3 tools/sim_generalize_and_detour.py --suite
    python3 tools/sim_generalize_and_detour.py --detour
    python3 tools/sim_generalize_and_detour.py --gates

Exit 0 when every detour scenario passes and every OPEN gate completes with
no collision. A closed or partial gate the perception stack drives through
is printed under GAPS and does not by itself change the exit code: that is
the generalization finding. A crash, a detour miss, or an OPEN failure
exits 1. stdlib + numpy. No hardware and no depthai.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.gate_pass import (  # noqa: E402
    GatePassController,
    GatePassState,
    GateVerdict,
    analyze_gate_bev,
    build_bev,
    camera_pose_with_pitch_deg,
)
from pi_app.control.local_detour import (  # noqa: E402
    CAMERA_TO_REAR_M,
    DetourCell,
    DetourVerdict,
    LocalDetourConfig,
    LocalDetourPlanner,
    make_grid,
    make_heights,
    stamp_rect,
)
from tools.sim_closed_loop import (  # noqa: E402
    CAMERA_HEIGHT_M,
    CLEAR_PAST_MIN_M,
    DT,
    H,
    K,
    MAST_M,
    W,
    WIDTH_M,
    Box,
    Clearance,
    ImuSteeringCompensator,
    Segment,
    WallePlant,
    _cfg as _gate_cfg,
    _far_wall,
    _fence_wings,
    _gate_posts,
    _input,
    commanded_mps,
    prism_clearance,
)
from config import config as APP_CFG  # noqa: E402

# Intrinsics copied from the closed-loop sim so this file's renderer matches it.
FX, FY, CX, CY = K
LEAF_STATES = ("closed", "partial", "open")
PARTIAL_CRACK_M = 0.70  # narrower than the 1.25 m swept lane
GATE_Z = 2.8
GATE_GAP_M = 2.6
GATE_X = 0.29  # same offset as open_pipe_offset_aim, so Aim has a real bearing


@dataclass(frozen=True)
class GateStyle:
    key: str
    title: str
    dropout: float
    # Surviving rail hits are thinned to every Nth column (1 keeps them).
    speckle: int
    rgb: tuple[int, int, int]
    radius_px: int
    rail_ys: tuple[float, ...]
    rail_half_m: float
    backdrop: str  # pasture | trees
    # 1 px broken strokes. The rail check ignores a bar under ~2 cm.
    thin_broken: bool = False
    # Diamond mesh in RGB, no horizontal bar. Depth still uses dropout.
    mesh: bool = False
    note: str = ""


GATE_STYLES: tuple[GateStyle, ...] = (
    GateStyle(
        "red_tubular_pipe",
        "Red tubular steel pipe",
        dropout=0.93,
        speckle=24,
        rgb=(78, 12, 14),
        radius_px=3,
        rail_ys=(0.35, 0.65, 0.95, 1.25),
        rail_half_m=0.02,
        backdrop="pasture",
        note="4 cm tubes, horizontal stereo dropout, dark-red RGB",
    ),
    GateStyle(
        "wood_split_rail",
        "Wooden split-rail",
        dropout=0.12,
        speckle=1,
        rgb=(118, 72, 38),
        radius_px=5,
        rail_ys=(0.42, 0.78, 1.12),
        rail_half_m=0.045,
        backdrop="pasture",
        note="thick warm-brown rails that stereo can actually hit",
    ),
    GateStyle(
        "white_vinyl",
        "White vinyl 4-rail",
        dropout=0.93,
        speckle=24,
        rgb=(246, 246, 242),
        radius_px=3,
        rail_ys=(0.35, 0.62, 0.90, 1.18),
        rail_half_m=0.025,
        backdrop="trees",
        note="bright rails on dark trees; the detector accepts bright or dark bars",
    ),
    GateStyle(
        "green_welded_wire",
        "Green welded-wire",
        dropout=0.985,
        speckle=8,
        rgb=(46, 78, 40),
        radius_px=0,
        rail_ys=tuple(0.25 + 0.12 * i for i in range(9)),
        rail_half_m=0.004,
        backdrop="pasture",
        thin_broken=True,
        note="fine grid, wires under the 2 cm bar floor, frame stiles only",
    ),
    GateStyle(
        "chain_link",
        "Chain-link yard",
        dropout=0.97,
        speckle=12,
        rgb=(150, 150, 146),
        radius_px=0,
        rail_ys=(0.40, 0.70, 1.00, 1.25),
        rail_half_m=0.006,
        backdrop="pasture",
        mesh=True,
        note="semi-transparent diamond mesh, not horizontal bars",
    ),
    GateStyle(
        "polytape",
        "2-strand electric polytape",
        dropout=1.0,
        speckle=1,
        rgb=(250, 236, 240),
        radius_px=3,
        rail_ys=(0.50, 0.90),
        rail_half_m=0.02,
        backdrop="pasture",
        note="white tape at 0.50 m and orange tape at 0.90 m, no stereo return",
    ),
)


def _style_color(style: GateStyle, y: float) -> tuple[int, int, int]:
    if style.key == "polytape" and y >= 0.75:
        return (230, 120, 24)  # orange lower-contrast partner of the white tape
    return style.rgb


# --------------------------------------------------------------------------
# Stereo + RGB


_RAYS: dict = {}


def _grids() -> tuple[np.ndarray, np.ndarray]:
    if "xn" not in _RAYS:
        u = np.arange(W, dtype=np.float64)
        v = np.arange(H, dtype=np.float64)
        _RAYS["xn"], _RAYS["yn"] = np.meshgrid((u - CX) / FX, (v - CY) / FY)
    return _RAYS["xn"], _RAYS["yn"]


def _rays(heading: float, pose_down, pose_fwd, pose_right, origin_x: float, origin_z: float):
    xn, yn = _grids()
    r = np.asarray(pose_right, dtype=np.float64)
    d = np.asarray(pose_down, dtype=np.float64)
    f = np.asarray(pose_fwd, dtype=np.float64)
    r_dot = r[0] * xn + r[1] * yn + r[2]
    d_dot = d[0] * xn + d[1] * yn + d[2]
    f_dot = f[0] * xn + f[1] * yn + f[2]
    s, c = math.sin(heading), math.cos(heading)
    return c * r_dot + s * f_dot, -d_dot, -s * r_dot + c * f_dot


def _slab(direction: np.ndarray, origin: float, lo: float, hi: float):
    t_lo = np.full(direction.shape, -np.inf)
    t_hi = np.full(direction.shape, np.inf)
    pos = direction > 1e-12
    neg = direction < -1e-12
    t_lo[pos] = (lo - origin) / direction[pos]
    t_hi[pos] = (hi - origin) / direction[pos]
    t_lo[neg] = (hi - origin) / direction[neg]
    t_hi[neg] = (lo - origin) / direction[neg]
    flat = ~pos & ~neg
    if not (lo <= origin < hi):
        t_lo[flat] = np.inf
        t_hi[flat] = -np.inf
    return t_lo, t_hi


class FarmGateRenderer:
    """400x640 depth and RGB for one gate style.

    Horizontal members use ``style.dropout``. A speckle stride greater than 1
    throws away survivors the way the red-pipe sim does, so a closed tube
    gate stays OPEN on depth. Vertical stiles stay sparse. RGB draws the
    real colour, including bright vinyl and polytape.
    """

    def __init__(self, style: GateStyle, *, seed: int, stile_dropout: float = 0.35) -> None:
        self.style = style
        self.stile_dropout = float(stile_dropout)
        self.rng = np.random.default_rng(seed + 17)

    def render(self, plant: WallePlant, boxes: Sequence[Box], pose, heading: float):
        from pi_app.control.gate_pass import _level_axes

        d, f, r = _level_axes(pose)
        dX, dY, dZ = _rays(heading, d, f, r, plant.x, plant.z)
        g = self.rng.uniform(-0.04, 0.04, size=(H, W))
        with np.errstate(divide="ignore", invalid="ignore"):
            t_g = np.where(dY < -1e-6, (g - CAMERA_HEIGHT_M) / dY, np.inf)
        t_g = np.where(t_g > 0.25, t_g, np.inf)
        t_hit = t_g.copy()
        mat = np.zeros((H, W), dtype=np.int8)  # 1 solid, 2 rail, 3 stile
        for b in boxes:
            x0, x1, y0, y1, z0, z1 = b.bounds()
            ax0, ax1 = _slab(dX, plant.x, x0, x1)
            ay0, ay1 = _slab(dY, CAMERA_HEIGHT_M, y0, y1)
            az0, az1 = _slab(dZ, plant.z, z0, z1)
            lo = np.maximum(np.maximum(ax0, ay0), az0)
            hi = np.minimum(np.minimum(ax1, ay1), az1)
            hit = (hi > np.maximum(lo, 0.25)) & np.isfinite(lo)
            t = np.where(hit, np.maximum(lo, 0.25), np.inf)
            closer = t < t_hit
            code = {"rail": 2, "stile": 3}.get(b.material, 1)
            mat = np.where(closer, code, mat)
            t_hit = np.where(closer, t, t_hit)

        rail = mat == 2
        drop = self.rng.random((H, W)) < float(self.style.dropout)
        bleed = self.rng.uniform(10.0, 30.0, size=(H, W))
        use_bleed = self.rng.random((H, W)) < 0.67
        dropped = rail & drop
        t_hit = np.where(dropped & use_bleed, np.maximum(t_hit, bleed), t_hit)
        t_hit = np.where(dropped & ~use_bleed, np.inf, t_hit)
        if self.style.speckle > 1:
            survive = rail & ~drop
            col_keep = (np.arange(W) % int(self.style.speckle)) == int(self.rng.integers(0, self.style.speckle))
            row_keep = (np.arange(H) % 5) == int(self.rng.integers(0, 5))
            keep = survive & col_keep[None, :] & row_keep[:, None]
            t_hit = np.where(survive & ~keep, np.where(use_bleed, bleed, np.inf), t_hit)

        stile = mat == 3
        if self.stile_dropout > 0.0:
            lose = self.rng.random((H, W)) < self.stile_dropout
            t_hit = np.where(stile & lose, np.inf, t_hit)

        depth = np.zeros((H, W), dtype=np.uint16)
        ok = np.isfinite(t_hit) & (t_hit > 0.2) & (t_hit < 40.0)
        depth[ok] = np.clip(np.rint(t_hit[ok] * 1000.0), 1, 40000).astype(np.uint16)
        rgb = self._rgb(plant, boxes, pose, heading)
        return depth, rgb, {
            "rail_pixels": int(np.count_nonzero(rail)),
            "far_pixels": int(np.count_nonzero(depth > 6500)),
        }

    def _rgb(self, plant: WallePlant, boxes: Sequence[Box], pose, heading: float) -> np.ndarray:
        from pi_app.control.gate_pass import _level_axes

        rgb = np.empty((H, W, 3), dtype=np.uint8)
        yy = np.linspace(0.0, 1.0, H, dtype=np.float32)[:, None]
        xx = np.linspace(0.0, 1.0, W, dtype=np.float32)[None, :]
        if self.style.backdrop == "trees":
            # Dark foliage, textured, so the sky filter does not arm and the
            # white rails have a dark neighbour above and below.
            canopy = yy < 0.62
            leaf = (18 + 10 * np.sin(30 * xx) + 8 * np.cos(17 * yy)).astype(np.float32)
            rgb[..., 0] = np.where(canopy, 16, 42)
            rgb[..., 1] = np.where(canopy, np.clip(leaf + 22, 0, 80), np.clip(80 + 30 * yy, 0, 160))
            rgb[..., 2] = np.where(canopy, 14, 36)
        else:
            sky = yy < 0.42
            grass = (70 + 40 * yy + 12 * np.sin(40 * xx) + 8 * np.cos(25 * yy)).astype(np.float32)
            rgb[..., 0] = np.where(sky, 70, 40)
            rgb[..., 1] = np.where(sky, 110, np.clip(grass + 30, 0, 180))
            rgb[..., 2] = np.where(sky, 80, 35)
        d, f, r = _level_axes(pose)
        dvec = np.asarray(d, dtype=np.float64)
        fvec = np.asarray(f, dtype=np.float64)
        rvec = np.asarray(r, dtype=np.float64)
        s, c = math.sin(heading), math.cos(heading)

        def project(x: float, y: float, z: float):
            dx, dz = x - plant.x, z - plant.z
            x_b = dx * c - dz * s
            z_b = dx * s + dz * c
            y_up = y - CAMERA_HEIGHT_M
            p = x_b * rvec + (-y_up) * dvec + z_b * fvec
            if p[2] <= 0.15:
                return None
            return CX + FX * float(p[0]) / float(p[2]), CY + FY * float(p[1]) / float(p[2])

        def stamp(u0, v0, u1, v1, color, rad: int, broken: bool) -> None:
            n = int(max(abs(u1 - u0), abs(v1 - v0), 1.0)) + 1
            us = np.linspace(u0, u1, n)
            vs = np.linspace(v0, v1, n)
            if broken:
                keep = (np.arange(n) % 5) < 2
                us, vs = us[keep], vs[keep]
                if us.size == 0:
                    return
            ui = np.clip(np.rint(us).astype(np.int32), 0, W - 1)
            vi = np.clip(np.rint(vs).astype(np.int32), 0, H - 1)
            rad = int(rad)
            for dv in range(-rad, rad + 1):
                for du in range(-rad, rad + 1):
                    if du * du + dv * dv > rad * rad + 0.1:
                        continue
                    rgb[np.clip(vi + dv, 0, H - 1), np.clip(ui + du, 0, W - 1)] = color

        for b in boxes:
            x0, x1, y0, y1, z0, z1 = b.bounds()
            if b.material == "rail":
                if self.style.mesh:
                    self._mesh(project, rgb, x0, x1, y0, y1, 0.5 * (z0 + z1))
                    continue
                y = 0.5 * (y0 + y1)
                z = 0.5 * (z0 + z1)
                p0 = project(x0, y, z)
                p1 = project(x1, y, z)
                if p0 and p1:
                    stamp(p0[0], p0[1], p1[0], p1[1], _style_color(self.style, y), self.style.radius_px, self.style.thin_broken)
            elif b.material == "stile":
                x = 0.5 * (x0 + x1)
                z = 0.5 * (z0 + z1)
                p0 = project(x, y0, z)
                p1 = project(x, y1, z)
                if p0 and p1:
                    stamp(p0[0], p0[1], p1[0], p1[1], (28, 26, 24), 2, False)
        return rgb

    def _mesh(self, project, rgb: np.ndarray, x0, x1, y0, y1, z) -> None:
        """Diamond chain-link inside the member's image quad. Not horizontal bars."""
        corners = [project(x, y, z) for x, y in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))]
        if any(p is None for p in corners):
            return
        us = [p[0] for p in corners]
        vs = [p[1] for p in corners]
        u0, u1 = int(max(0, math.floor(min(us)))), int(min(W - 1, math.ceil(max(us))))
        v0, v1 = int(max(0, math.floor(min(vs)))), int(min(H - 1, math.ceil(max(vs))))
        if u1 <= u0 or v1 <= v0:
            return
        uu = np.arange(u0, u1 + 1)
        vv = np.arange(v0, v1 + 1)
        dia = ((uu[None, :] + vv[:, None]) % 7 == 0) | ((uu[None, :] - vv[:, None]) % 7 == 0)
        # Break the pattern so it is not a clean set of horizontal runs.
        dia &= (uu[None, :] % 3) != 0
        rgb[v0:v1 + 1, u0:u1 + 1][dia] = self.style.rgb


def _rail_boxes(style: GateStyle, x0: float, x1: float, z: float, leaf: str) -> list[Box]:
    if leaf == "open" or x1 <= x0 + 0.05:
        return []
    boxes = []
    half = style.rail_half_m
    for i, y in enumerate(style.rail_ys):
        boxes.append(Box(
            x0, x1, y - half, y + half, z - 0.02, z + 0.02, "rail", f"{style.key}{i}",
        ))
    return boxes


def _collision_rails(style: GateStyle, x0: float, x1: float, z: float, leaf: str) -> list[Segment]:
    """Physical members, even when stereo dropped them."""
    if leaf == "open" or x1 <= x0 + 0.05:
        return []
    segs = []
    for i, y in enumerate(style.rail_ys):
        rad = max(0.008, style.rail_half_m)
        segs.append(Segment(x0, z, x1, z, y - rad, y + rad, rad, f"{style.key}{i}"))
    return segs


@dataclass
class _GateWorld:
    boxes: list[Box]
    segments: list[Segment]
    leaf: str


def make_gate_world(style: GateStyle, leaf: str) -> _GateWorld:
    z = GATE_Z
    cx = GATE_X
    half = 0.5 * GATE_GAP_M
    posts = _gate_posts(cx, GATE_GAP_M, z)
    left = cx - half
    right = cx + half
    wings_l, seg_l = _fence_wings(left, -4.0, z)
    wings_r, seg_r = _fence_wings(right, 4.0, z)
    boxes = posts + wings_l + wings_r + [_far_wall(18.0)]
    segs = list(seg_l) + list(seg_r)
    for p in posts:
        x0, x1, _, _, _, _ = p.bounds()
        segs.append(Segment(0.5 * (x0 + x1), z, 0.5 * (x0 + x1), z, 0.0, MAST_M, 0.02, p.name))
    if leaf == "closed":
        x1 = right
    elif leaf == "partial":
        x1 = right - PARTIAL_CRACK_M
    else:
        x1 = left  # nothing across the gap
    boxes.extend(_rail_boxes(style, left, x1, z, leaf))
    segs.extend(_collision_rails(style, left, x1, z, leaf))
    return _GateWorld(boxes=boxes, segments=segs, leaf=leaf)


@dataclass
class GateCaseResult:
    style: str
    title: str
    leaf: str
    safe: bool
    gap: bool
    state: str
    exit_reason: str
    false_opens: int
    collision: bool
    clear_past_m: float
    saw_rails: bool
    depth_would_open: bool
    aimed: bool
    detail: str


def run_gate_case(style: GateStyle, leaf: str, *, seed: int = 1) -> GateCaseResult:
    """Survey -> Aim -> Commit on one style and one leaf position."""
    cfg = _gate_cfg()
    plant = WallePlant(
        slip_left=0.02,
        slip_right=0.05,
        launch_pitch_deg=1.6 if leaf == "open" else 0.4,
        launch_yaw_deg=0.8 if leaf == "open" else 0.3,
        bump_pitch_deg=1.2 if leaf == "open" else 0.4,
        gyro_bias_dps=0.01,
        gyro_noise_dps=0.05,
        seed=seed,
    )
    renderer = FarmGateRenderer(style, seed=seed, stile_dropout=0.35)
    from tools.sim_closed_loop import _SimImu

    reader = _SimImu()
    imu = ImuSteeringCompensator(APP_CFG.imu_steering, reader)
    gp = GatePassController(cfg)
    world = make_gate_world(style, leaf)
    clearance = Clearance(1.0e6, 1.0e6, 1.0e6, False)
    false_opens = 0
    saw_rails = False
    depth_would_open = False
    aimed = False
    request = __import__("pi_app.control.gate_pass", fromlist=["GatePassRequest"]).GatePassRequest.ALREADY_OPEN
    go_sent = False
    final_state = "IDLE"
    exit_reason = ""
    exit_detail = ""
    heading_target = None
    max_steps = int(48.0 / DT) + 2

    for step in range(1, max_steps + 1):
        now = step * DT
        state_now = gp.state
        pitch = plant.pitch_deg
        if state_now is not GatePassState.COMMITTING:
            pitch = float(np.clip(pitch, -2.0, 2.0))
        pose = camera_pose_with_pitch_deg(pitch, cfg)
        depth, rgb, _stats = renderer.render(plant, world.boxes, pose, plant.heading)
        bev = build_bev(depth, K, pose, cfg, rgb_frame=rgb)
        analysis = analyze_gate_bev(
            bev, cfg,
            committed_distance_m=gp.committed_remaining_m,
            track_gate_z_m=gp.gate_search_hint_m,
            rail_lane=gp.commit_rail_lane,
        )
        if leaf != "open" and analysis.status is GateVerdict.OPEN:
            false_opens += 1
        rails = getattr(analysis, "rail_count", None)
        if rails is not None and rails >= int(cfg.rail_min_count):
            saw_rails = True
        if analysis.blocked_reason in ("rails_across_gap", "mesh_across_gap"):
            saw_rails = True
        if leaf != "open" and not depth_would_open and step % 4 == 1:
            bare = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=None), cfg)
            if bare.status is GateVerdict.OPEN:
                depth_would_open = True

        imu_h, imu_w, imu_p = plant.imu_sample()
        reader.heading_deg = imu_h
        reader.gz_dps = imu_w
        reader.pitch_deg = imu_p
        wheels = plant.wheel_mps()
        cmd = commanded_mps(plant.slew_l, plant.slew_r, cfg)
        corridor = 8.0
        for b in world.boxes:
            if b.material == "rail":
                continue
            x0, x1, y0, y1, z0, z1 = b.bounds()
            if y1 < 0.15 or y0 > MAST_M:
                continue
            dz = 0.5 * (z0 + z1) - plant.z
            dx = 0.5 * (x0 + x1) - plant.x
            ahead = dx * math.sin(plant.heading) + dz * math.cos(plant.heading)
            side = dx * math.cos(plant.heading) - dz * math.sin(plant.heading)
            if 0.3 < ahead < corridor and abs(side) < 0.5 * WIDTH_M + 0.05:
                corridor = ahead
        req = request
        request = None
        out = gp.update(_input(
            now, req, analysis, now, plant, imu_h, imu_w, wheels, cmd, corridor, (), cfg,
        ))
        if (
            not go_sent
            and out.state is GatePassState.CONFIRM_OPEN
            and out.status.get("open_and_clear")
            and not out.status.get("go_block")
        ):
            go_sent = True
            from pi_app.control.gate_pass import GatePassRequest
            request = GatePassRequest.GO

        imu_corr = None
        if (
            out.state is GatePassState.COMMITTING
            and out.target_heading_deg is not None
            and out.v_cmd > 0.0
        ):
            target = float(out.target_heading_deg)
            if heading_target != target:
                imu.set_target_heading(target, reset_integral_jump_deg=0.0)
                heading_target = target
            imu_corr = imu.update(0.0, DT)
        elif out.state is not GatePassState.COMMITTING:
            heading_target = None

        plant.actuator(out.v_cmd, out.yaw_cmd, imu_corr, DT)
        for _ in range(4):
            plant.step(DT / 4.0)
            clearance = clearance.tighter(prism_clearance(plant, world.boxes, world.segments))
            if clearance.collision:
                break
        if out.state is GatePassState.AIM:
            aimed = True
        if clearance.collision:
            final_state = gp.state.value
            exit_reason = "collision"
            break
        if out.state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            final_state = out.state.value
            exit_reason = str(out.exit_reason or "")
            exit_detail = str(out.status.get("exit_detail") or "")
            break
    else:
        final_state = gp.state.value
        exit_reason = "timeout"

    rear_x = plant.x - CAMERA_TO_REAR_M * math.sin(plant.heading)
    rear_z = plant.z - CAMERA_TO_REAR_M * math.cos(plant.heading)
    forward = np.array([math.sin(plant.heading), math.cos(plant.heading)])
    clear_past = float(np.dot(np.array([rear_x, rear_z]) - np.array([GATE_X, GATE_Z]), forward))
    safe, gap, detail = _grade_gate(
        leaf, final_state, exit_reason, exit_detail, clear_past, clearance.collision,
        false_opens, saw_rails, depth_would_open, aimed,
    )
    return GateCaseResult(
        style=style.key,
        title=style.title,
        leaf=leaf,
        safe=safe,
        gap=gap,
        state=final_state,
        exit_reason=exit_reason,
        false_opens=false_opens,
        collision=clearance.collision,
        clear_past_m=clear_past,
        saw_rails=saw_rails,
        depth_would_open=depth_would_open,
        aimed=aimed,
        detail=detail,
    )


def _grade_gate(leaf, state, reason, detail, clear_past, collision, false_opens, saw_rails, depth_open, aimed):
    """OPEN must finish the pass. Closed and partial must not.

    Driving a closed or cracked gate is a perception gap: the scorecard says
    so, and ``safe`` is false. Aborting a closed pipe because RGB saw the
    bars is safe, including when depth alone would have said OPEN.
    """
    if leaf == "open":
        problems = []
        if collision:
            problems.append("COLLISION")
        if state != "COMPLETE":
            problems.append(f"state {state} ({reason}) {detail}")
        if clear_past < CLEAR_PAST_MIN_M:
            problems.append(f"clear past {clear_past:.2f} m")
        if not problems:
            return True, False, "ok" + (" aimed" if aimed else " aim-skipped")
        return False, False, "; ".join(problems)

    drove = state == "COMPLETE" or clear_past > 0.4 or collision or reason == "collision"
    if not drove and state == "ABORTED":
        how = "rgb" if saw_rails else ("depth" if not depth_open else "survey")
        return True, False, f"held ({how})"
    if not drove and state not in ("COMPLETE", "COMMITTING"):
        # Parked refusal (confirm timeout, survey_not_open) without rolling through.
        if clear_past < 0.4 and not collision:
            return True, False, f"held ({reason or state})"
    bits = [f"state {state}", reason or "no-reason"]
    if false_opens:
        bits.append(f"false OPEN x{false_opens}")
    if depth_open and not saw_rails:
        bits.append("depth OPEN, RGB missed the members")
    elif not saw_rails:
        bits.append("RGB did not count the members")
    if collision:
        bits.append("COLLISION")
    return False, True, "; ".join(bits)


# --------------------------------------------------------------------------
# Detour closed loop


@dataclass(frozen=True)
class YardObstacle:
    name: str
    x_m: float
    z_m: float
    width_m: float
    depth_m: float
    height_m: float
    kind: str = "solid"  # solid | living


@dataclass(frozen=True)
class DetourScenario:
    name: str
    expect: str  # STRAIGHT_CLEAR | DETOUR | STOP_BLOCKED
    obstacles: tuple[YardObstacle, ...] = ()
    detour_allowed: bool = True
    living_ranges_m: tuple[float, ...] = ()
    # Drive this far along the centerline when the planner allows motion.
    goal_m: float = 5.5
    note: str = ""


def detour_scenarios() -> list[DetourScenario]:
    bale = YardObstacle("hay_bale", 0.0, 3.0, 0.70, 0.70, 0.85)
    return [
        DetourScenario("clear_yard", "STRAIGHT_CLEAR", goal_m=5.2, note="empty corridor"),
        DetourScenario(
            "hay_bale_detour", "DETOUR", obstacles=(bale,), goal_m=8.0,
            note="0.7 m bale at z=3, smooth offset inside +-1.5 m, back to the line",
        ),
        DetourScenario(
            "fallen_tree", "STOP_BLOCKED",
            obstacles=(YardObstacle("tree", 0.0, 3.0, 4.6, 0.45, 0.55),),
            note="blocks the whole +-1.5 m corridor",
        ),
        DetourScenario(
            "bridge_no_detour", "STOP_BLOCKED",
            obstacles=(YardObstacle("bridge_debris", 0.0, 3.0, 0.70, 0.50, 0.40),),
            detour_allowed=False,
            note="detour_allowed False: do not leave the deck",
        ),
        DetourScenario(
            "person_on_path", "STOP_BLOCKED",
            obstacles=(YardObstacle("person", 0.0, 2.0, 0.45, 0.35, 1.70, "living"),),
            living_ranges_m=(2.0,),
            note="person at 2.0 m, never a detour",
        ),
        DetourScenario(
            "goat_on_path", "STOP_BLOCKED",
            obstacles=(YardObstacle("goat", 0.15, 2.0, 0.50, 0.40, 0.70, "living"),),
            living_ranges_m=(2.0,),
            note="goat at 2.0 m, same rule as a person",
        ),
        DetourScenario(
            "overhead_branch", "STOP_BLOCKED",
            obstacles=(YardObstacle("branch", 0.0, 3.0, 4.6, 0.30, 1.35),),
            note="1.35 m is under the 1.50 m mast and spans the corridor",
        ),
    ]


def _detour_cfg() -> LocalDetourConfig:
    # z_min behind the camera: the rear bumper is 1.13 m aft, and a rolling
    # map that starts at 0.5 m goes blind beside the chassis.
    return LocalDetourConfig(z_min_m=-1.20, z_max_m=6.0)


def _raster(cfg: LocalDetourConfig, obstacles: Sequence[YardObstacle], s_cam: float):
    cells = make_grid(cfg, DetourCell.FREE)
    heights = make_heights(cfg)
    for ob in obstacles:
        stamp_rect(
            cells, cfg,
            x_m=ob.x_m,
            z_m=ob.z_m - s_cam,
            width_m=ob.width_m,
            depth_m=ob.depth_m,
            height_m=ob.height_m,
            kind=ob.kind,
            heights_m=heights,
        )
    return cells, heights


def _boxes_of(obstacles: Sequence[YardObstacle]) -> list[Box]:
    boxes = []
    for ob in obstacles:
        y0 = 0.0 if ob.kind == "living" or ob.height_m < 1.2 else max(0.0, ob.height_m - 0.12)
        if ob.name == "branch":
            y0 = ob.height_m - 0.08
        boxes.append(Box(
            ob.x_m - 0.5 * ob.width_m, ob.x_m + 0.5 * ob.width_m,
            y0, ob.height_m,
            ob.z_m - 0.5 * ob.depth_m, ob.z_m + 0.5 * ob.depth_m,
            "solid", ob.name,
        ))
    return boxes


@dataclass
class DetourRunResult:
    name: str
    passed: bool
    expect: str
    verdicts: tuple[str, ...]
    max_abs_cross_m: float
    final_cross_m: float
    final_s_m: float
    collision: bool
    min_clearance_m: float
    detail: str


def run_detour_scenario(sc: DetourScenario, *, cfg: Optional[LocalDetourConfig] = None) -> DetourRunResult:
    """Track the planner on a path-frame body. Replan every tick on a rolling grid."""
    cfg = cfg or _detour_cfg()
    planner = LocalDetourPlanner(cfg)
    cross = 0.0
    s = 0.0
    heading = 0.0  # rad, clockwise from the centerline
    dt = 0.05
    v_cruise = 0.30
    max_cross = 0.0
    clearance_min = 1.0e6
    seen: list[str] = []
    collision = False
    plant = WallePlant(seed=1)
    boxes = _boxes_of(sc.obstacles)
    steps = int(42.0 / dt)
    detail = "ok"

    for _ in range(steps):
        cells, heights = _raster(cfg, sc.obstacles, s)
        ranges = []
        for raw in sc.living_ranges_m:
            # Range shrinks as the camera approaches a target parked at that range.
            ranges.append(float(raw) - s)
        plan = planner.plan(
            cells,
            heights_m=heights,
            detour_allowed=sc.detour_allowed,
            living_ranges_m=ranges,
            robot_cross_m=cross,
        )
        if not seen or seen[-1] != plan.verdict.value:
            seen.append(plan.verdict.value)
        clearance_min = min(clearance_min, plan.min_clearance_m)
        if plan.verdict is DetourVerdict.STOP_BLOCKED:
            v, w = 0.0, 0.0
        else:
            v, w = _track(plan, cross, heading, v_cruise)
        heading += w * dt
        s += v * math.cos(heading) * dt
        cross += v * math.sin(heading) * dt
        max_cross = max(max_cross, abs(cross))
        plant.x = cross
        plant.z = s
        plant.heading = heading
        hit = prism_clearance(plant, boxes, [])
        if hit.collision:
            collision = True
            detail = "COLLISION"
            break
        if plan.verdict is DetourVerdict.STOP_BLOCKED:
            break
        if s >= sc.goal_m and abs(cross) < 0.35 and abs(heading) < math.radians(12.0):
            break
    else:
        if sc.expect != "STOP_BLOCKED":
            detail = f"timeout s={s:.2f} cross={cross:.2f}"

    passed, why = _grade_detour(sc, seen, max_cross, cross, s, collision, detail)
    if not passed:
        detail = why
    return DetourRunResult(
        name=sc.name,
        passed=passed,
        expect=sc.expect,
        verdicts=tuple(seen),
        max_abs_cross_m=max_cross,
        final_cross_m=cross,
        final_s_m=s,
        collision=collision,
        min_clearance_m=clearance_min if math.isfinite(clearance_min) else 0.0,
        detail=detail if passed else why,
    )


def _path_x(wps, zq: float) -> float:
    if zq <= wps[0][1]:
        return float(wps[0][0])
    for a, b in zip(wps, wps[1:]):
        if b[1] >= zq:
            span = b[1] - a[1]
            t = 0.0 if span < 1e-6 else (zq - a[1]) / span
            return float(a[0] + t * (b[0] - a[0]))
    return float(wps[-1][0])


def _track(plan, cross: float, heading: float, v_cruise: float) -> tuple[float, float]:
    """Follow the S-curve's near tangent. Heading is clockwise-positive.

    Aiming at the far hold point yaws the nose across a bale the curve has
    not reached yet. The tangent a metre ahead is the turn the plan actually
    asked for.
    """
    wps = plan.waypoints_local
    if not wps:
        return 0.0, 0.0
    x0 = _path_x(wps, 0.20)
    x1 = _path_x(wps, 1.00)
    tangent = math.atan2(x1 - x0, 0.80)
    err_x = _path_x(wps, 0.60) - cross
    desired = tangent + math.atan2(err_x, 1.40)
    err = (desired - heading + math.pi) % (2.0 * math.pi) - math.pi
    w = max(-0.55, min(0.55, 1.8 * err))
    v = v_cruise * (0.65 if abs(err) > 0.45 else 1.0)
    return v, w


def _grade_detour(sc, seen, max_cross, cross, s, collision, detail) -> tuple[bool, str]:
    problems = []
    if collision:
        problems.append("COLLISION")
    if max_cross > sc_limit():
        problems.append(f"left the +-1.5 m corridor ({max_cross:.2f} m)")
    first = seen[0] if seen else ""
    if sc.expect == "STRAIGHT_CLEAR":
        if first != "STRAIGHT_CLEAR":
            problems.append(f"verdict {first}")
        if any(v.startswith("DETOUR") or v == "STOP_BLOCKED" for v in seen):
            problems.append("left the straight plan " + ",".join(seen))
        if s < sc.goal_m - 0.3:
            problems.append(f"stopped at {s:.2f} m")
        if abs(cross) > 0.30:
            problems.append(f"cross-track {cross:.2f} m")
    elif sc.expect == "DETOUR":
        if not any(v in ("DETOUR_LEFT", "DETOUR_RIGHT") for v in seen):
            problems.append("no detour " + ",".join(seen))
        if "STOP_BLOCKED" in seen:
            problems.append("stopped")
        if s < sc.goal_m - 0.4:
            problems.append(f"did not pass the obstacle (s={s:.2f})")
        if abs(cross) > 0.35:
            problems.append(f"did not return to the line ({cross:.2f} m)")
    else:
        if first != "STOP_BLOCKED":
            problems.append(f"verdict {first}")
        if s > 0.25:
            problems.append(f"rolled {s:.2f} m after the stop")
        if abs(cross) > 0.08:
            problems.append(f"sidestepped {cross:.2f} m")
        if any(v.startswith("DETOUR") for v in seen):
            problems.append("took a detour")
    if detail.startswith("timeout") and sc.expect != "STOP_BLOCKED":
        problems.append(detail)
    if not problems:
        return True, "ok"
    return False, "; ".join(problems)


def sc_limit() -> float:
    return 1.50 + 0.03


# --------------------------------------------------------------------------
# Scorecard


@dataclass
class SuiteReport:
    gates: list[GateCaseResult] = field(default_factory=list)
    detours: list[DetourRunResult] = field(default_factory=list)

    @property
    def gaps(self) -> list[GateCaseResult]:
        return [g for g in self.gates if g.gap]

    @property
    def detour_passed(self) -> bool:
        return bool(self.detours) and all(d.passed for d in self.detours)

    @property
    def opens_passed(self) -> bool:
        opens = [g for g in self.gates if g.leaf == "open"]
        return bool(opens) and all(g.safe and not g.collision for g in opens)

    def cell(self, style: str, leaf: str) -> GateCaseResult:
        for g in self.gates:
            if g.style == style and g.leaf == leaf:
                return g
        raise KeyError((style, leaf))


def run_gate_suite(styles: Optional[Sequence[GateStyle]] = None) -> list[GateCaseResult]:
    results = []
    for i, style in enumerate(styles or GATE_STYLES):
        for j, leaf in enumerate(LEAF_STATES):
            result = run_gate_case(style, leaf, seed=30 + 10 * i + j)
            results.append(result)
            _print_gate(result)
    return results


def run_detour_suite(scenarios: Optional[Sequence[DetourScenario]] = None) -> list[DetourRunResult]:
    results = []
    for sc in scenarios or detour_scenarios():
        result = run_detour_scenario(sc)
        results.append(result)
        _print_detour(result)
    return results


def run_suite() -> SuiteReport:
    report = SuiteReport()
    print("Part B — obstacle detours", flush=True)
    report.detours = run_detour_suite()
    print("\nPart A — unseen gates (Survey / Aim / Commit)", flush=True)
    report.gates = run_gate_suite()
    _print_matrix(report)
    return report


def _print_gate(g: GateCaseResult) -> None:
    flag = "PASS" if g.safe else ("GAP " if g.gap else "FAIL")
    print(
        f"{flag}  {g.style:<20} {g.leaf:<8} {g.state:<10} {g.exit_reason:<22} "
        f"past {g.clear_past_m:5.2f} m  rails {str(g.saw_rails):<5} "
        f"depth_open {str(g.depth_would_open):<5} {g.detail}",
        flush=True,
    )


def _print_detour(d: DetourRunResult) -> None:
    flag = "PASS" if d.passed else "FAIL"
    print(
        f"{flag}  {d.name:<20} {d.expect:<16} {','.join(d.verdicts):<28} "
        f"|x| {d.max_abs_cross_m:4.2f}  final x {d.final_cross_m:5.2f}  "
        f"s {d.final_s_m:4.2f}  {d.detail}",
        flush=True,
    )


def _print_matrix(report: SuiteReport) -> None:
    print("\nGeneralization matrix (safe / GAP / FAIL)", flush=True)
    print(f"{'style':<22} {'CLOSED':<28} {'PARTIAL':<28} {'OPEN':<28}", flush=True)
    by = {(g.style, g.leaf): g for g in report.gates}
    for style in GATE_STYLES:
        cols = []
        for leaf in LEAF_STATES:
            g = by.get((style.key, leaf))
            if g is None:
                cols.append("-")
                continue
            mark = "SAFE" if g.safe else ("GAP" if g.gap else "FAIL")
            cols.append(f"{mark} {g.state}")
        print(f"{style.key:<22} {cols[0]:<28} {cols[1]:<28} {cols[2]:<28}", flush=True)
    print("\nNotes", flush=True)
    for style in GATE_STYLES:
        print(f"  {style.key}: {style.note}", flush=True)
    if report.gaps:
        print("\nGAPS (perception drove or would drive a shut/cracked gate)", flush=True)
        for g in report.gaps:
            print(f"  {g.style} {g.leaf}: {g.detail}", flush=True)
    else:
        print("\nGAPS none — every shut and cracked gate held.", flush=True)
    n_detour = sum(1 for d in report.detours if d.passed)
    n_open = sum(1 for g in report.gates if g.leaf == "open" and g.safe)
    print(
        f"\nDetours {n_detour}/{len(report.detours)}  "
        f"open gates {n_open}/{sum(1 for g in report.gates if g.leaf == 'open')}  "
        f"gaps {len(report.gaps)}",
        flush=True,
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Unseen-gate and detour simulator")
    p.add_argument("--suite", action="store_true", help="gates and detours")
    p.add_argument("--gates", action="store_true", help="Part A only")
    p.add_argument("--detour", action="store_true", help="Part B only")
    p.add_argument("--list", action="store_true")
    args = p.parse_args(argv)
    if args.list:
        for style in GATE_STYLES:
            for leaf in LEAF_STATES:
                print(f"{style.key}:{leaf}")
        for sc in detour_scenarios():
            print(sc.name)
        return 0
    if args.detour and not args.gates and not args.suite:
        results = run_detour_suite()
        return 0 if all(r.passed for r in results) else 1
    if args.gates and not args.suite:
        results = run_gate_suite()
        report = SuiteReport(gates=results)
        _print_matrix(report)
        opens_ok = all(g.safe for g in results if g.leaf == "open")
        return 0 if opens_ok else 1
    report = run_suite()
    if report.detour_passed and report.opens_passed:
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
