#!/usr/bin/env python3
"""Gate pass Phase 3: 2D differential-drive simulator and snapshot replay.

Renders depth frames of a box world from the robot's pose, runs the real
gate_pass BEV + analysis and the gate_reposition planner on them, and drives
a first-order-lag differential-drive model with compute_reposition_command
(the plan is re-checked against a fresh BEV every render). Optional PNG of
every scenario and snapshot (matplotlib, imported only when --out-png).

    python3 tools/sim_gate_pass.py [--snapshots A.npz B.npz ...]
        [--out-png report.png] [--bench N] [--json] [--set name=value ...]

Exit 1 when a synthetic scenario does not meet its expectation.
stdlib + numpy (matplotlib optional). No hardware, no config, no depthai.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable, Optional

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.gate_pass import (  # noqa: E402
    BevCell,
    CameraPose,
    GatePassConfig,
    analyze_gate_bev,
    build_bev,
    camera_pose_from_gravity,
)
from pi_app.control.gate_reposition import (  # noqa: E402
    RepositionPlan,
    RepositionVerdict,
    compute_reposition_command,
    footprint_corners,
    plan_from_analysis,
    recheck_plan,
)

# This unit's CAM_A intrinsics at 640 x 400 (snapshot metadata).
H, W = 400, 640
K = (456.8863220214844, 456.9386901855469, 334.9549865722656, 198.70880126953125)

Box = tuple[float, float, float, float, float, float]  # x0, x1, z0, z1, h0, h1 (world)


# --------------------------------------------------------------------------
# Rendering


def _slab(coeff: np.ndarray, off: float, lo: float, hi: float) -> tuple[np.ndarray, np.ndarray]:
    """t such that off + coeff * t is in [lo, hi)."""
    t_lo = np.full(coeff.shape, -np.inf)
    t_hi = np.full(coeff.shape, np.inf)
    pos = coeff > 1e-12
    neg = coeff < -1e-12
    t_lo[pos] = (lo - off) / coeff[pos]
    t_hi[pos] = (hi - off) / coeff[pos]
    t_lo[neg] = (hi - off) / coeff[neg]
    t_hi[neg] = (lo - off) / coeff[neg]
    flat = ~pos & ~neg
    if not (lo <= off < hi):
        t_lo[flat] = np.inf
        t_hi[flat] = -np.inf
    return t_lo, t_hi


_RAYS: dict = {}


def _rays() -> tuple[np.ndarray, np.ndarray]:
    if "r" not in _RAYS:
        fx, fy, cx, cy = K
        xn = (np.arange(W, dtype=np.float64) - cx) / fx
        yn = (np.arange(H, dtype=np.float64) - cy) / fy
        _RAYS["r"] = np.meshgrid(xn, yn)
    return _RAYS["r"]


def render_world_depth(
    boxes: list[Box], cam_x: float, cam_z: float, heading_rad: float, cfg: GatePassConfig
) -> np.ndarray:
    """uint16 depth (mm, camera z) of level ground + world boxes; sky = 0."""
    xn, yn = _rays()
    s, c = math.sin(heading_rad), math.cos(heading_rad)
    ax = xn * c + s  # dX/dt
    az = -xn * s + c  # dZ/dt
    hcam = float(cfg.camera_height_m)
    t_hit = np.full((H, W), np.inf)
    g = yn > 1e-6
    tg = np.where(g, hcam / np.where(g, yn, 1.0), np.inf)
    t_hit = np.where(g & (tg > 0.2) & (tg < 6.5), tg, t_hit)
    for x0, x1, z0, z1, h0, h1 in boxes:
        a0, a1 = _slab(ax, cam_x, x0, x1)
        b0, b1 = _slab(az, cam_z, z0, z1)
        # h = hcam - t * yn in [h0, h1)
        c0, c1 = _slab(-yn, hcam, h0, h1)
        lo = np.maximum(np.maximum(a0, b0), c0)
        hi = np.minimum(np.minimum(a1, b1), c1)
        hit = (hi - lo) > 1e-6
        t_hit = np.minimum(t_hit, np.where(hit & (hi > 0.2), np.maximum(lo, 0.2), np.inf))
    depth = np.zeros((H, W), dtype=np.uint16)
    ok = np.isfinite(t_hit) & (t_hit > 0.2) & (t_hit < 6.5)
    depth[ok] = np.clip(np.round(t_hit[ok] * 1000.0), 1, 6500).astype(np.uint16)
    return depth


def _level_pose(cfg: GatePassConfig) -> CameraPose:
    return CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0)


def bev_at(boxes: list[Box], x: float, z: float, h: float, cfg: GatePassConfig):
    depth = render_world_depth(boxes, x, z, h, cfg)
    bev = build_bev(depth, K, _level_pose(cfg), cfg)
    return bev, analyze_gate_bev(bev, cfg)


# --------------------------------------------------------------------------
# Worlds


def gate_world(
    center_x: float, gap_m: float, z: float = 3.0, post_w: float = 0.12, wing: float = 2.6,
    leaf: bool = False,
) -> list[Box]:
    """Two posts and fence wings either side of a gap at depth z."""
    l, r = center_x - 0.5 * gap_m, center_x + 0.5 * gap_m
    boxes: list[Box] = [
        (l - post_w, l, z - 0.10, z + 0.10, 0.16, 1.5),
        (r, r + post_w, z - 0.10, z + 0.10, 0.16, 1.5),
        (-wing - 0.5, l - post_w, z - 0.08, z + 0.08, 0.16, 1.4),
        (r + post_w, wing + 0.5, z - 0.08, z + 0.08, 0.16, 1.4),
    ]
    if leaf:
        boxes.append((l, r, z - 0.06, z + 0.06, 0.16, 1.3))
    return boxes


def angled_leaf(x0: float, z0: float, x1: float, z1: float, n: int = 10, th: float = 0.06) -> list[Box]:
    """A gate leaf (or fence) from (x0, z0) to (x1, z1) as short boxes."""
    out: list[Box] = []
    for i in range(n):
        a = i / n
        b = (i + 1) / n
        xa, xb = x0 + a * (x1 - x0), x0 + b * (x1 - x0)
        za, zb = z0 + a * (z1 - z0), z0 + b * (z1 - z0)
        out.append((min(xa, xb) - th, max(xa, xb) + th, min(za, zb) - th, max(za, zb) + th, 0.16, 1.3))
    return out


# --------------------------------------------------------------------------
# Kinematics


@dataclass
class RobotSim:
    x: float = 0.0
    z: float = 0.0
    h: float = 0.0
    v: float = 0.0
    w: float = 0.0
    tau_s: float = 0.25
    v_gain: float = 1.0
    w_gain: float = 0.9

    def step(self, forward_norm: float, turn_norm: float, cfg: GatePassConfig, dt: float) -> None:
        mps_per_norm = cfg.commit_speed_mps / cfg.creep_v_cmd
        v_cmd = max(0.0, forward_norm) * mps_per_norm * self.v_gain
        w_cmd = math.radians(turn_norm * cfg.reposition_yaw_dps_per_norm) * self.w_gain
        a = min(1.0, dt / max(1e-6, self.tau_s))
        self.v += (v_cmd - self.v) * a
        self.w += (w_cmd - self.w) * a
        self.h += self.w * dt
        self.x += self.v * math.sin(self.h) * dt
        self.z += self.v * math.cos(self.h) * dt


def _robot_rect(x: float, z: float, h: float, cfg: GatePassConfig) -> tuple[np.ndarray, np.ndarray]:
    """True footprint (no margins), corners (4,)."""
    cfg0 = replace(cfg, side_margin_m=0.0, reposition_end_margin_m=0.0)
    X, Z = footprint_corners(np.array([x]), np.array([z]), np.array([h]), cfg0)
    return X[0], Z[0]


def _rect_box_distance(X: np.ndarray, Z: np.ndarray, box: Box) -> float:
    """Distance between a convex quad and an AABB (0 or less = touching).

    Separating-axis overlap test, else the min of point-to-segment distances
    sampled along the quad edges and the box corners against the quad.
    """
    x0, x1, z0, z1 = box[0], box[1], box[2], box[3]
    bx = np.array([x0, x1, x1, x0])
    bz = np.array([z0, z0, z1, z1])
    axes = [(1.0, 0.0), (0.0, 1.0)]
    for i in range(2):
        ex, ez = X[(i + 1) % 4] - X[i], Z[(i + 1) % 4] - Z[i]
        n = math.hypot(ex, ez)
        axes.append((-ez / n, ex / n))
    sep = False
    for ax_, az_ in axes:
        p = X * ax_ + Z * az_
        q = bx * ax_ + bz * az_
        if p.max() < q.min() or q.max() < p.min():
            sep = True
            break
    if not sep:
        return 0.0

    def seg_dist(px, pz, ax0, az0, ax1, az1):
        dx, dz = ax1 - ax0, az1 - az0
        L2 = dx * dx + dz * dz
        t = np.clip(((px - ax0) * dx + (pz - az0) * dz) / max(L2, 1e-12), 0.0, 1.0)
        return np.hypot(px - (ax0 + t * dx), pz - (az0 + t * dz))

    best = math.inf
    for i in range(4):
        j = (i + 1) % 4
        best = min(best, float(seg_dist(bx, bz, X[i], Z[i], X[j], Z[j]).min()))
        best = min(best, float(seg_dist(X, Z, bx[i], bz[i], bx[j], bz[j]).min()))
    return best


def min_box_distance(x: float, z: float, h: float, boxes: list[Box], cfg: GatePassConfig) -> float:
    X, Z = _robot_rect(x, z, h, cfg)
    d = math.inf
    for b in boxes:
        if b[5] <= cfg.obstacle_min_height_m:
            continue
        d = min(d, _rect_box_distance(X, Z, b))
    return d


@dataclass
class Rollout:
    outcome: str  # "cleared", "aborted", "collision", "timeout"
    abort_reason: Optional[str]
    abort_progress_m: Optional[float]
    trajectory: np.ndarray  # (N, 3) x, z, heading
    min_clearance_m: float
    reached_stage: bool
    stage_x_err_m: Optional[float]
    stage_heading_err_deg: Optional[float]
    rechecks: int
    max_forward_mps: float
    max_yaw_dps: float
    stop_distance_m: Optional[float] = None


def rollout(
    boxes: list[Box],
    plan: RepositionPlan,
    cfg: GatePassConfig,
    *,
    dt: float = 1.0 / 30.0,
    render_every: int = 3,
    t_max_s: float = 60.0,
    intruder: Optional[tuple[float, Box]] = None,
    robot: Optional[RobotSim] = None,
) -> Rollout:
    """Closed loop: tracker on odometry, re-check on every rendered frame,
    then a heading-held straight passage until the rear clears the gate.

    intruder: (progress_m, box) appears in the world once the robot passes
    that progress along the plan (the dynamic-obstacle case).
    """
    r = robot or RobotSim()
    world = list(boxes)
    traj = [(r.x, r.z, r.h)]
    min_clear = math.inf
    phase = "track"
    tick = 0
    rechecks = 0
    reached = False
    x_err = h_err = None
    vmax = wmax = 0.0
    abort_reason: Optional[str] = None
    abort_prog: Optional[float] = None
    progress = 0.0
    gate_z = plan.target.gate_z_m if plan.target else 0.0
    z_end = gate_z + cfg.camera_to_rear_m + cfg.clear_past_m
    mps_per_norm = cfg.commit_speed_mps / cfg.creep_v_cmd
    while tick * dt < t_max_s:
        if intruder is not None and progress >= intruder[0] and intruder[1] not in world:
            world.append(intruder[1])
        if phase == "track":
            if tick % render_every == 0:
                bev, _ = bev_at(world, r.x, r.z, r.h, cfg)
                rechecks += 1
                why = recheck_plan(bev, plan, r.x, r.z, r.h, progress, cfg)
                if why:
                    abort_reason, abort_prog = why, progress
                    phase = "stopping"
            if phase == "track":
                cmd = compute_reposition_command(r.x, r.z, r.h, plan, cfg)
                progress = cmd.progress_m
                if cmd.abort_reason:
                    abort_reason, abort_prog = cmd.abort_reason, progress
                    phase = "stopping"
                    f, t = 0.0, 0.0
                elif cmd.reached_stage:
                    reached = True
                    tx = plan.target.center_x_m if plan.target else 0.0
                    x_err = r.x - tx
                    h_err = math.degrees(r.h)
                    phase = "pass"
                    f, t = 0.0, 0.0
                else:
                    f, t = cmd.forward_norm, cmd.turn_norm
        if phase == "pass":
            # v1 COMMITTING stand-in: creep, hold the stage heading.
            f = cfg.creep_v_cmd * min(1.0, cfg.reposition_speed_mps / cfg.commit_speed_mps)
            t = max(-0.15, min(0.15, -2.0 * math.degrees(r.h) / cfg.reposition_yaw_dps_per_norm))
            if tick % render_every == 0:
                bev, _ = bev_at(world, r.x, r.z, r.h, cfg)
                rechecks += 1
                why = recheck_plan(bev, plan, r.x, r.z, r.h, progress, cfg)
                if why:
                    abort_reason, abort_prog = why, progress
                    phase = "stopping"
            if r.z - cfg.camera_to_rear_m >= gate_z + 0.1 and r.z >= z_end - 0.05:
                break
        if phase == "stopping":
            f, t = 0.0, 0.0
            if abs(r.v) < 1e-3 and abs(r.w) < 1e-3:
                break
        r.step(f, t, cfg, dt)
        if phase == "pass":
            d = math.hypot(r.x - traj[-1][0], r.z - traj[-1][1])
            progress += d
        vmax = max(vmax, abs(r.v))
        wmax = max(wmax, abs(math.degrees(r.w)))
        traj.append((r.x, r.z, r.h))
        d = min_box_distance(r.x, r.z, r.h, world, cfg)
        min_clear = min(min_clear, d)
        tick += 1
        if d <= 0.0:
            return Rollout("collision", abort_reason, abort_prog, np.array(traj), d, reached,
                           x_err, h_err, rechecks, vmax, wmax)
    if abort_reason:
        outcome = "aborted"
    elif tick * dt >= t_max_s:
        outcome = "timeout"
    else:
        outcome = "cleared"
    stop_d = None
    if intruder is not None and intruder[1] in world:
        stop_d = min_box_distance(r.x, r.z, r.h, [intruder[1]], cfg)
    return Rollout(outcome, abort_reason, abort_prog, np.array(traj), min_clear, reached,
                   x_err, h_err, rechecks, vmax, wmax, stop_d)


# --------------------------------------------------------------------------
# Scenarios


@dataclass
class Scenario:
    key: str
    title: str
    boxes: list[Box]
    expect: tuple[str, ...]  # acceptable verdicts
    rollout: bool = False
    cfg_overrides: dict = field(default_factory=dict)
    intruder: Optional[tuple[float, Box]] = None
    expect_rollout: Optional[str] = None  # "cleared" | "aborted"


def scenarios() -> list[Scenario]:
    jog = gate_world(0.0, 1.8, z=3.0) + angled_leaf(0.9, 3.05, -0.1, 4.0) + angled_leaf(-2.5, 4.4, -0.3, 4.9)
    tight = {"side_margin_m": 0.05, "min_clear_width_m": 1.05,
             "handoff_max_offset_m": 0.02, "heading_abort_deg": 0.5}
    return [
        Scenario("straight", "1: straight open gate 1.8 m, centred, 3.0 m",
                 gate_world(0.0, 1.8, z=3.0), ("STRAIGHT_OK",), rollout=True, expect_rollout="cleared"),
        # The rear 1.2 m behind the camera ends up beside the start pose, on
        # ground no forward camera pose saw: the blind swing equals the
        # lateral shift, so 0.65 m is past max_unobserved_swing_m (0.30).
        Scenario("offset_065", "2: offset +0.65 m, 3.2 m, 1.8 m (defaults)",
                 gate_world(0.65, 1.8, z=3.2), ("NO_GO",)),
        Scenario("offset_065_relaxed", "2b: same, blind swing 0.70 m (SIM ONLY)",
                 gate_world(0.65, 1.8, z=3.2), ("REPOSITION_PLAN",), rollout=True,
                 cfg_overrides={"max_unobserved_swing_m": 0.70}, expect_rollout="cleared"),
        Scenario("offset_030", "2c: offset +0.30 m, 3.2 m, 1.8 m (defaults)",
                 gate_world(0.30, 1.8, z=3.2), ("REPOSITION_PLAN",), rollout=True, expect_rollout="cleared"),
        Scenario("jogged", "3: partial-open leaf + angled fence behind",
                 jog, ("NO_GO", "REPOSITION_PLAN", "STRAIGHT_OK"), rollout=True, expect_rollout="cleared"),
        Scenario("man_gate", "4: man gate 1.05 m (0.10 m/side), default margin",
                 gate_world(0.0, 1.05, z=2.8, wing=2.0), ("NO_GO",)),
        Scenario("man_gate_tight", "4b: man gate 1.05 m, side_margin_m 0.05",
                 gate_world(0.0, 1.05, z=2.8, wing=2.0), ("STRAIGHT_OK", "NO_GO"),
                 rollout=True, cfg_overrides=tight, expect_rollout="cleared"),
        Scenario("closed", "5: closed gate", gate_world(0.0, 1.8, z=3.0, leaf=True), ("NO_GO",)),
        Scenario("intruder", "5b: offset +0.30 m, obstacle steps in at 0.5 m",
                 gate_world(0.30, 1.8, z=3.2), ("REPOSITION_PLAN",), rollout=True,
                 intruder=(0.5, (0.0, 0.40, 1.55, 1.85, 0.0, 1.7)), expect_rollout="aborted"),
    ]


def _cfg_with(base: GatePassConfig, overrides: dict) -> GatePassConfig:
    return replace(base, **overrides) if overrides else base


def run_scenario(sc: Scenario, base_cfg: GatePassConfig, do_rollout: bool = True) -> dict:
    cfg = _cfg_with(base_cfg, sc.cfg_overrides)
    bev, analysis = bev_at(sc.boxes, 0.0, 0.0, 0.0, cfg)
    t0 = time.perf_counter()
    plan = plan_from_analysis(bev, analysis, cfg)
    plan_ms = (time.perf_counter() - t0) * 1000.0
    out = {
        "boxes": sc.boxes, "intruder": sc.intruder,
        "key": sc.key, "title": sc.title, "cfg": cfg, "bev": bev, "analysis": analysis,
        "plan": plan, "plan_ms": plan_ms, "rollout": None,
        "verdict_ok": plan.verdict.value in sc.expect,
    }
    ok = out["verdict_ok"]
    if do_rollout and sc.rollout and plan.drivable:
        ro = rollout(sc.boxes, plan, cfg, intruder=sc.intruder)
        out["rollout"] = ro
        if sc.expect_rollout == "cleared":
            ok = ok and ro.outcome == "cleared" and ro.min_clearance_m > 0.0
        elif sc.expect_rollout == "aborted":
            ok = ok and ro.outcome == "aborted" and ro.min_clearance_m > 0.0
    elif sc.rollout and sc.expect_rollout == "cleared" and plan.verdict is RepositionVerdict.NO_GO:
        # A NO_GO is acceptable only where the scenario allows it.
        ok = ok and "NO_GO" in sc.expect
    out["ok"] = bool(ok)
    return out


# --------------------------------------------------------------------------
# Snapshots


def load_snapshot(path: Path) -> tuple[np.ndarray, dict]:
    data = np.load(path, allow_pickle=False)
    depth = np.asarray(data["depth"])
    raw = data["meta"]
    meta_s = raw.item() if raw.shape == () else bytes(raw).decode("utf-8")
    if isinstance(meta_s, bytes):
        meta_s = meta_s.decode("utf-8")
    return depth, json.loads(meta_s)


def run_snapshot(path: Path, cfg: GatePassConfig) -> dict:
    depth, meta = load_snapshot(path)
    intr = meta.get("intrinsics") or K
    pose = camera_pose_from_gravity(meta.get("accel_mss"), cfg)
    bev = build_bev(depth, intr, pose, cfg)
    analysis = analyze_gate_bev(bev, cfg)
    t0 = time.perf_counter()
    plan = plan_from_analysis(bev, analysis, cfg)
    ms = (time.perf_counter() - t0) * 1000.0
    return {"key": path.stem, "title": path.name, "cfg": cfg, "bev": bev,
            "analysis": analysis, "plan": plan, "plan_ms": ms, "rollout": None, "ok": True}


def bench(results: list[dict], n: int) -> dict:
    times: list[float] = []
    for res in results:
        for _ in range(n):
            t0 = time.perf_counter()
            plan_from_analysis(res["bev"], res["analysis"], res["cfg"])
            times.append((time.perf_counter() - t0) * 1000.0)
    a = np.array(times)
    return {"n": int(a.size), "median_ms": float(np.median(a)), "p95_ms": float(np.percentile(a, 95)),
            "max_ms": float(a.max())}


# --------------------------------------------------------------------------
# Report


def _summary(res: dict) -> dict:
    p: RepositionPlan = res["plan"]
    a = res["analysis"]
    ro: Optional[Rollout] = res["rollout"]
    d = {
        "key": res["key"],
        "v1_status": a.status.value, "v1_reason": a.blocked_reason,
        "gate_z_m": a.gate_z_m, "v1_center_x_m": a.center_x_m, "v1_width_m": a.clear_width_m,
        "verdict": p.verdict.value, "reason": p.reason,
        "target": None if p.target is None else {
            "center_x_m": round(p.target.center_x_m, 3), "gate_z_m": round(p.target.gate_z_m, 3),
            "clear_width_m": round(p.target.clear_width_m, 3)},
        "z_lead_m": p.z_lead_m, "shift_len_m": p.shift_len_m, "z_stage_m": p.z_stage_m,
        "max_curvature_inv_m": round(p.max_curvature_inv_m, 3),
        "max_heading_deg": round(p.max_heading_deg, 1),
        "min_clearance_m": p.min_clearance_m, "unknown_frac": round(p.unknown_frac, 4),
        "max_swing_m": round(p.max_swing_m, 3), "candidates": p.candidates_checked,
        "failures": dict(p.failures), "plan_ms": round(res["plan_ms"], 3), "ok": res["ok"],
    }
    if ro is not None:
        d["rollout"] = {
            "outcome": ro.outcome, "abort_reason": ro.abort_reason,
            "abort_progress_m": None if ro.abort_progress_m is None else round(ro.abort_progress_m, 3),
            "min_clearance_m": round(ro.min_clearance_m, 3),
            "reached_stage": ro.reached_stage,
            "stage_x_err_m": None if ro.stage_x_err_m is None else round(ro.stage_x_err_m, 3),
            "stage_heading_err_deg": None if ro.stage_heading_err_deg is None else round(ro.stage_heading_err_deg, 2),
            "rechecks": ro.rechecks, "max_mps": round(ro.max_forward_mps, 3),
            "max_yaw_dps": round(ro.max_yaw_dps, 2),
            "intruder_gap_at_stop_m": None if ro.stop_distance_m is None else round(ro.stop_distance_m, 3),
        }
    return d


def plot_report(results: list[dict], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    n = len(results)
    ncol = 4 if n > 4 else n
    nrow = int(math.ceil(n / ncol))
    fig, axes = plt.subplots(nrow, ncol, figsize=(4.6 * ncol, 5.4 * nrow), squeeze=False)
    cmap = ListedColormap(["#d9d9d9", "#ffffff", "#2b2b2b"])
    colors = {"STRAIGHT_OK": "#1a7f37", "REPOSITION_PLAN": "#0969da", "NO_GO": "#cf222e"}
    for ax, res in zip(axes.ravel(), results):
        bev = res["bev"]
        p: RepositionPlan = res["plan"]
        cfg: GatePassConfig = res["cfg"]
        ext = (bev.x_min_m, bev.x_min_m + bev.nx * bev.cell_m, bev.z_min_m, bev.z_min_m + bev.nz * bev.cell_m)
        ax.imshow(bev.cells, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=2,
                  interpolation="nearest")
        if bev.in_fov is not None:
            ax.contour(np.linspace(ext[0], ext[1], bev.nx), np.linspace(ext[2], ext[3], bev.nz),
                       bev.in_fov.astype(float), levels=[0.5], colors="#bf8700", linewidths=0.6)
        X0, Z0 = _robot_rect(0.0, 0.0, 0.0, cfg)
        ax.fill(np.r_[X0, X0[0]], np.r_[Z0, Z0[0]], color="#8250df", alpha=0.25)
        if p.target is not None:
            t = p.target
            ax.plot([t.center_x_m - t.clear_width_m / 2, t.center_x_m + t.clear_width_m / 2],
                    [t.gate_z_m, t.gate_z_m], color="#bf8700", lw=3, alpha=0.8)
        if p.xs.size:
            k = max(1, int(round(0.25 / max(1e-6, cfg.reposition_sample_m))))
            Xs, Zs = footprint_corners(p.xs[::k], p.zs[::k], p.headings_rad[::k], cfg)
            for xx, zz in zip(Xs, Zs):
                ax.plot(np.r_[xx, xx[0]], np.r_[zz, zz[0]], color=colors[p.verdict.value], lw=0.4, alpha=0.5)
            ax.plot(p.xs, p.zs, color=colors[p.verdict.value], lw=2)
            if p.z_stage_m is not None and p.verdict is RepositionVerdict.REPOSITION_PLAN:
                ax.plot([p.lateral_m], [p.z_stage_m], marker="D", color=colors[p.verdict.value])
        intr = res.get("intruder")
        if intr is not None:
            b = intr[1]
            ax.fill([b[0], b[1], b[1], b[0]], [b[2], b[2], b[3], b[3]], color="#cf222e", alpha=0.6)
        ro: Optional[Rollout] = res["rollout"]
        if ro is not None:
            tr = ro.trajectory
            ax.plot(tr[:, 0], tr[:, 1], color="#fb8500", lw=1.5, ls="--")
            Xe, Ze = _robot_rect(tr[-1, 0], tr[-1, 1], tr[-1, 2], cfg)
            ax.plot(np.r_[Xe, Xe[0]], np.r_[Ze, Ze[0]], color="#fb8500", lw=1.2)
        ax.set_xlim(-2.6, 2.6)
        ax.set_ylim(-1.4, 6.0)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        lines = [res["title"],
                 f"{p.verdict.value} ({p.reason})  plan {res['plan_ms']:.2f} ms"]
        if p.min_clearance_m is not None and p.verdict is not RepositionVerdict.NO_GO:
            lines.append(f"clear {p.min_clearance_m:.2f} m  swing {p.max_swing_m:.2f} m  "
                         f"k {p.max_curvature_inv_m:.2f}/m")
        if ro is not None:
            extra = f" {ro.abort_reason}" if ro.abort_reason else ""
            lines.append(f"rollout: {ro.outcome}{extra}  min gap {ro.min_clearance_m:.2f} m")
        ax.set_title("\n".join(lines), fontsize=8, color=colors[p.verdict.value])
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    fig.suptitle("Gate pass Phase 3: S-curve planner (grey ? / white FREE / black OCCUPIED; "
                 "orange dashed = closed-loop rollout)", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def _coerce(value: str):
    low = value.lower()
    if low in ("true", "false"):
        return low == "true"
    for cast in (int, float):
        try:
            return cast(value)
        except ValueError:
            pass
    return value


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--snapshots", nargs="*", default=[], type=Path)
    ap.add_argument("--out-png", type=Path)
    ap.add_argument("--bench", type=int, default=50, help="planner runs per case for timing (0 = off)")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--no-rollout", action="store_true")
    ap.add_argument("--set", nargs="*", default=[], metavar="name=value")
    args = ap.parse_args(argv)

    overrides = {}
    for item in args.set:
        k, _, v = item.partition("=")
        overrides[k] = _coerce(v)
    base = GatePassConfig(**{"reposition_enabled": True, **overrides})

    results: list[dict] = []
    all_ok = True
    for sc in scenarios():
        res = run_scenario(sc, base, do_rollout=not args.no_rollout)
        all_ok &= res["ok"]
        results.append(res)
    for p in args.snapshots:
        results.append(run_snapshot(p, base))

    summaries = [_summary(r) for r in results]
    timing = bench(results, args.bench) if args.bench > 0 else None
    if args.json:
        print(json.dumps({"results": summaries, "bench": timing, "ok": all_ok}, indent=1, default=str))
    else:
        for s in summaries:
            tgt = s["target"]
            tgt_s = "-" if tgt is None else f"x {tgt['center_x_m']:+.2f} w {tgt['clear_width_m']:.2f} z {tgt['gate_z_m']:.2f}"
            print(f"{'PASS' if s['ok'] else 'FAIL'} {s['key']:<16} v1 {s['v1_status']:<8} "
                  f"-> {s['verdict']:<16} {s['reason']:<18} target {tgt_s}  "
                  f"plan {s['plan_ms']:.2f} ms  cand {s['candidates']}")
            if s["verdict"] != "NO_GO":
                print(f"     lead {s['z_lead_m']} shift {s['shift_len_m']} stage {s['z_stage_m']}  "
                      f"k {s['max_curvature_inv_m']} hdg {s['max_heading_deg']} deg  "
                      f"clear {s['min_clearance_m']}  swing {s['max_swing_m']}  unk {s['unknown_frac']}")
            elif s["failures"]:
                print(f"     candidate failures: {s['failures']}")
            ro = s.get("rollout")
            if ro:
                print(f"     rollout {ro['outcome']} {ro['abort_reason'] or ''} min gap {ro['min_clearance_m']} m, "
                      f"stage err x {ro['stage_x_err_m']} m hdg {ro['stage_heading_err_deg']} deg, "
                      f"max {ro['max_mps']} m/s {ro['max_yaw_dps']} deg/s, rechecks {ro['rechecks']}"
                      + (f", intruder gap at stop {ro['intruder_gap_at_stop_m']} m"
                         if ro["intruder_gap_at_stop_m"] is not None else ""))
        if timing:
            print(f"planner timing over {timing['n']} runs: median {timing['median_ms']:.2f} ms, "
                  f"p95 {timing['p95_ms']:.2f} ms, max {timing['max_ms']:.2f} ms")
    if args.out_png:
        plot_report(results, args.out_png)
        if not args.json:
            print(f"wrote {args.out_png}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
