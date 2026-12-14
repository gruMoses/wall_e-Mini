#!/usr/bin/env python3
"""Closed-loop WALL-E Mini gate pass: rigid body, VESC plant, OAK-D Lite stereo.

Drives the real ``GatePassController`` (Survey -> Aim -> Commit) and the real
``ImuSteeringCompensator`` from synthetic depth + RGB. The plant is the measured
chassis (width 0.848 m, camera-to-rear 1.13 m, camera height 0.489 m, mast
1.50 m, wheel_ground_scale 0.815) with the VESC deadband, the controller slew
limiter, grass slip, a launch kick, and gyro bias.

Stereo failure modes that the 2026-12-13 red-gate runs hit are in
``OakStereoRenderer``: horizontal pipe rails drop out, vertical stiles are
sparse, pasture pitch bumps, a swung leaf, a leaf that closes during commit,
a far dog versus a near animal, a low branch, and far pasture past the gate.

    python3 tools/sim_closed_loop.py --suite
    python3 tools/sim_closed_loop.py --scenario open_pipe_centered

Exit 0 only when every scenario passes with no collision and no false OPEN
on a closed pipe gate. stdlib + numpy. No hardware and no depthai.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from config import config as APP_CFG  # noqa: E402
from pi_app.control.controller import Controller  # noqa: E402
from pi_app.control.gate_pass import (  # noqa: E402
    GatePassConfig,
    GatePassController,
    GatePassInput,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    StopTierDet,
    analyze_gate_bev,
    build_bev,
    camera_pose_with_pitch_deg,
)
from pi_app.control.imu_steering import ImuSteeringCompensator  # noqa: E402
from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_OUTPUT, MIN_OUTPUT  # noqa: E402
from pi_app.control.waypoint_nav import mix_to_bytes  # noqa: E402

# Measured OAK-D Lite intrinsics at 640x400 (fx/cx rounded as specified;
# fy/cy are the paired calibration values from the same snapshot).
H, W = 400, 640
FX = 456.89
FY = 456.9386901855469
CX = 334.95
CY = 198.70880126953125
K = (FX, FY, CX, CY)

# Chassis tape, 2026-12-12. Collision uses these, not the 0.85 m gate default.
WIDTH_M = 0.848
CAMERA_TO_REAR_M = 1.13
CAMERA_HEIGHT_M = 0.489
MAST_M = 1.50
WHEEL_GROUND_SCALE = 0.815
# Field map: creep_v_cmd bytes produce commit_speed_mps at this scale.
_SCALE_REF = 0.815
_YAW_DPS_PER_BYTE = 0.70  # follow-me round 3, the plant the slew was tuned against
_CREEP_OFFSET_BYTE = 0.30 * 127.0  # mix_to_bytes(creep_v_cmd) common-mode offset
MOTOR_DEADBAND_BYTE = 12
NEUTRAL = CENTER_OUTPUT_VALUE

# Slew rates GatePass shares with waypoint nav (config.SlewLimiterConfig).
SLEW_ACCEL_BPS = 140.0
SLEW_DECEL_BPS = 220.0

DT = 0.10  # control and vision. Survey then sees 15 frames across 1.4 s.
MAX_TIME_S = 55.0
CLEAR_PAST_MIN_M = 4.5  # clear_past_m is 4.9; allow a short stop
LAUNCH_S = 0.20


@dataclass
class Box:
    """Axis-aligned world box. y is up. material: solid | rail | stile."""

    x0: float
    x1: float
    y0: float
    y1: float
    z0: float
    z1: float
    material: str = "solid"
    name: str = ""

    def bounds(self) -> tuple[float, float, float, float, float, float]:
        return (
            min(self.x0, self.x1), max(self.x0, self.x1),
            min(self.y0, self.y1), max(self.y0, self.y1),
            min(self.z0, self.z1), max(self.z0, self.z1),
        )


@dataclass
class Segment:
    """Thin tube for collision (fence wire, pipe rail)."""

    x0: float
    z0: float
    x1: float
    z1: float
    y0: float
    y1: float
    radius: float = 0.02
    name: str = ""


@dataclass
class Clearance:
    left_cm: float
    right_cm: float
    overhead_cm: float
    collision: bool

    def tighter(self, other: "Clearance") -> "Clearance":
        return Clearance(
            min(self.left_cm, other.left_cm),
            min(self.right_cm, other.right_cm),
            min(self.overhead_cm, other.overhead_cm),
            self.collision or other.collision,
        )


def _deadband_off(byte: int, deadband: int = MOTOR_DEADBAND_BYTE) -> float:
    """Byte offset from neutral. Inside the VESC deadband the wheel does not turn."""
    off = float(int(byte) - NEUTRAL)
    if abs(off) < float(deadband):
        return 0.0
    return off


def commanded_mps(slew_l: int, slew_r: int, cfg: GatePassConfig) -> float:
    """Same scale as Controller._gate_pass_commanded_mps."""
    creep_l, creep_r = mix_to_bytes(
        cfg.creep_v_cmd, 0.0, deadband_byte=MOTOR_DEADBAND_BYTE, neutral=NEUTRAL, half_range=127,
    )
    full = 0.5 * (creep_l + creep_r) - NEUTRAL
    if full <= 0:
        return 0.0
    cur = 0.5 * (int(slew_l) + int(slew_r)) - NEUTRAL
    return max(0.0, cfg.commit_speed_mps * cur / float(full))


def _slew_pair(prev_l: int, prev_r: int, tgt_l: int, tgt_r: int, dt: float) -> tuple[int, int]:
    accel = SLEW_ACCEL_BPS * dt
    decel = SLEW_DECEL_BPS * dt
    return (
        Controller._slew_toward_target(int(prev_l), int(tgt_l), accel, decel),
        Controller._slew_toward_target(int(prev_r), int(tgt_r), accel, decel),
    )


class _SimImu:
    """Minimal reader. The compensator calls calibrate_gyro once at init."""

    use_mag = False

    def __init__(self) -> None:
        self.heading_deg = 0.0
        self.gz_dps = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0

    def calibrate_gyro(self, duration_s: float = 0.0) -> tuple[float, float, float]:
        return (0.0, 0.0, 0.0)

    def read(self) -> dict:
        return {
            "heading_deg": float(self.heading_deg),
            "gz_dps": float(self.gz_dps),
            "roll_deg": float(self.roll_deg),
            "pitch_deg": float(self.pitch_deg),
            "sample_age_s": 0.01,
            "integrate_status": "ok",
        }


class WallePlant:
    """2D skid-steer body plus the actuator chain the motors actually see.

    Pose (x, z, heading) is the camera. Heading is clockwise-positive, matching
    the gate-pass yaw and the IMU. Positive pitch is nose-down.
    """

    def __init__(
        self,
        *,
        slip_left: float = 0.0,
        slip_right: float = 0.0,
        wheel_ground_scale: float = WHEEL_GROUND_SCALE,
        launch_pitch_deg: float = 0.0,
        launch_yaw_deg: float = 0.0,
        bump_pitch_deg: float = 0.0,
        gyro_bias_dps: float = 0.0,
        gyro_noise_dps: float = 0.0,
        seed: int = 0,
    ) -> None:
        self.x = 0.0
        self.z = 0.0
        self.heading = 0.0  # rad, clockwise from +Z
        self.v = 0.0
        self.w = 0.0  # rad/s clockwise
        self.slip_left = float(slip_left)
        self.slip_right = float(slip_right)
        self.wheel_ground_scale = float(wheel_ground_scale)
        self.launch_pitch_deg = float(np.clip(launch_pitch_deg, -3.5, 3.5))
        self.launch_yaw_deg = float(np.clip(launch_yaw_deg, -3.0, 3.0))
        self.bump_pitch_deg = float(np.clip(bump_pitch_deg, -2.5, 2.5))
        self.gyro_bias_dps = float(gyro_bias_dps)
        self.gyro_noise_dps = float(gyro_noise_dps)
        self.rng = np.random.default_rng(seed)
        self.slew_l = NEUTRAL
        self.slew_r = NEUTRAL
        self._slew_seen = False
        self.moving_s = 0.0
        self.t = 0.0
        self.pitch_deg = 0.0
        self._launched = False
        self.speed_scale = self.wheel_ground_scale / _SCALE_REF

    @property
    def heading_deg(self) -> float:
        return math.degrees(self.heading) % 360.0

    @property
    def yaw_rate_dps(self) -> float:
        return math.degrees(self.w)

    def footprint_corners(self) -> np.ndarray:
        """(4, 2) world XZ. Rear is camera_to_rear behind the camera, width centered."""
        hw = 0.5 * WIDTH_M
        fwd = np.array([0.0, 0.0, -CAMERA_TO_REAR_M, -CAMERA_TO_REAR_M])
        rgt = np.array([-hw, hw, hw, -hw])
        s, c = math.sin(self.heading), math.cos(self.heading)
        x = self.x + fwd * s + rgt * c
        z = self.z + fwd * c - rgt * s
        return np.stack([x, z], axis=1)

    def actuator(self, v_cmd: float, yaw_cmd: float, imu_corr: Optional[float], dt: float) -> None:
        """mix_to_bytes (deadband 12) -> IMU byte trim -> slew -> wheel state."""
        left, right = mix_to_bytes(
            float(v_cmd), float(yaw_cmd),
            deadband_byte=MOTOR_DEADBAND_BYTE, neutral=NEUTRAL, half_range=127,
        )
        if imu_corr is not None and abs(float(imu_corr)) > 0.0:
            moving = max(abs(left - NEUTRAL), abs(right - NEUTRAL)) >= 4
            if moving:
                corr = int(round(float(imu_corr)))
                left = max(MIN_OUTPUT, min(MAX_OUTPUT, left + corr))
                right = max(MIN_OUTPUT, min(MAX_OUTPUT, right - corr))
        wants = left != NEUTRAL or right != NEUTRAL
        if wants and not self._slew_seen:
            # snap_first_command, same rule as GATE_PASS in Controller.
            self.slew_l, self.slew_r = int(left), int(right)
            self._slew_seen = True
        else:
            self.slew_l, self.slew_r = _slew_pair(self.slew_l, self.slew_r, left, right, dt)
            if self.slew_l != NEUTRAL or self.slew_r != NEUTRAL:
                self._slew_seen = True

    def _target_vw(self) -> tuple[float, float]:
        ol = _deadband_off(self.slew_l)
        orr = _deadband_off(self.slew_r)
        common = 0.5 * (ol + orr)
        diff = 0.5 * (ol - orr)
        mean_slip = 0.5 * (self.slip_left + self.slip_right)
        v = (common / _CREEP_OFFSET_BYTE) * 0.39 * self.speed_scale * (1.0 - mean_slip)
        slip_yaw = 0.0
        if abs(common) > 1.0:
            # Extra grass slip on one side is a yaw the IMU hold has to kill.
            v_l = (ol / _CREEP_OFFSET_BYTE) * 0.39 * self.speed_scale * (1.0 - self.slip_left)
            v_r = (orr / _CREEP_OFFSET_BYTE) * 0.39 * self.speed_scale * (1.0 - self.slip_right)
            slip_yaw = (v_l - v_r) / WIDTH_M
        w = math.radians(_YAW_DPS_PER_BYTE * diff) + slip_yaw
        if 0.0 < self.moving_s <= LAUNCH_S and abs(self.launch_yaw_deg) > 0.0:
            w += math.radians(self.launch_yaw_deg / LAUNCH_S)
        return v, w

    def wheel_mps(self) -> tuple[float, float]:
        """Ground speed each side, after deadband, scale and that side's slip."""
        ol = _deadband_off(self.slew_l)
        orr = _deadband_off(self.slew_r)
        v_l = (ol / _CREEP_OFFSET_BYTE) * 0.39 * self.speed_scale * (1.0 - self.slip_left)
        v_r = (orr / _CREEP_OFFSET_BYTE) * 0.39 * self.speed_scale * (1.0 - self.slip_right)
        # First-order lag shared with self.v so the odometry the controller
        # integrates matches the pose.
        if abs(self.v) < 1e-4 and abs(v_l) < 1e-4 and abs(v_r) < 1e-4:
            return 0.0, 0.0
        target = 0.5 * (v_l + v_r)
        if abs(target) < 1e-6:
            return self.v, self.v
        scale = self.v / target
        return v_l * scale, v_r * scale

    def step(self, dt: float) -> None:
        v_cmd, w_cmd = self._target_vw()
        tau = 0.12
        a = min(1.0, dt / tau)
        self.v += (v_cmd - self.v) * a
        self.w += (w_cmd - self.w) * a
        if abs(self.v) < 1e-4:
            self.v = 0.0
        if abs(self.w) < 1e-4:
            self.w = 0.0
        self.heading += self.w * dt
        self.x += self.v * math.sin(self.heading) * dt
        self.z += self.v * math.cos(self.heading) * dt
        self.t += dt
        if self.v > 0.05:
            if not self._launched:
                self._launched = True
                self.moving_s = 0.0
            self.moving_s += dt
        self.pitch_deg = self._pitch()

    def _pitch(self) -> float:
        launch = 0.0
        if 0.0 < self.moving_s <= LAUNCH_S and self.launch_pitch_deg != 0.0:
            launch = self.launch_pitch_deg * math.sin(math.pi * self.moving_s / LAUNCH_S)
        bump = 0.0
        if self.bump_pitch_deg != 0.0 and self.v > 0.02:
            bump = self.bump_pitch_deg * math.sin(2.0 * math.pi * 1.7 * self.t)
        # Each source stays inside its cap. They can add past 5 deg for a
        # fraction of the 0.2 s kick; the quality hold needs 0.5 s to abort.
        return float(launch + bump)

    def imu_sample(self) -> tuple[float, float, float]:
        """(heading_deg, yaw_rate_dps, pitch_deg) the compensator should see."""
        noise_h = float(self.rng.normal(0.0, 0.02))
        noise_w = float(self.rng.normal(0.0, self.gyro_noise_dps)) if self.gyro_noise_dps else 0.0
        # Bias integrates only while the wheels are turning (parked ZUPT).
        biased = self.heading_deg + self.gyro_bias_dps * self.moving_s + noise_h
        rate = self.yaw_rate_dps + self.gyro_bias_dps + noise_w
        return biased % 360.0, rate, self.pitch_deg


def _rect_axes(heading: float) -> tuple[np.ndarray, np.ndarray]:
    s, c = math.sin(heading), math.cos(heading)
    forward = np.array([s, c])
    right = np.array([c, -s])
    return forward, right


def _project_interval(pts: np.ndarray, axis: np.ndarray) -> tuple[float, float]:
    d = pts @ axis
    return float(d.min()), float(d.max())


def _aabb_corners(x0: float, x1: float, z0: float, z1: float) -> np.ndarray:
    return np.array([[x0, z0], [x1, z0], [x1, z1], [x0, z1]], dtype=np.float64)


def _interval_gap(a0: float, a1: float, b0: float, b1: float) -> float:
    """Positive gap, or negative overlap, between two 1D intervals."""
    if a1 < b0:
        return b0 - a1
    if b1 < a0:
        return a0 - b1
    return -min(a1, b1) + max(a0, b0)


def prism_clearance(plant: WallePlant, boxes: Sequence[Box], segments: Sequence[Segment]) -> Clearance:
    """Min left / right / overhead gap of the mast prism against world geometry.

    A negative number is penetration. Any 3D overlap is a collision. Left and
    right are lateral gaps to geometry whose height meets the mast; overhead
    is the mast top (1.50 m) up to geometry above the footprint.
    """
    corners = plant.footprint_corners()
    fwd, rgt = _rect_axes(plant.heading)
    left = 1.0e6
    right = 1.0e6
    overhead = 1.0e6
    collision = False
    # Robot y interval is the ground contact up to the mast.
    ry0, ry1 = 0.0, MAST_M

    def consider_xz(pts: np.ndarray, y0: float, y1: float, name: str) -> None:
        nonlocal left, right, overhead, collision
        y_gap = _interval_gap(ry0, ry1, y0, y1)
        # Lateral gap along the body's right axis, plus forward separation.
        axes = (fwd, rgt, np.array([1.0, 0.0]), np.array([0.0, 1.0]))
        gaps = []
        for axis in axes:
            n = np.linalg.norm(axis)
            if n < 1e-9:
                continue
            ax = axis / n
            gaps.append(_interval_gap(*_project_interval(corners, ax), *_project_interval(pts, ax)))
        xz_gap = max(gaps)  # SAT: separated if any gap is positive
        # Side of the obstacle relative to the robot center, along +right.
        center = pts.mean(axis=0)
        lateral = float(np.dot(center - np.array([plant.x, plant.z]), rgt))
        if y_gap <= 0.0 and xz_gap <= 0.0:
            collision = True
            pen = min(0.0, xz_gap, y_gap)
            if lateral >= 0.0:
                right = min(right, pen * 100.0)
            else:
                left = min(left, pen * 100.0)
            if y0 < ry1 and y1 > ry0:
                overhead = min(overhead, (y0 - ry1) * 100.0)
            return
        if y_gap <= 0.0:
            # Beside the robot, same height band.
            gap_cm = max(0.0, xz_gap) * 100.0
            if lateral >= 0.0:
                right = min(right, gap_cm)
            else:
                left = min(left, gap_cm)
        # Overhead: xz footprint overlaps (or nearly), object is above the mast.
        if xz_gap <= 0.05 and y0 >= ry1 - 1e-6:
            overhead = min(overhead, (y0 - ry1) * 100.0)
        elif xz_gap <= 0.0 and y_gap > 0.0 and y0 >= ry1:
            overhead = min(overhead, y_gap * 100.0)

    for b in boxes:
        x0, x1, y0, y1, z0, z1 = b.bounds()
        consider_xz(_aabb_corners(x0, x1, z0, z1), y0, y1, b.name)
    for s in segments:
        # Sample the tube centerline and inflate by radius via a thin box per sample
        # is enough at 5 cm steps: the radius is in the box.
        length = math.hypot(s.x1 - s.x0, s.z1 - s.z0)
        n = max(2, int(math.ceil(length / 0.05)) + 1)
        for i in range(n):
            a = i / (n - 1)
            x = s.x0 + a * (s.x1 - s.x0)
            z = s.z0 + a * (s.z1 - s.z0)
            r = s.radius
            consider_xz(
                _aabb_corners(x - r, x + r, z - r, z + r), s.y0, s.y1, s.name,
            )
    return Clearance(left, right, overhead, collision)


# --------------------------------------------------------------------------
# Stereo renderer


_RAYS: dict = {}


def _grids() -> tuple[np.ndarray, np.ndarray]:
    if "xn" not in _RAYS:
        u = np.arange(W, dtype=np.float64)
        v = np.arange(H, dtype=np.float64)
        xn = (u - CX) / FX
        yn = (v - CY) / FY
        _RAYS["xn"], _RAYS["yn"] = np.meshgrid(xn, yn)
    return _RAYS["xn"], _RAYS["yn"]


def _rays_for_pose(heading: float, pose_down, pose_fwd, pose_right):
    xn, yn = _grids()
    r = np.asarray(pose_right, dtype=np.float64)
    d = np.asarray(pose_down, dtype=np.float64)
    f = np.asarray(pose_fwd, dtype=np.float64)
    p0 = xn
    p1 = yn
    p2 = 1.0
    r_dot = r[0] * p0 + r[1] * p1 + r[2] * p2
    d_dot = d[0] * p0 + d[1] * p1 + d[2] * p2
    f_dot = f[0] * p0 + f[1] * p1 + f[2] * p2
    s, c = math.sin(heading), math.cos(heading)
    # t is camera z. World step per unit t.
    dX = c * r_dot + s * f_dot
    dY = -d_dot
    dZ = -s * r_dot + c * f_dot
    return dX, dY, dZ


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


class OakStereoRenderer:
    """400x640 depth_u16 (mm) and RGB of one OAK-D Lite frame.

    Horizontal pipe rails: about 93% of the pixels that hit steel are dropped
    (zero, or pasture / far-field bleed at 10-30 m). The pixels that remain are
    thinned to speckle so they do not paint a solid BEV wall — that is the
    field failure (a closed red gate read OPEN on depth). Vertical stiles are
    4 cm and return sparse depth, with a configurable per-pixel and per-frame
    dropout. RGB draws the dark rails at full width.
    """

    def __init__(
        self,
        *,
        rail_dropout: float = 0.93,
        stile_pixel_dropout: float = 0.35,
        ground_noise_m: float = 0.04,
        seed: int = 0,
    ) -> None:
        self.rail_dropout = float(np.clip(rail_dropout, 0.90, 0.95))
        self.stile_pixel_dropout = float(np.clip(stile_pixel_dropout, 0.0, 0.9))
        self.ground_noise_m = float(ground_noise_m)
        self.rng = np.random.default_rng(seed + 17)

    def render(
        self,
        plant: WallePlant,
        boxes: Sequence[Box],
        pose,
        heading: float,
    ) -> tuple[np.ndarray, np.ndarray, dict]:
        from pi_app.control.gate_pass import _level_axes

        d, f, r = _level_axes(pose)
        dX, dY, dZ = _rays_for_pose(heading, d, f, r)
        g = self.rng.uniform(-self.ground_noise_m, self.ground_noise_m, size=(H, W))
        # Horizontal plane at y=g. t = (g - hcam) / dY.
        with np.errstate(divide="ignore", invalid="ignore"):
            t_g = np.where(dY < -1e-6, (g - CAMERA_HEIGHT_M) / dY, np.inf)
        t_g = np.where(t_g > 0.25, t_g, np.inf)
        t_hit = t_g.copy()
        mat = np.zeros((H, W), dtype=np.int8)  # 0 ground, 1 solid, 2 rail, 3 stile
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
            if b.material == "rail":
                code = 2
            elif b.material == "stile":
                code = 3
            else:
                code = 1
            mat = np.where(closer, code, mat)
            t_hit = np.where(closer, t, t_hit)

        # Rail dropout: most steel hits become pasture bleed (the surface
        # behind, which is ground or a far return) or a hard zero.
        rail = mat == 2
        drop = self.rng.random((H, W)) < self.rail_dropout
        bleed_far = self.rng.uniform(10.0, 30.0, size=(H, W))
        # 2/3 of dropouts show the far pasture number, 1/3 are zero.
        use_bleed = self.rng.random((H, W)) < 0.67
        dropped = rail & drop
        t_hit = np.where(dropped & use_bleed, np.maximum(t_hit, bleed_far), t_hit)
        t_hit = np.where(dropped & ~use_bleed, np.inf, t_hit)
        # Surviving steel is speckle. A 4 cm tube at 3 m stacks four rails in
        # one BEV cell; keeping one hit per 24 columns leaves the lane OPEN
        # on depth, which is what the red gate did.
        survive = rail & ~drop
        col_keep = (np.arange(W) % 24) == (int(self.rng.integers(0, 24)))
        row_keep = (np.arange(H) % 5) == (int(self.rng.integers(0, 5)))
        keep = survive & col_keep[np.newaxis, :] & row_keep[:, np.newaxis]
        t_hit = np.where(survive & ~keep, np.where(use_bleed, bleed_far, np.inf), t_hit)

        stile = mat == 3
        if self.stile_pixel_dropout > 0.0:
            lose = self.rng.random((H, W)) < self.stile_pixel_dropout
            t_hit = np.where(stile & lose, np.inf, t_hit)

        depth = np.zeros((H, W), dtype=np.uint16)
        ok = np.isfinite(t_hit) & (t_hit > 0.2) & (t_hit < 40.0)
        depth[ok] = np.clip(np.rint(t_hit[ok] * 1000.0), 1, 40000).astype(np.uint16)

        rgb = self._rgb(plant, boxes, pose, heading)
        rail_px = int(np.count_nonzero(rail))
        dropped_px = int(np.count_nonzero(dropped))
        stats = {
            "rail_pixels": rail_px,
            "rail_dropout_frac": (dropped_px / rail_px) if rail_px else 1.0,
            "far_pixels": int(np.count_nonzero(depth > 6500)),
            "stile_pixels": int(np.count_nonzero((mat == 3) & ok)),
        }
        return depth, rgb, stats

    def _rgb(self, plant: WallePlant, boxes: Sequence[Box], pose, heading: float) -> np.ndarray:
        from pi_app.control.gate_pass import _level_axes

        rgb = np.empty((H, W, 3), dtype=np.uint8)
        # Textured pasture and sky. Luma stays under the sky-filter threshold
        # and the sky has a gradient, so it is not wiped as textureless sky.
        yy = np.linspace(0.0, 1.0, H, dtype=np.float32)[:, None]
        xx = np.linspace(0.0, 1.0, W, dtype=np.float32)[None, :]
        sky = yy < 0.42
        grass_g = (70 + 40 * yy + 12 * np.sin(40 * xx) + 8 * np.cos(25 * yy)).astype(np.float32)
        rgb[..., 0] = np.where(sky, 70, 40)
        rgb[..., 1] = np.where(sky, 110, np.clip(grass_g + 30, 0, 180))
        rgb[..., 2] = np.where(sky, 80, 35)
        d, f, r = _level_axes(pose)
        dvec = np.asarray(d, dtype=np.float64)
        fvec = np.asarray(f, dtype=np.float64)
        rvec = np.asarray(r, dtype=np.float64)
        s, c = math.sin(heading), math.cos(heading)

        def project(x: float, y: float, z: float) -> Optional[tuple[float, float]]:
            dx, dz = x - plant.x, z - plant.z
            x_b = dx * c - dz * s
            z_b = dx * s + dz * c
            y_up = y - CAMERA_HEIGHT_M
            p = x_b * rvec + (-y_up) * dvec + z_b * fvec
            if p[2] <= 0.15:
                return None
            return CX + FX * float(p[0]) / float(p[2]), CY + FY * float(p[1]) / float(p[2])

        def stamp(u0, v0, u1, v1, color, rad: int) -> None:
            n = int(max(abs(u1 - u0), abs(v1 - v0), 1.0)) + 1
            us = np.linspace(u0, u1, n)
            vs = np.linspace(v0, v1, n)
            ui = np.clip(np.rint(us).astype(np.int32), 0, W - 1)
            vi = np.clip(np.rint(vs).astype(np.int32), 0, H - 1)
            for dv in range(-rad, rad + 1):
                for du in range(-rad, rad + 1):
                    if du * du + dv * dv > rad * rad + 0.1:
                        continue
                    rgb[np.clip(vi + dv, 0, H - 1), np.clip(ui + du, 0, W - 1)] = color

        # Dark rails and stiles in RGB, full geometry, no dropout.
        for b in boxes:
            if b.material not in ("rail", "stile", "solid"):
                continue
            x0, x1, y0, y1, z0, z1 = b.bounds()
            if b.material == "rail":
                y = 0.5 * (y0 + y1)
                z = 0.5 * (z0 + z1)
                p0 = project(x0, y, z)
                p1 = project(x1, y, z)
                if p0 and p1:
                    stamp(p0[0], p0[1], p1[0], p1[1], (18, 16, 16), 3)
            elif b.material == "stile":
                x = 0.5 * (x0 + x1)
                z = 0.5 * (z0 + z1)
                p0 = project(x, y0, z)
                p1 = project(x, y1, z)
                if p0 and p1:
                    stamp(p0[0], p0[1], p1[0], p1[1], (25, 22, 22), 2)
            elif b.name.startswith("branch") or b.name.startswith("animal"):
                # A solid obstacle reads as a dark mass so it is obvious in RGB.
                corners = (
                    (x0, y1, z0), (x1, y1, z0), (x1, y0, z1), (x0, y0, z1),
                )
                pts = [project(*p) for p in corners]
                pts = [p for p in pts if p is not None]
                if len(pts) >= 2:
                    stamp(pts[0][0], pts[0][1], pts[1][0], pts[1][1], (30, 50, 20), 6)
        return rgb


# --------------------------------------------------------------------------
# Worlds


def _gate_posts(cx: float, gap: float, z: float, h: float = 1.45) -> list[Box]:
    half = 0.5 * gap
    stile = 0.04  # 4 cm verticals, the only reliable stereo return
    left = cx - half
    right = cx + half
    return [
        Box(left - stile, left, 0.05, h, z - 0.02, z + 0.02, "stile", "post_l"),
        Box(right, right + stile, 0.05, h, z - 0.02, z + 0.02, "stile", "post_r"),
    ]


def _rails_across(x0: float, x1: float, z: float, name: str = "rail") -> list[Box]:
    """Four horizontal pipe rails. Depth drops them; RGB draws them."""
    out = []
    for i, y in enumerate((0.35, 0.65, 0.95, 1.25)):
        out.append(Box(x0, x1, y - 0.02, y + 0.02, z - 0.02, z + 0.02, "rail", f"{name}{i}"))
    return out


def _fence_wings(post_x: float, outward: float, z: float) -> tuple[list[Box], list[Segment]]:
    """Vertical T-posts (they return depth) plus horizontal wires (they do not).

    The posts are what make a gate plane. Two 4 cm gate stiles alone occupy
    a handful of BEV cells, under min_gate_score. The wires stay in the
    collision world and in RGB; their depth is the pipe dropout.
    """
    x_far = post_x + outward
    x0, x1 = (post_x, x_far) if outward > 0 else (x_far, post_x)
    boxes = [Box(x0, x1, 0.15, 1.35, z - 0.03, z + 0.03, "solid", "wing")]
    segs = [Segment(x0, z, x1, z, 0.15, 1.35, 0.02, "wing")]
    for i, y in enumerate((0.40, 0.80, 1.20)):
        segs.append(Segment(x0, z, x1, z, y - 0.01, y + 0.01, 0.01, f"wire{i}"))
    return boxes, segs


def _far_wall(z: float = 22.0) -> Box:
    return Box(-8.0, 8.0, 0.2, 2.2, z, z + 0.4, "solid", "far")


def _leaf_boxes(hinge_x: float, hinge_z: float, angle_deg: float, length: float = 3.2) -> list[Box]:
    """Leaf hinged on the left post. 180 deg lies along -X (open, outside the gap).

    0 deg lies across +X (closed). Rails drop out; the moving stile returns depth.
    """
    a = math.radians(angle_deg)
    # 0 = closed along +X, 180 = open along -X.
    tip_x = hinge_x + length * math.cos(a)
    tip_z = hinge_z + length * math.sin(a)
    # Four rails along the leaf plus a stile at the tip.
    boxes = []
    for i, y in enumerate((0.35, 0.65, 0.95, 1.25)):
        boxes.append(Box(
            hinge_x, tip_x, y - 0.02, y + 0.02, hinge_z, tip_z, "rail", f"leaf{i}",
        ))
    boxes.append(Box(
        tip_x - 0.02, tip_x + 0.02, 0.05, 1.45, tip_z - 0.02, tip_z + 0.02, "stile", "leaf_stile",
    ))
    return boxes


def _leaf_segments(hinge_x: float, hinge_z: float, angle_deg: float, length: float = 3.2) -> list[Segment]:
    a = math.radians(angle_deg)
    tip_x = hinge_x + length * math.cos(a)
    tip_z = hinge_z + length * math.sin(a)
    segs = []
    for i, y in enumerate((0.35, 0.65, 0.95, 1.25)):
        segs.append(Segment(hinge_x, hinge_z, tip_x, tip_z, y - 0.02, y + 0.02, 0.02, f"leaf{i}"))
    return segs


@dataclass
class Scenario:
    name: str
    kind: str
    seed: int = 1
    gap_m: float = 2.8
    gate_z: float = 2.8
    gate_x: float = 0.0
    slip_left: float = 0.02
    slip_right: float = 0.05
    launch_pitch_deg: float = 2.0
    launch_yaw_deg: float = 1.2
    bump_pitch_deg: float = 2.0
    gyro_bias_dps: float = 0.015
    gyro_noise_dps: float = 0.08
    stile_pixel_dropout: float = 0.35
    stile_frame_dropout: float = 0.0
    rail_dropout: float = 0.93
    expect: str = "complete"  # complete | abort
    abort_reasons: tuple[str, ...] = ()
    closed_gate: bool = False
    require_aim: bool = False


def default_scenarios() -> list[Scenario]:
    """Twelve or more named runs, including Monte-Carlo seeds."""
    mc = []
    slips = ((0.01, 0.04), (0.05, 0.01), (0.03, 0.06), (0.0, 0.03))
    for i, (sl, sr) in enumerate(slips):
        mc.append(Scenario(
            name=f"open_pipe_mc_{i}",
            kind="open",
            seed=100 + i,
            slip_left=sl,
            slip_right=sr,
            launch_pitch_deg=1.5 + 0.5 * i,
            launch_yaw_deg=0.6 + 0.4 * i,
            bump_pitch_deg=1.5 + 0.25 * i,
            gyro_bias_dps=0.01 * ((-1) ** i),
            stile_pixel_dropout=0.25 + 0.05 * i,
            stile_frame_dropout=0.0,
        ))
    return [
        Scenario("open_pipe_centered", "open", seed=1),
        *mc,
        Scenario(
            "open_pipe_offset_aim", "aim", seed=7, gate_x=0.29, gap_m=2.6,
            launch_yaw_deg=0.8, bump_pitch_deg=1.5, require_aim=True,
        ),
        Scenario(
            "bumpy_launch_kick", "open", seed=11,
            launch_pitch_deg=3.5, launch_yaw_deg=2.0, bump_pitch_deg=2.5,
            gyro_bias_dps=0.02, gyro_noise_dps=0.15,
        ),
        Scenario(
            "closed_pipe_rgb_veto", "closed", seed=3, closed_gate=True,
            expect="abort", abort_reasons=("rails_across_gap", "survey_not_open", "survey_inconsistent", "confirm_timeout"),
        ),
        Scenario(
            "closed_pipe_rgb_veto_b", "closed", seed=9, closed_gate=True,
            rail_dropout=0.95, expect="abort",
            abort_reasons=("rails_across_gap", "survey_not_open", "survey_inconsistent", "confirm_timeout"),
        ),
        Scenario(
            "dual_opening_1557", "dual", seed=15, expect="abort",
            abort_reasons=("survey_inconsistent", "survey_not_open", "aim_not_converged", "margin_too_small"),
        ),
        Scenario(
            "swing_leaf_mid_commit", "swing", seed=4, expect="abort",
            abort_reasons=("lane_blocked", "rails_across_gap"),
        ),
        Scenario("pasture_dog_6m", "dog_far", seed=5),
        Scenario(
            "near_animal_1_8m", "dog_near", seed=6, expect="abort",
            abort_reasons=("person",),
        ),
        Scenario(
            "overhead_branch_1_35m", "branch", seed=8, expect="abort",
            abort_reasons=(
                "survey_not_open", "survey_inconsistent", "lane_blocked",
                "margin_too_small", "confirm_timeout",
            ),
        ),
        Scenario("far_open_pasture", "far", seed=2, bump_pitch_deg=1.5),
    ]


@dataclass
class ScenarioResult:
    name: str
    passed: bool
    state: str
    exit_reason: str
    travel_m: float
    clear_past_m: float
    left_cm: float
    right_cm: float
    overhead_cm: float
    collision: bool
    false_opens: int
    detail: str
    saw_rails: bool = False
    depth_would_open: bool = False
    low_valid_frames: int = 0
    far_pixels: int = 0
    aimed: bool = False


@dataclass
class _World:
    boxes: list[Box] = field(default_factory=list)
    segments: list[Segment] = field(default_factory=list)
    leaf_angle: float = 175.0
    leaf_hinge: tuple[float, float] = (0.0, 0.0)
    leaf_len: float = 3.2
    have_leaf: bool = False
    animals: list[Box] = field(default_factory=list)
    stop_tier: tuple[StopTierDet, ...] = ()
    jitter_stile: Optional[float] = None  # x of an extra stile, or None

    def depth_boxes(self, drop_stile_names: set[str]) -> list[Box]:
        boxes = [b for b in self.boxes if b.name not in drop_stile_names]
        if self.have_leaf:
            boxes.extend(_leaf_boxes(*self.leaf_hinge, self.leaf_angle, self.leaf_len))
        boxes.extend(self.animals)
        if self.jitter_stile is not None:
            z = self.leaf_hinge[1]
            x = self.jitter_stile
            boxes.append(Box(x - 0.02, x + 0.02, 0.05, 1.45, z - 0.02, z + 0.02, "stile", "jitter"))
        return boxes

    def collision_geom(self) -> tuple[list[Box], list[Segment]]:
        boxes = list(self.boxes) + list(self.animals)
        segs = list(self.segments)
        if self.have_leaf:
            segs.extend(_leaf_segments(*self.leaf_hinge, self.leaf_angle, self.leaf_len))
        if self.jitter_stile is not None:
            z = self.leaf_hinge[1]
            x = self.jitter_stile
            boxes.append(Box(x - 0.02, x + 0.02, 0.0, MAST_M, z - 0.02, z + 0.02, "solid", "jitter"))
        return boxes, segs


def _make_world(sc: Scenario) -> _World:
    z = sc.gate_z
    cx = sc.gate_x
    half = 0.5 * sc.gap_m
    posts = _gate_posts(cx, sc.gap_m, z)
    left_post = cx - half
    right_post = cx + half
    wires_l, seg_l = _fence_wings(left_post, -4.0, z)
    wires_r, seg_r = _fence_wings(right_post, 4.0, z)
    boxes = posts + wires_l + wires_r + [_far_wall(18.0 if sc.kind != "far" else 24.0)]
    segs = seg_l + seg_r
    # Posts are collision volumes too (the stile box is only 4 cm).
    for p in posts:
        x0, x1, y0, y1, z0, z1 = p.bounds()
        segs.append(Segment(0.5 * (x0 + x1), z, 0.5 * (x0 + x1), z, 0.0, MAST_M, 0.02, p.name))
    world = _World(boxes=boxes, segments=segs, leaf_hinge=(left_post, z), leaf_len=sc.gap_m)
    if sc.kind == "closed" or sc.closed_gate:
        boxes.extend(_rails_across(left_post, right_post, z, "closed"))
        for y in (0.35, 0.65, 0.95, 1.25):
            segs.append(Segment(left_post, z, right_post, z, y - 0.02, y + 0.02, 0.02, "closed"))
    if sc.kind == "swing":
        world.have_leaf = True
        world.leaf_angle = 175.0
    if sc.kind == "branch":
        boxes.append(Box(
            cx - half + 0.1, cx + half - 0.1, 1.30, 1.42, z - 0.05, z + 0.05,
            "solid", "branch",
        ))
    if sc.kind == "dog_far":
        # Off the lane, 6 m ahead. Range is what the person gate reads.
        world.animals.append(Box(cx + half + 1.6, cx + half + 2.1, 0.0, 0.55, 5.9, 6.4, "solid", "animal_dog"))
        world.stop_tier = (StopTierDet("dog", 6.0),)
    return world


def _cfg() -> GatePassConfig:
    return GatePassConfig(
        robot_width_m=WIDTH_M,
        camera_to_rear_m=CAMERA_TO_REAR_M,
        camera_height_m=CAMERA_HEIGHT_M,
        obstacle_max_height_m=MAST_M,
        require_rgb_in_survey=True,
    )


def _input(now, request, analysis, frame_ts, plant, imu_h, imu_w, wheels, cmd, corridor, stop, cfg):
    vl, vr = wheels
    return GatePassInput(
        now=now,
        request=request,
        armed=True,
        rc_live=True,
        sticks_neutral=True,
        sticks_neutral_s=max(1.0, now),
        phone_estop=False,
        other_mode_requested=False,
        charger_inhibit=False,
        pack_guard_block=False,
        depth_age_s=0.02,
        frame_ts=frame_ts,
        analysis=analysis,
        vision_fresh=True,
        stop_tier=tuple(stop),
        person_hold_active=False,
        heading_deg=imu_h,
        heading_age_s=0.02,
        heading_valid=True,
        yaw_rate_dps=imu_w,
        left_mps=vl,
        right_mps=vr,
        wheel_age_s=0.02,
        commanded_mps=cmd,
        corridor_distance_m=corridor,
        in_calibration=False,
    )


def run_scenario(sc: Scenario, *, cfg: Optional[GatePassConfig] = None) -> ScenarioResult:
    cfg = cfg or _cfg()
    plant = WallePlant(
        slip_left=sc.slip_left,
        slip_right=sc.slip_right,
        launch_pitch_deg=sc.launch_pitch_deg,
        launch_yaw_deg=sc.launch_yaw_deg,
        bump_pitch_deg=sc.bump_pitch_deg if sc.kind != "closed" else 0.5,
        gyro_bias_dps=sc.gyro_bias_dps,
        gyro_noise_dps=sc.gyro_noise_dps,
        seed=sc.seed,
    )
    renderer = OakStereoRenderer(
        rail_dropout=sc.rail_dropout,
        stile_pixel_dropout=sc.stile_pixel_dropout,
        ground_noise_m=0.04,
        seed=sc.seed,
    )
    reader = _SimImu()
    imu = ImuSteeringCompensator(APP_CFG.imu_steering, reader)
    gp = GatePassController(cfg)
    world = _make_world(sc)
    clearance = Clearance(1.0e6, 1.0e6, 1.0e6, False)
    false_opens = 0
    low_valid = 0
    saw_rails = False
    depth_would_open = False
    far_pixels = 0
    request: Optional[GatePassRequest] = GatePassRequest.ALREADY_OPEN
    go_sent = False
    final_state = "IDLE"
    exit_reason = ""
    exit_detail = ""
    travel_m = 0.0
    heading_target_set = None
    dropped_stile: set[str] = set()
    aimed = False
    swing_started = False
    near_spawned = False
    steps = 0
    max_steps = int(MAX_TIME_S / DT) + 2

    while steps < max_steps:
        steps += 1
        now = steps * DT
        # Dynamics that change the world before this frame is shot.
        state_now = gp.state
        if sc.kind == "dual" and state_now is GatePassState.SURVEY:
            # Today's 15:57 failure: the leaf edge hops between two gaps.
            world.jitter_stile = (-0.15 if steps % 2 == 0 else 0.35) + sc.gate_x
        else:
            world.jitter_stile = None
        if sc.kind == "swing" and state_now is GatePassState.COMMITTING and gp._travel_m > 0.5:
            swing_started = True
        if swing_started and world.leaf_angle > 55.0:
            world.leaf_angle = max(55.0, world.leaf_angle - 50.0 * DT)
        if sc.kind == "dog_near" and state_now is GatePassState.COMMITTING and gp._travel_m > 0.4 and not near_spawned:
            near_spawned = True
            # 1.8 m ahead of the camera, in the lane.
            az = plant.z + 1.8 * math.cos(plant.heading)
            ax = plant.x + 1.8 * math.sin(plant.heading)
            world.animals = [Box(ax - 0.25, ax + 0.25, 0.0, 0.7, az - 0.2, az + 0.2, "solid", "animal_near")]
            world.stop_tier = (StopTierDet("dog", 1.8),)

        if sc.stile_frame_dropout > 0.0 and plant.rng.random() < sc.stile_frame_dropout:
            dropped_stile = {"post_l"} if plant.rng.random() < 0.5 else {"post_r"}
        else:
            dropped_stile = set()

        pitch = plant.pitch_deg
        # Keep the surveyed frames inside the tilt gate. The launch kick is
        # applied once the commit actually rolls.
        if state_now is not GatePassState.COMMITTING:
            pitch = float(np.clip(pitch, -2.0, 2.0))
        pose = camera_pose_with_pitch_deg(pitch, cfg)
        boxes = world.depth_boxes(dropped_stile)
        depth, rgb, stats = renderer.render(plant, boxes, pose, plant.heading)
        far_pixels = max(far_pixels, int(stats["far_pixels"]))
        bev = build_bev(depth, K, pose, cfg, rgb_frame=rgb)
        analysis = analyze_gate_bev(
            bev, cfg,
            committed_distance_m=gp.committed_remaining_m,
            track_gate_z_m=gp.gate_search_hint_m,
            rail_lane=gp.commit_rail_lane,
        )
        if sc.closed_gate and analysis.status is GateVerdict.OPEN:
            false_opens += 1
        if analysis.blocked_reason == "low_valid":
            low_valid += 1
        rails = getattr(analysis, "rail_count", None)
        if rails is not None and rails >= int(cfg.rail_min_count):
            saw_rails = True
        if analysis.blocked_reason == "rails_across_gap":
            saw_rails = True
        if sc.closed_gate and not depth_would_open and steps % 3 == 1:
            bare = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=None), cfg)
            if bare.status is GateVerdict.OPEN:
                depth_would_open = True

        imu_h, imu_w, imu_p = plant.imu_sample()
        reader.heading_deg = imu_h
        reader.gz_dps = imu_w
        reader.pitch_deg = imu_p
        wheels = plant.wheel_mps()
        cmd = commanded_mps(plant.slew_l, plant.slew_r, cfg)
        # Corridor is the nearest in-lane solid inside the mast. Far and to
        # the side does not count. A finite number is required.
        corridor = 8.0
        for b in boxes:
            if b.material == "rail":
                continue
            x0, x1, y0, y1, z0, z1 = b.bounds()
            if y1 < 0.15 or y0 > MAST_M:
                continue
            # Roughly ahead and inside the body width.
            dz = 0.5 * (z0 + z1) - plant.z
            dx = 0.5 * (x0 + x1) - plant.x
            ahead = dx * math.sin(plant.heading) + dz * math.cos(plant.heading)
            side = dx * math.cos(plant.heading) - dz * math.sin(plant.heading)
            if 0.3 < ahead < corridor and abs(side) < 0.5 * WIDTH_M + 0.05:
                corridor = ahead

        req = request
        request = None  # start pulses are one tick: ALREADY_OPEN, then GO
        out = gp.update(_input(
            now, req, analysis, now, plant, imu_h, imu_w, wheels, cmd, corridor,
            world.stop_tier, cfg,
        ))
        if (
            not go_sent
            and out.state is GatePassState.CONFIRM_OPEN
            and out.status.get("open_and_clear")
            and not out.status.get("go_block")
        ):
            go_sent = True
            request = GatePassRequest.GO

        imu_corr = None
        if (
            out.state is GatePassState.COMMITTING
            and out.target_heading_deg is not None
            and out.v_cmd > 0.0
        ):
            target = float(out.target_heading_deg)
            if heading_target_set != target:
                imu.set_target_heading(target, reset_integral_jump_deg=0.0)
                heading_target_set = target
            imu_corr = imu.update(0.0, DT)
        elif out.state is not GatePassState.COMMITTING:
            heading_target_set = None

        plant.actuator(out.v_cmd, out.yaw_cmd, imu_corr, DT)
        # Substep the body so the swept prism is checked every ~4 cm.
        n_sub = 4
        for _ in range(n_sub):
            plant.step(DT / n_sub)
            cb, cs = world.collision_geom()
            clearance = clearance.tighter(prism_clearance(plant, cb, cs))
            if clearance.collision:
                break

        if out.state is GatePassState.AIM:
            aimed = True
        if clearance.collision:
            final_state = gp.state.value
            exit_reason = "collision"
            travel_m = float(gp._travel_m)
            break
        if out.state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            final_state = out.state.value
            exit_reason = str(out.exit_reason or "")
            exit_detail = str(out.status.get("exit_detail") or "")
            travel_m = float(gp._travel_m)
            break
    else:
        final_state = gp.state.value
        exit_reason = exit_reason or "timeout"
        travel_m = float(gp._travel_m)

    # How far the rear bumper finished past the gate plane, along the heading.
    rear_x = plant.x - CAMERA_TO_REAR_M * math.sin(plant.heading)
    rear_z = plant.z - CAMERA_TO_REAR_M * math.cos(plant.heading)
    gate = np.array([sc.gate_x, sc.gate_z])
    rear = np.array([rear_x, rear_z])
    forward = np.array([math.sin(plant.heading), math.cos(plant.heading)])
    clear_past = float(np.dot(rear - gate, forward))

    passed, detail = _grade(
        sc, final_state, exit_reason, exit_detail, travel_m, clear_past, clearance,
        false_opens, low_valid, saw_rails, depth_would_open, far_pixels, aimed,
    )
    return ScenarioResult(
        name=sc.name,
        passed=passed,
        state=final_state,
        exit_reason=exit_reason,
        travel_m=travel_m,
        clear_past_m=clear_past,
        left_cm=clearance.left_cm,
        right_cm=clearance.right_cm,
        overhead_cm=clearance.overhead_cm,
        collision=clearance.collision,
        false_opens=false_opens,
        detail=detail,
        saw_rails=saw_rails,
        depth_would_open=depth_would_open,
        low_valid_frames=low_valid,
        far_pixels=far_pixels,
        aimed=aimed,
    )


def _grade(sc, state, reason, detail, travel, clear_past, clearance, false_opens, low_valid, saw_rails, depth_open, far_px, aimed):
    problems = []
    if clearance.collision:
        problems.append("COLLISION")
    if sc.closed_gate and false_opens:
        problems.append(f"false OPEN x{false_opens}")
    if sc.expect == "complete":
        if state != "COMPLETE":
            problems.append(f"state {state} ({reason}) {detail}")
        if clear_past < CLEAR_PAST_MIN_M:
            problems.append(f"clear past {clear_past:.2f} m")
        if sc.kind == "far" and low_valid:
            problems.append(f"low_valid x{low_valid}")
        if sc.kind == "far" and far_px < 500:
            problems.append(f"far depth pixels {far_px}")
        if sc.kind == "dog_far" and reason not in ("", "complete"):
            problems.append(reason)
        if sc.require_aim and not aimed:
            problems.append("never aimed")
    else:
        if state != "ABORTED":
            problems.append(f"state {state} ({reason})")
        elif sc.abort_reasons and reason not in sc.abort_reasons:
            problems.append(f"exit {reason} {detail}")
        if sc.closed_gate:
            if not depth_open:
                problems.append("depth never read the closed pipe as OPEN")
            if not saw_rails:
                problems.append("RGB rail veto did not fire")
        if sc.kind == "swing" and clear_past > 0.5:
            problems.append("swung through the gate before the abort")
    if not problems:
        return True, "ok"
    return False, "; ".join(problems)


def run_suite(scenarios: Optional[Sequence[Scenario]] = None) -> list[ScenarioResult]:
    scenarios = list(scenarios or default_scenarios())
    results = []
    for sc in scenarios:
        result = run_scenario(sc)
        results.append(result)
        _print_row(result)
    return results


def _fmt_cm(v: float) -> str:
    if not math.isfinite(v) or abs(v) > 5000:
        return "  n/a"
    return f"{v:6.1f}"


def _print_row(r: ScenarioResult) -> None:
    flag = "PASS" if r.passed else "FAIL"
    print(
        f"{flag}  {r.name:<24} {r.state:<10} {r.exit_reason:<20} "
        f"travel {r.travel_m:5.2f} m  past {r.clear_past_m:5.2f} m  "
        f"L {_fmt_cm(r.left_cm)}  R {_fmt_cm(r.right_cm)}  up {_fmt_cm(r.overhead_cm)} cm"
        + ("" if r.passed else f"  {r.detail}"),
        flush=True,
    )


def _print_table(results: Sequence[ScenarioResult]) -> int:
    fails = [r for r in results if not r.passed]
    collisions = sum(1 for r in results if r.collision)
    false_opens = sum(r.false_opens for r in results)
    print(
        f"\n{len(results) - len(fails)}/{len(results)} passed  "
        f"collisions {collisions}  false OPEN {false_opens}",
        flush=True,
    )
    return 0 if not fails and collisions == 0 and false_opens == 0 else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Closed-loop WALL-E gate-pass simulator")
    p.add_argument("--suite", action="store_true", help="run every named scenario")
    p.add_argument("--scenario", default="", help="run one scenario by name")
    p.add_argument("--list", action="store_true", help="print scenario names")
    args = p.parse_args(argv)
    scenarios = default_scenarios()
    if args.list:
        for sc in scenarios:
            print(sc.name)
        return 0
    if args.scenario:
        match = [sc for sc in scenarios if sc.name == args.scenario]
        if not match:
            print(f"unknown scenario {args.scenario}", file=sys.stderr)
            return 2
        scenarios = match
    elif not args.suite:
        p.print_help()
        return 2
    results = run_suite(scenarios)
    return _print_table(results)


if __name__ == "__main__":
    raise SystemExit(main())
