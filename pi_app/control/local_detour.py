"""Rolling local BEV corridor detour (Phase 3). Pure NumPy, no hardware.

The grid is the robot's local ground plane: +x to the right of the nominal
centerline, +z forward, cell centres at ``x_min + (ix + 0.5) * cell_m``.
Default window is z in [0.5, 6.0] m and x in [-2.5, 2.5] m at 5 cm, the
patch in front of the OAK blind zone. A closed-loop caller can extend
``z_min_m`` behind the camera so the 1.13 m of chassis aft of the lens
stays in the rolling map (the rear bumper is what actually clears a bale).

Candidates are smoothstep S-curves whose centerline stays inside
``+-max_lateral_offset_m`` (1.5 m). The swept width is the taped chassis,
0.848 m, plus 0.20 m on each side (the 1.25 m door rule). Anything from
``obstacle_min_height_m`` through ``obstacle_max_height_m`` blocks, and
``obstacle_max_height_m`` cannot be set below 1.50 m.

Fail closed, in order: a person or animal within 2.5 m (or any LIVING cell
in the window — never weave around one), the robot already outside the
corridor, ``detour_allowed`` False while the centerline is blocked (bridge,
narrow gate), UNKNOWN cells on every candidate, or both sides blocked.
``plan`` does not read a clock and does not command motors.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

# Tape, 2026-12-12. 0.848 + 2 * 0.20 = 1.248 m, the 1.25 m swept door rule.
ROBOT_WIDTH_M = 0.848
SIDE_MARGIN_M = 0.20
MAST_CLEARANCE_M = 1.50
# Camera to the rear bumper. The detour hold lasts until this has cleared.
CAMERA_TO_REAR_M = 1.13
LIVING_STOP_M = 2.5


class DetourCell(enum.IntEnum):
    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2
    LIVING = 3


class DetourVerdict(str, enum.Enum):
    STRAIGHT_CLEAR = "STRAIGHT_CLEAR"
    DETOUR_LEFT = "DETOUR_LEFT"
    DETOUR_RIGHT = "DETOUR_RIGHT"
    STOP_BLOCKED = "STOP_BLOCKED"


@dataclass(frozen=True)
class DetourPlan:
    """One tick of the local planner. ``waypoints_local`` is (x, z) metres."""

    verdict: DetourVerdict
    lateral_offset_m: float
    target_heading_offset_deg: float
    min_clearance_m: float
    waypoints_local: tuple[tuple[float, float], ...]
    reason: str


@dataclass(frozen=True)
class LocalDetourConfig:
    """Corridor, footprint and mast. Mast clearance cannot be lowered."""

    cell_m: float = 0.05
    x_min_m: float = -2.5
    x_max_m: float = 2.5
    z_min_m: float = 0.5
    z_max_m: float = 6.0
    robot_width_m: float = ROBOT_WIDTH_M
    side_margin_m: float = SIDE_MARGIN_M
    obstacle_min_height_m: float = 0.15
    obstacle_max_height_m: float = MAST_CLEARANCE_M
    max_lateral_offset_m: float = 1.5
    living_stop_m: float = LIVING_STOP_M
    camera_to_rear_m: float = CAMERA_TO_REAR_M
    # Extra gap between the swept edge and a blocker. 0.15 m leaves
    # room for a 0.3 m/s skid-steer to lag the S-curve by a few centimetres.
    min_pass_clearance_m: float = 0.15
    offset_step_m: float = 0.05
    waypoint_step_m: float = 0.25

    def __post_init__(self) -> None:
        if self.cell_m <= 0.0:
            raise ValueError("cell_m must be > 0")
        if self.x_max_m <= self.x_min_m or self.z_max_m <= self.z_min_m:
            raise ValueError("detour grid bounds are empty")
        if self.obstacle_max_height_m < MAST_CLEARANCE_M - 1e-9:
            raise ValueError(
                "obstacle_max_height_m must be >= 1.50 "
                "(mast clearance is never lowered)"
            )
        if self.obstacle_min_height_m <= 0.0:
            raise ValueError("obstacle_min_height_m must be > 0")
        if self.obstacle_min_height_m >= self.obstacle_max_height_m:
            raise ValueError("obstacle_min_height_m must be < obstacle_max_height_m")
        if self.robot_width_m <= 0.0 or self.side_margin_m < 0.0:
            raise ValueError("robot_width_m must be > 0 and side_margin_m >= 0")
        if self.max_lateral_offset_m <= 0.0:
            raise ValueError("max_lateral_offset_m must be > 0")
        if self.living_stop_m <= 0.0:
            raise ValueError("living_stop_m must be > 0")
        if self.offset_step_m <= 0.0 or self.waypoint_step_m <= 0.0:
            raise ValueError("offset_step_m and waypoint_step_m must be > 0")
        if self.min_pass_clearance_m < 0.0:
            raise ValueError("min_pass_clearance_m must be >= 0")

    @property
    def nx(self) -> int:
        return int(round((self.x_max_m - self.x_min_m) / self.cell_m))

    @property
    def nz(self) -> int:
        return int(round((self.z_max_m - self.z_min_m) / self.cell_m))

    @property
    def half_swept_m(self) -> float:
        """Half of (width + margin each side). 0.624 m on the taped chassis."""
        return 0.5 * float(self.robot_width_m) + float(self.side_margin_m)

    @property
    def swept_width_m(self) -> float:
        """0.848 + 2 * 0.20 = 1.248 m, the 1.25 m swept width."""
        return float(self.robot_width_m) + 2.0 * float(self.side_margin_m)

    def x_centers(self) -> np.ndarray:
        return self.x_min_m + (np.arange(self.nx) + 0.5) * self.cell_m

    def z_centers(self) -> np.ndarray:
        return self.z_min_m + (np.arange(self.nz) + 0.5) * self.cell_m


def make_grid(cfg: LocalDetourConfig, fill: DetourCell = DetourCell.FREE) -> np.ndarray:
    """``(nz, nx)`` uint8 grid. Rows are +z, columns are +x."""
    return np.full((cfg.nz, cfg.nx), int(fill), dtype=np.uint8)


def make_heights(cfg: LocalDetourConfig) -> np.ndarray:
    """Per-cell top height, metres. NaN means the label stands alone."""
    return np.full((cfg.nz, cfg.nx), np.nan, dtype=np.float64)


def stamp_rect(
    cells: np.ndarray,
    cfg: LocalDetourConfig,
    *,
    x_m: float,
    z_m: float,
    width_m: float,
    depth_m: float,
    height_m: float,
    kind: str = "solid",
    heights_m: Optional[np.ndarray] = None,
) -> None:
    """Paint an axis-aligned box into the grid. ``kind`` is solid | living.

    A living box is LIVING even when its height would otherwise be ground.
    Heights, when passed, store the max top in each overlapped cell.
    """
    if cells.shape != (cfg.nz, cfg.nx):
        raise ValueError(f"cells shape {cells.shape} != {(cfg.nz, cfg.nx)}")
    if width_m <= 0.0 or depth_m <= 0.0:
        raise ValueError("width_m and depth_m must be > 0")
    x0 = float(x_m) - 0.5 * float(width_m)
    x1 = float(x_m) + 0.5 * float(width_m)
    z0 = float(z_m) - 0.5 * float(depth_m)
    z1 = float(z_m) + 0.5 * float(depth_m)
    ix0 = int(math.floor((x0 - cfg.x_min_m) / cfg.cell_m))
    ix1 = int(math.ceil((x1 - cfg.x_min_m) / cfg.cell_m))
    iz0 = int(math.floor((z0 - cfg.z_min_m) / cfg.cell_m))
    iz1 = int(math.ceil((z1 - cfg.z_min_m) / cfg.cell_m))
    ix0 = max(0, ix0)
    iz0 = max(0, iz0)
    ix1 = min(cfg.nx, ix1)
    iz1 = min(cfg.nz, iz1)
    if ix1 <= ix0 or iz1 <= iz0:
        return
    label = DetourCell.LIVING if kind == "living" else DetourCell.OCCUPIED
    cells[iz0:iz1, ix0:ix1] = int(label)
    if heights_m is not None:
        if heights_m.shape != cells.shape:
            raise ValueError("heights_m shape does not match cells")
        block = heights_m[iz0:iz1, ix0:ix1]
        heights_m[iz0:iz1, ix0:ix1] = np.fmax(block, float(height_m))


def _smoothstep(u: np.ndarray) -> np.ndarray:
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def _profile(
    z: np.ndarray,
    cross0: float,
    lat: float,
    z_reach: float,
    z_release: float,
    z_done: float,
) -> np.ndarray:
    """S-curve: hold ``cross0`` behind the camera, rise to ``lat``, return to 0.

    z <= 0 stays at the robot's current cross-track (that part of the body
    is already there). The rise finishes at ``z_reach``, the hold lasts
    through ``z_release`` (obstacle plus the rear bumper), then a second
    smoothstep lands on the centerline at ``z_done``.
    """
    z = np.asarray(z, dtype=np.float64)
    rise_den = max(float(z_reach) - 0.0, 1e-3)
    u_rise = _smoothstep((z - 0.0) / rise_den)
    rise = float(cross0) + (float(lat) - float(cross0)) * u_rise
    back_den = max(float(z_done) - float(z_release), 1e-3)
    u_back = _smoothstep((z - float(z_release)) / back_den)
    back = float(lat) * (1.0 - u_back)
    x = np.where(z <= 0.0, float(cross0), rise)
    x = np.where(z > float(z_reach), np.where(z <= float(z_release), float(lat), back), x)
    x = np.where(z >= float(z_done) - 1e-9, 0.0, x)
    return x


def _stop(
    reason: str,
    *,
    clearance: float = 0.0,
) -> DetourPlan:
    return DetourPlan(
        verdict=DetourVerdict.STOP_BLOCKED,
        lateral_offset_m=0.0,
        target_heading_offset_deg=0.0,
        min_clearance_m=float(clearance),
        waypoints_local=(),
        reason=reason,
    )


def _heading_deg(z: np.ndarray, x: np.ndarray, z_hi: Optional[float] = None) -> float:
    """Peak signed heading on the outbound leg (up to ``z_hi``).

    The return-to-centerline leg leans the other way and must not flip the
    sign of a right-hand detour.
    """
    if z.size < 2:
        return 0.0
    if z_hi is None:
        z_hi = float(np.max(z))
    dx = np.diff(x)
    dz = np.diff(z)
    ok = (z[:-1] >= 0.0) & (z[:-1] <= float(z_hi) + 1e-9) & (dz > 1e-6)
    if not np.any(ok):
        return 0.0
    hdg = np.degrees(np.arctan2(dx[ok], dz[ok]))
    k = int(np.argmax(np.abs(hdg)))
    return float(hdg[k])


def _waypoints(cfg: LocalDetourConfig, cross0: float, lat: float, z_reach: float, z_release: float, z_done: float) -> tuple[tuple[float, float], ...]:
    z_end = float(cfg.z_max_m)
    n = max(2, int(math.ceil(z_end / cfg.waypoint_step_m)) + 1)
    z = np.linspace(0.0, z_end, n)
    x = _profile(z, cross0, lat, z_reach, z_release, z_done)
    return tuple((float(xi), float(zi)) for xi, zi in zip(x, z))


class LocalDetourPlanner:
    """Pick a centerline S-curve or stop. Stateless: the grid is the memory."""

    def __init__(self, cfg: Optional[LocalDetourConfig] = None) -> None:
        self.cfg = cfg if cfg is not None else LocalDetourConfig()

    def plan(
        self,
        cells: np.ndarray,
        *,
        heights_m: Optional[np.ndarray] = None,
        detour_allowed: bool = True,
        living_ranges_m: Sequence[float] = (),
        robot_cross_m: float = 0.0,
    ) -> DetourPlan:
        """Plan one tick.

        ``cells`` is uint8 ``(nz, nx)`` in :class:`DetourCell`. ``heights_m``
        is the top of each cell; NaN defers to the label. A finite height
        inside ``[obstacle_min_height_m, obstacle_max_height_m]`` blocks even
        on a FREE label (a 1.35 m limb on an otherwise empty cell). A height
        above the mast does not block. ``robot_cross_m`` is the camera's
        cross-track now, metres, +right. ``living_ranges_m`` are detector
        ranges; any value ``<= living_stop_m`` stops even with an empty grid.
        """
        cfg = self.cfg
        grid = np.asarray(cells)
        if grid.shape != (cfg.nz, cfg.nx):
            raise ValueError(f"cells shape {grid.shape} != {(cfg.nz, cfg.nx)}")
        if heights_m is not None:
            heights = np.asarray(heights_m, dtype=np.float64)
            if heights.shape != grid.shape:
                raise ValueError("heights_m shape does not match cells")
        else:
            heights = None

        cross0 = float(robot_cross_m)
        if not math.isfinite(cross0):
            return _stop("outside_corridor")
        if abs(cross0) > cfg.max_lateral_offset_m + 1e-6:
            return _stop("outside_corridor")

        for raw in living_ranges_m:
            try:
                dist = float(raw)
            except (TypeError, ValueError):
                return _stop("living_within_2.5m")
            if math.isfinite(dist) and dist <= cfg.living_stop_m:
                return _stop("living_within_2.5m")

        blocked, unknown, living = _masks(grid, heights, cfg)
        z_c = cfg.z_centers()
        x_c = cfg.x_centers()
        if np.any(living):
            zz, xx = np.nonzero(living)
            ranges = np.hypot(x_c[xx], z_c[zz])
            if float(np.min(ranges)) <= cfg.living_stop_m + 1e-9:
                return _stop("living_within_2.5m")
            # Farther than the hard range, still in this window: do not weave.
            return _stop("living_do_not_detour")

        half = cfg.half_swept_m
        nominal = np.abs(x_c) <= (half + 0.5 * cfg.cell_m)
        rows = np.any(blocked[:, nominal], axis=1) | np.any(unknown[:, nominal], axis=1)
        if np.any(rows):
            z_near = float(z_c[rows].min())
            z_far = float(z_c[rows].max())
        else:
            # No centerline trouble: a return-to-line curve, not a fake obstacle.
            z_near = 2.4
            z_far = 2.4
        # Reach the offset before the blocker, gently enough for a 0.3 m/s skid steer.
        z_reach = min(max(0.80, z_near - 0.70), 2.00)
        z_reach = min(z_reach, max(0.50, z_near - 0.30))
        # Not clamped to the window. A blocker that runs to the far edge keeps
        # the offset through the edge; the return is planned once the rolling
        # window sees past it. Forcing the return inside the window swept it
        # back into the blocker, so a far blocker always read both_sides_blocked
        # and a stopped robot never got a new view.
        z_release = z_far + cfg.camera_to_rear_m + 0.20
        z_release = max(z_release, z_reach + 0.3)
        z_done = z_release + 1.5

        lats = _candidates(cfg)
        # A clear centerline always wins, including the curve that brings an
        # already-offset robot home. Offsets are only for a blocked centerline.
        best: Optional[tuple[float, float, float, np.ndarray]] = None
        # (score, lat, clearance, path_x). Higher score wins. Left breaks ties.
        saw_unknown = False
        saw_block = False
        left_block = False
        right_block = False
        straight_hit = False
        for lat in lats:
            if abs(float(lat)) > cfg.max_lateral_offset_m + 1e-9:
                continue
            x_path = _profile(z_c, cross0, float(lat), z_reach, z_release, z_done)
            if float(np.max(np.abs(x_path))) > cfg.max_lateral_offset_m + 1e-6:
                continue
            delta = np.abs(x_c[None, :] - x_path[:, None])
            swept = delta <= (half + 0.5 * cfg.cell_m)
            hit_unknown = bool(np.any(swept & unknown))
            hit_block = bool(np.any(swept & blocked))
            if abs(float(lat)) <= 1e-9 and (hit_unknown or hit_block):
                straight_hit = True
            if hit_unknown:
                saw_unknown = True
            if hit_block:
                saw_block = True
                if float(lat) < -1e-6:
                    left_block = True
                elif float(lat) > 1e-6:
                    right_block = True
            if hit_unknown or hit_block:
                continue
            # A return to the line is not clear while a blocker still sits
            # beside the chassis, between the robot and the centerline. The
            # path centerline misses it only because the curve has not arrived
            # yet; the nose would cut across it.
            if abs(float(lat)) <= 1e-9 and abs(cross0) > 0.05:
                lo_x, hi_x = (0.0, cross0) if cross0 > 0.0 else (cross0, 0.0)
                band = (x_c >= lo_x - 1e-6) & (x_c <= hi_x + 1e-6)
                beside = z_c > (-cfg.camera_to_rear_m - 0.5 * cfg.cell_m)
                if bool(np.any((blocked | unknown)[beside][:, band])):
                    straight_hit = True
                    saw_block = True
                    continue
            clearance = _clearance(x_path, z_c, x_c, blocked, half, cfg)
            if clearance < cfg.min_pass_clearance_m:
                saw_block = True
                if abs(float(lat)) <= 1e-9:
                    straight_hit = True
                if float(lat) < -1e-6:
                    left_block = True
                elif float(lat) > 1e-6:
                    right_block = True
                continue
            # Prefer the centerline when it is clear. Among detours, stay on the
            # offset already paid for: cutting back early swings the rear bumper
            # into the obstacle the camera has just drawn level with.
            score = clearance - 0.35 * abs(float(lat) - cross0) - 0.05 * abs(float(lat))
            if abs(float(lat)) <= 1e-9:
                score += 10.0
            take = best is None or score > best[0] + 1e-9
            if best is not None and abs(score - best[0]) <= 1e-9 and float(lat) < best[1]:
                take = True
            if take:
                best = (score, float(lat), clearance, x_path)
            if abs(float(lat)) <= 1e-9:
                break

        straight_ok = best is not None and abs(best[1]) <= 1e-9
        if not detour_allowed and (straight_hit or not straight_ok):
            return _stop("detour_not_allowed")
        if best is None:
            if saw_unknown and not (left_block and right_block and saw_block):
                return _stop("unknown_on_path")
            if saw_unknown and not saw_block:
                return _stop("unknown_on_path")
            return _stop("both_sides_blocked")

        lat = best[1]
        clearance = best[2]
        wps = _waypoints(cfg, cross0, lat, z_reach, z_release, z_done)
        z_w = np.array([p[1] for p in wps], dtype=np.float64)
        x_w = np.array([p[0] for p in wps], dtype=np.float64)
        heading = _heading_deg(z_w, x_w, z_reach)
        if abs(lat) <= 1e-9:
            verdict = DetourVerdict.STRAIGHT_CLEAR
            reason = "centerline_clear"
            heading = _heading_deg(z_w, x_w, z_reach) if abs(cross0) > 0.05 else 0.0
        elif lat < 0.0:
            verdict = DetourVerdict.DETOUR_LEFT
            reason = "detour_left"
        else:
            verdict = DetourVerdict.DETOUR_RIGHT
            reason = "detour_right"
        return DetourPlan(
            verdict=verdict,
            lateral_offset_m=float(lat),
            target_heading_offset_deg=float(heading),
            min_clearance_m=float(clearance),
            waypoints_local=wps,
            reason=reason,
        )


def _candidates(cfg: LocalDetourConfig) -> list[float]:
    n = int(math.floor(cfg.max_lateral_offset_m / cfg.offset_step_m + 1e-9))
    vals = [0.0]
    for i in range(1, n + 1):
        step = round(i * cfg.offset_step_m, 5)
        if step <= cfg.max_lateral_offset_m + 1e-9:
            vals.append(-step)
            vals.append(step)
    if abs(vals[-1]) < cfg.max_lateral_offset_m - 1e-6:
        vals.append(-cfg.max_lateral_offset_m)
        vals.append(cfg.max_lateral_offset_m)
    return vals


def _masks(
    grid: np.ndarray,
    heights: Optional[np.ndarray],
    cfg: LocalDetourConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(blocked, unknown, living) bool grids.

    Blocked is geometry the mast cannot clear. UNKNOWN is separate so a
    candidate can fail closed without looking like a wall. LIVING is neither
    a wall to drive around nor free space.
    """
    living = grid == int(DetourCell.LIVING)
    unknown = grid == int(DetourCell.UNKNOWN)
    occupied = grid == int(DetourCell.OCCUPIED)
    if heights is None:
        return occupied, unknown, living
    finite = np.isfinite(heights)
    in_mast = (
        finite
        & (heights >= cfg.obstacle_min_height_m)
        & (heights <= cfg.obstacle_max_height_m + 1e-9)
    )
    above = finite & (heights > cfg.obstacle_max_height_m + 1e-9)
    # A labeled OCCUPIED with no height, or a height in the mast band.
    # Above the mast the label is overruled (canopy, not a hit).
    blocked = (~living) & (~unknown) & ((occupied & ~above) | in_mast)
    blocked = blocked & ~((occupied) & finite & (heights < cfg.obstacle_min_height_m) & ~in_mast)
    return blocked, unknown, living


def _clearance(
    x_path: np.ndarray,
    z_c: np.ndarray,
    x_c: np.ndarray,
    blocked: np.ndarray,
    half: float,
    cfg: LocalDetourConfig,
) -> float:
    zz, xx = np.nonzero(blocked)
    lateral_room = float(cfg.max_lateral_offset_m - np.max(np.abs(x_path)))
    if zz.size == 0:
        return max(0.0, lateral_room)
    gap = np.abs(x_c[xx] - x_path[zz]) - half
    return float(min(float(np.min(gap)), lateral_room))
