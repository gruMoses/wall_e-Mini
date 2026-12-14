"""Bridge deck support map: drop-off, hole, and edge guard.

Pure NumPy. No hardware I/O. One OAK-D Lite depth frame (uint16 millimetres)
plus the camera pose is binned into a robot-frame BEV grid using the same
pinhole model as ``gate_pass.build_bev``:

* camera frame is +X right, +Y down, +Z forward
* depth is the optical-axis Z, not the Euclidean range
* ``h = height_m - Z * (down · ray)`` with ray ``(xn, yn, 1)``
* robot X is camera X plus ``camera_x_offset_m``; robot Z is the forward axis

A level camera 0.489 m up meets the deck at about 1.1 m, so the cells under
the front wheels are filled from the rolling map, not from the current frame.
The deck is a local plane (forward slope and cross-slope), not h = 0. The
farm approach is a ramp, and a raw accelerometer while driving is not gravity.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

# Measured OAK-D Lite stereo intrinsics on this robot (640x400 depth).
# f*B ≈ 34.3 m·px at the 75 mm baseline (gate_pass cites ~33.75). With the
# camera 0.489 m up, the bottom row meets the deck at
# z ≈ 0.489 * fy / (399 - cy) ≈ 1.12 m — the under-wheel blind zone.
OAK_D_LITE_INTRINSICS: tuple[float, float, float, float] = (
    456.8863220214844,
    456.9386901855469,
    334.9549865722656,
    198.70880126953125,
)
OAK_D_LITE_DEPTH_SHAPE: tuple[int, int] = (400, 640)

# Mast clearance. Measured GPS-plate height is 1.378 m; 1.50 m is the floor
# and must not be lowered (a 1.4 m deck obstacle still has to stop the robot).
MAST_CLEARANCE_M = 1.50


class SupportCell(enum.IntEnum):
    UNKNOWN = 0
    SUPPORTED = 1
    OBSTACLE = 2
    HOLE = 3
    EDGE = 4


class SupportVerdict(str, enum.Enum):
    SAFE = "SAFE"
    STOP_HOLE = "STOP_HOLE"
    STOP_EDGE = "STOP_EDGE"
    STOP_OBSTACLE = "STOP_OBSTACLE"
    STOP_UNSUPPORTED = "STOP_UNSUPPORTED"


def _finite(value: object) -> bool:
    try:
        return math.isfinite(float(value))  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return False


@dataclass(frozen=True)
class SupportMapConfig:
    """BEV window and the deck / corridor thresholds.

    The forward window is the patch the bridge guard cares about, not the
    wider gate-pass grid. ``obstacle_max_height_m`` cannot be set below
    1.50 m.
    """

    cell_m: float = 0.05
    x_min_m: float = -2.0
    x_max_m: float = 2.0
    z_min_m: float = 0.5
    z_max_m: float = 4.5
    depth_min_mm: int = 350
    depth_max_mm: int = 6500
    edge_mask_px: int = 8
    camera_height_m: float = 0.489
    camera_x_offset_m: float = 0.0
    support_band_m: float = 0.08
    hole_depth_m: float = 0.12
    obstacle_min_height_m: float = 0.15
    obstacle_max_height_m: float = MAST_CLEARANCE_M
    min_points_per_cell: int = 4
    # 33.375 in tape measure. Corridor = width + 2 * margin ≈ 1.15 m.
    robot_width_m: float = 0.848
    safety_margin_m: float = 0.15
    # Nominal blind zone; a frame overwrites this from its intrinsics.
    blind_zone_m: float = 1.10
    observable_z_min_m: float = 1.10
    observable_z_max_m: float = 3.5
    lookahead_z_m: float = 3.5
    # Ray lands this much past the deck plane -> the expected cell is a void.
    void_gap_m: float = 0.25
    # In-FOV UNKNOWN beside deck for this many frames becomes an edge.
    persistent_unknown_frames: int = 2
    min_supported_frac: float = 0.45
    min_supported_cells: int = 30
    # Near-field band used to estimate the deck plane under the camera.
    # The plane is a slope, not a single height: the farm approach is a ramp,
    # and a flat h = h_ground turns that ramp into holes and obstacles.
    ground_fit_x_m: float = 0.40
    ground_fit_ahead_m: float = 2.4
    min_ground_points: int = 40
    # |dh/dz| above this is not a deck (about 19 deg). A steeper fit is rejected.
    deck_slope_limit: float = 0.35
    # A hole has to span this much forward. One 5 cm cell is a plank gap or
    # a stereo speckle, not a missing plank. Vertical depth stays hole_depth_m.
    hole_min_span_m: float = 0.10
    # A hole narrower than this inside the wheel track is a plank end, not a
    # missing plank. It is removed from the track so it does not trip
    # STOP_HOLE. A side drop that continues outside the track still has to
    # bound the deck (see ``_deck_metrics``); erasing the nick must not turn
    # that edge into open ground.
    thin_track_hole_m: float = 0.15

    def __post_init__(self) -> None:
        if self.cell_m <= 0.0:
            raise ValueError("cell_m must be > 0")
        if self.x_max_m <= self.x_min_m or self.z_max_m <= self.z_min_m:
            raise ValueError("support-map bounds are empty")
        if self.obstacle_max_height_m < MAST_CLEARANCE_M - 1e-9:
            raise ValueError(
                "obstacle_max_height_m must be >= 1.50 "
                "(mast clearance is never lowered)"
            )
        if self.obstacle_min_height_m <= 0.0:
            raise ValueError("obstacle_min_height_m must be > 0")
        if self.obstacle_min_height_m >= self.obstacle_max_height_m:
            raise ValueError("obstacle_min_height_m must be < obstacle_max_height_m")
        if self.support_band_m <= 0.0 or self.hole_depth_m <= 0.0:
            raise ValueError("support_band_m and hole_depth_m must be > 0")
        if self.robot_width_m <= 0.0 or self.safety_margin_m < 0.0:
            raise ValueError("robot_width_m must be > 0 and safety_margin_m >= 0")
        if self.min_points_per_cell < 1:
            raise ValueError("min_points_per_cell must be >= 1")
        if not (0.0 < self.min_supported_frac <= 1.0):
            raise ValueError("min_supported_frac must be in (0, 1]")
        if self.void_gap_m <= 0.0:
            raise ValueError("void_gap_m must be > 0")
        if self.persistent_unknown_frames < 1:
            raise ValueError("persistent_unknown_frames must be >= 1")
        if self.depth_min_mm < 0 or self.depth_max_mm <= self.depth_min_mm:
            raise ValueError("depth millimetre window is empty")
        if self.deck_slope_limit <= 0.0:
            raise ValueError("deck_slope_limit must be > 0")
        if self.hole_min_span_m <= 0.0:
            raise ValueError("hole_min_span_m must be > 0")
        if self.thin_track_hole_m <= 0.0:
            raise ValueError("thin_track_hole_m must be > 0")

    @property
    def nx(self) -> int:
        return int(round((self.x_max_m - self.x_min_m) / self.cell_m))

    @property
    def nz(self) -> int:
        return int(round((self.z_max_m - self.z_min_m) / self.cell_m))

    @property
    def half_track_m(self) -> float:
        """Half the wheel footprint, with no safety margin."""
        return 0.5 * float(self.robot_width_m)

    @property
    def half_corridor_m(self) -> float:
        """Half the swept corridor: half the wheels plus one side margin."""
        return self.half_track_m + float(self.safety_margin_m)

    @property
    def corridor_width_m(self) -> float:
        return float(self.robot_width_m) + 2.0 * float(self.safety_margin_m)


@dataclass(frozen=True)
class CameraPose:
    """Same fields gate_pass uses. Level deck pose looks straight along +Z."""

    height_m: float = 0.489
    down_cam: tuple[float, float, float] = (0.0, 1.0, 0.0)
    source: str = "fallback"
    tilt_deg: float = 0.0


def level_pose(cfg: SupportMapConfig) -> CameraPose:
    return CameraPose(height_m=float(cfg.camera_height_m), down_cam=(0.0, 1.0, 0.0))


def _level_axes(pose: CameraPose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Down, forward, right. Matches gate_pass._level_axes."""
    d = np.asarray(pose.down_cam, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(d))
    if n < 1e-9:
        d = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    else:
        d = d / n
    ez = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    f = ez - float(np.dot(ez, d)) * d
    fn = float(np.linalg.norm(f))
    if fn < 1e-9:
        f = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    else:
        f = f / fn
    r = np.cross(d, f)
    rn = float(np.linalg.norm(r))
    if rn > 1e-9:
        r = r / rn
    return d, f, r


def blind_zone_m(
    intrinsics: Sequence[float],
    shape: tuple[int, int],
    *,
    camera_height_m: float,
    h_ground_m: float = 0.0,
) -> float:
    """Forward range where the bottom row meets the deck plane.

    For the measured OAK-D Lite pose this is about 1.12 m. Returns 0 when
    the bottom row does not look down.
    """
    fy = float(intrinsics[1])
    cy = float(intrinsics[3])
    if fy <= 1e-6:
        return 0.0
    height_px = int(shape[0])
    if height_px < 2:
        return 0.0
    yn = (float(height_px - 1) - cy) / fy
    drop = float(camera_height_m) - float(h_ground_m)
    if yn <= 0.02 or drop <= 0.0:
        return 0.0
    return drop / yn


@dataclass
class SupportGrid:
    cells: np.ndarray
    support_count: np.ndarray
    hole_count: np.ndarray
    obstacle_count: np.ndarray
    void_count: np.ndarray
    cell_m: float
    x_min_m: float
    z_min_m: float
    nx: int
    nz: int
    h_ground_m: float
    blind_zone_m: float
    valid_frac: float
    in_fov: np.ndarray

    def x_center_m(self, ix: int) -> float:
        return self.x_min_m + (int(ix) + 0.5) * self.cell_m

    def z_center_m(self, iz: int) -> float:
        return self.z_min_m + (int(iz) + 0.5) * self.cell_m

    def x_centers(self) -> np.ndarray:
        return self.x_min_m + (np.arange(self.nx) + 0.5) * self.cell_m

    def z_centers(self) -> np.ndarray:
        return self.z_min_m + (np.arange(self.nz) + 0.5) * self.cell_m


@dataclass(frozen=True)
class CorridorReport:
    verdict: SupportVerdict
    min_left_edge_m: Optional[float]
    min_right_edge_m: Optional[float]
    deck_width_m: Optional[float]
    lateral_center_offset_m: Optional[float]
    nearest_hole_z_m: Optional[float]
    supported_frac: float
    supported_cells: int


def _empty_grid(cfg: SupportMapConfig, pose: CameraPose) -> SupportGrid:
    nz, nx = cfg.nz, cfg.nx
    shape = (nz, nx)
    return SupportGrid(
        cells=np.zeros(shape, dtype=np.uint8),
        support_count=np.zeros(shape, dtype=np.int32),
        hole_count=np.zeros(shape, dtype=np.int32),
        obstacle_count=np.zeros(shape, dtype=np.int32),
        void_count=np.zeros(shape, dtype=np.int32),
        cell_m=cfg.cell_m,
        x_min_m=cfg.x_min_m,
        z_min_m=cfg.z_min_m,
        nx=nx,
        nz=nz,
        h_ground_m=0.0,
        blind_zone_m=float(cfg.blind_zone_m),
        valid_frac=0.0,
        in_fov=np.ones(shape, dtype=bool),
    )


def _as_depth_u16(depth: np.ndarray) -> np.ndarray:
    arr = np.asarray(depth)
    if arr.dtype == np.uint16:
        return arr
    return np.clip(np.nan_to_num(arr, nan=0.0), 0, 65535).astype(np.uint16, copy=False)


def _bincount_cells(iz: np.ndarray, ix: np.ndarray, nz: int, nx: int) -> np.ndarray:
    if iz.size == 0:
        return np.zeros((nz, nx), dtype=np.int32)
    keys = iz.astype(np.int64) * np.int64(nx) + ix.astype(np.int64)
    counts = np.bincount(keys, minlength=nz * nx)
    return counts[: nz * nx].astype(np.int32).reshape(nz, nx)


def _cell_index(coord: np.ndarray, origin: float, cell: float) -> np.ndarray:
    return np.floor((coord - np.float32(origin)) / np.float32(cell)).astype(np.int32)


def _center_index(coord: np.ndarray, origin: float, cell: float) -> np.ndarray:
    """Index of the cell whose centre is closest to ``coord``.

    Warp maps centres onto centres. ``floor`` drifts by a cell when binary
    rounding lands just below a boundary; rounding the centre index does not.
    """
    return np.rint((coord - origin) / cell - 0.5).astype(np.int32)


def _mark_edges(
    cells: np.ndarray,
    *,
    unknown_streak: Optional[np.ndarray] = None,
    persistent_frames: int = 2,
) -> np.ndarray:
    """Label the deck cell that borders a hole or a persistent void.

    Only the lateral (±X) neighbour counts. The near and far ends of the
    visible deck stay SUPPORTED so the blind zone and the horizon are not
    treated as a drop-off.
    """
    out = cells.copy()
    supported = out == np.uint8(SupportCell.SUPPORTED)
    hole = out == np.uint8(SupportCell.HOLE)
    bad_left = np.zeros_like(hole)
    bad_right = np.zeros_like(hole)
    bad_left[:, 1:] = hole[:, :-1]
    bad_right[:, :-1] = hole[:, 1:]
    if unknown_streak is not None:
        persistent = unknown_streak >= int(persistent_frames)
        bad_left[:, 1:] |= persistent[:, :-1]
        bad_right[:, :-1] |= persistent[:, 1:]
    edge = supported & (bad_left | bad_right)
    out[edge] = np.uint8(SupportCell.EDGE)
    return out


def _horizontal_fov_mask(
    cfg: SupportMapConfig,
    shape: tuple[int, int],
    intrinsics: Sequence[float],
) -> np.ndarray:
    fx = float(intrinsics[0])
    cx = float(intrinsics[2])
    height, width = int(shape[0]), int(shape[1])
    edge = max(0, int(cfg.edge_mask_px))
    if width <= 2 * edge or fx <= 1e-6:
        tan_l = tan_r = 0.0
    else:
        tan_l = max(0.0, (cx - edge) / fx)
        tan_r = max(0.0, (width - edge - cx) / fx)
    z = cfg.z_min_m + (np.arange(cfg.nz) + 0.5) * cfg.cell_m
    x = cfg.x_min_m + (np.arange(cfg.nx) + 0.5) * cfg.cell_m - cfg.camera_x_offset_m
    zz = z[:, np.newaxis]
    xx = x[np.newaxis, :]
    return (zz > 0.05) & (xx >= -zz * tan_l) & (xx <= zz * tan_r)


def _bin_median_profile(
    z: np.ndarray,
    h: np.ndarray,
    cand: np.ndarray,
    z_lo: float,
    z_hi: float,
    bin_m: float,
    min_bin: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Median height in each forward bin. Empty bins are left out."""
    if z_hi <= z_lo + 1e-6:
        return np.zeros(0), np.zeros(0)
    nb = int(math.ceil((z_hi - z_lo) / bin_m))
    nb = max(1, min(nb, 48))
    if not np.any(cand):
        return np.zeros(0), np.zeros(0)
    zz = z[cand].astype(np.float64, copy=False)
    hh = h[cand].astype(np.float64, copy=False)
    idx = np.floor((zz - z_lo) / bin_m).astype(np.int32)
    ok = (idx >= 0) & (idx < nb)
    idx = idx[ok]
    hh = hh[ok]
    if idx.size == 0:
        return np.zeros(0), np.zeros(0)
    order = np.argsort(idx, kind="mergesort")
    idx = idx[order]
    hh = hh[order]
    # Split the sorted indices into runs of the same bin.
    cuts = np.flatnonzero(np.diff(idx)) + 1
    starts = np.concatenate(([0], cuts))
    ends = np.concatenate((cuts, [idx.size]))
    zs: list[float] = []
    hs: list[float] = []
    for s, e in zip(starts.tolist(), ends.tolist()):
        if e - s < min_bin:
            continue
        bin_id = int(idx[s])
        zs.append(z_lo + (bin_id + 0.5) * bin_m)
        hs.append(float(np.median(hh[s:e])))
    if not zs:
        return np.zeros(0), np.zeros(0)
    return np.asarray(zs, dtype=np.float64), np.asarray(hs, dtype=np.float64)


def _lateral_slope(
    z: np.ndarray,
    h: np.ndarray,
    x: np.ndarray,
    usable: np.ndarray,
    z_lo: float,
    z_hi: float,
    limit: float,
) -> float:
    """dh/dx of the deck. Absorbs camera roll and a moving accelerometer.

    A raw accel sample while driving is not gravity: a 3 m/s² lateral
    acceleration looks like 17 deg of roll and tips one wheel track through
    the hole threshold. Left and right medians over the same forward window
    cancel the ramp. The slope is clamped so a creek beside the deck cannot
    tilt the plane down onto itself.
    """
    band = (
        usable
        & (z >= np.float32(z_lo))
        & (z <= np.float32(z_hi))
        & (h > np.float32(-0.45))
        & (h < np.float32(0.85))
    )
    left = band & (x >= np.float32(-0.35)) & (x <= np.float32(-0.08))
    right = band & (x >= np.float32(0.08)) & (x <= np.float32(0.35))
    if int(np.count_nonzero(left)) < 30 or int(np.count_nonzero(right)) < 30:
        return 0.0
    hl = float(np.median(h[left]))
    hr = float(np.median(h[right]))
    xl = float(np.median(x[left]))
    xr = float(np.median(x[right]))
    if xr - xl < 0.10 or not (math.isfinite(hl) and math.isfinite(hr)):
        return 0.0
    return float(np.clip((hr - hl) / (xr - xl), -limit, limit))


def _deck_knots(
    z: np.ndarray,
    h: np.ndarray,
    usable: np.ndarray,
    x: np.ndarray,
    cfg: SupportMapConfig,
    z_lo: float,
    z_hi: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Piecewise deck profile in the centre corridor.

    A single height, and a single straight line, both mis-label this bridge.
    The approach changes slope (ramp, then flatter deck). Successive 0.20 m
    bins on the real crossings step by only a few centimetres, so the walk
    follows that bend. A missing plank steps down by ``hole_depth_m`` and is
    left out of the profile, which then bridges across it.

    Returns knot ``(z, h)`` arrays. Empty means "no deck".
    """
    cand = (
        usable
        & (z >= np.float32(z_lo))
        & (z <= np.float32(z_hi))
        & (np.abs(x) <= np.float32(cfg.ground_fit_x_m))
        & (h > np.float32(-0.55))
        & (h < np.float32(0.80))
    )
    if int(np.count_nonzero(cand)) < int(cfg.min_ground_points):
        return np.zeros(0), np.zeros(0)
    zs, hs = _bin_median_profile(z, h, cand, z_lo, z_hi, bin_m=0.20, min_bin=12)
    if zs.size == 0:
        return np.zeros(0), np.zeros(0)
    # A near post or the bumper can own the first bin and sit well above the
    # planks. Seeding the profile there turns the whole deck into a hole.
    if zs.size >= 3:
        deckish = hs <= float(np.median(hs)) + 0.15
        if int(np.count_nonzero(deckish)) >= 2:
            zs, hs = zs[deckish], hs[deckish]
    band = float(cfg.support_band_m)
    limit = float(cfg.deck_slope_limit)
    take = [0]
    slope = 0.0
    for i in range(1, int(zs.size)):
        z_prev = float(zs[take[-1]])
        h_prev = float(hs[take[-1]])
        dz = float(zs[i]) - z_prev
        if dz <= 1e-4:
            continue
        pred = h_prev + slope * dz
        err = float(hs[i]) - pred
        implied = (float(hs[i]) - h_prev) / dz
        if abs(err) <= band and abs(implied) <= limit:
            take.append(i)
            if len(take) >= 2:
                j = take[-2]
                dz2 = float(zs[take[-1]] - zs[j])
                slope = float((hs[take[-1]] - hs[j]) / dz2) if dz2 > 1e-4 else 0.0
                slope = float(np.clip(slope, -limit, limit))
    return zs[np.asarray(take, dtype=np.int32)], hs[np.asarray(take, dtype=np.int32)]


def _extended_knots(knots_z: np.ndarray, knots_h: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Add a metre of the end slopes so the profile does not flatten early."""
    if knots_z.size < 2:
        return knots_z, knots_h
    dz = float(knots_z[-1] - knots_z[-2])
    slope = float((knots_h[-1] - knots_h[-2]) / dz) if dz > 1e-4 else 0.0
    dz0 = float(knots_z[1] - knots_z[0])
    slope0 = float((knots_h[1] - knots_h[0]) / dz0) if dz0 > 1e-4 else slope
    kz = np.empty(knots_z.size + 2, dtype=np.float64)
    kh = np.empty(knots_h.size + 2, dtype=np.float64)
    kz[0] = float(knots_z[0]) - 1.0
    kh[0] = float(knots_h[0]) - slope0
    kz[1:-1] = knots_z
    kh[1:-1] = knots_h
    kz[-1] = float(knots_z[-1]) + 1.5
    kh[-1] = float(knots_h[-1]) + slope * 1.5
    return kz, kh


def _plane_height(z: np.ndarray, knots_z: np.ndarray, knots_h: np.ndarray) -> np.ndarray:
    """Interpolate the deck profile. End segments keep the end slope."""
    if knots_z.size == 0:
        return np.zeros(z.shape, dtype=np.float32)
    if knots_z.size == 1:
        return np.full(z.shape, np.float32(knots_h[0]))
    kz, kh = _extended_knots(knots_z, knots_h)
    flat = np.interp(np.asarray(z, dtype=np.float64).ravel(), kz, kh)
    return flat.reshape(z.shape).astype(np.float32)


def _chord_slope(knots_z: np.ndarray, knots_h: np.ndarray) -> tuple[float, float]:
    """``h = intercept + slope * z`` through the first and last knot."""
    if knots_z.size == 0:
        return 0.0, 0.0
    if knots_z.size == 1 or float(knots_z[-1] - knots_z[0]) < 1e-4:
        return float(knots_h[0]), 0.0
    slope = float((knots_h[-1] - knots_h[0]) / (knots_z[-1] - knots_z[0]))
    intercept = float(knots_h[0] - slope * knots_z[0])
    return intercept, slope


def _drop_short_holes(cells: np.ndarray, cell_m: float, min_span_m: float) -> np.ndarray:
    """Clear hole cells whose column run is shorter than ``min_span_m``.

    A plank seam or a stereo speckle is one cell deep in Z. A missing plank
    the wheels can fall through runs forward down the column, and so does
    the creek beside the deck (that one has to stay, so the edge marker
    still sees it).
    """
    hole = cells == np.uint8(SupportCell.HOLE)
    if not np.any(hole):
        return cells
    min_rows = max(2, int(math.ceil((float(min_span_m) - 1e-9) / float(cell_m))))
    flag = hole.astype(np.int16)
    up = np.zeros_like(flag)
    up[0] = flag[0]
    for i in range(1, flag.shape[0]):
        up[i] = np.where(flag[i] == 1, up[i - 1] + 1, 0)
    run = np.zeros_like(flag)
    run[-1] = up[-1]
    for i in range(flag.shape[0] - 2, -1, -1):
        run[i] = np.where((flag[i] == 1) & (flag[i + 1] == 1), run[i + 1], up[i])
    out = cells.copy()
    out[hole & (run < min_rows)] = np.uint8(SupportCell.UNKNOWN)
    return out


def _thin_track_cells(cell_m: float, thin_m: float) -> int:
    """How many track cells a hole must cover before it is a real plank gap."""
    return max(3, int(math.ceil((float(thin_m) - 1e-9) / float(cell_m))))


def _demote_thin_track_holes(cells: np.ndarray, cfg: SupportMapConfig) -> np.ndarray:
    """A side drop that only nicks the wheel track is an edge, not a hole.

    The real crossings were full of one-cell void columns on the outer edge
    of the track (the plank ends, or the near side of a post). A missing
    plank covers at least ``thin_track_hole_m`` of the track, laterally, on
    that row. Cells outside the track stay holes so the deck edge is still
    marked.

    A nick that continues off the track is the deck edge itself. Those
    cells become EDGE, and ``_deck_metrics`` measures clearance on their
    inboard face. Leaving them UNKNOWN erased the hole neighbour the edge
    check needs, so a drop at x = -0.40 m (track goes to -0.424 m) fell
    back to half the visible deck and returned SAFE. A nick that does not
    leave the track stays UNKNOWN: it is a plank end, not a hole.
    """
    hole = cells == np.uint8(SupportCell.HOLE)
    if not np.any(hole):
        return cells
    track = _overlaps_half(cfg, cfg.half_track_m)
    min_cells = _thin_track_cells(cfg.cell_m, cfg.thin_track_hole_m)
    out = cells.copy()
    for iz in range(int(hole.shape[0])):
        xs = np.flatnonzero(hole[iz])
        if xs.size == 0:
            continue
        cuts = np.flatnonzero(np.diff(xs) > 1)
        starts = np.concatenate(([0], cuts + 1))
        ends = np.concatenate((cuts + 1, [int(xs.size)]))
        for s, e in zip(starts.tolist(), ends.tolist()):
            cols = xs[s:e]
            in_track = track[cols]
            n_track = int(np.count_nonzero(in_track))
            if 0 < n_track < min_cells:
                # Side drop (the run continues off the track): keep the nick
                # as EDGE so the span still ends on the drop. The measured
                # edge is the inboard side of this nick, which is inside the
                # wheel track, so clearance is negative and the verdict is
                # STOP_EDGE. An interior nick (nothing off the track) stays
                # UNKNOWN: it is a plank end, and it must not be a hole.
                if np.any(~in_track):
                    out[iz, cols[in_track]] = np.uint8(SupportCell.EDGE)
                else:
                    out[iz, cols[in_track]] = np.uint8(SupportCell.UNKNOWN)
    return out


def build_support_grid(
    depth_mm: np.ndarray,
    intrinsics: Sequence[float],
    pose: CameraPose,
    cfg: SupportMapConfig,
) -> SupportGrid:
    """Classify one depth frame. Does not read or write rolling memory."""
    if cfg.nx <= 0 or cfg.nz <= 0:
        return _empty_grid(cfg, pose)
    depth = np.asarray(depth_mm)
    fx, fy, cx, cy = (
        float(intrinsics[0]),
        float(intrinsics[1]),
        float(intrinsics[2]),
        float(intrinsics[3]),
    )
    if depth.ndim != 2 or depth.size == 0 or fx <= 1e-6 or fy <= 1e-6:
        return _empty_grid(cfg, pose)

    depth_u16 = _as_depth_u16(depth)
    height_px, width_px = int(depth_u16.shape[0]), int(depth_u16.shape[1])
    valid = (depth_u16 >= cfg.depth_min_mm) & (depth_u16 <= cfg.depth_max_mm)
    edge = max(0, int(cfg.edge_mask_px))
    if edge > 0 and width_px > 2 * edge:
        valid[:, :edge] = False
        valid[:, width_px - edge :] = False
    valid_frac = float(np.count_nonzero(valid)) / float(depth_u16.size)

    d_hat, f_hat, r_hat = _level_axes(pose)
    u = np.arange(width_px, dtype=np.float32)
    v = np.arange(height_px, dtype=np.float32)
    xn = (u - np.float32(cx)) / np.float32(fx)
    yn = (v - np.float32(cy)) / np.float32(fy)
    dot_d = (
        np.float32(d_hat[0]) * xn[np.newaxis, :]
        + np.float32(d_hat[1]) * yn[:, np.newaxis]
        + np.float32(d_hat[2])
    )
    dot_r = (
        np.float32(r_hat[0]) * xn[np.newaxis, :]
        + np.float32(r_hat[1]) * yn[:, np.newaxis]
        + np.float32(r_hat[2])
    )
    dot_f = (
        np.float32(f_hat[0]) * xn[np.newaxis, :]
        + np.float32(f_hat[1]) * yn[:, np.newaxis]
        + np.float32(f_hat[2])
    )

    t = depth_u16.astype(np.float32) * np.float32(0.001)
    h = np.float32(pose.height_m) - t * dot_d
    x = t * dot_r + np.float32(cfg.camera_x_offset_m)
    z = t * dot_f

    finite = np.isfinite(h) & np.isfinite(x) & np.isfinite(z)
    usable = valid & finite & (z > np.float32(0.05)) & (t > np.float32(0.05))

    blind = blind_zone_m(
        intrinsics,
        (height_px, width_px),
        camera_height_m=float(pose.height_m),
        h_ground_m=0.0,
    )
    if blind <= 0.0:
        blind = float(cfg.blind_zone_m)

    # Deck profile from the centre corridor. Pose pitch, when the caller
    # passes it, is already in ``h``. The profile then follows the ramp
    # instead of calling the far deck a hole or an obstacle.
    fit_lo = float(blind)
    fit_hi = float(min(cfg.observable_z_max_m, blind + cfg.ground_fit_ahead_m))
    lateral = _lateral_slope(z, h, x, usable, fit_lo, fit_hi, cfg.deck_slope_limit)
    # Roll the heights flat before the forward walk, then add c*x back.
    h_for_fit = h - np.float32(lateral) * x
    knots_z, knots_h = _deck_knots(z, h_for_fit, usable, x, cfg, fit_lo, fit_hi)
    if knots_z.size == 0:
        fit = (
            usable
            & (z >= np.float32(fit_lo))
            & (z <= np.float32(fit_lo + 1.0))
            & (np.abs(x) <= np.float32(cfg.ground_fit_x_m))
            & (h > np.float32(-0.25))
            & (h < np.float32(cfg.obstacle_min_height_m))
        )
        n_fit = int(np.count_nonzero(fit))
        h_ground = float(np.median(h_for_fit[fit])) if n_fit >= int(cfg.min_ground_points) else 0.0
        if not math.isfinite(h_ground):
            h_ground = 0.0
        plane_h = np.full(h.shape, np.float32(h_ground)) + np.float32(lateral) * x
        knots_z = np.array([fit_lo], dtype=np.float64)
        knots_h = np.array([h_ground], dtype=np.float64)
    else:
        h_ground = float(knots_h[0])
        plane_h = _plane_height(z, knots_z, knots_h) + np.float32(lateral) * x
    dh = h - plane_h
    support_m = usable & (np.abs(dh) <= np.float32(cfg.support_band_m))
    hole_m = usable & (dh < np.float32(-cfg.hole_depth_m))
    obstacle_m = usable & (dh > np.float32(cfg.obstacle_min_height_m)) & (
        dh <= np.float32(cfg.obstacle_max_height_m)
    )

    def _pack(mask: np.ndarray) -> np.ndarray:
        if not np.any(mask):
            return np.zeros((cfg.nz, cfg.nx), dtype=np.int32)
        ix = _cell_index(x[mask], cfg.x_min_m, cfg.cell_m)
        iz = _cell_index(z[mask], cfg.z_min_m, cfg.cell_m)
        ok = (ix >= 0) & (ix < cfg.nx) & (iz >= 0) & (iz < cfg.nz)
        return _bincount_cells(iz[ok], ix[ok], cfg.nz, cfg.nx)

    support_count = _pack(support_m)
    hole_count = _pack(hole_m)
    obstacle_count = _pack(obstacle_m)

    # A ray that passes the deck plane and hits something farther marks the
    # cell where the deck should have been. Chord slope keeps this a single
    # divide; the piecewise profile above is what the height test uses.
    # The hit also has to be hole_depth_m below that profile. A grazing ray
    # at 3 m can be 0.25 m long in range and only a couple of centimetres
    # low; that is stereo bias, not a missing plank.
    intercept, slope = _chord_slope(knots_z, knots_h)
    # x = t * dot_r, so a cross-slope adds c * dot_r to the range denominator.
    denom = dot_d + np.float32(slope) * dot_f + np.float32(lateral) * dot_r
    dot_ok = denom > np.float32(0.05)
    t_exp = np.full(t.shape, np.inf, dtype=np.float32)
    np.divide(np.float32(pose.height_m - intercept), denom, out=t_exp, where=dot_ok)
    vertical_miss = plane_h - h
    void = (
        usable
        & dot_ok
        & np.isfinite(t_exp)
        & (t > (t_exp + np.float32(cfg.void_gap_m)))
        & (vertical_miss >= np.float32(cfg.hole_depth_m))
    )
    if np.any(void):
        t_v = t_exp[void]
        x_exp = t_v * dot_r[void] + np.float32(cfg.camera_x_offset_m)
        z_exp = t_v * dot_f[void]
        ix = _cell_index(x_exp, cfg.x_min_m, cfg.cell_m)
        iz = _cell_index(z_exp, cfg.z_min_m, cfg.cell_m)
        ok = (
            (ix >= 0)
            & (ix < cfg.nx)
            & (iz >= 0)
            & (iz < cfg.nz)
            & np.isfinite(x_exp)
            & np.isfinite(z_exp)
            & (z_exp >= np.float32(cfg.z_min_m))
            & (z_exp < np.float32(cfg.z_max_m))
        )
        void_count = _bincount_cells(iz[ok], ix[ok], cfg.nz, cfg.nx)
    else:
        void_count = np.zeros((cfg.nz, cfg.nx), dtype=np.int32)

    min_pts = int(cfg.min_points_per_cell)
    has_s = support_count >= min_pts
    hole_votes = hole_count.astype(np.int32) + void_count.astype(np.int32)
    has_h = hole_votes >= min_pts
    has_o = obstacle_count >= min_pts
    cells = np.zeros((cfg.nz, cfg.nx), dtype=np.uint8)
    cells[has_s] = np.uint8(SupportCell.SUPPORTED)
    # A few in-plane returns keep the cell. Void votes used to win a tie and
    # turn the far deck, where the ray is almost parallel to the planks,
    # into a hole.
    cells[has_h & (hole_votes > (support_count.astype(np.int32) * 2))] = np.uint8(SupportCell.HOLE)
    cells[has_o & (obstacle_count >= support_count) & (obstacle_count >= hole_votes)] = np.uint8(
        SupportCell.OBSTACLE
    )
    # Ground inside the blind zone is not on this frame. A tall return can
    # still land there (an obstacle against the bumper) and keeps its label.
    z_centers = cfg.z_min_m + (np.arange(cfg.nz) + 0.5) * cfg.cell_m
    blind_rows = z_centers < (blind - 0.5 * cfg.cell_m)
    groundish = (cells == np.uint8(SupportCell.SUPPORTED)) | (cells == np.uint8(SupportCell.HOLE))
    cells[blind_rows[:, np.newaxis] & groundish] = np.uint8(SupportCell.UNKNOWN)
    # Horizon cells are too grazing to remember. A false hole out past the
    # observable window otherwise warps forward into the wheel track.
    far_rows = z_centers > float(cfg.observable_z_max_m)
    far_hole = far_rows[:, np.newaxis] & (cells == np.uint8(SupportCell.HOLE))
    cells[far_hole] = np.uint8(SupportCell.UNKNOWN)
    cells = _drop_short_holes(cells, cfg.cell_m, cfg.hole_min_span_m)
    cells = _mark_edges(cells)
    cells = _demote_thin_track_holes(cells, cfg)

    in_fov = _horizontal_fov_mask(cfg, (height_px, width_px), intrinsics)
    return SupportGrid(
        cells=cells,
        support_count=support_count,
        hole_count=hole_count,
        obstacle_count=obstacle_count,
        void_count=void_count,
        cell_m=cfg.cell_m,
        x_min_m=cfg.x_min_m,
        z_min_m=cfg.z_min_m,
        nx=cfg.nx,
        nz=cfg.nz,
        h_ground_m=h_ground,
        blind_zone_m=float(blind),
        valid_frac=valid_frac,
        in_fov=in_fov,
    )


_RANK = np.array(
    [
        0,  # UNKNOWN
        1,  # SUPPORTED
        0,  # OBSTACLE is not carried
        3,  # HOLE wins a splat (fail closed)
        2,  # EDGE
    ],
    dtype=np.int32,
)


class RollingSupportMap:
    """Odometry-shifted memory of SUPPORTED / HOLE / EDGE cells.

    ``warp(dx, dy, dyaw)`` moves the map into the robot frame after the
    robot has moved, in the previous robot frame:

    * ``dx`` metres forward (BEV +Z)
    * ``dy`` metres to the right (BEV +X, the gate-pass lateral axis)
    * ``dyaw`` radians, positive is a left turn (nose toward -X)

    Memory is only allowed to fill the camera blind zone. Ahead of that,
    the live frame wins, and an UNKNOWN live cell stays UNKNOWN so a
    dropout fails closed instead of inheriting stale deck.
    """

    def __init__(self, cfg: Optional[SupportMapConfig] = None) -> None:
        self.cfg = cfg if cfg is not None else SupportMapConfig()
        self.cells = np.zeros((self.cfg.nz, self.cfg.nx), dtype=np.uint8)
        self.unknown_streak = np.zeros((self.cfg.nz, self.cfg.nx), dtype=np.int16)

    def integrate(self, grid: SupportGrid) -> None:
        """Replace memory with the carried labels on ``grid``."""
        keep = (
            (grid.cells == np.uint8(SupportCell.SUPPORTED))
            | (grid.cells == np.uint8(SupportCell.HOLE))
            | (grid.cells == np.uint8(SupportCell.EDGE))
        )
        self.cells = np.where(keep, grid.cells, np.uint8(SupportCell.UNKNOWN)).astype(np.uint8)

    def warp(self, dx: float, dy: float, dyaw: float) -> None:
        """Shift memory by the wheel-odometry step. See the class docstring."""
        cfg = self.cfg
        if cfg.nz <= 0 or cfg.nx <= 0:
            return
        if not (_finite(dx) and _finite(dy) and _finite(dyaw)):
            self.cells[:] = 0
            self.unknown_streak[:] = 0
            return
        src = self.cells
        streak = self.unknown_streak
        iz, ix = np.nonzero(src != np.uint8(SupportCell.UNKNOWN))
        new_cells = np.zeros_like(src)
        new_streak = np.zeros_like(streak)
        if iz.size:
            x = cfg.x_min_m + (ix.astype(np.float64) + 0.5) * cfg.cell_m
            z = cfg.z_min_m + (iz.astype(np.float64) + 0.5) * cfg.cell_m
            psi = float(dyaw)
            c = math.cos(psi)
            s = math.sin(psi)
            xr = x - float(dy)
            zf = z - float(dx)
            # Right and forward axes of the new robot, expressed in the old frame.
            nx = xr * c + zf * s
            nz = -xr * s + zf * c
            ix_n = _center_index(nx, cfg.x_min_m, cfg.cell_m)
            iz_n = _center_index(nz, cfg.z_min_m, cfg.cell_m)
            ok = (ix_n >= 0) & (ix_n < cfg.nx) & (iz_n >= 0) & (iz_n < cfg.nz)
            if np.any(ok):
                labels = src[iz[ok], ix[ok]].astype(np.int32)
                rank = _RANK[np.clip(labels, 0, _RANK.size - 1)]
                order = np.argsort(rank, kind="stable")
                iz_w = iz_n[ok][order]
                ix_w = ix_n[ok][order]
                new_cells[iz_w, ix_w] = labels[order].astype(np.uint8)
                new_streak[iz_w, ix_w] = streak[iz[ok], ix[ok]][order]
        # Streak on cells that were unknown is shifted too, so a persistent
        # void keeps its age across the blind-zone step.
        iz_u, ix_u = np.nonzero(streak > 0)
        if iz_u.size:
            x = cfg.x_min_m + (ix_u.astype(np.float64) + 0.5) * cfg.cell_m
            z = cfg.z_min_m + (iz_u.astype(np.float64) + 0.5) * cfg.cell_m
            psi = float(dyaw)
            c = math.cos(psi)
            s = math.sin(psi)
            xr = x - float(dy)
            zf = z - float(dx)
            nx = xr * c + zf * s
            nz_ = -xr * s + zf * c
            ix_n = _center_index(nx, cfg.x_min_m, cfg.cell_m)
            iz_n = _center_index(nz_, cfg.z_min_m, cfg.cell_m)
            ok = (ix_n >= 0) & (ix_n < cfg.nx) & (iz_n >= 0) & (iz_n < cfg.nz)
            if np.any(ok):
                ages = streak[iz_u[ok], ix_u[ok]]
                # Keep the older streak when a carried label already landed.
                np.maximum.at(new_streak, (iz_n[ok], ix_n[ok]), ages)
        self.cells = new_cells
        self.unknown_streak = new_streak

    def fuse(self, grid: SupportGrid) -> SupportGrid:
        """Copy blind-zone memory into UNKNOWN cells, then refresh edges.

        A HOLE remembered under the wheels stays a HOLE. Live labels ahead
        of the blind zone are not replaced.
        """
        cfg = self.cfg
        cells = grid.cells.copy()
        z_c = grid.z_centers()
        blind_rows = z_c < (float(grid.blind_zone_m) + 0.5 * float(grid.cell_m))
        carried = (
            (self.cells == np.uint8(SupportCell.SUPPORTED))
            | (self.cells == np.uint8(SupportCell.HOLE))
            | (self.cells == np.uint8(SupportCell.EDGE))
        )
        use = blind_rows[:, np.newaxis] & (cells == np.uint8(SupportCell.UNKNOWN)) & carried
        if self.cells.shape == cells.shape:
            cells[use] = self.cells[use]

        observable = (z_c >= cfg.observable_z_min_m) & (z_c <= cfg.observable_z_max_m)
        unknown = cells == np.uint8(SupportCell.UNKNOWN)
        in_view = grid.in_fov & observable[:, np.newaxis] & unknown
        streak = self.unknown_streak
        if streak.shape != cells.shape:
            streak = np.zeros(cells.shape, dtype=np.int16)
        updated = np.zeros(cells.shape, dtype=np.int16)
        updated[in_view] = np.clip(streak[in_view].astype(np.int32) + 1, 0, 1000).astype(np.int16)
        self.unknown_streak = updated

        cells = _mark_edges(
            cells,
            unknown_streak=updated,
            persistent_frames=cfg.persistent_unknown_frames,
        )
        return SupportGrid(
            cells=cells,
            support_count=grid.support_count,
            hole_count=grid.hole_count,
            obstacle_count=grid.obstacle_count,
            void_count=grid.void_count,
            cell_m=grid.cell_m,
            x_min_m=grid.x_min_m,
            z_min_m=grid.z_min_m,
            nx=grid.nx,
            nz=grid.nz,
            h_ground_m=grid.h_ground_m,
            blind_zone_m=grid.blind_zone_m,
            valid_frac=grid.valid_frac,
            in_fov=grid.in_fov,
        )


def _overlaps_half(cfg: SupportMapConfig, half_m: float) -> np.ndarray:
    x_left = cfg.x_min_m + np.arange(cfg.nx) * cfg.cell_m
    x_right = x_left + cfg.cell_m
    return (x_right > -half_m) & (x_left < half_m)


def analyze_corridor(grid: SupportGrid, cfg: SupportMapConfig) -> CorridorReport:
    """Swept-wheel verdict for the deck ahead, including the blind zone.

    HOLE inside the wheel track stops first (a missing plank, or a hole the
    rolling map carried under the front wheels). An obstacle inside the
    1.15 m corridor is next. A confirmed deck edge inside the safety margin
    is STOP_EDGE so the robot can creep back to centre instead of pivoting.
    Too little SUPPORTED deck in the 1.1–3.5 m window fails closed.
    """
    cells = grid.cells
    z_c = grid.z_centers()
    x_c = grid.x_centers()
    ahead = (z_c >= cfg.z_min_m) & (z_c <= cfg.lookahead_z_m)
    track = _overlaps_half(cfg, cfg.half_track_m)
    corridor = _overlaps_half(cfg, cfg.half_corridor_m)

    hole = cells == np.uint8(SupportCell.HOLE)
    obstacle = cells == np.uint8(SupportCell.OBSTACLE)
    hole_track = hole & ahead[:, np.newaxis] & track[np.newaxis, :]
    obstacle_cor = obstacle & ahead[:, np.newaxis] & corridor[np.newaxis, :]

    window = (z_c >= cfg.observable_z_min_m) & (z_c <= cfg.observable_z_max_m)
    support_mask = (cells == np.uint8(SupportCell.SUPPORTED)) | (cells == np.uint8(SupportCell.EDGE))
    frac_mask = window[:, np.newaxis] & corridor[np.newaxis, :] & grid.in_fov
    n_window = int(np.count_nonzero(frac_mask))
    n_supported = int(np.count_nonzero(support_mask & frac_mask))
    supported_frac = float(n_supported) / float(n_window) if n_window else 0.0

    metrics = _deck_metrics(grid, cfg)
    clearance_bad = False
    if metrics.min_left_edge_m is not None and metrics.min_left_edge_m < cfg.half_corridor_m:
        clearance_bad = True
    if metrics.min_right_edge_m is not None and metrics.min_right_edge_m < cfg.half_corridor_m:
        clearance_bad = True

    unsupported = n_window == 0 or supported_frac < cfg.min_supported_frac or n_supported < int(
        cfg.min_supported_cells
    )
    if np.any(hole_track):
        verdict = SupportVerdict.STOP_HOLE
    elif np.any(obstacle_cor):
        verdict = SupportVerdict.STOP_OBSTACLE
    elif clearance_bad:
        verdict = SupportVerdict.STOP_EDGE
    elif unsupported:
        verdict = SupportVerdict.STOP_UNSUPPORTED
    else:
        verdict = SupportVerdict.SAFE

    hole_z = _nearest_hole_z(grid, ahead, corridor)
    return CorridorReport(
        verdict=verdict,
        min_left_edge_m=metrics.min_left_edge_m,
        min_right_edge_m=metrics.min_right_edge_m,
        deck_width_m=metrics.deck_width_m,
        lateral_center_offset_m=metrics.lateral_center_offset_m,
        nearest_hole_z_m=hole_z,
        supported_frac=supported_frac,
        supported_cells=n_supported,
    )


@dataclass(frozen=True)
class _DeckMetrics:
    min_left_edge_m: Optional[float]
    min_right_edge_m: Optional[float]
    deck_width_m: Optional[float]
    lateral_center_offset_m: Optional[float]


def _trim_demoted_nick(
    row: np.ndarray,
    track: np.ndarray,
    index: int,
    step_out: int,
    limit: int,
) -> int:
    """Pull a span end back across a thin in-track EDGE nick.

    ``step_out`` is -1 on the left end and +1 on the right. The nick used
    to be a hole, so the cells are EDGE and the span walks out onto them.
    The real deck edge is the inboard EDGE cell ``_mark_edges`` painted.
    Clearance measured on the outboard face sits near the track boundary
    and can miss a wheel that is already off the deck.
    """
    n = int(row.shape[0])
    outboard = index + step_out
    if outboard < 0 or outboard >= n or row[outboard] != np.uint8(SupportCell.HOLE):
        return index
    pulled = 0
    i = index
    edge = np.uint8(SupportCell.EDGE)
    while pulled < limit:
        inboard = i - step_out
        if inboard < 0 or inboard >= n:
            break
        if not track[i] or row[i] != edge or row[inboard] != edge:
            break
        i = inboard
        pulled += 1
    return i


def _deck_metrics(grid: SupportGrid, cfg: SupportMapConfig) -> _DeckMetrics:
    cells = grid.cells
    deck = (cells == np.uint8(SupportCell.SUPPORTED)) | (cells == np.uint8(SupportCell.EDGE))
    hole = cells == np.uint8(SupportCell.HOLE)
    z_c = grid.z_centers()
    x_c = grid.x_centers()
    ix0 = int(np.argmin(np.abs(x_c)))
    widths: list[float] = []
    offsets: list[float] = []
    lefts: list[float] = []
    rights: list[float] = []
    widest = 0.0
    widest_center = 0.0
    track = _overlaps_half(cfg, cfg.half_track_m)
    nick_limit = _thin_track_cells(grid.cell_m, cfg.thin_track_hole_m) - 1
    for iz, z in enumerate(z_c):
        if z < cfg.observable_z_min_m or z > cfg.observable_z_max_m:
            continue
        row_d = deck[iz]
        if not np.any(row_d):
            continue
        # Span that contains the centreline when the robot is still on deck;
        # otherwise the supported run nearest the centreline.
        if row_d[ix0]:
            left_i = ix0
            right_i = ix0
        else:
            idx = np.flatnonzero(row_d)
            nearest = int(idx[np.argmin(np.abs(idx - ix0))])
            left_i = right_i = nearest
        while left_i > 0 and row_d[left_i - 1]:
            left_i -= 1
        while right_i < grid.nx - 1 and row_d[right_i + 1]:
            right_i += 1
        # Confirm against the hole that still sits outside the nick, then
        # measure on the inboard face. After the trim the neighbour is EDGE,
        # not HOLE, but the drop is the same one.
        conf_l = left_i > 0 and bool(hole[iz, left_i - 1])
        conf_r = right_i < grid.nx - 1 and bool(hole[iz, right_i + 1])
        if conf_l:
            left_i = _trim_demoted_nick(cells[iz], track, left_i, -1, nick_limit)
        if conf_r:
            right_i = _trim_demoted_nick(cells[iz], track, right_i, +1, nick_limit)
        left_x = grid.x_min_m + left_i * grid.cell_m
        right_x = grid.x_min_m + (right_i + 1) * grid.cell_m
        width = right_x - left_x
        if width > widest:
            widest = width
            widest_center = 0.5 * (left_x + right_x)
        if conf_l:
            lefts.append(-left_x)
        if conf_r:
            rights.append(right_x)
        if conf_l and conf_r:
            widths.append(width)
            offsets.append(0.5 * (left_x + right_x))

    if widths:
        deck_width = float(np.median(np.asarray(widths, dtype=np.float64)))
        offset = float(np.median(np.asarray(offsets, dtype=np.float64)))
    elif widest > 0.0:
        deck_width = float(widest)
        offset = float(widest_center)
    else:
        deck_width = None
        offset = None
    min_left = float(min(lefts)) if lefts else (None if deck_width is None else deck_width * 0.5)
    min_right = float(min(rights)) if rights else (None if deck_width is None else deck_width * 0.5)
    # Open ground has no hole boundary. Report the visible half-width, and
    # do not let that synthetic edge trip STOP_EDGE: callers treat a missing
    # confirmed edge (no hole neighbour) as open. Encode that by leaving the
    # clearance large when no hole was seen — ``deck_width * 0.5`` on a
    # multi-metre flat deck is outside the corridor.
    if not lefts and deck_width is not None:
        min_left = max(min_left or 0.0, deck_width * 0.5)
    if not rights and deck_width is not None:
        min_right = max(min_right or 0.0, deck_width * 0.5)
    return _DeckMetrics(min_left, min_right, deck_width, offset)


def _nearest_hole_z(grid: SupportGrid, ahead: np.ndarray, corridor: np.ndarray) -> Optional[float]:
    hole = grid.cells == np.uint8(SupportCell.HOLE)
    z_c = grid.z_centers()
    in_cor = hole & ahead[:, np.newaxis] & corridor[np.newaxis, :]
    if np.any(in_cor):
        rows = np.flatnonzero(in_cor.any(axis=1))
        return float(z_c[int(rows[0])])
    anywhere = hole & ahead[:, np.newaxis]
    rows = np.flatnonzero(anywhere.any(axis=1))
    if rows.size == 0:
        return None
    return float(z_c[int(rows[0])])


class BridgeSupportAnalyzer:
    """Frame classifier plus the rolling blind-zone map and corridor verdict."""

    def __init__(self, cfg: Optional[SupportMapConfig] = None) -> None:
        self.cfg = cfg if cfg is not None else SupportMapConfig()
        self.memory = RollingSupportMap(self.cfg)

    def observe(
        self,
        depth_u16: np.ndarray,
        intrinsics: Sequence[float],
        pose: Optional[CameraPose] = None,
    ) -> SupportGrid:
        if pose is None:
            pose = level_pose(self.cfg)
        return build_support_grid(depth_u16, intrinsics, pose, self.cfg)

    def analyze_corridor(self, grid: SupportGrid) -> CorridorReport:
        return analyze_corridor(grid, self.cfg)

    def step(
        self,
        depth_u16: np.ndarray,
        intrinsics: Sequence[float],
        pose: Optional[CameraPose] = None,
        *,
        dx: float = 0.0,
        dy: float = 0.0,
        dyaw: float = 0.0,
    ) -> tuple[SupportGrid, CorridorReport]:
        """Warp memory by odometry, fuse the new frame, store, and judge."""
        self.memory.warp(dx, dy, dyaw)
        live = self.observe(depth_u16, intrinsics, pose)
        fused = self.memory.fuse(live)
        self.memory.integrate(fused)
        return fused, self.analyze_corridor(fused)
