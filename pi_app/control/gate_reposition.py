"""Gate pass Phase 3: S-curve alignment planner and path tracker (opt-in).

Pure Python + NumPy. No hardware I/O, no config import, no clock: callers
time it themselves. Consumes the robot-frame BEV of gate_pass.build_bev and
never re-projects depth.

Frames: the BEV robot frame. x right of the chassis centreline, z forward
from the camera, heading in radians from +z toward +x (clockwise seen from
above, as the IMU heading). The robot starts at (0, 0, 0).

Footprint: a rectangle in the body frame, lateral +/- (robot_width_m / 2 +
side_margin_m), longitudinal from -(camera_to_rear_m + reposition_end_margin_m)
(the rear overhang behind the camera) to +reposition_end_margin_m.

Swept-area test. The robot moves forward with |heading| < 90 deg, so the area
it sweeps meets each BEV row band in one interval. Per row, that interval is
the min / max x of every sampled footprint rectangle clipped to the band
(exact for each rectangle: band edges and vertices). The interval is then
tested against per-row prefix sums of OCCUPIED, UNKNOWN-in-view and
not-observed cells. A touching cell counts as hit (conservative).

Cells out of view in this frame (behind z_min_m, out of the FOV, off the
grid) are "unobserved". Inside the straight start envelope (|x| <= half
footprint width) they are accepted, as v1 accepts them for the straight
pass. Outside it, a cell still passes when the camera has it in view from a
pose on the path at least reposition_see_ahead_m of travel before the
footprint reaches it: recheck_plan on every new frame then sees it in time.
What is left (the rear corners swinging out beside and behind the start
pose, which no forward camera pose ever sees) may reach at most
max_unobserved_swing_m beyond the envelope. For scale, the v1 ALIGNING
pivot at the 20 deg lane-bearing limit already swings the rear corners
about 0.45 m.

Not wired to the motors. GatePassController only reports the verdict
(status fields); compute_reposition_command is exercised by
tools/sim_gate_pass.py and the tests.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field
from typing import Any, NamedTuple, Optional

import numpy as np

from pi_app.control.gate_pass import BevCell, BevGrid, GateAnalysis, GatePassConfig


class RepositionVerdict(str, enum.Enum):
    STRAIGHT_OK = "STRAIGHT_OK"
    REPOSITION_PLAN = "REPOSITION_PLAN"
    NO_GO = "NO_GO"


@dataclass(frozen=True)
class GateTarget:
    """The gap to pass, robot frame: centre x, gate plane z, clear width."""

    center_x_m: float
    gate_z_m: float
    clear_width_m: float


@dataclass(frozen=True)
class SweepResult:
    collision: bool
    occupied_cells: int
    unknown_frac: float
    unknown_cells: int
    fov_cells: int
    max_swing_m: float
    min_clearance_m: Optional[float]
    out_of_bounds: bool

    def failure(self, cfg: GatePassConfig) -> Optional[str]:
        if self.collision:
            return "swept_collision"
        if self.out_of_bounds or self.max_swing_m > cfg.max_unobserved_swing_m + 1e-9:
            return "unobserved_swing"
        if self.unknown_frac > cfg.max_unknown_frac + 1e-12:
            return "unknown_corridor"
        return None


@dataclass(frozen=True)
class RepositionPlan:
    verdict: RepositionVerdict
    reason: str
    target: Optional[GateTarget]
    lateral_m: Optional[float]
    # Dense path samples from the start pose through the gate (stage, then
    # straight passage to gate_z + camera_to_rear + clear_past). Empty on NO_GO.
    xs: np.ndarray = field(default_factory=lambda: np.zeros(0))
    zs: np.ndarray = field(default_factory=lambda: np.zeros(0))
    headings_rad: np.ndarray = field(default_factory=lambda: np.zeros(0))
    s_m: np.ndarray = field(default_factory=lambda: np.zeros(0))
    stage_s_m: float = 0.0
    z_stage_m: Optional[float] = None
    z_lead_m: Optional[float] = None
    shift_len_m: Optional[float] = None
    z_end_m: Optional[float] = None
    family: str = ""
    max_curvature_inv_m: float = 0.0
    max_heading_deg: float = 0.0
    min_clearance_m: Optional[float] = None
    unknown_frac: float = 0.0
    max_swing_m: float = 0.0
    candidates_checked: int = 0
    failures: tuple[tuple[str, int], ...] = ()

    @property
    def drivable(self) -> bool:
        return self.verdict is not RepositionVerdict.NO_GO and self.xs.size >= 2

    @property
    def length_m(self) -> float:
        return float(self.s_m[-1]) if self.s_m.size else 0.0

    def to_status(self) -> dict:
        """JSON-safe summary for GatePassController status / telemetry."""

        def f(v: Optional[float], nd: int = 3) -> Optional[float]:
            if v is None or not math.isfinite(float(v)):
                return None
            return round(float(v), nd)

        return {
            "reposition_verdict": self.verdict.value,
            "reposition_reason": self.reason,
            "reposition_lateral_m": f(self.lateral_m),
            "reposition_z_stage_m": f(self.z_stage_m),
            "reposition_min_clearance_m": f(self.min_clearance_m),
        }


class RepositionCommand(NamedTuple):
    forward_norm: float
    turn_norm: float
    progress_m: float
    reached_stage: bool
    abort_reason: Optional[str]


def _no_go(reason: str, target: Optional[GateTarget], **kw: Any) -> RepositionPlan:
    return RepositionPlan(
        verdict=RepositionVerdict.NO_GO,
        reason=reason,
        target=target,
        lateral_m=None if target is None else float(target.center_x_m),
        **kw,
    )


def _finite(*values: Any) -> bool:
    try:
        return all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError):
        return False


# --------------------------------------------------------------------------
# Footprint and swept area


def footprint_half_width_m(cfg: GatePassConfig) -> float:
    return 0.5 * cfg.robot_width_m + cfg.side_margin_m


def _body_corners(cfg: GatePassConfig) -> tuple[np.ndarray, np.ndarray]:
    """(forward, right) of the 4 footprint corners, in order around."""
    hw = footprint_half_width_m(cfg)
    front = cfg.reposition_end_margin_m
    rear = -(cfg.camera_to_rear_m + cfg.reposition_end_margin_m)
    fwd = np.array([front, front, rear, rear], dtype=np.float64)
    rgt = np.array([-hw, hw, hw, -hw], dtype=np.float64)
    return fwd, rgt


def footprint_corners(
    x: np.ndarray, z: np.ndarray, heading: np.ndarray, cfg: GatePassConfig
) -> tuple[np.ndarray, np.ndarray]:
    """World (X, Z) of the 4 corners for each pose; shapes (P, 4)."""
    fwd, rgt = _body_corners(cfg)
    s = np.sin(heading)[:, None]
    c = np.cos(heading)[:, None]
    X = x[:, None] + fwd[None, :] * s + rgt[None, :] * c
    Z = z[:, None] + fwd[None, :] * c - rgt[None, :] * s
    return X, Z


class SweepMaps:
    """The BEV padded on every side, with per-row prefix sums."""

    def __init__(
        self,
        bev: BevGrid,
        cfg: GatePassConfig,
        extra_blockers: Optional[np.ndarray] = None,
    ) -> None:
        cell = float(bev.cell_m)
        self.cell = cell
        reach = cfg.camera_to_rear_m + cfg.reposition_end_margin_m + 0.3
        self.r0 = int(math.ceil((bev.z_min_m + reach) / cell))
        self.c0 = int(math.ceil(1.0 / cell))
        self.nz, self.nx = bev.nz, bev.nx
        nze = self.nz + self.r0 + 2
        nxe = self.nx + 2 * self.c0
        self.nze, self.nxe = nze, nxe
        self.z0 = bev.z_min_m - self.r0 * cell
        self.x0 = bev.x_min_m - self.c0 * cell

        occ = np.asarray(bev.occupied, dtype=bool)
        if extra_blockers is not None:
            extra = np.asarray(extra_blockers, dtype=bool)
            if extra.shape == occ.shape:
                occ = occ | extra
        in_fov = bev.in_fov
        if in_fov is None or np.shape(in_fov) != occ.shape:
            in_fov = np.ones_like(occ)
        cells = np.asarray(bev.cells)
        unknown = (cells == int(BevCell.UNKNOWN)) & ~occ & in_fov

        sl = (slice(self.r0, self.r0 + self.nz), slice(self.c0, self.c0 + self.nx))
        occ_e = np.zeros((nze, nxe), dtype=bool)
        occ_e[sl] = occ
        fov_e = np.zeros((nze, nxe), dtype=bool)
        fov_e[sl] = in_fov
        unk_e = np.zeros((nze, nxe), dtype=bool)
        unk_e[sl] = unknown
        self.occ = occ_e

        def csum(a: np.ndarray) -> np.ndarray:
            out = np.zeros((a.shape[0], a.shape[1] + 1), dtype=np.int32)
            np.cumsum(a, axis=1, out=out[:, 1:])
            return out

        self.cs_occ = csum(occ_e)
        self.cs_unk = csum(unk_e)
        self.cs_fov = csum(fov_e)
        self.unobs = ~fov_e
        # Nearest occupied column at or left of / right of each cell (row-wise).
        idx = np.arange(nxe)
        big = 10 ** 6
        left = np.where(occ_e, idx[None, :], -big)
        self.left_occ = np.maximum.accumulate(left, axis=1)
        right = np.where(occ_e, idx[None, :], big)
        self.right_occ = np.minimum.accumulate(right[:, ::-1], axis=1)[:, ::-1]
        hw = footprint_half_width_m(cfg)
        # Straight start envelope in extended columns (inclusive).
        self.env_lo = int(math.floor((-hw - self.x0) / cell + 1e-9))
        self.env_hi = int(math.ceil((hw - self.x0) / cell - 1e-9)) - 1
        self.z_centers = self.z0 + (np.arange(nze) + 0.5) * cell


def _sweep_intervals(
    X: np.ndarray, Z: np.ndarray, maps: SweepMaps
) -> tuple[np.ndarray, np.ndarray, bool, np.ndarray, np.ndarray]:
    """Per extended row, the [lo, hi] columns the rectangles touch.

    X, Z: (P, 4) corner coordinates. Rows not touched get lo > hi.
    Returns (lo, hi, out_of_bounds, pose_lo, pose_hi); pose_lo / pose_hi are
    the same per pose, shape (P, rows).
    """
    cell = maps.cell
    P = X.shape[0]
    # Edges per pose: the 4 rectangle sides and the 4 corner chords to the
    # next pose (a corner can skip a row band between samples).
    Xn = np.concatenate([X[1:], X[-1:]], axis=0)
    Zn = np.concatenate([Z[1:], Z[-1:]], axis=0)
    EX1 = np.concatenate([X, X], axis=1)
    EZ1 = np.concatenate([Z, Z], axis=1)
    EX2 = np.concatenate([np.roll(X, -1, axis=1), Xn], axis=1)
    EZ2 = np.concatenate([np.roll(Z, -1, axis=1), Zn], axis=1)
    zr_all = (np.concatenate([Z, Zn], axis=1) - maps.z0) / cell
    zr = (Z - maps.z0) / cell
    rmin = np.floor(zr_all.min(axis=1)).astype(np.int64)
    rmax = np.floor(zr_all.max(axis=1)).astype(np.int64)
    win = int((rmax - rmin).max()) + 1
    k = np.arange(win + 1)
    bz = (rmin[:, None] + k[None, :]) * cell + maps.z0  # (P, win+1) boundary z
    dz = EZ2 - EZ1
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (bz[:, :, None] - EZ1[:, None, :]) / dz[:, None, :]
        xb = EX1[:, None, :] + t * (EX2 - EX1)[:, None, :]
    ok = (t >= 0.0) & (t <= 1.0) & (np.abs(dz)[:, None, :] > 1e-12)
    bmin = np.where(ok, xb, np.inf).min(axis=2)
    bmax = np.where(ok, xb, -np.inf).max(axis=2)
    rowmin = np.minimum(bmin[:, :-1], bmin[:, 1:])
    rowmax = np.maximum(bmax[:, :-1], bmax[:, 1:])
    # Vertices inside each band.
    vr = np.clip(np.floor(zr).astype(np.int64) - rmin[:, None], 0, win - 1)
    pidx = np.repeat(np.arange(P), 4)
    np.minimum.at(rowmin, (pidx, vr.ravel()), X.ravel())
    np.maximum.at(rowmax, (pidx, vr.ravel()), X.ravel())

    rows = rmin[:, None] + np.arange(win)[None, :]
    out_of_bounds = bool((rmin.min() < 0) or (rmax.max() >= maps.nze))
    valid = np.isfinite(rowmin) & (rows >= 0) & (rows < maps.nze)
    pr = np.broadcast_to(np.arange(P)[:, None], rows.shape)
    pose_lo = np.full((P, maps.nze), maps.nxe, dtype=np.int64)
    pose_hi = np.full((P, maps.nze), -1, dtype=np.int64)
    lo_f = np.floor((rowmin[valid] - maps.x0) / cell)
    hi_f = np.floor((rowmax[valid] - maps.x0) / cell)
    if lo_f.size and (lo_f.min() < 0 or hi_f.max() >= maps.nxe):
        out_of_bounds = True
    pose_lo[pr[valid], rows[valid]] = np.clip(lo_f, 0, maps.nxe - 1).astype(np.int64)
    pose_hi[pr[valid], rows[valid]] = np.clip(hi_f, 0, maps.nxe - 1).astype(np.int64)
    lo = pose_lo.min(axis=0)
    hi = pose_hi.max(axis=0)
    return lo, hi, out_of_bounds, pose_lo, pose_hi


def _seen_before_entry(
    rc: np.ndarray,
    cc: np.ndarray,
    pose_lo: np.ndarray,
    pose_hi: np.ndarray,
    pose_s: np.ndarray,
    xs: np.ndarray,
    zs: np.ndarray,
    hs: np.ndarray,
    maps: SweepMaps,
    bev: BevGrid,
    cfg: GatePassConfig,
) -> np.ndarray:
    """For cells (rc, cc) not observed now: True where the camera has the
    cell in view (geometric FOV with fov_margin_deg, z_min_m..z_max_m) from a
    pose on the path at least reposition_see_ahead_m of travel before the
    footprint first touches it. The per-frame recheck then sees it in time.
    """
    if rc.size == 0:
        return np.zeros(0, dtype=bool)
    lo_c = pose_lo[:, rc]  # (P, C)
    hi_c = pose_hi[:, rc]
    touch = (lo_c <= cc[None, :]) & (cc[None, :] <= hi_c)
    # First swept pose touching the cell; a pose's sweep runs to the next
    # one, so this entry is never later than the true one.
    entry = np.argmax(touch, axis=0)
    s = _arclength(xs, zs)
    limit_s = pose_s[entry] - cfg.reposition_see_ahead_m
    # Viewpoints every ~0.1 m of path: fewer viewpoints can only see less.
    stride = max(1, int(round(0.1 / max(1e-6, cfg.reposition_sample_m))))
    vp = np.arange(0, xs.size, stride)
    xc = maps.x0 + (cc + 0.5) * maps.cell
    zc = maps.z0 + (rc + 0.5) * maps.cell
    dx = xc[None, :] - xs[vp, None]
    dz = zc[None, :] - zs[vp, None]
    c, sn = np.cos(hs[vp])[:, None], np.sin(hs[vp])[:, None]
    xr = dx * c - dz * sn
    zr = dx * sn + dz * c
    tl = math.tan(math.radians(max(0.0, bev.half_fov_left_deg - cfg.fov_margin_deg)))
    tr = math.tan(math.radians(max(0.0, bev.half_fov_right_deg - cfg.fov_margin_deg)))
    vis = (
        (zr >= bev.z_min_m + maps.cell)
        & (zr <= bev.z_min_m + bev.nz * maps.cell - maps.cell)
        & (xr >= -zr * tl)
        & (xr <= zr * tr)
        & (s[vp][:, None] <= limit_s[None, :])
    )
    seen = vis.any(axis=0)
    return seen


def _evaluate_sweep(
    lo: np.ndarray,
    hi: np.ndarray,
    out_of_bounds: bool,
    maps: SweepMaps,
    gate_z_m: float,
    swing_ctx: Optional[tuple] = None,
) -> SweepResult:
    """swing_ctx: (pose_lo, pose_hi, xs, zs, hs, bev, cfg) to measure the
    unobserved swing; None skips it (re-check on a later frame)."""
    rows = np.nonzero(hi >= lo)[0]
    if rows.size == 0:
        return SweepResult(False, 0, 0.0, 0, 0, 0.0, None, out_of_bounds)
    l, h = lo[rows], hi[rows]

    def count(cs: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        return cs[rows, b + 1] - cs[rows, a]

    occ = count(maps.cs_occ, l, h)
    n_occ = int(occ.sum())
    near = maps.z_centers[rows] <= gate_z_m
    unk = int(count(maps.cs_unk, l, h)[near].sum())
    fov = int(count(maps.cs_fov, l, h)[near].sum())
    unknown_frac = (unk / fov) if fov > 0 else 1.0

    swing = 0.0
    if swing_ctx is not None and n_occ == 0:
        pose_lo, pose_hi, pose_s, xs, zs, hs, bev, cfg = swing_ctx
        cols = np.arange(maps.nxe)[None, :]
        swept = (cols >= lo[:, None]) & (cols <= hi[:, None])
        exc_cells = np.where(cols < maps.env_lo, maps.env_lo - cols,
                             np.where(cols > maps.env_hi, cols - maps.env_hi, 0))
        cand = swept & (exc_cells > 0) & maps.unobs
        # Cells past the limit first: one of them blind fails the path at once.
        limit_cells = cfg.max_unobserved_swing_m / maps.cell + 1e-9
        for sel in (cand & (exc_cells > limit_cells), cand & (exc_cells <= limit_cells)):
            rc, cc = np.nonzero(sel)
            if rc.size == 0:
                continue
            seen = _seen_before_entry(rc, cc, pose_lo, pose_hi, pose_s, xs, zs, hs, maps, bev, cfg)
            blind = ~seen
            if np.any(blind):
                swing = max(swing, float(exc_cells[0, cc[blind]].max()) * maps.cell)
                break

    # Lateral clearance: gap to the nearest occupied cell in the same row.
    lc = l - maps.left_occ[rows, np.maximum(l - 1, 0)] - 1
    lc = np.where(l > 0, lc, 10 ** 6)
    rc_ = maps.right_occ[rows, np.minimum(h + 1, maps.nxe - 1)] - h - 1
    rc_ = np.where(h < maps.nxe - 1, rc_, 10 ** 6)
    gaps = np.minimum(lc, rc_)
    min_clear = float(gaps.min()) * maps.cell if gaps.size else None
    if min_clear is not None and min_clear > 10.0:
        min_clear = None
    return SweepResult(
        collision=n_occ > 0,
        occupied_cells=n_occ,
        unknown_frac=float(unknown_frac),
        unknown_cells=unk,
        fov_cells=fov,
        max_swing_m=swing,
        min_clearance_m=min_clear,
        out_of_bounds=out_of_bounds,
    )


def swept_rows(
    xs: np.ndarray,
    zs: np.ndarray,
    headings_rad: np.ndarray,
    cfg: GatePassConfig,
    maps: SweepMaps,
) -> tuple[np.ndarray, np.ndarray, bool, np.ndarray, np.ndarray, np.ndarray]:
    """Swept [lo, hi] columns per extended row of maps for a sampled path.

    Swept poses: every sample where the heading changes, and on straight
    runs every 0.5 m. Two rectangles and their corner chords cover a pure
    translation exactly, so the straight runs lose nothing. Returns
    (lo, hi, out_of_bounds, pose_lo, pose_hi, swept_pose_index).
    """
    xs = np.asarray(xs, float)
    zs = np.asarray(zs, float)
    hs = np.asarray(headings_rad, float)
    n = xs.size
    keep = np.zeros(n, dtype=bool)
    keep[0] = keep[-1] = True
    turning = np.abs(np.diff(hs)) > 1e-9
    keep[:-1] |= turning
    keep[1:] |= turning
    keep[:: max(1, int(round(0.5 / max(1e-6, cfg.reposition_sample_m))))] = True
    sel = np.nonzero(keep)[0]
    X, Z = footprint_corners(xs[sel], zs[sel], hs[sel], cfg)
    lo, hi, oob, plo, phi = _sweep_intervals(X, Z, maps)
    return lo, hi, oob, plo, phi, sel


def check_swept_path(
    bev: BevGrid,
    xs: np.ndarray,
    zs: np.ndarray,
    headings_rad: np.ndarray,
    cfg: GatePassConfig,
    gate_z_m: float,
    extra_blockers: Optional[np.ndarray] = None,
    check_swing: bool = True,
    maps: Optional[SweepMaps] = None,
) -> SweepResult:
    """Swept footprint of a sampled path against one BEV (robot frame)."""
    maps = maps or SweepMaps(bev, cfg, extra_blockers)
    xs = np.asarray(xs, float)
    zs = np.asarray(zs, float)
    hs = np.asarray(headings_rad, float)
    lo, hi, oob, plo, phi, sel = swept_rows(xs, zs, hs, cfg, maps)
    ctx = None
    if check_swing:
        ctx = (plo, phi, _arclength(xs, zs)[sel], xs, zs, hs, bev, cfg)
    return _evaluate_sweep(lo, hi, oob, maps, gate_z_m, swing_ctx=ctx)


# --------------------------------------------------------------------------
# Gap finding


def find_gate_gaps(
    bev: BevGrid,
    gate_z_m: float,
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
) -> list[tuple[float, float]]:
    """Passable runs (x_left, x_right) at the gate plane.

    A column passes when no cell in gate_z +/- reposition_gate_band_m is
    OCCUPIED and every cell of that band is in view and FREE.
    """
    cell = bev.cell_m
    lo = int(np.clip(math.floor((gate_z_m - cfg.reposition_gate_band_m - bev.z_min_m) / cell), 0, bev.nz - 1))
    hi = int(np.clip(math.floor((gate_z_m + cfg.reposition_gate_band_m - bev.z_min_m) / cell), 0, bev.nz - 1))
    occ = np.asarray(bev.occupied, dtype=bool)
    if extra_blockers is not None and np.shape(extra_blockers) == occ.shape:
        occ = occ | np.asarray(extra_blockers, dtype=bool)
    in_fov = bev.in_fov if bev.in_fov is not None else np.ones_like(occ)
    band_free = np.asarray(bev.cells)[lo : hi + 1] == int(BevCell.FREE)
    passable = (
        ~occ[lo : hi + 1].any(axis=0)
        & in_fov[lo : hi + 1].all(axis=0)
        & band_free.all(axis=0)
    )
    runs: list[tuple[float, float]] = []
    i, n = 0, passable.size
    while i < n:
        if not passable[i]:
            i += 1
            continue
        j = i
        while j < n and passable[j]:
            j += 1
        runs.append((bev.x_min_m + i * cell, bev.x_min_m + j * cell))
        i = j
    return runs


def choose_target(
    runs: list[tuple[float, float]], gate_z_m: float, cfg: GatePassConfig
) -> tuple[Optional[GateTarget], Optional[GateTarget]]:
    """(target, widest): the run nearest x = 0 wide enough for the
    footprint, and the widest run (for a narrow_gap report)."""
    need = 2.0 * footprint_half_width_m(cfg)
    best: Optional[GateTarget] = None
    widest: Optional[GateTarget] = None
    for a, b in runs:
        t = GateTarget(0.5 * (a + b), float(gate_z_m), b - a)
        if widest is None or t.clear_width_m > widest.clear_width_m:
            widest = t
        if t.clear_width_m + 1e-9 >= need:
            if best is None or abs(t.center_x_m) < abs(best.center_x_m):
                best = t
    return best, widest


# --------------------------------------------------------------------------
# Path families. Both start at (0, 0, 0), end on x = x_t with heading 0 and
# run straight on to z_end (the passage through the gate).
#   quintic:  straight lead-in, then x(z) = x_t * quintic((z - lead) / L):
#             C2, zero curvature at both ends of the shift.
#   dual_arc: straight lead-in, an arc of radius R to heading phi, a straight
#             diagonal, the mirror arc back to heading 0. The body runs along
#             the camera's line of sight on the diagonal, so the ground the
#             rear swings over on the second arc has been in view first.


def _quintic(u: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    u = np.clip(u, 0.0, 1.0)
    s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    ds = 30.0 * u * u * (1.0 - u) ** 2
    dds = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)
    return s, ds, dds


def s_curve_samples(
    x_t: float, z_lead: float, shift_len: float, z_end: float, step_m: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Quintic family: (x, z, heading_rad, curvature) every step_m of z."""
    n = max(2, int(math.ceil(z_end / step_m)) + 1)
    z = np.linspace(0.0, z_end, n)
    L = max(1e-6, shift_len)
    u = (z - z_lead) / L
    s, ds, dds = _quintic(u)
    inside = (u > 0.0) & (u < 1.0)
    x = x_t * s
    dx = np.where(inside, x_t * ds / L, 0.0)
    ddx = np.where(inside, x_t * dds / (L * L), 0.0)
    heading = np.arctan(dx)
    kappa = ddx / (1.0 + dx * dx) ** 1.5
    return x, z, heading, kappa


def dual_arc_geometry(x_t: float, phi_rad: float, radius_m: float) -> Optional[tuple[float, float]]:
    """(diagonal length D, forward length F) of the dual-arc shift, or None
    when the two arcs alone already overshoot |x_t|."""
    a = abs(x_t)
    if phi_rad <= 1e-6 or radius_m <= 1e-6:
        return None
    turn = 2.0 * radius_m * (1.0 - math.cos(phi_rad))
    if turn > a + 1e-9:
        return None
    d = (a - turn) / math.sin(phi_rad)
    f = 2.0 * radius_m * math.sin(phi_rad) + d * math.cos(phi_rad)
    return d, f


def dual_arc_samples(
    x_t: float, z_lead: float, phi_rad: float, radius_m: float, z_end: float, step_m: float
) -> Optional[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """Dual-arc family: (x, z, heading_rad, curvature) every step_m of arc."""
    geo = dual_arc_geometry(x_t, phi_rad, radius_m)
    if geo is None:
        return None
    d, f = geo
    rest = z_end - (z_lead + f)
    if rest < -1e-9:
        return None
    sgn = 1.0 if x_t >= 0.0 else -1.0
    k = sgn / radius_m
    arc = radius_m * phi_rad
    segs = [(z_lead, 0.0), (arc, k), (d, 0.0), (arc, -k), (max(0.0, rest), 0.0)]
    total = sum(L for L, _ in segs)
    n = max(2, int(math.ceil(total / step_m)) + 1)
    s = np.linspace(0.0, total, n)
    x = np.zeros(n)
    z = np.zeros(n)
    th = np.zeros(n)
    kap = np.zeros(n)
    # Start state of each segment, then each sample in exactly one segment.
    starts = []
    x0 = z0 = t0 = s0 = 0.0
    for L, kk in segs:
        starts.append((s0, x0, z0, t0, kk))
        if abs(kk) < 1e-12:
            x0, z0 = x0 + L * math.sin(t0), z0 + L * math.cos(t0)
        else:
            t1 = t0 + kk * L
            x0, z0 = x0 + (math.cos(t0) - math.cos(t1)) / kk, z0 + (math.sin(t1) - math.sin(t0)) / kk
            t0 = t1
        s0 += L
    bounds = np.array([st[0] for st in starts])
    seg_of = np.clip(np.searchsorted(bounds, s, side="right") - 1, 0, len(segs) - 1)
    for i, (sa, xa, za, ta, kk) in enumerate(starts):
        m = seg_of == i
        if not np.any(m):
            continue
        u = s[m] - sa
        if abs(kk) < 1e-12:
            th[m] = ta
            x[m] = xa + u * math.sin(ta)
            z[m] = za + u * math.cos(ta)
        else:
            t = ta + kk * u
            th[m] = t
            x[m] = xa + (math.cos(ta) - np.cos(t)) / kk
            z[m] = za + (np.sin(t) - math.sin(ta)) / kk
            kap[m] = kk
    return x, z, th, kap


def _arclength(x: np.ndarray, z: np.ndarray) -> np.ndarray:
    seg = np.hypot(np.diff(x), np.diff(z))
    return np.concatenate(([0.0], np.cumsum(seg)))


@dataclass
class _Candidate:
    family: str
    z_lead: float
    shift_len: float  # forward length of the lateral shift
    xs: np.ndarray
    zs: np.ndarray
    hs: np.ndarray
    ks: np.ndarray
    s_m: np.ndarray
    bend: float
    geo_cost: float


def _candidates(
    x_t: float, z_end: float, z_stage_max: float, cfg: GatePassConfig
) -> list[_Candidate]:
    """Every path of both families that meets the curvature, heading and
    runway limits, cheapest geometry first."""
    out: list[_Candidate] = []
    kmax = cfg.max_curvature_inv_m
    hmax = math.radians(cfg.max_path_heading_deg)
    step = cfg.reposition_sample_m
    leads = np.arange(0.0, cfg.reposition_max_lead_m + 1e-9, cfg.reposition_lead_step_m)

    def add(family: str, z_lead: float, shift: float, arrays) -> None:
        xs, zs, hs, ks = arrays
        if ks.size and float(np.abs(ks).max()) > kmax + 1e-9:
            return
        if hs.size and float(np.abs(hs).max()) > hmax + 1e-9:
            return
        s_m = _arclength(xs, zs)
        bend = float(np.sum(ks[:-1] ** 2 * np.diff(s_m)))
        cost = float(s_m[-1]) + cfg.reposition_bend_weight * bend
        out.append(_Candidate(family, float(z_lead), float(shift), xs, zs, hs, ks, s_m, bend, cost))

    for z_lead in leads:
        L = z_stage_max - z_lead
        while L >= cfg.reposition_min_shift_m - 1e-9:
            # Analytic bounds: |x'| <= 1.875 |x_t| / L, |x''| <= 5.7735 |x_t| / L^2.
            if math.atan(1.875 * abs(x_t) / L) <= hmax + 1e-9:
                add("quintic", z_lead, L, s_curve_samples(x_t, float(z_lead), float(L), z_end, step))
            L -= cfg.reposition_shift_step_m
        r_min = 1.0 / kmax
        for r_mult in cfg.reposition_arc_radius_mults:
            radius = r_min * r_mult
            phi = math.radians(cfg.reposition_arc_phi_step_deg)
            while phi <= hmax + 1e-9:
                geo = dual_arc_geometry(x_t, phi, radius)
                if geo is not None and z_lead + geo[1] <= z_stage_max + 1e-9:
                    arrays = dual_arc_samples(x_t, float(z_lead), phi, radius, z_end, step)
                    if arrays is not None:
                        add("dual_arc", z_lead, geo[1], arrays)
                phi += math.radians(cfg.reposition_arc_phi_step_deg)
    out.sort(key=lambda c: c.geo_cost)
    return out


def plan_gate_alignment(
    bev: BevGrid,
    target: GateTarget,
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
) -> RepositionPlan:
    """STRAIGHT_OK, REPOSITION_PLAN or NO_GO for one gap and one BEV.

    Candidates are swept cheapest geometry first; the search stops after
    reposition_enough_passing collision-free ones or reposition_max_evals
    sweeps (bounded time). Of those that pass, the lowest of length +
    bend_weight * integral(kappa^2) - clearance_weight * clearance +
    swing_weight * swing wins.
    """
    if target is None or not _finite(target.center_x_m, target.gate_z_m, target.clear_width_m):
        return _no_go("no_target", target)
    gate_z = float(target.gate_z_m)
    x_t = float(target.center_x_m)
    if gate_z <= bev.z_min_m or gate_z >= bev.z_min_m + bev.nz * bev.cell_m:
        return _no_go("no_gate_plane", target)
    if target.clear_width_m + 1e-9 < 2.0 * footprint_half_width_m(cfg):
        return _no_go("narrow_gap", target)

    maps = SweepMaps(bev, cfg, extra_blockers)
    z_grid_max = bev.z_min_m + bev.nz * bev.cell_m - bev.cell_m
    z_end = min(gate_z + cfg.camera_to_rear_m + cfg.clear_past_m, z_grid_max - cfg.reposition_end_margin_m)
    step = cfg.reposition_sample_m
    failures: dict[str, int] = {}

    def note(reason: str) -> None:
        failures[reason] = failures.get(reason, 0) + 1

    checked = 0
    if abs(x_t) <= cfg.straight_x_tol_m:
        n = max(2, int(math.ceil(z_end / step)) + 1)
        zs = np.linspace(0.0, z_end, n)
        xs = np.zeros_like(zs)
        hs = np.zeros_like(zs)
        res = check_swept_path(bev, xs, zs, hs, cfg, gate_z, maps=maps)
        checked += 1
        fail = res.failure(cfg)
        if fail is None:
            return RepositionPlan(
                verdict=RepositionVerdict.STRAIGHT_OK,
                reason="ok",
                target=target,
                lateral_m=x_t,
                xs=xs, zs=zs, headings_rad=hs, s_m=zs.copy(),
                stage_s_m=0.0, z_stage_m=0.0, z_lead_m=0.0, shift_len_m=0.0, z_end_m=z_end,
                family="straight",
                min_clearance_m=res.min_clearance_m,
                unknown_frac=res.unknown_frac, max_swing_m=res.max_swing_m,
                candidates_checked=checked,
            )
        note(fail)

    z_stage_max = gate_z - cfg.stage_standoff_m
    if z_stage_max + 1e-9 < cfg.min_stage_z_m:
        return _no_go("insufficient_runway", target, candidates_checked=checked,
                      failures=tuple(failures.items()))

    cands = _candidates(x_t, z_end, z_stage_max, cfg)
    if not cands:
        return _no_go("excess_offset", target, candidates_checked=checked,
                      failures=tuple(failures.items()))
    best: Optional[tuple[float, _Candidate, SweepResult]] = None
    passing = 0
    for cand in cands[: max(1, int(cfg.reposition_max_evals))]:
        res = check_swept_path(bev, cand.xs, cand.zs, cand.hs, cfg, gate_z, maps=maps)
        checked += 1
        fail = res.failure(cfg)
        if fail is not None:
            note(fail)
            continue
        passing += 1
        clear = res.min_clearance_m if res.min_clearance_m is not None else cfg.reposition_clearance_cap_m
        clear = min(clear, cfg.reposition_clearance_cap_m)
        cost = (
            cand.geo_cost
            - cfg.reposition_clearance_weight * clear
            + cfg.reposition_swing_weight * res.max_swing_m
        )
        if best is None or cost < best[0] - 1e-12:
            best = (cost, cand, res)
        if passing >= int(cfg.reposition_enough_passing):
            break
    if best is None:
        reason = "swept_collision"
        for r in ("swept_collision", "unobserved_swing", "unknown_corridor"):
            if failures.get(r):
                reason = r
                break
        return _no_go(reason, target, candidates_checked=checked, failures=tuple(failures.items()))

    _, c, res = best
    z_stage = max(c.z_lead + c.shift_len, cfg.min_stage_z_m)
    stage_idx = min(int(np.searchsorted(c.zs, z_stage - 1e-9)), c.zs.size - 1)
    return RepositionPlan(
        verdict=RepositionVerdict.REPOSITION_PLAN,
        reason="ok",
        target=target,
        lateral_m=x_t,
        xs=c.xs, zs=c.zs, headings_rad=c.hs, s_m=c.s_m,
        stage_s_m=float(c.s_m[stage_idx]),
        z_stage_m=z_stage, z_lead_m=c.z_lead, shift_len_m=c.shift_len, z_end_m=z_end,
        family=c.family,
        max_curvature_inv_m=float(np.abs(c.ks).max()) if c.ks.size else 0.0,
        max_heading_deg=float(np.degrees(np.abs(c.hs).max())),
        min_clearance_m=res.min_clearance_m,
        unknown_frac=res.unknown_frac,
        max_swing_m=res.max_swing_m,
        candidates_checked=checked,
        failures=tuple(failures.items()),
    )


def plan_from_analysis(
    bev: BevGrid,
    analysis: Optional[GateAnalysis],
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
) -> RepositionPlan:
    """Pick the gap at the analysed gate plane and plan to it."""
    if analysis is None:
        return _no_go("no_analysis", None)
    if analysis.blocked_reason in ("low_valid", "tilt", "ground_mismatch"):
        return _no_go(analysis.blocked_reason, None)
    if analysis.gate_z_m is None or not _finite(analysis.gate_z_m):
        return _no_go("no_gate_plane", None)
    gate_z = float(analysis.gate_z_m)
    runs = find_gate_gaps(bev, gate_z, cfg, extra_blockers)
    target, widest = choose_target(runs, gate_z, cfg)
    if target is None:
        return _no_go("narrow_gap", widest)
    return plan_gate_alignment(bev, target, cfg, extra_blockers)


# --------------------------------------------------------------------------
# Re-check on a later frame and path tracking


def _to_robot_frame(
    xs: np.ndarray, zs: np.ndarray, hs: np.ndarray, px: float, pz: float, ph: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    dx = xs - px
    dz = zs - pz
    c, s = math.cos(ph), math.sin(ph)
    return dx * c - dz * s, dx * s + dz * c, hs - ph


def recheck_plan(
    bev: BevGrid,
    plan: RepositionPlan,
    pose_x: float,
    pose_z: float,
    pose_heading_rad: float,
    progress_m: float,
    cfg: GatePassConfig,
    extra_blockers: Optional[np.ndarray] = None,
) -> Optional[str]:
    """Abort reason for the rest of the plan against a fresh BEV, else None.

    The BEV is in the robot frame at the given odometry pose (plan frame).
    Checks OCCUPIED cells and UNKNOWN-in-view cells up to the gate plane on
    the remaining swept area. The unobserved swing was accepted at planning.
    """
    if not plan.drivable:
        return "no_plan"
    if not _finite(pose_x, pose_z, pose_heading_rad, progress_m):
        return "pose_invalid"
    i0 = int(np.searchsorted(plan.s_m, max(0.0, float(progress_m))))
    i0 = max(0, min(i0, plan.xs.size - 2))
    xr, zr, hr = _to_robot_frame(
        plan.xs[i0:], plan.zs[i0:], plan.headings_rad[i0:], pose_x, pose_z, pose_heading_rad
    )
    gate_z = plan.target.gate_z_m if plan.target is not None else float("inf")
    gx, gz, _ = _to_robot_frame(
        np.array([plan.target.center_x_m if plan.target else 0.0]), np.array([gate_z]),
        np.zeros(1), pose_x, pose_z, pose_heading_rad,
    )
    res = check_swept_path(bev, xr, zr, hr, cfg, float(gz[0]), extra_blockers, check_swing=False)
    if res.collision:
        return "blocked"
    if res.fov_cells > 0 and res.unknown_frac > cfg.max_unknown_frac + 1e-12:
        return "unknown_corridor"
    return None


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compute_reposition_command(
    pose_x: float,
    pose_z: float,
    pose_heading_rad: float,
    plan: RepositionPlan,
    cfg: GatePassConfig,
) -> RepositionCommand:
    """Pure pursuit on the plan, in the plan frame (odometry + IMU heading).

    forward_norm / turn_norm are on the controller's normalised scale
    (creep_v_cmd = commit_speed_mps; turn 1.0 = reposition_yaw_dps_per_norm).
    Speed <= reposition_speed_mps, yaw rate <= reposition_max_yaw_rate_dps,
    never reverse. Abort on cross-track or heading error, a bad pose, or no
    plan. reached_stage: past the stage point, on the gate centreline within
    align_x_tol_m and align_heading_tol_deg; the output is then zero and the
    caller hands over to the straight passage.
    """
    stop = RepositionCommand(0.0, 0.0, 0.0, False, None)
    if not plan.drivable:
        return stop._replace(abort_reason="no_plan")
    if not _finite(pose_x, pose_z, pose_heading_rad):
        return stop._replace(abort_reason="pose_invalid")
    xs, zs, hs, s_m = plan.xs, plan.zs, plan.headings_rad, plan.s_m
    d2 = (xs - pose_x) ** 2 + (zs - pose_z) ** 2
    i = int(np.argmin(d2))
    progress = float(s_m[i])
    # Signed cross-track: + = right of the path.
    ph = float(hs[i])
    cte = (pose_x - xs[i]) * math.cos(ph) - (pose_z - zs[i]) * math.sin(ph)
    herr = _wrap(pose_heading_rad - ph)
    if abs(cte) > cfg.reposition_max_cross_track_m:
        return stop._replace(progress_m=progress, abort_reason="cross_track")
    if abs(math.degrees(herr)) > cfg.reposition_max_heading_error_deg:
        return stop._replace(progress_m=progress, abort_reason="heading_error")

    tx = plan.target.center_x_m if plan.target is not None else float(xs[-1])
    if progress >= plan.stage_s_m - cfg.reposition_stage_tol_m:
        aligned = (
            abs(pose_x - tx) <= cfg.align_x_tol_m
            and abs(math.degrees(_wrap(pose_heading_rad))) <= cfg.align_heading_tol_deg
        )
        if aligned:
            return RepositionCommand(0.0, 0.0, progress, True, None)
        if progress > plan.stage_s_m + cfg.reposition_stage_overrun_m:
            return stop._replace(progress_m=progress, abort_reason="not_aligned_at_stage")

    # Look-ahead point; past the end, extend along the final heading.
    s_look = progress + cfg.reposition_lookahead_m
    if s_look <= s_m[-1]:
        lx = float(np.interp(s_look, s_m, xs))
        lz = float(np.interp(s_look, s_m, zs))
    else:
        extra = s_look - float(s_m[-1])
        lx = float(xs[-1]) + extra * math.sin(float(hs[-1]))
        lz = float(zs[-1]) + extra * math.cos(float(hs[-1]))
    dx, dz = lx - pose_x, lz - pose_z
    c, s = math.cos(pose_heading_rad), math.sin(pose_heading_rad)
    xr = dx * c - dz * s
    zr = dx * s + dz * c
    ld = math.hypot(xr, zr)
    if ld < 1e-6:
        return stop._replace(progress_m=progress)
    alpha = math.atan2(xr, zr)
    kappa = 2.0 * math.sin(alpha) / ld
    v_max = min(cfg.reposition_speed_mps, 0.25)
    w_max = math.radians(cfg.reposition_max_yaw_rate_dps)
    v = v_max
    if abs(kappa) > 1e-9:
        v = min(v, w_max / abs(kappa))
    # A look-ahead point behind the robot: turn only.
    if zr <= 0.0:
        v = 0.0
    w = v * kappa if v > 0.0 else math.copysign(w_max, alpha)
    w = max(-w_max, min(w_max, w))
    mps_per_norm = cfg.commit_speed_mps / cfg.creep_v_cmd
    forward = max(0.0, v / mps_per_norm)
    turn = math.degrees(w) / cfg.reposition_yaw_dps_per_norm
    turn = max(-cfg.pivot_yaw_max, min(cfg.pivot_yaw_max, turn))
    if not (math.isfinite(forward) and math.isfinite(turn)):
        return stop._replace(progress_m=progress, abort_reason="pose_invalid")
    return RepositionCommand(float(forward), float(turn), progress, False, None)
