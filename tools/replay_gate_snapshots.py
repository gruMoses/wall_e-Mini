#!/usr/bin/env python3
"""Offline replay of gate-pass BEV analysis over depth snapshots.

stdlib + numpy only. No hardware, no config, no depthai.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from pi_app.control.gate_pass import (  # noqa: E402
    BevCell,
    CameraPose,
    GatePassConfig,
    GateVerdict,
    analyze_gate_bev,
    backproject_chassis,
    build_bev,
    camera_pose_from_gravity,
    camera_pose_with_pitch_deg,
)


def _coerce(value: str):
    low = value.lower()
    if low in ("true", "false"):
        return low == "true"
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value


def _load_npz(path: Path) -> tuple[np.ndarray, dict]:
    data = np.load(path, allow_pickle=False)
    depth = np.asarray(data["depth"])
    raw = data["meta"]
    if raw.shape == ():
        meta_s = raw.item()
        if isinstance(meta_s, bytes):
            meta_s = meta_s.decode("utf-8")
        meta = json.loads(meta_s)
    else:
        meta = json.loads(bytes(raw).decode("utf-8"))
    return depth, meta


def _pose_from_meta(meta: dict, cfg: GatePassConfig, pitch_deg: float) -> CameraPose:
    if abs(float(pitch_deg)) > 1e-12:
        return camera_pose_with_pitch_deg(pitch_deg, cfg)
    accel = meta.get("accel_mss")
    if accel is not None:
        return camera_pose_from_gravity(accel, cfg)
    return CameraPose(
        height_m=float(cfg.camera_height_m),
        down_cam=(0.0, 1.0, 0.0),
        source="fallback",
        tilt_deg=0.0,
    )


def _ascii_map(bev, x_lo: float = -2.0, x_hi: float = 2.0, step: float = 0.10) -> str:
    """Compact top-down BEV: # OCCUPIED, . FREE, ? UNKNOWN."""
    chars = {int(BevCell.OCCUPIED): "#", int(BevCell.FREE): ".", int(BevCell.UNKNOWN): "?"}
    nz, nx = bev.nz, bev.nx
    cols = int(round((x_hi - x_lo) / step))
    rows = int(round((bev.z_min_m + nz * bev.cell_m - bev.z_min_m) / step))
    lines = [f"  x {x_lo:+.1f} m .. {x_hi:+.1f} m  (near is top, +z down the page)"]
    for r in range(rows):
        z0 = bev.z_min_m + r * step
        z1 = z0 + step
        iz0 = int(np.clip(int((z0 - bev.z_min_m) / bev.cell_m), 0, nz - 1))
        iz1 = int(np.clip(int((z1 - bev.z_min_m) / bev.cell_m), 1, nz))
        row_chars = []
        for c in range(cols):
            x0 = x_lo + c * step
            x1 = x0 + step
            ix0 = int(np.clip(int((x0 - bev.x_min_m) / bev.cell_m), 0, nx - 1))
            ix1 = int(np.clip(int((x1 - bev.x_min_m) / bev.cell_m), 1, nx))
            block = bev.cells[iz0:iz1, ix0:ix1]
            if block.size == 0:
                row_chars.append(" ")
                continue
            if np.any(block == int(BevCell.OCCUPIED)):
                row_chars.append("#")
            elif np.any(block == int(BevCell.FREE)):
                row_chars.append(".")
            else:
                row_chars.append("?")
        z_mid = 0.5 * (z0 + z1)
        lines.append(f"{z_mid:4.1f} |" + "".join(row_chars) + "|")
    return "\n".join(lines)


def _opening_bounds(analysis, cfg: GatePassConfig) -> tuple[float, float, float, float]:
    """x0, x1, z0, z1 of a 1.25 m rectangle over the opening."""
    half = 0.5 * cfg.min_clear_width_m
    if analysis.center_x_m is not None:
        cx = float(analysis.center_x_m)
    else:
        cx = 0.0
    if analysis.x_left_m is not None and analysis.x_right_m is not None:
        # Prefer the reported lane, padded to min_clear if narrower.
        mid = 0.5 * (analysis.x_left_m + analysis.x_right_m)
        cx = mid
    x0, x1 = cx - half, cx + half
    z_gate = float(analysis.gate_z_m) if analysis.gate_z_m is not None else 3.0
    # Cover the analyzer's gate-plane band (z_gate +/- 0.4) plus one cell of
    # rounding so a stereo hole actually removes direct evidence.
    return x0, x1, z_gate - 0.55, z_gate + 0.55


def _punch(
    depth: np.ndarray,
    intrinsics,
    pose: CameraPose,
    cfg: GatePassConfig,
    analysis,
    mode: str,
) -> np.ndarray:
    x0, x1, z0, z1 = _opening_bounds(analysis, cfg)
    x, _h, zf, valid = backproject_chassis(depth, intrinsics, pose, cfg)
    punched = np.array(depth, copy=True)
    mask = valid & (x >= x0) & (x < x1) & (zf >= z0) & (zf < z1)
    if mode == "zero":
        punched[mask] = 0
    else:
        punched[mask] = 200  # < 0.35 m
    return punched


def _run_one(depth, intrinsics, pose, cfg) -> tuple:
    t0 = time.perf_counter()
    bev = build_bev(depth, intrinsics, pose, cfg)
    t1 = time.perf_counter()
    analysis = analyze_gate_bev(bev, cfg)
    t2 = time.perf_counter()
    return bev, analysis, (t1 - t0) * 1000.0, (t2 - t1) * 1000.0


def _print_result(path: Path, bev, analysis, build_ms: float, analyze_ms: float, ascii_map: bool) -> None:
    occ = int(bev.occupied.sum())
    print(f"== {path.name} ==")
    print(
        f"  verdict={analysis.status.value} reason={analysis.blocked_reason} "
        f"clear_width_m={analysis.clear_width_m:.2f} "
        f"center_x_m={analysis.center_x_m if analysis.center_x_m is not None else float('nan'):.2f} "
        f"gate_z_m={analysis.gate_z_m if analysis.gate_z_m is not None else float('nan'):.2f} "
        f"lane_valid_frac={analysis.lane_valid_frac if analysis.lane_valid_frac is not None else float('nan'):.2f}"
    )
    print(
        f"  valid_frac={bev.valid_frac:.3f} ground_fit_frac={bev.ground_fit_frac:.3f} "
        f"pose={bev.pose.source} tilt_deg={bev.pose.tilt_deg:.2f} occupied_cells={occ} "
        f"barrier_score={analysis.barrier_score} look_ahead_z_m="
        f"{analysis.look_ahead_z_m if analysis.look_ahead_z_m is not None else float('nan'):.2f}"
    )
    runs = ", ".join(f"[{a:.2f},{b:.2f}]" for a, b in analysis.free_runs) or "(none)"
    print(f"  free_runs={runs}")
    print(f"  timing_ms build={build_ms:.2f} analyze={analyze_ms:.2f} total={build_ms + analyze_ms:.2f}")
    if ascii_map:
        print(_ascii_map(bev))


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("files", nargs="+", type=Path)
    p.add_argument("--expect", nargs="*", default=None, help="closed|partial|open per file")
    p.add_argument("--max-height-m", type=float, default=None)
    p.add_argument("--pitch-deg", type=float, default=0.0)
    p.add_argument("--dropout", type=float, default=0.0, help="fraction of valid pixels zeroed")
    p.add_argument("--seeds", type=int, default=20)
    p.add_argument("--stress-holes", action="store_true")
    p.add_argument("--ascii", action="store_true", default=True)
    p.add_argument("--no-ascii", action="store_false", dest="ascii")
    p.add_argument("--bench", type=int, default=0)
    p.add_argument("--set", dest="overrides", action="append", default=[])
    p.add_argument("--json", action="store_true")
    args = p.parse_args(argv)

    cfg_kwargs = {}
    for item in args.overrides:
        if "=" not in item:
            print(f"bad --set {item!r}", file=sys.stderr)
            return 2
        k, v = item.split("=", 1)
        cfg_kwargs[k] = _coerce(v)
    if args.max_height_m is not None:
        cfg_kwargs["obstacle_max_height_m"] = float(args.max_height_m)
    cfg = GatePassConfig(**cfg_kwargs)

    expect = None
    if args.expect:
        if len(args.expect) != len(args.files):
            print("--expect needs one label per file", file=sys.stderr)
            return 2
        expect = [s.strip().upper() for s in args.expect]

    rc = 0
    for i, path in enumerate(args.files):
        depth, meta = _load_npz(path)
        intrinsics = tuple(meta["intrinsics"])
        pose = _pose_from_meta(meta, cfg, args.pitch_deg)
        bev, analysis, build_ms, analyze_ms = _run_one(depth, intrinsics, pose, cfg)
        bench_line = None
        if args.bench > 0:
            samples = []
            for _ in range(args.bench):
                _, _, bms, ams = _run_one(depth, intrinsics, pose, cfg)
                samples.append(bms + ams)
            arr = np.asarray(samples)
            bench_line = (
                f"  bench N={args.bench} median={float(np.median(arr)):.2f} ms "
                f"p95={float(np.percentile(arr, 95)):.2f} ms"
            )
        if args.json:
            rec = {
                "file": str(path),
                "verdict": analysis.status.value,
                "blocked_reason": analysis.blocked_reason,
                "clear_width_m": analysis.clear_width_m,
                "center_x_m": analysis.center_x_m,
                "gate_z_m": analysis.gate_z_m,
                "lane_valid_frac": analysis.lane_valid_frac,
                "valid_frac": bev.valid_frac,
                "ground_fit_frac": bev.ground_fit_frac,
                "build_ms": build_ms,
                "analyze_ms": analyze_ms,
            }
            print(json.dumps(rec))
        else:
            _print_result(path, bev, analysis, build_ms, analyze_ms, args.ascii)
        if bench_line is not None:
            print(bench_line)
        if expect is not None and analysis.status.value != expect[i]:
            print(f"EXPECT FAIL {path.name}: got {analysis.status.value} want {expect[i]}", file=sys.stderr)
            rc = 1

        if args.dropout > 0.0:
            # Pass: each seed keeps the verdict, or fails closed to UNKNOWN
            # "low_valid" (min_valid_frac 0.40 is kept on purpose; a 43 % valid
            # frame cannot lose 15 % and stay above it). Any other change fails.
            valid = (depth >= cfg.depth_min_mm) & (depth <= cfg.depth_max_mm)
            widths = []
            changed = False
            fail_closed = 0
            for seed in range(args.seeds):
                rng = np.random.RandomState(seed)
                punched = np.array(depth, copy=True)
                idx = np.flatnonzero(valid)
                n_drop = int(round(args.dropout * idx.size))
                if n_drop > 0:
                    drop = rng.choice(idx, size=n_drop, replace=False)
                    punched.ravel()[drop] = 0
                _bev, a2, _, _ = _run_one(punched, intrinsics, pose, cfg)
                widths.append(a2.clear_width_m)
                if a2.status is analysis.status:
                    continue
                if a2.status is GateVerdict.UNKNOWN and a2.blocked_reason == "low_valid":
                    fail_closed += 1
                else:
                    changed = True
            print(
                f"  dropout p={args.dropout} seeds={args.seeds} "
                f"width min={min(widths):.2f} max={max(widths):.2f} "
                f"fail_closed_low_valid={fail_closed} verdict_changed={changed}"
            )
            if changed:
                rc = 1

        if args.stress_holes:
            for mode, label in (("zero", "zeroed 1.25 m rectangle"), ("near", "<0.35 m rectangle")):
                punched = _punch(depth, intrinsics, pose, cfg, analysis, mode)
                _bev, a2, bms, ams = _run_one(punched, intrinsics, pose, cfg)
                print(
                    f"  stress-holes {label}: verdict={a2.status.value} "
                    f"reason={a2.blocked_reason} clear_width_m={a2.clear_width_m:.2f} "
                    f"lane_valid_frac="
                    f"{a2.lane_valid_frac if a2.lane_valid_frac is not None else float('nan'):.2f}"
                )
                if a2.status is GateVerdict.OPEN:
                    print(f"STRESS FAIL {path.name} {label} yielded OPEN", file=sys.stderr)
                    rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())
