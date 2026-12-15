"""Gate pass SURVEY -> AIM -> COMMIT (2026-12-13, replaces ALIGNING).

One test group per Grok Build safety condition, the 15:57 dual-opening
jitter, the 7 real snapshots in docs/data/gate_snapshots/, and a closed loop
on rendered frames (survey, pivot, re-survey, commit, complete).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from pi_app.control.gate_pass import (
    CameraPose,
    GateAnalysis,
    GatePassConfig,
    GatePassController,
    GatePassRequest,
    GatePassState,
    GateVerdict,
    StopTierDet,
    SurveyFrame,
    analyze_gate_bev,
    build_bev,
    camera_pose_from_gravity,
    evaluate_survey,
    rotate_opening,
    survey_side_margin_m,
)
from pi_app.tests.test_gate_pass import K, _bev, _closed_a, _inp, _level_pose, _open_a, render_scene

DT = 1.0 / 15.0
SNAPS = Path(__file__).resolve().parents[2] / "docs" / "data" / "gate_snapshots"
DRIVE_STATES = (GatePassState.SURVEY, GatePassState.AIM, GatePassState.COMMITTING)


# ---------------------------------------------------------------- helpers


def _a(center=0.0, z=2.8, width=2.6, rail=0, **kw) -> GateAnalysis:
    """OPEN lane, wide enough for the survey margin, RGB checked (rail=None: no RGB)."""
    return _open_a(center=center, gate_z=z, width=width, rail_count=rail, **kw)


def _lr(x_left, x_right, z=2.8, rail=0) -> GateAnalysis:
    w = x_right - x_left
    return _a(center=0.5 * (x_left + x_right), z=z, width=w, rail=rail)


def _partial(z=2.8) -> GateAnalysis:
    return GateAnalysis(
        status=GateVerdict.PARTIAL, blocked_reason="too_narrow", gate_z_m=z, barrier_score=40,
        barrier_x_min_m=-2.0, barrier_x_max_m=2.0, clear_width_m=0.6, x_left_m=-0.3, x_right_m=0.3,
        center_x_m=0.0, bearing_deg=0.0, free_runs=((-0.3, 0.3),), look_ahead_z_m=z + 2.0,
        lane_valid_frac=0.5,
    )


def _quality(reason: str) -> GateAnalysis:
    return GateAnalysis(
        status=GateVerdict.UNKNOWN, blocked_reason=reason, gate_z_m=None, barrier_score=0,
        barrier_x_min_m=None, barrier_x_max_m=None, clear_width_m=0.0, x_left_m=None,
        x_right_m=None, center_x_m=None, bearing_deg=None, free_runs=(), look_ahead_z_m=None,
        lane_valid_frac=None,
    )


def _frames(analyses, t0=0.0) -> list[SurveyFrame]:
    return [SurveyFrame.from_analysis(t0 + i * DT, a) for i, a in enumerate(analyses)]


def _to_survey(cfg=None, first=None) -> tuple[GatePassController, float]:
    """ALREADY OPEN, steady OPEN frames, GO: the first SURVEY tick."""
    cfg = cfg or GatePassConfig()
    first = first or _a()
    ctl = GatePassController(cfg)
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=first, frame_ts=t - 0.02))
    n = max(cfg.open_polls, int(math.ceil(cfg.person_clear_s / 0.07)) + 2)
    for _ in range(n):
        t += 0.07
        ctl.update(_inp(now=t, analysis=first, frame_ts=t - 0.02))
    t += 0.07
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=first, frame_ts=t - 0.02))
    assert out.state is GatePassState.SURVEY and out.enter_gate_pass_mode, (out.state, out.status)
    return ctl, t + DT


def _run_survey(ctl, t, frame_fn, heading=0.0, max_ticks=60, **kw):
    """15 fps frames until the state leaves SURVEY. Returns (out, t, outs)."""
    outs = []
    out = None
    for i in range(max_ticks):
        out = ctl.update(_inp(now=t, analysis=frame_fn(i), frame_ts=t - 0.02, heading_deg=heading, **kw))
        outs.append(out)
        t += DT
        if out.state is not GatePassState.SURVEY:
            break
    return out, t, outs


def _parked(outs) -> bool:
    return all(o.v_cmd == 0.0 and o.yaw_cmd == 0.0 and o.target_heading_deg is None for o in outs)


def _to_commit(cfg=None, a=None) -> tuple[GatePassController, float]:
    ctl, t = _to_survey(cfg, first=a)
    out, t, _ = _run_survey(ctl, t, lambda i: a or _a())
    assert out.state is GatePassState.COMMITTING, (out.state, out.exit_reason, out.status.get("exit_detail"))
    return ctl, t


def _commit_tick(ctl, t, a=None, **kw):
    base = dict(now=t, analysis=a or _a(), frame_ts=t - 0.02, left_mps=0.39, right_mps=0.39,
                commanded_mps=0.39, heading_deg=0.0)
    base.update(kw)
    return ctl.update(_inp(**base))


# ---------------------------------------------------------------- 1. geometry margin (Grok 1)


def test_margin_formula_and_minimum_widths():
    cfg = GatePassConfig()
    # drift = tan(3.0 + 2.5 deg) * (z + 1.13); margin = w/2 - 0.425 - drift - 0.15.
    for z in (1.5, 2.0, 2.8, 4.0):
        margin, drift = survey_side_margin_m(2.6, z, cfg)
        assert drift == pytest.approx(math.tan(math.radians(5.5)) * (z + 1.13))
        assert margin == pytest.approx(1.3 - 0.425 - drift - 0.15)
    # The narrowest lane that passes: 2.06 m at 1.5 m, 2.35 m at 3.0 m. The
    # 1.35 m field gate never passes; the 2.65 m red gate does to ~4.5 m.
    def w_min(z):
        return 0.85 + 2.0 * (0.15 + 0.20 + math.tan(math.radians(5.5)) * (z + 1.13))
    assert w_min(1.5) == pytest.approx(2.057, abs=0.005)
    assert w_min(3.0) == pytest.approx(2.345, abs=0.005)
    assert survey_side_margin_m(1.35, 1.5, cfg)[0] < cfg.survey_side_margin_m
    assert survey_side_margin_m(2.65, 4.0, cfg)[0] >= cfg.survey_side_margin_m


@pytest.mark.parametrize("z", [1.6, 2.5, 3.5])
def test_margin_refused_parked_just_below_and_passes_just_above(z):
    cfg = GatePassConfig()
    w = 0.85 + 2.0 * (0.15 + 0.20 + math.tan(math.radians(5.5)) * (z + 1.13))
    ok, code, _ = evaluate_survey(_frames([_a(z=z, width=w + 0.02)] * 23), cfg)
    assert ok is not None and code is None
    assert ok.side_margin_m >= 0.20
    res, code, detail = evaluate_survey(_frames([_a(z=z, width=w - 0.02)] * 23), cfg)
    assert res is None and code == "margin_too_small"
    assert "per side" in detail and "need 0.20 m" in detail
    # Through the controller: refused on the survey tick, never a forward
    # or turning command.
    ctl, t = _to_survey(cfg, first=_a(z=z, width=w - 0.02))
    out, t, outs = _run_survey(ctl, t, lambda i: _a(z=z, width=w - 0.02))
    assert out.state is GatePassState.ABORTED and out.exit_reason == "margin_too_small"
    assert out.exit_to_manual and _parked(outs)
    assert "per side" in out.status["exit_detail"]


# ---------------------------------------------------------------- 6. no truncation (Grok 6)


def test_commit_distance_is_never_truncated():
    cfg = GatePassConfig()
    assert cfg.clear_past_m == pytest.approx(4.9)
    assert cfg.max_commit_distance_m == pytest.approx(11.0)
    GatePassConfig(max_commit_distance_m=12.0)
    with pytest.raises(ValueError, match="max_commit_distance_m"):
        GatePassConfig(max_commit_distance_m=12.01)
    # A gate at 4.0 m fits: 4.0 + 1.13 + 4.9 = 10.03 m.
    res, code, _ = evaluate_survey(_frames([_a(z=4.0, width=3.0)] * 23), cfg)
    assert code is None and res.commit_d_m == pytest.approx(10.03)
    ctl, _t = _to_commit(cfg, _a(z=2.8))
    assert ctl._commit_d == pytest.approx(2.8 + 1.13 + 4.9)
    # Over the cap: refused parked, never shortened.
    small = GatePassConfig(max_commit_distance_m=9.0)
    res, code, detail = evaluate_survey(_frames([_a(z=3.5, width=3.0)] * 23), small)
    assert res is None and code == "commit_too_long" and "9.53" in detail
    ctl, t = _to_survey(small, first=_a(z=3.5, width=3.0))
    out, t, outs = _run_survey(ctl, t, lambda i: _a(z=3.5, width=3.0))
    assert out.exit_reason == "commit_too_long" and _parked(outs)


# ---------------------------------------------------------------- SURVEY: 80 % of ALL frames


def test_survey_counts_all_frames_never_an_open_subset():
    cfg = GatePassConfig()
    # 1 in 4 frames not OPEN = 75 % OPEN: refused, even though every OPEN
    # frame agrees exactly.
    res, code, detail = evaluate_survey(
        _frames([_partial() if i % 4 == 0 else _a() for i in range(24)]), cfg)
    assert res is None and code == "survey_not_open" and "18 of 24" in detail
    # 1 in 6 = 83 %: passes.
    res, code, _ = evaluate_survey(_frames([_partial() if i % 6 == 0 else _a() for i in range(24)]), cfg)
    assert code is None and res.consistent == 20 and res.frames == 24


def test_survey_edges_and_gate_distance_must_agree():
    cfg = GatePassConfig()
    # Edges inside +-0.15 m of the medians: pass.
    jitter = [_a(center=0.07 * ((-1) ** i)) for i in range(23)]
    assert evaluate_survey(_frames(jitter), cfg)[1] is None
    # Every other frame 0.4 m off: not 80 % steady.
    jumpy = [_a(center=0.4 * (i % 2)) for i in range(23)]
    res, code, detail = evaluate_survey(_frames(jumpy), cfg)
    assert code == "survey_inconsistent" and "steady in" in detail
    # Gate distance jumping 0.5 m.
    zjump = [_a(z=2.8 + 0.5 * (i % 2)) for i in range(23)]
    assert evaluate_survey(_frames(zjump), cfg)[1] == "survey_inconsistent"


def test_survey_needs_enough_frames_over_the_window():
    cfg = GatePassConfig()
    assert evaluate_survey(_frames([_a()] * 11), cfg)[1] == "survey_too_few_frames"
    tight = [SurveyFrame.from_analysis(i * 0.02, _a()) for i in range(30)]  # 0.58 s span
    assert evaluate_survey(tight, cfg)[1] == "survey_too_few_frames"
    # Through the controller: frames stop coming (depth still fresh): refused
    # at survey_max_s, parked.
    ctl, t = _to_survey(cfg)
    outs = []
    t_end = t + cfg.survey_max_s + 0.2
    while ctl.state is GatePassState.SURVEY and t < t_end:
        outs.append(ctl.update(_inp(now=t, analysis=_a(), frame_ts=t - 5.0)))  # old frame
        t += DT
    assert outs[-1].exit_reason == "survey_too_few_frames" and _parked(outs)


def test_survey_lasts_at_least_its_duration_and_stays_parked():
    cfg = GatePassConfig()
    ctl, t0 = _to_survey(cfg)
    out, t, outs = _run_survey(ctl, t0, lambda i: _a())
    assert out.state is GatePassState.COMMITTING
    survey_outs = outs[:-1]
    assert len(survey_outs) * DT >= cfg.survey_duration_s - DT
    assert all(o.drive and o.v_cmd == 0.0 and o.yaw_cmd == 0.0 for o in survey_outs)
    assert all(o.target_heading_deg is None for o in survey_outs)
    assert all(not o.enter_gate_pass_mode for o in outs)


def test_robot_moving_during_the_survey_is_refused():
    for kw in (dict(left_mps=0.08, right_mps=0.08), dict(heading_deg=2.5)):
        ctl, t = _to_survey()
        out, t, outs = _run_survey(ctl, t, lambda i: _a(), **{k: v for k, v in kw.items() if k != "heading_deg"},
                                   heading=kw.get("heading_deg", 0.0))
        assert out.exit_reason == "robot_moved", kw
        assert _parked(outs)


# ---------------------------------------------------------------- SURVEY: RGB, same gate, bearing


def test_survey_rgb_required_fails_closed_and_depth_only_tests_still_work():
    base = GatePassConfig()
    assert base.require_rgb_in_survey is False
    no_rgb = [_a(rail=None)] * 23
    assert evaluate_survey(_frames(no_rgb), base)[1] is None  # depth-only unit tests
    live = GatePassConfig(require_rgb_in_survey=True)
    res, code, detail = evaluate_survey(_frames(no_rgb), live)
    assert code == "survey_no_rgb" and "0 of 23" in detail
    # A few frames without a synced RGB frame still pass at 80 %.
    mixed = [_a(rail=None) if i % 6 == 0 else _a() for i in range(24)]
    assert evaluate_survey(_frames(mixed), live)[1] is None


def test_survey_rail_veto():
    cfg = GatePassConfig()
    railed = GateAnalysis(**{**_a().__dict__, "status": GateVerdict.CLOSED,
                             "blocked_reason": "rails_across_gap", "rail_count": 4})
    one = [railed if i == 5 else _a() for i in range(23)]
    assert evaluate_survey(_frames(one), cfg)[1] is None
    two = [railed if i in (5, 11) else _a() for i in range(23)]
    res, code, detail = evaluate_survey(_frames(two), cfg)
    assert code == "rails_across_gap" and "2 of 23" in detail


def test_survey_must_be_the_gate_seen_closed():
    cfg = GatePassConfig()
    closed = _closed_a()  # barrier -2.0 .. +2.0 m at 3.0 m
    assert evaluate_survey(_frames([_a(z=2.8)] * 23), cfg, closed_ref=closed)[1] is None
    res, code, _ = evaluate_survey(_frames([_lr(-1.0, 2.4, z=2.8)] * 23), cfg, closed_ref=closed)
    assert code == "survey_not_same_gate"
    res, code, _ = evaluate_survey(_frames([_a(z=2.2)] * 23), cfg, closed_ref=closed)
    assert code == "survey_not_same_gate"


def test_bearing_over_20_deg_refused_parked():
    """Grok condition 2."""
    cfg = GatePassConfig()
    res, code, detail = evaluate_survey(_frames([_a(center=1.2, z=2.8, width=2.6)] * 23), cfg)
    assert code == "bearing_too_large" and "limit 20" in detail


# ---------------------------------------------------------------- 2. AIM


def _pivot(ctl, t, rate_dps=15.0, frame=None, heading0=0.0, coast_dps=0.0, max_ticks=200, wheels=0.0,
           invert=False):
    """In-place pivot: the measured yaw rate follows last tick's yaw_cmd sign.
    Returns (out, t, heading, outs). Stops on the first non-AIM state."""
    heading = heading0
    prev = 0.0
    outs = []
    out = None
    for _ in range(max_ticks):
        sign = (1.0 if prev > 0 else -1.0 if prev < 0 else 0.0) * (-1.0 if invert else 1.0)
        rate = sign * rate_dps if prev != 0.0 else coast_dps
        heading += rate * DT
        out = ctl.update(_inp(now=t, analysis=frame or _a(), frame_ts=t - 0.02, heading_deg=heading,
                              yaw_rate_dps=rate, left_mps=wheels, right_mps=wheels))
        outs.append(out)
        prev = out.yaw_cmd
        t += DT
        if out.state is not GatePassState.AIM:
            break
    return out, t, heading, outs


def _to_aim(center=0.5, z=2.8, width=2.6, cfg=None):
    first = _a(center=center, z=z, width=width)
    ctl, t = _to_survey(cfg, first=first)
    out, t, _ = _run_survey(ctl, t, lambda i: first)
    assert out.state is GatePassState.AIM, (out.state, out.exit_reason)
    bearing = math.degrees(math.atan2(center, z))
    assert out.v_cmd == 0.0 and out.drive
    assert math.copysign(1.0, out.yaw_cmd) == math.copysign(1.0, bearing)
    assert out.target_heading_deg is None  # raw pivot, no IMU hold
    return ctl, t, first, bearing


@pytest.mark.parametrize("center", [0.5, -0.5])
def test_aim_pivots_then_resurveys_then_commits(center):
    ctl, t, first, bearing = _to_aim(center=center)
    out, t, heading, outs = _pivot(ctl, t)
    # Every pivot is followed by a parked re-survey.
    assert out.state is GatePassState.SURVEY and ctl._resurveys == 1
    assert all(o.v_cmd == 0.0 for o in outs)
    assert abs(heading - bearing) <= 2.0
    # The re-survey sees the first opening rotated by the measured yaw.
    xl, xr, z = rotate_opening(first.x_left_m, first.x_right_m, first.gate_z_m, heading)
    assert ctl.gate_search_hint_m == pytest.approx(z, abs=1e-6)
    out, t, routs = _run_survey(ctl, t, lambda i: _lr(xl, xr, z), heading=heading)
    assert _parked(routs[:-1])
    assert out.state is GatePassState.COMMITTING, (out.exit_reason, out.status.get("exit_detail"))
    assert out.v_cmd > 0.0 and out.target_heading_deg == pytest.approx(heading)
    # The commit lane is the re-survey's (camera frame after the pivot).
    assert ctl._commit_survey.x_left_m == pytest.approx(xl)


def test_resurvey_runs_even_when_the_pivot_lands_inside_the_deadband():
    """No skip: a 5 deg pivot that ends at 0.5 deg is still re-surveyed."""
    ctl, t, first, bearing = _to_aim(center=0.25, z=2.8)
    assert 3.0 < abs(bearing) < 8.0
    out, t, heading, _ = _pivot(ctl, t)
    assert out.state is GatePassState.SURVEY and ctl._resurveys == 1


def test_one_resurvey_cap_refuses_if_still_off():
    ctl, t, first, bearing = _to_aim(center=0.5)
    out, t, heading, _ = _pivot(ctl, t)
    assert out.state is GatePassState.SURVEY
    # The re-survey still finds the opening 6 deg off (e.g. pivot slip):
    # one re-survey only, then refuse parked.
    xl, xr, z = rotate_opening(first.x_left_m, first.x_right_m, first.gate_z_m, heading - 6.0)
    out, t, outs = _run_survey(ctl, t, lambda i: _lr(xl, xr, z), heading=heading)
    assert out.state is GatePassState.ABORTED and out.exit_reason == "aim_not_converged"
    assert _parked(outs) and "deadband 3" in out.status["exit_detail"]
    # max_resurveys 0: no pivot at all, refused at the first survey.
    ctl, t = _to_survey(GatePassConfig(max_resurveys=0), first=_a(center=0.5))
    out, t, outs = _run_survey(ctl, t, lambda i: _a(center=0.5))
    assert out.exit_reason == "aim_not_converged" and _parked(outs)


def test_resurvey_must_be_the_same_opening():
    ctl, t, first, bearing = _to_aim(center=0.5)
    out, t, heading, _ = _pivot(ctl, t)
    # A different gap 1.6 m to the right of the expected one.
    xl, xr, z = rotate_opening(first.x_left_m, first.x_right_m, first.gate_z_m, heading)
    out, t, outs = _run_survey(ctl, t, lambda i: _lr(xl + 1.6, xr + 1.6, z), heading=heading)
    assert out.exit_reason in ("resurvey_mismatch", "bearing_too_large")
    assert out.exit_reason == "resurvey_mismatch" or abs(math.degrees(math.atan2(xl + 1.6 + (xr - xl) / 2, z))) > 20
    assert _parked(outs)
    # An edge the FOV cut off before the pivot may come into view (the lane grows).
    ctl, t, first, bearing = _to_aim(center=0.5)
    out, t, heading, _ = _pivot(ctl, t)
    xl, xr, z = rotate_opening(first.x_left_m, first.x_right_m, first.gate_z_m, heading)
    out, t, _ = _run_survey(ctl, t, lambda i: _lr(xl - 0.4, xr, z), heading=heading)
    assert out.state is not GatePassState.ABORTED or out.exit_reason != "resurvey_mismatch"


def test_aim_wrong_way_runaway_creep_and_no_progress_abort():
    # Wrong sign: the robot turns away from the command.
    ctl, t, _f, _b = _to_aim(center=0.5)
    out, *_ = _pivot(ctl, t, invert=True)
    assert out.exit_reason == "aim_wrong_way" and not out.drive and out.exit_to_manual
    # Runaway: the yaw keeps going after the pivot stopped (coast).
    ctl, t, _f, bearing = _to_aim(center=0.5)
    out, *_ = _pivot(ctl, t, coast_dps=20.0)
    assert out.exit_reason == "aim_runaway"
    # The pivot must not become a drive.
    ctl, t, _f, _b = _to_aim(center=0.5)
    out, *_ = _pivot(ctl, t, wheels=0.06)
    assert out.exit_reason == "aim_creep" and out.v_cmd == 0.0 and out.yaw_cmd == 0.0
    # Stuck (wheels spin, no yaw): no 1 deg of progress in aim_progress_s.
    ctl, t, _f, _b = _to_aim(center=0.5)
    out, t, heading, outs = _pivot(ctl, t, rate_dps=0.0)
    assert out.exit_reason == "aim_no_progress"
    assert len(outs) * DT <= GatePassConfig().aim_progress_s + 2 * DT


def test_aim_waits_for_the_yaw_to_settle_then_gives_up():
    ctl, t, _f, bearing = _to_aim(center=0.5)
    heading = 0.0
    out = None
    # Pivot to the target in one go, then report a 4 dps rate (above the 3
    # dps settle limit) but no heading change.
    for i in range(80):
        if i == 1:
            heading = bearing
        out = ctl.update(_inp(now=t, analysis=_a(), frame_ts=t - 0.02, heading_deg=heading,
                              yaw_rate_dps=4.0 if i >= 1 else 15.0))
        t += DT
        if out.state is not GatePassState.AIM:
            break
        if i >= 1:
            assert out.yaw_cmd == 0.0 and out.v_cmd == 0.0
    assert out.exit_reason == "aim_not_settled"


def test_aim_fresh_bev_abort():
    """Grok condition 5 in AIM: no fresh frame for 0.3 s."""
    ctl, t, _f, _b = _to_aim(center=0.5)
    out = ctl.update(_inp(now=t + 0.31, analysis=_a(), frame_ts=t - 1.0, heading_deg=1.0, yaw_rate_dps=15.0))
    assert out.exit_reason == "bev_stale" and not out.drive


# ---------------------------------------------------------------- COMMIT


def test_commit_heading_captured_once_after_the_yaw_settles():
    ctl, t = _to_survey()
    out, t, outs = _run_survey(ctl, t, lambda i: _a(), yaw_rate_dps=4.0)
    # Survey done, the yaw rate is still 4 dps: COMMITTING waits, neutral.
    assert out.state is GatePassState.COMMITTING and out.v_cmd == 0.0 and out.target_heading_deg is None
    for _ in range(3):
        out = _commit_tick(ctl, t, yaw_rate_dps=4.0, left_mps=0.0, right_mps=0.0, commanded_mps=0.0)
        t += DT
        assert out.v_cmd == 0.0 and out.target_heading_deg is None
    out = _commit_tick(ctl, t, yaw_rate_dps=1.0, heading_deg=0.4, left_mps=0.0, right_mps=0.0,
                       commanded_mps=0.0)
    t += DT
    assert out.v_cmd > 0.0 and out.target_heading_deg == pytest.approx(0.4)
    for _ in range(5):
        out = _commit_tick(ctl, t, heading_deg=1.2, yaw_rate_dps=2.0)
        t += DT
        assert out.target_heading_deg == pytest.approx(0.4)  # never re-captured
    # Never settles: abort.
    ctl, t = _to_survey()
    out, t, _ = _run_survey(ctl, t, lambda i: _a(), yaw_rate_dps=5.0)
    for _ in range(40):
        out = _commit_tick(ctl, t, yaw_rate_dps=5.0, left_mps=0.0, right_mps=0.0, commanded_mps=0.0)
        t += DT
        if out.state is not GatePassState.COMMITTING:
            break
    assert out.exit_reason == "yaw_not_settled"


def _blocked_lane_a(kind: str) -> GateAnalysis:
    nx = GatePassConfig().nx
    free = np.ones(nx, dtype=bool)
    occ = np.zeros(nx, dtype=bool)
    ix = int((0.0 - (-3.0)) / 0.05)
    if kind == "occupied":
        occ[ix:ix + 4] = True
    else:  # in-lane UNKNOWN: visible, not FREE, not OCCUPIED
        free[ix:ix + 4] = False
    return _a(z=2.0, column_free=free, column_occupied=occ)


@pytest.mark.parametrize("kind", ["occupied", "unknown"])
def test_commit_lane_blocked_two_of_three(kind):
    """Grok condition 3: OCCUPIED and in-lane UNKNOWN count; 1 frame does not abort."""
    ctl, t = _to_commit()
    bad = _blocked_lane_a(kind)
    seq = [bad, _a(z=2.0), _a(z=2.0), bad, _a(z=2.0), _a(z=2.0)]  # never 2 in 3
    for a in seq:
        out = _commit_tick(ctl, t, a=a)
        t += DT
        assert out.state is GatePassState.COMMITTING, out.exit_reason
    out = _commit_tick(ctl, t, a=bad)
    t += DT
    assert out.state is GatePassState.COMMITTING
    out = _commit_tick(ctl, t, a=bad)
    assert out.exit_reason == "lane_blocked" and not out.drive and out.yaw_cmd == 0.0


def test_commit_rail_veto_two_of_three():
    ctl, t = _to_commit()
    for rails in (0, 3, 0, 0, 3, 0):
        out = _commit_tick(ctl, t, a=_a(z=2.0, rail=rails))
        t += DT
        assert out.state is GatePassState.COMMITTING
    out = _commit_tick(ctl, t, a=_a(z=2.0, rail=3))
    t += DT
    out = _commit_tick(ctl, t, a=_a(z=2.0, rail=2))
    assert out.exit_reason == "rails_across_gap" and not out.drive


def test_commit_rail_lane_follows_the_travel():
    ctl, t = _to_commit()
    lane = ctl.commit_rail_lane
    assert lane == (pytest.approx(-1.3), pytest.approx(1.3), pytest.approx(2.8))
    for _ in range(15):  # 1 s at 0.39 m/s
        _commit_tick(ctl, t)
        t += DT
    assert ctl.commit_rail_lane[2] == pytest.approx(2.8 - ctl._travel_m)
    ctl._travel_m = 2.6
    assert ctl.commit_rail_lane is None  # the plane is behind the nearest BEV row


def test_analyze_rail_lane_runs_the_rail_check_while_committing():
    """Rendered: rails across the frozen lane read in COMMITTING (gate ahead)."""
    from pi_app.tests.test_gate_pass_rails import _background_rgb, _bar_gate, _with_rails

    cfg = GatePassConfig()
    depth = render_scene(_bar_gate(z=2.0), cfg=cfg)
    bev = build_bev(depth, K, _level_pose(cfg), cfg, rgb_frame=_with_rails(_background_rgb(), z=2.0))
    a = analyze_gate_bev(bev, cfg, committed_distance_m=7.0, rail_lane=(-1.2, 1.2, 2.0))
    assert a.rail_count is not None and a.rail_count >= cfg.rail_min_count
    clean = build_bev(depth, K, _level_pose(cfg), cfg, rgb_frame=_background_rgb())
    a = analyze_gate_bev(clean, cfg, committed_distance_m=7.0, rail_lane=(-1.2, 1.2, 2.0))
    assert a.rail_count == 0
    a = analyze_gate_bev(clean, cfg, committed_distance_m=7.0)
    assert a.rail_count is None  # no lane: not checked in COMMITTING


@pytest.mark.parametrize("reason", ["low_valid", "tilt", "ground_mismatch"])
def test_quality_holds_neutral_then_aborts_after_half_a_second(reason):
    """Grok condition 3: not on 1 frame, and not never."""
    cfg = GatePassConfig()
    ctl, t = _to_commit()
    for _ in range(5):
        _commit_tick(ctl, t)
        t += DT
    # 0.4 s of bad frames: hold neutral (drive on, v 0, no heading target).
    t0 = t
    while t - t0 < 0.4:
        out = _commit_tick(ctl, t, a=_quality(reason), left_mps=0.2, right_mps=0.2, commanded_mps=0.1)
        t += DT
        assert out.state is GatePassState.COMMITTING, out.exit_reason
        assert out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0 and out.target_heading_deg is None
    # The depth comes back: the drive resumes, no stall / collision from the hold.
    out = _commit_tick(ctl, t, left_mps=0.05, right_mps=0.05, commanded_mps=0.05)
    t += DT
    assert out.state is GatePassState.COMMITTING and out.v_cmd > 0.0
    # Sustained: abort at 0.5 s.
    t0 = t
    while True:
        out = _commit_tick(ctl, t, a=_quality(reason), left_mps=0.0, right_mps=0.0, commanded_mps=0.0)
        if out.state is not GatePassState.COMMITTING:
            break
        t += DT
    assert out.exit_reason == "gap_lost" and reason in out.status["exit_detail"]
    assert cfg.quality_hold_abort_s - 1e-9 <= t - t0 <= cfg.quality_hold_abort_s + DT


def test_commit_fresh_bev_abort():
    """Grok condition 5: 0.3 s without a fresh BEV frame in COMMITTING."""
    ctl, t = _to_commit()
    last = ctl._last_fresh_ts
    out = _commit_tick(ctl, last + 0.28, frame_ts=t - 1.0)
    assert out.state is GatePassState.COMMITTING
    out = _commit_tick(ctl, last + 0.31, frame_ts=t - 1.0)
    assert out.exit_reason == "bev_stale" and not out.drive


def test_stall_timer_starts_when_the_command_crosses_the_threshold():
    """Grok condition 6: a slew ramp is not a stall; a stuck wheel is."""
    cfg = GatePassConfig()
    assert cfg.stall_speed_mps == pytest.approx(0.30 * 0.39)
    # Command still ramping (below 0.117): no stall for 1.5 s with wheels at 0.
    ctl, t = _to_commit()
    for _ in range(int(1.5 / DT)):
        out = _commit_tick(ctl, t, left_mps=0.0, right_mps=0.0, commanded_mps=0.10)
        t += DT
        assert out.state is GatePassState.COMMITTING
    # Commanded crosses; the wheels reach speed at 0.7 s: no stall.
    ctl, t = _to_commit()
    t0 = t
    while t - t0 < 0.7:
        out = _commit_tick(ctl, t, left_mps=0.05, right_mps=0.05, commanded_mps=0.2)
        t += DT
        assert out.state is GatePassState.COMMITTING
    out = _commit_tick(ctl, t, commanded_mps=0.39)
    assert out.state is GatePassState.COMMITTING
    # Commanded crosses; the wheels never do: stall at 0.8 s.
    ctl, t = _to_commit()
    t0 = t
    while True:
        out = _commit_tick(ctl, t, left_mps=0.05, right_mps=0.05, commanded_mps=0.2)
        if out.state is not GatePassState.COMMITTING:
            break
        t += DT
    assert out.exit_reason == "stall"
    assert cfg.stall_window_s - 1e-9 <= t - t0 <= cfg.stall_window_s + DT
    # Backstop: no commanded speed at all comes in, wheels never move.
    ctl, t = _to_commit()
    t0 = t
    while True:
        out = _commit_tick(ctl, t, left_mps=0.0, right_mps=0.0, commanded_mps=0.0)
        if out.state is not GatePassState.COMMITTING:
            break
        t += DT
    assert out.exit_reason == "stall" and t - t0 <= cfg.commit_slow_max_s + DT


def test_commit_collision_and_heading_deviation():
    ctl, t = _to_commit()
    out = _commit_tick(ctl, t, left_mps=-0.1, right_mps=-0.1)
    assert out.exit_reason == "collision"
    # Parked eRPM noise at the commit start is not a reverse.
    ctl, t = _to_commit()
    out = _commit_tick(ctl, t, left_mps=-0.01, right_mps=0.0, commanded_mps=0.0)
    assert out.state is GatePassState.COMMITTING
    ctl, t = _to_commit()
    _commit_tick(ctl, t)
    out = _commit_tick(ctl, t + DT, left_mps=0.0, right_mps=0.0)
    assert out.exit_reason == "collision"
    ctl, t = _to_commit()
    out = _commit_tick(ctl, t, heading_deg=2.6)
    assert out.exit_reason == "heading_deviation" and "+2.6 deg" in out.status["exit_detail"]


def test_commit_drives_to_complete():
    ctl, t = _to_commit()
    out = None
    for _ in range(2000):
        out = _commit_tick(ctl, t, a=_a(z=max(0.4, 2.8 - ctl._travel_m)))
        t += DT
        if out.state is not GatePassState.COMMITTING:
            break
    assert out.state is GatePassState.COMPLETE and out.exit_to_manual and not out.drive
    assert ctl._travel_m >= 2.8 + 1.13 + 4.9


# ---------------------------------------------------------------- 4. untouched protections


@pytest.mark.parametrize("phase", DRIVE_STATES)
@pytest.mark.parametrize("reason,kwargs", [
    ("person", dict(stop_tier=(StopTierDet("person", 2.4),))),       # inside the 2.5 m cone
    ("person", dict(stop_tier=(StopTierDet("dog", None),))),          # unknown range
    ("person", dict(person_hold_active=True)),                        # PersonStopHold (0.8 m)
    ("vision_stale", dict(vision_fresh=False)),
    ("corridor_obstacle", dict(corridor_distance_m=0.99)),            # 1.0 m corridor
    ("corridor_unmeasured", dict(corridor_distance_m=None)),
    ("depth_stale", dict(depth_age_s=0.6)),
    ("heading_stale", dict(heading_age_s=0.6)),
    ("odometry_stale", dict(wheel_age_s=0.3)),
    ("stick", dict(sticks_neutral=False)),
    ("operator_cancel", dict(request=GatePassRequest.CANCEL)),
    ("disarm", dict(armed=False)),
    ("phone_estop", dict(phone_estop=True)),
])
def test_every_protection_in_survey_aim_and_commit(phase, reason, kwargs):
    """Grok condition 4. Every abort zeroes v and yaw on its tick."""
    if phase is GatePassState.SURVEY:
        ctl, t = _to_survey()
    elif phase is GatePassState.AIM:
        ctl, t, _f, _b = _to_aim()
    else:
        ctl, t = _to_commit()
    base = dict(now=t, analysis=_a(), frame_ts=t - 0.02, heading_deg=0.0)
    base.update(kwargs)
    out = ctl.update(_inp(**base))
    assert out.state is GatePassState.ABORTED and out.exit_reason == reason
    assert not out.drive and out.v_cmd == 0.0 and out.yaw_cmd == 0.0 and out.exit_to_manual


def test_person_cone_edge_does_not_end_the_pass():
    for phase in DRIVE_STATES:
        ctl = _to_survey()[0] if phase is GatePassState.SURVEY else None
        if phase is GatePassState.SURVEY:
            ctl, t = _to_survey()
        elif phase is GatePassState.AIM:
            ctl, t, _f, _b = _to_aim()
        else:
            ctl, t = _to_commit()
        kw = dict(left_mps=0.39, right_mps=0.39, commanded_mps=0.39) if phase is GatePassState.COMMITTING else {}
        out = ctl.update(_inp(now=t, analysis=_a(), frame_ts=t - 0.02, heading_deg=0.0,
                              yaw_rate_dps=15.0 if phase is GatePassState.AIM else 0.0,
                              stop_tier=(StopTierDet("dog", 2.6),), **kw))
        assert out.state is phase, (phase, out.exit_reason)


def test_protection_constants_unchanged():
    cfg = GatePassConfig()
    assert cfg.person_clear_range_m == 2.5
    assert cfg.obstacle_max_height_m == 1.50
    assert cfg.corridor_abort_m == 1.0
    from config import ObstacleAvoidanceConfig
    assert ObstacleAvoidanceConfig().safety_stop_radius_m == 0.8


# ---------------------------------------------------------------- 15:57 dual-opening jitter


def test_1557_dual_opening_jitter_is_refused_parked():
    """2026-12-13 15:57: two openings either side of a middle post, the
    picked lane jumping between them frame to frame. ALIGNING launched on a
    steady stretch and aborted mid-drive. Now: refused in the parked survey,
    no forward or turning command ever. (Synthetic: the recording is on the
    robot, not in the repo.)"""
    full = _lr(-1.70, 1.70, z=2.9)
    left = _lr(-1.70, -0.05, z=2.85)
    right = _lr(0.05, 1.70, z=2.95)
    cycle = [full, left, right, full, right, left]
    ctl, t = _to_survey(first=full)
    out, t, outs = _run_survey(ctl, t, lambda i: cycle[i % len(cycle)])
    assert out.state is GatePassState.ABORTED
    assert out.exit_reason == "survey_inconsistent", out.status.get("exit_detail")
    assert out.exit_to_manual
    assert all(o.v_cmd == 0.0 and o.yaw_cmd == 0.0 for o in outs)
    assert all(o.state in (GatePassState.SURVEY, GatePassState.ABORTED) for o in outs)
    assert "left -1.70..+0.05 m" in out.status["exit_detail"]
    # The same jitter from a watch: same outcome, no launch.
    ctl = GatePassController(GatePassConfig())
    t = 0.0
    ctl.update(_inp(now=t, request=GatePassRequest.WATCH, analysis=_closed_a(), frame_ts=t - 0.02))
    for _ in range(9):
        t += 0.07
        ctl.update(_inp(now=t, analysis=_closed_a(), frame_ts=t - 0.02))
    for _ in range(30):
        t += 0.07
        out = ctl.update(_inp(now=t, analysis=full, frame_ts=t - 0.02))
        if out.state is GatePassState.SURVEY:
            break
    assert out.state is GatePassState.SURVEY
    out, t, outs = _run_survey(ctl, t + DT, lambda i: cycle[i % len(cycle)])
    assert out.exit_reason == "survey_inconsistent" and _parked(outs)


# ---------------------------------------------------------------- 7 real snapshots


def _snapshot(name, folder=None):
    cv2 = pytest.importorskip("cv2")
    path = (folder or SNAPS) / name
    if not path.exists():
        pytest.skip(f"{path} missing")
    d = np.load(path, allow_pickle=False)
    meta = json.loads(d["meta"].item())
    rgb = None
    if "rgb_jpeg" in d.files:
        rgb = cv2.imdecode(np.frombuffer(d["rgb_jpeg"].tobytes(), np.uint8), cv2.IMREAD_COLOR)
    cfg = GatePassConfig()
    pose = (camera_pose_from_gravity(tuple(meta["accel_mss"]), cfg) if "accel_mss" in meta
            else CameraPose(cfg.camera_height_m, (0.0, 1.0, 0.0), "fallback", 0.0))
    return d["depth"], rgb, tuple(meta["intrinsics"]), pose


@pytest.mark.parametrize("name,want", [
    ("closed_gate_151953.npz", "survey_not_open"),
    ("gate_snap.npz", "survey_not_open"),
    ("gate_partial.npz", "survey_not_open"),
    # The 1.35 / 1.45 m field gate: OPEN, but too narrow for the aim and
    # heading budget (Grok condition 1).
    ("gate_open.npz", "margin_too_small"),
    ("live_gate_now.npz", "margin_too_small"),
    # Closed red bar gate that depth reads OPEN: the RGB rails veto it.
    ("red_gate_rec0045_closed.npz", "rails_across_gap"),
    # Open red gate, 2.7 m at 3.9 m, 10 deg left: passes, needs AIM.
    ("red_gate_rec0215_open.npz", None),
])
def test_real_snapshots_through_the_survey(name, want):
    depth, rgb, intr, pose = _snapshot(name)
    cfg = GatePassConfig(require_rgb_in_survey=True)
    a = analyze_gate_bev(build_bev(depth, intr, pose, cfg, rgb_frame=rgb), cfg)
    res, code, detail = evaluate_survey(_frames([a] * 23), cfg)
    assert code == want, (name, code, detail, a.status, a.clear_width_m)
    if want is None:
        assert res.commit_d_m == pytest.approx(res.gate_z_m + 1.13 + 4.9)
        assert res.commit_d_m <= cfg.max_commit_distance_m
        assert res.bearing_deg < -cfg.aim_deadband_deg
        assert res.side_margin_m >= 0.20


def test_closed_red_gate_without_rgb_fails_closed_live():
    depth, _rgb, intr, pose = _snapshot("red_gate_rec0045_closed.npz")
    cfg = GatePassConfig(require_rgb_in_survey=True)
    a = analyze_gate_bev(build_bev(depth, intr, pose, cfg, rgb_frame=None), cfg)
    assert a.status is GateVerdict.OPEN  # depth alone reads the closed gate open
    assert evaluate_survey(_frames([a] * 23), cfg)[1] == "survey_no_rgb"


def test_open_red_gate_snapshot_aims_left_parked():
    depth, rgb, intr, pose = _snapshot("red_gate_rec0215_open.npz")
    cfg = GatePassConfig(require_rgb_in_survey=True)
    a = analyze_gate_bev(build_bev(depth, intr, pose, cfg, rgb_frame=rgb), cfg)
    ctl, t = _to_survey(cfg, first=a)
    out, t, outs = _run_survey(ctl, t, lambda i: a)
    assert out.state is GatePassState.AIM
    assert out.yaw_cmd < 0.0 and out.v_cmd == 0.0
    assert _parked(outs[:-1])


# Not in SNAPS: tools/preflight_sim.py wants every open gate there to read
# OPEN without the operator's word.
EVENING = SNAPS.parent / "gate_snapshots_evening"


def _survey(name, folder=None, **kw):
    depth, rgb, intr, pose = _snapshot(name, folder)
    cfg = GatePassConfig(require_rgb_in_survey=True)
    a = analyze_gate_bev(build_bev(depth, intr, pose, cfg, rgb_frame=rgb, **kw), cfg)
    return a, evaluate_survey(_frames([a] * 23), cfg)


def test_evening_sky_blocks_until_the_operator_says_nothing_hangs_above():
    """Field, 2026-12-15 17:12: an open 2.8 m gate, the post distance smeared
    over the sky and between treetop twigs at 1.4-1.5 m."""
    a, (_res, code, _d) = _survey("evening_sky_20261215_open.npz", EVENING)
    assert a.status is not GateVerdict.OPEN and code == "survey_not_open"
    a, (res, code, detail) = _survey("evening_sky_20261215_open.npz", EVENING, overhead_clear=True)
    assert a.status is GateVerdict.OPEN and code is None, (code, detail)
    assert 2.4 <= a.clear_width_m <= 3.0 and res.side_margin_m >= 0.20


@pytest.mark.parametrize("name", [
    "closed_gate_151953.npz", "gate_snap.npz", "gate_partial.npz", "red_gate_rec0045_closed.npz",
])
def test_closed_gates_stay_refused_with_nothing_above(name):
    _a, (_res, code, _d) = _survey(name, overhead_clear=True)
    assert code is not None, name


# ---------------------------------------------------------------- closed loop on rendered frames


def _world(px, pz, psi_deg, cx, gz, gap, wing=2.4):
    """Gate posts and fence wings as 0.12 m blocks, seen from a robot at
    (px, pz) heading psi (clockwise), in its camera frame."""
    pts = []
    half = 0.5 * gap
    for side in (-1, 1):
        pts.append((cx + side * (half + 0.06), gz, 1.5))
        x = half + 0.18
        while x <= wing:
            pts.append((cx + side * x, gz, 1.4))
            x += 0.12
    c, s = math.cos(math.radians(psi_deg)), math.sin(math.radians(psi_deg))
    boxes = []
    for x, z, h in pts:
        dx, dz = x - px, z - pz
        xc, zc = dx * c - dz * s, dx * s + dz * c
        boxes.append((xc - 0.06, xc + 0.06, zc - 0.06, zc + 0.06, 0.16, h))
    return boxes


def _closed_loop(cx, gap, gz=3.0):
    """Robot at the origin, facing +z; gate gap wide at gz, centre cx.
    The wheels follow the commands (pivot 15 dps in place, creep 0.39 m/s).
    Centred: SURVEY -> COMMITTING -> COMPLETE. Offset: SURVEY -> AIM ->
    SURVEY -> COMMITTING -> COMPLETE. Never a forward command before the
    commit, never a turning command outside AIM."""
    cfg = GatePassConfig()
    cache: dict = {}

    def analyse(px, pz, psi, hint, committed, rail_lane):
        # 5 cm / 0.1 deg pose grid: one render per grid cell.
        px, pz, psi = round(px * 20) / 20, round(pz * 20) / 20, round(psi, 1)
        key = (px, pz, psi)
        if key not in cache:
            boxes = _world(px, pz, psi, cx, gz, gap) if (gz - pz) > 0.3 else []
            cache[key] = _bev(render_scene(boxes, cfg=cfg), cfg=cfg)
        return analyze_gate_bev(cache[key], cfg, committed_distance_m=committed,
                                track_gate_z_m=hint, rail_lane=rail_lane)

    ctl = GatePassController(cfg)
    t, px, pz, psi = 0.0, 0.0, 0.0, 0.0
    a = analyse(px, pz, psi, None, None, None)
    ctl.update(_inp(now=t, request=GatePassRequest.ALREADY_OPEN, analysis=a, frame_ts=t - 0.02))
    for _ in range(18):
        t += 0.07
        ctl.update(_inp(now=t, analysis=a, frame_ts=t - 0.02))
    t += 0.07
    out = ctl.update(_inp(now=t, request=GatePassRequest.GO, analysis=a, frame_ts=t - 0.02))
    assert out.state is GatePassState.SURVEY
    states = [out.state]
    v = yaw_rate = 0.0
    for _ in range(1200):
        t += DT
        psi += yaw_rate * DT
        px += v * DT * math.sin(math.radians(psi))
        pz += v * DT * math.cos(math.radians(psi))
        a = analyse(px, pz, psi, ctl.gate_search_hint_m, ctl.committed_remaining_m, ctl.commit_rail_lane)
        out = ctl.update(_inp(now=t, analysis=a, frame_ts=t - 0.02, heading_deg=psi, yaw_rate_dps=yaw_rate,
                              left_mps=v, right_mps=v, commanded_mps=0.39 if v > 0 else 0.0))
        if out.state is not states[-1]:
            states.append(out.state)
        if out.state is not GatePassState.COMMITTING:
            assert out.v_cmd == 0.0, (out.state, out.v_cmd)
        if out.state is not GatePassState.AIM:
            assert out.yaw_cmd == 0.0, (out.state, out.yaw_cmd)
        v = 0.39 if out.v_cmd > 0.0 else 0.0
        yaw_rate = 15.0 * (1 if out.yaw_cmd > 0 else -1 if out.yaw_cmd < 0 else 0)
        if out.state in (GatePassState.COMPLETE, GatePassState.ABORTED):
            break
    return out, states, psi, pz


@pytest.mark.parametrize("cx,gap", [(0.0, 2.8), (0.35, 2.6)])
def test_closed_loop_rendered_pass(cx, gap):
    cfg = GatePassConfig()
    gz = 3.0
    out, states, psi, pz = _closed_loop(cx, gap, gz)
    assert out.state is GatePassState.COMPLETE, (states, out.exit_reason, out.status.get("exit_detail"))
    if cx == 0.0:
        assert states == [GatePassState.SURVEY, GatePassState.COMMITTING, GatePassState.COMPLETE]
    else:
        assert states == [GatePassState.SURVEY, GatePassState.AIM, GatePassState.SURVEY,
                          GatePassState.COMMITTING, GatePassState.COMPLETE]
        assert psi > cfg.aim_deadband_deg
    # The rear bumper ends clear_past_m behind the gate plane.
    assert pz >= gz + cfg.camera_to_rear_m + cfg.clear_past_m - 0.3


def test_closed_loop_far_post_out_of_view_undershoots_and_refuses_parked():
    """Known limit: the far post is outside the camera view in the first
    survey, so the lane (and its bearing) stops at the FOV edge. The pivot
    undershoots, the one re-survey finds the opening still > 3 deg off, and
    the pass is refused with the robot turned but never driven forward."""
    out, states, psi, pz = _closed_loop(0.5, 2.8)
    assert states == [GatePassState.SURVEY, GatePassState.AIM, GatePassState.SURVEY, GatePassState.ABORTED]
    assert out.exit_reason == "aim_not_converged"
    assert pz == 0.0 and psi > 3.0
