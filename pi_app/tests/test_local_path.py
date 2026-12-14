"""Replay Route Phase 2: LocalPathController and LockRunController."""

from __future__ import annotations

import dataclasses

import pytest

from pi_app.control.local_path import (
    DISPLACEMENT_LOCK_ENABLED,
    LegRequest,
    LocalPathConfig,
    LocalPathController,
    LocalPathInput,
    LocalPathPlan,
    LocalPathState,
    LockRunConfig,
    LockRunController,
    LockRunInput,
    LockRunState,
)
from pi_app.control.route_schema import ENTER_INDOOR, EXIT_INDOOR

DT = 0.1
START = LegRequest.START


def _lp_inp(now, odom=0.0, heading=90.0, **kw) -> LocalPathInput:
    base = dict(
        now=now,
        charger_lead_unplugged_confirmed=True,
        odom_distance_m=odom,
        odom_stamp=now,
        heading_deg=heading,
        heading_fresh=True,
        bev_stamp=now,
        free_lane_m=2.0,
        forward_clear_m=3.0,
        overhead_clearance_m=2.2,
    )
    base.update(kw)
    return LocalPathInput(**base)


def _exit_plan(distance=4.0, heading=90.0, waypoints=()) -> LocalPathPlan:
    return LocalPathPlan(EXIT_INDOOR, distance, heading, tuple(waypoints))


def _started(plan=None, cfg=None, **kw):
    ctl = LocalPathController(plan or _exit_plan(), cfg)
    out = ctl.tick(_lp_inp(0.0, request=START, **kw))
    assert out.state is LocalPathState.RUNNING, out.exit_reason
    return ctl, out


def _drive(ctl, t0, odom0, ticks, step, **kw):
    """Advance odometry by ``step`` each tick. Returns the outputs and the end
    time and distance."""
    outs = []
    t, d = t0, odom0
    for _ in range(ticks):
        t += DT
        d += step
        outs.append(ctl.tick(_lp_inp(t, d, **kw)))
    return outs, t, d


# ------------------------------------------------------ local path: happy


def test_exit_indoor_happy_path_completes_on_distance():
    ctl, first = _started()
    assert first.v_cmd == pytest.approx(0.30)
    assert first.yaw_cmd == 0.0
    assert first.target_heading_deg == pytest.approx(90.0)
    outs, _, _ = _drive(ctl, 0.0, 0.0, 200, 0.03)
    states = [o.state for o in outs]
    assert LocalPathState.COMPLETE in states
    done = outs[states.index(LocalPathState.COMPLETE)]
    assert done.exit_reason == "complete"
    assert done.v_cmd == 0.0
    assert 3.9 <= done.travelled_m <= 4.0 + 0.30
    for o in outs[: states.index(LocalPathState.COMPLETE)]:
        assert o.v_cmd > 0.0
        assert o.yaw_cmd == 0.0
        assert o.target_heading_deg == pytest.approx(90.0)
    # Stays done and neutral without a fresh START.
    assert all(o.v_cmd == 0.0 for o in outs[states.index(LocalPathState.COMPLETE):])


def test_speed_ramps_down_near_the_end():
    ctl, _ = _started()
    outs, _, _ = _drive(ctl, 0.0, 0.0, 120, 0.03)
    running = [o for o in outs if o.state is LocalPathState.RUNNING]
    assert running[0].v_cmd == pytest.approx(0.30)
    assert running[-1].v_cmd < 0.30
    assert running[-1].v_cmd >= 0.15


def test_enter_indoor_does_not_need_charger_confirmation():
    plan = LocalPathPlan(ENTER_INDOOR, 3.0, 90.0)
    ctl = LocalPathController(plan)
    out = ctl.tick(_lp_inp(0.0, request=START, charger_lead_unplugged_confirmed=False))
    assert out.state is LocalPathState.RUNNING


def test_idle_without_start_is_neutral():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0))
    assert out.state is LocalPathState.IDLE
    assert out.v_cmd == 0.0
    assert out.target_heading_deg is None


def test_waypoints_steer_the_target_heading():
    # Path frame: +x along 90 deg, +y to the right. A waypoint 2 m ahead and
    # 1 m right bears 90 + atan2(1, 2) = 116.57 deg.
    plan = _exit_plan(distance=4.0, heading=90.0, waypoints=[(2.0, 1.0), (4.0, 1.0)])
    ctl = LocalPathController(plan)
    out = ctl.tick(_lp_inp(0.0, request=START))
    assert out.state is LocalPathState.RUNNING
    assert out.target_heading_deg == pytest.approx(116.565, abs=0.01)


def test_cancel_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.03, request=LegRequest.CANCEL))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "cancel"
    assert out.v_cmd == 0.0


def test_restart_after_abort_needs_start():
    ctl, _ = _started()
    ctl.tick(_lp_inp(DT, 0.03, request=LegRequest.CANCEL))
    assert ctl.tick(_lp_inp(0.2, 0.03)).state is LocalPathState.ABORTED
    out = ctl.tick(_lp_inp(0.3, 0.03, request=START))
    assert out.state is LocalPathState.RUNNING
    assert out.travelled_m == 0.0


# ------------------------------------------------- local path: fail closed


@pytest.mark.parametrize("confirm", [False, None, "yes", 1])
def test_exit_indoor_refused_without_strict_unplug_confirmation(confirm):
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, charger_lead_unplugged_confirmed=confirm))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "start_refused:charger_lead_unplugged_not_confirmed"
    assert out.v_cmd == 0.0


def test_narrow_door_refuses_start():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, free_lane_m=1.20))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "start_refused:lane_too_narrow"


def test_lane_exactly_at_minimum_is_allowed():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, free_lane_m=1.25))
    assert out.state is LocalPathState.RUNNING


def test_narrow_lane_mid_run_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.03, free_lane_m=1.1))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "lane_too_narrow"
    assert out.v_cmd == 0.0


def test_forward_obstacle_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.03, forward_clear_m=0.6))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "forward_blocked"


def test_overhead_below_limit_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.03, overhead_clearance_m=1.40))
    assert out.exit_reason == "overhead_blocked"


def test_overhead_unmeasured_refuses_start():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, overhead_clearance_m=None))
    assert out.exit_reason == "start_refused:overhead_unknown"


def test_overhead_unmeasured_allowed_when_not_required():
    cfg = LocalPathConfig(require_overhead_measurement=False)
    ctl = LocalPathController(_exit_plan(), cfg)
    out = ctl.tick(_lp_inp(0.0, request=START, overhead_clearance_m=None))
    assert out.state is LocalPathState.RUNNING


def test_stale_bev_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(1.0, 0.3, bev_stamp=0.0))
    assert out.exit_reason == "bev_stale"


def test_odom_stall_aborts_while_commanding():
    ctl, _ = _started()
    # Odometry frozen at 0 while the controller asks for 0.30 m/s.
    outs, _, _ = _drive(ctl, 0.0, 0.0, 30, 0.0)
    states = [o.state for o in outs]
    assert LocalPathState.ABORTED in states
    idx = states.index(LocalPathState.ABORTED)
    assert outs[idx].exit_reason == "odom_stall"
    # Not before the 1.5 s window.
    assert (idx + 1) * DT >= 1.5 - 1e-9
    assert all(o.state is LocalPathState.RUNNING for o in outs[:idx])
    assert outs[idx].v_cmd == 0.0


def test_slow_but_moving_odometry_is_not_a_stall():
    ctl, _ = _started()
    outs, _, _ = _drive(ctl, 0.0, 0.0, 40, 0.004)
    assert all(o.state is LocalPathState.RUNNING for o in outs)


def test_stale_odometry_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(1.0, 0.3, odom_stamp=0.2))
    assert out.exit_reason == "odom_stale"


def test_missing_odometry_refuses_start():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, odom_distance_m=None))
    assert out.exit_reason == "start_refused:odom_missing"


def test_odometry_going_backwards_aborts():
    ctl, _ = _started()
    ctl.tick(_lp_inp(DT, 0.5))
    out = ctl.tick(_lp_inp(2 * DT, 0.3))
    assert out.exit_reason == "odom_regressed"


def test_distance_cap_aborts_on_overshoot():
    ctl, _ = _started()
    # One jump past distance + overshoot cap (4.0 + 0.30).
    out = ctl.tick(_lp_inp(DT, 4.5))
    assert out.state is LocalPathState.ABORTED
    assert out.exit_reason == "distance_cap"
    assert out.v_cmd == 0.0


def test_timeout_aborts():
    cfg = LocalPathConfig(timeout_s=2.0)
    ctl, _ = _started(cfg=cfg)
    outs, _, _ = _drive(ctl, 0.0, 0.0, 25, 0.01)
    reasons = [o.exit_reason for o in outs if o.state is LocalPathState.ABORTED]
    assert reasons and reasons[0] == "timeout"


def test_stale_heading_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.03, heading_fresh=False))
    assert out.exit_reason == "heading_stale"


def test_start_heading_error_refuses():
    ctl = LocalPathController(_exit_plan(heading=90.0))
    out = ctl.tick(_lp_inp(0.0, request=START, heading=120.0))
    assert out.exit_reason == "start_refused:start_heading_error"


def test_heading_divergence_aborts():
    ctl, _ = _started()
    out = ctl.tick(_lp_inp(DT, 0.0, heading=140.0))
    assert out.exit_reason == "heading_diverged"


def test_cross_track_drift_aborts():
    # Heading 20 deg right of the path for a while drifts the robot sideways.
    ctl, _ = _started(plan=_exit_plan(distance=6.0))
    outs, _, _ = _drive(ctl, 0.0, 0.0, 50, 0.03, heading=110.0)
    reasons = [o.exit_reason for o in outs if o.state is LocalPathState.ABORTED]
    assert reasons and reasons[0] == "cross_track"


def test_person_hold_holds_neutral_and_needs_resume():
    ctl, _ = _started()
    t, d = DT, 0.03
    out = ctl.tick(_lp_inp(t, d, person_hold_active=True))
    assert out.state is LocalPathState.HOLDING
    assert out.hold_reason == "person_hold"
    assert out.v_cmd == 0.0
    # Held for longer than the stall window with frozen odometry: no stall.
    for _ in range(30):
        t += DT
        out = ctl.tick(_lp_inp(t, d, person_hold_active=True))
        assert out.state is LocalPathState.HOLDING
        assert out.v_cmd == 0.0
    # Hold clears: still held until the operator resumes.
    t += DT
    out = ctl.tick(_lp_inp(t, d))
    assert out.state is LocalPathState.HOLDING
    assert out.hold_reason == "awaiting_resume"
    assert out.v_cmd == 0.0
    # RESUME while the hold is back: refused, still neutral.
    t += DT
    out = ctl.tick(_lp_inp(t, d, request=LegRequest.RESUME, person_hold_active=True))
    assert out.state is LocalPathState.HOLDING
    t += DT
    out = ctl.tick(_lp_inp(t, d, request=LegRequest.RESUME))
    assert out.state is LocalPathState.RUNNING
    assert out.v_cmd > 0.0


def test_resume_refused_while_lane_blocked():
    ctl, _ = _started()
    ctl.tick(_lp_inp(DT, 0.03, person_hold_active=True))
    out = ctl.tick(_lp_inp(2 * DT, 0.03, request=LegRequest.RESUME, forward_clear_m=0.5))
    assert out.state is LocalPathState.HOLDING
    assert out.v_cmd == 0.0
    assert out.status["refused"] == "resume_refused:forward_blocked"


def test_person_hold_at_start_refuses():
    ctl = LocalPathController(_exit_plan())
    out = ctl.tick(_lp_inp(0.0, request=START, person_hold_active=True))
    assert out.exit_reason == "start_refused:person_hold_active"


@pytest.mark.parametrize(
    "plan",
    [
        LocalPathPlan("DRIVE_RTK", 3.0, 90.0),
        LocalPathPlan(EXIT_INDOOR, 0.0, 90.0),
        LocalPathPlan(EXIT_INDOOR, 50.0, 90.0),
        LocalPathPlan(EXIT_INDOOR, float("nan"), 90.0),
        LocalPathPlan(EXIT_INDOOR, 3.0, float("inf")),
        LocalPathPlan(EXIT_INDOOR, 3.0, 90.0, ((1.0, float("nan")),)),
    ],
)
def test_bad_plan_is_rejected(plan):
    with pytest.raises(ValueError):
        LocalPathController(plan)


# --------------------------------------------------------------- lock run


def _lr_inp(now, odom=0.0, heading=45.0, **kw) -> LockRunInput:
    base = dict(
        now=now,
        rtk_fix=4,
        gps_fresh=True,
        odom_distance_m=odom,
        odom_stamp=now,
        heading_deg=heading,
        heading_fresh=True,
        bev_stamp=now,
        free_lane_m=3.0,
        forward_clear_m=5.0,
        overhead_clearance_m=3.0,
    )
    base.update(kw)
    return LockRunInput(**base)


class _LockSim:
    """Drives a LockRunController with one GPS epoch per tick."""

    def __init__(self, cfg=None):
        self.ctl = LockRunController(cfg)
        self.t = 0.0
        self.d = 0.0
        self.epoch = 0
        self.outs = []

    def tick(self, step=0.039, speed=0.39, cog=45.0, new_epoch=True, **kw):
        self.t += DT
        self.d += step
        if new_epoch:
            self.epoch += 1
        out = self.ctl.tick(_lr_inp(
            self.t, self.d, gps_epoch=self.epoch, gps_speed_mps=speed,
            gps_cog_deg=cog, **kw,
        ))
        self.outs.append(out)
        return out


def test_lock_run_waits_for_rtk_fixed_neutral():
    ctl = LockRunController()
    out = ctl.tick(_lr_inp(0.0, request=START, rtk_fix=5))
    assert out.state is LockRunState.WAITING_RTK
    assert out.v_cmd == 0.0
    for i in range(1, 20):
        out = ctl.tick(_lr_inp(i * DT, rtk_fix=5))
        assert out.state is LockRunState.WAITING_RTK
        assert out.v_cmd == 0.0


def test_lock_run_rtk_wait_timeout_aborts():
    ctl = LockRunController(LockRunConfig(rtk_wait_timeout_s=2.0))
    ctl.tick(_lr_inp(0.0, request=START, rtk_fix=1))
    out = ctl.tick(_lr_inp(1.9, rtk_fix=1))
    assert out.state is LockRunState.WAITING_RTK
    out = ctl.tick(_lr_inp(2.1, rtk_fix=1))
    assert out.state is LockRunState.ABORTED
    assert out.exit_reason == "rtk_wait_timeout"
    assert out.v_cmd == 0.0


def test_lock_run_stale_gps_is_not_fixed():
    ctl = LockRunController()
    ctl.tick(_lr_inp(0.0, request=START))
    out = ctl.tick(_lr_inp(DT, gps_fresh=False))
    assert out.state is LockRunState.WAITING_RTK
    assert out.v_cmd == 0.0


def test_lock_run_successful_six_epoch_cog_lock():
    sim = _LockSim()
    first = sim.ctl.tick(_lr_inp(0.0, request=START))
    assert first.state is LockRunState.WAITING_RTK
    out = sim.tick(step=0.0, speed=0.0)  # fix seen: starts driving
    assert out.state is LockRunState.DRIVING
    assert out.v_cmd == pytest.approx(0.39)
    assert out.yaw_cmd == 0.0
    assert out.target_heading_deg == pytest.approx(45.0)

    fed = []
    cogs = [44.0, 46.0, 45.5, 43.0, 47.0, 45.0]
    for cog in cogs:
        out = sim.tick(cog=cog)
        assert out.state is LockRunState.DRIVING
        assert out.v_cmd == pytest.approx(0.39)
        assert out.cog_epoch is not None
        fed.append(out.cog_epoch["cog_deg"])
    assert fed == cogs
    assert out.cog_window_ready is True
    assert out.cog_spread_deg == pytest.approx(4.0, abs=0.01)

    # The aligner (outside) locks on those epochs.
    out = sim.tick(heading_locked=True)
    assert out.state is LockRunState.COMPLETE
    assert out.exit_reason == "heading_locked"
    assert out.v_cmd == 0.0
    assert all(o.displacement_lock_enabled is False for o in sim.outs)


def test_lock_run_five_epochs_not_ready():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    for _ in range(5):
        out = sim.tick()
    assert out.cog_window_ready is False


def test_lock_run_slow_epoch_breaks_the_window():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    for _ in range(5):
        sim.tick()
    out = sim.tick(speed=0.25)
    assert out.cog_epoch is None
    assert out.cog_window_ready is False
    for _ in range(5):
        out = sim.tick()
    assert out.cog_window_ready is False
    out = sim.tick()
    assert out.cog_window_ready is True


def test_lock_run_wide_spread_not_ready():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    for cog in [40.0, 50.0, 45.0, 45.0, 45.0, 45.0]:
        out = sim.tick(cog=cog)
    assert out.cog_spread_deg == pytest.approx(10.0, abs=0.01)
    assert out.cog_window_ready is False


def test_lock_run_cog_spread_wraps_through_north():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START, heading=0.0))
    sim.tick(step=0.0, speed=0.0, heading=0.0)
    for cog in [358.0, 2.0, 359.0, 1.0, 0.0, 357.0]:
        out = sim.tick(cog=cog, heading=0.0)
    assert out.cog_spread_deg == pytest.approx(5.0, abs=0.01)
    assert out.cog_window_ready is True


def test_lock_run_repeated_epoch_counts_once():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    sim.tick()
    for _ in range(10):
        out = sim.tick(new_epoch=False)
        assert out.cog_epoch is None
    assert out.cog_window_ready is False
    assert out.status["cog_epochs_fed"] == 1


def test_lock_run_obstacle_aborts_during_drive():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    sim.tick()
    out = sim.tick(forward_clear_m=0.5)
    assert out.state is LockRunState.ABORTED
    assert out.exit_reason == "forward_blocked"
    assert out.v_cmd == 0.0


def test_lock_run_narrow_lane_aborts_before_driving():
    ctl = LockRunController()
    ctl.tick(_lr_inp(0.0, request=START, rtk_fix=1))
    out = ctl.tick(_lr_inp(DT, free_lane_m=1.0))
    assert out.state is LockRunState.ABORTED
    assert out.exit_reason == "lane_too_narrow"
    assert out.v_cmd == 0.0


def test_lock_run_rtk_loss_pauses_and_clears_window():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    for _ in range(4):
        sim.tick()
    out = sim.tick(rtk_fix=5)
    assert out.state is LockRunState.WAITING_RTK
    assert out.hold_reason == "rtk_lost"
    assert out.v_cmd == 0.0
    assert out.status["cog_window"] == []
    # Stationary while waiting: no stall abort.
    for _ in range(20):
        out = sim.tick(step=0.0, rtk_fix=5)
        assert out.state is LockRunState.WAITING_RTK
    out = sim.tick(step=0.0)
    assert out.state is LockRunState.DRIVING
    assert out.target_heading_deg == pytest.approx(45.0)


def test_lock_run_distance_without_lock_aborts():
    sim = _LockSim(LockRunConfig(max_lock_distance_m=1.0))
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    # Wide COG so no lock ever arrives.
    for i in range(40):
        out = sim.tick(cog=30.0 if i % 2 else 60.0)
        if out.state is not LockRunState.DRIVING:
            break
    assert out.state is LockRunState.ABORTED
    assert out.exit_reason == "lock_distance_exceeded"
    assert out.v_cmd == 0.0
    assert out.driven_m >= 1.0


def test_lock_run_default_distance_cap_is_eight_metres():
    assert LockRunConfig().max_lock_distance_m == 8.0
    assert LockRunConfig().creep_speed_mps == pytest.approx(0.39)


def test_lock_run_person_hold_then_resume():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    sim.tick()
    out = sim.tick(step=0.0, person_hold_active=True)
    assert out.state is LockRunState.HOLDING
    assert out.v_cmd == 0.0
    for _ in range(20):
        out = sim.tick(step=0.0, person_hold_active=True)
        assert out.state is LockRunState.HOLDING
    out = sim.tick(step=0.0)
    assert out.state is LockRunState.HOLDING
    assert out.hold_reason == "awaiting_resume"
    out = sim.tick(step=0.0, request=LegRequest.RESUME)
    assert out.state is LockRunState.WAITING_RTK
    assert out.v_cmd == 0.0
    out = sim.tick(step=0.0)
    assert out.state is LockRunState.DRIVING


def test_lock_run_odom_stall_aborts():
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    sim.tick(step=0.0, speed=0.0)
    for _ in range(30):
        out = sim.tick(step=0.0, speed=0.0)
        if out.state is not LockRunState.DRIVING:
            break
    assert out.exit_reason == "odom_stall"


def test_lock_run_already_locked_completes_without_driving():
    ctl = LockRunController()
    out = ctl.tick(_lr_inp(0.0, request=START, heading_locked=True))
    assert out.state is LockRunState.COMPLETE
    assert out.exit_reason == "already_locked"
    assert out.v_cmd == 0.0


def test_lock_run_never_enables_displacement_lock():
    assert DISPLACEMENT_LOCK_ENABLED is False
    names = {f.name for f in dataclasses.fields(LockRunConfig)}
    assert not any("displacement" in n for n in names)
    sim = _LockSim()
    sim.ctl.tick(_lr_inp(0.0, request=START))
    for _ in range(10):
        sim.tick()
    sim.tick(forward_clear_m=0.1)
    assert sim.outs
    assert all(o.displacement_lock_enabled is False for o in sim.outs)
    assert all(o.status["displacement_lock_enabled"] is False for o in sim.outs)


def test_lock_run_creep_below_cog_speed_is_rejected():
    with pytest.raises(ValueError):
        LockRunConfig(creep_speed_mps=0.25)
