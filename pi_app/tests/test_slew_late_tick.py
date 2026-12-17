"""A late control tick cannot pass a held stick in one step (2026-12-17).

The normal slew step scaled with the time since the last tick. After a 0.79 s
freeze (camera Pipeline.start(), stand test 2026-12-17) one tick allowed 197
bytes at 250 bytes/s. A step away from neutral now honours at most
SLEW_ACCEL_MAX_DT_S; a step toward neutral keeps the full time step.
"""

from unittest.mock import patch

import pytest

from config import ObstacleAvoidanceConfig, config
from pi_app.control.controller import Controller, RCInputs, SLEW_ACCEL_MAX_DT_S
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.tests.test_pack_guard_controller import PARAMS, GuardMotor, _Relay, _Shutdown

ACCEL = float(config.slew_limiter.manual_accel_bps)
TICK_S = 0.033


def _rc(now, left_us, right_us):
    return RCInputs(ch1_us=left_us, ch2_us=right_us, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                    last_update_mono_s=now)


@pytest.fixture
def rig():
    clock = {"t": 100.0}
    with patch("pi_app.control.controller.time.monotonic", side_effect=lambda: clock["t"]):
        c = Controller(motor_driver=GuardMotor(), arm_relay=_Relay(), shutdown_scheduler=_Shutdown(),
                       safety_params=PARAMS,
                       obstacle_avoidance=ObstacleAvoidanceController(ObstacleAvoidanceConfig()))
        c.set_vision_freshness_getter(lambda: {"age_s": 0.05, "stale": False, "seq": 1,
                                               "seq_stuck_packets": 0, "session_seen": True})

        def tick(left_us, right_us, dt=TICK_S):
            clock["t"] += dt
            c.set_obstacle_data(5.0, 0.05)
            cmd, _, _ = c.process(_rc(clock["t"], left_us, right_us), now_epoch_s=clock["t"])
            return cmd.left_byte, cmd.right_byte

        tick(1500, 1500)
        assert c.is_armed
        yield c, tick


def _moved_then_neutral(tick):
    """Leave the snap_first_command state (motion seen), back at neutral."""
    for _ in range(10):
        tick(1900, 1900)
    for _ in range(30):
        out = tick(1500, 1500)
    assert out == (126, 126)


@pytest.mark.parametrize("stick", [(1900, 1900), (1100, 1100), (1900, 1100)],
                         ids=["forward", "reverse", "pivot"])
def test_a_late_tick_from_neutral_moves_at_most_the_bounded_step(rig, stick):
    c, tick = rig
    _moved_then_neutral(tick)
    out = tick(*stick, dt=0.8)
    cap = ACCEL * SLEW_ACCEL_MAX_DT_S
    assert out != (126, 126)
    for b in out:
        assert abs(b - 126) <= cap, out


def test_a_late_tick_toward_neutral_stops_at_once(rig):
    c, tick = rig
    for _ in range(60):
        out = tick(1900, 1900)
    assert min(out) > 200
    assert tick(1500, 1500, dt=0.8) == (126, 126)


def test_a_late_reversal_reaches_neutral_and_bounds_the_far_side(rig):
    c, tick = rig
    for _ in range(60):
        out = tick(1100, 1100)
    assert max(out) < 60
    out = tick(1900, 1900, dt=0.8)
    for b in out:
        assert 126 <= b <= 126 + ACCEL * SLEW_ACCEL_MAX_DT_S, out


def test_routine_ticks_are_unchanged(rig):
    """40 ms ticks (routine) ramp at the full rate, as before."""
    c, tick = rig
    _moved_then_neutral(tick)
    outs = [tick(1900, 1900, dt=0.04) for _ in range(5)]
    assert outs[0][0] - 126 == round(ACCEL * 0.04)
    assert outs[-1][0] - 126 >= 5 * round(ACCEL * 0.04) - 1


@pytest.mark.parametrize("prev,out,cap,want", [
    (126, 200, 25.0, 151),   # from neutral
    (126, 50, 25.0, 101),
    (150, 200, 25.0, 175),   # same side: only growth
    (150, 140, 25.0, 140),   # toward neutral passes
    (200, 60, 25.0, 101),    # across neutral: reaches it, far side bounded
    (200, 110, 25.0, 110),   # across, far side within the bound
    (200, 126, 25.0, 126),
])
def test_bound_away_from_neutral(prev, out, cap, want):
    assert Controller._bound_away_from_neutral(prev, out, cap) == want
