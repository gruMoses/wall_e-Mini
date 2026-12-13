"""Shadow-only TorqueGuard: launch/regen immunity, detections, wiring.

Never asserts a motor cut — the detector has no cut path. Controller tests
prove left/right bytes and armed stay unchanged when a shadow event fires.
"""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.append(str(Path(__file__).resolve().parents[2]))

from pi_app.app.log_gating import build_log_obj
from pi_app.control.controller import Controller, RCInputs
from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_PULSE_WIDTH_US
from pi_app.control.safety import SafetyParams
from pi_app.control.torque_guard import (
    ASYMMETRIC_DRAG,
    IMPACT_BUMP,
    STALL_SNAG,
    TorqueGuard,
    TorqueGuardConfig,
)
from pi_app.tests.test_log_fields import _base_kwargs

try:
    import flask  # noqa: F401
except ImportError:
    flask = None

NEUTRAL = CENTER_OUTPUT_VALUE


def _cfg(**kw) -> TorqueGuardConfig:
    return TorqueGuardConfig(**kw)


def _step(
    tg: TorqueGuard,
    now: float,
    *,
    left: int = NEUTRAL,
    right: int = NEUTRAL,
    i_l: float | None = 3.0,
    i_r: float | None = 3.0,
    rpm_l: float | None = 8000.0,
    rpm_r: float | None = 8000.0,
    speed: float | None = 0.5,
    pitch: float | None = 2.0,
    armed: bool = True,
    mode: str = "MANUAL",
    rpm_plausible: bool = True,
    sample_ts: float | None = None,
):
    telem = {
        "left_rpm": rpm_l,
        "right_rpm": rpm_r,
        "left_current_a": i_l,
        "right_current_a": i_r,
        "speed_mps": speed,
        "l_motor_a": i_l,
        "r_motor_a": i_r,
    }
    return tg.update(
        now, left, right, telem, pitch, armed, mode, rpm_plausible,
        sample_ts=sample_ts,
    )


class TestLaunchAndRegenImmunity(unittest.TestCase):
    def test_brief_35a_launch_breakaway_does_not_trigger(self):
        tg = TorqueGuard(_cfg())
        # First command: 35 A / ~0 eRPM for 0.15 s (1–2 ticks), then tracking.
        ev = _step(tg, 0.00, left=200, right=200, i_l=35.0, i_r=34.0,
                   rpm_l=80, rpm_r=90, speed=0.01)
        self.assertIsNone(ev)
        ev = _step(tg, 0.10, left=200, right=200, i_l=35.0, i_r=33.0,
                   rpm_l=400, rpm_r=500, speed=0.04)
        self.assertIsNone(ev)
        ev = _step(tg, 0.20, left=200, right=200, i_l=4.0, i_r=4.0,
                   rpm_l=11000, rpm_r=11100, speed=0.72)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_zero_throttle_regen_braking_does_not_trigger(self):
        tg = TorqueGuard(_cfg())
        # High current at cmd=126 (stick released / regen). Must not snag.
        for i in range(12):
            ev = _step(
                tg, i * 0.05,
                left=NEUTRAL, right=NEUTRAL,
                i_l=30.0, i_r=28.0,
                rpm_l=6000, rpm_r=5800, speed=0.40,
            )
            self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_stale_none_vesc_resets_without_false_trip(self):
        tg = TorqueGuard(_cfg())
        # Build a stall streak, then drop telemetry — must reset, not fire.
        _step(tg, 0.0, left=200, right=200, i_l=4.0, i_r=4.0,
              rpm_l=10000, rpm_r=10000, speed=0.7)
        # Past launch grace, start a snag streak.
        _step(tg, 0.70, left=200, right=200, i_l=22.0, i_r=22.0,
              rpm_l=50, rpm_r=40, speed=0.01)
        ev = tg.update(1.00, 200, 200, None, 2.0, True, "MANUAL", True)
        self.assertIsNone(ev)
        # Recovery: without reset, stall_start=0.70 would trip at persist
        # 0.40 (t>=1.10). Advance past that window but stay inside the
        # post-recovery launch grace (0.60 s from 1.10).
        ev = _step(tg, 1.10, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01)
        self.assertIsNone(ev)
        ev = _step(tg, 1.55, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_none_imu_pitch_does_not_false_trip(self):
        tg = TorqueGuard(_cfg())
        ev = _step(tg, 0.0, left=180, right=180, pitch=None)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)


class TestPositiveDetections(unittest.TestCase):
    def test_stall_snag_fires_after_persist(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=200, right=200, i_l=4.0, i_r=4.0,
              rpm_l=11000, rpm_r=11000, speed=0.7)
        # Past launch grace: high I, eRPM lagging commanded ~11560.
        _step(tg, 0.70, left=200, right=200, i_l=22.0, i_r=21.0,
              rpm_l=80, rpm_r=70, speed=0.01)
        ev = _step(tg, 1.15, left=200, right=200, i_l=22.0, i_r=21.0,
                   rpm_l=80, rpm_r=70, speed=0.01)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], STALL_SNAG)
        self.assertEqual(tg.get_status()["events_by_type"][STALL_SNAG], 1)

    def test_impact_bump_fires_on_spike_plus_erpm_drop(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=206, right=206, i_l=4.0, i_r=4.0,
              rpm_l=12000, rpm_r=12000, speed=0.80)
        ev = _step(tg, 0.05, left=206, right=206, i_l=32.0, i_r=30.0,
                   rpm_l=2500, rpm_r=2600, speed=0.80)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], IMPACT_BUMP)

    def test_impact_ignores_stick_release(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=206, right=206, i_l=4.0, i_r=4.0,
              rpm_l=12000, rpm_r=12000, speed=0.80)
        # Stick dumped toward neutral: braking, not a bump.
        ev = _step(tg, 0.05, left=NEUTRAL, right=NEUTRAL, i_l=32.0, i_r=30.0,
                   rpm_l=2500, rpm_r=2600, speed=0.80)
        self.assertIsNone(ev)

    def test_asymmetric_drag_fires_after_persist(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=176, right=176, i_l=4.0, i_r=4.0,
              rpm_l=8000, rpm_r=8100, speed=0.55)
        _step(tg, 0.10, left=176, right=176, i_l=22.0, i_r=3.0,
              rpm_l=8000, rpm_r=8100, speed=0.55)
        ev = _step(tg, 0.55, left=176, right=176, i_l=22.0, i_r=3.0,
                   rpm_l=8000, rpm_r=8100, speed=0.55)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], ASYMMETRIC_DRAG)
        self.assertGreaterEqual(ev["diff_a"], 12.0)

    def test_cooldown_suppresses_repeat_and_ring_buffer_caps(self):
        tg = TorqueGuard(_cfg(event_cooldown_s=2.0, max_events=3, launch_grace_s=0.0,
                              snag_persist_s=0.05))
        n_fire = 0
        for i in range(8):
            ev = _step(tg, 1.0 + i * 0.10, left=200, right=200,
                       i_l=22.0, i_r=22.0, rpm_l=40, rpm_r=40, speed=0.01)
            if ev is not None:
                n_fire += 1
        self.assertEqual(n_fire, 1)  # cooldown holds the rest
        self.assertEqual(tg.get_status()["events_by_type"][STALL_SNAG], 1)

        tg2 = TorqueGuard(_cfg(event_cooldown_s=0.0, max_events=3, launch_grace_s=0.0,
                               snag_persist_s=0.05))
        for i in range(8):
            _step(tg2, 1.0 + i * 0.10, left=200, right=200,
                  i_l=22.0, i_r=22.0, rpm_l=40, rpm_r=40, speed=0.01)
        st = tg2.get_status()
        self.assertGreaterEqual(st["events_total"], 4)
        self.assertEqual(len(st["recent_events"]), 3)

    def test_disarm_resets_accumulators(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=200, right=200, i_l=4.0, i_r=4.0,
              rpm_l=10000, rpm_r=10000, speed=0.7)
        _step(tg, 0.70, left=200, right=200, i_l=22.0, i_r=22.0,
              rpm_l=50, rpm_r=40, speed=0.01)
        ev = _step(tg, 0.90, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01, armed=False)
        self.assertIsNone(ev)
        # Re-arm into the same snag. Without reset, stall_start=0.70 would
        # trip at persist 0.40 (t>=1.10) and launch grace would already be
        # over. Advance past that window; stay inside post-rearm grace.
        ev = _step(tg, 1.00, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01, armed=True)
        self.assertIsNone(ev)
        ev = _step(tg, 1.45, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01, armed=True)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_log_only_forced_even_when_config_says_false(self):
        tg = TorqueGuard(_cfg(log_only=False))
        self.assertTrue(tg.log_only)
        self.assertTrue(tg.get_status()["log_only"])
        self.assertFalse(tg.get_status()["active_cut_enabled"])
        self.assertFalse(hasattr(tg, "cut_motors"))

    def test_get_status_and_tick_telem_are_json_serializable(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=180, right=180)
        json.dumps(tg.get_status())
        json.dumps(tg.get_tick_telem())

    def test_build_log_obj_carries_torque_guard(self):
        telem = {"torque_guard": {"log_only": True, "n_events": 0, "last": None}}
        obj = build_log_obj(**_base_kwargs(telem=telem))
        self.assertEqual(obj["torque_guard"]["log_only"], True)

    def test_reverse_stall_fires_after_persist(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=50, right=50, i_l=-4.0, i_r=-4.0,
              rpm_l=-11000, rpm_r=-11000, speed=0.7)
        _step(tg, 0.70, left=50, right=50, i_l=-22.0, i_r=-21.0,
              rpm_l=-80, rpm_r=-70, speed=0.01)
        ev = _step(tg, 1.15, left=50, right=50, i_l=-22.0, i_r=-21.0,
                   rpm_l=-80, rpm_r=-70, speed=0.01)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], STALL_SNAG)
        self.assertFalse(ev["is_pivot"])
        self.assertTrue(ev["rpm_plausible"])

    def test_is_pivot_and_rpm_plausible_on_events(self):
        tg = TorqueGuard(_cfg(launch_grace_s=0.0, snag_persist_s=0.05,
                              event_cooldown_s=0.0))
        _step(tg, 0.0, left=200, right=50, i_l=22.0, i_r=-22.0,
              rpm_l=40, rpm_r=-40, speed=0.01, rpm_plausible=False)
        ev = _step(tg, 0.10, left=200, right=50, i_l=22.0, i_r=-22.0,
                   rpm_l=40, rpm_r=-40, speed=0.01, rpm_plausible=False)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], STALL_SNAG)
        self.assertTrue(ev["is_pivot"])
        self.assertFalse(ev["rpm_plausible"])
        self.assertIn("is_pivot", ev)
        self.assertIn("rpm_plausible", ev)

    def test_nan_inf_inputs_do_not_trip(self):
        tg = TorqueGuard(_cfg())
        nan, inf = float("nan"), float("inf")
        ev = _step(tg, 0.0, left=200, right=200,
                   i_l=nan, i_r=inf, rpm_l=-inf, rpm_r=nan, speed=nan, pitch=inf)
        self.assertIsNone(ev)
        ev = tg.update(nan, 200, 200, {
            "left_rpm": 8000, "right_rpm": 8000,
            "left_current_a": 4.0, "right_current_a": 4.0, "speed_mps": 0.5,
        }, 2.0, True, "MANUAL", True)
        self.assertIsNone(ev)
        ev = tg.update(0.1, 200, 200, {
            "left_rpm": inf, "right_rpm": nan,
            "left_current_a": nan, "right_current_a": inf, "speed_mps": inf,
        }, nan, True, "MANUAL", True)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_dt_le_zero_resets_without_trip(self):
        tg = TorqueGuard(_cfg(launch_grace_s=0.0, snag_persist_s=0.05))
        _step(tg, 1.00, left=200, right=200, i_l=22.0, i_r=22.0,
              rpm_l=40, rpm_r=40, speed=0.01)
        ev = _step(tg, 0.50, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=40, rpm_r=40, speed=0.01)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_dt_above_max_resets_without_false_trip(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, left=200, right=200, i_l=4.0, i_r=4.0,
              rpm_l=10000, rpm_r=10000, speed=0.7)
        _step(tg, 0.70, left=200, right=200, i_l=22.0, i_r=22.0,
              rpm_l=50, rpm_r=40, speed=0.01)
        # Gap > max_dt_s (1.0): streaks must reset. Without reset, persist
        # from 0.70 would already be overdue.
        ev = _step(tg, 2.20, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01)
        self.assertIsNone(ev)
        ev = _step(tg, 2.55, left=200, right=200, i_l=22.0, i_r=22.0,
                   rpm_l=50, rpm_r=40, speed=0.01)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)

    def test_held_sample_ts_skips_impact_and_uses_sample_dt(self):
        tg = TorqueGuard(_cfg())
        _step(tg, 0.0, sample_ts=0.0, left=206, right=206,
              i_l=4.0, i_r=4.0, rpm_l=12000, rpm_r=12000, speed=0.80)
        # Held poll, enormous drop — must not evaluate IMPACT_BUMP.
        ev = _step(tg, 0.033, sample_ts=0.0, left=206, right=206,
                   i_l=32.0, i_r=30.0, rpm_l=2500, rpm_r=2600, speed=0.80)
        self.assertIsNone(ev)
        # Fresh sample: Δrpm=1200 over sample_dt=50 ms → 24 k eRPM/s (below
        # 28 k). tick_dt from 0.033 is 17 ms → 70 k, which would false-trip.
        ev = _step(tg, 0.050, sample_ts=0.050, left=206, right=206,
                   i_l=32.0, i_r=30.0, rpm_l=10800, rpm_r=10800, speed=0.80)
        self.assertIsNone(ev)
        self.assertEqual(tg.get_status()["events_total"], 0)
        # Real collapse over the same 50 ms sample_dt must still fire.
        _step(tg, 0.10, sample_ts=0.10, left=206, right=206,
              i_l=4.0, i_r=4.0, rpm_l=12000, rpm_r=12000, speed=0.80)
        ev = _step(tg, 0.15, sample_ts=0.15, left=206, right=206,
                   i_l=32.0, i_r=30.0, rpm_l=2500, rpm_r=2600, speed=0.80)
        self.assertIsNotNone(ev)
        self.assertEqual(ev["type"], IMPACT_BUMP)
        decel = ev["detail"]["left"]["decel_erpm_s"]
        self.assertAlmostEqual(decel, (12000 - 2500) / 0.05, delta=1.0)

    def test_config_does_not_duplicate_vesc_kinematics(self):
        from config import TorqueGuardConfig as Cfg, VescConfig
        cfg = Cfg()
        for name in ("max_erpm", "motor_poles", "drive_gear_ratio",
                     "wheel_radius_m", "wheel_ground_scale"):
            self.assertFalse(hasattr(cfg, name), name)
        class FakeVesc:
            max_erpm = 12345
            motor_poles = 14
            drive_gear_ratio = 34.2857142857
            wheel_radius_m = 0.18415
            wheel_ground_scale = 0.815
        tg = TorqueGuard(_cfg(), vesc=FakeVesc())
        self.assertEqual(tg._max_erpm, 12345)
        vesc = VescConfig()
        tg2 = TorqueGuard(_cfg())
        self.assertEqual(tg2._max_erpm, vesc.max_erpm)
        self.assertEqual(tg2._wheel_ground_scale, vesc.wheel_ground_scale)


class _StallMotor:
    """VESC that can switch from cruise telemetry to a sustained snag."""

    def __init__(self):
        self.commands: list[tuple[int, int]] = []
        self.stops = 0
        self.snag = False

    def set_tracks(self, left_byte: int, right_byte: int) -> None:
        self.commands.append((left_byte, right_byte))

    def stop(self) -> None:
        self.stops += 1

    def get_telemetry(self):
        class T:
            pass
        t = T()
        if self.snag:
            t.left_rpm = 40
            t.right_rpm = 35
            t.left_current_a = 28.0
            t.right_current_a = 27.0
        else:
            t.left_rpm = 11000
            t.right_rpm = 11000
            t.left_current_a = 4.0
            t.right_current_a = 4.0
        t.voltage_v = 52.0
        t.timestamp = 0.0
        t.left_status_age_s = 0.01
        t.right_status_age_s = 0.01
        t.rx_thread_alive = True
        t.left_duty_cycle = 0.4
        t.right_duty_cycle = 0.4
        return t


class TestControllerShadowMode(unittest.TestCase):
    def test_shadow_event_does_not_change_motor_bytes_or_armed(self):
        motor = _StallMotor()
        clock = {"t": 100.0}

        def mono():
            return clock["t"]

        with patch("pi_app.control.controller.time.monotonic", mono):
            ctrl = Controller(
                motor_driver=motor,
                safety_params=SafetyParams(arm_high_persist_s=0.0),
            )
            # Tighten persist so the test stays short; still shadow-only.
            ctrl._torque_guard = TorqueGuard(_cfg(
                launch_grace_s=0.15, snag_persist_s=0.20, event_cooldown_s=0.0,
            ))
            rc_arm = RCInputs(
                ch1_us=MAX_PULSE_WIDTH_US, ch2_us=MAX_PULSE_WIDTH_US,
                ch3_us=1900, ch4_us=1000, ch5_us=1000,
                last_update_mono_s=0.0,
            )
            cmd, _, telem = ctrl.process(rc_arm, now_epoch_s=0.0)
            self.assertTrue(cmd.is_armed)
            self.assertNotEqual(cmd.left_byte, NEUTRAL)
            pre_left, pre_right = cmd.left_byte, cmd.right_byte
            pre_armed = cmd.is_armed
            motor.snag = True
            saw_event = False
            last_cmd = cmd
            for _ in range(16):
                clock["t"] += 0.05
                ctrl._telem_last_poll = 0.0
                last_cmd, _, telem = ctrl.process(rc_arm, now_epoch_s=clock["t"])
                tg = telem.get("torque_guard") or {}
                if (tg.get("last") == STALL_SNAG) or (tg.get("n_events", 0) > 0):
                    saw_event = True
                    break
            self.assertTrue(saw_event, f"no shadow stall: {telem.get('torque_guard')}")
            self.assertEqual(last_cmd.left_byte, pre_left)
            self.assertEqual(last_cmd.right_byte, pre_right)
            self.assertEqual(last_cmd.is_armed, pre_armed)
            self.assertTrue(last_cmd.is_armed)
            self.assertFalse(last_cmd.emergency_active)
            self.assertEqual(motor.commands[-1], (pre_left, pre_right))

    def test_impact_uses_sample_dt_at_30hz_loop_50ms_poll(self):
        """Control loop 30 Hz, VESC poll 50 ms: decel is Δrpm/sample_dt.

        A 1200 eRPM drop over ~67 ms (two 33 ms ticks) is 18 k eRPM/s —
        below the 28 k threshold. Dividing by tick_dt (~33 ms) would be
        36 k and false-trigger. Held ticks between polls must not fire.
        """
        motor = _CadenceMotor()
        clock = {"t": 100.0}
        dt_loop = 1.0 / 30.0

        def mono():
            return clock["t"]

        with patch("pi_app.control.controller.time.monotonic", mono):
            ctrl = Controller(
                motor_driver=motor,
                safety_params=SafetyParams(arm_high_persist_s=0.0),
            )
            rc_arm = RCInputs(
                ch1_us=MAX_PULSE_WIDTH_US, ch2_us=MAX_PULSE_WIDTH_US,
                ch3_us=1900, ch4_us=1000, ch5_us=1000,
                last_update_mono_s=0.0,
            )
            # Cruise until slew is up and a VESC sample is paired.
            for _ in range(24):
                ctrl.process(rc_arm, now_epoch_s=clock["t"])
                clock["t"] += dt_loop
            self.assertGreaterEqual(motor.polls, 2)
            self.assertEqual(ctrl._torque_guard.get_status()["events_total"], 0)

            motor.phase = "modest"
            modest_events = 0
            for _ in range(6):
                _, _, telem = ctrl.process(rc_arm, now_epoch_s=clock["t"])
                tg = telem.get("torque_guard") or {}
                modest_events = max(modest_events, int(tg.get("n_events") or 0))
                clock["t"] += dt_loop
            self.assertEqual(modest_events, 0)

            motor.phase = "cruise"
            for _ in range(8):
                ctrl.process(rc_arm, now_epoch_s=clock["t"])
                clock["t"] += dt_loop

            motor.phase = "impact"
            saw = False
            last_ev = None
            sample_before = ctrl._tg_raw_sample_ts
            for _ in range(6):
                _, _, telem = ctrl.process(rc_arm, now_epoch_s=clock["t"])
                tg = telem.get("torque_guard") or {}
                if tg.get("last") == IMPACT_BUMP or (tg.get("n_events") or 0) > 0:
                    saw = True
                    last_ev = ctrl._torque_guard.get_status()["last_event"]
                    break
                clock["t"] += dt_loop
            self.assertTrue(saw, "real 50 ms-scale collapse must fire IMPACT_BUMP")
            self.assertEqual(last_ev["type"], IMPACT_BUMP)
            sample_after = ctrl._tg_raw_sample_ts
            self.assertIsNotNone(sample_before)
            self.assertIsNotNone(sample_after)
            sample_dt = sample_after - sample_before
            self.assertGreater(sample_dt, 0.049)
            self.assertLess(sample_dt, 0.12)
            decel = last_ev["detail"]["left"]["decel_erpm_s"]
            # 7000 eRPM still ≥ impact_min_speed_mps after kinematics.
            expected = (12000.0 - 7000.0) / sample_dt
            self.assertAlmostEqual(decel, expected, delta=1.0)
            # tick_dt at 30 Hz is ~33 ms; using it would ~2x the decel.
            tick_decel = (12000.0 - 7000.0) / dt_loop
            self.assertLess(abs(decel - expected), abs(decel - tick_decel))

    def test_tick_torque_guard_exception_throttled(self):
        motor = _StallMotor()
        ctrl = Controller(
            motor_driver=motor,
            safety_params=SafetyParams(arm_high_persist_s=0.0),
        )

        class Boom:
            def update(self, *a, **k):
                raise RuntimeError("boom")

            def get_tick_telem(self):
                return {}

        ctrl._torque_guard = Boom()
        telem = {"mode": "MANUAL"}
        with patch("pi_app.control.controller._logger") as log:
            for i in range(30):
                ctrl._tick_torque_guard(100.0 + i * (1.0 / 30.0), 200, 200,
                                        telem, True)
            self.assertEqual(log.exception.call_count, 1)
            ctrl._tick_torque_guard(109.5, 200, 200, telem, True)
            self.assertEqual(log.exception.call_count, 1)
            ctrl._tick_torque_guard(110.0, 200, 200, telem, True)
            self.assertEqual(log.exception.call_count, 2)


class _CadenceMotor:
    """VESC stand-in with cruise / modest-drop / impact phases."""

    def __init__(self):
        self.commands: list[tuple[int, int]] = []
        self.stops = 0
        self.phase = "cruise"
        self.polls = 0

    def set_tracks(self, left_byte: int, right_byte: int) -> None:
        self.commands.append((left_byte, right_byte))

    def stop(self) -> None:
        self.stops += 1

    def get_telemetry(self):
        self.polls += 1

        class T:
            pass
        t = T()
        if self.phase == "impact":
            # Stay above impact_min_speed_mps (~0.40) after eRPM→m/s.
            t.left_rpm = 7000
            t.right_rpm = 7000
            t.left_current_a = 32.0
            t.right_current_a = 30.0
        elif self.phase == "modest":
            t.left_rpm = 10800
            t.right_rpm = 10800
            t.left_current_a = 32.0
            t.right_current_a = 30.0
        else:
            t.left_rpm = 12000
            t.right_rpm = 12000
            t.left_current_a = 4.0
            t.right_current_a = 4.0
        t.voltage_v = 52.0
        t.timestamp = 0.0
        t.left_status_age_s = 0.01
        t.right_status_age_s = 0.01
        t.rx_thread_alive = True
        t.left_duty_cycle = 0.4
        t.right_duty_cycle = 0.4
        return t


@unittest.skipUnless(flask is not None, "flask not installed")
class TestTorqueGuardEndpoint(unittest.TestCase):
    def test_get_returns_status_when_attached(self):
        from config import OakWebViewerConfig
        from pi_app.web.oak_viewer import create_app

        class _Fake:
            def get_torque_guard_status(self):
                return {"enabled": True, "available": True, "log_only": True,
                        "events_total": 0}

        app = create_app(None, OakWebViewerConfig(), controller=_Fake())
        resp = app.test_client().get("/api/torque_guard")
        self.assertEqual(resp.status_code, 200)
        body = resp.get_json()
        self.assertTrue(body["available"])
        self.assertTrue(body["log_only"])

    def test_get_without_controller_is_unavailable(self):
        from config import OakWebViewerConfig
        from pi_app.web.oak_viewer import create_app

        app = create_app(None, OakWebViewerConfig(), controller=None)
        resp = app.test_client().get("/api/torque_guard")
        self.assertEqual(resp.status_code, 200)
        body = resp.get_json()
        self.assertFalse(body["enabled"])
        self.assertFalse(body["available"])


def _synth_log(path: Path, n: int = 50, dt: float = 0.10) -> None:
    t0 = 1_800_000_000.0
    lines = [json.dumps({"type": "session_header", "ts": t0 - 1, "file": str(path)})]
    for i in range(n):
        ts = t0 + i * dt
        lines.append(json.dumps({
            "ts": ts,
            "mode": "MANUAL",
            "safety": {"armed": True, "emergency": False},
            "motor": {"L": 180, "R": 178},
            "vesc": {
                "left_rpm": 9000, "right_rpm": 8900, "speed_mps": 0.60,
                "l_motor_a": 3.2, "r_motor_a": 3.0,
                "rpm_plausible": True,
            },
            "imu": {"pitch_deg": 2.5, "yaw_rate_dps": 0.4},
        }))
    path.write_text("\n".join(lines) + "\n")


class TestAnalyzeTorqueLogsSmoke(unittest.TestCase):
    def test_replay_and_inject_faults_on_synthetic_log(self):
        from tools.analyze_torque_logs import main, replay, iter_ticks, inject_faults, verify_injections

        with tempfile.TemporaryDirectory() as td:
            log = Path(td) / "arm_20261212_synth.log"
            _synth_log(log)
            ticks = iter_ticks(log)
            clean = replay(ticks)
            self.assertEqual(clean["status"]["events_total"], 0)
            mutated, marks = inject_faults(ticks)
            injected = replay(mutated)
            ver = verify_injections(injected, marks)
            self.assertTrue(ver["ok"], ver)
            self.assertEqual(set(ver["latency_s"]), {STALL_SNAG, IMPACT_BUMP, ASYMMETRIC_DRAG})
            out = Path(td) / "report.txt"
            rc = main([str(log), "--inject-faults", "-o", str(out)])
            self.assertEqual(rc, 0)
            text = out.read_text()
            self.assertIn("shadow events: 0", text)
            self.assertIn("ok=True", text)

    def test_replay_preserves_motor_byte_zero(self):
        from tools.analyze_torque_logs import NEUTRAL, _motor_byte
        self.assertEqual(_motor_byte(0), 0)
        self.assertEqual(_motor_byte(0.0), 0)
        self.assertEqual(_motor_byte(None), NEUTRAL)
        self.assertEqual(_motor_byte(180), 180)


if __name__ == "__main__":
    unittest.main()
