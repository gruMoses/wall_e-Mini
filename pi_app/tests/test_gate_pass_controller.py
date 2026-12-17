"""Gate pass Phase 2: Controller, OakDepthReader and config wiring.

docs/gate_pass_design.md sections 5.7 and 10. Every safety invariant of the
wiring has a test here: the watch states hold the robot at neutral in
MANUAL, GATE_PASS exists only while the module drives, every abort reaches
MANUAL on its tick through the slew limiter, the person stop / corridor /
obstacle layer stay live, the IMU hold target is handed over once, and the
idle path costs nothing. The AST guard pins that no autonomous-set decision
in controller.py, main.py or the web layer leaves GATE_PASS out.
"""

from __future__ import annotations

import ast
import math
import time
import dataclasses
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from config import ObstacleAvoidanceConfig
from config import config as app_config
from pi_app.control import gate_pass as gp_mod
from pi_app.control.controller import Controller
from pi_app.control.gate_pass import (
    GatePassConfig,
    GatePassController,
    GatePassState,
    MEASURED_FIELDS,
    gate_pass_config_from,
)
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.control.rpm_plausibility import erpm_to_wheel_mps
from pi_app.tests.test_gate_pass import K, _closed_a, _open_a, closed_gate, open_gate, render_scene
from pi_app.tests.test_pack_guard_controller import PARAMS, GuardMotor, _rc, _Relay, _Shutdown

REPO = Path(__file__).resolve().parents[2]
DT = 0.1
N = CENTER_OUTPUT_VALUE


def _erpm_for(mps: float) -> float:
    vc = app_config.vesc
    per = erpm_to_wheel_mps(
        1000.0,
        motor_poles=int(vc.motor_poles),
        drive_gear_ratio=float(vc.drive_gear_ratio),
        wheel_radius_m=float(vc.wheel_radius_m),
        ground_speed_scale=float(vc.wheel_ground_scale),
    ) / 1000.0
    return mps / per


class WheelMotor(GuardMotor):
    """GuardMotor plus VESC-like wheel telemetry at a settable ground speed."""

    def __init__(self):
        super().__init__()
        self.left_mps = 0.0
        self.right_mps = 0.0

    def stop(self):
        super().stop()
        self.commands.append((N, N))  # the driver's stop is neutral output

    def get_telemetry(self):
        return SimpleNamespace(
            left_rpm=int(round(_erpm_for(self.left_mps))),
            right_rpm=int(round(_erpm_for(self.right_mps))),
            left_status_age_s=0.01,
            right_status_age_s=0.01,
            rx_thread_alive=True,
            pack_low_latched=False,
        )


class FakeImu:
    """ImuSteeringCompensator stand-in: records the hold calls."""

    def __init__(self):
        self.heading = 0.0
        self.yaw_rate = 0.0
        self.stale = False
        self.targets = []
        self.updates = []
        self.imu_reader = None

    def get_heading_deg(self):
        return self.heading

    def get_status(self):
        return SimpleNamespace(
            heading_deg=self.heading, yaw_rate_dps=self.yaw_rate, heading_stale=self.stale,
            is_available=True, pid_error_deg=0.0, pid_p=0.0, pid_i=0.0, pid_d=0.0,
            pid_correction=0.0, target_heading_deg=None,
        )

    def heading_age_s(self, now_s=None):
        return float("inf") if self.stale else 0.02

    def set_target_heading(self, heading_deg, reset_integral_jump_deg=30.0):
        self.targets.append((heading_deg, reset_integral_jump_deg))

    def reset_target_heading(self, defer_while_rotating=False):
        pass

    def update(self, steering_input, dt, defer_capture_while_rotating=False):
        self.updates.append((steering_input, defer_capture_while_rotating))
        return 0.0


class _GateBase(unittest.TestCase):
    """A controller with live (fake) vision, depth, wheels and IMU."""

    def setUp(self):
        self.clock = {"t": 100.0}
        p = patch("pi_app.control.controller.time.monotonic", side_effect=lambda: self.clock["t"])
        p.start()
        self.addCleanup(p.stop)
        self.vision = {"age_s": 0.05, "stale": False, "seq": 1,
                       "seq_stuck_packets": 0, "session_seen": True}
        self.estop = False
        self.corridor = 3.0
        self.depth_age = 0.05
        self.motor = WheelMotor()
        self.imu = FakeImu()
        self.oa = ObstacleAvoidanceController(ObstacleAvoidanceConfig())
        self.c = Controller(
            motor_driver=self.motor, arm_relay=_Relay(), shutdown_scheduler=_Shutdown(),
            safety_params=PARAMS, imu_compensator=self.imu, obstacle_avoidance=self.oa,
        )
        self.c.set_vision_freshness_getter(lambda: dict(self.vision))
        self.c.set_operator_estop_getter(lambda: self.estop)
        self.tick()  # arm
        self.assertTrue(self.c.is_armed)
        for _ in range(6):  # sticks neutral > 0.5 s
            self.tick()

    def tick(self, analysis="keep", rc=None, bt=None, frame_ts="now"):
        self.clock["t"] += DT
        now = self.clock["t"]
        if analysis != "keep":
            if analysis is None:
                self.c.set_gate_pass_analysis(None)
            else:
                self.c.set_gate_pass_analysis({
                    "analysis": analysis,
                    "frame_ts": now if frame_ts == "now" else frame_ts,
                    "pose_source": "fallback", "pose_tilt_deg": 0.0,
                    "build_ms": 2.0, "analyze_ms": 0.4,
                })
        self.c.set_obstacle_data(self.corridor, self.depth_age)
        return self.c.process(_rc(now, **(rc or {})), now_epoch_s=now, bt_override_bytes=bt)

    @property
    def state(self):
        return self.c._gate_pass.state

    def last_out(self):
        return self.motor.commands[-1] if self.motor.commands else (N, N)

    def watch_until_closed(self):
        ok, why = self.c.request_gate_pass_watch()
        self.assertTrue(ok, why)
        self.tick(_closed_a())                     # warming: the BEV starts
        self.assertEqual(self.state, GatePassState.IDLE)
        self.tick(_closed_a())                     # fresh frame after the request
        self.assertEqual(self.state, GatePassState.WATCHING_CLOSED)
        for _ in range(9):
            self.tick(_closed_a())
        self.assertEqual(self.state, GatePassState.WATCHING_OPEN)

    def watch_to_survey(self):
        """WATCH until the pass takes the motors: SURVEY, parked."""
        self.watch_until_closed()
        for _ in range(40):
            _, _, tel = self.tick(_wa())
            if self.state is GatePassState.SURVEY:
                return tel
        self.fail(f"never entered SURVEY: {self.c.get_gate_pass_status()}")

    def survey_to_commit(self, z=2.8):
        """The parked survey (wheels still) on a steady centred lane, until
        COMMITTING. Returns the telemetry of the first COMMITTING tick."""
        self.motor.left_mps = self.motor.right_mps = 0.0
        for _ in range(30):
            cmd, _, tel = self.tick(_wa(z))
            if self.state is GatePassState.COMMITTING:
                return tel
            self.assertEqual(self.state, GatePassState.SURVEY, self.c.get_gate_pass_status())
            self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        self.fail(f"never entered COMMITTING: {self.c.get_gate_pass_status()}")


def _wa(z=2.8, width=2.6, center=0.0):
    """An OPEN lane wide enough for the survey margin, RGB checked (no rails)."""
    return _open_a(gate_z=z, width=width, center=center, rail_count=0)


class TestIdleIsFree(_GateBase):
    def test_idle_never_runs_the_module_and_manual_is_unchanged(self):
        with patch.object(GatePassController, "update", autospec=True) as upd:
            outs = []
            for ch1, ch2 in [(1500, 1500), (1800, 1800), (1300, 1700), (1500, 1500)] * 5:
                cmd, _, tel = self.tick(rc={"ch": 1500} if ch1 == ch2 == 1500 else None)
                outs.append((cmd.left_byte, cmd.right_byte))
                self.assertEqual(tel["mode"], "MANUAL")
                self.assertEqual(tel["gate_pass"]["state"], "IDLE")
            upd.assert_not_called()
        self.assertEqual(self.c.gate_pass_reader_request(), (False, None, None))
        self.assertFalse(self.c.gate_pass_engaged)

    def test_manual_sticks_drive_exactly_as_with_gate_pass_disabled(self):
        seq = [{"ch": 1500}, {"ch": 1700}, {"ch": 1700}, {"ch": 1600}, {"ch": 1500}]
        a = [self.tick(rc=r)[0] for r in seq]
        # A second, identical robot with the feature off, same clock and sticks.
        self.clock["t"] = 100.0
        self.motor, self.imu = WheelMotor(), FakeImu()
        self.oa = ObstacleAvoidanceController(ObstacleAvoidanceConfig())
        self.c = Controller(
            motor_driver=self.motor, arm_relay=_Relay(), shutdown_scheduler=_Shutdown(),
            safety_params=PARAMS, imu_compensator=self.imu, obstacle_avoidance=self.oa,
        )
        self.c._gate_pass_enabled = False
        self.c.set_vision_freshness_getter(lambda: dict(self.vision))
        self.c.set_operator_estop_getter(lambda: self.estop)
        for _ in range(7):
            self.tick()
        b = [self.tick(rc=r)[0] for r in seq]
        self.assertEqual([(x.left_byte, x.right_byte) for x in a],
                         [(x.left_byte, x.right_byte) for x in b])
        self.assertTrue(any(x.left_byte != N for x in a))


class TestWatchStates(_GateBase):
    def test_watch_holds_neutral_in_manual_and_runs_the_bev(self):
        self.watch_until_closed()
        cmd, _, tel = self.tick(_closed_a())
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        self.assertEqual(self.c.gate_pass_reader_request(), (True, None, None))
        self.assertTrue(self.c.get_gate_pass_status()["seen_closed"])

    def test_stick_ends_the_watch_and_drives_manual(self):
        self.watch_until_closed()
        _, _, tel = self.tick(_closed_a(), rc={"ch": 1800})
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual(tel["gate_pass"]["exit_reason"], "stick")
        self.assertEqual(tel["mode"], "MANUAL")
        cmd, _, _ = self.tick(_closed_a(), rc={"ch": 1800})
        self.assertGreater(cmd.left_byte, N)  # the stick drives again (ramped)

    def test_single_frame_nano_pwm_dip_does_not_abort_watch(self):
        # 2026-12-13 field finding: single-frame -48..-52 us Nano PWM dips
        # must not falsely cancel Gate Pass while holding neutral output.
        self.watch_until_closed()
        cmd, _, tel = self.tick(_closed_a(), rc={"ch": 1448})
        self.assertEqual(self.state, GatePassState.WATCHING_OPEN)
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        self.assertIsNone(tel["gate_pass"]["exit_reason"])
        # Next tick returns to center; another isolated dip still does not abort.
        self.tick(_closed_a(), rc={"ch": 1500})
        self.tick(_closed_a(), rc={"ch": 1452})
        self.assertEqual(self.state, GatePassState.WATCHING_OPEN)

    def test_sustained_small_stick_deflection_aborts_after_debounce(self):
        self.watch_until_closed()
        # First tick starts debounce window (DT = 0.1 s); second tick crosses >= 0.10 s.
        self.tick(_closed_a(), rc={"ch": 1450})
        self.assertEqual(self.state, GatePassState.WATCHING_OPEN)
        _, _, tel = self.tick(_closed_a(), rc={"ch": 1450})
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual(tel["gate_pass"]["exit_reason"], "stick")

    def test_large_stick_deflection_aborts_immediately(self):
        self.watch_until_closed()
        _, _, tel = self.tick(_closed_a(), rc={"ch": 1650})
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual(tel["gate_pass"]["exit_reason"], "stick")

    def test_phone_command_ends_the_watch_and_neutral_heartbeat_does_not(self):
        self.watch_until_closed()
        self.tick(_closed_a(), bt=(N, N))
        self.assertEqual(self.state, GatePassState.WATCHING_OPEN)
        self.tick(_closed_a(), bt=(150, 150))
        self.assertEqual(self.c.get_gate_pass_status()["exit_reason"], "stick")

    def test_cancel_ends_the_watch(self):
        self.watch_until_closed()
        ok, _ = self.c.request_gate_pass_cancel()
        self.assertTrue(ok)
        self.tick(_closed_a())
        st = self.c.get_gate_pass_status()
        self.assertEqual(st["exit_reason"], "operator_cancel")
        self.tick(_closed_a())
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertEqual(self.c.gate_pass_reader_request(), (False, None, None))

    def test_cancel_during_warmup(self):
        self.assertTrue(self.c.request_gate_pass_watch()[0])
        self.tick(None)
        self.assertTrue(self.c.get_gate_pass_status()["warming"])
        self.c.request_gate_pass_cancel()
        self.tick(None)
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertFalse(self.c.get_gate_pass_status()["warming"])
        self.assertEqual(self.c.gate_pass_reader_request(), (False, None, None))

    def test_no_analysis_after_warmup_is_refused_depth_stale(self):
        self.assertTrue(self.c.request_gate_pass_watch()[0])
        for _ in range(20):
            self.tick(None)
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertEqual(self.c.get_gate_pass_status()["refused"], "depth_stale")

    def test_start_refused_when_disarmed_or_disabled_or_not_manual(self):
        self.c._gate_pass_enabled = False
        self.assertEqual(self.c.request_gate_pass_watch(), (False, "disabled"))
        self.c._gate_pass_enabled = True
        self.tick(rc={"ch3": 1000})
        self.assertFalse(self.c.is_armed)
        self.assertEqual(self.c.request_gate_pass_watch(), (False, "disarm"))
        self.assertEqual(self.c.request_gate_pass_already_open(), (False, "disarm"))

    def test_twitch_test_refused_during_a_watch(self):
        self.watch_until_closed()
        ok, reason = self.c.request_twitch_test(True)
        self.assertFalse(ok)
        self.assertEqual(reason, "gate_pass")


class TestAlreadyOpenTwoStep(_GateBase):
    def _confirm_open(self, open_ticks=25):
        self.assertTrue(self.c.request_gate_pass_already_open()[0])
        self.tick(_wa())
        for _ in range(open_ticks):
            self.tick(_wa())
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)

    def test_go_needs_confirm_open_and_open_and_clear(self):
        self.assertEqual(self.c.request_gate_pass_confirm_open(), (False, "not_confirm_open"))
        self.assertTrue(self.c.request_gate_pass_already_open()[0])
        self.tick(_open_a(gate_z=3.0))
        self.tick(_open_a(gate_z=3.0))
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)
        self.assertEqual(self.c.request_gate_pass_confirm_open(), (False, "not_open"))
        cmd, _, _ = self.tick(_open_a(gate_z=3.0))
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_valid_go_surveys_parked_then_commit_ramps(self):
        self._confirm_open()
        st = self.c.get_gate_pass_status()
        self.assertTrue(st["go_allowed"], st)
        self.assertTrue(self.c.request_gate_pass_confirm_open()[0])
        cmd, _, tel = self.tick(_wa())
        self.assertEqual(self.state, GatePassState.SURVEY)
        self.assertEqual(tel["mode"], "GATE_PASS")
        self.assertEqual(tel["slew_mode"], "GATE_PASS")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        tel = self.survey_to_commit()
        # Creep 0.30 -> 38 bytes. The commit ramps from neutral at the
        # GATE_PASS (waypoint) rate, 140 B/s: never a snap_first_command step.
        first = self.last_out()[0]
        self.assertTrue(N < first <= N + 15, first)
        outs = [first]
        self.motor.left_mps = self.motor.right_mps = 0.39
        for _ in range(4):
            c2, _, _ = self.tick(_wa(2.75))
            self.assertEqual(c2.left_byte, c2.right_byte)
            outs.append(c2.left_byte)
        steps = [b - a for a, b in zip(outs, outs[1:])]
        self.assertTrue(all(0 <= s <= 15 for s in steps), outs)
        self.assertEqual(outs[-1], N + 38)

    def test_stale_vision_never_counts_as_clear(self):
        self.vision = {"age_s": 9.0, "stale": True, "seq": 1,
                       "seq_stuck_packets": 0, "session_seen": True}
        self.assertTrue(self.c.request_gate_pass_already_open()[0])
        for _ in range(30):
            self.tick(_open_a(gate_z=3.0))
        # vision_stale is a start refusal: never in CONFIRM_OPEN, never GO.
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertEqual(self.c.get_gate_pass_status()["refused"], "vision_stale")

    def test_go_and_phone_estop_on_the_same_tick_aborts(self):
        self._confirm_open()
        self.assertTrue(self.c.request_gate_pass_confirm_open()[0])
        self.estop = True
        cmd, _, tel = self.tick(_wa())
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_person_within_8_m_blocks_go(self):
        self._confirm_open(open_ticks=16)
        self.c.set_stop_tier_detections([SimpleNamespace(label_name="person", z_m=6.0)])
        for _ in range(30):
            self.tick(_wa())
            self.c.request_gate_pass_confirm_open()
        self.assertNotIn(self.state, (GatePassState.SURVEY, GatePassState.AIM, GatePassState.COMMITTING))


class TestOverheadClear(_GateBase):
    """"ALREADY OPEN, NO WIRE ABOVE": the operator's word, for one pass."""

    def test_set_by_that_start_only_and_dropped_at_the_end(self):
        self.assertFalse(self.c.gate_pass_overhead_clear)
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        self.tick(_wa())                                   # warming
        self.assertTrue(self.c.gate_pass_overhead_clear)
        for _ in range(5):
            self.tick(_wa())
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)
        self.assertTrue(self.c.get_gate_pass_status()["overhead_clear"])
        self.c.request_gate_pass_cancel()
        for _ in range(4):
            self.tick(_wa())
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertFalse(self.c.gate_pass_overhead_clear)
        self.assertTrue(self.c.request_gate_pass_already_open()[0])   # the next one is strict
        for _ in range(5):
            self.tick(_wa())
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)
        self.assertFalse(self.c.gate_pass_overhead_clear)

    def test_stays_on_through_the_pass(self):
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        for _ in range(27):
            self.tick(_wa())
        self.assertTrue(self.c.request_gate_pass_confirm_open()[0])
        self.tick(_wa())
        self.assertEqual(self.state, GatePassState.SURVEY)
        self.assertTrue(self.c.gate_pass_overhead_clear)
        self.survey_to_commit()
        self.assertTrue(self.c.gate_pass_overhead_clear)
        self.tick(_wa(), rc={"ch": 1300})    # the stick ends it
        for _ in range(4):
            self.tick(_wa())
        self.assertFalse(self.c.gate_pass_overhead_clear)

    def test_watch_route_and_other_values_never_carry_it(self):
        self.watch_until_closed()
        self.assertFalse(self.c.gate_pass_overhead_clear)
        self.c.request_gate_pass_cancel()
        for _ in range(4):
            self.tick(_wa())
        for value in (1, "true", None):
            self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=value)[0])
            self.assertFalse(self.c._gate_pass_pending_overhead)
        self.c.request_gate_pass_already_open(overhead_clear=True)
        self.c._route_queue_gate(gp_mod.GatePassRequest.ALREADY_OPEN)   # a route gate replaces it
        self.tick(_wa())
        self.assertFalse(self.c.gate_pass_overhead_clear)

    def test_a_second_request_cannot_change_a_running_pass(self):
        self.assertTrue(self.c.request_gate_pass_already_open()[0])
        for _ in range(5):
            self.tick(_wa())
        self.assertFalse(self.c.request_gate_pass_already_open(overhead_clear=True)[0])  # busy
        self.c._gate_pass_queue(gp_mod.GatePassRequest.ALREADY_OPEN, True)                      # even if queued
        self.tick(_wa())
        self.assertFalse(self.c.gate_pass_overhead_clear)

    def _idle_with_word(self):
        """A told pass, cancelled, at the first tick back in IDLE."""
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        for _ in range(5):
            self.tick(_wa())
        self.assertTrue(self.c.gate_pass_overhead_clear)
        self.c.request_gate_pass_cancel()
        for _ in range(6):
            self.tick(_wa())
            if self.state is GatePassState.IDLE:
                return
        self.fail("not idle")

    def test_a_route_gate_right_after_a_told_pass_is_strict(self):
        for req in (gp_mod.GatePassRequest.ALREADY_OPEN, gp_mod.GatePassRequest.WATCH):
            self._idle_with_word()
            self.c._route_queue_gate(req)              # on the first idle tick
            for _ in range(5):
                self.tick(_wa())
                self.assertFalse(self.c.gate_pass_overhead_clear)
            self.assertIsNot(self.state, GatePassState.IDLE)
            self.c.request_gate_pass_cancel()
            for _ in range(6):
                self.tick(_wa())

    def test_cancel_while_warming_drops_it_at_once(self):
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        self.tick(None)
        self.assertTrue(self.c.gate_pass_overhead_clear)
        self.c.request_gate_pass_cancel()
        self.tick(None)
        self.assertFalse(self.c._gate_pass_overhead_clear)
        self.c._route_queue_gate(gp_mod.GatePassRequest.ALREADY_OPEN)
        for _ in range(5):
            self.tick(_wa())
            self.assertFalse(self.c.gate_pass_overhead_clear)

    def test_the_button_alone_never_drives(self):
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        for _ in range(60):                            # 2 s open and clear, no GO
            cmd, _, tel = self.tick(_wa())
            self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
            self.assertEqual(tel["mode"], "MANUAL")
        self.assertEqual(self.state, GatePassState.CONFIRM_OPEN)

    def test_estop_drops_it(self):
        self.assertTrue(self.c.request_gate_pass_already_open(overhead_clear=True)[0])
        for _ in range(5):
            self.tick(_wa())
        self.estop = True
        for _ in range(4):
            self.tick(_wa())
        self.assertFalse(self.c.gate_pass_overhead_clear)


class TestDrivingAborts(_GateBase):
    """Every abort reaches MANUAL on its tick, the output never jumps."""

    def _aligning(self):
        """Driving: COMMITTING at creep."""
        self.watch_to_survey()
        self.survey_to_commit()
        self.motor.left_mps = self.motor.right_mps = 0.39
        for _ in range(4):  # ramp up to creep
            self.tick(_wa(2.75))
        self.assertEqual(self.state, GatePassState.COMMITTING)
        self.assertGreater(self.last_out()[0], N + 20)

    def _assert_aborted(self, tel, reason):
        self.assertEqual(self.c.get_gate_pass_status()["exit_reason"], reason)
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertEqual(tel.get("gate_pass_exit_reason"), reason)
        self.assertNotEqual(self.c._mode, "GATE_PASS")
        # An abort stops on its tick: no creep goes out after it.
        self.assertEqual(self.last_out(), (N, N))

    def test_stick_override_stops_then_the_stick_ramps(self):
        self._aligning()
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35), rc={"ch": 1300})
        self._assert_aborted(tel, "stick")
        self.assertFalse(tel["slew_bypassed"])
        # The held reverse stick ramps from neutral at the MANUAL rates.
        cmd, _, _ = self.tick(_open_a(gate_z=2.85, width=1.35), rc={"ch": 1300})
        self.assertLess(cmd.left_byte, N)
        self.assertGreaterEqual(cmd.left_byte, N - 26)

    def test_disarm(self):
        self._aligning()
        cmd, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35), rc={"ch3": 1000})
        self._assert_aborted(tel, "disarm")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_phone_estop_stops_at_once(self):
        self._aligning()
        self.estop = True
        cmd, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "phone_estop")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_ch4_follow_me_edge_ends_the_pass_not_follow_me(self):
        self._aligning()
        with self.assertLogs("pi_app.control.controller", level="WARNING"):
            _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35), rc={"ch4": 1900})
        self._assert_aborted(tel, "mode_change")
        self.assertEqual(self.c._mode, "MANUAL")
        self.assertFalse(self.c._safety_state.follow_me_active)
        self.assertEqual(tel.get("follow_me_activation_blocked"), "gate_pass")

    def test_web_starts_refused_while_driving(self):
        self._aligning()
        self.c._waypoint_nav = SimpleNamespace(completed=False)
        self.assertFalse(self.c.activate_follow_me())
        self.assertEqual(self.c.waypoint_nav_activation_blocked(), "gate_pass_active")
        self.assertEqual(self.c._mode, "GATE_PASS")

    def test_vision_stale(self):
        self._aligning()
        self.vision = dict(self.vision, stale=True)
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "vision_stale")

    def test_depth_stale(self):
        self._aligning()
        self.depth_age = 0.9
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "depth_stale")

    def test_analysis_missing(self):
        self._aligning()
        _, _, tel = self.tick(None)
        self._assert_aborted(tel, "depth_stale")

    def test_corridor_unmeasured_and_obstacle(self):
        for corridor, reason in ((float("inf"), "corridor_unmeasured"), (0.9, "corridor_obstacle")):
            with self.subTest(reason=reason):
                self.setUp()
                self._aligning()
                self.corridor = corridor
                _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
                self._assert_aborted(tel, reason)

    def test_heading_stale(self):
        self._aligning()
        self.imu.stale = True
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "heading_stale")

    def test_wheel_telemetry_lost(self):
        self._aligning()
        self.motor.get_telemetry = lambda: None
        self.c._actual_left_rpm = None
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "odometry_stale")

    def test_charger_inhibit(self):
        self._aligning()
        with self.assertLogs("pi_app.control.controller", level="WARNING"):
            self.c.set_charger_inhibit(True)
        cmd, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "charger")
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_pack_guard_restricted_and_latched(self):
        for flag in ("restricted", "latched"):
            with self.subTest(flag=flag):
                self.setUp()
                self._aligning()
                self.motor.guard(**{flag: True})
                with self.assertLogs("pi_app.control.controller", level="WARNING"):
                    cmd, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
                self._assert_aborted(tel, "pack_guard")
                self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_person_stop_hold(self):
        self._aligning()
        self.c.set_person_stop_hold_active(True)
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "person")

    def test_stop_tier_detection_with_unknown_range(self):
        self._aligning()
        self.c.set_stop_tier_detections([SimpleNamespace(label_name="goat", z_m=float("nan"))])
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "person")

    def test_rc_stale(self):
        self._aligning()
        self.clock["t"] += DT
        now = self.clock["t"]
        cmd, _, tel = self.c.process(_rc(now - 2.0), now_epoch_s=now)
        self.assertEqual(tel.get("gate_pass_exit_reason"), "rc_stale")
        self.assertEqual(self.c._mode, "MANUAL")
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))

    def test_calibration(self):
        self._aligning()
        self.c.enter_calibration_mode()
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self.assertEqual(tel.get("gate_pass_exit_reason"), "mode_change")
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.c.exit_calibration_mode()
        self.tick(_open_a(gate_z=2.85, width=1.35))
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertEqual(self.c._mode, "MANUAL")

    def test_cancel(self):
        self._aligning()
        self.c.request_gate_pass_cancel()
        _, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self._assert_aborted(tel, "operator_cancel")
        self.assertFalse(tel["slew_bypassed"])


class TestSafetyLayersStayLive(_GateBase):
    def test_obstacle_layer_runs_autonomous_in_gate_pass(self):
        self.watch_to_survey()
        self.survey_to_commit()
        self.motor.left_mps = self.motor.right_mps = 0.39
        calls = []
        real = self.oa.compute_throttle_scale

        def spy(*a, **kw):
            calls.append(kw.get("is_manual"))
            return real(*a, **kw)
        self.oa.compute_throttle_scale = spy
        for _ in range(4):
            self.tick(_open_a(gate_z=2.9, width=1.35))
        self.assertTrue(calls)
        self.assertTrue(all(m is False for m in calls))
        # A person inside 0.8 m reaches the depth reading as 0: a hard stop
        # of the forward part on that tick (and the module aborts on the
        # corridor too).
        self.corridor = 0.0
        cmd, _, tel = self.tick(_open_a(gate_z=2.85, width=1.35))
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        self.assertEqual(tel["mode"], "MANUAL")

    def test_netting_mute_is_not_active_in_gate_pass(self):
        tel = self.watch_to_survey()
        self.assertFalse(tel["netting_mute"]["active"])

    def test_slew_rates_are_waypoint_rates(self):
        slewc = app_config.slew_limiter
        self.assertEqual(self.c._slew_rates_for_mode("GATE_PASS"),
                         (slewc.waypoint_nav_accel_bps, slewc.waypoint_nav_decel_bps))


class TestHeadingHold(_GateBase):
    def test_survey_has_no_hold_and_committing_sets_the_target_once(self):
        self.watch_to_survey()
        self.imu.updates.clear()
        self.imu.targets.clear()
        self.imu.heading = 1.0
        # Parked survey: no IMU correction at all (target_heading_deg None).
        for _ in range(5):
            self.tick(_wa())
        self.assertEqual(self.state, GatePassState.SURVEY)
        self.assertEqual(self.imu.targets, [])
        self.assertEqual(self.imu.updates, [])
        self.survey_to_commit()
        # COMMITTING hands over the heading captured at rest ONCE, integral cleared.
        self.assertEqual(self.imu.targets, [(1.0, 0.0)])
        self.motor.left_mps = self.motor.right_mps = 0.39
        for _ in range(10):
            self.imu.heading = 1.0 + 0.1  # drifts a little; never re-captured
            self.tick(_wa(2.6))
        self.assertEqual(self.state, GatePassState.COMMITTING)
        self.assertEqual(self.imu.targets, [(1.0, 0.0)])
        self.assertTrue(self.imu.updates)
        self.assertTrue(all(s == 0.0 and d is False for s, d in self.imu.updates))

    def test_heading_deviation_aborts(self):
        self.watch_to_survey()
        self.survey_to_commit()
        self.motor.left_mps = self.motor.right_mps = 0.39
        self.tick(_wa(2.7))
        self.imu.heading += 2.6  # > heading_abort_deg 2.5
        _, _, tel = self.tick(_wa(2.65))
        self.assertEqual(tel.get("gate_pass_exit_reason"), "heading_deviation")
        self.assertEqual(tel["mode"], "MANUAL")

    def test_survey_refusal_never_moves_the_wheels(self):
        """A jittering opening is refused parked: every output neutral."""
        self.watch_to_survey()
        outs = []
        tel = {}
        for i in range(30):
            a = _wa() if i % 2 else _wa(center=0.6)  # edges jump 0.6 m
            cmd, _, tel = self.tick(a)
            outs.append((cmd.left_byte, cmd.right_byte))
            if self.state is not GatePassState.SURVEY:
                break
        self.assertEqual(self.state, GatePassState.ABORTED)
        self.assertEqual(tel.get("gate_pass_exit_reason"), "survey_inconsistent")
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertTrue(all(o == (N, N) for o in outs), outs)
        self.assertIn("steady in", self.c.get_gate_pass_status()["exit_detail"])

    def test_survey_without_rgb_is_refused_live(self):
        """The live controller requires RGB for the rail check in the survey."""
        self.assertTrue(self.c._gate_pass_cfg.require_rgb_in_survey)
        self.watch_until_closed()
        for _ in range(40):
            self.tick(_open_a(gate_z=2.8, width=2.6))  # rail_count None: no RGB
            if self.state is not GatePassState.WATCHING_OPEN:
                break
        for _ in range(30):
            _, _, tel = self.tick(_open_a(gate_z=2.8, width=2.6))
            if self.state is not GatePassState.SURVEY:
                break
        self.assertEqual(tel.get("gate_pass_exit_reason"), "survey_no_rgb")

    def test_commanded_speed_follows_the_slew(self):
        self.watch_to_survey()
        self.assertEqual(self.c._gate_pass_commanded_mps(), 0.0)
        self.survey_to_commit()
        self.motor.left_mps = self.motor.right_mps = 0.39
        for _ in range(5):
            self.tick(_wa(2.7))
        self.assertAlmostEqual(self.c._gate_pass_commanded_mps(), 0.39, places=2)


class TestCommitToComplete(_GateBase):
    def test_reader_request_then_remaining_travel_and_rail_lane(self):
        self.watch_to_survey()
        self.assertEqual(self.c.gate_pass_reader_request(), (True, None, None))
        self.assertIsNone(self.c.gate_pass_rail_lane())
        self.survey_to_commit()
        active, hint, committed = self.c.gate_pass_reader_request()
        self.assertTrue(active)
        self.assertIsNone(hint)
        self.assertGreater(committed, 2.0)
        lane = self.c.gate_pass_rail_lane()
        self.assertIsNotNone(lane)
        self.assertAlmostEqual(lane[0], -1.3, places=2)
        self.assertAlmostEqual(lane[1], 1.3, places=2)
        self.assertAlmostEqual(lane[2], 2.8, places=2)

    def test_complete_returns_to_manual_through_the_slew(self):
        self.watch_to_survey()
        self.survey_to_commit()
        d = self.c._gate_pass.snapshot()["commit_d"]
        self.assertAlmostEqual(d, 2.8 + 1.13 + 4.9, delta=0.01)
        self.motor.left_mps = self.motor.right_mps = 0.39
        last_drive = None
        for _ in range(300):
            _, _, tel = self.tick(_wa(2.0))
            if tel["mode"] == "GATE_PASS":
                last_drive = self.last_out()
            if self.state is GatePassState.COMPLETE:
                break
        self.assertEqual(self.state, GatePassState.COMPLETE)
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertEqual(tel["gate_pass_exit_reason"], "complete")
        self.assertFalse(tel["slew_bypassed"])
        out = self.last_out()
        self.assertGreaterEqual(out[0], N)
        self.assertLessEqual(out[0], last_drive[0])
        self.motor.left_mps = self.motor.right_mps = 0.0
        for _ in range(5):
            cmd, _, tel = self.tick(_wa(2.0))
        self.assertEqual((cmd.left_byte, cmd.right_byte), (N, N))
        self.assertEqual(self.state, GatePassState.IDLE)
        st = self.c.get_gate_pass_status()
        self.assertEqual(st["last_result"], "COMPLETE")
        self.assertEqual(self.c.gate_pass_reader_request(), (False, None, None))

    def test_no_restart_without_a_new_request(self):
        self.watch_to_survey()
        self.c.request_gate_pass_cancel()
        self.tick(_wa())
        for _ in range(40):
            _, _, tel = self.tick(_wa())
        self.assertEqual(self.state, GatePassState.IDLE)
        self.assertEqual(tel["mode"], "MANUAL")


class TestConfig(unittest.TestCase):
    def test_app_config_matches_module_defaults(self):
        mod = GatePassConfig()
        for name in MEASURED_FIELDS:
            self.assertEqual(getattr(app_config.gate_pass, name), getattr(mod, name), name)
        # The app config differs from the module default only in
        # require_rgb_in_survey: True live, False for depth-only tests.
        self.assertTrue(app_config.gate_pass.require_rgb_in_survey)
        self.assertFalse(mod.require_rgb_in_survey)
        self.assertEqual(gate_pass_config_from(app_config.gate_pass),
                         dataclasses.replace(mod, require_rgb_in_survey=True))

    def test_measured_values(self):
        g = app_config.gate_pass
        self.assertTrue(g.enabled)
        self.assertEqual(g.obstacle_max_height_m, 1.50)
        self.assertEqual(g.camera_to_rear_m, 1.13)
        self.assertEqual(g.camera_x_offset_m, 0.0)
        self.assertEqual(g.camera_height_m, 0.489)
        self.assertEqual(g.robot_width_m, 0.85)
        self.assertEqual(g.heading_abort_deg, 2.5)
        # The corridor keeps its own width and height (not changed here).
        self.assertEqual(ObstacleAvoidanceConfig().robot_width_m, 0.820)
        self.assertEqual(ObstacleAvoidanceConfig().camera_height_m, 0.497)

    def test_bad_override_raises(self):
        with pytest.raises(ValueError, match="robot_width_m"):
            gate_pass_config_from(SimpleNamespace(robot_width_m=-1.0))


class TestForceAbort(unittest.TestCase):
    def test_force_abort_only_stops(self):
        ctl = GatePassController(GatePassConfig())
        self.assertFalse(ctl.force_abort("x"))
        self.assertIs(ctl.state, GatePassState.IDLE)
        ctl._state = GatePassState.COMMITTING
        ctl._target_heading = 5.0
        self.assertTrue(ctl.force_abort("phone_estop"))
        self.assertIs(ctl.state, GatePassState.ABORTED)
        self.assertIsNone(ctl.committed_remaining_m)
        self.assertFalse(ctl.is_driving)


# ---------------------------------------------------------------- reader hook


def _reader():
    from pi_app.hardware.oak_depth import OakDepthReader
    r = OakDepthReader(obstacle_config=ObstacleAvoidanceConfig(),
                       follow_me_config=app_config.follow_me)
    r._calib = object()
    r._intrinsics_cache[(640, 400)] = K
    r.configure_gate_pass(GatePassConfig(), gravity_pose_enabled=False)
    return r


class TestReaderHook(unittest.TestCase):
    def test_idle_does_no_work(self):
        r = _reader()
        r._depth_state.raw_frame = render_scene(open_gate(1.6))
        r._last_depth_recv_ts = time.monotonic()
        with patch.object(gp_mod, "build_bev") as bb:
            r._maybe_run_gate_pass()
            bb.assert_not_called()
        self.assertIsNone(r.get_gate_pass_analysis())

    def test_active_publishes_once_per_frame(self):
        r = _reader()
        r._depth_state.raw_frame = render_scene(open_gate(1.6))
        ts = time.monotonic()
        r._last_depth_recv_ts = ts
        r.set_gate_pass_request(True)
        r._maybe_run_gate_pass()
        res = r.get_gate_pass_analysis()
        self.assertIsNotNone(res)
        self.assertEqual(res["frame_ts"], ts)
        self.assertEqual(res["analysis"].status.value, "OPEN")
        self.assertEqual(res["pose_source"], "fallback")
        with patch.object(gp_mod, "build_bev") as bb:
            r._maybe_run_gate_pass()       # same frame: nothing new
            bb.assert_not_called()
        r._depth_state.raw_frame = render_scene(closed_gate())
        r._last_depth_recv_ts = ts + 0.07
        r._maybe_run_gate_pass()
        self.assertEqual(r.get_gate_pass_analysis()["analysis"].status.value, "CLOSED")

    def test_hint_and_committed_reach_the_analysis(self):
        r = _reader()
        r._depth_state.raw_frame = render_scene(open_gate(1.6))
        r._last_depth_recv_ts = time.monotonic()
        with patch.object(gp_mod, "analyze_gate_bev", wraps=gp_mod.analyze_gate_bev) as an:
            r.set_gate_pass_request(True, search_hint_m=2.9, committed_distance_m=1.7)
            r._maybe_run_gate_pass()
            kw = an.call_args.kwargs
        self.assertEqual(kw["track_gate_z_m"], 2.9)
        self.assertEqual(kw["committed_distance_m"], 1.7)

    def test_overhead_clear_reaches_the_bev_and_ends_with_the_request(self):
        r = _reader()
        ts = time.monotonic()
        seen = []
        for k, (active, kw) in enumerate(((True, {}), (True, {"overhead_clear": True}),
                                          (True, {"overhead_clear": 1}), (False, {"overhead_clear": True}),
                                          (True, {}))):
            r._depth_state.raw_frame = render_scene(open_gate(1.6))
            r._last_depth_recv_ts = ts + k
            with patch.object(gp_mod, "build_bev", wraps=gp_mod.build_bev) as bb:
                r.set_gate_pass_request(active, **kw)
                r._maybe_run_gate_pass()
                seen.append(bb.call_args.kwargs["overhead_clear"] if bb.called else None)
        self.assertEqual(seen, [False, True, False, None, False])

    def test_inactive_drops_the_result(self):
        r = _reader()
        r._depth_state.raw_frame = render_scene(open_gate(1.6))
        r._last_depth_recv_ts = time.monotonic()
        r.set_gate_pass_request(True)
        r._maybe_run_gate_pass()
        r.set_gate_pass_request(False)
        self.assertIsNone(r.get_gate_pass_analysis())

    def test_no_factory_calibration_fails_closed(self):
        r = _reader()
        r._calib = None
        r._depth_state.raw_frame = render_scene(open_gate(1.6))
        r._last_depth_recv_ts = time.monotonic()
        r.set_gate_pass_request(True)
        r._maybe_run_gate_pass()
        res = r.get_gate_pass_analysis()
        self.assertIsNone(res["analysis"])
        self.assertEqual(res["reason"], "no_factory_calibration")

    def test_gravity_pose_latched_from_still_accelerometer(self):
        r = _reader()
        r.configure_gate_pass(GatePassConfig(), gravity_pose_enabled=True)
        r.set_gate_pass_request(True)
        session = r._gate_pass_session
        clock = {"t": 50.0}
        with patch("pi_app.hardware.oak_depth.time.monotonic", side_effect=lambda: clock["t"]):
            for _ in range(10):
                clock["t"] += 0.1
                r._imu_state.timestamp = clock["t"]
                r._imu_state.ax_mss, r._imu_state.ay_mss, r._imu_state.az_mss = 0.0, -9.81, 0.0
                r._imu_state.stationary = True
                r._gate_pass_pose_for_frame(GatePassConfig(), session, True)
                if r._gp_pose is not None:
                    break
        self.assertIsNotNone(r._gp_pose)
        self.assertEqual(r._gp_pose.source, "gravity")
        self.assertLess(r._gp_pose.tilt_deg, 0.01)


# ---------------------------------------------------------------- AST guard


AUTONOMOUS = {"FOLLOW_ME", "WAYPOINT_NAV"}

# Single-mode comparisons with "FOLLOW_ME" / "WAYPOINT_NAV" that are decisions
# about THAT mode only (its own controller, exit, latch or start), not about
# the autonomous set. A new function here fails the test until it is
# reviewed: either it is mode-specific (add it, with the reason), or it must
# use _is_autonomous_mode() / name GATE_PASS.
MODE_SPECIFIC = {
    "pi_app/control/controller.py": {
        "_leave_autonomy_on_operator_estop": "FOLLOW_ME's own exit (recorder, ch4 latch)",
        "_leave_follow_me_if_vision_stale": "FOLLOW_ME exit; GATE_PASS aborts vision_stale in the module",
        "get_follow_me_refusal": "FOLLOW_ME start note",
        "_track_follow_me_exit": "FOLLOW_ME ch4 latch",
        "activate_follow_me": "FOLLOW_ME start",
        "deactivate_follow_me": "FOLLOW_ME stop",
        "enter_calibration_mode": "FOLLOW_ME latch; GATE_PASS ends in the calibration branch",
        "activate_waypoint_nav": "WAYPOINT_NAV start",
        "_leave_waypoint_nav_if_unsafe": "WAYPOINT_NAV exit; GATE_PASS has its own module aborts",
        "deactivate_waypoint_nav": "WAYPOINT_NAV stop",
        "_leave_autonomy_if_pack_guarded": "FOLLOW_ME's own exit; GATE_PASS has its branch",
        "_slew_rates_for_mode": "per-mode rates; GATE_PASS listed",
        "_compute_waypoint_autonomy_command": "AutonomyCommand source label",
        "_compute_follow_me_autonomy_command": "AutonomyCommand source label",
        # Reviewed 2026-12-15 (Grok 7597dd41). _detour_lifecycle was refused
        # then: a route that left WAYPOINT_NAV mid-detour dropped the
        # beside-chassis stop.
        "_detour_allowed": "yard detour is WAYPOINT_NAV only; GATE_PASS has its own person cone and corridor abort",
        # Accepted 2026-12-16 (Grok b88d1401, after the detour strand latch):
        # a leg that ends mid-detour strands and the route pauses before any
        # next leg; every other exit with a detour engaged is pinned or held.
        "_detour_lifecycle": "detour reset on WAYPOINT_NAV exit; a strand latch keeps the stop, exits pin neutral",
        "process": "per-mode routing (each mode its branch), FOLLOW_ME latch/PID/snap",
    },
    "pi_app/app/main.py": {
        "run": "person-stop hold walk-up re-chain is FOLLOW_ME only (Kevin, 2026-11-28)",
    },
    "pi_app/web/oak_viewer.py": {
        "api_follow_me_toggle": "FOLLOW_ME toggle route",
    },
}


def _scan(path: Path):
    """(tuple_literals_missing_gate_pass, {function: [literal, ...]})."""
    tree = ast.parse(path.read_text())
    missing, single = [], {}

    class V(ast.NodeVisitor):
        def __init__(self):
            self.fn = ["<module>"]

        def visit_FunctionDef(self, node):
            self.fn.append(node.name)
            self.generic_visit(node)
            self.fn.pop()

        visit_AsyncFunctionDef = visit_FunctionDef

        def _strs(self, node):
            return {e.value for e in getattr(node, "elts", [])
                    if isinstance(e, ast.Constant) and isinstance(e.value, str)}

        def visit_Tuple(self, node):
            s = self._strs(node)
            if s & AUTONOMOUS and len(s & AUTONOMOUS) == 2 and "GATE_PASS" not in s:
                missing.append((self.fn[-1], node.lineno))
            self.generic_visit(node)

        visit_List = visit_Tuple
        visit_Set = visit_Tuple

        def visit_Compare(self, node):
            for c in [node.left, *node.comparators]:
                if isinstance(c, ast.Constant) and c.value in AUTONOMOUS:
                    single.setdefault(self.fn[-1], []).append((c.value, node.lineno))
            self.generic_visit(node)

    V().visit(tree)
    return missing, single


class TestAutonomousSetGuard(unittest.TestCase):
    def test_is_autonomous_mode_lists_gate_pass(self):
        c = Controller()
        for mode, expected in (("MANUAL", False), ("FOLLOW_ME", True),
                               ("WAYPOINT_NAV", True), ("GATE_PASS", True)):
            c._mode = mode
            self.assertEqual(c._is_autonomous_mode(), expected, mode)

    def test_no_two_mode_autonomous_set_without_gate_pass(self):
        for rel in ("pi_app/control/controller.py", "pi_app/app/main.py",
                    "pi_app/web/oak_viewer.py", "pi_app/web/teleop.py",
                    "pi_app/web/waypoint_nav_ui.py"):
            missing, _ = _scan(REPO / rel)
            self.assertEqual(missing, [], f"{rel}: a FOLLOW_ME + WAYPOINT_NAV set without "
                                          f"GATE_PASS; use _is_autonomous_mode()")

    def test_single_mode_checks_are_reviewed(self):
        for rel in ("pi_app/control/controller.py", "pi_app/app/main.py",
                    "pi_app/web/oak_viewer.py", "pi_app/web/teleop.py",
                    "pi_app/web/waypoint_nav_ui.py"):
            _, single = _scan(REPO / rel)
            allowed = MODE_SPECIFIC.get(rel, {})
            unknown = {fn: hits for fn, hits in single.items() if fn not in allowed}
            self.assertEqual(unknown, {}, f"{rel}: new FOLLOW_ME / WAYPOINT_NAV decision; "
                                          f"review it for GATE_PASS and list it in MODE_SPECIFIC")

    def test_raw_mode_tuple_appears_once(self):
        src = (REPO / "pi_app/control/controller.py").read_text()
        self.assertEqual(src.count('("FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS")'), 1)
        self.assertNotIn('("FOLLOW_ME", "WAYPOINT_NAV")', src)
