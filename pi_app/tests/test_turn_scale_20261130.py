"""RC MANUAL turn slow-down and the heading hold's wait for rotation.

Kevin, 2026-11-30: "when we get in tight corners and I'm maneuvering
slowly, we rotate way too fast". The drive log of that day showed two
causes.

1. Nothing slowed a turn. A pivot used the whole track range (126 deg/s at
   full opposite sticks) and the stick expo gave no relief, because a turn
   pushes the larger stick far out. Now ``rc_map.pivot_scale`` multiplies
   both tracks by s = 1 - (1 - p) * t, t = the turn share of the pair
   (mapping.shape_stick_pair). The turn radius is unchanged.

2. The heading hold captured its target the instant the sticks evened out,
   with the robot still rotating (80 of 254 engagements at 20 deg/s or
   more). The robot coasted on and the hold drove it back. Now, in MANUAL,
   the capture waits until the yaw rate is under
   ``manual_capture_max_yaw_rate_dps`` (or ``manual_capture_max_wait_s``
   has passed); until then the hold gives yaw-rate damping only.
   WAYPOINT_NAV is not changed.
"""

import time
import unittest
import unittest.mock
from dataclasses import replace

from config import ImuSteeringConfig
from config import config as default_config
from pi_app.control.controller import Controller, RCInputs
from pi_app.control.imu_steering import CAPTURE_WAIT_MAX_STEP_S, ImuSteeringCompensator
from pi_app.control.mapping import (
    CENTER_OUTPUT_VALUE as C,
    MAX_OUTPUT,
    MIN_OUTPUT,
    MIN_PIVOT_SCALE,
    apply_stick_expo_pair,
    map_pulse_to_byte_saturated,
    shape_stick_pair,
    turn_share,
)
from pi_app.control.safety import SafetyParams

EXPO = default_config.rc_map.stick_expo
PIVOT = default_config.rc_map.pivot_scale
TICK_S = 1.0 / 30.0


def _off(b):
    return b - C


def _signed(a):
    return ((a + 180.0) % 360.0) - 180.0


class TestShippedValues(unittest.TestCase):
    def test_values_kevin_agreed(self):
        self.assertEqual(PIVOT, 0.5)
        self.assertEqual(default_config.imu_steering.manual_capture_max_yaw_rate_dps, 10.0)
        self.assertEqual(default_config.imu_steering.manual_capture_max_wait_s, 1.0)


class TestTurnShare(unittest.TestCase):
    def test_straight_one_stick_pivot(self):
        self.assertEqual(turn_share(0.0, 0.0), 0.0)
        self.assertEqual(turn_share(0.7, 0.7), 0.0)
        self.assertEqual(turn_share(-0.4, -0.4), 0.0)
        self.assertAlmostEqual(turn_share(0.8, 0.0), 0.5)
        self.assertAlmostEqual(turn_share(0.0, -0.3), 0.5)
        self.assertAlmostEqual(turn_share(0.6, -0.6), 1.0)
        self.assertAlmostEqual(turn_share(1.0, 0.6), 0.2)

    def test_always_in_range(self):
        steps = [i / 10.0 for i in range(-10, 11)]
        for a in steps:
            for b in steps:
                self.assertGreaterEqual(turn_share(a, b), 0.0)
                self.assertLessEqual(turn_share(a, b), 1.0)


class TestShapeStickPair(unittest.TestCase):
    """The pure mapping, over every pair of track bytes."""

    ALL = range(MIN_OUTPUT, MAX_OUTPUT + 1)
    COARSE = range(MIN_OUTPUT, MAX_OUTPUT + 1, 6)

    def test_scale_one_is_the_expo_alone(self):
        for l in self.COARSE:
            for r in self.COARSE:
                self.assertEqual(shape_stick_pair(l, r, EXPO, 1.0),
                                 apply_stick_expo_pair(l, r, EXPO))

    def test_straight_is_not_changed(self):
        for b in self.ALL:
            self.assertEqual(shape_stick_pair(b, b, EXPO, PIVOT),
                             apply_stick_expo_pair(b, b, EXPO))
            self.assertEqual(shape_stick_pair(b, b, 0.0, PIVOT), (b, b))

    def test_neutral_stays_neutral(self):
        self.assertEqual(shape_stick_pair(C, C, EXPO, PIVOT), (C, C))

    def test_full_pivot_runs_at_half_the_track_speed(self):
        self.assertEqual(shape_stick_pair(MAX_OUTPUT, MIN_OUTPUT, EXPO, PIVOT), (190, 63))
        self.assertEqual(shape_stick_pair(MIN_OUTPUT, MAX_OUTPUT, EXPO, PIVOT), (63, 190))

    def test_one_stick_turn_runs_at_three_quarters(self):
        self.assertEqual(shape_stick_pair(MAX_OUTPUT, C, EXPO, PIVOT), (222, C))
        self.assertEqual(shape_stick_pair(C, MIN_OUTPUT, EXPO, PIVOT), (C, 32))

    def test_gentle_arc_is_nearly_unchanged(self):
        # Outer full, inner at 80 %: turn share 0.1, both tracks x 0.95.
        left, right = shape_stick_pair(MAX_OUTPUT, C + 102, EXPO, PIVOT)
        self.assertEqual((left, right), (248, 223))

    def test_never_more_than_the_expo_alone_and_same_sign(self):
        for l in self.COARSE:
            for r in self.COARSE:
                el, er = apply_stick_expo_pair(l, r, EXPO)
                sl, sr = shape_stick_pair(l, r, EXPO, PIVOT)
                for e, s in ((el, sl), (er, sr)):
                    self.assertLessEqual(abs(_off(s)), abs(_off(e)), (l, r))
                    self.assertGreaterEqual(_off(s) * _off(e), 0, (l, r))

    def test_turn_radius_is_kept(self):
        # The L:R ratio after shaping equals the ratio of the linear
        # deflections (within the one-byte rounding of each track).
        for l in self.COARSE:
            for r in self.COARSE:
                sl, sr = shape_stick_pair(l, r, EXPO, PIVOT)
                xl = _off(l) / (128.0 if l >= C else 126.0)
                xr = _off(r) / (128.0 if r >= C else 126.0)
                yl = _off(sl) / (128.0 if sl >= C else 126.0)
                yr = _off(sr) / (128.0 if sr >= C else 126.0)
                # yl * xr == yr * xl when the ratio is kept.
                self.assertAlmostEqual(yl * xr, yr * xl, delta=0.012, msg=(l, r, sl, sr))

    def test_more_stick_difference_never_gives_less_turn(self):
        # Outer stick fixed, inner stick swept from equal to opposite: the
        # output difference must never fall (one byte of rounding allowed).
        for outer in (C + 20, C + 50, C + 90, MAX_OUTPUT):
            prev = None
            for inner in range(outer, MIN_OUTPUT - 1, -1):
                if abs(_off(inner)) / 126.0 > _off(outer) / 128.0:
                    break  # inner would become the larger stick
                sl, sr = shape_stick_pair(outer, inner, EXPO, PIVOT)
                diff = sl - sr
                if prev is not None:
                    self.assertGreaterEqual(diff, prev - 1, (outer, inner))
                prev = max(diff, prev) if prev is not None else diff

    def test_pushing_a_stick_never_slows_its_own_track(self):
        for other in self.COARSE:
            prev = None
            for own in self.ALL:
                sl, _ = shape_stick_pair(own, other, EXPO, PIVOT)
                if prev is not None:
                    self.assertGreaterEqual(sl, prev - 1, (own, other))
                prev = max(sl, prev) if prev is not None else sl

    def test_below_the_floor_is_clamped(self):
        self.assertEqual(MIN_PIVOT_SCALE, 0.5)
        for p in (0.0, 0.2, 0.49, -1.0):
            for pair in ((MAX_OUTPUT, MIN_OUTPUT), (200, 90), (160, 126)):
                self.assertEqual(shape_stick_pair(*pair, EXPO, p),
                                 shape_stick_pair(*pair, EXPO, MIN_PIVOT_SCALE))

    def test_above_one_is_off(self):
        self.assertEqual(shape_stick_pair(MAX_OUTPUT, MIN_OUTPUT, EXPO, 3.0),
                         apply_stick_expo_pair(MAX_OUTPUT, MIN_OUTPUT, EXPO))

    def test_mirror_left_right(self):
        for l in self.COARSE:
            for r in self.COARSE:
                a = shape_stick_pair(l, r, EXPO, PIVOT)
                b = shape_stick_pair(r, l, EXPO, PIVOT)
                self.assertEqual(a, (b[1], b[0]))


# --------------------------------------------------------------------------
# Controller: the scale is on the RC sticks only.
# --------------------------------------------------------------------------

class _Motor:
    def __init__(self):
        self.commands = []

    def set_tracks(self, left_byte, right_byte):
        self.commands.append((left_byte, right_byte))

    def stop(self):
        pass

    def get_telemetry(self):
        return None


class _Relay:
    def set_armed(self, armed):
        pass


class _Shutdown:
    def schedule_shutdown(self, delay_seconds):
        pass


ARMED_RC = RCInputs(ch1_us=1500, ch2_us=1500, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                    last_update_mono_s=0.0)


def _cfg(pivot_scale):
    no_slew = replace(default_config.slew_limiter, enabled=False)
    return replace(default_config, slew_limiter=no_slew,
                   rc_map=replace(default_config.rc_map, pivot_scale=pivot_scale))


def _first_cmd(pivot_scale, ch1, ch2, bt=None):
    with unittest.mock.patch("pi_app.control.controller.config", _cfg(pivot_scale)):
        ctrl = Controller(motor_driver=_Motor(), arm_relay=_Relay(),
                          shutdown_scheduler=_Shutdown(),
                          safety_params=SafetyParams(arm_high_persist_s=0.0))
        ctrl.process(ARMED_RC, now_epoch_s=0.5)
        rc = replace(ARMED_RC, ch1_us=ch1, ch2_us=ch2)
        cmd, _, telem = ctrl.process(rc, now_epoch_s=1.0, bt_override_bytes=bt)
    assert cmd.is_armed
    return cmd, telem


def _lin(us):
    return map_pulse_to_byte_saturated(us, 1950, 1050)


class TestControllerTurnScale(unittest.TestCase):

    def test_rc_pivot_is_halved(self):
        off, _ = _first_cmd(1.0, 1800, 1200)
        on, _ = _first_cmd(PIVOT, 1800, 1200)
        self.assertEqual((on.left_byte, on.right_byte),
                         shape_stick_pair(_lin(1800), _lin(1200), EXPO, PIVOT))
        self.assertAlmostEqual(_off(on.left_byte), _off(off.left_byte) / 2.0, delta=1.0)
        self.assertAlmostEqual(_off(on.right_byte), _off(off.right_byte) / 2.0, delta=1.0)

    def test_rc_straight_is_unchanged(self):
        for us in (1600, 1725, 1900, 2000, 1300, 1050):
            off, _ = _first_cmd(1.0, us, us)
            on, _ = _first_cmd(PIVOT, us, us)
            self.assertEqual((on.left_byte, on.right_byte), (off.left_byte, off.right_byte))

    def test_steering_intent_does_not_change(self):
        # The heading hold and the straight latch read the linear sticks.
        for ch1, ch2 in ((1580, 1500), (1650, 1500), (1700, 1600), (1900, 1800),
                         (1610, 1390), (1800, 1200), (1725, 1725)):
            _, t_off = _first_cmd(1.0, ch1, ch2)
            _, t_on = _first_cmd(PIVOT, ch1, ch2)
            self.assertAlmostEqual(t_on["steering_input"], t_off["steering_input"], places=9)
            self.assertEqual(t_on.get("straight_intent"), t_off.get("straight_intent"))

    def test_phone_teleop_bytes_are_not_scaled(self):
        for bt in ((254, 0), (190, 62), (200, 126)):
            on, _ = _first_cmd(PIVOT, 1500, 1500, bt=bt)
            self.assertEqual((on.left_byte, on.right_byte), bt)


# --------------------------------------------------------------------------
# Heading hold: the capture waits for the rotation to stop (MANUAL).
# --------------------------------------------------------------------------

class ScriptedImu:
    """IMU reader whose heading and yaw rate the test sets (CW-positive)."""

    use_mag = False
    calibration_path = None

    def __init__(self, heading_deg=100.0, yaw_dps=0.0):
        self.heading_deg = heading_deg
        self.yaw_dps = yaw_dps
        self.stale = False  # like OakImuReader: frozen heading, yaw rate 0
        self._frozen = heading_deg

    def calibrate_gyro(self, duration_s=3.0):
        return (0.0, 0.0, 0.0)

    def calibrate_mag_hard_iron(self, duration_s=5.0):
        return (0.0, 0.0, 0.0)

    def read(self):
        if self.stale:
            return {"heading_deg": self._frozen % 360.0, "gz_dps": 0.0,
                    "roll_deg": 0.0, "pitch_deg": 0.0,
                    "integrate_status": "stale", "sample_age_s": 0.9}
        self._frozen = self.heading_deg
        return {
            "heading_deg": self.heading_deg % 360.0,
            "gz_dps": self.yaw_dps,
            "roll_deg": 0.0,
            "pitch_deg": 0.0,
            "integrate_status": "ok",
            "sample_age_s": 0.01,
        }


def _comp(imu, **overrides):
    return ImuSteeringCompensator(ImuSteeringConfig(calibration_timeout_s=0.1, **overrides), imu)


class TestCaptureWaitsForRotation(unittest.TestCase):
    DT = 0.05

    def _turn_then_even(self, comp, imu, yaw, defer=True):
        """Steer (non-neutral) at heading 100, then even the sticks at 130
        with the robot still rotating at ``yaw``."""
        imu.heading_deg, imu.yaw_dps = 100.0, 0.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=defer)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 100.0)
        imu.yaw_dps = yaw
        self.assertIsNone(comp.update(0.6, self.DT, defer_capture_while_rotating=defer))
        imu.heading_deg = 130.0
        return comp.update(0.0, self.DT, defer_capture_while_rotating=defer)

    def test_no_capture_while_rotating_and_damping_only(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        corr = self._turn_then_even(comp, imu, yaw=60.0)
        st = comp.get_status()
        self.assertTrue(comp.capture_pending)
        self.assertAlmostEqual(st.target_heading_deg, 100.0, msg="captured mid-rotation")
        # Damping only: the D-term (-kd * filtered yaw rate), no P, no I.
        # It opposes the rotation.
        self.assertAlmostEqual(corr, st.pid_d)
        self.assertLess(corr, -10.0)
        self.assertGreaterEqual(corr, -comp.config.kd * 60.0)
        self.assertEqual(st.pid_p, 0.0)
        self.assertEqual(st.pid_i, 0.0)
        self.assertEqual(st.pid_error_deg, 0.0)
        self.assertEqual(st.integral_error, 0.0)

    def test_damping_opposes_the_rotation_in_both_directions(self):
        for yaw in (80.0, 25.0, -25.0, -80.0):
            imu = ScriptedImu()
            comp = _comp(imu)
            corr = self._turn_then_even(comp, imu, yaw=yaw)
            self.assertLess(corr * yaw, 0.0, yaw)
            self.assertLessEqual(abs(corr), comp.config.max_correction)

    def test_captures_where_the_rotation_stops_not_where_the_sticks_evened(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        # Coast: 130 -> 142 deg while the yaw rate decays.
        for heading, yaw in ((134.0, 45.0), (138.0, 30.0), (141.0, 15.0)):
            imu.heading_deg, imu.yaw_dps = heading, yaw
            comp.update(0.0, self.DT, defer_capture_while_rotating=True)
            self.assertTrue(comp.capture_pending)
            self.assertAlmostEqual(comp.get_status().target_heading_deg, 100.0)
        imu.heading_deg, imu.yaw_dps = 142.0, 8.0
        corr = comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        st = comp.get_status()
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(st.target_heading_deg, 142.0)
        self.assertEqual(st.pid_error_deg, 0.0)
        # No drive back toward 130: only what is left of the damping.
        self.assertEqual(st.pid_p, 0.0)
        self.assertAlmostEqual(corr, st.pid_d + st.pid_i)
        self.assertGreater(corr, -8.0)
        # The hold is alive afterwards: a 5 deg drift right is corrected left.
        imu.heading_deg, imu.yaw_dps = 147.0, 0.0
        self.assertLess(comp.update(0.0, self.DT, defer_capture_while_rotating=True), -3.0)

    def test_old_behaviour_drove_back(self):
        """The case this fixes, with the wait off: the target is the heading
        at the instant the sticks evened, so the coast becomes an error."""
        imu = ScriptedImu()
        comp = _comp(imu, manual_capture_max_yaw_rate_dps=0.0)
        self._turn_then_even(comp, imu, yaw=60.0)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 130.0)
        imu.heading_deg, imu.yaw_dps = 142.0, 0.0
        self.assertLess(comp.update(0.0, self.DT, defer_capture_while_rotating=True), -10.0)

    def test_timeout_captures_anyway(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=30.0)
        waited = self.DT
        heading = 130.0
        while waited + self.DT < comp.config.manual_capture_max_wait_s - 1e-9:
            heading += 30.0 * self.DT
            imu.heading_deg = heading
            comp.update(0.0, self.DT, defer_capture_while_rotating=True)
            waited += self.DT
            self.assertTrue(comp.capture_pending, waited)
        heading += 30.0 * self.DT
        imu.heading_deg = heading
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(_signed(comp.get_status().target_heading_deg - heading), 0.0)

    def test_one_late_tick_does_not_use_up_the_wait(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        comp.update(0.0, 60.0, defer_capture_while_rotating=True)
        self.assertTrue(comp.capture_pending)
        self.assertLessEqual(comp._capture_pending_s, self.DT + CAPTURE_WAIT_MAX_STEP_S + 1e-9)

    def test_slow_rotation_captures_at_once(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=9.0)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 130.0)

    def test_steering_again_drops_the_wait(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        self.assertIsNone(comp.update(0.6, self.DT, defer_capture_while_rotating=True))
        self.assertFalse(comp.capture_pending)
        # Back to neutral, now slow: an ordinary capture.
        imu.heading_deg, imu.yaw_dps = 170.0, 2.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 170.0)

    def test_without_the_flag_the_capture_is_immediate(self):
        """WAYPOINT_NAV and every other caller: nothing changes."""
        imu = ScriptedImu()
        comp = _comp(imu)
        corr = self._turn_then_even(comp, imu, yaw=60.0, defer=False)
        st = comp.get_status()
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(st.target_heading_deg, 130.0)
        self.assertEqual(st.pid_error_deg, 0.0)  # captured at this heading
        self.assertAlmostEqual(corr, st.pid_d)

    def test_a_wait_from_manual_ends_without_a_capture_in_another_mode(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        self.assertTrue(comp.capture_pending)
        comp.set_target_heading(250.0)  # waypoint nav's own target
        self.assertFalse(comp.capture_pending)
        imu.heading_deg, imu.yaw_dps = 140.0, 3.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=False)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 250.0,
                               msg="a left-over wait overwrote the waypoint target")

    def test_mode_change_during_the_wait_never_runs_the_pid_on_the_old_target(self):
        """Grok review db9763a5: while a capture waits, the target is still
        the heading from BEFORE the turn. A non-deferring update (another
        mode) must not run P+I toward it: it captures the current heading.
        The robot is still turning here, as it would be mid-coast."""
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)       # target still 100
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 100.0)
        imu.heading_deg, imu.yaw_dps = 190.0, 40.0      # 90 deg past it
        corr = comp.update(0.0, self.DT, defer_capture_while_rotating=False)
        st = comp.get_status()
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(st.target_heading_deg, 190.0)
        self.assertEqual(st.pid_error_deg, 0.0)
        self.assertEqual(st.pid_p, 0.0)
        self.assertEqual(st.integral_error, 0.0)
        self.assertAlmostEqual(corr, st.pid_d)

    def test_the_wait_starts_with_an_empty_integral(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        imu.heading_deg = 100.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        imu.heading_deg = 104.0                          # error builds an integral
        for _ in range(10):
            comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertNotEqual(comp.get_status().integral_error, 0.0)
        imu.yaw_dps = 60.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)  # still neutral
        comp.reset_target_heading(defer_while_rotating=True)          # starts the wait
        self.assertTrue(comp.capture_pending)
        self.assertEqual(comp.get_status().integral_error, 0.0)

    def test_reversed_rotation_ends_the_wait(self):
        """The rotation the wait started on has stopped once the yaw rate
        changes sign, even if the robot now turns the other way fast."""
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        imu.heading_deg, imu.yaw_dps = 141.0, 30.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertTrue(comp.capture_pending)
        imu.heading_deg, imu.yaw_dps = 140.0, -25.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 140.0)

    def test_the_wait_survives_a_stale_blip(self):
        """A stale sample during the coast (short drops come every few
        seconds): no correction while stale, the fresh edge sets the
        target, and the wait goes on until the rotation has stopped."""
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        imu.stale = True
        self.assertIsNone(comp.update(0.0, self.DT, defer_capture_while_rotating=True))
        self.assertTrue(comp.capture_pending)
        imu.stale = False
        imu.heading_deg, imu.yaw_dps = 150.0, 40.0       # fresh, still turning
        corr = comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        st = comp.get_status()
        self.assertTrue(comp.capture_pending)
        self.assertAlmostEqual(st.target_heading_deg, 150.0)  # never the old 100
        self.assertEqual(st.pid_p, 0.0)
        self.assertLess(corr, 0.0)                        # damping only
        imu.heading_deg, imu.yaw_dps = 156.0, 5.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 156.0)

    def test_deferred_reset_on_a_stale_heading_waits(self):
        """A stale heading reports a yaw rate of 0, which says nothing
        about the rotation: the deferred reset must not take it as 'at
        rest' and capture."""
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        imu.stale = True
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        comp.reset_target_heading(defer_while_rotating=True)
        self.assertTrue(comp.capture_pending)
        imu.stale = False
        imu.heading_deg, imu.yaw_dps = 150.0, 40.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertTrue(comp.capture_pending)
        self.assertEqual(comp.get_status().pid_p, 0.0)

    def test_reset_target_heading_plain_is_immediate_and_ends_the_wait(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=60.0)
        comp.reset_target_heading()
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 130.0)

    def test_reset_target_heading_deferred_waits_while_rotating(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        imu.heading_deg = 100.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        imu.heading_deg, imu.yaw_dps = 130.0, 60.0
        comp.update(0.05, self.DT, defer_capture_while_rotating=True)  # still neutral
        comp.reset_target_heading(defer_while_rotating=True)
        self.assertTrue(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 100.0)
        # The next update sees the rotation stopped and captures there.
        imu.heading_deg, imu.yaw_dps = 136.0, 2.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 136.0)
        # At rest the deferred reset is an ordinary reset.
        imu.heading_deg = 150.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        comp.reset_target_heading(defer_while_rotating=True)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 150.0)

    def test_first_pid_tick_after_the_wait_integrates(self):
        imu = ScriptedImu()
        comp = _comp(imu)
        self._turn_then_even(comp, imu, yaw=200.0)  # damping at the clamp
        self.assertEqual(comp.get_status().pid_correction, -comp.config.max_correction)
        imu.heading_deg, imu.yaw_dps = 140.0, 0.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)  # capture at 140
        imu.heading_deg = 144.0
        comp.update(0.0, self.DT, defer_capture_while_rotating=True)
        self.assertAlmostEqual(comp.get_status().integral_error, -4.0 * self.DT)


class TestControllerPassesTheFlag(unittest.TestCase):
    """MANUAL defers; WAYPOINT_NAV does not."""

    def _controller(self, comp, clock):
        cfg = default_config
        patches = [
            unittest.mock.patch("pi_app.control.controller.time.monotonic", lambda: clock["t"]),
            unittest.mock.patch("pi_app.control.controller.config", cfg),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        ctrl = Controller(motor_driver=_Motor(), arm_relay=_Relay(),
                          shutdown_scheduler=_Shutdown(), imu_compensator=comp)
        ctrl._safety_state.is_armed = True
        return ctrl

    def _tick(self, ctrl, clock, ch1, ch2):
        clock["t"] += TICK_S
        rc = RCInputs(ch1_us=ch1, ch2_us=ch2, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                      last_update_mono_s=clock["t"])
        return ctrl.process(rc)[2]

    def test_manual_pivot_then_even_sticks_does_not_drive_back(self):
        """18:09:31 on 2026-11-30: sticks evened at 116 deg/s and the hold
        went straight to the 35-byte cap, then on to drive the robot back."""
        clock = {"t": 5_000.0}
        imu = ScriptedImu(heading_deg=100.0)
        comp = ImuSteeringCompensator(ImuSteeringConfig(calibration_timeout_s=0.1), imu)
        ctrl = self._controller(comp, clock)
        for _ in range(10):
            self._tick(ctrl, clock, 1800, 1800)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 100.0)
        # Pivot right: heading 100 -> 160.
        for i in range(20):
            imu.heading_deg = 100.0 + 3.0 * (i + 1)
            imu.yaw_dps = 90.0
            self._tick(ctrl, clock, 1850, 1150)
        # Even sticks; the robot coasts 160 -> 172 while the rate decays.
        coast = [(164.0, 60.0), (167.0, 45.0), (169.5, 30.0), (171.0, 18.0), (172.0, 6.0)]
        applied = []
        for heading, yaw in coast:
            imu.heading_deg, imu.yaw_dps = heading, yaw
            t = self._tick(ctrl, clock, 1800, 1800)
            applied.append(t.get("imu_correction_applied") or 0.0)
            # Never a push WITH the rotation, never a P/I drive.
            self.assertLessEqual(applied[-1], 0.0)
            self.assertEqual(t.get("pid_p"), 0.0)
        self.assertFalse(comp.capture_pending)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 172.0)
        # Robot at rest on 172: no heading error, so nothing drives it
        # back. What is left is the tail of the yaw-rate filter: D only,
        # from the rate at the capture (6 deg/s), fading out. Since
        # 2026-12-08 the filter is a real low-pass (dterm_ema_alpha 0.9,
        # about 0.3 s at this 33 ms tick), so the tail is bounded by the
        # damping of the capture rate and gets 1.5 s to fade. With 0.3 the
        # bound was 2 bytes and 10 ticks.
        imu.yaw_dps = 0.0
        after = []
        for _ in range(45):
            t = self._tick(ctrl, clock, 1800, 1800)
            self.assertEqual(t.get("pid_error_deg"), 0.0)
            after.append(t.get("imu_correction_applied") or 0.0)
        kd = ImuSteeringConfig().kd
        self.assertLessEqual(max(abs(c) for c in after), kd * 6.0 + 1e-6,
                             "the hold drove the robot back after the turn")
        self.assertTrue(all(abs(b) <= abs(a) + 1e-9 for a, b in zip(after, after[1:])),
                        "the tail must only fade")
        # Only against the right turn that just ended, never across zero.
        self.assertTrue(all(c <= 1e-9 for c in after))
        self.assertLess(abs(after[-1]), 0.05)

    def test_with_the_wait_off_the_same_run_drives_back(self):
        """The same run with the old capture: the test above must be able
        to fail."""
        clock = {"t": 5_000.0}
        imu = ScriptedImu(heading_deg=100.0)
        comp = ImuSteeringCompensator(
            ImuSteeringConfig(calibration_timeout_s=0.1,
                              manual_capture_max_yaw_rate_dps=0.0), imu)
        ctrl = self._controller(comp, clock)
        for _ in range(10):
            self._tick(ctrl, clock, 1800, 1800)
        for i in range(20):
            imu.heading_deg = 100.0 + 3.0 * (i + 1)
            imu.yaw_dps = 90.0
            self._tick(ctrl, clock, 1850, 1150)
        for heading, yaw in ((164.0, 60.0), (167.0, 45.0), (169.5, 30.0),
                             (171.0, 18.0), (172.0, 6.0)):
            imu.heading_deg, imu.yaw_dps = heading, yaw
            self._tick(ctrl, clock, 1800, 1800)
        self.assertAlmostEqual(comp.get_status().target_heading_deg, 164.0)
        imu.yaw_dps = 0.0
        after = [self._tick(ctrl, clock, 1800, 1800).get("imu_correction_applied") or 0.0
                 for _ in range(10)]
        self.assertLess(min(after), -5.0)

    def test_controller_flag_follows_the_mode(self):
        clock = {"t": 5_000.0}
        imu = ScriptedImu(heading_deg=100.0)
        comp = ImuSteeringCompensator(ImuSteeringConfig(calibration_timeout_s=0.1), imu)
        ctrl = self._controller(comp, clock)
        seen = []
        real = comp.update

        def spy(steering_input, dt, defer_capture_while_rotating=False):
            seen.append(defer_capture_while_rotating)
            return real(steering_input, dt,
                        defer_capture_while_rotating=defer_capture_while_rotating)

        comp.update = spy
        self._tick(ctrl, clock, 1800, 1800)
        self.assertEqual(seen, [True])
        ctrl._mode = "WAYPOINT_NAV"
        seen.clear()
        ctrl._apply_imu_compensation(0.0, clock["t"] + 1.0)
        self.assertEqual(seen, [False])


if __name__ == "__main__":
    unittest.main()
