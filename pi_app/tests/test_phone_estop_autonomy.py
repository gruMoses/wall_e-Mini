"""Phone (/drive) E-STOP latch vs FOLLOW_ME / WAYPOINT_NAV (2026-11-28).

In those modes the controller ignores the phone's override bytes, so before
this the phone E-STOP stopped neither. Now the controller reads the latch on
every tick: a running autonomous mode stops at once (pack-guard style exit),
starts are refused while it stands, a start that raced the latch is left on
the next tick, and a getter that raises reads as latched (fail closed).
"""

from unittest.mock import MagicMock

from config import FollowMeConfig
from pi_app.control.follow_me import FollowMeController
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.tests.test_pack_guard_controller import DRIVE_PERSON, DT, GuardMotor, _Base

NEUTRAL = (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)


class _Latch:
    def __init__(self):
        self.on = False

    def __call__(self):
        return self.on


class TestPhoneEstopFollowMe(_Base):
    def _following(self):
        motor = GuardMotor()
        latch = _Latch()
        c = self.make(motor, follow_me=FollowMeController(FollowMeConfig()))
        c.set_operator_estop_getter(latch)
        c.set_person_detections([DRIVE_PERSON])
        self.tick(c)                                   # arm
        self.tick(c, {"ch4": 1900})                    # FOLLOW_ME by ch4
        self.assertEqual(c._mode, "FOLLOW_ME")
        for _ in range(30):
            cmd, _, _ = self.tick(c, {"ch4": 1900})
        self.assertGreater(cmd.left_byte, CENTER_OUTPUT_VALUE + 20)   # moving
        return motor, latch, c

    def test_latch_stops_a_running_follow_me_at_once_and_it_stays_stopped(self):
        motor, latch, c = self._following()
        latch.on = True
        with self.assertLogs("pi_app.control.controller", level="WARNING") as cm:
            cmd, _, telem = self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "MANUAL")
        self.assertFalse(c._safety_state.follow_me_active)
        self.assertEqual(telem.get("follow_me_exit_reason"), "phone_estop")
        self.assertTrue(any("phone E-STOP latched" in m for m in cm.output))
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        self.assertEqual(motor.commands[-1], NEUTRAL)
        # ch4 cycled low then high while the latch stands: no restart.
        for _ in range(20):
            self.tick(c, {"ch4": 1000})
        for _ in range(20):
            cmd, _, _ = self.tick(c, {"ch4": 1900})
            self.assertEqual(c._mode, "MANUAL")
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)

    def test_web_start_refused_while_latched_and_allowed_after_clear(self):
        motor = GuardMotor()
        latch = _Latch()
        c = self.make(motor, follow_me=FollowMeController(FollowMeConfig()))
        c.set_operator_estop_getter(latch)
        c.set_person_detections([DRIVE_PERSON])
        self.tick(c)                                   # arm
        latch.on = True
        with self.assertLogs("pi_app.control.controller", level="WARNING"):
            self.assertFalse(c.activate_follow_me())
        self.assertEqual(c._mode, "MANUAL")
        latch.on = False
        self.assertTrue(c.activate_follow_me())
        self.assertEqual(c._mode, "FOLLOW_ME")

    def test_start_that_raced_the_latch_is_left_before_any_command(self):
        """Grok 7b62a761: a start passed the latch check, then the E-STOP
        latched, then the start wrote the mode. The next tick must leave it
        before computing a follow-me command."""
        motor, latch, c = self._following()           # ch4 held high
        c.deactivate_follow_me()                       # web stop, ch4 stays high
        self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "MANUAL")
        self.assertTrue(c.activate_follow_me())        # web start passed the check
        latch.on = True                                # E-STOP lands now
        with self.assertLogs("pi_app.control.controller", level="WARNING") as cm:
            cmd, _, telem = self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual(telem.get("follow_me_exit_reason"), "phone_estop")
        self.assertTrue(any("FOLLOW_ME stopped: phone E-STOP latched" in m for m in cm.output))
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)

    def test_gesture_start_refused_while_latched(self):
        from pi_app.control.gesture_control import GestureEvent
        from pi_app.tests.test_pack_guard_controller import _Gesture
        gesture = _Gesture()
        motor = GuardMotor()
        latch = _Latch()
        c = self.make(motor, follow_me=FollowMeController(FollowMeConfig()),
                      gesture_controller=gesture)
        c.set_operator_estop_getter(latch)
        c.set_person_detections([DRIVE_PERSON])
        self.tick(c)                                   # arm
        latch.on = True
        gesture.next_event = GestureEvent.ACTIVATE
        _, _, telem = self.tick(c)
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual(telem["gesture"].get("event_reason"), "blocked_phone_estop")

    def test_getter_that_raises_reads_as_latched(self):
        motor, latch, c = self._following()

        def boom():
            raise RuntimeError("session gone")
        c.set_operator_estop_getter(boom)
        with self.assertLogs("pi_app.control.controller", level="WARNING") as cm:
            cmd, _, _ = self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        self.assertTrue(any("treating it as latched" in m for m in cm.output))

    def test_no_getter_changes_nothing(self):
        motor = GuardMotor()
        c = self.make(motor, follow_me=FollowMeController(FollowMeConfig()))
        c.set_person_detections([DRIVE_PERSON])
        self.tick(c)
        self.tick(c, {"ch4": 1900})
        for _ in range(5):
            self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "FOLLOW_ME")


class TestNoSnapWhenThePhoneOverrideEnds(_Base):
    """Grok 9176eb9e: after a phone E-STOP the session's last neutral stays
    fresh 0.6 s; the bt-neutral bypass marked the slew "no motion seen", so
    when it went stale snap_first_command sent a held RC stick in one tick."""

    def tick_bt(self, c, bt, rc_kwargs=None):
        self.clock["t"] += DT
        now = self.clock["t"]
        from pi_app.tests.test_pack_guard_controller import _rc
        return c.process(_rc(now, **(rc_kwargs or {})), bt_override_bytes=bt, now_epoch_s=now)

    def _assert_ramps(self, c, rc_kwargs):
        from config import config as default_config
        accel = float(default_config.slew_limiter.manual_accel_bps) * DT
        outs = []
        for _ in range(6):
            cmd, _, _ = self.tick_bt(c, None, rc_kwargs)
            outs.append(cmd.left_byte)
        self.assertEqual(outs[0], CENTER_OUTPUT_VALUE)          # no jump on the handover
        for prev, cur in zip(outs, outs[1:]):
            self.assertLessEqual(cur - prev, accel + 1)         # ramp, never a step
        self.assertGreater(outs[-1], CENTER_OUTPUT_VALUE)       # the stick drives again

    def test_phone_estop_during_follow_me_then_held_stick_ramps(self):
        motor = GuardMotor()
        latch = _Latch()
        c = self.make(motor, follow_me=FollowMeController(FollowMeConfig()))
        c.set_operator_estop_getter(latch)
        c.set_person_detections([DRIVE_PERSON])
        self.tick_bt(c, None)                                       # arm
        self.tick_bt(c, (126, 126), {"ch4": 1900})                  # phone armed, FOLLOW_ME by ch4
        for _ in range(30):
            cmd, _, _ = self.tick_bt(c, (126, 126), {"ch4": 1900})
        self.assertEqual(c._mode, "FOLLOW_ME")
        self.assertGreater(cmd.left_byte, CENTER_OUTPUT_VALUE + 20)
        latch.on = True                                             # phone E-STOP
        c.set_person_detections([])
        held = {"ch4": 1900, "ch": 2000}                            # RC stick held forward
        with self.assertLogs("pi_app.control.controller", level="WARNING"):
            cmd, _, _ = self.tick_bt(c, (126, 126), held)
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        for _ in range(6):                                          # last neutral fresh 0.6 s
            cmd, _, _ = self.tick_bt(c, (126, 126), held)
            self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        self._assert_ramps(c, held)                                 # override stale -> RC

    def test_phone_still_moving_when_it_ends_is_not_stepped_to_neutral(self):
        """The guard holds only an output already at neutral: a phone drive
        still moving keeps ramping from where it is (Grok ecb384f8)."""
        motor = GuardMotor()
        c = self.make(motor)
        self.tick_bt(c, None)                                       # arm
        for _ in range(15):
            cmd, _, _ = self.tick_bt(c, (170, 170), {"ch": 2000})   # phone drives forward
        moving = cmd.left_byte
        self.assertGreater(moving, CENTER_OUTPUT_VALUE + 20)
        cmd, _, _ = self.tick_bt(c, None, {"ch": 2000})             # override ends, stick held
        self.assertGreater(cmd.left_byte, CENTER_OUTPUT_VALUE + 20) # no step to neutral

    def test_manual_phone_neutral_then_stale_with_held_stick_ramps(self):
        motor = GuardMotor()
        c = self.make(motor)
        self.tick_bt(c, None)                                       # arm, sticks centred
        held = {"ch": 2000}
        for _ in range(5):
            cmd, _, _ = self.tick_bt(c, (126, 126), held)           # phone holds neutral
            self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        self._assert_ramps(c, held)


class TestPhoneEstopWaypointNav(_Base):
    def test_start_refused_and_a_running_run_is_left(self):
        motor = GuardMotor()
        latch = _Latch()
        nav = MagicMock()
        nav.completed = False
        c = self.make(motor, waypoint_nav=nav)
        c.set_operator_estop_getter(latch)
        latch.on = True
        self.assertEqual(c.waypoint_nav_activation_blocked(), "phone_estop")
        self.assertEqual(c.activate_waypoint_nav(), "phone_estop")
        self.assertNotEqual(c._mode, "WAYPOINT_NAV")

        # A run already in progress (it started before the latch).
        self.tick(c)                                   # arm
        c._mode = "WAYPOINT_NAV"
        with self.assertLogs("pi_app.control.controller", level="WARNING") as cm:
            cmd, _, telem = self.tick(c)
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual(telem.get("waypoint_nav_exit_reason"), "phone_estop")
        self.assertEqual((cmd.left_byte, cmd.right_byte), NEUTRAL)
        self.assertTrue(any("WAYPOINT_NAV stopped: phone E-STOP latched" in m for m in cm.output))
