"""Blind-depth floor (2026-12-17, docs/blind_depth_floor.md).

When the depth corridor rejects its reading for too little valid depth,
the reader publishes "clear". The autonomous modes now stop when that has
lasted blind_depth_engage_s; MANUAL is unchanged (Kevin, 2026-12-17).
"""

import logging
import math
import random
import time
import unittest
from unittest.mock import patch

import numpy as np

from config import ObstacleAvoidanceConfig, FollowMeConfig, config as default_config
from pi_app.control.blind_depth_floor import (
    BlindDepthFloor,
    CorridorQuality,
    FAIL_CLOSED_QUALITY,
)
from pi_app.control.controller import Controller, RCInputs, _ROUTE_LEG_MODES
from pi_app.control.follow_me import FollowMeController, PersonDetection
from pi_app.control.mapping import CENTER_OUTPUT_VALUE as C
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.control.state import AutonomyCommand
from pi_app.hardware.oak_depth import OakDepthReader
from pi_app.tests.test_hard_stop_turn_ramp import _Harness, DT, FOLLOW_STEP, WAYPOINT_STEP
from pi_app.tests.test_waypoint_nav_heading_guard import _clock, _Rig

OA = default_config.obstacle_avoidance


def blind(age=0.0):
    return CorridorQuality(rejected=True, valid_pct=1.0, support_px=300, age_s=age)


def good(pct=20.0, age=0.0):
    return CorridorQuality(rejected=False, valid_pct=pct, support_px=15000, age_s=age)


def _floor(**kw):
    args = dict(enabled=True, engage_s=0.5, gap_s=0.2, release_valid_pct=10.0, release_s=0.5,
                stale_s=0.5)
    args.update(kw)
    return BlindDepthFloor(**args)


def _feed(f, t0, samples, dt=1.0 / 15):
    """Feed (quality) samples at 15 Hz from t0; return (t_end, states)."""
    t = t0
    out = []
    for q in samples:
        out.append(f.update(t, q))
        t += dt
    return t, out


class TestConfig(unittest.TestCase):
    def test_production_values(self):
        self.assertTrue(OA.blind_depth_floor_enabled)
        self.assertEqual(OA.blind_depth_engage_s, OA.stale_timeout_s)  # same budget as stale
        self.assertEqual(OA.blind_depth_autonomous_scale, 0.0)          # stop, as stale depth
        self.assertGreater(OA.blind_depth_release_valid_pct, OA.min_valid_pct)  # level hysteresis
        self.assertGreater(OA.blind_depth_release_s, 0.0)                 # time hysteresis
        self.assertEqual(OA.stale_policy, "stop")

    def test_bad_times_refused(self):
        with self.assertRaises(ValueError):
            BlindDepthFloor(engage_s=0.0)
        with self.assertRaises(ValueError):
            BlindDepthFloor(release_s=0.0)


class TestRule(unittest.TestCase):
    def test_blink_of_one_or_two_frames_never_engages(self):
        f = _floor()
        t = 0.0
        for _ in range(50):  # 2 blind frames, 4 measured frames, repeated for ~20 s
            t, st = _feed(f, t, [blind(), blind()] + [good()] * 4)
            self.assertFalse(any(s.engaged for s in st))

    def test_engages_after_engage_s_of_blind(self):
        f = _floor()
        st = [f.update(0.0 + i * 0.05, blind()) for i in range(10)]  # 0.00 .. 0.45 s
        self.assertFalse(any(s.engaged for s in st))
        s = f.update(0.5, blind())
        self.assertTrue(s.engaged)
        self.assertEqual(s.event, "engaged")
        self.assertTrue(f.update(0.55, blind()).engaged)

    def test_flicker_with_single_measured_polls_engages(self):
        # Rejected on 2 of 3 polls: the corridor publishes "clear" most of the time.
        f = _floor()
        _, st = _feed(f, 0.0, [blind(), blind(), good()] * 6)
        self.assertTrue(any(s.engaged for s in st))

    def test_measured_stretch_of_gap_s_restarts_the_count(self):
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 6)            # 0.4 s blind
        t, _ = _feed(f, t, [good()] * 4)               # 0.27 s measured >= gap
        t, st = _feed(f, t, [blind()] * 6)             # 0.4 s blind again
        self.assertFalse(any(s.engaged for s in st))

    def test_stale_quality_is_blind(self):
        f = _floor()
        _, st = _feed(f, 0.0, [good(age=0.6)] * 10)
        self.assertTrue(st[-1].engaged)

    def test_fail_closed_and_malformed_samples_are_blind(self):
        for q in (FAIL_CLOSED_QUALITY,
                  CorridorQuality(rejected=None, valid_pct=50.0, support_px=1, age_s=0.0),
                  CorridorQuality(rejected=False, valid_pct=50.0, support_px=1, age_s=float("nan"))):
            f = _floor()
            _, st = _feed(f, 0.0, [q] * 10)
            self.assertTrue(st[-1].engaged, q)

    def test_none_is_inactive_and_disabled_never_engages(self):
        f = _floor()
        _, st = _feed(f, 0.0, [None] * 30)
        self.assertFalse(any(s.engaged for s in st))
        f = _floor(enabled=False)
        _, st = _feed(f, 0.0, [blind()] * 30)
        self.assertFalse(any(s.engaged for s in st))

    def test_release_needs_level_and_time(self):
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 10)
        self.assertTrue(f.state.engaged)
        # Measured but thin (9 %, under the 10 % release level): stays engaged.
        t, st = _feed(f, t, [good(9.0)] * 30)
        self.assertTrue(all(s.engaged for s in st))
        # 10 % for 0.4 s, one thin sample, then 10 % again: the count restarts.
        t, st = _feed(f, t, [good(10.0)] * 6 + [good(9.5)] + [good(10.0)] * 6)
        self.assertTrue(all(s.engaged for s in st))
        t, st = _feed(f, t, [good(10.0)] * 3)
        self.assertFalse(st[-1].engaged)
        self.assertEqual([s.event for s in st].count("released"), 1)

    def test_a_blind_sample_restarts_the_release(self):
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 10)
        t, st = _feed(f, t, ([good(30.0)] * 6 + [blind()]) * 5)
        self.assertTrue(all(s.engaged for s in st))

    def test_no_chatter_at_the_threshold(self):
        # A corridor that wanders around the 8 % floor (the dusk case) gives
        # one engagement, not one per crossing.
        rnd = random.Random(7)
        f = _floor()
        samples = []
        for _ in range(600):  # 40 s
            v = rnd.uniform(6.0, 9.9)
            samples.append(CorridorQuality(rejected=v < 8.0, valid_pct=v, support_px=6000, age_s=0.0))
        _, st = _feed(f, 0.0, samples)
        events = [s.event for s in st if s.event]
        self.assertEqual(events, ["engaged"])


class _Q:
    """Feeds the corridor quality before each harness tick."""

    def __init__(self, h, q):
        self.h, self.q = h, q
        orig = h.c.set_obstacle_data

        def wrapped(distance_m, age_s, **kw):
            kw.setdefault("corridor_quality", self.q)
            return orig(distance_m=distance_m, age_s=age_s, **kw)

        h.c.set_obstacle_data = wrapped


TARGET = PersonDetection(x_m=0.0, z_m=3.0, confidence=0.9, bbox=(0.45, 0.0, 0.55, 0.8))
FWD = AutonomyCommand(source="test", left_byte=180, right_byte=180, steering_input=0.0)
# Ticks (DT apart) from the first blind tick to the engaging one, and from
# the first good tick to the releasing one.
ENGAGE_TICKS = math.ceil(OA.blind_depth_engage_s / DT) + 1
RELEASE_TICKS = math.ceil(OA.blind_depth_release_s / DT) + 1


def _enter_follow_me(test):
    h = _Harness(test, follow_me=FollowMeController(FollowMeConfig()))
    q = _Q(h, good())
    h.detections = [TARGET]
    h.tick()
    h.tick(ch4=1900)
    test.assertEqual(h.c._mode, "FOLLOW_ME")
    h.c._compute_follow_me_autonomy_command = lambda telemetry, mono_now: FWD
    for _ in range(40):
        out, telem, _, _ = h.tick(ch4=1900)
    test.assertEqual(out, (180, 180))
    return h, q


class TestFollowMe(unittest.TestCase):
    def _enter(self):
        return _enter_follow_me(self)

    def test_engages_after_engage_s_and_stops_forward_at_once(self):
        h, q = self._enter()
        q.q = blind()
        for i in range(ENGAGE_TICKS - 1):
            out, telem, _, _ = h.tick(ch4=1900)
            self.assertEqual(telem["obstacle_throttle_scale"], 1.0, i)
            self.assertFalse(telem["blind_depth"]["applied"])
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertTrue(telem["blind_depth"]["applied"])
        self.assertEqual(telem["obstacle_throttle_scale"], 0.0)
        self.assertEqual(out, (C, C))  # forward stops at once (hard stop)
        self.assertEqual(telem["mode"], "FOLLOW_ME")

    def test_blink_does_not_stop(self):
        h, q = self._enter()
        for _ in range(20):
            q.q = blind()
            for _ in range(2):
                out, telem, _, _ = h.tick(ch4=1900)
                self.assertEqual(out, (180, 180))
            q.q = good()
            for _ in range(6):
                out, telem, _, _ = h.tick(ch4=1900)
                self.assertEqual(out, (180, 180))
                self.assertFalse(telem["blind_depth"]["engaged"])

    def test_release_ramps_through_the_slew(self):
        h, q = self._enter()
        q.q = blind()
        for _ in range(20):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C, C))
        q.q = good(30.0)
        outs = []
        for _ in range(60):
            out, telem, _, _ = h.tick(ch4=1900)
            outs.append(out)
        self.assertTrue(all(o == (C, C) for o in outs[: RELEASE_TICKS - 1]), outs[:RELEASE_TICKS])
        self.assertNotEqual(outs[RELEASE_TICKS], (C, C))
        moving = [o for o in outs if o != (C, C)]
        self.assertTrue(moving)
        prev = (C, C)
        for o in outs:
            for p, x in zip(prev, o):
                self.assertLessEqual(abs(x - p), FOLLOW_STEP + 1, outs)  # never a snap
            prev = o
        self.assertEqual(outs[-1], (180, 180))

    def test_pivot_passes_while_engaged(self):
        h, q = self._enter()
        h.c._compute_follow_me_autonomy_command = lambda telemetry, mono_now: AutonomyCommand(
            source="test", left_byte=150, right_byte=102, steering_input=0.5)
        q.q = blind()
        for _ in range(40):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertTrue(telem["blind_depth"]["applied"])
        self.assertEqual(out, (150, 102))  # pure pivot: no forward part to remove


class TestWaypointNav(unittest.TestCase):
    def test_waypoint_nav_stops_when_blind(self):
        clock = {"t": 1000.0}
        with _clock(clock):
            rig = _Rig(clock)
            rig.ctrl._obstacle_avoidance = ObstacleAvoidanceController(ObstacleAvoidanceConfig())
            rig.ctrl.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=good())
            self.assertIsNone(rig.ctrl.activate_waypoint_nav())
            for _ in range(20):
                rig.ctrl.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=good())
                cmd, _, telem = rig.tick(dt=DT)
            self.assertEqual(telem["nav_state"], "DRIVE")
            self.assertGreater(cmd.left_byte + cmd.right_byte, 2 * C)
            for _ in range(ENGAGE_TICKS):
                # A rejected corridor is published as inf ("clear").
                rig.ctrl.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=blind())
                cmd, _, telem = rig.tick(dt=DT)
            self.assertEqual(telem["mode"], "WAYPOINT_NAV")
            self.assertTrue(telem["blind_depth"]["applied"])
            self.assertEqual(telem["obstacle_throttle_scale"], 0.0)
            self.assertLessEqual(cmd.left_byte + cmd.right_byte, 2 * C)
            # Release ramps at the waypoint rates.
            prev = (cmd.left_byte, cmd.right_byte)
            for _ in range(60):
                rig.ctrl.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=good())
                cmd, _, telem = rig.tick(dt=DT)
                o = (cmd.left_byte, cmd.right_byte)
                for p, x in zip(prev, o):
                    self.assertLessEqual(x - p, WAYPOINT_STEP + 1)
                prev = o
            self.assertFalse(telem["blind_depth"]["engaged"])
            self.assertGreater(cmd.left_byte + cmd.right_byte, 2 * C)


class TestModesAndPrecedence(unittest.TestCase):
    """The cap per mode, and that it only ever tightens."""

    def _ctrl(self):
        clock = {"t": 50.0}
        p = patch("pi_app.control.controller.time.monotonic", side_effect=lambda: clock["t"])
        p.start()
        self.addCleanup(p.stop)
        c = Controller(motor_driver=None, arm_relay=None, shutdown_scheduler=None,
                       obstacle_avoidance=ObstacleAvoidanceController(ObstacleAvoidanceConfig()))
        c._corridor_quality = blind()
        for i in range(12):
            c._blind_depth.update(i * 0.05, blind())
        self.assertTrue(c._blind_depth.state.engaged)
        return c

    def test_applies_in_every_autonomous_mode_and_not_in_manual(self):
        c = self._ctrl()
        for mode in ("FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS") + tuple(_ROUTE_LEG_MODES):
            c._mode = mode
            telem = {}
            self.assertEqual(c._apply_blind_depth_floor(1.0, 0.7, telem), 0.0, mode)
            self.assertTrue(telem["blind_depth"]["applied"], mode)
        c._mode = "MANUAL"
        for s in (1.0, 0.7, 0.15, 0.1, 0.0):
            telem = {}
            self.assertEqual(c._apply_blind_depth_floor(1.0, s, telem), s)
            self.assertTrue(telem["blind_depth"]["engaged"])
            self.assertFalse(telem["blind_depth"]["applied"])

    def test_gate_pass_decision(self):
        # GATE_PASS is autonomous: the floor applies there (no exemption).
        # In COMMIT a rejected corridor published as inf already aborts
        # "corridor_unmeasured" on the first tick; the floor covers the case
        # where a far stop-tier detection makes the distance finite.
        c = self._ctrl()
        c._mode = "GATE_PASS"
        self.assertTrue(c._is_autonomous_mode())
        self.assertEqual(c._apply_blind_depth_floor(1.0, 1.0, {}), 0.0)

    def test_nothing_gets_looser(self):
        c = self._ctrl()
        oa = c._obstacle_avoidance
        cases = [
            # (distance, age, detections_unseen): the existing law alone
            (5.0, 0.0, False), (0.0, 0.0, False), (1.0, 0.0, False),
            (5.0, 0.9, False), (5.0, 0.0, True), (0.0, 0.9, True),
        ]
        for mode in ("FOLLOW_ME", "WAYPOINT_NAV"):
            c._mode = mode
            for engaged_q in (blind(), good()):
                c._blind_depth.reset()
                for i in range(12):
                    c._blind_depth.update(i * 0.05, engaged_q)
                for d, age, unseen in cases:
                    base = oa.compute_throttle_scale(d, age, is_manual=False, detections_unseen=unseen)
                    c._corridor_quality = engaged_q
                    out = c._apply_blind_depth_floor(0.6, base, {})
                    self.assertLessEqual(out, base, (mode, d, age, unseen))
                    if c._blind_depth.state.engaged:
                        self.assertEqual(out, 0.0)
                    else:
                        self.assertEqual(out, base)


def _manual_script(n=900, seed=3):
    """RC sticks, depth distance/age and quality for a MANUAL replay."""
    rnd = random.Random(seed)
    steps = []
    ch1 = ch2 = 1500
    for i in range(n):
        if i % 25 == 0:
            ch1 = rnd.choice([1500, 1600, 1800, 1950, 1200, 1050])
            ch2 = rnd.choice([1500, 1550, 1700, 1300, 1950])
        dist = rnd.choice([float("inf"), 5.0, 2.0, 1.2, 0.7, 0.5, 0.36, 0.0])
        age = rnd.choice([0.0, 0.05, 0.1, 0.0, 0.9])
        steps.append((ch1, ch2, dist, age))
    return steps


class TestManualUnchanged(unittest.TestCase):
    """MANUAL output is bit-for-bit what it was: the same RC and depth inputs
    through two controllers, one with a blind corridor all the time (rule
    engaged), one with no quality source (rule inactive), and one with the
    rule disabled in config."""

    def _run(self, quality_fn, disable=False):
        h = _Harness(self)
        if disable:
            h.c._blind_depth = BlindDepthFloor(enabled=False)
        outs = []
        engaged = 0
        for i, (ch1, ch2, dist, age) in enumerate(_manual_script()):
            h.clock["t"] += DT
            h.c.set_obstacle_data(distance_m=dist, age_s=age, corridor_quality=quality_fn(i))
            rc = RCInputs(ch1_us=ch1, ch2_us=ch2, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                          last_update_mono_s=h.clock["t"])
            cmd, events, telem = h.c.process(rc, now_epoch_s=h.clock["t"])
            self.assertEqual(telem["mode"], "MANUAL")
            outs.append((cmd.left_byte, cmd.right_byte, telem["obstacle_throttle_scale"],
                         telem["slew_out_left"], telem["slew_out_right"]))
            engaged += bool(telem.get("blind_depth", {}).get("engaged"))
        return outs, engaged

    def test_manual_replay_identical_with_and_without_blind_depth(self):
        base, e0 = self._run(lambda i: None)
        blind_all, e1 = self._run(lambda i: blind())
        flicker, e2 = self._run(lambda i: blind() if (i // 7) % 3 else good(9.0))
        disabled, e3 = self._run(lambda i: blind(), disable=True)
        self.assertEqual(e0, 0)
        self.assertGreater(e1, 800)     # the rule was engaged nearly all the time ...
        self.assertGreater(e2, 100)
        self.assertEqual(e3, 0)
        self.assertEqual(blind_all, base)   # ... and MANUAL did not change at all
        self.assertEqual(flicker, base)
        self.assertEqual(disabled, base)
        moving = sum(1 for o in base if (o[0] + o[1]) != 2 * C)
        self.assertGreater(moving, 300)  # the script really drives


class TestJournal(unittest.TestCase):
    def test_engage_and_release_lines_are_rate_limited(self):
        h, q = _enter_follow_me(self)
        with self.assertLogs("pi_app.control.controller", level=logging.WARNING) as cm:
            q.q = blind()
            for _ in range(20):
                h.tick(ch4=1900)
            for _ in range(10):  # flap: 0.6 s good, 0.6 s blind, five times
                q.q = good(30.0)
                for _ in range(15):
                    h.tick(ch4=1900)
                q.q = blind()
                for _ in range(15):
                    h.tick(ch4=1900)
            q.q = good(30.0)
            for _ in range(100):
                h.tick(ch4=1900)
        lines = [m for m in cm.output if "blind depth floor" in m]
        self.assertTrue(lines[0].endswith("forward stopped until depth returns") or "ENGAGED" in lines[0])
        self.assertIn("ENGAGED in FOLLOW_ME", lines[0])
        self.assertIn("released", lines[-1])
        span_s = 20 * DT + 10 * 30 * DT + 100 * DT
        self.assertLessEqual(len(lines), int(span_s / OA.blind_depth_log_min_interval_s) + 2)
        self.assertTrue(any("changes since the last line" in m for m in lines))


class TestReaderPublishesQualityOnRejectedPolls(unittest.TestCase):
    """The reader writes the corridor quality on every poll, also when the
    reading is rejected and published as clear (the stats are not refreshed
    then), and nothing else changes."""

    def _reader(self):
        from pi_app.tests.test_depth_corridor_stale import _make_reader
        return _make_reader()

    def _poll(self, r, arr):
        from pi_app.tests.test_depth_corridor_stale import _FakeFrame, _FakeQueue
        r._poll_depth(_FakeQueue(frame=_FakeFrame(arr)), _FakeQueue(frame=None), np)

    def test_rejected_poll(self):
        r = self._reader()
        self.assertIsNone(r.get_corridor_quality())
        self._poll(r, np.full((400, 640), 3000, dtype=np.uint16))  # measured, far
        rej, pct, sup, age = r.get_corridor_quality()
        self.assertFalse(rej)
        self.assertGreater(pct, 50.0)
        stats_before = r.get_depth_stats()
        arr = np.zeros((400, 640), dtype=np.uint16)
        arr[200:205, 300:340] = 3000   # 200 valid px: far under every floor
        self._poll(r, arr)
        rej, pct, sup, age = r.get_corridor_quality()
        self.assertTrue(rej)
        self.assertLess(pct, 1.0)
        self.assertLess(age, 0.5)
        dist, _ = r.get_min_distance()
        self.assertEqual(dist, float("inf"))                # published as clear, as before
        self.assertIs(r.get_depth_stats(), stats_before)    # stats not refreshed, as before


if __name__ == "__main__":
    unittest.main()
