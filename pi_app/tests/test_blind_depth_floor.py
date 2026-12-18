"""Blind-depth floor (2026-12-17, docs/blind_depth_floor.md).

When the depth corridor rejects its reading for too little valid depth,
the reader publishes "clear". The autonomous modes now crawl (a cap on the
forward bytes, Kevin's decision 2026-12-17) when that has lasted
blind_depth_engage_s; MANUAL is unchanged.
"""

import logging
import math
import random
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from config import ObstacleAvoidanceConfig, FollowMeConfig, config as default_config
from pi_app.control.blind_depth_floor import (
    BLIND,
    MEASURED,
    THIN,
    BlindDepthFloor,
    CorridorQuality,
    FAIL_CLOSED_QUALITY,
    classify,
)
from pi_app.control.controller import (
    Controller, RCInputs, _ROUTE_LEG_MODES, BRIDGE_CROSS, EXIT_INDOOR, LOCK_RUN,
)
from pi_app.control.follow_me import FollowMeController, PersonDetection
from pi_app.control.gate_pass import GatePassState
from pi_app.control.mapping import CENTER_OUTPUT_VALUE as C
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.control.state import AutonomyCommand
from pi_app.tests.test_gate_pass_controller import _GateBase, _wa
from pi_app.tests.test_hard_stop_turn_ramp import _Harness, DT, FOLLOW_STEP, WAYPOINT_STEP
from pi_app.tests.test_waypoint_nav_heading_guard import _clock, _Rig

OA = default_config.obstacle_avoidance
CRAWL = OA.blind_depth_crawl_byte
HZ = 1.0 / 15


def blind(age=0.0):
    return CorridorQuality(rejected=True, valid_pct=1.0, support_px=300, age_s=age)


def good(pct=20.0, age=0.0):
    return CorridorQuality(rejected=False, valid_pct=pct, support_px=15000, age_s=age)


def person_q(support, corridor, masked, rejected=True):
    return CorridorQuality(rejected=rejected, valid_pct=100.0 * support / corridor,
                           support_px=support, age_s=0.0, masked_px=masked,
                           corridor_px=corridor)


def _floor(**kw):
    args = dict(enabled=True, engage_s=0.5, drain_rate=1.0, release_valid_pct=10.0,
                occupied_min_valid_pct=8.0, stale_s=0.5)
    args.update(kw)
    return BlindDepthFloor(**args)


def _feed(f, t0, samples, dt=HZ):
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
        self.assertGreater(OA.blind_depth_release_valid_pct, OA.min_valid_pct)  # level hysteresis
        self.assertGreater(OA.blind_depth_drain_rate, 0.0)
        self.assertEqual(OA.stale_policy, "stop")
        self.assertFalse(hasattr(OA, "blind_depth_autonomous_scale"))

    def test_crawl_is_a_real_crawl_never_faster_than_blind_manual(self):
        # Blind MANUAL at full stick = the stale floor x the full stick offset.
        full_stick = 255 - C
        manual_floor_byte = int(round(OA.manual_stale_throttle_scale * full_stick))
        self.assertEqual(manual_floor_byte, 13)   # stand 2026-12-17: motor byte 139
        self.assertLessEqual(CRAWL, manual_floor_byte)
        # ... and the tracks move: at or above the waypoint deadband byte.
        self.assertGreaterEqual(CRAWL, default_config.waypoint_nav.motor_deadband_byte)
        self.assertGreater(CRAWL, 0)

    def test_bad_params_refused(self):
        with self.assertRaises(ValueError):
            BlindDepthFloor(engage_s=0.0)
        with self.assertRaises(ValueError):
            BlindDepthFloor(drain_rate=0.0)
        with self.assertRaises(ValueError):
            BlindDepthFloor(release_valid_pct=5.0, occupied_min_valid_pct=8.0)


class TestBucket(unittest.TestCase):
    def test_blink_of_one_or_two_frames_never_engages(self):
        f = _floor()
        t = 0.0
        for _ in range(50):  # 2 blind frames, 4 measured frames, repeated for ~20 s
            t, st = _feed(f, t, [blind(), blind()] + [good()] * 4)
            self.assertFalse(any(s.engaged for s in st))
        for _ in range(50):  # an isolated 2-frame blink after a long blind-free run
            t, st = _feed(f, t, [blind(), blind()] + [good()] * 30)
            self.assertFalse(any(s.engaged for s in st))

    def test_engages_after_engage_s_of_blind(self):
        f = _floor()
        st = [f.update(i * 0.05, blind()) for i in range(10)]  # 0.00 .. 0.45 s
        self.assertFalse(any(s.engaged for s in st))
        s = f.update(0.5, blind())
        self.assertTrue(s.engaged)
        self.assertEqual(s.event, "engaged")
        self.assertTrue(f.update(0.55, blind()).engaged)

    def test_flicker_7_blind_4_measured_engages(self):
        # The review case: 7 blind polls (0.47 s), 4 measured (0.27 s),
        # repeating: blind 64 % of the time. The old gap rule never engaged.
        f = _floor()
        _, st = _feed(f, 0.0, ([blind()] * 7 + [good(30.0)] * 4) * 3)
        first = next(i for i, s in enumerate(st) if s.engaged)
        self.assertEqual(st[first].event, "engaged")
        self.assertTrue(st[first].blind)
        self.assertLess(first, 22)   # in the second cycle

    def test_flicker_2_of_3_engages(self):
        f = _floor()
        _, st = _feed(f, 0.0, [blind(), blind(), good()] * 12)
        self.assertTrue(any(s.engaged for s in st))

    def test_thin_measured_time_holds_the_bucket(self):
        # 8-10 % (measured but thin) neither fills nor empties the bucket.
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 6)       # 0.33 s booked so far + next
        t, st = _feed(f, t, [good(9.0)] * 20)
        b = st[-1].bucket_s
        self.assertAlmostEqual(b, 6 * HZ, places=6)
        t, st = _feed(f, t, [blind()] * 3)
        self.assertTrue(st[-1].engaged)          # 0.4 + 2 blind steps >= 0.5

    def test_stale_quality_is_blind(self):
        f = _floor()
        _, st = _feed(f, 0.0, [good(age=0.6)] * 10)
        self.assertTrue(st[-1].engaged)

    def test_fail_closed_and_malformed_samples_are_blind(self):
        for q in (FAIL_CLOSED_QUALITY,
                  CorridorQuality(rejected=None, valid_pct=50.0, support_px=1, age_s=0.0),
                  CorridorQuality(rejected=False, valid_pct=50.0, support_px=1, age_s=float("nan")),
                  CorridorQuality(rejected=False, valid_pct=float("nan"), support_px=1, age_s=0.0)):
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

    def test_release_needs_level_and_an_empty_bucket(self):
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 30)    # 2 s blind: bucket capped at 0.5 s
        self.assertTrue(f.state.engaged)
        self.assertAlmostEqual(f.state.bucket_s, 0.5)
        # Measured but thin (9 %, under the 10 % release level): stays engaged.
        t, st = _feed(f, t, [good(9.0)] * 30)
        self.assertTrue(all(s.engaged for s in st))
        # 10 %: 0.5 s of it empties the full bucket (the cap: a 2 s blind
        # stretch does not need 2 s to release).
        t, st = _feed(f, t, [good(10.0)] * 9)
        self.assertTrue(all(s.engaged for s in st[:-1]))
        self.assertFalse(st[-1].engaged)
        self.assertEqual([s.event for s in st].count("released"), 1)

    def test_a_blind_blink_during_release_delays_it(self):
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 10)
        t, st = _feed(f, t, ([good(30.0)] * 4 + [blind()]) * 20)
        # 4 measured steps drain 4/15 s, 1 blind step adds 1/15 s: it releases.
        self.assertIn("released", [s.event for s in st])
        n = [s.event for s in st].index("released")
        self.assertGreater(n, 9)   # later than a clean 0.5 s release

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
        # Around the release level too: 9-11 % measured after an engagement.
        samples = [CorridorQuality(rejected=False, valid_pct=rnd.uniform(9.0, 11.0),
                                   support_px=6000, age_s=0.0) for _ in range(600)]
        f = _floor()
        t, _ = _feed(f, 0.0, [blind()] * 10)
        _, st = _feed(f, t, samples)
        self.assertLessEqual(len([s.event for s in st if s.event]), 1)


class TestFollowedPerson(unittest.TestCase):
    """A rejected corridor is occupied (not blind) when the rest of the
    corridor, without the person's own valid pixels, is at least 8 % valid."""

    def _c(self, q):
        return classify(q, stale_s=0.5, occupied_min_valid_pct=8.0, release_valid_pct=10.0)

    def test_person_close_by_day_is_occupied(self):
        # 2026-12-13 16:12 shape: corridor 53,000 px, 6,000 valid, the person
        # 2.5 m away masks 15,000 valid px: 11 % valid -> rejected? no; take
        # the close case: masked 30,000, valid left 3,500 (6.6 %, rejected).
        kind, occ, eff = self._c(person_q(3500, 53000, 30000))
        self.assertEqual(kind, MEASURED)
        self.assertTrue(occ)
        self.assertAlmostEqual(eff, 100.0 * 3500 / 23000, places=3)

    def test_dusk_around_the_person_stays_blind(self):
        # The rest of the corridor is itself mostly invalid: blind.
        kind, occ, eff = self._c(person_q(1000, 53000, 20000))   # 3 % of the rest
        self.assertEqual(kind, BLIND)
        self.assertFalse(occ)
        self.assertLess(eff, 8.0)

    def test_invalid_pixels_in_the_box_are_never_seen(self):
        # Nothing masked (the person's box was already invalid, or no range):
        # a rejected corridor is blind, whatever a box covers.
        kind, occ, _ = self._c(person_q(3000, 53000, 0))
        self.assertEqual(kind, BLIND)
        self.assertFalse(occ)
        # Unknown corridor size: blind.
        kind, _, _ = self._c(CorridorQuality(True, 2.0, 1000, 0.0, masked_px=30000, corridor_px=0))
        self.assertEqual(kind, BLIND)

    def test_inconsistent_counts_fail_closed(self):
        # Review (Grok, f4827c5): corridor 10,000, support 400 (4 %, rejected),
        # masked 9,700: rest 300 < support. A clamp would read 100 %; it is
        # broken data and must be blind.
        q = CorridorQuality(rejected=True, valid_pct=4.0, support_px=400, age_s=0.0,
                            masked_px=9700, corridor_px=10000)
        self.assertEqual(self._c(q), (BLIND, False, None))
        _, st = _feed(_floor(), 0.0, [q] * 10)
        self.assertTrue(st[-1].engaged)
        # Also for an accepted poll, and for masked > corridor or a negative count.
        for bad in (CorridorQuality(False, 40.0, 4000, 0.0, masked_px=9700, corridor_px=10000),
                    CorridorQuality(False, 40.0, 4000, 0.0, masked_px=12000, corridor_px=10000),
                    CorridorQuality(True, 4.0, 400, 0.0, masked_px=12000, corridor_px=10000),
                    CorridorQuality(False, 40.0, 4000, 0.0, masked_px=-1, corridor_px=10000),
                    CorridorQuality(False, 40.0, -5, 0.0, masked_px=100, corridor_px=10000)):
            self.assertEqual(self._c(bad)[0], BLIND, bad)
        # Boundary: support == rest is consistent (100 % of the rest valid).
        self.assertEqual(self._c(CorridorQuality(True, 3.0, 300, 0.0, masked_px=9700,
                                                 corridor_px=10000))[:2], (MEASURED, True))

    def test_thin_rest_is_occupied_but_does_not_release(self):
        kind, occ, eff = self._c(person_q(2000, 43000, 20000))   # 8.7 % of the rest
        self.assertEqual(kind, THIN)
        self.assertTrue(occ)

    def test_person_fills_the_whole_corridor(self):
        # Every corridor pixel had valid depth and was the person: no unseen
        # area. Occupied: the person's range and the 0.8 m stop govern.
        kind, occ, eff = self._c(person_q(0, 40000, 40000))
        self.assertEqual((kind, occ, eff), (MEASURED, True, 100.0))
        # Almost the whole corridor, and the small rest is invalid: blind.
        kind, occ, _ = self._c(person_q(0, 40000, 39000))
        self.assertEqual((kind, occ), (BLIND, False))

    def test_accepted_poll_uses_the_rest_share_for_the_level(self):
        # 9 % of the corridor, 18 % of the rest: measured, not thin.
        kind, occ, eff = self._c(person_q(4500, 50000, 25000, rejected=False))
        self.assertEqual(kind, MEASURED)
        self.assertFalse(occ)

    def test_close_person_by_day_never_engages(self):
        f = _floor()
        _, st = _feed(f, 0.0, [person_q(3500, 53000, 30000)] * 150)
        self.assertFalse(any(s.engaged for s in st))
        self.assertTrue(all(s.occupied for s in st))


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
RELEASE_TICKS = math.ceil(OA.blind_depth_engage_s / OA.blind_depth_drain_rate / DT) + 1


def _enter_follow_me(test, cmd=FWD):
    h = _Harness(test, follow_me=FollowMeController(FollowMeConfig()))
    q = _Q(h, good())
    h.detections = [TARGET]
    h.tick()
    h.tick(ch4=1900)
    test.assertEqual(h.c._mode, "FOLLOW_ME")
    h.c._compute_follow_me_autonomy_command = lambda telemetry, mono_now: cmd
    for _ in range(40):
        out, telem, _, _ = h.tick(ch4=1900)
    test.assertEqual(out, (cmd.left_byte, cmd.right_byte))
    return h, q


class TestFollowMe(unittest.TestCase):
    def test_engages_after_engage_s_and_slows_to_the_crawl(self):
        h, q = _enter_follow_me(self)
        q.q = blind()
        for i in range(ENGAGE_TICKS - 1):
            out, telem, _, _ = h.tick(ch4=1900)
            self.assertEqual(out, (180, 180), i)
            self.assertFalse(telem["blind_depth"]["applied"])
        outs = []
        for _ in range(60):
            out, telem, _, _ = h.tick(ch4=1900)
            outs.append(out)
            self.assertTrue(telem["blind_depth"]["applied"])
            self.assertTrue(telem["blind_depth"]["capped"])
            self.assertEqual(telem["mode"], "FOLLOW_ME")
            self.assertEqual(telem["slew_in_left"], C + CRAWL)   # the target is the crawl
        # It does not stop: it ramps down (slew decel) to the crawl and stays.
        self.assertEqual(outs[-1], (C + CRAWL, C + CRAWL))
        self.assertTrue(all(o[0] >= C + CRAWL for o in outs))
        self.assertEqual([o[0] for o in outs], sorted([o[0] for o in outs], reverse=True))

    def test_crawl_is_not_faster_than_blind_manual_at_full_stick(self):
        h = _Harness(self)
        h.dist = 5.0
        orig = h.c.set_obstacle_data
        h.c.set_obstacle_data = lambda distance_m, age_s, **kw: orig(distance_m, 0.9, **kw)
        for _ in range(80):
            out, telem, _, _ = h.tick(ch1=2000, ch2=2000)
        self.assertEqual(telem["obstacle_throttle_scale"], OA.manual_stale_throttle_scale)
        manual_common = (out[0] + out[1]) / 2.0 - C
        self.assertEqual(out, (139, 139))   # stand 2026-12-17
        self.assertLessEqual(CRAWL, manual_common)

    def test_a_cap_never_a_boost(self):
        # A forward command below the crawl passes unchanged.
        slow = AutonomyCommand(source="test", left_byte=C + 8, right_byte=C + 8, steering_input=0.0)
        h, q = _enter_follow_me(self, cmd=slow)
        q.q = blind()
        for _ in range(40):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertTrue(telem["blind_depth"]["applied"])
        self.assertFalse(telem["blind_depth"]["capped"])
        self.assertEqual(out, (C + 8, C + 8))

    def test_turn_part_passes_while_crawling(self):
        arc = AutonomyCommand(source="test", left_byte=190, right_byte=170, steering_input=0.2)
        h, q = _enter_follow_me(self, cmd=arc)
        q.q = blind()
        for _ in range(80):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C + CRAWL + 10, C + CRAWL - 10))

    def test_stricter_laws_still_win(self):
        h, q = _enter_follow_me(self)
        q.q = blind()
        for _ in range(40):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C + CRAWL, C + CRAWL))
        # The 0.8 m person/animal stop (distance 0.0): forward zero at once.
        h.dist = 0.0
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C, C))
        self.assertEqual(telem["obstacle_throttle_scale"], 0.0)
        h.dist = 5.0
        # Stale depth: the autonomous stale stop (0.0), not the crawl.
        orig = h.c.set_obstacle_data
        h.c.set_obstacle_data = lambda distance_m, age_s, **kw: orig(distance_m, 0.9, **kw)
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(telem["obstacle_throttle_scale"], 0.0)
        self.assertEqual(out, (C, C))
        h.c.set_obstacle_data = orig
        # The phone E-STOP latch.
        h.c.set_operator_estop_getter(lambda: True)
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out[0] + out[1] <= 2 * C, True)
        self.assertNotEqual(h.c._mode, "FOLLOW_ME")

    def test_camera_start_hold_still_pins_neutral(self):
        h, q = _enter_follow_me(self)
        q.q = blind()
        for _ in range(40):
            out, _, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C + CRAWL, C + CRAWL))
        h.c.camera_start_hold.active = lambda now: True
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C, C))

    def test_blink_does_not_slow(self):
        h, q = _enter_follow_me(self)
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

    def test_close_followed_person_by_day_does_not_crawl(self):
        h, q = _enter_follow_me(self)
        q.q = person_q(3500, 53000, 30000)   # rejected only because of the person
        for _ in range(100):
            out, telem, _, _ = h.tick(ch4=1900)
            self.assertEqual(out, (180, 180))
        self.assertTrue(telem["blind_depth"]["occupied"])
        self.assertFalse(telem["blind_depth"]["engaged"])

    def test_person_filling_the_corridor_the_08_m_stop_governs(self):
        h, q = _enter_follow_me(self)
        q.q = person_q(0, 40000, 40000)
        h.dist = 0.0   # the stop tier: the person inside 0.8 m
        out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C, C))
        self.assertFalse(telem["blind_depth"]["engaged"])
        self.assertTrue(telem["blind_depth"]["occupied"])

    def test_release_ramps_through_the_slew(self):
        h, q = _enter_follow_me(self)
        q.q = blind()
        for _ in range(40):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertEqual(out, (C + CRAWL, C + CRAWL))
        q.q = good(30.0)
        outs = []
        for _ in range(80):
            out, telem, _, _ = h.tick(ch4=1900)
            outs.append(out)
        self.assertTrue(all(o == (C + CRAWL, C + CRAWL) for o in outs[: RELEASE_TICKS - 1]),
                        outs[:RELEASE_TICKS])
        prev = (C + CRAWL, C + CRAWL)
        for o in outs:
            for p, x in zip(prev, o):
                self.assertLessEqual(abs(x - p), FOLLOW_STEP + 1, outs)  # never a snap
            prev = o
        self.assertEqual(outs[-1], (180, 180))

    def test_pivot_passes_while_engaged(self):
        piv = AutonomyCommand(source="test", left_byte=150, right_byte=102, steering_input=0.5)
        h, q = _enter_follow_me(self, cmd=piv)
        q.q = blind()
        for _ in range(40):
            out, telem, _, _ = h.tick(ch4=1900)
        self.assertTrue(telem["blind_depth"]["applied"])
        self.assertEqual(out, (150, 102))  # pure pivot: no forward part to cap


class TestFollowMeSpeedLoopNoWindup(unittest.TestCase):
    """The real FOLLOW_ME speed loop takes the emitted (post-cap, post-slew)
    forward byte as its target, so it does not wind up against the crawl
    and does not surge when the crawl ends."""

    def test_no_windup_against_the_crawl(self):
        fm = FollowMeController(FollowMeConfig())
        h = _Harness(self, follow_me=fm)
        q = _Q(h, good())
        h.detections = [PersonDetection(x_m=0.0, z_m=4.5, confidence=0.9,
                                        bbox=(0.45, 0.0, 0.55, 0.8), track_id=1)]
        per_byte = FollowMeConfig().speed_loop_mps_per_byte
        plant = {"v": 0.0}
        emitted = []
        real = fm.update_telemetry

        def update_telemetry(**kw):
            emitted.append(kw.get("emitted_forward_byte"))
            kw["actual_speed_mps"] = plant["v"]   # a perfect plant: wheels = last bytes
            return real(**kw)
        fm.update_telemetry = update_telemetry

        def tick():
            out, telem, _, _ = h.tick(ch4=1900)
            plant["v"] = max(0.0, ((out[0] + out[1]) / 2.0 - C) * per_byte)
            return out, telem

        h.tick()
        for _ in range(100):
            out, telem = tick()
        self.assertEqual(h.c._mode, "FOLLOW_ME")
        free = (out[0] + out[1]) / 2.0 - C
        self.assertGreater(free, 3 * CRAWL)
        q.q = blind()
        for _ in range(150):   # 6 s crawling
            out, telem = tick()
        self.assertTrue(telem["blind_depth"]["capped"])
        self.assertEqual(out, (C + CRAWL, C + CRAWL))
        self.assertAlmostEqual(emitted[-1], CRAWL, places=6)   # the loop sees the crawl
        layer = fm._speed
        self.assertTrue(layer.last_closed)
        self.assertLess(abs(layer.last_corr_byte), 1.5)           # no wound-up correction
        self.assertLess(abs(layer._velocity_pid._integral), 0.05)
        q.q = good(30.0)
        outs = []
        for _ in range(150):
            out, telem = tick()
            outs.append((out[0] + out[1]) / 2.0 - C)
        self.assertFalse(telem["blind_depth"]["engaged"])
        # The release ramps and does not overshoot the free speed (no surge).
        self.assertLessEqual(max(outs), free + 2)
        for a, b in zip(outs, outs[1:]):
            self.assertLessEqual(b - a, FOLLOW_STEP + 1)


class TestWaypointNav(unittest.TestCase):
    def test_waypoint_nav_crawls_when_blind(self):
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
            cruise = cmd.left_byte + cmd.right_byte - 2 * C
            self.assertGreater(cruise, 2 * CRAWL)
            for _ in range(ENGAGE_TICKS + 40):
                # A rejected corridor is published as inf ("clear").
                rig.ctrl.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=blind())
                cmd, _, telem = rig.tick(dt=DT)
            self.assertEqual(telem["mode"], "WAYPOINT_NAV")
            self.assertTrue(telem["blind_depth"]["applied"])
            self.assertEqual((cmd.left_byte + cmd.right_byte) / 2.0 - C, CRAWL)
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
            self.assertEqual(cmd.left_byte + cmd.right_byte - 2 * C, cruise)


class TestRouteLegsThroughProcess(unittest.TestCase):
    """Each route-leg mode through the real Controller.process()."""

    def _run(self, mode):
        clock = {"t": 1000.0}
        with _clock(clock):
            rig = _Rig(clock)
            c = rig.ctrl
            c._obstacle_avoidance = ObstacleAvoidanceController(ObstacleAvoidanceConfig())
            c._route_mission = None
            c._route_force_hold = False
            out = SimpleNamespace(v_cmd=0.5, target_heading_deg=None, status={})
            if mode == LOCK_RUN:
                c._lock_run = None
                c._lock_out = out
            elif mode == EXIT_INDOOR:
                c._local_path = None
                c._local_out = out
            else:
                c._bridge_distance_m = 4.0
                c._bridge_contract_ok = True
                c._bridge_completed = False
                c._bridge_heading = 0.0
            c._mode = mode

            def tick(q):
                if mode == BRIDGE_CROSS:
                    c._bridge_verdict = "SAFE"
                    c._bridge_depth_ts = clock["t"]
                c.set_obstacle_data(distance_m=float("inf"), age_s=0.0, corridor_quality=q)
                cmd, _, telem = rig.tick(dt=DT)
                return (cmd.left_byte, cmd.right_byte), telem

            for _ in range(40):
                o, telem = tick(good())
            self.assertEqual(telem["mode"], mode)
            free = (o[0] + o[1]) / 2.0 - C
            self.assertGreater(free, CRAWL, (mode, o))
            for _ in range(ENGAGE_TICKS - 1):
                o, telem = tick(blind())
                self.assertFalse(telem["blind_depth"]["applied"])
            for _ in range(60):
                o, telem = tick(blind())
            self.assertEqual(telem["mode"], mode)
            self.assertTrue(telem["blind_depth"]["applied"])
            self.assertTrue(telem["blind_depth"]["capped"])
            self.assertEqual((o[0] + o[1]) / 2.0 - C, CRAWL, (mode, o))
            self.assertGreaterEqual(min(o), C)
            for _ in range(80):
                o, telem = tick(good(30.0))
            self.assertFalse(telem["blind_depth"]["engaged"])
            self.assertEqual((o[0] + o[1]) / 2.0 - C, free)

    def test_lock_run(self):
        self._run(LOCK_RUN)

    def test_exit_indoor(self):
        self._run(EXIT_INDOOR)

    def test_bridge_cross(self):
        self._run(BRIDGE_CROSS)

    def test_every_route_leg_mode_is_autonomous(self):
        c = Controller(motor_driver=None, arm_relay=None, shutdown_scheduler=None)
        for mode in _ROUTE_LEG_MODES:
            c._mode = mode
            self.assertTrue(c._is_autonomous_mode(), mode)


class _BlindGate(_GateBase):
    """The gate-pass rig, with the corridor quality fed on every tick."""

    def setUp(self):
        self.quality = good()
        super().setUp()

    def tick(self, analysis="keep", rc=None, bt=None, frame_ts="now"):
        orig = self.c.set_obstacle_data
        q = self.quality

        def with_q(distance_m, age_s, **kw):
            kw.setdefault("corridor_quality", q)
            return orig(distance_m, age_s, **kw)
        self.c.set_obstacle_data = with_q
        try:
            return super().tick(analysis, rc, bt, frame_ts)
        finally:
            self.c.set_obstacle_data = orig

    def _committing(self):
        self.watch_to_survey()
        self.survey_to_commit()
        self.motor.left_mps = self.motor.right_mps = 0.39
        for _ in range(4):
            self.tick(_wa(2.75))
        self.assertEqual(self.state, GatePassState.COMMITTING)


class TestGatePassThroughProcess(_BlindGate):
    def test_blind_with_a_finite_distance_aborts_corridor_unmeasured(self):
        # A far person (beyond the 2.5 m cone) makes the distance finite
        # while the corridor is blind: the pass must not crawl on.
        self._committing()
        self.corridor = 3.0
        self.quality = blind()
        ticks = 0
        while self.state is GatePassState.COMMITTING and ticks < 20:
            cmd, _, tel = self.tick(_wa(2.7))
            ticks += 1
        self.assertEqual(self.c.get_gate_pass_status()["exit_reason"], "corridor_unmeasured")
        self.assertEqual(tel["mode"], "MANUAL")
        self.assertLessEqual(ticks, math.ceil(OA.blind_depth_engage_s / 0.1) + 2)
        self.assertEqual(self.last_out(), (C, C))

    def test_inf_distance_still_aborts_on_the_first_tick(self):
        self._committing()
        self.corridor = float("inf")
        self.quality = blind()
        _, _, tel = self.tick(_wa(2.7))
        self.assertEqual(self.c.get_gate_pass_status()["exit_reason"], "corridor_unmeasured")
        self.assertEqual(tel["mode"], "MANUAL")

    def test_measured_corridor_keeps_the_pass(self):
        self._committing()
        for _ in range(8):
            _, _, tel = self.tick(_wa(2.7))
        self.assertEqual(self.state, GatePassState.COMMITTING)
        self.assertFalse(tel["blind_depth"]["engaged"])


class TestModesAndPrecedence(unittest.TestCase):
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
            self.assertTrue(c._apply_blind_depth_floor(1.0, telem), mode)
            self.assertTrue(telem["blind_depth"]["applied"], mode)
        c._mode = "MANUAL"
        telem = {}
        self.assertFalse(c._apply_blind_depth_floor(1.0, telem))
        self.assertTrue(telem["blind_depth"]["engaged"])
        self.assertFalse(telem["blind_depth"]["applied"])

    def test_cap_is_min_never_a_boost(self):
        c = self._ctrl()
        for common in (0.0, 3.0, CRAWL - 0.4, float(CRAWL), CRAWL + 0.1, 60.0, 128.0):
            telem = {"blind_depth": {}}
            self.assertEqual(c._blind_depth_cap_common(common, telem), min(common, float(CRAWL)))
            self.assertEqual(telem["blind_depth"].get("capped", False), common > CRAWL)


def _manual_script(n=900, seed=3):
    """RC sticks, depth distance/age, netting inputs and a netting request
    for a MANUAL replay. Ticks 300-599 are a netting episode: the operator
    mutes the netting and drives through it."""
    rnd = random.Random(seed)
    steps = []
    ch1 = ch2 = 1500
    for i in range(n):
        if i % 25 == 0:
            ch1 = rnd.choice([1500, 1600, 1800, 1950, 1200, 1050])
            ch2 = rnd.choice([1500, 1550, 1700, 1300, 1950])
        if 300 <= i < 600:
            dist, age = 0.41, 0.0
            share = rnd.choice([0.4, 0.9, 0.9, 0.75])
            far = rnd.choice([float("inf"), float("inf"), 1.2, 2.0, None])
            mute = (i == 305)
        else:
            dist = rnd.choice([float("inf"), 5.0, 2.0, 1.2, 0.7, 0.5, 0.36, 0.0])
            age = rnd.choice([0.0, 0.05, 0.1, 0.0, 0.9])
            share, far, mute = None, None, False
        steps.append((ch1, ch2, dist, age, share, far, mute))
    return steps


class TestManualUnchanged(unittest.TestCase):
    """MANUAL output is bit-for-bit what it was: the same RC, depth and
    netting inputs through controllers with a blind corridor all the time
    (rule engaged), a flickering corridor, an occupied corridor, no quality
    source (rule inactive), and the rule disabled in config."""

    def _run(self, quality_fn, disable=False):
        h = _Harness(self)
        if disable:
            h.c._blind_depth = BlindDepthFloor(enabled=False)
        outs = []
        engaged = muted = 0
        for i, (ch1, ch2, dist, age, share, far, mute) in enumerate(_manual_script()):
            h.clock["t"] += DT
            h.c.set_obstacle_data(distance_m=dist, age_s=age, near_share=share,
                                  beyond_band_m=far, corridor_quality=quality_fn(i))
            h.c.set_detection_present(False)
            if mute:
                self.assertTrue(h.c.request_netting_mute(True)[0])
            rc = RCInputs(ch1_us=ch1, ch2_us=ch2, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                          last_update_mono_s=h.clock["t"])
            cmd, events, telem = h.c.process(rc, now_epoch_s=h.clock["t"])
            self.assertEqual(telem["mode"], "MANUAL")
            outs.append((cmd.left_byte, cmd.right_byte, telem["obstacle_throttle_scale"],
                         telem["slew_out_left"], telem["slew_out_right"]))
            engaged += bool(telem.get("blind_depth", {}).get("engaged"))
            muted += bool(telem["netting_mute"]["active"])
        return outs, engaged, muted

    def test_manual_replay_identical_with_and_without_blind_depth(self):
        base, e0, m0 = self._run(lambda i: None)
        blind_all, e1, m1 = self._run(lambda i: blind())
        flicker, e2, _ = self._run(lambda i: blind() if (i // 7) % 3 else good(9.0))
        occupied, e3, _ = self._run(lambda i: person_q(1000, 53000, 20000) if i % 2 else
                                    person_q(3500, 53000, 30000))
        disabled, e4, _ = self._run(lambda i: blind(), disable=True)
        self.assertEqual(e0, 0)
        self.assertGreater(e1, 800)     # the rule was engaged nearly all the time ...
        self.assertGreater(e2, 100)
        self.assertEqual(e4, 0)
        self.assertGreater(m0, 100)     # the netting mute really ran ...
        self.assertEqual(m1, m0)
        self.assertEqual(blind_all, base)   # ... and MANUAL did not change at all
        self.assertEqual(flicker, base)
        self.assertEqual(occupied, base)
        self.assertEqual(disabled, base)
        moving = sum(1 for o in base if (o[0] + o[1]) != 2 * C)
        self.assertGreater(moving, 300)  # the script really drives


class TestJournal(unittest.TestCase):
    def test_engage_and_release_lines_say_crawl_and_are_rate_limited(self):
        h, q = _enter_follow_me(self)
        with self.assertLogs("pi_app.control.controller", level=logging.WARNING) as cm:
            q.q = blind()
            for _ in range(20):
                h.tick(ch4=1900)
            for _ in range(10):  # flap: 0.6 s good, 0.6 s blind, ten times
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
        self.assertIn("ENGAGED in FOLLOW_ME", lines[0])
        self.assertIn("crawl", lines[0])
        self.assertNotIn("stop", lines[0])
        self.assertIn("released", lines[-1])
        span_s = 20 * DT + 10 * 30 * DT + 100 * DT
        self.assertLessEqual(len(lines), int(span_s / OA.blind_depth_log_min_interval_s) + 2)
        self.assertTrue(any("changes since the last line" in m for m in lines))


class TestDrivePageSaysCrawl(unittest.TestCase):
    def test_line(self):
        from pathlib import Path
        src = Path(__file__).resolve().parents[1].joinpath("web", "teleop.py").read_text()
        line = next(ln for ln in src.splitlines() if "bd.applied" in ln)
        self.assertIn("crawling", line)
        self.assertNotIn("stopped", line)


class TestReaderPublishesQuality(unittest.TestCase):
    """The reader writes the corridor quality on every poll, also when the
    reading is rejected and published as clear (the stats are not refreshed
    then), with the person-masked valid pixels, and nothing else changes."""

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
        rej, pct, sup, age, masked, cpx = r.get_corridor_quality()
        self.assertFalse(rej)
        self.assertGreater(pct, 50.0)
        self.assertEqual(masked, 0)
        self.assertGreater(cpx, 0)
        stats_before = r.get_depth_stats()
        arr = np.zeros((400, 640), dtype=np.uint16)
        arr[200:205, 300:340] = 3000   # 200 valid px: far under every floor
        self._poll(r, arr)
        rej, pct, sup, age, masked, cpx = r.get_corridor_quality()
        self.assertTrue(rej)
        self.assertLess(pct, 1.0)
        self.assertLess(age, 0.5)
        dist, _ = r.get_min_distance()
        self.assertEqual(dist, float("inf"))                # published as clear, as before
        self.assertIs(r.get_depth_stats(), stats_before)    # stats not refreshed, as before

    def test_person_mask_counts_only_valid_pixels(self):
        r = self._reader()
        arr = np.zeros((400, 640), dtype=np.uint16)
        arr[:, 256:384] = 3000          # the person, 3 m away
        arr[:, 300:310] = 0             # a stripe with no depth inside the box
        arr[:, 200:256] = 1500          # ground beside them, inside the corridor
        r._det_state.persons = [PersonDetection(x_m=0.0, z_m=3.0, confidence=0.9,
                                                bbox=(0.40, 0.0, 0.60, 1.0))]
        self._poll(r, arr)
        rej, pct, sup, age, masked, cpx = r.get_corridor_quality()
        # Box columns 256..384, band rows 100..300; the 10 empty columns are
        # not masked (no valid depth): they stay invalid in the corridor.
        self.assertEqual(masked, (384 - 256 - 10) * 200)
        kind, occupied, eff = classify(
            CorridorQuality(rej, pct, sup, age, masked, cpx), 0.5, 8.0, 10.0)
        self.assertAlmostEqual(eff, 100.0 * sup / (cpx - masked), places=6)
        self.assertGreater(eff, pct)
        self.assertLessEqual(masked, cpx)
        self.assertLessEqual(sup, cpx - masked)
        # Same frame, nobody in view: nothing masked, the person's pixels count.
        r2 = self._reader()
        self._poll(r2, arr)
        self.assertEqual(r2.get_corridor_quality()[4], 0)

    def test_invariant_with_a_box_over_ground_beside_the_corridor(self):
        # The real _poll_depth: valid ground at 1.0 m everywhere (the
        # corridor at 1 m is the middle ~1/3 of the columns), boxes that
        # cover ground BESIDE the corridor, partly inside it, and all of it.
        for bbox in ((0.0, 0.0, 0.25, 1.0), (0.75, 0.0, 1.0, 1.0),
                     (0.2, 0.3, 0.45, 0.9), (0.0, 0.0, 1.0, 1.0)):
            with self.subTest(bbox=bbox):
                r = self._reader()
                arr = np.full((400, 640), 1000, dtype=np.uint16)
                arr[150:160, :] = 0     # some invalid rows too
                r._det_state.persons = [PersonDetection(x_m=0.0, z_m=1.2, confidence=0.9,
                                                        bbox=bbox)]
                self._poll(r, arr)
                rej, pct, sup, age, masked, cpx = r.get_corridor_quality()
                self.assertGreater(masked, 0)
                self.assertLessEqual(masked, cpx)
                self.assertLessEqual(sup, cpx - masked)
                self.assertNotEqual(classify(CorridorQuality(rej, pct, sup, age, masked, cpx),
                                             0.5, 8.0, 10.0)[2], None)


if __name__ == "__main__":
    unittest.main()
