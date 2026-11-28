"""Follow-me resume after a person stop (2026-11-28, Kevin; Grok 40778791).

At a gate (14:12:56, arm_20261128_141038.log) the robot stopped 1.2 m from
Kevin, he stepped back to 0.37 m, and on ONE poll YOLO split him into two
side-by-side full-height boxes. The person stop hold called that "ambiguous"
and became operator-only; he then walked out to 6.8 m as one box for 33 s
and the robot only pivoted. His ch4 re-flip was then refused (nobody in view
at the flip) with no word anywhere.

1. Split merge: such a pair is one object (the chain). It has no trusted
   range and is never seen-beyond.
2. Walk-up re-chain: built and tested, but OFF (config and class default).
   The independent review found two harm paths (a child moved to a front
   corner after a second_trigger; Kevin down in front with a helper at the
   nose); with it off the hold keeps both. A release on a person seen far
   away stays rejected (the camera cannot see low bodies within ~1.3 m or
   the front corners).
The refused-start feedback is tested in test_follow_refusal_20261128.py.
"""

import time
import unittest

from pi_app.control.person_stop_hold import PersonStopHold, box_iou
from pi_app.hardware.oak_depth import OakDepthReader
from pi_app.tests.test_person_stop_hold import (
    CENTRE_CLOSE, CLEAR, OC, _ReaderHarness, det,
)

# (t - 14:12:56.43, [(z, bbox, depth_status)]), every logged control line
# 14:12:56.43-14:13:00.56 (10 Hz log of the 15 Hz vision).
GATE_20261128 = [
    (0.000, [(0.86, (0.392, 0.0, 0.75, 0.999), 'ok')]),
    (0.129, [(0.82, (0.401, 0.0, 0.746, 0.999), 'ok')]),
    (0.261, [(0.74, (0.415, 0.0, 0.78, 0.997), 'ok')]),
    (0.369, [(0.65, (0.434, 0.0, 0.814, 0.999), 'ok')]),
    (0.496, [(0.53, (0.444, 0.001, 0.838, 0.997), 'ok')]),
    (0.602, [(0.41, (0.382, 0.001, 0.826, 0.999), 'ok')]),
    (0.704, [(0.37, (0.324, 0.001, 0.641, 0.996), 'ok'), (0.64, (0.561, 0.001, 0.815, 0.997), 'ok')]),
    (0.829, [(0.34, (0.195, 0.002, 0.791, 0.998), 'ok')]),
    (0.941, [(0.34, (0.213, 0.0, 0.752, 0.996), 'ok')]),
    (1.084, [(0.0, (0.184, 0.001, 0.74, 0.996), 'no_support')]),
    (1.186, [(0.0, (0.162, 0.001, 0.641, 0.994), 'no_support')]),
    (1.306, [(0.0, (0.133, 0.001, 0.597, 0.996), 'no_support')]),
    (1.431, [(0.0, (0.113, 0.001, 0.573, 0.994), 'no_support')]),
    (1.536, [(0.0, (0.11, 0.001, 0.601, 0.996), 'no_support')]),
    (1.646, [(0.0, (0.103, 0.001, 0.58, 0.996), 'no_support')]),
    (1.764, [(0.0, (0.088, 0.001, 0.545, 0.996), 'no_support')]),
    (1.868, [(0.0, (0.101, 0.001, 0.537, 0.996), 'no_support')]),
    (1.993, [(0.0, (0.101, 0.001, 0.532, 0.996), 'no_support')]),
    (2.103, [(0.0, (0.133, 0.001, 0.566, 0.996), 'no_support')]),
    (2.222, [(0.3, (0.189, 0.001, 0.618, 0.996), 'ok')]),
    (2.330, [(0.34, (0.277, 0.001, 0.67, 0.995), 'ok')]),
    (2.432, [(0.36, (0.338, 0.0, 0.717, 0.998), 'ok')]),
    (2.543, [(0.5, (0.355, 0.0, 0.882, 0.996), 'ok')]),
    (2.686, [(0.62, (0.36, 0.001, 0.89, 0.994), 'ok')]),
    (2.791, [(0.68, (0.353, 0.0, 0.852, 0.996), 'ok')]),
    (2.891, [(0.73, (0.335, 0.0, 0.784, 0.996), 'ok')]),
    (2.997, [(0.73, (0.34, 0.0, 0.744, 0.997), 'ok')]),
    (3.104, [(0.77, (0.351, 0.0, 0.698, 0.999), 'ok')]),
    (3.206, [(0.85, (0.368, 0.001, 0.68, 0.999), 'ok')]),
    (3.309, [(0.94, (0.383, 0.001, 0.68, 0.998), 'ok')]),
    (3.412, [(1.12, (0.41, 0.001, 0.677, 0.999), 'ok')]),
    (3.530, [(1.11, (0.42, 0.001, 0.662, 1.0), 'ok')]),
    (3.667, [(1.27, (0.42, 0.001, 0.656, 0.999), 'ok')]),
    (3.801, [(1.32, (0.416, 0.001, 0.643, 0.991), 'ok')]),
    (3.912, [(1.38, (0.405, 0.0, 0.649, 0.99), 'ok')]),
    (4.016, [(1.49, (0.372, 0.0, 0.645, 0.987), 'ok')]),
    (4.130, [(1.57, (0.348, 0.0, 0.635, 0.984), 'ok')]),
]

RADIUS = OC.safety_stop_radius_m
BBOX_W = OC.safety_stop_bbox_width


def triggers(dets):
    """Every box that alone forces the stateless stop (the reader's rule)."""
    return [d for d in dets if OakDepthReader._apply_safety_tier_override(
        [d], float("inf"), RADIUS, safety_stop_bbox_width=BBOX_W)[1] is not None]


def at_nose(z=0.5):
    """One person standing right in front: full height, centred, unclipped."""
    return det("ok", z, (0.25, 0.0, 0.75, 1.0))


def walking_out(z, cx=0.5):
    """A person backing out, feet in frame (foot row 0.5 + 0.645 / z)."""
    w = min(0.5, 0.357 / z)
    bottom = min(0.999, 0.5 + 0.645 / z)
    return det("ok", z, (cx - w / 2, 0.0, cx + w / 2, bottom))


class _P(unittest.TestCase):
    def setUp(self):
        self.t = 100.0

    def hold(self, **kw):
        args = dict(release_distance_m=1.0, release_polls=5, min_valid_pct=20.0,
                    split_merge=True, walkup_rechain=True)
        args.update(kw)
        return PersonStopHold(**args)

    def step(self, h, dets, follow_me=False, fresh=True, dt=0.067, release=False,
             autonomous=True, now=None):
        self.t = self.t + dt if now is None else now
        trig = triggers(dets)
        return h.update(now=self.t, triggered=bool(trig), detections=dets,
                        fresh_detections=fresh, corridor_mm=float("inf"),
                        corridor_rejected=True, corridor_valid_pct=0.0,
                        stop_det=trig[0] if trig else None, trigger_dets=trig,
                        operator_release=release, autonomous=autonomous,
                        forward_neutral=False, follow_me=follow_me)

    def gate(self, h, follow_me):
        out = []
        for i, (t, row) in enumerate(GATE_20261128):
            dets = [det(s, z, bb) for z, bb, s in row]
            out.append(self.step(h, dets, follow_me=follow_me, now=1000.0 + t))
        return out

    def lost_hold(self, h, away=3):
        """A hold that went operator-only (the chain left the view for 0.7 s),
        then ``away`` fresh polls with nobody at the nose (arms the walk-up)."""
        self.assertTrue(self.step(h, [at_nose(0.5)]))
        self.assertTrue(self.step(h, [], dt=0.7))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "lost"))
        for _ in range(away):
            self.assertTrue(self.step(h, []))


# --------------------------------------------------------------------------
# 1. Split merge
# --------------------------------------------------------------------------

class TestSplitMerge(_P):
    def test_gate_20261128_old_rule_was_operator_only(self):
        """The field defect, reproduced: operator-only on the split, held to
        1.57 m (and, in the field, out to 6.8 m)."""
        h = self.hold(split_merge=False, walkup_rechain=False)
        out = self.gate(h, follow_me=True)
        self.assertEqual(out[:2], [False, False])     # 0.86 / 0.82 m: outside the radius
        self.assertTrue(all(out[2:]))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "ambiguous"))

    def test_gate_20261128_releases_when_he_walks_out(self):
        h = self.hold(walkup_rechain=False)
        out = self.gate(h, follow_me=True)
        self.assertEqual(out[:2], [False, False])     # engages at 0.74 m (row 2)
        self.assertTrue(all(out[2:-1]), out)
        self.assertFalse(out[-1])                    # 1.57 m, 3.9 s after the trigger
        self.assertEqual(h.snapshot().reason, "seen_beyond")

    def test_gate_split_poll_is_kept_as_the_chain(self):
        h = self.hold(walkup_rechain=False)
        for t, row in GATE_20261128[:7]:
            self.step(h, [det(s, z, bb) for z, bb, s in row], now=1000.0 + t)
        s = h.snapshot()
        self.assertFalse(s.operator_only, s)
        self.assertTrue(s.chain_present)
        self.assertEqual(s.split_merges, 1)
        # Both halves forced the stop on their own: neither is a second trigger.
        self.assertEqual(len(triggers([det(st, z, bb) for z, bb, st in GATE_20261128[6][1]])), 2)

    def test_merged_pair_never_releases_even_when_both_halves_read_far(self):
        """Grok 397260b7: a stereo lie must not start the robot while he is on
        the lens. The merged box has no range, and every merge poll restarts
        the range clock. Two merges 0.4 s apart: without the restart the
        reach (1.5 m/s * 0.87 s + 0.25) would admit 1.6 m halves, and the
        pair would be "ambiguous"; with it they are out of reach and in the
        chain's place: an impostor."""
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])

        def pair(za, zb):
            return [det("ok", za, (0.30, 0.0, 0.62, 1.0)), det("ok", zb, (0.55, 0.0, 0.80, 1.0))]
        for _ in range(2):
            self.assertTrue(self.step(h, pair(0.45, 0.5), dt=0.4, follow_me=True))
        s = h.snapshot()
        self.assertFalse(s.operator_only, s)
        self.assertEqual((s.split_merges, s.beyond_streak), (2, 0))
        self.assertAlmostEqual(h._chain.z_ref, 0.4)
        self.assertAlmostEqual(h._chain.z_ref_ts, self.t)
        self.assertTrue(self.step(h, pair(1.6, 1.7), follow_me=True))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "impostor_in_gate"))

    def test_single_false_far_box_after_merges_does_not_release(self):
        """Without the clock restart this 1.6 m box would continue the chain,
        count as seen beyond and release after 8 polls."""
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        for _ in range(2):
            self.step(h, [det("ok", 0.45, (0.30, 0.0, 0.62, 1.0)), det("ok", 0.5, (0.55, 0.0, 0.80, 1.0))],
                      dt=0.4)
        for _ in range(30):
            self.assertTrue(self.step(h, [det("ok", 1.6, (0.33, 0.0, 0.78, 0.95))], follow_me=True))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "impostor_in_gate"))

    def test_second_box_riding_in_at_1_42x_is_not_merged(self):
        """Grok 397260b7: halves 0.38 + 0.25 wide against a 0.444 box (1.42x)."""
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.38, 0.0, 0.824, 1.0))])
        self.step(h, [det("ok", 0.4, (0.36, 0.0, 0.74, 1.0)), det("ok", 0.4, (0.60, 0.0, 0.85, 1.0))])
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "ambiguous"))
        self.assertEqual(s.split_merges, 0)

    def test_split_is_judged_against_the_single_box_not_a_union(self):
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.38, 0.0, 0.82, 1.0))])
        self.step(h, [det("ok", 0.4, (0.32, 0.0, 0.64, 1.0)), det("ok", 0.4, (0.56, 0.0, 0.81, 1.0))])
        self.assertEqual(h.snapshot().split_merges, 1)            # 1.30x the single box
        # 0.62 wide in sum: 1.27x the union (0.49) but 1.41x the single box.
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.66, 1.0)), det("ok", 0.4, (0.57, 0.0, 0.83, 1.0))])
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "ambiguous"))

    def test_far_reading_halves_out_of_reach_are_an_impostor(self):
        """Halves that jump far at once fail the range test: no merge, and the
        hold becomes operator-only (fails closed)."""
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        pair = [det("ok", 2.5, (0.30, 0.0, 0.62, 1.0)), det("ok", 2.6, (0.55, 0.0, 0.80, 1.0))]
        self.assertTrue(self.step(h, pair))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "impostor_in_gate"))
        self.assertEqual(s.split_merges, 0)

    def test_two_people_side_by_side_are_not_merged(self):
        h = self.hold()
        self.step(h, [det("ok", 0.6, (0.30, 0.0, 0.75, 1.0))])
        pair = [det("ok", 0.6, (0.10, 0.0, 0.55, 1.0)), det("ok", 0.6, (0.50, 0.0, 0.95, 1.0))]
        self.assertTrue(self.step(h, pair))
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "ambiguous"))
        self.assertEqual(s.split_merges, 0)

    def test_child_in_front_of_adult_is_not_merged(self):
        h = self.hold()
        self.step(h, [det("ok", 0.6, (0.25, 0.0, 0.75, 1.0))])
        pair = [det("ok", 0.6, (0.25, 0.0, 0.75, 1.0)), det("ok", 0.5, (0.40, 0.0, 0.60, 1.0))]
        self.assertTrue(self.step(h, pair))
        self.assertEqual(h.snapshot().operator_only_reason, "ambiguous")

    def test_split_needs_full_height_halves(self):
        h = self.hold()
        self.step(h, [det("ok", 0.6, (0.30, 0.0, 0.80, 1.0))])
        pair = [det("ok", 0.6, (0.30, 0.0, 0.62, 0.90)), det("ok", 0.6, (0.55, 0.0, 0.80, 1.0))]
        self.step(h, pair)
        self.assertEqual(h.snapshot().operator_only_reason, "ambiguous")

    def test_split_needs_the_chain_on_the_previous_poll(self):
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        self.step(h, [])                                  # chain missing (inside the gap)
        pair = [det("ok", 0.4, (0.30, 0.0, 0.62, 1.0)), det("ok", 0.4, (0.55, 0.0, 0.80, 1.0))]
        self.step(h, pair)
        self.assertEqual(h.snapshot().operator_only_reason, "ambiguous")

    def test_person_and_animal_pair_is_not_merged(self):
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        goat = det("ok", 0.4, (0.55, 0.0, 0.80, 1.0), label="sheep")
        for _ in range(3):
            self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.62, 1.0)), goat])
        self.assertTrue(h.snapshot().operator_only)
        self.assertEqual(h.snapshot().split_merges, 0)

    def test_after_a_merge_the_one_who_stays_close_keeps_the_hold(self):
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.62, 1.0)), det("ok", 0.45, (0.55, 0.0, 0.80, 1.0))])
        stayer = det("ok", 0.45, (0.55, 0.0, 0.80, 1.0))
        z = 1.2
        for _ in range(30):
            z += 0.1
            self.assertTrue(self.step(h, [walking_out(z, cx=0.25), stayer]))
        self.assertTrue(h.snapshot().active)

    def test_third_merge_in_a_hold_is_ambiguous(self):
        h = self.hold()
        self.step(h, [det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))])
        pair = [det("ok", 0.4, (0.30, 0.0, 0.62, 1.0)), det("ok", 0.45, (0.55, 0.0, 0.80, 1.0))]
        self.step(h, pair)
        self.step(h, pair)
        self.assertFalse(h.snapshot().operator_only)              # 2: the field's worst hold
        self.step(h, pair)
        s = h.snapshot()
        self.assertEqual((s.operator_only, s.operator_only_reason), (True, "ambiguous"))
        self.assertEqual(s.split_merges, 2)

    def test_review_probe4_flickering_second_box_is_still_ambiguous(self):
        """Opus review probe4: [pair, pair, single] x 10 beat a per-run cap,
        then the strip vanished and Kevin walked out: released. The budget
        is per hold, so the third merge latches."""
        h = self.hold()
        kevin = lambda: det("ok", 0.6, (0.30, 0.0, 0.70, 1.0))
        strip = lambda: det("ok", 0.75, (0.62, 0.0, 0.76, 1.0))
        self.step(h, [kevin()])
        for _ in range(10):
            self.step(h, [kevin(), strip()])
            self.step(h, [kevin(), strip()])
            self.step(h, [kevin()])
        self.assertTrue(h.snapshot().operator_only)
        for _ in range(3):
            self.step(h, [kevin()])
        z = 0.6
        while z < 3.0:
            z += 0.1
            self.assertTrue(self.step(h, [walking_out(z)], follow_me=True))

    def test_merge_budget_starts_over_with_each_hold(self):
        h = self.hold()
        single = det("ok", 0.4, (0.30, 0.0, 0.80, 1.0))
        pair = [det("ok", 0.4, (0.30, 0.0, 0.62, 1.0)), det("ok", 0.45, (0.55, 0.0, 0.80, 1.0))]
        self.step(h, [single])
        self.step(h, pair)
        self.step(h, pair)
        z = 0.4
        while self.step(h, [walking_out(z)]):                     # walks out: released
            z += 0.1
            self.assertLess(z, 3.0)
        self.step(h, [single])                                    # a new hold
        self.step(h, pair)
        self.step(h, pair)
        s = h.snapshot()
        self.assertFalse(s.operator_only, s)
        self.assertEqual(s.split_merges, 2)

    def test_review_child_half_hidden_beside_him_then_sits_down(self):
        """Opus review probe3: a child shows as a strip beside Kevin for 20
        polls, then sits below the view; Kevin walks out. Held."""
        h = self.hold()
        kevin = lambda: det("ok", 0.6, (0.30, 0.0, 0.70, 1.0))
        self.step(h, [kevin()])
        for _ in range(20):
            self.step(h, [kevin(), det("ok", 0.75, (0.62, 0.0, 0.76, 1.0))])
        self.assertTrue(h.snapshot().operator_only)
        for _ in range(3):
            self.step(h, [kevin()])
        z = 0.6
        while z < 3.0:
            z += 0.1
            self.assertTrue(self.step(h, [walking_out(z)], follow_me=True))

    def test_box_iou(self):
        self.assertAlmostEqual(box_iou((0, 0, 1, 1), (0, 0, 1, 1)), 1.0)
        self.assertEqual(box_iou((0, 0, 0.5, 1), (0.5, 0, 1, 1)), 0.0)
        self.assertEqual(box_iou(None, (0, 0, 1, 1)), 0.0)
        self.assertEqual(box_iou((0, 0, "x", 1), (0, 0, 1, 1)), 0.0)


# --------------------------------------------------------------------------
# 2. Walk-up re-chain
# --------------------------------------------------------------------------

class TestWalkup(_P):
    def walk_up(self, h, polls=3, follow_me=True, box=None):
        for _ in range(polls):
            self.step(h, [box or at_nose(0.5)], follow_me=follow_me)

    def test_walk_up_then_back_out_follows(self):
        h = self.hold()
        self.lost_hold(h)
        self.walk_up(h, polls=2)
        self.assertTrue(h.snapshot().operator_only)       # 2 of 3
        self.walk_up(h, polls=1)
        s = h.snapshot()
        self.assertFalse(s.operator_only, s)
        self.assertEqual((s.reason, s.rechains), ("walkup", 1))
        self.assertTrue(s.active)                         # still held: he is at the nose
        out = []
        z = 0.5
        while z < 3.0:
            z += 0.1
            out.append(self.step(h, [walking_out(z)], follow_me=True))
        self.assertIn(False, out)
        self.assertEqual(h.snapshot().reason, "seen_beyond")

    def test_gate_20261128_merge_off_needs_a_real_walk_up(self):
        """With the merge off, staying at the nose after the split is not a
        walk-up (Grok 397260b7). He then backs out: that arms it, and nothing
        releases until someone comes back up to the nose."""
        h = self.hold(split_merge=False)
        out = self.gate(h, follow_me=True)
        self.assertTrue(all(out[2:]))
        s = h.snapshot()
        self.assertTrue(s.operator_only)
        self.assertEqual(s.rechains, 0)
        self.assertTrue(s.walkup_armed)

    def test_the_one_left_at_the_nose_when_the_other_vanishes_is_no_walk_up(self):
        h = self.hold()
        a = det("ok", 0.5, (0.05, 0.0, 0.40, 1.0))
        b = det("ok", 0.6, (0.60, 0.0, 0.94, 1.0))
        self.step(h, [a, b], follow_me=True)
        self.assertEqual(h.snapshot().operator_only_reason, "second_trigger")
        for _ in range(60):                                # a is gone; b stays at the nose
            self.assertTrue(self.step(h, [det("ok", 0.6, (0.55, 0.0, 0.94, 1.0))], follow_me=True))
        s = h.snapshot()
        self.assertTrue(s.operator_only)
        self.assertFalse(s.walkup_armed)
        # b backs out (no one at the nose: arms), then walks up again.
        for z in (1.5, 1.8, 2.0):
            self.step(h, [walking_out(z)], follow_me=True)
        self.assertTrue(h.snapshot().walkup_armed)
        for _ in range(3):
            self.step(h, [at_nose(0.5)], follow_me=True)
        self.assertFalse(h.snapshot().operator_only)

    def test_arrival_with_a_range_past_the_radius_does_not_count(self):
        """Defence in depth: the reader's stop rule never makes a box with a
        range past the radius a trigger, but the hold does not rely on it."""
        h = self.hold()
        self.lost_hold(h)
        far_full = det("ok", 2.0, (0.25, 0.0, 0.75, 1.0))
        for _ in range(10):
            self.t += 0.067
            h.update(now=self.t, triggered=True, detections=[far_full], fresh_detections=True,
                     corridor_mm=float("inf"), corridor_rejected=True, corridor_valid_pct=0.0,
                     stop_det=far_full, trigger_dets=[far_full], autonomous=True,
                     follow_me=True)
        self.assertTrue(h.snapshot().operator_only)

    def test_never_in_waypoint_nav(self):
        h = self.hold()
        self.lost_hold(h)
        self.walk_up(h, polls=20, follow_me=False)
        self.assertTrue(h.snapshot().operator_only)

    def test_never_after_an_animal_in_the_hold(self):
        h = self.hold()
        self.lost_hold(h)
        self.step(h, [det("ok", 4.0, (0.80, 0.4, 0.90, 0.7), label="sheep")])
        self.walk_up(h, polls=20)
        s = h.snapshot()
        self.assertTrue(s.operator_only)
        self.assertTrue(s.animal_seen)
        # A hold an animal engaged never walks up either.
        h = self.hold()
        self.step(h, [det("ok", 0.5, (0.25, 0.3, 0.75, 1.0), label="dog")])
        self.step(h, [], dt=0.7)
        self.walk_up(h, polls=20)
        self.assertTrue(h.snapshot().operator_only)

    def test_a_person_seen_far_away_never_clears_it(self):
        """The rejected release (Grok 40778791): one person alone at 2 m+ for
        a long time is not proof the ground under the camera is empty."""
        h = self.hold()
        self.lost_hold(h)
        for _ in range(150):
            self.assertTrue(self.step(h, [walking_out(2.5)], follow_me=True))
        self.assertTrue(h.snapshot().operator_only)

    def test_needs_the_person_alone(self):
        h = self.hold()
        self.lost_hold(h)
        for _ in range(20):
            self.step(h, [at_nose(0.5), walking_out(3.0, cx=0.85)], follow_me=True)
        self.assertTrue(h.snapshot().operator_only)

    def test_needs_the_person_in_front_not_at_the_side(self):
        h = self.hold()
        self.lost_hold(h)
        self.walk_up(h, polls=20, box=det("ok", 0.5, (0.0, 0.0, 0.40, 1.0)))
        self.assertTrue(h.snapshot().operator_only)

    def test_streak_needs_consecutive_fresh_polls(self):
        h = self.hold()
        self.lost_hold(h)
        self.walk_up(h, polls=2)
        self.step(h, [at_nose(0.5), walking_out(3.0, cx=0.85)], follow_me=True)   # breaks it
        self.walk_up(h, polls=2)
        self.assertTrue(h.snapshot().operator_only)
        # A poll with no new packet neither counts nor resets.
        self.step(h, [at_nose(0.5)], follow_me=True, fresh=False)
        self.assertTrue(h.snapshot().operator_only)
        self.walk_up(h, polls=1)
        self.assertFalse(h.snapshot().operator_only)

    def test_limited_per_hold(self):
        h = self.hold(max_rechains=2)
        self.lost_hold(h)
        for n in (1, 2):
            self.walk_up(h)
            self.assertEqual(h.snapshot().rechains, n)
            self.assertTrue(self.step(h, [], dt=0.7))       # lost again
            self.assertTrue(h.snapshot().operator_only)
            for _ in range(3):                              # away: re-arms
                self.step(h, [])
        self.walk_up(h, polls=20)
        self.assertTrue(h.snapshot().operator_only)
        self.assertFalse(self.step(h, [], release=True))    # the switch still works
        self.assertEqual(h.snapshot().rechains, 0)

    def test_second_person_after_the_walk_up_latches_again(self):
        h = self.hold()
        self.lost_hold(h)
        self.walk_up(h)
        for _ in range(2):
            self.step(h, [at_nose(0.5), det("ok", 0.7, (0.70, 0.0, 0.94, 1.0))], follow_me=True)
        self.assertTrue(h.snapshot().operator_only)

    def test_disabled(self):
        h = self.hold(walkup_rechain=False)
        self.lost_hold(h)
        self.walk_up(h, polls=20)
        self.assertTrue(h.snapshot().operator_only)

    def test_config_defaults(self):
        self.assertTrue(OC.person_stop_hold_split_merge)
        self.assertFalse(OC.person_stop_hold_walkup_rechain,
                         "walk-up needs Kevin's word and a new independent review")
        self.assertGreaterEqual(OC.person_stop_hold_walkup_polls, 3)
        self.assertGreaterEqual(OC.person_stop_hold_split_union_iou, 0.75)
        bare = PersonStopHold()
        self.assertFalse(bare._split_merge)
        self.assertFalse(bare._walkup)


# --------------------------------------------------------------------------
# Reader level: the FOLLOW_ME level reaches the hold; stale levels are strict
# --------------------------------------------------------------------------

class TestReviewHarmPathsHeld(_P):
    """Opus review probe2, with the shipped default (walk-up off). These are
    why the walk-up stays off: each one released with it on."""

    def default_hold(self):
        return self.hold(walkup_rechain=OC.person_stop_hold_walkup_rechain)

    def out(self, h, z0=0.6):
        z = z0
        while z < 3.0:
            z += 0.1
            if not self.step(h, [walking_out(z)], follow_me=True):
                return z
        return None

    def test_kevin_down_in_front_then_a_helper_at_the_nose(self):
        h = self.default_hold()
        self.step(h, [at_nose(0.5)], follow_me=True)
        self.step(h, [], dt=0.7, follow_me=True)                     # Kevin below the view
        self.assertEqual(h.snapshot().operator_only_reason, "lost")
        z = 3.0
        while z > 0.7:                                              # a helper runs up
            z -= 0.1
            self.step(h, [walking_out(z)], follow_me=True)
        for _ in range(3):
            self.step(h, [walking_out(0.6)], follow_me=True)
        self.assertIsNone(self.out(h))

    def test_child_moves_to_a_front_corner(self):
        h = self.default_hold()
        self.step(h, [walking_out(0.6)], follow_me=True)
        self.step(h, [walking_out(0.6), det("ok", 0.5, (0.02, 0.3, 0.25, 1.0))], follow_me=True)
        self.assertEqual(h.snapshot().operator_only_reason, "second_trigger")
        for z in (0.8, 1.0, 1.2, 1.4, 1.2, 1.0, 0.8):
            self.step(h, [walking_out(z)], follow_me=True)
        for _ in range(3):
            self.step(h, [walking_out(0.6)], follow_me=True)
        self.assertIsNone(self.out(h))

    def test_with_it_on_these_release_which_is_why_it_is_off(self):
        h = self.hold(walkup_rechain=True)
        self.step(h, [at_nose(0.5)], follow_me=True)
        self.step(h, [], dt=0.7, follow_me=True)
        z = 3.0
        while z > 0.7:
            z -= 0.1
            self.step(h, [walking_out(z)], follow_me=True)
        for _ in range(3):
            self.step(h, [walking_out(0.6)], follow_me=True)
        self.assertIsNotNone(self.out(h))


class _FMHarness(_ReaderHarness):
    def poll_fm(self, frame, dets, follow_me=True, autonomous=True):
        self.r.set_person_stop_hold_inputs(release=False, autonomous=autonomous,
                                           forward_neutral=False, follow_me=follow_me)
        return self.poll(frame, dets, write_levels=False)


class TestReaderWalkup(unittest.TestCase):
    def _operator_only(self, **obs):
        obs.setdefault("person_stop_hold_walkup_rechain", True)
        h = _FMHarness(**obs)
        a = det("ok", 0.5, (0.05, 0.0, 0.40, 1.0))
        b = det("ok", 0.6, (0.60, 0.0, 0.94, 1.0))
        self.assertEqual(h.poll_fm(CLEAR, [a, b]), 0.0)
        self.assertTrue(h.snap()["operator_only"])
        return h

    def test_follow_me_level_enables_the_walk_up(self):
        h = self._operator_only()
        for _ in range(3):
            h.poll_fm(CLEAR, [])                           # nobody at the nose: arms
        with self.assertLogs("pi_app.hardware.oak_depth", level="WARNING") as cm:
            for _ in range(OC.person_stop_hold_walkup_polls):
                self.assertEqual(h.poll_fm(CLEAR, [CENTRE_CLOSE]), 0.0)
        snap = h.snap()
        self.assertFalse(snap["operator_only"], snap)
        self.assertEqual(snap["rechains"], 1)
        self.assertTrue(any("re-chained (walk-up 1)" in m for m in cm.output), cm.output)

    def test_without_the_follow_me_level_it_stays(self):
        h = self._operator_only()
        for _ in range(3):
            h.poll_fm(CLEAR, [], follow_me=False)
        for _ in range(10):
            h.poll_fm(CLEAR, [CENTRE_CLOSE], follow_me=False)
        self.assertTrue(h.snap()["operator_only"])

    def test_default_config_never_walks_up(self):
        h = self._operator_only(person_stop_hold_walkup_rechain=False)
        for _ in range(3):
            h.poll_fm(CLEAR, [])
        for _ in range(10):
            h.poll_fm(CLEAR, [CENTRE_CLOSE])
        self.assertTrue(h.snap()["operator_only"])
        self.assertEqual(h.snap()["rechains"], 0)

    def test_stale_levels_never_walk_up(self):
        h = self._operator_only()
        for _ in range(3):
            h.poll_fm(CLEAR, [])
        for _ in range(10):
            h.r.set_person_stop_hold_inputs(release=False, autonomous=True,
                                            forward_neutral=False, follow_me=True)
            with h.r._lock:
                h.r._person_hold_levels_ts = time.monotonic() - 5.0
            h.poll(CLEAR, [CENTRE_CLOSE], write_levels=False)
        self.assertTrue(h.snap()["operator_only"])
