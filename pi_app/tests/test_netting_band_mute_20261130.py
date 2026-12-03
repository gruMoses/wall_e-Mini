"""Netting mute mutes the netting band only (2026-11-30, Kevin).

Field, 2026-11-29 16:23-16:36: loading netting, the corridor read 0.40 m
and held MANUAL at 0.2-0.4 throttle for ~5 min below the tap's 0.85
(share 0.20-0.85); the one tap, 16:27:44 at 0.78, was refused. Kevin: as soon as loading
starts, the inhibitor must stop. The corridor reading is the nearest
5 percent, so the netting slows the robot from the first strands.

The new rule:
* the tap works from 20 percent coverage (hold 15 percent);
* while engaged, MANUAL ignores only the pixels inside netting_mute_band_m
  (0.65 m) and slows on the support-backed reading beyond it, so a fence
  in the open part of the view still slows the robot;
* no beyond-band reading for the poll (None) mutes nothing.
"""

import time
import unittest
import unittest.mock
from dataclasses import replace

import numpy as np

from config import config as default_config
from pi_app.control.controller import Controller, RCInputs
from pi_app.control.netting_mute import NettingMute
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.hardware.oak_depth import (
    OakDepthReader,
    _beyond_band_near_mm,
    _corridor_near_distance_mm,
)

CFG = default_config.obstacle_avoidance
INF = float("inf")


class TestConfig(unittest.TestCase):
    def test_live_values(self):
        self.assertEqual(CFG.netting_mute_min_near_share, 0.20)
        self.assertEqual(CFG.netting_mute_hold_near_share, 0.15)
        self.assertEqual(CFG.netting_mute_band_m, 0.65)
        # The band edge sits beyond the tap cap (the mesh's tail is wider
        # than where its nearest reading sits) and short of siding / fence.
        self.assertGreater(CFG.netting_mute_band_m, CFG.netting_mute_max_distance_m)
        self.assertLess(CFG.netting_mute_band_m, 0.71)


class TestBeyondBandReading(unittest.TestCase):
    def test_full_cover_mesh_reads_clear(self):
        # 97 percent mesh at 0.38-0.62 m, 3 percent see-through at random
        # far depths (the 2026-10-08 frames).
        rng = np.random.default_rng(1)
        mesh = rng.uniform(380, 620, 38000)
        holes = rng.uniform(2000, 30000, 1200)
        d = np.concatenate([mesh, holes]).astype(np.uint16)
        self.assertLess(_corridor_near_distance_mm(d, 2200), 450)
        self.assertEqual(_beyond_band_near_mm(d, 650.0, 2200), INF)

    def test_partial_cover_still_sees_a_fence(self):
        # 25 percent mesh at 0.40 m, the rest a wire fence at 0.86 m.
        mesh = np.full(10000, 400, dtype=np.uint16)
        fence = np.full(30000, 860, dtype=np.uint16)
        d = np.concatenate([mesh, fence])
        self.assertEqual(_corridor_near_distance_mm(d, 2200), 400.0)
        self.assertEqual(_beyond_band_near_mm(d, 650.0, 2200), 860.0)

    def test_mesh_tail_inside_the_band_is_ignored(self):
        mesh = np.full(30000, 450, dtype=np.uint16)
        tail = np.full(3000, 640, dtype=np.uint16)
        field = np.full(8000, 5000, dtype=np.uint16)
        d = np.concatenate([mesh, tail, field])
        self.assertEqual(_beyond_band_near_mm(d, 650.0, 2200), 5000.0)

    def test_too_few_far_pixels_is_clear(self):
        d = np.concatenate([np.full(30000, 450), np.full(500, 900)]).astype(np.uint16)
        self.assertEqual(_beyond_band_near_mm(d, 650.0, 2200), INF)

    def test_empty(self):
        self.assertEqual(_beyond_band_near_mm(np.zeros(0, dtype=np.uint16), 650.0, 400), INF)


class TestThrottleLaw(unittest.TestCase):
    def setUp(self):
        self.oa = ObstacleAvoidanceController(CFG)

    def scale(self, dist, muted=False, far=None, manual=True, age=0.0):
        return self.oa.compute_throttle_scale(
            dist, age, is_manual=manual, corridor_muted=muted, muted_distance_m=far)

    def test_netting_only_gives_full_throttle(self):
        self.assertLess(self.scale(0.41), 0.5)
        self.assertEqual(self.scale(0.41, muted=True, far=INF), 1.0)
        self.assertEqual(self.scale(0.41, muted=True, far=3.0), 1.0)

    def test_fence_beyond_the_netting_still_slows(self):
        unmuted_at_fence = self.scale(0.86)
        self.assertEqual(self.scale(0.41, muted=True, far=0.86), unmuted_at_fence)
        self.assertLess(unmuted_at_fence, 0.75)
        self.assertGreater(self.scale(0.41, muted=True, far=0.86), self.scale(0.41))

    def test_no_far_reading_mutes_nothing(self):
        self.assertEqual(self.scale(0.41, muted=True, far=None), self.scale(0.41))

    def test_far_reading_never_slows_more_than_unmuted(self):
        self.assertEqual(self.scale(0.50, muted=True, far=0.40), self.scale(0.50))
        self.assertEqual(self.scale(0.50, muted=True, far=float("nan")), self.scale(0.50))

    def test_stop_channel_autonomy_and_stale_unchanged(self):
        self.assertEqual(self.scale(0.0, muted=True, far=INF), 0.0)
        self.assertEqual(self.scale(0.41, muted=True, far=INF, manual=False),
                         self.scale(0.41, manual=False))
        self.assertEqual(self.scale(0.41, muted=True, far=INF, age=CFG.stale_timeout_s + 1.0),
                         CFG.manual_stale_throttle_scale)

    def test_detections_unseen_cap_still_applies(self):
        s = self.oa.compute_throttle_scale(0.41, 0.0, is_manual=True, corridor_muted=True,
                                           detections_unseen=True, muted_distance_m=INF)
        self.assertEqual(s, CFG.manual_stale_throttle_scale)


def _live_mute():
    return NettingMute(
        enabled=True, timeout_s=CFG.netting_mute_timeout_s,
        absent_release_s=CFG.netting_mute_absent_release_s,
        max_distance_m=CFG.netting_mute_max_distance_m,
        min_near_share=CFG.netting_mute_min_near_share,
        hold_near_share=CFG.netting_mute_hold_near_share,
    )


class TestTapAndHold(unittest.TestCase):
    def test_the_2026_11_29_refused_tap_now_engages(self):
        m = _live_mute()
        ok, why = m.request_on(True, True, 0.40, 0.78)   # 16:27:44
        self.assertTrue(ok, why)
        self.assertTrue(m.update(0.0, True, True, 0.40, 0.78, False).active)

    def test_refusal_says_the_coverage(self):
        m = _live_mute()
        ok, why = m.request_on(True, True, 0.40, 0.12)
        self.assertFalse(ok)
        self.assertEqual(why, "netting covers 12 % of the view, needs 20 %: pull it over the lens")
        ok, why = m.request_on(True, True, 2.5, 0.05)
        self.assertFalse(ok)
        self.assertIn("nothing within 0.55 m", why)
        self.assertEqual(m.request_on(True, True, None, 0.9), (False, "no fresh depth reading"))
        self.assertEqual(m.request_on(True, True, 0.0, 0.9), (False, "person or animal stop active"))
        self.assertEqual(m.request_on(True, True, 0.40, None), (False, "no coverage reading"))

    def test_hold_and_drop(self):
        m = _live_mute()
        self.assertTrue(m.request_on(True, True, 0.40, 0.30)[0])
        m.update(0.0, True, True, 0.40, 0.30, False)
        self.assertTrue(m.update(0.1, True, True, 0.40, 0.16, False).active)
        self.assertTrue(m.update(0.2, True, True, 0.40, 0.10, False).active)   # dip: 0.5 s hold
        self.assertFalse(m.update(0.8, True, True, 0.40, 0.10, False).active)
        # A finite reading beyond 0.55 m still drops it on that tick.
        self.assertTrue(m.request_on(True, True, 0.40, 0.30)[0])
        m.update(1.0, True, True, 0.40, 0.30, False)
        s = m.update(1.1, True, True, 0.80, 0.30, False)
        self.assertFalse(s.active)
        self.assertEqual(s.drop_reason, "near field gone")


class _Frame:
    def __init__(self, arr):
        self._arr = arr

    def getFrame(self):
        return self._arr


class _Queue:
    def __init__(self, frame=None):
        self._frame = frame
        self._served = False

    def tryGet(self):
        if self._frame is not None and not self._served:
            self._served = True
            return self._frame
        return None


def _poll(reader, depth, polls=2):
    for _ in range(polls):
        reader._poll_depth(_Queue(_Frame(depth)), _Queue(None), np)
    return reader.get_min_distance()[0], reader.get_depth_stats()


class TestReaderPublishes(unittest.TestCase):
    """The production depth poll on synthetic 640x400 frames."""

    def _reader(self, **over):
        cfg = replace(CFG, **over) if over else CFG
        r = OakDepthReader(obstacle_config=cfg, follow_me_config=default_config.follow_me)
        r._intrinsics_for = lambda w, h: (450.0, 450.0, w / 2.0, h / 2.0)
        return r

    def test_mesh_over_the_whole_lens(self):
        depth = np.full((400, 640), 420, dtype=np.uint16)
        dist, stats = _poll(self._reader(), depth)
        self.assertAlmostEqual(dist, 0.42, places=2)
        self.assertEqual(stats.beyond_band_m, INF)
        self.assertEqual(stats.min_distance_m, dist)   # same poll: main.py pairs them

    def test_mesh_on_the_left_fence_on_the_right(self):
        depth = np.full((400, 640), 860, dtype=np.uint16)
        depth[:, :260] = 420
        dist, stats = _poll(self._reader(), depth)
        self.assertAlmostEqual(dist, 0.42, places=2)
        self.assertAlmostEqual(stats.beyond_band_m, 0.86, places=2)

    def test_far_reading_is_raw_not_persisted(self):
        # Grok aaae734d item 3: a max() over polls could hide the nearer
        # sample of an approaching object from the band-entry watch.
        r = self._reader()
        a = np.full((400, 640), 950, dtype=np.uint16)
        a[:, :260] = 420
        b = a.copy()
        b[:, 260:] = 850
        _poll(r, a)
        _dist, stats = _poll(r, b, polls=1)
        self.assertAlmostEqual(stats.beyond_band_m, 0.85, places=2)

    def test_depth_reading_pairs_only_the_same_poll(self):
        r = self._reader()
        depth = np.full((400, 640), 860, dtype=np.uint16)
        depth[:, :260] = 420
        _poll(r, depth)
        dist, _age, st = r.get_depth_reading()
        self.assertIsNotNone(st)
        self.assertEqual(st.min_distance_m, dist)
        self.assertAlmostEqual(st.beyond_band_m, 0.86, places=2)
        # A clear corridor writes the distance alone: no stats for it.
        _poll(r, np.zeros((400, 640), dtype=np.uint16), polls=1)
        dist, _age, st = r.get_depth_reading()
        self.assertEqual(dist, INF)
        self.assertIsNone(st)

    def test_band_off_measures_nothing(self):
        depth = np.full((400, 640), 420, dtype=np.uint16)
        _dist, stats = _poll(self._reader(netting_mute_band_m=0.0), depth)
        self.assertIsNone(stats.beyond_band_m)


def _rc(ch3=1900):
    return RCInputs(ch1_us=1800, ch2_us=1800, ch3_us=ch3, ch4_us=1000, ch5_us=1000,
                    last_update_mono_s=time.monotonic())


class _M:
    def set_tracks(self, *a):
        pass

    def stop(self):
        pass

    def get_telemetry(self):
        return None


class _R:
    def set_armed(self, armed):
        pass


class _S:
    def schedule_shutdown(self, delay_seconds):
        pass


class TestControllerUsesTheFarReading(unittest.TestCase):
    def _ctrl(self, clock):
        ctrl = Controller(motor_driver=_M(), arm_relay=_R(), shutdown_scheduler=_S(),
                          obstacle_avoidance=ObstacleAvoidanceController(CFG))
        ctrl._safety_state.is_armed = True

        def tick(dist=0.41, share=0.40, far=INF, dt=1.0 / 30.0):
            clock["t"] += dt
            ctrl.set_obstacle_data(dist, 0.0, near_share=share, beyond_band_m=far)
            ctrl.set_detection_present(False)
            return ctrl.process(replace(_rc(), last_update_mono_s=time.monotonic()))[2]
        return ctrl, tick

    def test_partial_cover_is_capped_full_cover_is_not(self):
        clock = {"t": 1000.0}
        with unittest.mock.patch("pi_app.control.controller.time.monotonic", lambda: clock["t"]):
            ctrl, tick = self._ctrl(clock)
            t = tick()
            self.assertLess(t["obstacle_throttle_scale"], 0.5)
            self.assertTrue(ctrl.request_netting_mute(True)[0])   # 40 percent cover
            t = tick()
            self.assertTrue(t["netting_mute"]["active"])
            self.assertFalse(t["netting_mute"]["full_cover"])
            self.assertEqual(t["obstacle_throttle_scale"], CFG.netting_mute_partial_cap)
            self.assertTrue(t["netting_mute"]["beyond_band_clear"])
            # More netting on: full cover, no cap.
            t = tick(share=0.90)
            self.assertTrue(t["netting_mute"]["full_cover"])
            self.assertEqual(t["obstacle_throttle_scale"], 1.0)
            # A dip to 0.75 keeps full cover; below 0.70 for 0.5 s ends it.
            self.assertEqual(tick(share=0.75)["obstacle_throttle_scale"], 1.0)
            self.assertEqual(tick(share=0.60)["obstacle_throttle_scale"], 1.0)
            for _ in range(16):
                t = tick(share=0.60)
            self.assertFalse(t["netting_mute"]["full_cover"])
            self.assertEqual(t["obstacle_throttle_scale"], CFG.netting_mute_partial_cap)
            self.assertTrue(t["netting_mute"]["active"])

    def test_far_reading_and_fail_closed(self):
        clock = {"t": 1000.0}
        with unittest.mock.patch("pi_app.control.controller.time.monotonic", lambda: clock["t"]):
            ctrl, tick = self._ctrl(clock)
            tick(share=0.90)
            self.assertTrue(ctrl.request_netting_mute(True)[0])
            self.assertEqual(tick(share=0.90)["obstacle_throttle_scale"], 1.0)
            # A post at 1.2 m in the open view slows it (no watch: > 0.90 m).
            t = tick(share=0.90, far=1.2)
            self.assertTrue(t["netting_mute"]["active"])
            self.assertLess(t["obstacle_throttle_scale"], 0.95)
            self.assertEqual(t["netting_mute"]["beyond_band_m"], 1.2)
            # A poll with no far reading: the full corridor (fail closed).
            t = tick(share=0.90, far=None)
            self.assertLess(t["obstacle_throttle_scale"], 0.5)
            self.assertIsNone(t["netting_mute"]["beyond_band_m"])
            self.assertFalse(t["netting_mute"]["beyond_band_clear"])
            self.assertEqual(tick(share=0.90)["obstacle_throttle_scale"], 1.0)

    def test_object_walking_into_the_band_drops_the_mute(self):
        clock = {"t": 1000.0}
        with unittest.mock.patch("pi_app.control.controller.time.monotonic", lambda: clock["t"]):
            ctrl, tick = self._ctrl(clock)
            tick(share=0.90)
            self.assertTrue(ctrl.request_netting_mute(True)[0])
            tick(share=0.90)
            scales = []
            for far in (1.2, 1.0, 0.85, 0.75, 0.68):
                scales.append(tick(share=0.90, far=far)["obstacle_throttle_scale"])
            self.assertEqual(scales, sorted(scales, reverse=True))   # slowing as it nears
            at_068 = scales[-1]
            # It crosses into the band: the far reading goes clear. The speed
            # must not rise: held at its last range, then the mute drops.
            t = tick(share=0.90, far=INF)
            self.assertTrue(t["netting_mute"]["active"])
            self.assertEqual(t["netting_mute"]["hold_distance_m"], 0.68)
            self.assertLessEqual(t["obstacle_throttle_scale"], at_068)
            for _ in range(5):
                t = tick(share=0.90, far=INF)
                self.assertLessEqual(t["obstacle_throttle_scale"], at_068)
            self.assertFalse(t["netting_mute"]["engaged"])
            self.assertIn("inside 0.65 m", t["netting_mute"]["drop_reason"])
            self.assertLess(t["obstacle_throttle_scale"], 0.5)     # the full corridor again
            # No resume without a tap.
            self.assertFalse(tick(share=0.90)["netting_mute"]["engaged"])


class TestBandWatchUnit(unittest.TestCase):
    def _engaged(self):
        m = _live_mute()
        m._band_watch_m = CFG.netting_mute_band_watch_m
        self.assertTrue(m.request_on(True, True, 0.40, 0.9)[0])
        m.update(0.0, True, True, 0.40, 0.9, False, beyond_band_m=INF)
        return m

    def step(self, m, t, far):
        return m.update(t, True, True, 0.40, 0.9, False, beyond_band_m=far)

    def test_one_poll_flicker_does_not_drop(self):
        m = self._engaged()
        self.step(m, 0.1, 0.86)
        s = self.step(m, 0.17, INF)            # one poll gone
        self.assertTrue(s.active)
        self.assertEqual(s.hold_distance_m, 0.86)
        s = self.step(m, 0.23, 0.86)           # back
        self.assertTrue(s.active)
        self.assertIsNone(s.hold_distance_m)
        self.assertTrue(self.step(m, 0.30, 0.86).active)

    def test_one_far_sample_never_forgets_the_sighting(self):
        # Grok aaae734d item 2: 0.80, one sample at 1.00, then gone.
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        s = self.step(m, 0.17, 1.00)
        self.assertTrue(s.active)
        s = self.step(m, 0.23, INF)
        self.assertEqual(s.hold_distance_m, 0.80)
        self.assertFalse(self.step(m, 0.40, INF).active)

    def test_one_far_sample_never_cancels_a_pending_entry(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        self.step(m, 0.17, INF)                # pending from 0.17
        s = self.step(m, 0.23, 1.00)
        self.assertEqual(s.hold_distance_m, 0.80)
        self.assertFalse(self.step(m, 0.33, INF).active)

    def test_nearest_range_of_the_sighting_is_held(self):
        m = self._engaged()
        for t, far in ((0.1, 0.88), (0.17, 0.72), (0.23, 0.80)):
            self.step(m, t, far)
        self.assertEqual(self.step(m, 0.30, INF).hold_distance_m, 0.72)

    def test_receding_object_leaving_soon_still_drops(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        self.step(m, 0.2, 0.98)
        self.step(m, 0.3, INF)
        self.assertFalse(self.step(m, 0.5, INF).active)    # conservative: tap again

    def test_receded_object_is_forgotten_after_the_memory(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        for t in (0.3, 0.6, 0.9, 1.2):
            self.step(m, t, 1.00)
        for t in (1.3, 1.4, 1.5, 1.6):
            s = self.step(m, t, INF)
            self.assertTrue(s.active)
            self.assertIsNone(s.hold_distance_m)

    def test_jump_to_the_background_is_an_entry(self):
        m = self._engaged()
        self.step(m, 0.1, 0.70)
        self.assertTrue(self.step(m, 0.2, 2.5).active)     # pending
        self.assertFalse(self.step(m, 0.36, 2.5).active)   # confirmed

    def test_old_sighting_is_forgotten(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        self.step(m, 1.2, 1.4)                 # no fresh sighting for 1.1 s
        for t in (1.3, 1.4, 1.5, 1.6):
            self.assertTrue(self.step(m, t, INF).active)

    def test_no_reading_is_no_evidence(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        for t in (0.2, 0.3, 0.4, 0.5):
            s = self.step(m, t, None)
            self.assertTrue(s.active)
            self.assertIsNone(s.hold_distance_m)

    def test_session_state_resets_on_drop_and_tap(self):
        m = self._engaged()
        self.step(m, 0.1, 0.80)
        m.request_off()
        self.assertFalse(self.step(m, 0.2, 0.80).active)
        self.assertTrue(m.request_on(True, True, 0.40, 0.3)[0])
        s = m.update(0.3, True, True, 0.40, 0.3, False, beyond_band_m=INF)
        self.assertTrue(s.active)
        self.assertFalse(s.full_cover)
        self.assertIsNone(s.hold_distance_m)


class TestCapLaw(unittest.TestCase):
    def setUp(self):
        self.oa = ObstacleAvoidanceController(CFG)

    def test_cap_never_below_unmuted(self):
        unmuted = self.oa.compute_throttle_scale(0.41, 0.0, is_manual=True)
        s = self.oa.compute_throttle_scale(0.41, 0.0, is_manual=True, corridor_muted=True,
                                           muted_distance_m=INF, muted_scale_cap=0.1)
        self.assertEqual(s, unmuted)

    def test_bad_cap_is_zero_cap(self):
        unmuted = self.oa.compute_throttle_scale(0.41, 0.0, is_manual=True)
        for bad in (float("nan"), "x"):
            s = self.oa.compute_throttle_scale(0.41, 0.0, is_manual=True, corridor_muted=True,
                                               muted_distance_m=INF, muted_scale_cap=bad)
            self.assertEqual(s, unmuted)


if __name__ == "__main__":
    unittest.main()
