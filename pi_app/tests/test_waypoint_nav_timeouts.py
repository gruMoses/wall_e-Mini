"""Replay Route Phase 1: rtk_lost_timeout_s, blocked_timeout_s, arrive_heading_deg.

All three are opt-in additions to WaypointNavController/WaypointNavConfig
(2026-12-13). Every existing caller that never passes ``now_s`` /
``obstacle_blocked`` to ``compute()``, and never passes ``arrive_heading_deg``
to ``set_waypoints()``, must see byte-for-byte identical behavior to before
this change; that invariant is covered by the pre-existing
``test_waypoint_nav*.py`` suite, which this file does not modify.
"""

import unittest

from pi_app.control.waypoint_nav import (
    NavState,
    Waypoint,
    WaypointNavConfig,
    WaypointNavController,
)


def _nav(wp_lat: float = 0.01, wp_lon: float = 0.0, **cfg_kw) -> WaypointNavController:
    defaults = dict(
        arrival_radius_m=0.5,
        cruise_speed_byte=40,
        approach_speed_byte=20,
        slow_radius_m=2.0,
        min_rtk_quality=4,
        stale_timeout_s=3.0,
        align_threshold_deg=12.0,
        recovery_threshold_deg=25.0,
    )
    defaults.update(cfg_kw)
    cfg = WaypointNavConfig(**defaults)
    wp = Waypoint(lat=wp_lat, lon=wp_lon, name="Far")
    return WaypointNavController(cfg, [wp])


class TestTimeoutDefaults(unittest.TestCase):
    def test_standalone_defaults_stay_disabled(self):
        cfg = WaypointNavConfig()
        self.assertEqual(cfg.rtk_lost_timeout_s, 0.0)
        self.assertEqual(cfg.blocked_timeout_s, 0.0)


class TestRtkLostTimeout(unittest.TestCase):
    """rtk_lost_timeout_s: continuous bad/stale GPS -> timed_out_reason='rtk_lost'."""

    def test_disabled_when_zero(self):
        # Default (0.0) must wait forever, matching legacy behavior exactly,
        # even across a long run of bad fixes with now_s supplied.
        nav = _nav(rtk_lost_timeout_s=0.0)
        for t in range(0, 2000, 50):
            v, yaw, state = nav.compute(
                0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=float(t)
            )
            self.assertIsNone(nav.timed_out_reason)
            self.assertEqual(v, 0.0)
            self.assertEqual(yaw, 0.0)

    def test_no_now_s_never_times_out(self):
        # A caller that never passes now_s (every caller today) gets no
        # timeout tracking at all, regardless of configured threshold.
        nav = _nav(rtk_lost_timeout_s=1.0)
        for _ in range(50):
            nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0)
            self.assertIsNone(nav.timed_out_reason)

    def test_triggers_after_threshold(self):
        nav = _nav(rtk_lost_timeout_s=2.0)
        v, yaw, state = nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=0.0)
        self.assertIsNone(nav.timed_out_reason)
        v, yaw, state = nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=1.9)
        self.assertIsNone(nav.timed_out_reason)
        v, yaw, state = nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=2.0)
        self.assertEqual(nav.timed_out_reason, "rtk_lost")
        self.assertEqual(v, 0.0)
        self.assertEqual(yaw, 0.0)

    def test_stale_age_also_counts_as_lost(self):
        # gps_age_s > stale_timeout_s is "bad GPS" too, not just bad fix_quality.
        nav = _nav(rtk_lost_timeout_s=1.0, stale_timeout_s=3.0)
        nav.compute(0.0, 0.0, fix_quality=4, gps_age_s=5.0, now_s=0.0)
        self.assertIsNone(nav.timed_out_reason)
        nav.compute(0.0, 0.0, fix_quality=4, gps_age_s=5.0, now_s=1.0)
        self.assertEqual(nav.timed_out_reason, "rtk_lost")

    def test_resets_if_rtk_fixed_returns_before_timeout(self):
        nav = _nav(rtk_lost_timeout_s=2.0)
        nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=0.0)
        # Good RTK fix arrives before the 2.0 s threshold -> timer clears.
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=0.0, now_s=1.0
        )
        self.assertIsNone(nav.timed_out_reason)
        # Bad again at t=1.5 -> new window starts at 1.5, not 0.0.
        nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=1.5)
        v, yaw, state = nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=3.4)
        self.assertIsNone(nav.timed_out_reason, "elapsed 1.9s < 2.0s threshold")
        v, yaw, state = nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=3.5)
        self.assertEqual(nav.timed_out_reason, "rtk_lost")


class TestBlockedTimeout(unittest.TestCase):
    """blocked_timeout_s: continuous obstacle_blocked=True -> 'blocked'."""

    def test_disabled_when_zero(self):
        nav = _nav(blocked_timeout_s=0.0)
        for t in range(0, 2000, 50):
            nav.compute(
                0.0, 0.0, fix_quality=4, gps_age_s=0.0,
                current_heading_deg=0.0, now_s=float(t), obstacle_blocked=True,
            )
            self.assertIsNone(nav.timed_out_reason)

    def test_triggers_after_threshold(self):
        nav = _nav(blocked_timeout_s=1.5)
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=0.0, obstacle_blocked=True,
        )
        self.assertIsNone(nav.timed_out_reason)
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=1.4, obstacle_blocked=True,
        )
        self.assertIsNone(nav.timed_out_reason)
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=1.5, obstacle_blocked=True,
        )
        self.assertEqual(nav.timed_out_reason, "blocked")
        self.assertEqual(v, 0.0)
        self.assertEqual(yaw, 0.0)

    def test_resets_if_obstacle_clears(self):
        nav = _nav(blocked_timeout_s=1.5)
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=0.0, obstacle_blocked=True,
        )
        # Clears before threshold -> timer resets.
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=0.5, obstacle_blocked=False,
        )
        self.assertIsNone(nav.timed_out_reason)
        # Blocked again at t=1.0 -> new window starts at 1.0.
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=1.0, obstacle_blocked=True,
        )
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=2.0, obstacle_blocked=True,
        )
        self.assertIsNone(nav.timed_out_reason, "elapsed 1.0s < 1.5s threshold")
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=2.5, obstacle_blocked=True,
        )
        self.assertEqual(nav.timed_out_reason, "blocked")

    def test_rtk_lost_and_blocked_are_independent(self):
        # Both configured; only the obstacle condition is present here, so
        # only 'blocked' should ever fire.
        nav = _nav(rtk_lost_timeout_s=0.5, blocked_timeout_s=0.5)
        nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=0.0, obstacle_blocked=True,
        )
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0,
            current_heading_deg=0.0, now_s=0.5, obstacle_blocked=True,
        )
        self.assertEqual(nav.timed_out_reason, "blocked")


class TestArriveHeading(unittest.TestCase):
    """arrive_heading_deg: pivot in place at the final waypoint before completing."""

    def _gate_nav(self, arrive_heading_deg, tolerance_deg=5.0) -> WaypointNavController:
        cfg = WaypointNavConfig(
            arrival_radius_m=0.5,
            cruise_speed_byte=40,
            approach_speed_byte=20,
            slow_radius_m=2.0,
            min_rtk_quality=4,
            stale_timeout_s=3.0,
            align_threshold_deg=12.0,
            recovery_threshold_deg=25.0,
            arrive_heading_tolerance_deg=tolerance_deg,
        )
        wp = Waypoint(lat=0.0, lon=0.0, name="Gate")
        nav = WaypointNavController(cfg, [wp])
        nav.set_waypoints([wp], arrive_heading_deg=arrive_heading_deg)
        return nav

    def test_none_preserves_legacy_immediate_completion(self):
        nav = self._gate_nav(arrive_heading_deg=None)
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=90.0
        )
        self.assertEqual(state, NavState.ARRIVE)
        self.assertTrue(nav.completed)

    def test_pivots_cw_to_face_gate_heading(self):
        # arrive_heading=90 (east), currently facing 0 (north): bearing is
        # clockwise of current heading -> must turn RIGHT (yaw_cmd > 0).
        nav = self._gate_nav(arrive_heading_deg=90.0)
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=0.0
        )
        self.assertEqual(state, NavState.ALIGN)
        self.assertEqual(v, 0.0)
        self.assertGreater(yaw, 0.0, "must turn CW (right) to reach 90 from 0")
        self.assertFalse(nav.completed)

        # Heading now within tolerance of the gate heading -> completes.
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=91.0
        )
        self.assertEqual(state, NavState.ARRIVE)
        self.assertEqual(v, 0.0)
        self.assertEqual(yaw, 0.0)
        self.assertTrue(nav.completed)

    def test_pivots_ccw_to_face_gate_heading(self):
        # arrive_heading=0 (north), currently facing 90 (east): bearing is
        # counter-clockwise of current heading -> must turn LEFT (yaw_cmd < 0).
        nav = self._gate_nav(arrive_heading_deg=0.0)
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=90.0
        )
        self.assertEqual(state, NavState.ALIGN)
        self.assertEqual(v, 0.0)
        self.assertLess(yaw, 0.0, "must turn CCW (left) to reach 0 from 90")
        self.assertFalse(nav.completed)

        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=1.0
        )
        self.assertEqual(state, NavState.ARRIVE)
        self.assertTrue(nav.completed)

    def test_stays_pivoting_outside_tolerance(self):
        nav = self._gate_nav(arrive_heading_deg=90.0, tolerance_deg=5.0)
        nav.compute(0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=0.0)
        # Still 20 deg off -> keep pivoting, not yet completed.
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=70.0
        )
        self.assertEqual(state, NavState.ALIGN)
        self.assertFalse(nav.completed)
        self.assertGreater(yaw, 0.0)

    def test_snapshot_restore_preserves_arrive_heading_and_timeout_state(self):
        nav = self._gate_nav(arrive_heading_deg=45.0)
        # Accrue some rtk_lost timer state before snapshotting.
        nav._cfg.rtk_lost_timeout_s = 10.0
        nav.compute(0.0, 0.0, fix_quality=0, gps_age_s=0.0, now_s=100.0)
        self.assertEqual(nav._rtk_lost_since, 100.0)

        snap = nav.snapshot_mission()

        # Mutate everything the snapshot should be protecting.
        nav.set_waypoints([Waypoint(lat=1.0, lon=1.0, name="Other")])
        self.assertIsNone(nav.arrive_heading_deg)
        self.assertIsNone(nav._rtk_lost_since)

        nav.restore_mission(snap)
        self.assertEqual(nav.arrive_heading_deg, 45.0)
        self.assertEqual(nav._rtk_lost_since, 100.0)

        # And the restored controller still pivots-then-completes correctly.
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=0.0
        )
        self.assertEqual(state, NavState.ALIGN)
        self.assertFalse(nav.completed)
        v, yaw, state = nav.compute(
            0.0, 0.0, fix_quality=4, gps_age_s=0.0, current_heading_deg=44.0
        )
        self.assertEqual(state, NavState.ARRIVE)
        self.assertTrue(nav.completed)


if __name__ == "__main__":
    unittest.main()
