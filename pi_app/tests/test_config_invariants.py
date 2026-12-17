"""Relations between config.py values that the control code relies on.

config.py is one frozen dataclass of hand-edited constants and has no
__post_init__ validation. Most consumers clamp a value that is out of range
on its own (netting_mute clamps the hold share under the engage share,
waypoint_nav clamps the pivot floor under the pivot maximum). The relations
below are the ones no consumer protects: a value edited across one of these
lines changes a behaviour silently. Each assertion names the consumer and
what goes wrong.

The second class pins the values that CLAUDE.md marks as Kevin's decisions
and that no other test pins. A failing test here is the reminder to read the
rule before the value moves.
"""

import unittest

from config import config
from pi_app.control import mapping
from pi_app.hardware import oak_imu, vesc


class TestRcMapSaturation(unittest.TestCase):
    """mapping.map_pulse_to_byte_saturated (controller MANUAL path)."""

    def test_saturation_points_sit_outside_the_deadband_and_inside_the_clamp(self):
        rc = config.rc_map
        # The map applies the +-25 us deadband first, then clamps the pulse to
        # [850, 2150], then saturates. A saturation point inside the deadband
        # would make the stick jump from neutral to full; one outside the clamp
        # could never be reached, so full stick would not give full output.
        self.assertGreater(rc.forward_full_us,
                           mapping.CENTER_PULSE_WIDTH_US + mapping.DEADBAND_US,
                           "forward saturation inside the deadband: neutral jumps to full")
        self.assertLessEqual(rc.forward_full_us, mapping.MAX_PULSE_WIDTH_US,
                             "forward saturation above the pulse clamp: full stick never gives 254")
        self.assertLess(rc.reverse_full_us,
                        mapping.CENTER_PULSE_WIDTH_US - mapping.DEADBAND_US,
                        "reverse saturation inside the deadband: neutral jumps to full")
        self.assertGreaterEqual(rc.reverse_full_us, mapping.MIN_PULSE_WIDTH_US,
                                "reverse saturation below the pulse clamp: full stick never gives 0")


class TestWaypointNav(unittest.TestCase):
    """pi_app/control/waypoint_nav.py: ALIGN / DRIVE / ARRIVE."""

    def test_align_window_is_inside_the_recovery_window(self):
        wp = config.waypoint_nav
        # ALIGN -> DRIVE at |err| <= align_threshold_deg; DRIVE -> ALIGN at
        # |err| > recovery_threshold_deg. With the two reversed, every error in
        # between satisfies both rules and the states trade places each tick
        # (the 2026-09-19 left-right limit cycle).
        self.assertLess(wp.align_threshold_deg, wp.recovery_threshold_deg,
                        "ALIGN/DRIVE hysteresis inverted: limit cycle between the states")

    def test_approach_speed_is_not_above_cruise_speed(self):
        wp = config.waypoint_nav
        # _forward_v_for_distance ramps from approach (at arrival_radius_m) up
        # to cruise (at slow_radius_m). With approach above cruise the ramp
        # inverts and the robot speeds up as it reaches the waypoint.
        self.assertGreater(wp.approach_speed_byte, 0)
        self.assertLessEqual(wp.approach_speed_byte, wp.cruise_speed_byte,
                             "approach speed above cruise: the robot speeds up at the waypoint")

    def test_heading_guard_is_not_looser_than_the_reader_freeze(self):
        # config.py: "0.5 s matches OakImuReader's _STALE_AGE_S: past it the
        # reader freezes the heading, so a pivot would turn with an unchanged
        # heading error." A looser guard accepts a frozen heading in the gap.
        self.assertLessEqual(config.waypoint_nav.heading_stale_s, oak_imu._STALE_AGE_S,
                             "WAYPOINT_NAV would keep pivoting on a heading the IMU reader froze")


class TestFollowMeTrail(unittest.TestCase):
    """pi_app/control/trail.py Savitzky-Golay smoothing (built when trail follow is on)."""

    def test_smoothing_window_is_odd_and_fits_the_polynomial(self):
        fm = config.follow_me
        # config.py: "must be odd, >= 3" and "must be < window". trail.py
        # builds the coefficients from half = window // 2 and a window-sized
        # identity row; an even window gives window + 1 taps and lstsq raises
        # when the TrailFollower is built.
        self.assertGreaterEqual(fm.trail_smoothing_window, 3)
        self.assertEqual(fm.trail_smoothing_window % 2, 1, "Savitzky-Golay window must be odd")
        self.assertLess(fm.trail_smoothing_poly_order, fm.trail_smoothing_window,
                        "polynomial order must be below the window")


class TestPackLowThresholds(unittest.TestCase):
    """pi_app/hardware/vesc.py pack-low latch, limp home and the BMS cell trigger."""

    def test_limp_floor_sits_between_the_plausibility_floor_and_the_trip(self):
        v = config.vesc
        # A reading below voltage_shutdown_floor_v is "pack switched off" and
        # never latches. In a limp session the trip threshold becomes
        # pack_low_limp_floor_v. A limp floor at or above the normal threshold
        # makes limp home trip where the normal latch did; one at or below the
        # plausibility floor can never trip.
        self.assertLess(v.voltage_shutdown_floor_v, v.pack_low_limp_floor_v,
                        "limp floor under the plausibility floor: limp never trips")
        self.assertLess(v.pack_low_limp_floor_v, v.voltage_shutdown_threshold_v,
                        "limp floor at or above the trip: limp home gives no extra range")

    def test_release_hysteresis_is_positive(self):
        # Release is threshold + hysteresis with zero throttle in MANUAL; at
        # zero a pack hovering at the threshold latches and releases in turn.
        self.assertGreater(config.vesc.pack_low_release_hysteresis_v, 0.0)

    def test_limp_sustain_is_not_longer_than_the_normal_sustain(self):
        v = config.vesc
        # config.py: "The limp floor needs a shorter sustain than 30 s: limp
        # current is low, so the sag is small."
        self.assertLessEqual(v.pack_low_limp_delay_s, v.voltage_shutdown_delay_s)

    def test_cell_thresholds_are_ordered(self):
        v = config.vesc
        # set_bms_cell_reading: a cell under bms_cell_plausible_min_v is a parse
        # error and is ignored; the trip is bms_cell_low_trip_v (the limp floor
        # in a limp session); the session ends only at bms_cell_release_v on
        # consecutive new polls. A release below the trip re-trips at once.
        self.assertLess(v.bms_cell_plausible_min_v, v.bms_cell_limp_floor_v,
                        "limp cell floor under the plausibility floor: never trips")
        self.assertLess(v.bms_cell_limp_floor_v, v.bms_cell_low_trip_v,
                        "limp cell floor at or above the trip: limp home gives no extra range")
        self.assertLessEqual(v.bms_cell_low_trip_v, v.bms_cell_release_v,
                             "cell release under the trip: latch and release chatter")

    def test_cell_sample_age_limit_outlasts_the_bms_poll_interval(self):
        # A sample older than bms_cell_max_age_s is ignored. The BMS polls every
        # bms_poll_interval_s and a poll takes 1-3 s; an age limit at or under
        # the interval makes every sample stale before the next one lands and
        # the cell trigger can never see two consecutive fresh polls.
        self.assertGreater(config.vesc.bms_cell_max_age_s, config.bms.bms_poll_interval_s,
                           "the BMS cell trigger would be silently disabled")

    def test_pack_voltage_age_matches_the_telemetry_cutoff(self):
        # config.py: "Same 0.5 s as the telemetry staleness cut-off
        # (vesc._BUS_STALE_S)". Move both or neither.
        self.assertEqual(config.vesc.pack_voltage_max_age_s, vesc._BUS_STALE_S)


class TestBmsAndChargerTiming(unittest.TestCase):
    """pi_app/hardware/bms.py and pi_app/control/charge_manager.py freshness limits."""

    def test_fail_open_timeout_outlasts_the_poll_interval(self):
        b = config.bms
        # is_charging() fails open past bms_timeout_s since the last good poll.
        # A timeout at or under the poll interval drops the charger inhibit
        # between every two polls.
        self.assertGreater(b.bms_timeout_s, b.bms_poll_interval_s,
                           "the charger inhibit would drop between BMS polls")

    def test_charger_bms_freshness_outlasts_the_poll_interval(self):
        # The charge manager treats a BMS sample older than bms_max_age_s as
        # not fresh and takes no action on it.
        self.assertGreater(config.charger_plug.bms_max_age_s, config.bms.bms_poll_interval_s,
                           "the charge manager would never see a fresh BMS sample")

    def test_plug_deadman_is_refreshed_before_it_expires(self):
        c = config.charger_plug
        # The plug switches itself off plug_deadman_s after the last setting;
        # the manager re-arms it every plug_deadman_refresh_s. A refresh period
        # at or above the countdown ends every charge from inside the plug.
        self.assertLess(c.plug_deadman_refresh_s, c.plug_deadman_s,
                        "the plug would switch off mid-charge before each refresh")


class TestChargerThresholds(unittest.TestCase):
    """pi_app/control/charge_policy.py hold, full and health rules."""

    def test_hold_charge_sizes_are_ordered(self):
        c = config.charger_plug
        # The sized top-up is clamped to [min, max]; the default used for a
        # charge adopted mid-way (restart, wake pulse) is not, so it must lie
        # in the same band.
        self.assertLessEqual(c.hold_charge_min_ah, c.hold_charge_default_ah)
        self.assertLessEqual(c.hold_charge_default_ah, c.hold_charge_max_ah)

    def test_hold_trigger_is_below_its_stop_and_its_ceiling(self):
        c = config.charger_plug
        # _decide_hold ends a running top-up when the cell under charge reaches
        # hold_stop_cell_v_charging, and never starts one with the pack above
        # hold_max_voltage_v. A trigger at or above either means no hold charge
        # ever runs.
        self.assertLess(c.hold_on_cell_v, c.hold_stop_cell_v_charging,
                        "a hold top-up would end on its first poll")
        self.assertLess(c.hold_on_cell_v * c.expected_cells, c.hold_max_voltage_v,
                        "the pack is above the hold ceiling whenever the hold trigger fires")

    def test_full_mode_voltages_are_ordered(self):
        c = config.charger_plug
        # full -> hold when the cells were seen above full_seen_cell_v and rest
        # at or under full_return_cell_v. With return at or above seen, "used"
        # fires on the same poll that sets "seen" and full mode ends at once.
        self.assertLess(c.full_return_cell_v, c.full_seen_cell_v,
                        "full mode would hand back to hold the moment the pack is seen full")
        # A rested pack at or under full_retop_cell_v starts a top-up; done is
        # the highest cell at full_done_cell_max_mv. Retop at or above done
        # restarts the charge as soon as it completes.
        self.assertLess(c.full_retop_cell_v * 1000.0, c.full_done_cell_max_mv,
                        "a full charge would restart as soon as it completes")
        # The soft cell_high inhibit must sit above the done level or the
        # done-by-cell path is inhibited before it can run.
        self.assertLess(c.full_done_cell_max_mv, c.cell_max_stop_mv,
                        "the cell_high inhibit would stop a full charge before it is done")

    def test_fault_floors_are_below_the_hold_trigger(self):
        c = config.charger_plug
        # cell_low latches under fault_cell_min_any_mv at any current, and
        # under fault_cell_min_mv at rest. The weakest-cell hold trigger
        # (hold_on_cell_min_mv) must be above both, or a fault latches before
        # a top-up is attempted.
        self.assertLess(c.fault_cell_min_any_mv, c.fault_cell_min_mv)
        self.assertLessEqual(c.fault_cell_min_mv, c.hold_on_cell_min_mv,
                             "a weak cell would latch a fault before the hold tops it up")

    def test_soft_temperature_pause_is_below_the_latching_fault(self):
        c = config.charger_plug
        # _soft_inhibit pauses above charge_max_temp_c; _check_hard_faults
        # latches over_temp at fault_temp_max_c. The pause must come first.
        self.assertLess(c.charge_max_temp_c, c.fault_temp_max_c,
                        "over_temp would latch before the soft pause")

    def test_rest_current_is_not_above_the_load_current(self):
        c = config.charger_plug
        # "Rested" needs |current| <= rest_max_current_a; a load is a current
        # above rest_load_current_a. One value cannot be both.
        self.assertLessEqual(c.rest_max_current_a, c.rest_load_current_a)


class TestDecisionsInClaudeMd(unittest.TestCase):
    """Values CLAUDE.md marks as decisions and no other test pins."""

    def test_camera_fps_is_load_bearing(self):
        # CLAUDE.md: "OakDetectionConfig.camera_fps = 15.0 is load-bearing.
        # Never remove it without re-measuring oak.det_latency_s (latency was
        # 0.80 s at 8 fps, 2026-09-20)."
        self.assertEqual(config.oak_detection.camera_fps, 15.0)

    def test_imu_source_is_the_oak_imu(self):
        # CLAUDE.md: "Do not restore imu_source = 'auto' (opposite yaw-rate
        # sign)."
        self.assertEqual(config.imu_source, "oak_d")

    def test_trail_follow_stays_off(self):
        # CLAUDE.md: "Trail follow stays off (trail_follow_enabled = False,
        # Kevin 2026-11-10). Do not turn it on before the field checks in
        # tools/odometry_analysis/README.md, an independent safety review by
        # a second model (Grok), and Kevin's approval."
        self.assertFalse(config.follow_me.trail_follow_enabled)

    def test_pack_low_cutoff_is_above_the_bms_trip(self):
        # CLAUDE.md: "The pack-low motor cutoff is voltage_shutdown_threshold_v
        # = 44.0 (the old 39.0 V was below the 40.0 V BMS trip and could
        # never fire)."
        self.assertEqual(config.vesc.voltage_shutdown_threshold_v, 44.0)
        self.assertGreater(config.vesc.voltage_shutdown_threshold_v, 40.0,
                           "a cutoff at or below the 40.0 V BMS trip can never fire")

    def test_heading_hold_dterm_filter_is_not_lowered(self):
        # CLAUDE.md: "dterm_ema_alpha is the weight of the OLD value (0.9 =
        # about 0.2 s). Do not lower it toward 0.3: the heading-hold D term
        # then passes gyro noise to the tracks and the RC drive twitches."
        self.assertGreaterEqual(config.imu_steering.dterm_ema_alpha, 0.9)

    def test_rc_pivot_scale_is_not_below_half(self):
        # CLAUDE.md: "rc_map.pivot_scale (0.5) ... Below 0.5 the turn gets
        # weaker as the sticks move apart, so it is clamped."
        self.assertGreaterEqual(config.rc_map.pivot_scale, 0.5)


if __name__ == "__main__":
    unittest.main()
