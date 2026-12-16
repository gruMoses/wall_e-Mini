"""Contract of pi_app.control.drive_math.skid_steer_mix.

The one mixer behind FOLLOW_ME (follow_me._mix_commands, deadband 0) and
WAYPOINT_NAV (waypoint_nav.mix_to_bytes, deadband 12): a speed offset and a
yaw offset in motor-byte units become the left and right track bytes. The
sign convention (positive yaw turns right) is also covered through
mix_to_bytes in test_waypoint_nav. This file pins what no other test
reaches: the clamp at both byte limits, the deadband push on each side on
its own, the exactly-zero side that is never pushed, and the custom
neutral and limits that waypoint_nav passes.
"""

import unittest

from pi_app.control.drive_math import skid_steer_mix
from pi_app.control.mapping import CENTER_OUTPUT_VALUE, MAX_OUTPUT, MIN_OUTPUT

N = CENTER_OUTPUT_VALUE  # 126


class TestMixWithoutDeadband(unittest.TestCase):
    """follow_me._mix_commands: deadband_byte=0."""

    def test_neutral_in_neutral_out(self):
        self.assertEqual(skid_steer_mix(0.0, 0.0), (N, N))

    def test_speed_moves_both_tracks_together(self):
        self.assertEqual(skid_steer_mix(50.0, 0.0), (N + 50, N + 50))
        self.assertEqual(skid_steer_mix(-50.0, 0.0), (N - 50, N - 50))

    def test_positive_yaw_turns_right_by_driving_the_left_track_faster(self):
        left, right = skid_steer_mix(0.0, 30.0)
        self.assertEqual((left, right), (N + 30, N - 30))
        self.assertGreater(left, right)

    def test_negative_yaw_mirrors_positive_yaw(self):
        for speed, yaw in ((0.0, 30.0), (40.0, 15.0), (-20.0, 7.0)):
            left, right = skid_steer_mix(speed, yaw)
            self.assertEqual(skid_steer_mix(speed, -yaw), (right, left),
                             f"speed {speed} yaw {yaw}: left and right must swap")

    def test_clamps_at_both_byte_limits(self):
        self.assertEqual(skid_steer_mix(1000.0, 0.0), (MAX_OUTPUT, MAX_OUTPUT))
        self.assertEqual(skid_steer_mix(-1000.0, 0.0), (MIN_OUTPUT, MIN_OUTPUT))
        # One side saturates, the other does not: no wrap, no error.
        self.assertEqual(skid_steer_mix(100.0, 100.0), (MAX_OUTPUT, N))
        self.assertEqual(skid_steer_mix(-100.0, 100.0), (N, MIN_OUTPUT))

    def test_rounds_to_the_nearest_byte(self):
        self.assertEqual(skid_steer_mix(0.4, 0.0), (N, N))
        self.assertEqual(skid_steer_mix(0.6, 0.0), (N + 1, N + 1))
        self.assertEqual(skid_steer_mix(-0.6, 0.0), (N - 1, N - 1))

    def test_returns_ints(self):
        left, right = skid_steer_mix(12.3, -4.5)
        self.assertIsInstance(left, int)
        self.assertIsInstance(right, int)

    def test_deadband_zero_passes_small_commands_through(self):
        self.assertEqual(skid_steer_mix(3.0, 0.0, deadband_byte=0), (N + 3, N + 3))


class TestDeadbandPush(unittest.TestCase):
    """waypoint_nav.mix_to_bytes: deadband_byte=12 so the motors move on any command."""

    DB = 12

    def test_small_forward_is_pushed_up_to_the_deadband(self):
        self.assertEqual(skid_steer_mix(3.0, 0.0, deadband_byte=self.DB), (N + 12, N + 12))

    def test_small_reverse_is_pushed_down_to_the_deadband(self):
        self.assertEqual(skid_steer_mix(-3.0, 0.0, deadband_byte=self.DB), (N - 12, N - 12))

    def test_each_side_is_pushed_in_the_direction_of_its_own_command(self):
        # A small pivot: the left side is slightly forward, the right slightly
        # back, and each is pushed its own way.
        self.assertEqual(skid_steer_mix(0.0, 3.0, deadband_byte=self.DB), (N + 12, N - 12))

    def test_a_side_whose_command_is_exactly_zero_is_not_pushed(self):
        # speed 5 + yaw 5: the right side's command is exactly zero and stays at
        # neutral while the left is pushed to the deadband.
        self.assertEqual(skid_steer_mix(5.0, 5.0, deadband_byte=self.DB), (N + 12, N))
        self.assertEqual(skid_steer_mix(5.0, -5.0, deadband_byte=self.DB), (N, N + 12))

    def test_neutral_stays_neutral_with_a_deadband(self):
        self.assertEqual(skid_steer_mix(0.0, 0.0, deadband_byte=self.DB), (N, N))

    def test_commands_already_beyond_the_deadband_are_unchanged(self):
        self.assertEqual(skid_steer_mix(20.0, 0.0, deadband_byte=self.DB), (N + 20, N + 20))
        self.assertEqual(skid_steer_mix(12.0, 0.0, deadband_byte=self.DB), (N + 12, N + 12))

    def test_a_tiny_nonzero_command_is_pushed_to_the_full_deadband(self):
        self.assertEqual(skid_steer_mix(1e-9, 0.0, deadband_byte=self.DB), (N + 12, N + 12))
        self.assertEqual(skid_steer_mix(-1e-9, 0.0, deadband_byte=self.DB), (N - 12, N - 12))


class TestCustomNeutralAndLimits(unittest.TestCase):
    def test_waypoint_nav_passes_neutral_126_and_limits_0_255(self):
        # mix_to_bytes scales by half_range 127, so full forward is 126 + 127.
        self.assertEqual(skid_steer_mix(127.0, 0.0, neutral=126, min_output=0, max_output=255),
                         (253, 253))
        self.assertEqual(skid_steer_mix(200.0, 0.0, neutral=126, min_output=0, max_output=255),
                         (255, 255))

    def test_custom_neutral_moves_the_whole_map(self):
        self.assertEqual(skid_steer_mix(0.0, 0.0, neutral=100), (100, 100))
        self.assertEqual(skid_steer_mix(10.0, 5.0, neutral=100), (115, 105))


if __name__ == "__main__":
    unittest.main()
