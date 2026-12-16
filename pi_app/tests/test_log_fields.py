"""Tests for the structured-log content added by the 2026-09-19 logging audit:
the session header, the per-tick log object builder, and the console
heartbeat gate.

Like test_log_gating.py, this avoids importing pi_app.app.main (it pulls in
the hardware stack at module load time) by exercising the pure helpers in
pi_app/app/log_gating.py directly, with plain SimpleNamespace/dict fakes
standing in for the live telemetry/reading objects main.py would pass.

Written as unittest.TestCase (rather than test_log_gating.py's bare pytest
functions) so it runs under either loader. The project's test command is
`python3 -m pytest pi_app/tests -q` (since 2026-11-03; `unittest discover`
silently collects 0 cases from the bare-function files).
"""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from pi_app.app.log_gating import (
    build_log_obj,
    build_slow_obj,
    should_print_console_line,
    should_write_slow_line,
    to_int,
    round1,
    round_floats,
    _session_header,
    _filter_oak_imu_for_log,
    _filter_imu_status_for_log,
)
from config import config as real_config


def _rc(ch1=1500, ch2=1500, ch3=1500, ch4=1500, ch5=1000):
    return SimpleNamespace(ch1_us=ch1, ch2_us=ch2, ch3_us=ch3, ch4_us=ch4, ch5_us=ch5)


def _gps_reading(**overrides):
    # A GpsReading-shaped fake with every field defaulted, so tests that
    # only care about a subset don't break when build_log_obj starts
    # reading a field they didn't set (as happened with utc_iso/cog_deg/
    # sog_mps/nmea_mode/geoid_sep_m, added 2026-09-19 Commit D).
    fields = dict(
        latitude=1.0, longitude=2.0, altitude_m=3.0, fix_quality=4,
        satellites_used=12, hdop=0.9, diff_age_s=1.1, station_id=7,
        utc_iso=None, cog_deg=None, sog_mps=None, nmea_mode=None, geoid_sep_m=None,
    )
    fields.update(overrides)
    return SimpleNamespace(**fields)


def _cmd(left=126, right=126, armed=True, emergency=False):
    return SimpleNamespace(left_byte=left, right_byte=right, is_armed=armed, emergency_active=emergency)


def _base_kwargs(**overrides):
    kwargs = dict(
        now_ts=1000.0,
        src="RC",
        s=_rc(),
        bt_override=None,
        bt_age=None,
        imu_status=None,
        telem={},
        oak_depth_stats=None,
        oak_persons=[],
        gps_reading=None,
        bms_state=None,
        bms_charging=None,
        recording_state=None,
        cmd=_cmd(),
        loop_dt_ms=33,
        imu_dt_ms=33,
        imu_motion_witness_still=None,
        events=[],
    )
    kwargs.update(overrides)
    return kwargs


class ValueRounderTests(unittest.TestCase):
    def test_to_int_rounds_nested_numbers_and_ignores_bools(self):
        self.assertEqual(
            to_int({"a": 1.6, "b": [2.4, True], "c": None}),
            {"a": 2, "b": [2, True], "c": None},
        )

    def test_round1_rounds_to_one_decimal(self):
        self.assertEqual(round1({"a": 1.23, "b": [4.567]}), {"a": 1.2, "b": [4.6]})

    def test_round_floats_handles_tuples_unlike_round1(self):
        self.assertEqual(round_floats((1.23456, 2.3456), 3), (1.235, 2.346))
        # Tuples pass through round1 unchanged (only dict/list are recursed).
        self.assertEqual(round1((1.23456,)), (1.23456,))


class BuildLogObjVescBlockTests(unittest.TestCase):
    def test_vesc_block_carries_new_fields(self):
        telem = {
            "vesc_left_rpm": 500, "vesc_right_rpm": 505, "vesc_actual_speed_mps": 0.8,
            "vesc_rpm_plausible": False, "vesc_rpm_gate_trips": 3,
            "vesc_left_temp_c": 41.2, "vesc_right_temp_c": 42.5,
            "vesc_left_motor_temp_c": 55.1, "vesc_right_motor_temp_c": 56.3,
            "vesc_left_duty": 0.31, "vesc_right_duty": 0.33,
        }
        obj = build_log_obj(**_base_kwargs(telem=telem))
        vesc = obj["vesc"]
        self.assertIs(vesc["rpm_plausible"], False)
        self.assertEqual(vesc["gate_trips"], 3)
        self.assertEqual(vesc["l_temp_c"], 41.2)
        self.assertEqual(vesc["r_temp_c"], 42.5)
        self.assertEqual(vesc["l_motor_temp_c"], 55.1)
        self.assertEqual(vesc["r_motor_temp_c"], 56.3)
        self.assertEqual(vesc["l_duty"], 0.31)
        self.assertEqual(vesc["r_duty"], 0.33)

    def test_vesc_block_carries_bus_values_and_peaks(self):
        telem = {
            "vesc_left_bus_v": 54.5, "vesc_right_bus_v": 54.6,
            "vesc_left_bus_a": -6.5, "vesc_right_bus_a": -5.0,
            "vesc_left_motor_a": -18.2, "vesc_right_motor_a": -17.9,
        }
        peaks = {
            "left_bus_v_max": 61.5, "right_bus_v_max": 60.9,
            "left_bus_a_min": -12.5, "right_bus_a_min": -11.0,
        }
        obj = build_log_obj(**_base_kwargs(telem=telem, vesc_bus_peaks=peaks))
        vesc = obj["vesc"]
        self.assertEqual(vesc["l_bus_v"], 54.5)
        self.assertEqual(vesc["r_bus_v"], 54.6)
        self.assertEqual(vesc["l_bus_a"], -6.5)
        self.assertEqual(vesc["r_bus_a"], -5.0)
        self.assertEqual(vesc["l_motor_a"], -18.2)
        self.assertEqual(vesc["r_motor_a"], -17.9)
        self.assertEqual(vesc["l_bus_v_max"], 61.5)
        self.assertEqual(vesc["r_bus_v_max"], 60.9)
        self.assertEqual(vesc["l_bus_a_min"], -12.5)
        self.assertEqual(vesc["r_bus_a_min"], -11.0)

    def test_vesc_bus_keys_present_and_none_without_data(self):
        """Missing, stale or never-received values log as null, not a dropped key."""
        obj = build_log_obj(**_base_kwargs(telem={}))
        vesc = obj["vesc"]
        for key in ("l_bus_v", "r_bus_v", "l_bus_a", "r_bus_a",
                    "l_motor_a", "r_motor_a",
                    "l_bus_v_max", "r_bus_v_max", "l_bus_a_min", "r_bus_a_min"):
            self.assertIn(key, vesc)
            self.assertIsNone(vesc[key])

    def test_vesc_bus_peaks_json_serialisable(self):
        import json
        peaks = {"left_bus_v_max": 61.5, "right_bus_v_max": None,
                 "left_bus_a_min": -12.5, "right_bus_a_min": None}
        obj = build_log_obj(**_base_kwargs(vesc_bus_peaks=peaks))
        self.assertEqual(json.loads(json.dumps(obj))["vesc"]["l_bus_v_max"], 61.5)


class BuildLogObjBmsLinkTests(unittest.TestCase):
    """The bms block carries the data freshness (link_state, age_s)."""

    def _bms_state(self):
        return SimpleNamespace(
            pack_voltage_v=54.6, pack_current_a=0.0, soc_pct=100.0,
            cell_min_mv=4190, cell_max_mv=4204, cell_delta_mv=14, temp_max_c=20,
            charge_fet_on=True, discharge_fet_on=True, cycle_count=3,
            error_flags=[], connected=False,
        )

    def test_dark_link_logs_state_and_age(self):
        link = SimpleNamespace(state="dark", data_age_s=2591.27, dark_for_s=2591.27)
        obj = build_log_obj(**_base_kwargs(bms_state=self._bms_state(), bms_charging=False, bms_link=link))
        self.assertEqual(obj["bms"]["link_state"], "dark")
        self.assertEqual(obj["bms"]["age_s"], 2591.3)

    def test_keys_present_and_none_without_link(self):
        obj = build_log_obj(**_base_kwargs(bms_state=self._bms_state(), bms_charging=False))
        self.assertIn("link_state", obj["bms"])
        self.assertIsNone(obj["bms"]["link_state"])
        self.assertIsNone(obj["bms"]["age_s"])


class BuildLogObjImuSteeringBlockTests(unittest.TestCase):
    def test_imu_steering_block_carries_new_fields(self):
        telem = {"correction_blend": 0.75, "speed_gain_scale": 0.9}
        imu_status = {"saturated": True}
        obj = build_log_obj(**_base_kwargs(telem=telem, imu_status=imu_status))
        self.assertEqual(obj["imu_steering"]["correction_blend"], 0.75)
        self.assertEqual(obj["imu_steering"]["speed_gain_scale"], 0.9)
        self.assertIs(obj["imu_steering"]["saturated"], True)
        # The full imu_status (with "saturated") is also nested under "imu".
        self.assertIs(obj["imu"]["saturated"], True)

    def test_saturated_none_when_no_imu_status(self):
        obj = build_log_obj(**_base_kwargs(imu_status=None))
        self.assertIsNone(obj["imu_steering"]["saturated"])
        self.assertIsNone(obj["imu"])


class BuildLogObjGpsBlockTests(unittest.TestCase):
    def test_age_s_from_controller_telemetry(self):
        gps_reading = _gps_reading()
        obj = build_log_obj(**_base_kwargs(telem={"gps_age_s": 0.42}, gps_reading=gps_reading))
        self.assertEqual(obj["gps"]["age_s"], 0.42)
        self.assertEqual(obj["gps"]["fix"], 4)

    def test_age_s_none_without_reading(self):
        obj = build_log_obj(**_base_kwargs(telem={"gps_age_s": 0.42}, gps_reading=None))
        self.assertIsNone(obj["gps"]["age_s"])
        self.assertIsNone(obj["gps"]["fix"])

    def test_utc_cog_sog_mode_geoid_present_with_reading(self):
        gps_reading = _gps_reading(
            utc_iso="2026-09-19T12:00:00Z", cog_deg=84.4, sog_mps=11.52,
            nmea_mode="A", geoid_sep_m=-33.456,
        )
        obj = build_log_obj(**_base_kwargs(gps_reading=gps_reading))
        self.assertEqual(obj["gps"]["utc"], "2026-09-19T12:00:00Z")
        self.assertEqual(obj["gps"]["cog_deg"], 84.4)
        self.assertEqual(obj["gps"]["sog_mps"], 11.52)
        self.assertEqual(obj["gps"]["nmea_mode"], "A")
        self.assertEqual(obj["gps"]["geoid_sep_m"], -33.5)

    def test_utc_cog_sog_mode_geoid_none_without_reading(self):
        obj = build_log_obj(**_base_kwargs(gps_reading=None))
        for key in ("utc", "cog_deg", "sog_mps", "nmea_mode", "geoid_sep_m"):
            self.assertIsNone(obj["gps"][key])


class BuildLogObjTopLevelTests(unittest.TestCase):
    def test_straight_intent(self):
        obj = build_log_obj(**_base_kwargs(telem={"straight_intent": True}))
        self.assertIs(obj["straight_intent"], True)
        obj2 = build_log_obj(**_base_kwargs(telem={"straight_intent": False}))
        self.assertIs(obj2["straight_intent"], False)

    def test_motor_and_safety_from_cmd(self):
        obj = build_log_obj(**_base_kwargs(cmd=_cmd(left=100, right=150, armed=True, emergency=True)))
        self.assertEqual(obj["motor"], {"L": 100, "R": 150})
        self.assertEqual(obj["safety"], {"armed": True, "emergency": True})

    def test_auto_disarm_fields_from_telemetry(self):
        obj = build_log_obj(**_base_kwargs(telem={
            "armed_idle_s": 12.5,
            "rearm_requires_switch_cycle": True,
        }))
        self.assertEqual(obj["armed_idle_s"], 12.5)
        self.assertIs(obj["rearm_requires_switch_cycle"], True)

    def test_auto_disarm_fields_none_when_telemetry_omits_them(self):
        obj = build_log_obj(**_base_kwargs(telem={}))
        self.assertIsNone(obj["armed_idle_s"])
        self.assertIsNone(obj["rearm_requires_switch_cycle"])


class SessionHeaderTests(unittest.TestCase):
    def test_shape_and_git_fields(self):
        log_path = "/tmp/wall_e_test_logs/run_20260919_000000.log"
        with patch("pi_app.app.log_gating._git_sha", return_value="abc1234"), \
             patch("pi_app.app.log_gating._git_dirty", return_value=True):
            hdr = _session_header(real_config, log_path)

        self.assertEqual(hdr["type"], "session_header")
        self.assertEqual(hdr["schema"], 1)
        self.assertEqual(hdr["git_sha"], "abc1234")
        self.assertIs(hdr["git_dirty"], True)
        self.assertEqual(hdr["file"], log_path)
        self.assertIsInstance(hdr["ts"], float)

        cfg = hdr["config"]
        self.assertEqual(cfg["imu_steering"]["kp"], real_config.imu_steering.kp)
        self.assertEqual(
            cfg["imu_steering"]["oak_yaw_rate_source"], real_config.imu_steering.oak_yaw_rate_source
        )
        self.assertEqual(cfg["follow_me"]["speed_kp"], real_config.follow_me.speed_kp)
        self.assertEqual(cfg["follow_me"]["follow_distance_m"], real_config.follow_me.follow_distance_m)
        self.assertEqual(
            cfg["vesc"]["rpm_plausibility_min_erpm"], real_config.vesc.rpm_plausibility_min_erpm
        )
        self.assertEqual(
            cfg["waypoint_nav"]["min_rtk_quality"], real_config.waypoint_nav.min_rtk_quality
        )
        self.assertEqual(
            cfg["gps_heading_align"]["max_lock_yaw_rate_dps"],
            real_config.gps_heading_align.max_lock_yaw_rate_dps,
        )
        self.assertEqual(cfg["imu_source"], real_config.imu_source)

    def test_git_helpers_fall_back_on_failure(self):
        # subprocess.run raising (e.g. git missing, timeout, not a repo) must
        # not blow up header construction -- fall back to "unknown" / None.
        with patch("pi_app.app.log_gating.subprocess.run", side_effect=OSError("no git")):
            hdr = _session_header(real_config, "/tmp/wall_e_test_logs/arm_x.log")
        self.assertEqual(hdr["git_sha"], "unknown")
        self.assertIsNone(hdr["git_dirty"])

    def test_file_none_when_path_none(self):
        with patch("pi_app.app.log_gating._git_sha", return_value="abc"), \
             patch("pi_app.app.log_gating._git_dirty", return_value=False):
            hdr = _session_header(real_config, None)
        self.assertIsNone(hdr["file"])


class ConsoleGateTests(unittest.TestCase):
    def test_tty_always_prints(self):
        # A TTY prints every tick regardless of elapsed time.
        self.assertTrue(should_print_console_line(True, now=100.0, last_print_t=99.999))
        self.assertTrue(should_print_console_line(True, now=100.0, last_print_t=0.0))

    def test_non_tty_throttled_to_5s(self):
        self.assertFalse(should_print_console_line(False, now=100.0, last_print_t=96.0))
        self.assertTrue(should_print_console_line(False, now=100.0, last_print_t=95.0))

    def test_non_tty_respects_custom_interval(self):
        self.assertFalse(should_print_console_line(False, now=10.0, last_print_t=9.0, min_interval_s=2.0))
        self.assertTrue(should_print_console_line(False, now=11.0, last_print_t=9.0, min_interval_s=2.0))


# ─────────────────────────────────────────────────────────────────────────────
# Commit C: imu_pipeline/oak_camera_health demoted to the "slow" line,
# imu.oak_imu duplicate-counter drop + per-tick rounding, flat
# heading_offset_* removal.
# ─────────────────────────────────────────────────────────────────────────────

class SlowLineCadenceTests(unittest.TestCase):
    def test_fires_at_or_after_one_second(self):
        self.assertTrue(should_write_slow_line(now=101.0, last_write_t=100.0))
        self.assertFalse(should_write_slow_line(now=100.9, last_write_t=100.0))

    def test_unconditional_on_arm_state(self):
        # No is_armed parameter at all -- unlike should_log_tick, this gate
        # fires the same way whether the robot is armed or not.
        self.assertTrue(should_write_slow_line(now=50.0, last_write_t=48.9))

    def test_respects_custom_interval(self):
        self.assertFalse(should_write_slow_line(now=10.0, last_write_t=9.0, interval_s=2.0))
        self.assertTrue(should_write_slow_line(now=11.0, last_write_t=9.0, interval_s=2.0))


class BuildSlowObjTests(unittest.TestCase):
    def test_shape_and_content(self):
        obj = build_slow_obj(
            now_ts=1000.0,
            imu_pipeline={"metrics_available": True, "queue_msgs_received": 42},
            oak_camera_health={"is_stale": False},
            chip_temp_c=41.2345,
        )
        self.assertEqual(obj["type"], "slow")
        self.assertEqual(obj["ts"], 1000.0)
        self.assertIn("ts_iso", obj)
        self.assertEqual(obj["imu_pipeline"], {"metrics_available": True, "queue_msgs_received": 42})
        self.assertEqual(obj["oak_camera_health"], {"is_stale": False})
        # Full precision -- unlike the per-tick "imu" block, the slow line is
        # never rounded by build_slow_obj itself (chip_temp_c comes in
        # pre-rounded from oak_depth.get_health(), but build_slow_obj must
        # not re-round or drop precision on its own).
        self.assertEqual(obj["oak"]["chip_temp_c"], 41.2345)

    def test_none_values_pass_through(self):
        obj = build_slow_obj(now_ts=1.0, imu_pipeline=None, oak_camera_health=None, chip_temp_c=None)
        self.assertIsNone(obj["imu_pipeline"])
        self.assertIsNone(obj["oak_camera_health"])
        self.assertIsNone(obj["oak"]["chip_temp_c"])
        self.assertIsNone(obj["gps_health"])

    def test_gps_health_carried_when_provided(self):
        health = {"reconnect_count": 1, "rmc_errors": 0, "mode_register_value": 10}
        obj = build_slow_obj(
            now_ts=1.0, imu_pipeline=None, oak_camera_health=None, chip_temp_c=None,
            gps_health=health,
        )
        self.assertEqual(obj["gps_health"], health)


class OakImuFilterTests(unittest.TestCase):
    def test_drops_producer_queue_drain_cadence_host_queue_keys(self):
        oak_imu = {
            "yaw_rate_source_cfg": "gyro_y",
            "heading_deg": 12.0,
            "count_read": 100,
            "producer_packets_received": 500,
            "producer_cum_yaw_y_deg": 1.5,
            "queue_msgs_received": 10,
            "queue_drain_count": 3,
            "drain_batch_high_water_msgs": 4,
            "cadence_avg_s": 0.016,
            "host_queue_max_size": 512,
            "max_packets_per_drain": 512,
            "last_batch_packets": 2,
            "zupt_engage_count": 1,
            "bias_updates": 5,
            "bias_gx_dps": 0.01,
            "window_gyro_std_dps": 0.02,
            "last_bias_update_host_ts": 123.0,
            "stationary_tracking_enabled": True,
            "zupt_enabled": True,
        }
        filtered = _filter_oak_imu_for_log(oak_imu)
        # Kept: OakImuReader's own state, not a re-export of get_imu_metrics().
        self.assertEqual(filtered["yaw_rate_source_cfg"], "gyro_y")
        self.assertEqual(filtered["heading_deg"], 12.0)
        self.assertEqual(filtered["count_read"], 100)
        # Dropped: everything that duplicates the imu_pipeline block.
        for key in (
            "producer_packets_received", "producer_cum_yaw_y_deg",
            "queue_msgs_received", "queue_drain_count",
            "drain_batch_high_water_msgs", "cadence_avg_s",
            "host_queue_max_size", "max_packets_per_drain",
            "last_batch_packets", "zupt_engage_count", "bias_updates",
            "bias_gx_dps", "window_gyro_std_dps", "last_bias_update_host_ts",
            "stationary_tracking_enabled", "zupt_enabled",
        ):
            self.assertNotIn(key, filtered, f"{key} should have been dropped")

    def test_keeps_stationary_and_zupt_active_top_level(self):
        # "stationary"/"zupt_active" (OakImuReader's own last-read snapshot)
        # are explicitly kept even though the audit's rationale is dedup --
        # they're cheap booleans, not counters, and useful inline.
        oak_imu = {"stationary": True, "zupt_active": False}
        filtered = _filter_oak_imu_for_log(oak_imu)
        self.assertEqual(filtered, {"stationary": True, "zupt_active": False})

    def test_non_dict_passes_through(self):
        self.assertIsNone(_filter_oak_imu_for_log(None))


class FilterImuStatusForLogTests(unittest.TestCase):
    def test_filters_nested_oak_imu_without_mutating_input(self):
        imu_status = {
            "heading_deg": 5.0,
            "oak_imu": {"heading_deg": 5.0, "producer_packets_received": 10},
        }
        original_oak_imu = imu_status["oak_imu"]
        filtered = _filter_imu_status_for_log(imu_status)
        self.assertNotIn("producer_packets_received", filtered["oak_imu"])
        self.assertEqual(filtered["heading_deg"], 5.0)
        # Original dict passed in must be untouched.
        self.assertIn("producer_packets_received", original_oak_imu)
        self.assertIn("producer_packets_received", imu_status["oak_imu"])

    def test_no_oak_imu_key_passes_through_unchanged(self):
        imu_status = {"heading_deg": 5.0}
        self.assertEqual(_filter_imu_status_for_log(imu_status), imu_status)

    def test_none_passes_through(self):
        self.assertIsNone(_filter_imu_status_for_log(None))


class BuildLogObjCommitCTests(unittest.TestCase):
    def test_per_tick_has_no_imu_pipeline_or_oak_camera_health_keys(self):
        obj = build_log_obj(**_base_kwargs())
        self.assertNotIn("imu_pipeline", obj)
        self.assertNotIn("oak_camera_health", obj)

    def test_per_tick_has_no_flat_heading_offset_keys(self):
        telem = {
            "heading_offset_deg": 3.456, "heading_offset_locked": True,
            "heading_offset_frozen": False, "heading_offset_refining": True,
            "heading_align": {
                "offset_deg": 3.456, "locked": True, "frozen": False, "refining": True,
            },
        }
        obj = build_log_obj(**_base_kwargs(telem=telem))
        for key in (
            "heading_offset_deg", "heading_offset_locked",
            "heading_offset_frozen", "heading_offset_refining",
        ):
            self.assertNotIn(key, obj)
        # The same values remain available via heading_align.
        self.assertEqual(obj["heading_align"]["offset_deg"], 3.5)  # round1
        self.assertIs(obj["heading_align"]["locked"], True)
        self.assertIs(obj["heading_align"]["frozen"], False)
        self.assertIs(obj["heading_align"]["refining"], True)
        # corrected_heading_deg is unaffected (not part of this drop).
        self.assertIn("corrected_heading_deg", obj)

    def test_imu_floats_rounded_to_3_decimals(self):
        imu_status = {
            "heading_deg": 12.345678,
            "yaw_rate_dps": -1.23456789,
            "oak_imu": {"gx_body_dps": 0.0123456, "heading_deg": 12.345678},
        }
        obj = build_log_obj(**_base_kwargs(imu_status=imu_status))
        self.assertEqual(obj["imu"]["heading_deg"], 12.346)
        self.assertEqual(obj["imu"]["yaw_rate_dps"], -1.235)
        self.assertEqual(obj["imu"]["oak_imu"]["gx_body_dps"], 0.012)
        self.assertEqual(obj["imu"]["oak_imu"]["heading_deg"], 12.346)

    def test_imu_oak_imu_producer_keys_dropped_from_per_tick(self):
        imu_status = {
            "heading_deg": 1.0,
            "oak_imu": {
                "heading_deg": 1.0,
                "producer_packets_received": 500,
                "queue_msgs_received": 10,
            },
        }
        obj = build_log_obj(**_base_kwargs(imu_status=imu_status))
        self.assertNotIn("producer_packets_received", obj["imu"]["oak_imu"])
        self.assertNotIn("queue_msgs_received", obj["imu"]["oak_imu"])
        self.assertEqual(obj["imu"]["oak_imu"]["heading_deg"], 1.0)


class BuildLogObjArmsUpBlockTests(unittest.TestCase):
    _KEYS = (
        "raw", "active", "streak_s", "sample_age_s",
        "l_wrist_y", "r_wrist_y", "l_shoulder_y", "r_shoulder_y",
        "min_visibility_seen", "twitch_active", "twitch_count",
        "twitch_blocked_reason", "twitch_cancel_reason",
        "test_latched", "test_budget_left", "test_expires_in_s",
        "still_s", "crop_y0", "crop_y1",
        "pose_ms", "pose_hz", "pose_enabled",
        "mp_pose_loaded",
    )

    def test_block_present_with_values(self):
        telem = {
            "arms_up": {
                "raw": True, "active": True, "streak_s": 0.4,
                "sample_age_s": 0.05, "l_wrist_y": 0.21, "r_wrist_y": 0.22,
                "l_shoulder_y": 0.40, "r_shoulder_y": 0.41,
                "min_visibility_seen": 0.8, "twitch_active": True,
                "twitch_count": 2, "twitch_blocked_reason": None,
                "twitch_cancel_reason": None,
                "test_latched": True, "test_budget_left": 2,
                "test_expires_in_s": 12.0, "still_s": 0.5,
                "crop_y0": 0.10, "crop_y1": 0.90,
                "pose_ms": 41.2, "pose_hz": 9.5, "pose_enabled": True,
                "mp_pose_loaded": True,
            },
        }
        obj = build_log_obj(**_base_kwargs(telem=telem))
        self.assertIn("arms_up", obj)
        au = obj["arms_up"]
        self.assertIs(au["raw"], True)
        self.assertIs(au["active"], True)
        self.assertEqual(au["twitch_count"], 2)
        self.assertIsNone(au["twitch_blocked_reason"])
        self.assertIsNone(au["twitch_cancel_reason"])
        self.assertIs(au["test_latched"], True)
        self.assertEqual(au["test_budget_left"], 2)
        self.assertEqual(au["test_expires_in_s"], 12.0)
        self.assertEqual(au["still_s"], 0.5)
        self.assertEqual(au["crop_y0"], 0.10)
        self.assertEqual(au["crop_y1"], 0.90)
        self.assertEqual(au["pose_ms"], 41.2)
        self.assertTrue(au["mp_pose_loaded"])

    def test_missing_keys_render_none(self):
        obj = build_log_obj(**_base_kwargs())
        self.assertIn("arms_up", obj)
        au = obj["arms_up"]
        for key in self._KEYS:
            self.assertIsNone(au.get(key), key)

    def test_partial_block_fills_missing_with_none(self):
        obj = build_log_obj(**_base_kwargs(telem={"arms_up": {"raw": False}}))
        au = obj["arms_up"]
        self.assertIs(au["raw"], False)
        self.assertIsNone(au["active"])
        self.assertIsNone(au["twitch_blocked_reason"])
        self.assertIsNone(au["pose_ms"])


class VisionStaleLogFieldsTests(unittest.TestCase):
    """2026-09-25 detection-stream freshness on the per-tick and slow lines."""

    def test_per_tick_copies_controller_and_oak_freshness(self):
        telem = {
            "vision_age_s": 0.25,
            "vision_stale": False,
            "follow_me_exit_reason": None,
        }
        oak = {
            "det_fresh_age_s": 0.25,
            "det_seq": 453,
            "det_seq_stuck_packets": 0,
            "vision_stale": False,
        }
        obj = build_log_obj(**_base_kwargs(telem=telem, oak_camera_health=oak))
        self.assertEqual(obj["vision_age_s"], 0.25)
        self.assertIs(obj["vision_stale"], False)
        self.assertIsNone(obj["follow_me_exit_reason"])
        self.assertEqual(obj["oak"]["det_fresh_age_s"], 0.25)
        self.assertEqual(obj["oak"]["det_seq"], 453)
        self.assertEqual(obj["oak"]["det_seq_stuck_packets"], 0)
        self.assertIs(obj["oak"]["vision_stale"], False)

    def test_per_tick_missing_keys_are_none(self):
        obj = build_log_obj(**_base_kwargs())
        self.assertIsNone(obj["vision_age_s"])
        self.assertIsNone(obj["vision_stale"])
        self.assertIsNone(obj["follow_me_exit_reason"])
        for key in (
            "det_fresh_age_s", "det_seq", "det_seq_stuck_packets", "vision_stale",
        ):
            self.assertIsNone(obj["oak"][key], key)

    def test_exit_reason_copied(self):
        obj = build_log_obj(**_base_kwargs(telem={
            "follow_me_exit_reason": "vision_stale",
            "vision_stale": True,
            "vision_age_s": None,
        }))
        self.assertEqual(obj["follow_me_exit_reason"], "vision_stale")
        self.assertIs(obj["vision_stale"], True)
        self.assertIsNone(obj["vision_age_s"])

    def test_slow_oak_copies_freshness_fields(self):
        oak = {
            "det_fresh_age_s": 1.8,
            "det_seq": 12,
            "det_seq_stuck_packets": 4,
            "vision_stale": True,
        }
        obj = build_slow_obj(
            now_ts=1.0, imu_pipeline=None, oak_camera_health=oak, chip_temp_c=None,
        )
        self.assertEqual(obj["oak"]["det_fresh_age_s"], 1.8)
        self.assertEqual(obj["oak"]["det_seq"], 12)
        self.assertEqual(obj["oak"]["det_seq_stuck_packets"], 4)
        self.assertIs(obj["oak"]["vision_stale"], True)
        # The full health dict is still passed through unchanged.
        self.assertIs(obj["oak_camera_health"]["vision_stale"], True)

    def test_slow_missing_oak_fields_are_none(self):
        obj = build_slow_obj(
            now_ts=1.0, imu_pipeline=None, oak_camera_health=None, chip_temp_c=None,
        )
        for key in (
            "det_fresh_age_s", "det_seq", "det_seq_stuck_packets", "vision_stale",
        ):
            self.assertIsNone(obj["oak"][key], key)




class AnimalLogTests(unittest.TestCase):
    """Animal detections, log only (2026-09-28): data for the planned slow zone."""

    class _Det:
        def __init__(self, label, name, conf=0.61, z=1.83, x=-0.214, tier="log", depth="ok",
                     bbox=(0.1234, 0.5, 0.2, 0.6)):
            self.label, self.label_name, self.confidence = label, name, conf
            self.z_m, self.x_m, self.bbox = z, x, bbox
            self.safety_tier, self.depth_status = tier, depth

    def test_keeps_only_the_listed_classes_and_rounds(self):
        from pi_app.app.log_gating import animal_log_entries
        dets = [self._Det(14, "bird"), self._Det(0, "person"), self._Det(16, "dog", tier="stop"),
                self._Det(56, "chair")]
        got = animal_log_entries(dets, (14, 15, 16, 17, 18, 19))
        self.assertEqual([e["label"] for e in got], ["bird", "dog"])
        self.assertEqual(got[0], {"label": "bird", "conf": 0.61, "z_m": 1.83, "x_m": -0.21,
                                  "bbox": [0.123, 0.5, 0.2, 0.6], "tier": "log", "depth_status": "ok"})
        self.assertEqual(got[1]["tier"], "stop")

    def test_nothing_matching_is_none(self):
        from pi_app.app.log_gating import animal_log_entries
        self.assertIsNone(animal_log_entries([self._Det(0, "person")], (14,)))
        self.assertIsNone(animal_log_entries([], (14,)))
        self.assertIsNone(animal_log_entries([self._Det(14, "bird")], ()))

    def test_per_tick_object_carries_the_field(self):
        entries = [{"label": "bird", "conf": 0.5, "z_m": 2.0, "x_m": 0.1, "bbox": [0, 0, 1, 1],
                    "tier": "log", "depth_status": "ok"}]
        self.assertEqual(build_log_obj(**_base_kwargs(oak_animals=entries))["animals"], entries)
        self.assertIsNone(build_log_obj(**_base_kwargs())["animals"])
        import json
        json.dumps(build_log_obj(**_base_kwargs(oak_animals=entries)))

    def test_default_classes(self):
        from config import OakDetectionConfig
        self.assertEqual(OakDetectionConfig().log_animal_class_ids, (14, 15, 16, 17, 18, 19))


class BuildLogObjPumpBlockTests(unittest.TestCase):
    _KEYS = (
        "enabled", "state", "accepted", "reject_reason",
        "w_m", "c_m", "rest_w", "ratio",
        "out", "out_run", "peaks",
        "start_event", "stop_event", "stop_reason",
        "active_s", "track_id", "would_start_count",
        "src", "vision_live", "error",
    )

    def test_block_present_with_values(self):
        telem = {
            "pump": {
                "state": "active", "accepted": True, "reject_reason": None,
                "w_m": 1.6, "c_m": 0.01, "rest_w": 0.52, "ratio": 3.08,
                "out": True, "out_run": 4, "peaks": 2,
                "start_event": True, "stop_event": False, "stop_reason": None,
                "active_s": 0.4, "track_id": 7, "would_start_count": 1,
                "src": "target",
            },
        }
        obj = build_log_obj(**_base_kwargs(telem=telem))
        self.assertIn("pump", obj)
        pump = obj["pump"]
        self.assertEqual(pump["state"], "active")
        self.assertIs(pump["accepted"], True)
        self.assertIs(pump["start_event"], True)
        self.assertEqual(pump["peaks"], 2)
        self.assertEqual(pump["track_id"], 7)
        self.assertEqual(pump["src"], "target")
        self.assertEqual(pump["ratio"], 3.08)
        self.assertIsNone(pump["enabled"])
        self.assertIsNone(pump["error"])

    def test_missing_keys_render_none(self):
        obj = build_log_obj(**_base_kwargs())
        self.assertIn("pump", obj)
        pump = obj["pump"]
        for key in self._KEYS:
            self.assertIsNone(pump.get(key), key)

    def test_disabled_and_partial_fill_missing_with_none(self):
        obj = build_log_obj(**_base_kwargs(telem={"pump": {"enabled": False}}))
        pump = obj["pump"]
        self.assertIs(pump["enabled"], False)
        self.assertIsNone(pump["state"])
        self.assertIsNone(pump["src"])
        self.assertIsNone(pump["would_start_count"])


if __name__ == "__main__":
    unittest.main()
