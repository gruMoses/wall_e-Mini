"""Tests for pi_app/app/host_health.py (Pi health on the 1 Hz slow line)."""

import os
import tempfile
import unittest

from pi_app.app.host_health import HostHealthSampler, find_undervolt_alarm_path
from pi_app.app.log_gating import build_slow_obj


def _write(path, text):
    with open(path, "w") as fh:
        fh.write(text)


class HostHealthSamplerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.thermal = os.path.join(d, "temp")
        self.loadavg = os.path.join(d, "loadavg")
        self.stat = os.path.join(d, "stat")
        self.hwmon = os.path.join(d, "hwmon0")
        os.mkdir(self.hwmon)
        _write(self.thermal, "49650\n")
        _write(self.loadavg, "0.72 0.76 0.74 1/305 1945908\n")
        # user nice system idle iowait irq softirq steal
        _write(self.stat, "cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 2 3 4\n")
        _write(os.path.join(self.hwmon, "name"), "rpi_volt\n")
        _write(os.path.join(self.hwmon, "in0_lcrit_alarm"), "0\n")

    def tearDown(self):
        self.tmp.cleanup()

    def _sampler(self):
        return HostHealthSampler(
            thermal_path=self.thermal, loadavg_path=self.loadavg,
            stat_path=self.stat, hwmon_glob=os.path.join(self.tmp.name, "hwmon*"),
        )

    def test_first_sample_has_no_busy_share(self):
        s = self._sampler().sample()
        self.assertEqual(s["cpu_temp_c"], 49.6)
        self.assertEqual(s["load1"], 0.72)
        self.assertIsNone(s["cpu_busy_pct"])  # needs two samples
        self.assertIs(s["undervolt_alarm"], False)

    def test_busy_share_from_stat_delta(self):
        h = self._sampler()
        h.sample()
        # +300 busy (user 200, system 100), +100 idle, +0 iowait: 75 % busy
        _write(self.stat, "cpu  300 0 200 800 100 0 0 0 0 0\n")
        self.assertEqual(h.sample()["cpu_busy_pct"], 75.0)

    def test_undervolt_alarm_set(self):
        _write(os.path.join(self.hwmon, "in0_lcrit_alarm"), "1\n")
        self.assertIs(self._sampler().sample()["undervolt_alarm"], True)

    def test_missing_files_give_none_not_raise(self):
        h = HostHealthSampler(
            thermal_path="/nonexistent/t", loadavg_path="/nonexistent/l",
            stat_path="/nonexistent/s", hwmon_glob="/nonexistent/hwmon*",
        )
        self.assertEqual(
            h.sample(),
            {"cpu_temp_c": None, "load1": None, "cpu_busy_pct": None, "undervolt_alarm": None},
        )

    def test_garbage_gives_none(self):
        _write(self.thermal, "hot\n")
        _write(self.loadavg, "\n")
        _write(self.stat, "intr 1 2 3\n")
        s = self._sampler().sample()
        self.assertIsNone(s["cpu_temp_c"])
        self.assertIsNone(s["load1"])
        self.assertIsNone(s["cpu_busy_pct"])

    def test_undervolt_path_only_from_rpi_volt(self):
        _write(os.path.join(self.hwmon, "name"), "cpu_thermal\n")
        self.assertIsNone(find_undervolt_alarm_path(os.path.join(self.tmp.name, "hwmon*")))


class SlowLineHostBlockTests(unittest.TestCase):
    def test_host_block_carried(self):
        host = {"cpu_temp_c": 50.1, "load1": 0.7, "cpu_busy_pct": 12.0, "undervolt_alarm": False}
        obj = build_slow_obj(
            now_ts=1.0, imu_pipeline=None, oak_camera_health=None, chip_temp_c=None,
            host_health=host,
        )
        self.assertEqual(obj["host"], host)

    def test_host_block_defaults_to_none(self):
        obj = build_slow_obj(now_ts=1.0, imu_pipeline=None, oak_camera_health=None, chip_temp_c=None)
        self.assertIsNone(obj["host"])


if __name__ == "__main__":
    unittest.main()
