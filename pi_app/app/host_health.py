"""Pi host health for the 1 Hz slow log line (2026-12-17).

Why: the camera stream faults (`docs/oak_disconnect_root_cause.md`) can not
be tested against host load or heat, because the run logs carry the OAK chip
temperature but nothing about the Pi. This reads four small kernel files once
a second, from the control loop's slow-line block:

- ``cpu_temp_c``: /sys/class/thermal/thermal_zone0/temp
- ``load1``: first field of /proc/loadavg
- ``cpu_busy_pct``: all-core busy share since the last sample, /proc/stat
- ``undervolt_alarm``: the Pi 5 under-voltage alarm,
  /sys/class/hwmon/hwmon*/in0_lcrit_alarm of the ``rpi_volt`` device

It never touches the camera or USB. Each read is a few tens of microseconds;
any failure gives None for that field and never raises.
"""

from __future__ import annotations

import glob
import os
from typing import Optional

THERMAL_PATH = "/sys/class/thermal/thermal_zone0/temp"
LOADAVG_PATH = "/proc/loadavg"
STAT_PATH = "/proc/stat"
HWMON_GLOB = "/sys/class/hwmon/hwmon*"


def _read_first_line(path: str) -> Optional[str]:
    try:
        with open(path, "r") as fh:
            return fh.readline().strip()
    except OSError:
        return None


def find_undervolt_alarm_path(hwmon_glob: str = HWMON_GLOB) -> Optional[str]:
    """Return the in0_lcrit_alarm path of the ``rpi_volt`` hwmon, or None."""
    for d in sorted(glob.glob(hwmon_glob)):
        if _read_first_line(os.path.join(d, "name")) == "rpi_volt":
            p = os.path.join(d, "in0_lcrit_alarm")
            if os.path.exists(p):
                return p
    return None


class HostHealthSampler:
    """Cheap per-second Pi health sample. Not thread-safe; one caller."""

    def __init__(
        self,
        thermal_path: str = THERMAL_PATH,
        loadavg_path: str = LOADAVG_PATH,
        stat_path: str = STAT_PATH,
        undervolt_path: Optional[str] = None,
        hwmon_glob: str = HWMON_GLOB,
    ) -> None:
        self._thermal_path = thermal_path
        self._loadavg_path = loadavg_path
        self._stat_path = stat_path
        self._undervolt_path = (
            undervolt_path if undervolt_path is not None
            else find_undervolt_alarm_path(hwmon_glob)
        )
        self._prev_cpu = None  # (busy, total) jiffies at the last sample

    def _cpu_temp_c(self) -> Optional[float]:
        s = _read_first_line(self._thermal_path)
        try:
            return round(int(s) / 1000.0, 1) if s else None
        except ValueError:
            return None

    def _load1(self) -> Optional[float]:
        s = _read_first_line(self._loadavg_path)
        try:
            return float(s.split()[0]) if s else None
        except (ValueError, IndexError):
            return None

    def _cpu_busy_pct(self) -> Optional[float]:
        s = _read_first_line(self._stat_path)
        if not s or not s.startswith("cpu "):
            return None
        try:
            vals = [int(v) for v in s.split()[1:]]
        except ValueError:
            return None
        if len(vals) < 4:
            return None
        # idle + iowait count as not busy; guest fields are already in user.
        idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
        total = sum(vals[:8])
        busy = total - idle
        prev, self._prev_cpu = self._prev_cpu, (busy, total)
        if prev is None or total <= prev[1]:
            return None
        return round(100.0 * (busy - prev[0]) / (total - prev[1]), 1)

    def _undervolt_alarm(self) -> Optional[bool]:
        if not self._undervolt_path:
            return None
        s = _read_first_line(self._undervolt_path)
        if s in ("0", "1"):
            return s == "1"
        return None

    def sample(self) -> dict:
        out = {}
        for key, fn in (
            ("cpu_temp_c", self._cpu_temp_c),
            ("load1", self._load1),
            ("cpu_busy_pct", self._cpu_busy_pct),
            ("undervolt_alarm", self._undervolt_alarm),
        ):
            try:
                out[key] = fn()
            except Exception:
                out[key] = None
        return out
