"""
Live web viewer for OAK-D Lite camera feeds and recordings.

Serves a dashboard at http://<pi-ip>:8080 with:
  - Live annotated RGB camera feed (MJPEG stream)
  - Live colorized depth map (MJPEG stream)
  - Real-time telemetry (Server-Sent Events)
  - Recordings browser with download links for MCAP and MP4 files

Runs on a background daemon thread — does not block the main control loop.
"""

from __future__ import annotations

import inspect
import json
import logging
import math
import re
import threading
import time
from pathlib import Path
from copy import deepcopy

logger = logging.getLogger(__name__)

try:
    from flask import Flask, Response, send_from_directory, abort, request
except ImportError:
    Flask = None  # type: ignore[assignment,misc]

import os
import sys
sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import OakWebViewerConfig
from pi_app.control.route_mission import (
    RouteMission,
    RouteMissionInput,
    RouteMissionRequest,
    RouteMissionState,
)
from pi_app.control.route_schema import (
    BRIDGE_CROSS,
    DRIVE_RTK,
    ENTER_INDOOR,
    EXIT_INDOOR,
    GATE_PASS,
    LOCK_RUN,
    RouteSchemaError,
    parse_route_v2,
)
from pi_app.web.peer_guard import local_peer_required

# Saved route_v2 files. Same directory the legacy waypoint page uses.
_ROUTE_DIR = Path(__file__).resolve().parents[2] / "data" / "routes"
_CHARGER_LEAD_CONFIRM = "charger_lead_unplugged_confirmed"
_EARTH_RADIUS_M = 6_371_000.0
# OakRecorder session folder names (oak_recorder.SESSION_NAME_RE).
_REC_SESSION_RE = re.compile(r"^\d{8}_\d{6}(_\d+)?$")


# ---------------------------------------------------------------------------
# UPS status bridge (read side)
# ---------------------------------------------------------------------------
#
# The Geekworm X1202 power board is watched by a *separate* root process
# (bin/walle_power.py, walle-power.service) that has the I2C bus; WALL-E's
# control loop never touches it. The watcher atomically publishes a small
# JSON snapshot (schema "walle-power/1") to POWER_STATUS_FILE; this reader
# lets the /debug board show live power state without giving the web app any
# hardware access (docs/x1202_power_watcher_design.md, section 6). Its age is
# CLOCK_BOOTTIME - hb_mono (the loop heartbeat), valid only when the file's
# boot_id is this boot's. The old UPS HAT (B) watcher (walle-ups) is retired.

UPS_STATUS_MAX_AGE_S = 10.0
POWER_STATUS_FILE = "/run/walle-power/status.json"
_BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"


def _read_boottime() -> float:
    clock = getattr(time, "CLOCK_BOOTTIME", None)
    return time.clock_gettime(clock) if clock is not None else time.monotonic()


def _read_boot_id() -> str | None:
    try:
        with open(_BOOT_ID_PATH, "r") as f:
            return f.read().strip() or None
    except OSError:
        return None


def _json_number(v) -> float | None:
    """A finite JSON number >= 0 as float, else None (bool, string,
    negative, NaN, inf, an int too large for a float). Never raises."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    try:
        v = float(v)
    except (OverflowError, ValueError):
        return None
    return v if math.isfinite(v) and v >= 0 else None


def _read_power_status(raw: str, max_age_s: float, now_boot: float,
                       boot_id: str | None) -> dict:
    """Map a walle-power/1 file onto the dict the /debug page reads."""
    try:
        data = json.loads(raw)
    except Exception:  # bad JSON, RecursionError on deep nesting, ...
        data = None
    if not isinstance(data, dict):
        return {"available": False, "stale": True, "age_s": None,
                "reason": "corrupt", "source": "walle-power"}
    file_boot = data.get("boot_id")
    boot_ok = (boot_id is not None and isinstance(file_boot, str)
               and file_boot.strip() == boot_id)
    hb_age = bus_age = None
    if boot_ok:
        hb = _json_number(data.get("hb_mono"))
        bus = _json_number(data.get("bus_ok_mono"))
        hb_age = None if hb is None else max(0.0, now_boot - hb)
        bus_age = None if bus is None else max(0.0, now_boot - bus)
    stale = (not boot_ok) or hb_age is None or hb_age > max_age_s
    faults = data.get("faults")
    faults = [str(f) for f in faults] if isinstance(faults, list) else []
    input_good = data.get("input_good")
    return {
        "available": True,
        "stale": bool(stale),
        "source": "walle-power",
        "schema": data.get("schema"),
        "boot_ok": bool(boot_ok),
        "reason": None if boot_ok else "other_boot",
        # Age of the loop heartbeat; bus_ok_age_s is the last good I2C read.
        "age_s": round(hb_age, 2) if hb_age is not None else None,
        "bus_ok_age_s": round(bus_age, 2) if bus_age is not None else None,
        "ts": data.get("bus_ok_ts"),
        "input_good": input_good if isinstance(input_good, bool) else None,
        # Keys the page reads for the input pill and the battery cell.
        "input": ("present" if input_good is True
                  else "absent" if input_good is False else "unknown"),
        "batt_v": data.get("vcell_v"),
        "vcell_v": data.get("vcell_v"),
        "ext5v_v": data.get("ext5v_v"),
        "low_s": data.get("low_s"),
        "charge": data.get("charge"),
        "hold": data.get("hold"),
        "state": data.get("state"),
        "halt_reason": data.get("halt_reason"),
        "faults": faults,
        "last_error": data.get("last_error"),
    }


def read_ups_status(power_path: str | None = None,
                    max_age_s: float = UPS_STATUS_MAX_AGE_S,
                    now_boot: float | None = None,
                    boot_id: str | None = None) -> dict:
    """Read the walle-power watcher's status file at ``power_path``.
    ``power_path`` defaults to POWER_STATUS_FILE; ``now_boot`` and
    ``boot_id`` default to this machine's CLOCK_BOOTTIME and boot id.

    Always returns a dict with at least ``available`` and ``stale`` bools. A
    missing file, an unreadable path, corrupt or undecodable JSON, or a
    non-dict payload all yield ``{"available": False, ...}`` instead of
    raising, so the /api/ups route can never 500 on a bad or absent file.
    """
    if power_path is None:
        power_path = POWER_STATUS_FILE  # looked up per call
    try:
        with open(power_path, "r") as f:
            power_raw = f.read()
    except (FileNotFoundError, NotADirectoryError):
        return {"available": False, "stale": True, "age_s": None,
                "reason": "missing", "source": "walle-power"}
    except OSError:
        return {"available": False, "stale": True, "age_s": None,
                "reason": "unreadable", "source": "walle-power"}
    except ValueError:  # undecodable bytes
        return {"available": False, "stale": True, "age_s": None,
                "reason": "corrupt", "source": "walle-power"}
    try:
        return _read_power_status(
            power_raw, max_age_s,
            _read_boottime() if now_boot is None else now_boot,
            _read_boot_id() if boot_id is None else boot_id,
        )
    except Exception:  # never let a status file 500 the route
        return {"available": False, "stale": True, "age_s": None,
                "reason": "corrupt", "source": "walle-power"}


# ---------------------------------------------------------------------------
# Pi CPU temperature (sysfs) — debug board only, never on the safety path
# ---------------------------------------------------------------------------

_PI_CPU_THERMAL_PATH = "/sys/class/thermal/thermal_zone0/temp"
_pi_cpu_temp_cache: tuple[float, float | None] | None = None  # (mono_ts, °C|None)
_PI_CPU_TEMP_CACHE_S = 1.0


def read_pi_cpu_temp_c(now: float | None = None,
                       path: str = _PI_CPU_THERMAL_PATH) -> float | None:
    """Read Raspberry Pi SoC temperature from thermal_zone0 (°C).

    Cached for ``_PI_CPU_TEMP_CACHE_S`` so a 4 Hz SSE client does not thrash
    sysfs. Returns None on any OS/parse error (desktop dev machines, missing
    thermal zone). Pure diagnostic — never used for control decisions.
    """
    global _pi_cpu_temp_cache
    mono = time.monotonic() if now is None else now
    if _pi_cpu_temp_cache is not None:
        cached_ts, cached_val = _pi_cpu_temp_cache
        if (mono - cached_ts) < _PI_CPU_TEMP_CACHE_S:
            return cached_val
    val: float | None = None
    try:
        with open(path, "r") as f:
            raw = f.read().strip()
        milli = int(raw)
        # thermal_zone reports millidegrees C on Linux; reject nonsense.
        # Typical Pi idle ~40–55 °C; 125 °C is the SoC hard limit band.
        c = milli / 1000.0
        if -40.0 <= c <= 125.0:
            val = round(c, 1)
        # else: leave val None (out-of-range / garbage sysfs)
    except (OSError, ValueError, TypeError):
        val = None
    _pi_cpu_temp_cache = (mono, val)
    return val


# ---------------------------------------------------------------------------
# Dashboard HTML (self-contained, no external dependencies)
# ---------------------------------------------------------------------------

_DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="manifest" href="/drive/manifest.json">
<meta name="theme-color" content="#080a0f">
<title>WALL-E Mini — OAK-D Viewer</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
         background: #0f1117; color: #e0e0e0; }
  header { background: #1a1d27; padding: 12px 24px; display: flex;
           align-items: center; justify-content: space-between; border-bottom: 1px solid #2a2d37; }
  header h1 { font-size: 18px; font-weight: 600; color: #fff; }
  header .nav-link { color: #7aa2f7; text-decoration: none; font-size: 13px; font-weight: 500; }
  header .nav-link:hover { text-decoration: underline; }
  .hdr-right { display: flex; align-items: center; gap: 14px; }
  .rec-badge { padding: 3px 10px; border-radius: 12px; font-size: 12px; font-weight: 600;
               text-transform: uppercase; letter-spacing: 0.5px; }
  .rec-idle { background: #2a2d37; color: #888; }
  .rec-recording { background: #e63946; color: #fff; animation: pulse 1.2s infinite; }
  .rec-lingering { background: #e6a239; color: #111; }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.6; } }
  .container { max-width: 1200px; margin: 0 auto; padding: 16px; }
  .streams { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-bottom: 16px; }
  .stream-card { background: #1a1d27; border-radius: 8px; overflow: hidden; }
  .stream-card h2 { font-size: 13px; padding: 8px 12px; background: #22252f;
                     color: #aaa; font-weight: 500; text-transform: uppercase; letter-spacing: 0.5px; }
  .stream-card img { width: 100%; display: block; background: #111; aspect-ratio: 640/352; }
  .stream-card .stream-status { font-size: 10px; padding: 2px 8px; color: #555; text-align: right; }
  .telemetry { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
               gap: 8px; margin-bottom: 16px; }
  .telem-card { background: #1a1d27; border-radius: 8px; padding: 12px; }
  .telem-card .label { font-size: 11px; color: #888; text-transform: uppercase;
                        letter-spacing: 0.5px; margin-bottom: 4px; }
  .telem-card .value { font-size: 22px; font-weight: 600; font-variant-numeric: tabular-nums; }
  .telem-card .value.green { color: #4ecdc4; }
  .telem-card .value.red { color: #e63946; }
  .telem-card .value.yellow { color: #e6a239; }
  .telem-card .value.blue { color: #4a9eff; }
  .rtk-panel { background: #1a1d27; border-radius: 8px; padding: 12px; margin-bottom: 16px; }
  .rtk-panel h2 { font-size: 13px; color: #bbb; margin-bottom: 10px; letter-spacing: 0.5px; text-transform: uppercase; }
  .rtk-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 8px; }
  .rtk-card { background: #161923; border: 1px solid #22252f; border-radius: 8px; padding: 10px; }
  .rtk-card .label { font-size: 11px; color: #7f8798; text-transform: uppercase; letter-spacing: 0.4px; margin-bottom: 4px; }
  .rtk-card .value { font-size: 20px; font-weight: 600; font-variant-numeric: tabular-nums; }
  .rtk-card .value.small { font-size: 15px; font-weight: 500; }
  .rtk-note { margin-top: 8px; font-size: 12px; color: #7f8798; }
  .recordings { background: #1a1d27; border-radius: 8px; padding: 16px; }
  .recordings h2 { font-size: 14px; margin-bottom: 12px; color: #ccc; }
  .teleop { background: #1a1d27; border-radius: 8px; padding: 14px; margin-bottom: 16px; }
  .teleop h2 { font-size: 14px; margin-bottom: 10px; color: #ccc; }
  .teleop-hint { margin-top: 8px; font-size: 11px; color: #666; }
  .teleop-hint a { color: #4a9eff; }
  .rec-list { list-style: none; }
  .rec-list li { padding: 8px 0; border-bottom: 1px solid #22252f; display: flex;
                 align-items: center; justify-content: space-between; }
  .rec-list li:last-child { border-bottom: none; }
  .rec-list .session-name { font-family: monospace; font-size: 13px; color: #aaa; }
  .rec-list .links a { color: #4a9eff; text-decoration: none; font-size: 13px;
                        margin-left: 12px; }
  .rec-list .links a:hover { text-decoration: underline; }
  .empty { color: #555; font-size: 13px; font-style: italic; }
  .follow-btn { padding: 10px 24px; border: none; border-radius: 6px; font-size: 15px;
                 font-weight: 700; cursor: pointer; letter-spacing: 0.5px; transition: all 0.2s; }
  .follow-btn.activate { background: #4ecdc4; color: #111; }
  .follow-btn.activate:hover { background: #3dbdb4; }
  .follow-btn.deactivate { background: #e63946; color: #fff; }
  .follow-btn.deactivate:hover { background: #d32836; }
  .follow-btn:disabled { background: #333; color: #666; cursor: not-allowed; }
  .charger-btns { display: flex; gap: 8px; flex-wrap: wrap; margin: 6px 0 10px; }
  .charger-btn { padding: 10px 16px; border: 1px solid #444; border-radius: 6px; background: #1d2130;
                 color: #cfd3dc; font-weight: 700; font-size: 14px; cursor: pointer; }
  .charger-btn.active { background: #4ecdc4; color: #111; border-color: #4ecdc4; }
  .charger-btn:disabled { opacity: 0.5; cursor: not-allowed; }
  .charger-line { font-size: 14px; color: #cfd3dc; margin: 4px 0 6px; }
  .charger-alert { padding: 6px 10px; border-radius: 6px; margin: 4px 0; font-size: 13px; }
  .charger-alert.fault { background: #3d1a1f; color: #ff6b74; font-weight: 700; }
  .charger-alert.warning { background: #3a2f15; color: #f0b344; }
  .charger-alert.notice { background: #14263d; color: #6bb6ff; }
  .charger-btn.charger-clear { background: #e63946; color: #fff; border-color: #e63946; margin: 4px 0 8px; }
  .follow-btn-row { display: flex; align-items: center; gap: 12px; margin-bottom: 12px; }
  .follow-btn-hint { font-size: 11px; color: #555; }
  .tracking-panel { background: #1a1d27; border-radius: 8px; padding: 16px; margin-bottom: 16px;
                     border: 2px solid #2a2d37; transition: border-color 0.3s; }
  .tracking-panel.tracking-locked { border-color: #4ecdc4; }
  .tracking-panel.tracking-follow { border-color: #e6a239; animation: pulse 1.2s infinite; }
  .tracking-panel.tracking-off { border-color: #2a2d37; }
  .tracking-header { display: flex; align-items: center; gap: 10px; margin-bottom: 12px; }
  .tracking-dot { width: 14px; height: 14px; border-radius: 50%; flex-shrink: 0;
                   background: #555; transition: background 0.3s; }
  .tracking-locked .tracking-dot { background: #4ecdc4; box-shadow: 0 0 8px #4ecdc4; }
  .tracking-follow .tracking-dot { background: #e6a239; box-shadow: 0 0 8px #e6a239; }
  .tracking-label { font-size: 14px; font-weight: 600; letter-spacing: 0.5px; color: #aaa; }
  .tracking-locked .tracking-label { color: #4ecdc4; }
  .tracking-follow .tracking-label { color: #e6a239; }
  .tracking-details { display: flex; gap: 16px; align-items: flex-start; }
  .tracking-radar { background: #111; border-radius: 6px; padding: 4px; }
  .tracking-radar canvas { display: block; }
  .tracking-stats { font-size: 13px; color: #aaa; line-height: 1.8; font-variant-numeric: tabular-nums; }
  .tracking-stats .stat-val { color: #e0e0e0; font-weight: 600; }
  /* ── Follow-Me Status Panel ─────────────────────────────────────── */
  .fm-panel { background: #1a1d27; border-radius: 8px; padding: 16px; margin-bottom: 16px; }
  .fm-panel h2 { font-size: 14px; color: #ccc; margin-bottom: 12px; display: flex;
                  align-items: center; gap: 10px; }
  .fm-badge { display: inline-block; padding: 4px 14px; border-radius: 12px; font-size: 12px;
              font-weight: 700; text-transform: uppercase; letter-spacing: 0.5px;
              background: #2a2d37; color: #888; transition: all 0.3s; }
  .fm-badge-green { background: #4ecdc4; color: #111; }
  .fm-badge-blue { background: #4a9eff; color: #fff; }
  .fm-badge-orange { background: #e6a239; color: #111; }
  .fm-badge-yellow { background: #f0e68c; color: #111; }
  .fm-badge-red { background: #e63946; color: #fff; }
  .fm-body { display: grid; grid-template-columns: 258px 1fr; gap: 16px; margin-top: 12px; }
  .fm-trail-wrap { background: #1a1a2e; border-radius: 6px; padding: 4px; }
  .fm-trail-wrap canvas { display: block; }
  .fm-section { margin-bottom: 8px; }
  .fm-section-title { font-size: 11px; color: #666; text-transform: uppercase;
                      letter-spacing: 0.5px; margin-bottom: 4px; }
  .fm-trail-health { font-size: 13px; color: #aaa; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .fm-trouble-grid { display: grid; grid-template-columns: auto 1fr; gap: 2px 12px; font-size: 13px;
                     font-variant-numeric: tabular-nums; }
  .fm-tl { color: #888; }
  .fm-tv { color: #e0e0e0; font-weight: 600; }
  .fm-target-info { font-size: 13px; color: #aaa; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .fm-confirmation { padding: 12px 16px; border-radius: 6px; font-size: 15px; font-weight: 600;
                     text-align: center; margin-top: 12px; background: transparent; transition: all 0.3s; }
  .fm-reset-btn { background: none; border: 1px solid #444; color: #888; font-size: 10px;
                  padding: 1px 6px; border-radius: 4px; cursor: pointer; margin-left: 6px; }
  .fm-reset-btn:hover { border-color: #888; color: #ccc; }
  @media (max-width: 700px) { .streams { grid-template-columns: 1fr; }
    .tracking-details { flex-direction: column; }
    .fm-body { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<header>
  <h1>WALL-E Mini — OAK-D Live</h1>
  <div class="hdr-right">
    <a href="/drive" class="nav-link">Drive</a>
    <a href="/map" class="nav-link">Map</a>
    <a href="/navigate" class="nav-link">Navigate</a>
    <a href="/calibrate" class="nav-link">Calibrate</a>
    <a href="/debug" class="nav-link">Debug</a>
    <a href="/reports" class="nav-link">Reports</a>
    <a href="/record" class="nav-link">Record</a>
    <a href="/teach" class="nav-link">Teach</a>
    <a href="/routes" class="nav-link">Routes</a>
    <span id="rec-badge" class="rec-badge rec-idle">IDLE</span>
  </div>
</header>
<div class="container">
  <div class="streams">
    <div class="stream-card">
      <h2>RGB Camera (annotated)</h2>
      <img id="rgb-stream" src="/stream/rgb" alt="RGB stream">
      <div class="stream-status" id="rgb-status"></div>
    </div>
    <div class="stream-card">
      <h2>Depth Map (colorized)</h2>
      <img id="depth-stream" src="/stream/depth" alt="Depth stream">
      <div class="stream-status" id="depth-status"></div>
    </div>
  </div>
  <div class="teleop">
    <h2>Web Remote Drive (Manual Mode)</h2>
    <div class="teleop-hint">
      Manual drive moved to the fail-safe session at <a href="/drive">/drive</a>
      (deadman watchdog, single-driver lock, e-stop, speed caps). The old
      unauthenticated W/A/S/D controls here have been retired.
    </div>
  </div>
  <div class="telemetry">
    <div class="telem-card">
      <div class="label">Mode</div>
      <div class="value blue" id="t-mode">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Obstacle Distance</div>
      <div class="value green" id="t-dist">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Throttle Scale</div>
      <div class="value" id="t-scale">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Motor L / R</div>
      <div class="value" id="t-motors">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Persons Detected</div>
      <div class="value blue" id="t-persons">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Armed</div>
      <div class="value" id="t-armed">—</div>
    </div>
    <div class="telem-card">
      <div class="label">GPS Fix</div>
      <div class="value" id="t-gps-fix">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Satellites</div>
      <div class="value blue" id="t-gps-sats">—</div>
    </div>
    <div class="telem-card">
      <div class="label">HDOP</div>
      <div class="value" id="t-gps-hdop">—</div>
    </div>
    <div class="telem-card">
      <div class="label">GPS Position</div>
      <div class="value" id="t-gps-pos" style="font-size:14px;">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Heading</div>
      <div class="value" id="t-imu-heading">—</div>
    </div>
    <div class="telem-card">
      <div class="label">LoRa Link</div>
      <div class="value" id="t-lora-link">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Camera Pipeline</div>
      <div class="value" id="t-cam-pipeline">—</div>
    </div>
    <div class="telem-card">
      <div class="label">RGB Age</div>
      <div class="value" id="t-cam-rgb-age">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Depth Age</div>
      <div class="value" id="t-cam-depth-age">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Battery SOC</div>
      <div class="value" id="t-bms-soc">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Battery V / A</div>
      <div class="value" id="t-bms-va">—</div>
    </div>
    <div class="telem-card">
      <div class="label">BMS Status</div>
      <div class="value" id="t-bms-status">—</div>
    </div>
    <div class="telem-card">
      <div class="label">Cell Delta</div>
      <div class="value" id="t-bms-delta">—</div>
    </div>
  </div>
  <div class="rtk-panel">
    <h2>RTK Diagnostics</h2>
    <div class="rtk-grid">
      <div class="rtk-card">
        <div class="label">RTK State</div>
        <div class="value" id="t-rtk-state">—</div>
      </div>
      <div class="rtk-card">
        <div class="label">Correction Age</div>
        <div class="value" id="t-rtk-corr-age">—</div>
      </div>
      <div class="rtk-card">
        <div class="label">Base Station</div>
        <div class="value small" id="t-rtk-base">—</div>
      </div>
      <div class="rtk-card">
        <div class="label">Float Duration</div>
        <div class="value" id="t-rtk-float-age">—</div>
      </div>
      <div class="rtk-card">
        <div class="label">Fix Duration</div>
        <div class="value" id="t-rtk-fix-age">—</div>
      </div>
      <div class="rtk-card">
        <div class="label">Quality Hint</div>
        <div class="value small" id="t-rtk-quality">—</div>
      </div>
    </div>
    <div class="rtk-note" id="t-rtk-note">Looking for stable corrections...</div>
  </div>
  <div id="netting-panel" class="fm-panel">
    <h2>Netting Mute <span id="netting-badge" class="fm-badge">off</span></h2>
    <button id="netting-btn" class="follow-btn activate" onclick="toggleNetting()">NETTING LOADED: MUTE CORRIDOR</button>
    <div id="netting-hint" class="fm-target-info">Tap with the netting already over the lens, armed, in MANUAL. Ignores the depth corridor while the mesh stays on the lens (reading under 0.55 m). Drops by itself the moment the corridor sees past it, on a person, dog, cat or livestock (not birds), on disarm, on leaving MANUAL, or after 15 min; tap again after any drop. The 0.8 m person/animal stop stays on.</div>
  </div>
  <div id="gate-panel" class="fm-panel">
    <h2>Gate Pass <span id="gate-badge" class="fm-badge">IDLE</span></h2>
    <div class="charger-line" id="gate-line">&hellip;</div>
    <div class="charger-line" id="gate-why" style="font-weight:bold;color:#d68910"></div>
    <div class="charger-btns">
      <button type="button" class="charger-btn" id="gate-btn-watch" onclick="gatePost('/api/gate_pass/watch', {})">WATCH GATE</button>
      <button type="button" class="charger-btn" id="gate-btn-open" onclick="gatePost('/api/gate_pass/confirm_open', {step: 'already_open'})">ALREADY OPEN</button>
      <button type="button" class="charger-btn" id="gate-btn-nowire" onclick="gateNoWire()">ALREADY OPEN, NO WIRE ABOVE</button>
      <button type="button" class="charger-btn" id="gate-btn-go" disabled onclick="gatePost('/api/gate_pass/confirm_open', {step: 'go'})">ALREADY OPEN: GO</button>
    </div>
    <button type="button" class="charger-btn charger-clear" id="gate-btn-cancel" onclick="gatePost('/api/gate_pass/cancel', {})">STOP / CANCEL</button>
    <div id="gate-hint" class="fm-target-info">Park 2-4 m in front of the gate, armed, sticks still, and stand BEHIND the robot. WATCH GATE waits for the gate to be seen closed, then open and clear, then drives through at a creep and stops on the far side in MANUAL. ALREADY OPEN then GO (enabled only when the gap reads OPEN) for a gate that is open now. Any stick, the E-STOP or STOP / CANCEL ends it.</div>
  </div>
  <div id="charger-panel" class="fm-panel">
    <h2>Charger Plug <span id="charger-badge" class="fm-badge">&mdash;</span></h2>
    <div class="charger-line" id="charger-line">&hellip;</div>
    <div class="charger-btns">
      <button type="button" class="charger-btn" id="c-btn-hold" onclick="setChargerMode('hold')">HOLD 50 %</button>
      <button type="button" class="charger-btn" id="c-btn-full" onclick="setChargerMode('full')">CHARGE FULL</button>
      <button type="button" class="charger-btn" id="c-btn-on" onclick="setChargerMode('on')">PLUG ON</button>
      <button type="button" class="charger-btn" id="c-btn-off" onclick="setChargerMode('off')">PLUG OFF</button>
    </div>
    <div id="charger-alerts"></div>
    <button type="button" class="charger-btn charger-clear" id="c-btn-clear" style="display:none" onclick="clearChargerFault()">CLEAR FAULT</button>
    <div id="charger-hint" class="fm-target-info">Hold keeps the main pack near 50 % by rested cell voltage (the BMS percentage drifts). Charge Full fills it once, balances the cells, and returns to Hold after the next drive. A fault holds the plug off until you clear it.</div>
  </div>
  <div id="fm-panel" class="fm-panel">
    <h2>Follow-Me Status <span id="fm-mode-badge" class="fm-badge">&mdash;</span></h2>
    <div class="fm-section">
      <div class="fm-section-title">Trail Health</div>
      <div id="fm-trail-health" class="fm-trail-health">&mdash;</div>
    </div>
    <div class="fm-body">
      <div class="fm-trail-wrap">
        <canvas id="trail-canvas" width="250" height="250"></canvas>
      </div>
      <div class="fm-info">
        <div class="fm-section">
          <div class="fm-section-title">Troubleshooting</div>
          <div class="fm-trouble-grid">
            <span class="fm-tl">Rejected jumps:</span>
            <span class="fm-tv"><span id="fm-rejected-jumps">&mdash;</span><button class="fm-reset-btn" onclick="resetCounter('jumps')">reset</button></span>
            <span class="fm-tl">Rejected speeds:</span>
            <span class="fm-tv"><span id="fm-rejected-speeds">&mdash;</span><button class="fm-reset-btn" onclick="resetCounter('speeds')">reset</button></span>
            <span class="fm-tl">Hysteresis:</span>
            <span class="fm-tv" id="fm-hysteresis">&mdash;</span>
            <span class="fm-tl">Extrapolation:</span>
            <span class="fm-tv" id="fm-extrapolation">&mdash;</span>
            <span class="fm-tl">Curvature &#127919;:</span>
            <span class="fm-tv" id="fm-curvature">&mdash;</span>
          </div>
        </div>
        <div class="fm-section">
          <div class="fm-section-title">Target</div>
          <div id="fm-target-info" class="fm-target-info">&mdash;</div>
        </div>
      </div>
    </div>
    <div id="fm-confirmation" class="fm-confirmation">&mdash;</div>
  </div>
  <div id="tracking-panel" class="tracking-panel tracking-off">
    <div class="follow-btn-row">
      <button id="follow-btn" class="follow-btn activate" onclick="toggleFollowMe()">ACTIVATE FOLLOW ME</button>
      <span class="follow-btn-hint" id="follow-hint">System must be armed</span>
    </div>
    <div class="tracking-header">
      <span class="tracking-dot" id="tracking-dot"></span>
      <span class="tracking-label" id="tracking-label">FOLLOW ME — NO TARGET</span>
    </div>
    <div class="tracking-details" id="tracking-details">
      <div class="tracking-radar">
        <canvas id="radar" width="280" height="200"></canvas>
      </div>
      <div class="tracking-stats" id="tracking-stats"></div>
    </div>
  </div>
  <div class="recordings">
    <h2>Recordings</h2>
    <ul class="rec-list" id="rec-list">
      <li class="empty">Loading...</li>
    </ul>
  </div>
</div>
<script>
const sse = new EventSource('/api/telemetry');
sse.addEventListener('message', (e) => {
  try { updateNettingBadge(JSON.parse(e.data)); } catch (err) {}
  try { updateGatePass(JSON.parse(e.data).gate_pass); } catch (err) {}
});
const radarCanvas = document.getElementById('radar');
const radarCtx = radarCanvas.getContext('2d');
let rtkModeName = null;
let rtkModeSinceMs = Date.now();

function formatDuration(sec) {
  if (!(sec >= 0)) return '—';
  if (sec < 60) return sec.toFixed(0) + 's';
  const m = Math.floor(sec / 60);
  const s = Math.floor(sec % 60);
  if (m < 60) return m + 'm ' + String(s).padStart(2, '0') + 's';
  const h = Math.floor(m / 60);
  const mm = m % 60;
  return h + 'h ' + String(mm).padStart(2, '0') + 'm';
}

function updateRtkPanel(d) {
  const fix = d.gps_fix;
  const corrAge = d.gps_diff_age_s;
  const sats = d.gps_sats;
  const hdop = d.gps_hdop;
  const station = d.gps_station_id;
  const state = (fix === 4) ? 'RTK FIXED' : (fix === 5) ? 'RTK FLOAT' : (fix >= 1) ? 'GPS ONLY' : 'NO FIX';
  const nowMs = Date.now();
  if (rtkModeName !== state) {
    rtkModeName = state;
    rtkModeSinceMs = nowMs;
  }
  const modeAgeSec = (nowMs - rtkModeSinceMs) / 1000.0;
  const stateEl = document.getElementById('t-rtk-state');
  stateEl.textContent = state;
  stateEl.className = 'value ' + (
    state === 'RTK FIXED' ? 'green' :
    state === 'RTK FLOAT' ? 'yellow' :
    state === 'GPS ONLY' ? 'blue' : 'red'
  );
  const corrEl = document.getElementById('t-rtk-corr-age');
  if (corrAge != null) {
    corrEl.textContent = corrAge.toFixed(1) + 's';
    corrEl.className = 'value ' + (corrAge < 2 ? 'green' : corrAge < 5 ? 'yellow' : 'red');
  } else {
    corrEl.textContent = '—';
    corrEl.className = 'value';
  }
  document.getElementById('t-rtk-base').textContent = station ? ('#' + station) : 'none';
  document.getElementById('t-rtk-float-age').textContent = (state === 'RTK FLOAT') ? formatDuration(modeAgeSec) : '0s';
  document.getElementById('t-rtk-fix-age').textContent = (state === 'RTK FIXED') ? formatDuration(modeAgeSec) : '0s';
  const qEl = document.getElementById('t-rtk-quality');
  const noteEl = document.getElementById('t-rtk-note');
  if (state === 'RTK FIXED' && corrAge != null && corrAge < 2) {
    qEl.textContent = 'Locked';
    qEl.className = 'value small green';
    noteEl.textContent = 'Integer ambiguity solved. This is your highest-quality state.';
  } else if (state === 'RTK FLOAT' && corrAge != null && corrAge < 2) {
    qEl.textContent = 'Corrections OK';
    qEl.className = 'value small yellow';
    noteEl.textContent = 'Receiving corrections, but ambiguity is unresolved (float).';
  } else if (state === 'GPS ONLY') {
    qEl.textContent = 'No RTK';
    qEl.className = 'value small blue';
    noteEl.textContent = 'Rover has GNSS fix but no RTK solution.';
  } else {
    qEl.textContent = 'Degraded';
    qEl.className = 'value small red';
    noteEl.textContent = 'Correction stream missing/stale or rover has no valid fix.';
  }
  if (sats != null && hdop != null) {
    noteEl.textContent += ' Sats=' + sats + ', HDOP=' + hdop.toFixed(2) + '.';
  }
}

function drawRadar(detections, targetX, targetZ, tracking, mode) {
  const W = radarCanvas.width, H = radarCanvas.height;
  const cx = W / 2, maxZ = 5.0, maxX = 3.0;
  radarCtx.fillStyle = '#111'; radarCtx.fillRect(0, 0, W, H);
  radarCtx.strokeStyle = '#222'; radarCtx.lineWidth = 1;
  for (let r = 1; r <= 5; r++) {
    const y = H - (r / maxZ) * H;
    radarCtx.beginPath(); radarCtx.moveTo(0, y); radarCtx.lineTo(W, y); radarCtx.stroke();
    radarCtx.fillStyle = '#333'; radarCtx.font = '10px monospace';
    radarCtx.fillText(r + 'm', 2, y - 2);
  }
  radarCtx.strokeStyle = '#222';
  radarCtx.beginPath(); radarCtx.moveTo(cx, 0); radarCtx.lineTo(cx, H); radarCtx.stroke();
  radarCtx.fillStyle = '#4a9eff'; radarCtx.font = '9px sans-serif';
  radarCtx.fillText('CAM', cx - 10, H - 2);
  const dets = detections || [];
  for (const det of dets) {
    const px = cx + (det.x_m / maxX) * (W / 2);
    const py = H - (det.z_m / maxZ) * H;
    const isTarget = tracking && targetX != null && Math.abs(det.x_m - targetX) < 0.1 && Math.abs(det.z_m - targetZ) < 0.2;
    radarCtx.beginPath(); radarCtx.arc(px, py, isTarget ? 8 : 5, 0, Math.PI * 2);
    radarCtx.fillStyle = isTarget ? (mode === 'FOLLOW_ME' ? '#e6a239' : '#4ecdc4') : '#888';
    radarCtx.fill();
    if (isTarget) {
      radarCtx.strokeStyle = isTarget ? '#fff' : '#666'; radarCtx.lineWidth = 2;
      radarCtx.stroke();
      radarCtx.fillStyle = '#fff'; radarCtx.font = 'bold 10px monospace';
      radarCtx.fillText(det.z_m.toFixed(1) + 'm', px + 12, py + 4);
    }
  }
}
sse.onmessage = function(e) {
  const d = JSON.parse(e.data);
  document.getElementById('t-mode').textContent = d.mode || '—';
  window.__dashMode = d.mode;
  const dist = d.obstacle_distance_m;
  document.getElementById('t-dist').textContent = dist != null ? dist.toFixed(2) + 'm' : '—';
  const scl = d.throttle_scale;
  const sclEl = document.getElementById('t-scale');
  sclEl.textContent = scl != null ? scl.toFixed(2) : '—';
  sclEl.className = 'value ' + (scl >= 0.8 ? 'green' : scl >= 0.3 ? 'yellow' : 'red');
  document.getElementById('t-motors').textContent =
    d.motor_left + ' / ' + d.motor_right;
  document.getElementById('t-persons').textContent = d.num_persons ?? '—';
  const armedEl = document.getElementById('t-armed');
  armedEl.textContent = d.is_armed ? 'YES' : 'NO';
  armedEl.className = 'value ' + (d.is_armed ? 'green' : 'red');
  const fixNames = {0:'None',1:'GPS',2:'DGPS',4:'RTK Fix',5:'RTK Float'};
  const fixEl = document.getElementById('t-gps-fix');
  if (d.gps_fix != null) {
    fixEl.textContent = (fixNames[d.gps_fix] || d.gps_fix);
    fixEl.className = 'value ' + (d.gps_fix >= 4 ? 'green' : d.gps_fix >= 1 ? 'yellow' : 'red');
  } else { fixEl.textContent = '—'; fixEl.className = 'value'; }
  document.getElementById('t-gps-sats').textContent = d.gps_sats != null ? d.gps_sats : '—';
  const hdopEl = document.getElementById('t-gps-hdop');
  if (d.gps_hdop != null) {
    hdopEl.textContent = d.gps_hdop.toFixed(2);
    hdopEl.className = 'value ' + (d.gps_hdop <= 1.0 ? 'green' : d.gps_hdop <= 2.0 ? 'yellow' : 'red');
  } else { hdopEl.textContent = '—'; hdopEl.className = 'value'; }
  document.getElementById('t-gps-pos').textContent =
    d.gps_lat != null ? d.gps_lat.toFixed(7) + ', ' + d.gps_lon.toFixed(7) : '—';
  document.getElementById('t-imu-heading').textContent =
    (d.corrected_heading_deg != null && d.heading_offset_locked && d.imu_heading_deg != null)
      ? d.imu_heading_deg.toFixed(1) + '° → ' + d.corrected_heading_deg.toFixed(1) + '°'
        + (d.heading_offset_frozen ? ' (frozen)' : '')
      : (d.imu_heading_deg != null ? d.imu_heading_deg.toFixed(1) + '°' : '—');
  const loraEl = document.getElementById('t-lora-link');
  if (d.gps_diff_age_s != null) {
    const da = d.gps_diff_age_s;
    const fix = d.gps_fix || 0;
    let txt = da.toFixed(1) + 's';
    let cls;
    if (da < 2 && fix >= 4) { cls = 'green'; }
    else if (da < 5) { cls = 'yellow'; }
    else if (da < 15) { cls = 'yellow'; }
    else { cls = 'red'; txt = 'Lost'; }
    if (d.gps_station_id) txt += ' #' + d.gps_station_id;
    loraEl.textContent = txt;
    loraEl.className = 'value ' + cls;
  } else {
    loraEl.textContent = (d.gps_fix != null && d.gps_fix < 4) ? 'No Link' : '—';
    loraEl.className = 'value ' + (d.gps_fix != null && d.gps_fix < 4 ? 'red' : '');
  }
  updateRtkPanel(d);
  const cam = d.camera_health || {};
  const pipeEl = document.getElementById('t-cam-pipeline');
  const rgbAgeEl = document.getElementById('t-cam-rgb-age');
  const depthAgeEl = document.getElementById('t-cam-depth-age');
  if (cam.pipeline_running === true) {
    if (cam.critical_stale) {
      pipeEl.textContent = 'STALE';
      pipeEl.className = 'value yellow';
    } else if (cam.is_stale) {
      pipeEl.textContent = 'DEGRADED';
      pipeEl.className = 'value yellow';
    } else {
      pipeEl.textContent = 'RUNNING';
      pipeEl.className = 'value green';
    }
  } else if (cam.pipeline_running === false) {
    pipeEl.textContent = 'STOPPED';
    pipeEl.className = 'value red';
  } else {
    pipeEl.textContent = '—';
    pipeEl.className = 'value';
  }
  const rgbAge = cam.rgb_age_s;
  if (rgbAge != null) {
    rgbAgeEl.textContent = rgbAge.toFixed(2) + 's';
    rgbAgeEl.className = 'value ' + (rgbAge <= 1.5 ? 'green' : rgbAge <= 3.0 ? 'yellow' : 'red');
  } else {
    rgbAgeEl.textContent = '—';
    rgbAgeEl.className = 'value';
  }
  const depthAge = cam.depth_age_s;
  if (depthAge != null) {
    depthAgeEl.textContent = depthAge.toFixed(2) + 's';
    depthAgeEl.className = 'value ' + (depthAge <= 1.0 ? 'green' : depthAge <= 2.5 ? 'yellow' : 'red');
  } else {
    depthAgeEl.textContent = '—';
    depthAgeEl.className = 'value';
  }
  const socEl = document.getElementById('t-bms-soc');
  const vaEl = document.getElementById('t-bms-va');
  const statusEl = document.getElementById('t-bms-status');
  const deltaEl = document.getElementById('t-bms-delta');
  const bmsConnected = d.bms_connected === true;
  const bmsSoc = d.bms_soc_pct;
  if (bmsConnected && bmsSoc != null) {
    socEl.textContent = bmsSoc.toFixed(1) + '%';
    socEl.className = 'value ' + (bmsSoc >= 40 ? 'green' : bmsSoc >= 20 ? 'yellow' : 'red');
  } else {
    socEl.textContent = '—';
    socEl.className = 'value';
  }
  if (bmsConnected && d.bms_voltage_v != null) {
    const aStr = d.bms_current_a != null ? d.bms_current_a.toFixed(1) + 'A' : '—';
    vaEl.textContent = d.bms_voltage_v.toFixed(2) + 'V / ' + aStr;
    vaEl.className = 'value';
  } else {
    vaEl.textContent = '—';
    vaEl.className = 'value';
  }
  if (!bmsConnected) {
    statusEl.textContent = 'OFFLINE';
    statusEl.className = 'value red';
  } else if (d.bms_charging === true) {
    statusEl.textContent = 'CHARGING';
    statusEl.className = 'value blue';
  } else if (d.bms_discharge_fet_on === false) {
    statusEl.textContent = 'DISCHARGE OFF';
    statusEl.className = 'value yellow';
  } else {
    statusEl.textContent = 'ONLINE';
    statusEl.className = 'value green';
  }
  if (bmsConnected && d.bms_cell_delta_mv != null) {
    const dv = d.bms_cell_delta_mv;
    deltaEl.textContent = dv + 'mV';
    deltaEl.className = 'value ' + (dv <= 20 ? 'green' : dv <= 40 ? 'yellow' : 'red');
  } else {
    deltaEl.textContent = '—';
    deltaEl.className = 'value';
  }
  const badge = document.getElementById('rec-badge');
  const rs = d.recording_state || 'IDLE';
  badge.textContent = rs;
  badge.className = 'rec-badge rec-' + rs.toLowerCase();
  const panel = document.getElementById('tracking-panel');
  const label = document.getElementById('tracking-label');
  const stats = document.getElementById('tracking-stats');
  const isFollowMode = d.mode === 'FOLLOW_ME';
  const tracking = d.follow_tracking;
  if (isFollowMode && tracking) {
    panel.className = 'tracking-panel tracking-follow';
    label.textContent = 'FOLLOW ME — LOCKED ON';
  } else if (tracking) {
    panel.className = 'tracking-panel tracking-locked';
    label.textContent = 'TARGET LOCKED — ' + d.num_persons + ' person(s)';
  } else if (d.num_persons > 0) {
    panel.className = 'tracking-panel tracking-locked';
    label.textContent = 'PERSON DETECTED — not tracking';
  } else {
    panel.className = 'tracking-panel tracking-off';
    label.textContent = 'NO PERSON DETECTED';
  }
  let statsHtml = '';
  if (d.follow_target_z_m != null) {
    statsHtml += 'Target distance: <span class="stat-val">' + d.follow_target_z_m.toFixed(2) + ' m</span><br>';
  }
  if (d.follow_target_x_m != null) {
    const dir = d.follow_target_x_m > 0.1 ? ' (right)' : d.follow_target_x_m < -0.1 ? ' (left)' : ' (center)';
    statsHtml += 'Target lateral: <span class="stat-val">' + d.follow_target_x_m.toFixed(2) + ' m' + dir + '</span><br>';
  }
  statsHtml += 'Persons seen: <span class="stat-val">' + (d.num_persons ?? 0) + '</span><br>';
  if ((d.detections || []).length > 0) {
    const trackList = d.detections.map(function(det) {
      return 'id:' + (det.track_id != null ? det.track_id : '—') + ' @ ' + det.z_m.toFixed(1) + 'm';
    }).join(', ');
    statsHtml += 'Tracks: <span class="stat-val">' + trackList + '</span><br>';
  }
  statsHtml += 'Mode: <span class="stat-val">' + d.mode + '</span>';
  if (isFollowMode) statsHtml += '<br>Motors: <span class="stat-val">L=' + d.motor_left + ' R=' + d.motor_right + '</span>';
  stats.innerHTML = statsHtml;
  drawRadar(d.detections, d.follow_target_x_m, d.follow_target_z_m, tracking, d.mode);
  try { updateFollowPanel(d); } catch(e) {}
  try { drawTrailCanvas(d); } catch(e) {}
  const btn = document.getElementById('follow-btn');
  const hint = document.getElementById('follow-hint');
  if (isFollowMode) {
    btn.textContent = 'STOP FOLLOWING';
    btn.className = 'follow-btn deactivate';
    btn.disabled = false;
    hint.textContent = 'Currently following';
  } else if (d.is_armed) {
    btn.textContent = 'ACTIVATE FOLLOW ME';
    btn.className = 'follow-btn activate';
    btn.disabled = false;
    hint.textContent = d.num_persons > 0 ? 'Person detected — ready' : 'Waiting for person';
  } else {
    btn.textContent = 'ACTIVATE FOLLOW ME';
    btn.className = 'follow-btn activate';
    btn.disabled = true;
    hint.textContent = 'System must be armed (ch3 high)';
  }
};
/* ── Charger plug panel (GET /api/charger, POST /api/charger/mode) ───── */
var CHARGER_MODES = ['hold', 'full', 'on', 'off'];
function chargerPackText(d) {
  var parts = [];
  if (d.soc_by_voltage != null) {
    parts.push('about ' + d.soc_by_voltage + ' % by cell voltage' + (d.soc_pct == null ? '' : ' (BMS ' + d.soc_pct.toFixed(0) + ' %)'));
  } else if (d.soc_pct != null) {
    parts.push('BMS ' + d.soc_pct.toFixed(0) + ' %');
  }
  if (d.cell_min_mv != null && d.cell_max_mv != null) {
    parts.push('cells ' + (d.cell_min_mv / 1000).toFixed(3) + ' to ' + (d.cell_max_mv / 1000).toFixed(3) + ' V (spread ' + (d.cell_max_mv - d.cell_min_mv).toFixed(0) + ' mV)');
  }
  if (d.pack_v != null) { parts.push(d.pack_v.toFixed(1) + ' V'); }
  if (d.pack_a != null) { parts.push(d.pack_a.toFixed(1) + ' A'); }
  if (d.temp_max_c != null) { parts.push(d.temp_max_c.toFixed(0) + ' C'); }
  if (!d.bms_fresh) { parts.push('BMS reading stale'); }
  return parts.join(' · ');
}
function renderChargerAlerts(el, alerts) {
  if (!el) { return; }
  while (el.firstChild) { el.removeChild(el.firstChild); }
  (alerts || []).forEach(function(a) {
    var div = document.createElement('div');
    div.className = 'charger-alert ' + (a.level || 'notice');
    div.textContent = (a.level === 'fault' ? 'FAULT: ' : '') + (a.text || a.code || '');
    el.appendChild(div);
  });
}
function applyChargerPanel(d) {
  var badge = document.getElementById('charger-badge');
  var line = document.getElementById('charger-line');
  var clearBtn = document.getElementById('c-btn-clear');
  var buttons = CHARGER_MODES.map(function(m){ return document.getElementById('c-btn-' + m); });
  if (!badge || !line) { return; }
  if (!d || d.available === false) {
    badge.textContent = 'off';
    line.textContent = (d && d.reason) ? d.reason : 'not available';
    buttons.forEach(function(b){ if (b) { b.disabled = true; b.classList.remove('active'); } });
    renderChargerAlerts(document.getElementById('charger-alerts'), []);
    if (clearBtn) { clearBtn.style.display = 'none'; }
    return;
  }
  var on = d.plug_on;
  badge.textContent = d.fault ? 'FAULT' : (on == null ? 'plug ?' : (on ? 'plug ON' : 'plug off'));
  var modeLabel = {hold: 'HOLD 50 %', full: 'CHARGE FULL', on: 'ON (manual)', off: 'OFF (manual)'}[d.mode] || d.mode;
  line.textContent = modeLabel + ' · ' + chargerPackText(d) + ' · ' + (d.reason || '');
  buttons.forEach(function(b, i){ if (b) { b.disabled = false; b.classList.toggle('active', d.mode === CHARGER_MODES[i]); } });
  renderChargerAlerts(document.getElementById('charger-alerts'), d.alerts);
  if (clearBtn) { clearBtn.style.display = d.fault ? '' : 'none'; }
}
function pollChargerPanel() {
  fetch('/api/charger', {cache: 'no-store'})
    .then(function(r){ return r.json(); })
    .then(applyChargerPanel)
    .catch(function(){ applyChargerPanel({available: false, reason: 'fetch failed'}); });
}
function chargerPost(url, body) {
  var hint = document.getElementById('charger-hint');
  CHARGER_MODES.forEach(function(m){ var b = document.getElementById('c-btn-' + m); if (b) { b.disabled = true; } });
  fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'},
              body: JSON.stringify(body || {})})
    .then(function(r){ return r.json(); })
    .then(function(d){ if (hint) { hint.textContent = (d.ok ? 'OK: ' : 'Refused: ') + (d.reason || d.error || ''); } })
    .catch(function(e){ if (hint) { hint.textContent = 'Error: ' + e; } })
    .finally(function(){ setTimeout(pollChargerPanel, 1500); });
}
function setChargerMode(mode) { chargerPost('/api/charger/mode', {mode: mode}); }
function clearChargerFault() { chargerPost('/api/charger/clear_fault', {}); }
pollChargerPanel();
setInterval(pollChargerPanel, 5000);
/* Gate pass (docs/gate_pass_design.md). Status from the SSE; the routes
   queue the request and the robot re-checks every start gate. */
function gateLabel(g) {
  if (!g) { return ['NO STATUS', '#7f8c8d']; }
  var s = g.state, w = g.clear_width_m;
  if (g.warming) { return ['STARTING', '#d68910']; }
  if (s === 'SURVEY' || s === 'AIM' || s === 'COMMITTING') { return [s, '#c0392b']; }
  if (s === 'COMPLETE' || (s === 'IDLE' && g.last_result === 'COMPLETE')) { return ['COMPLETE', '#27ae60']; }
  if (s === 'ABORTED' || (s === 'IDLE' && g.last_result === 'ABORTED')) {
    return ['ABORTED:' + (g.exit_reason || '?'), '#d68910'];
  }
  if (s === 'WATCHING_CLOSED' || s === 'WATCHING_OPEN' || s === 'CONFIRM_OPEN') {
    if (g.gap_status === 'OPEN' && w != null) { return ['OPEN (' + Number(w).toFixed(2) + ' m)', '#27ae60']; }
    return [s === 'CONFIRM_OPEN' ? 'CONFIRM: NOT OPEN' : 'WATCHING', '#2e86c1'];
  }
  if (g.refused) { return ['REFUSED: ' + (g.refused_detail || g.refused), '#d68910']; }
  return ['IDLE', ''];
}
function gateWhy(g) {
  if (!g) { return ''; }
  if (g.refused) { return 'Refused: ' + (g.refused_detail || g.refused); }
  if ((g.state === 'CONFIRM_OPEN' || g.state === 'WATCHING_OPEN') && g.go_block) { return 'Waiting: ' + g.go_block; }
  return '';
}
function updateGatePass(g) {
  var badge = document.getElementById('gate-badge');
  if (!badge) { return; }
  var lab = gateLabel(g);
  badge.textContent = lab[0];
  badge.style.background = lab[1];
  var line = [];
  if (g) {
    if (g.gap_status) { line.push('gap ' + g.gap_status); }
    if (g.clear_width_m != null) { line.push(Number(g.clear_width_m).toFixed(2) + ' m'); }
    if (g.center_x_m != null) { line.push('centre ' + Number(g.center_x_m).toFixed(2) + ' m'); }
    if (g.gate_z_m != null) { line.push('gate at ' + Number(g.gate_z_m).toFixed(2) + ' m'); }
    if (g.blocked_reason && g.blocked_reason !== 'ok') { line.push(g.blocked_reason); }
    if (g.state === 'WATCHING_OPEN' && g.open_and_clear) { line.push('waiting for clear'); }
    if (g.pose_source) { line.push('pose ' + g.pose_source); }
    if (g.travel_m != null && g.commit_d_m != null) { line.push(Number(g.travel_m).toFixed(2) + ' / ' + Number(g.commit_d_m).toFixed(2) + ' m'); }
  }
  document.getElementById('gate-line').textContent = line.length ? line.join(' · ') : '—';
  var why = document.getElementById('gate-why');
  if (why) { why.textContent = gateWhy(g); }
  var idle = !!g && g.state === 'IDLE' && !g.warming && g.enabled !== false && !!g.armed;
  document.getElementById('gate-btn-watch').disabled = !idle;
  document.getElementById('gate-btn-open').disabled = !idle;
  document.getElementById('gate-btn-nowire').disabled = !idle;
  document.getElementById('gate-btn-go').disabled = !(g && g.go_allowed && g.armed);
}
function gateNoWire() {
  if (!window.confirm('Look up at the opening. Is there NO wire, rope or branch across it below 5 ft? WALL-E will ignore what he sees there above 4 ft, for this pass only.')) return;
  gatePost('/api/gate_pass/confirm_open', {step: 'already_open', overhead_clear: true});
}
function gatePost(url, body) {
  var hint = document.getElementById('gate-hint');
  fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'},
              body: JSON.stringify(body || {})})
    .then(function(r){ return r.json(); })
    .then(function(d){ if (hint) { hint.textContent = (d.ok ? 'OK: ' : 'Refused: ') + (d.reason_text || d.reason || d.error || ''); } })
    .catch(function(e){ if (hint) { hint.textContent = 'Error: ' + e; } });
}
var nettingEngaged = false;
function toggleNetting() {
  const btn = document.getElementById('netting-btn');
  const hint = document.getElementById('netting-hint');
  btn.disabled = true;
  fetch('/api/manual/netting_mute', {method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({on: !nettingEngaged})})
    .then(r => r.json())
    .then(d => { hint.textContent = (d.ok ? 'OK: ' : 'Refused: ') + (d.reason || ''); })
    .catch(e => { hint.textContent = 'Error: ' + e; })
    .finally(() => { setTimeout(() => { btn.disabled = false; }, 500); });
}
function updateNettingBadge(d) {
  const nm = d.netting_mute;
  const badge = document.getElementById('netting-badge');
  const btn = document.getElementById('netting-btn');
  if (!badge || !btn) { return; }
  if (!nm || !(nm.engaged || nm.active)) {
    nettingEngaged = false;
    var off = 'off';
    if (nm && nm.refusal) { off = 'refused: ' + nm.refusal; }
    else if (nm && nm.drop_reason) { off = 'off (' + nm.drop_reason + ')'; }
    badge.textContent = off;
    badge.style.background = '';
    btn.textContent = 'NETTING LOADED: MUTE CORRIDOR';
    return;
  }
  nettingEngaged = true;
  badge.textContent = 'ACTIVE ' + Math.round(nm.since_s || 0) + ' s';
  badge.style.background = '#c0392b';
  btn.textContent = 'NETTING OFF: RESTORE CORRIDOR';
}
function toggleFollowMe() {
  const btn = document.getElementById('follow-btn');
  btn.disabled = true;
  /* Explicit intent from the shown mode: a stale view makes a tap a no-op,
     never the opposite action (2026-11-28). */
  fetch('/api/follow_me', {method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({on: window.__dashMode !== 'FOLLOW_ME'})})
    .then(r => r.json())
    .then(d => {
      if (d.error) { document.getElementById('follow-hint').textContent = d.error; }
    })
    .catch(e => { document.getElementById('follow-hint').textContent = 'Error: ' + e; })
    .finally(() => { setTimeout(() => { btn.disabled = false; }, 500); });
}
function loadRecordings() {
  fetch('/api/recordings').then(r => r.json()).then(sessions => {
    const ul = document.getElementById('rec-list');
    if (!sessions.length) { ul.innerHTML = '<li class="empty">No recordings yet</li>'; return; }
    ul.innerHTML = sessions.map(s => {
      const links = s.files.map(f => {
        const b = (s.sizes || {})[f];
        const mb = (b == null) ? '' : ' (' + (b / 1048576).toFixed(b < 10485760 ? 1 : 0) + ' MB)';
        return '<a href="/recordings/' + s.name + '/' + f + '" target="_blank">' + f + mb + '</a>';
      }).join('');
      return '<li><span class="session-name">' + s.name + '</span><span class="links">' + links + '</span></li>';
    }).join('');
  }).catch(() => {});
}
loadRecordings();
setInterval(loadRecordings, 15000);
function keepAlive(imgId, statusId, url) {
  const img = document.getElementById(imgId);
  const status = document.getElementById(statusId);
  let cooldown = false;
  img.onerror = function() {
    if (cooldown || document.hidden) return;
    cooldown = true;
    setTimeout(function() {
      cooldown = false;
      if (document.hidden) return;
      img.src = url + '?t=' + Date.now();
      if (status) status.textContent = 'reconnected ' + new Date().toLocaleTimeString();
    }, 3000);
  };
}
keepAlive('rgb-stream', 'rgb-status', '/stream/rgb');
keepAlive('depth-stream', 'depth-status', '/stream/depth');

/* Pause MJPEG streams while the tab is hidden; restore when visible. */
(function() {
  var BLANK = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';
  var streams = [
    {id: 'rgb-stream', url: '/stream/rgb'},
    {id: 'depth-stream', url: '/stream/depth'}
  ];
  var saved = {};
  document.addEventListener('visibilitychange', function() {
    streams.forEach(function(s) {
      var img = document.getElementById(s.id);
      if (!img) return;
      if (document.hidden) {
        saved[s.id] = img.getAttribute('src') || s.url;
        if (saved[s.id].indexOf('data:') === 0) saved[s.id] = s.url;
        img.src = BLANK;
      } else {
        img.src = saved[s.id] || s.url;
        saved[s.id] = null;
      }
    });
  });
})();

/* ── Follow-Me Status Panel + Trail Canvas ───────────────────────── */
var trailCanvas = document.getElementById('trail-canvas');
var trailCtx = trailCanvas ? trailCanvas.getContext('2d') : null;

function updateFollowPanel(d) {
  try {
    var fm = d.follow_mode || '';
    var tracking = d.follow_tracking;
    var badge = document.getElementById('fm-mode-badge');
    var modeText = '\u2014', badgeCls = '';
    if (fm === 'DIRECT_PID') { modeText = 'DIRECT PID'; badgeCls = 'fm-badge-green'; }
    else if (fm === 'TRAIL_PURSUIT') { modeText = 'TRAIL PURSUIT'; badgeCls = 'fm-badge-blue'; }
    else if (fm === 'LOST_BLIND_TRAIL') { modeText = 'LOST \u2014 BLIND TRAIL'; badgeCls = 'fm-badge-orange'; }
    else if (fm === 'SEARCH_ROTATE') { modeText = 'SEARCH ROTATE'; badgeCls = 'fm-badge-yellow'; }
    else if (fm === 'TRAIL_EXHAUSTED') { modeText = 'TRAIL EXHAUSTED'; badgeCls = 'fm-badge-red'; }
    else if (fm === 'IDLE') { modeText = 'IDLE'; }
    else if (fm) { modeText = fm.replace(/_/g, ' '); }
    badge.textContent = modeText;
    badge.className = 'fm-badge ' + badgeCls;

    /* trail health */
    var ptCount = d.trail_length != null ? d.trail_length : '\u2014';
    var remaining = d.trail_distance_m != null ? d.trail_distance_m.toFixed(1) : '\u2014';
    var laM = '\u2014';
    var la = d.lookahead_point_xy;
    var rx = d.robot_pose_x, ry = d.robot_pose_y;
    if (la && rx != null) {
      var dx = la[0] - rx, dy = la[1] - (ry || 0);
      laM = Math.sqrt(dx * dx + dy * dy).toFixed(2);
    }
    document.getElementById('fm-trail-health').textContent =
      ptCount + ' pts \u2022 ' + remaining + ' m remaining \u2022 lookahead ' + laM + ' m';

    /* troubleshooting */
    document.getElementById('fm-rejected-jumps').textContent =
      d.trail_rejected_jump_count != null ? d.trail_rejected_jump_count : '\u2014';
    document.getElementById('fm-rejected-speeds').textContent =
      d.trail_rejected_speed_count != null ? d.trail_rejected_speed_count : '\u2014';
    var hc = d.hysteresis_count || 0, hm = d.hysteresis_max || 3;
    var hystEl = document.getElementById('fm-hysteresis');
    hystEl.textContent = hc + '/' + hm;
    hystEl.style.color = hc >= hm ? '#e63946' : '#e0e0e0';
    var ea = d.extrapolation_active, ec = d.extrapolation_count || 0;
    document.getElementById('fm-extrapolation').textContent =
      ea ? '\u2713 +' + ec + ' virtual points' : '\u2717';
    document.getElementById('fm-curvature').textContent =
      d.trail_curvature_at_lookahead != null ? d.trail_curvature_at_lookahead.toFixed(4) : '\u2014';

    /* target info */
    var dist = d.follow_target_z_m, off = d.target_lateral_offset;
    var conf = d.target_confidence, tid = d.target_track_id;
    document.getElementById('fm-target-info').textContent =
      'Distance: ' + (dist != null ? dist.toFixed(2) + 'm' : '\u2014') + ' | ' +
      'Offset: ' + (off != null ? off.toFixed(2) : '\u2014') + ' | ' +
      'Confidence: ' + (conf != null ? (conf * 100).toFixed(0) + '%' : '\u2014') + ' | ' +
      'Track: ' + (tid != null ? '#' + tid : '\u2014');

    /* confirmation indicator */
    var confEl = document.getElementById('fm-confirmation');
    if (fm === 'DIRECT_PID' && tracking) {
      confEl.innerHTML = '<span style="color:#4ecdc4;">\u2705 TRACKING + TRAIL ACTIVE</span>';
      confEl.style.background = 'rgba(78,205,196,0.1)';
    } else if (fm === 'TRAIL_PURSUIT' || fm === 'LOST_BLIND_TRAIL' || fm === 'SEARCH_ROTATE') {
      confEl.innerHTML = '<span style="color:#e6a239;">\u26a0\ufe0f Target lost \u2014 following trail</span>';
      confEl.style.background = 'rgba(230,162,57,0.1)';
    } else if (fm === 'TRAIL_EXHAUSTED') {
      confEl.innerHTML = '<span style="color:#e63946;">\u274c Trail exhausted \u2014 stopping</span>';
      confEl.style.background = 'rgba(230,57,70,0.1)';
    } else if (d.mode === 'FOLLOW_ME' && tracking) {
      confEl.innerHTML = '<span style="color:#4ecdc4;">\u2705 TRACKING</span>';
      confEl.style.background = 'rgba(78,205,196,0.1)';
    } else {
      confEl.innerHTML = '<span style="color:#555;">\u2014 Follow Me inactive</span>';
      confEl.style.background = 'transparent';
    }
  } catch(e) {}
}

function drawTrailCanvas(d) {
  if (!trailCtx) return;
  try {
    var W = trailCanvas.width, H = trailCanvas.height;
    trailCtx.fillStyle = '#1a1a2e'; trailCtx.fillRect(0, 0, W, H);
    /* Odometry frame contract (pi_app/control/odometry.py): +y is 90 deg
       CLOCKWISE of +x and theta is clockwise-positive. Draw +x up and +y to
       the right, so a right turn looks like a right turn. Below, canvas
       "x" = world y and canvas "y" = world x. */
    var rawPts = d.trail_points_xy || [];
    var pts = [];
    for (var k = 0; k < rawPts.length; k++) pts.push([rawPts[k][1], rawPts[k][0]]);
    var ox = d.robot_pose_y, oy = d.robot_pose_x, otheta = d.robot_pose_theta;
    if (ox == null || oy == null) {
      trailCtx.fillStyle = '#555'; trailCtx.font = '12px sans-serif';
      trailCtx.textAlign = 'center'; trailCtx.fillText('No odometry', W / 2, H / 2);
      trailCtx.textAlign = 'start'; return;
    }
    var allX = [ox], allY = [oy];
    for (var i = 0; i < pts.length; i++) { allX.push(pts[i][0]); allY.push(pts[i][1]); }
    var laRaw = d.lookahead_point_xy;
    var la = laRaw ? [laRaw[1], laRaw[0]] : null;
    if (la) { allX.push(la[0]); allY.push(la[1]); }
    var minX = Math.min.apply(null, allX), maxX = Math.max.apply(null, allX);
    var minY = Math.min.apply(null, allY), maxY = Math.max.apply(null, allY);
    var pad = 0.8; minX -= pad; maxX += pad; minY -= pad; maxY += pad;
    var rX = maxX - minX || 1, rY = maxY - minY || 1;
    var sc = Math.min(W / rX, H / rY);
    var oXpx = (W - rX * sc) / 2, oYpx = (H - rY * sc) / 2;
    function tx(x) { return (x - minX) * sc + oXpx; }
    function ty(y) { return H - ((y - minY) * sc + oYpx); }

    /* grid */
    trailCtx.strokeStyle = '#252547'; trailCtx.lineWidth = 0.5;
    var gs = (rX > 10 || rY > 10) ? 2.0 : 1.0;
    for (var gx = Math.ceil(minX / gs) * gs; gx <= maxX; gx += gs) {
      var px = tx(gx);
      trailCtx.beginPath(); trailCtx.moveTo(px, 0); trailCtx.lineTo(px, H); trailCtx.stroke();
    }
    for (var gy = Math.ceil(minY / gs) * gs; gy <= maxY; gy += gs) {
      var py = ty(gy);
      trailCtx.beginPath(); trailCtx.moveTo(0, py); trailCtx.lineTo(W, py); trailCtx.stroke();
    }

    /* consume radius */
    var cr = d.consume_radius_m;
    if (cr) {
      trailCtx.beginPath();
      trailCtx.arc(tx(ox), ty(oy), cr * sc, 0, Math.PI * 2);
      trailCtx.strokeStyle = 'rgba(230,57,70,0.3)'; trailCtx.lineWidth = 1; trailCtx.stroke();
    }

    /* trail line + dots */
    if (pts.length > 1) {
      trailCtx.beginPath();
      trailCtx.moveTo(tx(pts[0][0]), ty(pts[0][1]));
      for (var i = 1; i < pts.length; i++) trailCtx.lineTo(tx(pts[i][0]), ty(pts[i][1]));
      trailCtx.strokeStyle = '#4ecdc4'; trailCtx.lineWidth = 2; trailCtx.stroke();
    }
    for (var i = 0; i < pts.length; i++) {
      trailCtx.beginPath();
      trailCtx.arc(tx(pts[i][0]), ty(pts[i][1]), 3, 0, Math.PI * 2);
      trailCtx.fillStyle = '#4ecdc4'; trailCtx.fill();
    }

    /* lookahead carrot */
    if (la) {
      trailCtx.beginPath();
      trailCtx.arc(tx(la[0]), ty(la[1]), 6, 0, Math.PI * 2);
      trailCtx.fillStyle = '#e6a239'; trailCtx.fill();
      trailCtx.strokeStyle = '#fff'; trailCtx.lineWidth = 1.5; trailCtx.stroke();
    }

    /* robot arrow */
    var rpx = tx(ox), rpy = ty(oy);
    /* Arrow drawn pointing up (+x); canvas rotation is clockwise-positive
       on screen, the same sense as theta. */
    var theta = otheta != null ? otheta : 0;
    trailCtx.save(); trailCtx.translate(rpx, rpy);
    trailCtx.rotate(theta);
    trailCtx.beginPath();
    trailCtx.moveTo(0, -10); trailCtx.lineTo(-6, 6); trailCtx.lineTo(6, 6);
    trailCtx.closePath(); trailCtx.fillStyle = '#fff'; trailCtx.fill();
    trailCtx.restore();

    /* scale bar */
    trailCtx.fillStyle = '#555'; trailCtx.font = '10px monospace';
    var scaleM = Math.min(rX, rY) * 0.25;
    var barPx = scaleM * sc;
    trailCtx.fillRect(10, H - 16, barPx, 2);
    trailCtx.fillText(scaleM.toFixed(1) + 'm', 10, H - 20);
  } catch(e) {}
}

function resetCounter(type) {
  fetch('/api/follow_me/reset_counter', {method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({type: type})}).catch(function(){});
}
</script>
</body>
</html>"""


# ---------------------------------------------------------------------------
# Debug status board (self-contained, no external assets) — READ ONLY.
#
# Bench/diagnostic page: subscribes to the existing /api/telemetry SSE and
# polls /api/ups, rendering every safety + power status as a big pill that
# visibly flips as the owner physically toggles switches / pulls plugs. There
# are NO control elements here — nothing on this page can command the robot.
# ---------------------------------------------------------------------------

_DEBUG_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>WALL-E Mini — Debug Status Board</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
         background: #0f1117; color: #e0e0e0; padding-bottom: 40px; }
  header { background: #1a1d27; padding: 12px 24px; display: flex; align-items: center;
           justify-content: space-between; border-bottom: 1px solid #2a2d37;
           position: sticky; top: 0; z-index: 10; }
  header h1 { font-size: 17px; font-weight: 600; color: #fff; }
  header .sub { font-size: 11px; color: #7f8798; margin-top: 2px; }
  header .nav-link { color: #7aa2f7; text-decoration: none; font-size: 13px; font-weight: 500; }
  header .nav-link:hover { text-decoration: underline; }
  .hdr-right { display: flex; align-items: center; gap: 14px; }
  .conn { font-size: 11px; font-weight: 700; text-transform: uppercase; letter-spacing: 0.5px;
          padding: 3px 10px; border-radius: 12px; background: #2a2d37; color: #888; }
  .conn.live { background: #143d33; color: #4ecdc4; }
  .conn.dead { background: #3d1a1f; color: #e63946; }
  .container { max-width: 1100px; margin: 0 auto; padding: 16px; }
  .panel { background: #1a1d27; border-radius: 10px; padding: 16px; margin-bottom: 16px;
           border: 1px solid #22252f; }
  .panel h2 { font-size: 12px; color: #9aa2b1; margin-bottom: 12px; text-transform: uppercase;
              letter-spacing: 0.8px; font-weight: 700; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 10px; }
  .cell { background: #12151d; border: 1px solid #22252f; border-radius: 8px; padding: 10px 12px; }
  .cell .k { font-size: 10px; color: #7f8798; text-transform: uppercase; letter-spacing: 0.5px;
             margin-bottom: 6px; }
  .pill { display: inline-block; font-size: 17px; font-weight: 800; letter-spacing: 0.3px;
          padding: 5px 12px; border-radius: 8px; font-variant-numeric: tabular-nums;
          background: #262a36; color: #c8ccd6; transition: background 0.15s, color 0.15s;
          min-width: 54px; text-align: center; }
  .pill.flash { animation: flashpill 0.9s ease-out; }
  @keyframes flashpill { 0% { box-shadow: 0 0 0 2px #fff; } 100% { box-shadow: 0 0 0 0 transparent; } }
  .pill.green { background: #143d33; color: #4ecdc4; }
  .pill.red   { background: #3d1a1f; color: #ff6b74; }
  .pill.amber { background: #3a2f15; color: #f0b344; }
  .pill.blue  { background: #14263d; color: #6bb6ff; }
  .pill.grey  { background: #262a36; color: #9aa2b1; }
  .charger-reason { font-size: 13px; font-weight: 400; color: #cfd3dc; }
  .val { font-size: 17px; font-weight: 700; font-variant-numeric: tabular-nums; color: #e0e0e0; }
  .val.green { color: #4ecdc4; } .val.red { color: #ff6b74; }
  .val.amber { color: #f0b344; } .val.blue { color: #6bb6ff; } .val.grey { color: #7f8798; }
  .panel.stale { opacity: 0.5; }
  .stale-tag { font-size: 10px; font-weight: 700; color: #f0b344; margin-left: 8px;
               text-transform: uppercase; letter-spacing: 0.5px; }
  .log { background: #0b0d13; border: 1px solid #22252f; border-radius: 8px; padding: 10px;
         font-family: 'SFMono-Regular', Menlo, Consolas, monospace; font-size: 12px;
         line-height: 1.7; height: 260px; overflow-y: auto; }
  .log .row { white-space: pre; }
  .log .ts { color: #5b6472; }
  .log .up { color: #4ecdc4; } .log .down { color: #ff6b74; } .log .neu { color: #f0b344; }
  .log .empty { color: #444; font-style: italic; }
  .hint { font-size: 11px; color: #5b6472; margin-top: 10px; }
  .ups-fault { background: #3d1418; color: #ff6b74; border: 1px solid #6b2228;
               border-radius: 8px; padding: 8px 12px; margin-bottom: 8px;
               font-size: 13px; font-weight: 700; }
  /* ── Temperature history ─────────────────────────────────────────── */
  .temp-toolbar { display: flex; flex-wrap: wrap; align-items: center;
                  justify-content: space-between; gap: 10px; margin-bottom: 10px; }
  .temp-legend { display: flex; flex-wrap: wrap; gap: 6px 10px; }
  .temp-chip { display: inline-flex; align-items: center; gap: 6px; cursor: pointer;
               user-select: none; background: #12151d; border: 1px solid #2a2d37;
               border-radius: 999px; padding: 5px 10px 5px 8px; font-size: 11px;
               color: #c8ccd6; transition: opacity 0.12s, border-color 0.12s; }
  .temp-chip:focus-visible { outline: 2px solid #6bb6ff; outline-offset: 2px; }
  .temp-chip.off { opacity: 0.45; }
  .temp-chip.stale { border-color: #8a7020; }
  .temp-chip .swatch { width: 10px; height: 10px; border-radius: 50%;
                       box-shadow: 0 0 0 1px rgba(255,255,255,0.12); flex-shrink: 0; }
  .temp-chip .cname { font-weight: 600; letter-spacing: 0.2px; }
  .temp-chip .cval { font-variant-numeric: tabular-nums; font-weight: 700;
                     color: #e8eaf0; min-width: 3.6em; text-align: right; }
  /* Secondary text: #8b93a3 on #12151d ≈ 5:1 contrast (was #5b6472, too dim). */
  .temp-chip .cmm { color: #8b93a3; font-variant-numeric: tabular-nums; font-size: 10px; }
  .temp-meta { font-size: 11px; color: #8b93a3; white-space: nowrap; }
  .temp-canvas-wrap { position: relative; width: 100%; height: 280px;
                      background: #0b0d13; border: 1px solid #22252f; border-radius: 8px;
                      overflow: hidden; }
  .temp-canvas-wrap canvas { display: block; width: 100%; height: 100%; }
  .temp-empty { position: absolute; inset: 0; display: flex; align-items: center;
                justify-content: center; color: #8b93a3; font-size: 13px;
                pointer-events: none; }
  .temp-empty.hidden { display: none; }
  .temp-sr { position: absolute; width: 1px; height: 1px; padding: 0; margin: -1px;
             overflow: hidden; clip: rect(0,0,0,0); white-space: nowrap; border: 0; }
  @media (max-width: 640px) {
    .temp-canvas-wrap { height: 220px; }
    .temp-chip .cmm { display: none; }
  }
</style>
</head>
<body>
<header>
  <div>
    <h1>WALL-E Mini — Debug Status Board</h1>
    <div class="sub">Read-only bench diagnostics · flip a switch and watch it react</div>
  </div>
  <div class="hdr-right">
    <a href="/" class="nav-link">&larr; Dashboard</a>
    <span id="conn" class="conn">connecting</span>
  </div>
</header>
<div class="container">

  <div class="panel" id="p-safety">
    <h2>Safety</h2>
    <div class="grid">
      <div class="cell"><div class="k">Armed</div><span id="s-armed" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Emergency Stop</div><span id="s-estop" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Mode</div><span id="s-mode" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Charger Inhibit</div><span id="s-chgi" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Pack Low Latched</div><span id="s-packlow" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Throttle Scale</div><span id="s-throttle" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Obstacle Distance</div><span id="s-dist" class="val grey">&mdash;</span></div>
    </div>
  </div>

  <div class="panel" id="p-vesc">
    <h2>VESC / CAN</h2>
    <div class="grid">
      <div class="cell"><div class="k">Left RPM</div><span id="v-lrpm" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Right RPM</div><span id="v-rrpm" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Motor Bytes L / R</div><span id="v-bytes" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">RX Frames</div><span id="v-frames" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Frames / sec</div><span id="v-fps" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Last Frame Age</div><span id="v-age" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">RX Thread</div><span id="v-thread" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Left Status Age</div><span id="v-lage" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Right Status Age</div><span id="v-rage" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Parse / Recv / Reopen</div><span id="v-errs" class="val grey">&mdash;</span></div>
    </div>
  </div>

  <div class="panel" id="p-bms">
    <h2>BMS &mdash; Main Pack</h2>
    <div class="grid">
      <div class="cell"><div class="k">Connected</div><span id="b-conn" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Voltage</div><span id="b-volt" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Current</div><span id="b-curr" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">SOC</div><span id="b-soc" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Cell Delta</div><span id="b-delta" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Temp Min / Max</div><span id="b-temp" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Charging</div><span id="b-chg" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Discharge FET</div><span id="b-dfet" class="pill grey">&mdash;</span></div>
    </div>
  </div>

  <div class="panel" id="p-charger">
    <h2>Charger Plug</h2>
    <div class="grid">
      <div class="cell"><div class="k">Plug</div><span id="c-plug" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Mode</div><span id="c-mode" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Pack</div><span id="c-pack" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Cells</div><span id="c-cells" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Temp / VESC V</div><span id="c-temp" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Last Full</div><span id="c-full" class="val grey">&mdash;</span></div>
      <div class="cell" style="grid-column: 1 / -1;"><div class="k">Alerts</div><span id="c-alerts" class="val grey charger-reason">&mdash;</span></div>
      <div class="cell" style="grid-column: 1 / -1;"><div class="k">Decision</div><span id="c-reason" class="val grey charger-reason">&mdash;</span></div>
    </div>
    <div class="hint" id="c-hint">Read-only here; the mode buttons are on the main page.</div>
  </div>

  <div class="panel" id="p-ups">
    <h2>UPS <span id="ups-tag" class="stale-tag"></span></h2>
    <div id="u-faults"></div>
    <div class="grid">
      <div class="cell"><div class="k">Input</div><span id="u-mains" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">Battery</div><span id="u-battv" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">5 V Rail</div><span id="u-rail" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Charge</div><span id="u-charge" class="pill grey">&mdash;</span></div>
      <div class="cell"><div class="k">State</div><span id="u-state" class="val grey">&mdash;</span></div>
      <div class="cell"><div class="k">Halt Reason</div><span id="u-halt" class="val grey">&mdash;</span></div>
    </div>
    <div class="hint" id="u-hint">Waiting for /run/walle-power/status.json from bin/walle_power.py (walle-power.service) &hellip;</div>
  </div>

  <div class="panel" id="p-temp">
    <h2>Temperature History <span style="font-weight:400;color:#8b93a3;">(°C · last 10 min)</span></h2>
    <div class="temp-toolbar">
      <div class="temp-legend" id="temp-legend" role="group" aria-label="Temperature series toggles"></div>
      <div class="temp-meta" id="temp-meta">waiting for samples&hellip;</div>
    </div>
    <div class="temp-canvas-wrap">
      <canvas id="temp-canvas" width="1000" height="280"
              role="img" aria-label="Temperature history graph"
              aria-describedby="temp-sr"></canvas>
      <div class="temp-empty" id="temp-empty">No temperature samples yet</div>
      <div class="temp-sr" id="temp-sr" aria-live="polite">No temperature samples yet</div>
    </div>
    <div class="hint">Click or press a series to toggle &middot; null / disconnected sensors leave gaps &middot;
      in-memory ring buffer (no disk) &middot; Pi CPU from thermal_zone0</div>
  </div>

  <div class="panel">
    <h2>Event Log <span style="font-weight:400;color:#5b6472;">(status transitions)</span></h2>
    <div class="log" id="log"><div class="row empty">Watching for changes&hellip;</div></div>
    <div class="hint">Newest at top &middot; last 50 transitions &middot; no journalctl required.</div>
  </div>

</div>
<script>
/* ── Event log ─────────────────────────────────────────────────────── */
var LOG_MAX = 50;
var logEl = document.getElementById('log');
var logRows = [];
var prev = {};   // last seen value per watched key
function nowStr() {
  var d = new Date();
  function p(n){ return String(n).padStart(2,'0'); }
  return p(d.getHours()) + ':' + p(d.getMinutes()) + ':' + p(d.getSeconds());
}
function esc(s) {
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');
}
function logLine(label, oldV, newV, dir) {
  var cls = dir === 'up' ? 'up' : dir === 'down' ? 'down' : 'neu';
  var row = '<div class="row"><span class="ts">' + nowStr() + '</span>  ' +
            esc(label) + ': <span class="' + cls + '">' + esc(oldV) + ' → ' + esc(newV) +
            '</span></div>';
  logRows.unshift(row);
  if (logRows.length > LOG_MAX) logRows.length = LOG_MAX;
  logEl.innerHTML = logRows.join('');
}
/* Compare a watched value against its previous; log on change.
   dirFn(newV) -> 'up' | 'down' | 'neu' picks the color. */
function watch(key, label, value, fmt, dirFn) {
  if (value === undefined) return;
  var shown = fmt ? fmt(value) : String(value);
  if (!(key in prev)) { prev[key] = shown; return; }   // seed silently, no log
  if (prev[key] !== shown) {
    var dir = dirFn ? dirFn(value, prev[key]) : 'neu';
    logLine(label, prev[key], shown, dir);
    prev[key] = shown;
  }
}
var boolStr = function(v){ return v ? 'true' : 'false'; };

/* ── Pill / value helpers ──────────────────────────────────────────── */
function pill(id, text, cls) {
  var el = document.getElementById(id);
  if (!el) return;
  if (el.textContent !== text) {
    el.classList.remove('flash'); void el.offsetWidth; el.classList.add('flash');
  }
  el.textContent = text;
  el.className = 'pill ' + cls;
}
function val(id, text, cls) {
  var el = document.getElementById(id);
  if (!el) return;
  el.textContent = text;
  el.className = 'val ' + (cls || 'grey');
}
function num(v, digits, suffix) {
  if (v === null || v === undefined) return '—';
  return v.toFixed(digits === undefined ? 0 : digits) + (suffix || '');
}

/* ── Telemetry SSE (robot safety + VESC + BMS) ─────────────────────── */
var connEl = document.getElementById('conn');
var lastFrameCount = null, lastFrameTs = null, fps = null;

var sse = new EventSource('/api/telemetry');
sse.onopen = function(){ connEl.textContent = 'live'; connEl.className = 'conn live'; };
sse.onerror = function(){ connEl.textContent = 'reconnecting'; connEl.className = 'conn dead'; };
sse.onmessage = function(e) {
  var d;
  try { d = JSON.parse(e.data); } catch(_) { return; }
  connEl.textContent = 'live'; connEl.className = 'conn live';

  /* ---- SAFETY ---- */
  pill('s-armed', d.is_armed ? 'ARMED' : 'DISARMED', d.is_armed ? 'green' : 'red');
  var es = d.emergency_active;
  pill('s-estop', es == null ? '—' : (es ? 'E-STOP' : 'clear'),
       es == null ? 'grey' : (es ? 'red' : 'green'));
  pill('s-mode', d.mode || '—', d.mode === 'FOLLOW_ME' ? 'amber' : 'blue');
  var ci = d.charger_inhibit;
  pill('s-chgi', ci == null ? '—' : (ci ? 'INHIBIT' : 'clear'),
       ci == null ? 'grey' : (ci ? 'red' : 'green'));
  var pl = d.vesc_pack_low_latched;
  pill('s-packlow', pl ? 'LATCHED' : 'clear', pl ? 'red' : 'green');
  var sc = d.throttle_scale;
  var scCls = sc == null ? 'grey' : sc >= 0.8 ? 'green' : sc >= 0.3 ? 'amber' : 'red';
  pill('s-throttle', sc == null ? '—' : sc.toFixed(2), scCls);
  var dist = d.obstacle_distance_m;
  val('s-dist', dist == null ? '—' : dist.toFixed(2) + ' m',
      dist == null ? 'grey' : dist < 0.5 ? 'red' : dist < 1.2 ? 'amber' : 'green');

  /* ---- VESC / CAN ---- */
  val('v-lrpm', d.vesc_left_rpm == null ? '—' : d.vesc_left_rpm,
      d.vesc_left_rpm == null ? 'grey' : '');
  val('v-rrpm', d.vesc_right_rpm == null ? '—' : d.vesc_right_rpm,
      d.vesc_right_rpm == null ? 'grey' : '');
  var mbl = d.motor_left, mbr = d.motor_right;
  val('v-bytes', (mbl == null || mbr == null) ? '—' : mbl + ' / ' + mbr,
      (mbl == null || mbr == null) ? 'grey' : '');
  var fc = d.vesc_rx_frame_count;
  val('v-frames', fc == null ? '—' : fc, '');
  var tnow = performance.now();
  if (fc != null && lastFrameCount != null && lastFrameTs != null) {
    var dt = (tnow - lastFrameTs) / 1000.0;
    if (dt > 0.05) { fps = Math.max(0, (fc - lastFrameCount) / dt); lastFrameCount = fc; lastFrameTs = tnow; }
  } else if (fc != null) { lastFrameCount = fc; lastFrameTs = tnow; }
  pill('v-fps', fps == null ? '—' : fps.toFixed(1),
       fps == null ? 'grey' : fps >= 20 ? 'green' : fps > 0 ? 'amber' : 'red');
  var age = d.vesc_rx_last_frame_age_s;
  pill('v-age', age == null ? '—' : age.toFixed(2) + 's',
       age == null ? 'grey' : age > 1.0 ? 'red' : age > 0.3 ? 'amber' : 'green');
  var th = d.vesc_rx_thread_alive;
  pill('v-thread', th == null ? 'n/a' : (th ? 'ALIVE' : 'DEAD'),
       th == null ? 'grey' : (th ? 'green' : 'red'));
  var la = d.vesc_left_status_age_s, ra = d.vesc_right_status_age_s;
  pill('v-lage', la == null ? 'n/a' : la.toFixed(2) + 's',
       la == null ? 'grey' : la > 0.5 ? 'red' : 'green');
  pill('v-rage', ra == null ? 'n/a' : ra.toFixed(2) + 's',
       ra == null ? 'grey' : ra > 0.5 ? 'red' : 'green');
  val('v-errs', (d.vesc_rx_parse_error_count ?? 0) + ' / ' +
                (d.vesc_rx_recv_error_count ?? 0) + ' / ' +
                (d.vesc_rx_reopen_count ?? 0),
      ((d.vesc_rx_parse_error_count || d.vesc_rx_recv_error_count || d.vesc_rx_reopen_count)) ? 'amber' : '');

  /* ---- BMS ---- */
  var bc = d.bms_connected;
  pill('b-conn', bc == null ? '—' : (bc ? 'ONLINE' : 'OFFLINE'),
       bc == null ? 'grey' : (bc ? 'green' : 'red'));
  val('b-volt', d.bms_voltage_v == null ? '—' : d.bms_voltage_v.toFixed(2) + ' V',
      d.bms_voltage_v == null ? 'grey' : '');
  var ba = d.bms_current_a;
  if (ba == null) { val('b-curr', '—', 'grey'); }
  else {
    var lbl = ba > 0.05 ? ' (charging)' : ba < -0.05 ? ' (discharging)' : '';
    val('b-curr', ba.toFixed(1) + ' A' + lbl, ba > 0.05 ? 'green' : ba < -0.05 ? 'amber' : '');
  }
  var soc = d.bms_soc_pct;
  val('b-soc', soc == null ? '—' : soc.toFixed(1) + '%',
      soc == null ? 'grey' : soc >= 40 ? 'green' : soc >= 20 ? 'amber' : 'red');
  var cd = d.bms_cell_delta_mv;
  val('b-delta', cd == null ? '—' : cd + ' mV',
      cd == null ? 'grey' : cd <= 20 ? 'green' : cd <= 40 ? 'amber' : 'red');
  var tp = d.bms_temp_max_c;
  var tmin = d.bms_temp_min_c;
  if (tp == null && tmin == null) {
    val('b-temp', '—', 'grey');
  } else if (tmin != null && tp != null && tmin !== tp) {
    val('b-temp', tmin.toFixed(1) + '–' + tp.toFixed(1) + '°C',
        tp >= 50 ? 'red' : tp >= 40 ? 'amber' : 'green');
  } else {
    var tshow = tp != null ? tp : tmin;
    val('b-temp', tshow.toFixed(1) + '°C',
        tshow >= 50 ? 'red' : tshow >= 40 ? 'amber' : 'green');
  }
  var chg = d.bms_charging;
  pill('b-chg', chg == null ? '—' : (chg ? 'YES' : 'no'),
       chg == null ? 'grey' : (chg ? 'blue' : 'grey'));
  var df = d.bms_discharge_fet_on;
  pill('b-dfet', df == null ? '—' : (df ? 'ON' : 'OFF'),
       df == null ? 'grey' : (df ? 'green' : 'amber'));

  /* ---- event log (robot) ---- */
  watch('armed', 'is_armed', d.is_armed, boolStr, function(v){ return v ? 'up' : 'down'; });
  watch('estop', 'emergency', d.emergency_active, boolStr, function(v){ return v ? 'down' : 'up'; });
  watch('mode', 'mode', d.mode, null, null);
  watch('chgi', 'charger_inhibit', d.charger_inhibit, boolStr, function(v){ return v ? 'down' : 'up'; });
  watch('packlow', 'pack_low_latched', d.vesc_pack_low_latched, boolStr, function(v){ return v ? 'down' : 'up'; });
  watch('rxthread', 'vesc_rx_thread', d.vesc_rx_thread_alive, function(v){ return v ? 'alive' : 'dead'; }, function(v){ return v ? 'up' : 'down'; });
  watch('bmsconn', 'bms_connected', d.bms_connected, boolStr, function(v){ return v ? 'up' : 'down'; });
  watch('bmschg', 'bms_charging', d.bms_charging, boolStr, null);
  watch('bmsdfet', 'bms_discharge_fet', d.bms_discharge_fet_on, function(v){ return v ? 'on' : 'off'; }, function(v){ return v ? 'up' : 'down'; });
  var band = dist == null ? 'unknown' : dist < 0.5 ? 'STOP' : dist < 1.2 ? 'slow' : 'clear';
  watch('obsband', 'obstacle_band', band, null, function(v){ return v === 'clear' ? 'up' : v === 'STOP' ? 'down' : 'neu'; });

  /* ---- Temperature history sample ---- */
  pushTempSample(d, Date.now());
};

/* ── UPS poll (separate watcher via /api/ups) ──────────────────────── */
/* One red banner per walle-power fault (cleared when there are none). */
var UPS_FAULT_TEXT = {
  gauge: 'gauge unreadable', nohalt: 'nohalt override: input-loss halt OFF',
  eeprom: 'EEPROM POWER_OFF_ON_HALT is not 1', cells_high: 'cells high',
  charge_pin: 'GPIO 16 charge pin not set', gpio6_cfg: 'GPIO 6 pull not set'
};
function upsFaults(list) {
  var box = document.getElementById('u-faults');
  if (!box) return;
  box.textContent = '';
  (list || []).forEach(function(f) {
    var d = document.createElement('div');
    d.className = 'ups-fault';
    d.textContent = 'FAULT ' + f + (UPS_FAULT_TEXT[f] ? ': ' + UPS_FAULT_TEXT[f] : '');
    box.appendChild(d);
  });
}
function applyUps(u) {
  var panel = document.getElementById('p-ups');
  var tag = document.getElementById('ups-tag');
  var hint = document.getElementById('u-hint');
  var svc = 'walle-power.service (bin/walle_power.py)';
  upsFaults(u && u.available ? u.faults : []);
  if (!u || !u.available) {
    panel.classList.add('stale');
    tag.textContent = 'UNAVAILABLE';
    var reason = u && u.reason ? u.reason : 'no data';
    hint.textContent = 'UPS status unavailable (' + reason + '). Is ' + svc + ' running?';
    ['u-mains','u-charge'].forEach(function(id){ pill(id, '—', 'grey'); });
    ['u-battv','u-state','u-rail','u-halt'].forEach(function(id){ val(id,'—','grey'); });
    watch('mains', 'ups_mains', undefined, null, null);
    return;
  }
  if (u.stale) {
    panel.classList.add('stale');
    tag.textContent = 'STALE ' + (u.age_s != null ? u.age_s + 's' : '');
    if (u.boot_ok === false) {
      hint.textContent = 'Status file is from another boot. Is ' + svc + ' running?';
    } else {
      hint.textContent = 'Last UPS update ' + (u.age_s != null ? u.age_s + 's ago' : '(unknown age)') +
                         ' — older than freshness window; values may be out of date.' +
                         ' Is ' + svc + ' running?';
    }
  } else {
    panel.classList.remove('stale');
    tag.textContent = '';
    hint.textContent = 'Live — updated ' + (u.age_s != null ? u.age_s + 's ago' : 'just now') + '.';
  }
  if (u.last_error) hint.textContent += ' Last error: ' + u.last_error;
  /* A missing or unknown input renders '—' or UNKNOWN, never PRESENT. */
  var inp = u.input;
  var mtxt = '—', mcls = 'grey';
  if (inp === 'present') { mtxt = 'PRESENT'; mcls = 'green'; }
  else if (inp === 'absent') { mtxt = 'ABSENT'; mcls = 'red'; }
  else if (inp === 'unknown') { mtxt = 'UNKNOWN'; mcls = 'grey'; }
  pill('u-mains', mtxt, mcls);
  val('u-battv', num(u.batt_v, 3, ' V'), u.batt_v == null ? 'grey' : '');
  var st = u.state;
  val('u-state', st == null ? '—' : st,
      st == null ? 'grey' : st === 'halting' ? 'red' :
      st === 'debounce' ? 'amber' : '');
  /* 5 V rail, charge state (disabled is the safe default), and why it is
     halting. */
  val('u-rail', num(u.ext5v_v, 2, ' V'), u.ext5v_v == null ? 'grey' : '');
  var ch = u.charge;
  pill('u-charge', ch == null ? '—' : String(ch).toUpperCase(),
       ch === 'burst' ? 'green' : ch === 'failsafe' ? 'amber' : 'grey');
  val('u-halt', u.halt_reason == null ? '—' : u.halt_reason,
      u.halt_reason == null ? 'grey' : 'red');

  watch('mains', 'ups_mains', inp == null ? undefined : inp, null,
        function(v){ return v === 'present' ? 'up' : 'down'; });
}
function pollUps() {
  fetch('/api/ups', {cache: 'no-store'})
    .then(function(r){ return r.json(); })
    .then(applyUps)
    .catch(function(){ applyUps({available: false, reason: 'fetch failed'}); });
}
pollUps();
setInterval(pollUps, 1000);

/* ── Charger plug (GET /api/charger only: this board is read-only) ────── */
function applyCharger(d) {
  var hint = document.getElementById('c-hint');
  if (!d || d.available === false) {
    pill('c-plug', '—', 'grey'); val('c-mode', '—', 'grey'); val('c-pack', '—', 'grey');
    val('c-cells', '—', 'grey'); val('c-temp', '—', 'grey'); val('c-full', '—', 'grey'); val('c-alerts', '—', 'grey');
    val('c-reason', d && d.reason ? d.reason : 'not available', 'grey');
    return;
  }
  var on = d.plug_on;
  pill('c-plug', d.fault ? 'FAULT' : (on == null ? 'UNKNOWN' : (on ? 'ON' : 'OFF')),
       d.fault ? 'red' : (on == null ? 'amber' : (on ? 'blue' : 'grey')));
  var modeLabel = {hold: 'HOLD 50 %', full: 'CHARGE FULL', on: 'ON (manual)', off: 'OFF (manual)'}[d.mode] || d.mode;
  val('c-mode', modeLabel + (d.phase ? ' · ' + d.phase : ''), d.mode === 'off' ? 'amber' : '');
  var pack = (d.soc_by_voltage == null ? '' : '≈' + d.soc_by_voltage + ' % by V · ') +
             (d.soc_pct == null ? 'BMS —' : 'BMS ' + d.soc_pct.toFixed(0) + ' %') +
             (d.pack_v == null ? '' : ' · ' + d.pack_v.toFixed(1) + ' V') +
             (d.pack_a == null ? '' : ' · ' + d.pack_a.toFixed(1) + ' A');
  val('c-pack', pack + (d.bms_fresh ? '' : ' (stale)'), d.bms_fresh ? '' : 'amber');
  if (d.cell_min_mv == null || d.cell_max_mv == null) { val('c-cells', '—', 'grey'); }
  else {
    var sp = d.cell_max_mv - d.cell_min_mv;
    val('c-cells', (d.cell_min_mv / 1000).toFixed(3) + '–' + (d.cell_max_mv / 1000).toFixed(3) + ' V · Δ' + sp.toFixed(0) + ' mV', '');
  }
  val('c-temp', (d.temp_max_c == null ? '—' : d.temp_max_c.toFixed(0) + ' °C') +
                (d.vesc_v == null ? ' · VESC —' : ' · VESC ' + d.vesc_v.toFixed(1) + ' V'), '');
  val('c-full', d.days_since_full == null ? '—' : d.days_since_full.toFixed(1) + ' d ago', '');
  var al = (d.alerts || []).map(function(a){ return '[' + a.level + '] ' + a.text; });
  var worst = (d.alerts || []).some(function(a){ return a.level === 'fault'; }) ? 'red'
            : (d.alerts || []).some(function(a){ return a.level === 'warning'; }) ? 'amber' : '';
  val('c-alerts', al.length ? al.join('  |  ') : 'none', al.length ? worst : 'green');
  val('c-reason', d.reason || '—', d.plug_error ? 'red' : '');
  if (hint) {
    var ts = d.last_switch_epoch ? new Date(d.last_switch_epoch * 1000).toLocaleTimeString() : 'never';
    hint.textContent = 'plug ' + (d.host || '') + ' · last switch ' + ts + ' · switches ' + (d.switch_count || 0) +
                       ' · mode buttons are on the main page';
  }
}
function pollCharger() {
  fetch('/api/charger', {cache: 'no-store'})
    .then(function(r){ return r.json(); })
    .then(applyCharger)
    .catch(function(){ applyCharger({available: false, reason: 'fetch failed'}); });
}
pollCharger();
setInterval(pollCharger, 5000);

/* ── Temperature history (canvas, bounded ring buffer, no deps) ─────── */
var TEMP_WINDOW_MS = 10 * 60 * 1000;   // 10 minutes of history
var TEMP_MAX_POINTS = 720;             // hard cap (~1.2 Hz × 10 min)
var TEMP_MIN_SAMPLE_MS = 900;          // throttle samples for Pi CPU
// Break stroke when consecutive samples are farther apart than this so an
// SSE drop / tab freeze does not draw a misleading diagonal across the gap.
var TEMP_GAP_MS = 5000;
// Match controller open-loop fallback: any STATUS(9) age > 0.5 s is stale.
var TEMP_VESC_STALE_S = 0.5;
var TEMP_PAD = { l: 44, r: 12, t: 14, b: 28 };
var TEMP_AXIS_COLOR = '#8b93a3';
var TEMP_GRID_COLOR = '#1c2030';
// Distinct hues (not two golds) so BMS min/max stay separable at a glance.
var TEMP_SERIES = [
  { key: 'bms_temp_max_c',          label: 'BMS Max',    color: '#f0b344', source: 'bms'  },
  { key: 'bms_temp_min_c',          label: 'BMS Min',    color: '#86efac', source: 'bms'  },
  { key: 'vesc_left_temp_c',        label: 'VESC L FET', color: '#6bb6ff', source: 'vesc' },
  { key: 'vesc_right_temp_c',       label: 'VESC R FET', color: '#4ecdc4', source: 'vesc' },
  { key: 'vesc_left_motor_temp_c',  label: 'VESC L Mot', color: '#a78bfa', source: 'vesc' },
  { key: 'vesc_right_motor_temp_c', label: 'VESC R Mot', color: '#f472b6', source: 'vesc' },
  { key: 'pi_cpu_temp_c',           label: 'Pi CPU',     color: '#ff8a65', source: 'pi'   }
];
var tempState = {
  t: [],                               // sample times (Date.now ms)
  series: {},                          // key -> { enabled, values:[], cur, min, max, stale }
  lastSampleAt: 0,
  drawPending: false,
  legendBuilt: false
};
TEMP_SERIES.forEach(function(s) {
  tempState.series[s.key] = {
    enabled: true, values: [], cur: null, min: null, max: null, stale: false
  };
});

var tempCanvas = document.getElementById('temp-canvas');
var tempEmpty = document.getElementById('temp-empty');
var tempMeta = document.getElementById('temp-meta');
var tempLegend = document.getElementById('temp-legend');
var tempSr = document.getElementById('temp-sr');
var tempCtx = tempCanvas ? tempCanvas.getContext('2d') : null;

function finiteOrNull(v) {
  return (typeof v === 'number' && isFinite(v)) ? v : null;
}
function fmtTemp(v) {
  return v == null ? '—' : v.toFixed(1) + '°';
}
function seriesTitle(s, st) {
  return 'Toggle ' + s.label + (st.stale ? ' (stale/disconnected)' : '');
}
function seriesAria(s, st) {
  var state = st.enabled ? 'shown' : 'hidden';
  var val = st.cur == null ? 'no reading' : (st.cur.toFixed(1) + ' degrees C');
  var stale = st.stale ? ', stale' : '';
  return s.label + ', ' + state + ', ' + val + stale;
}
function chipClass(st) {
  return 'temp-chip' + (st.enabled ? '' : ' off') + (st.stale ? ' stale' : '');
}
function mmText(st) {
  if (st.min == null || st.max == null) return '';
  return ' · ' + st.min.toFixed(1) + '–' + st.max.toFixed(1);
}
/** Build legend buttons once; later samples only patch values (keeps focus). */
function ensureTempLegend() {
  if (!tempLegend || tempState.legendBuilt) return;
  var html = '';
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    html += '<button type="button" class="' + chipClass(st) + '" data-key="' + s.key + '" ' +
            'aria-pressed="' + (st.enabled ? 'true' : 'false') + '" ' +
            'title="' + esc(seriesTitle(s, st)) + '" ' +
            'aria-label="' + esc(seriesAria(s, st)) + '">' +
            '<span class="swatch" style="background:' + s.color + '" aria-hidden="true"></span>' +
            '<span class="cname">' + esc(s.label) + '</span>' +
            '<span class="cval">' + fmtTemp(st.cur) + '</span>' +
            '<span class="cmm">' + esc(mmText(st)) + '</span></button>';
  });
  tempLegend.innerHTML = html;
  tempState.legendBuilt = true;
}
function updateTempLegend() {
  if (!tempLegend) return;
  if (!tempState.legendBuilt) { ensureTempLegend(); return; }
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    var btn = tempLegend.querySelector('[data-key="' + s.key + '"]');
    if (!btn) return;
    btn.className = chipClass(st);
    btn.setAttribute('aria-pressed', st.enabled ? 'true' : 'false');
    btn.title = seriesTitle(s, st);
    btn.setAttribute('aria-label', seriesAria(s, st));
    var cval = btn.querySelector('.cval');
    var cmm = btn.querySelector('.cmm');
    if (cval) cval.textContent = fmtTemp(st.cur);
    if (cmm) cmm.textContent = mmText(st);
  });
}
if (tempLegend) {
  tempLegend.addEventListener('click', function(ev) {
    var btn = ev.target.closest('[data-key]');
    if (!btn) return;
    var key = btn.getAttribute('data-key');
    var st = tempState.series[key];
    if (!st) return;
    st.enabled = !st.enabled;
    updateTempLegend();
    scheduleTempDraw();
  });
}
ensureTempLegend();

function trimTempHistory(now) {
  var cutoff = now - TEMP_WINDOW_MS;
  var t = tempState.t;
  var drop = 0;
  while (drop < t.length && t[drop] < cutoff) drop++;
  // Also enforce hard point cap from the left.
  var over = t.length - drop - TEMP_MAX_POINTS;
  if (over > 0) drop += over;
  if (drop <= 0) return;
  tempState.t = t.slice(drop);
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    st.values = st.values.slice(drop);
  });
}
function recomputeSeriesStats() {
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    var mn = null, mx = null;
    for (var i = 0; i < st.values.length; i++) {
      var v = st.values[i];
      if (v == null) continue;
      if (mn == null || v < mn) mn = v;
      if (mx == null || v > mx) mx = v;
    }
    st.min = mn;
    st.max = mx;
    // Live current only — stale/disconnected shows "—" (not a frozen last value).
    st.cur = null;
    if (!st.stale) {
      for (var j = st.values.length - 1; j >= 0; j--) {
        if (st.values[j] != null) { st.cur = st.values[j]; break; }
      }
    }
  });
}
function vescTempsStale(d) {
  // Mirror controller: RX dead OR any STATUS age > 0.5 s clears temps.
  if (d.vesc_rx_thread_alive === false) return true;
  if (d.vesc_left_status_age_s != null && d.vesc_left_status_age_s > TEMP_VESC_STALE_S) return true;
  if (d.vesc_right_status_age_s != null && d.vesc_right_status_age_s > TEMP_VESC_STALE_S) return true;
  return false;
}
function pushTempSample(d, now) {
  if (!tempCtx) return;
  if (now - tempState.lastSampleAt < TEMP_MIN_SAMPLE_MS) return;
  tempState.lastSampleAt = now;

  var bmsOffline = d.bms_connected === false;
  var bmsStale = bmsOffline || (d.bms_connected != null && d.bms_connected !== true);
  var vescStale = vescTempsStale(d);

  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    var raw = finiteOrNull(d[s.key]);
    // When source is known-dead/stale, force a gap rather than hold a frozen value.
    if (s.source === 'bms' && bmsOffline) raw = null;
    if (s.source === 'vesc' && vescStale) raw = null;
    st.values.push(raw);
    st.stale = (s.source === 'bms' && bmsStale) ||
               (s.source === 'vesc' && vescStale) ||
               (s.source === 'pi' && raw == null);
  });
  tempState.t.push(now);
  trimTempHistory(now);
  recomputeSeriesStats();
  updateTempLegend();

  var n = tempState.t.length;
  var spanMin = n > 1 ? ((tempState.t[n - 1] - tempState.t[0]) / 60000) : 0;
  var meta = n + ' sample' + (n === 1 ? '' : 's') +
    (spanMin > 0.05 ? (' · ' + spanMin.toFixed(1) + ' min window') : '') +
    ' · °C';
  if (tempMeta) tempMeta.textContent = meta;
  if (tempEmpty) tempEmpty.classList.toggle('hidden', n > 0);
  if (tempSr) {
    var parts = [];
    TEMP_SERIES.forEach(function(s) {
      var st = tempState.series[s.key];
      if (!st.enabled || st.cur == null) return;
      parts.push(s.label + ' ' + st.cur.toFixed(1) + '°C');
    });
    tempSr.textContent = parts.length
      ? ('Temperatures: ' + parts.join(', ') + '. ' + meta)
      : (n ? 'Temperature samples recorded but no live readings.' : 'No temperature samples yet');
  }
  scheduleTempDraw();
}

function scheduleTempDraw() {
  if (tempState.drawPending || !tempCtx) return;
  tempState.drawPending = true;
  requestAnimationFrame(function() {
    tempState.drawPending = false;
    drawTempChart();
  });
}
function resizeTempCanvas() {
  if (!tempCanvas || !tempCtx) return { w: 300, h: 220 };
  var wrap = tempCanvas.parentElement;
  var cssW = Math.max(200, (wrap && wrap.clientWidth) || 300);
  var cssH = Math.max(160, (wrap && wrap.clientHeight) || 220);
  // Cap DPR at 2 — Retina-sharp without 3× canvas cost on Pi browsers.
  var dpr = Math.min(window.devicePixelRatio || 1, 2);
  var w = Math.round(cssW * dpr);
  var h = Math.round(cssH * dpr);
  if (tempCanvas.width !== w || tempCanvas.height !== h) {
    tempCanvas.width = w;
    tempCanvas.height = h;
  }
  tempCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { w: cssW, h: cssH };
}
function drawTempChart() {
  if (!tempCtx || !tempCanvas) return;
  var size = resizeTempCanvas();
  var W = size.w, H = size.h;
  var pad = TEMP_PAD;
  var plotW = Math.max(1, W - pad.l - pad.r);
  var plotH = Math.max(1, H - pad.t - pad.b);
  tempCtx.clearRect(0, 0, W, H);

  var times = tempState.t;
  if (!times.length) return;

  var tMin = times[0];
  var tMax = times[times.length - 1];
  if (tMax <= tMin) tMax = tMin + 1000;
  // Keep a fixed rolling window feel once we have enough history.
  var windowStart = Math.max(tMin, tMax - TEMP_WINDOW_MS);
  var yMin = null, yMax = null;
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    if (!st.enabled) return;
    // Scale Y from points actually inside the visible window.
    for (var i = 0; i < times.length; i++) {
      if (times[i] < windowStart) continue;
      var v = st.values[i];
      if (v == null) continue;
      if (yMin == null || v < yMin) yMin = v;
      if (yMax == null || v > yMax) yMax = v;
    }
  });
  if (yMin == null || yMax == null) {
    tempCtx.fillStyle = TEMP_AXIS_COLOR;
    tempCtx.font = '12px -apple-system, BlinkMacSystemFont, sans-serif';
    tempCtx.textAlign = 'left';
    tempCtx.textBaseline = 'middle';
    tempCtx.fillText('All series hidden or null', pad.l, H / 2);
    return;
  }
  // Comfortable padding so lines don't hug the frame.
  var padY = Math.max(2, (yMax - yMin) * 0.12);
  if (yMax - yMin < 1) { padY = 2; }
  yMin = Math.floor(yMin - padY);
  yMax = Math.ceil(yMax + padY);
  if (yMax <= yMin) yMax = yMin + 1;

  function xOf(t) { return pad.l + ((t - windowStart) / (tMax - windowStart)) * plotW; }
  function yOf(v) { return pad.t + (1 - (v - yMin) / (yMax - yMin)) * plotH; }

  // Grid + axes
  tempCtx.strokeStyle = TEMP_GRID_COLOR;
  tempCtx.lineWidth = 1;
  tempCtx.fillStyle = TEMP_AXIS_COLOR;
  tempCtx.font = '10px -apple-system, BlinkMacSystemFont, sans-serif';
  tempCtx.textAlign = 'right';
  tempCtx.textBaseline = 'middle';
  var yTicks = 4;
  for (var gi = 0; gi <= yTicks; gi++) {
    var gv = yMin + (gi / yTicks) * (yMax - yMin);
    var gy = yOf(gv);
    tempCtx.beginPath();
    tempCtx.moveTo(pad.l, gy);
    tempCtx.lineTo(pad.l + plotW, gy);
    tempCtx.stroke();
    tempCtx.fillText(gv.toFixed(0) + '°', pad.l - 6, gy);
  }
  tempCtx.textAlign = 'center';
  tempCtx.textBaseline = 'top';
  var xTicks = 4;
  for (var xi = 0; xi <= xTicks; xi++) {
    var tt = windowStart + (xi / xTicks) * (tMax - windowStart);
    var gx = xOf(tt);
    tempCtx.strokeStyle = TEMP_GRID_COLOR;
    tempCtx.beginPath();
    tempCtx.moveTo(gx, pad.t);
    tempCtx.lineTo(gx, pad.t + plotH);
    tempCtx.stroke();
    var ageS = Math.max(0, (tMax - tt) / 1000);
    var label = ageS < 60 ? ('-' + Math.round(ageS) + 's')
                          : ('-' + (ageS / 60).toFixed(ageS < 600 ? 1 : 0) + 'm');
    if (xi === xTicks) label = 'now';
    tempCtx.fillStyle = TEMP_AXIS_COLOR;
    tempCtx.fillText(label, gx, pad.t + plotH + 8);
  }
  // Plot border
  tempCtx.strokeStyle = '#2a2d37';
  tempCtx.strokeRect(pad.l + 0.5, pad.t + 0.5, plotW - 1, plotH - 1);

  // Series lines (gap on null AND on large time jumps / SSE reconnect)
  TEMP_SERIES.forEach(function(s) {
    var st = tempState.series[s.key];
    if (!st.enabled) return;
    tempCtx.strokeStyle = s.color;
    tempCtx.lineWidth = 1.8;
    tempCtx.lineJoin = 'round';
    tempCtx.lineCap = 'round';
    tempCtx.globalAlpha = st.stale ? 0.45 : 1.0;
    tempCtx.beginPath();
    var penDown = false;
    var prevT = null;
    for (var i = 0; i < times.length; i++) {
      var tv = times[i];
      if (tv < windowStart) { penDown = false; prevT = null; continue; }
      var val = st.values[i];
      if (val == null) { penDown = false; prevT = tv; continue; }
      if (prevT != null && (tv - prevT) > TEMP_GAP_MS) penDown = false;
      var px = xOf(tv), py = yOf(val);
      if (!penDown) { tempCtx.moveTo(px, py); penDown = true; }
      else tempCtx.lineTo(px, py);
      prevT = tv;
    }
    tempCtx.stroke();
    // Current point marker (last non-null in window, even if series flagged stale)
    if (times.length) {
      var lastIdx = -1;
      for (var k = st.values.length - 1; k >= 0; k--) {
        if (st.values[k] != null && times[k] >= windowStart) { lastIdx = k; break; }
      }
      if (lastIdx >= 0) {
        tempCtx.fillStyle = s.color;
        tempCtx.beginPath();
        tempCtx.arc(xOf(times[lastIdx]), yOf(st.values[lastIdx]), 2.6, 0, Math.PI * 2);
        tempCtx.fill();
      }
    }
    tempCtx.globalAlpha = 1.0;
  });
}

var _tempResizeObs = null;
if (typeof ResizeObserver !== 'undefined' && tempCanvas && tempCanvas.parentElement) {
  _tempResizeObs = new ResizeObserver(function() { scheduleTempDraw(); });
  _tempResizeObs.observe(tempCanvas.parentElement);
} else if (tempCanvas) {
  window.addEventListener('resize', scheduleTempDraw);
}
</script>
</body>
</html>"""


# ---------------------------------------------------------------------------
# Placeholder JPEG (shown when camera has no frames yet)
# ---------------------------------------------------------------------------

def _placeholder_jpeg() -> bytes:
    try:
        import cv2
        import numpy as np
        img = np.zeros((352, 640, 3), dtype=np.uint8)
        cv2.putText(img, "Waiting for camera...", (200, 185),
                     cv2.FONT_HERSHEY_SIMPLEX, 0.7, (100, 100, 100), 1, cv2.LINE_AA)
        _, buf = cv2.imencode(".jpg", img)
        return buf.tobytes()
    except Exception:
        return b""


def _depth_frame_to_jpeg(depth_frame) -> bytes | None:
    """Best-effort depth colorization for web preview fallback."""
    try:
        import cv2
        import numpy as np
    except Exception:
        return None
    if depth_frame is None:
        return None
    try:
        valid_mask = depth_frame > 0
        if not valid_mask.any():
            return None
        max_mm = min(float(np.max(depth_frame[valid_mask])), 10000.0)
        norm = np.zeros_like(depth_frame, dtype=np.uint8)
        if max_mm > 0:
            norm[valid_mask] = (
                np.clip(depth_frame[valid_mask].astype(np.float32) / max_mm, 0, 1) * 255
            ).astype(np.uint8)
        colorized = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
        colorized = cv2.resize(colorized, (320, 240), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", colorized, [cv2.IMWRITE_JPEG_QUALITY, 50])
        return buf.tobytes() if ok else None
    except Exception:
        return None


# Raw depth snapshots for offline study of the obstacle corridor (2026-09-26:
# phantom 0.6-0.9 m obstacles in front of an iron gate and lap siding).
DEPTH_SNAPSHOT_DIR = Path(__file__).resolve().parents[2] / "logs" / "depth_snapshots"
# About 0.3-0.5 MB per file; refuse new captures past this many files.
MAX_DEPTH_SNAPSHOT_FILES = 200
# One capture at a time: overlapping POSTs would share filename stamps.
_DEPTH_SNAPSHOT_LOCK = threading.Lock()


def _capture_depth_snapshot(oak_reader) -> dict | None:
    """Copy the reader's latest raw depth frame and its context.

    Returns the arrays for ``numpy.savez_compressed``, or None when the
    reader has no depth frame yet. Uses only the reader's thread-safe
    getters. The reader replaces its frame on each poll and never writes
    into it; the copy here is defensive.
    """
    import dataclasses

    import numpy as np

    frame = oak_reader.get_latest_depth_frame()
    if frame is None:
        return None
    depth = np.array(frame, dtype=np.uint16, copy=True)
    h, w = depth.shape[:2]
    try:
        intrinsics = [float(v) for v in oak_reader.get_intrinsics(w, h)]
    except Exception:
        intrinsics = None
    persons = []
    for p in oak_reader.get_person_detections():
        persons.append({
            "bbox": [float(v) for v in getattr(p, "bbox", ()) or ()],
            "x_m": float(getattr(p, "x_m", 0.0)),
            "z_m": float(getattr(p, "z_m", 0.0)),
            "confidence": float(getattr(p, "confidence", 0.0)),
            "track_id": getattr(p, "track_id", None),
            "depth_status": getattr(p, "depth_status", None),
        })
    stats = oak_reader.get_depth_stats()
    stats_d = dataclasses.asdict(stats) if dataclasses.is_dataclass(stats) else {}
    rgb_jpeg = b""
    rgb, _rgb_ts = oak_reader.get_latest_rgb_frame()
    if rgb is not None:
        try:
            import cv2
            ok, buf = cv2.imencode(".jpg", rgb, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                rgb_jpeg = buf.tobytes()
        except Exception:
            rgb_jpeg = b""
    meta = {
        "wall_time": time.time(),
        "shape": [int(h), int(w)],
        "intrinsics": intrinsics,
        "persons": persons,
        "depth_stats": stats_d,
    }
    return {
        "depth": depth,
        "rgb_jpeg": np.frombuffer(rgb_jpeg, dtype=np.uint8),
        "meta": np.array(json.dumps(meta)),
    }


def sse_detection_dict(d) -> dict:
    """Serialize one PersonDetection for the /api/telemetry SSE `detections` array.

    Pure function extracted so tests can exercise the exact production
    serialization instead of a hand-maintained mirror.
    """
    return {
        "x_m": round(d.x_m, 2), "z_m": round(d.z_m, 2),
        "conf": round(d.confidence, 2), "track_id": d.track_id,
    }


# ---------------------------------------------------------------------------
# Streaming connection caps
# ---------------------------------------------------------------------------
#
# Every live MJPEG stream (/stream/rgb, /stream/depth) and every SSE subscriber
# (/api/telemetry) pins a Flask worker thread that wakes several times a second
# to fan out a JPEG frame (the depth *fallback* even re-encodes per client) or
# serialize the telemetry blob. On the Pi 5 those threads compete with the
# control loop, so a handful of forgotten browser tabs can measurably degrade
# autonomy. We cap concurrent *streaming* clients and turn excess connections
# away with 503 + Retry-After instead of letting them pile up. The MJPEG cap is
# a single shared pool across rgb+depth because that is what actually costs the
# host (one dashboard tab opens BOTH, i.e. 2 slots). Plain request/response
# routes (/api/ups, /api/recordings, ...) are bounded already and are
# deliberately NOT capped, so the /debug board's UPS polling always works even
# when the SSE budget is exhausted.

MAX_MJPEG_CLIENTS = 5    # shared across /stream/rgb + /stream/depth; one dashboard tab = 2 slots, so 5 allows two full dashboards (phone + desktop) + one spare
MAX_SSE_CLIENTS = 6      # concurrent /api/telemetry subscribers
STREAM_CAP_RETRY_AFTER_S = 5


class _StreamClientCap:
    """Thread-safe concurrent-client limiter for a streaming endpoint.

    ``acquire(endpoint)`` atomically checks the cap and, if there is room,
    reserves a slot and returns a single-use ``release`` callable; if the cap
    is already reached it returns ``None`` so the caller can answer 503 without
    ever reserving a slot. The returned ``release`` is idempotent, so it is
    safe to wire it to BOTH the streaming generator's ``finally`` (frees the
    slot when a client dies mid-stream) and the Flask response's
    ``call_on_close`` (frees it when the response is torn down before the
    generator ever iterates) without double-counting — whichever fires first
    wins and the rest are no-ops. That belt-and-suspenders is what makes the
    counter leak-proof regardless of how the connection ends.
    """

    def __init__(self, cap: int, name: str) -> None:
        self._cap = int(cap)
        self._name = name
        self._lock = threading.Lock()
        self._count = 0

    def acquire(self, endpoint: str):
        with self._lock:
            if self._count >= self._cap:
                logger.warning(
                    "%s cap reached (%d/%d) — refusing %s with 503",
                    self._name, self._count, self._cap, endpoint,
                )
                return None
            self._count += 1
            count = self._count
        logger.info("%s slot acquired by %s (%d/%d in use)",
                    self._name, endpoint, count, self._cap)

        released = threading.Event()

        def release() -> None:
            # Idempotent: only the first caller actually decrements.
            if released.is_set():
                return
            with self._lock:
                if released.is_set():
                    return
                released.set()
                if self._count > 0:
                    self._count -= 1
                remaining = self._count
            logger.info("%s slot released by %s (%d/%d in use)",
                        self._name, endpoint, remaining, self._cap)

        return release

    @property
    def count(self) -> int:
        with self._lock:
            return self._count

    @property
    def cap(self) -> int:
        return self._cap


def _stream_cap_response(kind: str, cap: int) -> "Response":
    """Build the 503 an over-cap streaming client receives.

    Carries a ``Retry-After`` header so well-behaved clients back off instead
    of hammering, plus a JSON body naming which cap was hit.
    """
    body = json.dumps({
        "error": "stream client cap reached",
        "kind": kind,
        "cap": cap,
        "retry_after_s": STREAM_CAP_RETRY_AFTER_S,
    })
    resp = Response(body, status=503, content_type="application/json")
    resp.headers["Retry-After"] = str(STREAM_CAP_RETRY_AFTER_S)
    return resp


# ---------------------------------------------------------------------------
# Flask app factory
# ---------------------------------------------------------------------------

def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle metres. Both points are already schema-validated."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlmb = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlmb / 2.0) ** 2
    return 2.0 * _EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def _path_xy_length_m(points) -> float:
    total = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def _segment_distance_m(seg) -> float:
    """Planned length of one leg. Missing geometry is 0, not a guess."""
    if seg.type == DRIVE_RTK:
        pts = seg.waypoints
        return sum(
            _haversine_m(pts[i].lat, pts[i].lon, pts[i + 1].lat, pts[i + 1].lon)
            for i in range(len(pts) - 1)
        )
    if (
        seg.type == GATE_PASS
        and seg.clear_lat is not None
        and seg.clear_lon is not None
        and seg.stage_lat is not None
        and seg.stage_lon is not None
    ):
        return _haversine_m(seg.stage_lat, seg.stage_lon, seg.clear_lat, seg.clear_lon)
    if seg.distance_m is not None:
        return float(seg.distance_m)
    if seg.path_xy:
        return _path_xy_length_m(seg.path_xy)
    return 0.0


def _safety_flags(seg) -> list[str]:
    flags: list[str] = []
    if seg.type == EXIT_INDOOR:
        flags.append("charger_lead_unplugged_required")
    if seg.type in (EXIT_INDOOR, ENTER_INDOOR) and seg.distance_m is None:
        flags.append("missing_distance_m")
    if seg.type == GATE_PASS and seg.start_mode == "operator":
        flags.append("operator_go_required")
    if seg.type == LOCK_RUN:
        flags.append("displacement_lock_forced_off")
    if seg.type == BRIDGE_CROSS:
        flags.append("no_detour")
        flags.append("no_in_place_pivot")
        if seg.distance_m is None and not seg.waypoints:
            flags.append("missing_bridge_geometry")
    return flags


def _review_warnings(seg) -> list[str]:
    """Human review items. A forced-off safety lock is not one of them."""
    warnings: list[str] = []
    if seg.type == EXIT_INDOOR:
        warnings.append(
            f"{seg.id}: unplug the charger lead and open the garage door before START"
        )
    if seg.type in (EXIT_INDOOR, ENTER_INDOOR) and seg.distance_m is None:
        warnings.append(f"{seg.id}: indoor leg has no distance_m")
    if seg.type == GATE_PASS and seg.start_mode == "operator":
        warnings.append(f"{seg.id}: gate waits for an operator GO")
    if seg.type == BRIDGE_CROSS and seg.distance_m is None and not seg.waypoints:
        warnings.append(f"{seg.id}: bridge has no distance_m and no waypoints")
    return warnings


def _round_m(metres: float) -> float:
    return round(float(metres), 3)


def _dry_run_advance_input(seg, now: float, *, awaiting: bool) -> RouteMissionInput:
    """One offline tick. Completes the current leg, or sends the gate GO."""
    common = dict(
        now=now,
        armed=True,
        rc_live=True,
        sticks_neutral=True,
        charger_lead_unplugged_confirmed=True,
    )
    if awaiting:
        return RouteMissionInput(request=RouteMissionRequest.OPERATOR_GO, **common)
    if seg.type == DRIVE_RTK:
        return RouteMissionInput(
            active_mode="WAYPOINT_NAV", waypoint_completed=True, **common
        )
    if seg.type == GATE_PASS:
        return RouteMissionInput(
            active_mode="GATE_PASS",
            gate_pass_state="COMPLETE",
            gate_pass_exit_reason="complete",
            **common,
        )
    if seg.type in (EXIT_INDOOR, ENTER_INDOOR):
        return RouteMissionInput(
            active_mode=seg.type, local_path_state="COMPLETE", **common
        )
    if seg.type == LOCK_RUN:
        return RouteMissionInput(
            active_mode="LOCK_RUN",
            lock_run_state="COMPLETE",
            lock_run_heading_locked=True,
            displacement_lock_enabled=False,
            **common,
        )
    if seg.type == BRIDGE_CROSS:
        return RouteMissionInput(
            active_mode="BRIDGE_CROSS",
            bridge_verdict="SAFE",
            bridge_completed=True,
            **common,
        )
    return RouteMissionInput(**common)


def dry_run_route(route) -> dict:
    """Offline preflight. Ticks RouteMission only. No controller, no motors.

    A leg the supervisor can walk is still ``NEEDS_REVIEW`` when a person has
    to unplug the charger, open a gate, or the file is missing a length.
    """
    mission = RouteMission(route)
    now = 0.0
    out = mission.tick(RouteMissionInput(
        now=now,
        request=RouteMissionRequest.START,
        armed=True,
        rc_live=True,
        sticks_neutral=True,
        charger_lead_unplugged_confirmed=True,
    ))
    legs: list[dict] = []
    recorded: set[int] = set()

    def note(tick_out) -> None:
        idx = mission.segment_index
        if idx in recorded or not (0 <= idx < len(route.segments)):
            return
        recorded.add(idx)
        seg = route.segments[idx]
        legs.append({
            "index": idx,
            "id": seg.id,
            "type": seg.type,
            "distance_m": _round_m(_segment_distance_m(seg)),
            "action": tick_out.action,
            "safety_flags": _safety_flags(seg),
        })

    note(out)
    steps = 0
    limit = max(8, len(route.segments) * 6)
    while mission.state is RouteMissionState.RUNNING and steps < limit:
        steps += 1
        idx = mission.segment_index
        if not (0 <= idx < len(route.segments)):
            break
        now += 0.1
        out = mission.tick(_dry_run_advance_input(
            route.segments[idx], now, awaiting=bool(mission.awaiting_operator_go),
        ))
        note(out)

    warnings: list[str] = []
    for seg in route.segments:
        warnings.extend(_review_warnings(seg))
    snap = mission.snapshot()
    if snap.get("state") != RouteMissionState.COMPLETE.value:
        warnings.append(
            "dry_run_stopped: "
            + str(snap.get("pause_reason") or snap.get("abort_reason") or snap.get("state"))
        )
    elif len(recorded) != len(route.segments):
        warnings.append("dry_run_stopped: did_not_walk_every_leg")

    total = _round_m(sum(_segment_distance_m(seg) for seg in route.segments))
    return {
        "ok": True,
        "name": route.name,
        "legs": legs,
        "segment_sequence": [seg.type for seg in route.segments],
        "total_distance_m": total,
        "counts": {
            "indoor": sum(1 for seg in route.segments if seg.type in (EXIT_INDOOR, ENTER_INDOOR)),
            "bridge": sum(1 for seg in route.segments if seg.type == BRIDGE_CROSS),
            "gate": sum(1 for seg in route.segments if seg.type == GATE_PASS),
        },
        "warnings": warnings,
        "verdict": "NEEDS_REVIEW" if warnings else "READY",
    }


def _route_json_path(filename) -> Path | None:
    """A single ``*.json`` file inside ``_ROUTE_DIR``, or None.

    The original string has to be the filename. ``..``, a slash, or a
    symlink that resolves outside the directory is rejected.
    """
    if not isinstance(filename, str) or not filename or filename != Path(filename).name:
        return None
    if filename in (".", "..") or ".." in filename or "/" in filename or "\\" in filename:
        return None
    if not filename.endswith(".json") or filename == ".json":
        return None
    root = _ROUTE_DIR.resolve()
    path = (root / filename).resolve()
    try:
        path.relative_to(root)
    except ValueError:
        return None
    return path


def _parse_route_target(target):
    """Validated route, or None when the target is not a readable route_v2."""
    try:
        if isinstance(target, Path):
            return parse_route_v2(json.loads(target.read_text()))
        if isinstance(target, dict):
            return parse_route_v2(target)
    except (OSError, json.JSONDecodeError, RouteSchemaError, TypeError, ValueError):
        return None
    return None


def _invoke_start_route_mission(controller, target, confirmed: bool):
    """Forward the confirm flag only when this controller accepts it.

    The control-thread worker may not have the kwarg yet. A ``TypeError``
    from passing it falls back to the one-argument call.
    """
    fn = controller.start_route_mission
    pass_kw = False
    try:
        params = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        params = None
    if params is None:
        pass_kw = True
    else:
        pass_kw = _CHARGER_LEAD_CONFIRM in params or any(
            p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values()
        )
    if pass_kw:
        try:
            return fn(target, **{_CHARGER_LEAD_CONFIRM: confirmed})
        except TypeError:
            return fn(target)
    return fn(target)


def create_app(recorder, config: OakWebViewerConfig, controller=None, oak_reader=None,
               estop_check=None, charge_manager=None) -> Flask:  # recorder may be None
    """Create the Flask app wired to the given OakRecorder and Controller instances.

    ``estop_check``: optional zero-arg callable returning True while the
    /drive TeleopSession's e-stop is latched. When it returns True, autonomy
    activation (``/api/follow_me``) refuses with 409 rather than silently
    fighting a driver who just hit the physical e-stop. ``None`` (the
    default, e.g. when /drive fails to load) means "no session gate" —
    behavior is unchanged from before this check existed.
    """
    if Flask is None:
        raise ImportError("Flask is required for the web viewer: pip install flask")

    app = Flask(__name__)
    app.config["PROPAGATE_EXCEPTIONS"] = False
    placeholder = _placeholder_jpeg()
    # Per-app streaming budgets (read the module caps at build time so tests can
    # monkeypatch them before create_app). Fresh counters per app keep test
    # isolation clean — each app instance has its own pool.
    mjpeg_cap = _StreamClientCap(MAX_MJPEG_CLIENTS, "MJPEG stream")
    sse_cap = _StreamClientCap(MAX_SSE_CLIENTS, "SSE telemetry")
    rec_cache_lock = threading.Lock()
    rec_cache: list[dict] = []
    rec_cache_ts = 0.0
    rec_cache_ttl_s = 5.0

    def _teleop_estopped() -> bool:
        if estop_check is None:
            return False
        try:
            return bool(estop_check())
        except Exception:
            return False

    # -- Dashboard -----------------------------------------------------------

    @app.route("/")
    def index():
        return Response(_DASHBOARD_HTML, content_type="text/html")

    # -- Debug status board (read-only) --------------------------------------

    @app.route("/debug")
    def debug_board():
        return Response(_DEBUG_HTML, content_type="text/html")

    @app.route("/api/ups")
    def api_ups():
        """UPS snapshot from the separate power daemon's status file.

        Read-only: reads /run/walle-power/status.json (via
        read_ups_status, which never raises). Returns 200 even when the file is missing/stale/corrupt so the
        debug page can render an UNAVAILABLE/STALE state instead of erroring.
        """
        return Response(json.dumps(read_ups_status()), content_type="application/json")

    @app.route("/api/torque_guard")
    def api_torque_guard():
        """Read-only shadow-detector snapshot. Never arms, never cuts motors."""
        getter = getattr(controller, "get_torque_guard_status", None) if controller is not None else None
        if not callable(getter):
            return Response(
                json.dumps({"enabled": False, "available": False}),
                content_type="application/json",
            )
        try:
            body = getter()
        except Exception:
            body = {"enabled": False, "available": False}
        if not isinstance(body, dict):
            body = {"enabled": False, "available": False}
        return Response(json.dumps(body), content_type="application/json")

    # -- MJPEG streams -------------------------------------------------------

    def _mjpeg_generator(get_jpeg_fn, fps: float = 10.0, stream_name: str | None = None,
                          on_close=None):
        interval = 1.0 / fps
        try:
            if recorder is not None and stream_name is not None and hasattr(recorder, "set_stream_client_connected"):
                recorder.set_stream_client_connected(stream_name, True)
            while True:
                jpeg = get_jpeg_fn()
                frame = jpeg if jpeg else placeholder
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
                )
                time.sleep(interval)
        finally:
            if recorder is not None and stream_name is not None and hasattr(recorder, "set_stream_client_connected"):
                recorder.set_stream_client_connected(stream_name, False)
            # Free the connection-cap slot when the client dies mid-stream
            # (GeneratorExit) or the stream otherwise ends. Idempotent with the
            # response's call_on_close, so double-firing never over-decrements.
            if on_close is not None:
                on_close()

    def _mjpeg_response(get_jpeg_fn, fps, stream_name, endpoint):
        """Cap-enforced MJPEG Response, or 503 when the shared pool is full."""
        release = mjpeg_cap.acquire(endpoint)
        if release is None:
            return _stream_cap_response("mjpeg", mjpeg_cap.cap)
        resp = Response(
            _mjpeg_generator(get_jpeg_fn, fps=fps, stream_name=stream_name,
                             on_close=release),
            mimetype="multipart/x-mixed-replace; boundary=frame",
        )
        # Belt-and-suspenders: also release if the response is torn down before
        # the generator ever iterates (never-entered leak window).
        resp.call_on_close(release)
        return resp

    @app.route("/stream/rgb")
    def stream_rgb():
        if recorder is None:
            return Response(placeholder, mimetype="image/jpeg")
        return _mjpeg_response(
            recorder.get_latest_annotated_jpeg,
            fps=max(0.5, float(getattr(config, "rgb_stream_fps", 6.0))),
            stream_name="rgb",
            endpoint="/stream/rgb",
        )

    @app.route("/stream/depth")
    def stream_depth():
        def _get_depth_jpeg():
            jpeg = recorder.get_latest_depth_jpeg() if recorder is not None else None
            if jpeg:
                return jpeg
            # Fallback: colorize latest raw depth frame directly from the OAK reader.
            if oak_reader is not None:
                try:
                    return _depth_frame_to_jpeg(oak_reader.get_latest_depth_frame())
                except Exception:
                    return None
            return None
        return _mjpeg_response(
            _get_depth_jpeg,
            fps=max(0.5, float(getattr(config, "depth_stream_fps", 3.0))),
            stream_name="depth",
            endpoint="/stream/depth",
        )

    # -- Telemetry SSE -------------------------------------------------------

    def _finite_or_none(v, ndigits=3):
        """Round a float for JSON; replace inf/nan with None."""
        if v is None:
            return None
        import math
        if not math.isfinite(v):
            return None
        return round(v, ndigits)

    def _sse_generator(on_close=None):
      try:
        while True:
            t = recorder.get_latest_telemetry() if recorder is not None else None
            if t is not None:
                obj = {
                    "mode": t.mode,
                    "throttle_scale": _finite_or_none(t.throttle_scale, 3),
                    "obstacle_distance_m": _finite_or_none(t.obstacle_distance_m, 3),
                    "motor_left": t.motor_left,
                    "motor_right": t.motor_right,
                    "is_armed": t.is_armed,
                    "emergency_active": getattr(t, "emergency_active", None),
                    "charger_inhibit": t.charger_inhibit,
                    "num_persons": len(t.person_detections),
                    "recording_state": recorder.recording_state if recorder is not None else "disabled",
                    "follow_tracking": t.follow_tracking,
                    "follow_target_x_m": round(t.follow_target_x_m, 2) if t.follow_target_x_m is not None else None,
                    "follow_target_z_m": round(t.follow_target_z_m, 2) if t.follow_target_z_m is not None else None,
                    "detections": [
                        sse_detection_dict(d) for d in t.person_detections
                    ],
                    "gps_lat": round(t.gps_lat, 7) if t.gps_lat is not None else None,
                    "gps_lon": round(t.gps_lon, 7) if t.gps_lon is not None else None,
                    "gps_alt_m": round(t.gps_alt_m, 1) if t.gps_alt_m is not None else None,
                    "gps_fix": t.gps_fix,
                    "gps_sats": t.gps_sats,
                    "gps_hdop": round(t.gps_hdop, 2) if t.gps_hdop is not None else None,
                    "gps_diff_age_s": round(t.gps_diff_age_s, 2) if t.gps_diff_age_s is not None else None,
                    "gps_station_id": t.gps_station_id,
                    "bms_voltage_v": _finite_or_none(getattr(t, "bms_voltage_v", None), 2),
                    "bms_current_a": _finite_or_none(getattr(t, "bms_current_a", None), 1),
                    "bms_soc_pct": _finite_or_none(getattr(t, "bms_soc_pct", None), 1),
                    "bms_cell_delta_mv": getattr(t, "bms_cell_delta_mv", None),
                    "bms_temp_max_c": _finite_or_none(getattr(t, "bms_temp_max_c", None), 1),
                    "bms_temp_min_c": _finite_or_none(getattr(t, "bms_temp_min_c", None), 1),
                    "bms_connected": getattr(t, "bms_connected", None),
                    "bms_charging": getattr(t, "bms_charging", None),
                    "bms_discharge_fet_on": getattr(t, "bms_discharge_fet_on", None),
                    "bms_link_state": getattr(t, "bms_link_state", None),
                    "bms_data_age_s": _finite_or_none(getattr(t, "bms_data_age_s", None), 1),
                    "imu_heading_deg": round(t.imu_heading_deg, 1) if t.imu_heading_deg is not None else None,
                    "vesc_left_rpm": getattr(t, "vesc_left_rpm", None),
                    "vesc_right_rpm": getattr(t, "vesc_right_rpm", None),
                    "vesc_actual_speed_mps": _finite_or_none(getattr(t, "vesc_actual_speed_mps", None), 3),
                    "vesc_rx_frame_count": getattr(t, "vesc_rx_frame_count", 0),
                    "vesc_rx_parse_error_count": getattr(t, "vesc_rx_parse_error_count", 0),
                    "vesc_rx_recv_error_count": getattr(t, "vesc_rx_recv_error_count", 0),
                    "vesc_rx_reopen_count": getattr(t, "vesc_rx_reopen_count", 0),
                    "vesc_rx_last_frame_age_s": _finite_or_none(getattr(t, "vesc_rx_last_frame_age_s", None), 3),
                    "vesc_pack_low_latched": bool(getattr(t, "vesc_pack_low_latched", False)),
                    "vesc_left_status_age_s": _finite_or_none(getattr(t, "vesc_left_status_age_s", None), 3),
                    "vesc_right_status_age_s": _finite_or_none(getattr(t, "vesc_right_status_age_s", None), 3),
                    "vesc_rx_thread_alive": getattr(t, "vesc_rx_thread_alive", None),
                    "vesc_left_temp_c": _finite_or_none(getattr(t, "vesc_left_temp_c", None), 1),
                    "vesc_right_temp_c": _finite_or_none(getattr(t, "vesc_right_temp_c", None), 1),
                    "vesc_left_motor_temp_c": _finite_or_none(getattr(t, "vesc_left_motor_temp_c", None), 1),
                    "vesc_right_motor_temp_c": _finite_or_none(getattr(t, "vesc_right_motor_temp_c", None), 1),
                    "pi_cpu_temp_c": read_pi_cpu_temp_c(),
                    "wp_index": getattr(t, "wp_index", None),
                    "wp_total": getattr(t, "wp_total", None),
                    "wp_name": getattr(t, "wp_name", None),
                    "wp_bearing_deg": _finite_or_none(getattr(t, "wp_bearing_deg", None), 1),
                    "wp_distance_m": _finite_or_none(getattr(t, "wp_distance_m", None), 2),
                    # waypoint_nav_ui reads these two at the top level.
                    "wp_heading_error_deg": _finite_or_none(
                        getattr(t, "wp_heading_error_deg", None), 1
                    ),
                    "nav_state": getattr(t, "nav_state", None),
                    "wp_completed": getattr(t, "wp_completed", None),
                    "heading_offset_deg": _finite_or_none(getattr(t, "heading_offset_deg", None), 1),
                    "heading_offset_locked": getattr(t, "heading_offset_locked", None),
                    "heading_offset_frozen": getattr(t, "heading_offset_frozen", None),
                    "heading_offset_refining": getattr(t, "heading_offset_refining", None),
                    "corrected_heading_deg": _finite_or_none(
                        getattr(t, "corrected_heading_deg", None), 1
                    ),
                    "heading_align": {
                        "enabled": bool(getattr(t, "heading_align_enabled", False)),
                        "locked": bool(getattr(t, "heading_offset_locked", False)),
                        "frozen": bool(getattr(t, "heading_offset_frozen", False)),
                        "refining": bool(getattr(t, "heading_offset_refining", False)),
                        "offset_deg": _finite_or_none(getattr(t, "heading_offset_deg", None), 1),
                        "corrected_heading_deg": _finite_or_none(
                            getattr(t, "corrected_heading_deg", None), 1
                        ),
                        "last_cog_deg": _finite_or_none(
                            getattr(t, "heading_align_last_cog_deg", None), 1
                        ),
                    },
                }
                # Follow-Me visualization fields
                obj["follow_mode"] = getattr(t, "follow_mode", None)
                obj["pursuit_mode"] = getattr(t, "pursuit_mode", None)
                obj["trail_length"] = getattr(t, "trail_length", None)
                obj["trail_distance_m"] = _finite_or_none(getattr(t, "trail_distance_m", None), 2)
                obj["trail_rejected_jump_count"] = getattr(t, "trail_rejected_jump_count", None)
                obj["trail_rejected_speed_count"] = getattr(t, "trail_rejected_speed_count", None)
                obj["trail_curvature_at_lookahead"] = _finite_or_none(getattr(t, "trail_curvature_at_lookahead", None), 4)
                obj["target_confidence"] = _finite_or_none(getattr(t, "target_confidence", None), 2)
                obj["target_lateral_offset"] = _finite_or_none(getattr(t, "target_lateral_offset", None), 3)
                obj["target_track_id"] = getattr(t, "target_track_id", None)
                obj["hysteresis_count"] = getattr(t, "hysteresis_count", 0)
                obj["hysteresis_max"] = getattr(t, "hysteresis_max", 3)
                obj["extrapolation_active"] = getattr(t, "extrapolation_active", False)
                obj["extrapolation_count"] = getattr(t, "extrapolation_count", 0)
                obj["trail_points_xy"] = getattr(t, "trail_points_xy", None)
                obj["lookahead_point_xy"] = getattr(t, "lookahead_point_xy", None)
                obj["robot_pose_x"] = _finite_or_none(getattr(t, "robot_pose_x", None), 3)
                obj["robot_pose_y"] = _finite_or_none(getattr(t, "robot_pose_y", None), 3)
                obj["robot_pose_theta"] = _finite_or_none(getattr(t, "robot_pose_theta", None), 4)
                obj["consume_radius_m"] = _finite_or_none(getattr(t, "consume_radius_m", None), 3)
                obj["odom_x"] = _finite_or_none(getattr(t, "odom_x", None), 3)
                obj["odom_y"] = _finite_or_none(getattr(t, "odom_y", None), 3)
                obj["odom_theta_deg"] = _finite_or_none(getattr(t, "odom_theta_deg", None), 1)
                obj["speed_offset"] = _finite_or_none(getattr(t, "speed_offset", None), 1)
                obj["steer_offset"] = _finite_or_none(getattr(t, "steer_offset", None), 1)
                obj["netting_mute"] = getattr(t, "netting_mute", None)
                obj["gate_pass"] = _gate_pass_status()
                if oak_reader is not None:
                    try:
                        get_health = getattr(oak_reader, "get_health", None)
                        if callable(get_health):
                            obj["camera_health"] = get_health()
                    except Exception:
                        obj["camera_health"] = None
                # Live streaming-cap gauges (two atomic int reads — trivially
                # cheap) so the /debug board can show why a stream got 503'd.
                obj["stream_clients"] = {
                    "mjpeg": mjpeg_cap.count,
                    "mjpeg_max": mjpeg_cap.cap,
                    "sse": sse_cap.count,
                    "sse_max": sse_cap.cap,
                }
                yield f"data: {json.dumps(obj)}\n\n"
            telemetry_hz = max(0.5, float(getattr(config, "telemetry_hz", 4.0)))
            time.sleep(1.0 / telemetry_hz)
      finally:
        # Free the SSE cap slot on client disconnect (GeneratorExit) or any
        # other end. Idempotent with the response's call_on_close.
        if on_close is not None:
            on_close()

    # -- Charger plug (Kasa plug on the charger, pi_app/control/charge_manager.py) --

    @app.route("/api/charger")
    def api_charger():
        """Charger plug status: mode, plug state, the last decision and its inputs."""
        if charge_manager is None:
            return Response(json.dumps({"available": False,
                                        "reason": "charger plug manager not running"}),
                            content_type="application/json")
        body = charge_manager.get_status()
        body["available"] = True
        return Response(json.dumps(body), content_type="application/json")

    @app.route("/api/charger/mode", methods=["POST"])
    @local_peer_required
    def api_charger_mode():
        """Operator mode: JSON {"mode": "hold"|"full"|"on"|"off"}. Applies at once."""
        if charge_manager is None:
            return Response(json.dumps({"error": "charger plug manager not running"}), status=503,
                            content_type="application/json")
        payload = request.get_json(silent=True)
        mode = payload.get("mode") if isinstance(payload, dict) else None
        ok, reason = charge_manager.set_mode(mode)
        body = {"ok": bool(ok), "reason": reason, "mode": mode}
        return Response(json.dumps(body), status=200 if ok else 400,
                        content_type="application/json")

    @app.route("/api/charger/clear_fault", methods=["POST"])
    @local_peer_required
    def api_charger_clear_fault():
        """Operator: clear a latched charger fault. It latches again if the cause persists."""
        if charge_manager is None:
            return Response(json.dumps({"error": "charger plug manager not running"}), status=503,
                            content_type="application/json")
        ok, reason = charge_manager.clear_fault()
        return Response(json.dumps({"ok": bool(ok), "reason": reason}), status=200 if ok else 409,
                        content_type="application/json")

    @app.route("/api/telemetry")
    def api_telemetry():
        release = sse_cap.acquire("/api/telemetry")
        if release is None:
            return _stream_cap_response("sse", sse_cap.cap)
        resp = Response(_sse_generator(on_close=release), mimetype="text/event-stream")
        resp.call_on_close(release)
        return resp

    # -- Follow Me toggle API ------------------------------------------------

    @app.route("/api/follow_me", methods=["POST"])
    @local_peer_required
    def api_follow_me_toggle():
        """Start or stop FOLLOW_ME.

        JSON {"on": true|false} states the intent (the /drive page and the
        dashboard send it): a stop never starts FOLLOW_ME, and a start never
        stops it, whatever the shown mode was when the button was tapped. No
        body keeps the old toggle. A stop is never refused (not even under the
        /drive e-stop latch); a start needs MANUAL and no latched e-stop.
        """
        if controller is None:
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        payload = request.get_json(silent=True)
        want = payload.get("on") if isinstance(payload, dict) else None
        if want is not None and not isinstance(want, bool):
            return Response(json.dumps({"error": 'JSON body {"on": true|false} required'}),
                            status=400, content_type="application/json")
        t = recorder.get_latest_telemetry() if recorder is not None else None
        mode = t.mode if t else "MANUAL"
        live_mode = getattr(controller, "_mode", None)
        if isinstance(live_mode, str):
            mode = live_mode  # the controller's own mode, not a recorder snapshot
        if want is None:
            want = mode != "FOLLOW_ME"
        if not want:
            if mode == "FOLLOW_ME":
                controller.deactivate_follow_me()
                return Response(json.dumps({"mode": "MANUAL", "action": "deactivated"}),
                                content_type="application/json")
            return Response(json.dumps({"mode": mode, "action": "none"}),
                            content_type="application/json")
        if mode == "FOLLOW_ME":
            return Response(json.dumps({"mode": mode, "action": "none"}),
                            content_type="application/json")
        if _teleop_estopped():
            return Response(
                json.dumps({"error": "teleop session e-stop latched", "mode": mode}),
                status=409, content_type="application/json")
        if mode != "MANUAL":
            return Response(
                json.dumps({"error": "stop %s first" % mode, "mode": mode}),
                status=409, content_type="application/json")
        ok = controller.activate_follow_me()
        if ok:
            return Response(json.dumps({"mode": "FOLLOW_ME", "action": "activated"}),
                            content_type="application/json")
        return Response(json.dumps({"error": "must be armed with target present", "mode": mode}),
                        status=400, content_type="application/json")

    # -- /drive app status (read-only, 2026-11-28) ---------------------------

    def _follow_refusal():
        """Last refused RC FOLLOW_ME start (controller), or None. Never raises."""
        fn = getattr(controller, "get_follow_me_refusal", None) if controller is not None else None
        if not callable(fn):
            return None
        try:
            r = fn()
        except Exception:
            return None
        return r if isinstance(r, dict) else None

    def _stop_hold_brief():
        """Person stop hold, the fields the phone shows, or None. Never raises."""
        fn = getattr(oak_reader, "get_person_stop_hold", None) if oak_reader is not None else None
        if not callable(fn):
            return None
        try:
            s = fn()
        except Exception:
            return None
        if not isinstance(s, dict):
            return None
        return {
            "active": bool(s.get("active")),
            "operator_only": bool(s.get("operator_only")),
            "operator_only_reason": s.get("operator_only_reason") or "",
            "animal_seen": bool(s.get("animal_seen")),
        }

    def _blind_depth_brief():
        """Blind-depth floor, the fields the phone shows, or None. Never raises."""
        fn = getattr(controller, "get_blind_depth_status", None) if controller is not None else None
        if not callable(fn):
            return None
        try:
            s = fn()
        except Exception:
            return None
        if not isinstance(s, dict):
            return None
        return {
            "applied": bool(s.get("applied")),
            "engaged": bool(s.get("engaged")),
            "corridor_valid_pct": s.get("corridor_valid_pct"),
        }

    @app.route("/api/drive/robot")
    def api_drive_robot():
        """Small status for the /drive app's MORE panel: mode, follow-me,
        netting mute, GPS/RTK, waypoint run. Read-only; no SSE slot used."""
        t = recorder.get_latest_telemetry() if recorder is not None else None
        if t is None:
            return Response(json.dumps({"available": False}), content_type="application/json")
        ts = getattr(t, "timestamp", None)
        age = None
        if isinstance(ts, (int, float)):
            age = _finite_or_none(max(0.0, time.time() - float(ts)), 1)
        mode = t.mode
        live_mode = getattr(controller, "_mode", None) if controller is not None else None
        if isinstance(live_mode, str):
            mode = live_mode  # the controller's own mode; the snapshot can lag a tick
        body = {
            "available": True,
            "age_s": age,
            "mode": mode,
            "is_armed": bool(t.is_armed),
            "emergency_active": getattr(t, "emergency_active", None),
            "charger_inhibit": getattr(t, "charger_inhibit", None),
            "phone_estop_latched": _teleop_estopped(),
            "follow": {
                "tracking": bool(t.follow_tracking),
                "num_persons": len(t.person_detections or []),
                "target_z_m": _finite_or_none(t.follow_target_z_m, 2),
                "target_x_m": _finite_or_none(t.follow_target_x_m, 2),
            },
            "netting_mute": getattr(t, "netting_mute", None),
            "gate_pass": _gate_pass_status(),
            # Why FOLLOW_ME is not starting or not driving (2026-11-28).
            "follow_refused": _follow_refusal(),
            "stop_hold": _stop_hold_brief(),
            # The autonomous modes crawl: the depth corridor sees too little (2026-12-17).
            "blind_depth": _blind_depth_brief(),
            "gps": {
                "fix": t.gps_fix,
                "sats": t.gps_sats,
                "hdop": _finite_or_none(t.gps_hdop, 2),
                "diff_age_s": _finite_or_none(t.gps_diff_age_s, 2),
            },
            "nav": {
                "state": getattr(t, "nav_state", None),
                "wp_index": getattr(t, "wp_index", None),
                "wp_total": getattr(t, "wp_total", None),
                "wp_name": getattr(t, "wp_name", None),
                "wp_distance_m": _finite_or_none(getattr(t, "wp_distance_m", None), 1),
            },
        }
        return Response(json.dumps(body), content_type="application/json")

    @app.route("/api/manual/netting_mute", methods=["POST"])
    @local_peer_required
    def api_netting_mute():
        """Operator netting mute (2026-10-08): JSON {"on": true|false}.

        MANUAL and armed only; the controller refuses otherwise. The mute
        ignores the depth corridor in MANUAL only while a dense near field
        is present and drops itself (see pi_app/control/netting_mute.py).
        """
        if controller is None:
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        req = getattr(controller, "request_netting_mute", None)
        if not callable(req):
            return Response(json.dumps({"error": "netting mute unavailable"}), status=503,
                            content_type="application/json")
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict) or not isinstance(payload.get("on"), bool):
            return Response(json.dumps({"error": 'JSON body {"on": true|false} required'}),
                            status=400, content_type="application/json")
        ok, reason = req(bool(payload["on"]))
        body = {"ok": bool(ok), "reason": reason, "on": bool(payload["on"])}
        return Response(json.dumps(body), status=200 if ok else 409,
                        content_type="application/json")

    # -- Gate pass (docs/gate_pass_design.md, Phase 2) -----------------------
    # Requests are queued; the control loop applies them on its next tick and
    # the gate-pass module checks every start gate there. The answer here is
    # provisional. CANCEL is never refused.

    def _gate_pass_status():
        """Controller gate-pass status dict, or None. Never raises."""
        fn = getattr(controller, "get_gate_pass_status", None) if controller is not None else None
        if not callable(fn):
            return None
        try:
            s = fn()
        except Exception:
            return None
        return s if isinstance(s, dict) else None

    def _gate_pass_post(method_name, refuse_on_estop=True, **kwargs):
        fn = getattr(controller, method_name, None) if controller is not None else None
        if not callable(fn):
            return Response(json.dumps({"ok": False, "error": "gate pass unavailable"}),
                            status=503, content_type="application/json")
        if refuse_on_estop and _teleop_estopped():
            return Response(json.dumps({"ok": False, "reason": "phone_estop",
                                        "reason_text": _gate_reason_text("phone_estop", None)}),
                            status=409, content_type="application/json")
        try:
            ok, reason = fn(**kwargs)
        except Exception as exc:
            return Response(json.dumps({"ok": False, "error": str(exc)}), status=500,
                            content_type="application/json")
        status = _gate_pass_status()
        body = {"ok": bool(ok), "reason": reason, "gate_pass": status,
                "reason_text": None if ok else _gate_reason_text(reason, status)}
        return Response(json.dumps(body), status=200 if ok else 409,
                        content_type="application/json")

    def _gate_reason_text(reason, status):
        """A refusal code in words (the phone shows it). Never raises."""
        try:
            from pi_app.control.gate_pass import describe_refusal
            return describe_refusal(reason, status)
        except Exception:
            return None if reason is None else str(reason)

    @app.route("/api/gate_pass", methods=["GET"])
    @local_peer_required
    def api_gate_pass():
        """Gate pass status: state, gap, width, reasons, go_allowed."""
        st = _gate_pass_status()
        if st is None:
            return Response(json.dumps({"available": False}), status=503,
                            content_type="application/json")
        body = dict(st)
        body["available"] = True
        body["phone_estop_latched"] = _teleop_estopped()
        return Response(json.dumps(body), content_type="application/json")

    @app.route("/api/gate_pass/watch", methods=["POST"])
    @local_peer_required
    def api_gate_pass_watch():
        """WATCH GATE: watch the closed gate, start when it is seen open and clear."""
        return _gate_pass_post("request_gate_pass_watch")

    @app.route("/api/gate_pass/confirm_open", methods=["POST"])
    @local_peer_required
    def api_gate_pass_confirm_open():
        """Two steps, each explicit: JSON {"step": "already_open"} enters
        CONFIRM_OPEN (never drives); {"step": "go"} is GO, honoured only in
        CONFIRM_OPEN with the gap OPEN and clear. ``"overhead_clear": true``
        with "already_open" is the operator's word that no wire, rope or
        branch hangs across above, for this pass only; only a JSON true counts."""
        payload = request.get_json(silent=True)
        step = payload.get("step") if isinstance(payload, dict) else None
        if step == "already_open" and payload.get("overhead_clear") is True:
            return _gate_pass_post("request_gate_pass_already_open", overhead_clear=True)
        if step == "already_open":
            return _gate_pass_post("request_gate_pass_already_open")
        if step == "go":
            return _gate_pass_post("request_gate_pass_confirm_open")
        return Response(json.dumps({"ok": False,
                                    "error": 'JSON body {"step": "already_open"|"go"} required'}),
                        status=400, content_type="application/json")

    @app.route("/api/gate_pass/cancel", methods=["POST"])
    @local_peer_required
    def api_gate_pass_cancel():
        """STOP / CANCEL: ends a watch or a pass on the next tick. Never refused."""
        return _gate_pass_post("request_gate_pass_cancel", refuse_on_estop=False)

    # -- Replay Route (route_v2) ---------------------------------------------
    # Same POST shape as /api/gate_pass: local peer, provisional answer,
    # phone E-STOP refuses a start or a resume, never a pause or a stop.

    def _route_status():
        fn = getattr(controller, "get_route_mission_status", None) if controller is not None else None
        if not callable(fn):
            return None
        try:
            status = fn()
        except Exception:
            return None
        return status if isinstance(status, dict) else None

    def _route_post(call, refuse_on_estop=True):
        if controller is None or not callable(call):
            return Response(json.dumps({"ok": False, "error": "route unavailable"}),
                            status=503, content_type="application/json")
        if refuse_on_estop and _teleop_estopped():
            return Response(json.dumps({"ok": False, "reason": "phone_estop"}),
                            status=409, content_type="application/json")
        try:
            ok, reason = call()
        except Exception as exc:
            return Response(json.dumps({"ok": False, "error": str(exc)}), status=500,
                            content_type="application/json")
        body = {"ok": bool(ok), "reason": reason, "route": _route_status()}
        return Response(json.dumps(body), status=200 if ok else 409,
                        content_type="application/json")

    def _route_file(name: str):
        safe = "".join(c for c in name if c.isalnum() or c in "-_ ").strip()
        if not safe:
            return None
        path = (_ROUTE_DIR / f"{safe}.json").resolve()
        try:
            path.relative_to(_ROUTE_DIR.resolve())
        except ValueError:
            return None
        return path

    @app.route("/api/route/list", methods=["GET"])
    @local_peer_required
    def api_route_list():
        """Valid route_v2 files in data/routes. Anything that does not parse is skipped."""
        routes = []
        if _ROUTE_DIR.is_dir():
            for path in sorted(_ROUTE_DIR.glob("*.json")):
                try:
                    route = parse_route_v2(json.loads(path.read_text()))
                except (OSError, json.JSONDecodeError, RouteSchemaError, TypeError, ValueError):
                    continue
                routes.append({
                    "file": path.name,
                    "name": route.name,
                    "segments": len(route),
                    "has_exit_indoor": any(seg.type == EXIT_INDOOR for seg in route.segments),
                })
        return Response(json.dumps({"ok": True, "routes": routes}),
                        content_type="application/json")

    @app.route("/api/route/status", methods=["GET"])
    @local_peer_required
    def api_route_status():
        status = _route_status()
        if status is None:
            return Response(json.dumps({"available": False}), status=503,
                            content_type="application/json")
        body = dict(status)
        body["available"] = True
        body["phone_estop_latched"] = _teleop_estopped()
        return Response(json.dumps(body), content_type="application/json")

    @app.route("/api/route/start", methods=["POST"])
    @local_peer_required
    def api_route_start():
        """Start a route_v2 object, or {"name": "<file stem>"} from data/routes.

        ``charger_lead_unplugged_confirmed`` counts only when it is exactly
        true. A route with an EXIT_INDOOR leg is refused (400) without it.
        The flag is forwarded when ``start_route_mission`` accepts it.
        """
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict):
            return Response(json.dumps({"ok": False, "error": "JSON object required"}),
                            status=400, content_type="application/json")
        confirmed = payload.get(_CHARGER_LEAD_CONFIRM) is True
        body = {k: v for k, v in payload.items() if k != _CHARGER_LEAD_CONFIRM}
        if "name" in body and "version" not in body and "route" not in body:
            path = _route_file(str(body.get("name") or ""))
            if path is None or not path.is_file():
                return Response(json.dumps({"ok": False, "reason": "route not found"}),
                                status=404, content_type="application/json")
            target = path
        elif isinstance(body.get("route"), dict):
            target = body["route"]
        else:
            target = body
        parsed = _parse_route_target(target)
        if parsed is not None and any(seg.type == EXIT_INDOOR for seg in parsed.segments):
            if confirmed is not True:
                return Response(
                    json.dumps({"ok": False, "error": "charger_lead_unplugged_confirm_required"}),
                    status=400, content_type="application/json")
        return _route_post(lambda: _invoke_start_route_mission(controller, target, confirmed))

    @app.route("/api/route/dry_run", methods=["POST"])
    @local_peer_required
    def api_route_dry_run():
        """Offline preflight of one saved route. Does not touch the controller.

        Body is ``{"route": "<filename>.json"}``. The filename has to be a
        single path segment inside ``data/routes``.
        """
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict):
            return Response(json.dumps({"ok": False, "error": "JSON object required"}),
                            status=400, content_type="application/json")
        path = _route_json_path(payload.get("route"))
        if path is None:
            return Response(json.dumps({"ok": False, "error": "path_rejected"}),
                            status=400, content_type="application/json")
        if not path.is_file():
            return Response(json.dumps({"ok": False, "error": "route not found"}),
                            status=404, content_type="application/json")
        try:
            raw = json.loads(path.read_text())
        except json.JSONDecodeError:
            return Response(json.dumps({"ok": False, "error": "invalid_json"}),
                            status=400, content_type="application/json")
        except OSError as exc:
            return Response(json.dumps({"ok": False, "error": str(exc)}),
                            status=400, content_type="application/json")
        try:
            route = parse_route_v2(raw)
        except (RouteSchemaError, TypeError, ValueError) as exc:
            return Response(json.dumps({"ok": False, "error": str(exc)}),
                            status=400, content_type="application/json")
        try:
            summary = dry_run_route(route)
        except Exception as exc:
            return Response(json.dumps({"ok": False, "error": str(exc)}),
                            status=500, content_type="application/json")
        summary["file"] = path.name
        return Response(json.dumps(summary), content_type="application/json")

    @app.route("/api/route/pause", methods=["POST"])
    @local_peer_required
    def api_route_pause():
        payload = request.get_json(silent=True)
        reason = "operator_pause"
        if isinstance(payload, dict) and payload.get("reason"):
            reason = str(payload["reason"])
        return _route_post(lambda: controller.pause_route_mission(reason), refuse_on_estop=False)

    @app.route("/api/route/resume", methods=["POST"])
    @local_peer_required
    def api_route_resume():
        return _route_post(lambda: controller.resume_route_mission())

    @app.route("/api/route/stop", methods=["POST"])
    @local_peer_required
    def api_route_stop():
        return _route_post(lambda: controller.stop_route_mission(), refuse_on_estop=False)

    @app.route("/api/follow_me/reset_counter", methods=["POST"])
    def api_follow_me_reset_counter():
        if controller is None:
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        try:
            fm = getattr(controller, "_follow_me", None)
            if fm is not None and hasattr(fm, "reset_debug_counters"):
                fm.reset_debug_counters()
            return Response(json.dumps({"ok": True}), content_type="application/json")
        except Exception as exc:
            return Response(json.dumps({"error": str(exc)}), status=500,
                            content_type="application/json")

    @app.route("/api/follow_me/params", methods=["GET"])
    def api_follow_me_params_get():
        """Return the five runtime-tunable Follow-Me steering params."""
        if controller is None:
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        fm = getattr(controller, "_follow_me", None)
        if fm is None or not hasattr(fm, "get_tunable_params"):
            return Response(json.dumps({"error": "follow-me unavailable"}), status=503,
                            content_type="application/json")
        return Response(json.dumps(fm.get_tunable_params()),
                        content_type="application/json")

    @app.route("/api/follow_me/params", methods=["POST"])
    @local_peer_required
    def api_follow_me_params_set():
        """Apply a subset of the five tunable params to the live controller.

        Validates hard bounds; rejects any out-of-range value or unknown key
        with 400 and applies NOTHING (all-or-nothing). Changes are volatile
        (lost on restart) — intended for tuning trials. Sets gains/filters
        only; cannot command motion.
        """
        if controller is None:
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        fm = getattr(controller, "_follow_me", None)
        if fm is None or not hasattr(fm, "apply_tunable_params"):
            return Response(json.dumps({"error": "follow-me unavailable"}), status=503,
                            content_type="application/json")
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict) or not payload:
            return Response(
                json.dumps({"error": "JSON body with at least one param required"}),
                status=400, content_type="application/json")
        try:
            applied = fm.apply_tunable_params(payload)
        except ValueError as exc:
            return Response(json.dumps({"error": str(exc)}), status=400,
                            content_type="application/json")
        return Response(json.dumps({"ok": True, "applied": applied}),
                        content_type="application/json")

    @app.route("/api/arms_up/twitch_test", methods=["GET"])
    def api_arms_up_twitch_test_get():
        """Gated gesture-to-motion bench latch.

        This latch enables a gated gesture-to-motion path. It is volatile,
        needs the robot armed in MANUAL at the moment of enabling, and clears
        on disarm, mode change, expiry and budget. It must NOT be reused for
        the continuous back-up feature, which needs its own latch and review.
        """
        if controller is None or not hasattr(controller, "get_twitch_test_state"):
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        return Response(json.dumps(controller.get_twitch_test_state()),
                        content_type="application/json")

    @app.route("/api/arms_up/twitch_test", methods=["POST"])
    def api_arms_up_twitch_test_post():
        """Gated gesture-to-motion bench latch.

        POST is local-only so that only a shell on the robot can enable
        the latch. Any other peer gets 403 and nothing is applied. GET
        stays open.

        This latch enables a gated gesture-to-motion path. It is volatile,
        needs the robot armed in MANUAL at the moment of enabling, and clears
        on disarm, mode change, expiry and budget. It must NOT be reused for
        the continuous back-up feature, which needs its own latch and review.

        Body is exactly ``{"enabled": true}`` or ``{"enabled": false}``.
        """
        if request.remote_addr not in ("127.0.0.1", "::1"):
            return Response(
                json.dumps({"error": "local only"}),
                status=403, content_type="application/json")
        if controller is None or not hasattr(controller, "request_twitch_test"):
            return Response(json.dumps({"error": "no controller"}), status=503,
                            content_type="application/json")
        payload = request.get_json(silent=True)
        if (
            not isinstance(payload, dict)
            or set(payload.keys()) != {"enabled"}
            or type(payload.get("enabled")) is not bool
        ):
            return Response(
                json.dumps({"error": "body must be exactly {\"enabled\": true|false}"}),
                status=400, content_type="application/json")
        ok, reason = controller.request_twitch_test(payload["enabled"])
        if not ok:
            return Response(
                json.dumps({"ok": False, "reason": reason}),
                status=409, content_type="application/json")
        state = controller.get_twitch_test_state()
        body = {"ok": True}
        if isinstance(state, dict):
            body.update(state)
        return Response(json.dumps(body), content_type="application/json")

    # -- Raw depth snapshot (debug) ------------------------------------------

    @app.route("/api/debug/depth_snapshot", methods=["POST"])
    def api_debug_depth_snapshot():
        """Save raw depth frames for offline study of the obstacle corridor.

        POST is local-only: any peer other than 127.0.0.1 / ::1 gets 403.
        It reads the OAK reader's latest frames and never touches motion.
        Each file is logs/depth_snapshots/<stamp>_<i>.npz with ``depth``
        (uint16 mm), ``rgb_jpeg`` (bytes) and ``meta`` (JSON string:
        intrinsics, person boxes, corridor stats).

        Body (optional): {"count": 1-10, "interval_s": 0.1-1.0}.
        409 while another capture runs, or when MAX_DEPTH_SNAPSHOT_FILES
        files are already on disk.
        """
        def _err(status, msg):
            return Response(json.dumps({"error": msg}), status=status,
                            content_type="application/json")

        if request.remote_addr not in ("127.0.0.1", "::1"):
            return _err(403, "local only")
        if oak_reader is None:
            return _err(503, "no oak reader")
        payload = request.get_json(silent=True)
        if payload is None:
            payload = {}
        if not isinstance(payload, dict) or not set(payload) <= {"count", "interval_s"}:
            return _err(400, "body keys: count, interval_s")
        try:
            count = int(payload.get("count", 3))
            interval_s = float(payload.get("interval_s", 0.5))
        except (TypeError, ValueError, OverflowError):
            return _err(400, "count must be an integer, interval_s a number")
        if not 1 <= count <= 10 or not 0.1 <= interval_s <= 1.0:
            return _err(400, "count 1-10, interval_s 0.1-1.0")
        if not _DEPTH_SNAPSHOT_LOCK.acquire(blocking=False):
            return _err(409, "capture in progress")
        try:
            import numpy as np

            out_dir = DEPTH_SNAPSHOT_DIR
            out_dir.mkdir(parents=True, exist_ok=True)
            existing = sum(1 for _ in out_dir.glob("*.npz"))
            if existing + count > MAX_DEPTH_SNAPSHOT_FILES:
                return _err(409, f"{existing} snapshots on disk (cap "
                                 f"{MAX_DEPTH_SNAPSHOT_FILES}); delete some first")
            now = time.time()
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
            stamp += f"_{int(now * 1000) % 1000:03d}"
            saved = []
            for i in range(count):
                if i:
                    time.sleep(interval_s)
                snap = _capture_depth_snapshot(oak_reader)
                if snap is None:
                    continue
                path = out_dir / f"{stamp}_{i}.npz"
                np.savez_compressed(path, **snap)
                stats = json.loads(str(snap["meta"]))["depth_stats"]
                saved.append({
                    "path": str(path),
                    "corridor_near_px": stats.get("corridor_near_px"),
                    "p5_mm": _finite_or_none(stats.get("p5_mm"), 1),
                })
        finally:
            _DEPTH_SNAPSHOT_LOCK.release()
        if not saved:
            return _err(503, "no depth frame")
        return Response(json.dumps({"ok": True, "saved": saved}),
                        content_type="application/json")

    # -- Legacy teleop (RETIRED) ----------------------------------------------
    #
    # These endpoints used to write /tmp/wall_e_bt_latest.json directly, with
    # NO auth/arm/e-stop/single-driver-lock checks — they routed around every
    # safety guard the /drive TeleopSession enforces (250ms watchdog deadman,
    # single-driver lock, latched e-stop, speed caps) while sharing the exact
    # same override file the /drive watchdog thread writes. Last-writer-wins
    # meant this endpoint could fight /drive, or drive unsupervised while a
    # /drive e-stop was latched. Retired in favor of the session-gated REST
    # mirror at /api/teleop/session/* (see pi_app/web/teleop.py) or the /drive
    # page directly. Kept as a 410 Gone stub (not a plain 404) so any stale
    # client gets an unambiguous "this is gone for good" signal.
    @app.route("/api/teleop", methods=["POST"])
    def api_teleop():
        return Response(
            json.dumps({"error": "retired — use /drive or /api/teleop/session/*"}),
            status=410, content_type="application/json")

    @app.route("/api/teleop/stop", methods=["POST"])
    def api_teleop_stop():
        return Response(
            json.dumps({"error": "retired — use /drive or /api/teleop/session/*"}),
            status=410, content_type="application/json")

    # -- Recordings API ------------------------------------------------------

    @app.route("/api/recordings")
    def api_recordings():
        nonlocal rec_cache_ts, rec_cache
        now = time.monotonic()
        with rec_cache_lock:
            if now - rec_cache_ts >= rec_cache_ttl_s:
                rec_dir = recorder.recordings_dir if recorder is not None else Path("/nonexistent")
                sessions = []
                if rec_dir.exists():
                    for d in sorted(rec_dir.iterdir(), reverse=True):
                        if (not _REC_SESSION_RE.fullmatch(d.name) or d.is_symlink()
                                or not d.is_dir()):
                            continue
                        files = sorted(
                            f.name for f in d.iterdir()
                            if f.is_file() and not f.is_symlink()
                            and not f.name.endswith(".part")
                        )
                        if files:
                            sizes = {}
                            for fn in files:
                                try:
                                    sizes[fn] = (d / fn).stat().st_size
                                except OSError:
                                    sizes[fn] = None
                            sessions.append({"name": d.name, "files": files, "sizes": sizes})
                rec_cache = sessions
                rec_cache_ts = now
            payload = deepcopy(rec_cache)
        return Response(json.dumps(payload), content_type="application/json")

    @app.route("/recordings/<session>/<filename>")
    def serve_recording(session: str, filename: str):
        # Session folders only: "<session>" = ".." served any file in logs/.
        if not _REC_SESSION_RE.fullmatch(session):
            abort(404)
        base = recorder.recordings_dir if recorder is not None else Path("/nonexistent")
        rec_dir = base / session
        try:
            # No symlink may lead out of logs/oak/<session>.
            real_dir = rec_dir.resolve(strict=True)
            fpath = (rec_dir / filename).resolve(strict=True)
            if real_dir != base.resolve(strict=True) / session or fpath.parent != real_dir:
                abort(404)
        except (OSError, RuntimeError):
            abort(404)
        if not fpath.is_file():
            abort(404)
        return send_from_directory(str(real_dir), fpath.name)

    # -- Post-drive reports (read-only, pi_app/web/drive_reports_ui.py) -------
    try:
        from pi_app.web.drive_reports_ui import register_drive_report_routes
        register_drive_report_routes(app, logs_dir=Path(__file__).resolve().parents[2] / "logs")
    except Exception:
        logger.exception("Drive reports failed to load — skipping")

    # -- Gate drive recorder (read-only taps, pi_app/web/gate_recorder_ui.py) --
    try:
        from pi_app.web.gate_recorder_ui import register_gate_recorder_routes
        _gate_rec = register_gate_recorder_routes(
            app, oak_reader=oak_reader, controller=controller,
            logs_dir=Path(__file__).resolve().parents[2] / "logs")
        # Auto-record every gate pass (read-only status tap, own thread).
        from config import config as _app_config
        _gp_app_cfg = getattr(_app_config, "gate_pass", None)
        _status_fn = getattr(controller, "get_gate_pass_status", None)
        if (_gate_rec.available and callable(_status_fn)
                and bool(getattr(_gp_app_cfg, "auto_record", True))):
            from pi_app.hardware.gate_pass_recorder import GatePassAutoRecorder
            _auto = GatePassAutoRecorder(_gate_rec, _status_fn)
            app.extensions["gate_auto_recorder"] = _auto
            _auto.start()
    except Exception:
        logger.exception("Gate recorder failed to load — skipping")

    # -- Teach-drive route recorder (read-only taps, pi_app/web/route_teach_ui.py) --
    try:
        from pi_app.hardware.route_teach_recorder import RouteTeachRecorder
        from pi_app.web.route_teach_ui import register_route_teach_routes

        def _teach_sample_provider():
            if controller is None:
                return {}
            out = {"ts": time.time()}
            gps = getattr(controller, "_gps_reading", None)
            if gps is not None:
                out["lat"] = getattr(gps, "lat", None)
                out["lon"] = getattr(gps, "lon", None)
                out["fix"] = getattr(gps, "fix_quality", 0)
            imu_fn = getattr(controller, "get_imu_status", None)
            if callable(imu_fn):
                imu = imu_fn() or {}
                if isinstance(imu, dict) and "heading_deg" in imu:
                    out["heading_deg"] = imu["heading_deg"]
            vesc_fn = getattr(controller, "get_vesc_telemetry", None)
            if callable(vesc_fn):
                vesc = vesc_fn() or {}
                if isinstance(vesc, dict) and "speed_mps" in vesc:
                    out["speed_mps"] = vesc["speed_mps"]
            odom = getattr(controller, "_odometry", None)
            if odom is not None:
                dist = getattr(odom, "total_distance_m", None)
                if dist is None:
                    dist = getattr(odom, "distance_m", None)
                if dist is not None:
                    out["odom_dist_m"] = dist
            return out

        teach_rec = RouteTeachRecorder(
            out_dir=Path(__file__).resolve().parents[2] / "data" / "teach_routes"
        )
        register_route_teach_routes(
            app,
            recorder=teach_rec,
            sample_provider=_teach_sample_provider,
            routes_dir=Path(__file__).resolve().parents[2] / "data" / "routes",
        )
        from pi_app.web.route_mission_ui import register_route_mission_ui_routes
        register_route_mission_ui_routes(app)
    except Exception:
        logger.exception("Route teach recorder failed to load — skipping")

    return app


# ---------------------------------------------------------------------------
# Background server thread
# ---------------------------------------------------------------------------

def bridge_depth_wanted(controller) -> bool:
    """True while a BRIDGE_CROSS leg is current. Same test as the controller's
    ``_refresh_bridge_verdict``; outside a bridge it costs one attribute read."""
    if controller is None:
        return False
    if getattr(controller, "_mode", None) == BRIDGE_CROSS:
        return True
    seg_type = getattr(controller, "_route_segment_type", None)
    if not callable(seg_type):
        return False
    try:
        return seg_type() == BRIDGE_CROSS
    except Exception:
        return False


# Beyond this the filtered attitude is not trusted for the deck geometry.
_BRIDGE_POSE_MAX_TILT_DEG = 45.0


def bridge_pose_from_imu(imu_status):
    """CameraPose from the filtered IMU roll/pitch (complementary filter).

    Never the raw accelerometer: while the robot moves, lateral acceleration
    reads as false roll. The OAK IMU is in the camera frame (X right, Y down,
    Z forward) with ``roll = atan2(ax, -ay)`` and ``pitch = atan2(az, -ay)``
    (pitch positive = nose up), so down = normalize(-tan roll, 1, -tan pitch).
    No IMU, a stale one, or a non-finite or extreme angle: the level pose.
    """
    from pi_app.control.bridge_support import CameraPose, SupportMapConfig, level_pose

    cfg = SupportMapConfig()
    fallback = level_pose(cfg)
    if not isinstance(imu_status, dict):
        return fallback
    if not imu_status.get("is_available") or imu_status.get("heading_stale"):
        return fallback
    try:
        roll = float(imu_status.get("roll_deg"))
        pitch = float(imu_status.get("pitch_deg"))
    except (TypeError, ValueError):
        return fallback
    if not (math.isfinite(roll) and math.isfinite(pitch)):
        return fallback
    if abs(roll) > _BRIDGE_POSE_MAX_TILT_DEG or abs(pitch) > _BRIDGE_POSE_MAX_TILT_DEG:
        return fallback
    dx = -math.tan(math.radians(roll))
    dz = -math.tan(math.radians(pitch))
    n = math.sqrt(dx * dx + 1.0 + dz * dz)
    down = (dx / n, 1.0 / n, dz / n)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, down[1]))))
    return CameraPose(
        height_m=float(cfg.camera_height_m),
        down_cam=down,
        source="imu_filtered",
        tilt_deg=float(tilt),
    )


class BridgeDepthFeeder:
    """Forwards live OAK depth to ``controller.set_bridge_depth`` on a bridge leg.

    Each frame keeps its own receive timestamp, so a stalled camera ages out
    on the controller's ``bridge_depth_max_age_s`` and the leg fails closed.
    A frame already sent is not sent again. Nothing is sent outside
    BRIDGE_CROSS. ``pose`` is passed only if ``set_bridge_depth`` takes it.
    """

    def __init__(self, controller, oak_reader, period_s: float = 1.0 / 15.0) -> None:
        self._controller = controller
        self._oak_reader = oak_reader
        self._period_s = float(period_s)
        self._last_sent_ts: float | None = None
        self._intrinsics: dict[tuple[int, int], tuple | None] = {}
        self._accepts_pose = False
        setter = getattr(controller, "set_bridge_depth", None)
        if callable(setter):
            try:
                self._accepts_pose = "pose" in inspect.signature(setter).parameters
            except (TypeError, ValueError):
                self._accepts_pose = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_err_log = 0.0

    def _intrinsics_for(self, shape: tuple[int, int]):
        if shape in self._intrinsics:
            return self._intrinsics[shape]
        from pi_app.control.bridge_support import (
            OAK_D_LITE_DEPTH_SHAPE, OAK_D_LITE_INTRINSICS,
        )
        h, w = shape
        intr = None
        try:
            vals = tuple(float(v) for v in self._oak_reader.get_intrinsics(w, h))
            if (len(vals) == 4 and all(math.isfinite(v) for v in vals)
                    and vals[0] > 0.0 and vals[1] > 0.0):
                intr = vals
        except Exception:
            intr = None
        if intr is None:
            if tuple(shape) == tuple(OAK_D_LITE_DEPTH_SHAPE):
                intr = tuple(OAK_D_LITE_INTRINSICS)
            else:
                # The fixed table is for 640x400 only; a wrong scale would
                # misplace the deck. No frame is sent: the leg fails closed.
                logger.warning("Bridge depth: no intrinsics for %dx%d; frames skipped", w, h)
        self._intrinsics[shape] = intr
        return intr

    def poll_once(self, now: float | None = None) -> bool:
        """Send the newest frame if a bridge leg is current. True when sent."""
        controller = self._controller
        if not bridge_depth_wanted(controller):
            self._last_sent_ts = None
            return False
        try:
            frame, ts = self._oak_reader.get_latest_depth_frame_with_ts()
        except Exception:
            return False
        if frame is None or getattr(frame, "ndim", 0) != 2 or getattr(frame, "size", 0) == 0:
            return False
        try:
            ts = float(ts)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(ts) or ts <= 0.0:
            return False
        if self._last_sent_ts is not None and ts <= self._last_sent_ts:
            return False
        now = time.monotonic() if now is None else float(now)
        try:
            max_age = float(getattr(controller, "bridge_depth_max_age_s", 0.5))
        except (TypeError, ValueError):
            max_age = 0.5
        age = now - ts
        if age < 0.0 or age > max_age:
            return False
        intr = self._intrinsics_for((int(frame.shape[0]), int(frame.shape[1])))
        if intr is None:
            return False
        kwargs = {"timestamp_s": ts}
        if self._accepts_pose:
            imu_status = None
            get_imu = getattr(controller, "get_imu_status", None)
            if callable(get_imu):
                try:
                    imu_status = get_imu()
                except Exception:
                    imu_status = None
            kwargs["pose"] = bridge_pose_from_imu(imu_status)
        controller.set_bridge_depth(frame, intr, **kwargs)
        self._last_sent_ts = ts
        return True

    def _loop(self) -> None:
        while not self._stop.wait(self._period_s):
            try:
                self.poll_once()
            except Exception:
                t = time.monotonic()
                if t - self._last_err_log >= 10.0:
                    self._last_err_log = t
                    logger.exception("Bridge depth feed failed; the deck leg fails closed")

    def start(self) -> None:
        if self._thread is not None:
            return
        if not self._accepts_pose:
            logger.info("Bridge depth feed: set_bridge_depth takes no pose; "
                        "the analyzer uses its level pose")
        self._thread = threading.Thread(target=self._loop, name="BridgeDepthFeed", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()


class OakWebViewer:
    """Runs the Flask web viewer on a daemon thread."""

    def __init__(self, config: OakWebViewerConfig, recorder, controller=None,
                 oak_reader=None, motor_driver=None, imu_reader=None,
                 charge_manager=None) -> None:
        self._config = config
        self._charge_manager = charge_manager
        self._recorder = recorder
        self._controller = controller
        self._oak_reader = oak_reader
        self._motor_driver = motor_driver
        self._imu_reader = imu_reader
        self._thread: threading.Thread | None = None
        self._teleop_session = None  # set in _run once the Flask app exists
        self._bridge_feeder: BridgeDepthFeeder | None = None

    def start(self) -> None:
        if (callable(getattr(self._controller, "set_bridge_depth", None))
                and callable(getattr(self._oak_reader, "get_latest_depth_frame_with_ts", None))):
            try:
                self._bridge_feeder = BridgeDepthFeeder(self._controller, self._oak_reader)
                self._bridge_feeder.start()
            except Exception:
                logger.exception("Bridge depth feed failed to start — deck legs fail closed")
        if Flask is None:
            logger.warning("Flask not installed — web viewer disabled")
            return
        self._thread = threading.Thread(
            target=self._run, name="OakWebViewer", daemon=True
        )
        self._thread.start()

    def _session_estopped(self) -> bool:
        """True while the /drive TeleopSession's e-stop is latched.

        Read-only gate used by autonomy-activation endpoints (follow-me,
        waypoint nav) so they refuse to arm while a driver has hit e-stop.
        Safe to call before the session exists (startup ordering below
        creates it last) — returns False ("not gated") until then.
        """
        session = self._teleop_session
        return bool(session is not None and session.estop_latched)

    def _run(self) -> None:
        try:
            app = create_app(
                self._recorder,
                self._config,
                controller=self._controller,
                oak_reader=self._oak_reader,
                estop_check=self._session_estopped,
                charge_manager=self._charge_manager,
            )

            try:
                from pi_app.web.calibration_wizard import (
                    CalibrationManager, create_calibration_blueprint,
                )
                cal_mgr = CalibrationManager(
                    controller=self._controller,
                    oak_reader=self._oak_reader,
                    motor_driver=self._motor_driver,
                    imu_reader=self._imu_reader,
                )
                bp = create_calibration_blueprint(cal_mgr, estop_check=self._session_estopped)
                app.register_blueprint(bp)
                logger.info("Calibration wizard registered at /calibrate")
            except Exception:
                logger.exception("Calibration wizard failed to load — skipping")

            try:
                from pi_app.web.property_map import create_map_blueprint
                map_bp = create_map_blueprint(
                    recorder=self._recorder,
                    controller=self._controller,
                )
                app.register_blueprint(map_bp)
                logger.info("Property map registered at /map")
            except Exception:
                logger.exception("Property map failed to load — skipping")

            try:
                from pi_app.web.waypoint_nav_ui import create_nav_blueprint
                nav_bp = create_nav_blueprint(
                    controller=self._controller,
                    estop_check=self._session_estopped,
                )
                app.register_blueprint(nav_bp)
                logger.info("Waypoint nav UI registered at /navigate")
            except Exception:
                logger.exception("Waypoint nav UI failed to load — skipping")

            try:
                import os
                from pi_app.web.teleop import (
                    TeleopSession, FileCommandSink, register_teleop,
                    make_recorder_rc_state_provider, make_recorder_battery_provider,
                    make_recorder_armed_state,
                )
                self._teleop_session = TeleopSession(
                    command_sink=FileCommandSink(),
                    rc_state_provider=make_recorder_rc_state_provider(self._recorder),
                )
                # The /drive E-STOP latch ends FOLLOW_ME / WAYPOINT_NAV and
                # refuses them while it stands, checked by the controller on
                # every tick (2026-11-28): in those modes the controller ignores
                # the phone's override bytes, so the latch alone stopped neither.
                set_getter = getattr(self._controller, "set_operator_estop_getter", None)
                if callable(set_getter):
                    set_getter(self._session_estopped)
                register_teleop(
                    app, self._teleop_session,
                    token=os.environ.get("WALL_E_TELEOP_TOKEN", ""),
                    battery_provider=make_recorder_battery_provider(self._recorder),
                    frame_source=(self._recorder.get_latest_annotated_jpeg
                                  if self._recorder is not None else None),
                    frame_client_hook=(
                        (lambda c: self._recorder.set_stream_client_connected("rgb", c))
                        if self._recorder is not None else None
                    ),
                    # Bluetooth second link (2026-12-17): listens for the
                    # relay from wall-e-spp; inert until a phone passes the
                    # token handshake (docs/phone_bluetooth_link_design.md).
                    phone_bt_link=True,
                    # Pairing window: opens only on fresh telemetry that says
                    # disarmed; stale or missing closes it (2026-12-19).
                    pairing_armed_fn=make_recorder_armed_state(self._recorder),
                )
                self._teleop_session.start_watchdog()
                logger.info("Fail-safe teleop registered at /drive (deadman watchdog running)")
            except Exception:
                logger.exception("Teleop /drive failed to load — skipping")

            app.run(
                host=self._config.host,
                port=self._config.port,
                threaded=True,
                use_reloader=False,
            )
        except Exception:
            logger.exception("Web viewer failed to start")
