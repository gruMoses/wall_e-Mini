"""Read-only post-drive report pages: ``GET /reports``, ``GET /api/reports``
and ``GET /api/reports/<log_name>``.

Nothing here writes a file or reaches the controller, the motors or any
hardware: the routes only read ``logs/arm_*.log`` / ``run_*.log`` through
``pi_app.diagnostics.drive_report``. A report runs on the request thread of
the threaded Flask server, never on the control loop.

Path safety: ``<log_name>`` must match ``^(run|arm)_\\d{8}_\\d{6}\\.log$``
(no separator, no ``..``), and its real path must sit directly inside the
real ``logs_dir`` (a symlink pointing out of it is refused): 400 for a bad
name, 404 for a missing or escaping file. Local-peer only, like the other
data routes (``peer_guard``).

Reports are cached by ``(realpath, mtime_ns, size)`` in an 8-entry LRU, so a
repeat fetch is instant and a log that grows (the live one) is re-read.
"""

from __future__ import annotations

import copy
import json
import logging
import os
import threading
from collections import OrderedDict
from pathlib import Path
from typing import Callable, Optional

from pi_app.diagnostics.drive_report import LOG_NAME_RE, analyze_drive_log, list_drive_logs
from pi_app.web.peer_guard import local_peer_required

logger = logging.getLogger(__name__)

CACHE_ENTRIES = 8


class ReportCache:
    """Bounded LRU keyed on (realpath, mtime_ns, size)."""

    def __init__(self, analyze: Callable[[str], dict], maxsize: int = CACHE_ENTRIES) -> None:
        self._analyze = analyze
        self._maxsize = maxsize
        self._lock = threading.Lock()
        self._data: "OrderedDict[tuple, dict]" = OrderedDict()
        self.hits = 0
        self.misses = 0

    def get(self, real_path: str) -> dict:
        st = os.stat(real_path)
        key = (real_path, st.st_mtime_ns, st.st_size)
        with self._lock:
            if key in self._data:
                self._data.move_to_end(key)
                self.hits += 1
                cached = self._data[key]
                return copy.deepcopy(cached)   # callers may not mutate the cached report
        report = self._analyze(real_path)   # outside the lock: a slow file does not block others
        with self._lock:
            self.misses += 1
            # A stale entry for the same file is dead weight: drop it.
            for k in [k for k in self._data if k[0] == real_path]:
                del self._data[k]
            self._data[key] = report
            while len(self._data) > self._maxsize:
                self._data.popitem(last=False)
        return copy.deepcopy(report)

    def __len__(self) -> int:
        return len(self._data)


def resolve_log_path(logs_dir: "str | Path", log_name: str) -> tuple[Optional[str], int]:
    """(real path, 200) for a safe existing log, else (None, 400 or 404)."""
    if not isinstance(log_name, str) or "/" in log_name or "\\" in log_name or "\x00" in log_name:
        return None, 400
    if not LOG_NAME_RE.fullmatch(log_name):
        return None, 400
    try:
        base = os.path.realpath(logs_dir)
        real = os.path.realpath(os.path.join(base, log_name))
    except (OSError, ValueError):
        return None, 404
    if os.path.dirname(real) != base or not os.path.isfile(real):
        return None, 404
    return real, 200


def _json(payload, status: int = 200):
    from flask import Response
    return Response(json.dumps(payload), status=status, content_type="application/json",
                    headers={"Cache-Control": "no-store"})


def register_drive_report_routes(app, logs_dir: "str | Path", *, cache: Optional[ReportCache] = None):
    """Add the three GET routes to ``app``. Returns the cache (for tests)."""
    from flask import Response

    logs_dir = Path(logs_dir)
    cache = cache or ReportCache(lambda p: analyze_drive_log(p, stride=None))

    @app.route("/reports", methods=["GET"])
    @local_peer_required
    def drive_reports_page():
        return Response(_REPORTS_HTML, content_type="text/html")

    @app.route("/api/reports", methods=["GET"])
    @local_peer_required
    def api_drive_reports():
        return _json({"logs": list_drive_logs(logs_dir)})

    @app.route("/api/reports/<log_name>", methods=["GET"])
    @local_peer_required
    def api_drive_report(log_name: str):
        real, status = resolve_log_path(logs_dir, log_name)
        if real is None:
            return _json({"error": "invalid log name" if status == 400 else "not found"}, status)
        try:
            return _json(cache.get(real))
        except FileNotFoundError:
            return _json({"error": "not found"}, 404)
        except Exception:
            logger.exception("Drive report failed for %s", log_name)
            return _json({"error": "report failed"}, 500)

    return cache


_REPORTS_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#080a0f">
<title>WALL-E Mini — Drive reports</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
         background: #0f1117; color: #e0e0e0; }
  header { background: #1a1d27; padding: 12px 16px; display: flex; align-items: center;
           justify-content: space-between; border-bottom: 1px solid #2a2d37; gap: 10px; }
  header h1 { font-size: 17px; font-weight: 600; color: #fff; }
  .nav-link { color: #7aa2f7; text-decoration: none; font-size: 13px; font-weight: 500; }
  .container { max-width: 1100px; margin: 0 auto; padding: 12px; }
  select { width: 100%; background: #1a1d27; color: #e0e0e0; border: 1px solid #2a2d37;
           border-radius: 8px; padding: 10px; font-size: 15px; margin-bottom: 12px; }
  .meta { font-size: 12px; color: #8a90a0; margin-bottom: 12px; line-height: 1.5; }
  .finding { border-radius: 8px; padding: 10px 12px; margin-bottom: 8px; font-size: 14px; line-height: 1.4; }
  .finding b { margin-right: 6px; }
  .ALERT { background: #3a1418; border-left: 5px solid #e63946; }
  .WARN { background: #33280f; border-left: 5px solid #e6a239; }
  .OK { background: #11291f; border-left: 5px solid #4ecdc4; }
  .ALERT b { color: #ff6b75; } .WARN b { color: #ffc15e; } .OK b { color: #4ecdc4; }
  .cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 10px; margin-top: 12px; }
  .card { background: #1a1d27; border-radius: 8px; padding: 10px 12px; }
  .card h2 { font-size: 12px; color: #aaa; text-transform: uppercase; letter-spacing: 0.5px; margin-bottom: 8px; }
  .row { display: flex; justify-content: space-between; gap: 10px; font-size: 13px; padding: 3px 0;
         border-bottom: 1px solid #22252f; }
  .row span:first-child { color: #8a90a0; }
  .row span:last-child { font-variant-numeric: tabular-nums; text-align: right; }
  .status { color: #8a90a0; font-size: 13px; padding: 8px 0; }
</style>
</head>
<body>
<header>
  <a href="/" class="nav-link">&larr; Dashboard</a>
  <h1>Drive reports</h1>
  <span></span>
</header>
<div class="container">
  <select id="logs"><option>Loading…</option></select>
  <div id="status" class="status"></div>
  <div id="meta" class="meta"></div>
  <div id="findings"></div>
  <div id="cards" class="cards"></div>
</div>
<script>
function esc(v) {
  return String(v).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
function f(v, u) { return (v === null || v === undefined) ? '–' : esc(v) + (u || ''); }
function card(title, rows) {
  return '<div class="card"><h2>' + esc(title) + '</h2>' +
    rows.map(r => '<div class="row"><span>' + esc(r[0]) + '</span><span>' + r[1] + '</span></div>').join('') + '</div>';
}
function mb(n) { return (n / 1048576).toFixed(1) + ' MB'; }
function render(r) {
  const m = r.meta, g = r.rtk_gps, h = r.heading_align, s = r.safety_perception, p = r.power_drivetrain, gp = r.gate_pass;
  document.getElementById('meta').innerHTML =
    f(m.start_iso) + ' → ' + f(m.end_iso) + ' · ' + f(m.duration_s, ' s') + ' · git ' + f(m.git_sha) +
    (m.git_dirty ? ' (dirty)' : '') + '<br>' + f(m.total_ticks) + ' ticks · armed ' + f(m.armed_s, ' s') +
    ' · ~' + f(m.est_distance_m, ' m') + ' · parse errors ' + f(m.parse_errors) +
    (m.stride > 1 ? ' · sampled 1/' + esc(m.stride) : '');
  document.getElementById('findings').innerHTML = r.findings.map(x =>
    '<div class="finding ' + esc(x.severity) + '"><b>' + esc(x.severity) + '</b>' + esc(x.area) + ': ' + esc(x.message) + '</div>').join('');
  const fix = Object.entries(g.fix).filter(e => e[1].count).map(e => esc(e[0]) + ' ' + f(e[1].pct, '%')).join(' · ');
  const sf = g.stationary_fixed, da = g.diff_age_s;
  let html = card('RTK / LoRa', [
    ['Fix', fix || '–'], ['Fixed while armed', f(g.fixed_pct_armed, '%')],
    ['Sats min/mean/max', f(g.sats.min) + ' / ' + f(g.sats.mean) + ' / ' + f(g.sats.max)],
    ['HDOP median/max', f(g.hdop.median) + ' / ' + f(g.hdop.max)],
    ['diff_age med/p95/max', f(da.median, ' s') + ' / ' + f(da.p95, ' s') + ' / ' + f(da.max, ' s')],
    ['Correction spikes ≥ 5 s', f(g.diff_spike_count) + ' (' + f(g.diff_spike_s, ' s') + ')'],
    ['Stationary CEP50/95/max', f(sf.cep50_cm, ' cm') + ' / ' + f(sf.cep95_cm, ' cm') + ' / ' + f(sf.max_cm, ' cm') + ' (n=' + f(sf.samples) + ')'],
  ].concat(g.gsv_bands ? Object.entries(g.gsv_bands).map(e => [e[0] + ' C/N0', f(e[1].cn0_mean) + ' dB-Hz']) : []));
  const ve = h.cog_verify_error_deg, o = h.offset_deg;
  html += card('Heading alignment', [
    ['Ever locked', f(h.ever_locked)],
    ['Sources', Object.entries(h.lock_sources).map(e => esc(e[0]) + '×' + esc(e[1])).join(', ') || '–'],
    ['Offset min/max/last', f(o.min, '°') + ' / ' + f(o.max, '°') + ' / ' + f(o.last, '°')],
    ['COG verify med/p95/max', f(ve.median, '°') + ' / ' + f(ve.p95, '°') + ' / ' + f(ve.max, '°')],
    ['Relocks', f(h.relock_count)],
    ['Displacement lock used', f(h.displacement_lock_used)],
  ]);
  html += card('Safety / perception', [
    ['Emergency ticks', f(s.emergency_ticks)], ['RC stale / no-signal', f(s.rc_stale_ticks) + ' / ' + f(s.rc_no_signal_events)],
    ['Person < 0.8 m ticks', f(s.person_stop_ticks)], ['Stop hold events', f(s.person_stop_hold_events)],
    ['Obstacle stop ticks', f(s.obstacle_stop_ticks)], ['Min obstacle', f(s.min_obstacle_distance_m, ' m')],
    ['Vision stale', f(s.vision_stale_ticks) + ' (' + f(s.vision_stale_pct, '%') + ')'],
    ['OAK reconnects / IMU / depth stall', f(s.oak_reconnects) + ' / ' + f(s.imu_stall_restarts) + ' / ' + f(s.depth_stall_restarts)],
    ['Max OAK temp', f(s.max_oak_temp_c, ' °C')],
  ]);
  const bv = p.bus_v, ma = p.motor_a, b = p.bms;
  html += card('Power / drivetrain', [
    ['Bus V left', f(bv.left_min) + '–' + f(bv.left_max) + ' V'], ['Bus V right', f(bv.right_min) + '–' + f(bv.right_max) + ' V'],
    ['FET max L / R', f(p.fet_temp_max_c.left, ' °C') + ' / ' + f(p.fet_temp_max_c.right, ' °C')],
    ['Motor A L p50/p95/max', f(ma.left.p50) + ' / ' + f(ma.left.p95) + ' / ' + f(ma.left.max)],
    ['Motor A R p50/p95/max', f(ma.right.p50) + ' / ' + f(ma.right.p95) + ' / ' + f(ma.right.max)],
    ['Max |ERPM| / gate trips', f(p.max_abs_erpm) + ' / ' + f(p.rpm_plausibility_trips)],
    ['Pack-low latched ticks', f(p.pack_low_latched_ticks)],
    ['BMS V', f(b.voltage_min) + '–' + f(b.voltage_max) + ' V'], ['Min SOC', f(b.soc_min_pct, '%')],
    ['Max cell Δ', f(b.cell_delta_max_mv, ' mV')], ['Max BMS temp', f(b.temp_max_c, ' °C')],
    ['Torque guard events', f(p.torque_guard.events)],
  ]);
  html += card('Gate pass', gp.seen ? [
    ['Watches / attempts', f(gp.watches) + ' / ' + f(gp.attempts)],
    ['Complete / aborted', f(gp.completions) + ' / ' + f(gp.aborts)],
    ['Clear width min/max', f(gp.clear_width_m.min, ' m') + ' / ' + f(gp.clear_width_m.max, ' m')],
    ['Exit reasons', Object.entries(gp.exit_reasons).map(e => esc(e[0]) + '×' + esc(e[1])).join(', ') || '–'],
  ] : [['Seen', 'no']]);
  document.getElementById('cards').innerHTML = html;
}
function load(name) {
  const st = document.getElementById('status');
  st.textContent = 'Analyzing ' + name + '…';
  fetch('/api/reports/' + encodeURIComponent(name)).then(r => r.json().then(j => [r.ok, j])).then(([ok, j]) => {
    if (!ok) { st.textContent = 'Error: ' + (j.error || '?'); return; }
    st.textContent = ''; render(j);
  }).catch(e => { st.textContent = 'Error: ' + e; });
}
fetch('/api/reports').then(r => r.json()).then(j => {
  const sel = document.getElementById('logs');
  if (!j.logs || !j.logs.length) { sel.innerHTML = '<option>No drive logs</option>'; return; }
  sel.innerHTML = j.logs.map(l => '<option value="' + esc(l.name) + '">' + esc(l.name) + ' · ' + mb(l.size_bytes) + '</option>').join('');
  const want = new URLSearchParams(location.search).get('log');
  if (want && j.logs.some(l => l.name === want)) sel.value = want;
  sel.onchange = () => load(sel.value);
  load(sel.value);
});
</script>
</body>
</html>
"""
