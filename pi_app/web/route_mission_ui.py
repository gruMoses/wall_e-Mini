"""Phone page for a saved route_v2 mission.

``GET /routes`` (local-peer only) lists ``GET /api/route/list`` and posts to
``/api/route/start|pause|resume|stop`` plus ``POST /api/route/dry_run``.
Live state comes from ``GET /api/route/status`` once a second. The page does
not own the mission; those endpoints already do. A route with an
``EXIT_INDOOR`` leg keeps START disabled until the charger-lead checkbox is
checked. Dry-run never commands the robot.
"""

from __future__ import annotations

from pi_app.web.peer_guard import local_peer_required


def register_route_mission_ui_routes(app):
    """Add ``GET /routes``. Returns ``app`` (for tests)."""
    from flask import Response

    @app.route("/routes", methods=["GET"])
    @local_peer_required
    def route_mission_page():
        return Response(ROUTES_HTML, content_type="text/html; charset=utf-8")

    return app


ROUTES_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>WALL-E — Routes</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
         background: #07080c; color: #f4f6fb; -webkit-tap-highlight-color: transparent; }
  header { background: #12151c; padding: 14px 16px; display: flex; align-items: center;
           justify-content: space-between; border-bottom: 2px solid #2c3344; }
  header h1 { font-size: 20px; font-weight: 800; color: #fff; letter-spacing: 0.2px; }
  header p { font-size: 12px; color: #c5d0e0; margin-top: 2px; }
  .nav-link { color: #9ec1ff; text-decoration: none; font-size: 15px; font-weight: 700; margin-left: 14px; }
  main { padding: 14px; max-width: 640px; margin: 0 auto; }
  #banner { border-radius: 16px; padding: 14px 16px; margin-bottom: 12px; min-height: 96px;
            background: #1a1f2b; border: 3px solid #3a4256; }
  #banner.RUNNING { background: #0d3d22; border-color: #3ddc84; }
  #banner.PAUSED { background: #3d2e08; border-color: #ffc14d; }
  #banner.COMPLETE { background: #0e2748; border-color: #7db2ff; }
  #banner.ABORTED { background: #3a1218; border-color: #ff5a6a; }
  #banner .k { font-size: 13px; font-weight: 700; letter-spacing: 0.8px; color: #d5deea; }
  #state { font-size: 32px; font-weight: 900; letter-spacing: 0.4px; }
  #detail { font-size: 16px; font-weight: 700; color: #e7edf6; margin-top: 6px; line-height: 1.35; }
  h2 { font-size: 13px; color: #d5deea; text-transform: uppercase; letter-spacing: 0.6px;
       margin: 8px 0; font-weight: 800; }
  ul#routes { list-style: none; margin-bottom: 12px; }
  ul#routes li { margin-bottom: 8px; }
  ul#routes button.pick { width: 100%; text-align: left; min-height: 72px; border-radius: 14px;
       border: 3px solid #2c3344; background: #12151c; color: #fff; font-size: 18px; font-weight: 800;
       padding: 10px 14px; }
  ul#routes button.pick small { display: block; font-size: 14px; font-weight: 700; color: #b7c3d6; margin-top: 4px; }
  ul#routes button.pick.on { border-color: #3ddc84; background: #0d3d22; }
  #go, #pause, #resume, #stop, #dry { border: none; border-radius: 16px; color: #fff; font-weight: 900; letter-spacing: 0.3px; }
  #dry { width: 100%; min-height: 72px; font-size: 22px; background: #243044; color: #fff;
         border: 3px solid #7db2ff; margin-bottom: 10px; }
  #dry-out { white-space: pre-wrap; font-size: 16px; font-weight: 800; line-height: 1.4;
             background: #12151c; border: 3px solid #2c3344; border-radius: 14px;
             padding: 12px; margin-bottom: 10px; min-height: 0; }
  #dry-out:empty { display: none; }
  #dry-out.ok { border-color: #3ddc84; color: #d9ffe8; }
  #dry-out.bad { border-color: #ff5a6a; color: #ffe1e4; background: #2a1014; }
  #unplug { display: flex; align-items: flex-start; gap: 14px; background: #ffe14a; color: #111;
            border: 4px solid #fff; border-radius: 14px; padding: 14px; font-size: 18px;
            font-weight: 900; line-height: 1.3; margin-bottom: 10px; }
  #unplug[hidden] { display: none; }
  #unplug input { width: 32px; height: 32px; flex: 0 0 auto; margin-top: 2px; }
  #go { width: 100%; min-height: 112px; font-size: 28px; background: #148a3c; margin-bottom: 10px; }
  .row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 10px; }
  #pause, #resume, #stop { min-height: 84px; font-size: 22px; }
  #pause { background: #b45309; }
  #resume { background: #1d4ed8; }
  #stop { width: 100%; background: #d8192b; }
  button:disabled { opacity: 0.45; }
  #msg { text-align: center; font-size: 16px; font-weight: 700; color: #ffd166; min-height: 22px; margin-top: 10px; }
</style>
</head>
<body>
<header>
  <div>
    <h1>Routes</h1>
    <p>Starts a saved route. The robot drives.</p>
  </div>
  <div><a href="/drive" class="nav-link">Drive</a><a href="/teach" class="nav-link">Teach</a></div>
</header>
<main>
  <div id="banner">
    <div class="k">ROUTE</div>
    <div id="state">IDLE</div>
    <div id="detail">segment — · mode —</div>
  </div>
  <h2>Saved routes</h2>
  <ul id="routes"></ul>
  <button id="dry" disabled>Dry-Run Check</button>
  <div id="dry-out"></div>
  <label id="unplug" hidden>
    <input id="unplug-box" type="checkbox">
    <span>I have physically unplugged the charger lead & garage door is open</span>
  </label>
  <button id="go" disabled>START</button>
  <div class="row">
    <button id="pause">PAUSE</button>
    <button id="resume">RESUME</button>
  </div>
  <button id="stop">STOP</button>
  <div id="msg"></div>
</main>
<script>
let busy = false, selected = '', selectedFile = '', needsUnplug = false;
const $ = id => document.getElementById(id);
function esc(s) {
  return String(s == null ? '' : s).replace(/[&<>"']/g, c => '&#' + c.charCodeAt(0) + ';');
}
function stem(file) {
  return String(file || '').replace(/\.json$/i, '');
}
function renderStatus(st) {
  const state = (st && st.state) || 'IDLE';
  $('banner').className = state;
  $('state').textContent = state;
  const idx = st && st.segment_index;
  const total = st && st.segment_total;
  const typ = (st && st.segment_type) || '—';
  let seg = 'segment —';
  if (idx != null && idx !== undefined && st && 'segment_index' in st) {
    seg = 'segment index ' + idx + (total != null ? ' / ' + total : '') + ' · ' + typ;
  }
  const mode = (st && (st.mode || st.active_mode)) || '—';
  const reason = (st && (st.pause_reason || st.abort_reason)) || '';
  const estop = st && st.phone_estop_latched ? ' · PHONE E-STOP' : '';
  $('detail').textContent = seg + ' · mode ' + mode + (reason ? ' · ' + reason : '') + estop;
}
function syncGo() {
  const box = $('unplug-box');
  if (!needsUnplug && box.checked) box.checked = false;
  $('unplug').hidden = !needsUnplug;
  const confirmed = !needsUnplug || box.checked;
  $('go').disabled = !selected || !confirmed;
  $('dry').disabled = !selected;
}
function renderList(routes) {
  let still = false;
  $('routes').innerHTML = routes.length ? routes.map(row => {
    const file = row.file || '';
    const name = stem(file);
    const on = name && name === selected ? ' on' : '';
    if (on) {
      still = true;
      needsUnplug = row.has_exit_indoor === true;
      selectedFile = file;
    }
    const count = row.segments == null ? '?' : row.segments;
    const exit = row.has_exit_indoor === true ? '1' : '0';
    return '<li><button class="pick' + on + '" data-name="' + esc(name) + '" data-file="'
      + esc(file) + '" data-exit="' + exit + '">'
      + esc(row.name || name) + '<small>' + esc(file) + ' · ' + esc(count) + ' segments</small></button></li>';
  }).join('') : '<li>No routes yet. Compile one on Teach.</li>';
  if (!still) {
    selected = '';
    selectedFile = '';
    needsUnplug = false;
  }
  document.querySelectorAll('button.pick').forEach(btn => {
    btn.onclick = () => {
      selected = btn.getAttribute('data-name') || '';
      selectedFile = btn.getAttribute('data-file') || '';
      needsUnplug = btn.getAttribute('data-exit') === '1';
      $('dry-out').textContent = '';
      $('dry-out').className = '';
      document.querySelectorAll('button.pick').forEach(b => b.classList.toggle('on', b === btn));
      syncGo();
    };
  });
  syncGo();
}
async function poll() {
  try {
    const r = await fetch('/api/route/status', {cache: 'no-store'});
    const st = await r.json();
    if (!r.ok && !st.state) {
      $('banner').className = '';
      $('state').textContent = 'OFFLINE';
      $('detail').textContent = st.error || 'route status unavailable';
      return;
    }
    renderStatus(st);
  } catch (e) {
    $('banner').className = '';
    $('state').textContent = 'OFFLINE';
    $('detail').textContent = 'network error';
  }
}
async function loadRoutes() {
  try {
    const r = await fetch('/api/route/list', {cache: 'no-store'});
    const j = await r.json();
    renderList((j && j.routes) || []);
  } catch (e) { /* banner shows offline */ }
}
async function post(url, body) {
  if (busy) return;
  busy = true;
  $('msg').textContent = '';
  try {
    const r = await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(body || {})});
    const j = await r.json();
    if (!j.ok) $('msg').textContent = j.reason || j.error || 'failed';
    if (j.route) renderStatus(j.route);
  } catch (e) {
    $('msg').textContent = 'network error';
  } finally {
    busy = false;
    poll();
  }
}
function renderDry(j) {
  const box = $('dry-out');
  if (!j || !j.ok) {
    box.className = 'bad';
    box.textContent = (j && (j.error || j.reason)) || 'dry-run failed';
    return;
  }
  if ((j.legs || []).some(leg => leg && leg.type === 'EXIT_INDOOR')) {
    needsUnplug = true;
    syncGo();
  }
  const lines = [j.verdict + ' · ' + j.total_distance_m + ' m'];
  (j.legs || []).forEach(leg => {
    const flags = (leg.safety_flags || []).join(', ');
    lines.push((leg.index + 1) + '. ' + leg.type + ' ' + (leg.id || '')
      + ' · ' + leg.distance_m + ' m' + (flags ? ' · ' + flags : ''));
  });
  (j.warnings || []).forEach(w => lines.push('! ' + w));
  box.className = j.verdict === 'READY' ? 'ok' : 'bad';
  box.textContent = lines.join('\n');
}
async function dryRun() {
  if (!selectedFile || busy) return;
  busy = true;
  $('msg').textContent = '';
  try {
    const r = await fetch('/api/route/dry_run', {method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({route: selectedFile})});
    const j = await r.json();
    renderDry(j);
    if (!j.ok) $('msg').textContent = j.error || j.reason || 'dry-run failed';
  } catch (e) {
    $('dry-out').className = 'bad';
    $('dry-out').textContent = 'network error';
    $('msg').textContent = 'network error';
  } finally {
    busy = false;
  }
}
$('unplug-box').onchange = syncGo;
$('dry').onclick = dryRun;
$('go').onclick = () => {
  if (!selected) return;
  const body = {name: selected};
  if (needsUnplug) {
    if (!$('unplug-box').checked) return;
    body.charger_lead_unplugged_confirmed = true;
  }
  post('/api/route/start', body);
};
$('pause').onclick = () => post('/api/route/pause', {reason: 'operator_pause'});
$('resume').onclick = () => post('/api/route/resume', {});
$('stop').onclick = () => post('/api/route/stop', {});
poll(); loadRoutes();
setInterval(poll, 1000);
setInterval(loadRoutes, 3000);
</script>
</body>
</html>
"""
