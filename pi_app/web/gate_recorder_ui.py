"""Gate drive recorder phone page and API (``pi_app/hardware/gate_pass_recorder.py``).

Routes, all local-peer only (``peer_guard``):

- ``GET /record``: the phone page (label pills, START / STOP, live count,
  the passes recorded so far).
- ``GET /api/gate_recorder``: recorder status and the last 20 passes.
- ``POST /api/gate_recorder/start``: body ``{"label": "...", "max_duration_s": 60}``.
- ``POST /api/gate_recorder/stop``.

The recorder only reads the OAK reader and the controller; nothing here
reaches the motors, the mode or the arm state.
"""

from __future__ import annotations

import json
import logging
from pathlib import Path
from typing import Any, Optional

from pi_app.hardware.gate_pass_recorder import DEFAULT_MAX_DURATION_S, GatePassRecorder
from pi_app.web.peer_guard import local_peer_required

logger = logging.getLogger(__name__)


def _json(body: Any, status: int = 200):
    from flask import Response
    return Response(json.dumps(body), status=status, content_type="application/json")


def register_gate_recorder_routes(app, oak_reader=None, controller=None,
                                  logs_dir: "str | Path" = "logs",
                                  recorder: Optional[GatePassRecorder] = None) -> GatePassRecorder:
    """Add the four routes to ``app``. Returns the recorder (for tests)."""
    from flask import request

    rec = recorder or GatePassRecorder(oak_reader, controller, logs_dir)
    app.extensions["gate_recorder"] = rec

    @app.route("/record", methods=["GET"])
    @local_peer_required
    def gate_recorder_page():
        from flask import Response
        return Response(RECORD_HTML, content_type="text/html; charset=utf-8")

    @app.route("/api/gate_recorder", methods=["GET"])
    @local_peer_required
    def api_gate_recorder_status():
        return _json(rec.get_status())

    @app.route("/api/gate_recorder/start", methods=["POST"])
    @local_peer_required
    def api_gate_recorder_start():
        payload = request.get_json(silent=True)
        if payload is None:
            payload = {}
        if not isinstance(payload, dict) or not set(payload) <= {"label", "max_duration_s"}:
            return _json({"ok": False, "error": "body keys: label, max_duration_s"}, 400)
        max_s = payload.get("max_duration_s", DEFAULT_MAX_DURATION_S)
        if isinstance(max_s, bool) or not isinstance(max_s, (int, float)):
            return _json({"ok": False, "error": "max_duration_s must be a number"}, 400)
        ok, msg = rec.start(payload.get("label"), max_s)
        if not ok:
            status = 409 if msg in ("already recording",) or msg.startswith("low disk") else (
                503 if msg == "no OAK reader" else 400)
            return _json({"ok": False, "error": msg}, status)
        return _json({"ok": True, "session_id": msg, "status": rec.get_status()})

    @app.route("/api/gate_recorder/stop", methods=["POST"])
    @local_peer_required
    def api_gate_recorder_stop():
        ok, summary = rec.stop()
        if not ok:
            return _json({"ok": False, **summary}, 409)
        return _json({"ok": True, "summary": summary, "status": rec.get_status()})

    return rec


RECORD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>WALL-E — Gate Recorder</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
         background: #0f1117; color: #e0e0e0; -webkit-tap-highlight-color: transparent; }
  header { background: #1a1d27; padding: 12px 16px; display: flex; align-items: center;
           justify-content: space-between; border-bottom: 1px solid #2a2d37; }
  header h1 { font-size: 17px; font-weight: 600; color: #fff; }
  .nav-link { color: #7aa2f7; text-decoration: none; font-size: 13px; font-weight: 500; margin-left: 12px; }
  main { padding: 14px; max-width: 560px; margin: 0 auto; }
  .pills { display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 10px; }
  .pill { background: #1a1d27; color: #e0e0e0; border: 1px solid #2a2d37; border-radius: 999px;
          padding: 10px 14px; font-size: 15px; }
  .pill.sel { background: #7aa2f7; color: #0f1117; border-color: #7aa2f7; font-weight: 600; }
  input[type=text] { width: 100%; background: #1a1d27; color: #e0e0e0; border: 1px solid #2a2d37;
          border-radius: 8px; padding: 12px; font-size: 16px; margin-bottom: 14px; }
  #btn { width: 100%; height: 150px; border: none; border-radius: 18px; font-size: 26px;
         font-weight: 800; letter-spacing: 0.5px; color: #fff; background: #1f9d55; }
  #btn.rec { background: #e63946; animation: pulse 1.1s ease-in-out infinite; }
  #btn:disabled { opacity: 0.5; }
  @keyframes pulse { 0%,100% { box-shadow: 0 0 0 0 rgba(230,57,70,0.7); }
                     50% { box-shadow: 0 0 0 18px rgba(230,57,70,0); } }
  #counter { text-align: center; font-size: 20px; font-variant-numeric: tabular-nums;
             margin: 14px 0; min-height: 28px; color: #8a90a0; }
  #counter.on { color: #ff6b75; font-weight: 700; }
  #msg { text-align: center; font-size: 14px; color: #ffc15e; min-height: 20px; margin-bottom: 8px; }
  h2 { font-size: 12px; color: #aaa; text-transform: uppercase; letter-spacing: 0.5px; margin: 10px 0 8px; }
  table { width: 100%; border-collapse: collapse; font-size: 14px; }
  td, th { padding: 8px 6px; border-bottom: 1px solid #2a2d37; text-align: left; }
  th { color: #8a90a0; font-weight: 500; font-size: 12px; }
  td.n { text-align: right; font-variant-numeric: tabular-nums; }
</style>
</head>
<body>
<header>
  <h1>Gate Recorder</h1>
  <div><a href="/drive" class="nav-link">Drive</a><a href="/" class="nav-link">Live</a></div>
</header>
<main>
  <div class="pills" id="pills">
    <button class="pill sel" data-l="red_gate">red_gate</button>
    <button class="pill" data-l="electric_fence">electric_fence</button>
    <button class="pill" data-l="man_gate">man_gate</button>
    <button class="pill" data-l="partial_gate">partial_gate</button>
  </div>
  <input type="text" id="custom" placeholder="custom label (a-z 0-9 _ -)" maxlength="32"
         autocapitalize="off" autocorrect="off" spellcheck="false">
  <button id="btn">START RECORDING PASS</button>
  <div id="counter">idle</div>
  <div id="msg"></div>
  <h2>Passes</h2>
  <table><thead><tr><th>#</th><th>Label</th><th class="n">Frames</th><th class="n">Sec</th><th class="n">MB</th></tr></thead>
  <tbody id="passes"></tbody></table>
</main>
<script>
const LABEL_RE = /^[a-zA-Z0-9_-]{1,32}$/;
let label = 'red_gate', recording = false, busy = false;
const $ = id => document.getElementById(id);
document.querySelectorAll('.pill').forEach(p => p.onclick = () => {
  document.querySelectorAll('.pill').forEach(q => q.classList.remove('sel'));
  p.classList.add('sel'); label = p.dataset.l; $('custom').value = '';
});
$('custom').oninput = () => {
  if ($('custom').value) document.querySelectorAll('.pill').forEach(q => q.classList.remove('sel'));
};
function curLabel() { return $('custom').value.trim() || label; }
function esc(s) { return String(s == null ? '' : s).replace(/[&<>"']/g, c => '&#' + c.charCodeAt(0) + ';'); }
function render(st) {
  recording = !!st.recording;
  const b = $('btn');
  b.classList.toggle('rec', recording);
  b.textContent = recording ? 'STOP RECORDING' : 'START RECORDING PASS';
  const c = $('counter');
  c.classList.toggle('on', recording);
  c.textContent = recording
    ? `REC · ${st.frames} frames · ${Number(st.elapsed_s).toFixed(1)} s / ${Number(st.max_duration_s).toFixed(0)} s`
    : (st.available ? 'idle' : 'no camera');
  if (st.last_error) $('msg').textContent = st.last_error;
  const rows = (st.sessions || []);
  $('passes').innerHTML = rows.map((s, i) =>
    `<tr><td>${rows.length - i}</td><td>${esc(s.label)}${s.complete ? '' : ' …'}</td>` +
    `<td class="n">${esc(s.frames)}</td><td class="n">${s.duration_s == null ? '' : Number(s.duration_s).toFixed(1)}</td>` +
    `<td class="n">${esc(s.size_mb)}</td></tr>`).join('');
}
async function poll() {
  try { const r = await fetch('/api/gate_recorder', {cache: 'no-store'}); render(await r.json()); }
  catch (e) { $('counter').textContent = 'offline'; }
}
$('btn').onclick = async () => {
  if (busy) return;
  busy = true; $('btn').disabled = true; $('msg').textContent = '';
  try {
    let r;
    if (recording) {
      r = await fetch('/api/gate_recorder/stop', {method: 'POST'});
    } else {
      const l = curLabel();
      if (!LABEL_RE.test(l)) { $('msg').textContent = 'label: letters, digits, _ or - (max 32)'; return; }
      r = await fetch('/api/gate_recorder/start', {method: 'POST',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify({label: l, max_duration_s: 60})});
    }
    const j = await r.json();
    if (!j.ok) $('msg').textContent = j.error || 'failed';
    if (j.status) render(j.status); else await poll();
  } catch (e) { $('msg').textContent = 'network error'; }
  finally { busy = false; $('btn').disabled = false; }
};
poll(); setInterval(poll, 500);
</script>
</body>
</html>
"""
