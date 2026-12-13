"""Teach-drive phone page and API (``pi_app/hardware/route_teach_recorder.py``).

Routes, all local-peer only (``peer_guard``):

- ``GET /teach``: marker buttons, RTK badge, sample and marker counts.
- ``GET /api/teach/status``: recorder status plus the live fix. While a drive
  is open this also appends one throttled telemetry sample.
- ``GET /api/teach/list``: JSONL logs in the recorder directory.
- ``POST /api/teach/start``: body ``{"name": "route"}``.
- ``POST /api/teach/marker``: body ``{"kind": "GATE_STAGE", "gate_type": "farm", "label": ""}``.
- ``POST /api/teach/stop``.
- ``POST /api/teach/compile``: body ``{"filename": "<file>.jsonl", "route_name": "<optional>", "allow_float": false}``.
  Compiles that JSONL into ``routes_dir/<safe_name>.json`` (default ``data/routes``).

``post_guard``, when passed, is an extra decorator around the POST views
(inside ``local_peer_required``). The page only reads telemetry and writes
the teach log. It does not command the motors.
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
from pathlib import Path
from typing import Any, Callable, Optional

from pi_app.web.peer_guard import local_peer_required

logger = logging.getLogger(__name__)


def _json(body: Any, status: int = 200):
    from flask import Response
    return Response(json.dumps(body), status=status, content_type="application/json")


def _live(sample: Any) -> dict[str, Any]:
    src = sample if isinstance(sample, dict) else {}
    gps = src.get("gps") if isinstance(src.get("gps"), dict) else {}
    imu = src.get("imu") if isinstance(src.get("imu"), dict) else {}

    def pick(key, *alts):
        if key in src:
            return src.get(key)
        for alt in alts:
            if isinstance(alt, tuple):
                box, inner = alt
                if isinstance(box, dict) and inner in box:
                    return box.get(inner)
        return None

    return {
        "fix": pick("fix", "fix_quality", (gps, "fix_quality"), (gps, "fix")),
        "lat": pick("lat", (gps, "lat")),
        "lon": pick("lon", (gps, "lon")),
        "heading_deg": pick("heading_deg", (imu, "heading_deg")),
        "speed_mps": src.get("speed_mps"),
        "odom_dist_m": src.get("odom_dist_m"),
        "ts": src.get("ts", src.get("timestamp")),
    }


def _resolve_inside(root: Path, relative: str) -> Path:
    """File under ``root``. Rejects absolute paths, ``..``, and symlinks that leave ``root``."""
    if not isinstance(relative, str) or not relative.strip():
        raise ValueError("path is required")
    rel = Path(relative.strip())
    if rel.is_absolute() or ".." in rel.parts:
        raise ValueError("path escapes directory")
    root_real = Path(root).resolve()
    candidate = root_real.joinpath(*rel.parts).resolve()
    try:
        candidate.relative_to(root_real)
    except ValueError as exc:
        raise ValueError("path escapes directory") from exc
    return candidate


def _atomic_write_json(dest: Path, payload: dict) -> None:
    """Write ``payload`` then ``os.replace`` it onto ``dest`` (same directory)."""
    dest.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{dest.name}.", suffix=".tmp", dir=str(dest.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=2)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, dest)
    except Exception:
        try:
            tmp_path.unlink()
        except OSError:
            pass
        raise


def register_route_teach_routes(
    app,
    recorder,
    sample_provider: Optional[Callable[[], Any]] = None,
    post_guard=None,
    routes_dir: Optional[Path] = None,
):
    """Add the teach page and ``/api/teach/*``. Returns ``recorder`` (for tests)."""
    from flask import request

    if routes_dir is None:
        routes_dir = Path(__file__).resolve().parents[2] / "data" / "routes"
    routes_dir = Path(routes_dir)
    app.extensions["route_teach_recorder"] = recorder
    app.extensions["route_teach_routes_dir"] = routes_dir

    def read_sample() -> dict:
        if sample_provider is None:
            return {}
        try:
            sample = sample_provider()
        except Exception:
            logger.warning("Teach UI: sample provider failed", exc_info=True)
            return {}
        return sample if isinstance(sample, dict) else {}

    def snapshot(*, record: bool) -> dict[str, Any]:
        sample = read_sample()
        if record:
            try:
                if recorder.status().get("recording"):
                    recorder.record_sample(sample)
            except Exception:
                logger.warning("Teach UI: sample write failed", exc_info=True)
        st = recorder.status()
        st["live"] = _live(sample)
        return st

    def guard_get(view):
        return local_peer_required(view)

    def guard_post(view):
        if post_guard is not None:
            view = post_guard(view)
        return local_peer_required(view)

    @app.route("/teach", methods=["GET"])
    @guard_get
    def teach_page():
        from flask import Response
        return Response(TEACH_HTML, content_type="text/html; charset=utf-8")

    @app.route("/api/teach/status", methods=["GET"])
    @guard_get
    def api_teach_status():
        return _json(snapshot(record=True))

    @app.route("/api/teach/list", methods=["GET"])
    @guard_get
    def api_teach_list():
        try:
            rows = recorder.list_recordings()
        except Exception as exc:
            logger.warning("Teach UI: list failed", exc_info=True)
            return _json({"ok": False, "error": str(exc)}, 500)
        return _json({"ok": True, "recordings": rows})

    @app.route("/api/teach/start", methods=["POST"])
    @guard_post
    def api_teach_start():
        payload = request.get_json(silent=True)
        if payload is None:
            payload = {}
        if not isinstance(payload, dict) or not set(payload) <= {"name"}:
            return _json({"ok": False, "error": "body keys: name"}, 400)
        name = payload.get("name", "route")
        if name is None:
            name = "route"
        if not isinstance(name, str):
            return _json({"ok": False, "error": "name must be a string"}, 400)
        try:
            st = recorder.start(name)
        except ValueError as exc:
            msg = str(exc)
            code = 409 if msg == "already recording" else 400
            return _json({"ok": False, "error": msg}, code)
        except OSError as exc:
            logger.warning("Teach UI: start failed", exc_info=True)
            return _json({"ok": False, "error": str(exc)}, 500)
        st = snapshot(record=False)
        st["ok"] = True
        return _json(st)

    @app.route("/api/teach/marker", methods=["POST"])
    @guard_post
    def api_teach_marker():
        payload = request.get_json(silent=True)
        if payload is None:
            payload = {}
        allowed = {"kind", "gate_type", "gate_kind", "label"}
        if not isinstance(payload, dict) or not set(payload) <= allowed or "kind" not in payload:
            return _json({"ok": False, "error": "body keys: kind, gate_type, label"}, 400)
        kind = payload.get("kind")
        if not isinstance(kind, str) or not kind.strip():
            return _json({"ok": False, "error": "kind is required"}, 400)
        gate_type = payload.get("gate_type", payload.get("gate_kind"))
        label = payload.get("label", "")
        if label is None:
            label = ""
        if not isinstance(label, str):
            return _json({"ok": False, "error": "label must be a string"}, 400)
        sample = read_sample()
        try:
            if recorder.status().get("recording"):
                recorder.record_sample(sample)
            marker = recorder.add_marker(kind, gate_type=gate_type, label=label, sample=sample or None)
        except ValueError as exc:
            msg = str(exc)
            code = 409 if msg == "not recording" else 400
            return _json({"ok": False, "error": msg}, code)
        except OSError as exc:
            logger.warning("Teach UI: marker write failed", exc_info=True)
            return _json({"ok": False, "error": str(exc)}, 500)
        st = snapshot(record=False)
        return _json({"ok": True, "marker": marker, "status": st})

    @app.route("/api/teach/stop", methods=["POST"])
    @guard_post
    def api_teach_stop():
        try:
            summary = recorder.stop()
        except ValueError as exc:
            return _json({"ok": False, "error": str(exc)}, 409)
        except OSError as exc:
            logger.warning("Teach UI: stop failed", exc_info=True)
            return _json({"ok": False, "error": str(exc)}, 500)
        st = snapshot(record=False)
        return _json({"ok": True, "summary": summary, "status": st})

    @app.route("/api/teach/compile", methods=["POST"])
    @guard_post
    def api_teach_compile():
        """Compile one teach JSONL into a route_v2 file under ``routes_dir``."""
        from pi_app.control.route_schema import RouteSchemaError, parse_route_v2
        from pi_app.hardware.route_teach_recorder import safe_name
        from tools.build_route import build_route_from_samples, parse_teach_jsonl

        payload = request.get_json(silent=True)
        if payload is None:
            payload = {}
        allowed = {"filename", "route_name", "allow_float"}
        if not isinstance(payload, dict) or not set(payload) <= allowed or "filename" not in payload:
            return _json({"ok": False, "error": "body keys: filename, route_name, allow_float"}, 400)
        filename = payload.get("filename")
        if not isinstance(filename, str) or not filename.strip():
            return _json({"ok": False, "error": "filename is required"}, 400)
        if "route_name" in payload and payload["route_name"] is not None and not isinstance(payload["route_name"], str):
            return _json({"ok": False, "error": "route_name must be a string"}, 400)
        allow_float = payload.get("allow_float", False)
        if not isinstance(allow_float, bool):
            return _json({"ok": False, "error": "allow_float must be a boolean"}, 400)
        try:
            src = _resolve_inside(recorder.out_dir, filename)
        except ValueError as exc:
            return _json({"ok": False, "error": str(exc)}, 400)
        if not src.is_file():
            return _json({"ok": False, "error": "recording not found"}, 400)
        raw_name = payload.get("route_name")
        if raw_name is None or not str(raw_name).strip():
            raw_name = src.stem
        try:
            route_name = safe_name(raw_name)
            samples, markers = parse_teach_jsonl(src.read_text(encoding="utf-8").splitlines())
            built = build_route_from_samples(samples, markers, name=route_name)
            validated = parse_route_v2(built.route)
            if built.rtk_gaps and not allow_float:
                gap = built.rtk_gaps[0]
                return _json({
                    "ok": False,
                    "error": (
                        f"non-RTK-Fixed stretch in {gap.segment_id}: "
                        f"{gap.sample_count} samples, fix {gap.min_fix}..{gap.max_fix}"
                        + (f" ({len(built.rtk_gaps)} gaps)" if len(built.rtk_gaps) != 1 else "")
                        + "; re-teach or pass allow_float"
                    ),
                }, 400)
            dest = _resolve_inside(routes_dir, f"{route_name}.json")
            _atomic_write_json(dest, validated.to_json())
        except (RouteSchemaError, ValueError) as exc:
            return _json({"ok": False, "error": str(exc)}, 400)
        except OSError as exc:
            logger.warning("Teach UI: compile failed", exc_info=True)
            return _json({"ok": False, "error": str(exc)}, 500)
        segments = [seg.to_json() for seg in validated.segments]
        return _json({
            "ok": True,
            "route_file": dest.name,
            "segment_count": len(validated),
            "segments": segments,
        })

    return recorder


TEACH_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>WALL-E — Teach Drive</title>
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
  #fix { display: flex; align-items: center; justify-content: space-between; gap: 12px;
         border-radius: 16px; padding: 14px 16px; margin-bottom: 12px; min-height: 76px;
         background: #3a1218; border: 3px solid #ff5a6a; }
  #fix.fixed { background: #0d3d22; border-color: #3ddc84; }
  #fix.float { background: #3d2e08; border-color: #ffc14d; }
  #fix .k { font-size: 13px; font-weight: 700; letter-spacing: 0.8px; color: #d5deea; }
  #fix .v { font-size: 28px; font-weight: 900; letter-spacing: 0.4px; }
  #fix .sub { font-size: 14px; color: #e7edf6; font-variant-numeric: tabular-nums; text-align: right; }
  input[type=text] { width: 100%; background: #12151c; color: #fff; border: 2px solid #3a4256;
         border-radius: 12px; padding: 14px; font-size: 18px; margin-bottom: 12px; font-weight: 600; }
  #go { width: 100%; min-height: 112px; border: none; border-radius: 18px; font-size: 28px;
        font-weight: 900; letter-spacing: 0.4px; color: #fff; background: #148a3c; }
  #go.rec { background: #d8192b; }
  #go:disabled, .mk:disabled { opacity: 0.45; }
  #counts { text-align: center; font-size: 22px; font-weight: 800; font-variant-numeric: tabular-nums;
            margin: 12px 0 4px; color: #fff; }
  #file { text-align: center; font-size: 13px; color: #b7c3d6; min-height: 18px; margin-bottom: 8px;
          word-break: break-all; }
  #msg { text-align: center; font-size: 16px; font-weight: 700; color: #ffd166; min-height: 22px; margin-bottom: 10px; }
  h2 { font-size: 13px; color: #d5deea; text-transform: uppercase; letter-spacing: 0.6px;
       margin: 8px 0; font-weight: 800; }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .gate-row { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 10px; margin-bottom: 10px; }
  .mk { min-height: 84px; border: none; border-radius: 16px; color: #fff; font-size: 18px;
        font-weight: 900; letter-spacing: 0.2px; padding: 8px; line-height: 1.15; }
  .mk small { display: block; font-size: 14px; font-weight: 700; opacity: 0.95; margin-top: 4px; }
  .mk.start { background: #1d4ed8; }
  .mk.door { background: #0f766e; }
  .mk.farm { background: #c2410c; }
  .mk.wire { background: #b45309; }
  .mk.man { background: #9a3412; }
  .mk.clear { background: #15803d; }
  .mk.bridge { background: #6d28d9; }
  .mk.barn { background: #92400e; }
  .mk.stop { background: #be123c; min-height: 96px; font-size: 22px; }
  .wide { grid-column: 1 / -1; }
  ul#log { list-style: none; }
  ul#log li { background: #12151c; border: 2px solid #2c3344; border-radius: 12px;
              padding: 12px 14px; margin-bottom: 8px; font-size: 16px; font-weight: 700; }
  ul#log li span, ul#recs li .meta { display: block; color: #b7c3d6; font-size: 13px; font-weight: 600; margin-top: 3px; }
  ul#recs li { background: #12151c; border: 2px solid #2c3344; border-radius: 12px;
               padding: 12px 14px; margin-bottom: 8px; font-size: 16px; font-weight: 700;
               display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
  ul#recs li .meta { flex-basis: 100%; }
  button.compile { margin-left: auto; min-height: 52px; min-width: 132px; border: none; border-radius: 12px;
                   background: #1d4ed8; color: #fff; font-size: 18px; font-weight: 900; padding: 8px 16px; }
  button.compile:disabled { opacity: 0.45; }
  .cstat { flex-basis: 100%; font-size: 15px; font-weight: 700; min-height: 20px; }
  .cstat.ok { color: #3ddc84; }
  .cstat.bad { color: #ff8b98; }
  .cstat a { color: #9ec1ff; }
</style>
</head>
<body>
<header>
  <div>
    <h1>Teach Drive</h1>
    <p>Marks the route. Does not move the robot.</p>
  </div>
  <div><a href="/routes" class="nav-link">Routes</a><a href="/drive" class="nav-link">Drive</a><a href="/" class="nav-link">Live</a></div>
</header>
<main>
  <div id="fix">
    <div><div class="k">RTK FIX</div><div class="v" id="fixv">NO FIX</div></div>
    <div class="sub" id="fixsub">—</div>
  </div>
  <input type="text" id="name" placeholder="route name" maxlength="48" value="route"
         autocapitalize="off" autocorrect="off" spellcheck="false">
  <button id="go">START TEACH DRIVE</button>
  <div id="counts">0 samples · 0 markers</div>
  <div id="file"></div>
  <div id="msg"></div>
  <h2>Markers</h2>
  <div class="grid" style="margin-bottom:10px">
    <button class="mk start" data-kind="START">START</button>
    <button class="mk door" data-kind="DOOR_CLEAR">DOOR CLEAR</button>
  </div>
  <div class="gate-row">
    <button class="mk farm" data-kind="GATE_STAGE" data-gate="farm">GATE STAGE<small>farm</small></button>
    <button class="mk wire" data-kind="GATE_STAGE" data-gate="wire">GATE STAGE<small>wire</small></button>
    <button class="mk man" data-kind="GATE_STAGE" data-gate="man">GATE STAGE<small>man</small></button>
  </div>
  <div class="grid">
    <button class="mk clear wide" data-kind="GATE_CLEAR">GATE CLEAR</button>
    <button class="mk bridge" data-kind="BRIDGE_START">BRIDGE START</button>
    <button class="mk bridge" data-kind="BRIDGE_END">BRIDGE END</button>
    <button class="mk barn" data-kind="BARN_STAGE">BARN STAGE</button>
    <button class="mk stop" data-kind="STOP">STOP</button>
  </div>
  <h2 style="margin-top:16px">Recordings</h2>
  <ul id="recs"></ul>
  <h2 style="margin-top:16px">Recent markers</h2>
  <ul id="log"></ul>
</main>
<script>
let recording = false, busy = false;
const $ = id => document.getElementById(id);
function esc(s) {
  return String(s == null ? '' : s).replace(/[&<>"']/g, c => '&#' + c.charCodeAt(0) + ';');
}
function fixLabel(fix) {
  const n = Number(fix);
  if (n === 4) return ['RTK FIXED', 'fixed'];
  if (n === 5) return ['RTK FLOAT', 'float'];
  if (n === 2) return ['DGPS', ''];
  if (n === 1) return ['GPS', ''];
  return ['NO FIX', ''];
}
function render(st) {
  recording = !!st.recording;
  const live = st.live || {};
  const fl = fixLabel(live.fix);
  const box = $('fix');
  box.className = fl[1];
  $('fixv').textContent = fl[0];
  const lat = live.lat == null ? '—' : Number(live.lat).toFixed(7);
  const lon = live.lon == null ? '—' : Number(live.lon).toFixed(7);
  const hdg = live.heading_deg == null ? '—' : Number(live.heading_deg).toFixed(1) + '°';
  $('fixsub').textContent = lat + '\n' + lon + '\n' + hdg;
  const go = $('go');
  go.classList.toggle('rec', recording);
  go.textContent = recording ? 'STOP TEACH DRIVE' : 'START TEACH DRIVE';
  document.querySelectorAll('.mk').forEach(b => { b.disabled = !recording; });
  const samples = recording ? st.sample_count : ((st.last_summary && st.last_summary.sample_count) || 0);
  const markers = recording ? st.marker_count : ((st.last_summary && st.last_summary.marker_count) || 0);
  $('counts').textContent = samples + ' samples · ' + markers + ' markers';
  const path = (recording && st.path) || (st.last_summary && st.last_summary.path) || '';
  $('file').textContent = path ? path.split('/').pop() : '';
  const rows = st.markers || (st.last_summary && st.last_summary.markers) || [];
  $('log').innerHTML = rows.map(m => {
    const gate = m.gate_kind ? ' · ' + esc(m.gate_kind) : '';
    const label = m.label ? ' · ' + esc(m.label) : '';
    const pose = (m.lat == null) ? '' : (Number(m.lat).toFixed(6) + ', ' + Number(m.lon).toFixed(6));
    return '<li>' + esc(m.marker) + gate + label + '<span>' + esc(pose) + '</span></li>';
  }).join('');
}
async function poll() {
  try {
    const r = await fetch('/api/teach/status', {cache: 'no-store'});
    render(await r.json());
  } catch (e) {
    $('fixv').textContent = 'OFFLINE';
  }
}
$('go').onclick = async () => {
  if (busy) return;
  busy = true; $('go').disabled = true; $('msg').textContent = '';
  try {
    let r;
    if (recording) {
      r = await fetch('/api/teach/stop', {method: 'POST'});
    } else {
      const name = ($('name').value || 'route').trim() || 'route';
      r = await fetch('/api/teach/start', {method: 'POST',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify({name: name})});
    }
    const j = await r.json();
    if (!j.ok) $('msg').textContent = j.error || 'failed';
    render(j.status || j);
  } catch (e) { $('msg').textContent = 'network error'; }
  finally { busy = false; $('go').disabled = false; }
};
document.querySelectorAll('.mk').forEach(btn => {
  btn.onclick = async () => {
    if (busy || !recording) return;
    busy = true; $('msg').textContent = '';
    const body = {kind: btn.dataset.kind, label: ''};
    if (btn.dataset.gate) body.gate_type = btn.dataset.gate;
    try {
      const r = await fetch('/api/teach/marker', {method: 'POST',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
      const j = await r.json();
      if (!j.ok) $('msg').textContent = j.error || 'failed';
      if (j.status) render(j.status);
      else await poll();
    } catch (e) { $('msg').textContent = 'network error'; }
    finally { busy = false; }
  };
});
const compileMsg = {};
let recSig = '', listTick = 0;
function bindCompile() {
  document.querySelectorAll('button.compile').forEach(btn => {
    btn.onclick = () => compileFile(btn);
  });
}
function renderRecs(rows) {
  const sig = rows.map(row => [row.filename, row.sample_count, row.marker_count, row.active].join(':')).join('|');
  if (sig === recSig && $('recs').childElementCount) return;
  recSig = sig;
  $('recs').innerHTML = rows.length ? rows.map(row => {
    const fn = row.filename;
    const note = compileMsg[fn] || {cls: '', html: ''};
    return '<li><div>' + esc(fn) + '<span class="meta">' + row.sample_count + ' samples · '
      + row.marker_count + ' markers' + (row.active ? ' · recording' : '') + '</span></div>'
      + '<button class="compile" data-file="' + esc(fn) + '"' + (row.active ? ' disabled' : '') + '>Compile</button>'
      + '<div class="cstat ' + note.cls + '">' + (note.html || '') + '</div></li>';
  }).join('') : '<li>No recordings yet</li>';
  bindCompile();
}
async function loadRecs() {
  try {
    const r = await fetch('/api/teach/list', {cache: 'no-store'});
    const j = await r.json();
    renderRecs(j.recordings || []);
  } catch (e) { /* status poll reports offline */ }
}
async function compileFile(btn) {
  if (busy) return;
  const file = btn.getAttribute('data-file');
  busy = true;
  btn.disabled = true;
  compileMsg[file] = {cls: '', html: 'Compiling…'};
  recSig = '';
  await loadRecs();
  const again = document.querySelector('button.compile[data-file="' + CSS.escape(file) + '"]');
  if (again) again.disabled = true;
  try {
    const name = ($('name').value || '').trim();
    const body = {filename: file, allow_float: false};
    if (name) body.route_name = name;
    const r = await fetch('/api/teach/compile', {method: 'POST',
      headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
    const j = await r.json();
    if (!r.ok || !j.ok) {
      compileMsg[file] = {cls: 'bad', html: esc(j.error || 'compile failed')};
    } else {
      compileMsg[file] = {cls: 'ok', html: 'Saved ' + esc(j.route_file) + ' · ' + esc(j.segment_count)
        + ' segments · <a href="/routes">Open Routes</a>'};
    }
  } catch (e) {
    compileMsg[file] = {cls: 'bad', html: 'network error'};
  } finally {
    busy = false;
    recSig = '';
    await loadRecs();
  }
}
poll(); loadRecs(); setInterval(() => { poll(); if (++listTick % 4 === 0) loadRecs(); }, 500);
</script>
</body>
</html>
"""
