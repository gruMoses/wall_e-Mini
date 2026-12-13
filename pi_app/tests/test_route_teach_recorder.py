"""Teach-drive recorder, its phone page, and a compile round-trip through build_route."""

from __future__ import annotations

import functools
import json
import math
import threading
import time
from pathlib import Path

import pytest

from pi_app.hardware.route_teach_recorder import (
    MARKERS,
    RouteTeachRecorder,
    normalize_sample,
    safe_name,
)
from tools.build_route import VALID_MARKERS


LAT0 = 30.200000
LON0 = -95.400000


def _offset(east_m: float, north_m: float = 0.0) -> tuple[float, float]:
    dlat = math.degrees(north_m / 6_371_000.0)
    dlon = math.degrees(east_m / (6_371_000.0 * math.cos(math.radians(LAT0))))
    return LAT0 + dlat, LON0 + dlon


def _pt(ts: float, east_m: float, hdg: float = 90.0, fix: int = 4) -> dict:
    lat, lon = _offset(east_m)
    return {
        "ts": ts,
        "lat": lat,
        "lon": lon,
        "fix": fix,
        "heading_deg": hdg,
        "speed_mps": 0.6,
        "odom_dist_m": east_m,
    }


class Clock:
    def __init__(self, t: float = 1_700_000_000.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


def _rec(tmp_path, **kw) -> RouteTeachRecorder:
    kw.setdefault("min_interval_s", 0.0)
    return RouteTeachRecorder(tmp_path, **kw)


# ---------------------------------------------------------------- recorder


def test_marker_set_matches_compiler():
    assert MARKERS == VALID_MARKERS
    assert RouteTeachRecorder.MARKERS == VALID_MARKERS


def test_safe_name():
    assert safe_name(None) == "route"
    assert safe_name("  ") == "route"
    assert safe_name("yard gate") == "yard_gate"
    assert safe_name("a/../b") == "a_b"
    assert safe_name("red-gate") == "red-gate"
    with pytest.raises(ValueError):
        safe_name(5)


def test_start_sample_marker_stop(tmp_path):
    clock = Clock()
    rec = _rec(tmp_path, clock=clock)
    st = rec.start("yard gate")
    assert st["recording"] is True
    assert st["sample_count"] == 0 and st["marker_count"] == 0
    path = Path(st["path"])
    assert path.parent == tmp_path
    assert path.name.endswith("_yard_gate.jsonl")
    assert path.name[:15].count("_") == 1  # YYYYMMDD_HHMMSS

    with pytest.raises(ValueError, match="already recording"):
        rec.start("other")

    assert rec.record_sample(_pt(1.0, 1.0)) is True
    assert rec.record_sample(_pt(2.0, 2.0)) is True
    marker = rec.add_marker("GATE_STAGE", gate_type="Farm", label="red_gate", sample=_pt(3.0, 5.0, hdg=88.5))
    assert marker["marker"] == "GATE_STAGE"
    assert marker["gate_kind"] == "farm"
    assert marker["label"] == "red_gate"
    assert marker["heading_deg"] == pytest.approx(88.5)
    assert marker["odom_dist_m"] == pytest.approx(5.0)
    assert "lat" in marker and "lon" in marker and marker["fix"] == 4

    clock.t += 2.5
    summary = rec.stop()
    assert summary["sample_count"] == 2
    assert summary["marker_count"] == 1
    assert summary["duration_s"] == pytest.approx(2.5)
    assert summary["path"] == str(path)
    assert path.is_file()

    lines = [json.loads(x) for x in path.read_text(encoding="utf-8").splitlines()]
    assert len(lines) == 3
    assert set(lines[0]) >= {"ts", "lat", "lon", "fix", "heading_deg", "speed_mps", "odom_dist_m"}
    assert "marker" not in lines[0]
    assert lines[2]["marker"] == "GATE_STAGE" and lines[2]["gate_kind"] == "farm"

    idle = rec.status()
    assert idle["recording"] is False
    assert idle["sample_count"] == 0
    assert idle["last_summary"]["marker_count"] == 1
    with pytest.raises(ValueError, match="not recording"):
        rec.stop()
    with pytest.raises(ValueError, match="not recording"):
        rec.add_marker("STOP")


def test_invalid_marker_rejected(tmp_path):
    rec = _rec(tmp_path)
    rec.start("route")
    for bad in ("NOPE", "gate", "", "GATE-STAGE", "BEGIN"):
        with pytest.raises(ValueError, match="unknown marker"):
            rec.add_marker(bad)
    with pytest.raises(ValueError, match="gate_type"):
        rec.add_marker("GATE_STAGE", gate_type="cattle")
    with pytest.raises(ValueError, match="gate_type"):
        rec.add_marker("GATE_CLEAR", gate_type=3)
    assert rec.status()["marker_count"] == 0
    assert rec.record_sample(_pt(1.0, 1.0)) is True
    # A rejected marker must not land in the file.
    rec.stop()
    text = next(Path(tmp_path).glob("*.jsonl")).read_text(encoding="utf-8")
    assert "NOPE" not in text and "cattle" not in text
    assert text.count("\n") == 1


def test_every_marker_kind_round_trips(tmp_path):
    rec = _rec(tmp_path)
    rec.start("all")
    sample = _pt(1.0, 0.0)
    for kind in sorted(MARKERS):
        gate = "wire" if kind == "GATE_STAGE" else None
        rec.add_marker(kind, gate_type=gate, label="x", sample=sample)
    assert rec.status()["marker_count"] == len(MARKERS)
    rec.stop()


def test_throttle(tmp_path):
    clock = Clock()
    rec = RouteTeachRecorder(tmp_path, min_interval_s=1.0, clock=clock)
    rec.start("route")
    assert rec.record_sample(_pt(1.0, 0.0)) is True
    clock.t += 0.2
    assert rec.record_sample(_pt(2.0, 1.0)) is False
    clock.t += 0.8
    assert rec.record_sample(_pt(3.0, 2.0)) is True
    # Markers ignore the sample throttle.
    rec.add_marker("START", sample=_pt(3.0, 2.0))
    assert rec.status()["sample_count"] == 2
    assert rec.status()["marker_count"] == 1
    # Idle drops samples.
    rec.stop()
    assert rec.record_sample(_pt(4.0, 3.0)) is False


def test_nested_telemetry_is_flattened(tmp_path):
    rec = _rec(tmp_path)
    rec.start("route")
    assert rec.record_sample({
        "timestamp": 10.0,
        "gps": {"lat": 30.2, "lon": -95.4, "fix_quality": 4},
        "imu": {"heading_deg": 12.5},
        "vesc": {"actual_speed_mps": 0.4},
        "odom_dist_m": 3.0,
    })
    rec.stop()
    row = json.loads(next(Path(tmp_path).glob("*.jsonl")).read_text().strip())
    assert row["ts"] == pytest.approx(10.0)
    assert row["lat"] == pytest.approx(30.2)
    assert row["fix"] == 4
    assert row["heading_deg"] == pytest.approx(12.5)
    assert row["speed_mps"] == pytest.approx(0.4)
    assert row["odom_dist_m"] == pytest.approx(3.0)
    assert "gps" not in row


def test_normalize_sample_ignores_bad_numbers():
    out = normalize_sample({"ts": "nope", "lat": float("nan"), "fix": True, "heading_deg": "9"}, 4.0)
    assert out["ts"] == pytest.approx(4.0)
    assert out["lat"] is None
    assert out["fix"] == 0
    assert out["heading_deg"] == pytest.approx(9.0)


def test_same_second_filename_suffix(tmp_path):
    clock = Clock()
    rec = _rec(tmp_path, clock=clock)
    first = rec.start("route")["path"]
    rec.stop()
    second = rec.start("route")["path"]
    assert first != second
    assert Path(second).name.endswith("_route_2.jsonl")
    rec.stop()


def test_list_recordings(tmp_path):
    rec = _rec(tmp_path)
    assert rec.list_recordings() == []
    rec.start("alpha")
    rec.record_sample(_pt(1.0, 1.0))
    rec.add_marker("START", sample=_pt(1.0, 1.0))
    live = rec.list_recordings()
    assert len(live) == 1 and live[0]["active"] is True
    assert live[0]["sample_count"] == 1 and live[0]["marker_count"] == 1
    rec.stop()
    done = rec.list_recordings()
    assert done[0]["active"] is False
    assert done[0]["sample_count"] == 1 and done[0]["marker_count"] == 1
    assert done[0]["filename"].endswith("_alpha.jsonl")


def test_thread_safe_appends(tmp_path):
    rec = _rec(tmp_path, min_interval_s=0.0)
    rec.start("thr")
    errors = []
    accepted = []
    lock = threading.Lock()

    def worker(tid: int):
        local = []
        try:
            for i in range(40):
                ok = rec.record_sample(_pt(tid * 1000 + i, float(i), hdg=float(tid)))
                local.append(ok)
                if i % 17 == 0:
                    rec.add_marker("STOP", label=str(tid), sample=_pt(tid * 1000 + i, float(i)))
        except Exception as exc:  # pragma: no cover - fail the test via errors
            errors.append(exc)
        with lock:
            accepted.extend(local)

    threads = [threading.Thread(target=worker, args=(n,)) for n in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert errors == []
    summary = rec.stop()
    assert summary["sample_count"] == sum(1 for ok in accepted if ok)
    lines = Path(summary["path"]).read_text(encoding="utf-8").splitlines()
    parsed = [json.loads(x) for x in lines]
    assert len(parsed) == summary["sample_count"] + summary["marker_count"]
    assert summary["marker_count"] >= 6
    assert all(isinstance(row, dict) and "ts" in row for row in parsed)


# ---------------------------------------------------------------- web

flask = pytest.importorskip("flask")


def _provider_factory():
    state = {"n": 0}

    def provider():
        state["n"] += 1
        return _pt(time.time(), float(state["n"]), hdg=91.0, fix=4)

    return provider


@pytest.fixture
def client(tmp_path):
    from pi_app.web import peer_guard as pg
    from pi_app.web.route_teach_ui import register_route_teach_routes

    pg._limiter = pg._WarnLimiter()
    app = flask.Flask(__name__)
    rec = register_route_teach_routes(
        app,
        RouteTeachRecorder(tmp_path, min_interval_s=0.0),
        sample_provider=_provider_factory(),
        routes_dir=tmp_path / "routes",
    )
    app.testing = True
    return app.test_client(), rec


LOCAL = {"REMOTE_ADDR": "192.168.84.31"}
ROUTES = [
    ("GET", "/teach", None),
    ("GET", "/api/teach/status", None),
    ("GET", "/api/teach/list", None),
    ("POST", "/api/teach/start", {"name": "yard"}),
    ("POST", "/api/teach/marker", {"kind": "START"}),
    ("POST", "/api/teach/stop", None),
    ("POST", "/api/teach/compile", {"filename": "nope.jsonl", "allow_float": False}),
]


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_routes_refuse_public_peer(client, method, path, body):
    c, rec = client
    resp = c.open(path, method=method, json=body, environ_base={"REMOTE_ADDR": "203.0.113.7"})
    assert resp.status_code == 403
    assert resp.get_json()["error"] == "local network only"
    assert rec.status()["recording"] is False


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_routes_refuse_funnel(client, method, path, body):
    c, rec = client
    resp = c.open(path, method=method, json=body, environ_base={"REMOTE_ADDR": "127.0.0.1"},
                  headers={"Tailscale-Funnel-Request": "?1"})
    assert resp.status_code == 403
    assert rec.status()["recording"] is False


def test_teach_page(client):
    c, _ = client
    resp = c.get("/teach", environ_base=LOCAL)
    assert resp.status_code == 200 and resp.content_type.startswith("text/html")
    html = resp.get_data(as_text=True)
    for s in (
        "START TEACH DRIVE",
        "STOP TEACH DRIVE",
        "GATE STAGE",
        "farm",
        "wire",
        "man",
        "GATE CLEAR",
        "BRIDGE START",
        "BRIDGE END",
        "BARN STAGE",
        "DOOR CLEAR",
        "STOP",
        "RTK",
        "/api/teach/start",
        "/api/teach/marker",
        "/api/teach/stop",
        "/api/teach/compile",
        "Compile",
        "/routes",
    ):
        assert s in html


def test_api_start_marker_stop(client):
    c, rec = client
    st = c.get("/api/teach/status", environ_base=LOCAL).get_json()
    assert st["recording"] is False
    assert st["live"]["fix"] == 4
    r = c.post("/api/teach/start", json={"name": "pasture"}, environ_base=LOCAL)
    assert r.status_code == 200 and r.get_json()["ok"] is True
    assert r.get_json()["recording"] is True
    assert c.post("/api/teach/start", json={}, environ_base=LOCAL).status_code == 409

    r = c.post("/api/teach/marker", json={"kind": "gate_stage", "gate_type": "farm", "label": "red_gate"},
               environ_base=LOCAL)
    assert r.status_code == 200 and r.get_json()["ok"] is True
    marker = r.get_json()["marker"]
    assert marker["marker"] == "GATE_STAGE" and marker["gate_kind"] == "farm"
    assert marker["fix"] == 4 and marker["lat"] is not None
    st = c.get("/api/teach/status", environ_base=LOCAL).get_json()
    assert st["recording"] is True
    assert st["marker_count"] == 1
    assert st["sample_count"] >= 1
    assert st["markers"][0]["marker"] == "GATE_STAGE"

    listed = c.get("/api/teach/list", environ_base=LOCAL).get_json()
    assert listed["ok"] is True and listed["recordings"][0]["active"] is True

    r = c.post("/api/teach/stop", environ_base=LOCAL)
    body = r.get_json()
    assert r.status_code == 200 and body["ok"] is True
    assert body["summary"]["marker_count"] == 1
    assert body["summary"]["sample_count"] >= 1
    assert Path(body["summary"]["path"]).is_file()
    assert c.post("/api/teach/stop", environ_base=LOCAL).status_code == 409
    assert rec.status()["recording"] is False


@pytest.mark.parametrize("body", [
    {"kind": "NOPE"},
    {"kind": "GATE_STAGE", "gate_type": "cattle"},
    {"name": "nope"},
    {"other": 1},
    [],
])
def test_api_marker_bad_body(client, body):
    c, rec = client
    assert c.post("/api/teach/start", json={"name": "route"}, environ_base=LOCAL).status_code == 200
    r = c.post("/api/teach/marker", json=body, environ_base=LOCAL)
    assert r.status_code == 400
    assert rec.status()["marker_count"] == 0
    rec.stop()


def test_api_start_bad_body(client):
    c, rec = client
    assert c.post("/api/teach/start", json={"name": 5}, environ_base=LOCAL).status_code == 400
    assert c.post("/api/teach/start", json={"extra": True}, environ_base=LOCAL).status_code == 400
    assert rec.status()["recording"] is False


class _BoomFile:
    def __init__(self, when):
        self.when = when
        self.closed = False

    def write(self, _line):
        if self.when == "write":
            raise OSError("disk full")

    def flush(self):
        if self.when == "flush":
            raise OSError("disk full")

    def close(self):
        self.closed = True

    def fileno(self):
        raise OSError("closed")


def test_write_oserror_closes_and_stops_recording(tmp_path):
    rec = _rec(tmp_path)
    rec.start("route")
    boom = _BoomFile("write")
    rec._fh = boom
    with pytest.raises(OSError, match="disk full"):
        rec.record_sample(_pt(2.0, 1.0))
    assert boom.closed is True
    assert rec._fh is None
    assert rec.status()["recording"] is False
    assert rec.status()["sample_count"] == 0
    # A later start is allowed. The recorder is not stuck.
    assert rec.start("again")["recording"] is True


def test_marker_write_oserror_closes_and_stops_recording(tmp_path):
    rec = _rec(tmp_path)
    rec.start("route")
    boom = _BoomFile("flush")
    rec._fh = boom
    with pytest.raises(OSError, match="disk full"):
        rec.add_marker("STOP", sample=_pt(2.0, 1.0))
    assert boom.closed is True
    assert rec.status()["recording"] is False
    assert rec.status()["marker_count"] == 0
    assert rec.start("again")["recording"] is True


def test_stop_oserror_does_not_stick_recording(tmp_path):
    rec = _rec(tmp_path)
    rec.start("route")
    boom = _BoomFile("flush")
    rec._fh = boom
    with pytest.raises(OSError, match="disk full"):
        rec.stop()
    assert boom.closed is True
    assert rec.status()["recording"] is False
    assert rec.start("again")["recording"] is True


def test_api_oserror_returns_json_500(client, monkeypatch):
    c, rec = client

    def boom_start(_name="route"):
        raise OSError("disk full")

    monkeypatch.setattr(rec, "start", boom_start)
    r = c.post("/api/teach/start", json={"name": "yard"}, environ_base=LOCAL)
    assert r.status_code == 500
    assert r.content_type.startswith("application/json")
    body = r.get_json()
    assert body["ok"] is False
    assert "disk full" in body["error"]
    assert rec.status()["recording"] is False

    monkeypatch.undo()
    assert c.post("/api/teach/start", json={"name": "yard"}, environ_base=LOCAL).status_code == 200

    def boom_marker(*_a, **_k):
        raise OSError("marker disk full")

    monkeypatch.setattr(rec, "add_marker", boom_marker)
    r = c.post("/api/teach/marker", json={"kind": "START"}, environ_base=LOCAL)
    assert r.status_code == 500
    body = r.get_json()
    assert body["ok"] is False and "marker disk full" in body["error"]
    assert r.content_type.startswith("application/json")

    monkeypatch.undo()

    def boom_stop():
        raise OSError("stop disk full")

    monkeypatch.setattr(rec, "stop", boom_stop)
    r = c.post("/api/teach/stop", environ_base=LOCAL)
    assert r.status_code == 500
    body = r.get_json()
    assert body["ok"] is False and "stop disk full" in body["error"]
    assert r.content_type.startswith("application/json")


def test_marker_while_idle_is_409(client):
    c, _ = client
    r = c.post("/api/teach/marker", json={"kind": "STOP"}, environ_base=LOCAL)
    assert r.status_code == 409
    assert "not recording" in r.get_json()["error"]


def test_post_guard_wraps_posts_only(tmp_path):
    from pi_app.web import peer_guard as pg
    from pi_app.web.route_teach_ui import register_route_teach_routes

    pg._limiter = pg._WarnLimiter()

    def deny(fn):
        @functools.wraps(fn)
        def wrapped(*args, **kwargs):
            return flask.Response(
                json.dumps({"ok": False, "error": "denied"}),
                status=418,
                content_type="application/json",
            )
        return wrapped

    app = flask.Flask(__name__)
    rec = register_route_teach_routes(
        app, RouteTeachRecorder(tmp_path), sample_provider=_provider_factory(), post_guard=deny,
    )
    c = app.test_client()
    assert c.get("/teach", environ_base=LOCAL).status_code == 200
    assert c.get("/api/teach/status", environ_base=LOCAL).status_code == 200
    assert c.post("/api/teach/start", json={"name": "x"}, environ_base=LOCAL).status_code == 418
    assert c.post("/api/teach/marker", json={"kind": "START"}, environ_base=LOCAL).status_code == 418
    assert c.post("/api/teach/stop", environ_base=LOCAL).status_code == 418
    assert c.post("/api/teach/compile", json={"filename": "x.jsonl"}, environ_base=LOCAL).status_code == 418
    assert rec.status()["recording"] is False
    # The peer guard still wraps the outside of post_guard.
    assert c.post("/api/teach/start", json={"name": "x"},
                  environ_base={"REMOTE_ADDR": "203.0.113.7"}).status_code == 403


# ---------------------------------------------------------------- compile round-trip


def test_teach_drive_compiles_with_build_route(tmp_path):
    """START -> RTK -> GATE_STAGE farm -> GATE_CLEAR -> RTK -> STOP validates."""
    from pi_app.control.route_schema import DRIVE_RTK, GATE_PASS, parse_route_v2
    from tools import build_route as br

    rec = _rec(tmp_path, min_interval_s=0.0)
    rec.start("yard_gate")
    rec.add_marker("START", label="yard", sample=_pt(0.0, 0.0))
    for i, east in enumerate((2.0, 4.0, 6.0, 8.0), start=1):
        assert rec.record_sample(_pt(float(i), east, hdg=90.0))
    stage = _pt(5.0, 10.0, hdg=88.5)
    assert rec.record_sample(stage)
    rec.add_marker("GATE_STAGE", gate_type="farm", label="red_gate", sample=stage)
    assert rec.record_sample(_pt(6.0, 12.0, hdg=88.5))
    clear = _pt(7.0, 14.0, hdg=88.5)
    assert rec.record_sample(clear)
    rec.add_marker("GATE_CLEAR", label="red_gate", sample=clear)
    for i, east in enumerate((16.0, 18.0, 20.0), start=8):
        assert rec.record_sample(_pt(float(i), east, hdg=92.0))
    end = _pt(11.0, 22.0, hdg=92.0)
    assert rec.record_sample(end)
    rec.add_marker("STOP", label="stop", sample=end)
    summary = rec.stop()

    out = tmp_path / "yard_gate.route.json"
    rc = br.main([summary["path"], "-o", str(out), "--name", "yard_gate", "--summary"])
    assert rc == 0
    assert out.is_file()
    route = parse_route_v2(json.loads(out.read_text(encoding="utf-8")))
    assert route.name == "yard_gate"
    assert [seg.type for seg in route.segments] == [DRIVE_RTK, GATE_PASS, DRIVE_RTK]
    assert route.segments[0].arrive_heading_deg == pytest.approx(88.5)
    gate = route.segments[1]
    assert gate.gate_kind == "farm" and gate.start_mode == "watch"
    assert gate.clear_lat is not None and gate.clear_lon is not None
    assert gate.stage_heading_deg == pytest.approx(88.5)


def _yard_log(rec: RouteTeachRecorder) -> str:
    """Fixed RTK teach log: START, gate, clear, STOP. Returns the JSONL filename."""
    rec.start("yard_gate")
    rec.add_marker("START", label="yard", sample=_pt(0.0, 0.0))
    for i, east in enumerate((2.0, 4.0, 6.0, 8.0), start=1):
        assert rec.record_sample(_pt(float(i), east, hdg=90.0))
    stage = _pt(5.0, 10.0, hdg=88.5)
    assert rec.record_sample(stage)
    rec.add_marker("GATE_STAGE", gate_type="farm", label="red_gate", sample=stage)
    assert rec.record_sample(_pt(6.0, 12.0, hdg=88.5))
    clear = _pt(7.0, 14.0, hdg=88.5)
    assert rec.record_sample(clear)
    rec.add_marker("GATE_CLEAR", label="red_gate", sample=clear)
    for i, east in enumerate((16.0, 18.0, 20.0), start=8):
        assert rec.record_sample(_pt(float(i), east, hdg=92.0))
    end = _pt(11.0, 22.0, hdg=92.0)
    assert rec.record_sample(end)
    rec.add_marker("STOP", label="stop", sample=end)
    summary = rec.stop()
    return Path(summary["path"]).name


def test_api_compile_round_trip_is_listed(client, tmp_path, monkeypatch):
    """Compile writes routes_dir/<name>.json and /api/route/list returns it."""
    from config import OakWebViewerConfig
    from pi_app.control.route_schema import DRIVE_RTK, GATE_PASS, parse_route_v2
    from pi_app.web import oak_viewer

    c, rec = client
    routes = tmp_path / "routes"
    filename = _yard_log(rec)
    resp = c.post(
        "/api/teach/compile",
        json={"filename": filename, "route_name": "yard_gate", "allow_float": False},
        environ_base=LOCAL,
    )
    assert resp.status_code == 200
    body = resp.get_json()
    assert body["ok"] is True
    assert body["route_file"] == "yard_gate.json"
    assert body["segment_count"] == 3
    assert [seg["type"] for seg in body["segments"]] == [DRIVE_RTK, GATE_PASS, DRIVE_RTK]
    saved = routes / body["route_file"]
    assert saved.is_file()
    route = parse_route_v2(json.loads(saved.read_text(encoding="utf-8")))
    assert route.name == "yard_gate"
    assert len(route) == 3
    # No temp file left behind the atomic replace.
    assert list(routes.glob("*.tmp")) == []

    monkeypatch.setattr(oak_viewer, "_ROUTE_DIR", routes)
    app = oak_viewer.create_app(None, OakWebViewerConfig())
    listed = app.test_client().get("/api/route/list", environ_base=LOCAL)
    assert listed.status_code == 200
    rows = listed.get_json()["routes"]
    assert [row["file"] for row in rows] == ["yard_gate.json"]
    assert rows[0]["name"] == "yard_gate"
    assert rows[0]["segments"] == 3


@pytest.mark.parametrize("filename", [
    "../outside.jsonl",
    "..",
    "/etc/passwd",
    "nested/../../outside.jsonl",
    "good/../../../tmp/secret.jsonl",
])
def test_api_compile_rejects_path_traversal(client, tmp_path, filename):
    c, _rec = client
    outside = tmp_path.parent / "compile_escape.jsonl"
    outside.write_text('{"ts": 1, "lat": 30.2, "lon": -95.4, "fix": 4}\n', encoding="utf-8")
    resp = c.post("/api/teach/compile", json={"filename": filename}, environ_base=LOCAL)
    assert resp.status_code == 400
    body = resp.get_json()
    assert body["ok"] is False
    assert "escape" in body["error"] or "path" in body["error"]
    assert not (tmp_path / "routes").exists() or list((tmp_path / "routes").glob("*.json")) == []
    outside.unlink(missing_ok=True)


def test_api_compile_rejects_symlink_outside_out_dir(client, tmp_path):
    c, rec = client
    outside = tmp_path.parent / "linked_secret.jsonl"
    outside.write_text('{"ts": 1, "lat": 30.2, "lon": -95.4, "fix": 4, "heading_deg": 90}\n', encoding="utf-8")
    link = Path(rec.out_dir) / "20260101_000000_escape.jsonl"
    link.symlink_to(outside)
    resp = c.post("/api/teach/compile", json={"filename": link.name, "route_name": "escaped"}, environ_base=LOCAL)
    assert resp.status_code == 400
    assert resp.get_json()["ok"] is False
    assert "path escapes" in resp.get_json()["error"]
    routes = tmp_path / "routes"
    assert not routes.exists() or list(routes.glob("*.json")) == []
    outside.unlink(missing_ok=True)


def test_api_compile_rejects_route_name_that_would_leave_routes_dir(client, tmp_path):
    c, rec = client
    filename = _yard_log(rec)
    resp = c.post(
        "/api/teach/compile",
        json={"filename": filename, "route_name": "../../pwn"},
        environ_base=LOCAL,
    )
    assert resp.status_code == 200
    saved = tmp_path / "routes" / resp.get_json()["route_file"]
    assert saved.is_file()
    assert saved.parent == (tmp_path / "routes").resolve()
    assert not (tmp_path / "pwn.json").exists()
    assert not (tmp_path.parent / "pwn.json").exists()


def test_api_compile_rejects_rtk_float(client, tmp_path):
    c, rec = client
    rec.start("floaty")
    assert rec.record_sample(_pt(1.0, 1.0, fix=5))
    assert rec.record_sample(_pt(2.0, 3.0, fix=5))
    assert rec.record_sample(_pt(3.0, 5.0, fix=1))
    rec.add_marker("STOP", sample=_pt(3.0, 5.0, fix=5))
    filename = Path(rec.stop()["path"]).name
    resp = c.post(
        "/api/teach/compile",
        json={"filename": filename, "route_name": "floaty", "allow_float": False},
        environ_base=LOCAL,
    )
    assert resp.status_code == 400
    body = resp.get_json()
    assert body["ok"] is False
    assert "RTK" in body["error"] or "fix" in body["error"]
    routes = tmp_path / "routes"
    assert not routes.exists() or list(routes.glob("*.json")) == []

    allowed = c.post(
        "/api/teach/compile",
        json={"filename": filename, "route_name": "floaty", "allow_float": True},
        environ_base=LOCAL,
    )
    assert allowed.status_code == 200
    assert allowed.get_json()["ok"] is True
    assert (routes / "floaty.json").is_file()


def test_api_compile_missing_recording(client):
    c, _rec = client
    resp = c.post("/api/teach/compile", json={"filename": "20260101_000000_missing.jsonl"}, environ_base=LOCAL)
    assert resp.status_code == 400
    assert resp.get_json()["ok"] is False
    assert "not found" in resp.get_json()["error"]

