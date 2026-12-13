"""Gate drive recorder (pi_app/hardware/gate_pass_recorder.py), its phone page
and API (pi_app/web/gate_recorder_ui.py) and the offline replay
(tools/replay_gate_recording.py).

The fakes serve synthetic depth from tools/sim_gate_pass.py: a closed gate
(posts + leaf) for the first frames, then the same gate open.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from pi_app.hardware import gate_pass_recorder as gpr
from pi_app.hardware.gate_pass_recorder import GatePassRecorder, sanitize_label
from tools import sim_gate_pass as sim

CLOSED_FRAMES = 12


class FakeOak:
    """Thread-safe getters like OakDepthReader; a new depth ts on each call."""

    def __init__(self, closed_frames: int = CLOSED_FRAMES, with_rgb: bool = True):
        cfg = sim.GatePassConfig()
        self._closed = sim.render_world_depth(sim.gate_world(0.0, 1.4, z=2.6, leaf=True), 0.0, 0.0, 0.0, cfg)
        self._open = sim.render_world_depth(sim.gate_world(0.0, 1.4, z=2.6, leaf=False), 0.0, 0.0, 0.0, cfg)
        self._n_closed = closed_frames
        self._calls = 0
        self._lock = threading.Lock()
        self.with_rgb = with_rgb
        self.rgb_wanted = []
        self.setter_calls = []

    def get_latest_depth_frame_with_ts(self):
        with self._lock:
            i = self._calls
            self._calls += 1
        frame = self._closed if i < self._n_closed else self._open
        return frame, time.monotonic()

    def get_latest_depth_frame(self):
        return self._open

    def get_latest_rgb_frame(self):
        if not self.with_rgb:
            return None, 0.0
        rgb = np.full((480, 640, 3), 90, dtype=np.uint8)
        rgb[::8, :, 1] = 160   # some texture
        return rgb, time.monotonic()

    def get_latest_confidence_frame(self):
        return np.zeros(self._open.shape, dtype=np.uint8), time.monotonic()

    def get_intrinsics(self, w, h):
        return sim.K

    def get_min_distance(self):
        return 2.5, 0.01

    def get_imu_data(self):
        return SimpleNamespace(ax_mss=0.0, ay_mss=-9.81, az_mss=0.0, stationary=True), 0.01

    def set_gate_recorder_rgb_wanted(self, wanted):
        self.rgb_wanted.append(bool(wanted))


class FakeController:
    """Only getters: a recorder that called anything else would fail the
    read-only check below."""

    GETTERS = {"get_imu_status", "get_vesc_telemetry", "get_last_rc_us", "get_gate_pass_status"}

    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        raise AttributeError(name)

    def get_imu_status(self):
        self.calls.append("get_imu_status")
        return {"heading_deg": 12.0, "pitch_deg": 1.0, "roll_deg": -0.5, "yaw_rate_dps": 0.0}

    def get_vesc_telemetry(self):
        self.calls.append("get_vesc_telemetry")
        return {"left_rpm": 0, "right_rpm": 0, "actual_speed_mps": 0.0,
                "left_current_a": 0.4, "right_current_a": 0.5}

    def get_last_rc_us(self):
        self.calls.append("get_last_rc_us")
        return (1500, 1500, 2000, 1000, 1000)

    def get_gate_pass_status(self):
        self.calls.append("get_gate_pass_status")
        return {"state": "IDLE", "mode": "MANUAL", "armed": True}


def _rec(tmp_path, oak=None, ctrl=None, **kw):
    kw.setdefault("target_hz", 40.0)
    kw.setdefault("disk_free", lambda p: 50 << 30)
    return GatePassRecorder(oak or FakeOak(), ctrl or FakeController(), tmp_path, **kw)


def _wait_frames(rec, n, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if rec.get_status()["frames"] >= n:
            return
        time.sleep(0.01)
    raise AssertionError(f"recorder reached only {rec.get_status()['frames']} frames")


def _wait_idle(rec, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if not rec.get_status()["recording"]:
            return
        time.sleep(0.02)
    raise AssertionError("recorder did not stop")


def _check_pass_dir(d: Path, label: str) -> list[dict]:
    meta = json.loads((d / "meta.json").read_text())
    assert meta["label"] == label and meta["session_id"] == d.name
    assert meta["stop_iso"] is not None and meta["duration_s"] > 0
    assert meta["intrinsics"] == [float(v) for v in sim.K]
    assert meta["depth_shape"] == [sim.H, sim.W]
    lines = [json.loads(x) for x in (d / "frames.jsonl").read_text().splitlines()]
    assert len(lines) == meta["frames"] > 0
    assert [r["seq"] for r in lines] == list(range(len(lines)))
    r0 = lines[0]
    for key in ("ts", "depth_ts", "rgb_ts", "imu", "vesc", "rc", "armed", "mode", "gate_pass"):
        assert key in r0
    assert r0["imu"]["heading_deg"] == 12.0 and r0["imu"]["pitch_deg"] == 1.0
    assert r0["vesc"]["l_motor_a"] == 0.4 and r0["vesc"]["left_rpm"] == 0
    assert r0["rc"] == {"ch1": 1500, "ch2": 1500, "ch3": 2000, "ch4": 1000, "ch5": 1000}
    assert r0["armed"] is True and r0["mode"] == "MANUAL" and r0["gate_pass"] is None
    npzs = sorted((d / "frames").glob("*.npz"))
    assert len(npzs) == len(lines)
    with np.load(npzs[0], allow_pickle=False) as z:
        assert z["depth"].dtype == np.uint16 and z["depth"].shape == (sim.H, sim.W)
        assert z["confidence"].dtype == np.uint8
        if "rgb_jpeg" in z.files:
            assert z["rgb_jpeg"].dtype == np.uint8 and z["rgb_jpeg"][:2].tolist() == [0xFF, 0xD8]
    return lines


# ---------------------------------------------------------------- recorder


def test_multi_pass_two_distinct_dirs(tmp_path):
    oak, ctrl = FakeOak(), FakeController()
    rec = _rec(tmp_path, oak, ctrl)
    ok, sid1 = rec.start("red_gate")
    assert ok, sid1
    assert rec.start("red_gate") == (False, "already recording")
    _wait_frames(rec, 5)
    ok, summary = rec.stop()
    assert ok and summary["session_id"] == sid1 and summary["stop_reason"] == "stop"
    ok, sid2 = rec.start("red_gate")   # same second, same label: a suffix keeps them apart
    assert ok and sid2 != sid1
    _wait_frames(rec, 5)
    assert rec.stop()[0]
    assert rec.stop() == (False, {"error": "not recording", "last": rec.get_status()["last"]})

    d1, d2 = tmp_path / "gate_recordings" / sid1, tmp_path / "gate_recordings" / sid2
    assert d1.is_dir() and d2.is_dir() and d1 != d2
    _check_pass_dir(d1, "red_gate")
    _check_pass_dir(d2, "red_gate")
    st = rec.get_status()
    assert st["recording"] is False and st["available"] is True
    assert [s["session_id"] for s in st["sessions"]][:2] == sorted([sid1, sid2], reverse=True)
    assert all(s["complete"] for s in st["sessions"])
    # RGB poll flag on for each pass and off after it.
    assert oak.rgb_wanted == [True, False, True, False]
    assert set(ctrl.calls) <= FakeController.GETTERS


def test_duplicate_depth_ts_skipped(tmp_path):
    oak = FakeOak()
    fixed = time.monotonic()
    oak.get_latest_depth_frame_with_ts = lambda: (oak._open, fixed)
    rec = _rec(tmp_path, oak)
    assert rec.start("dup")[0]
    time.sleep(0.3)
    rec.stop()
    assert rec.get_status()["last"]["frames"] == 1


def test_auto_stop_on_max_duration(tmp_path):
    rec = _rec(tmp_path)
    ok, sid = rec.start("cap", max_duration_s=1.0)
    assert ok
    _wait_idle(rec, timeout=4.0)
    st = rec.get_status()
    assert st["last"]["stop_reason"] == "max_duration"
    meta = json.loads((tmp_path / "gate_recordings" / sid / "meta.json").read_text())
    assert meta["stop_reason"] == "max_duration" and 0.9 <= meta["duration_s"] <= 2.0
    # The next pass starts at once.
    ok, sid2 = rec.start("cap", max_duration_s=1.0)
    assert ok and sid2 != sid
    rec.stop()


def test_disk_space_guard(tmp_path):
    rec = _rec(tmp_path, disk_free=lambda p: 500 << 20)
    ok, msg = rec.start("gate")
    assert not ok and msg.startswith("low disk")
    assert rec.get_status()["recording"] is False
    assert not any((tmp_path / "gate_recordings").iterdir())


@pytest.mark.parametrize("bad", ["../etc", "a/b", "..", "x" * 33, "red gate", "gate;rm", "é", 5, ["a"]])
def test_label_rejected(tmp_path, bad):
    assert sanitize_label(bad) is None
    rec = _rec(tmp_path)
    ok, msg = rec.start(bad)
    assert not ok and "label" in msg
    assert not (tmp_path / "gate_recordings").exists() or not any((tmp_path / "gate_recordings").iterdir())


def test_label_default_and_valid():
    assert sanitize_label(None) == "gate"
    assert sanitize_label("") == "gate"
    assert sanitize_label("  ") == "gate"
    assert sanitize_label("man_gate-2") == "man_gate-2"
    assert sanitize_label("x" * 32) == "x" * 32


@pytest.mark.parametrize("bad", [0, 0.5, 301, float("nan"), "abc", None])
def test_bad_max_duration(tmp_path, bad):
    assert not _rec(tmp_path).start("gate", bad)[0]


def test_no_oak_reader(tmp_path):
    rec = GatePassRecorder(None, None, tmp_path)
    assert rec.start("gate") == (False, "no OAK reader")
    assert rec.get_status()["available"] is False


# ---------------------------------------------------------------- web

flask = pytest.importorskip("flask")


@pytest.fixture
def client(tmp_path):
    from pi_app.web import peer_guard as pg
    from pi_app.web.gate_recorder_ui import register_gate_recorder_routes

    pg._limiter = pg._WarnLimiter()
    app = flask.Flask(__name__)
    rec = register_gate_recorder_routes(app, recorder=_rec(tmp_path))
    app.testing = True
    return app.test_client(), rec


LOCAL = {"REMOTE_ADDR": "192.168.84.31"}
ROUTES = [
    ("GET", "/record", None),
    ("GET", "/api/gate_recorder", None),
    ("POST", "/api/gate_recorder/start", {"label": "red_gate"}),
    ("POST", "/api/gate_recorder/stop", None),
]


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_routes_refuse_public_peer(client, method, path, body):
    c, rec = client
    resp = c.open(path, method=method, json=body, environ_base={"REMOTE_ADDR": "203.0.113.7"})
    assert resp.status_code == 403
    assert resp.get_json()["error"] == "local network only"
    assert rec.get_status()["recording"] is False


@pytest.mark.parametrize("method,path,body", ROUTES)
def test_routes_refuse_funnel(client, method, path, body):
    c, rec = client
    resp = c.open(path, method=method, json=body, environ_base={"REMOTE_ADDR": "127.0.0.1"},
                  headers={"Tailscale-Funnel-Request": "?1"})
    assert resp.status_code == 403
    assert rec.get_status()["recording"] is False


def test_record_page(client):
    c, _ = client
    resp = c.get("/record", environ_base=LOCAL)
    assert resp.status_code == 200 and resp.content_type.startswith("text/html")
    html = resp.get_data(as_text=True)
    for s in ("START RECORDING PASS", "STOP RECORDING", "red_gate", "electric_fence",
              "man_gate", "partial_gate", "/api/gate_recorder/start"):
        assert s in html


def test_api_start_stop_cycle(client):
    c, rec = client
    st = c.get("/api/gate_recorder", environ_base=LOCAL).get_json()
    assert st["recording"] is False and st["sessions"] == []
    r = c.post("/api/gate_recorder/start", json={"label": "man_gate", "max_duration_s": 30},
               environ_base=LOCAL)
    assert r.status_code == 200 and r.get_json()["ok"]
    sid = r.get_json()["session_id"]
    assert c.post("/api/gate_recorder/start", json={}, environ_base=LOCAL).status_code == 409
    _wait_frames(rec, 3)
    st = c.get("/api/gate_recorder", environ_base=LOCAL).get_json()
    assert st["recording"] and st["session_id"] == sid and st["label"] == "man_gate"
    assert st["max_duration_s"] == 30
    r = c.post("/api/gate_recorder/stop", environ_base=LOCAL)
    assert r.status_code == 200 and r.get_json()["summary"]["session_id"] == sid
    assert r.get_json()["status"]["sessions"][0]["session_id"] == sid
    assert c.post("/api/gate_recorder/stop", environ_base=LOCAL).status_code == 409


@pytest.mark.parametrize("body", [
    {"label": "../x"}, {"label": "a b"}, {"max_duration_s": "60"}, {"max_duration_s": True},
    {"max_duration_s": 0}, {"other": 1}, [1, 2],
])
def test_api_start_bad_body(client, body):
    c, rec = client
    r = c.post("/api/gate_recorder/start", json=body, environ_base=LOCAL)
    assert r.status_code == 400
    assert rec.get_status()["recording"] is False


def test_oak_viewer_wires_routes_and_link():
    from config import OakWebViewerConfig
    from pi_app.web.oak_viewer import create_app

    app = create_app(None, OakWebViewerConfig())
    rules = {r.rule for r in app.url_map.iter_rules()}
    assert {"/record", "/api/gate_recorder", "/api/gate_recorder/start",
            "/api/gate_recorder/stop"} <= rules
    c = app.test_client()
    page = c.get("/", environ_base={"REMOTE_ADDR": "127.0.0.1"}).get_data(as_text=True)
    assert 'href="/record"' in page
    st = c.get("/api/gate_recorder", environ_base={"REMOTE_ADDR": "127.0.0.1"}).get_json()
    assert st["available"] is False
    r = c.post("/api/gate_recorder/start", json={}, environ_base={"REMOTE_ADDR": "127.0.0.1"})
    assert r.status_code == 503


# ---------------------------------------------------------------- replay


def test_replay_round_trip(tmp_path, capsys):
    from tools import replay_gate_recording as rgr

    rec = _rec(tmp_path, FakeOak(with_rgb=False), target_hz=20.0)
    ok, sid = rec.start("red_gate", max_duration_s=3.0)
    assert ok
    _wait_idle(rec, timeout=6.0)
    d = tmp_path / "gate_recordings" / sid
    lines = _check_pass_dir(d, "red_gate")

    res = rgr.replay(d, sim.GatePassConfig(), mode="watch", use_rgb=False)
    assert res["frames"] == len(lines) and res["session_id"] == sid
    assert res["pose"]["source"] == "gravity"
    assert res["attempts"] and res["attempts"][0]["outcome"] != "REFUSED"
    states = [t["to"] for t in res["transitions"]]
    assert states[:2] == ["WATCHING_CLOSED", "WATCHING_OPEN"]
    assert "CLOSED" in res["per_state"]["WATCHING_CLOSED"]["gap_status"]
    assert res["per_state"]["WATCHING_OPEN"]["clear_width_m_max"] >= 1.0

    # CLI: overrides, already_open mode, summary output.
    assert rgr.main([str(d), "--mode", "already_open", "--set", "ground_band_m=0.08", "--no-rgb"]) == 0
    out = capsys.readouterr().out
    assert "CONFIRM_OPEN" in out and "RESULT:" in out and "ground_fit_frac" in out
    with pytest.raises(SystemExit):
        rgr.main([str(d), "--set", "no_such_field=1"])
    assert rgr.main([str(tmp_path / "missing")]) == 2


# ---------------------------------------------------------------- auto-record every gate pass


class FakeRecorder:
    """GatePassRecorder stand-in: start / stop / get_status only."""

    def __init__(self, start_ok=True, start_msg=None):
        self.recording = False
        self.starts = []
        self.stops = 0
        self.start_ok = start_ok
        self.start_msg = start_msg
        self.n = 0

    def start(self, label, max_duration_s):
        self.starts.append((label, max_duration_s))
        if not self.start_ok:
            return False, self.start_msg or "low disk: 0.50 GB free (need 1 GB)"
        self.recording = True
        self.n += 1
        return True, f"20261213_160000_{label}_{self.n}"

    def stop(self):
        self.stops += 1
        self.recording = False
        return True, {}

    def get_status(self):
        return {"recording": self.recording}


class StatusSpy:
    """A controller that only answers get_gate_pass_status; any other call fails."""

    def __init__(self):
        self.status = {"state": "IDLE", "warming": False}
        self.calls = 0

    def get_gate_pass_status(self):
        self.calls += 1
        return dict(self.status)

    def __getattr__(self, name):
        raise AssertionError(f"auto-recorder touched the controller: {name}")


def _auto(rec, spy, clock):
    return gpr.GatePassAutoRecorder(rec, spy.get_gate_pass_status, clock=lambda: clock["t"])


def test_auto_record_lifecycle_watch_to_exit_plus_5_s():
    rec, spy, clock = FakeRecorder(), StatusSpy(), {"t": 0.0}
    auto = _auto(rec, spy, clock)
    auto.tick()
    assert rec.starts == []  # idle: nothing
    # A start warming up, then WATCH: one recording, labelled auto_gate_pass.
    spy.status = {"state": "IDLE", "warming": True}
    auto.tick()
    assert rec.starts == [("auto_gate_pass", gpr.MAX_DURATION_LIMIT_S)]
    for state in ("WATCHING_CLOSED", "WATCHING_OPEN", "SURVEY", "AIM", "SURVEY", "COMMITTING", "COMPLETE"):
        spy.status = {"state": state, "warming": False}
        clock["t"] += 0.2
        auto.tick()
    assert len(rec.starts) == 1 and rec.stops == 0
    # Back to IDLE: the recording runs on 5 s, then stops once.
    spy.status = {"state": "IDLE", "warming": False}
    clock["t"] += 0.2
    auto.tick()
    idle_at = clock["t"]
    while clock["t"] < idle_at + 4.9:
        clock["t"] += 0.2
        auto.tick()
        if clock["t"] < idle_at + 5.0 - 1e-9:
            assert rec.stops == 0, clock["t"] - idle_at
    clock["t"] += 0.2
    auto.tick()
    assert rec.stops == 1 and auto.owned_session is None
    for _ in range(10):
        clock["t"] += 0.2
        auto.tick()
    assert rec.stops == 1 and len(rec.starts) == 1


def test_auto_record_a_new_pass_inside_the_tail_keeps_the_recording():
    rec, spy, clock = FakeRecorder(), StatusSpy(), {"t": 0.0}
    auto = _auto(rec, spy, clock)
    spy.status = {"state": "CONFIRM_OPEN"}
    auto.tick()
    spy.status = {"state": "IDLE"}
    clock["t"] += 3.0
    auto.tick()
    spy.status = {"state": "WATCHING_CLOSED"}  # ABORTED, re-WATCH 3 s later
    clock["t"] += 0.2
    auto.tick()
    assert len(rec.starts) == 1 and rec.stops == 0
    spy.status = {"state": "IDLE"}
    clock["t"] += 0.2
    auto.tick()
    clock["t"] += 5.1
    auto.tick()
    assert rec.stops == 1


def test_auto_record_leaves_a_manual_recording_alone():
    rec, spy, clock = FakeRecorder(), StatusSpy(), {"t": 0.0}
    rec.recording = True  # Kevin started one on /record
    auto = _auto(rec, spy, clock)
    spy.status = {"state": "WATCHING_CLOSED"}
    auto.tick()
    spy.status = {"state": "IDLE"}
    for _ in range(40):
        clock["t"] += 0.2
        auto.tick()
    assert rec.starts == [] and rec.stops == 0 and rec.recording


def test_auto_record_low_disk_skips_the_pass_without_retrying():
    rec, spy, clock = FakeRecorder(start_ok=False), StatusSpy(), {"t": 0.0}
    auto = _auto(rec, spy, clock)
    spy.status = {"state": "WATCHING_CLOSED"}
    for _ in range(10):
        auto.tick()
        clock["t"] += 0.2
    assert len(rec.starts) == 1 and auto.last_error.startswith("low disk")
    spy.status = {"state": "IDLE"}
    auto.tick()
    spy.status = {"state": "WATCHING_CLOSED"}  # the next pass tries again
    auto.tick()
    assert len(rec.starts) == 2 and rec.stops == 0


def test_auto_record_cap_reached_mid_pass_is_not_restarted():
    rec, spy, clock = FakeRecorder(), StatusSpy(), {"t": 0.0}
    auto = _auto(rec, spy, clock)
    spy.status = {"state": "WATCHING_OPEN"}
    auto.tick()
    rec.recording = False  # max_duration ended it
    for _ in range(5):
        clock["t"] += 0.2
        auto.tick()
    assert len(rec.starts) == 1 and auto.owned_session is None


def test_auto_record_status_errors_never_raise():
    rec, clock = FakeRecorder(), {"t": 0.0}

    def boom():
        raise RuntimeError("lock")
    auto = gpr.GatePassAutoRecorder(rec, boom, clock=lambda: clock["t"])
    auto.tick()
    assert rec.starts == []


def test_auto_record_real_recorder_end_to_end(tmp_path):
    """The real recorder on its own threads: the folder is labelled
    auto_gate_pass and closes 5 s after the pass ends."""
    spy = StatusSpy()
    ctrl = FakeController()
    rec = _rec(tmp_path, FakeOak(with_rgb=False), ctrl)
    clock = {"t": 0.0}
    auto = _auto(rec, spy, clock)
    spy.status = {"state": "WATCHING_CLOSED"}
    auto.tick()
    _wait_frames(rec, 3)
    sid = rec.get_status()["session_id"]
    assert sid.endswith("_auto_gate_pass")
    spy.status = {"state": "IDLE"}
    auto.tick()
    clock["t"] += 5.0
    auto.tick()
    _wait_idle(rec)
    lines = _check_pass_dir(tmp_path / "gate_recordings" / sid, "auto_gate_pass")
    assert lines
    assert set(ctrl.calls) <= FakeController.GETTERS


def test_auto_record_thread_starts_and_stops():
    rec, spy = FakeRecorder(), StatusSpy()
    auto = gpr.GatePassAutoRecorder(rec, spy.get_gate_pass_status, poll_hz=50.0)
    auto.start()
    spy.status = {"state": "WATCHING_CLOSED"}
    t0 = time.monotonic()
    while not rec.starts and time.monotonic() - t0 < 2.0:
        time.sleep(0.01)
    auto.stop()
    assert rec.starts and spy.calls > 0


def test_oak_viewer_wires_the_auto_recorder():
    src = (Path(__file__).resolve().parents[1] / "web" / "oak_viewer.py").read_text()
    assert "GatePassAutoRecorder(_gate_rec, _status_fn)" in src
    assert 'getattr(_gp_app_cfg, "auto_record", True)' in src
    from config import config as app_config
    assert app_config.gate_pass.auto_record is True
