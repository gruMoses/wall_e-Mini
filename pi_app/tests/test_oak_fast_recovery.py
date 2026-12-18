"""Camera restart without a control freeze, and faster (2026-12-15).

17:12 that day: the RGB stream died (depthai XLINK_READ_REL_RESP), detections
were back after 13 s, and the restart froze every Python thread twice (0.54 s
and 0.79 s, robot armed). The freezes were two depthai calls that keep the
Python lock: the USB search (replaced by Linux's own list) and
Pipeline.start() (nothing replaces it, so the robot stops first).
"""

import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from config import FollowMeConfig, GatePassConfig, OakDetectionConfig, ObstacleAvoidanceConfig
from pi_app.control.camera_start_hold import CameraStartHold
from pi_app.hardware import oak_depth as od


# ------------------------------------------------------------------ USB search

def _sysfs(tmp_path, *devices):
    for k, (vendor, product) in enumerate(devices):
        d = tmp_path / f"{k + 1}-1"
        d.mkdir()
        (d / "idVendor").write_text(vendor + "\n")
        (d / "idProduct").write_text(product + "\n")
    (tmp_path / "1-1:1.0").mkdir()  # an interface entry has no IDs
    return tmp_path


def test_usb_list_finds_only_the_camera(tmp_path):
    root = _sysfs(tmp_path, ("1d6b", "0003"), ("03e7", "f63b"), ("1a86", "7523"), ("03e7", "2485"))
    assert sorted(od.usb_camera_products(root)) == ["2485", "f63b"]


def test_usb_list_without_sysfs_is_none_and_without_camera_is_empty(tmp_path):
    assert od.usb_camera_products(tmp_path / "missing") is None
    assert od.usb_camera_products(_sysfs(tmp_path, ("1d6b", "0002"))) == []


@pytest.mark.parametrize("products,want", [(["2485"], True), (["f63b"], True), ([], False)])
def test_detect_never_asks_depthai_when_linux_knows(monkeypatch, products, want):
    import sys
    boom = SimpleNamespace(Device=SimpleNamespace(
        getAllAvailableDevices=lambda: pytest.fail("depthai search freezes the control loop")))
    monkeypatch.setitem(sys.modules, "depthai", boom)
    monkeypatch.setattr(od, "usb_camera_products", lambda: products)
    assert od.OakDepthReader.detect() is want


def test_detect_falls_back_to_depthai_without_sysfs(monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "depthai", SimpleNamespace(
        Device=SimpleNamespace(getAllAvailableDevices=lambda: ["cam"])))
    monkeypatch.setattr(od, "usb_camera_products", lambda: None)
    assert od.OakDepthReader.detect() is True


# -------------------------------------------------- neutral while it starts

class _Hold:
    def __init__(self, log, confirm=True):
        self.log, self.confirm = log, confirm

    def begin(self, timeout_s):
        self.log.append("begin")
        return self.confirm

    def end(self):
        self.log.append("end")


@pytest.mark.parametrize("confirm", [True, False])
def test_the_start_runs_between_begin_and_end(confirm, caplog):
    r, log = _reader(), []
    r.set_start_hold(_Hold(log, confirm))
    with caplog.at_level("WARNING"):
        r._start_pipeline_held(SimpleNamespace(start=lambda: log.append("start")))
    assert log == ["begin", "start", "end"]
    assert ("NOT confirmed" in caplog.text) is (not confirm)


def test_a_failed_start_gives_control_back():
    r, log = _reader(), []
    r.set_start_hold(_Hold(log))

    def boom():
        raise RuntimeError("X_LINK_ERROR")

    with pytest.raises(RuntimeError):
        r._start_pipeline_held(SimpleNamespace(start=boom))
    assert log == ["begin", "end"]


def test_without_a_controller_it_just_starts():
    log = []
    _reader()._start_pipeline_held(SimpleNamespace(start=lambda: log.append("start")))
    assert log == ["start"]


def _hold(**kw):
    clock = {"t": 50.0}
    h = CameraStartHold(now_fn=lambda: clock["t"], **kw)
    return h, clock


def _begin_in_thread(h, timeout=2.0):
    out = {}
    th = threading.Thread(target=lambda: out.setdefault("ok", h.begin(timeout)))
    th.start()
    for _ in range(200):
        if h.active(50.0):
            break
        time.sleep(0.005)
    return th, out


def test_confirms_only_after_neutral_and_standstill():
    h, _ = _hold()
    assert not h.active(50.0)
    th, out = _begin_in_thread(h)
    h.note_sent(50.00, False, 0.0)   # not neutral yet
    h.note_sent(50.03, True, 0.6)    # first neutral tick
    h.note_sent(50.06, True, 0.5)    # still rolling
    time.sleep(0.05)
    assert "ok" not in out
    h.note_sent(50.20, True, 0.01)
    th.join(1.0)
    assert out["ok"] is True
    h.end()
    # Contract since 2026-12-17: end() releases on the next neutral tick.
    h.note_sent(50.25, True, 0.0)
    assert not h.active(50.25)


def test_without_a_speed_it_confirms_after_the_settle_time():
    h, _ = _hold()
    th, out = _begin_in_thread(h)
    h.note_sent(50.0, True, None)
    h.note_sent(50.3, True, None)
    time.sleep(0.05)
    assert "ok" not in out
    h.note_sent(50.41, True, None)
    th.join(1.0)
    assert out["ok"] is True


def test_a_dead_camera_thread_cannot_hold_the_robot():
    h, _ = _hold(max_hold_s=4.0)
    assert h.begin(0.01) is False     # nobody confirms
    assert h.active(53.9) and not h.active(54.0)


def test_controller_stops_in_one_tick_and_ramps_back():
    from pi_app.tests.test_pack_guard_controller import PARAMS, GuardMotor, _rc, _Relay, _Shutdown
    from pi_app.control.controller import Controller
    from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
    clock = {"t": 100.0}
    with patch("pi_app.control.controller.time.monotonic", side_effect=lambda: clock["t"]):
        motor = GuardMotor()
        c = Controller(motor_driver=motor, arm_relay=_Relay(), shutdown_scheduler=_Shutdown(),
                       safety_params=PARAMS, obstacle_avoidance=ObstacleAvoidanceController(ObstacleAvoidanceConfig()))
        c.camera_start_hold = CameraStartHold(now_fn=lambda: clock["t"])
        c.set_vision_freshness_getter(lambda: {"age_s": 0.05, "stale": False, "seq": 1,
                                               "seq_stuck_packets": 0, "session_seen": True})

        def tick(ch):
            clock["t"] += 0.033
            c.set_obstacle_data(5.0, 0.05)
            cmd, _, tel = c.process(_rc(clock["t"], ch=ch), now_epoch_s=clock["t"])
            return cmd.left_byte, cmd.right_byte, tel

        tick(1500)
        for _ in range(40):
            out = tick(1900)
        assert c.is_armed and min(out[0], out[1]) > 180
        assert c.camera_start_hold.begin(0.0) is False
        left, right, tel = tick(1900)                      # the stick is still forward
        assert (left, right) == (126, 126) and tel["camera_start_hold"] is True
        assert c.is_armed
        for _ in range(14):                                # no speed reading: 0.4 s settle
            assert tick(1900)[:2] == (126, 126)
        assert c.camera_start_hold._still.is_set()
        c.camera_start_hold.end()
        outs = [126] + [tick(1900)[0] for _ in range(30)]
        steps = [y - x for x, y in zip(outs, outs[1:])]
        assert max(steps) <= 10 and outs[-1] > 180, outs    # 250 bytes/s: a ramp, no jump


# ------------------------------------- release in the control loop (2026-12-17)
# Stand test 2026-12-17 16:39:34: end() ran in the camera thread right after
# the 0.79 s freeze, so the first tick after it saw no hold and a 0.79 s time
# step: a held stick passed in one step (126 -> 139 under the 10 % floor).


def _ended_hold(**kw):
    h, clock = _hold(**kw)
    assert h.begin(0.0) is False
    clock["t"] = 51.0
    h.end()                                   # end() at 51.0
    return h, clock


def test_end_keeps_the_hold_until_a_neutral_tick_after_it():
    h, _ = _ended_hold()
    assert h.active(51.0) and h.active(51.0)  # read-only, any number of calls
    h.note_sent(50.99, True, 0.0)             # the tick the freeze interrupted
    assert h.active(51.03)
    h.note_sent(51.03, False, 0.0)            # not neutral: no release
    assert h.active(51.03)
    h.note_sent(51.03, True, None)            # neutral, tick after end()
    assert not h.active(51.03) and not h.active(51.06)


def test_a_pending_release_ends_by_itself():
    h, _ = _ended_hold(release_max_s=0.5)
    assert h.active(51.49) and not h.active(51.5)
    h.note_sent(51.6, True, None)             # a late neutral tick clears it
    assert not h.active(51.6)


def test_begin_during_a_pending_release_is_a_new_hold():
    h, clock = _ended_hold()
    clock["t"] = 51.1
    assert h.begin(0.0) is False              # restart loop: a new start
    assert h.active(51.7)                     # past the release bound: the new hold runs
    h.note_sent(51.2, True, None)             # neutral ticks confirm, no release
    assert h.active(51.25)
    h.note_sent(51.65, True, None)           # settle_s after the first neutral
    assert h._still.is_set() and h.active(51.65)
    assert h.active(55.0) and not h.active(55.1)   # its own max_hold_s from 51.1
    clock["t"] = 52.0
    h.end()
    h.note_sent(52.03, True, None)
    assert not h.active(52.03)


def test_end_after_a_timed_out_begin_still_releases_on_a_neutral_tick():
    h, _ = _ended_hold()                      # begin() returned False
    assert h.active(51.01)
    h.note_sent(51.02, True, None)
    assert not h.active(51.02)


def test_end_without_begin_does_nothing():
    h, _ = _hold()
    h.end()
    assert not h.active(50.0)


def test_end_after_max_hold_does_not_hold_again():
    h, clock = _hold(max_hold_s=4.0)
    assert h.begin(0.0) is False              # begin at 50.0
    assert not h.active(54.0)                 # ran out; the robot drives again
    h.note_sent(55.0, False, 0.5)
    clock["t"] = 56.0
    h.end()                                   # late end(): no pending release
    assert not h.active(56.0) and not h.active(56.03) and not h.active(56.3)
    assert h._since is None and h._ended_at is None


def test_a_second_end_after_a_missed_release_does_not_rearm():
    h, clock = _ended_hold(release_max_s=0.5) # end() at 51.0, no neutral tick
    assert not h.active(51.6)
    clock["t"] = 51.7
    h.end()                                   # before note_sent cleared it
    assert not h.active(51.7) and not h.active(51.75)
    h.note_sent(51.8, False, 0.5)             # any call clears a timed-out release
    assert h._since is None and h._ended_at is None
    clock["t"] = 52.0
    h.end()
    assert not h.active(52.0) and not h.active(52.03)


def test_a_timed_out_release_leaves_no_state():
    h, clock = _ended_hold(release_max_s=0.5)
    h.note_sent(51.6, False, 0.5)             # past the window, not neutral
    assert h._since is None and h._ended_at is None and h._neutral_since is None
    clock["t"] = 52.0
    h.end()                                   # no-op
    assert not h.active(52.0)
    clock["t"] = 53.0
    assert h.begin(0.0) is False              # a later start works normally
    assert h.active(53.0) and h.active(56.9) and not h.active(57.0)
    h.note_sent(53.03, True, None)
    h.note_sent(53.5, True, None)
    assert h._still.is_set()
    clock["t"] = 53.6
    h.end()
    assert h.active(53.6)
    h.note_sent(53.63, True, None)
    assert not h.active(53.63)


def test_controller_is_not_stopped_by_an_end_after_max_hold():
    clock = {"t": 100.0}
    with patch("pi_app.control.controller.time.monotonic", side_effect=lambda: clock["t"]):
        c = _armed_controller(clock)

        def tick(sticks):
            clock["t"] += TICK_S
            c.set_obstacle_data(5.0, 0.05)
            cmd, _, tel = c.process(_rc_tracks(clock["t"], *sticks), now_epoch_s=clock["t"])
            return (cmd.left_byte, cmd.right_byte), tel

        tick((1500, 1500))
        assert c.camera_start_hold.begin(0.0) is False
        t_begin = clock["t"]
        while clock["t"] - t_begin < 4.5:         # past max_hold_s, the stick held
            out, tel = tick((1900, 1900))
        assert tel["camera_start_hold"] is False and min(out) > 150
        c.camera_start_hold.end()                 # the start returns late
        for _ in range(10):
            nxt, tel = tick((1900, 1900))
            assert tel["camera_start_hold"] is False
            assert min(nxt) >= min(out), (out, nxt)   # never cut to neutral
            out = nxt


def _armed_controller(clock):
    from pi_app.tests.test_pack_guard_controller import PARAMS, GuardMotor, _Relay, _Shutdown
    from pi_app.control.controller import Controller
    from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
    c = Controller(motor_driver=GuardMotor(), arm_relay=_Relay(), shutdown_scheduler=_Shutdown(),
                   safety_params=PARAMS, obstacle_avoidance=ObstacleAvoidanceController(ObstacleAvoidanceConfig()))
    c.camera_start_hold = CameraStartHold(now_fn=lambda: clock["t"])
    c.set_vision_freshness_getter(lambda: {"age_s": 0.05, "stale": False, "seq": 1,
                                           "seq_stuck_packets": 0, "session_seen": True})
    return c


def _rc_tracks(now, left_us, right_us):
    from pi_app.control.controller import RCInputs
    return RCInputs(ch1_us=left_us, ch2_us=right_us, ch3_us=1900, ch4_us=1000, ch5_us=1000,
                    last_update_mono_s=now)


TICK_S = 0.033


@pytest.mark.parametrize("stick", [(1900, 1900), (1100, 1100), (1900, 1100)],
                         ids=["forward", "reverse", "pivot"])
def test_first_tick_after_the_freeze_is_neutral_then_ramps(stick):
    from config import config
    accel = float(config.slew_limiter.manual_accel_bps)
    clock = {"t": 100.0}
    with patch("pi_app.control.controller.time.monotonic", side_effect=lambda: clock["t"]):
        c = _armed_controller(clock)

        def tick(sticks, dt=TICK_S):
            clock["t"] += dt
            c.set_obstacle_data(5.0, 0.05)
            cmd, _, tel = c.process(_rc_tracks(clock["t"], *sticks), now_epoch_s=clock["t"])
            return cmd.left_byte, cmd.right_byte

        tick((1500, 1500))
        for _ in range(40):
            out = tick(stick)
        assert c.is_armed and out != (126, 126)
        assert c.camera_start_hold.begin(0.0) is False
        for _ in range(15):                               # neutral while the stick is held
            assert tick(stick) == (126, 126)
        assert c.camera_start_hold._still.is_set()
        clock["t"] += 0.79                                # Pipeline.start(): no tick at all
        c.camera_start_hold.end()                         # camera thread, before the next tick
        outs = [tick(stick)]
        assert outs[0] == (126, 126), outs                # the first tick after the freeze
        for _ in range(30):
            outs.append(tick(stick))
        max_step = accel * TICK_S + 1.0                   # + rounding
        for prev, cur in zip(outs, outs[1:]):
            for p, q in zip(prev, cur):
                assert abs(q - 126) - abs(p - 126) <= max_step, outs
        assert outs[-1] != (126, 126) and c.is_armed


# ------------------------------------------------------------------- reconnect

def _reader():
    return od.OakDepthReader(ObstacleAvoidanceConfig(), FollowMeConfig(), detection_config=OakDetectionConfig())


def _supervise(reader, monkeypatch, sessions, products):
    """Run the supervisor over fake sessions: (clock seconds it ran, live).
    Returns the seconds between the end of a session and the next open."""
    import sys
    clock = {"t": 1000.0}
    monkeypatch.setitem(sys.modules, "depthai", SimpleNamespace())
    monkeypatch.setattr(od.time, "monotonic", lambda: clock["t"])
    monkeypatch.setattr(od, "usb_camera_products", lambda: products(clock["t"]))
    real_wait = reader._stop_event.wait

    def wait(timeout=None):
        clock["t"] += float(timeout or 0.0)
        return real_wait(0)

    monkeypatch.setattr(reader._stop_event, "wait", wait)
    monkeypatch.setattr(reader, "_wait_for_device", lambda timeout_s: True)
    gaps, ended, todo = [], [None], list(sessions)

    def once(dai, np):
        if ended[0] is not None:
            gaps.append(round(clock["t"] - ended[0], 2))
        if not todo:
            reader._stop_event.set()
            return False
        ran, live = todo.pop(0)
        clock["t"] += ran
        ended[0] = clock["t"]
        return live

    monkeypatch.setattr(reader, "_run_pipeline_once", once)
    reader._run_pipeline()
    return gaps


def test_long_session_reopens_as_soon_as_the_camera_is_back(monkeypatch):
    assert _supervise(_reader(), monkeypatch, [(3600.0, True)], lambda t: ["2485"]) == [0.0]


def test_waits_for_the_camera_to_boot_back_but_not_longer_than_before(monkeypatch):
    back = 1000.0 + 3600.0 + 0.6
    gap = _supervise(_reader(), monkeypatch, [(3600.0, True)], lambda t: ["2485"] if t >= back else ["f63b"])
    assert 0.55 <= gap[0] <= 0.7
    assert _supervise(_reader(), monkeypatch, [(3600.0, True)], lambda t: []) == [2.0]
    assert _supervise(_reader(), monkeypatch, [(3600.0, True)], lambda t: None) == [2.0]


def test_short_and_failed_sessions_keep_the_backoff(monkeypatch):
    gaps = _supervise(_reader(), monkeypatch,
                      [(5.0, True), (5.0, True), (1.0, False), (1.0, False), (1.0, False)],
                      lambda t: ["2485"])
    assert gaps == [2.0, 2.0, 5.0, 10.0, 10.0]


# ----------------------------------------------------------------- less traffic

def test_streams_nothing_uses_are_off():
    cfg = OakDetectionConfig()
    assert cfg.stereo_confidence_map_enabled is False
    assert cfg.spatial_log_stream_enabled is False
    assert cfg.imu_batch_reports == 2
    assert cfg.camera_fps == 15.0  # load-bearing, not touched
    from pi_app.control.gate_pass import gate_pass_config_from
    assert gate_pass_config_from(GatePassConfig()).confidence_max == 255  # the map has no reader


def test_limits_stay_above_the_stale_floor():
    cfg = OakDetectionConfig()
    assert cfg.vision_stale_s < cfg.color_stall_restart_s
    assert cfg.vision_stale_s < cfg.depth_stall_restart_s
    assert cfg.color_stall_max_restarts == 3 and cfg.color_stall_window_s == 900.0
