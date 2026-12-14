"""Live OAK depth -> Controller.set_bridge_depth feed (pi_app/web/oak_viewer.py)."""

import math
import threading
import time

import numpy as np
import pytest

from pi_app.control.bridge_support import OAK_D_LITE_INTRINSICS
from pi_app.web.oak_viewer import (
    BridgeDepthFeeder,
    bridge_depth_wanted,
    bridge_pose_from_imu,
)

EEPROM_INTR = (450.0, 451.0, 320.0, 200.0)


class FakeReader:
    def __init__(self, frame=None, ts=None):
        self.frame = frame if frame is not None else np.full((400, 640), 1500, np.uint16)
        self.ts = time.monotonic() if ts is None else ts
        self.raw_accel_reads = 0

    def get_latest_depth_frame_with_ts(self):
        return self.frame, self.ts

    def get_intrinsics(self, w, h):
        return EEPROM_INTR

    # Raw accelerometer: the feed must never use it.
    def get_imu_accel(self):
        self.raw_accel_reads += 1
        return (0.0, -9.81, 3.0)


class FakeController:
    bridge_depth_max_age_s = 0.5

    def __init__(self, mode="BRIDGE_CROSS", imu=None):
        self._mode = mode
        self._seg = None
        self.calls = []
        self.imu = imu if imu is not None else {
            "is_available": True, "heading_stale": False,
            "roll_deg": 0.0, "pitch_deg": 0.0,
        }

    def _route_segment_type(self):
        return self._seg

    def get_imu_status(self):
        return self.imu

    def set_bridge_depth(self, depth_u16, intrinsics=None, dx=0.0,
                         timestamp_s=None, pose=None):
        self.calls.append(dict(depth=depth_u16, intrinsics=intrinsics,
                               dx=dx, timestamp_s=timestamp_s, pose=pose))


def test_bridge_frame_forwarded_with_frame_timestamp_and_pose():
    ctrl = FakeController(imu={"is_available": True, "heading_stale": False,
                               "roll_deg": 2.0, "pitch_deg": -5.0})
    reader = FakeReader()
    feeder = BridgeDepthFeeder(ctrl, reader)
    now = reader.ts + 0.05
    assert feeder.poll_once(now=now) is True
    assert len(ctrl.calls) == 1
    call = ctrl.calls[0]
    assert call["depth"] is reader.frame
    assert call["intrinsics"] == EEPROM_INTR
    assert call["timestamp_s"] == pytest.approx(reader.ts)
    assert now - call["timestamp_s"] <= ctrl.bridge_depth_max_age_s
    assert call["pose"] is not None and call["pose"].source == "imu_filtered"


def test_route_segment_bridge_also_counts():
    ctrl = FakeController(mode="WAYPOINT_NAV")
    ctrl._seg = "BRIDGE_CROSS"
    assert bridge_depth_wanted(ctrl) is True
    feeder = BridgeDepthFeeder(ctrl, FakeReader())
    assert feeder.poll_once() is True


@pytest.mark.parametrize("mode", ["MANUAL", "WAYPOINT_NAV", "FOLLOW_ME", "EXIT_INDOOR", "LOCK_RUN"])
def test_no_calls_outside_bridge(mode):
    ctrl = FakeController(mode=mode)
    reader = FakeReader()
    feeder = BridgeDepthFeeder(ctrl, reader)
    for _ in range(5):
        assert feeder.poll_once() is False
    assert ctrl.calls == []


def test_not_wanted_does_not_touch_the_reader():
    ctrl = FakeController(mode="MANUAL")

    class Boom:
        def get_latest_depth_frame_with_ts(self):
            raise AssertionError("read outside a bridge leg")

    assert BridgeDepthFeeder(ctrl, Boom()).poll_once() is False


@pytest.mark.parametrize("frame", [None, np.zeros((0, 0), np.uint16), np.zeros((4,), np.uint16)])
def test_none_or_invalid_frame_skipped(frame):
    ctrl = FakeController()
    reader = FakeReader()
    reader.frame = frame
    assert BridgeDepthFeeder(ctrl, reader).poll_once() is False
    assert ctrl.calls == []


@pytest.mark.parametrize("ts", [0.0, float("nan"), None, "x"])
def test_bad_timestamp_skipped(ts):
    ctrl = FakeController()
    reader = FakeReader()
    reader.ts = ts
    assert BridgeDepthFeeder(ctrl, reader).poll_once() is False
    assert ctrl.calls == []


def test_stale_frame_not_restamped_fresh():
    """A stalled camera's last frame must not be sent with a new stamp."""
    ctrl = FakeController()
    reader = FakeReader(ts=time.monotonic() - 2.0)
    assert BridgeDepthFeeder(ctrl, reader).poll_once() is False
    assert ctrl.calls == []


def test_same_frame_sent_once():
    ctrl = FakeController()
    reader = FakeReader()
    feeder = BridgeDepthFeeder(ctrl, reader)
    now = reader.ts + 0.01
    assert feeder.poll_once(now=now) is True
    assert feeder.poll_once(now=now + 0.05) is False
    reader.ts += 0.066
    assert feeder.poll_once(now=reader.ts + 0.01) is True
    assert len(ctrl.calls) == 2


def test_filtered_imu_pitch_roll_used_not_raw_accel():
    ctrl = FakeController(imu={"is_available": True, "heading_stale": False,
                               "roll_deg": 0.0, "pitch_deg": -10.0})
    reader = FakeReader()
    BridgeDepthFeeder(ctrl, reader).poll_once()
    pose = ctrl.calls[0]["pose"]
    # Nose down 10 deg: down leans toward +z (camera forward).
    assert pose.down_cam[0] == pytest.approx(0.0, abs=1e-9)
    assert pose.down_cam[1] == pytest.approx(math.cos(math.radians(10.0)))
    assert pose.down_cam[2] == pytest.approx(math.sin(math.radians(10.0)))
    assert pose.tilt_deg == pytest.approx(10.0)
    assert reader.raw_accel_reads == 0


def test_pose_sign_matches_oak_imu_filter_convention():
    """down = -a/|a|; the reader's pitch = atan2(az, -ay), roll = atan2(ax, -ay)."""
    a = np.array([0.8, -9.5, -1.7])
    roll = math.degrees(math.atan2(a[0], -a[1]))
    pitch = math.degrees(math.atan2(a[2], -a[1]))
    pose = bridge_pose_from_imu({"is_available": True, "roll_deg": roll, "pitch_deg": pitch})
    expect = -a / np.linalg.norm(a)
    assert np.allclose(pose.down_cam, expect)


@pytest.mark.parametrize("imu", [
    None,
    {"is_available": False, "roll_deg": 5.0, "pitch_deg": 5.0},
    {"is_available": True, "heading_stale": True, "roll_deg": 5.0, "pitch_deg": 5.0},
    {"is_available": True, "roll_deg": float("nan"), "pitch_deg": 0.0},
    {"is_available": True, "roll_deg": 0.0, "pitch_deg": 80.0},
])
def test_imu_absent_or_bad_falls_back_to_nominal_mount(imu):
    pose = bridge_pose_from_imu(imu)
    assert pose.down_cam == (0.0, 1.0, 0.0)
    assert pose.height_m == pytest.approx(0.489)


def test_intrinsics_fallback_only_for_native_shape():
    ctrl = FakeController()

    class NoEeprom(FakeReader):
        def get_intrinsics(self, w, h):
            raise RuntimeError("no calib")

    reader = NoEeprom()
    assert BridgeDepthFeeder(ctrl, reader).poll_once() is True
    assert ctrl.calls[0]["intrinsics"] == tuple(OAK_D_LITE_INTRINSICS)

    ctrl2 = FakeController()
    reader2 = NoEeprom(frame=np.full((200, 320), 1500, np.uint16))
    assert BridgeDepthFeeder(ctrl2, reader2).poll_once() is False
    assert ctrl2.calls == []


def test_setter_exception_does_not_kill_feed_thread():
    class Raising(FakeController):
        def set_bridge_depth(self, *a, **k):
            self.calls.append(1)
            raise RuntimeError("boom")

    ctrl = Raising()
    reader = FakeReader()
    feeder = BridgeDepthFeeder(ctrl, reader, period_s=0.005)
    feeder.start()
    try:
        deadline = time.monotonic() + 1.0
        while len(ctrl.calls) < 2 and time.monotonic() < deadline:
            reader.ts = time.monotonic()
            time.sleep(0.01)
        assert len(ctrl.calls) >= 2
        assert feeder._thread.is_alive()
    finally:
        feeder.stop()


def test_real_controller_setter_signature():
    """The live Controller.set_bridge_depth has no pose slot today; the feed
    must not push the pose into ``dx`` or raise."""
    from pi_app.control.controller import Controller

    ctrl = object.__new__(Controller)
    ctrl._sense_lock = threading.Lock()
    ctrl._mode = "BRIDGE_CROSS"
    ctrl._route_mission = None
    ctrl.bridge_depth_max_age_s = 0.5
    ctrl._bridge_depth = None
    ctrl._bridge_depth_ts = None
    ctrl._bridge_verdict = None
    reader = FakeReader()
    feeder = BridgeDepthFeeder(ctrl, reader)
    assert feeder.poll_once(now=reader.ts + 0.01) is True
    assert ctrl._bridge_depth["depth"] is reader.frame
    assert ctrl._bridge_depth["dx"] == 0.0
    assert ctrl._bridge_depth["intrinsics"] == EEPROM_INTR
    assert ctrl._bridge_depth_ts == pytest.approx(reader.ts)
