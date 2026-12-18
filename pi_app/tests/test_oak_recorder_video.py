"""OAK recorder H.265 path (2026-12-17: every video.h265 on the robot was 0 bytes).

The encoder was never built (hand tracking is always in the pipeline), yet
each session still opened an empty video.h265. And the recorder kept the
queue dict from the first camera session forever, so even with an encoder
the video would stop at the first camera restart. No hardware or mcap
package is needed: fake queues stand in for the depthai output queues.
"""
import shutil
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path

from config import config as default_config
from pi_app.hardware.oak_recorder import OakRecorder, RecordingTelemetry


class _Pkt:
    def __init__(self, data: bytes):
        self._data = data

    def getData(self):
        return self._data


class _FakeQueue:
    def __init__(self):
        self.items = []

    def tryGet(self):
        return self.items.pop(0) if self.items else None


class _Reader:
    """Mimics OakDepthReader.get_recording_queues across camera sessions."""

    def __init__(self, queues):
        self.queues = queues

    def get_recording_queues(self, timeout_s=10.0):
        return dict(self.queues) if self.queues else None


def _telem(**kw):
    base = dict(
        timestamp=time.time(), mode="FOLLOW_ME", throttle_scale=1.0,
        obstacle_distance_m=None, motor_left=126, motor_right=126,
        is_armed=True, depth_stats=None, person_detections=[],
    )
    base.update(kw)
    return RecordingTelemetry(**base)


class TestRecorderVideo(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="walle_vid_")
        cfg = replace(
            default_config.oak_recording, recording_dir=self.tmp, mcap_enabled=False,
        )
        self.rec = OakRecorder(cfg)
        # Keep the raw .h265 (no ffmpeg run in tests). Since 2026-12-17 the
        # conversion runs on the maintenance thread, per session folder.
        self.rec._convert_session_video = lambda session_dir: None

    def _drain(self):
        self.assertTrue(self.rec.wait_writer_idle(2.0))

    def tearDown(self):
        self.rec.stop()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _session_dirs(self):
        return [p for p in Path(self.tmp).iterdir() if p.is_dir()]

    def test_no_encoder_queue_writes_no_empty_video_file(self):
        self.rec.start(_Reader({}))  # the robot today: no "h265" queue
        self.rec.update(_telem())
        self.rec.stop()
        dirs = self._session_dirs()
        self.assertEqual(len(dirs), 1)
        self.assertFalse((dirs[0] / "video.h265").exists())

    def test_queues_followed_across_a_camera_restart(self):
        q1 = _FakeQueue()
        reader = _Reader({"h265": q1})
        self.rec.start(reader)
        self.assertIs(self.rec._recording_queues["h265"], q1)
        # Camera restart: the session ends, then a new pipeline brings new queues.
        reader.queues = {}
        self.rec._poll_device_queues()
        self.assertIsNone(self.rec._recording_queues)
        q2 = _FakeQueue()
        reader.queues = {"h265": q2}
        q2.items.append(_Pkt(b"\x00\x00\x00\x01after-restart"))
        self.rec.update(_telem())
        self.assertIs(self.rec._recording_queues["h265"], q2)
        self._drain()
        self.rec.stop()
        (d,) = self._session_dirs()
        self.assertEqual((d / "video.h265").read_bytes(), b"\x00\x00\x00\x01after-restart")

    def test_all_ready_packets_taken_each_tick(self):
        q = _FakeQueue()
        q.items.extend(_Pkt(bytes([i])) for i in range(5))
        self.rec.start(_Reader({"h265": q}))
        self.rec.update(_telem())
        self.assertEqual(q.items, [])
        self._drain()
        self.rec.stop()
        (d,) = self._session_dirs()
        self.assertEqual((d / "video.h265").read_bytes(), bytes(range(5)))


class TestVideoWithGesturesDefault(unittest.TestCase):

    def test_default_records_video_next_to_hand_tracking(self):
        # Was False ("measure first"). Measured on the robot 2026-12-17
        # 17:55-18:01, parked and disarmed, encoder next to hand tracking:
        # detection latency median 0.183 s (0.181 s before), detections and
        # depth 15 fps, RTK correction age 1.0 s, no stale frame. Kevin: on.
        # Not measured yet: while a session records, and an RTK fix outdoors.
        self.assertTrue(default_config.oak_recording.video_with_gestures)


if __name__ == "__main__":
    unittest.main()
