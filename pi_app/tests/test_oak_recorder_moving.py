"""OAK recorder: film every drive (Kevin, 2026-12-17).

Covers the "armed and moving" trigger and its linger, a clean session close
on disarm (every queued packet lands in the file), the idle packet counter
and its journal line, size-cap pruning, and the MP4 frame rate. No hardware
or mcap package: fake queues stand in for the depthai output queues.
"""
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest import mock

from config import config as default_config
from pi_app.hardware import oak_recorder as rec_mod
from pi_app.hardware.oak_recorder import (
    OakRecorder,
    RecordingTelemetry,
    build_mp4_remux_cmd,
)

KEY = b"\x00\x00\x00\x01\x40\x01VPS-keyframe"  # NAL type 32 (VPS)
PFRAME = b"\x00\x00\x00\x01\x02\x01P"  # NAL type 1 (TRAIL_R)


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
    def __init__(self, queues):
        self.queues = queues

    def get_recording_queues(self, timeout_s=10.0):
        return dict(self.queues) if self.queues else None


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def _telem(**kw):
    base = dict(
        timestamp=time.time(), mode="MANUAL", throttle_scale=1.0,
        obstacle_distance_m=None, motor_left=126, motor_right=126,
        is_armed=True, depth_stats=None, person_detections=[],
    )
    base.update(kw)
    return RecordingTelemetry(**base)


class _RecorderCase(unittest.TestCase):
    """A recorder in a temp dir, no MCAP, no ffmpeg, a fake clock."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="walle_mov_")
        cfg = replace(
            default_config.oak_recording, recording_dir=self.tmp, mcap_enabled=False,
        )
        self.rec = OakRecorder(cfg, video_fps=15.0)
        self.converted = []
        self.rec._convert_session_video = lambda d: self.converted.append(Path(d).name)
        self.clock = _Clock()
        self.rec._clock = self.clock
        self.q = _FakeQueue()
        self.rec.start(_Reader({"h265": self.q}))

    def tearDown(self):
        self.rec.stop()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def sessions(self):
        return sorted(p for p in Path(self.tmp).iterdir() if p.is_dir())

    def tick(self, dt=0.033, **kw):
        self.clock.t += dt
        self.rec.update(_telem(**kw))


class TestMovingTrigger(_RecorderCase):

    def test_armed_stick_off_neutral_starts_a_session(self):
        self.tick(motor_left=150, motor_right=150)
        self.assertEqual(self.rec.recording_state, "RECORDING")
        self.assertEqual(len(self.sessions()), 1)

    def test_armed_measured_speed_starts_a_session(self):
        self.tick(vesc_actual_speed_mps=-0.3)  # reversing, bytes already neutral
        self.assertEqual(self.rec.recording_state, "RECORDING")

    def test_parked_armed_or_disarmed_does_not_record(self):
        self.tick(motor_left=127, motor_right=125, vesc_actual_speed_mps=0.05)  # noise
        self.tick(is_armed=False, vesc_actual_speed_mps=1.0)  # pushed, disarmed
        self.assertEqual(self.rec.recording_state, "IDLE")
        self.assertEqual(self.sessions(), [])

    def test_a_gate_stop_stays_one_session_then_it_closes(self):
        linger = default_config.oak_recording.moving_linger_s
        self.assertEqual(linger, 60.0)
        self.tick(motor_left=160, motor_right=160)
        # Stop for 50 s (open the gate), drive on.
        self.tick(dt=50.0)
        self.assertNotEqual(self.rec.recording_state, "IDLE")
        self.tick(motor_left=160, motor_right=160)
        self.assertEqual(len(self.sessions()), 1)
        # Parked: still recording just inside the linger, closed after it.
        self.tick(dt=linger - 1.0)
        self.assertNotEqual(self.rec.recording_state, "IDLE")
        self.tick(dt=2.0)
        self.assertEqual(self.rec.recording_state, "IDLE")
        self.assertEqual(len(self.sessions()), 1)

    def test_obstacle_trigger_keeps_its_short_linger(self):
        self.tick(throttle_scale=0.5)  # armed, sticks neutral, obstacle slowing
        self.assertEqual(self.rec.recording_state, "RECORDING")
        self.tick(dt=default_config.oak_recording.post_event_linger_s + 0.5)
        self.tick()
        self.assertEqual(self.rec.recording_state, "IDLE")


class TestCleanCloseOnDisarm(_RecorderCase):

    def test_every_packet_before_the_close_is_in_the_file(self):
        self.q.items.append(_Pkt(KEY))
        self.tick(motor_left=180, motor_right=180)
        # A burst right before the disarm: the old writer lost the tail
        # because the main loop closed the file under it.
        burst = [bytes([i % 256]) * 100 for i in range(60)]  # one tick (max 64)
        self.q.items.extend(_Pkt(b) for b in burst)
        self.tick(is_armed=False)  # disarm: bytes neutral
        # Past the moving linger: the session closes in this tick.
        self.tick(dt=default_config.oak_recording.moving_linger_s + 1.0, is_armed=False)
        self.assertEqual(self.rec.recording_state, "IDLE")
        # A packet after the close goes to the pre-buffer, not the file.
        self.q.items.append(_Pkt(b"late"))
        self.tick(is_armed=False)
        self.assertTrue(self.rec.wait_writer_idle(2.0))
        (d,) = self.sessions()
        data = (d / "video.h265").read_bytes()
        self.assertEqual(data, KEY + b"".join(burst))
        self.assertEqual(self.converted, [d.name], "handed to MP4 conversion once, after close")

    def test_stop_writes_the_queued_tail(self):
        self.tick(motor_left=180, motor_right=180)
        self.q.items.extend(_Pkt(b"x" * 50) for _ in range(60))
        self.tick(motor_left=180, motor_right=180)
        self.rec.stop()
        (d,) = self.sessions()
        self.assertEqual((d / "video.h265").stat().st_size, 60 * 50)

    def test_auto_disarm_after_idle_needs_no_session(self):
        # Armed and parked for 10 min (the auto-disarm): the session that
        # the drive opened closed a linger after the robot stopped.
        self.tick(motor_left=150, motor_right=150)
        for _ in range(4):
            self.tick(dt=30.0)
        self.assertEqual(self.rec.recording_state, "IDLE")
        self.tick(dt=600.0, is_armed=False)
        self.assertEqual(self.rec.recording_state, "IDLE")
        self.assertEqual(len(self.sessions()), 1)


class TestPreBufferKeyframe(_RecorderCase):

    def test_pre_buffer_starts_at_the_first_keyframe(self):
        self.q.items.extend(_Pkt(p) for p in (PFRAME, PFRAME, KEY, PFRAME))
        self.tick(is_armed=False)  # idle: into the pre-buffer
        self.tick(motor_left=150, motor_right=150)
        self.assertTrue(self.rec.wait_writer_idle(2.0))
        self.rec.stop()
        (d,) = self.sessions()
        self.assertEqual((d / "video.h265").read_bytes(), KEY + PFRAME)


class TestIdlePacketCounter(_RecorderCase):

    def test_disarmed_packets_counted_and_logged_once(self):
        with self.assertLogs("pi_app.hardware.oak_recorder", level="WARNING") as cm:
            self.q.items.extend(_Pkt(b"a" * 1000) for _ in range(3))
            self.tick(is_armed=False)
            self.q.items.append(_Pkt(b"b" * 500))
            self.tick(is_armed=False)
        first = [m for m in cm.output if "first H.265 packet" in m]
        self.assertEqual(len(first), 1)
        st = self.rec.video_stats()
        self.assertEqual(st["state"], "IDLE")
        self.assertEqual(st["pkts"], 4)
        self.assertEqual(st["bytes"], 3500)
        self.assertIsNone(st["session"])
        self.assertIsNotNone(st["pkt_age_s"])
        self.assertEqual(self.sessions(), [], "idle reading records nothing")
        json.dumps(st)  # goes into the JSON run log

    def test_counter_and_log_restart_with_a_new_camera_session(self):
        self.q.items.append(_Pkt(b"a" * 10))
        self.tick(is_armed=False)
        q2 = _FakeQueue()
        self.rec._oak_reader.queues = {"h265": q2}
        q2.items.append(_Pkt(b"c" * 7))
        with self.assertLogs("pi_app.hardware.oak_recorder", level="WARNING") as cm:
            self.tick(is_armed=False)
        self.assertTrue(any("first H.265 packet" in m for m in cm.output))
        st = self.rec.video_stats()
        self.assertEqual((st["pkts"], st["bytes"]), (1, 7))

    def test_run_log_carries_the_stats(self):
        from pi_app.app import log_gating
        import inspect
        self.assertIn("recording_video", inspect.signature(log_gating.build_log_obj).parameters)


class TestPruning(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="walle_prune_")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _rec(self, **cfg_kw):
        cfg = replace(default_config.oak_recording, recording_dir=self.tmp, **cfg_kw)
        return OakRecorder(cfg, video_fps=15.0)

    def _make(self, name, mb, age_days=0.0):
        d = Path(self.tmp) / name
        d.mkdir()
        with open(d / "video.mp4", "wb") as fh:
            fh.truncate(int(mb * 1024 * 1024))  # sparse: size counts, no disk
        if age_days:
            t = time.time() - age_days * 86400
            os.utime(d, (t, t))
        return d

    def _names(self):
        return sorted(p.name for p in Path(self.tmp).iterdir())

    def test_defaults_are_a_size_cap_and_keep_recent_drives(self):
        cfg = default_config.oak_recording
        self.assertEqual(cfg.max_total_mb, 60000)
        self.assertEqual(cfg.max_age_days, 30)
        rec = self._rec()
        self._make("20261210_100000", 1, age_days=5)  # 5 days old: kept now
        self._make("20261217_100000", 1)
        rec._cleanup_storage()
        self.assertEqual(self._names(), ["20261210_100000", "20261217_100000"])

    def test_size_cap_deletes_oldest_first(self):
        rec = self._rec(max_total_mb=3, max_age_days=0, min_free_mb=0)
        for n in ("20261201_100000", "20261202_100000", "20261203_100000",
                  "20261204_100000", "20261205_100000"):
            self._make(n, 1)
        rec._cleanup_storage()
        self.assertEqual(self._names(), ["20261203_100000", "20261204_100000", "20261205_100000"])

    def test_never_the_open_session_nor_the_newest(self):
        rec = self._rec(max_total_mb=1, max_age_days=0, min_free_mb=0)
        self._make("20261201_100000", 5)
        self._make("20261202_100000", 5)
        self._make("20261203_100000", 5)
        rec._open_session_name = "20261201_100000"  # being written
        rec._cleanup_storage()
        self.assertEqual(self._names(), ["20261201_100000", "20261203_100000"])

    def test_low_free_disk_deletes_oldest_until_the_floor(self):
        rec = self._rec(max_total_mb=10**6, max_age_days=0, min_free_mb=100)
        self._make("20261201_100000", 30)
        self._make("20261202_100000", 30)
        self._make("20261203_100000", 30)
        with mock.patch.object(rec_mod, "_free_bytes", return_value=80 * 1024 * 1024):
            rec._cleanup_storage()
        self.assertEqual(self._names(), ["20261202_100000", "20261203_100000"])

    def test_pruning_runs_on_the_maintenance_thread(self):
        rec = self._rec()
        seen = []
        done = threading.Event()

        def fake_cleanup():
            seen.append(threading.current_thread().name)
            done.set()

        rec._cleanup_storage = fake_cleanup
        rec._recover_unconverted = lambda: None
        rec.start(_Reader({}))
        try:
            self.assertTrue(done.wait(2.0))
            self.assertEqual(seen[0], "OakRecMaint")
        finally:
            rec.stop()


class TestMp4FrameRate(unittest.TestCase):

    def test_remux_uses_the_camera_fps(self):
        self.assertEqual(default_config.oak_detection.camera_fps, 15.0)
        rec = OakRecorder(replace(default_config.oak_recording, recording_dir=tempfile.gettempdir()))
        self.assertEqual(rec._video_fps, 15.0, "default comes from oak_detection.camera_fps")
        cmd = build_mp4_remux_cmd("ffmpeg", Path("in.h265"), Path("out.part"), rec._video_fps)
        self.assertEqual(cmd[cmd.index("-framerate") + 1], "15")
        self.assertIn("hvc1", cmd)  # iPhone / Safari plays HEVC MP4 only as hvc1
        self.assertEqual(cmd[cmd.index("-c") + 1], "copy")

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "ffmpeg not installed")
    def test_two_seconds_of_15_fps_play_for_two_seconds(self):
        tmp = Path(tempfile.mkdtemp(prefix="walle_mp4_"))
        try:
            sess = tmp / "20261217_120000"
            sess.mkdir()
            h265 = sess / "video.h265"
            r = subprocess.run(
                ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "lavfi",
                 "-i", "testsrc=size=320x240:rate=15", "-frames:v", "30",
                 "-c:v", "libx265", "-x265-params", "log-level=none", "-f", "hevc", str(h265)],
                capture_output=True, timeout=60,
            )
            if r.returncode != 0:
                self.skipTest("ffmpeg has no libx265")
            cfg = replace(default_config.oak_recording, recording_dir=str(tmp))
            rec = OakRecorder(cfg, video_fps=15.0)
            rec._convert_session_video(sess)
            mp4 = sess / "video.mp4"
            self.assertTrue(mp4.exists())
            self.assertFalse(h265.exists(), "raw file removed after a good MP4")
            self.assertFalse((sess / "video.mp4.part").exists())
            dur = float(subprocess.run(
                ["ffprobe", "-v", "error", "-show_entries", "format=duration",
                 "-of", "csv=p=0", str(mp4)], capture_output=True, text=True,
            ).stdout.strip())
            self.assertAlmostEqual(dur, 2.0, delta=0.15)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


class TestRecordingsRoutes(unittest.TestCase):
    """/api/recordings and /recordings/<session>/<file> (phone playback)."""

    def setUp(self):
        try:
            import flask  # noqa: F401
            from config import OakWebViewerConfig
            from pi_app.web.oak_viewer import create_app
        except Exception as e:  # pragma: no cover
            self.skipTest(f"web stack unavailable: {e}")
        self.tmp = Path(tempfile.mkdtemp(prefix="walle_web_"))
        (self.tmp / "20261217_180000").mkdir()
        (self.tmp / "20261217_180000" / "video.mp4").write_bytes(b"m" * 2048)
        (self.tmp / "20261217_180000" / "video.mp4.part").write_bytes(b"p")
        (self.tmp.parent / "walle_web_secret.txt").write_text("not a recording")

        class _Rec:
            recordings_dir = self.tmp / ""
            recording_state = "IDLE"

        self.client = create_app(_Rec(), OakWebViewerConfig()).test_client()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)
        (self.tmp.parent / "walle_web_secret.txt").unlink(missing_ok=True)

    def test_list_has_sizes_and_hides_partial_files(self):
        data = json.loads(self.client.get("/api/recordings").data)
        (s,) = data
        self.assertEqual(s["files"], ["video.mp4"])
        self.assertEqual(s["sizes"]["video.mp4"], 2048)

    def test_mp4_served_with_range_for_the_phone(self):
        r = self.client.get("/recordings/20261217_180000/video.mp4", headers={"Range": "bytes=0-99"})
        self.assertEqual(r.status_code, 206)
        self.assertEqual(len(r.data), 100)
        self.assertEqual(r.mimetype, "video/mp4")

    def test_no_path_outside_the_session_folders(self):
        # "%2E%2E" reaches the route as session ".." (one folder up).
        r = self.client.get("/recordings/%2E%2E/walle_web_secret.txt")
        self.assertEqual(r.status_code, 404)


if __name__ == "__main__":
    unittest.main()
