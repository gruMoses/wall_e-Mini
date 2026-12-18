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


class _BlockingFile:
    """A video file whose write() waits on an event (a stalled disk)."""

    def __init__(self, path, gate):
        self._fh = open(path, "wb")
        self.name = self._fh.name
        self._gate = gate

    def write(self, data):
        self._gate.wait(10.0)
        return self._fh.write(data)

    def flush(self):
        self._fh.flush()

    def close(self):
        self._fh.close()


class TestReviewFixes(_RecorderCase):
    """Review findings 2026-12-17 (items 1-4) and the named test gaps."""

    def _small_cap(self):
        self.rec._cfg = replace(self.rec._cfg, max_total_mb=1, max_age_days=0, min_free_mb=0)

    def _fill(self, name, mb=2):
        d = Path(self.tmp) / name
        d.mkdir()
        with open(d / "video.mp4", "wb") as fh:
            fh.truncate(int(mb * 1024 * 1024))
        return d

    # 1. Only real session folders are pruned or count as newest.
    def test_prune_leaves_other_folders_alone(self):
        self._small_cap()
        self._fill("keep")
        self._fill("zzz_notes")
        self._fill("20261201_100000")
        self._fill("20261202_100000_2")
        self._fill("20261203_100000")
        self.rec._cleanup_storage()
        names = sorted(p.name for p in Path(self.tmp).iterdir())
        self.assertEqual(names, ["20261203_100000", "keep", "zzz_notes"])

    # 2. A closed session stays protected until writer close + conversion.
    def test_session_protected_until_written_and_converted(self):
        gate = threading.Event()
        conv_gate = threading.Event()
        self.rec._convert_session_video = lambda d: conv_gate.wait(10.0)
        self._small_cap()
        with mock.patch.object(rec_mod, "open", create=True,
                               side_effect=lambda p, m: _BlockingFile(p, gate)):
            self.q.items.append(_Pkt(KEY))
            self.tick(motor_left=170, motor_right=170)
            (sess,) = self.sessions()
            self.tick(is_armed=False)
            self.tick(dt=61.0, is_armed=False)  # session ends, close queued
            self.assertEqual(self.rec.recording_state, "IDLE")
            self._fill("20991231_235959")  # a newer session exists
            with open(sess / "video.mp4", "wb") as fh:
                fh.truncate(3 * 1024 * 1024)
            self.rec._cleanup_storage()
            self.assertTrue(sess.exists(), "still being written")
            gate.set()
            self.assertTrue(self.rec.wait_writer_idle(2.0))
            time.sleep(0.1)
            self.rec._cleanup_storage()
            self.assertTrue(sess.exists(), "still being converted")
            conv_gate.set()
            deadline = time.monotonic() + 2.0
            while sess.exists() and time.monotonic() < deadline:
                time.sleep(0.02)  # maintenance prunes after the conversion
            self.assertFalse(sess.exists(), "pruned once written and converted")

    # 3. Writer failures are counted as dropped and flagged once.
    def test_failed_open_counts_drops_and_flags(self):
        def bad_open(p, m):
            raise OSError("disk gone")
        with mock.patch.object(rec_mod, "open", create=True, side_effect=bad_open):
            with self.assertLogs("pi_app.hardware.oak_recorder", level="WARNING") as cm:
                self.tick(motor_left=170, motor_right=170)
                self.q.items.extend(_Pkt(b"x") for _ in range(5))
                self.tick(motor_left=170, motor_right=170)
                self.q.items.extend(_Pkt(b"y") for _ in range(5))
                self.tick(motor_left=170, motor_right=170)
                self.assertTrue(self.rec.wait_writer_idle(2.0))
        st = self.rec.video_stats()
        self.assertEqual(st["dropped"], 10)
        self.assertTrue(st["write_failed"])
        self.assertEqual(len([m for m in cm.output if "Cannot open H.265" in m]), 1)

    # 4. A session that got no packets leaves no 0-byte video.h265.
    def test_empty_video_file_removed(self):
        self.tick(motor_left=170, motor_right=170)
        self.tick(is_armed=False)
        self.tick(dt=61.0, is_armed=False)
        self.assertTrue(self.rec.wait_writer_idle(2.0))
        (d,) = self.sessions()
        self.assertFalse((d / "video.h265").exists())

    # Gap: update() stays prompt while the writer is stalled.
    def test_update_prompt_with_a_stalled_writer(self):
        gate = threading.Event()
        try:
            with mock.patch.object(rec_mod, "open", create=True,
                                   side_effect=lambda p, m: _BlockingFile(p, gate)):
                worst = 0.0
                t0 = time.perf_counter()
                for _ in range(300):
                    self.q.items.append(_Pkt(b"z" * 25000))
                    a = time.perf_counter()
                    self.tick(motor_left=170, motor_right=170)
                    worst = max(worst, time.perf_counter() - a)
                total = time.perf_counter() - t0
        finally:
            gate.set()
        self.assertLess(worst, 0.05)
        self.assertLess(total, 1.5)

    # Gap: pruning runs after a session and on the timer, not only at start.
    def test_prune_after_session_and_on_timer(self):
        calls = []
        self.rec._cleanup_storage = lambda: calls.append(time.monotonic())
        time.sleep(0.1)
        n0 = len(calls)  # start-up prune
        self.q.items.append(_Pkt(KEY))
        self.tick(motor_left=170, motor_right=170)
        self.tick(is_armed=False)
        self.tick(dt=61.0, is_armed=False)
        deadline = time.monotonic() + 2.0
        while len(calls) <= n0 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertGreater(len(calls), n0, "pruned after the session")

    def test_prune_on_the_timer(self):
        rec = OakRecorder(replace(default_config.oak_recording, recording_dir=self.tmp,
                                  mcap_enabled=False, prune_interval_s=0.05), video_fps=15.0)
        rec._MIN_PRUNE_INTERVAL_S = 0.05
        calls = []
        rec._cleanup_storage = lambda: calls.append(1)
        rec._recover_unconverted = lambda: None
        rec.start(_Reader({}))
        try:
            time.sleep(0.5)
            self.assertGreaterEqual(len(calls), 4, "start-up prune plus timer prunes")
        finally:
            rec.stop()


class TestParkedArmedStillAutoDisarms(unittest.TestCase):
    """Bytes exactly 126 while parked: no recording, and the 10-min auto-disarm fires."""

    def test_auto_disarm_with_the_moving_trigger_present(self):
        from pi_app.control.controller import Controller, RCInputs
        from pi_app.control.safety import SafetyEvent, SafetyParams

        class _M:
            def set_tracks(self, l, r):
                pass

            def stop(self):
                pass

        class _R:
            def set_armed(self, a):
                pass

        class _S:
            def schedule_shutdown(self, d):
                pass

        clock = {"t": 0.0}
        tmp = tempfile.mkdtemp(prefix="walle_ad_")
        rec = OakRecorder(replace(default_config.oak_recording, recording_dir=tmp,
                                  mcap_enabled=False), video_fps=15.0)
        rec._clock = lambda: clock["t"]
        try:
            with mock.patch("pi_app.control.controller.time.monotonic",
                            side_effect=lambda: clock["t"]):
                ctl = Controller(motor_driver=_M(), arm_relay=_R(), shutdown_scheduler=_S(),
                                 safety_params=SafetyParams(debounce_seconds=0.0,
                                                            arm_high_persist_s=0.0))
                disarmed_at = None
                for t in range(0, 631, 30):
                    clock["t"] = float(t)
                    rc = RCInputs(ch1_us=1500, ch2_us=1500, ch3_us=1900, ch4_us=1000,
                                  ch5_us=1000, last_update_mono_s=float(t))
                    cmd, events, _ = ctl.process(rc, now_epoch_s=float(t), bt_override_bytes=None)
                    if cmd.is_armed:
                        self.assertEqual((cmd.left_byte, cmd.right_byte), (126, 126))
                    rec.update(_telem(is_armed=cmd.is_armed, motor_left=cmd.left_byte,
                                      motor_right=cmd.right_byte, vesc_actual_speed_mps=0.0))
                    self.assertEqual(rec.recording_state, "IDLE")
                    if SafetyEvent.DISARMED in events and disarmed_at is None:
                        disarmed_at = t
                self.assertEqual(disarmed_at, 600)
        finally:
            rec.stop()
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
        r = self.client.get("/recordings/../walle_web_secret.txt")
        self.assertEqual(r.status_code, 404)
        secret = str(self.tmp.parent / "walle_web_secret.txt")
        r = self.client.get("/recordings/20261217_180000/" + secret.replace("/", "%2F"))
        self.assertEqual(r.status_code, 404)  # absolute path as the file name
        r = self.client.get("/recordings/20261217_180000%0A/video.mp4")
        self.assertEqual(r.status_code, 404)  # trailing newline in the session

    def test_session_name_with_a_trailing_newline_is_refused(self):
        odd = self.tmp / "20261217_180000\n"
        odd.mkdir()
        (odd / "video.mp4").write_bytes(b"m")
        r = self.client.get("/recordings/20261217_180000%0A/video.mp4")
        self.assertEqual(r.status_code, 404)
        names = [s["name"] for s in json.loads(self.client.get("/api/recordings").data)]
        self.assertEqual(names, ["20261217_180000"])

    def test_no_symlink_out_of_a_session(self):
        sess = self.tmp / "20261217_180000"
        (sess / "link.txt").symlink_to(self.tmp.parent / "walle_web_secret.txt")
        r = self.client.get("/recordings/20261217_180000/link.txt")
        self.assertEqual(r.status_code, 404)
        (self.tmp / "20261217_190000").symlink_to(self.tmp.parent)
        r = self.client.get("/recordings/20261217_190000/walle_web_secret.txt")
        self.assertEqual(r.status_code, 404)
        names = [s["name"] for s in json.loads(self.client.get("/api/recordings").data)]
        self.assertEqual(names, ["20261217_180000"])
        (self.tmp / "keep").mkdir()
        (self.tmp / "keep" / "x.mp4").write_bytes(b"k")


if __name__ == "__main__":
    unittest.main()
