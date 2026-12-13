"""Gate drive recorder: synchronized depth + RGB + IMU + VESC + RC per pass.

Kevin drives through a gate by hand; this records what the gate-pass stack
would have seen, for offline replay (``tools/replay_gate_recording.py``).

Read-only taps. It reads the OAK reader's and the controller's thread-safe
getters and never calls a setter on the controller: no motor command, mode,
arm state or safety latch is touched. The only write on the OAK reader is
``set_gate_recorder_rgb_wanted``, its own flag ORed into the RGB poll (main.py
rewrites ``set_rgb_poll_enabled`` every tick, so that one is left alone).

Runs on its own daemon thread at ``target_hz`` (10 Hz). It skips a repeated
depth frame, and does the JPEG encode and the ``.npz`` write with no reader
lock held, so the vision thread and the control loop never wait on it.

One pass = ``<logs_dir>/gate_recordings/YYYYMMDD_HHMMSS_<label>/``:
``meta.json``, ``frames.jsonl`` and ``frames/NNNN.npz`` (``depth`` uint16 mm,
``rgb_jpeg`` uint8 when RGB is available, ``confidence`` uint8 when
available). A pass stops on ``stop()`` or at ``max_duration_s``; the next
``start()`` opens a fresh folder.
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

logger = logging.getLogger(__name__)

LABEL_RE = re.compile(r"^[a-zA-Z0-9_-]{1,32}$")
SESSION_RE = re.compile(r"^\d{8}_\d{6}_[a-zA-Z0-9_-]{1,32}(_\d+)?$")
DEFAULT_LABEL = "gate"
DEFAULT_MAX_DURATION_S = 60.0
MAX_DURATION_LIMIT_S = 300.0
MIN_FREE_BYTES = 1 << 30          # refuse to start below 1 GiB free
SESSIONS_LISTED = 20
STOP_JOIN_S = 5.0
RGB_SYNC_MAX_S = 0.5              # same window as the live gate-pass analysis


def sanitize_label(label: Any) -> Optional[str]:
    """The label, ``"gate"`` for None/empty, or None when it is not allowed."""
    if label is None:
        return DEFAULT_LABEL
    if not isinstance(label, str):
        return None
    label = label.strip()
    if not label:
        return DEFAULT_LABEL
    return label if LABEL_RE.fullmatch(label) else None


def _num(value: Any, nd: int = 4) -> Optional[float]:
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


def _json_safe(value: Any) -> Any:
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if hasattr(value, "value") and isinstance(getattr(value, "value"), (str, int)):
        return value.value   # enums
    try:
        return _json_safe(float(value))
    except (TypeError, ValueError):
        return str(value)


def _git_sha(repo: Path) -> Optional[str]:
    try:
        out = subprocess.run(["git", "rev-parse", "HEAD"], cwd=str(repo), capture_output=True,
                             text=True, timeout=2.0)
        sha = out.stdout.strip()
        return sha or None
    except Exception:
        return None


def _wheel_mps_fn() -> Callable[[Optional[float]], Optional[float]]:
    """eRPM -> m/s with the robot's VESC geometry; identity-None on failure."""
    try:
        from config import config as app_cfg
        from pi_app.control.rpm_plausibility import erpm_to_wheel_mps
        v = app_cfg.vesc
        kw = dict(motor_poles=int(v.motor_poles), drive_gear_ratio=float(v.drive_gear_ratio),
                  wheel_radius_m=float(v.wheel_radius_m),
                  ground_speed_scale=float(getattr(v, "wheel_ground_scale", 1.0)))
    except Exception:
        return lambda erpm: None

    def conv(erpm):
        if erpm is None:
            return None
        try:
            return _num(erpm_to_wheel_mps(float(erpm), **kw), 4)
        except Exception:
            return None
    return conv


class GatePassRecorder:
    def __init__(
        self,
        oak_reader: Any,
        controller: Any = None,
        logs_dir: "str | Path" = "logs",
        *,
        target_hz: float = 10.0,
        min_free_bytes: int = MIN_FREE_BYTES,
        jpeg_quality: int = 75,
        clock: Callable[[], float] = time.monotonic,
        wall_clock: Callable[[], float] = time.time,
        disk_free: Optional[Callable[[str], int]] = None,
    ) -> None:
        self._oak = oak_reader
        self._ctrl = controller
        self.root = Path(logs_dir) / "gate_recordings"
        self.target_hz = max(0.5, float(target_hz))
        self._min_free = int(min_free_bytes)
        self._jpeg_q = int(jpeg_quality)
        self._clock = clock
        self._wall = wall_clock
        self._disk_free = disk_free or (lambda p: shutil.disk_usage(p).free)
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()
        self._git_sha: Optional[str] = None
        self._git_sha_read = False
        self._wheel_mps = None
        self._reset_pass_state()
        self._last_error: Optional[str] = None
        self._last_summary: Optional[dict] = None
        self._sessions_cache: Optional[list] = None

    # ------------------------------------------------------------- public

    @property
    def available(self) -> bool:
        return self._oak is not None and callable(getattr(self._oak, "get_latest_depth_frame", None))

    def start(self, label: Any = DEFAULT_LABEL,
              max_duration_s: Any = DEFAULT_MAX_DURATION_S) -> tuple[bool, str]:
        clean = sanitize_label(label)
        if clean is None:
            return False, "label must match ^[a-zA-Z0-9_-]{1,32}$"
        try:
            max_s = float(max_duration_s)
        except (TypeError, ValueError):
            return False, "max_duration_s must be a number"
        if not math.isfinite(max_s) or not 1.0 <= max_s <= MAX_DURATION_LIMIT_S:
            return False, f"max_duration_s must be 1-{MAX_DURATION_LIMIT_S:.0f}"
        if not self.available:
            return False, "no OAK reader"
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return False, "already recording"
            try:
                self.root.mkdir(parents=True, exist_ok=True)
                free = int(self._disk_free(str(self.root)))
            except Exception as e:
                self._last_error = f"disk check failed: {e}"
                return False, self._last_error
            if free < self._min_free:
                self._last_error = f"low disk: {free / 1e9:.2f} GB free (need 1 GB)"
                return False, self._last_error
            if not self._git_sha_read:
                self._git_sha = _git_sha(Path(__file__).resolve().parents[2])
                self._git_sha_read = True
            if self._wheel_mps is None:
                self._wheel_mps = _wheel_mps_fn()
            wall = self._wall()
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(wall))
            session_id = f"{stamp}_{clean}"
            n = 2
            while (self.root / session_id).exists():
                session_id = f"{stamp}_{clean}_{n}"
                n += 1
            pass_dir = self.root / session_id
            try:
                (pass_dir / "frames").mkdir(parents=True)
                jsonl = open(pass_dir / "frames.jsonl", "w", encoding="utf-8")
            except Exception as e:
                self._last_error = f"cannot create {pass_dir}: {e}"
                return False, self._last_error
            self._reset_pass_state()
            self._session_id = session_id
            self._label = clean
            self._dir = pass_dir
            self._jsonl = jsonl
            self._max_s = max_s
            self._start_mono = self._clock()
            self._start_wall = wall
            self._last_error = None
            self._sessions_cache = None
            self._write_meta(final=False)
            self._set_rgb_wanted(True)
            self._stop_evt = threading.Event()
            self._thread = threading.Thread(target=self._run, name="gate-recorder", daemon=True)
            self._thread.start()
        logger.info("Gate recorder: started %s (cap %.0f s)", session_id, max_s)
        return True, session_id

    def stop(self) -> tuple[bool, dict]:
        with self._lock:
            thread = self._thread
            if thread is None or not thread.is_alive():
                return False, {"error": "not recording", "last": self._last_summary}
            self._stop_evt.set()
        thread.join(timeout=STOP_JOIN_S)
        if thread.is_alive():
            # The writer is stuck on disk I/O; it finalizes when it returns.
            return False, {"error": "writer still flushing", "session_id": self._session_id}
        with self._lock:
            return True, dict(self._last_summary or {})

    def get_status(self) -> dict:
        with self._lock:
            recording = self._thread is not None and self._thread.is_alive() \
                and not self._finalized
            elapsed = (self._clock() - self._start_mono) if (recording and self._start_mono) else 0.0
            st = {
                "recording": recording,
                "session_id": self._session_id if recording else None,
                "label": self._label if recording else None,
                "frames": self._frames if recording else 0,
                "elapsed_s": round(elapsed, 1),
                "max_duration_s": self._max_s,
                "bytes_written": self._bytes if recording else 0,
                "last_error": self._last_error,
                "available": self.available,
                "last": self._last_summary,
            }
        st["sessions"] = self.list_sessions()
        return st

    def list_sessions(self) -> list:
        with self._lock:
            if self._sessions_cache is not None:
                return list(self._sessions_cache)
        out = []
        try:
            dirs = sorted((d for d in self.root.iterdir() if d.is_dir() and SESSION_RE.fullmatch(d.name)),
                          key=lambda d: d.name, reverse=True)[:SESSIONS_LISTED]
        except FileNotFoundError:
            dirs = []
        for d in dirs:
            try:
                meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
            except Exception:
                continue
            out.append({
                "session_id": d.name,
                "label": meta.get("label"),
                "frames": meta.get("frames"),
                "duration_s": meta.get("duration_s"),
                "size_mb": round(float(meta.get("bytes") or 0) / 1e6, 1),
                "ts_iso": meta.get("start_iso"),
                "complete": meta.get("stop_iso") is not None,
            })
        with self._lock:
            # Cache only while idle; a pass in progress keeps re-reading its meta.
            if self._thread is None or not self._thread.is_alive():
                self._sessions_cache = out
        return list(out)

    # ------------------------------------------------------------- writer

    def _reset_pass_state(self) -> None:
        self._session_id: Optional[str] = None
        self._label: Optional[str] = None
        self._dir: Optional[Path] = None
        self._jsonl = None
        self._max_s = DEFAULT_MAX_DURATION_S
        self._start_mono = 0.0
        self._start_wall = 0.0
        self._frames = 0
        self._bytes = 0
        self._last_depth_ts: Optional[float] = None
        self._intrinsics: Optional[list] = None
        self._depth_shape: Optional[list] = None
        self._stop_reason: Optional[str] = None
        self._finalized = False

    def _set_rgb_wanted(self, wanted: bool) -> None:
        fn = getattr(self._oak, "set_gate_recorder_rgb_wanted", None)
        if callable(fn):
            try:
                fn(bool(wanted))
            except Exception:
                logger.warning("Gate recorder: could not set the RGB poll flag", exc_info=True)

    def _run(self) -> None:
        period = 1.0 / self.target_hz
        reason = "stop"
        try:
            next_t = self._clock()
            while True:
                if self._stop_evt.is_set():
                    reason = "stop"
                    break
                if self._clock() - self._start_mono >= self._max_s:
                    reason = "max_duration"
                    break
                try:
                    self._capture_one()
                except Exception as e:
                    with self._lock:
                        self._last_error = f"frame write failed: {e}"
                    logger.exception("Gate recorder: frame write failed")
                next_t += period
                delay = next_t - self._clock()
                if delay < 0:
                    next_t = self._clock()   # fell behind: no burst catch-up
                    delay = 0.0
                if self._stop_evt.wait(delay):
                    reason = "stop"
                    break
        finally:
            self._finalize(reason)

    def _capture_one(self) -> None:
        import numpy as np

        oak = self._oak
        getter = getattr(oak, "get_latest_depth_frame_with_ts", None)
        if callable(getter):
            frame, depth_ts = getter()
        else:
            frame = oak.get_latest_depth_frame()
            depth_ts = None
            reading = getattr(oak, "get_depth_reading", None)
            if callable(reading):
                _d, age, _s = reading()
                if age is not None and math.isfinite(age):
                    depth_ts = self._clock() - float(age)
        if frame is None:
            return
        if depth_ts is not None and depth_ts == self._last_depth_ts:
            return   # no new depth frame since the last tick
        self._last_depth_ts = depth_ts
        now = self._clock()

        depth = np.array(frame, dtype=np.uint16, copy=True)
        h, w = depth.shape[:2]
        if self._intrinsics is None:
            try:
                self._intrinsics = [float(v) for v in oak.get_intrinsics(w, h)]
            except Exception:
                self._intrinsics = None
            self._depth_shape = [int(h), int(w)]

        arrays: dict = {"depth": depth}
        rgb_ts = None
        rgb_fn = getattr(oak, "get_latest_rgb_frame", None)
        if callable(rgb_fn):
            rgb, rgb_ts = rgb_fn()
            if rgb is not None and self._jpeg_q > 0:
                try:
                    import cv2
                    ok, buf = cv2.imencode(".jpg", rgb, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_q])
                    if ok:
                        arrays["rgb_jpeg"] = np.asarray(buf, dtype=np.uint8).reshape(-1)
                except Exception:
                    pass
        conf_ts = None
        conf_fn = getattr(oak, "get_latest_confidence_frame", None)
        if callable(conf_fn):
            conf, conf_ts = conf_fn()
            if conf is not None:
                arrays["confidence"] = np.asarray(conf, dtype=np.uint8)

        corridor_m = None
        md_fn = getattr(oak, "get_min_distance", None)
        if callable(md_fn):
            try:
                corridor_m = _num(md_fn()[0], 3)
            except Exception:
                corridor_m = None

        seq = self._frames
        rec = {
            "seq": seq,
            "ts": _num(now, 4),
            "t_rel_s": _num(now - self._start_mono, 3),
            "wall": _num(self._wall(), 3),
            "depth_ts": _num(depth_ts, 4),
            "rgb_ts": _num(rgb_ts, 4) if "rgb_jpeg" in arrays else None,
            "conf_ts": _num(conf_ts, 4) if "confidence" in arrays else None,
            "corridor_m": corridor_m,
            "imu": self._imu_block(),
            "vesc": self._vesc_block(),
            "rc": self._rc_block(),
        }
        rec.update(self._mode_block())
        line = json.dumps(rec, separators=(",", ":")) + "\n"

        npz_path = self._dir / "frames" / f"{seq:04d}.npz"
        np.savez_compressed(npz_path, **arrays)
        size = npz_path.stat().st_size
        self._jsonl.write(line)
        self._jsonl.flush()
        with self._lock:
            self._frames = seq + 1
            self._bytes += size + len(line)

    def _imu_block(self) -> dict:
        out = {"heading_deg": None, "pitch_deg": None, "roll_deg": None, "yaw_rate_dps": None}
        fn = getattr(self._ctrl, "get_imu_status", None) if self._ctrl is not None else None
        if callable(fn):
            try:
                st = fn() or {}
                for k in out:
                    out[k] = _num(st.get(k), 3)
            except Exception:
                pass
        # Raw accelerometer (camera frame) for the replay's gravity pose latch.
        imu_fn = getattr(self._oak, "get_imu_data", None)
        if callable(imu_fn):
            try:
                s, age = imu_fn()
                out["accel_mss"] = [_num(s.ax_mss, 4), _num(s.ay_mss, 4), _num(s.az_mss, 4)]
                out["stationary"] = bool(getattr(s, "stationary", False))
                out["imu_age_s"] = _num(age, 3)
            except Exception:
                pass
        return out

    def _vesc_block(self) -> dict:
        out = {"left_rpm": None, "right_rpm": None, "speed_mps": None,
               "left_mps": None, "right_mps": None, "l_motor_a": None, "r_motor_a": None}
        fn = getattr(self._ctrl, "get_vesc_telemetry", None) if self._ctrl is not None else None
        if callable(fn):
            try:
                v = fn() or {}
                out["left_rpm"] = _num(v.get("left_rpm"), 1)
                out["right_rpm"] = _num(v.get("right_rpm"), 1)
                out["speed_mps"] = _num(v.get("actual_speed_mps"), 4)
                out["l_motor_a"] = _num(v.get("left_current_a"), 2)
                out["r_motor_a"] = _num(v.get("right_current_a"), 2)
                conv = self._wheel_mps or (lambda e: None)
                out["left_mps"] = conv(out["left_rpm"])
                out["right_mps"] = conv(out["right_rpm"])
            except Exception:
                pass
        return out

    def _rc_block(self) -> dict:
        out = {f"ch{i}": None for i in range(1, 6)}
        fn = getattr(self._ctrl, "get_last_rc_us", None) if self._ctrl is not None else None
        if callable(fn):
            try:
                rc = fn()
                if rc:
                    for i, v in enumerate(list(rc)[:5]):
                        out[f"ch{i + 1}"] = int(v) if v is not None else None
            except Exception:
                pass
        return out

    def _mode_block(self) -> dict:
        out = {"armed": None, "mode": None, "gate_pass": None}
        fn = getattr(self._ctrl, "get_gate_pass_status", None) if self._ctrl is not None else None
        if callable(fn):
            try:
                st = fn() or {}
                out["armed"] = st.get("armed")
                out["mode"] = st.get("mode")
                state = st.get("state")
                if state not in (None, "IDLE"):
                    out["gate_pass"] = _json_safe(st)
            except Exception:
                pass
        if out["armed"] is not None and not isinstance(out["armed"], bool):
            out["armed"] = None
        if out["mode"] is not None and not isinstance(out["mode"], str):
            out["mode"] = None
        return out

    def _finalize(self, reason: str) -> None:
        try:
            if self._jsonl is not None:
                self._jsonl.close()
        except Exception:
            pass
        self._set_rgb_wanted(False)
        with self._lock:
            self._stop_reason = reason
            self._stop_wall = self._wall()
            self._write_meta(final=True)
            self._last_summary = {
                "session_id": self._session_id,
                "label": self._label,
                "frames": self._frames,
                "duration_s": round(self._stop_wall - self._start_wall, 1),
                "size_mb": round(self._bytes / 1e6, 1),
                "stop_reason": reason,
                "dir": str(self._dir),
            }
            self._finalized = True
            self._sessions_cache = None
        logger.info("Gate recorder: %s stopped (%s), %d frames, %.1f MB",
                    self._session_id, reason, self._frames, self._bytes / 1e6)

    def _write_meta(self, final: bool) -> None:
        """meta.json (caller holds the lock). Written at start and at stop."""
        def iso(t):
            return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}"
        stop_wall = getattr(self, "_stop_wall", None) if final else None
        meta = {
            "session_id": self._session_id,
            "label": self._label,
            "start_iso": iso(self._start_wall),
            "stop_iso": iso(stop_wall) if stop_wall is not None else None,
            "duration_s": round(stop_wall - self._start_wall, 2) if stop_wall is not None else None,
            "frames": self._frames,
            "bytes": self._bytes,
            "intrinsics": self._intrinsics,
            "depth_shape": self._depth_shape,
            "target_hz": self.target_hz,
            "max_duration_s": self._max_s,
            "stop_reason": self._stop_reason if final else None,
            "git_sha": self._git_sha,
        }
        tmp = self._dir / "meta.json.tmp"
        try:
            tmp.write_text(json.dumps(meta, indent=2), encoding="utf-8")
            os.replace(tmp, self._dir / "meta.json")
        except Exception as e:
            self._last_error = f"meta.json write failed: {e}"
            logger.exception("Gate recorder: meta.json write failed")


AUTO_LABEL = "auto_gate_pass"
AUTO_TAIL_S = 5.0
AUTO_POLL_HZ = 5.0


class GatePassAutoRecorder:
    """Records every gate pass with a ``GatePassRecorder``, hands off.

    Starts a recording (label ``auto_gate_pass``) when the gate-pass status
    leaves IDLE (a start warming up, WATCH or ALREADY OPEN) and stops it
    ``tail_s`` after the pass is back to IDLE (COMPLETE / ABORTED included).
    A pass that starts again inside the tail keeps the same recording.

    Read-only: it calls ``status_fn`` (``Controller.get_gate_pass_status``)
    and the recorder's start / stop / status, nothing else; no motor, mode,
    arm or safety call. Its own daemon thread at ``poll_hz``, so the
    recorder's disk check, git lookup and stop join never touch the control
    loop. A manual recording already running is left alone (no start, no
    stop). The recorder's low-disk guard refuses a start; that is logged
    once per pass and the pass runs unrecorded.
    """

    def __init__(
        self,
        recorder: GatePassRecorder,
        status_fn: Callable[[], Optional[dict]],
        *,
        label: str = AUTO_LABEL,
        tail_s: float = AUTO_TAIL_S,
        max_duration_s: float = MAX_DURATION_LIMIT_S,
        poll_hz: float = AUTO_POLL_HZ,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._rec = recorder
        self._status_fn = status_fn
        self._label = label
        self._tail_s = float(tail_s)
        self._max_s = float(max_duration_s)
        self._period = 1.0 / max(0.5, float(poll_hz))
        self._clock = clock
        self._owned_session: Optional[str] = None
        self._idle_since: Optional[float] = None
        self._was_active = False
        self._start_failed = False
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()
        self.last_error: Optional[str] = None

    @staticmethod
    def pass_active(status: Optional[dict]) -> bool:
        if not isinstance(status, dict):
            return False
        state = status.get("state")
        return bool(status.get("warming")) or state not in (None, "IDLE")

    @property
    def owned_session(self) -> Optional[str]:
        return self._owned_session

    def _recording(self) -> bool:
        try:
            return bool(self._rec.get_status().get("recording"))
        except Exception:
            return False

    def tick(self) -> None:
        """One poll. Never raises."""
        try:
            status = self._status_fn()
        except Exception:
            status = None
        active = self.pass_active(status)
        now = self._clock()
        if self._owned_session is not None and not self._recording():
            # Ended on its own (max duration) or stopped elsewhere.
            self._owned_session = None
            self._idle_since = None
        if active:
            self._idle_since = None
            if not self._was_active:
                self._start_failed = False
            if self._owned_session is None and not self._start_failed and not self._was_active:
                if self._recording():
                    logger.info("Gate auto-record: a manual recording is running; not starting")
                else:
                    ok, msg = self._rec.start(self._label, self._max_s)
                    if ok:
                        self._owned_session = msg
                        logger.info("Gate auto-record: started %s", msg)
                    else:
                        self._start_failed = True
                        self.last_error = msg
                        logger.warning("Gate auto-record: not recording this pass (%s)", msg)
        elif self._owned_session is not None:
            if self._idle_since is None:
                self._idle_since = now
            elif now - self._idle_since >= self._tail_s:
                session = self._owned_session
                self._owned_session = None
                self._idle_since = None
                try:
                    self._rec.stop()
                except Exception as e:
                    self.last_error = f"stop failed: {e}"
                    logger.exception("Gate auto-record: stop failed")
                logger.info("Gate auto-record: stopped %s", session)
        self._was_active = active

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt = threading.Event()
        self._thread = threading.Thread(target=self._run, name="gate-auto-record", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop_evt.set()
        t = self._thread
        if t is not None:
            t.join(timeout=timeout)

    def _run(self) -> None:
        while not self._stop_evt.wait(self._period):
            self.tick()
