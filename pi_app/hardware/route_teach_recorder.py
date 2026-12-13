"""Thread-safe JSONL teach-drive recorder for Replay Route Phase 1.

Kevin drives the route by hand and taps markers on the phone. This writes the
flat log ``tools/build_route.py`` compiles into a route_v2 file:

    {"ts": 1.0, "lat": 30.1, "lon": -95.2, "fix": 4, "heading_deg": 90.0,
     "speed_mps": 0.4, "odom_dist_m": 12.0}
    {"ts": 12.5, "marker": "GATE_STAGE", "gate_kind": "farm", "label": "red_gate",
     "lat": 30.1, "lon": -95.2, "fix": 4, "heading_deg": 88.5, "odom_dist_m": 40.0}

Samples are throttled to about 1 Hz (``min_interval_s``). Marker lines are
written immediately. Nothing here touches motors, mode, or the arm state.
"""

from __future__ import annotations

import json
import math
import os
import re
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

# Must match tools/build_route.py VALID_MARKERS. Duplicated so this module
# does not import the compiler (and so a typo here fails the unit test).
MARKERS = frozenset({
    "START",
    "DOOR_CLEAR",
    "GATE_STAGE",
    "GATE_CLEAR",
    "BRIDGE_START",
    "BRIDGE_END",
    "BARN_STAGE",
    "STOP",
})

# route_schema.GATE_KINDS. Same reason: keep the recorder import-light.
GATE_TYPES = frozenset({"farm", "wire", "man"})

SAMPLE_KEYS = ("ts", "lat", "lon", "fix", "heading_deg", "speed_mps", "odom_dist_m")
_NAME_RE = re.compile(r"[^A-Za-z0-9_-]+")
_FILE_RE = re.compile(r"^\d{8}_\d{6}_[A-Za-z0-9_-]+\.jsonl$")
RECENT_MARKERS = 30


def safe_name(name: Any, default: str = "route") -> str:
    """Filesystem-safe stem. Empty or non-text falls back to ``default``."""
    if name is None:
        return default
    if not isinstance(name, str):
        raise ValueError("name must be a string")
    cleaned = _NAME_RE.sub("_", name.strip()).strip("_-")
    return (cleaned[:48] or default)


def _opt_float(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def _opt_fix(value: Any) -> int:
    if value is None or isinstance(value, bool):
        return 0
    try:
        return int(value)
    except (TypeError, ValueError):
        return 0


def normalize_sample(sample: Any, now: float) -> dict[str, Any]:
    """Flat teach fields ``build_route.parse_teach_jsonl`` reads, plus odom."""
    src = sample if isinstance(sample, dict) else {}
    gps = src.get("gps") if isinstance(src.get("gps"), dict) else {}
    imu = src.get("imu") if isinstance(src.get("imu"), dict) else {}
    vesc = src.get("vesc") if isinstance(src.get("vesc"), dict) else {}
    ts = _opt_float(src.get("ts"))
    if ts is None:
        ts = _opt_float(src.get("timestamp"))
    if ts is None:
        ts = float(now)
    if "lat" in src:
        lat = src.get("lat")
    else:
        lat = gps.get("lat")
    if "lon" in src:
        lon = src.get("lon")
    else:
        lon = gps.get("lon")
    if "fix" in src:
        fix_raw = src.get("fix")
    elif "fix_quality" in src:
        fix_raw = src.get("fix_quality")
    else:
        fix_raw = gps.get("fix_quality", gps.get("fix"))
    if "heading_deg" in src:
        heading = src.get("heading_deg")
    else:
        heading = imu.get("heading_deg")
    if "speed_mps" in src:
        speed = src.get("speed_mps")
    else:
        speed = vesc.get("actual_speed_mps", vesc.get("speed_mps"))
    return {
        "ts": ts,
        "lat": _opt_float(lat),
        "lon": _opt_float(lon),
        "fix": _opt_fix(fix_raw),
        "heading_deg": _opt_float(heading),
        "speed_mps": _opt_float(speed),
        "odom_dist_m": _opt_float(src.get("odom_dist_m")),
    }


class RouteTeachRecorder:
    """One open JSONL file per teach drive. All public methods are thread-safe."""

    MARKERS = MARKERS

    def __init__(
        self,
        out_dir: "str | Path" = "data/teach_routes",
        min_interval_s: float = 1.0,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self.out_dir = Path(out_dir)
        try:
            interval = float(min_interval_s)
        except (TypeError, ValueError):
            interval = 1.0
        self.min_interval_s = interval if math.isfinite(interval) and interval >= 0.0 else 1.0
        self._clock = clock or time.time
        self._lock = threading.Lock()
        self._fh = None
        self._recording = False
        self._name: Optional[str] = None
        self._safe: Optional[str] = None
        self._path: Optional[Path] = None
        self._sample_count = 0
        self._marker_count = 0
        self._markers: list[dict[str, Any]] = []
        self._start_wall = 0.0
        self._last_sample_mono = None  # type: Optional[float]
        self._last_summary: Optional[dict[str, Any]] = None

    # ---------------------------------------------------------------- public

    def start(self, name: str = "route") -> dict[str, Any]:
        """Open ``<out_dir>/<YYYYMMDD_HHMMSS>_<safe_name>.jsonl`` and record.

        Raises ``ValueError`` if a drive is already open or ``name`` is not text.
        """
        stem = safe_name(name)
        with self._lock:
            if self._recording:
                raise ValueError("already recording")
            self.out_dir.mkdir(parents=True, exist_ok=True)
            wall = float(self._clock())
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(wall))
            filename = f"{stamp}_{stem}.jsonl"
            path = self.out_dir / filename
            n = 2
            while path.exists():
                filename = f"{stamp}_{stem}_{n}.jsonl"
                path = self.out_dir / filename
                n += 1
            fh = open(path, "a", encoding="utf-8")
            self._fh = fh
            self._recording = True
            self._name = name if isinstance(name, str) and name.strip() else stem
            self._safe = stem
            self._path = path
            self._sample_count = 0
            self._marker_count = 0
            self._markers = []
            self._start_wall = wall
            self._last_sample_mono = None
            self._last_summary = None
            status = self._status_locked()
        return status

    def record_sample(self, sample: dict) -> bool:
        """Append one telemetry line. False when idle or inside the throttle window."""
        if not isinstance(sample, dict):
            return False
        with self._lock:
            if not self._recording or self._fh is None:
                return False
            now = float(self._clock())
            last = self._last_sample_mono
            if last is not None and (now - last) < self.min_interval_s:
                return False
            rec = normalize_sample(sample, now)
            self._write_locked(rec)
            self._sample_count += 1
            self._last_sample_mono = now
            return True

    def add_marker(
        self,
        kind: str,
        gate_type: Optional[str] = None,
        label: str = "",
        sample: Optional[dict] = None,
    ) -> dict[str, Any]:
        """Validate ``kind`` and append a marker line immediately (no throttle).

        ``gate_type`` is stored as ``gate_kind`` so ``build_route`` reads it.
        Pose fields are copied from ``sample`` when one is passed.
        Raises ``ValueError`` for a bad kind, a bad gate type, or when idle.
        """
        if not isinstance(kind, str):
            raise ValueError(f"unknown marker {kind!r}; expected one of {sorted(MARKERS)}")
        marker = kind.strip().upper()
        if marker not in MARKERS:
            raise ValueError(f"unknown marker {kind!r}; expected one of {sorted(MARKERS)}")
        gate_kind: Optional[str] = None
        if gate_type is not None and not (isinstance(gate_type, str) and not gate_type.strip()):
            if not isinstance(gate_type, str):
                raise ValueError("gate_type must be farm, wire, or man")
            gate_kind = gate_type.strip().lower()
            if gate_kind not in GATE_TYPES:
                raise ValueError(f"unknown gate_type {gate_type!r}; expected one of {sorted(GATE_TYPES)}")
        if label is None:
            label = ""
        if not isinstance(label, str):
            raise ValueError("label must be a string")
        with self._lock:
            if not self._recording or self._fh is None:
                raise ValueError("not recording")
            now = float(self._clock())
            pose = normalize_sample(sample, now) if isinstance(sample, dict) else None
            rec: dict[str, Any] = {
                "ts": pose["ts"] if pose is not None else now,
                "marker": marker,
                "label": label.strip(),
            }
            if gate_kind is not None:
                rec["gate_kind"] = gate_kind
            if pose is not None:
                rec["lat"] = pose["lat"]
                rec["lon"] = pose["lon"]
                rec["fix"] = pose["fix"]
                rec["heading_deg"] = pose["heading_deg"]
                rec["odom_dist_m"] = pose["odom_dist_m"]
            self._write_locked(rec)
            self._marker_count += 1
            self._markers.append(dict(rec))
            if len(self._markers) > RECENT_MARKERS:
                self._markers = self._markers[-RECENT_MARKERS:]
            return dict(rec)

    def stop(self) -> dict[str, Any]:
        """Flush and close the log. Raises ``ValueError`` when nothing is open."""
        with self._lock:
            if not self._recording or self._fh is None:
                raise ValueError("not recording")
            summary = self._close_locked()
        return summary

    def status(self) -> dict[str, Any]:
        with self._lock:
            return self._status_locked()

    def list_recordings(self) -> list[dict[str, Any]]:
        """Newest JSONL logs in ``out_dir`` (the open file included)."""
        with self._lock:
            if self._fh is not None:
                try:
                    self._fh.flush()
                except Exception:
                    pass
            active = self._path if self._recording else None
            active_counts = (self._sample_count, self._marker_count) if self._recording else None
        try:
            files = [p for p in self.out_dir.iterdir() if p.is_file() and _FILE_RE.fullmatch(p.name)]
        except FileNotFoundError:
            return []
        files.sort(key=lambda p: p.name, reverse=True)
        out: list[dict[str, Any]] = []
        for path in files:
            if active is not None and path == active and active_counts is not None:
                samples, markers = active_counts
                duration = None
            else:
                samples, markers, duration = _scan_log(path)
            try:
                size = path.stat().st_size
            except OSError:
                size = 0
            out.append({
                "path": str(path),
                "filename": path.name,
                "sample_count": samples,
                "marker_count": markers,
                "duration_s": duration,
                "size_bytes": size,
                "active": active is not None and path == active,
            })
        return out

    # ---------------------------------------------------------------- internals

    def _write_locked(self, rec: dict[str, Any]) -> None:
        line = json.dumps(rec, separators=(",", ":"), allow_nan=False) + "\n"
        try:
            self._fh.write(line)
            self._fh.flush()
        except OSError:
            # Drop the handle before re-raising. A failed write must not
            # leave the recorder stuck in "recording" with a dead file.
            fh = self._fh
            self._fh = None
            self._recording = False
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass
            raise

    def _close_locked(self) -> dict[str, Any]:
        fh = self._fh
        try:
            if fh is not None:
                fh.flush()
                try:
                    os.fsync(fh.fileno())
                except OSError:
                    pass
        finally:
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass
            self._fh = None
            self._recording = False
        wall = float(self._clock())
        summary = {
            "path": str(self._path) if self._path is not None else None,
            "name": self._name,
            "sample_count": self._sample_count,
            "marker_count": self._marker_count,
            "duration_s": round(max(0.0, wall - self._start_wall), 3),
            "markers": [dict(m) for m in self._markers],
        }
        self._recording = False
        self._last_summary = summary
        return dict(summary)

    def _status_locked(self) -> dict[str, Any]:
        elapsed = 0.0
        if self._recording:
            elapsed = max(0.0, float(self._clock()) - self._start_wall)
        return {
            "recording": self._recording,
            "name": self._name if self._recording else None,
            "path": str(self._path) if self._recording and self._path is not None else None,
            "sample_count": self._sample_count if self._recording else 0,
            "marker_count": self._marker_count if self._recording else 0,
            "elapsed_s": round(elapsed, 3),
            "duration_s": round(elapsed, 3),
            "min_interval_s": self.min_interval_s,
            "markers": [dict(m) for m in reversed(self._markers[-RECENT_MARKERS:])],
            "last_summary": dict(self._last_summary) if self._last_summary else None,
        }


def _scan_log(path: Path) -> tuple[int, int, Optional[float]]:
    samples = 0
    markers = 0
    first_ts: Optional[float] = None
    last_ts: Optional[float] = None
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return 0, 0, None
    for line in text.splitlines():
        s = line.strip()
        if not s:
            continue
        try:
            obj = json.loads(s)
        except json.JSONDecodeError:
            continue
        if not isinstance(obj, dict):
            continue
        ts = _opt_float(obj.get("ts"))
        if ts is not None:
            if first_ts is None:
                first_ts = ts
            last_ts = ts
        if obj.get("marker"):
            markers += 1
        else:
            samples += 1
    duration = None
    if first_ts is not None and last_ts is not None:
        duration = round(max(0.0, last_ts - first_ts), 3)
    return samples, markers, duration
