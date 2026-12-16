"""Motors at neutral while the camera pipeline starts (2026-12-15).

depthai's ``Pipeline.start()`` keeps the Python lock for about 0.8 s. The
control loop stands still all that time, so the motors keep the last command:
a released stick, the arm switch and the e-stop do nothing (measured while
armed, 2026-12-15 17:12:54). No call in depthai 3.6.1 starts the pipeline
with the lock released and is usable (``Pipeline.run()`` then spins without a
pause for the whole session).

So the camera thread asks first. ``begin()`` returns once the control loop
has sent neutral and the wheels stand still, or after a bound. ``end()``
gives control back, and the controller ramps from neutral (never a jump to a
held stick). It only ever commands neutral, in every mode. It ends by itself
after ``max_hold_s``, so a camera thread that dies cannot hold the robot.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Optional


class CameraStartHold:
    def __init__(self, max_hold_s: float = 4.0, settle_s: float = 0.4,
                 still_mps: float = 0.05, now_fn: Callable[[], float] = time.monotonic) -> None:
        self._max_hold_s = float(max_hold_s)
        self._settle_s = float(settle_s)
        self._still_mps = float(still_mps)
        self._now = now_fn
        self._lock = threading.Lock()
        self._since: Optional[float] = None
        self._neutral_since: Optional[float] = None
        self._still = threading.Event()

    def begin(self, timeout_s: float = 1.0) -> bool:
        """Camera thread: True once the motors are at neutral and the robot
        stands still; False when the control loop did not confirm in time."""
        with self._lock:
            self._still.clear()
            self._neutral_since = None
            self._since = self._now()
        return self._still.wait(timeout=float(timeout_s))

    def end(self) -> None:
        """Camera thread: the start has returned (or failed)."""
        with self._lock:
            self._since = None

    def active(self, now_s: float) -> bool:
        """Control loop: command neutral on this tick."""
        with self._lock:
            return self._since is not None and (now_s - self._since) < self._max_hold_s

    def note_sent(self, now_s: float, neutral: bool, speed_mps: Optional[float]) -> None:
        """Control loop, after the motor command: confirm once neutral was
        sent and the wheels stand still, or ``settle_s`` after the first
        neutral command (no speed, or a slope)."""
        with self._lock:
            if self._since is None:
                return
            if not neutral:
                self._neutral_since = None
                return
            if self._neutral_since is None:
                self._neutral_since = now_s
                return  # one full tick at neutral before any confirmation
            still = speed_mps is not None and abs(speed_mps) < self._still_mps
            if still or (now_s - self._neutral_since) >= self._settle_s:
                self._still.set()
