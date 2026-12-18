"""Motors at neutral while the camera pipeline starts (2026-12-15, 2026-12-17).

depthai's ``Pipeline.start()`` keeps the Python lock for about 0.8 s. The
control loop stands still all that time, so the motors keep the last command:
a released stick, the arm switch and the e-stop do nothing (measured while
armed, 2026-12-15 17:12:54). No call in depthai 3.6.1 starts the pipeline
with the lock released and is usable (``Pipeline.run()`` then spins without a
pause for the whole session).

So the camera thread asks first. ``begin()`` returns once the control loop
has sent neutral and the wheels stand still, or after a bound. The camera
thread then runs the start and calls ``end()``.

``end()`` does not give control back by itself. It runs in the camera thread
right after the freeze, before the control loop's next tick, so that tick
would see a slew state pinned before the freeze and a 0.8 s time step: a
held stick passed in one step (stand test 2026-12-17 16:39:34, 126 -> 139
under the 10 % floor; a held reverse or pivot is not under that floor).
After ``end()`` the hold stays ``active()`` until the control loop has sent
neutral on a tick that started after ``end()`` (``note_sent``). That tick
pins the slew at its own time, so the next tick ramps from neutral with a
normal time step. The pending release ends by itself ``release_max_s``
after ``end()`` too, so a control loop that never reports a neutral send
cannot keep the robot stopped. An ``end()`` after ``max_hold_s`` starts no
release (the robot may be driving again); it only clears the hold. The controller's slew limiter also bounds
the time step of any acceleration (``SLEW_ACCEL_MAX_DT_S``).

The hold only ever commands neutral, in every mode. Without ``end()`` it ends
by itself after ``max_hold_s``, so a camera thread that dies cannot hold the
robot.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Optional


class CameraStartHold:
    def __init__(self, max_hold_s: float = 4.0, settle_s: float = 0.4,
                 still_mps: float = 0.05, release_max_s: float = 0.5,
                 now_fn: Callable[[], float] = time.monotonic) -> None:
        self._max_hold_s = float(max_hold_s)
        self._settle_s = float(settle_s)
        self._still_mps = float(still_mps)
        # Bound of the pending release after end(). The release needs one
        # control tick (about 33 ms; 40 ms ticks are routine), so 0.5 s is
        # about 15 ticks of margin for a loop catching up after the freeze,
        # and still a short stop if the loop never reports a neutral send.
        self._release_max_s = float(release_max_s)
        self._now = now_fn
        self._lock = threading.Lock()
        self._since: Optional[float] = None
        # Time of end() while the release waits for a neutral tick; None
        # while begin()'s hold runs or when no hold is active.
        self._ended_at: Optional[float] = None
        self._neutral_since: Optional[float] = None
        self._still = threading.Event()

    def begin(self, timeout_s: float = 1.0) -> bool:
        """Camera thread: True once the motors are at neutral and the robot
        stands still; False when the control loop did not confirm in time.
        A release still pending from an earlier end() becomes this hold."""
        with self._lock:
            self._still.clear()
            self._neutral_since = None
            self._ended_at = None
            self._since = self._now()
        return self._still.wait(timeout=float(timeout_s))

    def end(self) -> None:
        """Camera thread: the start has returned (or failed). The control
        loop gives control back on its next neutral tick (``note_sent``),
        also after a ``begin()`` that timed out: the loop may have been
        frozen. No-op without a hold, or when a release is already pending.
        A hold that already ran out (``max_hold_s``) is only cleared: the
        robot may be driving again, and a stop now is not needed (the slew
        limiter bounds the first tick after a freeze)."""
        with self._lock:
            if self._since is None or self._ended_at is not None:
                return
            now = self._now()
            if (now - self._since) >= self._max_hold_s:
                self._clear()
                return
            self._ended_at = now

    def _clear(self) -> None:
        """Lock held: no hold, no pending release."""
        self._since = None
        self._ended_at = None
        self._neutral_since = None

    def active(self, now_s: float) -> bool:
        """Control loop: command neutral on this tick. Read-only: any number
        of calls per tick give the same answer."""
        with self._lock:
            if self._since is None:
                return False
            if self._ended_at is not None:
                return (now_s - self._ended_at) < self._release_max_s
            return (now_s - self._since) < self._max_hold_s

    def note_sent(self, now_s: float, neutral: bool, speed_mps: Optional[float]) -> None:
        """Control loop, after the motor command (once per tick; ``now_s``
        is the tick's start time).

        While ``begin()`` waits: confirm once neutral was sent and the
        wheels stand still, or ``settle_s`` after the first neutral command
        (no speed, or a slope).

        After ``end()``: release once neutral was sent on a tick that
        started after ``end()``. A tick that started before it (the one the
        freeze interrupted) does not count. A release past
        ``release_max_s`` (``active()`` is False already) is cleared on any
        call, so nothing is left behind.
        """
        with self._lock:
            if self._since is None:
                return
            if self._ended_at is not None:
                if (now_s - self._ended_at) >= self._release_max_s:
                    self._clear()
                elif neutral and now_s > self._ended_at:
                    self._clear()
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
