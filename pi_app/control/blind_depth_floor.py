"""Blind-depth floor: the autonomous modes stop when the depth corridor cannot see.

Pure logic, no hardware. Design and data: docs/blind_depth_floor.md.

The finding (2026-12-17 17:19:34-36, arm_20261217_171841.log): driving
through a gate at dusk, the corridor had almost no valid depth for about
2 s (corridor_valid_pct 0.0-2.1, support 0-1,500 px) while the stream ran
at 15 fps. The corridor REJECTS a reading with too little valid depth
(OakDepthReader: corridor_valid_pct < min_valid_pct, or fewer valid pixels
than the support floor) and then publishes the distance as inf, "clear".
So the obstacle layer drove on "no valid depth" as if nothing were there.

The rule (Kevin, 2026-12-17: autonomous modes only; MANUAL unchanged):

* A depth poll is BLIND when the corridor rejected its reading (the
  corridor's own floor, not a new number), or when the quality sample is
  older than ``stale_s`` (unknown is never clear).
* ENGAGE, on a blind sample, when the corridor has been blind for
  ``engage_s``. A measured
  stretch shorter than ``gap_s`` does not restart the count, so a reading
  that flickers between blind and measured still engages; a measured
  stretch of ``gap_s`` or more does restart it. A blink of one or two
  frames (67-133 ms at 15 fps) never engages.
* RELEASE when every sample for ``release_s`` is measured AND has at least
  ``release_valid_pct`` valid corridor pixels (hysteresis in level and in
  time). Any blind or thin sample restarts the release count.

The caller caps the forward obstacle scale at ``autonomous_scale`` (0.0)
while engaged, in the autonomous modes only. The release then ramps
through the slew limiter like every other stop release.

``update`` is fed every control tick, in every mode, so the state is
already known when an autonomous mode starts: a robot that has been blind
for ``engage_s`` in MANUAL is stopped on its first autonomous tick.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class CorridorQuality:
    """One depth poll's corridor quality, as the controller receives it.

    ``rejected``: the corridor reading was rejected for too little valid
    depth (OakDepthReader publishes it as clear). ``valid_pct`` /
    ``support_px``: the corridor's valid share and valid pixel count of that
    poll (after the person mask, as the corridor uses them). ``age_s``: age
    of the poll when read.
    """

    rejected: bool
    valid_pct: float
    support_px: int
    age_s: float


# A quality read that failed: counts as blind (fail closed).
FAIL_CLOSED_QUALITY = CorridorQuality(rejected=True, valid_pct=0.0, support_px=0, age_s=float("inf"))


@dataclass(frozen=True)
class BlindDepthState:
    engaged: bool
    blind: bool                 # this sample is blind
    blind_s: float              # how long the current blind count has run (0.0 if none)
    release_s: float            # how long the release condition has held (0.0 if none)
    event: Optional[str]        # "engaged" / "released" on the tick it happens, else None
    engaged_s: float            # time since engagement (0.0 if not engaged)

    def as_dict(self) -> dict:
        return {
            "engaged": self.engaged,
            "blind": self.blind,
            "blind_s": round(self.blind_s, 2),
            "release_s": round(self.release_s, 2),
            "engaged_s": round(self.engaged_s, 2),
            "event": self.event,
        }


_IDLE = BlindDepthState(False, False, 0.0, 0.0, None, 0.0)
# Time comparisons tolerate float rounding (3 polls at 15 Hz = 0.19999... s).
_EPS = 1e-6


def _num(x, default: float) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return default if math.isnan(v) else v


class BlindDepthFloor:
    def __init__(
        self,
        enabled: bool = True,
        engage_s: float = 0.5,
        gap_s: float = 0.2,
        release_valid_pct: float = 10.0,
        release_s: float = 0.5,
        stale_s: float = 0.5,
    ) -> None:
        if engage_s <= 0.0 or gap_s < 0.0 or release_s <= 0.0 or stale_s <= 0.0:
            raise ValueError("blind depth floor times must be positive")
        self._enabled = bool(enabled)
        self._engage_s = float(engage_s)
        self._gap_s = float(gap_s)
        self._release_pct = float(release_valid_pct)
        self._release_s = float(release_s)
        self._stale_s = float(stale_s)
        self.reset()

    @property
    def enabled(self) -> bool:
        return self._enabled

    def reset(self) -> None:
        self._engaged = False
        self._engaged_since: Optional[float] = None
        self._blind_since: Optional[float] = None
        self._measured_since: Optional[float] = None
        self._release_since: Optional[float] = None
        self._last: BlindDepthState = _IDLE

    @property
    def state(self) -> BlindDepthState:
        return self._last

    def _is_blind(self, q: CorridorQuality) -> bool:
        if q.rejected is not False:          # anything but an explicit False is blind
            return True
        age = _num(q.age_s, float("inf"))
        return not (0.0 <= age <= self._stale_s)

    def update(self, now: float, quality: Optional[CorridorQuality]) -> BlindDepthState:
        """Advance one tick. ``quality`` None = no quality source: inactive.

        None is what a caller without a depth reader passes (as for the
        detections floor with no freshness getter). A reader whose quality
        read FAILED must pass FAIL_CLOSED_QUALITY instead.
        """
        if not self._enabled or quality is None:
            self.reset()
            return self._last
        try:
            blind = self._is_blind(quality)
            valid_pct = _num(quality.valid_pct, 0.0)
        except Exception:  # noqa: BLE001 - a malformed sample is blind
            blind, valid_pct = True, 0.0

        # Blind count with a gap tolerance: a measured stretch shorter than
        # gap_s does not restart it.
        if blind:
            self._measured_since = None
            if self._blind_since is None:
                self._blind_since = now
        else:
            if self._measured_since is None:
                self._measured_since = now
            if self._blind_since is not None and (now - self._measured_since) + _EPS >= self._gap_s:
                self._blind_since = None

        event = None
        if not self._engaged:
            # Engage on a blind sample only: never while the depth is measured.
            if blind and self._blind_since is not None and (now - self._blind_since) + _EPS >= self._engage_s:
                self._engaged = True
                self._engaged_since = now
                self._release_since = None
                event = "engaged"
        else:
            if (not blind) and valid_pct >= self._release_pct:
                if self._release_since is None:
                    self._release_since = now
                if (now - self._release_since) + _EPS >= self._release_s:
                    self._engaged = False
                    self._engaged_since = None
                    self._release_since = None
                    self._blind_since = None
                    event = "released"
            else:
                self._release_since = None

        self._last = BlindDepthState(
            engaged=self._engaged,
            blind=blind,
            blind_s=(now - self._blind_since) if self._blind_since is not None else 0.0,
            release_s=(now - self._release_since) if self._release_since is not None else 0.0,
            event=event,
            engaged_s=(now - self._engaged_since) if self._engaged_since is not None else 0.0,
        )
        return self._last
