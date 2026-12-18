"""Blind-depth floor: the autonomous modes slow to a crawl when the depth
corridor cannot see.

Pure logic, no hardware. Design and data: docs/blind_depth_floor.md.

The finding (2026-12-17 17:19:34-36, arm_20261217_171841.log): driving
through a gate at dusk, the corridor had almost no valid depth for about
2 s (corridor_valid_pct 0.0-2.1, support 0-1,500 px) while the stream ran
at 15 fps. The corridor REJECTS a reading with too little valid depth
(OakDepthReader: corridor_valid_pct < min_valid_pct, or fewer valid pixels
than the support floor) and then publishes the distance as inf, "clear".
So the obstacle layer drove on "no valid depth" as if nothing were there.

The rule (Kevin, 2026-12-17: autonomous modes only, MANUAL unchanged; the
action is a crawl, not a stop: "Slow to a crawl"):

* Each depth poll is BLIND, MEASURED or THIN:
  - BLIND: the corridor rejected its reading (its own floor, not a new
    number) and the followed person does not explain it (below), or the
    quality sample is older than ``stale_s``, or the read failed. Unknown
    is never clear.
  - Followed person: the reader masks person boxes out of the corridor and
    the masked pixels count as invalid, so a close person alone can push a
    good corridor under the floor. ``masked_px`` is the number of corridor
    pixels that had VALID depth before the mask and were zeroed by it. The
    rest of the corridor is ``corridor_px - masked_px``; its valid share
    ``rest_pct = support_px / rest``. A rejected poll whose rest is at least
    ``occupied_min_valid_pct`` (the corridor's own 8 %) is OCCUPIED, not
    blind: the corridor apart from the person is as well measured as the
    corridor's own floor demands. Only pixels that HAD valid depth are taken
    out, so an area with no valid depth is never counted as seen. When the
    rest is empty (the person's valid pixels are the whole corridor) there
    is no unmeasured area: occupied; the person's own range (the stop tier
    sets the distance) and the 0.8 m stop govern.
  - MEASURED: accepted, or occupied, with an effective valid share (rest_pct
    when a person is masked, else valid_pct) at or above
    ``release_valid_pct`` (10 %). THIN: accepted or occupied below that.
* Leaky bucket (seconds): blind time adds, measured time subtracts at
  ``drain_rate``, thin time holds. The bucket is capped at ``engage_s``.
  ENGAGE on a blind sample when the bucket reaches ``engage_s`` (0.5 s).
  RELEASE when the bucket is back at 0 (0.5 s of measured depth from a
  full bucket). So a corridor that flickers between blind and measured
  engages when it is blind more of the time than measured (7 blind polls,
  4 measured, repeated: engages in the second cycle), a blink of one or two
  frames never engages, and the full bucket range is the hysteresis (no
  chatter at the threshold).

The caller caps the forward (common-mode) part of the command at the crawl
while engaged, in the autonomous modes only. The release then ramps
through the slew limiter like every other release.

``update`` is fed every control tick, in every mode, so the state is
already known when an autonomous mode starts: a robot that has been blind
for ``engage_s`` in MANUAL crawls from its first autonomous tick.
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
    of the poll when read. ``masked_px``: corridor pixels with valid depth
    that the person mask zeroed (0 = none masked or unknown).
    ``corridor_px``: the corridor's pixel count (0 = unknown; the person
    rule then cannot apply and a rejected poll is blind).
    """

    rejected: bool
    valid_pct: float
    support_px: int
    age_s: float
    masked_px: int = 0
    corridor_px: int = 0


# A quality read that failed: counts as blind (fail closed).
FAIL_CLOSED_QUALITY = CorridorQuality(rejected=True, valid_pct=0.0, support_px=0, age_s=float("inf"))

BLIND = "blind"
MEASURED = "measured"
THIN = "thin"


@dataclass(frozen=True)
class BlindDepthState:
    engaged: bool
    blind: bool                 # this sample is blind
    bucket_s: float             # blind-time bucket, 0 .. engage_s
    occupied: bool              # rejected, but explained by the masked person
    effective_pct: Optional[float]  # valid share the level tests used (None if blind by age/failure)
    event: Optional[str]        # "engaged" / "released" on the tick it happens, else None
    engaged_s: float            # time since engagement (0.0 if not engaged)

    def as_dict(self) -> dict:
        return {
            "engaged": self.engaged,
            "blind": self.blind,
            "bucket_s": round(self.bucket_s, 2),
            "occupied": self.occupied,
            "effective_pct": None if self.effective_pct is None else round(self.effective_pct, 1),
            "engaged_s": round(self.engaged_s, 2),
            "event": self.event,
        }


_IDLE = BlindDepthState(False, False, 0.0, False, None, None, 0.0)
# Time comparisons tolerate float rounding (15 Hz steps).
_EPS = 1e-6


def _num(x, default: float) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return default if math.isnan(v) else v


def classify(q: CorridorQuality, stale_s: float, occupied_min_valid_pct: float,
             release_valid_pct: float) -> tuple:
    """(kind, occupied, effective_pct) of one sample. Pure; raises on junk
    (the caller treats that as blind)."""
    if q.rejected is not True and q.rejected is not False:
        return BLIND, False, None
    age = _num(q.age_s, float("inf"))
    if not (0.0 <= age <= stale_s):
        return BLIND, False, None
    valid_pct = _num(q.valid_pct, float("nan"))
    if not math.isfinite(valid_pct):
        return BLIND, False, None
    masked = int(q.masked_px or 0)
    corridor = int(q.corridor_px or 0)
    support = int(q.support_px or 0)
    if masked < 0 or corridor < 0 or support < 0:
        return BLIND, False, None          # inconsistent counts: fail closed
    effective = valid_pct
    if masked > 0:
        # Invariant (the reader counts both on the same masked band, and a
        # zeroed pixel is inside the corridor): masked <= corridor and
        # support <= corridor - masked. Anything else is broken data: BLIND,
        # also for an accepted poll (no clamp that could make it "measured").
        if corridor <= 0 or masked > corridor or support > corridor - masked:
            return BLIND, False, None
        rest = corridor - masked
        # rest == 0 (then support == 0): every corridor pixel had valid
        # depth and was the person.
        effective = 100.0 if rest == 0 else 100.0 * support / rest
    occupied = False
    if q.rejected:
        if masked > 0 and effective + _EPS >= occupied_min_valid_pct:
            occupied = True
        else:
            return BLIND, False, effective
    kind = MEASURED if effective + _EPS >= release_valid_pct else THIN
    return kind, occupied, effective


class BlindDepthFloor:
    def __init__(
        self,
        enabled: bool = True,
        engage_s: float = 0.5,
        drain_rate: float = 1.0,
        release_valid_pct: float = 10.0,
        occupied_min_valid_pct: float = 8.0,
        stale_s: float = 0.5,
        max_dt_s: float = 0.5,
    ) -> None:
        if engage_s <= 0.0 or drain_rate <= 0.0 or stale_s <= 0.0 or max_dt_s <= 0.0:
            raise ValueError("blind depth floor times and rates must be positive")
        if release_valid_pct < occupied_min_valid_pct:
            raise ValueError("release level must not be under the occupied level")
        self._enabled = bool(enabled)
        self._engage_s = float(engage_s)
        self._drain = float(drain_rate)
        self._release_pct = float(release_valid_pct)
        self._occupied_pct = float(occupied_min_valid_pct)
        self._stale_s = float(stale_s)
        self._max_dt = float(max_dt_s)
        self.reset()

    @property
    def enabled(self) -> bool:
        return self._enabled

    def reset(self) -> None:
        self._engaged = False
        self._engaged_since: Optional[float] = None
        self._bucket = 0.0
        self._last_t: Optional[float] = None
        self._last_kind: Optional[str] = None
        self._last: BlindDepthState = _IDLE

    @property
    def state(self) -> BlindDepthState:
        return self._last

    def update(self, now: float, quality: Optional[CorridorQuality]) -> BlindDepthState:
        """Advance one tick. ``quality`` None = no quality source: inactive.

        None is what a caller without a depth reader passes (as for the
        detections floor with no freshness getter). A reader whose quality
        read FAILED must pass FAIL_CLOSED_QUALITY instead.

        The time since the previous tick is booked to the PREVIOUS sample's
        kind (that sample was what the robot had during that time), then this
        sample decides engage / release.
        """
        if not self._enabled or quality is None:
            self.reset()
            return self._last
        try:
            kind, occupied, eff = classify(quality, self._stale_s, self._occupied_pct,
                                           self._release_pct)
        except Exception:  # noqa: BLE001 - a malformed sample is blind
            kind, occupied, eff = BLIND, False, None

        if self._last_t is not None and self._last_kind is not None:
            dt = min(max(0.0, now - self._last_t), self._max_dt)
            if self._last_kind == BLIND:
                self._bucket = min(self._engage_s, self._bucket + dt)
            elif self._last_kind == MEASURED:
                self._bucket = max(0.0, self._bucket - self._drain * dt)
        self._last_t = now
        self._last_kind = kind

        event = None
        if not self._engaged:
            # Engage on a blind sample only: never while the depth is measured.
            if kind == BLIND and self._bucket + _EPS >= self._engage_s:
                self._engaged = True
                self._engaged_since = now
                event = "engaged"
        elif kind == MEASURED and self._bucket <= _EPS:
            self._engaged = False
            self._engaged_since = None
            self._bucket = 0.0
            event = "released"

        self._last = BlindDepthState(
            engaged=self._engaged,
            blind=(kind == BLIND),
            bucket_s=self._bucket,
            occupied=occupied,
            effective_pct=eff,
            event=event,
            engaged_s=(now - self._engaged_since) if self._engaged_since is not None else 0.0,
        )
        return self._last
