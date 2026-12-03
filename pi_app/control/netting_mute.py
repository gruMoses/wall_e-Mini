"""Operator-engaged corridor mute for mesh netting loaded on the robot.

2026-10-08: electric-fence mesh netting draped over the lens reads as a
solid wall at 0.40-0.50 m to the stereo camera (60 raw frames: 97-98
percent of the valid corridor pixels at 0.35-0.65 m; the drive log: 81 m
with the corridor at 0.40-0.50 m), so the MANUAL obstacle curve held Kevin
at 0.3-0.4 throttle. Depth alone cannot tell the mesh from a wall, and an
automatic "the wall moves with us" latch was rejected in review: a close
person YOLO misses, wheels slipping on grass in front of a real wall, or
anything the robot is pushing satisfies the same test, and a safety mute
must be one the hazard cannot satisfy.

So the mute is EXPLICIT and self-limiting (pure logic, no hardware):

* The operator taps the phone with the netting already on the lens:
  armed, MANUAL, and a dense near field in view (``near_field_present``
  with ``min_near_share``), or the tap is refused. There is no waiting
  state: a mute cannot arm itself on the next close surface.
* While engaged, MANUAL ignores the netting band only (since 2026-11-30:
  the pixels inside netting_mute_band_m; the open view beyond it still
  slows the robot, see ObstacleAvoidanceController), and only as long as
  the field holds (share hysteresis: ``hold_near_share``). The tap needs
  20 percent coverage since 2026-11-30 (was 85, when the whole corridor
  was muted). A finite corridor
  reading beyond ``max_distance_m`` ends the mute ON THAT TICK, so a fence
  that appears when the netting lifts is never ignored. Only a dropout (no
  reading, stale depth, or a share dip inside the band) gets a hold of
  ``absent_release_s`` before the drop.
* It also drops on any person or stop/slow-tier animal detection, on
  disarm, on leaving MANUAL, on ``timeout_s``, or on the operator's tap.
  After any drop a new tap is required: there is no resume.
* Thread safety: the web thread only queues a request; ``update()`` on the
  control thread is the single writer of the state (review 2026-10-08: a
  same-tick operator drop could otherwise leave ``active`` True with
  ``engaged`` False).
* The YOLO 0.8 m person/animal stop arrives on its own channel (distance
  0.0, forced upstream) and is never muted; a stale depth is never muted;
  FOLLOW_ME and WAYPOINT_NAV never use the mute (Kevin's safety principle:
  human input may carry a little extra risk, autonomy never).
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass


def near_field_present(
    distance_m: float | None,
    near_px: int | float | None,
    support_px: int | float | None,
    max_distance_m: float,
    min_near_share: float,
) -> bool:
    """True when the corridor reports a dense, close surface.

    ``distance_m`` is the published corridor distance (0.0 = the YOLO stop
    channel, never a near field; inf/None = clear or no reading).
    ``near_px`` / ``support_px`` are the corridor's valid pixels inside
    slow_distance_m and its valid pixels in total.
    """
    share = near_share(near_px, support_px)
    return _field_present(distance_m, share, max_distance_m, min_near_share)


def near_share(near_px, support_px) -> float | None:
    try:
        support = float(support_px or 0.0)
        near = float(near_px or 0.0)
    except (TypeError, ValueError):
        return None
    if support <= 0.0:
        return None
    return near / support


def _field_present(distance_m, share, max_distance_m: float, share_thr: float) -> bool:
    if distance_m is None or share is None:
        return False
    try:
        d = float(distance_m)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(d) or d <= 0.0 or d > float(max_distance_m):
        return False
    return float(share) >= float(share_thr)


def detection_drops_mute(all_detections, persons) -> bool:
    """Any person, or any detection in the stop or slow safety tier.

    Birds are the ``log`` tier on purpose: the flock is always in the yard.
    """
    if persons:
        return True
    for d in all_detections or ():
        if getattr(d, "safety_tier", "log") in ("stop", "slow"):
            return True
    return False


@dataclass(frozen=True)
class NettingMuteState:
    engaged: bool
    active: bool
    since_s: float | None
    drop_reason: str | None      # why it last dropped (sticky until re-engaged)
    refusal: str | None          # why the last tap was refused (sticky until a tap succeeds)
    event: str | None = None     # this tick: "active" | "dropped" | "refused"
    # 2026-11-30: the netting covers the lens (share >= full_cover_share,
    # held while >= full_cover_hold_share): no speed cap while muted. Below
    # that the mute caps MANUAL at netting_mute_partial_cap.
    full_cover: bool = False
    # While something watched just beyond the band has vanished from the
    # far reading (not yet confirmed as entering the band): the last range
    # it was seen at. The throttle law keeps slowing for it.
    hold_distance_m: float | None = None

    def as_dict(self) -> dict:
        return {
            "engaged": self.engaged,
            "active": self.active,
            "since_s": None if self.since_s is None else round(self.since_s, 1),
            "drop_reason": self.drop_reason,
            "refusal": self.refusal,
            "event": self.event,
            "full_cover": self.full_cover,
            "hold_distance_m": None if self.hold_distance_m is None else round(self.hold_distance_m, 2),
        }


class NettingMute:
    def __init__(
        self,
        enabled: bool = True,
        timeout_s: float = 900.0,
        absent_release_s: float = 0.5,
        max_distance_m: float = 0.55,
        min_near_share: float = 0.85,
        hold_near_share: float = 0.70,
        full_cover_share: float = 0.85,
        full_cover_hold_share: float = 0.70,
        band_watch_m: float = 0.90,
        band_entry_jump_m: float = 0.25,
        band_entry_confirm_s: float = 0.15,
        band_watch_memory_s: float = 1.0,
    ) -> None:
        self._enabled = bool(enabled)
        self._full_cover_share = float(full_cover_share)
        self._full_cover_hold_share = min(float(full_cover_hold_share), self._full_cover_share)
        self._band_watch_m = float(band_watch_m)
        self._band_entry_jump_m = max(0.0, float(band_entry_jump_m))
        self._band_entry_confirm_s = max(0.0, float(band_entry_confirm_s))
        self._band_watch_memory_s = max(0.0, float(band_watch_memory_s))
        self._timeout_s = max(0.0, float(timeout_s or 0.0))
        self._absent_release_s = max(0.0, float(absent_release_s or 0.0))
        self._max_distance_m = float(max_distance_m)
        self._min_near_share = float(min_near_share)
        self._hold_near_share = min(float(hold_near_share), self._min_near_share)
        self._lock = threading.Lock()
        self._pending: str | None = None     # "on" | "off", written by the web thread
        # State below is written ONLY by update() (control thread).
        self._engaged_since: float | None = None
        self._absent_since: float | None = None
        self._drop_reason: str | None = None
        self._refusal: str | None = None
        self._full_cover = False
        self._full_dip_since: float | None = None
        self._watch_m: float | None = None       # last far reading inside band_watch_m
        self._watch_ts: float | None = None
        self._entry_since: float | None = None   # watched object gone from the far reading

    def _reset_session(self) -> None:
        self._full_cover = False
        self._full_dip_since = None
        self._watch_m = None
        self._watch_ts = None
        self._entry_since = None

    @property
    def engaged(self) -> bool:
        return self._engaged_since is not None

    @property
    def active(self) -> bool:
        return self.engaged

    @property
    def max_distance_m(self) -> float:
        return self._max_distance_m

    def check_on(self, is_armed: bool, is_manual: bool, distance_m, share) -> tuple[bool, str]:
        """The tap's preconditions, read-only (also re-checked in update())."""
        if not self._enabled:
            return False, "netting mute disabled in config"
        if not is_armed:
            return False, "robot must be armed"
        if not is_manual:
            return False, "MANUAL only"
        if not _field_present(distance_m, share, self._max_distance_m, self._min_near_share):
            return False, self._refusal_text(distance_m, share)
        return True, "engaged"

    def _refusal_text(self, distance_m, share) -> str:
        """Why the near field does not pass, in the operator's terms (2026-11-30)."""
        try:
            d = None if distance_m is None else float(distance_m)
        except (TypeError, ValueError):
            d = None
        if d is None or math.isnan(d):
            return "no fresh depth reading"
        if d == 0.0:
            return "person or animal stop active"
        if not math.isfinite(d) or d > self._max_distance_m:
            return (f"nothing within {self._max_distance_m:.2f} m: "
                    "load the netting over the lens first")
        try:
            pct = None if share is None else 100.0 * float(share)
        except (TypeError, ValueError):
            pct = None
        if pct is None:
            return "no coverage reading"
        return (f"netting covers {pct:.0f} % of the view, needs "
                f"{100.0 * self._min_near_share:.0f} %: pull it over the lens")

    def request_on(self, is_armed: bool, is_manual: bool, distance_m, share) -> tuple[bool, str]:
        """Web thread: queue an engage. Returns the provisional answer."""
        if self.engaged:
            return True, "already on"
        ok, reason = self.check_on(is_armed, is_manual, distance_m, share)
        if ok:
            with self._lock:
                self._pending = "on"
        return ok, reason

    def request_off(self) -> tuple[bool, str]:
        """Web thread: queue a drop, or cancel a tap that has not been applied yet."""
        with self._lock:
            if self._pending == "on":
                self._pending = None
                return True, "cancelled"
            if not self.engaged:
                return True, "already off"
            self._pending = "off"
        return True, "dropped"

    def _drop(self, reason: str) -> None:
        self._engaged_since = None
        self._absent_since = None
        self._drop_reason = reason
        self._reset_session()

    def _update_full_cover(self, now: float, share) -> None:
        """Full cover: on at full_cover_share, off after a dip below the hold share.

        The same numbers and dropout hold as the pre-2026-11-30 mute, so full
        speed under the mute keeps exactly that approved envelope.
        """
        try:
            sh = None if share is None else float(share)
        except (TypeError, ValueError):
            sh = None
        if sh is not None and sh >= self._full_cover_share:
            self._full_cover = True
            self._full_dip_since = None
        elif sh is not None and sh >= self._full_cover_hold_share:
            self._full_dip_since = None
        elif self._full_cover:
            if self._full_dip_since is None:
                self._full_dip_since = now
            if (now - self._full_dip_since) >= self._absent_release_s:
                self._full_cover = False
                self._full_dip_since = None

    def _band_entry(self, now: float, beyond_band_m) -> bool:
        """Watch the far reading; True when a watched object entered the band.

        Something seen just beyond the band (<= band_watch_m) that then
        vanishes from the far reading (inf, or a jump of more than
        band_entry_jump_m) for band_entry_confirm_s has moved inside the
        band, where the mute would ignore it: the speed would RISE as the
        range fell (Grok aaae734d, 2026-11-30). Until confirmed,
        hold_distance_m keeps the slowdown. It also fires when the robot
        turns away from such an object, or when one that receded leaves the
        view within band_watch_memory_s; the operator taps again (a false
        drop only slows the robot).
        """
        if beyond_band_m is None:
            return False                       # no reading this poll: no evidence
        try:
            far = float(beyond_band_m)
        except (TypeError, ValueError):
            return False
        if math.isnan(far):
            return False
        fresh = (self._watch_m is not None and self._watch_ts is not None
                 and (now - self._watch_ts) <= self._band_watch_memory_s)
        if math.isfinite(far) and far <= self._band_watch_m:
            # Something just beyond the band, in view: watch it, keeping the
            # NEAREST range of the current sighting (Grok aaae734d).
            self._watch_m = min(self._watch_m, far) if fresh else far
            self._watch_ts = now
            self._entry_since = None
            return False
        if self._watch_m is None:
            return False
        if self._entry_since is None and not fresh:
            self._watch_m = None               # an old sighting: forget it
            self._watch_ts = None
            return False
        if math.isfinite(far) and far <= self._watch_m + self._band_entry_jump_m:
            # A little farther, no jump: neither a new sighting nor an
            # entry. One such sample never forgets the sighting or cancels a
            # pending entry (only a fresh sighting or the memory does).
            if self._entry_since is None:
                return False
            return (now - self._entry_since) >= self._band_entry_confirm_s
        # Gone from the far reading (inf) or a jump: it entered the band, or
        # it left the view. Confirm before dropping; hold its range meanwhile.
        if self._entry_since is None:
            self._entry_since = now
        return (now - self._entry_since) >= self._band_entry_confirm_s

    def update(
        self,
        now: float,
        is_armed: bool,
        is_manual: bool,
        distance_m,
        share,
        detection_present: bool,
        beyond_band_m=None,
    ) -> NettingMuteState:
        """Control thread, every tick. ``distance_m`` None = no fresh reading.

        ``beyond_band_m``: the corridor reading beyond the netting band for
        the same poll (None = not measured; inf = nothing there).
        """
        with self._lock:
            pending, self._pending = self._pending, None
        event = None
        if pending == "off" and self.engaged:
            self._drop("operator")
            event = "dropped"
        elif pending == "on" and not self.engaged:
            ok, reason = self.check_on(is_armed, is_manual, distance_m, share)
            if ok:
                self._engaged_since = now
                self._absent_since = None
                self._drop_reason = None
                self._refusal = None
                self._reset_session()
                self._update_full_cover(now, share)
                self._band_entry(now, beyond_band_m)
                event = "active"
            else:
                self._refusal = reason
                event = "refused"

        if self.engaged and event != "active":
            since = now - float(self._engaged_since)
            if not is_armed:
                self._drop("disarmed")
            elif not is_manual:
                self._drop("left MANUAL")
            elif detection_present:
                self._drop("person or animal detected")
            elif self._timeout_s > 0.0 and since >= self._timeout_s:
                self._drop("timeout")
            elif self._band_entry(now, beyond_band_m):
                self._drop("something came inside 0.65 m or left the view: tap again when clear")
            elif _field_present(distance_m, share, self._max_distance_m, self._hold_near_share):
                self._absent_since = None
            else:
                far = False
                try:
                    far = (distance_m is not None and math.isfinite(float(distance_m))
                           and float(distance_m) > self._max_distance_m)
                except (TypeError, ValueError):
                    far = False
                if far:
                    # A real reading beyond the band: the netting is off the
                    # lens. Never hold against it.
                    self._drop("near field gone")
                elif self._absent_since is None:
                    self._absent_since = now
                elif (now - self._absent_since) >= self._absent_release_s:
                    self._drop("near field gone")
            if self.engaged:
                self._update_full_cover(now, share)
            else:
                event = "dropped"
        since_s = None if self._engaged_since is None else now - self._engaged_since
        hold = self._watch_m if (self.engaged and self._entry_since is not None) else None
        return NettingMuteState(
            engaged=self.engaged,
            active=self.engaged,
            since_s=since_s,
            drop_reason=self._drop_reason,
            refusal=self._refusal,
            event=event,
            full_cover=bool(self.engaged and self._full_cover),
            hold_distance_m=hold,
        )
