"""Memory for the YOLO person/animal hard stop (pure, hardware-free).

The defect
----------
``OakDepthReader._apply_safety_tier_override`` decides the 0.8 m stop again
at every depth poll and has no memory. Inside about 0.4 m the person's box is
clipped by the frame edge, the depth sample fails (``no_support``,
``far_veto``, ``ambiguous``) or reads the background through the clipped box,
the box is narrower than the ``safety_stop_bbox_width`` backstop, and the
corridor ignores pixels at or below ``min_depth_mm``. One such frame released
the stop (2026-11-08 14:27:40, FOLLOW_ME: about 0.66 s with Kevin 0.3-0.9 m
away; the clipped box sampled the background at 2.6-2.7 m).

While the hold is active the published obstacle distance is 0.0. The
controller scales only the forward part of the command with it, so a pivot
in place and reverse still pass (Kevin, 2026-11-08).

Modes
-----
* FOLLOW_ME / WAYPOINT_NAV ("autonomous"): the hold ENGAGES on a stateless
  trigger, or by carry-in: every trigger is time-stamped in every mode, and
  the first poll that sees an autonomous mode engages when that trigger is at
  most ``carry_in_s`` old (the chain is seeded with the triggering box at its
  REAL sighting time).
* MANUAL, ``in_manual`` False (the default, Kevin's 2026-09-27 rule): no hold
  engages. A hold that is active when the mode becomes MANUAL (the operator's
  exit, or the controller's automatic vision-stale exit) stays applied until
  ``NeutralTimer`` says no drive command was given for its hold time, or an
  evidence or operator release.
* MANUAL, ``in_manual`` True (not the default; needs Kevin's word): a hold
  also engages in MANUAL, and a hold ENGAGED in MANUAL may release on the
  corridor without a resolved chain (and ignores ``operator_only``) while
  the mode is MANUAL. See ``_manual_relaxed``.

The chain (the only object memory; O(1), no list that can grow)
--------------------------------------------------------------
On engage the chain is the box that forced the stop (for a carry-in, the box
of the stored trigger). It keeps: group (person, or animal for every other
stop-tier class; YOLO calls one goat horse, sheep or cow), last box centre x,
a range reference, an area reference, last sighting time, ``beyond_streak``
and ``resolved``. Besides the chain the hold keeps the evidence counter,
``operator_only`` and one bool for rule 3.

A box is SEEN-BEYOND when its depth status is "ok", its range is at or
beyond ``release_distance_m``, and it is at least ``edge_margin`` from the
left and right frame edge. A box within ``edge_margin`` of a side is CLIPPED:
its range is never trusted for anything and its area is only a lower bound
of the object's apparent area. A range is TRUSTED only from an unclipped
"ok" box.

On each fresh poll (states: CHAIN PRESENT / CHAIN MISSING / CHAIN LOST):

1. Candidates for the chain: stop-tier boxes of the chain's group whose
   centre is within ``chain_gate`` of the chain's last centre, seen within
   ``chain_gap_s`` of the last sighting (``carry_in_s`` for an unused
   carry-in seed), and physically plausible (``_plausible``).
   Label flicker: YOLO can call a close, clipped person "horse" for a
   packet (2026-11-08 14:27:41). When the poll has exactly ONE stop-tier
   box, and its centre is within ``FLICKER_GATE`` of the chain's last
   centre, the group is not compared: one box in the same place with a
   plausible size is the same object, whatever its label. With two or more
   boxes in view the group rule stays.
   - exactly one: it continues the chain (CHAIN PRESENT);
   - none: CHAIN MISSING; past the gap limit the chain is LOST:
     ``operator_only`` ("lost");
   - two or more: ``operator_only`` ("ambiguous"), the chain is missing.
2. Every other stop-tier box: one that is not seen-beyond on 2 consecutive
   fresh polls is a second unresolved object: ``operator_only``
   ("second_object"). Two polls, not one: a one-frame YOLO false positive
   (a post or a shadow called "person" for one packet) must not turn every
   hold into an operator-only one; two polls are ~0.13 s at 15 fps, and the
   rule is held across polls by one bool (ANY such box on both polls), so
   it cannot grow and errs toward holding. A seen-beyond box whose centre
   is inside the gate while the chain is missing could be mistaken for the
   chain: ``operator_only`` ("impostor_in_gate"). Any other box is ignored.
3. A stateless trigger whose box is not the chain's continuation (a second
   object got close): ``operator_only`` ("second_trigger").
4. ``beyond_streak`` counts consecutive fresh polls with the chain present
   and its box seen-beyond; any other fresh poll resets it. ``resolved``
   is ``beyond_streak >= resolve_polls`` on THIS poll; a poll without the
   chain clears it.

Releases (evidence counts only on a fresh poll: a poll without a new
detection packet neither counts nor resets; time alone never releases):

* seen_beyond (autonomous, and a hold carried into MANUAL): only when NOT
  ``operator_only``, ``release_polls`` consecutive fresh polls with the
  chain present and resolved, and every stop-tier box in view seen-beyond.
  This is the ONLY evidence release in those modes. The corridor is not
  evidence there (safety review 4, 2026-11-10): on 2026-11-08 it read
  2.9-4.7 m with the person at 0.3-0.9 m, and five empty polls fit inside
  the gap limit, so a person who was seen beyond and came back in undetected
  would have been released on it. An object that leaves the view before it
  has been seen beyond for ``release_polls`` polls makes the chain LOST.
* corridor_clear: ``in_manual`` True only, for a hold engaged in MANUAL
  (``_manual_relaxed``): no stop-tier box in view and the corridor measured
  (not rejected), at least ``min_valid_pct`` valid pixels, raw near distance
  at or beyond ``release_distance_m``.
* operator: the arm switch low on a live RC link (control loop). A trigger
  on the same poll in an autonomous mode engages a new hold at once.
* manual_neutral: a hold in MANUAL that was not engaged there, after
  ``NeutralTimer`` (both commanded track bytes near centre for its hold
  time; reverse and pivot are drive commands; unknown is not neutral).

``operator_only`` clears only when the hold ends (operator or manual_neutral),
or by a walk-up re-chain (below).

Split merge (2026-11-28, Kevin; Grok 40778791)
----------------------------------------------
At 0.3-0.5 m YOLO can split ONE person into two side-by-side, full-height
boxes for a poll (2026-11-28 14:12:57: x 0.32-0.64 and 0.56-0.81, pair IoU
0.16, their union IoU 0.86 with his single box one poll earlier). Rule 1 made
that "ambiguous", and he then walked out to 6.8 m as one box for 33 s with
the robot held. Now exactly two candidates are ONE object (the chain) when
the chain was present on the previous fresh poll, judged against the chain's
last SINGLE-detection box (a union never widens the next allowance), both are person boxes,
both run the full frame height (top <= ``SPLIT_TOP``, bottom >=
``SPLIT_BOTTOM``), they sit side by side (each sticks out past the other on
its own side by ``SPLIT_MIN_OFFSET``; neither contains the other, so a child
in front of an adult is not merged), they touch or overlap, their widths
add up to at most ``SPLIT_MAX_WIDTH_SUM`` times the chain's last box (two
people, each one person wide, add up to ~2x), the union has IoU >=
``split_union_iou`` with the chain's last box, and the union passes the
plausibility test, and at most ``SPLIT_MAX_PER_HOLD`` (2) merge polls per
hold in total (a third is a second object; the field holds needed 1 and 2).
The
merged box has NO trusted range and is never
seen-beyond: it cannot release anything. The chain's range reference stays
the last trusted single-box reading and its clock restarts on every merge
poll, so the next trusted range must sit within one poll's reach of it: a
false-far stereo match on the halves or on the next single box fails the
plausibility test (Grok 397260b7). Any other pair goes
to the rules above unchanged.

Walk-up re-chain (2026-11-28, Kevin; Grok 40778791) -- OFF by default
--------------------------------------------------------------------
``person_stop_hold_walkup_rechain`` is False in config and in this class:
the independent review (Opus, 2026-11-28) found it discards what the latch
knew. Kevin and a child close (second_trigger), the child moves to a front
corner out of view, Kevin walks up and away: released, the track takes the
corner. Kevin falls in front ("lost"), a helper stands at the nose and steps
back: released over Kevin. Anyone can do it without knowing. Not to be
switched on without Kevin's word and a new independent review. What it does
when on: an operator-only hold in FOLLOW_ME (never WAYPOINT_NAV) re-chains on a person
who NEWLY walks up to the robot's nose. Arming: after the latch,
``walkup_polls`` fresh polls in a row with nobody at the nose (a box that was
already there when the other object vanished never walked up, and the one
that vanished may be beside the robot or low; Grok 397260b7). Then, on
``walkup_polls`` consecutive fresh polls: exactly one stop-tier box in view,
a person, not side-clipped, not seen-beyond, no trusted range beyond the
stop radius, and itself forcing the stateless stop (inside the stop radius,
or the size backstop with no usable range). Then the chain is that box,
``operator_only`` clears, and the normal seen_beyond release follows when
that person backs out. The ground the robot
first drives onto is ground that person just stood on, with their own eyes
on the patch below the camera's view; that is the operator's check, done by
walking up instead of reaching for the switch. A timed release, or a release
on someone seen far away, was rejected (Grok 40778791): the camera cannot
see a body lower than about 0.50 - 0.385 * d m at d metres in front, nor
the front corners, and the scene goes stale while the robot waits.
Never when ANY animal box was in view during this hold (a dog can lie down
under the camera's view; a label flicker of the person to an animal also
counts, failing closed). At most ``max_rechains`` per hold.

Known and ACCEPTED consequences (owner's call; do not engineer around them):
a second person or animal near the chain, a chain lost for more than
``chain_gap_s`` (a detection gap or a stream stall), two candidates, or a
range or size jump beyond the plausibility bounds make the hold
operator-only. The operator ends it with the arm switch, by toggling
FOLLOW_ME, or with stop then GO on the waypoint page (both go through MANUAL
with the sticks neutral). The bounds assume the robot does not drive the
range itself: in FOLLOW_ME and WAYPOINT_NAV the hold leaves only pivots
(neither mode commands reverse); an operator who reverses during a hold
carried into MANUAL can break the chain, and letting go of the stick ends
that hold anyway. A later version can use real identity from an on-device
object tracker.

Threading: one writer. ``OakDepthReader._poll_depth`` (vision worker
thread) is the only caller of ``update``; the reader publishes
``snapshot()`` under its own lock.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PersonStopHoldSnapshot:
    active: bool = False
    # What engaged it ("trigger", "carry_in"), or how it ended
    # ("seen_beyond", "corridor_clear", "operator", "manual_neutral");
    # "" before the first event.
    reason: str = ""
    evidence_polls: int = 0
    # True: no evidence release; only the operator ends this hold.
    operator_only: bool = False
    # Why ("lost", "ambiguous", "second_object", "impostor_in_gate",
    # "second_trigger"); "" when not operator_only.
    operator_only_reason: str = ""
    chain: str = ""            # "person" / "animal" / "" (no hold)
    chain_present: bool = False
    beyond_streak: int = 0
    resolved: bool = False
    manual_carry: bool = False
    # 2026-11-28 (split merge, walk-up re-chain). Per hold; 0/False with no hold.
    split_merges: int = 0      # polls where a split pair was kept as the chain
    rechains: int = 0          # walk-up re-chains done in this hold
    walkup_polls: int = 0      # current walk-up streak
    walkup_armed: bool = False  # seen away from the nose since the latch
    animal_seen: bool = False  # an animal box was in view during this hold

    def as_dict(self) -> dict:
        return {
            "active": self.active,
            "reason": self.reason,
            "evidence_polls": self.evidence_polls,
            "operator_only": self.operator_only,
            "operator_only_reason": self.operator_only_reason,
            "chain": self.chain,
            "chain_present": self.chain_present,
            "beyond_streak": self.beyond_streak,
            "resolved": self.resolved,
            "manual_carry": self.manual_carry,
            "split_merges": self.split_merges,
            "rechains": self.rechains,
            "walkup_polls": self.walkup_polls,
            "walkup_armed": self.walkup_armed,
            "animal_seen": self.animal_seen,
        }


def _num(v) -> float | None:
    """A finite float, else None. Never raises."""
    if isinstance(v, bool):
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _bbox(bb):
    """A box sequence as (x1, y1, x2, y2) finite floats, else None. Never raises."""
    try:
        if bb is None or len(bb) < 4:
            return None
        vals = tuple(_num(bb[i]) for i in range(4))
    except Exception:
        return None
    if any(v is None for v in vals):
        return None
    return vals


def box_iou(a, b) -> float:
    """IoU of two normalized boxes; 0.0 when either is not usable."""
    aa, bb = _bbox(a), _bbox(b)
    if aa is None or bb is None:
        return 0.0
    ix = max(0.0, min(aa[2], bb[2]) - max(aa[0], bb[0]))
    iy = max(0.0, min(aa[3], bb[3]) - max(aa[1], bb[1]))
    inter = ix * iy
    union = (max(0.0, aa[2] - aa[0]) * max(0.0, aa[3] - aa[1])
             + max(0.0, bb[2] - bb[0]) * max(0.0, bb[3] - bb[1]) - inter)
    return inter / union if union > 0.0 else 0.0


def side_clipped(bbox, edge_margin: float) -> bool:
    """True when a normalized box is within ``edge_margin`` of the left or
    right edge, or is not a usable box."""
    bb = _bbox(bbox)
    if bb is None:
        return True
    return bb[0] < edge_margin or bb[2] > 1.0 - edge_margin


def rc_link_live(last_update_mono_s, now_mono: float, stale_s: float) -> bool:
    """RC link live for the operator release (main.py).

    ``last_update_mono_s``: ``RCInputs.last_update_mono_s``, the monotonic
    time the reader got the last frame; 0.0 means no frame yet. A future
    stamp (negative age) or a non-number is not live.
    """
    stamp = _num(last_update_mono_s)
    now = _num(now_mono)
    if stamp is None or now is None or stamp <= 0.0:
        return False
    age = now - stamp
    return 0.0 <= age <= float(stale_s)


class NeutralTimer:
    """MANUAL "no drive command at all" for ``hold_s`` (control loop only).

    Neutral: MANUAL, and both commanded track bytes (before the obstacle
    layer, RC or phone) within ``band_byte`` of 126. Reverse and a pivot are
    drive commands. Unknown bytes (an early-return tick) are not neutral and
    restart the timer. A stick swept through centre is inside the band for
    one or two ticks only.
    """

    CENTER = 126

    def __init__(self, band_byte: float = 6.0, hold_s: float = 0.25) -> None:
        self._band = float(band_byte)
        self._hold_s = float(hold_s)
        self._since: float | None = None

    def update(self, now: float, manual: bool, left, right) -> bool:
        lv, rv = _num(left), _num(right)
        ok = (
            manual
            and lv is not None and rv is not None
            and abs(lv - self.CENTER) <= self._band
            and abs(rv - self.CENTER) <= self._band
        )
        if not ok:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return (now - self._since) >= self._hold_s


@dataclass(frozen=True)
class _Box:
    """One stop-tier detection, parsed once per poll (never raises)."""
    det: object
    group: str
    cx: float | None          # None: no usable box
    area: float
    clipped: bool             # within edge_margin of a side, or no box
    z: float | None           # trusted range (unclipped "ok"), else None
    beyond: bool              # seen-beyond
    bbox: tuple | None = None  # (x1, y1, x2, y2), None: no usable box
    dets: tuple = ()          # the detections this box stands for (2 for a split merge)


@dataclass
class _Chain:
    group: str
    cx: float
    last_seen: float
    seed: bool                # unused carry-in seed: gap limit carry_in_s
    z_ref: float              # last trusted range, or the stop radius
    z_ref_ts: float
    z_trusted: bool           # False: z_ref is the stop radius (upper bound)
    area_ref: float           # area of the last unclipped box (or of the
    area_ref_ts: float        # engage box, as a lower bound when clipped)
    area_exact: bool          # area_ref from an unclipped box
    beyond_streak: int = 0
    resolved: bool = False
    bbox: tuple | None = None  # last box (the union for a split merge)
    # Last box of ONE detection. A split is judged against it, never against
    # a union a merge wrote, so merges cannot widen the next allowance (Grok
    # 397260b7).
    single_bbox: tuple | None = None


def _covers(box: "_Box | None", det) -> bool:
    """True when ``det`` is one of the detections ``box`` stands for."""
    return box is not None and any(d is det for d in box.dets)


class PersonStopHold:
    # Label flicker (see the module docstring): with exactly one stop-tier
    # box in view, a box of the other group continues the chain when its
    # centre is this close to the chain's last centre (normalized x). 0.10
    # is a third of chain_gate: a clipped person relabelled "horse" keeps its
    # place, and the plausibility test still has to pass.
    FLICKER_GATE = 0.10
    # Split merge geometry (see the module docstring). Full height: the box
    # reaches the top and the bottom of the frame. Side by side: each half
    # sticks out past the other by at least SPLIT_MIN_OFFSET on its own side
    # (the 2026-11-28 splits: 0.09-0.24). Touching: a gap of at most
    # SPLIT_MAX_GAP between them (they overlapped 0.06-0.15).
    SPLIT_TOP = 0.02
    SPLIT_BOTTOM = 0.98
    SPLIT_MIN_OFFSET = 0.05
    SPLIT_MAX_GAP = 0.02
    # The halves of one person: their widths add up to 1.15-1.29x the
    # chain's last single box (the 2026-11-28 splits). Two people, each about
    # one person wide, add up to ~2x; a second box riding in at 1.42x must
    # latch (Grok 397260b7). A missed real split needs a walk-up.
    SPLIT_MAX_WIDTH_SUM = 1.35
    # Merge polls per hold, in total. The 2026-11-28 holds needed 1 and 2. A
    # third is a second object, not a split: a child half hidden beside the
    # operator stays two boxes for many polls, and a per-run cap was beaten
    # by a box that drops out for one poll (Opus review 2026-11-28, probe4).
    SPLIT_MAX_PER_HOLD = 2

    def __init__(
        self,
        release_distance_m: float = 1.0,
        release_polls: int = 5,
        min_valid_pct: float = 20.0,
        edge_margin: float = 0.05,
        in_manual: bool = False,
        carry_in_s: float = 1.0,
        chain_gap_s: float = 0.6,
        chain_gate: float = 0.30,
        resolve_polls: int = 3,
        stop_radius_m: float = 0.8,
        plausible_speed_mps: float = 1.5,
        plausible_margin_m: float = 0.25,
        plausible_area_factor: float = 1.5,
        plausible_min_range_m: float = 0.2,
        split_merge: bool = False,
        split_union_iou: float = 0.75,
        walkup_rechain: bool = False,
        walkup_polls: int = 3,
        max_rechains: int = 2,
    ) -> None:
        self._release_mm = float(release_distance_m) * 1000.0
        self._release_m = float(release_distance_m)
        self._release_polls = max(1, int(release_polls))
        self._min_valid_pct = float(min_valid_pct)
        self._edge_margin = float(edge_margin)
        self._in_manual = bool(in_manual)
        self._carry_in_s = float(carry_in_s)
        self._gap_s = float(chain_gap_s)
        self._gate = float(chain_gate)
        self._resolve_polls = max(1, int(resolve_polls))
        self._stop_radius_m = float(stop_radius_m)
        self._v_max = float(plausible_speed_mps)
        self._z_margin = float(plausible_margin_m)
        self._area_factor = max(1.0, float(plausible_area_factor))
        self._z_min = max(1e-3, float(plausible_min_range_m))
        self._split_merge = bool(split_merge)
        self._split_iou = float(split_union_iou)
        self._walkup = bool(walkup_rechain)
        self._walkup_polls_needed = max(1, int(walkup_polls))
        self._max_rechains = max(0, int(max_rechains))
        # Hold state (all scalars + one chain).
        self._split_merges = 0
        self._rechains = 0
        self._walkup_streak = 0
        self._walkup_away = 0
        self._walkup_armed = False
        self._animal_seen = False
        self._active = False
        self._reason = ""
        self._evidence = 0
        self._chain: _Chain | None = None
        self._chain_present = False
        self._operator_only = False
        self._operator_only_reason = ""
        self._other_prev = False
        self._manual_carry = False
        self._engaged_in_manual = False
        # Mode edge and the last trigger (every mode), for carry-in.
        self._prev_engage_mode = False
        self._last_trigger_ts: float | None = None
        self._last_trigger_box: _Box | None = None

    # ------------------------------------------------------------------
    @property
    def active(self) -> bool:
        return self._active

    def snapshot(self) -> PersonStopHoldSnapshot:
        c = self._chain
        return PersonStopHoldSnapshot(
            active=self._active,
            reason=self._reason,
            evidence_polls=self._evidence,
            operator_only=self._operator_only,
            operator_only_reason=self._operator_only_reason,
            chain=c.group if (c is not None and self._active) else "",
            chain_present=bool(self._active and self._chain_present),
            beyond_streak=c.beyond_streak if (c is not None and self._active) else 0,
            resolved=bool(c is not None and self._active and c.resolved),
            manual_carry=self._manual_carry,
            split_merges=self._split_merges if self._active else 0,
            rechains=self._rechains if self._active else 0,
            walkup_polls=self._walkup_streak if self._active else 0,
            walkup_armed=bool(self._active and self._walkup_armed),
            animal_seen=bool(self._active and self._animal_seen),
        )

    def seen_beyond(self, det) -> bool:
        return self._parse(det).beyond

    def force_release(self, reason: str) -> None:
        """End the hold without touching any detection (cannot raise).

        The reader calls this when ``update`` raised on a poll that also
        carries an operator release, so a defect in the hold can never need
        a process restart to clear.
        """
        self._release(reason)

    # ------------------------------------------------------------------
    def _parse(self, det) -> _Box:
        name = getattr(det, "label_name", "")
        group = "person" if name == "person" else "animal"
        bb = _bbox(getattr(det, "bbox", None))
        if bb is None:
            return _Box(det, group, None, 0.0, True, None, False, None, (det,))
        x1, y1, x2, y2 = bb
        cx = (x1 + x2) / 2.0
        area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        clipped = x1 < self._edge_margin or x2 > 1.0 - self._edge_margin
        z = _num(getattr(det, "z_m", None))
        ok = getattr(det, "depth_status", "ok") == "ok"
        trusted = (z if (ok and not clipped and z is not None and z > 0.0) else None)
        beyond = trusted is not None and trusted >= self._release_m
        return _Box(det, group, cx, area, clipped, trusted, beyond, bb, (det,))

    def _split_pair(self, c: _Chain, cands: list, now: float) -> _Box | None:
        """Two candidates that are one person split by YOLO, as one box.

        None unless every condition in the module docstring ("Split merge")
        holds. The merged box has no trusted range and is never seen-beyond.
        """
        if not self._split_merge or len(cands) != 2 or not self._chain_present:
            return None
        if self._split_merges >= self.SPLIT_MAX_PER_HOLD:
            return None
        ref = c.single_bbox
        if ref is None:
            return None
        a, b = sorted(cands, key=lambda k: k.bbox[0] if k.bbox else 0.0)
        if a.bbox is None or b.bbox is None:
            return None
        if a.group != "person" or b.group != "person":
            return None
        for k in (a, b):
            if k.bbox[1] > self.SPLIT_TOP or k.bbox[3] < self.SPLIT_BOTTOM:
                return None
        # Side by side: b starts right of a's start and ends right of a's end,
        # each by the offset; neither box contains the other.
        if b.bbox[0] - a.bbox[0] < self.SPLIT_MIN_OFFSET:
            return None
        if b.bbox[2] - a.bbox[2] < self.SPLIT_MIN_OFFSET:
            return None
        if b.bbox[0] > a.bbox[2] + self.SPLIT_MAX_GAP:
            return None
        chain_w = ref[2] - ref[0]
        if chain_w <= 0.0:
            return None
        if (a.bbox[2] - a.bbox[0]) + (b.bbox[2] - b.bbox[0]) > self.SPLIT_MAX_WIDTH_SUM * chain_w:
            return None
        union = (a.bbox[0], min(a.bbox[1], b.bbox[1]), b.bbox[2], max(a.bbox[3], b.bbox[3]))
        if box_iou(union, ref) < self._split_iou:
            return None
        cx = (union[0] + union[2]) / 2.0
        area = max(0.0, union[2] - union[0]) * max(0.0, union[3] - union[1])
        clipped = union[0] < self._edge_margin or union[2] > 1.0 - self._edge_margin
        merged = _Box(None, "person", cx, area, clipped, None, False, union, (a.det, b.det))
        if abs(cx - c.cx) > self._gate or not self._plausible(c, merged, now):
            return None
        return merged

    def _reach(self, dt: float) -> float:
        """How far the range can change in ``dt`` seconds."""
        return self._v_max * max(0.0, dt) + self._z_margin

    def _plausible(self, c: _Chain, b: _Box, now: float) -> bool:
        """Can box ``b`` be the chain's object (centre and gap checked first)?

        Range, only when the box's range is trusted: with a trusted chain
        range |z - z_ref| <= reach(now - z_ref_ts); with only the implied
        reference (the chain never had a trusted range; the trigger put the
        object inside the stop radius) z <= stop radius + reach. The time
        runs from the reference, so a chain of clipped or unmeasured boxes
        widens the bound only with real time and never "refreshes" it.

        Area (apparent area goes as 1/z^2; ``area_factor`` absorbs YOLO box
        jitter), with z0 = the chain's range reference and r = reach(now -
        area_ref_ts):
        * shrink, unclipped boxes only (a clipped box shows a fragment):
          area >= area_ref * (z0 / (z0 + r))^2 / area_factor;
        * growth, only against an exact (unclipped) reference (a clipped
          box's visible area is a lower bound, so this stays valid for it):
          area <= area_ref * (z0 / max(z0 - r, z_min))^2 * area_factor.
        The area reference is set only by unclipped boxes (the engage box
        is the exception, as a lower bound), so a clipped fragment's small
        area never opens the shrink test.
        """
        if b.z is not None:
            reach = self._reach(now - c.z_ref_ts)
            if c.z_trusted:
                if abs(b.z - c.z_ref) > reach:
                    return False
            elif b.z > c.z_ref + reach:
                return False
        if c.area_ref > 0.0:
            z0 = max(c.z_ref, self._z_min)
            r = self._reach(now - c.area_ref_ts)
            ratio = b.area / c.area_ref
            if not b.clipped:
                lo = (z0 / (z0 + r)) ** 2 / self._area_factor
                if ratio < lo:
                    return False
            if c.area_exact:
                hi = (z0 / max(z0 - r, self._z_min)) ** 2 * self._area_factor
                if ratio > hi:
                    return False
        return True

    def _new_chain(self, b: _Box, seen_ts: float, seed: bool) -> _Chain | None:
        if b.cx is None:
            return None
        trusted = b.z is not None
        return _Chain(
            group=b.group, cx=b.cx, last_seen=seen_ts, seed=seed,
            z_ref=b.z if trusted else self._stop_radius_m, z_ref_ts=seen_ts,
            z_trusted=trusted,
            area_ref=b.area, area_ref_ts=seen_ts, area_exact=not b.clipped,
            beyond_streak=1 if b.beyond else 0,
            resolved=(1 if b.beyond else 0) >= self._resolve_polls,
            bbox=b.bbox,
            single_bbox=b.bbox,
        )

    def _continue(self, c: _Chain, b: _Box, now: float) -> None:
        c.cx = b.cx
        c.last_seen = now
        c.seed = False
        c.bbox = b.bbox
        if len(b.dets) > 1:
            # A split merge: the object is still the one at the nose. Keep
            # the range reference and restart its clock, so the next trusted
            # range must sit next to the last single-box reading; a clock left
            # running would let a false-far single box in after ~0.25 s
            # (Grok 397260b7). The area reference stays the single box's.
            c.z_ref_ts = now
        else:
            c.single_bbox = b.bbox
            if b.z is not None:
                c.z_ref, c.z_ref_ts, c.z_trusted = b.z, now, True
            if not b.clipped:
                c.area_ref, c.area_ref_ts, c.area_exact = b.area, now, True
        c.beyond_streak = c.beyond_streak + 1 if b.beyond else 0
        c.resolved = c.beyond_streak >= self._resolve_polls

    def _latch(self, why: str) -> None:
        if not self._operator_only:
            self._operator_only = True
            self._operator_only_reason = why
        self._evidence = 0

    def _release(self, reason: str) -> None:
        self._active = False
        self._reason = reason
        self._evidence = 0
        self._chain = None
        self._chain_present = False
        self._operator_only = False
        self._operator_only_reason = ""
        self._other_prev = False
        self._manual_carry = False
        self._engaged_in_manual = False
        self._split_merges = 0
        self._rechains = 0
        self._walkup_streak = 0
        self._walkup_away = 0
        self._walkup_armed = False
        self._animal_seen = False

    def _engage(self, reason: str, box: _Box | None, seen_ts: float, seed: bool,
                in_manual_mode: bool) -> None:
        self._active = True
        self._reason = reason
        self._evidence = 0
        self._operator_only = False
        self._operator_only_reason = ""
        self._other_prev = False
        self._manual_carry = False
        self._engaged_in_manual = in_manual_mode
        self._split_merges = 0
        self._rechains = 0
        self._walkup_streak = 0
        self._walkup_away = 0
        self._walkup_armed = False
        # The engage box counts (a carry-in seed included): an animal that
        # forced the stop poisons the walk-up for this hold.
        self._animal_seen = box is not None and box.group != "person"
        self._chain = self._new_chain(box, seen_ts, seed) if box is not None else None
        self._chain_present = False
        if self._chain is None:
            # A trigger box with no usable geometry: nothing to attribute
            # evidence to.
            self._latch("lost")

    def _manual_relaxed(self, autonomous: bool) -> bool:
        """in_manual True only: a hold ENGAGED in MANUAL, while in MANUAL,
        may release on the corridor without a resolved chain. The operator
        stops the robot by letting go of the stick (Kevin, 2026-09-27)."""
        return self._in_manual and not autonomous and self._engaged_in_manual

    # ------------------------------------------------------------------
    def update(
        self,
        *,
        now: float,
        triggered: bool,
        detections,
        fresh_detections: bool,
        corridor_mm: float,
        corridor_rejected: bool,
        corridor_valid_pct: float,
        stop_det=None,
        trigger_dets=None,
        operator_release: bool = False,
        autonomous: bool = True,
        forward_neutral: bool = False,
        follow_me: bool = False,
    ) -> bool:
        """Advance one depth poll. Returns True while the hold is applied.

        ``triggered``: the stateless override forced the stop on this poll;
        ``stop_det`` is the box it returned (the first one). ``trigger_dets``:
        every stop-tier box that alone forces the stateless stop (None: just
        ``stop_det``). ``detections``: the list the override read (all
        classes). ``fresh_detections``: that list came from a packet newer
        than the one the previous poll saw, and the stream is not stale.
        ``corridor_mm``: the corridor near distance before persistence and
        before the override (inf when rejected). ``autonomous``: FOLLOW_ME or
        WAYPOINT_NAV. ``forward_neutral``: MANUAL and no drive command for
        the neutral hold time (``NeutralTimer``; False when unknown).
        ``follow_me``: the mode is FOLLOW_ME (the only mode with the walk-up
        re-chain; False when unknown).
        """
        stop_dets = [d for d in (detections or ())
                     if getattr(d, "safety_tier", "") == "stop"]
        if trigger_dets is None:
            trigger_dets = [stop_det] if stop_det is not None else []
        engage_mode = bool(autonomous) or self._in_manual
        entering = engage_mode and not self._prev_engage_mode
        self._prev_engage_mode = engage_mode
        trig_box = None
        if triggered:
            trig_box = self._parse(stop_det) if stop_det is not None else None
            self._last_trigger_ts = now
            self._last_trigger_box = trig_box

        if operator_release and self._active:
            self._release("operator")

        engaged_now = False
        if engage_mode:
            if triggered and not self._active:
                self._engage("trigger", trig_box, now, False, not autonomous)
                engaged_now = True
            elif (
                not self._active
                and entering
                and self._last_trigger_ts is not None
                and now - self._last_trigger_ts <= self._carry_in_s
            ):
                self._engage("carry_in", self._last_trigger_box,
                             self._last_trigger_ts, True, not autonomous)
            if self._active and autonomous:
                self._manual_carry = False

        if not self._active:
            return False
        if triggered:
            self._evidence = 0

        if not engage_mode:
            # A hold carried into MANUAL: applied until the stick is let go.
            self._manual_carry = True
            if forward_neutral:
                self._release("manual_neutral")
                return False

        if not fresh_detections:
            return True

        boxes = [self._parse(d) for d in stop_dets]
        if any(b.group != "person" for b in boxes):
            self._animal_seen = True
        # Operator-only before this poll's checks: a latch made on this poll
        # does not count toward arming the walk-up.
        was_operator_only = self._operator_only
        c = self._chain
        cont: _Box | None = None
        if engaged_now:
            # The trigger box is the chain on its own engage poll.
            cont = next((b for b in boxes if b.det is stop_det), None)
        elif c is not None:
            gap = self._carry_in_s if c.seed else self._gap_s
            if now - c.last_seen <= gap:
                # Label flicker: one box in view, in the chain's place. Then
                # the group is not compared (see the module docstring).
                only_box = len(boxes) == 1
                cands = [
                    b for b in boxes
                    if b.cx is not None
                    and (
                        b.group == c.group
                        or (only_box and abs(b.cx - c.cx) <= self.FLICKER_GATE)
                    )
                    and abs(b.cx - c.cx) <= self._gate
                    and self._plausible(c, b, now)
                ]
                if len(cands) == 1:
                    cont = cands[0]
                elif len(cands) > 1:
                    merged = self._split_pair(c, cands, now)
                    if merged is not None:
                        cont = merged
                        self._split_merges += 1
                    else:
                        self._latch("ambiguous")
            if cont is not None:
                self._continue(c, cont, now)
            else:
                c.beyond_streak = 0
                c.resolved = False
                if now - c.last_seen > gap:
                    self._latch("lost")
        self._chain_present = cont is not None

        others = [b for b in boxes if not _covers(cont, b.det)]
        other_unresolved = any(not b.beyond for b in others)
        if other_unresolved and self._other_prev:
            self._latch("second_object")
        self._other_prev = other_unresolved
        if cont is None and c is not None and any(
            b.beyond and abs(b.cx - c.cx) <= self._gate for b in others
        ):
            self._latch("impostor_in_gate")
        if any(not _covers(cont, d) for d in trigger_dets):
            self._latch("second_trigger")

        # Walk-up re-chain (module docstring): FOLLOW_ME, operator-only, no
        # animal in this hold, and one person who NEWLY comes up to the
        # robot's nose alone. Arming: after the latch, walkup_polls fresh
        # polls in a row with no arrival (nobody at the nose). Only then do
        # arrivals count, walkup_polls in a row. A box already at the nose
        # when the other object vanished never walked up (Grok 397260b7).
        if self._operator_only and was_operator_only:
            lone = boxes[0] if len(boxes) == 1 else None
            arrived = (
                lone is not None
                and lone.group == "person"
                and lone.cx is not None
                and not lone.clipped
                and not lone.beyond
                and (lone.z is None or lone.z <= self._stop_radius_m)
                and any(d is lone.det for d in trigger_dets)
            )
            eligible = (
                follow_me and autonomous
                and self._walkup
                and not self._animal_seen
                and self._rechains < self._max_rechains
            )
            if not self._walkup_armed:
                self._walkup_away = 0 if arrived else self._walkup_away + 1
                if self._walkup_away >= self._walkup_polls_needed:
                    self._walkup_armed = True
                self._walkup_streak = 0
            elif eligible:
                self._walkup_streak = self._walkup_streak + 1 if arrived else 0
                if self._walkup_streak >= self._walkup_polls_needed:
                    self._chain = self._new_chain(lone, now, False)
                    c = self._chain
                    cont = lone
                    self._chain_present = True
                    self._operator_only = False
                    self._operator_only_reason = ""
                    self._other_prev = False
                    self._evidence = 0
                    self._walkup_streak = 0
                    self._walkup_away = 0
                    self._walkup_armed = False
                    self._rechains += 1
                    self._reason = "walkup"
            else:
                self._walkup_streak = 0
        else:
            self._walkup_streak = 0
            self._walkup_away = 0
            self._walkup_armed = False

        # _num drops NaN and inf: the reader passes inf only for a rejected
        # corridor, and an unmeasured corridor is never clear.
        corridor_ok = (
            not corridor_rejected
            and _num(corridor_valid_pct) is not None
            and corridor_valid_pct >= self._min_valid_pct
            and _num(corridor_mm) is not None
            and corridor_mm >= self._release_mm
        )
        relaxed = self._manual_relaxed(autonomous)
        if self._operator_only and not relaxed:
            evidence, kind = False, ""
        elif boxes:
            evidence = (cont is not None and c is not None and c.resolved
                        and all(b.beyond for b in boxes))
            kind = "seen_beyond"
        else:
            # No stop-tier box in view. In the autonomous modes, and for a
            # hold carried into MANUAL, the corridor is NOT evidence: it read
            # 2.9-4.7 m with the person at 0.3-0.9 m (2026-11-08), and a
            # person who was seen beyond can come back in undetected. Only
            # the MANUAL relaxation (in_manual True) releases on it.
            evidence = corridor_ok and relaxed
            kind = "corridor_clear"
        self._evidence = self._evidence + 1 if evidence else 0
        if self._evidence >= self._release_polls:
            self._release(kind)
            return False
        return True
