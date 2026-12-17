"""Replay Route supervisor: one route_v2 file, segment by segment (pure).

This module decides NOTHING about motors. It reads a snapshot of the world
once per control tick and answers with at most one ACTION for the caller to
carry out ("start waypoint nav with these waypoints", "send the gate pass a
GO", "hold where you are", "give control back to MANUAL"). It owns no
hardware, imports no config, never reads a clock (``now`` arrives in the
input) and never writes a motor byte. The controller stays the only place
that commands the tracks.

Why an extra supervisor at all
------------------------------
A route is a chain of autonomous legs: drive to the gate on RTK, pass the
gate, drive on, pass the next gate. Driving that chain by hand means the
operator exits to MANUAL between every leg, and MANUAL is exactly where the
protections are relaxed (`CLAUDE.md`: the MANUAL creep floor, the MANUAL
obstacle curve, and ``person_stop_hold_in_manual = False``, so MANUAL
engages no new person hold).

So the first invariant of this module:

**Between two consecutive autonomous segments the mission NEVER passes
through MANUAL.** The tick that ends a segment emits the NEXT segment's
start action (``START_WAYPOINT_NAV`` / ``START_GATE_WATCH`` /
``START_GATE_ALREADY_OPEN`` / ``START_LOCAL_PATH`` / ``START_LOCK_RUN`` /
``START_BRIDGE_CROSS``) on that same tick, so the controller moves from
one autonomous leg to the next without a MANUAL stop in between and
``PersonStopHold`` stays continuously armed across the whole route.
``STOP_TO_MANUAL`` is emitted only at the end of the route and on an abort.

The second invariant: anything that means "the operator is not in control of
an autonomous robot any more" ends the run.

* ABORT (a fresh START is needed): disarm, a stale RC link, the phone
  E-STOP latch, an operator CANCEL, and a stick override while RUNNING.
* PAUSE (an operator RESUME continues the route): the operator's PAUSE, a
  DRIVE_RTK leg that ended with the yard detour still off the centreline
  (``detour_off_centreline``), a waypoint-nav timeout, a gate pass abort,
  an active person stop hold, the
  charger inhibit, the pack guard, a segment that never started, a segment
  type this supervisor cannot run, an ``EXIT_INDOOR`` whose charger lead
  was not confirmed, a local-path or lock-run abort (including timeout),
  and a bridge verdict of ``STOP_HOLE`` / ``STOP_EDGE`` /
  ``STOP_OBSTACLE`` / ``STOP_UNSUPPORTED``.

While PAUSED the mission asks for ``HOLD_AUTONOMOUS``: stop driving but do
not hand control back, so the person hold stays intact and RESUME needs no
mode hop either. A stick override while PAUSED does not abort (the operator
may reposition by hand), but RESUME then requires neutral sticks again.

Phase 2 and Phase 3 legs
------------------------
``EXIT_INDOOR`` and ``ENTER_INDOOR`` emit ``START_LOCAL_PATH``. ``EXIT_INDOOR``
does not start unless ``charger_lead_unplugged_confirmed is True`` (exactly
the boolean, not a truthy stand-in); otherwise the mission pauses with
``start_refused:charger_lead_unplugged_not_confirmed``. ``LOCK_RUN`` emits
``START_LOCK_RUN`` with ``displacement_lock_enabled`` forced false, and pauses
if a caller reports it true. ``BRIDGE_CROSS`` emits ``START_BRIDGE_CROSS``
with ``detour_allowed`` false and ``allow_in_place_pivot`` false, and pauses
on the same tick a stop verdict, a detour, or an in-place pivot is reported.
A bridge with no positive ``distance_m`` pauses at once
(``bridge_missing_distance``) instead of creeping with no end.

``FOLLOW_ME`` is not a route mode. A hop into it is ``autonomy_lost`` and
the mission pauses. The controller also refuses to start follow-me while a
route is running or paused.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

from pi_app.control.route_schema import (
    BRIDGE_CROSS,
    DRIVE_RTK,
    ENTER_INDOOR,
    EXIT_INDOOR,
    GATE_PASS,
    LOCK_RUN,
    RouteSegment,
    RouteV2,
)

# Modes in which the protections are the full autonomous set. The indoor,
# lock-run and bridge legs are autonomous too: a hop through MANUAL between
# them is the failure this supervisor exists to prevent.
# FOLLOW_ME is not here. It is the operator's other autonomy. Entering it
# mid-route is autonomy_lost and the mission pauses to neutral.
AUTONOMOUS_MODES: tuple[str, ...] = (
    "WAYPOINT_NAV",
    "GATE_PASS",
    "EXIT_INDOOR",
    "ENTER_INDOOR",
    "LOCK_RUN",
    "BRIDGE_CROSS",
)

_BRIDGE_STOP_VERDICTS = frozenset({
    "STOP_HOLE",
    "STOP_EDGE",
    "STOP_OBSTACLE",
    "STOP_UNSUPPORTED",
})


class RouteMissionState(str, Enum):
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


class RouteMissionRequest(str, Enum):
    START = "start"
    PAUSE = "pause"
    RESUME = "resume"
    CANCEL = "cancel"
    OPERATOR_GO = "operator_go"


# Actions. Exactly one per tick, or None for "carry on, nothing to change".
ACTION_START_WAYPOINT_NAV = "START_WAYPOINT_NAV"
ACTION_START_GATE_WATCH = "START_GATE_WATCH"
ACTION_START_GATE_ALREADY_OPEN = "START_GATE_ALREADY_OPEN"
ACTION_SEND_GATE_GO = "SEND_GATE_GO"
ACTION_START_LOCAL_PATH = "START_LOCAL_PATH"
ACTION_START_LOCK_RUN = "START_LOCK_RUN"
ACTION_START_BRIDGE_CROSS = "START_BRIDGE_CROSS"
ACTION_HOLD_AUTONOMOUS = "HOLD_AUTONOMOUS"
ACTION_STOP_TO_MANUAL = "STOP_TO_MANUAL"

ACTIONS: tuple[str, ...] = (
    ACTION_START_WAYPOINT_NAV,
    ACTION_START_GATE_WATCH,
    ACTION_START_GATE_ALREADY_OPEN,
    ACTION_SEND_GATE_GO,
    ACTION_START_LOCAL_PATH,
    ACTION_START_LOCK_RUN,
    ACTION_START_BRIDGE_CROSS,
    ACTION_HOLD_AUTONOMOUS,
    ACTION_STOP_TO_MANUAL,
)
# The actions that start or continue an autonomous leg. None of them may be
# preceded by a hop through MANUAL while a route is RUNNING.
AUTONOMOUS_START_ACTIONS: tuple[str, ...] = (
    ACTION_START_WAYPOINT_NAV,
    ACTION_START_GATE_WATCH,
    ACTION_START_GATE_ALREADY_OPEN,
    ACTION_START_LOCAL_PATH,
    ACTION_START_LOCK_RUN,
    ACTION_START_BRIDGE_CROSS,
)

# Internal segment phases.
_PHASE_IDLE = "idle"
_PHASE_AWAITING_GO = "awaiting_operator_go"
_PHASE_RUNNING = "running"
_PHASE_PAUSED = "paused"
_PHASE_DONE = "done"


@dataclass(frozen=True)
class RouteMissionConfig:
    # A started leg must show its mode / gate state within this long, else the
    # start was refused somewhere and the mission pauses instead of waiting.
    start_grace_s: float = 3.0
    # Belt and braces over waypoint_nav's own timeout. 0 disables it.
    segment_timeout_s: float = 0.0
    # An active person stop hold pauses the route (the hold itself keeps the
    # robot stopped; the route does not resume behind the operator's back).
    pause_on_person_hold: bool = True
    # Relay a GO to the gate pass controller once it reports CONFIRM_OPEN with
    # an open and clear gate. The gate controller re-checks its own driving
    # gates on the GO tick.
    relay_gate_go: bool = True
    # While PAUSED, ask the caller to stay autonomous with zero drive.
    hold_autonomous_while_paused: bool = True


@dataclass(frozen=True)
class RouteMissionInput:
    now: float
    request: Optional[RouteMissionRequest] = None
    armed: bool = False
    rc_live: bool = False
    sticks_neutral: bool = True
    phone_estop: bool = False
    charger_inhibit: bool = False
    pack_guard_block: bool = False
    person_hold_active: bool = False
    active_mode: str = "MANUAL"
    waypoint_completed: bool = False
    waypoint_timed_out_reason: Optional[str] = None
    gate_pass_state: str = "IDLE"
    gate_pass_exit_reason: Optional[str] = None
    gate_pass_open_and_clear: bool = False
    # EXIT_INDOOR only. Exactly True counts. A truthy 1 or "yes" does not.
    charger_lead_unplugged_confirmed: Any = False
    # LocalPathController snapshot. The mission does not tick that controller.
    local_path_state: str = "IDLE"
    local_path_exit_reason: Optional[str] = None
    # LockRunController snapshot.
    lock_run_state: str = "IDLE"
    lock_run_exit_reason: Optional[str] = None
    lock_run_heading_locked: bool = False
    # What the lock-run caller actually enabled. True pauses the leg.
    displacement_lock_enabled: Optional[bool] = None
    # BridgeSupportAnalyzer corridor verdict (SAFE / STOP_*).
    bridge_verdict: Optional[str] = None
    bridge_completed: bool = False
    # Caller tried to pivot in place, or to leave the deck centreline.
    bridge_pivot: bool = False
    bridge_detour: bool = False
    # The controller reached the end of a DRIVE_RTK leg while a yard detour
    # was still off the centreline (the obstacle may be beside the chassis).
    # Any truthy value pauses (a stop flag fails closed); the next leg waits
    # for the operator's RESUME.
    detour_off_centreline: bool = False


@dataclass(frozen=True)
class RouteMissionOutput:
    state: RouteMissionState
    segment_index: int
    segment_id: Optional[str]
    segment_type: Optional[str]
    action: Optional[str]
    action_payload: dict = field(default_factory=dict)
    pause_reason: Optional[str] = None
    abort_reason: Optional[str] = None
    awaiting_operator_go: bool = False
    status: dict = field(default_factory=dict)


def _coerce_request(value: Any) -> Optional[RouteMissionRequest]:
    if value is None:
        return None
    if isinstance(value, RouteMissionRequest):
        return value
    try:
        return RouteMissionRequest(str(value).lower())
    except ValueError:
        return None


def _num(value: Any) -> Optional[float]:
    """A finite float, else None. Never raises."""
    if isinstance(value, bool):
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (bool, str, int)):
        return value
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    return str(value)


class RouteMission:
    """Tick-driven supervisor over one validated route_v2."""

    def __init__(self, route: RouteV2, cfg: Optional[RouteMissionConfig] = None) -> None:
        if not isinstance(route, RouteV2) or not route.segments:
            raise ValueError("RouteMission needs a validated RouteV2 with segments")
        self._route = route
        self._cfg = cfg if cfg is not None else RouteMissionConfig()
        self._state = RouteMissionState.IDLE
        self._index = 0
        self._phase = _PHASE_IDLE
        self._segment_started_at: Optional[float] = None
        self._now: Optional[float] = None
        self._mode_seen = False
        self._gate_seen_active = False
        self._operator_go = False
        self._gate_go_sent = 0
        self._pause_reason: Optional[str] = None
        self._abort_reason: Optional[str] = None
        self._refused: Optional[str] = None
        self._completed: list[str] = []

    # ---------------------------------------------------------------- state

    @property
    def state(self) -> RouteMissionState:
        return self._state

    @property
    def segment_index(self) -> int:
        return self._index

    @property
    def awaiting_operator_go(self) -> bool:
        return self._state is RouteMissionState.RUNNING and self._phase == _PHASE_AWAITING_GO

    def _segment(self) -> Optional[RouteSegment]:
        if 0 <= self._index < len(self._route.segments):
            return self._route.segments[self._index]
        return None

    def _elapsed(self) -> float:
        if self._now is None or self._segment_started_at is None:
            return 0.0
        return max(0.0, self._now - self._segment_started_at)

    # --------------------------------------------------------------- output

    def _out(
        self,
        action: Optional[str] = None,
        payload: Optional[dict] = None,
    ) -> RouteMissionOutput:
        seg = self._segment()
        return RouteMissionOutput(
            state=self._state,
            segment_index=self._index,
            segment_id=seg.id if seg is not None else None,
            segment_type=seg.type if seg is not None else None,
            action=action,
            action_payload=_json_safe(payload or {}),
            pause_reason=self._pause_reason,
            abort_reason=self._abort_reason,
            awaiting_operator_go=self.awaiting_operator_go,
            status=self.snapshot(action),
        )

    def snapshot(self, action: Optional[str] = None) -> dict:
        seg = self._segment()
        return _json_safe({
            "route": self._route.name,
            "state": self._state.value,
            "phase": self._phase,
            "segment_index": self._index,
            "segment_total": len(self._route.segments),
            "segment_id": seg.id if seg is not None else None,
            "segment_type": seg.type if seg is not None else None,
            "segment_elapsed_s": round(self._elapsed(), 3),
            "action": action,
            "awaiting_operator_go": self.awaiting_operator_go,
            "pause_reason": self._pause_reason,
            "abort_reason": self._abort_reason,
            "refused": self._refused,
            "gate_go_sent": self._gate_go_sent,
            "completed_segments": list(self._completed),
        })

    # -------------------------------------------------------------- the tick

    def tick(self, inp: RouteMissionInput) -> RouteMissionOutput:
        req = _coerce_request(inp.request)
        self._now = _num(inp.now)
        self._refused = None

        if self._state in (RouteMissionState.COMPLETE, RouteMissionState.ABORTED):
            if req is not RouteMissionRequest.START:
                return self._out()
            self._reset_run()

        if self._state is RouteMissionState.IDLE:
            if req is not RouteMissionRequest.START:
                return self._out()
            refusal = self._blocks(inp)
            if refusal is not None:
                self._refused = f"start_refused:{refusal}"
                return self._out()
            self._state = RouteMissionState.RUNNING
            self._index = 0
            self._pause_reason = None
            self._abort_reason = None
            self._completed = []
            return self._begin_segment(inp, req)

        # RUNNING or PAUSED: the operator must still be in control.
        abort = self._abort_check(inp, req)
        if abort is not None:
            return self._abort(abort)

        if self._state is RouteMissionState.PAUSED:
            if req is RouteMissionRequest.RESUME:
                refusal = self._blocks(inp)
                if refusal is not None:
                    self._refused = f"resume_refused:{refusal}"
                    return self._hold_paused()
                self._state = RouteMissionState.RUNNING
                self._pause_reason = None
                return self._begin_segment(inp, req)
            return self._hold_paused()

        pause = self._pause_check(inp, req)
        if pause is not None:
            return self._pause(pause)
        return self._run_segment(inp, req)

    # ------------------------------------------------------------- guards

    def _blocks(self, inp: RouteMissionInput) -> Optional[str]:
        """Why a START or a RESUME must not happen now, else None."""
        if not inp.armed:
            return "not_armed"
        if not inp.rc_live:
            return "rc_link_stale"
        if not inp.sticks_neutral:
            return "sticks_not_neutral"
        if inp.phone_estop:
            return "phone_estop"
        if inp.charger_inhibit:
            return "charger_inhibit"
        if inp.pack_guard_block:
            return "pack_guard_block"
        if inp.person_hold_active:
            return "person_hold_active"
        if self._now is None:
            return "clock_invalid"
        return None

    def _abort_check(
        self, inp: RouteMissionInput, req: Optional[RouteMissionRequest]
    ) -> Optional[str]:
        if req is RouteMissionRequest.CANCEL:
            return "cancel"
        if not inp.armed:
            return "disarmed"
        if inp.phone_estop:
            return "phone_estop"
        if not inp.rc_live:
            return "rc_link_lost"
        # A stick override while RUNNING is the operator taking the robot
        # back. While PAUSED the sticks are theirs to use; RESUME checks
        # neutral again.
        if self._state is RouteMissionState.RUNNING and not inp.sticks_neutral:
            return "stick_override"
        return None

    def _pause_check(
        self, inp: RouteMissionInput, req: Optional[RouteMissionRequest]
    ) -> Optional[str]:
        if req is RouteMissionRequest.PAUSE:
            return "operator_pause"
        # Before any segment logic: a finished DRIVE_RTK leg must not hand
        # over to the next leg on this tick (no auto-release, no timer).
        if inp.detour_off_centreline:
            return "detour_off_centreline"
        if inp.charger_inhibit:
            return "charger_inhibit"
        if inp.pack_guard_block:
            return "pack_guard_block"
        if self._cfg.pause_on_person_hold and inp.person_hold_active:
            return "person_hold"
        if self._now is None:
            return "clock_invalid"
        if self._cfg.segment_timeout_s > 0.0 and self._elapsed() > self._cfg.segment_timeout_s:
            return "segment_timeout"
        return None

    # --------------------------------------------------------- transitions

    def _reset_run(self) -> None:
        self._state = RouteMissionState.IDLE
        self._index = 0
        self._phase = _PHASE_IDLE
        self._segment_started_at = None
        self._mode_seen = False
        self._gate_seen_active = False
        self._operator_go = False
        self._gate_go_sent = 0
        self._pause_reason = None
        self._abort_reason = None
        self._completed = []

    def _pause(self, reason: str) -> RouteMissionOutput:
        self._state = RouteMissionState.PAUSED
        self._phase = _PHASE_PAUSED
        self._pause_reason = str(reason)
        return self._hold_paused()

    def _hold_paused(self) -> RouteMissionOutput:
        if not self._cfg.hold_autonomous_while_paused:
            return self._out()
        return self._out(
            ACTION_HOLD_AUTONOMOUS,
            {"reason": self._pause_reason, "paused": True},
        )

    def _abort(self, reason: str) -> RouteMissionOutput:
        self._state = RouteMissionState.ABORTED
        self._phase = _PHASE_DONE
        self._abort_reason = str(reason)
        self._pause_reason = None
        return self._out(ACTION_STOP_TO_MANUAL, {"reason": self._abort_reason})

    # ----------------------------------------------------------- segments

    def _begin_segment(
        self, inp: RouteMissionInput, req: Optional[RouteMissionRequest]
    ) -> RouteMissionOutput:
        """Start (or restart) the segment at the current index on THIS tick.

        Called from START, from RESUME and from the tick that finishes the
        previous segment, which is what keeps a segment boundary free of a
        MANUAL hop.
        """
        seg = self._segment()
        if seg is None:
            return self._finish()
        self._segment_started_at = self._now
        self._mode_seen = False
        self._gate_seen_active = False
        self._gate_go_sent = 0
        self._operator_go = False
        self._phase = _PHASE_RUNNING

        if not seg.executable:
            return self._pause(f"unsupported_segment:{seg.type}")

        if seg.type == DRIVE_RTK:
            return self._out(ACTION_START_WAYPOINT_NAV, self._waypoint_payload(seg))

        if seg.type == GATE_PASS:
            if seg.start_mode == "operator" and req is not RouteMissionRequest.OPERATOR_GO:
                self._phase = _PHASE_AWAITING_GO
                return self._out(
                    ACTION_HOLD_AUTONOMOUS,
                    {"segment_id": seg.id, "reason": "awaiting_operator_go"},
                )
            return self._start_gate(inp, seg)

        if seg.type in (EXIT_INDOOR, ENTER_INDOOR):
            return self._begin_local(inp, seg)

        if seg.type == LOCK_RUN:
            return self._begin_lock(seg, inp)

        if seg.type == BRIDGE_CROSS:
            return self._begin_bridge(inp, seg)

        return self._pause(f"unsupported_segment:{seg.type}")

    def _start_gate(self, inp: RouteMissionInput, seg: RouteSegment) -> RouteMissionOutput:
        self._phase = _PHASE_RUNNING
        self._operator_go = True
        self._segment_started_at = self._now
        already_open = bool(inp.gate_pass_open_and_clear)
        action = (
            ACTION_START_GATE_ALREADY_OPEN if already_open else ACTION_START_GATE_WATCH
        )
        return self._out(action, self._gate_payload(seg, already_open))

    def _run_segment(
        self, inp: RouteMissionInput, req: Optional[RouteMissionRequest]
    ) -> RouteMissionOutput:
        seg = self._segment()
        if seg is None:
            return self._finish()
        if not seg.executable:
            return self._pause(f"unsupported_segment:{seg.type}")
        if seg.type == DRIVE_RTK:
            return self._run_drive(inp, seg)
        if seg.type == GATE_PASS:
            return self._run_gate(inp, req, seg)
        if seg.type in (EXIT_INDOOR, ENTER_INDOOR):
            return self._run_local(inp, seg)
        if seg.type == LOCK_RUN:
            return self._run_lock(inp)
        if seg.type == BRIDGE_CROSS:
            return self._run_bridge(inp)
        return self._pause(f"unsupported_segment:{seg.type}")

    def _run_drive(self, inp: RouteMissionInput, seg: RouteSegment) -> RouteMissionOutput:
        mode = str(inp.active_mode or "").upper()
        if mode == "WAYPOINT_NAV":
            self._mode_seen = True

        if inp.waypoint_timed_out_reason:
            return self._pause(f"waypoint_timeout:{inp.waypoint_timed_out_reason}")
        if inp.waypoint_completed:
            return self._advance(inp)
        if self._mode_seen and mode not in AUTONOMOUS_MODES:
            return self._pause(f"autonomy_lost:{mode or 'unknown'}")
        if not self._mode_seen and self._elapsed() > self._cfg.start_grace_s:
            return self._pause("waypoint_start_refused")
        return self._out()

    def _run_gate(
        self,
        inp: RouteMissionInput,
        req: Optional[RouteMissionRequest],
        seg: RouteSegment,
    ) -> RouteMissionOutput:
        if self._phase == _PHASE_AWAITING_GO:
            if req is RouteMissionRequest.OPERATOR_GO:
                return self._start_gate(inp, seg)
            return self._out(
                ACTION_HOLD_AUTONOMOUS,
                {"segment_id": seg.id, "reason": "awaiting_operator_go"},
            )

        gate = str(inp.gate_pass_state or "").upper()
        if gate not in ("", "IDLE"):
            self._gate_seen_active = True

        if gate == "COMPLETE":
            return self._advance(inp)
        if gate == "ABORTED":
            return self._pause(f"gate_abort:{inp.gate_pass_exit_reason or 'unknown'}")
        if gate in ("", "IDLE"):
            if self._gate_seen_active:
                # GatePassController turns COMPLETE / ABORTED back into IDLE on
                # the tick after, so a missed edge is read from its exit reason
                # and anything but a finished pass fails closed.
                reason = str(inp.gate_pass_exit_reason or "")
                if reason == "complete":
                    return self._advance(inp)
                return self._pause(f"gate_abort:{reason or 'gate_lost'}")
            if self._elapsed() > self._cfg.start_grace_s:
                return self._pause("gate_start_refused")
            return self._out()
        if (
            gate == "CONFIRM_OPEN"
            and self._cfg.relay_gate_go
            and inp.gate_pass_open_and_clear
        ):
            self._gate_go_sent += 1
            return self._out(ACTION_SEND_GATE_GO, {"segment_id": seg.id})
        return self._out()

    def _advance(self, inp: RouteMissionInput) -> RouteMissionOutput:
        seg = self._segment()
        if seg is not None:
            self._completed.append(seg.id)
        self._index += 1
        if self._index >= len(self._route.segments):
            return self._finish()
        # The SAME tick starts the next leg: no MANUAL in between. The tick's
        # request and the finished leg's completion edges are not carried
        # over: an operator-gated gate needs its own fresh OPERATOR_GO, and a
        # new gate leg always starts from WATCH. The charger-lead confirm is
        # world state, not a completion edge, so an indoor leg later in the
        # route still sees it.
        carried = RouteMissionInput(
            now=self._now if self._now is not None else 0.0,
            charger_lead_unplugged_confirmed=(
                inp.charger_lead_unplugged_confirmed is True
            ),
        )
        return self._begin_segment(carried, None)

    def _begin_local(self, inp: RouteMissionInput, seg: RouteSegment) -> RouteMissionOutput:
        refused = self._local_start_block(inp, seg)
        if refused is not None:
            return self._pause(refused)
        return self._out(ACTION_START_LOCAL_PATH, self._local_payload(seg, inp))

    def _local_start_block(
        self, inp: RouteMissionInput, seg: RouteSegment
    ) -> Optional[str]:
        if seg.type == EXIT_INDOOR and inp.charger_lead_unplugged_confirmed is not True:
            return "start_refused:charger_lead_unplugged_not_confirmed"
        if seg.distance_m is None:
            return "local_path_params:distance_m"
        return None

    def _run_local(self, inp: RouteMissionInput, seg: RouteSegment) -> RouteMissionOutput:
        refused = self._local_start_block(inp, seg)
        if refused is not None:
            return self._pause(refused)
        state = str(inp.local_path_state or "").upper()
        if state == "ABORTED":
            return self._pause(inp.local_path_exit_reason or "local_path_abort")
        if state == "COMPLETE":
            return self._advance(inp)
        if state == "HOLDING":
            return self._pause(inp.local_path_exit_reason or "local_path_hold")
        mode = str(inp.active_mode or "").upper()
        # The mode name is not evidence the leg started. IDLE past the grace
        # period means the controller refused and never said so.
        if state == "RUNNING":
            self._mode_seen = True
        if self._mode_seen and mode not in AUTONOMOUS_MODES:
            return self._pause(f"autonomy_lost:{mode or 'unknown'}")
        if not self._mode_seen and self._elapsed() > self._cfg.start_grace_s:
            return self._pause("local_path_start_refused")
        return self._out()

    def _begin_lock(self, seg: RouteSegment, inp: RouteMissionInput) -> RouteMissionOutput:
        if inp.displacement_lock_enabled is True:
            return self._pause("displacement_lock_enabled")
        return self._out(ACTION_START_LOCK_RUN, self._lock_payload(seg))

    def _run_lock(self, inp: RouteMissionInput) -> RouteMissionOutput:
        # The displacement lock is not a mode we can resume into.
        if inp.displacement_lock_enabled is True:
            return self._pause("displacement_lock_enabled")
        state = str(inp.lock_run_state or "").upper()
        if state == "ABORTED":
            return self._pause(inp.lock_run_exit_reason or "lock_run_abort")
        if inp.lock_run_heading_locked is True or state == "COMPLETE":
            return self._advance(inp)
        if state == "HOLDING":
            return self._pause("lock_run_hold")
        mode = str(inp.active_mode or "").upper()
        if state in ("WAITING_RTK", "DRIVING"):
            self._mode_seen = True
        if self._mode_seen and mode not in AUTONOMOUS_MODES:
            return self._pause(f"autonomy_lost:{mode or 'unknown'}")
        if not self._mode_seen and self._elapsed() > self._cfg.start_grace_s:
            return self._pause("lock_run_start_refused")
        return self._out()

    def _bridge_distance_fault(self, seg: Optional[RouteSegment]) -> Optional[str]:
        """A deck leg with no positive length would creep until something else stops it."""
        if seg is None or seg.type != BRIDGE_CROSS:
            return None
        dist = seg.distance_m
        if dist is None:
            return "bridge_missing_distance"
        try:
            value = float(dist)
        except (TypeError, ValueError):
            return "bridge_missing_distance"
        if not math.isfinite(value) or value <= 0.0:
            return "bridge_missing_distance"
        return None

    def _bridge_fault(self, inp: RouteMissionInput) -> Optional[str]:
        verdict = str(inp.bridge_verdict or "").upper()
        if verdict in _BRIDGE_STOP_VERDICTS:
            return verdict
        if verdict not in ("", "SAFE"):
            return f"bridge_verdict:{verdict}"
        if inp.bridge_pivot is True:
            return "bridge_pivot"
        if inp.bridge_detour is True:
            return "bridge_detour"
        return None

    def _begin_bridge(self, inp: RouteMissionInput, seg: RouteSegment) -> RouteMissionOutput:
        missing = self._bridge_distance_fault(seg)
        if missing is not None:
            return self._pause(missing)
        fault = self._bridge_fault(inp)
        if fault is not None:
            return self._pause(fault)
        return self._out(ACTION_START_BRIDGE_CROSS, self._bridge_payload(seg))

    def _run_bridge(self, inp: RouteMissionInput) -> RouteMissionOutput:
        missing = self._bridge_distance_fault(self._segment())
        if missing is not None:
            return self._pause(missing)
        fault = self._bridge_fault(inp)
        if fault is not None:
            return self._pause(fault)
        verdict = str(inp.bridge_verdict or "").upper()
        if inp.bridge_completed is True and verdict in ("", "SAFE"):
            return self._advance(inp)
        mode = str(inp.active_mode or "").upper()
        if verdict == "SAFE":
            self._mode_seen = True
        if self._mode_seen and mode not in AUTONOMOUS_MODES:
            return self._pause(f"autonomy_lost:{mode or 'unknown'}")
        if not self._mode_seen and self._elapsed() > self._cfg.start_grace_s:
            return self._pause("bridge_start_refused")
        return self._out()

    def _finish(self) -> RouteMissionOutput:
        self._state = RouteMissionState.COMPLETE
        self._phase = _PHASE_DONE
        self._index = len(self._route.segments)
        self._pause_reason = None
        self._abort_reason = None
        return self._out(
            ACTION_STOP_TO_MANUAL,
            {"reason": "route_complete", "route": self._route.name},
        )

    # ----------------------------------------------------------- payloads

    def _waypoint_payload(self, seg: RouteSegment) -> dict:
        return {
            "segment_id": seg.id,
            "waypoints": [wp.to_json() for wp in seg.waypoints],
            "arrive_heading_deg": seg.arrive_heading_deg,
            "max_speed_byte": seg.max_speed_byte,
            "arrival_radius_m": seg.arrival_radius_m,
        }

    def _local_payload(self, seg: RouteSegment, inp: RouteMissionInput) -> dict:
        return {
            "segment_id": seg.id,
            "kind": seg.type,
            "distance_m": seg.distance_m,
            "heading_deg": seg.heading_deg,
            "path_xy": [list(pt) for pt in seg.path_xy],
            "charger_lead_unplugged_confirmed": (
                inp.charger_lead_unplugged_confirmed is True
            ),
        }

    def _lock_payload(self, seg: RouteSegment) -> dict:
        # Forced off in the action. A stored false on the segment cannot
        # turn it on, and there is no field that turns it on.
        return {
            "segment_id": seg.id,
            "displacement_lock_enabled": False,
        }

    def _bridge_payload(self, seg: RouteSegment) -> dict:
        # Detour and in-place pivot are not available on the deck. The
        # payload says so even when the file left the keys off.
        return {
            "segment_id": seg.id,
            "waypoints": [wp.to_json() for wp in seg.waypoints],
            "distance_m": seg.distance_m,
            "detour_allowed": False,
            "allow_in_place_pivot": False,
        }

    def _gate_payload(self, seg: RouteSegment, already_open: bool) -> dict:
        return {
            "segment_id": seg.id,
            "gate_kind": seg.gate_kind,
            "start_mode": seg.start_mode,
            "stage_lat": seg.stage_lat,
            "stage_lon": seg.stage_lon,
            "stage_heading_deg": seg.stage_heading_deg,
            "clear_lat": seg.clear_lat,
            "clear_lon": seg.clear_lon,
            "already_open": already_open,
        }
