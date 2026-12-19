"""Phone teleop: fail-safe session manager + server-side deadman watchdog.

TRANCHE 1 — the fail-safe core (not the pretty UI; that's tranche 2).

Kevin's requirement: a phone-browser driver that is *fail-safe* — if internet/
wifi drop, the robot stops. The whole point of this module is that stopping is
enforced by the **server**, in a dedicated watchdog loop, NOT by anything the
phone or the WebSocket handler does. A dead WS handler thread, a slept phone, a
dropped wifi link, a crashed browser tab — all converge on the same code path:
no fresh heartbeat → motor neutral immediately. A gap under a few seconds
pauses the session (link hold) until the stick is explicitly neutral again;
a link that stays dead, a disconnect, an e-stop, or an explicit disarm
fully disarms it.

Architecture / how this slots UNDER existing RC authority
---------------------------------------------------------
The real motor command path is the main control loop in ``pi_app/app/main.py``:

    rc = rc_reader.get_state()
    bt_override = <read /tmp/wall_e_bt_latest.json if fresh within 600 ms>
    cmd = controller.process(rc, bt_override_bytes=bt_override)  # -> set_tracks

``controller.process`` already gates EVERYTHING through RC: an RC-stale watchdog,
``update_safety`` (ch3 disarm / ch5 e-stop latch), and a final
``if not is_armed: left = right = NEUTRAL`` (controller.py:898). So phone teleop
physically cannot move the robot unless RC keeps it armed. We do not change that.

This module is purely an additional, *tighter* fail-safe ON TOP of that existing
file channel:

  * The legacy ``/api/teleop`` endpoint used to write the same override file
    with a 600 ms freshness window — a crude deadman (fall back to RC after
    600 ms) with no arming ceremony, no e-stop latch, no speed cap, no stale
    guard, and no explicit re-arm, on the SAME unauth Flask app and routing
    around every guard below. It has since been retired (410 Gone in
    ``oak_viewer.py``) because it shared this module's override file with no
    coordination — last-writer-wins let it fight ``/drive`` or drive
    unsupervised under a latched ``/drive`` e-stop. Use ``/drive`` or the REST
    mirror below instead.
  * ``TeleopSession`` owns a 500 ms server-side deadman, an arming ceremony, a
    latched e-stop, a speed cap, and a stale-command guard.
  * The **watchdog thread is the sole writer** to the command sink. The WS / REST
    handlers only mutate session state (last heartbeat, intent, seq). If the
    handler thread dies, the watchdog still runs and trips the deadman.

Defense in depth on a deadman trip (500 ms) and on a full disarm:
  1. Belt: the watchdog writes NEUTRAL bytes to the override file immediately.
  2. Suspenders: it then stops writing, so the file goes stale and the main loop
     drops ``bt_override`` to ``None`` within 600 ms → RC regains authority.
Both independently bring the robot to a stop. A transient gap (link hold)
does the same neutral-then-quiet stop but keeps the session armed-paused so
a fresh heartbeat plus an explicit neutral stick can resume. It never writes
a drive command on a stale heartbeat.

The core ``TeleopSession`` has **no Flask dependency** so it is unit-testable with
a mock motor sink and an injected clock. The Flask/WebSocket layer below is a
thin adapter.
"""

from __future__ import annotations

import collections
import json
import logging
import math
import re
import threading
import time
from pathlib import Path
from typing import Callable, Optional, Tuple

from pi_app.app import phone_override as _phone_override
from pi_app.control.mapping import CENTER_OUTPUT_VALUE
from pi_app.io.bt_proto import floats_to_bytes

logger = logging.getLogger(__name__)

# Default speed caps applied server-side to the normalized [-1, 1] track values.
DEFAULT_SPEED_CAPS = {"slow": 0.3, "normal": 0.6, "fast": 1.0}
DEFAULT_SPEED_LEVEL = "slow"

# Fail-safe timing.
# 500 ms: still strictly under the controller's 600 ms phone-override window.
# Outdoor Wi-Fi at the red gate (2026-12-13) delivered 100 ms heartbeats
# 256-309 ms late; 250 ms tripped on that jitter. 500 ms absorbs a 310 ms
# gap and still trips a 520 ms gap.
DEADMAN_TIMEOUT_S = 0.50   # >500 ms without a heartbeat while armed -> neutral now
# Outdoor Wi-Fi (Pixel, 2026-12-13) drops packets for well under a second.
# Hold the session armed-but-neutral across those blips. A link that stays
# dead this long is a real loss: full disarm, press-and-hold ARM to come back.
DEADMAN_DISARM_TIMEOUT_S = 5.0
STICK_NEUTRAL_EPS = 1e-6   # stick must be explicitly released, not "almost"
STALE_COMMAND_S = 0.30     # drive commands older than this (by client clock) dropped
ARM_HOLD_MIN_MS = 500      # UI press-and-hold floor before an arm message is honored
WATCHDOG_HZ = 50.0         # watchdog tick rate (20 ms) — comfortably tighter than 500 ms

# Heartbeat gap log (diagnosis only, 2026-12-06; it never changes the deadman).
HB_GAP_LOG_S = 0.15            # log a gap this long between two messages of the armed driver
HB_GAP_LOG_MAX_PER_MIN = 30    # gaps under the deadman limit: at most this many lines a minute
_HB_GAP_PHONE_SHARE = 0.7      # phone-clock gap of this share of the gap: the phone sent late
_ARRIVAL_CLIENTS_MAX = 8       # clients remembered for the gap log


class TeleopSession:
    """Fail-safe state machine for one phone-teleop session.

    Thread-safe. All public methods take an optional ``now`` (monotonic seconds)
    so tests can drive the clock deterministically; production passes the real
    ``now_fn`` at construction and lets the watchdog supply ``now``.

    The sink ``command_sink(left_byte, right_byte)`` is the ONLY way motor
    commands leave this object. In production it writes the override file; in
    tests it is a mock motor's ``set_tracks``.
    """

    def __init__(
        self,
        *,
        command_sink: Callable[[int, int], None],
        rc_state_provider: Optional[Callable[[], Optional[Tuple[bool, bool]]]] = None,
        now_fn: Callable[[], float] = time.monotonic,
        deadman_timeout_s: float = DEADMAN_TIMEOUT_S,
        deadman_disarm_timeout_s: float = DEADMAN_DISARM_TIMEOUT_S,
        hb_gap_log_s: float = HB_GAP_LOG_S,
        stale_command_s: float = STALE_COMMAND_S,
        arm_hold_min_ms: int = ARM_HOLD_MIN_MS,
        require_rc_arm: bool = True,
        speed_caps: Optional[dict] = None,
    ) -> None:
        self._sink = command_sink
        # rc_state_provider() -> (rc_armed: bool, rc_estop: bool) | None
        #   None  => RC state unknown (e.g. no telemetry yet) -> do not force-disarm.
        self._rc_state_provider = rc_state_provider
        self._now = now_fn
        self._deadman_s = float(deadman_timeout_s)
        self._deadman_disarm_s = float(deadman_disarm_timeout_s)
        self._stale_s = float(stale_command_s)
        self._arm_hold_min_ms = int(arm_hold_min_ms)
        self._require_rc_arm = bool(require_rc_arm)
        self._caps = dict(speed_caps or DEFAULT_SPEED_CAPS)

        self._lock = threading.RLock()
        # ---- session state ----
        self.armed: bool = False
        self.estop_latched: bool = False
        self._estop_latched_at: float = 0.0   # journal only
        self._estop_sources: set = set()      # links that delivered this press
        # Armed-paused after a short heartbeat gap: motors stay neutral until
        # a fresh heartbeat AND an explicit (0, 0) stick. Not a full disarm.
        self.link_hold: bool = False
        self._link_hold_fresh: bool = False  # heartbeat arrived while held
        self.speed_level: str = DEFAULT_SPEED_LEVEL
        self.tripped_reason: Optional[str] = None
        self._last_hb: float = 0.0          # monotonic of last heartbeat/accepted drive
        self._last_seq: int = -1            # last accepted drive sequence number
        self._max_client_ts: float = float("-inf")  # newest client timestamp (ms) seen
        self._intent: Tuple[float, float] = (0.0, 0.0)  # last commanded (left_f, right_f)
        self._driving: bool = False         # are we actively writing drive bytes?
        self._last_echo_ts: Optional[float] = None  # last client ts, echoed for RTT calc
        # ---- single-driver lock (DEFECT-1) ----
        # Exactly one client may hold the session armed. The client that completes
        # the arm ceremony becomes the driver; arm/drive from any other client is
        # refused. e-stop is accepted from ANY client (never lock out a stop). The
        # lock is released on driver disconnect, full deadman disarm, disarm,
        # or e-stop. A transient link hold keeps the same driver.
        # A None driver id means "no one holds the lock" (bench/single-client).
        self._driver_id: Optional[str] = None
        # ---- e-stop physical re-arm gate (DEFECT-4) ----
        # When RC state has ever been observed, a latched e-stop is cleared from
        # the browser only AFTER an RC ch3 cycle (rc_armed False->True). In bench
        # mode (no RC ever seen) the two-tap browser clear remains.
        self._rc_ever_seen: bool = False         # provider has ever returned non-None
        self._rc_saw_disarm_since_estop: bool = False  # saw rc_armed False post-estop
        self._rc_rearm_since_estop: bool = False       # observed False->True post-estop
        # ---- heartbeat gap log (diagnosis only; see _note_arrival) ----
        # client id -> (arrival monotonic s, phone clock ms or None, live), where
        # live = the session was armed with this client as the driver.
        self._hb_gap_log_s = float(hb_gap_log_s)
        self._arrivals: dict = {}
        self._gap_log_times: collections.deque = collections.deque(
            maxlen=HB_GAP_LOG_MAX_PER_MIN)
        self._gap_log_skipped = 0
        self._gap_log_broken = False
        # ---- watchdog thread ----
        self._wd_thread: Optional[threading.Thread] = None
        self._wd_stop = threading.Event()

    # -- arming ceremony ----------------------------------------------------

    def arm(self, *, rc_in_hand: bool = False, hold_ms: int = 0,
            client_id: Optional[str] = None,
            now: Optional[float] = None) -> Tuple[bool, str]:
        """Attempt to arm the phone session.

        Refuses while the e-stop is latched. Requires the robot to be RC-armed,
        OR an explicit ``rc_in_hand`` confirmation ("RC is in my hand"). A phone
        on the LAN therefore can never arm-and-drive with zero ceremony: it needs
        the press-and-hold (``hold_ms``) AND either RC already armed or the
        explicit confirmation. (The downstream controller RC gate applies
        regardless — teleop still cannot move the robot unless RC keeps it armed.)

        Single-driver lock (DEFECT-1): if another client already holds the driver
        lock, a different ``client_id`` is refused with ``"not_driver"``. The
        client that successfully arms becomes (or remains) the driver. A ``None``
        ``client_id`` leaves the lock untouched (bench / single-client).
        """
        with self._lock:
            now = self._now() if now is None else now
            # Driver lock: a different client cannot arm over the current driver.
            if (client_id is not None and self._driver_id is not None
                    and client_id != self._driver_id):
                return False, "not_driver"
            if self.estop_latched:
                return False, "estop_latched"
            if hold_ms < self._arm_hold_min_ms:
                return False, "hold_too_short"
            if self._require_rc_arm and not rc_in_hand:
                rc = self._read_rc_state()
                # rc is (rc_armed, rc_estop) or None (unknown).
                if rc is None or not rc[0] or rc[1]:
                    return False, "rc_not_armed"
            self.armed = True
            # Press-and-hold while only paused must not skip the neutral-stick
            # gate (that would lurch). A real arm follows a full disarm, which
            # has already cleared link_hold.
            if self.link_hold:
                self.tripped_reason = "link_hold"
            else:
                self.link_hold = False
                self._link_hold_fresh = False
                self.tripped_reason = None
            self._last_hb = now          # grace: first watchdog tick won't trip
            self._last_seq = -1
            self._max_client_ts = float("-inf")
            self._intent = (0.0, 0.0)
            # The client that completes the ceremony owns the driver lock.
            if client_id is not None:
                self._driver_id = client_id
            return True, "armed"

    def disarm(self, reason: str = "user", *, client_id: Optional[str] = None) -> None:
        with self._lock:
            self._full_disarm(reason)

    # -- e-stop (latched) ---------------------------------------------------

    def estop(self, *, client_id: Optional[str] = None,
              source: Optional[str] = None) -> None:
        """Server-side latched e-stop: neutral + disarm + latch.

        Accepted from ANY client (never lock out a stop). Independent of the RC
        ch5 e-stop. The latch survives reconnects and is cleared only by
        ``clear_estop`` (subject to the physical re-arm gate when RC is present)
        followed by a fresh ``arm``.

        ``source`` names the link that carried the press (``wifi``, ``bt``,
        ``rest``) for the journal only; it never changes what the press does.
        Journal (2026-12-17): one WARNING line when the press latches, and one
        line the first time each other link delivers the same press while it
        stands (the phone repeats the press on every link until it sees the
        latch), so a field log shows which link carried the stop first.
        """
        with self._lock:
            now = self._now()
            src = source or "unknown"
            if not self.estop_latched:
                self._estop_latched_at = now
                self._estop_sources = {src}
                logger.warning("teleop E-STOP pressed: latched (link %s, client %s)",
                               src, client_id or "-")
            elif src not in self._estop_sources:
                self._estop_sources.add(src)
                logger.warning("teleop E-STOP press also arrived via %s, %.0f ms "
                               "after the latch (client %s)", src,
                               (now - self._estop_latched_at) * 1000.0,
                               client_id or "-")
            self.estop_latched = True
            # Reset the physical re-arm tracking: a clear now requires a fresh
            # RC ch3 cycle (False then True) observed AFTER this e-stop.
            self._rc_saw_disarm_since_estop = False
            self._rc_rearm_since_estop = False
            self._full_disarm("estop")

    def clear_estop(self, *, source: Optional[str] = None) -> Tuple[bool, str]:
        """Dismiss the latched e-stop. Does NOT re-arm — arm() must be called.

        Physical re-arm gate (DEFECT-4): when RC state has ever been observed,
        the latch is "latched until physical re-arm" — clear is REFUSED until an
        RC ch3 cycle (rc_armed False->True) has been seen since the e-stop. In
        bench mode (no RC ever observed) the two-tap browser clear remains.

        Returns ``(ok, reason)``.
        """
        with self._lock:
            if not self.estop_latched:
                return True, "not_latched"
            if self._rc_ever_seen and not self._rc_rearm_since_estop:
                # RC is the authority; require the physical ch3 re-arm cycle.
                logger.warning("teleop E-STOP clear refused: cycle RC ch3 first "
                               "(link %s)", source or "unknown")
                return False, "cycle_rc_ch3"
            logger.warning("teleop E-STOP cleared (link %s); ARM is needed to drive",
                           source or "unknown")
            self.estop_latched = False
            if self.tripped_reason == "estop":
                self.tripped_reason = None
            return True, "cleared"

    # -- inputs from the phone ---------------------------------------------

    def heartbeat(self, *, client_ts: Optional[float] = None,
                  client_id: Optional[str] = None,
                  now: Optional[float] = None) -> None:
        """Liveness ping. Refreshes the deadman only while armed.

        After a full disarm, heartbeats keep arriving but do NOT re-arm —
        re-arm requires an explicit ``arm`` message. During link hold a
        heartbeat marks the link fresh again; it does not by itself allow
        drive commands. The stick must also be seen at neutral.

        Driver lock (DEFECT-1): only the driver's heartbeat refreshes the
        deadman; a non-driver heartbeat must not keep someone else's armed
        session alive. RTT echo is still recorded for any client.
        """
        with self._lock:
            now = self._now() if now is None else now
            self._note_arrival(client_id, client_ts, now)
            if client_ts is not None:
                self._last_echo_ts = client_ts
            if (client_id is not None and self._driver_id is not None
                    and client_id != self._driver_id):
                return
            if self.armed and not self.estop_latched:
                self._last_hb = now
                if self.link_hold:
                    self._link_hold_fresh = True

    def drive(self, *, left_f: float, right_f: float, seq: Optional[int] = None,
              client_ts: Optional[float] = None, client_id: Optional[str] = None,
              now: Optional[float] = None, stale: bool = False) -> str:
        """Apply a drive intent (also serves as a heartbeat when accepted).

        Stale-command guard: a command whose ``seq`` is not strictly greater than
        the last accepted seq is dropped (out-of-order). A command whose
        ``client_ts`` is older than the newest seen client timestamp by more than
        ``stale_command_s`` is dropped (stale). Commands are ignored entirely
        while e-stopped or not armed. During link hold a non-neutral stick is
        refused (``ignored_link_hold``) and does not change the stored intent.
        Resume takes a heartbeat that arrived while held, then a stick at
        (0, 0). Either message refreshes the deadman so a live link with the
        stick still over does not become a 5 s full disarm.

        Driver lock (DEFECT-1): a ``drive`` from a client that is not the current
        driver is refused with ``"not_driver"``.

        ``stale=True`` (2026-12-17, two-link phone stream): the phone sent this
        frame longer ago than ``phone_link.STALE_FRAME_S``. Only a neutral stick
        is accepted that way. It sets the intent to neutral, but it does NOT
        refresh the deadman and does NOT end a link hold: an old frame is no
        proof that the link is alive now. Anything else stale is refused.

        Returns a short status string describing what happened.
        """
        with self._lock:
            now = self._now() if now is None else now
            self._note_arrival(client_id, client_ts, now)
            if client_ts is not None:
                self._last_echo_ts = client_ts

            # Single-driver lock: reject before touching any guard/intent state.
            if (client_id is not None and self._driver_id is not None
                    and client_id != self._driver_id):
                return "not_driver"

            # Ordering / staleness guards run regardless of arm state so a stale
            # packet can never be "accepted" later.
            if seq is not None:
                if seq <= self._last_seq:
                    return "dropped_out_of_order"
            if client_ts is not None and self._max_client_ts != float("-inf"):
                # client_ts in ms; stale window in seconds.
                if client_ts < self._max_client_ts - (self._stale_s * 1000.0):
                    return "dropped_stale"

            if self.estop_latched:
                return "ignored_estop"
            if not self.armed:
                return "ignored_disarmed"

            # Accept the packet (it is fresh). Link hold may still refuse to
            # store a non-neutral intent. Advance seq either way so a rejected
            # forward command cannot replay after resume and lurch.
            lf = max(-1.0, min(1.0, float(left_f)))
            rf = max(-1.0, min(1.0, float(right_f)))
            if stale and not self._stick_is_neutral(lf, rf):
                return "dropped_too_old"
            if seq is not None:
                self._last_seq = seq
            if client_ts is not None:
                self._max_client_ts = max(self._max_client_ts, client_ts)
            if stale:
                # An old neutral: stop, never prove the link alive.
                if self.link_hold:
                    return "ignored_link_hold"
                self._intent = (0.0, 0.0)
                return "accepted_stale_neutral"
            self._last_hb = now

            if self.link_hold:
                if self._link_hold_fresh and self._stick_is_neutral(lf, rf):
                    self.link_hold = False
                    self._link_hold_fresh = False
                    if self.tripped_reason == "link_hold":
                        self.tripped_reason = None
                    self._intent = (lf, rf)
                    return "accepted"
                return "ignored_link_hold"

            self._intent = (lf, rf)
            return "accepted"

    def set_speed(self, level: str) -> bool:
        with self._lock:
            if level not in self._caps:
                return False
            self.speed_level = level
            return True

    # -- single-driver lock helpers (DEFECT-1) ------------------------------

    def is_driver(self, client_id: Optional[str]) -> bool:
        """True if ``client_id`` currently holds (or may take) the driver lock.

        A ``None`` client id (bench / single-client) is always treated as the
        driver. A real id is the driver only when no one else holds the lock.
        """
        with self._lock:
            if client_id is None:
                return True
            return self._driver_id is None or self._driver_id == client_id

    def release_driver(self, client_id: Optional[str]) -> None:
        """Release the driver lock if ``client_id`` holds it (e.g. on disconnect).

        Also disarms the session: the driver going away is exactly the kind of
        event the deadman protects against, and dropping the lock without
        disarming would leave an armed-but-ownerless session.
        """
        with self._lock:
            self._arrivals.pop(client_id, None)   # gap log: the connection is gone
            if client_id is not None and self._driver_id == client_id:
                if self.armed or self.link_hold:
                    self._full_disarm("driver_left")
                else:
                    self._driver_id = None

    def notify_rc_state(self, rc_armed: bool, rc_estop: bool) -> None:
        """RC authority hook. If RC is not armed or RC e-stop is active, force the
        phone session disarmed immediately — RC overrides phone state at all times.
        Safe to call from any thread; the watchdog also re-checks every tick.
        """
        with self._lock:
            self._rc_ever_seen = True
            # Track the ch3 re-arm cycle for the e-stop physical-clear gate.
            self._observe_rc_rearm_edge(rc_armed)
            if (not rc_armed) or rc_estop:
                if self.armed or self.link_hold:
                    self._full_disarm("rc_override")
                else:
                    self._stop_motor_if_driving()

    # -- the watchdog: server-side enforcement -----------------------------

    def tick(self, now: Optional[float] = None) -> str:
        """One watchdog iteration. THIS is where the deadman is enforced.

        Order of authority (highest first):
          1. RC override   — RC disarm / RC e-stop forces session disarm.
          2. Latched e-stop — UI big-red-button.
          3. Disarmed       — nothing to enforce; ensure a stop was emitted.
          4. Dead link      — no heartbeat for >5 s → full disarm.
          5. Link hold      — heartbeat older than 500 ms, or already paused
                              → neutral only. Never drive on a stale heartbeat.
          6. Driving        — armed + fresh + not held → write the capped intent.

        Returns a short status for logging/telemetry. The watchdog thread calls
        this ~50 Hz; tests call it directly with a controlled ``now``.
        """
        with self._lock:
            now = self._now() if now is None else now

            # 1. RC authority — always wins.
            rc = self._read_rc_state()
            if rc is not None:
                rc_armed, rc_estop = rc
                # Track the ch3 re-arm cycle for the e-stop physical-clear gate.
                self._observe_rc_rearm_edge(rc_armed)
                if (not rc_armed) or rc_estop:
                    if self.armed or self.link_hold:
                        self._full_disarm("rc_override")
                    else:
                        self._stop_motor_if_driving()
                    return "rc_override"

            # 2. Latched e-stop.
            if self.estop_latched:
                self._stop_motor_if_driving()
                return "estop"

            # 3. Disarmed: ensure we emitted a final neutral, then stay quiet so we
            #    don't suppress RC by continuously stamping the override file.
            if not self.armed:
                self._stop_motor_if_driving()
                return "idle"

            # 4-5. Deadman. Strict 500 ms: neutral immediately, never drive on
            # a stale heartbeat. A still-dead link past the disarm window is a
            # full disarm (press-and-hold ARM). Shorter gaps pause in link hold.
            age = now - self._last_hb
            if age > self._deadman_disarm_s:
                self._full_disarm("deadman")
                # WARNING, not INFO: the app installs no logging handler, and a
                # deadman trip is a safety event the operator sees as a
                # mysterious lock (2026-09-19: a backgrounded phone tab).
                logger.warning(
                    "teleop deadman tripped: %.0f ms since last heartbeat "
                    "(timeout %.0f ms, disarm %.0f ms); session disarmed, "
                    "press-and-hold ARM required",
                    age * 1000.0, self._deadman_s * 1000.0,
                    self._deadman_disarm_s * 1000.0,
                )
                return "deadman_trip"

            if self.link_hold or age > self._deadman_s:
                self._enter_link_hold(age)
                return "deadman_paused"

            # 6. Armed + fresh + not held: drive the capped intent.
            cap = self._caps.get(self.speed_level, self._caps[DEFAULT_SPEED_LEVEL])
            lf, rf = self._intent
            left_byte, right_byte = floats_to_bytes(lf * cap, rf * cap)
            self._sink(left_byte, right_byte)
            self._driving = True
            return "driving"

    def start_watchdog(self) -> None:
        """Spawn the daemon watchdog thread (production)."""
        with self._lock:
            if self._wd_thread is not None and self._wd_thread.is_alive():
                return
            self._wd_stop.clear()
            self._wd_thread = threading.Thread(
                target=self._watchdog_loop, name="TeleopWatchdog", daemon=True
            )
            self._wd_thread.start()
            logger.info(
                "Teleop watchdog started (deadman=%dms, disarm=%dms, %.0f Hz)",
                int(self._deadman_s * 1000), int(self._deadman_disarm_s * 1000),
                WATCHDOG_HZ,
            )

    def stop_watchdog(self) -> None:
        self._wd_stop.set()
        with self._lock:
            self._stop_motor_if_driving()

    def _watchdog_loop(self) -> None:
        period = 1.0 / WATCHDOG_HZ
        while not self._wd_stop.is_set():
            try:
                self.tick()
            except Exception:  # never let the safety loop die
                logger.exception("Teleop watchdog tick failed")
            time.sleep(period)

    # -- status -------------------------------------------------------------

    def status(self, *, client_id: Optional[str] = None,
               now: Optional[float] = None) -> dict:
        with self._lock:
            now = self._now() if now is None else now
            hb_age_ms = None
            if self.armed and self._last_hb > 0.0:
                hb_age_ms = int(round((now - self._last_hb) * 1000.0))
            rc = self._read_rc_state()
            # Whether a browser clear_estop would be refused pending an RC ch3
            # cycle (DEFECT-4). False in bench mode (no RC ever observed).
            estop_clear_gated = bool(
                self.estop_latched and self._rc_ever_seen
                and not self._rc_rearm_since_estop
            )
            return {
                "armed": self.armed,
                "estop_latched": self.estop_latched,
                "estop_clear_gated": estop_clear_gated,
                "speed_level": self.speed_level,
                "speed_cap": self._caps.get(self.speed_level),
                "tripped_reason": self.tripped_reason,
                "link_hold": self.link_hold,
                "deadman_ms": int(self._deadman_s * 1000),
                "deadman_disarm_ms": int(self._deadman_disarm_s * 1000),
                "heartbeat_age_ms": hb_age_ms,
                "rc_state": rc,
                "echo_ts": self._last_echo_ts,
                # Single-driver lock (DEFECT-1): is THIS client the driver / can
                # it take the lock? has_driver tells the UI someone else holds it.
                "has_driver": self._driver_id is not None,
                "is_driver": (client_id is None
                              or self._driver_id is None
                              or self._driver_id == client_id),
            }

    # -- internals ----------------------------------------------------------

    def _note_arrival(self, client_id: Optional[str], client_ts, now: float) -> None:
        """Log a long gap between two messages of the armed driver.

        Diagnosis only (2026-12-06): the deadman tripped on Wi-Fi and the log
        could not say how long the gaps were or which side was late. The ``hb``
        and the ``drive`` message both carry the phone's clock (``t``, ms). The
        gap on the phone's clock against the gap at the robot separates a phone
        that sent late (a stalled or hidden page) from a link that delivered
        late (Wi-Fi, Tailscale, TCP).

        A gap is logged when the message that ends it arrives, so a gap that
        tripped the deadman shows its full length. Only a gap that started while
        this client held the session armed is logged: an open page that is not
        armed, or a page in the background, logs nothing.

        It must never change the deadman: it reads session state, writes only
        its own, and swallows its own errors. Must run holding ``self._lock``.
        """
        if self._gap_log_broken:
            return
        try:
            ts = None
            if isinstance(client_ts, (int, float)) and not isinstance(client_ts, bool):
                if math.isfinite(client_ts):
                    ts = float(client_ts)
            live = (self.armed and not self.estop_latched
                    and (client_id is None or self._driver_id is None
                         or client_id == self._driver_id))
            prev = self._arrivals.get(client_id)
            self._arrivals[client_id] = (now, ts, live)
            if len(self._arrivals) > _ARRIVAL_CLIENTS_MAX:
                # REST clients never say goodbye: drop the ones that went quiet.
                for key in [k for k, v in self._arrivals.items() if now - v[0] > 10.0]:
                    del self._arrivals[key]
                if len(self._arrivals) > _ARRIVAL_CLIENTS_MAX:
                    self._arrivals = {client_id: (now, ts, live)}
            if prev is None or not prev[2]:
                return
            gap_s = now - prev[0]
            if gap_s < self._hb_gap_log_s:
                return
            if gap_s <= self._deadman_s:
                # A gap under the limit did not trip: keep a bad link from
                # flooding the journal. A gap over the limit is always logged.
                times = self._gap_log_times
                if len(times) == times.maxlen and now - times[0] < 60.0:
                    self._gap_log_skipped += 1
                    return
            self._gap_log_times.append(now)
            gap_ms = gap_s * 1000.0
            phone_ms = (ts - prev[1]) if (ts is not None and prev[1] is not None) else None
            if phone_ms is None or phone_ms < 0.0:
                side = "no phone clock"
            elif phone_ms >= _HB_GAP_PHONE_SHARE * gap_ms:
                side = "%.0f ms on the phone clock: the phone sent late" % phone_ms
            else:
                side = "%.0f ms on the phone clock: the link delivered late" % phone_ms
            skipped, self._gap_log_skipped = self._gap_log_skipped, 0
            # WARNING for the same reason as the trip line: no logging handler.
            logger.warning(
                "teleop heartbeat gap: %.0f ms at the robot (limit %.0f ms), %s%s",
                gap_ms, self._deadman_s * 1000.0, side,
                "; %d shorter gaps not logged" % skipped if skipped else "",
            )
        except Exception:
            self._gap_log_broken = True
            logger.exception("teleop heartbeat gap log failed; it is off until restart")

    def _stick_is_neutral(self, left_f: float, right_f: float) -> bool:
        """True only for an explicit release. Anything off (0, 0) is a command."""
        return (abs(left_f) <= STICK_NEUTRAL_EPS
                and abs(right_f) <= STICK_NEUTRAL_EPS)

    def _enter_link_hold(self, age_s: float) -> None:
        """Neutral now. Keep the driver. Forget the pre-stall stick.

        Must run holding ``self._lock``. Logs once, on the transition.
        """
        first = not self.link_hold
        self.link_hold = True
        self._intent = (0.0, 0.0)
        self.tripped_reason = "link_hold"
        # A heartbeat only counts once the link is back. Clearing this on every
        # still-stale tick drops a heartbeat that arrived before this gap.
        if first or age_s > self._deadman_s:
            self._link_hold_fresh = False
        if first:
            logger.warning(
                "teleop link hold: %.0f ms since last heartbeat "
                "(deadman %.0f ms); motors neutral, release stick to resume "
                "(full disarm at %.0f ms)",
                age_s * 1000.0, self._deadman_s * 1000.0,
                self._deadman_disarm_s * 1000.0,
            )
        self._stop_motor_if_driving()

    def _full_disarm(self, reason: str) -> None:
        """Drop the armed session, including a link hold. Releases the driver.

        Must run holding ``self._lock``.
        """
        self.armed = False
        self.link_hold = False
        self._link_hold_fresh = False
        self.tripped_reason = reason
        self._intent = (0.0, 0.0)
        self._driver_id = None
        self._stop_motor_if_driving()

    def _read_rc_state(self) -> Optional[Tuple[bool, bool]]:
        if self._rc_state_provider is None:
            return None
        try:
            rc = self._rc_state_provider()
        except Exception:
            logger.exception("rc_state_provider raised")
            return None
        if rc is not None:
            # Latch the fact that RC is the authority for this session; once seen,
            # the e-stop physical-re-arm gate (DEFECT-4) applies.
            self._rc_ever_seen = True
        return rc

    def _observe_rc_rearm_edge(self, rc_armed: bool) -> None:
        """Track an RC ch3 re-arm cycle (False->True) AFTER a latched e-stop.

        Called every time we read a real RC state while the e-stop is latched.
        Must run holding ``self._lock``.
        """
        if not self.estop_latched:
            return
        if not rc_armed:
            self._rc_saw_disarm_since_estop = True
        elif self._rc_saw_disarm_since_estop:
            self._rc_rearm_since_estop = True

    def _stop_motor_if_driving(self) -> None:
        """Emit ONE neutral command if we were driving, then stop writing.

        Writing neutral only on the driving->stopped edge (rather than every idle
        tick) is deliberate: continuously stamping the override file would make
        the main loop treat teleop as 'fresh' forever and suppress the RC sticks.
        On a real stop we emit the immediate neutral (belt) and then let the file
        go stale so RC regains authority (suspenders).
        """
        if self._driving:
            try:
                self._sink(CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
            except Exception:
                logger.exception("Teleop neutral write failed")
            self._driving = False


# ---------------------------------------------------------------------------
# Production command sink: write the shared override file the main loop reads.
# ---------------------------------------------------------------------------

class FileCommandSink:
    """Writes ``/tmp/wall_e_bt_latest.json`` in the schema ``main.py`` consumes.

    Same file + schema as the now-retired ``/api/teleop`` endpoint used to
    write, so this rides the already-audited RC-gated override path rather
    than touching the motor. This is now the sole session-gated writer; see
    the module docstring for the other (uncoordinated) writers that remain:
    ``pi_app/cli/spp_server.py``.
    """

    def __init__(self, path: str = "/tmp/wall_e_bt_latest.json") -> None:
        self._path = Path(path)

    def __call__(self, left_byte: int, right_byte: int) -> None:
        # Atomic replace, never a rewrite in place: the main loop must never
        # read a half-written file (phone_override.atomic_write_json).
        _phone_override.atomic_write_json(
            str(self._path), {
                "left_byte": int(left_byte),
                "right_byte": int(right_byte),
                # main.py judges freshness on the monotonic stamp and the
                # boot ID (pi_app/app/phone_override.py); the epoch is for
                # people. The boot ID stops a command left in /tmp from an
                # earlier boot from looking fresh at the same uptime.
                "last_update_mono_s": time.monotonic(),
                "boot_id": _phone_override.BOOT_ID,
                "last_update_epoch_s": time.time(),
            },
        )


def make_recorder_rc_state_provider(
    recorder, *, staleness_s: float = 1.0,
    now_fn: Callable[[], float] = time.monotonic,
) -> Callable[[], Optional[Tuple[bool, bool]]]:
    """Build an rc_state_provider from the OAK recorder's latest telemetry.

    Returns ``(rc_armed, rc_estop)``:
      * ``rc_estop`` reflects the latched RC ch5 emergency (``emergency_active``).
      * ``rc_armed`` reflects the controller's armed state (``is_armed``).

    Fail-safe semantics (DEFECT-2 / DEFECT-3):
      * If telemetry has NEVER been seen (recorder is None, or it has not yet
        produced a snapshot), return ``None`` — RC state is genuinely unknown, so
        the session must not force-disarm (bench-mode behavior unchanged).
      * Once telemetry HAS been seen, a frozen/stale object is a fault, not a
        valid "all clear": if the newest snapshot's monotonic stamp is older than
        ``staleness_s`` (default 1.0 s) we return ``(False, False)`` so the rc
        gate force-disarms the teleop session. A frozen telemetry object must
        never keep the session armable forever.
    """
    # Closure flag: have we EVER observed a real telemetry snapshot? Once True we
    # apply the staleness fail-safe; until then we report "unknown" (None).
    seen: dict = {"any": False}

    def _provider() -> Optional[Tuple[bool, bool]]:
        if recorder is None:
            return None
        try:
            t = recorder.get_latest_telemetry()
        except Exception:
            # Transient read miss while telemetry has previously flowed is a
            # fault → force-disarm rather than silently reporting "unknown".
            return (False, False) if seen["any"] else None
        if t is None:
            return None
        seen["any"] = True
        # Staleness bound: a telemetry object whose monotonic stamp is older than
        # staleness_s means the main loop has stopped updating it → fail-safe.
        ts_mono = getattr(t, "ts_mono", 0.0)
        try:
            age = now_fn() - float(ts_mono)
        except Exception:
            age = float("inf")
        if not ts_mono or age > staleness_s:
            return (False, False)
        rc_armed = bool(getattr(t, "is_armed", False))
        rc_estop = bool(getattr(t, "emergency_active", False))
        return rc_armed, rc_estop
    return _provider


def make_recorder_armed_state(
    recorder, *, staleness_s: float = 1.0,
    now_fn: Callable[[], float] = time.monotonic,
) -> Callable[[], Optional[bool]]:
    """The robot's armed state for the pairing window (2026-12-19).

    True / False from fresh telemetry (``is_armed``); None when there is no
    recorder, no snapshot, a read error, or a snapshot older than
    ``staleness_s``. Unlike ``make_recorder_rc_state_provider`` it never
    turns stale telemetry into "disarmed".
    """
    def _armed() -> Optional[bool]:
        if recorder is None:
            return None
        try:
            t = recorder.get_latest_telemetry()
        except Exception:
            return None
        if t is None:
            return None
        try:
            ts = float(getattr(t, "ts_mono", 0.0) or 0.0)
        except Exception:
            return None
        if not ts or now_fn() - ts > staleness_s:
            return None
        a = getattr(t, "is_armed", None)
        return bool(a) if type(a).__name__ in ("bool", "bool_") else None   # numpy bool too
    return _armed


def make_recorder_battery_provider(recorder) -> Callable[[], Optional[float]]:
    """Best-effort pack voltage from telemetry for the UI status line."""
    def _provider() -> Optional[float]:
        if recorder is None:
            return None
        try:
            t = recorder.get_latest_telemetry()
        except Exception:
            return None
        if t is None:
            return None
        v = getattr(t, "bms_voltage_v", None)
        return float(v) if isinstance(v, (int, float)) else None
    return _provider


# ---------------------------------------------------------------------------
# Auth token resolution (Item F — hardening)
# ---------------------------------------------------------------------------

# Env var name and the default on-disk token path.
TELEOP_TOKEN_ENV = "WALL_E_TELEOP_TOKEN"
DEFAULT_TOKEN_PATH = "~/.config/wall_e/teleop_token"


_TOKEN_IN_QUERY = re.compile(r"""([?&]token=)[^&\s"']+""", re.IGNORECASE)


class RedactTokenFilter(logging.Filter):
    """Keep the drive token out of the journal (2026-11-28).

    The browser has to send the token as ``?token=`` (a WebSocket cannot set
    headers), and werkzeug's access log writes the full request line, so
    every phone connect put the token in the wall-e journal in plain text.
    This rewrites ``token=<value>`` to ``token=REDACTED`` in the formatted
    message. It never drops a record.
    """

    def filter(self, record: logging.LogRecord) -> bool:
        try:
            msg = record.getMessage()
        except Exception:
            return True
        if "token=" in msg.lower():
            record.msg = _TOKEN_IN_QUERY.sub(r"\1REDACTED", msg)
            record.args = ()
        return True


def install_token_redaction(logger_names: Tuple[str, ...] = ("werkzeug",)) -> None:
    """Attach RedactTokenFilter to the access loggers, once each."""
    for name in logger_names:
        lg = logging.getLogger(name)
        if not any(isinstance(f, RedactTokenFilter) for f in lg.filters):
            lg.addFilter(RedactTokenFilter())


def resolve_teleop_token(
    explicit: Optional[str] = None,
    *,
    token_path: str = DEFAULT_TOKEN_PATH,
    env: Optional[dict] = None,
) -> str:
    """Resolve the teleop auth token. Returns "" to mean *auth disabled*.

    Resolution order (Item F):
      1. An explicit non-empty ``explicit`` argument wins (caller override).
      2. The ``WALL_E_TELEOP_TOKEN`` env var IF IT IS SET — even when set to the
         empty string. ``WALL_E_TELEOP_TOKEN=""`` (set-but-empty) is the
         documented way to DISABLE auth for bench use → returns "".
      3. Otherwise a token file (default ``~/.config/wall_e/teleop_token``),
         auto-generated with ``secrets.token_hex(16)`` and ``chmod 600`` on first
         use if absent.

    The token VALUE is never logged or printed — only the file path is logged.
    """
    import os

    if explicit:
        return explicit

    environ = os.environ if env is None else env
    if TELEOP_TOKEN_ENV in environ:
        # Set (possibly empty). Empty => auth explicitly disabled.
        return environ[TELEOP_TOKEN_ENV]

    # Env unset: fall back to the on-disk token, generating it if missing.
    import secrets

    path = Path(os.path.expanduser(token_path))
    try:
        if path.exists():
            tok = path.read_text(encoding="utf-8").strip()
            if tok:
                logger.info("Teleop auth: using token file %s", path)
                return tok
        # Absent or empty: generate, persist with restrictive perms.
        path.parent.mkdir(parents=True, exist_ok=True)
        tok = secrets.token_hex(16)
        path.write_text(tok, encoding="utf-8")
        try:
            os.chmod(path, 0o600)
        except OSError:
            pass
        logger.info("Teleop auth: generated token file %s (chmod 600)", path)
        return tok
    except Exception:
        # If the filesystem is unusable, fail CLOSED with an ephemeral token so
        # the surface is not silently left open. Never logs the value.
        logger.exception("Teleop auth: token file %s unusable — using ephemeral token", path)
        return secrets.token_hex(16)


# ---------------------------------------------------------------------------
# Flask / WebSocket adapter (thin — all enforcement lives in TeleopSession)
# ---------------------------------------------------------------------------

def register_teleop(app, session: "TeleopSession", *, token: Optional[str] = None,
                    battery_provider: Optional[Callable[[], Optional[float]]] = None,
                    token_path: str = DEFAULT_TOKEN_PATH,
                    frame_source: Optional[Callable[[], Optional[bytes]]] = None,
                    frame_client_hook: Optional[Callable[[bool], None]] = None,
                    phone_bt_link: bool = False,
                    pairing_gate=None,
                    pairing_armed_fn: Optional[Callable[[], Optional[bool]]] = None):
    """Register the /drive page, the drive WebSocket, and REST fallbacks on ``app``.

    Additive only: it adds new routes and does not modify any existing route.

    Auth (Item F): the effective token is resolved via ``resolve_teleop_token``:
    an explicit non-empty ``token`` wins; otherwise ``WALL_E_TELEOP_TOKEN`` if set
    (empty string = auth OFF for bench use); otherwise an auto-generated token
    file. The token is required on the WS upgrade, the REST mirror and the
    camera, supplied as ``?token=`` (browsers can't set WS headers) OR the
    ``X-Teleop-Token`` header. The ``/drive`` page shell (a fixed string, the
    page asks for the key itself, 2026-12-19) and the PWA manifest/icon routes
    stay open.

    Backward compatible: ``oak_viewer.py`` passes ``token=os.environ.get(
    "WALL_E_TELEOP_TOKEN", "")``. A falsy passed value triggers full resolution
    (env-or-file), so an unset env now activates the file-based token instead of
    leaving the surface open.

    The WS / REST handlers ONLY mutate session state — the watchdog thread is
    what reaches the motor, so a dying handler cannot keep the robot driving.

    Two links (2026-12-17, ``pi_app/web/phone_link.py``): a page that tags its
    messages with a phone id and one sequence counter goes through a
    ``PhoneLinkHub``, which merges the WebSocket and the Bluetooth link into
    the same session (newest sequence number wins, late copies dropped).
    ``phone_bt_link=True`` also starts the listener for the Bluetooth relay
    from ``wall-e-spp``. Returns the hub.

    Pairing window (2026-12-19, ``pi_app/io/bt_pairing.py``): with
    ``phone_bt_link`` the routes ``/api/teleop/bt/pairing`` (GET status,
    POST open / close) and ``/api/teleop/bt/forget`` ask wall-e-spp, which
    alone talks to BlueZ. A ``PairingGate`` refuses to open a window unless
    the robot is known to be disarmed and closes it when the robot arms.
    ``pairing_gate`` injects one (tests).
    """
    from flask import Blueprint, Response, request
    from pi_app.web import phone_link as _pl

    # Resolve the effective token. A falsy ``token`` (None or "" from the
    # legacy oak_viewer call) defers to env/file resolution; a non-empty string
    # is an explicit override.
    token = resolve_teleop_token(token, token_path=token_path)
    install_token_redaction()
    hub = _pl.PhoneLinkHub(session)

    bp = Blueprint("teleop", __name__)

    def _auth_ok() -> bool:
        if not token:
            return True  # auth explicitly disabled (WALL_E_TELEOP_TOKEN="")
        supplied = request.args.get("token") or request.headers.get("X-Teleop-Token")
        return supplied == token

    def _client_id() -> Optional[str]:
        """Per-request client id for the single-driver lock (DEFECT-1).

        REST clients pass ``?cid=`` (or ``X-Teleop-Client`` header). None means
        "no id" → lock not enforced for that caller (bench/single-client).
        """
        return request.args.get("cid") or request.headers.get("X-Teleop-Client") or None

    def _json(obj, status=200):
        return Response(json.dumps(obj), status=status, content_type="application/json")

    def _battery_v():
        if battery_provider is None:
            return None
        try:
            return battery_provider()
        except Exception:
            return None

    def _status_payload(client_id=None, pid=None, stamp=True):
        st = session.status(client_id=client_id)
        st["battery_v"] = _battery_v()
        st["server_t"] = time.time()
        st["camera_available"] = frame_source is not None
        if pid is not None:
            try:
                st["links"] = hub.link_status(pid)
            except Exception:
                logger.exception("phone link status failed")
            # Status counter for the round-trip age bound (phone_link.py):
            # stamped last, right before the caller sends it. Not for BLE:
            # its relay stamps a counter of its own when the phone reads.
            if stamp:
                st["sc"] = hub.stamp_status(pid)
        return st

    def _armed_state() -> Optional[bool]:
        """For the pairing window: True / False, or None when unknown. The
        phone session armed is True. Otherwise only ``pairing_armed_fn`` (the
        robot's own telemetry, None when stale or missing) can say False.
        Not the session's rc_state: its provider reports stale telemetry as
        (False, False), which would read as disarmed (review fix 1). With no
        ``pairing_armed_fn`` the answer is None: no window."""
        if session.status().get("armed"):
            return True
        if pairing_armed_fn is None:
            return None
        try:
            a = pairing_armed_fn()
        except Exception:
            logger.exception("pairing armed state failed")
            return None
        return bool(a) if type(a).__name__ in ("bool", "bool_") else None   # numpy bool too

    if pairing_gate is None and phone_bt_link:
        from pi_app.io import bt_pairing as _bp
        pairing_gate = _bp.PairingGate(_armed_state)
        pairing_gate.start()

    if phone_bt_link:
        listener = _pl.BtLinkListener(
            hub, token,
            lambda pid, link=_pl.LINK_BT: _status_payload(
                _pl.phone_client_id(pid), pid, stamp=(link != _pl.LINK_BLE)))
        listener.start()

    # -- page ---------------------------------------------------------------

    @bp.route("/drive")
    def drive_page():
        # The page shell is open (2026-12-19): a home-screen app opens plain
        # /drive and cannot send the key, and the page asks for it itself. It
        # is a fixed string with no key and no robot data; every route that
        # reads state or acts (WebSocket, /api/teleop/*, camera, BLE)
        # still needs the key.
        return Response(_DRIVE_HTML, content_type="text/html")

    # -- REST fallbacks (mirror the WS messages; deadman still watchdog-enforced)

    @bp.route("/api/teleop/session/arm", methods=["POST"])
    def rest_arm():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        p = request.get_json(silent=True) or {}
        cid = _client_id()
        ok, reason = session.arm(rc_in_hand=bool(p.get("rc_in_hand", False)),
                                 hold_ms=int(p.get("hold_ms", 0)), client_id=cid)
        return _json({"ok": ok, "reason": reason, "status": _status_payload(cid)})

    @bp.route("/api/teleop/session/disarm", methods=["POST"])
    def rest_disarm():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        cid = _client_id()
        session.disarm(client_id=cid)
        return _json({"ok": True, "status": _status_payload(cid)})

    @bp.route("/api/teleop/session/estop", methods=["POST"])
    def rest_estop():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        cid = _client_id()
        # e-stop is accepted from ANY authenticated client — never lock out a stop.
        session.estop(client_id=cid, source="rest")
        return _json({"ok": True, "status": _status_payload(cid)})

    @bp.route("/api/teleop/session/clear_estop", methods=["POST"])
    def rest_clear_estop():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        cid = _client_id()
        ok, reason = session.clear_estop(source="rest")
        return _json({"ok": ok, "reason": reason, "status": _status_payload(cid)})

    @bp.route("/api/teleop/session/speed", methods=["POST"])
    def rest_speed():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        p = request.get_json(silent=True) or {}
        ok = session.set_speed(str(p.get("level", "")))
        return _json({"ok": ok, "status": _status_payload(_client_id())})

    @bp.route("/api/teleop/session/drive", methods=["POST"])
    def rest_drive():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        p = request.get_json(silent=True) or {}
        cid = _client_id()
        result = session.drive(
            left_f=float(p.get("left", 0.0)), right_f=float(p.get("right", 0.0)),
            seq=p.get("seq"), client_ts=p.get("t"), client_id=cid,
        )
        return _json({"result": result, "status": _status_payload(cid)})

    @bp.route("/api/teleop/session/status")
    def rest_status():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        return _json(_status_payload(_client_id()))

    # -- Bluetooth pairing window (2026-12-19) ------------------------------

    from pi_app.web.peer_guard import local_peer_required

    # Home LAN and tailnet only (peer_guard), like the other control routes:
    # opening the robot to new phones is a control action.
    @bp.route("/api/teleop/bt/pairing", methods=["GET", "POST"])
    @local_peer_required
    def bt_pairing():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        if pairing_gate is None:
            return _json({"ok": False, "available": False, "error": "off"})
        if request.method == "GET":
            return _json(pairing_gate.status())
        p = request.get_json(silent=True) or {}
        action = p.get("action")
        if action == "open":
            r = pairing_gate.open()
        elif action == "close":
            r = pairing_gate.close("drive page")
        else:
            return _json({"ok": False, "error": "bad_action"}, 400)
        return _json(r)

    @bp.route("/api/teleop/bt/forget", methods=["POST"])
    @local_peer_required
    def bt_forget():
        if not _auth_ok():
            return _json({"error": "unauthorized"}, 401)
        if pairing_gate is None:
            return _json({"ok": False, "available": False, "error": "off"})
        p = request.get_json(silent=True) or {}
        return _json(pairing_gate.forget(p.get("addr")))

    @bp.route("/api/teleop/camera/frame")
    def rest_camera_frame():
        """REST fallback: latest JPEG frame, token-gated.

        Returns 401 when auth fails, 503 when no frame source is registered or
        the frame source returns None after the poll window.

        If a ``frame_client_hook`` is provided and the initial frame_source()
        call returns None (preview not yet enabled), the hook is called with
        True to register this client, then frame_source is polled for up to
        ~0.8 s at 50 ms intervals.  The hook(False) is always called in a
        finally block so the recorder's client count stays balanced.
        """
        if not _auth_ok():
            return Response("unauthorized", status=401)
        if frame_source is None:
            return Response("no camera source", status=503)
        try:
            data = frame_source()
        except Exception:
            logger.exception("camera frame_source raised")
            data = None
        if not data and frame_client_hook is not None:
            # Preview not yet active — register this caller and poll briefly.
            try:
                frame_client_hook(True)
            except Exception:
                logger.exception("frame_client_hook(True) raised in REST camera frame")
            try:
                _POLL_INTERVAL_S = 0.05
                _POLL_TOTAL_S = 0.80
                _polls = int(_POLL_TOTAL_S / _POLL_INTERVAL_S)
                for _ in range(_polls):
                    time.sleep(_POLL_INTERVAL_S)
                    try:
                        data = frame_source()
                    except Exception:
                        logger.exception("camera frame_source raised during poll")
                        data = None
                    if data:
                        break
            finally:
                try:
                    frame_client_hook(False)
                except Exception:
                    logger.exception("frame_client_hook(False) raised in REST camera frame")
        if not data:
            return Response("no frame available", status=503)
        return Response(data, status=200, content_type="image/jpeg")

    # -- PWA assets (additive; no auth — manifest/icons are public) ----------

    @bp.route("/drive/manifest.json")
    def drive_manifest():
        return Response(_MANIFEST_JSON, content_type="application/manifest+json")

    @bp.route("/drive/icon.svg")
    def drive_icon_svg():
        return Response(_ROBOT_SVG, content_type="image/svg+xml")

    @bp.route("/drive/icon-<int:size>.png")
    def drive_icon_png(size):
        if size not in (180, 192, 512):
            from flask import abort as _abort
            _abort(404)
        return Response(_get_robot_png(size), content_type="image/png")

    app.register_blueprint(bp)

    # -- WebSocket ----------------------------------------------------------

    try:
        from flask_sock import Sock
    except Exception:
        logger.warning("flask-sock not installed — /drive WS disabled, REST fallback only")
        return hub

    sock = Sock(app)

    @sock.route("/ws/drive")
    def ws_drive(ws):  # pragma: no cover - exercised via integration, not unit tests
        import secrets as _secrets
        from flask import request as _req
        if token:
            # Accept the token via ?token= (browsers can't set WS headers) OR the
            # X-Teleop-Token header — fixes the audited WS/REST inconsistency.
            supplied = _req.args.get("token") or _req.headers.get("X-Teleop-Token")
            if supplied != token:
                try:
                    ws.send(json.dumps({"type": "error", "error": "unauthorized"}))
                finally:
                    ws.close()
                return

        # Server-issued per-connection client id for the single-driver lock
        # (DEFECT-1). Each WS connection is a distinct driver candidate.
        client_id = "ws-" + _secrets.token_hex(8)
        conn_id = client_id
        # Phone id of a two-link page (phone_link.py). None for a page that
        # does not tag its messages: the old per-connection path below.
        ph = {"pid": None}
        try:
            ws.send(json.dumps({"type": "hello", "client_id": client_id}))
        except Exception:
            return

        stop = threading.Event()

        def _pump_status():
            # Push status ~5 Hz so the phone always has a fresh deadman/arm/latency view.
            while not stop.is_set():
                pid = ph["pid"]
                cid = _pl.phone_client_id(pid) if pid else client_id
                try:
                    ws.send(json.dumps({"type": "status", **_status_payload(cid, pid)}))
                except Exception:
                    break
                time.sleep(0.2)

        sender = threading.Thread(target=_pump_status, name="TeleopWsStatus", daemon=True)
        sender.start()
        try:
            while True:
                raw = ws.receive()  # blocks; returns None on close
                if raw is None:
                    break
                try:
                    msg = json.loads(raw)
                except Exception:
                    continue
                if not isinstance(msg, dict):
                    continue
                pid = msg.get("pid")
                if pid is None and ph["pid"] is None:
                    _dispatch_ws(session, msg, client_id)
                    continue
                if ph["pid"] is None:
                    if not _pl.valid_pid(pid):
                        continue
                    ph["pid"] = pid
                    hub.open_link(pid, _pl.LINK_WIFI, conn_id)
                if pid != ph["pid"] and msg.get("type") != "estop":
                    continue   # one connection carries one phone; a stop is never refused
                hub.handle(ph["pid"], _pl.LINK_WIFI, msg)
        finally:
            stop.set()
            if ph["pid"] is not None:
                # The hub drops the driver only when this phone's LAST link
                # closes (a closed WebSocket with Bluetooth still up is not a
                # disarm; the deadman on the merged stream still is).
                try:
                    hub.close_link(ph["pid"], conn_id)
                except Exception:
                    logger.exception("phone link close on WS close failed")
            else:
                # Release the single-driver lock so the session does not stay armed
                # without an owner once this connection goes away (DEFECT-1). This
                # disarms via release_driver(); it does NOT replace the deadman — the
                # watchdog still neutrals within 500 ms if heartbeats merely stop
                # while a connection somehow lingers, and fully disarms a link that
                # stays dead. We do not rely on this path to stop the robot; it only
                # clears ownership. A closed socket is a full disarm, not a link hold.
                try:
                    session.release_driver(client_id)
                except Exception:
                    logger.exception("release_driver on WS close failed")

    # -- Camera WebSocket (only when a frame_source is provided) -------------
    # Completely separate socket from /ws/drive so camera latency never
    # affects the control channel or the deadman cadence.

    if frame_source is not None:
        _CAMERA_TARGET_HZ = 8.0
        _CAMERA_FRAME_S = 1.0 / _CAMERA_TARGET_HZ   # 125 ms nominal period

        @sock.route("/ws/camera")
        def ws_camera(ws):  # pragma: no cover - exercised via integration, not unit tests
            from flask import request as _req
            if token:
                supplied = _req.args.get("token") or _req.headers.get("X-Teleop-Token")
                if supplied != token:
                    try:
                        ws.send(json.dumps({"type": "error", "error": "unauthorized"}))
                    except Exception:
                        pass
                    finally:
                        try:
                            ws.close()
                        except Exception:
                            pass
                    return

            # Register this WS connection as a preview client so the recorder
            # starts producing JPEG previews (OakRecorder only generates them
            # when at least one consumer is connected).
            if frame_client_hook is not None:
                try:
                    frame_client_hook(True)
                except Exception:
                    logger.exception("frame_client_hook(True) raised in /ws/camera")

            try:
                # Push JPEG frames as binary messages at ~8 fps.
                # Pacing: record the wall-clock time before the send; if the send
                # took longer than one frame period (slow send, network backpressure)
                # skip the sleep entirely to avoid building a queue.  This keeps the
                # frame rate honest without queuing stale frames.
                while True:
                    t0 = time.monotonic()
                    try:
                        data = frame_source()
                    except Exception:
                        logger.exception("camera frame_source raised in /ws/camera")
                        data = None
                    if data:
                        try:
                            ws.send(data)
                        except Exception:
                            break   # client disconnected or error; exit cleanly
                    elapsed = time.monotonic() - t0
                    remaining = _CAMERA_FRAME_S - elapsed
                    if remaining > 0:
                        time.sleep(remaining)
            finally:
                # Always deregister — the hook is called exactly once per direction
                # per connection, so the recorder's client count stays balanced.
                if frame_client_hook is not None:
                    try:
                        frame_client_hook(False)
                    except Exception:
                        logger.exception("frame_client_hook(False) raised in /ws/camera")

    return hub


def _dispatch_ws(session: "TeleopSession", msg: dict,
                 client_id: Optional[str] = None) -> None:
    mtype = msg.get("type")
    if mtype == "drive":
        session.drive(
            left_f=float(msg.get("left", 0.0)), right_f=float(msg.get("right", 0.0)),
            seq=msg.get("seq"), client_ts=msg.get("t"), client_id=client_id,
        )
    elif mtype == "hb":
        session.heartbeat(client_ts=msg.get("t"), client_id=client_id)
    elif mtype == "arm":
        session.arm(rc_in_hand=bool(msg.get("rc_in_hand", False)),
                    hold_ms=int(msg.get("hold_ms", 0)), client_id=client_id)
    elif mtype == "disarm":
        session.disarm(client_id=client_id)
    elif mtype == "estop":
        # e-stop accepted from ANY client — never lock out a stop.
        session.estop(client_id=client_id, source="wifi")
    elif mtype == "clear_estop":
        session.clear_estop(source="wifi")
    elif mtype == "speed":
        session.set_speed(str(msg.get("level", "")))


# ---------------------------------------------------------------------------
# PWA assets: manifest, SVG icon, and pure-Python PNG icon generator
# (no external image library required).
# ---------------------------------------------------------------------------

_MANIFEST_JSON = json.dumps({
    "name": "WALL-E Drive",
    "short_name": "W-E Drive",
    "description": "Fail-safe phone controller for WALL-E Mini",
    "start_url": "/drive",
    "scope": "/",
    "display": "standalone",
    "orientation": "portrait",
    "theme_color": "#080a0f",
    "background_color": "#080a0f",
    "icons": [
        {"src": "/drive/icon.svg",     "sizes": "any",     "type": "image/svg+xml", "purpose": "any maskable"},
        {"src": "/drive/icon-180.png", "sizes": "180x180", "type": "image/png"},
        {"src": "/drive/icon-192.png", "sizes": "192x192", "type": "image/png"},
        {"src": "/drive/icon-512.png", "sizes": "512x512", "type": "image/png"},
    ],
}, separators=(",", ":"))

# Simple WALL-E robot glyph: binocular eyes, boxy head/body, twin track pods.
_ROBOT_SVG = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512">'
    '<rect width="512" height="512" rx="96" fill="#080a0f"/>'
    # tracks
    '<rect x="86" y="318" width="80" height="140" rx="40" fill="#1a1d27" stroke="#2563eb" stroke-width="8"/>'
    '<rect x="346" y="318" width="80" height="140" rx="40" fill="#1a1d27" stroke="#2563eb" stroke-width="8"/>'
    # body
    '<rect x="120" y="230" width="272" height="200" rx="32" fill="#1a1d27" stroke="#2563eb" stroke-width="8"/>'
    # head
    '<rect x="150" y="100" width="212" height="158" rx="24" fill="#1a1d27" stroke="#2563eb" stroke-width="8"/>'
    # eyes (binocular rings)
    '<circle cx="210" cy="172" r="44" fill="#080a0f" stroke="#2563eb" stroke-width="8"/>'
    '<circle cx="210" cy="172" r="26" fill="#2563eb"/>'
    '<circle cx="302" cy="172" r="44" fill="#080a0f" stroke="#2563eb" stroke-width="8"/>'
    '<circle cx="302" cy="172" r="26" fill="#2563eb"/>'
    # antenna
    '<line x1="256" y1="100" x2="256" y2="56" stroke="#2563eb" stroke-width="10" stroke-linecap="round"/>'
    '<circle cx="256" cy="48" r="18" fill="#2563eb"/>'
    '</svg>'
)

_PNG_CACHE: dict = {}


def _get_robot_png(size: int) -> bytes:
    if size not in _PNG_CACHE:
        _PNG_CACHE[size] = _robot_png_bytes(size)
    return _PNG_CACHE[size]


def _robot_png_bytes(size: int) -> bytes:
    """Generate a WALL-E glyph PNG icon.  Uses numpy when available (fast);
    falls back to pure Python without any extra deps."""
    import struct
    import zlib

    bg   = (8,   10,  15)   # #080a0f
    body = (26,  29,  39)   # #1a1d27
    blue = (37,  99,  235)  # #2563eb

    try:
        import numpy as np
        img = np.empty((size, size, 3), dtype=np.uint8)
        img[:, :] = bg

        Y, X = np.mgrid[0:size, 0:size]
        NY = Y / size
        NX = X / size

        head  = (NX >= 0.29) & (NX <= 0.71) & (NY >= 0.14) & (NY <= 0.45)
        bod   = (NX >= 0.23) & (NX <= 0.77) & (NY >= 0.43) & (NY <= 0.83)
        lt    = (NX >= 0.10) & (NX <= 0.26) & (NY >= 0.55) & (NY <= 0.92)
        rt    = (NX >= 0.74) & (NX <= 0.90) & (NY >= 0.55) & (NY <= 0.92)
        struct_m = head | bod | lt | rt

        le  = (NX - 0.41) ** 2 + (NY - 0.30) ** 2 < 0.070 ** 2
        re  = (NX - 0.59) ** 2 + (NY - 0.30) ** 2 < 0.070 ** 2
        ant = (NX - 0.50) ** 2 + (NY - 0.08) ** 2 < 0.050 ** 2
        stm = (NX >= 0.485) & (NX <= 0.515) & (NY >= 0.08) & (NY <= 0.17)
        accent_m = le | re | ant | stm

        img[struct_m]  = body
        img[accent_m]  = blue
        pixels = img

    except ImportError:
        rows_list = []
        for y in range(size):
            ny = y / size
            row = []
            for x in range(size):
                nx = x / size
                if ((nx - 0.41) ** 2 + (ny - 0.30) ** 2 < 0.070 ** 2 or
                        (nx - 0.59) ** 2 + (ny - 0.30) ** 2 < 0.070 ** 2 or
                        (nx - 0.50) ** 2 + (ny - 0.08) ** 2 < 0.050 ** 2 or
                        (0.485 <= nx <= 0.515 and 0.08 <= ny <= 0.17)):
                    row.append(blue)
                elif ((0.29 <= nx <= 0.71 and 0.14 <= ny <= 0.45) or
                      (0.23 <= nx <= 0.77 and 0.43 <= ny <= 0.83) or
                      (0.10 <= nx <= 0.26 and 0.55 <= ny <= 0.92) or
                      (0.74 <= nx <= 0.90 and 0.55 <= ny <= 0.92)):
                    row.append(body)
                else:
                    row.append(bg)
            rows_list.append(row)
        pixels = rows_list

    def png_chunk(tag: bytes, data: bytes) -> bytes:
        hdr = tag + data
        return struct.pack(">I", len(data)) + hdr + struct.pack(">I", zlib.crc32(hdr) & 0xFFFFFFFF)

    raw = bytearray()
    if hasattr(pixels, "flatten"):          # numpy path
        for row_arr in pixels:
            raw.append(0)                   # filter = None
            raw.extend(row_arr.flatten().tolist())
    else:                                   # pure-Python path
        for row_list in pixels:
            raw.append(0)
            for (r, g, b) in row_list:
                raw.extend((r, g, b))

    ihdr = png_chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0))
    idat = png_chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    iend = png_chunk(b"IEND", b"")
    return b"\x89PNG\r\n\x1a\n" + ihdr + idat + iend


# ---------------------------------------------------------------------------
# Polished phone-first /drive UI  (tranche 2 — the "sexy" UI)
# ---------------------------------------------------------------------------
_DRIVE_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="WALL-E Drive">
<meta name="theme-color" content="#080a0f">
<link rel="manifest" href="/drive/manifest.json">
<link rel="apple-touch-icon" href="/drive/icon.svg">
<title>WALL-E Drive</title>
<style>
/* ============================================================
   WALL-E Drive — FLIGHT DECK (Direction A) skin.
   Tokens flattened from the designer's .tv-deck scope: warm graphite
   panel plates, machined knurled knob, hazard-stripe E-STOP.
   Semantic roles: red=danger · green=armed/ok · blue=selected · amber=warn
   ============================================================ */
:root{
  --bg:#0b0c0f;--s1:#14161b;--s2:#1c1f25;--bd:#2c303a;
  --blue:#3b82f6;--blue-lo:rgba(59,130,246,.13);--blue-md:rgba(59,130,246,.35);--blue-bd:rgba(59,130,246,.55);
  --green:#10b981;--green-lo:rgba(16,185,129,.16);--green-md:rgba(16,185,129,.3);
  --red:#e5484d;--red-lo:rgba(229,72,77,.16);--red-md:rgba(229,72,77,.38);--red-bd:rgba(229,72,77,.55);
  --amber:#f5a623;
  --text:#eef0f3;--t2:#9aa3ae;--t3:#5d656f;
  --r-panel:8px;--r-pad:14px;--r-seg:9px;--r-arm:9px;--r-estop:12px;--r-chip:5px;
  color-scheme:dark;
}
*,*::before,*::after{
  box-sizing:border-box;
  -webkit-user-select:none;user-select:none;
  -webkit-tap-highlight-color:transparent;
}
html,body{margin:0;height:100%;overflow:hidden;}
body{
  background:var(--bg);color:var(--text);
  font:700 13px/1 -apple-system,"SF Pro Display",Roboto,system-ui,sans-serif;
  display:flex;flex-direction:column;
  padding-top:env(safe-area-inset-top);
  padding-bottom:env(safe-area-inset-bottom);
  padding-left:env(safe-area-inset-left);
  padding-right:env(safe-area-inset-right);
}
button{cursor:pointer;font-family:inherit;}
/* ---- overlay (disconnect / deadman / unauthorized) ---- */
#overlay{
  position:fixed;inset:0;z-index:100;
  background:rgba(4,6,10,.92);
  backdrop-filter:blur(14px);-webkit-backdrop-filter:blur(14px);
  display:flex;flex-direction:column;
  align-items:center;justify-content:center;gap:14px;padding:24px;text-align:center;
}
#overlay.hidden{display:none;}
.ov-icon{font-size:54px;line-height:1;animation:blink 1.4s ease-in-out infinite;}
.ov-title{font-size:24px;font-weight:900;color:var(--red);letter-spacing:.1em;}
.ov-sub{font-size:12px;font-weight:700;color:var(--t2);text-align:center;max-width:270px;line-height:1.55;letter-spacing:.03em;}
.ov-btn{
  margin-top:8px;padding:15px 48px;
  border:1.5px solid var(--bd);border-radius:12px;
  background:var(--s2);color:var(--text);
  font:800 13px/1 inherit;letter-spacing:.12em;
  transition:background .12s;
}
.ov-btn:active{background:var(--s1);}
.ov-btn.hidden{display:none;}
/* ---- A2HS banner ---- */
#a2hs{
  background:var(--s1);border-bottom:1px solid var(--bd);
  padding:9px 14px;display:flex;align-items:center;
  gap:10px;font-size:11px;color:var(--t2);flex-shrink:0;
}
#a2hs.hidden{display:none;}
#a2hs-msg{flex:1;line-height:1.4;}
#a2hs-dismiss{
  border:1px solid var(--bd);border-radius:6px;
  background:var(--s2);color:var(--t2);
  font:inherit;padding:4px 9px;flex-shrink:0;
}
/* ---- HUD ---- */
.hud{
  background:linear-gradient(#171a20,#121419);
  box-shadow:inset 0 1px 0 rgba(255,255,255,.035),0 1px 0 rgba(0,0,0,.5);
  border-bottom:1px solid var(--bd);
  padding:10px 14px;flex-shrink:0;
}
.appnav{display:flex;gap:6px;padding:5px 14px 0;flex-shrink:0;}
.appnav a{
  flex:1;text-align:center;text-decoration:none;
  font-weight:800;font-size:10px;line-height:1;letter-spacing:.12em;color:var(--t2);
  border:1px solid var(--bd);border-radius:var(--r-chip);
  background:var(--s2);padding:7px 4px;
}
.appnav a:active{color:var(--text);border-color:var(--blue-bd);}
.hud-r{display:flex;align-items:center;gap:7px;}
.hud-r+.hud-r{margin-top:9px;}
.sp{flex:1;}
.dot{
  width:9px;height:9px;border-radius:50%;background:var(--t3);flex-shrink:0;
  transition:background .3s,box-shadow .3s;
}
.dot.live{background:var(--green);box-shadow:0 0 0 3px var(--green-lo);animation:hbp 1.2s ease-in-out infinite;}
.dot.dead{background:var(--red);box-shadow:0 0 0 3px var(--red-lo);}
.dot.warn{background:var(--amber);box-shadow:0 0 0 3px rgba(245,166,35,.25);}
.lnk{font-size:10px;letter-spacing:.12em;color:var(--t2);transition:color .3s;}
.lnk.live{color:var(--green);}.lnk.dead{color:var(--red);}.lnk.warn{color:var(--amber);}
/* CAM toggle lives in the HUD header (right side) */
.cam-btn{
  border:1px solid var(--bd);border-radius:var(--r-chip);
  background:var(--s2);color:var(--t3);
  font:800 9px/1 inherit;letter-spacing:.12em;
  padding:8px 11px;display:flex;align-items:center;gap:6px;flex-shrink:0;
  transition:color .15s,border-color .15s,background .15s;
}
.cam-btn .cd{width:6px;height:6px;border-radius:50%;background:var(--t3);transition:background .15s,box-shadow .15s;}
.cam-btn.on{border-color:var(--blue);color:var(--blue);background:var(--blue-lo);}
.cam-btn.on .cd{background:var(--blue);box-shadow:0 0 6px var(--blue);}
.cam-btn:disabled{opacity:.35;pointer-events:none;}
/* compact HUD chips — even fill, flex row */
.chip{
  flex:1;text-align:center;font-size:10px;letter-spacing:.05em;
  border:1px solid var(--bd);border-radius:var(--r-chip);
  padding:6px 4px;background:var(--s2);color:var(--t2);white-space:nowrap;
  transition:all .2s;
}
.chip.ok{background:var(--green-lo);border-color:var(--green);color:var(--green);}
.chip.warn{border-color:var(--amber);color:var(--amber);}
.chip.bad{background:var(--red-lo);border-color:var(--red);color:var(--red);animation:blink .9s infinite;}
/* ---- camera panel (below HUD when CAM on) ---- */
.cam-panel{
  flex-shrink:0;padding:0 12px;margin-top:9px;display:none;
}
.cam-panel.visible{display:block;}
.cam-img-wrap{
  position:relative;width:100%;
  background:#000;border-radius:var(--r-panel);overflow:hidden;
  border:1px solid var(--bd);
  aspect-ratio:4/3;
}
.cam-img-wrap img{
  width:100%;height:100%;object-fit:contain;display:block;
}
.cam-hint{
  position:absolute;right:8px;bottom:8px;
  font:700 9px/1 inherit;letter-spacing:.08em;color:var(--t2);
  background:rgba(0,0,0,.5);padding:4px 8px;border-radius:5px;
  pointer-events:none;
}
/* ---- drive zone (joystick bottom-anchored, gauges flanking) ---- */
.sticks{
  flex:1;min-height:0;display:flex;flex-direction:column;
  align-items:center;justify-content:flex-end;
  padding:8px 12px 2px;gap:7px;
}
.padrow{
  flex:1;min-height:120px;max-height:330px;width:100%;
  display:flex;align-items:stretch;justify-content:center;gap:13px;
}
.pad{
  height:100%;aspect-ratio:1/1;max-width:310px;
  position:relative;overflow:hidden;flex-shrink:1;
  background:var(--s1);border:1px solid var(--bd);border-radius:var(--r-pad);
  box-shadow:inset 0 2px 14px rgba(0,0,0,.55);
  touch-action:none;
  transition:border-color .15s;
}
.pad::before{
  content:'';position:absolute;top:9px;bottom:9px;left:50%;width:1px;
  background:var(--bd);pointer-events:none;transform:translateX(-50%);
}
.pad::after{
  content:'';position:absolute;left:9px;right:9px;top:50%;height:1px;
  background:var(--bd);pointer-events:none;
}
.pad-guide{
  position:absolute;left:50%;top:50%;width:62%;height:62%;
  transform:translate(-50%,-50%);border-radius:50%;
  border:1px solid var(--bd);opacity:.55;pointer-events:none;
}
.pad.fwd{border-color:var(--blue-bd);}
.pad.rev{border-color:var(--red-bd);}
.pknob{
  position:absolute;width:64px;height:64px;border-radius:50%;
  background:radial-gradient(circle at 36% 30%,#454c5b,#181b21 72%);
  border:2px solid #3a414f;
  box-shadow:0 5px 16px rgba(0,0,0,.7),inset 0 1px 0 rgba(255,255,255,.09);
  transform:translate(-50%,-50%);
  left:50%;top:50%;
  pointer-events:none;
  transition:left .22s cubic-bezier(.34,1.56,.64,1),top .22s cubic-bezier(.34,1.56,.64,1);
}
/* machined knurled inset ring */
.pknob::before{
  content:'';position:absolute;inset:6px;border-radius:50%;
  border:1.5px dashed rgba(255,255,255,.14);
}
.pknob::after{
  content:'';position:absolute;inset:-4px;
  border-radius:50%;border:2px solid transparent;transition:border-color .12s;
}
.pad.fwd .pknob::after{border-color:var(--blue-bd);}
.pad.rev .pknob::after{border-color:var(--red-bd);}
.pknob.drag{transition:none;}
.slbl{text-align:center;font-size:9px;font-weight:800;color:var(--t3);letter-spacing:.18em;flex-shrink:0;}
/* live L/R track gauges (presentational mirror of trackL/trackR) */
.gauge{display:flex;flex-direction:column;align-items:center;gap:6px;flex-shrink:0;}
.gbar{
  flex:1;width:15px;position:relative;overflow:hidden;
  background:var(--s1);border:1px solid var(--bd);border-radius:8px;
}
.gbar::after{
  content:'';position:absolute;left:2px;right:2px;top:50%;height:1px;
  background:var(--t3);opacity:.6;
}
.gfill{position:absolute;left:2.5px;right:2.5px;border-radius:4px;transition:height .1s linear;height:0;}
.gfill.pos{bottom:50%;top:auto;background:var(--green);box-shadow:0 0 8px var(--green-lo);}
.gfill.neg{top:50%;bottom:auto;background:var(--red);box-shadow:0 0 8px var(--red-lo);}
.glab{font-size:9px;font-weight:800;color:var(--t3);letter-spacing:.1em;}
/* ---- speed segmented ---- */
.spd-seg{
  display:flex;flex-shrink:0;margin:7px 12px 0;
  background:var(--s1);border:1px solid var(--bd);
  border-radius:var(--r-seg);padding:3px;gap:3px;
}
.seg{
  flex:1;padding:11px 2px;border:none;border-radius:calc(var(--r-seg) - 3px);
  background:transparent;color:var(--t3);
  font:800 10px/1 inherit;letter-spacing:.14em;
  transition:background .14s,color .14s,box-shadow .14s;
}
.seg.on{background:var(--blue);color:#fff;box-shadow:0 2px 12px var(--blue-md);}
/* ---- arm row ---- */
.arm-row{display:flex;align-items:center;gap:11px;padding:9px 12px 0;flex-shrink:0;flex-wrap:wrap;}
#dm-banner{
  flex:1 1 100%;
  font-size:12px;font-weight:700;color:var(--red);
  line-height:1.45;letter-spacing:.02em;
}
#dm-banner.hidden{display:none;}
.arm-outer{flex:1;position:relative;}
.arm-btn{
  width:100%;height:48px;border-radius:var(--r-arm);
  border:1.5px solid var(--bd);background:var(--s2);
  color:var(--t2);font:800 12px/1 inherit;letter-spacing:.09em;
  transition:background .15s,color .15s,border-color .15s,box-shadow .15s;
  touch-action:none;
}
.arm-btn.arming{border-color:var(--green);color:var(--green);background:rgba(16,185,129,.05);}
.arm-btn.armed{background:var(--green-lo);border-color:var(--green);color:var(--green);box-shadow:0 2px 16px var(--green-lo);}
.arm-btn:disabled{opacity:.38;pointer-events:none;}
/* radial progress ring */
.arm-ring{
  position:absolute;top:-8px;right:-8px;
  width:32px;height:32px;pointer-events:none;overflow:visible;
}
.r-bg{fill:none;stroke:var(--bd);stroke-width:2.5;}
.r-fg{
  fill:none;stroke:var(--green);stroke-width:2.5;
  stroke-linecap:round;
  stroke-dasharray:94.25;stroke-dashoffset:94.25;
}
.rc-lbl{
  display:flex;align-items:center;gap:7px;
  font-size:10px;font-weight:700;color:var(--t2);flex-shrink:0;letter-spacing:.04em;
  cursor:pointer;touch-action:manipulation;
}
.rc-lbl input{width:18px;height:18px;accent-color:var(--blue);cursor:pointer;}
/* ---- e-stop (bottom-most, largest, hazard-striped) ---- */
.estop-wrap{padding:10px 12px 12px;flex-shrink:0;}
.estop{
  width:100%;height:62px;border:none;border-radius:var(--r-estop);
  background:var(--red);color:#fff;
  font:900 18px/1 inherit;letter-spacing:.18em;
  box-shadow:0 4px 26px var(--red-md),0 2px 4px rgba(0,0,0,.4);
  transition:transform .08s,box-shadow .08s;
  position:relative;overflow:hidden;
  touch-action:none;
}
/* hazard strips on top & bottom edges */
.estop::before{
  content:'';position:absolute;left:0;right:0;top:0;height:7px;
  background:repeating-linear-gradient(-45deg,rgba(0,0,0,.32) 0 9px,transparent 9px 18px);
  pointer-events:none;
}
.estop::after{
  content:'';position:absolute;left:0;right:0;bottom:0;height:7px;
  background:repeating-linear-gradient(-45deg,rgba(0,0,0,.32) 0 9px,transparent 9px 18px);
  pointer-events:none;
}
.estop:active{transform:scaleY(.96);box-shadow:0 2px 12px var(--red-md);}
.estop.latched{
  background:#fff;color:var(--red);
  box-shadow:0 0 0 3px var(--red),0 4px 22px var(--red-md);
  animation:latch 1.1s ease-in-out infinite;
}
.estop.latched::before,.estop.latched::after,
.estop.dim1::before,.estop.dim1::after{display:none;}
.estop.dim1{
  background:var(--red-lo);color:#fff;
  border:2px solid var(--red);box-shadow:none;animation:none;
}
/* ---- keyframes ---- */
@keyframes blink{0%,100%{opacity:1;}50%{opacity:.55;}}
@keyframes hbp{
  0%,100%{opacity:1;box-shadow:0 0 0 3px var(--green-lo);}
  50%{opacity:.72;box-shadow:0 0 0 6px transparent;}
}
@keyframes latch{
  0%,100%{box-shadow:0 0 0 3px var(--red),0 4px 22px var(--red-md);}
  50%{box-shadow:0 0 0 7px var(--red),0 6px 32px var(--red-md);}
}
/* ---- MORE panel (2026-11-28): replaces the stick zone while open; the ARM
   row and the E-STOP stay below it, live. ---- */
.appnav button.more-tab{
  flex:1;font:800 10px/1 inherit;letter-spacing:.12em;color:var(--blue);
  border:1px solid var(--blue-bd);border-radius:var(--r-chip);
  background:var(--blue-lo);padding:7px 4px;
}
body.more-open .appnav button.more-tab{background:var(--blue);color:#fff;}
.more{display:none;flex:1;min-height:0;overflow-y:auto;-webkit-overflow-scrolling:touch;
  padding:8px 12px 4px;flex-direction:column;gap:8px;font-weight:600;}
body.more-open .more{display:flex;}
body.more-open .sticks,body.more-open .spd-seg{display:none;}
.mcard{background:var(--s1);border:1px solid var(--bd);border-radius:var(--r-panel);padding:10px;}
.mcard h3{margin:0 0 7px;font:800 10px/1 inherit;letter-spacing:.12em;color:var(--t2);
  display:flex;align-items:center;gap:6px;}
.mcard h3 .mb{margin-left:auto;font-size:9px;padding:3px 6px;border-radius:var(--r-chip);
  border:1px solid var(--bd);color:var(--t2);letter-spacing:.06em;}
.mcard h3 .mb.ok{border-color:var(--green);color:var(--green);}
.mcard h3 .mb.warn{border-color:var(--amber);color:var(--amber);}
.mcard h3 .mb.bad{border-color:var(--red);color:var(--red);}
.mline{font-size:12px;line-height:1.35;color:var(--text);font-weight:600;}
.mcard h3.msec{margin-top:12px;}
.gp-why{font-size:15px;font-weight:800;color:#f0a500;}
.gp-why:empty{display:none;}
.mhint{font-size:11px;line-height:1.35;color:var(--t2);font-weight:500;margin-top:6px;min-height:1em;}
.mbtns{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:8px;}
.mbtn{border:1px solid var(--bd);border-radius:var(--r-seg);background:var(--s2);color:var(--text);
  font:800 11px/1 inherit;letter-spacing:.08em;padding:12px 6px;position:relative;overflow:hidden;}
.mbtn.wide{grid-column:1/-1;}
.mbtn.sel{border-color:var(--blue);background:var(--blue-lo);color:var(--blue);}
.mbtn.stop{border-color:var(--red);background:var(--red-lo);color:var(--red);}
.mbtn.go{border-color:var(--green);color:var(--green);}
.mbtn:disabled{opacity:.35;}
.mbtn .hold{position:absolute;left:0;top:0;bottom:0;width:0;background:var(--green-md);}
.mlinks{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:8px;}
.mlinks a{text-align:center;text-decoration:none;font:800 10px/1 inherit;letter-spacing:.1em;color:var(--t2);
  border:1px solid var(--bd);border-radius:var(--r-chip);background:var(--s2);padding:10px 4px;}
/* ---- landscape compact ---- */
@media(orientation:landscape)and(max-height:480px){
  .hud{padding:5px 14px;}
  .hud-r+.hud-r{display:none;}
  .cam-panel{margin-top:5px;padding:0 8px;}
  .spd-seg{margin:4px 12px 0;}
  .seg{padding:7px 2px;font-size:9px;}
  .estop-wrap{padding:5px 12px;}
  .estop{height:46px;font-size:15px;}
  .arm-row{padding:4px 12px 0;}
  .arm-btn{height:38px;}
  .sticks{padding:4px 12px 2px;gap:4px;}
  .padrow{min-height:90px;}
}
</style>
</head>
<body>

<!-- disconnected / deadman overlay — requires explicit dismiss before re-arm -->
<div id="overlay" class="hidden">
  <div class="ov-icon">&#9888;</div>
  <div class="ov-title" id="ov-title">DISCONNECTED</div>
  <div class="ov-sub"  id="ov-sub">Robot stopped &middot; reconnecting&hellip;</div>
  <button class="ov-btn hidden" id="ov-key">ENTER DRIVE KEY</button>
  <button class="ov-btn" id="ov-btn">DISMISS</button>
</div>

<!-- iOS Add-to-Home-Screen hint (dismissible, not shown in standalone mode) -->
<div id="a2hs" class="hidden">
  <span id="a2hs-msg">Tap <b>&#8679; Share</b> &rarr; <b>Add to Home Screen</b> for full-screen mode</span>
  <button id="a2hs-dismiss">&#x2715;</button>
</div>

<!-- App navigation (links only; leaving /drive ends the session as before) -->
<nav class="appnav" id="appnav">
  <button type="button" class="more-tab" id="more-tab">MORE</button>
  <a href="/navigate">NAVIGATE</a>
  <a href="/map">MAP</a>
  <a href="/">DASHBOARD</a>
</nav>

<!-- HUD — link status + CAM toggle in header, compact chip rows below -->
<div class="hud">
  <div class="hud-r">
    <div class="dot" id="dot"></div>
    <span class="lnk" id="lnklbl">CONNECTING</span>
    <div class="sp"></div>
    <button class="cam-btn" id="cam-btn"><span class="cd"></span><span>CAM OFF</span></button>
  </div>
  <div class="hud-r">
    <span class="chip" id="c-rtt">RTT &mdash;</span>
    <span class="chip" id="c-arm">DISARMED</span>
    <span class="chip" id="c-batt">BATT &mdash;</span>
  </div>
  <div class="hud-r">
    <span class="chip" id="c-cap">CAP &mdash;</span>
    <span class="chip" id="c-dm">DM &mdash;</span>
    <span class="chip" id="c-rc">RC &mdash;</span>
    <span class="chip" id="c-mode">MODE &mdash;</span>
  </div>
</div>

<!-- Camera panel (below HUD; hidden until CAM on + camera_available) -->
<div class="cam-panel" id="cam-panel">
  <div class="cam-img-wrap" id="cam-wrap" style="display:none">
    <img id="cam-img" alt="camera feed">
    <span class="cam-hint" id="cam-hint"></span>
  </div>
</div>

<!-- MORE panel (2026-11-28): everyday controls without leaving /drive, so the
     drive session, ARM and E-STOP stay live. Replaces the stick zone while open. -->
<div class="more" id="more">
  <div class="mcard">
    <h3>FOLLOW-ME <span class="mb" id="m-fm-badge">&mdash;</span></h3>
    <div class="mline" id="m-fm-line">&hellip;</div>
    <div class="mbtns">
      <button type="button" class="mbtn wide go" id="m-fm-start"><span class="hold" id="m-fm-hold"></span><span id="m-fm-start-l">HOLD TO START FOLLOW-ME</span></button>
      <button type="button" class="mbtn wide stop" id="m-fm-stop" style="display:none">STOP FOLLOW-ME</button>
      <button type="button" class="mbtn wide stop" id="m-nav-stop" style="display:none">STOP WAYPOINT RUN</button>
    </div>
    <div class="mhint" id="m-fm-hint">Needs the robot armed and a person in view. The E-STOP below also ends follow-me and waypoint runs.</div>
  </div>
  <div class="mcard">
    <h3>GATE PASS <span class="mb" id="m-gp-badge">&mdash;</span></h3>
    <div class="mline" id="m-gp-line">&hellip;</div>
    <div class="mline gp-why" id="m-gp-why"></div>
    <div class="mbtns">
      <button type="button" class="mbtn wide go" id="m-gp-watch">WATCH GATE</button>
      <button type="button" class="mbtn" id="m-gp-open">ALREADY OPEN</button>
      <button type="button" class="mbtn go" id="m-gp-go" disabled>ALREADY OPEN: GO</button>
      <button type="button" class="mbtn wide" id="m-gp-nowire">ALREADY OPEN, NO WIRE ABOVE</button>
      <button type="button" class="mbtn wide stop" id="m-gp-cancel">STOP / CANCEL</button>
    </div>
    <div class="mhint" id="m-gp-hint">Park 2-4 m in front of the gate, armed, sticks still, and stand BEHIND the robot. WATCH GATE starts by itself once the gate is seen closed, then open and clear. ALREADY OPEN, then GO when it reads OPEN. Any stick, the E-STOP or STOP / CANCEL ends it. Reads too narrow at an open gate in the evening: it can be the sky. Use NO WIRE ABOVE only after you looked.</div>
  </div>
  <div class="mcard">
    <h3>NETTING MUTE <span class="mb" id="m-net-badge">&mdash;</span></h3>
    <div class="mbtns">
      <button type="button" class="mbtn wide" id="m-net-btn">NETTING LOADED: MUTE CORRIDOR</button>
    </div>
    <div class="mhint" id="m-net-hint">Netting over the lens, armed, MANUAL. Drops by itself when the corridor sees past it, on a person or animal, on disarm or after 15 min. The 0.8 m stop stays on.</div>
  </div>
  <div class="mcard">
    <h3>CHARGER <span class="mb" id="m-ch-badge">&mdash;</span></h3>
    <div class="mline" id="m-ch-line">&hellip;</div>
    <div class="mbtns">
      <button type="button" class="mbtn" data-cm="hold">HOLD 50 %</button>
      <button type="button" class="mbtn" data-cm="full">CHARGE FULL</button>
      <button type="button" class="mbtn" data-cm="on">PLUG ON</button>
      <button type="button" class="mbtn" data-cm="off">PLUG OFF</button>
      <button type="button" class="mbtn wide stop" id="m-ch-clear" style="display:none">CLEAR FAULT</button>
    </div>
    <div class="mhint" id="m-ch-hint">Hold keeps the pack near 50 % by rested cell voltage. Charge Full fills it once and returns to Hold after the next drive.</div>
  </div>
  <div class="mcard">
    <h3>BLUETOOTH SERIAL <span class="mb" id="m-bt-badge">&mdash;</span></h3>
    <div class="mline" id="m-bt-line">&hellip;</div>
    <div class="mbtns">
      <button type="button" class="mbtn wide go" id="m-bt-btn">CONNECT BLUETOOTH</button>
    </div>
    <div class="mhint" id="m-bt-hint">A second link beside Wi-Fi, for phones paired with the robot. CONNECT and pick "walle". The robot takes each command from whichever link brings it first. The stop rules do not change.</div>
    <h3 class="msec">PAIRING <span class="mb" id="m-pair-badge">&mdash;</span></h3>
    <div class="mline" id="m-pair-line">&hellip;</div>
    <div class="mbtns">
      <button type="button" class="mbtn wide go" id="m-pair-btn">PAIR A PHONE</button>
    </div>
    <div id="m-pair-list"></div>
    <div class="mhint" id="m-pair-hint">PAIR A PHONE opens the robot for new phones for 2 minutes (disarmed only; arming closes it). In that time pair "walle" in the phone's Android Bluetooth settings. Only paired phones get the Bluetooth serial link.</div>
    <h3 class="msec">BLUETOOTH LE <span class="mb" id="m-ble-badge">&mdash;</span></h3>
    <div class="mline" id="m-ble-line">&hellip;</div>
    <div class="mbtns">
      <button type="button" class="mbtn wide go" id="m-ble-btn">CONNECT BLE</button>
    </div>
    <div class="mhint" id="m-ble-hint">Bluetooth Low Energy, beside serial and Wi-Fi (no pairing needed). CONNECT BLE and pick "walle". A lost packet is skipped, never queued. Same stop rules.</div>
  </div>
  <div class="mcard">
    <h3>GPS / RTK <span class="mb" id="m-gps-badge">&mdash;</span></h3>
    <div class="mline" id="m-gps-line">&hellip;</div>
  </div>
  <div class="mcard">
    <h3>PAGES</h3>
    <div class="mlinks">
      <a href="/navigate">WAYPOINTS</a>
      <a href="/map">MAP</a>
      <a href="/calibrate">CALIBRATE</a>
      <a href="/">DASHBOARD</a>
      <a href="/debug">DEBUG</a>
    </div>
    <div class="mhint">Opening a page ends this drive session (the phone disarms). Use Back, or the Drive link on that page, to return.</div>
  </div>
</div>

<!-- Drive zone — joystick bottom-anchored, live L/R track gauges flanking -->
<div class="sticks">
  <div class="padrow">
    <div class="gauge">
      <div class="gbar"><div class="gfill pos" id="gfillL"></div></div>
      <span class="glab">L</span>
    </div>
    <div class="pad" id="padS">
      <div class="pad-guide"></div>
      <div class="pknob" id="knobS"></div>
    </div>
    <div class="gauge">
      <div class="gbar"><div class="gfill pos" id="gfillR"></div></div>
      <span class="glab">R</span>
    </div>
  </div>
  <div class="slbl">↑ FWD / REV ↓ &nbsp;&nbsp; ← STEER →</div>
</div>

<!-- Speed segmented control -->
<div class="spd-seg" id="spd-seg">
  <button class="seg on" data-l="slow">SLOW</button>
  <button class="seg"    data-l="normal">NORMAL</button>
  <button class="seg"    data-l="fast">FAST</button>
</div>

<!-- ARM row -->
<div class="arm-row">
  <div class="dm-banner hidden" id="dm-banner">Deadman tripped: the page was hidden or the connection paused. Press and hold ARM to resume.</div>
  <div class="arm-outer">
    <button class="arm-btn" id="arm-btn">HOLD TO ARM</button>
    <svg class="arm-ring" viewBox="0 0 32 32" aria-hidden="true">
      <circle class="r-bg" cx="16" cy="16" r="15"/>
      <circle class="r-fg" cx="16" cy="16" r="15" id="ring" transform="rotate(-90 16 16)"/>
    </svg>
  </div>
  <label class="rc-lbl">
    <input type="checkbox" id="rc-in-hand">
    <span>RC in hand</span>
  </label>
</div>

<!-- E-STOP — bottom-most, largest control, nearest the thumb -->
<div class="estop-wrap">
  <button class="estop" id="estop">E &mdash; STOP</button>
</div>

<script>
'use strict';

/* ---- config ---- */
const QS       = new URLSearchParams(location.search);
const ARM_MS   = 520;     // >= 500 ms server minimum
const RING_C   = 94.25;   // 2*pi*15 — ring circumference for 32x32 SVG, r=15

/* ---- drive key (Item F; on everywhere since 2026-12-19) ----
   The page loads without the key; the WebSocket and the Bluetooth links need
   it. driveKeyStart / driveKeyRefused / driveKeyEnter are in the PURE block. */
var KEY_STORE = {
  get: function() { try { return localStorage.getItem('walle-teleop-token'); } catch(_) { return null; } },
  set: function(v) { try { localStorage.setItem('walle-teleop-token', v); } catch(_) {} },
  del: function() { try { localStorage.removeItem('walle-teleop-token'); } catch(_) {} }
};
function askKey(msg) { try { return window.prompt(msg, ''); } catch(_) { return null; } }
const KEY0 = driveKeyStart(QS.get('token'), KEY_STORE, askKey);
const TOKEN = KEY0.key;
var keyAsked = KEY0.asked;   /* the one automatic prompt of this page load is used */
var keyRefused = false;

/* ---- state ---- */
let ws = null, connected = false;   /* connected: some link (Wi-Fi or Bluetooth) is up */
let wsOpen = false;
let rtt = null, lastSt = {}, seq = 1;
var scCur = null, scAt = 0;   /* newest status counter held, and when it came */
/* BLE counters are a space of their own (fourth review): the BLE relay
   stamps a counter on every read it serves, so BLE frames echo the BLE
   counter and Wi-Fi / serial frames the hub's. Set by the BLE block. */
var bleSc = null, bleScAt = 0;
/* Two links (2026-12-17, docs/phone_bluetooth_link_design.md): every message
   carries this page's phone id and one sequence number for all message
   types, and goes out on every link that is up. The robot executes the
   newest copy from whichever link delivers it first and drops the rest. */
const PID = (function() {
  var a = new Uint8Array(8);
  (window.crypto || window.msCrypto).getRandomValues(a);
  return Array.prototype.map.call(a, function(b) { return ('0' + b.toString(16)).slice(-2); }).join('');
})();
var statusAt = {wifi: 0, bt: 0, ble: 0};   /* performance.now() of the last status per link */
const PAGE_T0 = performance.now();

/* PURE:begin — small pure functions; pi_app/tests/test_phone_link_js.py runs
   them under node. No DOM, no globals. */

/* The kind of a message for the Bluetooth send queue. */
function btKind(o) {
  if (o.type === 'drive') return (o.left === 0 && o.right === 0) ? 'neutral' : 'drive';
  return String(o.type);
}
/* Queue a frame for the Bluetooth link (2026-12-17 review). A newer frame
   replaces a queued older frame of the same kind, so a stalled link never
   piles up old frames and the newest one is always next. A neutral also
   replaces queued forward frames (the release must win). E-STOP, disarm
   and neutral are never dropped: at most a newer copy replaces them.
   The queue holds at most one frame of each kind. */
function btQueuePush(q, it) {
  var out = [];
  for (var i = 0; i < q.length; i++) {
    var k = q[i].kind;
    if (k === it.kind) continue;
    if (it.kind === 'neutral' && k === 'drive') continue;
    out.push(q[i]);
  }
  out.push(it);
  return out;
}
/* Header state. A link counts as up only while statuses arrive on it (the
   last one under 1 s ago); "LINK DOWN" and the overlay otherwise, after a
   2 s grace at page start. */
function linkView(now, atWifi, atBt, t0, atBle) {
  var w = atWifi > 0 && now - atWifi < 1000;
  var b = atBt > 0 && now - atBt < 1000;
  var e = atBle > 0 && now - atBle < 1000;
  var names = [];
  if (w) names.push('WIFI');
  if (b) names.push('BT');
  if (e) names.push('BLE');
  var up = names.length > 0;
  return {
    name: up ? names.join('+') : 'LINK DOWN',
    connected: up,
    overlay: !up && now - t0 > 2000
  };
}
/* BLE packets, version 2 (pi_app/io/ble_link_proto.py has the byte tables
   and the Python twin; test_ble_link.py checks both ways). Every packet fits
   20 bytes. The phone READS its own mailbox (no notifications: BlueZ sends
   those to every central). Every frame carries a 6-byte HMAC keyed with the
   session key K (token + both nonces); every status the robot answers too. */
var BLE_KINDS = {hb: 1, drive: 2, arm: 3, disarm: 4, estop: 5, clear_estop: 6, speed: 7};
var BLE_SPEEDS = ['slow', 'normal', 'fast'];
var BLE_TRIPPED = ['', 'estop', 'deadman', 'link_hold', 'driver_left', 'rc_override', 'user'];
function bleUnit(v) {
  v = Number(v);
  if (!isFinite(v)) v = 0;
  return Math.round(Math.max(-1, Math.min(1, v)) * 10000);
}
/* The 13 bytes of a command frame before its MAC, or null. */
function bleEncodeBody(o) {
  var k = BLE_KINDS[o.type];
  if (!k || typeof o.seq !== 'number' || !(o.seq >= 0) || o.seq > 0xffffffff) return null;
  var d = new DataView(new ArrayBuffer(13));
  var flags = 0, a = 0, r = 0;
  if (o.rc_in_hand) flags |= 1;
  var hasSc = typeof o.sc === 'number' && typeof o.sh === 'number';
  if (hasSc) flags |= 2;
  if (o.type === 'drive') { a = bleUnit(o.left); r = bleUnit(o.right); }
  else if (o.type === 'arm') {
    a = Math.max(0, Math.min(65535, Math.round(Number(o.hold_ms) || 0)));
    if (a > 32767) a -= 65536;
  } else if (o.type === 'speed') { a = BLE_SPEEDS.indexOf(o.level); }
  d.setUint8(0, k);
  d.setUint8(1, flags);
  d.setUint32(2, o.seq, true);
  d.setUint16(6, hasSc ? (o.sc & 0xffff) : 0, true);
  d.setUint8(8, hasSc ? Math.min(255, Math.floor(Math.max(0, o.sh) / 4)) : 0);
  d.setInt16(9, a, true);
  d.setInt16(11, r, true);
  return Array.prototype.slice.call(new Uint8Array(d.buffer));
}
function bleLinkFrame(np) { return [0x10, 2].concat(np); }
function bleHexBytes(h) {
  var out = [];
  for (var i = 0; i + 1 < h.length; i += 2) out.push(parseInt(h.substr(i, 2), 16));
  return out;
}
function bleHex(arr) { return arr.map(function (b) { return ('0' + b.toString(16)).slice(-2); }).join(''); }
/* The handshake answer: pid (8 bytes) + HMAC (32 bytes) in parts of 18. */
function bleAuthParts(pidHex, macHex) {
  var blob = bleHexBytes(pidHex).concat(bleHexBytes(macHex));
  var parts = [];
  for (var i = 0, o = 0; o < blob.length; i++, o += 18) parts.push([0x11, i].concat(blob.slice(o, o + 18)));
  return parts;
}
/* One mailbox read: {type, ..., body, mac} (MAC not checked here), or null. */
function bleParseRead(a) {
  var n = a.length;
  if (!n) return {type: 'empty'};
  var d = new DataView(new Uint8Array(a).buffer);
  var k = a[0];
  if (k === 0x81 && n === 17) return {type: 'hello', nonce: bleHex(a.slice(1))};
  if (k === 0x83 && n === 2) return {type: 'error', error: ({1: 'unauthorized', 2: 'bt_needs_token', 3: 'busy'})[a[1]] || 'error'};
  if (k === 0x82 && n === 7) return {type: 'auth_ok', body: a.slice(0, 1), mac: a.slice(1)};
  if (k === 0x84 && n === 18) {
    var f = a[1], rcb = a[2], tr = a[3], sp = rcb >> 4;
    var hb = d.getUint16(4, true), bat = d.getUint16(6, true);
    return {
      type: 'status', compact: true, body: a.slice(0, 12), mac: a.slice(12),
      armed: !!(f & 1), estop_latched: !!(f & 2), estop_clear_gated: !!(f & 4),
      link_hold: !!(f & 8), has_driver: !!(f & 16), is_driver: !!(f & 32),
      rc_state: (f & 64) ? [!!(rcb & 1), !!(rcb & 2)] : null,
      speed_level: sp < BLE_SPEEDS.length ? BLE_SPEEDS[sp] : null,
      tripped_reason: tr < BLE_TRIPPED.length ? (BLE_TRIPPED[tr] || null) : 'other',
      heartbeat_age_ms: hb === 0xffff ? null : hb,
      battery_v: bat === 0xffff ? null : bat / 100,
      sc: (f & 128) ? d.getUint16(8, true) : null,
      rx_seq: d.getUint16(10, true)
    };
  }
  return null;
}
/* The page's handshake gate (round-3 review). st: {phase, answered}; phase
   'link' (LINK written, waiting for HELLO), 'auth' (answer written),
   'up'. It answers ONE HELLO, only in its own handshake, never after
   auth_ok; an ERROR outside its handshake is ignored; an ERROR in it means
   retry later. Nothing here can change the saved CONNECT choice. */
function bleHandshake(st, m) {
  if (!m) return {st: st, act: 'none'};
  if (m.type === 'hello') {
    if (st.phase === 'link' && !st.answered) return {st: {phase: 'auth', answered: true}, act: 'answer'};
    return {st: st, act: 'none'};
  }
  if (m.type === 'auth_ok') {
    if (st.phase === 'auth') return {st: st, act: 'check_auth_ok'};
    return {st: st, act: 'none'};
  }
  if (m.type === 'error') {
    if (st.phase === 'link' || st.phase === 'auth') return {st: st, act: 'retry', reason: m.error};
    return {st: st, act: 'none'};
  }
  return {st: st, act: 'none'};
}
/* A verified status counts for the link only when it is new (another
   counter than the last one read) and the robot has seen this link's recent
   frames (rx_seq within 50 of the newest sequence number written on it). */
function bleStatusFresh(m, lastSc, lastSent) {
  if (m.sc == null || m.sc === lastSc) return false;
  return ((lastSent - m.rx_seq) & 0xffff) < 50;
}
/* Reconnect delay after the n-th failure in a row: 0.5, 1, 2, 4, 5, 5 ... s. */
function bleBackoffMs(n) { return Math.min(5000, 500 * Math.pow(2, Math.max(0, n))); }
/* HMAC-SHA256 helpers (crypto.subtle: the browser, and node for the tests). */
function bleHmacRaw(keyBytes, dataBytes) {
  return crypto.subtle.importKey('raw', new Uint8Array(keyBytes), {name: 'HMAC', hash: 'SHA-256'}, false, ['sign'])
    .then(function (k) { return crypto.subtle.sign('HMAC', k, new Uint8Array(dataBytes)); })
    .then(function (buf) { return Array.prototype.slice.call(new Uint8Array(buf)); });
}
function bleUtf8(s) { return Array.prototype.slice.call(new TextEncoder().encode(s)); }
/* Session key K and the auth answer, from the token and both nonces. */
function bleKeys(token, nrHex, npHex, pid) {
  var tk = bleUtf8(token);
  return Promise.all([
    bleHmacRaw(tk, bleUtf8('walle-ble-v2|key|' + nrHex + '|' + npHex + '|' + pid)),
    bleHmacRaw(tk, bleUtf8('walle-ble-v2|auth|' + nrHex + '|' + npHex + '|' + pid))
  ]).then(function (r) { return {key: r[0], authHex: bleHex(r[1])}; });
}
/* 6-byte MAC: HMAC(K, prefix + body). Prefixes: F frame, S status, A auth_ok. */
function bleMac6(key, prefix, body) {
  return bleHmacRaw(key, [prefix.charCodeAt(0)].concat(body)).then(function (m) { return m.slice(0, 6); });
}
function bleSameBytes(a, b) {
  if (!a || !b || a.length !== b.length) return false;
  var x = 0;
  for (var i = 0; i < a.length; i++) x |= a[i] ^ b[i];
  return x === 0;
}
/* Round-trip age bound (2026-12-17 second review, phone_link.py): every
   status carries a counter sc; every frame carries the newest counter the
   page holds and how long it has held it (sh, ms). Take a status counter
   when it is newer (16-bit wrap), or when the one held is too old to use
   (over SC_HOLD_MAX_MS: also covers a restarted robot). */
var SC_HOLD_MAX_MS = 1000;
function scTake(c, cur, at, now) {
  if (typeof c !== 'number') return false;
  if (cur == null || !(at > 0) || now - at > SC_HOLD_MAX_MS) return true;
  var d = (c - cur) & 0xffff;
  return d > 0 && d < 0x8000;
}
/* ARM is only worth sending with a status counter that is still usable
   (the robot drops an arm whose hold is over 1 s, or that has none). */
function armReady(now, at) { return at > 0 && now - at < SC_HOLD_MAX_MS - 200; }
/* BLE GATT scheduler (fourth review). Chrome runs one GATT operation at a
   time, so one decision per free slot: 'read' (the mailbox), 'write' (queue
   item idx) or 'none'. Writes go E-STOP, disarm, neutral first, then the
   queue's order. A read is due every period ms whatever the queue holds:
   when it is due it takes the next slot, except that ONE urgent frame
   (E-STOP, disarm, neutral) may go just before it (deferred marks that it
   did). So the statuses, and with them the E-STOP acknowledgement, never
   starve, and a stop is never held behind a read. The other way round, two
   reads never follow each other while frames wait (a read that takes
   longer than the period, at a long connection interval, would otherwise
   leave no slot for the heartbeat). */
var BLE_URGENT = ['estop', 'disarm', 'neutral'];
function blePick(kinds) {
  for (var u = 0; u < BLE_URGENT.length; u++) {
    var i = kinds.indexOf(BLE_URGENT[u]);
    if (i >= 0) return i;
  }
  return kinds.length ? 0 : -1;
}
function bleSchedule(s) {
  /* s: {busy, now, lastRead, period, canRead, canWrite, kinds, deferred, lastOp,
     hsPending} */
  if (s.busy) return {op: 'none', idx: -1, deferred: !!s.deferred};
  /* A handshake write (LINK, AUTH) is the only thing before authentication
     besides reads, and it takes the next free slot. */
  if (s.hsPending) return {op: 'hs', idx: -1, deferred: !!s.deferred};
  var due = !!s.canRead && s.now - s.lastRead >= s.period;
  var idx = s.canWrite ? blePick(s.kinds) : -1;
  if (due && idx >= 0 && s.lastOp === 'read') return {op: 'write', idx: idx, deferred: true};
  if (due) {
    if (!s.deferred && idx >= 0 && BLE_URGENT.indexOf(s.kinds[idx]) >= 0)
      return {op: 'write', idx: idx, deferred: true};
    return {op: 'read', idx: -1, deferred: false};
  }
  if (idx >= 0) return {op: 'write', idx: idx, deferred: false};
  return {op: 'none', idx: -1, deferred: false};
}
/* The one GATT slot (final review): every GATT operation, the LINK and
   AUTH writes included, holds it. It belongs to a generation (one BLE
   connection) and an operation id; a completion frees it only when both
   match, so an operation of an older connection that resolves late never
   frees the current one. A timeout or a drop frees it and moves on: the
   ids keep growing, so the old operation matches nothing afterwards. */
var BLE_OP_TIMEOUT_MS = 1500;   /* under the 3 s no-status watchdog */
function bleSlotTake(slot, gen, now) {
  if (slot.busy) return null;
  return {busy: true, gen: gen, id: slot.id + 1, since: now};
}
function bleSlotDone(slot, gen, id) {
  if (!slot.busy || slot.gen !== gen || slot.id !== id) return slot;
  return {busy: false, gen: slot.gen, id: slot.id, since: 0};
}
function bleSlotExpired(slot, now) { return slot.busy && now - slot.since > BLE_OP_TIMEOUT_MS; }
function bleSlotFree(slot) { return {busy: false, gen: slot.gen, id: slot.id, since: 0}; }
/* The robot's refusal of a Bluetooth link, in plain words (2026-12-18).
   hold: it cannot succeed until the operator acts (the robot's drive key
   off, or a wrong key on this phone). Serial then waits for a tap on
   CONNECT; BLE retries every 30 s with the reason kept on the card. busy:
   retried as before. */
var BT_REFUSALS = {
  bt_needs_token: 'Robot refused: its drive key is switched off',
  unauthorized: 'Robot refused: wrong drive key on this phone',
  busy: 'Robot refused: another phone holds the link',
  /* Serial since 2026-12-19: paired phones only (no key). */
  not_paired: 'This phone is not paired with the robot. Open PAIR A PHONE first',
  bt_open: 'Robot refused: its Bluetooth is open to every phone outside a pairing window',
  bt_check_failed: 'Robot refused: it could not check this phone\'s pairing',
  bt_old_agent: 'Robot refused: its old pairing helper is still installed (install_bt_pairing.sh)'
};
function btRefusal(code) {
  var known = Object.prototype.hasOwnProperty.call(BT_REFUSALS, code);
  return {text: known ? BT_REFUSALS[code] : 'Robot refused the link',
          hold: code === 'bt_needs_token' || code === 'unauthorized' || code === 'not_paired'};
}
/* The serial port could not be chosen or opened. An unpaired phone never
   reaches the robot (the link must be encrypted, which needs the pairing),
   so the browser's error is all the page gets: say what it usually means. */
function btOpenFailText(what, e) {
  return what + ': ' + ((e && e.message) || e) +
    '. If this phone is not paired with the robot, open PAIR A PHONE first.';
}
/* The PAIRING section of the Bluetooth card (2026-12-19). st: the answer of
   GET /api/teleop/bt/pairing, or null (no answer). ageS: seconds since it
   came, for the countdown. */
function btPairView(st, ageS) {
  var v = {badge: '', cls: '', line: '', btn: 'PAIR A PHONE', btnCls: 'go', disabled: true,
           open: false, phones: [], forget: false};
  if (!st) { v.badge = 'NO ANSWER'; v.cls = 'warn'; v.line = 'No answer from the robot.'; return v; }
  if (st.available === false) {
    v.badge = 'N/A'; v.cls = 'bad';
    v.line = 'The robot\'s Bluetooth helper (wall-e-spp) does not answer, so phones cannot be paired.';
    return v;
  }
  var ph = st.phones || [];
  for (var i = 0; i < ph.length; i++) {
    v.phones.push({addr: String(ph[i].addr || ''),
                   label: (ph[i].name ? String(ph[i].name) : 'phone') + ' \u00b7 ' + String(ph[i].addr || '') +
                          (ph[i].connected ? ' \u00b7 connected' : '')});
  }
  v.forget = st.armed === false;
  if (st.window_open) {
    var left = Math.max(0, Math.ceil((Number(st.remaining_s) || 0) - (ageS || 0)));
    v.badge = 'OPEN ' + left + ' s'; v.cls = 'warn'; v.open = true;
    v.line = 'Pair "walle" in this phone\'s Bluetooth settings now. Closes by itself in ' + left +
             ' s, and at once when the robot arms.';
    v.btn = 'CLOSE PAIRING'; v.btnCls = 'stop'; v.disabled = false;
    return v;
  }
  if (st.old_agent) {
    v.badge = 'OLD AGENT'; v.cls = 'bad';
    v.line = 'The robot\'s old pairing helper is still installed, so it refuses every Bluetooth ' +
             'serial link. Run bin/install_bt_pairing.sh on the robot.';
    return v;
  }
  if (st.open_outside_window) {
    v.badge = 'OPEN!'; v.cls = 'bad';
    v.line = 'The robot\'s Bluetooth was found open to every phone outside a pairing window; ' +
             'it refuses Bluetooth links until that ends.';
    return v;
  }
  v.badge = 'CLOSED';
  var n = v.phones.length;
  var paired = n ? n + ' paired phone' + (n > 1 ? 's' : '') + '.' : 'No paired phone.';
  if (st.armed === true) { v.line = paired + ' Disarm to pair a phone.'; return v; }
  if (st.armed !== false) { v.line = paired + ' Robot arm state unknown: pairing stays shut.'; return v; }
  v.line = paired; v.disabled = false;
  return v;
}
/* The robot's answer to PAIR A PHONE / FORGET, in plain words. */
function btPairReply(r) {
  if (r && r.ok) return 'OK';
  var e = r && r.error;
  return ({armed: 'Refused: disarm first',
           robot_state_unknown: 'Refused: the robot\'s arm state is unknown',
           relay_unreachable: 'Refused: the Bluetooth helper (wall-e-spp) does not answer',
           bluez: 'Refused: Bluetooth on the robot did not answer',
           unknown_addr: 'That phone is not paired',
           old_agent: 'Refused: the old pairing helper is still installed',
           unauthorized: 'Refused: drive key'})[e] || ('Refused' + (e ? ': ' + e : ''));
}
/* Drive key (2026-12-19). store: get() / set(v) / del(); ask(msg) returns the
   typed text or null. At most one automatic prompt per page load; a blank
   answer is never kept once the robot has refused. */
function driveKeyStart(qsKey, store, ask) {
  if (qsKey != null) {   /* ?token= in the URL wins; kept only when not blank */
    if (qsKey !== '') store.set(qsKey);
    return {key: qsKey, asked: false};
  }
  var k = store.get();
  if (k != null) return {key: k, asked: false};
  /* First start: the robot's answer is not known yet. A blank answer is kept
     (a robot with the key off never asks again); a refusal drops it. */
  k = ask('Drive key for this robot:');
  k = k == null ? '' : String(k).trim();
  store.set(k);
  return {key: k, asked: true};
}
/* The robot refused the key. Returns 'reload' (a new key is kept) or 'manual'
   (no automatic prompt left, or nothing typed: the page offers a button). */
function driveKeyRefused(key, asked, store, ask) {
  store.del();
  if (asked) return 'manual';
  var k = ask((key ? 'Wrong drive key.' : 'This robot needs its drive key.') +
              ' Enter the drive key:');
  k = k == null ? '' : String(k).trim();
  if (!k) return 'manual';
  store.set(k);
  return 'reload';
}
/* The ENTER DRIVE KEY button. True: a new key is kept, reload the page. A
   blank or cancelled entry changes nothing. */
function driveKeyEnter(store, ask) {
  var k = ask('Enter the drive key:');
  k = k == null ? '' : String(k).trim();
  if (!k) return false;
  store.set(k);
  return true;
}
/* PURE:end */
let leftV = 0, rightV = 0;   // mixed arcade values, sent as tank protocol
let stickX = 0, stickY = 0;  // raw joystick axes [-1,1]
let clientId = null;          // server-issued single-driver id (DEFECT-1)

/* ---- arcade mix ---- */
const STEER_GAIN = 0.8;
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function applyArcadeMix() {
  /* throttle = -y (stick up = +1), steer = x */
  var throttle = -stickY;
  var steer    = stickX;
  leftV  = clamp(throttle + STEER_GAIN * steer, -1, 1);
  rightV = clamp(throttle - STEER_GAIN * steer, -1, 1);
  paintGauges();
}

/* ---- live L/R track gauges — presentational mirror of the commanded
   trackL/trackR (leftV/rightV). They read zero unless the session is
   actually armed, not e-stopped, and the link is up — i.e. they reflect
   what is being SENT, not raw stick deflection. ---- */
var gfillL = null, gfillR = null;  // resolved after DOM parse (below script start)
function setGauge(el, v) {
  if (!el) return;
  var mag = Math.min(1, Math.abs(v));
  el.className = 'gfill ' + (v >= 0 ? 'pos' : 'neg');
  el.style.height = (mag * 50).toFixed(1) + '%';
}
function paintGauges() {
  var live = !!lastSt.armed && !lastSt.link_hold && !lastSt.estop_latched && connected;
  setGauge(gfillL, live ? leftV  : 0);
  setGauge(gfillR, live ? rightV : 0);
}

/* ---- WebSocket ---- */
function wsUrl() {
  var p = location.protocol === 'https:' ? 'wss' : 'ws';
  var u = p + '://' + location.host + '/ws/drive';
  return TOKEN ? u + '?token=' + encodeURIComponent(TOKEN) : u;
}
function linkUp(name) { return statusAt[name] > 0 && performance.now() - statusAt[name] < 1000; }
var downShown = false;
function updateConnected() {
  var v = linkView(performance.now(), statusAt.wifi, statusAt.bt, PAGE_T0, statusAt.ble);
  connected = v.connected;
  if (connected && downShown) { downShown = false; hideOverlay(); }
  if (v.overlay && !downShown) { downShown = true; showOverlay('disconnected'); }
  renderConn();
  renderArm();   /* "WAITING FOR ROBOT STATUS" follows the status counter's age */
}
setInterval(updateConnected, 250);
function onStatus(m, link) {
  statusAt[link] = performance.now();
  /* BLE counters belong to the BLE relay; the BLE block keeps them. */
  if (link !== 'ble' && scTake(m.sc, scCur, scAt, statusAt[link])) { scCur = m.sc; scAt = statusAt[link]; }
  /* A BLE status is compact (the fields the page acts on); the rest stays
     from the last full status. */
  if (m.compact) m = Object.assign({}, lastSt, m);
  if (!connected) updateConnected();
  var wasArmed = lastSt.armed;
  lastSt = m;
  if (!m.armed) armPending = false;
  if (m.estop_latched) estopAcked();
  if (!m.armed && !m.link_hold) disarmAcked();
  if (speedWant != null && m.speed_level === speedWant) speedAcked();
  if (m.echo_ts != null) rtt = Math.max(0, Math.round(performance.now() - m.echo_ts));
  if (!wasArmed && m.armed) startDriveLoop();
  renderAll();
  updateCamFromStatus(m);
}
window.__onStatus = onStatus;
window.__updateConnected = updateConnected;
function connect() {
  ws = new WebSocket(wsUrl());
  ws.onopen  = function() { wsOpen = true; };
  ws.onclose = function() {
    wsOpen = false; clientId = null; statusAt.wifi = 0;
    updateConnected();
    setTimeout(connect, 800);
  };
  ws.onerror = function() { try { ws.close(); } catch(_) {} };
  ws.onmessage = function(ev) {
    var m; try { m = JSON.parse(ev.data); } catch(_) { return; }
    if (m.type === 'hello') { clientId = m.client_id; return; }
    if (m.type === 'error') { onKeyRefused(); return; }
    if (m.type !== 'status') return;
    onStatus(m, 'wifi');
  };
}
/* One message, every link: tag it once, send the same line on each. */
function send(o) {
  o.pid = PID;
  o.seq = seq++;
  if (o.t == null) o.t = performance.now();
  if (scCur != null) {   /* floor: a hold too short only makes the bound longer */
    o.sc = scCur;
    o.sh = Math.max(0, Math.floor(performance.now() - scAt));
  }
  var line = JSON.stringify(o);
  if (ws && ws.readyState === 1) { try { ws.send(line); } catch(_) {} }
  if (window.__btSend) window.__btSend(line, btKind(o));
  if (window.__bleSend) window.__bleSend(o, btKind(o));
}

/* Neutral / no-input drive intent (same payload as a released stick). */
function sendNeutral() {
  stickX = stickY = 0; leftV = rightV = 0;
  send({type:'drive', left: 0, right: 0});
  var knob = document.getElementById('knobS');
  var pad  = document.getElementById('padS');
  if (knob) { knob.classList.remove('drag'); knob.style.left = '50%'; knob.style.top = '50%'; }
  if (pad) pad.classList.remove('fwd', 'rev');
  paintGauges();
}

/* ---- drive loops — identical timing to tranche-1 minimal UI ---- */
/* heartbeat 10 Hz */
setInterval(function() { send({type:'hb'}); }, 100);
/* drive 15 Hz while armed, including link hold. The server drops a
   non-neutral stick until a fresh heartbeat and an explicit (0, 0), so
   releasing the stick is what resumes — the loop has to stay running. */
function driveTick() {
  if (lastSt.armed) send({type:'drive', left: leftV, right: rightV});
}
var driveTimer = setInterval(driveTick, 66);
function stopDriveLoop() {
  if (driveTimer != null) { clearInterval(driveTimer); driveTimer = null; }
}
function startDriveLoop() {
  if (driveTimer == null) driveTimer = setInterval(driveTick, 66);
}

/* ---- client-side safety belt: zero sticks immediately on page hide ----
   Stop the drive loop so a later visible tab does not auto-resume driving.
   Re-arm (armed false→true) is what starts the loop again. The server
   cannot tell "tab hidden" from "connection paused"; both look like a
   stale heartbeat, so the UI uses one deadman message for both. */
document.addEventListener('visibilitychange', function() {
  if (document.hidden) {
    sendNeutral();
    stopDriveLoop();
  } else if (lastSt.armed) {
    /* Back before the 500 ms deadman tripped (rare): the session is still
       armed, so a stopped loop would leave the stick dead with the chip
       saying ARMED. Sticks were zeroed on hide, so nothing moves until the
       operator touches the stick again. */
    startDriveLoop();
  }
});
window.addEventListener('pagehide', function() {
  sendNeutral();
  stopDriveLoop();
});

/* ---- overlay ---- */
function showOverlay(reason) {
  var titles = {disconnected:'DISCONNECTED', deadman:'DEADMAN', unauthorized:'WRONG DRIVE KEY'};
  var subs   = {
    disconnected: 'Robot stopped · reconnecting…',
    deadman:      'Deadman tripped: the page was hidden or the connection paused. Press and hold ARM to resume.',
    link_hold:    'LINK STALLED — release stick to resume',
    unauthorized: 'Robot stopped · the robot refused this phone\'s drive key. Tap ENTER DRIVE KEY.',
  };
  document.getElementById('ov-title').textContent = titles[reason] || 'STOPPED';
  document.getElementById('ov-sub').textContent   = subs[reason]   || 'Robot stopped';
  document.getElementById('ov-key').classList.toggle('hidden',
      reason !== 'unauthorized' && reason !== 'disconnected');
  document.getElementById('overlay').classList.remove('hidden');
}
function hideOverlay() { document.getElementById('overlay').classList.add('hidden'); }
document.getElementById('ov-btn').addEventListener('click', hideOverlay);
/* A new key reloads the page: plain /drive, so an old ?token= cannot win. */
function keyReload() { location.replace(location.pathname); }
document.getElementById('ov-key').addEventListener('click', function() {
  if (driveKeyEnter(KEY_STORE, askKey)) keyReload();
});
/* The robot refused this page's drive key (the WebSocket's answer). */
function onKeyRefused() {
  updateConnected();
  if (!connected) { lastSt = {}; armPending = false; renderAll(); }   /* no stale ARMED */
  if (!keyRefused) {
    keyRefused = true;
    var r = driveKeyRefused(TOKEN, keyAsked, KEY_STORE, askKey);
    keyAsked = true;
    if (r === 'reload') { keyReload(); return; }
  }
  if (!connected) showOverlay('unauthorized');
}

/* ---- iOS A2HS banner ---- */
(function() {
  var ios = /iphone|ipad|ipod/i.test(navigator.userAgent);
  if (ios && !window.navigator.standalone && !localStorage.getItem('walle-a2hs-v1')) {
    document.getElementById('a2hs').classList.remove('hidden');
  }
  document.getElementById('a2hs-dismiss').addEventListener('click', function() {
    localStorage.setItem('walle-a2hs-v1', '1');
    document.getElementById('a2hs').classList.add('hidden');
  });
})();

/* ---- speed segmented control ---- */
document.getElementById('spd-seg').addEventListener('click', function(e) {
  var b = e.target.closest('.seg');
  if (!b) return;
  /* Repeated until a status shows it: a copy can be lost on one link. */
  speedWant = b.dataset.l;
  send({type:'speed', level: speedWant});
  if (speedRepeat == null) {
    speedRepeat = setInterval(function() {
      if (speedWant != null) send({type:'speed', level: speedWant});
    }, 300);
  }
  document.querySelectorAll('.seg').forEach(function(x) { x.classList.toggle('on', x === b); });
});

/* ---- E-STOP ---- */
var estopEl    = document.getElementById('estop');
var dimStep    = 0;
var dimTmr     = null;

/* Disarm and speed are repeated until a status shows them (2026-12-17
   review): a copy sent only on Bluetooth while the WebSocket reconnects
   must not be the only one. */
var disarmRepeat = null, speedRepeat = null, speedWant = null;
function startDisarm() {
  send({type:'disarm'});
  if (disarmRepeat == null) {
    disarmRepeat = setInterval(function() { send({type:'disarm'}); }, 100);
  }
}
function disarmAcked() {
  if (disarmRepeat != null) { clearInterval(disarmRepeat); disarmRepeat = null; }
}
function speedAcked() {
  speedWant = null;
  if (speedRepeat != null) { clearInterval(speedRepeat); speedRepeat = null; }
}
/* A press is repeated every 100 ms on every link until a status from either
   link shows the latch (2026-12-17). A late repeat can only re-latch. */
var estopRepeat = null;
function estopAcked() {
  if (estopRepeat != null) { clearInterval(estopRepeat); estopRepeat = null; }
}
estopEl.addEventListener('pointerdown', function() {
  if (lastSt.estop_latched) return;   /* latched state handled by click */
  stickX = stickY = 0; leftV = rightV = 0;
  send({type:'estop'});
  if (estopRepeat == null) {
    estopRepeat = setInterval(function() { send({type:'estop'}); }, 100);
  }
  if (navigator.vibrate) navigator.vibrate(150);
});

estopEl.addEventListener('click', function() {
  if (!lastSt.estop_latched) return;
  /* DEFECT-4: when RC is present the server requires a physical RC ch3 re-arm
     cycle before the latch can clear. Tell the operator why instead of letting
     the two-tap silently no-op. */
  if (lastSt.estop_clear_gated) {
    estopEl.classList.add('dim1');
    estopEl.textContent = 'CYCLE RC CH3 TO CLEAR';
    if (navigator.vibrate) navigator.vibrate([60, 40, 60]);
    setTimeout(function() {
      estopEl.classList.remove('dim1'); renderEstop();
    }, 2500);
    return;
  }
  if (dimStep === 0) {
    dimStep = 1;
    estopEl.classList.add('dim1');
    estopEl.textContent = 'TAP AGAIN TO CLEAR';
    dimTmr = setTimeout(function() {
      dimStep = 0; estopEl.classList.remove('dim1'); renderEstop();
    }, 3000);
  } else {
    clearTimeout(dimTmr); dimStep = 0;
    estopEl.classList.remove('dim1');
    send({type:'clear_estop'});
  }
});

function renderEstop() {
  if (dimStep) return;
  estopEl.classList.toggle('latched', !!lastSt.estop_latched);
  if (lastSt.estop_latched) {
    estopEl.textContent = lastSt.estop_clear_gated ? 'E-STOP · CYCLE RC CH3'
                                                   : 'E-STOP LATCHED';
  } else {
    estopEl.textContent = 'E — STOP';
  }
}

/* ---- ARM button with 500 ms hold + radial progress ring ---- */
var armEl      = document.getElementById('arm-btn');
var ring       = document.getElementById('ring');
var isHolding  = false;
var armPending = false;
var justArmed  = false;
var holdTmr    = null;
var holdStart  = 0;
var holdRAF    = null;

function setRing(frac) {
  ring.style.strokeDashoffset = (RING_C * (1 - Math.max(0, Math.min(1, frac)))).toFixed(2);
}
function animRing() {
  setRing((performance.now() - holdStart) / ARM_MS);
  holdRAF = requestAnimationFrame(animRing);
}
function cancelHold() {
  isHolding = false;
  if (holdTmr) { clearTimeout(holdTmr); holdTmr = null; }
  if (holdRAF) { cancelAnimationFrame(holdRAF); holdRAF = null; }
  setRing(0);
  armEl.classList.remove('arming');
  renderArm();
}

armEl.addEventListener('pointerdown', function(e) {
  e.preventDefault();
  if (lastSt.armed || lastSt.estop_latched || isHolding) return;
  if (!armReady(performance.now(), Math.max(scAt, bleScAt))) { renderArm(); return; }
  isHolding = true;
  holdStart = performance.now();
  armEl.classList.add('arming');
  armEl.textContent = 'HOLD…';
  setRing(0);
  holdRAF = requestAnimationFrame(animRing);
  holdTmr = setTimeout(function() {
    holdTmr  = null;
    isHolding = false;
    if (!armReady(performance.now(), Math.max(scAt, bleScAt))) { cancelHold(); return; }
    justArmed = true;
    armPending = true;
    send({type:'arm',
          hold_ms: Math.round(performance.now() - holdStart),
          rc_in_hand: document.getElementById('rc-in-hand').checked});
    if (navigator.vibrate) navigator.vibrate([25, 15, 25]);
    if (holdRAF) { cancelAnimationFrame(holdRAF); holdRAF = null; }
    setRing(1);
    armEl.classList.remove('arming');
    armEl.textContent = 'ARMING…';
  }, ARM_MS);
});

armEl.addEventListener('pointerup',     cancelHold);
armEl.addEventListener('pointerleave',  cancelHold);
armEl.addEventListener('pointercancel', cancelHold);

armEl.addEventListener('click', function() {
  if (justArmed) { justArmed = false; return; }  /* swallow click after successful hold */
  if (lastSt.armed) startDisarm();
});

function renderArm() {
  if (isHolding) return;
  armEl.classList.toggle('armed', !!lastSt.armed);
  armEl.classList.remove('arming');
  /* DEFECT-1: another client holds the single-driver lock. We are a spectator —
     arm/drive will be rejected server-side; reflect that and block the hold. */
  var lockedOut = (lastSt.has_driver && lastSt.is_driver === false);
  if (lastSt.link_hold) {
    armPending = false;
    armEl.classList.add('armed');
    armEl.textContent = lockedOut ? 'ANOTHER DRIVER ACTIVE' : 'LINK STALLED · TAP TO DISARM';
    armEl.disabled = !!lockedOut;
  } else if (lastSt.armed) {
    armPending = false;
    armEl.textContent = lockedOut ? 'ANOTHER DRIVER ACTIVE' : 'ARMED · TAP TO DISARM';
    armEl.disabled = !!lockedOut;
  } else if (lockedOut) {
    armEl.textContent = 'ANOTHER DRIVER ACTIVE';
    armEl.disabled = true;
    setRing(0);
  } else if (armPending) {
    armEl.textContent = 'ARMING…';
    armEl.disabled = false;
  } else if (lastSt.estop_latched) {
    armEl.textContent = 'CLEAR E-STOP FIRST';
    armEl.disabled = true;
  } else if (!armReady(performance.now(), Math.max(scAt, bleScAt))) {
    /* No fresh status yet (page start, a phone that just woke): the robot
       would drop the arm as too old. Wait for a status on any link. */
    armEl.textContent = 'WAITING FOR ROBOT STATUS';
    armEl.disabled = true;
    setRing(0);
  } else {
    armEl.textContent = 'HOLD TO ARM';
    armEl.disabled = false;
    setRing(0);
  }
}

/* ---- single arcade-mix joystick (2-D) ---- */
function bindStick(padId, knobId) {
  var pad  = document.getElementById(padId);
  var knob = document.getElementById(knobId);
  var ptr  = null;

  function calcXY(e) {
    var r = pad.getBoundingClientRect();
    var x = Math.max(-1, Math.min(1,  2 * (e.clientX - r.left) / r.width  - 1));
    var y = Math.max(-1, Math.min(1,  2 * (e.clientY - r.top)  / r.height - 1));
    return [x, y];
  }
  function paint(x, y) {
    /* knob travels ±38% of pad size in each axis */
    knob.style.left = (50 + x * 38).toFixed(1) + '%';
    knob.style.top  = (50 + y * 38).toFixed(1) + '%';
    /* throttle = -y; forward when y < 0 */
    pad.classList.toggle('fwd', -y >  0.05);
    pad.classList.toggle('rev', -y < -0.05);
  }
  function spring() {
    knob.classList.remove('drag');
    /* CSS spring transition fires here — both axes return to centre */
    knob.style.left = '50%';
    knob.style.top  = '50%';
    pad.classList.remove('fwd', 'rev');
    paintGauges();
  }

  /* MORE panel (2026-11-28): opening it releases a held stick at once, and
     the pad ignores input while the panel is open, so a finger left on the
     stick cannot keep a command running under the panel. */
  window.__stickRelease = function() {
    if (ptr !== null) { try { pad.releasePointerCapture(ptr); } catch(_) {} }
    ptr = null;
    stickX = stickY = 0; leftV = rightV = 0;
    spring();
  };
  function moreOpen() { return document.body.classList.contains('more-open'); }

  pad.addEventListener('pointerdown', function(e) {
    e.preventDefault();
    if (moreOpen()) return;
    pad.setPointerCapture(e.pointerId);
    ptr = e.pointerId;
    knob.classList.add('drag');
    var xy = calcXY(e);
    stickX = xy[0]; stickY = xy[1];
    applyArcadeMix();
    paint(xy[0], xy[1]);
  });
  pad.addEventListener('pointermove', function(e) {
    if (ptr !== e.pointerId) return;
    if (moreOpen()) { window.__stickRelease(); return; }
    var xy = calcXY(e);
    stickX = xy[0]; stickY = xy[1];
    applyArcadeMix();
    paint(xy[0], xy[1]);
  });
  function end(e) {
    if (ptr !== e.pointerId) return;
    ptr = null;
    stickX = stickY = 0; leftV = rightV = 0;
    spring();
  }
  pad.addEventListener('pointerup',     end);
  pad.addEventListener('pointercancel', end);
  pad.addEventListener('pointerleave',  end);
}

gfillL = document.getElementById('gfillL');
gfillR = document.getElementById('gfillR');
bindStick('padS', 'knobS');
paintGauges();

/* ---- HUD render ---- */
/* Which links carry the drive: WIFI, BT, WIFI+BT, or LINK DOWN. A link
   counts while a status arrived on it within the last second. */
function linkName() {
  return linkView(performance.now(), statusAt.wifi, statusAt.bt, PAGE_T0, statusAt.ble).name;
}
function renderConn() {
  var d = document.getElementById('dot');
  var l = document.getElementById('lnklbl');
  d.className = 'dot ' + (connected ? 'live' : 'dead');
  l.className = 'lnk ' + (connected ? 'live' : 'dead');
  l.textContent = linkName();
  if (gfillL) paintGauges();
}

function renderAll() {
  var s = lastSt;

  /* RTT */
  var rttEl = document.getElementById('c-rtt');
  rttEl.textContent = rtt != null ? 'RTT ' + rtt + ' ms' : 'RTT —';
  rttEl.className   = 'chip' + (rtt != null && rtt > 120 ? ' warn' : '');

  /* arm badge — link hold is still armed, but the robot is not driving */
  var ac = document.getElementById('c-arm');
  if (s.link_hold) {
    ac.textContent = 'LINK STALLED'; ac.className = 'chip warn';
  } else if (s.armed) {
    ac.textContent = 'ARMED'; ac.className = 'chip ok';
  } else if (s.tripped_reason) {
    ac.textContent = s.tripped_reason.replace(/_/g,' ').toUpperCase();
    ac.className = 'chip bad';
  } else {
    ac.textContent = 'DISARMED'; ac.className = 'chip';
  }

  /* Link label: stall (amber) is not a socket drop (red) and not full disarm. */
  if (connected) {
    var dot = document.getElementById('dot');
    var lnk = document.getElementById('lnklbl');
    if (s.link_hold) {
      dot.className = 'dot warn';
      lnk.className = 'lnk warn';
      lnk.textContent = 'LINK STALLED';
    } else {
      dot.className = 'dot live';
      lnk.className = 'lnk live';
      lnk.textContent = linkName();
    }
  }

  /* Banner: transient stall vs full deadman disarm (press-and-hold ARM). */
  var dmBanner = document.getElementById('dm-banner');
  if (dmBanner) {
    if (s.link_hold) {
      dmBanner.textContent = 'LINK STALLED — release stick to resume';
      dmBanner.classList.remove('hidden');
    } else if (!s.armed && s.tripped_reason === 'deadman') {
      dmBanner.textContent = 'Deadman tripped: the page was hidden or the connection paused. Press and hold ARM to resume.';
      dmBanner.classList.remove('hidden');
    } else {
      dmBanner.classList.add('hidden');
    }
  }

  /* battery */
  var bc = document.getElementById('c-batt');
  if (s.battery_v != null) {
    bc.textContent = s.battery_v.toFixed(1) + ' V' + (window.__battPct || '');
    /* 13S pack: warn below 3.5 V per cell (45.5 V); the motor cutoff is 44.0 V. */
    bc.className   = 'chip' + (s.battery_v < 45.5 ? ' warn' : '');
  } else {
    bc.textContent = 'BATT —'; bc.className = 'chip';
  }

  /* speed cap */
  document.getElementById('c-cap').textContent =
    s.speed_cap != null ? 'CAP ' + Math.round(s.speed_cap * 100) + '%' : 'CAP —';

  /* deadman age */
  var dc = document.getElementById('c-dm');
  if (s.armed && s.heartbeat_age_ms != null) {
    var pct = s.heartbeat_age_ms / (s.deadman_ms || 500);
    dc.textContent = 'HB ' + s.heartbeat_age_ms + ' ms';
    dc.className   = 'chip' + (pct > 0.7 ? ' warn' : '');
  } else {
    dc.textContent = 'DM —'; dc.className = 'chip';
  }

  /* RC state */
  var rc = document.getElementById('c-rc');
  if (s.rc_state) {
    var ra = s.rc_state[0], re = s.rc_state[1];
    rc.textContent = 'RC ' + (re ? 'ESTOP' : ra ? 'ARMED' : 'DISARMD');
    rc.className   = 'chip' + (re ? ' bad' : ra ? ' ok' : '');
  } else {
    rc.textContent = 'RC —'; rc.className = 'chip';
  }

  /* sync speed seg to server-reported level */
  if (s.speed_level) {
    document.querySelectorAll('.seg').forEach(function(b) {
      b.classList.toggle('on', b.dataset.l === s.speed_level);
    });
  }

  renderArm();
  renderEstop();
  paintGauges();
}

/* ---- camera feed ---- */
var camWs       = null;
var camOn       = false;
var camPrevUrl  = null;
var camFrameTs  = 0;
var camFpsTs    = 0;
var camFpsCount = 0;
var camFps      = null;
var camAvail    = false;  // populated from status.camera_available

var camPanel = document.getElementById('cam-panel');
var camBtn   = document.getElementById('cam-btn');
var camBtnLbl= camBtn.querySelector('span:last-child');  // text span (preserve .cd dot)
var camWrap  = document.getElementById('cam-wrap');
var camImg   = document.getElementById('cam-img');
var camHint  = document.getElementById('cam-hint');

function camWsUrl() {
  var p = location.protocol === 'https:' ? 'wss' : 'ws';
  var u = p + '://' + location.host + '/ws/camera';
  return TOKEN ? u + '?token=' + encodeURIComponent(TOKEN) : u;
}

function camStart() {
  if (camWs) return;
  camWs = new WebSocket(camWsUrl());
  camWs.binaryType = 'arraybuffer';
  camWs.onopen = function() {
    camWrap.style.display = '';
  };
  camWs.onmessage = function(ev) {
    if (!(ev.data instanceof ArrayBuffer)) return;
    /* revoke previous object URL to avoid memory leak */
    if (camPrevUrl) { try { URL.revokeObjectURL(camPrevUrl); } catch(_) {} }
    var blob = new Blob([ev.data], {type: 'image/jpeg'});
    var url  = URL.createObjectURL(blob);
    camImg.src = url;
    camPrevUrl = url;
    /* fps / staleness hint */
    var now = performance.now();
    camFrameTs = now;
    camFpsCount++;
    if (now - camFpsTs >= 2000) {
      camFps = camFpsCount / ((now - camFpsTs) / 1000);
      camFpsCount = 0;
      camFpsTs = now;
    }
    renderCamHint();
  };
  camWs.onerror = function() { try { camWs.close(); } catch(_) {} };
  camWs.onclose = function() {
    camWs = null;
    if (camOn) {
      /* auto-retry in 1 s while CAM is on */
      setTimeout(function() { if (camOn) camStart(); }, 1000);
    } else {
      camWrap.style.display = 'none';
    }
  };
}

function camStop() {
  if (camWs) { try { camWs.close(); } catch(_) {} camWs = null; }
  if (camPrevUrl) { try { URL.revokeObjectURL(camPrevUrl); } catch(_) {} camPrevUrl = null; }
  camImg.src = '';
  camWrap.style.display = 'none';
  camFps = null; camFpsCount = 0; camFpsTs = 0;
}

function renderCamHint() {
  if (!camOn || !camFrameTs) { camHint.textContent = ''; return; }
  var age = Math.round(performance.now() - camFrameTs);
  var fps = camFps != null ? camFps.toFixed(1) + ' fps' : '';
  var stale = age > 2000 ? ' · stale ' + (age / 1000).toFixed(1) + 's' : '';
  camHint.textContent = fps + stale;
}
setInterval(renderCamHint, 500);

function renderCamBtn() {
  /* CAM toggle lives in the HUD header now; the panel below holds only the
     feed, so show it only while actually streaming (CAM on + available). The
     toggle stays enabled whenever the camera is available from server status. */
  camPanel.classList.toggle('visible', camAvail && camOn);
  camBtn.disabled = !camAvail;
  camBtn.classList.toggle('on', camOn);
  camBtnLbl.textContent = camOn ? 'CAM ON' : 'CAM OFF';
}

camBtn.addEventListener('click', function() {
  if (!camAvail) return;
  camOn = !camOn;
  if (camOn) {
    camFpsTs = performance.now();
    camFpsCount = 0;
    camStart();
  } else {
    camStop();
  }
  renderCamBtn();
});

/* Update camAvail from the status stream */
function updateCamFromStatus(s) {
  var prev = camAvail;
  camAvail = !!s.camera_available;
  if (!camAvail && camOn) {
    /* server lost the camera — turn off */
    camOn = false;
    camStop();
  }
  if (prev !== camAvail) renderCamBtn();
}

/* ---- start ---- */
connect();
</script>
<script>
/* Bluetooth link (2026-12-17, docs/phone_bluetooth_link_design.md).
   Web Serial over Bluetooth RFCOMM (Chrome on Android 138+) to the robot's
   SPP server, which relays it to the drive session. Since 2026-12-19 the
   robot takes this link only from a phone it has paired with (section 9),
   over an encrypted link; no drive key. The robot says hello, the page
   answers with its phone id. After that every message the page sends on
   Wi-Fi also goes out here (send() above). The robot keeps the newest copy
   from either link; the stop rules are the same on both. */
(function () {
  var SPP = '00001101-0000-1000-8000-00805f9b34fb';
  function $(id) { return document.getElementById(id); }
  var has = ('serial' in navigator);
  var enc = new TextEncoder(), dec = new TextDecoder();
  var port = null, writer = null, reader = null;
  var authed = false, wanted = false, retryTmr = null;
  var phase = 'off', note = '', refused = false;
  try { wanted = localStorage.getItem('walle-bt-wanted') === '1'; } catch (_) {}
  function save() { try { localStorage.setItem('walle-bt-wanted', wanted ? '1' : '0'); } catch (_) {} }

  window.__btAuthed = function () { return authed; };
  /* One write in flight; the rest wait in a coalescing queue (btQueuePush):
     a stalled link holds at most one frame of each kind, always the newest,
     and never loses an E-STOP, a disarm or a neutral. */
  var queue = [], inflight = false;
  function pump() {
    if (inflight || !writer || !queue.length) return;
    var it = queue.shift();
    inflight = true;
    writer.write(enc.encode(it.line + '\n')).then(
      function () { inflight = false; pump(); },
      function () { inflight = false; queue = []; });
  }
  window.__btSend = function (line, kind) {
    if (!authed || !writer) return;
    queue = btQueuePush(queue, {kind: kind, line: line});
    pump();
  };

  function badge(text, cls) { var b = $('m-bt-badge'); b.textContent = text; b.className = 'mb' + (cls ? ' ' + cls : ''); }
  function render() {
    var btn = $('m-bt-btn');
    if (!has) {
      badge('N/A', 'bad');
      $('m-bt-line').textContent = 'This browser has no Web Serial over Bluetooth (needs Chrome on Android 138 or newer, HTTPS).';
      btn.disabled = true;
      return;
    }
    btn.disabled = false;
    btn.textContent = wanted ? 'DISCONNECT BLUETOOTH' : 'CONNECT BLUETOOTH';
    btn.className = 'mbtn wide ' + (wanted ? 'stop' : 'go');
    if (authed && linkUp('bt')) { badge('UP', 'ok'); $('m-bt-line').textContent = 'Bluetooth carries the drive with Wi-Fi.'; return; }
    if (authed) { badge('STALLED', 'warn'); $('m-bt-line').textContent = 'Connected, no status for over 1 s.'; return; }
    var t = {off: 'OFF', connecting: 'CONNECTING', handshake: 'HANDSHAKE', error: 'NOT CONNECTED'}[phase] || phase;
    badge(t, phase === 'error' ? 'bad' : '');
    $('m-bt-line').textContent = note || (wanted ? 'Trying every 3 s.' : 'Off.');
  }
  function setPhase(p, n) { phase = p; if (n != null) note = n; render(); }

  function isOurPort(p) {
    try {
      var id = p.getInfo().bluetoothServiceClassId;
      if (id == null) return false;
      if (typeof id === 'number') return id === 0x1101;
      return String(id).toLowerCase() === SPP;
    } catch (_) { return false; }
  }
  function writeLine(o) {
    if (!writer) return;
    writer.write(enc.encode(JSON.stringify(o) + '\n')).catch(function () {});
  }

  function openPort(p) {
    if (port) return Promise.resolve();
    port = p; authed = false; refused = false; setPhase('connecting', '');
    return p.open({baudRate: 115200}).then(function () {
      if (port !== p) return;
      writer = p.writable.getWriter();
      reader = p.readable.getReader();
      setPhase('handshake', '');
      writeLine({type: 'link', v: 1});
      readLoop(p, reader);
    }, function (e) {
      if (port === p) port = null;
      setPhase('error', btOpenFailText('Open failed', e));
      schedule();
    });
  }
  function readLoop(p, rd) {
    var buf = '';
    function step() {
      rd.read().then(function (r) {
        if (r.done) { drop(p); return; }
        buf += dec.decode(r.value, {stream: true});
        var i;
        while ((i = buf.indexOf('\n')) >= 0) {
          var line = buf.slice(0, i).trim();
          buf = buf.slice(i + 1);
          if (line.charAt(0) === '{') onLine(line);
        }
        if (buf.length > 8192) buf = '';
        step();
      }, function (e) {
        /* The robot closes a refused link right after its answer: keep the
           refusal on the card, not the browser's error for the close. */
        if (!refused) note = 'Link lost: ' + ((e && e.message) || e);
        drop(p);
      });
    }
    step();
  }
  function onLine(line) {
    var m; try { m = JSON.parse(line); } catch (_) { return; }
    if (m.type === 'hello') {
      /* The relay has checked that this phone is paired; no key. */
      writeLine({type: 'auth', pid: PID});
    } else if (m.type === 'auth_ok' && m.pid === PID) {
      authed = true; setPhase('up', '');
      window.__updateConnected();
    } else if (m.type === 'error') {
      var rf = btRefusal(m.error);
      if (rf.hold) { wanted = false; save(); }
      refused = true;
      note = rf.text + (rf.hold ? '. Tap CONNECT BLUETOOTH to try again.' : '. Retrying every 3 s.');
      setPhase('error');
    } else if (m.type === 'status' && authed) {
      window.__onStatus(m, 'bt');
    }
  }
  function drop(p) {
    if (!port || (p && p !== port)) return;
    var w = writer, rd = reader, old = port;
    port = writer = reader = null; authed = false; queue = []; inflight = false; statusAt.bt = 0;
    Promise.resolve()
      .then(function () { if (rd) return rd.cancel().catch(function () {}).then(function () { try { rd.releaseLock(); } catch (_) {} }); })
      .then(function () { if (w) { try { w.releaseLock(); } catch (_) {} } })
      .then(function () { return old.close().catch(function () {}); });
    window.__updateConnected();
    setPhase(wanted ? 'connecting' : (phase === 'error' ? 'error' : 'off'));
    schedule();
  }
  function schedule() {
    if (retryTmr || !wanted || port) return;
    retryTmr = setTimeout(function () { retryTmr = null; autoOpen(); }, 3000);
  }
  /* Reopen a port this page was granted before, with no tap. On Android
     Chrome has no connect event for Bluetooth ports, so this polls. */
  function autoOpen() {
    if (!has || !wanted || port) return;
    if (document.hidden) { schedule(); return; }
    navigator.serial.getPorts().then(function (ports) {
      var p = ports.filter(isOurPort)[0];
      if (p) return openPort(p);
      setPhase('error', 'No granted Bluetooth port: tap CONNECT BLUETOOTH.');
      schedule();
    }, function (e) { setPhase('error', 'getPorts: ' + e); schedule(); });
  }
  $('m-bt-btn').addEventListener('click', function () {
    if (!has) return;
    if (wanted) { wanted = false; save(); note = ''; drop(port); setPhase('off', ''); return; }
    wanted = true; save();
    navigator.serial.requestPort({
      filters: [{bluetoothServiceClassId: SPP}],
      allowedBluetoothServiceClassIds: [SPP]
    }).then(openPort, function (e) {
      setPhase('error', btOpenFailText('Not connected', e));
      schedule();
    });
  });
  setInterval(render, 500);
  render();
  if (wanted) autoOpen();
})();
</script>
<script>
/* Pairing window (2026-12-19, docs/phone_bluetooth_link_design.md section 9).
   PAIR A PHONE asks the robot over Wi-Fi to accept new phones for 2 minutes;
   the robot refuses while armed and closes it on arming. The list shows the
   paired phones with FORGET. Polls only while the MORE panel is open. */
(function () {
  function $(id) { return document.getElementById(id); }
  var st = null, gotAt = 0, busy = false, note = '';
  function hdrs() {
    var h = {'Content-Type': 'application/json'};
    if (TOKEN) h['X-Teleop-Token'] = TOKEN;
    return h;
  }
  function call(method, url, body) {
    return fetch(url, {method: method, cache: 'no-store', headers: hdrs(),
                       body: body ? JSON.stringify(body) : undefined})
      .then(function (r) { return r.json().catch(function () { return {}; }); });
  }
  function render() {
    var v = btPairView(st, (performance.now() - gotAt) / 1000);
    var b = $('m-pair-badge'); b.textContent = v.badge; b.className = 'mb' + (v.cls ? ' ' + v.cls : '');
    $('m-pair-line').textContent = v.line;
    var btn = $('m-pair-btn');
    btn.textContent = v.btn; btn.className = 'mbtn wide ' + v.btnCls; btn.disabled = v.disabled || busy;
    btn.dataset.open = v.open ? '1' : '0';
    var list = $('m-pair-list');
    var key = JSON.stringify([v.phones, v.forget, busy]);
    if (list.dataset.key !== key) {
      list.dataset.key = key;
      while (list.firstChild) list.removeChild(list.firstChild);
      v.phones.forEach(function (p) {   /* names come from the radio: text only */
        var row = document.createElement('div'); row.className = 'mbtns';
        var l = document.createElement('div'); l.className = 'mline'; l.textContent = p.label;
        var f = document.createElement('button'); f.type = 'button'; f.className = 'mbtn stop';
        f.textContent = 'FORGET'; f.disabled = !v.forget || busy;
        f.addEventListener('click', function () { forget(p.addr, p.label); });
        row.appendChild(l); row.appendChild(f); list.appendChild(row);
      });
    }
    if (note) $('m-pair-hint').textContent = note;
  }
  function poll() {
    if (!document.body.classList.contains('more-open') || document.hidden) return;
    call('GET', '/api/teleop/bt/pairing').then(function (d) { st = d; gotAt = performance.now(); render(); },
                                               function () { st = null; render(); });
  }
  function act(body, url) {
    busy = true; render();
    return call('POST', url, body).then(function (d) { note = btPairReply(d); },
                                        function (e) { note = 'Error: ' + e; })
      .then(function () { busy = false; poll(); render(); });
  }
  function forget(addr, label) {
    if (!window.confirm('Forget ' + label + '? It then needs PAIR A PHONE again.')) return;
    act({addr: addr}, '/api/teleop/bt/forget');
  }
  $('m-pair-btn').addEventListener('click', function () {
    act({action: $('m-pair-btn').dataset.open === '1' ? 'close' : 'open'}, '/api/teleop/bt/pairing');
  });
  setInterval(poll, 1000);
  setInterval(render, 250);
  render();
})();
</script>
<script>
/* BLE link (2026-12-17, docs/phone_bluetooth_link_design.md section 6),
   version 2 after the round-3 review. Web Bluetooth GATT to the robot's
   wall-e-ble service. The page writes frames without response (a lost one
   is skipped, never queued) and READS its own mailbox for the handshake and
   the statuses. Every frame and every status carries a MAC with the
   session key. Every message send() puts on Wi-Fi and serial also goes out
   here, so the E-STOP and disarm repeats cover this link too. */
(function () {
  var SVC = '5a1e0001-77a1-4c3e-9d1f-6b2f0e7a1c55';
  var RXU = '5a1e0002-77a1-4c3e-9d1f-6b2f0e7a1c55';
  var TXU = '5a1e0003-77a1-4c3e-9d1f-6b2f0e7a1c55';
  var READ_UP_MS = 200, READ_HS_MS = 100;
  function $(id) { return document.getElementById(id); }
  var has = !!(navigator.bluetooth && window.crypto && window.crypto.subtle);
  var device = null, rx = null, tx = null, gen = 0;
  var hs = {phase: 'off', answered: false}, np = null, key = null, pending = null;
  var authed = false, wanted = false, connecting = false;
  var note = '', fails = 0, retryTmr = null, hsTmr = null, authedAt = 0;
  /* refusedNote: the robot refused this phone for a reason only the
     operator can clear (btRefusal: drive key off, wrong key). Retry slowly,
     never stop: a faked refusal must not switch the link off. The reason
     stays on the card until an attempt gets past it (a HELLO), or until
     no fresh refusal came for BLE_REFUSED_FORGET_MS (2.5 retry periods:
     two tries in a row ended otherwise), so another fault shows its own
     reason and the normal backoff returns. */
  var BLE_REFUSED_RETRY_MS = 30000, BLE_REFUSED_FORGET_MS = 75000;
  var refusedNote = '', refusedAt = 0;
  function forgetOldRefusal() {
    if (refusedNote && performance.now() - refusedAt > BLE_REFUSED_FORGET_MS) refusedNote = '';
  }
  var lastSc = null, lastSent = 0, lastRead = 0;
  var nWrites = 0, nWriteErr = 0, nBadMac = 0, nOpTimeout = 0;
  /* Only the CONNECT / DISCONNECT button changes this saved choice. */
  try { wanted = localStorage.getItem('walle-ble-wanted') === '1'; } catch (_) {}
  function save() { try { localStorage.setItem('walle-ble-wanted', wanted ? '1' : '0'); } catch (_) {} }

  /* One GATT operation in flight (Chrome on Android allows one): the newest
     frame of each kind (btQueuePush), or a mailbox read when one is due.
     bleSchedule decides; a read runs at least every READ_UP_MS whatever the
     queue holds (fourth review). */
  var queue = [], deferred = false, lastOp = '';
  var slot = {busy: false, gen: 0, id: 0, since: 0};
  var hsJob = null;   /* {g, fn}: a LINK or AUTH write waiting for the slot */
  /* Run one GATT operation in the slot. fn returns a promise that handles
     its own result; only the completion of THIS operation (same generation,
     same id) frees the slot. Only pump() calls this. */
  function runOp(fn) {
    var g = gen, t = bleSlotTake(slot, g, performance.now());
    if (!t) return;
    slot = t;
    var id = t.id, p;
    try { p = Promise.resolve(fn()); } catch (e) { p = Promise.reject(e); }
    function done() {
      var was = slot;
      slot = bleSlotDone(slot, g, id);
      if (slot !== was && g === gen) setTimeout(pump, 0);
    }
    p.then(done, done);
  }
  function pump() {
    var g = gen, now = performance.now();
    if (bleSlotExpired(slot, now)) { slot = bleSlotFree(slot); nOpTimeout++; }
    if (slot.busy || !rx || !tx) return;
    if (hsJob && hsJob.g !== g) hsJob = null;
    var d = bleSchedule({busy: slot.busy, now: now, lastRead: lastRead,
                         period: authed ? READ_UP_MS : READ_HS_MS,
                         canRead: hs.phase !== 'off', canWrite: authed,
                         kinds: queue.map(function (q) { return q.kind; }),
                         deferred: deferred, lastOp: lastOp, hsPending: !!hsJob});
    deferred = d.deferred;
    if (d.op === 'hs') {
      var job = hsJob;
      hsJob = null;
      runOp(job.fn);
      return;
    }
    if (d.op !== 'none') lastOp = d.op;
    if (d.op === 'write') {
      var it = queue.splice(d.idx, 1)[0];
      runOp(function () {
        return bleMac6(key, 'F', it.body).then(function (mac) {
          if (g !== gen || !rx) throw new Error('gone');
          var data = new Uint8Array(it.body.concat(mac));
          return rx.writeValueWithoutResponse ? rx.writeValueWithoutResponse(data) : rx.writeValue(data);
        }).then(function () { nWrites++; if (((it.seq - lastSent) & 0xffff) < 0x8000) lastSent = it.seq; },
                function () { if (g === gen) nWriteErr++; });
      });
      return;
    }
    if (d.op === 'read') {
      lastRead = now;
      runOp(function () {   /* runs at once: tx is this connection's */
        return tx.readValue().then(function (v) {
          if (g !== gen) return;
          /* The hold of a BLE counter counts from here: the relay stamped it
             when it served this read, so read-to-here is the downlink. */
          var at = performance.now();
          onRead(Array.prototype.slice.call(new Uint8Array(v.buffer, v.byteOffset, v.byteLength)), g, at);
        }, function () {});
      });
    }
  }
  setInterval(pump, 50);
  window.__bleSend = function (o, kind) {
    if (!authed || !rx) return;
    /* The BLE copy echoes the BLE relay's read counter, held since that
       read came back (floored: a short hold only lengthens the bound). */
    var ob = Object.assign({}, o);
    delete ob.sc; delete ob.sh;
    if (bleSc != null) { ob.sc = bleSc; ob.sh = Math.max(0, Math.floor(performance.now() - bleScAt)); }
    var b = bleEncodeBody(ob);
    if (!b) return;
    queue = btQueuePush(queue, {kind: kind, body: b, seq: o.seq & 0xffff});
    pump();
  };

  function badge(text, cls) { var b = $('m-ble-badge'); b.textContent = text; b.className = 'mb' + (cls ? ' ' + cls : ''); }
  function render() {
    var btn = $('m-ble-btn');
    if (!has) {
      badge('N/A', 'bad');
      $('m-ble-line').textContent = 'This browser has no Web Bluetooth (Chrome on Android, HTTPS).';
      btn.disabled = true;
      return;
    }
    btn.disabled = false;
    btn.textContent = wanted ? 'DISCONNECT BLE' : 'CONNECT BLE';
    btn.className = 'mbtn wide ' + (wanted ? 'stop' : 'go');
    var counts = ' ' + nWrites + ' frames sent, ' + nWriteErr + ' write errors, ' + nOpTimeout +
      ' timed-out operations, ' + nBadMac + ' bad status MACs.';
    if (authed && linkUp('ble')) { badge('UP', 'ok'); $('m-ble-line').textContent = 'BLE carries the drive.' + counts; return; }
    if (authed) { badge('STALLED', 'warn'); $('m-ble-line').textContent = 'Connected, no fresh status for over 1 s.' + counts; return; }
    var t = {off: 'OFF', link: 'HANDSHAKE', auth: 'HANDSHAKE'}[hs.phase] || 'NOT CONNECTED';
    if (connecting) t = 'CONNECTING';
    badge(t, (!connecting && wanted && hs.phase === 'off') ? 'bad' : '');
    $('m-ble-line').textContent = note || (wanted ? 'Reconnecting.' : 'Off.');
  }

  function writeSeq(parts, g) {   /* handshake packets, with response, in order */
    return parts.reduce(function (p, part) {
      return p.then(function () {
        if (g !== gen || !rx) throw new Error('gone');
        return rx.writeValueWithResponse(new Uint8Array(part));
      });
    }, Promise.resolve());
  }

  function onRead(bytes, g, at) {
    var m = bleParseRead(bytes);
    if (!m || m.type === 'empty') return;
    if (m.type === 'status') {
      if (!authed) return;
      bleMac6(key, 'S', m.body).then(function (mac) {
        if (g !== gen || !authed) return;
        if (!bleSameBytes(mac, m.mac)) { nBadMac++; return; }
        if (!bleStatusFresh(m, lastSc, lastSent)) return;
        lastSc = m.sc;
        bleSc = m.sc; bleScAt = at;
        window.__onStatus(m, 'ble');
      });
      return;
    }
    var r = bleHandshake(hs, m);
    hs = r.st;
    if (r.act === 'answer') {
      /* The robot took this link (a HELLO): past any earlier refusal. */
      if (refusedNote) { refusedNote = ''; note = ''; render(); }
      if (!TOKEN) { drop('Needs the drive key.'); return; }
      bleKeys(TOKEN, m.nonce, bleHex(np), PID).then(function (k) {
        if (g !== gen) return;
        pending = k.key;
        /* The AUTH parts hold the GATT slot (never beside a read). */
        hsJob = {g: g, fn: function () {
          return writeSeq(bleAuthParts(PID, k.authHex), g).catch(function (e) {
            if (g === gen) drop('Handshake write failed: ' + ((e && e.message) || e));
          });
        }};
        pump();
      }).catch(function (e) { if (g === gen) drop('Handshake failed: ' + ((e && e.message) || e)); });
    } else if (r.act === 'check_auth_ok') {
      if (!pending) return;
      var k = pending;
      bleMac6(k, 'A', m.body).then(function (mac) {
        if (g !== gen || authed) return;
        if (!bleSameBytes(mac, m.mac)) { drop('Handshake answer did not verify.'); return; }
        key = k; authed = true; fails = 0; authedAt = performance.now(); lastSc = null;
        hs = {phase: 'up', answered: true};
        if (hsTmr) { clearTimeout(hsTmr); hsTmr = null; }
        note = '';
        render();
        window.__updateConnected();
      });
    } else if (r.act === 'retry') {
      /* Never changes the saved choice: shows why; retries with backoff,
         or every 30 s when only the operator can clear it. */
      var rf = btRefusal(r.reason);
      refusedNote = rf.hold ? rf.text + '. Trying again every ' + (BLE_REFUSED_RETRY_MS / 1000) + ' s.' : '';
      refusedAt = performance.now();
      drop(rf.text + '. Retrying.');
    }
  }
  function onDisconnected() { if (device && hs.phase !== 'off') drop(note || 'Link lost.', true); }

  function start(dev) {
    if (connecting || authed) return;
    connecting = true;
    var g = ++gen;
    if (device && device !== dev) device.removeEventListener('gattserverdisconnected', onDisconnected);
    device = dev;
    device.removeEventListener('gattserverdisconnected', onDisconnected);
    device.addEventListener('gattserverdisconnected', onDisconnected);
    forgetOldRefusal();
    note = refusedNote; render();
    dev.gatt.connect().then(function (srv) { return srv.getPrimaryService(SVC); })
      .then(function (svc) { return Promise.all([svc.getCharacteristic(RXU), svc.getCharacteristic(TXU)]); })
      .then(function (cs) {
        if (g !== gen) throw new Error('gone');
        rx = cs[0]; tx = cs[1];
        np = Array.prototype.slice.call(crypto.getRandomValues(new Uint8Array(16)));
        pending = null; key = null;
        hs = {phase: 'link', answered: false};
        /* The LINK write holds the GATT slot: no read can overlap it. */
        var link = new Uint8Array(bleLinkFrame(np));
        hsJob = {g: g, fn: function () {
          return rx.writeValueWithResponse(link).then(function () {
            if (g !== gen) return;
            connecting = false; lastRead = 0; render();
          }, function (e) {
            if (g === gen) { connecting = false; drop('Connect failed: ' + ((e && e.message) || e)); }
          });
        }};
        /* From the queued LINK on: a LINK that never completes drops too. */
        hsTmr = setTimeout(function () { hsTmr = null; if (g === gen && !authed) drop('No handshake answer.'); }, 4000);
        pump();
      })
      .catch(function (e) { if (g === gen) { connecting = false; drop('Connect failed: ' + ((e && e.message) || e)); } });
  }
  /* Close this link; reconnect with a bounded backoff while wanted. Each try
     is a new BLE connection (the robot takes one LINK per connection). */
  function drop(why, already) {
    var was = authed;
    gen++;
    authed = false; connecting = false; rx = null; tx = null; queue = [];
    /* A new connection starts with a free slot and its own read timer; an
       operation of this one that resolves later frees nothing (bleSlotDone). */
    slot = bleSlotFree(slot); hsJob = null; lastRead = 0;
    deferred = false; lastOp = ''; bleSc = null; bleScAt = 0;
    key = null; pending = null; hs = {phase: 'off', answered: false}; statusAt.ble = 0;
    if (hsTmr) { clearTimeout(hsTmr); hsTmr = null; }
    if (!already && device && device.gatt && device.gatt.connected) { try { device.gatt.disconnect(); } catch (_) {} }
    if (was) window.__updateConnected();
    if (!was) fails++;
    forgetOldRefusal();
    note = refusedNote || why || '';
    render();
    schedule();
  }
  function schedule() {
    if (retryTmr || !wanted) return;
    retryTmr = setTimeout(function () { retryTmr = null; reconnect(); },
                          refusedNote ? BLE_REFUSED_RETRY_MS : bleBackoffMs(fails));
  }
  /* Same page load: gatt.connect() again, no tap needed. After a reload the
     device object is gone; getDevices() (behind a flag in Chrome) may bring
     it back, else the operator taps CONNECT BLE. */
  function reconnect() {
    if (!has || !wanted || authed || connecting) return;
    if (document.hidden) { schedule(); return; }
    if (device) { start(device); return; }
    if (navigator.bluetooth.getDevices) {
      navigator.bluetooth.getDevices().then(function (list) {
        var d = list.filter(function (x) { return x.name === 'walle'; })[0];
        if (d) start(d); else { note = 'Tap CONNECT BLE (the browser forgot the device).'; render(); }
      }, function () { note = 'Tap CONNECT BLE.'; render(); });
    } else {
      note = 'Tap CONNECT BLE (this browser cannot reconnect after a reload).';
      render();
    }
  }
  /* A link that stays connected but brings no fresh, verified status is
     dropped and reopened (the header already stopped counting it after 1 s). */
  setInterval(function () {
    if (!authed) return;
    var last = statusAt.ble || authedAt;
    if (performance.now() - last > 3000) drop('No fresh status for 3 s.');
  }, 500);

  $('m-ble-btn').addEventListener('click', function () {
    if (!has) return;
    refusedNote = '';
    if (wanted) {
      wanted = false; save(); fails = 0;
      if (retryTmr) { clearTimeout(retryTmr); retryTmr = null; }
      drop('');
      return;
    }
    wanted = true; save(); fails = 0;
    navigator.bluetooth.requestDevice({filters: [{services: [SVC]}]}).then(start, function (e) {
      note = 'Not connected: ' + ((e && e.message) || e); render();
    });
  });
  setInterval(render, 500);
  render();
  if (wanted) reconnect();
})();
</script>
<script>
/* MORE panel (2026-11-28): read-only polls of /api/drive/robot and
   /api/charger, and operator POSTs to the same routes the dashboard uses.
   It never writes drive commands itself: opening the panel only releases the
   stick and sends one neutral, through the page's own functions. */
(function () {
  'use strict';
  var HOLD_MS = 800;
  var bodyEl = document.body;
  var isOpen = false;
  var robot = null, robotOkAt = 0, charger = null, tickN = 0;

  function $(id) { return document.getElementById(id); }
  function badge(el, text, cls) { el.textContent = text; el.className = 'mb' + (cls ? ' ' + cls : ''); }
  function num(v, d) { return (v == null || !isFinite(v)) ? null : Number(v).toFixed(d); }
  function post(url, obj) {
    return fetch(url, {method: 'POST', cache: 'no-store',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify(obj || {})})
      .then(function (r) {
        return r.json().catch(function () { return {}; })
          .then(function (d) { d = d || {}; d.__ok = r.ok; return d; });
      });
  }
  function replyText(d) {
    var why = d.reason || d.error || d.action || '';
    return (d.__ok && d.ok !== false ? 'OK' : 'Refused') + (why ? ': ' + why : '');
  }

  /* ---- open / close ---- */
  function setOpen(v) {
    isOpen = !!v;
    if (isOpen) {
      if (window.__stickRelease) window.__stickRelease();
      if (typeof sendNeutral === 'function') sendNeutral();
    }
    bodyEl.classList.toggle('more-open', isOpen);
    $('more-tab').textContent = isOpen ? 'DRIVE' : 'MORE';
    if (isOpen) { pollRobot(); pollCharger(); }
  }
  $('more-tab').addEventListener('click', function () { setOpen(!isOpen); });

  /* ---- robot status ---- */
  function renderRobot() {
    var chip = $('c-mode');
    var stale = !robot || !robot.available || (performance.now() - robotOkAt) > 4000
                || (robot.age_s != null && robot.age_s > 3);
    var mode = robot && robot.mode;
    if (stale) {
      chip.textContent = 'MODE ?'; chip.className = 'chip warn';
    } else if (mode === 'FOLLOW_ME') {
      chip.textContent = 'FOLLOW'; chip.className = 'chip warn';
    } else if (mode === 'WAYPOINT_NAV') {
      chip.textContent = 'NAV'; chip.className = 'chip warn';
    } else if (mode === 'GATE_PASS') {
      chip.textContent = 'GATE'; chip.className = 'chip warn';
    } else {
      chip.textContent = mode || 'MODE —'; chip.className = 'chip';
    }
    if (!isOpen) return;

    var fm = (robot && robot.follow) || {};
    var n = fm.num_persons || 0;
    if (stale) badge($('m-fm-badge'), 'NO STATUS', 'warn');
    else if (mode === 'FOLLOW_ME') badge($('m-fm-badge'), fm.tracking ? 'FOLLOWING' : 'ACTIVE', 'ok');
    else if (mode === 'WAYPOINT_NAV') badge($('m-fm-badge'), 'WAYPOINT RUN', 'warn');
    else badge($('m-fm-badge'), n ? (fm.tracking ? 'TARGET' : n + ' PERSON' + (n > 1 ? 'S' : '')) : 'NO PERSON', '');
    var parts = [];
    if (robot && robot.available) {
      parts.push(mode || '?');
      parts.push(robot.is_armed ? 'armed' : 'disarmed');
      if (fm.target_z_m != null) parts.push('target ' + num(fm.target_z_m, 1) + ' m');
      if (mode === 'WAYPOINT_NAV' && robot.nav) {
        var nv = robot.nav;
        if (nv.wp_index != null && nv.wp_total != null) parts.push('waypoint ' + (nv.wp_index + 1) + '/' + nv.wp_total + (nv.wp_name ? ' ' + nv.wp_name : ''));
        if (nv.wp_distance_m != null) parts.push(num(nv.wp_distance_m, 1) + ' m to go');
      }
      if (robot.phone_estop_latched) parts.push('E-STOP latched');
      /* Why it is not driving / not starting (2026-11-28). */
      var sh = robot.stop_hold;
      if (sh && sh.active) {
        if (!sh.operator_only) parts.push('person stop: waits until you are past 1 m');
        else parts.push('person stop (' + (sh.operator_only_reason || '?') + '): check around it, then flip FOLLOW_ME or the arm switch');
      }
      var bd = robot.blind_depth;
      if (bd && bd.applied) parts.push('camera blind (depth ' + (bd.corridor_valid_pct != null ? num(bd.corridor_valid_pct, 0) : '?') + ' %): crawling until depth returns');
      var fr = robot.follow_refused;
      if (fr && mode !== 'FOLLOW_ME') {
        var why = fr.reason === 'no_target' ? 'nobody in view'
                : fr.reason === 'vision_stale' ? 'camera stale'
                : fr.reason === 'pack_guard' ? 'battery guard' : fr.reason;
        parts.push('start refused ' + num(fr.age_s, 0) + ' s ago: ' + why + ' (flip FOLLOW_ME off and on)');
      }
    } else {
      parts.push('no status from the robot');
    }
    $('m-fm-line').textContent = parts.join(' · ');

    /* Stops are always safe to send (a stop for a mode that is not running is
       a no-op), so with no fresh status both stops show. */
    var start = $('m-fm-start'), stop = $('m-fm-stop'), navStop = $('m-nav-stop');
    start.style.display = (mode === 'FOLLOW_ME' || mode === 'WAYPOINT_NAV' || mode === 'GATE_PASS') ? 'none' : '';
    stop.style.display = (stale || mode === 'FOLLOW_ME') ? '' : 'none';
    navStop.style.display = (stale || mode === 'WAYPOINT_NAV') ? '' : 'none';
    if (!fmHolding) {
      var block = stale ? 'NO STATUS' : robot.phone_estop_latched ? 'CLEAR E-STOP FIRST'
                : !robot.is_armed ? 'ARM FIRST' : null;
      start.disabled = !!block;
      $('m-fm-start-l').textContent = block || 'HOLD TO START FOLLOW-ME';
    }

    renderGate(stale ? null : robot && robot.gate_pass, stale);

    var nm = robot && robot.netting_mute;
    var on = !!(nm && (nm.engaged || nm.active));
    if (on) badge($('m-net-badge'), 'ACTIVE ' + Math.round(nm.since_s || 0) + ' s'
                  + (nm.full_cover ? '' : ' · capped (netting partly on)'), 'bad');
    else if (nm && nm.refusal) badge($('m-net-badge'), 'refused: ' + nm.refusal, 'warn');
    else if (nm && nm.drop_reason) badge($('m-net-badge'), 'off (' + nm.drop_reason + ')', '');
    else badge($('m-net-badge'), 'off', '');
    var nb = $('m-net-btn');
    nb.dataset.on = on ? '1' : '0';
    nb.textContent = on ? 'NETTING OFF: RESTORE CORRIDOR' : 'NETTING LOADED: MUTE CORRIDOR';
    nb.classList.toggle('stop', on);

    var g = (robot && robot.gps) || {};
    var st = g.fix === 4 ? ['RTK FIXED', 'ok'] : g.fix === 5 ? ['RTK FLOAT', 'warn']
           : (g.fix != null && g.fix >= 1) ? ['GPS ONLY', 'warn'] : ['NO FIX', 'bad'];
    badge($('m-gps-badge'), st[0], st[1]);
    var gl = [];
    if (g.sats != null) gl.push(g.sats + ' satellites');
    gl.push(g.diff_age_s != null && g.diff_age_s > 0 ? 'corrections ' + num(g.diff_age_s, 1) + ' s old' : 'no corrections');
    if (g.hdop != null) gl.push('HDOP ' + num(g.hdop, 1));
    $('m-gps-line').textContent = gl.join(' · ');
  }
  function pollRobot() {
    fetch('/api/drive/robot', {cache: 'no-store'})
      .then(function (r) { return r.ok ? r.json() : null; })
      .then(function (d) { if (d) { robot = d; robotOkAt = performance.now(); } renderRobot(); })
      .catch(function () { renderRobot(); });
  }

  /* ---- follow-me: hold to start, tap to stop ---- */
  var fmHolding = false, fmTmr = null, fmRaf = null, fmT0 = 0;
  var startBtn = $('m-fm-start'), holdBar = $('m-fm-hold');
  function fmCancel() {
    fmHolding = false;
    if (fmTmr) { clearTimeout(fmTmr); fmTmr = null; }
    if (fmRaf) { cancelAnimationFrame(fmRaf); fmRaf = null; }
    holdBar.style.width = '0';
    renderRobot();
  }
  function fmAnim() {
    holdBar.style.width = Math.min(100, 100 * (performance.now() - fmT0) / HOLD_MS).toFixed(0) + '%';
    fmRaf = requestAnimationFrame(fmAnim);
  }
  startBtn.addEventListener('pointerdown', function (e) {
    e.preventDefault();
    if (startBtn.disabled || fmHolding) return;
    fmHolding = true; fmT0 = performance.now();
    $('m-fm-start-l').textContent = 'HOLD…';
    fmRaf = requestAnimationFrame(fmAnim);
    fmTmr = setTimeout(function () {
      fmTmr = null;
      if (fmRaf) { cancelAnimationFrame(fmRaf); fmRaf = null; }
      holdBar.style.width = '100%';
      $('m-fm-start-l').textContent = 'STARTING…';
      if (navigator.vibrate) navigator.vibrate([25, 15, 25]);
      post('/api/follow_me', {on: true})
        .then(function (d) { $('m-fm-hint').textContent = replyText(d); })
        .catch(function (err) { $('m-fm-hint').textContent = 'Error: ' + err; })
        .then(function () { fmCancel(); pollRobot(); });
    }, HOLD_MS);
  });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach(function (ev) {
    startBtn.addEventListener(ev, function () { if (fmTmr) fmCancel(); });
  });
  /* E-STOP cancels a follow-me hold still in progress (the server also
     refuses the start under the latch, and the controller leaves it). */
  $('estop').addEventListener('pointerdown', function () { if (fmTmr) fmCancel(); });
  $('m-fm-stop').addEventListener('click', function () {
    post('/api/follow_me', {on: false})
      .then(function (d) { $('m-fm-hint').textContent = replyText(d); })
      .catch(function (err) { $('m-fm-hint').textContent = 'Error: ' + err; })
      .then(pollRobot);
  });
  $('m-nav-stop').addEventListener('click', function () {
    post('/api/nav/stop', {})
      .then(function (d) { $('m-fm-hint').textContent = replyText(d); })
      .catch(function (err) { $('m-fm-hint').textContent = 'Error: ' + err; })
      .then(pollRobot);
  });

  /* ---- gate pass (docs/gate_pass_design.md): WATCH, two-step GO, CANCEL ---- */
  function gateLabel(g) {
    if (!g) return ['NO STATUS', 'warn'];
    var s = g.state, w = g.clear_width_m;
    if (g.warming) return ['STARTING', 'warn'];
    if (s === 'SURVEY' || s === 'AIM' || s === 'COMMITTING') return [s, 'bad'];
    if (s === 'COMPLETE' || (s === 'IDLE' && g.last_result === 'COMPLETE')) return ['COMPLETE', 'ok'];
    if (s === 'ABORTED' || (s === 'IDLE' && g.last_result === 'ABORTED')) return ['ABORTED:' + (g.exit_reason || '?'), 'warn'];
    if (s === 'WATCHING_CLOSED' || s === 'WATCHING_OPEN' || s === 'CONFIRM_OPEN') {
      if (g.gap_status === 'OPEN' && w != null) return ['OPEN (' + num(w, 2) + ' m)', 'ok'];
      return [s === 'CONFIRM_OPEN' ? 'CONFIRM: NOT OPEN' : 'WATCHING', ''];
    }
    if (g.refused) return ['REFUSED', 'warn'];
    return ['IDLE', ''];
  }
  /* Why GO is (or was) refused, in words: shown big under the badge. */
  function gateWhy(g) {
    if (!g) return '';
    if (g.refused) return 'Refused: ' + (g.refused_detail || g.refused);
    if ((g.state === 'CONFIRM_OPEN' || g.state === 'WATCHING_OPEN') && g.go_block) return 'Waiting: ' + g.go_block;
    return '';
  }
  function renderGate(g, stale) {
    var lab = gateLabel(g);
    badge($('m-gp-badge'), lab[0], lab[1]);
    var l = [];
    if (g) {
      if (g.gap_status) l.push('gap ' + g.gap_status);
      if (g.clear_width_m != null) l.push(num(g.clear_width_m, 2) + ' m wide');
      if (g.center_x_m != null) l.push('centre ' + num(g.center_x_m, 2) + ' m');
      if (g.gate_z_m != null) l.push('gate ' + num(g.gate_z_m, 2) + ' m ahead');
      if (g.blocked_reason && g.blocked_reason !== 'ok') l.push(g.blocked_reason);
      if (g.state === 'WATCHING_OPEN' && g.open_and_clear) l.push('waiting for clear: stand behind the robot');
      if (g.overhead_clear) l.push('you said: no wire above');
      if (g.pose_source) l.push('pose ' + g.pose_source);
      if (g.travel_m != null && g.commit_d_m != null) l.push(num(g.travel_m, 2) + ' / ' + num(g.commit_d_m, 2) + ' m');
    } else {
      l.push(stale ? 'no status from the robot' : 'gate pass not available');
    }
    $('m-gp-line').textContent = l.join(' · ');
    $('m-gp-why').textContent = gateWhy(g);
    var idle = !!g && g.state === 'IDLE' && !g.warming && g.enabled !== false
               && !!robot && !!robot.is_armed && !robot.phone_estop_latched;
    $('m-gp-watch').disabled = !idle;
    $('m-gp-open').disabled = !idle;
    $('m-gp-nowire').disabled = !idle;
    /* GO: only in CONFIRM_OPEN with the gap OPEN and clear, armed (the robot
       re-checks it and refuses otherwise; abort beats GO). */
    $('m-gp-go').disabled = !(g && g.go_allowed && g.armed && robot && !robot.phone_estop_latched);
  }
  function gatePost(url, body) {
    post(url, body)
      .then(function (d) {
        var why = d.reason_text || d.reason || d.error || d.action || '';
        var ok = d.__ok && d.ok !== false;
        $('m-gp-hint').textContent = (ok ? 'OK' : 'Refused') + (why ? ': ' + why : '');
        if (!ok && why) $('m-gp-why').textContent = 'Refused: ' + why;
      })
      .catch(function (err) { $('m-gp-hint').textContent = 'Error: ' + err; })
      .then(pollRobot);
  }
  $('m-gp-watch').addEventListener('click', function () { gatePost('/api/gate_pass/watch', {}); });
  $('m-gp-open').addEventListener('click', function () { gatePost('/api/gate_pass/confirm_open', {step: 'already_open'}); });
  /* The operator's word for ONE pass: evening sky at mast height reads as an
     obstacle. A thin wire can be invisible to the camera, so ask each time. */
  $('m-gp-nowire').addEventListener('click', function () {
    if ($('m-gp-nowire').disabled) return;
    if (!window.confirm('Look up at the opening. Is there NO wire, rope or branch across it below 5 ft? WALL-E will ignore what he sees there above 4 ft, for this pass only.')) return;
    gatePost('/api/gate_pass/confirm_open', {step: 'already_open', overhead_clear: true});
  });
  $('m-gp-go').addEventListener('click', function () {
    if ($('m-gp-go').disabled) return;
    if (navigator.vibrate) navigator.vibrate([25, 15, 25]);
    gatePost('/api/gate_pass/confirm_open', {step: 'go'});
  });
  /* CANCEL is never disabled. */
  $('m-gp-cancel').addEventListener('click', function () { gatePost('/api/gate_pass/cancel', {}); });

  /* ---- netting mute (explicit on/off, never a blind toggle) ---- */
  $('m-net-btn').addEventListener('click', function () {
    var b = $('m-net-btn');
    b.disabled = true;
    post('/api/manual/netting_mute', {on: b.dataset.on !== '1'})
      .then(function (d) { $('m-net-hint').textContent = replyText(d); })
      .catch(function (err) { $('m-net-hint').textContent = 'Error: ' + err; })
      .then(function () { setTimeout(function () { b.disabled = false; }, 500); pollRobot(); });
  });

  /* ---- charger ---- */
  var MODE_LABEL = {hold: 'HOLD 50 %', full: 'CHARGE FULL', on: 'PLUG ON (manual)', off: 'PLUG OFF (manual)'};
  function renderCharger() {
    var d = charger;
    if (!d || d.available === false) {
      badge($('m-ch-badge'), 'N/A', 'warn');
      $('m-ch-line').textContent = (d && d.reason) || 'charger plug not available';
      return;
    }
    if (d.fault) badge($('m-ch-badge'), 'FAULT', 'bad');
    else if (d.plug_on == null) badge($('m-ch-badge'), 'PLUG ?', 'warn');
    else badge($('m-ch-badge'), d.plug_on ? 'PLUG ON' : 'PLUG OFF', d.plug_on ? 'ok' : '');
    var l = [MODE_LABEL[d.mode] || d.mode];
    if (d.pack_v != null) l.push(num(d.pack_v, 1) + ' V' + (d.pack_a != null ? ' ' + num(d.pack_a, 1) + ' A' : ''));
    if (d.soc_by_voltage != null) l.push('≈' + Math.round(d.soc_by_voltage) + ' %');
    if (d.reason) l.push(d.reason);
    $('m-ch-line').textContent = l.join(' · ');
    document.querySelectorAll('[data-cm]').forEach(function (b) { b.classList.toggle('sel', b.dataset.cm === d.mode); });
    $('m-ch-clear').style.display = d.fault ? '' : 'none';
    if (d.alerts && d.alerts.length) {
      $('m-ch-hint').textContent = 'Alert: ' + d.alerts.map(function (a) {
        return typeof a === 'string' ? a : (a.text || a.message || a.kind || JSON.stringify(a));
      }).join('; ');
    }
  }
  function pollCharger() {
    fetch('/api/charger', {cache: 'no-store'})
      .then(function (r) { return r.ok ? r.json() : null; })
      .then(function (d) {
        if (!d) return;
        charger = d; renderCharger();
        if (d.soc_by_voltage != null && isFinite(d.soc_by_voltage)) {
          window.__battPct = ' · ≈' + Math.round(d.soc_by_voltage) + '%';
        }
      })
      .catch(function () {});
  }
  document.querySelectorAll('[data-cm]').forEach(function (b) {
    b.addEventListener('click', function () {
      post('/api/charger/mode', {mode: b.dataset.cm})
        .then(function (d) { $('m-ch-hint').textContent = replyText(d); })
        .catch(function (err) { $('m-ch-hint').textContent = 'Error: ' + err; })
        .then(function () { setTimeout(pollCharger, 1500); });
    });
  });
  $('m-ch-clear').addEventListener('click', function () {
    post('/api/charger/clear_fault', {})
      .then(function (d) { $('m-ch-hint').textContent = replyText(d); })
      .catch(function (err) { $('m-ch-hint').textContent = 'Error: ' + err; })
      .then(function () { setTimeout(pollCharger, 1500); });
  });

  /* ---- polling: robot 1 s open / 2 s closed (the MODE chip), charger 3 s open ---- */
  setInterval(function () {
    if (document.hidden) return;
    tickN++;
    if (isOpen || tickN % 2 === 0) pollRobot(); else renderRobot();
    if (isOpen && tickN % 3 === 0) pollCharger();
  }, 1000);
  pollRobot();
})();
</script>
<script>
/* Battery percentage: read-only poll of the dashboard API; never touches the drive loop. */
(function () {
  window.__battPct = '';
  function poll() {
    try {
      fetch('/api/charger', {cache: 'no-store'})
        .then(function (r) { return r.ok ? r.json() : null; })
        .then(function (d) {
          var t = '';
          if (d && d.soc_by_voltage != null && isFinite(d.soc_by_voltage)) {
            t = ' \u00b7 \u2248' + Math.round(d.soc_by_voltage) + '%';
          } else if (d && d.soc_pct != null && isFinite(d.soc_pct)) {
            t = ' \u00b7 BMS ' + Math.round(d.soc_pct) + '%';
          }
          window.__battPct = t;
          var bc = document.getElementById('c-batt');
          if (bc && /V/.test(bc.textContent)) {
            bc.textContent = bc.textContent.replace(/ \u00b7.*$/, '') + t;
          }
        })
        .catch(function () {});
    } catch (e) {}
  }
  poll();
  setInterval(poll, 30000);
})();
</script>
</body>
</html>"""

