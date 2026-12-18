"""One phone command stream over two links: Wi-Fi (WebSocket) and Bluetooth.

Design: ``docs/phone_bluetooth_link_design.md``.

The Drive page sends every message (heartbeat, drive, arm, disarm, speed,
E-STOP, clear) on every link that is up. Each message carries the page's
phone id (``pid``, random per page load), a sequence number (``seq``, one
counter for every message type) and the phone's send time (``t``).

``PhoneLinkHub`` merges the links. It accepts a message only when its
``seq`` is newer than the last one it accepted for that phone, from
whichever link delivers it first. A late copy, or an older message that a
stalled link delivers after a newer one, is dropped and never executed: a
delayed "stick forward" cannot act after a newer "stick released". There is
no switch-over logic: a link that stalls simply stops winning.

The one exception is the E-STOP. A press is executed whatever its sequence
number (a stop can never be "too old"), and it moves the sequence forward,
so a clear sent before it can never undo it.

Everything accepted goes into the SAME ``TeleopSession`` the Wi-Fi page has
always used, under one driver id per phone (``ph-<pid>``). So the deadman
(500 ms neutral, 5 s full disarm), the link hold, the E-STOP latch (the one
the controller reads through ``set_operator_estop_getter``), the speed caps
and the single-driver lock apply to the merged stream unchanged. The session
drops its driver (full disarm, as a closed WebSocket always did) only when
the LAST open link of that phone closes.

The hub never writes a motor command. The session's watchdog stays the only
writer.

Bluetooth path: ``pi_app/cli/spp_server.py`` (root, owns the RFCOMM socket
and its SDP record) relays each Bluetooth connection, byte for byte, to a
Unix socket in the wall-e process (``BtLinkListener``). ``BtLinkConnection``
runs the handshake: the robot sends a random nonce, the phone answers with
HMAC-SHA256(drive token, nonce and pid). Nothing is accepted before that.
The token never crosses the Bluetooth link and is never logged.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import logging
import os
import re
import secrets
import socket
import struct
import threading
import math
import time
from collections import deque
from typing import Callable, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

LINK_WIFI = "wifi"
LINK_BT = "bt"
LINKS = (LINK_WIFI, LINK_BT)

# A link counts as up in the status while it delivered something this recently.
LINK_UP_S = 1.0
# Journal summary of the per-link statistics while a phone sends.
SUMMARY_INTERVAL_S = 10.0
# Phones remembered (one per page load); an old one with no open link is dropped.
_MAX_PHONES = 8

_PID_RE = re.compile(r"^[0-9a-f]{8,32}$")
_MAC_RE = re.compile(r"^[0-9a-fA-F]{64}$")
_MAX_SEQ = 2 ** 53  # JavaScript's exact integer range

# Age filter (2026-12-17 review). A frame the phone sent longer ago than this
# is old. An old heartbeat does not feed the deadman; an old drive frame,
# arm, clear or speed is not executed; an old neutral stops but proves
# nothing (TeleopSession.drive(stale=True)). E-STOP and disarm are never
# dropped. Half the 500 ms deadman: a frame that would only act after the
# deadman should have stopped the robot is never executed. Must stay
# <= DEADMAN_TIMEOUT_S.
STALE_FRAME_S = 0.25
# Phone clock offset = the smallest (arrival - phone send time) seen over the
# last CLOCK_WINDOW_BUCKETS one-second buckets THAT HAD TRAFFIC. Counting
# only seconds with traffic means a stall of any length never ages out the
# good samples taken before it, so a backlog arriving after a 20 s RFCOMM
# stall still looks 20 s old. 60 buckets follow a phone clock that runs
# fast at once (a new minimum) and one that runs slow within 60 s of
# traffic; at a 100 ppm clock difference the error is 6 ms (frames look
# older than they are: the safe side).
CLOCK_BUCKET_S = 1.0
CLOCK_WINDOW_BUCKETS = 60
# Sequence number bound: the page sends at most about 50 messages a second.
# A number further ahead than this is refused (an E-STOP carrying it still
# stops, but does not move the counter), so one bad number cannot lock the
# phone id out for ever.
SEQ_SLACK = 1000
SEQ_RATE_PER_S = 200.0
_FIRST_SEQ_MAX = 2 ** 40

# Bluetooth handshake.
BT_AUTH_TIMEOUT_S = 3.0
BT_STATUS_HZ = 5.0
BT_MAX_LINE = 2048
# Close a Bluetooth link that sent nothing for this long after the handshake.
# The page sends at least 10 lines a second when visible; Chrome slows a
# hidden page's timers to about 1 a second.
BT_IDLE_CLOSE_S = 10.0
# Close the link when status sends keep failing this long (the page then
# reconnects) rather than run half a link: the E-STOP repeat needs a status
# back to stop.
BT_STATUS_FAIL_CLOSE_S = 2.0
# Relay connections served at once (one phone, a page reload, one spare).
BT_MAX_CONNS = 3
BT_HMAC_LABEL = "walle-bt-v1"
# Linux abstract Unix socket (no file, no permissions to manage). Only root
# (the SPP relay) and this process's own user may connect (SO_PEERCRED).
BT_LINK_ADDR = "\0wall_e_phone_link"


def valid_pid(pid) -> bool:
    return isinstance(pid, str) and bool(_PID_RE.match(pid))


def phone_client_id(pid: str) -> str:
    return "ph-" + pid


def bt_auth_mac(token: str, nonce: str, pid: str) -> str:
    """The phone's answer to the robot's nonce. Same formula in the page's JS."""
    msg = "%s|%s|%s" % (BT_HMAC_LABEL, nonce, pid)
    return hmac.new(token.encode("utf-8"), msg.encode("utf-8"),
                    hashlib.sha256).hexdigest()


def _as_t(v) -> Optional[float]:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


class _ClockOffset:
    """Smallest (arrival - phone send time) over the last seconds with traffic."""

    def __init__(self) -> None:
        self._buckets: deque = deque()   # [bucket key, min offset s]

    def add(self, arrival_s: float, t_ms: float) -> None:
        off = arrival_s - t_ms / 1000.0
        key = int(arrival_s // CLOCK_BUCKET_S)
        if self._buckets and self._buckets[-1][0] == key:
            if off < self._buckets[-1][1]:
                self._buckets[-1][1] = off
        else:
            self._buckets.append([key, off])
            while len(self._buckets) > CLOCK_WINDOW_BUCKETS:
                self._buckets.popleft()

    def estimate(self) -> Optional[float]:
        if not self._buckets:
            return None
        return min(b[1] for b in self._buckets)

    def age(self, arrival_s: float, t_ms: Optional[float]) -> Optional[float]:
        """Add this frame's sample, then return its age in seconds (>= 0).

        None when the frame carries no usable phone time: treated as old.
        """
        if t_ms is None:
            return None
        self.add(arrival_s, t_ms)
        return max(0.0, (arrival_s - t_ms / 1000.0) - self.estimate())


def _as_seq(v) -> Optional[int]:
    if isinstance(v, bool):
        return None
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    if not isinstance(v, int) or v < 0 or v > _MAX_SEQ:
        return None
    return v


class _LinkStats:
    """Per-link counters for one phone. Diagnosis only."""

    def __init__(self) -> None:
        self.open_conns = 0
        self.frames = 0          # messages that arrived on this link
        self.won = 0             # accepted (this link delivered it first)
        self.late = 0            # dropped: a newer message had already won
        self.too_old = 0         # dropped: sent more than STALE_FRAME_S ago
        self.max_age_s = 0.0     # oldest frame executed
        self.last_arrival: Optional[float] = None
        self.max_gap_s = 0.0     # longest gap between two arrivals
        self.gaps_over_500 = 0
        # the same, since the last journal summary
        self.w_frames = self.w_won = self.w_late = self.w_gaps_over_500 = 0
        self.w_too_old = 0
        self.w_max_gap_s = self.w_max_age_s = 0.0

    def arrive(self, now: float) -> None:
        if self.last_arrival is not None:
            gap = now - self.last_arrival
            if gap > self.max_gap_s:
                self.max_gap_s = gap
            if gap > self.w_max_gap_s:
                self.w_max_gap_s = gap
            if gap > 0.5:
                self.gaps_over_500 += 1
                self.w_gaps_over_500 += 1
        self.last_arrival = now
        self.frames += 1
        self.w_frames += 1

    def reset_window(self) -> None:
        self.w_frames = self.w_won = self.w_late = self.w_gaps_over_500 = 0
        self.w_too_old = 0
        self.w_max_gap_s = self.w_max_age_s = 0.0


class _Phone:
    def __init__(self, pid: str, now: float) -> None:
        self.pid = pid
        self.client_id = phone_client_id(pid)
        self.last_seq = -1
        self.last_seq_t = now
        self.clock = _ClockOffset()
        self.last_winner: Optional[str] = None
        self.links: Dict[str, _LinkStats] = {k: _LinkStats() for k in LINKS}
        self.conns: Dict[str, str] = {}   # conn id -> link
        self.last_seen = now
        self.last_summary = now

    def open_links(self) -> List[str]:
        return sorted({lk for lk in self.conns.values()})


class PhoneLinkHub:
    """Merge the phone's links into the one ``TeleopSession``. Thread-safe."""

    def __init__(self, session, *, now_fn: Callable[[], float] = time.monotonic,
                 summary_interval_s: float = SUMMARY_INTERVAL_S) -> None:
        self._session = session
        self._now = now_fn
        self._summary_s = float(summary_interval_s)
        self._lock = threading.RLock()
        self._phones: Dict[str, _Phone] = {}

    # -- links ------------------------------------------------------------

    def open_link(self, pid: str, link: str, conn_id: str, *,
                  detail: str = "") -> None:
        if not valid_pid(pid) or link not in LINKS:
            raise ValueError("bad pid or link")
        with self._lock:
            now = self._now()
            ph = self._phone(pid, now)
            ph.conns[conn_id] = link
            ph.links[link].open_conns += 1
            logger.warning("phone link up: %s (phone %s, conn %s%s); open links: %s",
                           link, pid, conn_id, (", " + detail) if detail else "",
                           ",".join(ph.open_links()))

    def close_link(self, pid: str, conn_id: str) -> None:
        """A link's connection closed. The last one drops the driver."""
        with self._lock:
            ph = self._phones.get(pid)
            if ph is None or conn_id not in ph.conns:
                return
            link = ph.conns.pop(conn_id)
            st = ph.links[link]
            st.open_conns = max(0, st.open_conns - 1)
            remaining = ph.open_links()
            logger.warning(
                "phone link down: %s (phone %s, conn %s); %d frames, %d won, "
                "%d late, %d too old, max gap %.0f ms; open links: %s",
                link, pid, conn_id, st.frames, st.won, st.late, st.too_old,
                st.max_gap_s * 1000.0, ",".join(remaining) or "none")
            if not remaining:
                # Same as a closed WebSocket always did: full disarm, driver
                # lock released. With another link still open, the deadman on
                # the merged stream is what protects; nothing else changes.
                try:
                    self._session.release_driver(ph.client_id)
                except Exception:
                    logger.exception("release_driver on last link close failed")

    # -- messages ---------------------------------------------------------

    def handle(self, pid: str, link: str, msg: dict,
               now: Optional[float] = None) -> str:
        """Apply one message from ``link``. Returns what happened (for tests)."""
        if not isinstance(msg, dict) or link not in LINKS or not valid_pid(pid):
            return "bad"
        mtype = msg.get("type")
        with self._lock:
            now = self._now() if now is None else now
            ph = self._phone(pid, now)
            ph.last_seen = now
            st = ph.links[link]
            st.arrive(now)
            seq = _as_seq(msg.get("seq"))
            age = ph.clock.age(now, _as_t(msg.get("t")))
            cid = ph.client_id
            in_range = seq is not None and self._seq_in_range(ph, seq, now)
            newer = in_range and seq > ph.last_seq

            if mtype in ("estop", "disarm"):
                # Never dropped, for order or for age: both are the safe side.
                # A newer one moves the sequence forward, so an older clear or
                # arm can never follow it. One out of range still runs but
                # does not move the counter.
                if newer:
                    self._win(ph, st, link, seq, now, age)
                if mtype == "estop":
                    self._session.estop(client_id=cid, source=link)
                else:
                    self._session.disarm(client_id=cid)
                self._maybe_summary(ph, now)
                return mtype

            if not in_range:
                return "bad_seq"
            if not newer:
                st.late += 1
                st.w_late += 1
                self._maybe_summary(ph, now)
                return "late"
            old = age is None or age > STALE_FRAME_S
            if old:
                # It wins the sequence (so nothing older can follow) but is
                # not executed. An old neutral still stops the robot.
                ph.last_seq = seq
                ph.last_seq_t = now
                st.too_old += 1
                st.w_too_old += 1
                result = "too_old"
                if mtype == "drive" and self._is_neutral(msg):
                    result = self._session.drive(
                        left_f=0.0, right_f=0.0, seq=seq, client_ts=msg.get("t"),
                        client_id=cid, stale=True)
                self._maybe_summary(ph, now)
                return result
            self._win(ph, st, link, seq, now, age)
            try:
                result = self._dispatch(cid, link, mtype, msg, seq)
            except (TypeError, ValueError):
                result = "bad_payload"
            self._maybe_summary(ph, now)
            return result

    @staticmethod
    def _is_neutral(msg: dict) -> bool:
        try:
            return float(msg.get("left", 0.0)) == 0.0 and float(msg.get("right", 0.0)) == 0.0
        except (TypeError, ValueError):
            return False

    @staticmethod
    def _seq_in_range(ph: "_Phone", seq: int, now: float) -> bool:
        if ph.last_seq < 0:
            return seq <= _FIRST_SEQ_MAX
        ahead = seq - ph.last_seq
        return ahead <= SEQ_SLACK + SEQ_RATE_PER_S * max(0.0, now - ph.last_seq_t)

    @staticmethod
    def _win(ph: "_Phone", st: "_LinkStats", link: str, seq: int, now: float,
             age: Optional[float]) -> None:
        ph.last_seq = seq
        ph.last_seq_t = now
        ph.last_winner = link
        st.won += 1
        st.w_won += 1
        if age is not None:
            st.max_age_s = max(st.max_age_s, age)
            st.w_max_age_s = max(st.w_max_age_s, age)

    def _dispatch(self, cid: str, link: str, mtype, msg: dict, seq: int) -> str:
        s = self._session
        t = msg.get("t")
        if mtype == "drive":
            return s.drive(left_f=float(msg.get("left", 0.0)),
                           right_f=float(msg.get("right", 0.0)),
                           seq=seq, client_ts=t, client_id=cid)
        if mtype == "hb":
            s.heartbeat(client_ts=t, client_id=cid)
            return "hb"
        if mtype == "arm":
            ok, reason = s.arm(rc_in_hand=bool(msg.get("rc_in_hand", False)),
                               hold_ms=int(msg.get("hold_ms", 0)), client_id=cid)
            return reason
        if mtype == "disarm":
            s.disarm(client_id=cid)
            return "disarmed"
        if mtype == "clear_estop":
            ok, reason = s.clear_estop(source=link)
            return reason
        if mtype == "speed":
            s.set_speed(str(msg.get("level", "")))
            return "speed"
        return "unknown_type"

    # -- telemetry --------------------------------------------------------

    def link_status(self, pid: Optional[str], now: Optional[float] = None) -> dict:
        """Per-link health for the status message (the page's link indicator)."""
        with self._lock:
            now = self._now() if now is None else now
            ph = self._phones.get(pid) if pid else None
            out = {"last_winner": ph.last_winner if ph else None}
            for lk in LINKS:
                st = ph.links[lk] if ph else None
                age = (now - st.last_arrival) if (st and st.last_arrival is not None) else None
                out[lk] = {
                    "open": bool(st and st.open_conns > 0),
                    "up": bool(st and st.open_conns > 0 and age is not None
                               and age <= LINK_UP_S),
                    "age_ms": None if age is None else int(round(age * 1000.0)),
                    "won": st.won if st else 0,
                    "late": st.late if st else 0,
                    "too_old": st.too_old if st else 0,
                    "max_age_ms": int(round(st.max_age_s * 1000.0)) if st else 0,
                    "max_gap_ms": int(round(st.max_gap_s * 1000.0)) if st else 0,
                    "gaps_over_500": st.gaps_over_500 if st else 0,
                }
            return out

    def _maybe_summary(self, ph: _Phone, now: float) -> None:
        if now - ph.last_summary < self._summary_s:
            return
        ph.last_summary = now
        parts = []
        for lk in LINKS:
            st = ph.links[lk]
            if st.w_frames == 0 and st.open_conns == 0:
                continue
            parts.append("%s %s: %d frames, %d won, %d late, %d too old, "
                         "oldest run %.0f ms, max gap %.0f ms, "
                         "%d gaps over 500 ms" % (
                             lk, "open" if st.open_conns else "closed",
                             st.w_frames, st.w_won, st.w_late, st.w_too_old,
                             st.w_max_age_s * 1000.0,
                             st.w_max_gap_s * 1000.0, st.w_gaps_over_500))
            st.reset_window()
        if parts:
            logger.warning("phone links (phone %s, last %.0f s): %s",
                           ph.pid, self._summary_s, "; ".join(parts))

    def _phone(self, pid: str, now: float) -> _Phone:
        ph = self._phones.get(pid)
        if ph is None:
            if len(self._phones) >= _MAX_PHONES:
                idle = sorted((p for p in self._phones.values() if not p.conns),
                              key=lambda p: p.last_seen)
                for p in idle[: len(self._phones) - _MAX_PHONES + 1]:
                    del self._phones[p.pid]
            ph = _Phone(pid, now)
            self._phones[pid] = ph
        return ph


# ---------------------------------------------------------------------------
# Bluetooth connection (one relayed RFCOMM connection), socket-free core
# ---------------------------------------------------------------------------

class BtLinkConnection:
    """Handshake and message gate for one Bluetooth connection.

    Socket-free so it can be tested: ``start`` returns the lines to send,
    ``feed_line`` takes one received line and returns lines to send,
    ``expired`` says whether the handshake ran out of time. ``closed`` is
    set when the connection must be dropped.

    Gate: with no drive token configured (auth off for bench use), the
    Bluetooth link is refused outright: it reaches anyone in radio range,
    the WebSocket only the LAN and the tailnet.
    """

    def __init__(self, hub: PhoneLinkHub, token: str, conn_id: str, *,
                 peer_addr: str = "?", now_fn: Callable[[], float] = time.monotonic,
                 nonce_fn: Callable[[], str] = lambda: secrets.token_hex(16)) -> None:
        self._hub = hub
        self._token = token or ""
        self.conn_id = conn_id
        self.peer_addr = peer_addr
        self._now = now_fn
        self._nonce = nonce_fn()
        self._started = now_fn()
        self.pid: Optional[str] = None
        self.closed = False

    @property
    def authed(self) -> bool:
        return self.pid is not None

    def start(self) -> List[str]:
        if not self._token:
            logger.warning("phone bt link refused from %s: the drive token is off",
                           self.peer_addr)
            self.closed = True
            return [json.dumps({"type": "error", "error": "bt_needs_token"})]
        return [json.dumps({"type": "hello", "nonce": self._nonce, "v": 1})]

    def expired(self) -> bool:
        if self.authed or self.closed:
            return False
        if self._now() - self._started > BT_AUTH_TIMEOUT_S:
            logger.warning("phone bt link from %s: no valid auth in %.0f s, closed",
                           self.peer_addr, BT_AUTH_TIMEOUT_S)
            self.closed = True
            return True
        return False

    def feed_line(self, line: str) -> List[str]:
        if self.closed:
            return []
        line = line.strip()
        if not line or not line.startswith("{"):
            return []   # the relay's legacy greeting, blank lines
        if len(line) > BT_MAX_LINE:
            return []
        try:
            msg = json.loads(line)
        except ValueError:
            return []
        if not isinstance(msg, dict):
            return []
        mtype = msg.get("type")
        if not self.authed:
            if mtype == "link":
                return []   # the phone's opening line
            if mtype != "auth":
                return []   # nothing counts before the handshake
            pid = msg.get("pid")
            mac = msg.get("mac")
            # Shape first: compare_digest raises on a non-ASCII str.
            if (valid_pid(pid) and isinstance(mac, str) and _MAC_RE.match(mac)
                    and hmac.compare_digest(
                        mac.lower(), bt_auth_mac(self._token, self._nonce, pid))):
                self.pid = pid
                self._hub.open_link(pid, LINK_BT, self.conn_id,
                                    detail="from " + self.peer_addr)
                return [json.dumps({"type": "auth_ok", "pid": pid})]
            logger.warning("phone bt link from %s: bad auth, closed", self.peer_addr)
            self.closed = True
            return [json.dumps({"type": "error", "error": "unauthorized"})]
        if msg.get("pid") != self.pid and mtype != "estop":
            return []   # one connection carries one phone; a stop is never refused
        self._hub.handle(self.pid, LINK_BT, msg)
        return []

    def close(self) -> None:
        self.closed = True
        if self.pid is not None:
            self._hub.close_link(self.pid, self.conn_id)


# ---------------------------------------------------------------------------
# Bluetooth relay listener (Linux; runs in the wall-e process)
# ---------------------------------------------------------------------------

class StatusPump:
    """Sends the status to the phone 5 times a second (2026-12-17 review).

    A failed send drops that one status and the pump goes on. When sends
    keep failing for longer than ``BT_STATUS_FAIL_CLOSE_S`` the whole link
    is closed, so the page reconnects instead of running a link that takes
    commands but never answers (the E-STOP repeat stops only on a status).
    """

    def __init__(self, ready: Callable[[], bool], status: Callable[[], dict],
                 send_lines: Callable[[List[str]], bool], close: Callable[[], None],
                 *, peer: str = "?") -> None:
        self._ready = ready
        self._status = status
        self._send = send_lines
        self._close = close
        self._peer = peer
        self._fail_since: Optional[float] = None
        self.closed = False

    def step(self, now: float) -> None:
        if self.closed or not self._ready():
            return
        try:
            ok = self._send([json.dumps({"type": "status", **self._status()})])
        except Exception:
            logger.exception("phone bt status failed")
            ok = False
        if ok:
            self._fail_since = None
            return
        if self._fail_since is None:
            self._fail_since = now
        elif now - self._fail_since > BT_STATUS_FAIL_CLOSE_S:
            logger.warning("phone bt link from %s: status sends failing for "
                           "%.1f s, closed", self._peer, now - self._fail_since)
            self.closed = True
            self._close()


class BtLinkListener:
    """Accept relayed Bluetooth connections from ``spp_server.py``.

    The relay opens one Unix stream connection per RFCOMM connection, sends
    one line ``{"ev": "open", "addr": "<bt address>"}`` and then the phone's
    bytes as they come. Lines written back go to the phone unchanged.
    """

    def __init__(self, hub: PhoneLinkHub, token: str,
                 status_fn: Callable[[str], dict], *,
                 addr: str = BT_LINK_ADDR) -> None:
        self._hub = hub
        self._token = token or ""
        self._status_fn = status_fn
        self._addr = addr
        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._n = 0
        self._active = 0
        self._active_lock = threading.Lock()

    def start(self) -> bool:
        if not hasattr(socket, "AF_UNIX") or not hasattr(socket, "SO_PEERCRED"):
            logger.info("phone bt link listener: not on Linux, off")
            return False
        try:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.bind(self._addr)
            s.listen(2)
        except OSError:
            logger.exception("phone bt link listener failed to start")
            return False
        self._sock = s
        self._thread = threading.Thread(target=self._accept_loop,
                                        name="PhoneBtLink", daemon=True)
        self._thread.start()
        logger.info("phone bt link listener started (relay from wall-e-spp)")
        return True

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.5)
                continue
            try:
                creds = conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED,
                                        struct.calcsize("3i"))
                _pid, uid, _gid = struct.unpack("3i", creds)
            except OSError:
                uid = -1
            if uid not in (0, os.getuid()):
                logger.warning("phone bt link: relay connection from uid %d refused", uid)
                conn.close()
                continue
            with self._active_lock:
                if self._active >= BT_MAX_CONNS:
                    logger.warning("phone bt link: %d relay connections open, "
                                   "refusing another", self._active)
                    conn.close()
                    continue
                self._active += 1
            self._n += 1
            threading.Thread(target=self._serve_counted, args=(conn, "bt%d" % self._n),
                             name="PhoneBtConn", daemon=True).start()

    def _serve_counted(self, conn: socket.socket, conn_id: str) -> None:
        try:
            self._serve(conn, conn_id)
        finally:
            with self._active_lock:
                self._active -= 1

    def _serve(self, conn: socket.socket, conn_id: str) -> None:
        send_lock = threading.Lock()
        done = threading.Event()

        def send_lines(lines: List[str]) -> bool:
            if not lines:
                return True
            data = "".join(ln + "\n" for ln in lines).encode("utf-8")
            try:
                with send_lock:
                    conn.sendall(data)
                return True
            except OSError:
                return False

        link: Optional[BtLinkConnection] = None
        try:
            conn.settimeout(0.25)
            buf = b""
            # First line from the relay names the peer.
            peer = "?"
            t0 = time.monotonic()
            while b"\n" not in buf and time.monotonic() - t0 < 2.0:
                try:
                    chunk = conn.recv(1024)
                except socket.timeout:
                    continue
                if not chunk:
                    return
                buf += chunk
            first, _, buf = buf.partition(b"\n")
            try:
                ev = json.loads(first.decode("utf-8", "replace"))
                if isinstance(ev, dict) and ev.get("ev") == "open":
                    peer = str(ev.get("addr", "?"))[:32]
            except ValueError:
                pass
            link = BtLinkConnection(self._hub, self._token, conn_id, peer_addr=peer)
            if not send_lines(link.start()) or link.closed:
                return

            def close_link_now():
                link.closed = True
                try:
                    conn.shutdown(socket.SHUT_RDWR)   # wakes the reader below
                except OSError:
                    pass

            pump = StatusPump(lambda: link.authed,
                              lambda: self._status_fn(link.pid),
                              send_lines, close_link_now, peer=peer)

            def pump_status():
                period = 1.0 / BT_STATUS_HZ
                while not done.is_set() and not link.closed:
                    pump.step(time.monotonic())
                    done.wait(period)

            threading.Thread(target=pump_status, name="PhoneBtStatus",
                             daemon=True).start()
            last_rx = time.monotonic()
            while not link.closed:
                if link.expired():
                    break
                if link.authed and time.monotonic() - last_rx > BT_IDLE_CLOSE_S:
                    logger.warning("phone bt link from %s: nothing for %.0f s, closed",
                                   peer, BT_IDLE_CLOSE_S)
                    break
                while b"\n" in buf:
                    line, _, buf = buf.partition(b"\n")
                    if not send_lines(link.feed_line(line.decode("utf-8", "replace"))):
                        link.closed = True
                    if link.closed:
                        break
                if link.closed:
                    break
                if len(buf) > BT_MAX_LINE:
                    buf = b""   # garbage without a newline
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                last_rx = time.monotonic()
                buf += chunk
        except Exception:
            logger.exception("phone bt link connection failed")
        finally:
            done.set()
            if link is not None:
                try:
                    link.close()
                except Exception:
                    logger.exception("phone bt link close failed")
            try:
                conn.close()
            except OSError:
                pass
