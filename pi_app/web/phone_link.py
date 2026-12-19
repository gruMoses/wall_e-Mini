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
runs the handshake. Serial (since 2026-12-19, Kevin: pairing is the lock):
the relay passes only an encrypted link from a phone BlueZ has bonded
(``pi_app/io/bt_pairing.py``) and says so in its open line; the phone then
names its phone id, with no key, whether or not the Wi-Fi key is on. A
relay that does not say so, or is not root, gets the link refused. BLE: the
robot sends a random nonce, the phone answers with HMAC-SHA256(drive token,
...). Nothing is accepted before the handshake. The token never crosses the
Bluetooth link and is never logged.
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
from collections import OrderedDict
from typing import Callable, Dict, List, Optional, Tuple

from pi_app.io import ble_link_proto as _ble

logger = logging.getLogger(__name__)

LINK_WIFI = "wifi"
LINK_BT = "bt"     # classic Bluetooth serial (SPP / RFCOMM), via wall-e-spp
LINK_BLE = "ble"   # Bluetooth Low Energy GATT, via wall-e-ble (2026-12-17)
LINKS = (LINK_WIFI, LINK_BT, LINK_BLE)
RELAY_LINKS = (LINK_BT, LINK_BLE)

# A link counts as up in the status while it delivered something this recently.
LINK_UP_S = 1.0
# Journal summary of the per-link statistics while a phone sends.
SUMMARY_INTERVAL_S = 10.0
# Phones remembered (one per page load); an old one with no open link is dropped.
_MAX_PHONES = 8

_PID_RE = re.compile(r"^[0-9a-f]{8,32}$")
_MAC_RE = re.compile(r"^[0-9a-fA-F]{64}$")
_NONCE_RE = re.compile(r"^[0-9a-fA-F]{32}$")
_MAX_SEQ = 2 ** 53  # JavaScript's exact integer range

# Age filter (2026-12-17 review; round-trip bound since the second review).
# A frame is OLD unless the robot can prove it was sent at most this long
# ago. An old heartbeat does not feed the deadman; an old drive frame, arm,
# clear or speed is not executed; an old neutral stops but proves nothing
# (TeleopSession.drive(stale=True)). E-STOP and disarm are never dropped.
# Half the 500 ms deadman. Must stay <= DEADMAN_TIMEOUT_S.
STALE_FRAME_S = 0.25
# Round-trip age bound (second review, 2026-12-17). Every status the robot
# sends to a phone carries a status counter ``sc`` (16 bits, one counter per
# phone over all its links); the robot remembers when it built each of the
# last STATUS_RING counters. Every frame from the phone carries the newest
# counter it has received on ANY link (``sc``) and how long it has held it
# (``sh``, ms, on the phone's monotonic clock). The phone sent the frame at
# least ``sh`` after the robot sent ``sc``, so
#     age <= now - sent(sc) - sh
# with no clock estimate: the bound is the true age plus the downlink delay
# of that status (the safe side). A phone clock that stopped while Android
# suspended the page makes ``sh`` too SHORT, so the bound grows (safe); the
# next status, one status period later, makes the phone's frames fresh again.
# A standing queue of D seconds keeps the bound above D for ever.
# Unknown counter (never sent, or older than the ring), no counter, a hold
# that is negative or over STATUS_HOLD_MAX_MS: the frame is OLD.
# The status rate is NOT in the bound (the hold subtracts the time since the
# status arrived); it only has to keep the hold under STATUS_HOLD_MAX_MS and
# sets how long a woken phone waits: 5 Hz per link (BT_STATUS_HZ, the
# WebSocket pump) gives a hold of 200 ms plus jitter. Kept at 5 Hz.
STATUS_COUNTER_MOD = 1 << 16
STATUS_RING = 64            # 3 links x 5 Hz = 15 a second: about 4 s
STATUS_HOLD_MAX_MS = _ble.STATUS_HOLD_MAX_MS   # 1000; BLE: 255 x 4 ms saturates
_BOUND_NEG_TOL_S = _ble.BOUND_NEG_TOL_S        # a bound below -10 ms: OLD
# BLE (fourth review, 2026-12-17): the phone READS its statuses from a
# mailbox, so a status waits there 0-200 ms between the hub's stamp and the
# read, and that wait counted in the bound above. For BLE the relay
# (wall-e-ble, ble_server.py) stamps the counter itself when a read is
# served, keeps the read times, and computes the bound of every frame with
# round_trip_bound (same rules). It passes upstream ``ab`` (the bound in s
# when the frame reached the relay, absent = OLD) and ``at`` (the relay's
# time.monotonic() at that moment); the hub adds the relay-to-hub transit:
#     age <= ab + (now - at)
# The relay and wall-e run on the same host; both read CLOCK_MONOTONIC
# (time.monotonic), which is one system-wide clock on Linux. A relay clock
# BEHIND the hub's only lengthens the bound (safe). One AHEAD is caught when
# the gap exceeds the transit by 10 ms: at the relay's open line (its
# ``mono`` must be within [-10 ms, +2 s] of the hub's clock, else the link
# is refused) and on every frame (a transit below -10 ms is OLD).
# Only a link that came over the authenticated local listener as "ble" is
# judged this way; Wi-Fi and serial keep the hub's own ring.
RELAY_CLOCK_AHEAD_TOL_S = _BOUND_NEG_TOL_S
RELAY_CLOCK_BEHIND_MAX_S = 2.0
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
# Relay connections served at once per relay (one phone, a page reload, one
# spare); the listener serves two relays (SPP and BLE), so twice that.
BT_MAX_CONNS = 3
BT_LISTENER_MAX_CONNS = BT_MAX_CONNS * len(RELAY_LINKS)
BT_HMAC_LABEL = "walle-bt-v1"
# Linux abstract Unix socket (no file, no permissions to manage). Only root
# (the SPP relay) and this process's own user may connect (SO_PEERCRED).
BT_LINK_ADDR = "\0wall_e_phone_link"


def valid_pid(pid) -> bool:
    return isinstance(pid, str) and bool(_PID_RE.match(pid))


def phone_client_id(pid: str) -> str:
    return "ph-" + pid


def bt_auth_mac(token: str, nonce: str, pid: str) -> str:
    """The serial handshake's answer before 2026-12-19 (the bond replaced
    it). No longer checked; kept so tests can show an old page's answer is
    ignored."""
    msg = "%s|%s|%s" % (BT_HMAC_LABEL, nonce, pid)
    return hmac.new(token.encode("utf-8"), msg.encode("utf-8"),
                    hashlib.sha256).hexdigest()


def _as_t(v) -> Optional[float]:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def _as_seq(v) -> Optional[int]:
    if isinstance(v, bool):
        return None
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    if not isinstance(v, int) or v < 0 or v > _MAX_SEQ:
        return None
    return v


FRAME_TYPES = ("hb", "drive", "arm", "disarm", "estop", "clear_estop", "speed")
_SAFE_TYPES = ("estop", "disarm")
_MAX_LEVEL_LEN = 16
_BAD = object()


def _num(v):
    """A finite int or float (never a bool), else _BAD."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return _BAD
    v = float(v)
    return v if math.isfinite(v) else _BAD


def normalize_frame(msg) -> Optional[dict]:
    """Check the type of every field of one phone frame, once, at the edge.

    Same for every transport (the WebSocket JSON, the SPP relay, the BLE
    bridge). Returns a clean dict, or None for a malformed frame (counted
    and dropped, never an exception). Fields: ``type``; ``seq`` (int or None
    when absent: the caller refuses it); ``t`` (phone ms, diagnosis only);
    ``sc`` (int 0..65535) and ``sh`` (ms, may be negative: then OLD);
    ``left``/``right`` (drive, finite, default 0); ``hold_ms`` and
    ``rc_in_hand`` (arm); ``level`` (speed).

    An E-STOP or a disarm is never malformed: a bad field becomes None, the
    stop still runs.
    """
    if not isinstance(msg, dict):
        return None
    mtype = msg.get("type")
    if mtype not in FRAME_TYPES:
        return None
    safe = mtype in _SAFE_TYPES
    out = {"type": mtype}

    def field(name, conv, default=None):
        if name not in msg or msg[name] is None:
            return default
        v = conv(msg[name])
        if v is _BAD:
            if safe:
                return default
            raise ValueError(name)
        return v

    def seq_conv(v):
        r = _as_seq(v)
        return _BAD if r is None else r

    def sc_conv(v):
        if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v < STATUS_COUNTER_MOD:
            return _BAD
        return v

    def unit(v):
        v = _num(v)
        return v if v is _BAD else max(-1.0, min(1.0, v))

    def hold_conv(v):
        v = _num(v)
        return _BAD if v is _BAD or v < 0 else int(min(v, 60000.0))

    def bool_conv(v):
        return v if isinstance(v, bool) else _BAD

    def level_conv(v):
        return v if isinstance(v, str) and len(v) <= _MAX_LEVEL_LEN else _BAD

    try:
        out["seq"] = field("seq", seq_conv)
        out["t"] = field("t", _num)
        out["sc"] = field("sc", sc_conv)
        out["sh"] = field("sh", _num)
        if mtype == "drive":
            out["left"] = field("left", unit, 0.0)
            out["right"] = field("right", unit, 0.0)
        elif mtype == "arm":
            out["hold_ms"] = field("hold_ms", hold_conv, 0)
            out["rc_in_hand"] = field("rc_in_hand", bool_conv, False)
        elif mtype == "speed":
            out["level"] = field("level", level_conv, "")
    except ValueError:
        return None
    return out


class _LinkStats:
    """Per-link counters for one phone. Diagnosis only."""

    def __init__(self) -> None:
        self.open_conns = 0
        self.frames = 0          # messages that arrived on this link
        self.won = 0             # accepted (this link delivered it first)
        self.late = 0            # dropped: a newer message had already won
        self.too_old = 0         # not executed: age bound over STALE_FRAME_S
        self.malformed = 0       # dropped at the edge: a field of the wrong type
        self.max_age_s = 0.0     # oldest frame executed
        self.last_arrival: Optional[float] = None
        self.max_gap_s = 0.0     # longest gap between two arrivals
        self.gaps_over_500 = 0
        # the same, since the last journal summary
        self.w_frames = self.w_won = self.w_late = self.w_gaps_over_500 = 0
        self.w_too_old = self.w_malformed = 0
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
        self.w_too_old = self.w_malformed = 0
        self.w_max_gap_s = self.w_max_age_s = 0.0


class _Phone:
    def __init__(self, pid: str, now: float) -> None:
        self.pid = pid
        self.client_id = phone_client_id(pid)
        self.last_seq = -1
        self.last_seq_t = now
        # status counter -> robot time it was built (round-trip age bound)
        self.status_sent: "OrderedDict[int, float]" = OrderedDict()
        self.next_sc = secrets.randbelow(STATUS_COUNTER_MOD)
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
        if link not in LINKS or not valid_pid(pid):
            return "bad"
        with self._lock:
            now = self._now() if now is None else now
            ph = self._phone(pid, now)
            ph.last_seen = now
            st = ph.links[link]
            st.arrive(now)
            f = normalize_frame(msg)
            if f is None:
                st.malformed += 1
                st.w_malformed += 1
                self._maybe_summary(ph, now)
                return "malformed"
            mtype = f["type"]
            seq = f["seq"]
            if link == LINK_BLE:
                age = self._relay_bound(msg, now)
            else:
                age = self._age_bound(ph, f["sc"], f["sh"], now)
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
            if age is None or age > STALE_FRAME_S:
                # It wins the sequence (so nothing older can follow) but is
                # not executed. An old neutral still stops the robot.
                ph.last_seq = seq
                ph.last_seq_t = now
                st.too_old += 1
                st.w_too_old += 1
                result = "too_old"
                if mtype == "drive" and f["left"] == 0.0 and f["right"] == 0.0:
                    result = self._session.drive(
                        left_f=0.0, right_f=0.0, seq=seq, client_ts=f["t"],
                        client_id=cid, stale=True)
                self._maybe_summary(ph, now)
                return result
            self._win(ph, st, link, seq, now, age)
            result = self._dispatch(cid, link, mtype, f, seq)
            self._maybe_summary(ph, now)
            return result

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

    # -- round-trip age bound ---------------------------------------------

    def stamp_status(self, pid: Optional[str], now: Optional[float] = None) -> Optional[int]:
        """Number the next status for ``pid`` and remember when it was built.

        Call it right before the status is sent. Built-before-sent makes the
        recorded time early, so the bound errs long (the safe side).
        """
        if not valid_pid(pid):
            return None
        with self._lock:
            now = self._now() if now is None else now
            ph = self._phone(pid, now)
            sc = ph.next_sc
            ph.next_sc = (sc + 1) % STATUS_COUNTER_MOD
            ph.status_sent.pop(sc, None)
            ph.status_sent[sc] = now
            while len(ph.status_sent) > STATUS_RING:
                ph.status_sent.popitem(last=False)
            return sc

    @staticmethod
    def _age_bound(ph: "_Phone", sc: Optional[int], sh: Optional[float],
                   now: float) -> Optional[float]:
        """Upper bound of a frame's age in s, or None when it cannot be bounded."""
        if sc is None:
            return None
        return _ble.round_trip_bound(ph.status_sent.get(sc), sh, now)

    @staticmethod
    def _relay_bound(msg: dict, now: float) -> Optional[float]:
        """BLE: the relay's bound ``ab`` at its time ``at``, plus the transit
        from the relay to here. Missing or implausible: None (OLD)."""
        ab, at = _as_t(msg.get("ab")), _as_t(msg.get("at"))
        if ab is None or at is None or ab < 0:
            return None
        transit = now - at
        if transit < -RELAY_CLOCK_AHEAD_TOL_S:
            return None
        return ab + max(0.0, transit)

    def _dispatch(self, cid: str, link: str, mtype, f: dict, seq: int) -> str:
        s = self._session
        t = f["t"]
        if mtype == "drive":
            return s.drive(left_f=f["left"], right_f=f["right"],
                           seq=seq, client_ts=t, client_id=cid)
        if mtype == "hb":
            s.heartbeat(client_ts=t, client_id=cid)
            return "hb"
        if mtype == "arm":
            ok, reason = s.arm(rc_in_hand=f["rc_in_hand"],
                               hold_ms=f["hold_ms"], client_id=cid)
            return reason
        if mtype == "clear_estop":
            ok, reason = s.clear_estop(source=link)
            return reason
        if mtype == "speed":
            s.set_speed(f["level"])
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
                    "malformed": st.malformed if st else 0,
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
                         "%d malformed, oldest run %.0f ms, max gap %.0f ms, "
                         "%d gaps over 500 ms" % (
                             lk, "open" if st.open_conns else "closed",
                             st.w_frames, st.w_won, st.w_late, st.w_too_old,
                             st.w_malformed,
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

    Gate, serial (``LINK_BT``, 2026-12-19): ``bonded`` is the root relay's
    word that the peer is a phone BlueZ has bonded, over an encrypted link
    (``bt_pairing.PairingWindow.check_peer``). Without it the link is
    refused (``not_paired``). With it no key is asked, whatever the drive
    token is. Gate, BLE: the drive token; with none configured (auth off)
    the BLE link is refused outright.
    """

    def __init__(self, hub: PhoneLinkHub, token: str, conn_id: str, *,
                 peer_addr: str = "?", now_fn: Callable[[], float] = time.monotonic,
                 nonce_fn: Callable[[], str] = lambda: secrets.token_hex(16),
                 link: str = LINK_BT, relay_mono=None, bonded: bool = False) -> None:
        if link not in RELAY_LINKS:
            raise ValueError("bad relay link")
        self.link = link
        self._hub = hub
        self._token = token or ""
        self.conn_id = conn_id
        self.peer_addr = peer_addr
        self._now = now_fn
        self._nonce = nonce_fn()
        self._started = now_fn()
        self.pid: Optional[str] = None
        self._pn: Optional[str] = None   # BLE phone nonce (hex)
        self._relay_mono = relay_mono    # BLE relay's time.monotonic() at its open line
        self._bonded = bonded is True    # serial: the root relay checked the bond
        self.closed = False

    @property
    def authed(self) -> bool:
        return self.pid is not None

    def start(self) -> List[str]:
        if self.link == LINK_BT:
            if not self._bonded:
                logger.warning("phone bt link refused from %s: the relay did not confirm "
                               "a paired (bonded) phone", self.peer_addr)
                self.closed = True
                return [json.dumps({"type": "error", "error": "not_paired"})]
            # v 2: no key; the phone answers with its phone id only.
            return [json.dumps({"type": "hello", "nonce": self._nonce, "v": 2,
                                "paired": True})]
        if not self._token:
            logger.warning("phone %s link refused from %s: the drive token is off",
                           self.link, self.peer_addr)
            self.closed = True
            return [json.dumps({"type": "error", "error": "bt_needs_token"})]
        if self.link == LINK_BLE:
            # The BLE relay's age bounds use its monotonic clock: it must be
            # this host's clock (see RELAY_CLOCK_AHEAD_TOL_S).
            rm = _as_t(self._relay_mono)
            d = None if rm is None else self._now() - rm
            if d is None or d < -RELAY_CLOCK_AHEAD_TOL_S or d > RELAY_CLOCK_BEHIND_MAX_S:
                logger.error("phone ble link from %s refused: relay clock %s does not "
                             "match this host's monotonic clock (difference %s s)",
                             self.peer_addr, self._relay_mono,
                             "?" if d is None else "%.3f" % d)
                self.closed = True
                return [json.dumps({"type": "error", "error": "busy"})]
        return [json.dumps({"type": "hello", "nonce": self._nonce, "v": 1})]

    def expired(self) -> bool:
        if self.authed or self.closed:
            return False
        if self._now() - self._started > BT_AUTH_TIMEOUT_S:
            logger.warning("phone %s link from %s: no valid auth in %.0f s, closed",
                           self.link, self.peer_addr, BT_AUTH_TIMEOUT_S)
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
                # BLE (version 2, round-3 review): the phone contributes its
                # own nonce, so the answer and the session key depend on both.
                pn = msg.get("pn")
                if self.link == LINK_BLE and self._pn is None and isinstance(pn, str) \
                        and _NONCE_RE.match(pn):
                    self._pn = pn.lower()
                return []
            if mtype != "auth":
                return []   # nothing counts before the handshake
            pid = msg.get("pid")
            mac = msg.get("mac")
            if self.link == LINK_BT:
                # The bond is the gate (checked by the relay before this
                # connection existed); any ``mac`` an old page sends is ignored.
                good = self._bonded and valid_pid(pid)
            else:
                expect = (_ble.ble_auth_mac(self._token, self._nonce, self._pn, pid)
                          if self._pn is not None and valid_pid(pid) else None)
                # Shape first: compare_digest raises on a non-ASCII str.
                good = (expect is not None and isinstance(mac, str) and bool(_MAC_RE.match(mac))
                        and hmac.compare_digest(mac.lower(), expect))
            if good:
                self.pid = pid
                self._hub.open_link(pid, self.link, self.conn_id,
                                    detail="from " + self.peer_addr)
                ok = {"type": "auth_ok", "pid": pid}
                if self.link == LINK_BLE:
                    # The per-session frame key, for the BLE relay only (a
                    # root process on this machine); it never goes on air.
                    ok["key"] = _ble.session_key(self._token, self._nonce,
                                                 self._pn, pid).hex()
                return [json.dumps(ok)]
            logger.warning("phone %s link from %s: bad auth, closed",
                           self.link, self.peer_addr)
            self.closed = True
            return [json.dumps({"type": "error", "error": "unauthorized"})]
        if msg.get("pid") != self.pid and mtype != "estop":
            return []   # one connection carries one phone; a stop is never refused
        self._hub.handle(self.pid, self.link, msg)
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
    ``status_fn(pid, link)`` builds the status; for ``"ble"`` it needs no
    status counter (the BLE relay stamps its own when the phone reads).
    The open line's ``"bonded": true`` (serial only) counts only from a
    relay running as a uid in ``bond_uids`` (root: wall-e-spp).
    """

    def __init__(self, hub: PhoneLinkHub, token: str,
                 status_fn: Callable[[str, str], dict], *,
                 addr: str = BT_LINK_ADDR, bond_uids: Tuple[int, ...] = (0,)) -> None:
        self._hub = hub
        self._token = token or ""
        self._status_fn = status_fn
        self._addr = addr
        self._bond_uids = tuple(bond_uids)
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
        logger.info("phone bt link listener started (relays from wall-e-spp "
                    "and wall-e-ble)")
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
                if self._active >= BT_LISTENER_MAX_CONNS:
                    logger.warning("phone bt link: %d relay connections open, "
                                   "refusing another", self._active)
                    conn.close()
                    continue
                self._active += 1
            self._n += 1
            threading.Thread(target=self._serve_counted,
                             args=(conn, "relay%d" % self._n, uid),
                             name="PhoneBtConn", daemon=True).start()

    def _serve_counted(self, conn: socket.socket, conn_id: str,
                       peer_uid: Optional[int] = None) -> None:
        try:
            self._serve(conn, conn_id, peer_uid=peer_uid)
        finally:
            with self._active_lock:
                self._active -= 1

    def _serve(self, conn: socket.socket, conn_id: str,
               peer_uid: Optional[int] = None) -> None:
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
            # First line from the relay names the peer and, since the BLE
            # relay (2026-12-17), the link: "bt" (SPP, the default) or "ble".
            peer = "?"
            link_name = LINK_BT
            relay_mono = None
            bonded = False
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
                    if ev.get("link") in RELAY_LINKS:
                        link_name = ev["link"]
                    relay_mono = ev.get("mono")
                    bonded = ev.get("bonded") is True
            except ValueError:
                pass
            if bonded and (link_name != LINK_BT or peer_uid is None
                           or peer_uid not in self._bond_uids):
                logger.warning("phone %s link from %s: a bonded claim from uid %s ignored",
                               link_name, peer, peer_uid)
                bonded = False
            link = BtLinkConnection(self._hub, self._token, conn_id, peer_addr=peer,
                                    link=link_name, relay_mono=relay_mono, bonded=bonded)
            if not send_lines(link.start()) or link.closed:
                return

            def close_link_now():
                link.closed = True
                try:
                    conn.shutdown(socket.SHUT_RDWR)   # wakes the reader below
                except OSError:
                    pass

            pump = StatusPump(lambda: link.authed,
                              lambda: self._status_fn(link.pid, link.link),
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
                    logger.warning("phone %s link from %s: nothing for %.0f s, closed",
                                   link.link, peer, BT_IDLE_CLOSE_S)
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
