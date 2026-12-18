"""Binary packets of the Drive page's BLE link, version 2 (2026-12-17).

Design, threat model and byte tables: ``docs/phone_bluetooth_link_design.md``
section 6. The page's JavaScript twin is in the PURE block of
``pi_app/web/teleop.py``; ``test_ble_link.py`` runs both against each other.

Every packet fits 20 bytes (ATT MTU 23), little endian.

Version 2 (round-3 review): no notifications. BlueZ 5.66 sends a
notification to EVERY subscribed central (``send_notification_to_devices``
in ``src/gatt-database.c``, also on the AcquireNotify path), so a HELLO or a
status meant for the phone reached an attacker. The phone READS the TX
characteristic instead; BlueZ passes the reading central (``device``) to
``ReadValue``, so each central reads only its own mailbox.

Phone to robot (RX, written):

* LINK, with response: ``0x10, version 2, phone nonce (16)``            18
* AUTH, with response, 3 parts: ``0x11, part, <= 18 bytes`` of
  pid (8) + HMAC-SHA256(token, "walle-ble-v2|auth|Nr|Np|pid") (32)
* command frame, without response::

    0      kind   1 hb, 2 drive, 3 arm, 4 disarm, 5 estop, 6 clear_estop, 7 speed
    1      flags  bit0 rc_in_hand (arm), bit1 sc/sh present
    2-5    seq    uint32
    6-7    sc     uint16, newest status counter the phone holds
    8      sh     uint8, how long it has held it, 4 ms steps (255 = saturated)
    9-10   a      int16: drive left x 10000 | arm hold_ms (uint16) | speed index
    11-12  b      int16: drive right x 10000
    13-18  mac    HMAC-SHA256(K, "F" + bytes 0-12), first 6 bytes      = 19

  K = HMAC-SHA256(token, "walle-ble-v2|key|Nr|Np|pid"), 32 bytes, per
  session (both nonces fresh). The phone time ``t`` is not carried (it is
  diagnosis only).

Robot to phone (TX, read; the reading central's own mailbox):

* empty                                  nothing for this central yet
* HELLO   ``0x81, robot nonce (16)``                                    17
* ERROR   ``0x83, code``                                                 2
* AUTH_OK ``0x82, HMAC(K, "A" + 0x82)[:6]``                              7
* STATUS  ``0x84, flags, rc+speed, tripped, hb_age u16, battery cV u16,
  sc u16, rx_seq u16, HMAC(K, "S" + bytes 0-11)[:6]``                   18
"""

from __future__ import annotations

import hashlib
import hmac
import math
import struct
from typing import Dict, List, Optional

# 128-bit UUIDs of the WALL-E phone link service (random, 2026-12-17).
SERVICE_UUID = "5a1e0001-77a1-4c3e-9d1f-6b2f0e7a1c55"
RX_UUID = "5a1e0002-77a1-4c3e-9d1f-6b2f0e7a1c55"   # phone writes
TX_UUID = "5a1e0003-77a1-4c3e-9d1f-6b2f0e7a1c55"   # phone reads its mailbox

MAX_PACKET = 20          # ATT_MTU 23 - 3
PROTO_VERSION = 2
LABEL = "walle-ble-v2"

KINDS = {1: "hb", 2: "drive", 3: "arm", 4: "disarm", 5: "estop",
         6: "clear_estop", 7: "speed"}
KIND_CODE = {v: k for k, v in KINDS.items()}
K_LINK = 0x10
K_AUTH = 0x11
N_HELLO = 0x81
N_AUTH_OK = 0x82
N_ERROR = 0x83
N_STATUS = 0x84

FLAG_RC_IN_HAND = 0x01
FLAG_SC = 0x02

SPEED_LEVELS = ("slow", "normal", "fast")   # teleop.DEFAULT_SPEED_CAPS
TRIPPED = ("", "estop", "deadman", "link_hold", "driver_left", "rc_override", "user")
ERRORS = {"unauthorized": 1, "bt_needs_token": 2, "busy": 3}
ERROR_NAMES = {v: k for k, v in ERRORS.items()}

MAC_LEN = 6
NONCE_LEN = 16
HOLD_STEP_MS = 4
HOLD_SATURATED = 255
_BODY = struct.Struct("<BBIHBhh")          # 13 bytes
FRAME_LEN = _BODY.size + MAC_LEN           # 19
_STATUS = struct.Struct("<BBBBHHHH")        # 12 bytes
STATUS_LEN = _STATUS.size + MAC_LEN        # 18
AUTH_BLOB = 40                             # pid 8 bytes + HMAC 32 bytes
AUTH_CHUNK = MAX_PACKET - 2


class FrameError(ValueError):
    pass


# -- round-trip age bound (shared by the hub and the BLE relay) -----------------

STATUS_COUNTER_MOD = 1 << 16
STATUS_HOLD_MAX_MS = 1000   # a hold over this is OLD (BLE: 255 x 4 ms saturates)
BOUND_NEG_TOL_S = 0.01      # a bound below -10 ms is implausible: OLD


def round_trip_bound(sent: Optional[float], sh_ms, now: float) -> Optional[float]:
    """Upper bound of a frame's age in s, or None (OLD).

    ``sent``: when the status whose counter the frame echoes left the robot
    (None: a counter never sent or no longer remembered). ``sh_ms``: how long
    the phone held that counter before it built the frame. The phone built
    the frame at least ``sh_ms`` after ``sent``, so age <= now - sent - sh.
    OLD: no counter, no hold, a hold that is not a finite number, negative or
    over STATUS_HOLD_MAX_MS, or a bound below -BOUND_NEG_TOL_S (a hold longer
    than the time since the status left).
    """
    if sent is None or sh_ms is None or isinstance(sh_ms, bool):
        return None
    if not isinstance(sh_ms, (int, float)) or not math.isfinite(sh_ms):
        return None
    if sh_ms < 0 or sh_ms > STATUS_HOLD_MAX_MS:
        return None
    bound = now - sent - sh_ms / 1000.0
    if bound < -BOUND_NEG_TOL_S:
        return None
    return max(0.0, bound)


# -- keys and MACs -------------------------------------------------------------

def ble_auth_mac(token: str, nr_hex: str, np_hex: str, pid: str) -> str:
    """The phone's handshake answer (hex). Same formula in the page."""
    msg = "%s|auth|%s|%s|%s" % (LABEL, nr_hex, np_hex, pid)
    return hmac.new(token.encode("utf-8"), msg.encode("utf-8"), hashlib.sha256).hexdigest()


def session_key(token: str, nr_hex: str, np_hex: str, pid: str) -> bytes:
    """Per-session MAC key K from the token and BOTH nonces."""
    msg = "%s|key|%s|%s|%s" % (LABEL, nr_hex, np_hex, pid)
    return hmac.new(token.encode("utf-8"), msg.encode("utf-8"), hashlib.sha256).digest()


def mac6(key: bytes, prefix: bytes, body: bytes) -> bytes:
    return hmac.new(key, prefix + body, hashlib.sha256).digest()[:MAC_LEN]


def _check(key: bytes, prefix: bytes, body: bytes, tag: bytes) -> bool:
    return hmac.compare_digest(mac6(key, prefix, body), tag)


# -- phone packets ----------------------------------------------------------------

def _unit_i16(v) -> int:
    v = float(v)
    if not math.isfinite(v):
        raise FrameError("not finite")
    return int(round(max(-1.0, min(1.0, v)) * 10000))


def encode_frame(msg: dict, key: bytes) -> bytes:
    """Python twin of the page's frame encoder (tests, tools)."""
    kind = KIND_CODE[msg["type"]]
    flags = 0
    a = b = 0
    if msg.get("rc_in_hand"):
        flags |= FLAG_RC_IN_HAND
    sc, sh = msg.get("sc"), msg.get("sh")
    if sc is not None and sh is not None:
        flags |= FLAG_SC
        sh_b = min(HOLD_SATURATED, int(max(0, sh)) // HOLD_STEP_MS)
    else:
        sc, sh_b = 0, 0
    if msg["type"] == "drive":
        a, b = _unit_i16(msg.get("left", 0.0)), _unit_i16(msg.get("right", 0.0))
    elif msg["type"] == "arm":
        a = struct.unpack("<h", struct.pack("<H", min(0xFFFF, int(msg.get("hold_ms", 0)))))[0]
    elif msg["type"] == "speed":
        lvl = msg.get("level")
        a = SPEED_LEVELS.index(lvl) if lvl in SPEED_LEVELS else -1
    body = _BODY.pack(kind, flags, int(msg["seq"]) & 0xFFFFFFFF, int(sc) & 0xFFFF, sh_b, a, b)
    return body + mac6(key, b"F", body)


def decode_frame(data: bytes, key: bytes) -> dict:
    """Verify (constant time) and decode one command frame.

    Returns the JSON message the hub takes (no ``pid``, no ``t``). Raises
    FrameError("mac") for a bad MAC, FrameError for a bad length or kind.
    """
    if len(data) != FRAME_LEN:
        raise FrameError("length %d" % len(data))
    body, tag = data[:_BODY.size], data[_BODY.size:]
    if not _check(key, b"F", body, tag):
        raise FrameError("mac")
    kind, flags, seq, sc, sh_b, a, b = _BODY.unpack(body)
    mtype = KINDS.get(kind)
    if mtype is None:
        raise FrameError("kind %d" % kind)
    msg = {"type": mtype, "seq": seq}
    if flags & FLAG_SC:
        msg["sc"] = sc
        # 255 means "held 1020 ms or more": over STATUS_HOLD_MAX_MS, so OLD.
        msg["sh"] = 10 ** 6 if sh_b >= HOLD_SATURATED else sh_b * HOLD_STEP_MS
    if mtype == "drive":
        msg["left"] = a / 10000.0
        msg["right"] = b / 10000.0
    elif mtype == "arm":
        msg["hold_ms"] = a & 0xFFFF
        msg["rc_in_hand"] = bool(flags & FLAG_RC_IN_HAND)
    elif mtype == "speed":
        msg["level"] = SPEED_LEVELS[a] if 0 <= a < len(SPEED_LEVELS) else ""
    return msg


def encode_link(np: bytes) -> bytes:
    if len(np) != NONCE_LEN:
        raise FrameError("phone nonce")
    return bytes([K_LINK, PROTO_VERSION]) + np


def parse_link(data: bytes) -> str:
    """Phone nonce (hex) of a LINK packet, or FrameError."""
    if len(data) != 2 + NONCE_LEN or data[0] != K_LINK or data[1] != PROTO_VERSION:
        raise FrameError("link")
    return data[2:].hex()


def auth_parts(pid_hex: str, mac_hex: str) -> List[bytes]:
    blob = bytes.fromhex(pid_hex) + bytes.fromhex(mac_hex)
    if len(blob) != AUTH_BLOB:
        raise FrameError("auth blob %d" % len(blob))
    return [bytes([K_AUTH, i]) + blob[o:o + AUTH_CHUNK]
            for i, o in enumerate(range(0, AUTH_BLOB, AUTH_CHUNK))]


class AuthAssembler:
    """Collect the AUTH parts in order; ``feed`` returns (pid, mac) when done."""

    def __init__(self) -> None:
        self._buf = b""
        self._next = 0

    def feed(self, data: bytes) -> Optional[tuple]:
        if len(data) < 3 or data[0] != K_AUTH or data[1] != self._next:
            self._buf, self._next = b"", 0   # out of order: start over
            if len(data) >= 3 and data[0] == K_AUTH and data[1] == 0:
                return self.feed(data)
            return None
        self._buf += data[2:]
        self._next += 1
        if len(self._buf) > AUTH_BLOB:
            self._buf, self._next = b"", 0
            return None
        if len(self._buf) == AUTH_BLOB:
            pid, mac = self._buf[:8].hex(), self._buf[8:].hex()
            self._buf, self._next = b"", 0
            return pid, mac
        return None


# -- robot mailbox packets ------------------------------------------------------

def encode_hello(nonce_hex: str) -> bytes:
    nonce = bytes.fromhex(nonce_hex)
    if len(nonce) != NONCE_LEN:
        raise FrameError("nonce")
    return bytes([N_HELLO]) + nonce


def encode_auth_ok(key: bytes) -> bytes:
    return bytes([N_AUTH_OK]) + mac6(key, b"A", bytes([N_AUTH_OK]))


def encode_error(error: str) -> bytes:
    return bytes([N_ERROR, ERRORS.get(error, 0)])


def _u16(v, none=0xFFFF):
    if v is None or isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return none
    return max(0, min(none - 1, int(v)))


def encode_status(st: dict, key: bytes, rx_seq: int) -> bytes:
    """The fields the page acts on, with the session MAC."""
    flags = 0
    for bit, k in ((0, "armed"), (1, "estop_latched"), (2, "estop_clear_gated"),
                   (3, "link_hold"), (4, "has_driver"), (5, "is_driver")):
        if st.get(k):
            flags |= 1 << bit
    rc = st.get("rc_state")
    rcb = 0
    if isinstance(rc, (list, tuple)) and len(rc) >= 2:
        flags |= 1 << 6
        rcb = (1 if rc[0] else 0) | (2 if rc[1] else 0)
    lvl = st.get("speed_level")
    rcb |= (SPEED_LEVELS.index(lvl) if lvl in SPEED_LEVELS else 15) << 4
    sc = st.get("sc")
    if isinstance(sc, int) and not isinstance(sc, bool) and 0 <= sc <= 0xFFFF:
        flags |= 1 << 7
    else:
        sc = 0
    tr = st.get("tripped_reason") or ""
    tripped = TRIPPED.index(tr) if tr in TRIPPED else 255
    bv = st.get("battery_v")
    batt = _u16(None if not isinstance(bv, (int, float)) or isinstance(bv, bool)
                else round(bv * 100))
    body = _STATUS.pack(N_STATUS, flags, rcb, tripped, _u16(st.get("heartbeat_age_ms")),
                        batt, sc, int(rx_seq) & 0xFFFF)
    return body + mac6(key, b"S", body)


def decode_read(data: bytes, key: Optional[bytes] = None) -> Dict:
    """Python twin of the page's mailbox parser (tests). With ``key`` the
    AUTH_OK and STATUS MACs are checked (``mac_ok``)."""
    if not data:
        return {"type": "empty"}
    k = data[0]
    if k == N_HELLO and len(data) == 1 + NONCE_LEN:
        return {"type": "hello", "nonce": data[1:].hex()}
    if k == N_ERROR and len(data) == 2:
        return {"type": "error", "error": ERROR_NAMES.get(data[1], "error")}
    if k == N_AUTH_OK and len(data) == 1 + MAC_LEN:
        out = {"type": "auth_ok"}
        if key is not None:
            out["mac_ok"] = _check(key, b"A", data[:1], data[1:])
        return out
    if k == N_STATUS and len(data) == STATUS_LEN:
        body = data[:_STATUS.size]
        (_, flags, rcb, tripped, hb, batt, sc, rx) = _STATUS.unpack(body)
        sp = rcb >> 4
        out = {
            "type": "status", "compact": True,
            "armed": bool(flags & 1), "estop_latched": bool(flags & 2),
            "estop_clear_gated": bool(flags & 4), "link_hold": bool(flags & 8),
            "has_driver": bool(flags & 16), "is_driver": bool(flags & 32),
            "rc_state": [bool(rcb & 1), bool(rcb & 2)] if flags & 64 else None,
            "speed_level": SPEED_LEVELS[sp] if sp < len(SPEED_LEVELS) else None,
            "tripped_reason": (TRIPPED[tripped] or None) if tripped < len(TRIPPED) else "other",
            "heartbeat_age_ms": None if hb == 0xFFFF else hb,
            "battery_v": None if batt == 0xFFFF else batt / 100.0,
            "sc": sc if flags & 128 else None,
            "rx_seq": rx,
        }
        if key is not None:
            out["mac_ok"] = _check(key, b"S", body, data[_STATUS.size:])
        return out
    raise FrameError("read kind %d length %d" % (k, len(data)))
