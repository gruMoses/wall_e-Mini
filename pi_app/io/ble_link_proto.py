"""Binary frames of the Drive page's BLE link (2026-12-17).

Design and the byte tables: ``docs/phone_bluetooth_link_design.md`` section 6.
The page's JavaScript twin lives in the PURE block of ``pi_app/web/teleop.py``
(``bleEncodeFrame``, ``bleDecodeNotify``); ``test_ble_link.py`` runs both
against each other under node.

Every packet fits 20 bytes, so it works at the smallest ATT MTU (23) with no
MTU exchange. Little endian throughout.

Phone to robot, written to the RX characteristic:

* a command frame (17 bytes, write WITHOUT response)::

    0      kind   1 hb, 2 drive, 3 arm, 4 disarm, 5 estop, 6 clear_estop, 7 speed
    1      flags  bit0 rc_in_hand (arm), bit1 sc/sh present
    2-5    seq    uint32
    6-9    t      uint32, phone monotonic ms (performance.now(), floored)
    10-11  sc     uint16, newest status counter the phone holds
    12     sh     uint8, how long it has held it, 4 ms steps (255 = saturated)
    13-14  a      int16: drive left x 10000 | arm hold_ms (uint16) | speed index
    15-16  b      int16: drive right x 10000

* the handshake (write WITH response, see the design doc for why)::

    LINK   0x10, version 1, tag uint16       (4 bytes)
    AUTH   0x11, part 0..2, up to 18 bytes of pid(8) + mac(32)

Robot to phone, notifications on the TX characteristic, each with the tag
the phone chose in LINK (notifications go to every subscribed central)::

    HELLO   0x81, tag, nonce (16 bytes)                         19 bytes
    AUTH_OK 0x82, tag                                            3 bytes
    ERROR   0x83, tag, code                                      4 bytes
    STATUS  0x84, tag, flags, rc+speed, tripped, hb_age u16,
            echo_ts u32, battery cV u16, deadman ms u16,
            speed cap %, sc u16                                 19 bytes
"""

from __future__ import annotations

import math
import struct
from typing import Dict, List, Optional

# 128-bit UUIDs of the WALL-E phone link service (random, 2026-12-17).
SERVICE_UUID = "5a1e0001-77a1-4c3e-9d1f-6b2f0e7a1c55"
RX_UUID = "5a1e0002-77a1-4c3e-9d1f-6b2f0e7a1c55"   # phone writes
TX_UUID = "5a1e0003-77a1-4c3e-9d1f-6b2f0e7a1c55"   # robot notifies

MAX_PACKET = 20          # ATT_MTU 23 - 3
PROTO_VERSION = 1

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

HOLD_STEP_MS = 4
HOLD_SATURATED = 255
_FRAME = struct.Struct("<BBIIHBhh")      # 17 bytes
_STATUS = struct.Struct("<BHBBBHIHHBH")   # 19 bytes
AUTH_BLOB = 40                           # pid 8 bytes + HMAC 32 bytes
AUTH_CHUNK = MAX_PACKET - 2


class FrameError(ValueError):
    pass


def _u16(v, none=0xFFFF):
    if v is None or isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return none
    return max(0, min(none - 1, int(v)))


def _unit_i16(v) -> int:
    v = float(v)
    if not math.isfinite(v):
        raise FrameError("not finite")
    return int(round(max(-1.0, min(1.0, v)) * 10000))


# -- phone frames ------------------------------------------------------------

def encode_frame(msg: dict) -> bytes:
    """Python twin of the page's bleEncodeFrame (tests, tools)."""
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
    t = int(math.floor(msg.get("t", 0.0))) & 0xFFFFFFFF
    return _FRAME.pack(kind, flags, int(msg["seq"]) & 0xFFFFFFFF, t, int(sc) & 0xFFFF,
                       sh_b, a, b)


def decode_frame(data: bytes) -> dict:
    """One command frame to the JSON message the hub takes (no ``pid``).

    Raises FrameError for a packet of the wrong length or kind. The hub's
    ``normalize_frame`` still checks every field afterwards.
    """
    if len(data) != _FRAME.size:
        raise FrameError("length %d" % len(data))
    kind, flags, seq, t, sc, sh_b, a, b = _FRAME.unpack(data)
    mtype = KINDS.get(kind)
    if mtype is None:
        raise FrameError("kind %d" % kind)
    msg = {"type": mtype, "seq": seq, "t": float(t)}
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


def encode_link(tag: int) -> bytes:
    return struct.pack("<BBH", K_LINK, PROTO_VERSION, tag & 0xFFFF)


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


# -- robot notifications -----------------------------------------------------

def encode_hello(tag: int, nonce_hex: str) -> bytes:
    nonce = bytes.fromhex(nonce_hex)
    if len(nonce) != 16:
        raise FrameError("nonce")
    return struct.pack("<BH", N_HELLO, tag & 0xFFFF) + nonce


def encode_auth_ok(tag: int) -> bytes:
    return struct.pack("<BH", N_AUTH_OK, tag & 0xFFFF)


def encode_error(tag: int, error: str) -> bytes:
    return struct.pack("<BHB", N_ERROR, tag & 0xFFFF, ERRORS.get(error, 0))


def encode_status(tag: int, st: dict) -> bytes:
    """Compress the wall-e status JSON to the fields the page acts on."""
    flags = 0
    for bit, key in ((0, "armed"), (1, "estop_latched"), (2, "estop_clear_gated"),
                     (3, "link_hold"), (4, "has_driver"), (5, "is_driver")):
        if st.get(key):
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
    echo = st.get("echo_ts")
    echo_u = 0xFFFFFFFF
    if isinstance(echo, (int, float)) and not isinstance(echo, bool) and math.isfinite(echo):
        echo_u = int(math.floor(echo)) & 0xFFFFFFFF
        if echo_u == 0xFFFFFFFF:
            echo_u = 0xFFFFFFFE
    bv = st.get("battery_v")
    batt = _u16(None if bv is None else round(bv * 100))
    cap = st.get("speed_cap")
    cap_b = 255 if not isinstance(cap, (int, float)) or isinstance(cap, bool) \
        else max(0, min(254, int(round(cap * 100))))
    return _STATUS.pack(N_STATUS, tag & 0xFFFF, flags, rcb, tripped,
                        _u16(st.get("heartbeat_age_ms")), echo_u, batt,
                        _u16(st.get("deadman_ms")), cap_b, sc)


def decode_notify(data: bytes) -> Dict:
    """Python twin of the page's bleDecodeNotify (tests)."""
    if not data:
        raise FrameError("empty")
    k = data[0]
    if k == N_HELLO and len(data) == 19:
        return {"type": "hello", "tag": struct.unpack_from("<H", data, 1)[0],
                "nonce": data[3:].hex()}
    if k == N_AUTH_OK and len(data) == 3:
        return {"type": "auth_ok", "tag": struct.unpack_from("<H", data, 1)[0]}
    if k == N_ERROR and len(data) == 4:
        _, tag, code = struct.unpack("<BHB", data)
        return {"type": "error", "tag": tag, "error": ERROR_NAMES.get(code, "error")}
    if k == N_STATUS and len(data) == _STATUS.size:
        (_, tag, flags, rcb, tripped, hb, echo, batt, dm, cap, sc) = _STATUS.unpack(data)
        sp = rcb >> 4
        return {
            "type": "status", "tag": tag, "compact": True,
            "armed": bool(flags & 1), "estop_latched": bool(flags & 2),
            "estop_clear_gated": bool(flags & 4), "link_hold": bool(flags & 8),
            "has_driver": bool(flags & 16), "is_driver": bool(flags & 32),
            "rc_state": [bool(rcb & 1), bool(rcb & 2)] if flags & 64 else None,
            "speed_level": SPEED_LEVELS[sp] if sp < len(SPEED_LEVELS) else None,
            "tripped_reason": (TRIPPED[tripped] or None) if tripped < len(TRIPPED) else "other",
            "heartbeat_age_ms": None if hb == 0xFFFF else hb,
            "echo_ts": None if echo == 0xFFFFFFFF else echo,
            "battery_v": None if batt == 0xFFFF else batt / 100.0,
            "deadman_ms": None if dm == 0xFFFF else dm,
            "speed_cap": None if cap == 255 else cap / 100.0,
            "sc": sc if flags & 128 else None,
        }
    raise FrameError("notify kind %d length %d" % (k, len(data)))
