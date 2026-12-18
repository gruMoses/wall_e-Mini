#!/usr/bin/env python3
"""Decode a saved OAK USB capture: XLink event headers and USB errors.

Usage:
  python3 decode.py /home/pi/oak_usb_captures/20261218_031200/        # folder
  python3 decode.py ring_00.pcap.gz ring_01.pcap.gz --at "2026-12-18 03:12:00" --span 5

Input: pcap files (plain or .gz) from tcpdump on usbmon, link type 220
(usbmon, 64-byte header) or 189 (48-byte header).

What it prints:
- USB errors: completions with a non-zero URB status, and submit errors.
- XLink event headers on bulk endpoint 1 (OUT 0x01 host->device, IN 0x81
  device->host), around --at (default: the first anomaly), both directions:
  time, direction, type, id, stream id, stream name, size, flags.
- Anomalies: a response with no request in the capture, a second response to
  one request ("duplicate"), and requests with no response by the end.
  For a response with no request it lists the pending requests of the same
  type and stream with their ids, to tell a wrong id from a lost request.

XLink layout (XLink f001d710, depthai 3.6.1; XLinkPrivateDefines.h,
xLinkEventHeader_t, 84 bytes, little endian): id i32, type i32,
streamName char[52], tnsec u32, tsecLsb u32, tsecMsb u32, streamId u32,
size u32, flags u32. The dispatcher sends a header as one bulk transfer of
exactly 84 bytes (XLinkDispatcherImpl.c, dispatcherEventSend /
dispatcherEventReceive); a WRITE_REQ header is followed by `size` bytes of data
in separate transfers, which this decoder skips.

UNVERIFIED until a real capture exists: that libpcap on the Pi gives link
type 220 with this filter, that every header travels in its own 84-byte
transfer on this firmware, and the exact URB pattern of the boot phase.
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import gzip
import os
import struct
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

XLINK_HEADER_SIZE = 84
_HDR = struct.Struct("<ii52sIIIIII")
assert _HDR.size == XLINK_HEADER_SIZE

TYPES = {
    0: "WRITE_REQ", 1: "READ_REQ", 2: "READ_REL_REQ", 3: "CREATE_STREAM_REQ",
    4: "CLOSE_STREAM_REQ", 5: "PING_REQ", 6: "RESET_REQ",
    8: "WRITE_RESP", 9: "READ_RESP", 10: "READ_REL_RESP", 11: "CREATE_STREAM_RESP",
    12: "CLOSE_STREAM_RESP", 13: "PING_RESP", 14: "RESET_RESP",
    24: "READ_REL_SPEC_REQ", 25: "WRITE_FD_REQ", 27: "READ_REL_SPEC_RESP", 28: "WRITE_FD_RESP",
}
REQUESTS = {0, 1, 2, 3, 4, 5, 6, 24, 25}
DATA_FOLLOWS = {0, 25}  # WRITE_REQ / WRITE_FD_REQ carry `size` data bytes


def request_type_for(resp_type: int) -> Optional[int]:
    """The request type a response answers (dispatcherResponseServe)."""
    if 8 <= resp_type <= 14:
        return resp_type - 8
    if resp_type in (27, 28):
        return resp_type - 3
    return None


ERRNO = {0: "ok", -2: "ENOENT (unlinked)", -104: "ECONNRESET (unlinked)", -71: "EPROTO",
         -32: "EPIPE (stall)", -110: "ETIMEDOUT", -75: "EOVERFLOW (babble)",
         -108: "ESHUTDOWN", -19: "ENODEV", -84: "EILSEQ", -62: "ETIME", -121: "EREMOTEIO (short)",
         -115: "EINPROGRESS"}


@dataclass
class Urb:
    ts: float
    kind: str          # 'S', 'C' or 'E'
    urb_id: int
    xfer: int          # 3 = bulk
    ep: int            # with direction bit
    dev: int
    bus: int
    status: int
    length: int        # submit: requested; completion: actual
    data: bytes


@dataclass
class Event:
    ts: float
    direction: str     # "OUT" host->device, "IN" device->host
    type: int
    id: int
    stream_id: int
    stream_name: str
    size: int
    flags: int
    tsec: float
    dev: Tuple[int, int] = (0, 0)
    note: str = ""

    @property
    def type_name(self) -> str:
        return TYPES.get(self.type, f"type{self.type}")


# ---------------------------------------------------------------- pcap reader

def _open(path: str):
    return gzip.open(path, "rb") if path.endswith(".gz") else open(path, "rb")


def read_pcap(path: str) -> List[Urb]:
    with _open(path) as fh:
        g = fh.read(24)
        if len(g) < 24:
            return []
        magic = struct.unpack("<I", g[:4])[0]
        if magic in (0xA1B2C3D4, 0xA1B23C4D):
            e = "<"
        elif magic in (0xD4C3B2A1, 0x4D3CB2A1):
            e = ">"
            magic = struct.unpack(">I", g[:4])[0]
        else:
            raise ValueError(f"{path}: not a classic pcap file")
        nano = magic == 0xA1B23C4D
        linktype = struct.unpack(e + "I", g[20:24])[0] & 0x0FFFFFFF
        if linktype == 220:
            hlen = 64
        elif linktype == 189:
            hlen = 48
        else:
            raise ValueError(f"{path}: link type {linktype}, expected usbmon (189 or 220)")
        out = []
        while True:
            rh = fh.read(16)
            if len(rh) < 16:
                break
            sec, frac, incl, _orig = struct.unpack(e + "IIII", rh)
            pkt = fh.read(incl)
            if len(pkt) < incl or incl < hlen:
                break
            # usbmon header is in host byte order (little endian on the Pi).
            urb_id, kind, xfer, ep, dev, bus, _fs, fdata = struct.unpack_from("<QcBBBHcB", pkt, 0)
            status, length, len_cap = struct.unpack_from("<iII", pkt, 28)
            data = pkt[hlen:hlen + len_cap] if fdata == 0 else b""
            ts = sec + frac / (1e9 if nano else 1e6)
            out.append(Urb(ts, kind.decode("ascii", "replace"), urb_id, xfer, ep, dev, bus,
                           status, length, data))
        return out


def read_inputs(paths: List[str]) -> List[Urb]:
    files: List[str] = []
    for p in paths:
        if os.path.isdir(p):
            files += sorted(glob.glob(os.path.join(p, "*.pcap*")))
        else:
            files.append(p)
    urbs: List[Urb] = []
    for f in files:
        urbs += read_pcap(f)
    # Ring files overlap nowhere but may be listed out of order; sort by time,
    # keeping the capture order for equal stamps.
    urbs.sort(key=lambda u: u.ts)
    return urbs


# ---------------------------------------------------------------- decoding

def parse_header(data: bytes) -> Optional[Tuple[int, int, str, int, int, int, float]]:
    if len(data) < XLINK_HEADER_SIZE:
        return None
    ev_id, typ, name, tnsec, lsb, msb, sid, size, flags = _HDR.unpack_from(data, 0)
    if typ not in TYPES:
        return None
    raw = name.split(b"\0", 1)[0]
    try:
        sname = raw.decode("ascii")
    except UnicodeDecodeError:
        return None
    if any(c < " " or c > "~" for c in sname):
        return None
    tsec = (msb << 32 | lsb) + tnsec / 1e9
    return ev_id, typ, sname, sid, size, flags, tsec


def decode(urbs: List[Urb]):
    """Returns (events, usb_errors). Only bulk endpoint 1 is decoded."""
    events: List[Event] = []
    errors: List[Urb] = []
    # Data bytes still expected after a WRITE_REQ, per (bus, dev, direction).
    pending_data: Dict[Tuple[int, int, str], int] = {}
    for u in urbs:
        if u.kind == "E" or (u.kind == "C" and u.status not in (0, -115)):
            errors.append(u)
        if u.xfer != 3 or (u.ep & 0x7F) != 1:
            continue
        direction = "IN" if u.ep & 0x80 else "OUT"
        # Data is in the completion for IN and in the submission for OUT.
        if direction == "IN" and u.kind != "C":
            continue
        if direction == "OUT" and u.kind != "S":
            continue
        if u.kind == "C" and u.status != 0:
            continue
        key = (u.bus, u.dev, direction)
        left = pending_data.get(key, 0)
        if left > 0:
            pending_data[key] = max(0, left - u.length)
            continue
        if u.length != XLINK_HEADER_SIZE:
            continue
        h = parse_header(u.data)
        if h is None:
            continue
        ev_id, typ, sname, sid, size, flags, tsec = h
        events.append(Event(u.ts, direction, typ, ev_id, sid, sname, size, flags, tsec,
                            (u.bus, u.dev)))
        if typ in DATA_FOLLOWS and size > 0:
            pending_data[key] = size
    return events, errors


def match(events: List[Event], start: float, end: float, grace_s: float = 2.0):
    """Pair requests and responses. Returns a list of anomaly strings and
    marks event.note. A response travels the opposite way of its request and
    carries the request's id (XLinkDispatcherImpl.c: response->header.id =
    event->header.id)."""
    open_req: Dict[Tuple[str, int, int], Event] = {}
    answered: Dict[Tuple[str, int, int], Event] = {}
    anomalies: List[str] = []
    for ev in events:
        if ev.type in REQUESTS:
            if ev.type == 1:
                continue  # READ_REQ is served locally, never answered on the wire
            k = (ev.direction, ev.type, ev.id)
            if k in open_req or k in answered:
                ev.note = "request id REUSED (same id and type sent before)"
                anomalies.append(_fmt(ev) + "  <-- " + ev.note)
            open_req[k] = ev
            continue
        q = request_type_for(ev.type)
        if q is None:
            continue
        req_dir = "OUT" if ev.direction == "IN" else "IN"
        k = (req_dir, q, ev.id)
        if k in open_req:
            answered[k] = open_req.pop(k)
            continue
        if k in answered:
            ev.note = "DUPLICATE response (its request was already answered)"
        elif ev.ts - start < grace_s:
            continue  # its request may be before the capture
        else:
            same = [r for (d, t, _), r in open_req.items()
                    if d == req_dir and t == q and r.stream_id == ev.stream_id]
            ids = ", ".join(f"{r.id} ({ev.ts - r.ts:+.3f} s)" for r in same) or "none"
            ev.note = f"NO REQUEST in the capture; pending {TYPES[q]} on stream {ev.stream_id}: {ids}"
        anomalies.append(_fmt(ev) + "  <-- " + ev.note)
    for r in open_req.values():
        if end - r.ts > grace_s and r.type != 6:
            r.note = "request with NO response by the end of the capture"
            anomalies.append(_fmt(r) + "  <-- " + r.note)
    anomalies.sort()
    return anomalies


def _local(ts: float) -> str:
    return dt.datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S.%f")


def _fmt(ev: Event) -> str:
    arrow = "host->dev" if ev.direction == "OUT" else "dev->host"
    return (f"{_local(ev.ts)}  {arrow}  {ev.type_name:<18} id={ev.id:<10} "
            f"stream={ev.stream_id:<4} {ev.stream_name[:20]:<20} size={ev.size:<8} "
            f"flags=0x{ev.flags:x}")


def report(paths: List[str], at: Optional[str], span: float, out=sys.stdout) -> int:
    urbs = read_inputs(paths)
    if not urbs:
        print("no packets", file=out)
        return 1
    start, end = urbs[0].ts, urbs[-1].ts
    events, errors = decode(urbs)
    anomalies = match(events, start, end)
    print(f"capture {_local(start)} .. {_local(end)}  ({end - start:.1f} s, "
          f"{len(urbs)} URB records, {len(events)} XLink headers)", file=out)
    counts: Dict[str, int] = {}
    for ev in events:
        k = f"{ev.direction} {ev.type_name}"
        counts[k] = counts.get(k, 0) + 1
    print("headers: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())), file=out)
    print(f"\nUSB errors: {len(errors)}", file=out)
    for u in errors[:50]:
        print(f"  {_local(u.ts)} {u.kind} bus {u.bus} dev {u.dev} ep 0x{u.ep:02x} "
              f"status {u.status} {ERRNO.get(u.status, '')}", file=out)
    print(f"\nanomalies: {len(anomalies)}", file=out)
    for a in anomalies[:100]:
        print("  " + a, file=out)
    if at:
        t_at = dt.datetime.strptime(at, "%Y-%m-%d %H:%M:%S").timestamp()
    else:
        marked = [ev.ts for ev in events if ev.note]
        t_at = marked[0] if marked else None
    if t_at is not None:
        print(f"\nheaders within {span:.1f} s of {_local(t_at)}:", file=out)
        for ev in events:
            if abs(ev.ts - t_at) <= span:
                print("  " + _fmt(ev) + (f"  <-- {ev.note}" if ev.note else ""), file=out)
    return 0


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--at", help='local time "YYYY-MM-DD HH:MM:SS" to centre the listing on')
    ap.add_argument("--span", type=float, default=3.0, help="seconds either side (default 3)")
    a = ap.parse_args()
    sys.exit(report(a.paths, a.at, a.span))


if __name__ == "__main__":
    main()
