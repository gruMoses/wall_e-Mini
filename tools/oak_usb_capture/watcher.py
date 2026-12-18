#!/usr/bin/env python3
"""Save the OAK USB ring when the camera faults (run by capture.sh as root).

Follows the wall-e journal. On an XLink "no request for this response" line,
or a stall watchdog "restarting the OAK session" line, it:
  1. waits SAVE_DELAY_S (the ring then holds the fault and a few seconds after),
     copies the ring files written in the last RING_WINDOW_S to
     /home/pi/oak_usb_captures/<timestamp>/ (gzip),
  2. waits until 60 s after the trigger, adds the wall-e journal and the
     kernel log of +-60 s and the run log lines of the last 120 s,
  3. writes one journal line, and goes on following.
Triggers inside one event (the XLink line, then the stall line seconds later)
are kept as one event. At most MAX_EVENTS saved events and MAX_TOTAL_MB on
disk; past that it logs "not saved" and keeps the ring running.

It only reads the journal and log files and writes under OUT_DIR. It never
starts, stops or signals wall-e and never opens the camera.
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import gzip
import json
import os
import shutil
import subprocess
import sys
import time

OUT_DIR = "/home/pi/oak_usb_captures"
RUN_LOG_DIR = "/home/pi/wall_e-Mini/logs"
TRIGGERS = ("no request for this response", "restarting the OAK session")
SAVE_DELAY_S = 8.0       # after the trigger, before the ring is copied
RING_WINDOW_S = 180.0    # copy ring files written within this many s before the copy
CONTEXT_S = 60.0         # journal and kernel log: +- this
RUNLOG_BEFORE_S = 120.0  # run log: this many s before the trigger, up to +CONTEXT_S
RUNLOG_TAIL_BYTES = 32 * 1024 * 1024
MAX_EVENTS = 20
DEBOUNCE_S = 90.0        # triggers this close to the last one are the same fault
MAX_TOTAL_MB = 2000
OWNER = "pi"


def log(msg: str) -> None:
    print("oak-usb-capture: " + msg, flush=True)


def is_trigger(line: str) -> bool:
    return any(t in line for t in TRIGGERS)


def select_ring_files(paths, now: float, window_s: float = RING_WINDOW_S):
    """Ring files modified within window_s before now, oldest first."""
    out = []
    for p in paths:
        try:
            m = os.path.getmtime(p)
        except OSError:
            continue
        if m >= now - window_s:
            out.append((m, p))
    return [p for _, p in sorted(out)]


def dir_size_mb(path: str) -> float:
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total / 1e6


def may_save(out_dir: str, max_events: int = MAX_EVENTS, max_total_mb: float = MAX_TOTAL_MB):
    """(ok, reason). Caps on the number of saved events and the total size."""
    if not os.path.isdir(out_dir):
        return True, ""
    events = [d for d in os.listdir(out_dir) if os.path.isdir(os.path.join(out_dir, d))]
    if len(events) >= max_events:
        return False, f"{len(events)} events saved already (cap {max_events})"
    size = dir_size_mb(out_dir)
    if size >= max_total_mb:
        return False, f"{size:.0f} MB saved already (cap {max_total_mb} MB)"
    return True, ""


def runlog_window(path: str, t0: float, t1: float, tail_bytes: int = RUNLOG_TAIL_BYTES):
    """Lines of a JSON-lines run log whose "ts" lies in [t0, t1]."""
    out = []
    try:
        with open(path, "rb") as fh:
            fh.seek(0, os.SEEK_END)
            size = fh.tell()
            fh.seek(max(0, size - tail_bytes))
            if fh.tell() > 0:
                fh.readline()  # drop the partial first line
            for raw in fh:
                i = raw.find(b'"ts": ')
                if i < 0:
                    continue
                j = i + 6
                k = j
                while k < len(raw) and raw[k:k + 1] in b"0123456789.":
                    k += 1
                try:
                    ts = float(raw[j:k])
                except ValueError:
                    continue
                if t0 <= ts <= t1:
                    out.append(raw)
    except OSError:
        pass
    return out


def _stamp(t: float) -> str:
    return dt.datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S")


def _journal(args, t0: float, t1: float) -> bytes:
    cmd = ["journalctl", "--no-pager", "-a", "-o", "short-iso-precise",
           "--since", _stamp(t0), "--until", _stamp(t1)] + args
    try:
        return subprocess.run(cmd, capture_output=True, timeout=60).stdout
    except Exception as e:  # never die on a log read
        return f"journalctl failed: {e}\n".encode()


def _chown_tree(path: str) -> None:
    try:
        import pwd
        pw = pwd.getpwnam(OWNER)
        for root, dirs, files in os.walk(path):
            os.chown(root, pw.pw_uid, pw.pw_gid)
            for f in files:
                os.chown(os.path.join(root, f), pw.pw_uid, pw.pw_gid)
    except Exception:
        pass


def save_event(ring_dir: str, trigger_t: float, trigger_lines) -> None:
    ok, why = may_save(OUT_DIR)
    if not ok:
        log(f"fault at {_stamp(trigger_t)} NOT saved: {why}")
        return
    name = dt.datetime.fromtimestamp(trigger_t).strftime("%Y%m%d_%H%M%S")
    dest = os.path.join(OUT_DIR, name)
    os.makedirs(dest, exist_ok=True)

    # 1. the ring
    time.sleep(max(0.0, trigger_t + SAVE_DELAY_S - time.time()))
    now = time.time()
    files = select_ring_files(glob.glob(os.path.join(ring_dir, "ring.pcap*")), now)
    for i, p in enumerate(files):
        try:
            with open(p, "rb") as src, gzip.open(os.path.join(dest, f"ring_{i:02d}.pcap.gz"), "wb", 3) as dst:
                shutil.copyfileobj(src, dst, 1024 * 1024)
        except OSError as e:
            log(f"ring copy of {p} failed: {e}")

    # 2. logs, once +CONTEXT_S has passed
    time.sleep(max(0.0, trigger_t + CONTEXT_S + 2.0 - time.time()))
    t0, t1 = trigger_t - CONTEXT_S, trigger_t + CONTEXT_S
    with open(os.path.join(dest, "walle_journal.txt"), "wb") as fh:
        fh.write(_journal(["-u", "wall-e"], t0, t1))
    with open(os.path.join(dest, "kernel.txt"), "wb") as fh:
        fh.write(_journal(["_TRANSPORT=kernel"], t0, t1))
    logs = [os.path.join(RUN_LOG_DIR, "latest.log")]
    arms = sorted(glob.glob(os.path.join(RUN_LOG_DIR, "arm_*.log")), key=os.path.getmtime)
    if arms and os.path.getmtime(arms[-1]) >= trigger_t - RUNLOG_BEFORE_S:
        logs.append(arms[-1])
    for p in logs:
        lines = runlog_window(p, trigger_t - RUNLOG_BEFORE_S, t1)
        if lines:
            base = os.path.basename(os.path.realpath(p))
            with gzip.open(os.path.join(dest, f"runlog_{base}.gz"), "wb", 3) as fh:
                fh.writelines(lines)
    with open(os.path.join(dest, "event.json"), "w") as fh:
        json.dump({"trigger_ts": trigger_t, "trigger_local": _stamp(trigger_t),
                   "trigger_lines": trigger_lines, "ring_files": files}, fh, indent=1)
    _chown_tree(dest)
    log(f"fault at {_stamp(trigger_t)} saved to {dest} "
        f"({len(files)} ring files, {dir_size_mb(dest):.1f} MB)")


def parse_unix_line(line: str):
    """(ts, text) from a `journalctl -o short-unix` line, or (None, line)."""
    head, _, rest = line.partition(" ")
    try:
        return float(head), rest
    except ValueError:
        return None, line


def follow(ring_dir: str) -> None:
    cmd = ["journalctl", "-u", "wall-e", "-f", "-n", "0", "-o", "short-unix", "--no-pager"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, errors="replace")
    log("following the wall-e journal")
    assert proc.stdout is not None
    last_t = -1e18
    for line in proc.stdout:
        if not is_trigger(line):
            continue
        t, text = parse_unix_line(line.rstrip("\n"))
        if t is None:
            t = time.time()
        if t < last_t + DEBOUNCE_S:
            log(f"trigger at {_stamp(t)} is part of the fault at {_stamp(last_t)}: {text[:120]}")
            continue
        last_t = t
        log(f"trigger at {_stamp(t)}: {text[:160]}")
        save_event(ring_dir, t, [text[:300]])
    log("journalctl ended")
    sys.exit(1)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ring-dir", required=True)
    a = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    _chown_tree(OUT_DIR)
    follow(a.ring_dir)


if __name__ == "__main__":
    main()
