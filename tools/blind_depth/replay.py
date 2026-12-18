"""Replay the blind-depth floor (the real module) over rows.csv. Read-only.

Usage: python3 replay.py rows.csv [line|poll|mask ...]
(rows.csv from extract.py; SUMMARY_ONLY=1 prints the per-mode tables only).
Run on the robot with nice -n 19; the logs stay there.

Three sample streams, printed one after the other:

* line: one sample per armed tick line (lines are ~0.1-0.25 s apart; the
  robot polls depth at 15 Hz). What the 98f2704 replay did. It sees only
  the last poll before each line and undercounts.
* poll: the polls between lines are rebuilt from the 1 Hz slow lines.
  ``rej_d`` there is the number of polls in that second that were rejected
  with nobody in view (published as clear) and ``recv_d`` all polls. Each
  second's unseen polls are spread over the gaps between its tick lines in
  proportion to the gap length, and its unseen rejected polls are put next
  to the lines that saw a blind poll first (blindness comes in runs), then
  in the other gaps. A rejected poll with a person in view is not in
  ``rej_d``: with a person in view only the lines count (FOLLOW_ME).
* mask: ``poll`` plus the followed-person rule. The masked valid pixels are
  estimated from each logged detection: its box rows inside the corridor
  band (the middle 50 % of the 400 rows) times its columns (of 640), times
  the share of valid depth in its own depth ROI (depth_valid_px /
  depth_roi_px; unknown = 0, nothing masked). The corridor's pixel count is
  support_px / corridor_valid_pct. The estimate is capped at the corridor's
  invalid pixels.
"""
import math
import os
import sys
from collections import defaultdict

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.dirname(os.path.dirname(_HERE)))  # repo root
try:
    from pi_app.control.blind_depth_floor import BlindDepthFloor, CorridorQuality  # noqa: E402
except ImportError:  # the module copied next to this script
    from blind_depth_floor import BlindDepthFloor, CorridorQuality  # noqa: E402
from analyze import is_blind, sun_elev, light, f  # noqa: E402

GATE = (30.290760, -95.294185)   # the gate of the 2026-12-17 17:19 finding
AUTO = {"FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS"}
W, H = 640, 400
BAND = (100, 300)                # rows of the corridor band (roi_height_pct 0.5)
FPS = 15.0
MOVE_MPS = 0.10


def dist_m(lat, lon, p):
    if lat is None or lon is None:
        return None
    dy = (lat - p[0]) * 111320.0
    dx = (lon - p[1]) * 111320.0 * math.cos(math.radians(p[0]))
    return math.hypot(dx, dy)


def load_all(path):
    import csv
    ticks, slows = defaultdict(list), defaultdict(list)
    with open(path) as fh:
        for r in csv.DictReader(fh):
            ts = f(r["ts"])
            if ts is None:
                continue
            r["_ts"] = ts
            if r.get("kind") == "slow":
                if r["rej_d"] != "" and r["recv_d"] != "":
                    slows[r["file"]].append(r)
            elif r["armed"] == "1" and r["mode"]:
                ticks[r["file"]].append(r)
    for d in (ticks, slows):
        for k in d:
            d[k].sort(key=lambda r: r["_ts"])
    return ticks, slows


def masked_estimate(persons, corridor_px, support):
    if not persons or corridor_px <= 0:
        return 0
    total = 0.0
    for p in persons.split("|"):
        try:
            z, x1, y1, x2, y2, vpx, rpx = p.split(",")
            z, x1, y1, x2, y2 = (float(v) for v in (z, x1, y1, x2, y2))
        except ValueError:
            continue
        if z <= 0:
            continue
        cols = max(0, min(W, int(x2 * W)) - max(0, int(x1 * W)))
        rows = max(0, min(BAND[1], int(y2 * H)) - max(BAND[0], int(y1 * H)))
        v = (float(vpx) / float(rpx)) if (vpx not in ("", "None") and rpx not in ("", "None", "0")) else 0.0
        total += cols * rows * max(0.0, min(1.0, v))
    return int(min(total, max(0, corridor_px - support)))


def line_quality(r, use_mask):
    """The line's own poll."""
    b = is_blind(r)
    cv = f(r["cvalid"])
    sp = f(r["support"])
    d = r["dist"]
    inf = d in ("", "inf", "None") or f(d) is None or math.isinf(f(d))
    if b and inf:
        # Rejected with nobody in view: the logged stats are the last
        # accepted ones, not this poll's.
        return CorridorQuality(True, 0.0, 0, 0.0)
    cv = cv or 0.0
    sp = int(sp or 0)
    corridor = int(round(sp * 100.0 / cv)) if cv > 0 else 0
    masked = masked_estimate(r.get("persons", ""), corridor, sp) if use_mask else 0
    return CorridorQuality(b, cv, sp, 0.0, masked_px=masked, corridor_px=corridor)


def samples_line(ticks, use_mask=False):
    for fn in sorted(ticks):
        for r in ticks[fn]:
            yield fn, r["_ts"], r, line_quality(r, use_mask)


def samples_poll(ticks, slows, use_mask=False):
    """Rebuilt polls (see the module doc)."""
    for fn in sorted(ticks):
        tk = ticks[fn]
        sl = slows.get(fn, [])
        # Unseen polls and unseen rejected polls per gap (gap i = before tick i).
        extra = [0] * len(tk)
        extra_rej = [0] * len(tk)
        j = 0
        prev_s = None
        for s in sl:
            if prev_s is None:
                prev_s = s
                continue
            t0, t1 = prev_s["_ts"], s["_ts"]
            prev_s = s
            idx = []
            while j < len(tk) and tk[j]["_ts"] <= t1:
                if tk[j]["_ts"] > t0:
                    idx.append(j)
                j += 1
            if not idx or t1 - t0 > 3.0:
                continue
            recv = int(f(s["recv_d"]) or 0)
            rej = int(f(s["rej_d"]) or 0)
            k = len(idx)
            seen_rej = sum(1 for i in idx if line_quality(tk[i], False).corridor_px == 0
                           and line_quality(tk[i], False).rejected)
            unseen = max(0, recv - k)
            unseen_rej = min(unseen, max(0, rej - seen_rej))
            gaps = []
            for i in idx:
                dt = tk[i]["_ts"] - tk[i - 1]["_ts"] if i > 0 and tk[i - 1]["file"] == fn else 0.0
                gaps.append(max(0.0, min(dt, 1.0) * FPS - 1.0))
            tot = sum(gaps)
            if tot <= 0 or unseen == 0:
                continue
            raw = [unseen * g / tot for g in gaps]
            alloc = [int(x) for x in raw]
            rest = unseen - sum(alloc)
            for n in sorted(range(len(raw)), key=lambda n: -(raw[n] - alloc[n]))[:rest]:
                alloc[n] += 1
            for n, i in enumerate(idx):
                extra[i] = alloc[n]

            def prio(i):
                right = line_quality(tk[i], False).rejected
                left = i > 0 and line_quality(tk[i - 1], False).rejected
                return -(int(right) + int(left))
            left_over = unseen_rej
            for i in sorted(idx, key=prio):
                if left_over <= 0:
                    break
                n = min(extra[i], left_over)
                extra_rej[i] = n
                left_over -= n
        for i, r in enumerate(tk):
            q = line_quality(r, use_mask)
            n = extra[i]
            if n and i > 0:
                t_prev = tk[i - 1]["_ts"]
                step = (r["_ts"] - t_prev) / (n + 1)
                left_blind = line_quality(tk[i - 1], False).rejected
                nrej = extra_rej[i]
                # Rejected polls next to the blind neighbour.
                kinds = ([True] * nrej + [False] * (n - nrej)) if left_blind else (
                    [False] * (n - nrej) + [True] * nrej)
                # A measured gap poll: the next line's last accepted stats.
                cv = f(r["cvalid"]) or 0.0
                sp = int(f(r["support"]) or 0)
                corridor = int(round(sp * 100.0 / cv)) if cv > 0 else 0
                masked = masked_estimate(r.get("persons", ""), corridor, sp) if use_mask else 0
                meas = CorridorQuality(cv < 8.0, cv, sp, 0.0, masked_px=masked, corridor_px=corridor)
                for m, rej in enumerate(kinds):
                    yield fn, t_prev + step * (m + 1), r, (
                        CorridorQuality(True, 0.0, 0, 0.0) if rej else meas)
            yield fn, r["_ts"], r, q


def run(samples, trace=None):
    """``trace``: (hh:mm:ss from, to) prints every sample in that window."""
    bdf = BlindDepthFloor(True)
    engs = []
    cur = None
    prev = None   # (fn, ts, row)
    for fn, ts, r, q in samples:
        if prev is not None and (prev[0] != fn or ts - prev[1] > 2.0):
            bdf.reset()
            if cur:
                cur["end"] = prev[1]
                engs.append(cur)
                cur = None
        st = bdf.update(ts, q)
        sp = f(r["speed"]) or 0.0
        mode = r["mode"]
        if trace and trace[0] <= r["iso"][11:19] <= trace[1]:
            print("%s %-9s v=%.2f dist=%-5s cvalid=%-5s rej=%d masked=%-6d bucket=%.2f engaged=%d occ=%d %s" % (
                r["iso"][11:], mode, sp, r["dist"], r["cvalid"], q.rejected, q.masked_px,
                st.bucket_s, st.engaged, st.occupied, st.event or ""))
        if st.event == "engaged":
            cur = {"file": fn, "iso": r["iso"], "start": ts, "mode": mode, "v": sp,
                   "lat": f(r["lat"]), "lon": f(r["lon"]), "pz": r["pers_z"],
                   "light": light(sun_elev(ts)), "moving_s": 0.0, "modes": {mode}}
        elif cur is not None:
            dt = ts - prev[1]
            cur["modes"].add(mode)
            if sp >= MOVE_MPS:
                cur["moving_s"] += dt
            if st.event == "released" or not st.engaged:
                cur["end"] = ts
                engs.append(cur)
                cur = None
        prev = (fn, ts, r)
    if cur:
        cur["end"] = prev[1]
        engs.append(cur)
    return engs


def moving_time(ticks):
    mov = defaultdict(float)
    for fn in ticks:
        prev = None
        for r in ticks[fn]:
            if prev is not None:
                dt = r["_ts"] - prev["_ts"]
                if 0 < dt <= 1.0 and (f(r["speed"]) or 0.0) >= MOVE_MPS:
                    mov[(r["mode"], light(sun_elev(r["_ts"])))] += dt
            prev = r
    return mov


def table(name, engs, mov):
    print("== %s: engagements (moving at engage) per mode and light; per minute of moving" % name)
    by = defaultdict(list)
    for e in engs:
        e["dur"] = e["end"] - e["start"]
        by[(e["mode"], e["light"])].append(e)
    for key in sorted(set(list(by) + list(mov))):
        es = by.get(key, [])
        m = [e for e in es if e["v"] >= MOVE_MPS]
        held = sum(e["moving_s"] for e in es)
        mv = mov.get(key, 0.0)
        dur = sorted(e["dur"] for e in m)
        print("%-10s %-14s moving=%6.0fs engaged(moving)=%3d all=%3d per_min=%5.2f held_moving=%6.1fs (%4.1f%%) max=%s" % (
            key[0], key[1], mv, len(m), len(es),
            60.0 * len(m) / mv if mv else float("nan"), held,
            100.0 * held / mv if mv else float("nan"), "%.1f" % dur[-1] if dur else "-"))


def main():
    ticks, slows = load_all(sys.argv[1])
    which = sys.argv[2:] or ["line", "poll", "mask"]
    mov = moving_time(ticks)
    for w in which:
        if w == "line":
            engs = run(samples_line(ticks))
        elif w == "poll":
            engs = run(samples_poll(ticks, slows))
        else:
            engs = run(samples_poll(ticks, slows, use_mask=True))
        table(w, engs, mov)
        if os.environ.get("SUMMARY_ONLY"):
            continue
        print("== %s: every engagement in an autonomous mode" % w)
        for e in engs:
            if e["modes"] & AUTO:
                gd = dist_m(e["lat"], e["lon"], GATE)
                print("%s %s %-10s %-13s v=%.2f engaged=%.2fs pers_z=%s gate_d=%s" % (
                    e["file"], e["iso"], "/".join(sorted(e["modes"])), e["light"], e["v"],
                    e["end"] - e["start"], e["pz"] or "-", "%.0fm" % gd if gd is not None else "-"))
    if os.environ.get("SUMMARY_ONLY"):
        return
    print("== the 2026-12-17 17:19:34 episode, poll stream with the person rule (as logged, MANUAL;")
    print("   a rebuilt poll prints the row of the line after it)")
    sub = {k: v for k, v in ticks.items() if k == "arm_20261217_171841.log"}
    run(samples_poll(sub, slows, use_mask=True), trace=("17:19:32", "17:19:38"))


if __name__ == "__main__":
    main()
