"""Replay the blind-depth floor (the real module) over rows.csv. Read-only.

Usage: python3 replay.py rows.csv [engage_s gap_s release_pct release_s]
(rows.csv from extract.py; SUMMARY_ONLY=1 prints the per-mode table only).
Run on the robot with nice -n 19; the logs stay there.
Each armed log line is one sample (lines are ~0.1-0.25 s apart; the robot
polls depth at 15 Hz, so this resolves episodes to about one line).
"""
import csv
import math
import sys
from collections import defaultdict

import os  # noqa: E402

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


def dist_m(lat, lon, p):
    if lat is None or lon is None:
        return None
    dy = (lat - p[0]) * 111320.0
    dx = (lon - p[1]) * 111320.0 * math.cos(math.radians(p[0]))
    return math.hypot(dx, dy)


def quality(r):
    b = is_blind(r)
    cv = f(r["cvalid"]) if not b else 0.0
    sp = f(r["support"]) if not b else 0.0
    return CorridorQuality(rejected=b, valid_pct=cv or 0.0, support_px=int(sp or 0), age_s=0.0)


def run(rows, args, force_mode=None, trace=False):
    bdf = BlindDepthFloor(True, *args)
    engs = []
    cur = None
    prev = None
    for r in rows:
        if prev is not None and (prev["file"] != r["file"] or r["_ts"] - prev["_ts"] > 2.0):
            bdf.reset()
            if cur:
                cur["end"] = prev["_ts"]
                engs.append(cur)
                cur = None
        st = bdf.update(r["_ts"], quality(r))
        sp = f(r["speed"]) or 0.0
        mode = force_mode or r["mode"]
        if trace:
            print("%s %-9s v=%.2f dist=%-5s cvalid=%-5s blind=%d blind_s=%.2f engaged=%d rel_s=%.2f %s" % (
                r["iso"][11:], mode, sp, r["dist"], r["cvalid"], st.blind, st.blind_s, st.engaged,
                st.release_s, st.event or ""))
        if st.event == "engaged":
            cur = {"file": r["file"], "iso": r["iso"], "start": r["_ts"], "mode": mode,
                   "v": sp, "lat": f(r["lat"]), "lon": f(r["lon"]), "pz": r["pers_z"],
                   "light": light(sun_elev(r["_ts"])), "moving_s": 0.0, "dist_blind": sp * args[0],
                   "modes": {mode}}
        elif cur is not None:
            dt = r["_ts"] - prev["_ts"]
            cur["modes"].add(mode)
            if sp >= 0.10:
                cur["moving_s"] += dt
            if st.event == "released" or not st.engaged:
                cur["end"] = r["_ts"]
                engs.append(cur)
                cur = None
        prev = r
    if cur:
        cur["end"] = prev["_ts"]
        engs.append(cur)
    return engs


def main():
    from analyze import load
    rows = [r for r in load(sys.argv[1]) if r["mode"]]
    args = [float(x) for x in sys.argv[2:6]] if len(sys.argv) >= 6 else [0.5, 0.2, 10.0, 0.5]
    print("params engage_s=%.2f gap_s=%.2f release_pct=%.1f release_s=%.2f" % tuple(args))
    engs = run(rows, args)
    # moving time per mode / light for rates
    mov = defaultdict(float)
    prev = None
    for r in rows:
        if prev is not None and prev["file"] == r["file"]:
            dt = r["_ts"] - prev["_ts"]
            if 0 < dt <= 1.0 and (f(r["speed"]) or 0.0) >= 0.10:
                mov[(r["mode"], light(sun_elev(r["_ts"])))] += dt
        prev = r
    by = defaultdict(list)
    for e in engs:
        e["dur"] = e["end"] - e["start"]
        e["moving_at_engage"] = e["v"] >= 0.10
        e["gate_d"] = dist_m(e["lat"], e["lon"], GATE)
        by[(e["mode"], e["light"])].append(e)
    print("== engagements per mode and light (moving at engage) / all; per minute of moving")
    for key in sorted(set(list(by) + list(mov))):
        es = by.get(key, [])
        m = [e for e in es if e["moving_at_engage"]]
        near_gate = sum(1 for e in m if e["gate_d"] is not None and e["gate_d"] < 8.0)
        dur = sorted(e["dur"] for e in m)
        held = sum(e["moving_s"] for e in es)
        print("%-10s %-14s moving=%6.0fs engaged(moving)=%3d all=%3d per_min=%.2f near_gate=%d held_while_moving=%5.1fs (%4.1f%%) engaged_s median=%s max=%s" % (
            key[0], key[1], mov.get(key, 0.0), len(m), len(es),
            60.0 * len(m) / mov[key] if mov.get(key) else float("nan"), near_gate,
            held, 100.0 * held / mov[key] if mov.get(key) else float("nan"),
            "%.1f" % dur[len(dur) // 2] if dur else "-", "%.1f" % dur[-1] if dur else "-"))
    import os
    if os.environ.get("SUMMARY_ONLY"):
        return
    print("== longest engagements while moving (any mode)")
    for e in sorted([e for e in engs if e["moving_at_engage"]], key=lambda e: -e["moving_s"])[:10]:
        print("%s %s %-10s %-13s v=%.2f engaged=%.1fs held_moving=%.1fs blind_travel_to_engage=%.2fm pers_z=%s gate_d=%s lat/lon=%s,%s" % (
            e["file"], e["iso"], "/".join(sorted(e["modes"])), e["light"], e["v"], e["dur"], e["moving_s"], e["dist_blind"],
            e["pz"] or "-", "%.0fm" % e["gate_d"] if e["gate_d"] is not None else "-", e["lat"], e["lon"]))
    print("== every engagement in an autonomous mode")
    for e in engs:
        if e["modes"] & AUTO:
            print("%s %s %-10s %-13s v=%.2f stop=%.2fs pers_z=%s gate_d=%s" % (
                e["file"], e["iso"], "/".join(sorted(e["modes"])), e["light"], e["v"], e["dur"],
                e["pz"] or "-", "%.0fm" % e["gate_d"] if e["gate_d"] is not None else "-"))
    print("== locations of moving engagements (rounded 1e-4 deg, ~10 m)")
    loc = defaultdict(int)
    for e in engs:
        if e["moving_at_engage"] and e["lat"] is not None:
            loc[(round(e["lat"], 4), round(e["lon"], 4))] += 1
    for k, n in sorted(loc.items(), key=lambda kv: -kv[1])[:12]:
        print("%s,%s n=%d gate_d=%.0fm" % (k[0], k[1], n, dist_m(k[0], k[1], GATE)))
    print("== the 2026-12-17 17:19:34 episode replayed as FOLLOW_ME")
    ep = [r for r in rows if r["file"] == "arm_20261217_171841.log" and "17:19:31" <= r["iso"][11:19] <= "17:19:40"]
    run(ep, args, force_mode="FOLLOW_ME", trace=True)


if __name__ == "__main__":
    main()
