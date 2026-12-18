"""Blind-depth distributions from rows.csv (made by extract.py). Read-only.

Usage: python3 analyze.py rows.csv [filter_change_epoch]

A line is BLIND when the corridor reading of the latest depth poll was
rejected: distance logged as null/inf (rejected, no stop-tier detection:
the reader publishes "clear" and does NOT refresh the stats), or a finite
distance (from a stop-tier detection) with corridor_valid_pct < 8.
"""
import csv
import math
import sys
from collections import defaultdict

LAT, LON = 30.2908, -95.2942
MIN_VALID = 8.0
MOVE_MPS = 0.10


def sun_elev(ts):
    # NOAA-style approximation, good to ~0.5 deg.
    d = ts / 86400.0 + 2440587.5 - 2451545.0
    g = math.radians((357.529 + 0.98560028 * d) % 360)
    q = (280.459 + 0.98564736 * d) % 360
    L = math.radians((q + 1.915 * math.sin(g) + 0.020 * math.sin(2 * g)) % 360)
    e = math.radians(23.439 - 0.00000036 * d)
    ra = math.atan2(math.cos(e) * math.sin(L), math.cos(L))
    dec = math.asin(math.sin(e) * math.sin(L))
    gmst = (18.697374558 + 24.06570982441908 * d) % 24
    lst = math.radians(((gmst * 15 + LON) % 360))
    ha = lst - ra
    lat = math.radians(LAT)
    s = math.sin(lat) * math.sin(dec) + math.cos(lat) * math.cos(dec) * math.cos(ha)
    return math.degrees(math.asin(max(-1, min(1, s))))


def light(el):
    if el >= 15:
        return "day(>=15)"
    if el >= 5:
        return "lowsun(5-15)"
    if el >= -6:
        return "dusk(-6..5)"
    return "night(<-6)"


def f(x):
    try:
        v = float(x)
        return v
    except (TypeError, ValueError):
        return None


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    k = min(len(s) - 1, max(0, int(round(p / 100.0 * (len(s) - 1)))))
    return s[k]


def load(path):
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            ts = f(r["ts"])
            if ts is None or r["armed"] != "1":
                continue
            r["_ts"] = ts
            rows.append(r)
    rows.sort(key=lambda r: r["_ts"])
    return rows


def is_blind(r):
    d = r["dist"]
    if d in ("", "inf", "None") or f(d) is None or (f(d) is not None and math.isinf(f(d))):
        return True
    cv = f(r["cvalid"])
    return cv is not None and cv < MIN_VALID


def main():
    rows = load(sys.argv[1])
    fchange = float(sys.argv[2]) if len(sys.argv) > 2 else None
    # per (mode, light): moving seconds, blind seconds, measured cvalid list
    sec = defaultdict(float)
    bsec = defaultdict(float)
    cvals = defaultdict(list)
    supp = defaultdict(list)
    hist = defaultdict(lambda: defaultdict(float))
    episodes = []  # (mode, light, start_iso, dur, dist_travelled, file)
    cur = None
    prev = None
    for r in rows:
        ts = r["_ts"]
        if prev is not None and prev["file"] == r["file"]:
            dt = ts - prev["_ts"]
        else:
            dt = 0.0
        if dt > 1.0:
            dt = 0.0  # gap in the log: do not count
        sp = f(r["speed"]) or 0.0
        moving = sp >= MOVE_MPS
        mode = r["mode"]
        el = sun_elev(ts)
        lt = light(el)
        era = ""
        if fchange is not None:
            era = "pre" if ts < fchange else "post"
        key = (mode, lt)
        blind = is_blind(r)
        if moving and dt > 0:
            sec[key] += dt
            sec[(mode, lt, era)] += dt
            if blind:
                bsec[key] += dt
                bsec[(mode, lt, era)] += dt
            cv = f(r["cvalid"])
            if not blind and cv is not None:
                cvals[key].append(cv)
                cvals[(mode, lt, era)].append(cv)
                s = f(r["support"])
                if s is not None:
                    supp[key].append(s)
            b = "rej<8" if blind else (
                "8-10" if cv < 10 else "10-15" if cv < 15 else "15-20" if cv < 20
                else "20-30" if cv < 30 else "30+") if (blind or cv is not None) else "na"
            hist[key][b] += dt
        # episodes: consecutive blind lines while moving (same file)
        if moving and blind:
            if cur is None or cur["file"] != r["file"]:
                cur = {"file": r["file"], "mode": mode, "light": lt, "start": ts,
                       "iso": r["iso"], "last": ts, "dist": 0.0, "pz": r["pers_z"],
                       "lat": r["lat"], "lon": r["lon"], "modes": {mode}}
            else:
                cur["dist"] += sp * dt
                cur["last"] = ts
                cur["modes"].add(mode)
        else:
            if cur is not None:
                end = ts if (cur["file"] == r["file"] and dt > 0) else cur["last"]
                cur["dur"] = end - cur["start"]
                episodes.append(cur)
                cur = None
        prev = r
    print("== moving seconds / blind share / measured corridor_valid_pct percentiles (p5 p25 p50 p75) / support p5 p50")
    for key in sorted(k for k in sec if len(k) == 2):
        cv = cvals[key]
        sp_ = supp[key]
        print("%-12s %-14s mov=%7.0fs blind=%5.1f%%  cvalid p5/25/50/75=%s/%s/%s/%s  support p5/p50=%s/%s" % (
            key[0], key[1], sec[key], 100 * bsec[key] / max(1e-9, sec[key]),
            pct(cv, 5), pct(cv, 25), pct(cv, 50), pct(cv, 75), pct(sp_, 5), pct(sp_, 50)))
    print("== histogram of moving time by corridor_valid_pct bin (share of moving time)")
    bins = ["rej<8", "8-10", "10-15", "15-20", "20-30", "30+", "na"]
    for key in sorted(k for k in sec if len(k) == 2):
        tot = sec[key]
        print("%-12s %-14s " % key + " ".join("%s=%4.1f%%" % (b, 100 * hist[key][b] / max(1e-9, tot)) for b in bins))
    if fchange is not None:
        print("== before/after the stereo filter change (MANUAL, moving)")
        for lt in ("day(>=15)", "lowsun(5-15)", "dusk(-6..5)", "night(<-6)"):
            for era in ("pre", "post"):
                k = ("MANUAL", lt, era)
                if sec.get(k):
                    cv = cvals[k]
                    print("%-14s %-4s mov=%6.0fs blind=%5.1f%% cvalid p25/50/75=%s/%s/%s" % (
                        lt, era, sec[k], 100 * bsec[k] / sec[k], pct(cv, 25), pct(cv, 50), pct(cv, 75)))
    print("== blind episodes while moving: count by duration (lower bound by line spacing)")
    by = defaultdict(list)
    for e in episodes:
        by[(e["mode"], e["light"])].append(e["dur"])
    for key in sorted(by):
        d = by[key]
        print("%-12s %-14s n=%5d  >=0.3s=%4d >=0.5s=%4d >=1s=%4d >=2s=%3d >=5s=%3d >=10s=%3d max=%.1fs" % (
            key[0], key[1], len(d), sum(x >= 0.3 for x in d), sum(x >= 0.5 for x in d),
            sum(x >= 1 for x in d), sum(x >= 2 for x in d), sum(x >= 5 for x in d),
            sum(x >= 10 for x in d), max(d)))
    print("== longest 15 blind episodes while moving")
    for e in sorted(episodes, key=lambda e: -e["dur"])[:15]:
        print("%s %s %-10s %-14s dur=%5.1fs dist=%4.1fm pers_z=%s lat/lon=%s,%s" % (
            e["file"], e["iso"], "/".join(sorted(e["modes"])), e["light"], e["dur"], e["dist"], e["pz"],
            e["lat"], e["lon"]))
    print("== autonomous modes: every blind episode")
    for e in episodes:
        if e["modes"] - {"MANUAL"}:
            print("%s %s %-10s %-14s dur=%5.2fs dist=%4.2fm pers_z=%s" % (
                e["file"], e["iso"], "/".join(sorted(e["modes"])), e["light"], e["dur"], e["dist"], e["pz"]))


if __name__ == "__main__":
    main()
