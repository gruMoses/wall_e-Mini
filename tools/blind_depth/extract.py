"""Extract compact per-line rows from WALL-E arm logs (read-only).

Usage: python3 extract.py OUT.csv LOG [LOG ...]
One row per log line (kind "tick" for the per-tick lines, "slow" for the
1 Hz diagnostics lines). Blind indicators:
  rej_d / recv_d (slow lines only): depth polls since the previous slow
  line that were rejected with no stop-tier detection (published as clear,
  stats NOT refreshed) / all depth polls since the previous slow line.
  persons (tick lines): every detection with a range, as
  "z,x1,y1,x2,y2,valid_px,roi_px" joined by "|": what the corridor's person
  mask uses (replay.py estimates the masked valid pixels from it).
"""
import csv
import json
import math
import sys

COLS = [
    "file", "ts", "iso", "mode", "armed", "speed", "mL", "mR", "dist", "scale",
    "dvalid", "cvalid", "support", "near", "rej_d", "recv_d", "depth_age",
    "depth_fps", "vstale", "npers", "pers_z", "pers_w", "nanim", "fm_track",
    "fm_z", "wp_state", "gp_state", "lat", "lon", "netting", "events",
    "kind", "persons",
]


def g(d, *ks):
    for k in ks:
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


def main():
    out = sys.argv[1]
    with open(out, "w", newline="") as fo:
        w = csv.writer(fo)
        w.writerow(COLS)
        for path in sys.argv[2:]:
            prev_rej = prev_recv = None
            with open(path, errors="replace") as fh:
                for line in fh:
                    if not line.startswith("{"):
                        continue
                    try:
                        d = json.loads(line)
                    except Exception:
                        continue
                    if d.get("type") == "session_header" or "ts" not in d:
                        continue
                    och = d.get("oak_camera_health") or {}
                    rej = och.get("depth_quality_reject_count")
                    recv = och.get("depth_recv_count")
                    rej_d = recv_d = ""
                    if rej is not None and recv is not None and prev_rej is not None:
                        if recv >= prev_recv and rej >= prev_rej:
                            rej_d = rej - prev_rej
                            recv_d = recv - prev_recv
                    if rej is not None and recv is not None:
                        prev_rej, prev_recv = rej, recv
                    ob = d.get("obstacle") or {}
                    dets = d.get("detections") or []
                    pz = [x.get("z_m") for x in dets if isinstance(x, dict) and (x.get("z_m") or 0) > 0]
                    pw = [x["bbox"][2] - x["bbox"][0] for x in dets if isinstance(x, dict) and x.get("bbox")]
                    anim = d.get("animals") or []
                    gp = d.get("gate_pass")
                    gp_state = ("%s:%s" % (gp.get("state"), gp.get("exit_reason"))) if isinstance(gp, dict) else ""
                    nm = d.get("netting_mute") or {}
                    ev = d.get("events") or []
                    dist = ob.get("distance_m")
                    if isinstance(dist, float) and math.isinf(dist):
                        dist = "inf"
                    pers = []
                    for x in dets:
                        if not isinstance(x, dict) or not x.get("bbox") or not (x.get("z_m") or 0) > 0:
                            continue
                        b = x["bbox"]
                        pers.append("%s,%s,%s,%s,%s,%s,%s" % (
                            x.get("z_m"), b[0], b[1], b[2], b[3],
                            x.get("depth_valid_px", ""), x.get("depth_roi_px", "")))
                    w.writerow([
                        path.split("/")[-1], d.get("ts"), d.get("ts_iso"), d.get("mode"),
                        int(bool(g(d, "safety", "armed"))), g(d, "vesc", "speed_mps"),
                        g(d, "motor", "L"), g(d, "motor", "R"), dist, ob.get("throttle_scale"),
                        ob.get("depth_valid_pct"), ob.get("corridor_valid_pct"),
                        ob.get("corridor_support_px"), ob.get("corridor_near_px"),
                        rej_d, recv_d, och.get("depth_age_s"), g(d, "oak", "depth_fps"),
                        int(bool(d.get("vision_stale"))), len(dets),
                        min(pz) if pz else "", max(pw) if pw else "",
                        len(anim) if isinstance(anim, list) else "",
                        g(d, "follow_me", "tracking"), g(d, "follow_me", "target_z_m"),
                        g(d, "waypoint_nav", "nav_state"), gp_state,
                        g(d, "gps", "lat"), g(d, "gps", "lon"),
                        int(bool(nm.get("active"))), "|".join(str(e) for e in ev)[:80],
                        d.get("type") or "tick", "|".join(pers),
                    ])


if __name__ == "__main__":
    main()
