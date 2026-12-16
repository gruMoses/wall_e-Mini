#!/usr/bin/env python3
"""Camera restart on the real OAK: how long, and does it freeze Python?

Only the camera: no motor driver, no CAN, no RC. `wall-e` must be stopped
first, because one process owns the camera (stopping it needs Kevin's word).

    python3 tools/oak_restart_test.py --restarts 5

A 100 Hz heartbeat stands in for the control loop. Each restart ends a live
session the way a stall watchdog does. Printed per restart: seconds until the
first new detection packet, the longest heartbeat gap (the freeze), and how
much of it fell outside the motor hold (must be about 0: the hold is what
keeps the robot still during Pipeline.start()).
"""
import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from config import config  # noqa: E402
from pi_app.hardware.oak_depth import OakDepthReader  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--restarts", type=int, default=5)
    ap.add_argument("--settle", type=float, default=35.0, help="seconds a session runs before it is ended")
    args = ap.parse_args()

    reader = OakDepthReader(config.obstacle_avoidance, config.follow_me, gesture_config=config.gesture,
                            recording_config=config.oak_recording, detection_config=config.oak_detection)
    gaps, held, done = [], [], threading.Event()

    class Hold:  # stands in for the controller's CameraStartHold
        def begin(self, timeout_s):
            held.append([time.monotonic(), float("inf")])
            return True

        def end(self):
            held[-1][1] = time.monotonic()

    reader.set_start_hold(Hold())

    def heartbeat() -> None:
        last = time.monotonic()
        while not done.is_set():
            time.sleep(0.01)
            now = time.monotonic()
            gaps.append((now, now - last))
            last = now

    def wait_live(timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            f = reader.get_detection_freshness()
            if f.get("session_seen") and not f.get("stale", True):
                return True
            time.sleep(0.02)
        return False

    def worst(t0: float, t1: float, outside_hold: bool = False) -> float:
        def in_hold(t, g):
            return any(a <= t and t - g <= b for a, b in held)
        return max((g for t, g in list(gaps)
                    if t0 <= t <= t1 and not (outside_hold and in_hold(t, g))), default=0.0)

    threading.Thread(target=heartbeat, daemon=True).start()
    end_session, real = threading.Event(), reader._color_stall_after_poll

    def maybe_end(*a, **kw):
        if end_session.is_set():
            end_session.clear()
            return True
        return real(*a, **kw)

    reader._color_stall_after_poll = maybe_end
    t0 = time.monotonic()
    reader.start()
    ok = wait_live(40.0)
    print(f"first start: {'live' if ok else 'NOT LIVE'} after {time.monotonic() - t0:.1f} s, "
          f"longest freeze {worst(t0, time.monotonic()) * 1000:.0f} ms", flush=True)
    for k in range(args.restarts if ok else 0):
        time.sleep(args.settle)
        steady = worst(time.monotonic() - 10.0, time.monotonic())
        h0 = reader.get_health()
        t0 = time.monotonic()
        end_session.set()
        # The old session's last packet still reads fresh for 1.5 s: wait for
        # the end of that session, then for the next one, then for its packet.
        for want in (False, True):
            while bool(reader.get_health().get("connected")) is not want and time.monotonic() - t0 < 40.0:
                time.sleep(0.005)
        ok = wait_live(20.0)
        t1 = time.monotonic()
        h1 = reader.get_health()
        print(f"restart {k + 1}: {'live' if ok else 'NOT LIVE'} after {t1 - t0:.1f} s, longest freeze "
              f"{worst(t0, t1) * 1000:.0f} ms, outside the hold {worst(t0, t1, True) * 1000:.0f} ms "
              f"(steady {steady * 1000:.0f} ms), det fps {h1.get('det_fps')}, "
              f"latency {h1.get('det_latency_s')}, reconnects {h0.get('reconnect_count')}->{h1.get('reconnect_count')}",
              flush=True)
        if not ok:
            break
    reader.stop()
    done.set()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
