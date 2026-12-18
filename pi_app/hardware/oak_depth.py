"""
Threaded OAK-D Lite depth and spatial person-detection reader.

Runs a DepthAI pipeline on a background daemon thread. Exposes thread-safe
APIs consumed by the main control loop:
  - get_min_distance()      -> (distance_m, age_s)  for obstacle avoidance
  - get_person_detections() -> list[PersonDetection]  for Follow Me
  - get_detection_freshness() -> dict                  age of that stream
  - get_depth_stats()       -> DepthStats              for enriched telemetry
  - get_hand_data()         -> HandData | None          for gesture control
  - get_latest_rgb_frame()  -> (frame, ts)              640x480 BGR preview copy

When recording is enabled, exposes additional queues for the recorder:
  - get_recording_queues()  -> dict of XLinkOut queue names
"""

from __future__ import annotations

import logging
import marshal  # kept for _build_hand_tracker_script compatibility
import math
import numbers
import os
import re
import sys
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Optional

sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import ObstacleAvoidanceConfig, FollowMeConfig, GestureConfig, OakRecordingConfig, OakDetectionConfig
from pi_app.control.follow_me import PersonDetection
from pi_app.control.gesture_control import HandData
from pi_app.control.person_stop_hold import PersonStopHold, PersonStopHoldSnapshot
from pi_app.hardware.oak_imu_yaw_producer import ImuPacket, ImuYawProducer
# OakImuReader's stale age, so health "imu_stale" means what the heading
# reader means (oak_imu imports oak_depth only for type checking).
from pi_app.hardware.oak_imu import _STALE_AGE_S as _IMU_STALE_AGE_S
from pi_app.hardware.vio_track import VioTracker

logger = logging.getLogger(__name__)

# depthai 3.6+ runs AutoCalibration at pipeline start by default, and it can
# change the calibration the corridor and person geometry are built on (see
# "Camera calibration" in CLAUDE.md). Keep it off until it has been evaluated
# on this unit; set DEPTHAI_AUTOCALIBRATION explicitly to override. pi_app
# imports depthai only inside functions, after this module has loaded, and
# run_main.sh exports the same default for the service. Older depthai ignores it.
os.environ.setdefault("DEPTHAI_AUTOCALIBRATION", "OFF")

# depthai 3.6.1 changed the IMU RAW reports: before, RAW was pre-rotated into
# the Luxonis RDF frame; from 3.6.1 RAW is the sensor's own frame and
# UNCALIBRATED carries the old RDF behaviour (v3.6.1 release notes). The yaw
# channel (gyro_y, +Y down) and the boot gravity check in oak_imu assume RDF,
# so the report is chosen by version to keep RDF on both sides of the upgrade.
# 3.3.0 has no ACCELEROMETER_UNCALIBRATED, so older versions keep RAW.
_IMU_UNCALIBRATED_IS_RDF_SINCE = (3, 6, 1)


def _depthai_version_tuple(version: str) -> Optional[tuple]:
    """Return (major, minor, patch) from a depthai version string, or None."""
    m = re.match(r"\s*(\d+)\.(\d+)\.(\d+)", str(version or ""))
    if m is None:
        return None
    return tuple(int(part) for part in m.groups())


def imu_report_names(depthai_version: str, imu_sensor_enum=None) -> tuple:
    """IMU report names (accelerometer, gyroscope) that arrive in the RDF frame.

    The version decides. When it cannot be parsed, the enum decides instead:
    ACCELEROMETER_UNCALIBRATED arrived with the 3.6.1 RAW change, so its
    presence means RAW is no longer RDF. Falling back to RAW there would put
    the yaw on the sensor's own axes without any error.
    """
    uncal = ("ACCELEROMETER_UNCALIBRATED", "GYROSCOPE_UNCALIBRATED")
    parsed = _depthai_version_tuple(depthai_version)
    if parsed is not None:
        return uncal if parsed >= _IMU_UNCALIBRATED_IS_RDF_SINCE else ("ACCELEROMETER_RAW", "GYROSCOPE_RAW")
    if imu_sensor_enum is not None and hasattr(imu_sensor_enum, uncal[0]):
        return uncal
    return ("ACCELEROMETER_RAW", "GYROSCOPE_RAW")


# BasaltVIO needs the RAW reports on depthai 3.6.1 (it diverges on
# UNCALIBRATED: its world comes out upside down). The IMU node has one
# accelerometer and one gyroscope slot, so with VIO on wall-e requests RAW too
# and turns it back into the UNCALIBRATED (RDF) values at the one conversion
# point (_poll_imu): on 3.6.1, UNCALIBRATED = RAW with y and z negated, a half
# turn about X. Measured on this unit 2026-11-05 at rest: accel UNCALIBRATED
# (-0.009, -0.988, -0.048) g, RAW (-0.009, +0.988, +0.047); gyro bias
# UNCALIBRATED (+0.218, -0.546, +0.146) deg/s, RAW (+0.210, +0.598, -0.161).
# Two independent vectors with X unchanged and the small Z component flipped
# rule out an axis swap.
VIO_MIN_DEPTHAI = (3, 6, 1)


def imu_session_reports(depthai_version: str, imu_sensor_enum=None, vio: bool = False) -> tuple:
    """(accelerometer report, gyroscope report, flip_yz) for one camera session.

    ``vio`` is True only when the caller has checked VIO_MIN_DEPTHAI. Then the
    reports are RAW and ``flip_yz`` tells _poll_imu to negate y and z, so the
    heading sees the same RDF values as with VIO off.
    """
    if vio:
        return ("ACCELEROMETER_RAW", "GYROSCOPE_RAW", True)
    accel, gyro = imu_report_names(depthai_version, imu_sensor_enum)
    return (accel, gyro, False)


def vio_decision(vio_enabled: bool, depthai_version: str, dai_node=None,
                 disabled_reason: Optional[str] = None) -> tuple:
    """(on, reason) for adding the log-only BasaltVIO node to a session."""
    if not vio_enabled:
        return (False, "off")
    if disabled_reason:
        return (False, f"disabled: {disabled_reason}")
    parsed = _depthai_version_tuple(depthai_version)
    if parsed is None or parsed < VIO_MIN_DEPTHAI:
        return (False, f"disabled: needs depthai >= 3.6.1 (have {depthai_version or '?'})")
    if dai_node is not None and not hasattr(dai_node, "BasaltVIO"):
        return (False, "disabled: depthai has no BasaltVIO node")
    return (True, "on")


def open_pipeline(dai, max_usb_speed: str = "HIGH"):
    """Return a dai.Pipeline on a device capped at ``max_usb_speed``.

    ``max_usb_speed`` is a depthai UsbSpeed name ("HIGH" = USB 2, "SUPER" =
    USB 3). An empty value keeps depthai's default (the cable decides). An
    unknown name is logged and also keeps the default, so a typo in the
    config cannot stop the camera. The device opens here, as dai.Pipeline()
    opens its implicit device, so a missing camera raises from the same call.
    """
    name = str(max_usb_speed or "").strip().upper()
    if not name:
        return dai.Pipeline()
    speed = getattr(getattr(dai, "UsbSpeed", None), name, None)
    if speed is None:
        logger.warning(
            "OAK max_usb_speed %r is not a depthai UsbSpeed; using the depthai default",
            max_usb_speed,
        )
        return dai.Pipeline()
    return dai.Pipeline(dai.Device(speed))


PERSON_LABEL = 15       # MobileNet-SSD VOC label index for "person"
YOLO_PERSON_LABEL = 0   # YOLOv8 COCO label index for "person"

_HAND_MODELS_DIR = Path(__file__).resolve().parent.parent / "models" / "hand"
_HAND_SCRIPT_TEMPLATE = _HAND_MODELS_DIR / "hand_tracker_script.py"

# DepthAI host IMU output queue (message slots, not wall-clock seconds).
# BMI270 is requested at 100 Hz with batch threshold 1 → ~1 packet/message.
# Default DepthAI maxSize=16 overflows during ordinary full-vision stalls
# (depth/YOLO/hand). 512 message slots give multi-second headroom at batch≈1,
# but this is NOT a hard 5.1 s guarantee: one queue message may hold multiple
# packets, and nonblocking overwrite loss is not observable via tryGet.
# Nonblocking so a stalled host never wedges the device.
IMU_HOST_QUEUE_MAX_SIZE = 512
IMU_HOST_QUEUE_BLOCKING = False
# Producer packet cap per drain (packets, not messages). Align with host
# message capacity at ~1 pkt/msg so a full host backlog is not silently
# halved. Keeps sort+fold memory O(cap). Raise only with measured multi-packet
# need — not a free pass to unbounded CPU.
IMU_MAX_PACKETS_PER_DRAIN = IMU_HOST_QUEUE_MAX_SIZE
# Drain-batch observability thresholds (NOT host-queue occupancy).
# A large drain means many messages were successfully retrieved in one poll;
# it does not measure remaining queue depth or overwritten samples.
IMU_DRAIN_BATCH_LARGE_FRAC = 0.75


@dataclass
class DepthStats:
    """Rich depth ROI statistics exposed for telemetry and recorder."""
    min_distance_m: float = float("inf")
    p5_mm: float = 0.0  # support-backed near estimate (see _corridor_near_distance_mm)
    p50_mm: float = 0.0
    valid_pixel_pct: float = 0.0
    corridor_valid_pct: float = 0.0
    corridor_support_px: int = 0
    corridor_near_px: int = 0  # valid corridor pixels claiming <= slow_distance_m
    timestamp: float = 0.0
    corridor_speckle_px: int = 0  # near pixels dropped by the speckle filter
    corridor_speckle_fallback: bool = False  # filter left too few pixels; unfiltered reading used
    # Netting mute (2026-11-30): the support-backed near reading of the
    # corridor pixels beyond netting_mute_band_m, in metres. None = not
    # measured (band off, corridor rejected); inf = nothing beyond the band.
    beyond_band_m: float | None = None


def _corridor_near_distance_mm(valid_depths, min_support_px: int) -> float | None:
    """Return the support-backed near depth (mm), or None if the corridor is rejected.

    Reported as ``p5_mm``, but this is not a plain 5th percentile: k =
    max(min_support_px, int(0.05 * n_valid)), clamped to n_valid, and the
    k-th smallest valid depth is taken with ``np.partition`` (no full sort).

    Why: on the 2026-09-19 18:50 follow-me run the corridor p5 flickered
    2.3 → 0.4 m while the followed person was 2.8–3.8 m ahead. Full-frame
    valid_pixel_pct was 2–7%; 5% of that handful was a few noisy near
    pixels. A real obstacle at 1 m and 0.3 m wide covers tens of thousands
    of corridor pixels; min_support_px=400 ≈ a 20x20 blob — anything
    smaller is noise.
    """
    import numpy as np
    n_valid = int(getattr(valid_depths, "size", 0) or 0)
    min_support_px = int(min_support_px)
    if n_valid <= 0 or n_valid < min_support_px:
        return None
    k = max(min_support_px, int(0.05 * n_valid))
    if k > n_valid:
        k = n_valid
    kth = k - 1
    partitioned = np.partition(valid_depths, kth)
    return float(partitioned[kth])


def _beyond_band_near_mm(valid_depths, band_mm: float, min_support_px: int) -> float:
    """Support-backed near depth (mm) of the pixels beyond ``band_mm``; inf if too few.

    The netting mute (2026-11-30) ignores the mesh over the lens, which reads
    at 0.35-0.65 m, and keeps slowing for the open part of the view: the
    same k-th-smallest estimate and support floor as the corridor reading
    (_corridor_near_distance_mm), over the pixels farther than the band.
    Fewer supported pixels than the floor means nothing measurable beyond
    the band (inf), as for a clear corridor.
    """
    import numpy as np
    far = valid_depths[valid_depths > band_mm] if getattr(valid_depths, "size", 0) else valid_depths
    near = _corridor_near_distance_mm(np.asarray(far), min_support_px)
    return float("inf") if near is None else float(near)


def _mask_person_boxes(band, person_boxes, y0: int, h: int, w: int,
                       margin_m: float):
    """Remove person pixels from the corridor band. Pure; returns a new array
    when it masks anything and never writes into ``band``.

    ``person_boxes`` holds ``(bbox, z_m)`` pairs: bbox normalised
    (xmin, ymin, xmax, ymax) on the full frame, z_m the person's range (0.0
    when unknown). ``y0`` is the band's first row in the full frame.

    ``margin_m > 0``: inside each box only pixels at or beyond
    ``z_m - margin_m`` are zeroed, so an obstacle between the robot and the
    person stays in the corridor. A person with ``z_m <= 0`` is not masked.
    ``margin_m <= 0``: the whole box is zeroed (behaviour before 2026-09-26).
    Zeroed pixels fail the ``> min_depth_mm`` validity test.
    """
    out = band
    copied = False
    band_h = band.shape[0]
    for bbox, z_m in person_boxes:
        bx1, by1, bx2, by2 = bbox
        px1 = max(0, int(bx1 * w))
        px2 = min(w, int(bx2 * w))
        py1 = max(0, int(by1 * h) - y0)
        py2 = min(band_h, int(by2 * h) - y0)
        if not (py1 < py2 and px1 < px2):
            continue
        if margin_m > 0.0 and z_m <= 0.0:
            continue
        if not copied:
            out = band.copy()
            copied = True
        region = out[py1:py2, px1:px2]
        if margin_m > 0.0:
            region[region >= max(0.0, (z_m - margin_m) * 1000.0)] = 0
        else:
            region[...] = 0
    return out


_SPECKLE_FILTER_UNAVAILABLE_LOGGED = False
_SPECKLE_BIN_MM = 100.0


def _drop_unsupported_near_pixels(depths, valid_mask, slow_mm: float,
                                  window_px: int, min_neighbours: int):
    """Drop near pixels that no nearby surface agrees with. Pure.

    Near = ``valid_mask`` and ``depths <= slow_mm``. A near pixel stays only
    when at least ``min_neighbours`` near pixels (itself included) in the
    ``window_px`` x ``window_px`` box around it lie within one 100 mm depth
    bin of its own. False stereo matches are sparse and have random depths,
    so they have few agreeing neighbours; a real surface, even a woven
    wire fence with holes, agrees with itself. Far pixels are never
    touched. Returns ``(kept_mask, dropped_px)``. ``min_neighbours <= 0``
    or no OpenCV returns the mask unchanged.

    Cost: one uint8 box filter per occupied depth bin over the bounding box
    of the near pixels (about 7 ms per frame on the Pi 5 for a band-wide
    speckle field).
    """
    global _SPECKLE_FILTER_UNAVAILABLE_LOGGED
    if min_neighbours <= 0 or window_px <= 0:
        return valid_mask, 0
    import numpy as np
    near = valid_mask & (depths <= slow_mm)
    ys, xs = np.nonzero(near)
    if ys.size == 0:
        return valid_mask, 0
    try:
        import cv2
    except ImportError:
        if not _SPECKLE_FILTER_UNAVAILABLE_LOGGED:
            _SPECKLE_FILTER_UNAVAILABLE_LOGGED = True
            logger.warning("Corridor speckle filter disabled: OpenCV not importable")
        return valid_mask, 0
    half = int(window_px) // 2
    h, w = depths.shape
    y0 = max(0, int(ys.min()) - half)
    y1 = min(h, int(ys.max()) + half + 1)
    x0 = max(0, int(xs.min()) - half)
    x1 = min(w, int(xs.max()) + half + 1)
    ly = ys - y0
    lx = xs - x0
    bins = (depths[ys, xs] // _SPECKLE_BIN_MM).astype(np.int32)
    present = np.unique(bins)
    ksize = (int(window_px), int(window_px))
    # A 13 x 13 window holds at most 169 pixels, so uint8 sums cannot
    # overflow for windows up to 15 x 15 (225).
    indicator = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
    per_bin = {}
    for k in present:
        indicator[:] = 0
        sel = bins == k
        indicator[ly[sel], lx[sel]] = 1
        per_bin[int(k)] = cv2.boxFilter(indicator, -1, ksize, normalize=False,
                                        borderType=cv2.BORDER_CONSTANT)
    agree = np.zeros(ys.size, dtype=np.int32)
    for k in present:
        sel = np.nonzero(bins == k)[0]
        py = ly[sel]
        px = lx[sel]
        for kk in (int(k) - 1, int(k), int(k) + 1):
            counts = per_bin.get(kk)
            if counts is not None:
                agree[sel] += counts[py, px]
    bad = agree < int(min_neighbours)
    dropped = int(bad.sum())
    if dropped == 0:
        return valid_mask, 0
    kept = valid_mask.copy()
    kept[ys[bad], xs[bad]] = False
    return kept, dropped


def _corridor_min_support_px(min_px: int, min_frac: float, corridor_pixel_count: int) -> int:
    """Pixels of near support a corridor estimate needs: max(min_px, min_frac * corridor).

    Pure helper so the rule is unit-testable without a device.
    """
    frac_px = int(max(0.0, float(min_frac)) * max(0, int(corridor_pixel_count)))
    return max(int(min_px), frac_px)


# Person-range sampler (2026-09-20). OAK-D Lite is PASSIVE stereo; outdoors
# only 5-10 percent of depth pixels are valid. See FollowMeConfig comments
# next to depth_ema_alpha for the three field failures this replaces.
_PERSON_DEPTH_EDGE_EPS = 0.01
_VISION_RATE_WINDOW_S = 2.0
_HAND_DETECT_WINDOW_S = 1.0
_VISION_YIELD_S = 0.001


@dataclass(frozen=True)
class PersonDepthSample:
    """Stereo person-range sample. z_m is 0.0 whenever depth_status != "ok"."""
    x_m: float = 0.0
    z_m: float = 0.0
    depth_status: str = "no_frame"  # "ok" | "no_support" | "height_veto" | "far_veto" | "ambiguous" | "no_frame"
    depth_valid_px: int = 0
    depth_roi_px: int = 0
    z_stereo_m: float = 0.0
    z_height_m: float = 0.0
    z_spread_m: float = 0.0


def _record_event_ts(times: list, now: float, window_s: float = _VISION_RATE_WINDOW_S) -> None:
    """Append ``now`` and drop samples older than the moving-rate window."""
    times.append(now)
    cutoff = now - window_s
    n_drop = 0
    for t in times:
        if t < cutoff:
            n_drop += 1
        else:
            break
    if n_drop:
        del times[:n_drop]


def _window_rate(times, now: float, window_s: float = _VISION_RATE_WINDOW_S) -> float:
    """Events-per-second over the last ``window_s`` seconds (count / window)."""
    cutoff = now - window_s
    n = 0
    for t in times:
        ts = t[0] if isinstance(t, tuple) else t
        if ts >= cutoff:
            n += 1
    return n / window_s if window_s > 0.0 else 0.0


def _window_mean(samples, index: int, now: float, window_s: float = _VISION_RATE_WINDOW_S) -> float:
    """Mean of ``sample[index]`` over samples with ts in the last ``window_s``."""
    cutoff = now - window_s
    total = 0.0
    n = 0
    for sample in samples:
        if sample[0] >= cutoff:
            total += float(sample[index])
            n += 1
    return total / n if n else 0.0


def _record_windowed(samples: list, item: tuple, window_s: float) -> None:
    """Append a (ts, ...) sample and drop entries older than ``window_s``."""
    samples.append(item)
    cutoff = item[0] - window_s
    n_drop = 0
    for sample in samples:
        if sample[0] < cutoff:
            n_drop += 1
        else:
            break
    if n_drop:
        del samples[:n_drop]


def _color_stall_check(
    now: float,
    session_start_ts: float,
    fresh_ts: float | None,
    cfg,
) -> tuple[bool, float]:
    """Decide whether a colour-stream stall should end the OAK session.

    Returns ``(restart_now, stalled_for_s)``. ``stalled_for_s`` is the age
    of the last fresh NN packet, or the session age when none has arrived.

    Disabled when ``color_stall_restart_s <= 0``. Otherwise the reference
    time is ``max(fresh_ts or 0.0, session_start_ts + warmup)``: a session
    that has never produced a fresh packet restarts at
    ``session_start + warmup + restart_s``, and a later stall restarts
    ``restart_s`` after its last fresh packet, never inside the warm-up.

    The retry cap is not decided here. The reader keeps the restart times.
    """
    restart_s = 5.0
    warmup_s = 10.0
    if cfg is not None:
        restart_s = float(getattr(cfg, "color_stall_restart_s", 5.0))
        warmup_s = float(getattr(cfg, "color_stall_warmup_s", 10.0))
    return _stream_stall_check(now, session_start_ts, fresh_ts, restart_s, warmup_s)


def _stream_stall_check(
    now: float,
    session_start_ts: float,
    fresh_ts: float | None,
    restart_s: float,
    warmup_s: float,
) -> tuple[bool, float]:
    """Shared stall rule of the colour and IMU watchdogs.

    See ``_color_stall_check``: ``restart_s <= 0`` disables; the reference
    is ``max(fresh_ts or 0.0, session_start_ts + warmup_s)``.
    """
    if fresh_ts:
        stalled_for_s = now - fresh_ts
    else:
        stalled_for_s = now - session_start_ts
    if restart_s <= 0.0:
        return False, stalled_for_s
    reference = max(fresh_ts or 0.0, session_start_ts + warmup_s)
    return (now - reference) >= restart_s, stalled_for_s


def _imu_stall_check(
    now: float,
    session_start_ts: float,
    msg_ts: float | None,
    cfg,
) -> tuple[bool, float]:
    """Decide whether an IMU-stream stall should end the OAK session.

    Same rule as ``_color_stall_check``, with ``imu_stall_restart_s`` and
    ``imu_stall_warmup_s``. ``msg_ts`` is the last IMU message of THIS
    session. Depth freshness, the "never delivered" case and the budget are
    decided by the reader (``OakDepthReader._imu_stall_after_poll``).
    """
    restart_s = 10.0
    warmup_s = 10.0
    if cfg is not None:
        restart_s = float(getattr(cfg, "imu_stall_restart_s", 10.0))
        warmup_s = float(getattr(cfg, "imu_stall_warmup_s", 10.0))
    return _stream_stall_check(now, session_start_ts, msg_ts, restart_s, warmup_s)


def _depth_stall_check(
    now: float,
    session_start_ts: float,
    recv_ts: float | None,
    cfg,
) -> tuple[bool, float]:
    """Decide whether a depth-stream stall should end the OAK session.

    Same rule as ``_color_stall_check``, with ``depth_stall_restart_s`` and
    ``depth_stall_warmup_s``. ``recv_ts`` is the last depth frame received
    in THIS session (quality rejects included). Detection freshness and the
    budget are decided by the reader (``OakDepthReader._depth_stall_after_poll``).
    """
    restart_s = 5.0
    warmup_s = 10.0
    if cfg is not None:
        restart_s = float(getattr(cfg, "depth_stall_restart_s", 5.0))
        warmup_s = float(getattr(cfg, "depth_stall_warmup_s", 10.0))
    return _stream_stall_check(now, session_start_ts, recv_ts, restart_s, warmup_s)


def vision_loop_sleep_s(period: float, elapsed: float, deadline_flag: bool) -> float:
    """Seconds to sleep at the end of a vision-loop iteration.

    When ``deadline_flag`` is True, sleep only the remainder of the period so
    work + sleep ≈ period (2026-09-20 field runs: an unconditional 67 ms
    sleep after ~60 ms of work collapsed det_fps to ~8 Hz). When elapsed
    already meets or exceeds the period, yield ``_VISION_YIELD_S`` rather
    than busy-spinning. When ``deadline_flag`` is False, keep the old
    unconditional sleep of ``period``.
    """
    if not deadline_flag:
        return float(period)
    remaining = float(period) - float(elapsed)
    if remaining <= 0.0:
        return _VISION_YIELD_S
    return remaining


def _nn_msg_latency_s(msg) -> float | None:
    """Host age of an NN/detection message, or None if no usable timestamp.

    DepthAI NNData / ImgDetections expose getTimestamp() as a host-synced
    timedelta on this stack (see tools/perf/oak_timing_probe.py). Device
    timestamps (getTimestampDevice) are on the device clock and cannot be
    subtracted from time.monotonic(). If getTimestamp is missing, or the
    implied age is negative / implausibly large (wrong time base), latency
    is omitted.
    """
    getter = getattr(msg, "getTimestamp", None)
    if not callable(getter):
        return None
    try:
        ts = getter()
    except Exception:
        return None
    if ts is None:
        return None
    try:
        ts_s = float(ts.total_seconds()) if hasattr(ts, "total_seconds") else float(ts)
    except (TypeError, ValueError):
        return None
    age = time.monotonic() - ts_s
    if age < 0.0 or age > 5.0:
        return None
    return age


def _nn_msg_capture_ts(msg) -> float | None:
    """Host-synced capture time in seconds, or None if unusable.

    Same ``getTimestamp()`` conversion as ``_nn_msg_latency_s`` (timedelta
    ``total_seconds()``, otherwise ``float``). No 5 s plausibility cap: a
    frozen NN input frame must keep its old capture time so the age grows
    (2026-09-25, CAM_A stalled and the last person list was re-served for
    40 min). A value more than 0.5 s in the future is rejected — that is
    the wrong time base, not a real capture.
    """
    getter = getattr(msg, "getTimestamp", None)
    if not callable(getter):
        return None
    try:
        ts = getter()
    except Exception:
        return None
    if ts is None:
        return None
    try:
        ts_s = float(ts.total_seconds()) if hasattr(ts, "total_seconds") else float(ts)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(ts_s):
        return None
    if time.monotonic() - ts_s < -0.5:
        return None
    return ts_s


def _nn_msg_sequence_num(msg) -> int | None:
    """``msg.getSequenceNum()`` as an int, or None if the message has none."""
    getter = getattr(msg, "getSequenceNum", None)
    if not callable(getter):
        return None
    try:
        seq = getter()
    except Exception:
        return None
    if seq is None:
        return None
    try:
        return int(seq)
    except (TypeError, ValueError):
        return None


def sample_person_depth(
    bbox,
    depth_frame,
    fx: float,
    cx_principal: float,
    *,
    person_depth_sample_min_m: float = 0.30,
    person_depth_sample_max_m: float = 9.0,
    person_depth_min_valid_px: int = 12,
    person_depth_min_valid_frac: float = 0.02,
    person_assumed_height_m: float = 1.75,
    person_depth_height_veto_ratio: float = 0.0,
    person_depth_fullheight_max_m: float = 3.5,
    person_depth_max_spread_m: float = 1.0,
    detect_camera_vfov_deg: float = 42.13,
) -> PersonDepthSample:
    """Torso-band stereo range for a person bbox. Pure; no device I/O.

    ROI is the torso band (inner 50 percent of width, 20-55 percent of
    height from the top). If the box touches the left frame edge the
    horizontal ROI shifts to the right half of the box (50-90 percent of
    width); if it touches the right edge, 10-50 percent — erosion only
    moves the sample window, it discards nothing. Valid pixels use
    (person_depth_sample_min_m, person_depth_sample_max_m), NOT
    FollowMeConfig.min_distance_m / max_distance_m, so a person at 0.4 m
    or 6.0-6.5 m is not discarded. z_height_m is a diagnostic (never a
    source of z). The too-close height veto is off unless
    person_depth_height_veto_ratio > 0.

    depth_status (z_m is 0.0 unless "ok"; downstream treats any other
    value as unknown):
      "ok"          stereo median with enough support
      "no_support"  too few valid stereo pixels in the ROI
      "height_veto" too-close vs bbox height (only if the ratio is > 0)
      "far_veto"    box clipped top AND bottom, z_stereo above
                    person_depth_fullheight_max_m — background past a
                    close person (impossible-far; safe direction)
      "ambiguous"   p75-p25 too large; ROI holds two surfaces
      "no_frame"    no depth frame, or the sampler raised
    """
    import numpy as np

    xmin, ymin, xmax, ymax = (
        float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3]),
    )
    bbox_w = xmax - xmin
    bbox_h = ymax - ymin

    # Same VFOV convention as DetectionFilter Rule 3: implied_h =
    # bbox_h * z * 2 * tan(vfov/2), so z_height = assumed_h / (bbox_h * 2 * tan).
    top_bottom_clipped = (
        ymin <= _PERSON_DEPTH_EDGE_EPS or ymax >= (1.0 - _PERSON_DEPTH_EDGE_EPS)
    )
    if (not top_bottom_clipped) and bbox_h > 0.0 and detect_camera_vfov_deg > 0.0:
        z_height_m = float(person_assumed_height_m) / (
            bbox_h * 2.0 * math.tan(math.radians(float(detect_camera_vfov_deg)) / 2.0)
        )
    else:
        z_height_m = 0.0

    def _result(
        *,
        status: str,
        x_m: float = 0.0,
        z_m: float = 0.0,
        valid_px: int = 0,
        roi_px: int = 0,
        z_stereo_m: float = 0.0,
        z_spread_m: float = 0.0,
    ) -> PersonDepthSample:
        return PersonDepthSample(
            x_m=float(x_m),
            z_m=float(z_m),
            depth_status=status,
            depth_valid_px=int(valid_px),
            depth_roi_px=int(roi_px),
            z_stereo_m=float(z_stereo_m),
            z_height_m=float(z_height_m),
            z_spread_m=float(z_spread_m),
        )

    if depth_frame is None:
        return _result(status="no_frame")

    frame = np.asarray(depth_frame)
    if frame.ndim < 2 or frame.shape[0] <= 0 or frame.shape[1] <= 0:
        return _result(status="no_support")

    dh, dw = int(frame.shape[0]), int(frame.shape[1])

    left_edge = xmin <= _PERSON_DEPTH_EDGE_EPS
    right_edge = xmax >= (1.0 - _PERSON_DEPTH_EDGE_EPS)
    if left_edge and not right_edge:
        # Box against the left edge: sample the right half of the box.
        x0_n = xmin + 0.50 * bbox_w
        x1_n = xmin + 0.90 * bbox_w
    elif right_edge and not left_edge:
        # Box against the right edge: sample the left half of the box.
        x0_n = xmin + 0.10 * bbox_w
        x1_n = xmin + 0.50 * bbox_w
    else:
        x0_n = xmin + 0.25 * bbox_w
        x1_n = xmin + 0.75 * bbox_w
    y0_n = ymin + 0.20 * bbox_h
    y1_n = ymin + 0.55 * bbox_h

    x0d = max(0, min(dw, int(x0_n * dw)))
    x1d = max(0, min(dw, int(x1_n * dw)))
    y0d = max(0, min(dh, int(y0_n * dh)))
    y1d = max(0, min(dh, int(y1_n * dh)))
    if x1d <= x0d:
        x1d = min(dw, x0d + 1)
    if y1d <= y0d:
        y1d = min(dh, y0d + 1)

    roi = frame[y0d:y1d, x0d:x1d]
    roi_px = int(roi.size)
    min_mm = int(float(person_depth_sample_min_m) * 1000.0)
    max_mm = int(float(person_depth_sample_max_m) * 1000.0)
    if roi_px <= 0:
        return _result(status="no_support", roi_px=0)

    valid = roi[(roi > min_mm) & (roi < max_mm)]
    valid_px = int(valid.size)
    z_stereo_m = 0.0
    z_spread_m = 0.0
    if valid_px > 0:
        z_stereo_m = float(np.median(valid)) / 1000.0
        p25, p75 = np.percentile(valid, [25.0, 75.0])
        z_spread_m = (float(p75) - float(p25)) / 1000.0

    min_px = int(person_depth_min_valid_px)
    min_frac_px = float(person_depth_min_valid_frac) * float(roi_px)
    if valid_px < min_px or valid_px < min_frac_px:
        return _result(
            status="no_support",
            valid_px=valid_px,
            roi_px=roi_px,
            z_stereo_m=z_stereo_m,
            z_spread_m=z_spread_m,
        )

    ratio = float(person_depth_height_veto_ratio)
    if (
        ratio > 0.0
        and z_height_m > 0.0
        and z_stereo_m < ratio * z_height_m
    ):
        return _result(
            status="height_veto",
            valid_px=valid_px,
            roi_px=roi_px,
            z_stereo_m=z_stereo_m,
            z_spread_m=z_spread_m,
        )

    # H2b: both-edges clip + stereo farther than a full-height adult can be.
    fullheight_max_m = float(person_depth_fullheight_max_m)
    both_clipped = (
        ymin <= _PERSON_DEPTH_EDGE_EPS and ymax >= (1.0 - _PERSON_DEPTH_EDGE_EPS)
    )
    if (
        fullheight_max_m > 0.0
        and both_clipped
        and z_stereo_m > fullheight_max_m
    ):
        return _result(
            status="far_veto",
            valid_px=valid_px,
            roi_px=roi_px,
            z_stereo_m=z_stereo_m,
            z_spread_m=z_spread_m,
        )

    # H2c: two surfaces in the ROI; the median is not a measurement.
    spread_cap = max(
        float(person_depth_max_spread_m),
        0.35 * z_stereo_m,
    )
    if z_spread_m > spread_cap:
        return _result(
            status="ambiguous",
            valid_px=valid_px,
            roi_px=roi_px,
            z_stereo_m=z_stereo_m,
            z_spread_m=z_spread_m,
        )

    z_m = z_stereo_m
    x_m = 0.0
    if fx > 0.0 and z_m > 0.0:
        # ROI-independent bbox centre, same pinhole projection as before.
        cx_d = int(((xmin + xmax) / 2.0) * dw)
        x_m = ((float(cx_d) - float(cx_principal)) / float(fx)) * z_m
    return _result(
        status="ok",
        x_m=x_m,
        z_m=z_m,
        valid_px=valid_px,
        roi_px=roi_px,
        z_stereo_m=z_stereo_m,
        z_spread_m=z_spread_m,
    )


class _CorridorPersistence:
    """Report max(current, last persistence_polls-1 corridor estimates).

    A single-poll phantom cannot lower the distance. A genuine approaching
    obstacle is delayed by at most (persistence_polls - 1) polls (~66 ms at
    15 Hz). Applied ONLY to the corridor estimate, before the YOLO
    safety-tier override — a stop-tier detection must stay immediate.
    """

    def __init__(self, persistence_polls: int = 2) -> None:
        self._persistence_polls = max(1, int(persistence_polls))
        self._prev: list[float] = []

    def reset(self) -> None:
        self._prev.clear()

    def update(self, current_mm: float) -> float:
        reported = float(current_mm) if not self._prev else max(float(current_mm), *self._prev)
        keep = self._persistence_polls - 1
        if keep <= 0:
            self._prev = []
        else:
            self._prev.append(float(current_mm))
            extra = len(self._prev) - keep
            if extra > 0:
                del self._prev[:extra]
        return reported


@dataclass
class _DepthState:
    min_distance_m: float = float("inf")
    timestamp: float = 0.0
    stats: DepthStats = field(default_factory=DepthStats)
    raw_frame: object = None  # numpy uint16 array or None
    confidence_frame: object = None  # numpy uint8 RAW8 confidenceMap or None
    confidence_ts: float = 0.0


@dataclass
class _DetectionState:
    persons: list[PersonDetection]
    timestamp: float = 0.0


@dataclass
class _RgbState:
    frame: object = None  # numpy BGR array or None
    timestamp: float = 0.0


@dataclass
class _HandState:
    hand_data: HandData | None = None
    timestamp: float = 0.0


@dataclass
class _ImuState:
    ax_mss: float = 0.0  # m/s²
    ay_mss: float = 0.0
    az_mss: float = 0.0
    gx_rads: float = 0.0  # rad/s
    gy_rads: float = 0.0
    gz_rads: float = 0.0
    timestamp: float = 0.0
    device_timestamp_s: float = 0.0
    # Producer-side unscaled cumulative free yaw (rad). Consumers apply scale once.
    cum_yaw_x_rad: float = 0.0
    cum_yaw_y_rad: float = 0.0
    cum_yaw_z_rad: float = 0.0
    cum_yaw_grav_rad: float = 0.0
    yaw_generation: int = 0
    producer_packets_integrated: int = 0
    producer_integrated_time_s: float = 0.0
    last_integrated_device_ts_s: float = 0.0
    # Stationary detector / zero-velocity update (see ImuYawProducer).
    # zupt_active means the producer deliberately froze cum for this sample, so
    # a consumer must report a yaw rate of 0 to stay consistent with the
    # frozen heading.
    stationary: bool = False
    zupt_active: bool = False
    # Producer's TRACKED gyro bias (dps) — diverges from the reader's boot
    # calibration copy once stationary tracking has adapted it. See
    # OakImuReader.read, which now sources body-rate bias from here.
    bias_gx_dps: float = 0.0
    bias_gy_dps: float = 0.0
    bias_gz_dps: float = 0.0
    # Producer packet cadence (avg seconds/packet) — used by OakImuReader to
    # bound how long the "duplicate read" branch may report a live rate.
    producer_cadence_avg_s: float = 0.0


@dataclass
class _ImuMetrics:
    """Lightweight IMU observability counters.

    Packet-loss proof uses integrated vs received, gap/backlog drops, and
    drain-batch size stats — never a manufactured coalesced=0, and never
    claims of DepthAI host-queue occupancy or overwrite count (those are
    not exposed by nonblocking tryGet).
    """
    # Successfully tryGet'd host queue messages (all are consumed/batched).
    queue_msgs_received: int = 0
    queue_msgs_consumed: int = 0
    # Always 0: drained messages are not dropped. Nonblocking DepthAI overwrite
    # loss is not observable through this API — do not invent a drop count.
    queue_msgs_dropped: int = 0
    queue_drain_count: int = 0
    packets_received: int = 0  # drained/parsed from host queue (batch total)
    packets_parsed: int = 0    # successfully converted to ImuPacket
    packets_consumed: int = 0  # alias of integrated delta (compat)
    # Selection-mode drops (legacy "latest"/"bounded"). Lossless path never
    # increments this — it stays 0 by structure, not by forcing assignment.
    packets_coalesced: int = 0
    packets_integrated: int = 0
    packets_duplicate: int = 0
    packets_regressed: int = 0
    packets_restart: int = 0
    packets_gap_freeze: int = 0
    packets_invalid_ts: int = 0
    packets_backlog_dropped: int = 0
    last_batch_packets: int = 0
    last_drain_msgs: int = 0
    host_queue_max_size: int = IMU_HOST_QUEUE_MAX_SIZE
    host_queue_blocking: bool = IMU_HOST_QUEUE_BLOCKING
    # Drain-batch observability: messages successfully drained per poll.
    # NOT host-queue occupancy, NOT overwrite count, NOT overflow proof.
    drain_batch_high_water_msgs: int = 0
    drain_batch_large_events: int = 0      # drain size >= large frac of maxSize
    drain_batch_full_size_events: int = 0  # drain size >= maxSize (interesting only)
    cadence_samples: int = 0
    cadence_last_s: float = 0.0
    cadence_min_s: float = 0.0
    cadence_max_s: float = 0.0
    cadence_avg_s: float = 0.0
    error_count: int = 0
    first_error_ts: float = 0.0
    last_error_ts: float = 0.0
    last_error_msg: str = ""
    warning_emits: int = 0


@dataclass
class ObjectDetection:
    """Single detection from YOLOv8 (or MobileNet) with spatial coordinates."""
    label: int
    label_name: str
    confidence: float
    x_m: float        # lateral offset in metres (positive = right of robot)
    z_m: float        # forward distance in metres
    bbox: tuple       # (xmin, ymin, xmax, ymax) normalised 0-1
    safety_tier: str  # "stop", "slow", or "log"
    depth_status: str = "ok"  # person-sampler status; default "ok" for device-spatial paths


@dataclass
class _AllDetsState:
    detections: list  # list[ObjectDetection]
    timestamp: float = 0.0


# ─────────────────────────────────────────────────────────────────────────────
# Host-side tracklet layer (IoU + constant-velocity Kalman)
#
# The OAK device's on-device ObjectTracker emits stable track_ids, but the
# host-side YOLOv8 NeuralNetwork parse path and the raw SpatialDetectionNetwork
# path do not. This pure-numpy layer assigns stable, monotonic track_ids to
# person detections on those paths so follow_me can lock onto one person across
# frames / brief occlusions instead of falling back to "closest by depth".
# Zero new dependencies — hand-rolled constant-velocity Kalman.
# ─────────────────────────────────────────────────────────────────────────────

# Monotonic, process-global track-id source. Never reused, even across tracker
# resets, so a re-acquired target always gets a fresh id (matches the "new id
# after target absent > max_age" contract).
_track_id_lock = threading.Lock()
_track_id_counter = 0


def _next_track_id() -> int:
    global _track_id_counter
    with _track_id_lock:
        _track_id_counter += 1
        return _track_id_counter


def _iou(a, b) -> float:
    """Intersection-over-union of two (xmin, ymin, xmax, ymax) boxes."""
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1 = max(ax1, bx1); iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2); iy2 = min(ay2, by2)
    iw = max(0.0, ix2 - ix1); ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


class Tracklet:
    """One tracked person — constant-velocity Kalman over bbox state.

    State vector ``x = [cx, cy, w, h, vx, vy]`` (bbox centre, size, centre
    velocity). Measurements observe ``[cx, cy, w, h]``; ``vx, vy`` are inferred.
    """

    def __init__(self, track_id: int, bbox) -> None:
        import numpy as np
        cx, cy, w, h = self._bbox_to_z(bbox)
        self.track_id = track_id
        self.x = np.array([cx, cy, w, h, 0.0, 0.0], dtype=float)
        self.P = np.eye(6, dtype=float) * 10.0
        # Constant-velocity transition: centre advances by its velocity each step.
        self.F = np.eye(6, dtype=float)
        self.F[0, 4] = 1.0
        self.F[1, 5] = 1.0
        # Measurement matrix: observe [cx, cy, w, h].
        self.H = np.zeros((4, 6), dtype=float)
        self.H[0, 0] = self.H[1, 1] = self.H[2, 2] = self.H[3, 3] = 1.0
        self.Q = np.eye(6, dtype=float) * 1e-3   # process noise
        self.R = np.eye(4, dtype=float) * 1e-2   # measurement noise
        self.hits = 1
        self.age = 1
        self.time_since_update = 0
        # Last measured depth (m) of the detection this tracklet matched; None
        # until a caller supplies depths. Used by the association depth gate.
        self.last_depth: float | None = None

    @staticmethod
    def _bbox_to_z(bbox):
        x1, y1, x2, y2 = bbox
        return (x1 + x2) * 0.5, (y1 + y2) * 0.5, (x2 - x1), (y2 - y1)

    def predicted_bbox(self):
        """Bbox implied by the current (already-predicted) state."""
        cx, cy, w, h = self.x[0], self.x[1], self.x[2], self.x[3]
        w = max(0.0, w); h = max(0.0, h)
        return (cx - w * 0.5, cy - h * 0.5, cx + w * 0.5, cy + h * 0.5)

    def predict(self) -> None:
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.age += 1
        self.time_since_update += 1

    def update(self, bbox) -> None:
        import numpy as np
        z = np.array(self._bbox_to_z(bbox), dtype=float)
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ self.H) @ self.P
        self.hits += 1
        self.time_since_update = 0


class TrackletTracker:
    """Greedy-IoU + Kalman multi-object tracker for person bboxes.

    ``update(detections)`` takes a list of ``(xmin, ymin, xmax, ymax)`` bboxes
    (normalised 0-1) and returns a parallel list of ``Optional[int]`` track_ids:
    the confirmed id for a detection matched to (or that grew into) a confirmed
    tracklet, else ``None``. A tracklet is confirmed only after ``min_hits``
    hits, so transient / first-seen detections report ``None`` — keeping the
    None path identical to today's untracked behaviour.

    After the greedy IoU pass, unmatched CONFIRMED tracklets may still match
    unmatched detections by centre-distance. Narrow boxes at range plus
    detection gaps plus ego yaw drop IoU to 0 between consecutive boxes of
    the same person (2026-09-20 run). Disabled when ``center_gate_min`` and
    ``center_gate_width_mult`` are both 0 (the constructor default, so
    existing callers are unchanged). Ambiguous gates — two detections in one
    tracklet's gate, or one detection in two tracklets' gates — are not
    matched, so two people side by side cannot swap ids. Tentative
    tracklets never use the fallback.
    """

    def __init__(
        self,
        iou_threshold: float = 0.3,
        min_hits: int = 3,
        max_age: int = 15,
        depth_gate_m: float = 0.0,
        depth_gate_growth_m_per_frame: float = 0.0,
        center_gate_min: float = 0.0,
        center_gate_width_mult: float = 0.0,
    ) -> None:
        self._iou_threshold = float(iou_threshold)
        self._min_hits = int(min_hits)
        self._max_age = int(max_age)
        # Depth gate on association (2026-09-19). A detection may only match a
        # tracklet when |depth − tracklet.last_depth| <= gate + growth × missed
        # frames. Without it a closer occluder's bigger box can inherit the
        # operator's id purely on IoU, and the id then LIES to follow_me.
        # 0.0 (the constructor default) disables it: bbox-only behaviour, so
        # callers that pass no depths are unchanged.
        self._depth_gate_m = max(0.0, float(depth_gate_m))
        self._depth_gate_growth = max(0.0, float(depth_gate_growth_m_per_frame))
        # Centre-distance fallback (2026-09-20). 0.0 on both knobs disables
        # it, so existing callers and tests keep bbox-IoU-only association.
        self._center_gate_min = max(0.0, float(center_gate_min))
        self._center_gate_width_mult = max(0.0, float(center_gate_width_mult))
        self._tracklets: list[Tracklet] = []

    @property
    def tracklets(self) -> list:
        return self._tracklets

    def _depth_ok(self, t: "Tracklet", depth) -> bool:
        if self._depth_gate_m <= 0.0 or depth is None or t.last_depth is None:
            return True
        d = float(depth)
        if d <= 0.0:
            return True  # no depth measurement → cannot gate
        # time_since_update is already >= 1 here (predict() ran this frame);
        # each ADDITIONAL missed frame widens the gate.
        missed = max(0, int(t.time_since_update) - 1)
        tol = self._depth_gate_m + self._depth_gate_growth * missed
        return abs(d - t.last_depth) <= tol

    def _fallback_enabled(self) -> bool:
        return self._center_gate_min > 0.0 or self._center_gate_width_mult > 0.0

    def _centre_ok(self, t: "Tracklet", det_bbox, depth) -> bool:
        """Centre-distance fallback gate. Tentative tracklets never match here."""
        if t.hits < self._min_hits:
            return False
        pb = t.predicted_bbox()
        cx_p, cy_p, w_p, h_p = Tracklet._bbox_to_z(pb)
        cx_d, cy_d, w_d, h_d = Tracklet._bbox_to_z(det_bbox)
        center_gate = max(
            self._center_gate_min,
            self._center_gate_width_mult * max(w_p, w_d),
        )
        if abs(cx_d - cx_p) > center_gate:
            return False
        if abs(cy_d - cy_p) > 0.5 * max(h_p, h_d):
            return False
        if h_p > 0.0:
            ratio = h_d / h_p
            if ratio < 0.6 or ratio > 1.67:
                return False
        return self._depth_ok(t, depth)

    def update(self, detections, depths=None):
        """Advance the tracker one frame; return parallel list of Optional[int].

        ``depths`` (optional) is a list parallel to ``detections`` of forward
        distance in metres (``None`` / ``<= 0`` = unknown). When supplied and
        the depth gate is enabled, association additionally requires depth
        continuity (see ``_depth_ok``).
        """
        # 1. Predict every existing tracklet forward one frame.
        for t in self._tracklets:
            t.predict()

        n_det = len(detections)
        assigned = [None] * n_det  # track_id (or None) per detection
        if depths is None or len(depths) != n_det:
            depths = [None] * n_det

        # 2. Greedy IoU matching: predicted tracklet bbox vs new detections.
        unmatched_tracklets = set(range(len(self._tracklets)))
        unmatched_dets = set(range(n_det))
        if self._tracklets and n_det:
            pairs = []
            for ti, t in enumerate(self._tracklets):
                pb = t.predicted_bbox()
                for di in range(n_det):
                    iou = _iou(pb, detections[di])
                    if iou >= self._iou_threshold and self._depth_ok(t, depths[di]):
                        pairs.append((iou, ti, di))
            pairs.sort(reverse=True)  # highest IoU first
            for iou, ti, di in pairs:
                if ti in unmatched_tracklets and di in unmatched_dets:
                    self._tracklets[ti].update(detections[di])
                    unmatched_tracklets.discard(ti)
                    unmatched_dets.discard(di)
                    t = self._tracklets[ti]
                    if depths[di] is not None and float(depths[di]) > 0.0:
                        t.last_depth = float(depths[di])
                    if t.hits >= self._min_hits:
                        assigned[di] = t.track_id

        # 2b. Centre-distance fallback for still-unmatched CONFIRMED tracklets
        #     (2026-09-20). IoU is 0 when a narrow box jumps across the frame
        #     during a detection gap + ego yaw; without this pass a new id is
        #     minted and follow_me treats the operator as a different person.
        #     Ambiguous gates (one tracklet ↔ many dets, or one det ↔ many
        #     tracklets) are not matched — two people side by side must not
        #     swap ids.
        if (
            self._fallback_enabled()
            and unmatched_tracklets
            and unmatched_dets
        ):
            cand_pairs = []
            for ti in unmatched_tracklets:
                t = self._tracklets[ti]
                for di in unmatched_dets:
                    if self._centre_ok(t, detections[di], depths[di]):
                        cand_pairs.append((ti, di))
            t_count: dict = {}
            d_count: dict = {}
            for ti, di in cand_pairs:
                t_count[ti] = t_count.get(ti, 0) + 1
                d_count[di] = d_count.get(di, 0) + 1
            for ti, di in cand_pairs:
                if t_count[ti] != 1 or d_count[di] != 1:
                    continue
                if ti not in unmatched_tracklets or di not in unmatched_dets:
                    continue
                self._tracklets[ti].update(detections[di])
                unmatched_tracklets.discard(ti)
                unmatched_dets.discard(di)
                t = self._tracklets[ti]
                if depths[di] is not None and float(depths[di]) > 0.0:
                    t.last_depth = float(depths[di])
                if t.hits >= self._min_hits:
                    assigned[di] = t.track_id

        # 3. Unmatched detections become new tentative tracklets (report None
        #    until they reach min_hits).
        for di in unmatched_dets:
            t = Tracklet(_next_track_id(), detections[di])
            if depths[di] is not None and float(depths[di]) > 0.0:
                t.last_depth = float(depths[di])
            self._tracklets.append(t)
            if t.hits >= self._min_hits:  # only true if min_hits <= 1
                assigned[di] = t.track_id

        # 4. Age out tracklets unmatched for longer than max_age.
        self._tracklets = [
            t for t in self._tracklets if t.time_since_update <= self._max_age
        ]

        return assigned


# The camera on USB (Movidius). Booted by depthai it enumerates again with
# another product ID; only the unbooted one can be opened.
_OAK_USB_VENDOR = "03e7"
_OAK_USB_UNBOOTED = "2485"
_SYSFS_USB = Path("/sys/bus/usb/devices")


def usb_camera_products(root: "Path | None" = None) -> Optional[list[str]]:
    """Product IDs of the OAK devices Linux sees, or None without sysfs.

    About 1 ms of small file reads. depthai's getAllAvailableDevices() takes
    0.5 s and keeps the Python lock all that time (its binding has no
    gil_scoped_release), so it froze the control loop, sticks included, on
    every camera restart (0.54 s while armed, 2026-12-15 17:12:51).
    """
    root = _SYSFS_USB if root is None else root
    try:
        entries = list(root.iterdir())
    except OSError:
        return None
    found = []
    for entry in entries:
        try:
            if (entry / "idVendor").read_text().strip() == _OAK_USB_VENDOR:
                found.append((entry / "idProduct").read_text().strip())
        except OSError:
            continue  # an interface entry, or a device that just left
    return found


class UsbProbe:
    """USB enumeration (``detect()``) with a bound and at most one call in flight.

    ``detect()`` calls depthai's ``getAllAvailableDevices()``, which has no
    timeout of its own. ``poll()`` runs it in a daemon thread and waits at
    most ``timeout_s``. A call that has not returned is waited on again by
    the next ``poll()`` instead of starting another one, so callers that
    share one probe (main.py's startup check, then the reader's boot wait
    and reconnect wait) never run two enumerations at once. A thread stuck
    inside depthai cannot be killed; the hang monitor's process exit ends it.
    """

    def __init__(self, detect) -> None:
        self._detect = detect
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._box: dict | None = None

    @property
    def in_flight(self) -> bool:
        with self._lock:
            return self._thread is not None and self._thread.is_alive()

    def poll(self, timeout_s: float, stop_event: threading.Event | None = None) -> Optional[bool]:
        """True / False from ``detect()``, or None when it has not returned
        within ``timeout_s`` (blocked) or ``stop_event`` is set."""
        with self._lock:
            if self._thread is None:
                box: dict = {}
                detect = self._detect

                def run() -> None:
                    try:
                        box["found"] = bool(detect())
                    except Exception:
                        box["found"] = False

                thread = threading.Thread(target=run, name="OakUsbProbe", daemon=True)
                thread.start()
                self._thread, self._box = thread, box
            thread, box = self._thread, self._box
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while thread.is_alive():
            if stop_event is not None and stop_event.is_set():
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            thread.join(timeout=min(0.05, remaining))
        with self._lock:
            if self._thread is thread:
                self._thread, self._box = None, None
        return bool(box.get("found", False))


class OakDepthReader:
    """Background OAK-D Lite reader following the ArduinoRCReader thread pattern."""

    def __init__(
        self,
        obstacle_config: ObstacleAvoidanceConfig,
        follow_me_config: FollowMeConfig,
        recording_config: OakRecordingConfig | None = None,
        gesture_config: GestureConfig | None = None,
        imu_poll_hz: float = 60.0,
        imu_packet_mode: str = "latest",
        imu_max_packets_per_poll: int = 4,
        detection_config: OakDetectionConfig | None = None,
    ) -> None:
        self._obs_cfg = obstacle_config
        self._fm_cfg = follow_me_config
        self._rec_cfg = recording_config
        self._gesture_cfg = gesture_config
        self._det_cfg = detection_config
        # Log-only VIO (OakDetectionConfig.vio_enabled). _imu_flip_yz is set
        # per session with the IMU report choice (imu_session_reports).
        self._vio_tracker = VioTracker()
        self._vio_active = False
        self._vio_reason = "off"
        self._vio_disabled_reason: Optional[str] = None
        self._vio_short_sessions = 0
        self._vio_errors = 0
        self._last_vio_error_msg = ""
        self._imu_flip_yz = False
        # Follow-me refuses a detection stream older than this. Default
        # matches OakDetectionConfig even when no detection config is passed
        # (unit tests, MobileNet-only callers).
        self._vision_stale_s = 1.5
        if detection_config is not None:
            self._vision_stale_s = float(getattr(detection_config, "vision_stale_s", 1.5))

        self._depth_state = _DepthState()
        self._corridor_persistence = _CorridorPersistence(
            int(getattr(obstacle_config, "corridor_persistence_polls", 2))
        )
        # Person/animal stop memory (pi_app/control/person_stop_hold.py).
        # The hold object, _person_hold_seen_det_ts and the warn-once flags
        # are written ONLY by the vision worker in _poll_depth. The snapshot
        # (vision writer) and the control-loop levels (one writer:
        # set_person_stop_hold_inputs) cross threads under self._lock.
        oc = obstacle_config
        self._person_hold_enabled = bool(getattr(oc, "person_stop_hold_enabled", False))
        self._person_hold = PersonStopHold(
            release_distance_m=float(getattr(oc, "person_stop_hold_release_m", 1.0)),
            release_polls=int(getattr(oc, "person_stop_hold_release_polls", 5)),
            min_valid_pct=float(getattr(oc, "person_stop_hold_min_valid_pct", 20.0)),
            edge_margin=float(getattr(oc, "person_stop_hold_edge_margin", 0.05)),
            in_manual=bool(getattr(oc, "person_stop_hold_in_manual", False)),
            carry_in_s=float(getattr(oc, "person_stop_hold_carry_in_s", 1.0)),
            chain_gap_s=float(getattr(oc, "person_stop_hold_chain_gap_s", 0.6)),
            chain_gate=float(getattr(oc, "person_stop_hold_chain_gate", 0.30)),
            resolve_polls=int(getattr(oc, "person_stop_hold_resolve_polls", 3)),
            stop_radius_m=float(getattr(oc, "safety_stop_radius_m", 0.8)),
            plausible_speed_mps=float(getattr(oc, "person_stop_hold_plausible_speed_mps", 1.5)),
            plausible_margin_m=float(getattr(oc, "person_stop_hold_plausible_margin_m", 0.25)),
            plausible_area_factor=float(getattr(oc, "person_stop_hold_plausible_area_factor", 1.5)),
            split_merge=bool(getattr(oc, "person_stop_hold_split_merge", False)),
            split_union_iou=float(getattr(oc, "person_stop_hold_split_union_iou", 0.75)),
            walkup_rechain=bool(getattr(oc, "person_stop_hold_walkup_rechain", False)),
            walkup_polls=int(getattr(oc, "person_stop_hold_walkup_polls", 3)),
            max_rechains=int(getattr(oc, "person_stop_hold_max_rechains", 2)),
        )
        self._person_hold_levels_max_age_s = float(
            getattr(oc, "person_stop_hold_levels_max_age_s", 1.0)
        )
        self._person_hold_snapshot = PersonStopHoldSnapshot()
        # Control-loop levels. Until the first write, and whenever they are
        # older than _person_hold_levels_max_age_s, the worker uses the strict
        # values: autonomous True, release False, forward neutral False.
        self._person_hold_release_req = False
        self._person_hold_autonomous = True
        self._person_hold_fwd_neutral = False
        self._person_hold_follow_me = False   # strict: no walk-up re-chain
        self._person_hold_levels_ts: float | None = None
        self._person_hold_levels_warned = False  # vision worker only
        self._person_hold_error_logged = False   # vision worker only
        self._person_hold_seen_det_ts: float | None = None
        self._det_state = _DetectionState(persons=[])
        self._all_dets_state = _AllDetsState(detections=[])
        self._rgb_state = _RgbState()
        self._hand_state = _HandState()
        # Host-side MediaPipe Hands is the most expensive per-frame CPU consumer
        # in this loop. Gate it (see set_hand_poll_enabled) so it does not run
        # while no gesture can have any effect. Defaults True so standalone /
        # CLI users keep the previous behavior.
        self._hand_poll_enabled = True
        # Factory camera calibration for the socket the depth frame lives in.
        # Set at session start, cleared on teardown. _intrinsics_for()
        # caches the resolution-specific (fx, cx) derived from it.
        self._calib = None
        self._calib_socket = None
        self._intrinsics_cache: dict[tuple[int, int], tuple[float, float]] = {}
        self._intrinsics_warned = False
        self._lm_net = None  # lazy-loaded OpenCV DNN for host-side LM
        self._imu_state = _ImuState()
        self._imu_metrics = _ImuMetrics()
        # Lossless producer-side yaw: every drained packet is integrated here
        # independent of depth/YOLO/RGB/hand load and of consumer poll rate.
        # Packet cap aligns with host message capacity at ~1 pkt/msg.
        self._imu_yaw_producer = ImuYawProducer(
            max_packets_per_drain=int(IMU_MAX_PACKETS_PER_DRAIN),
        )
        # Host output queue depth (also stamped into metrics for field tools).
        self._imu_host_queue_max_size = int(IMU_HOST_QUEUE_MAX_SIZE)
        self._imu_host_queue_blocking = bool(IMU_HOST_QUEUE_BLOCKING)
        self._imu_max_packets_per_drain = int(IMU_MAX_PACKETS_PER_DRAIN)
        self._imu_metrics.host_queue_max_size = self._imu_host_queue_max_size
        self._imu_metrics.host_queue_blocking = self._imu_host_queue_blocking
        # Person label index depends on the active model
        _model_type = detection_config.model_type if detection_config is not None else "mobilenet-ssd"
        self._person_label: int = YOLO_PERSON_LABEL if _model_type == "yolov8n" else PERSON_LABEL
        # Host-side tracklet layer for parse paths the OAK device doesn't track
        # (YOLOv8 NeuralNetwork parse + raw SpatialDetectionNetwork). Knobs from
        # FollowMeConfig; getattr defaults keep old configs working.
        self._tracklet_tracker = TrackletTracker(
            iou_threshold=getattr(self._fm_cfg, "tracklet_iou_threshold", 0.3),
            min_hits=getattr(self._fm_cfg, "tracklet_min_hits", 3),
            max_age=getattr(self._fm_cfg, "tracklet_max_age", 15),
            depth_gate_m=getattr(self._fm_cfg, "tracklet_depth_gate_m", 0.0),
            depth_gate_growth_m_per_frame=getattr(
                self._fm_cfg, "tracklet_depth_gate_growth_m_per_frame", 0.0
            ),
            center_gate_min=getattr(self._fm_cfg, "tracklet_center_gate_min", 0.0),
            center_gate_width_mult=getattr(
                self._fm_cfg, "tracklet_center_gate_width_mult", 0.0
            ),
        )
        self._imu_prev_consumed_ts = 0.0
        self._imu_last_warn_ts = 0.0
        self._lock = threading.Lock()

        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        # Populated by _run_pipeline when recording is enabled; consumed by OakRecorder
        self._device = None
        self._recording_queues: dict | None = None
        self._device_ready = threading.Event()
        self._depth_stats_decimation = 3
        # OAK chip temperature (2026-09-19 logging audit), sampled once/sec
        # from the pipeline loop via pipeline.getDefaultDevice().
        # getChipTemperature() -- a live device call, so it must not run at
        # tick rate. average/css/mss are dai.ChipTemperature's own fields;
        # css/mss are best-effort (not on every depthai/device combination).
        self._chip_temp_c: float | None = None
        self._chip_temp_css_c: float | None = None
        self._chip_temp_mss_c: float | None = None
        self._last_chip_temp_poll_t: float = 0.0
        self._depth_stats_counter = 0
        # Gate pass (pi_app/control/gate_pass.py, docs/gate_pass_design.md):
        # the BEV + gap analysis runs on the vision thread after each depth
        # poll ONLY while the controller asks for it (set_gate_pass_request).
        # Idle cost: one locked bool read per poll. Written by the control
        # thread under _lock; the _gp_* scratch fields below are the vision
        # thread's own.
        self._start_hold = None  # CameraStartHold, set_start_hold()
        self._gate_pass_active = False
        self._gate_pass_hint_m: Optional[float] = None
        self._gate_pass_committed_m: Optional[float] = None
        self._gate_pass_rail_lane: Optional[tuple] = None
        self._gate_pass_overhead_clear = False
        self._gate_pass_result: Optional[dict] = None
        self._gate_pass_module_cfg = None
        self._gate_pass_gravity_enabled = True
        self._gate_pass_latency_log_s = 60.0
        self._gate_pass_session = 0  # bumped on each activation
        self._gp_session_seen = -1
        self._gp_last_frame_ts = 0.0
        self._gp_pose = None
        self._gp_pose_deadline = 0.0
        self._gp_accel: list = []
        self._gp_lat_ms: list = []
        self._gp_lat_log_t = 0.0
        self._gp_err_logged = False
        self._rgb_poll_enabled = False
        self._rgb_always_poll = False  # set True for YOLO (passthrough monitoring)
        # Pose worker needs the same 640x480 preview the hand/web path uses.
        # Separate from _rgb_poll_enabled so the recorder toggling that flag
        # cannot starve Pose, and Pose cannot starve the recorder.
        self._pose_rgb_wanted = False
        # Gate drive recorder (pi_app/hardware/gate_pass_recorder.py): its own
        # flag, ORed in like Pose, so main.py's per-tick set_rgb_poll_enabled
        # cannot clobber it.
        self._gate_rec_rgb_wanted = False
        self._imu_poll_interval_s = 1.0 / max(1.0, float(imu_poll_hz))
        mode = str(imu_packet_mode or "latest").strip().lower()
        self._imu_packet_mode = mode if mode in ("latest", "bounded") else "latest"
        self._imu_max_packets_per_poll = max(1, int(imu_max_packets_per_poll))
        self._pipeline_running = False
        self._pipeline_dead = False  # True when pipeline has crashed and not yet recovered
        # USB disconnect / auto-reconnect supervisor state.
        self._connected = False           # True while a device session is live
        self._reconnect_count = 0         # number of recoveries since start()
        self._last_disconnect_ts = 0.0    # monotonic ts of the most recent drop
        self._last_pipeline_loop_ts = 0.0
        self._last_depth_poll_ts = 0.0
        self._last_depth_recv_ts = 0.0
        self._depth_recv_count = 0
        self._depth_quality_reject_count = 0
        # Corridor quality of the latest poll, written on EVERY poll, also
        # when the reading is rejected and published as clear (the stats
        # are not refreshed then). (monotonic ts, rejected, valid_pct,
        # support_px, person_masked_px, corridor_px) or None before the
        # first poll. Read by the blind-depth
        # floor (pi_app/control/blind_depth_floor.py, 2026-12-17).
        self._corridor_quality: tuple | None = None
        # 2 s moving rates for the vision thread (2026-09-20): the 14:58 run
        # suggested the loop runs at 6-10 Hz in follow-me, not the 15 Hz
        # everything assumes, and nothing logged it.
        self._det_event_ts: list[float] = []
        self._depth_event_ts: list[float] = []
        self._det_latency_s: float | None = None
        # Vision-loop diagnostics (2026-09-20 latency fix): 2 s window of
        # (ts, work_s, hand_poll_s) and a 1 s window of (ts, found) for
        # hand-detect rate. nn_input_queue_size is the value read back from
        # the device after setMaxSize (None until the pipeline starts).
        self._vision_iter_samples: list[tuple[float, float, float]] = []
        self._hand_detect_samples: list[tuple[float, bool]] = []
        self._nn_input_queue_size: int | None = None
        # H5: sampler exception log-once-per-episode (reset on the next success).
        self._person_sample_exc_logged = False
        self._last_detection_poll_ts = 0.0
        # Detection-stream freshness for the follow-me gate (2026-09-25).
        # None until the first packet whose sequence is missing or newer
        # than the last one seen. A repeated sequence does not move it:
        # the host can keep re-publishing one frozen NN frame.
        self._det_fresh_ts: float | None = None
        self._det_last_seq: int | None = None
        self._det_seq_stuck_packets: int = 0
        # First-packet gate (2026-11-25, Grok review of the absent-at-boot
        # change): False from each device session start until that session
        # refreshes the detection stream once. Until then the person/animal
        # stop tier only sees the previous session's list (or none), so the
        # controller keeps MANUAL at the stale-depth floor even on fresh
        # depth (ObstacleAvoidanceController, detections_unseen).
        self._det_session_seen: bool = False
        # Colour-stall watchdog (2026-09-25 CAM_A). Times are monotonic
        # stamps of watchdog restarts, pruned to color_stall_window_s.
        # The count is the total since this reader was created. The fault
        # latches when the window is full and stays until a fresh NN
        # packet arrives or the service restarts.
        self._color_stall_restart_times: list[float] = []
        self._color_stall_restart_count: int = 0
        self._color_stall_fault: bool = False
        # IMU stall watchdog (2026-11-06 19:34:37, the IMU stream stopped
        # with depth and detections live). Off until a heading consumer
        # (OakImuReader) asks for it: nobody needs a camera restart for an
        # IMU that no one reads. _imu_msg_ts is the last IMU message with
        # packets in any session (None = the IMU never delivered since this
        # reader started); _imu_session_msg_ts is the same for the current
        # session only. Restarts share the colour watchdog's budget (see
        # _watchdog_restarts_in_window_locked). The fault latches when the
        # budget is full and clears on the next IMU message after it.
        self._imu_watchdog_enabled: bool = False
        self._imu_msg_ts: float | None = None
        self._imu_session_msg_ts: float | None = None
        self._imu_stall_restart_times: list[float] = []
        self._imu_stall_restart_count: int = 0
        self._imu_stall_fault: bool = False
        self._imu_stall_fault_ts: float = 0.0
        self._imu_never_seen_logged: bool = False
        # Depth stall watchdog (2026-11-22 and 11-25: an XLINK error killed
        # the depth stream alone, with detections live, for 25.6 h and
        # 11.8 h). _depth_session_recv_ts is the last depth frame received
        # in the current session (None until the session's first one);
        # _last_depth_recv_ts spans sessions and stays for health. Restarts
        # share the colour watchdog's budget. The fault is set while the
        # budget is full (it clears on the next depth frame or the next
        # restart once the window has room) and after the watchdog gave up
        # (it clears on the next depth frame only).
        self._depth_session_recv_ts: float | None = None
        self._depth_stall_restart_times: list[float] = []
        self._depth_stall_restart_count: int = 0
        self._depth_stall_fault: bool = False
        self._depth_stall_fault_ts: float = 0.0
        # Depth rebuilds in a row that did not bring depth back for
        # depth_stall_worked_s of continuous frames; at
        # color_stall_max_restarts the watchdog gives up (latched).
        # _depth_run_start_ts is the first frame of the current run of this
        # session's frames: a gap longer than depth_stall_restart_s starts
        # a new run, so a frame before a gap and a stray one after it never
        # add up to a recovery (fourth Grok review 2026-11-26).
        self._depth_run_start_ts: float | None = None
        self._depth_stall_failed_rebuilds: int = 0
        self._depth_stall_given_up: bool = False
        # Supervisor heartbeat (2026-10-08): stamped by _run_pipeline around
        # each session attempt and backoff, so get_health() can tell a
        # device-absent wait (supervisor ticking) from a worker thread that
        # is stuck inside depthai (nothing ticking, pipeline_running stale).
        self._last_supervisor_ts = 0.0
        # Camera absent at boot (2026-11-25, see _await_first_device): set by
        # start(wait_for_device=True); _awaiting_device is True while the
        # worker polls USB for a camera that has never been seen.
        self._wait_for_device_at_start = False
        self._awaiting_device = False
        # USB enumeration with a bound, one call in flight (UsbProbe). The
        # lambda resolves self.detect at call time (tests patch it).
        self._usb_probe = UsbProbe(lambda: self.detect())
        self._last_rgb_poll_ts = 0.0
        self._last_pipeline_error_msg = ""
        self._last_depth_error_msg = ""
        self._last_detection_error_msg = ""
        self._last_rgb_error_msg = ""
        self._last_imu_error_msg = ""

    # -- Public API ----------------------------------------------------------

    @staticmethod
    def detect() -> bool:
        """Return True if an OAK-D Lite (Myriad X) is visible on USB.

        Linux's own list first (usb_camera_products): depthai's search
        freezes every Python thread for about 0.5 s.
        """
        products = usb_camera_products()
        if products is not None:
            return len(products) > 0
        try:
            import depthai as dai
            if hasattr(dai.Device, "getAllAvailableDevices"):
                return len(dai.Device.getAllAvailableDevices()) > 0
            # depthai v3: use DeviceDiscovery
            return len(dai.DeviceDiscovery.getAllAvailableDevices()) > 0
        except Exception:
            return False

    def start(self, wait_for_device: bool = False, usb_probe: "UsbProbe | None" = None) -> None:
        """Start the worker thread.

        ``wait_for_device`` True: the camera was not on USB at startup. The
        worker first polls USB (``_await_first_device``) and opens the
        device session only once the camera enumerates. Until then every
        reading stays stale, as for a camera that died mid-run. False (the
        camera was found): the session opens at once, as before.

        ``usb_probe``: main.py's startup probe when its enumeration had not
        returned. The reader then waits on that same call instead of
        starting a second ``getAllAvailableDevices()`` next to it.
        """
        with self._lock:
            if self._thread is not None:
                return
            self._wait_for_device_at_start = bool(wait_for_device)
            if usb_probe is not None:
                self._usb_probe = usb_probe
        self._stop_event.clear()
        thread = threading.Thread(
            target=self._run_pipeline, name="OakDepthReader", daemon=True
        )
        # Publish the handle only once the thread is alive, so get_health()
        # never samples a started-but-not-yet-running thread as "dead".
        thread.start()
        with self._lock:
            self._thread = thread

    def stop(self) -> None:
        self._stop_event.set()
        with self._lock:
            thread = self._thread
        if thread is not None:
            thread.join(timeout=3.0)
            with self._lock:
                self._thread = None

    def is_stopped(self) -> bool:
        """True after stop() has been requested. PoseWorker polls this."""
        return self._stop_event.is_set()

    def get_min_distance(self) -> tuple[float, float]:
        """Return (min_distance_m, age_s). Thread-safe.

        ``age_s`` is ``inf`` before the first depth frame (timestamp 0),
        the same "never received" age as get_imu_data().
        """
        with self._lock:
            ts = self._depth_state.timestamp
            age = (time.monotonic() - ts) if ts else float("inf")
            return self._depth_state.min_distance_m, age

    def get_person_stop_hold(self) -> dict:
        """Person/animal stop hold as of the last depth poll. Thread-safe."""
        with self._lock:
            return self._person_hold_snapshot.as_dict()

    def set_person_stop_hold_inputs(self, release: bool, autonomous: bool,
                                    forward_neutral: bool = False,
                                    follow_me: bool = False) -> None:
        """Control-loop inputs to the person-stop hold, written every tick.

        ``release``: the arm switch reads off with a live RC link.
        ``autonomous``: the mode is not MANUAL. ``forward_neutral``: MANUAL
        and no drive command for the neutral hold time (False when unknown).
        ``follow_me``: the mode is FOLLOW_ME (walk-up re-chain; False when
        unknown).
        Levels, not queued events. The vision worker reads them at its next
        depth poll; if they are older than
        ``person_stop_hold_levels_max_age_s`` it uses the strict values.
        Thread-safe; the control loop is the only writer.
        """
        with self._lock:
            self._person_hold_release_req = bool(release)
            self._person_hold_autonomous = bool(autonomous)
            self._person_hold_fwd_neutral = bool(forward_neutral)
            self._person_hold_follow_me = follow_me is True
            self._person_hold_levels_ts = time.monotonic()

    def get_person_detections(self) -> list[PersonDetection]:
        """Return latest person detections. Thread-safe."""
        with self._lock:
            return list(self._det_state.persons)

    def get_person_detections_ts(self) -> float:
        """Monotonic time at which the current person list was published.

        0.0 until the first list is published. Thread-safe. The pose worker
        drops a list older than ``ArmsUpConfig.max_det_age_s`` relative to
        the preview frame.
        """
        with self._lock:
            return float(self._det_state.timestamp)

    def get_detection_freshness(self) -> dict:
        """Age of the detection stream the follow-me gate consumes.

        Keys: ``age_s`` (``inf`` before the first refreshing packet),
        ``stale`` (``age_s > vision_stale_s``), ``seq`` (last sequence that
        refreshed the clock; None if that packet had none), and
        ``seq_stuck_packets`` (packets since then whose sequence did not
        advance), and ``session_seen`` (the current device session has
        refreshed the stream at least once; False before the first session
        and from each session start, including a reconnect, until its first
        packet). Does not change ``get_person_detections()``. Thread-safe.
        """
        now = time.monotonic()
        with self._lock:
            fresh_ts = self._det_fresh_ts
            seq = self._det_last_seq
            stuck = self._det_seq_stuck_packets
            limit = self._vision_stale_s
            session_seen = self._det_session_seen
        if fresh_ts is None:
            age = float("inf")
        else:
            age = now - fresh_ts
        return {
            "age_s": age,
            "stale": age > limit,
            "seq": seq,
            "seq_stuck_packets": stuck,
            "session_seen": session_seen,
        }

    def get_depth_stats(self) -> DepthStats:
        """Return rich depth ROI statistics. Thread-safe."""
        with self._lock:
            return self._depth_state.stats

    def get_corridor_quality(self) -> "tuple[bool, float, int, float, int, int] | None":
        """(rejected, valid_pct, support_px, age_s, masked_px, corridor_px) of
        the latest depth poll, or None.

        Written on every poll, also when the corridor reading is rejected for
        too little valid depth and the distance is published as clear (the
        DepthStats are not refreshed then). ``masked_px``: corridor pixels
        with valid depth that the person mask zeroed; ``corridor_px``: the
        corridor's pixel count. None before the first poll. Thread-safe.
        Used by the blind-depth floor (2026-12-17).
        """
        with self._lock:
            q = self._corridor_quality
        if q is None:
            return None
        ts, rejected, valid_pct, support, masked, corridor_px = q
        return (bool(rejected), float(valid_pct), int(support), time.monotonic() - ts,
                int(masked), int(corridor_px))

    def get_depth_reading(self) -> tuple[float, float, "DepthStats | None"]:
        """(min_distance_m, age_s, stats of THAT poll or None), in one lock. Thread-safe.

        The stats are returned only when they come from the same depth poll
        as the distance (the poll writes both with one timestamp; a clear
        corridor writes the distance alone). The netting mute's beyond-band
        reading must never be paired with another poll's distance (Grok
        aaae734d, 2026-11-30).
        """
        with self._lock:
            ts = self._depth_state.timestamp
            age = (time.monotonic() - ts) if ts else float("inf")
            st = self._depth_state.stats
            same = st if (ts and st is not None and st.timestamp == ts) else None
            return self._depth_state.min_distance_m, age, same

    def get_latest_depth_frame(self):
        """Return the most recent raw depth frame (uint16 mm) or None. Thread-safe."""
        with self._lock:
            return self._depth_state.raw_frame

    def get_latest_rgb_frame(self):
        """Return (frame, ts) of the most recent RGB preview. Thread-safe.

        The frame reference and timestamp are read under the lock. The
        copy runs after the lock is released: the vision thread assigns a
        new array on every poll, so the reference stays stable. ``ts`` is
        monotonic; ``frame`` is a BGR copy or None.
        """
        with self._lock:
            frame = self._rgb_state.frame
            ts = self._rgb_state.timestamp
        if frame is None:
            return None, ts
        copied = frame.copy() if hasattr(frame, "copy") else frame
        return copied, ts

    def get_hand_data(self) -> HandData | None:
        """Return latest hand landmark data or None. Thread-safe."""
        with self._lock:
            return self._hand_state.hand_data

    def get_all_detections(self) -> list:
        """Return all latest object detections (all classes) as list[ObjectDetection].

        Each entry includes a safety_tier field ("stop", "slow", "log") based on
        OakDetectionConfig.stop_class_ids / slow_class_ids.  Useful for detection-based
        obstacle awareness beyond the depth-ROI approach.  Thread-safe.
        """
        with self._lock:
            return list(self._all_dets_state.detections)

    # -- Gate pass (opt-in BEV analysis) --------------------------------------

    def configure_gate_pass(self, module_cfg=None, gravity_pose_enabled: bool = True,
                            latency_log_s: float = 60.0) -> None:
        """Set the gate-pass module config (pi_app.control.gate_pass.GatePassConfig).

        None = built from config.gate_pass at the first activation.
        """
        with self._lock:
            self._gate_pass_module_cfg = module_cfg
            self._gate_pass_gravity_enabled = bool(gravity_pose_enabled)
            self._gate_pass_latency_log_s = float(latency_log_s)

    def set_gate_pass_request(self, active: bool, search_hint_m: Optional[float] = None,
                              committed_distance_m: Optional[float] = None,
                              rail_lane: Optional[tuple] = None,
                              overhead_clear: bool = False) -> None:
        """Control-loop request, written every tick (a level, not an event).

        ``active``: run build_bev + analyze_gate_bev on each new depth frame.
        ``search_hint_m``: GatePassController.gate_search_hint_m (None live).
        ``committed_distance_m``: remaining commit travel (COMMITTING).
        ``rail_lane``: GatePassController.commit_rail_lane (COMMITTING): the
        RGB rail check runs on that frozen lane.
        ``overhead_clear``: GatePassController's operator said that no wire,
        rope or branch hangs across above (build_bev overhead_clear).
        False drops the last analysis, so a stale one is never served to the
        next pass. A new activation re-latches the camera pose.
        """
        active = bool(active)
        with self._lock:
            if active and not self._gate_pass_active:
                self._gate_pass_session += 1
            if not active:
                self._gate_pass_result = None
            self._gate_pass_active = active
            self._gate_pass_hint_m = search_hint_m if active else None
            self._gate_pass_committed_m = committed_distance_m if active else None
            self._gate_pass_rail_lane = rail_lane if active else None
            self._gate_pass_overhead_clear = active and overhead_clear is True

    def get_gate_pass_analysis(self) -> Optional[dict]:
        """Latest gate-pass result or None. Thread-safe.

        ``{"analysis": GateAnalysis | None, "frame_ts": monotonic depth
        receive time, "pose_source", "pose_tilt_deg", "build_ms",
        "analyze_ms", "reason"}``. ``analysis`` None with a ``reason`` means
        the frame could not be analysed (no factory calibration, an error):
        the controller treats it as stale depth.
        """
        with self._lock:
            res = self._gate_pass_result
            return dict(res) if res is not None else None

    def _gate_pass_pose_for_frame(self, cfg, session: int, gravity_enabled: bool):
        """Camera pose for this activation (vision thread only).

        Gravity from the stationary accelerometer mean over >= 0.5 s, taken
        in the first 2 s of the activation (the robot stands still while the
        watch starts); latched once, never updated while the wheels turn.
        No usable gravity by then: the level fallback pose, latched.
        """
        from pi_app.control.gate_pass import camera_pose_from_gravity

        now = time.monotonic()
        if session != self._gp_session_seen:
            self._gp_session_seen = session
            self._gp_pose = None
            self._gp_accel = []
            self._gp_pose_deadline = now + 2.0
        if self._gp_pose is not None:
            return self._gp_pose
        fallback = camera_pose_from_gravity(None, cfg)
        if not gravity_enabled:
            self._gp_pose = fallback
            return fallback
        with self._lock:
            ts = self._imu_state.timestamp
            a = (self._imu_state.ax_mss, self._imu_state.ay_mss, self._imu_state.az_mss)
            still = bool(self._imu_state.stationary)
        if still and ts and (now - ts) <= 0.2:
            if not self._gp_accel or self._gp_accel[-1][0] != ts:
                self._gp_accel.append((ts, a))
        else:
            self._gp_accel = []  # the mean must come from one still stretch
        if len(self._gp_accel) >= 5 and (self._gp_accel[-1][0] - self._gp_accel[0][0]) >= 0.5:
            n = float(len(self._gp_accel))
            mean = tuple(sum(s[1][i] for s in self._gp_accel) / n for i in range(3))
            self._gp_pose = camera_pose_from_gravity(mean, cfg)
            logger.info("Gate pass pose latched: %s, tilt %.2f deg",
                        self._gp_pose.source, self._gp_pose.tilt_deg)
            return self._gp_pose
        if now >= self._gp_pose_deadline:
            self._gp_pose = fallback
            logger.info("Gate pass pose latched: fallback (no still gravity in 2 s)")
            return fallback
        return fallback

    def _maybe_run_gate_pass(self) -> None:
        """BEV + gap analysis on the newest depth frame while requested.

        Runs on the vision thread after the corridor and detections of this
        poll, so it never delays them. Returns at once when idle.
        """
        lock = getattr(self, "_lock", None)
        if lock is None:
            return  # a reader built without __init__ (test doubles)
        with lock:
            if not getattr(self, "_gate_pass_active", False):
                return
            frame = self._depth_state.raw_frame
            frame_ts = float(self._last_depth_recv_ts or 0.0)
            _rgb_state = getattr(self, "_rgb_state", None)
            rgb_frame = getattr(_rgb_state, "frame", None) if _rgb_state is not None else None
            rgb_ts = float(getattr(_rgb_state, "timestamp", 0.0) or 0.0) if _rgb_state is not None else 0.0
            conf_frame = getattr(self._depth_state, "confidence_frame", None)
            conf_ts = float(getattr(self._depth_state, "confidence_ts", 0.0) or 0.0)
            hint = self._gate_pass_hint_m
            committed = self._gate_pass_committed_m
            rail_lane = getattr(self, "_gate_pass_rail_lane", None)
            overhead_clear = getattr(self, "_gate_pass_overhead_clear", False) is True
            session = self._gate_pass_session
            cfg = self._gate_pass_module_cfg
            gravity_enabled = self._gate_pass_gravity_enabled
            latency_log_s = self._gate_pass_latency_log_s
            calib_ok = self._calib is not None
        if frame is None or frame_ts <= 0.0 or frame_ts == self._gp_last_frame_ts:
            return
        self._gp_last_frame_ts = frame_ts
        result = {"analysis": None, "frame_ts": frame_ts, "pose_source": None,
                  "pose_tilt_deg": None, "build_ms": None, "analyze_ms": None,
                  "reason": None, "session": session}
        try:
            from pi_app.control.gate_pass import (
                analyze_gate_bev, build_bev, gate_pass_config_from,
            )
            if cfg is None:
                from config import config as _app_config
                cfg = gate_pass_config_from(getattr(_app_config, "gate_pass", None))
                with self._lock:
                    self._gate_pass_module_cfg = cfg
            if not calib_ok:
                # The FOV fallback intrinsics are off by ~15 px in cx: no gate
                # geometry from them (fail closed: the controller sees stale).
                result["reason"] = "no_factory_calibration"
            else:
                pose = self._gate_pass_pose_for_frame(cfg, session, gravity_enabled)
                h, w = frame.shape[:2]
                intr = self._intrinsics_for(w, h)
                rgb_for_gp = (
                    rgb_frame
                    if (rgb_frame is not None and rgb_ts > 0.0 and abs(frame_ts - rgb_ts) <= 0.5)
                    else None
                )
                conf_for_gp = (
                    conf_frame
                    if (conf_frame is not None and conf_ts > 0.0 and abs(frame_ts - conf_ts) <= 0.5)
                    else None
                )
                t0 = time.perf_counter()
                bev = build_bev(
                    frame, intr, pose, cfg,
                    rgb_frame=rgb_for_gp,
                    confidence_map=conf_for_gp,
                    overhead_clear=overhead_clear,
                )
                t1 = time.perf_counter()
                analysis = analyze_gate_bev(
                    bev, cfg, committed_distance_m=committed, track_gate_z_m=hint,
                    rail_lane=rail_lane,
                )
                t2 = time.perf_counter()
                if getattr(cfg, "reposition_enabled", False) and hint is None and committed is None:
                    # Phase 3, report-only: watch / confirm states only. Its
                    # failure never touches the v1 analysis.
                    try:
                        from pi_app.control.gate_reposition import plan_from_analysis
                        result["reposition"] = plan_from_analysis(bev, analysis, cfg)
                        result["reposition_ms"] = round((time.perf_counter() - t2) * 1000.0, 2)
                    except Exception:
                        logger.exception("Gate pass reposition planner failed (report-only)")
                        result["reposition"] = None
                result.update(
                    analysis=analysis,
                    pose_source=pose.source,
                    pose_tilt_deg=round(float(pose.tilt_deg), 2),
                    build_ms=round((t1 - t0) * 1000.0, 2),
                    analyze_ms=round((t2 - t1) * 1000.0, 2),
                )
                self._gp_lat_ms.append((t2 - t0) * 1000.0)
                now = time.monotonic()
                if latency_log_s > 0 and now - self._gp_lat_log_t >= latency_log_s:
                    lat = sorted(self._gp_lat_ms)
                    logger.info(
                        "Gate pass BEV latency: median %.1f ms, max %.1f ms over %d frames",
                        lat[len(lat) // 2], lat[-1], len(lat),
                    )
                    self._gp_lat_ms = []
                    self._gp_lat_log_t = now
            self._gp_err_logged = False
        except Exception:
            if not self._gp_err_logged:
                logger.exception("Gate pass analysis failed; the pass sees stale depth")
                self._gp_err_logged = True
            result["analysis"] = None
            result["reason"] = "error"
        with self._lock:
            # A request dropped or restarted meanwhile: do not publish.
            if self._gate_pass_active and self._gate_pass_session == session:
                self._gate_pass_result = result

    def set_rgb_poll_enabled(self, enabled: bool) -> None:
        """Enable/disable host RGB preview polling to reduce host copy load."""
        with self._lock:
            self._rgb_poll_enabled = bool(enabled)

    def set_pose_rgb_wanted(self, wanted: bool) -> None:
        """Keep the 640x480 preview queue polled while the pose worker is on.

        Does not request a new camera output. ORs into the existing
        ``_rgb_poll_enabled`` / ``_rgb_always_poll`` / hand-poll path.
        """
        with self._lock:
            self._pose_rgb_wanted = bool(wanted)

    def set_gate_recorder_rgb_wanted(self, wanted: bool) -> None:
        """Keep the RGB preview polled while the gate drive recorder runs."""
        with self._lock:
            self._gate_rec_rgb_wanted = bool(wanted)

    def get_latest_depth_frame_with_ts(self):
        """(raw uint16 depth frame or None, monotonic receive ts). Thread-safe.

        Same reference as ``get_latest_depth_frame``; the vision thread
        assigns a new array each poll and never writes into it.
        """
        with self._lock:
            return self._depth_state.raw_frame, float(self._last_depth_recv_ts or 0.0)

    def set_hand_poll_enabled(self, enabled: bool) -> None:
        """Enable/disable host-side MediaPipe Hands inference.

        MediaPipe runs on the Pi CPU every poll iteration and competes with the
        ~30 Hz control loop. No gesture can produce an effect while the robot is
        disarmed: ACTIVATE requires ``safety_state.is_armed`` and DEACTIVATE only
        applies in FOLLOW_ME, which itself requires armed (see
        ``Controller.compute``). Disarmed is most of WALL-E's uptime, so gating
        on arm state is free CPU with no behavior change.

        Disabling clears the cached hand data, so a stale half-finished gesture
        sequence cannot survive across an arm cycle. ``GestureStateMachine.update``
        treats ``None`` as "no hand" and resets its hold counter.

        NOTE: while gestures are configured, the hand queue IS the RGB preview
        queue. The poll loop therefore keeps polling it for RGB when hand
        inference is off, so camera liveness and the web stream do not age out.
        """
        with self._lock:
            changed = bool(enabled) != self._hand_poll_enabled
            self._hand_poll_enabled = bool(enabled)
            if changed and not enabled:
                self._hand_state.hand_data = None
                self._hand_state.timestamp = time.monotonic()

    def get_imu_data(self) -> tuple[_ImuState, float]:
        """Return (imu_state_copy, age_s). Thread-safe.

        Includes producer cumulative free-yaw channels (unscaled rad). Consumers
        must apply ``oak_yaw_rate_scale`` once and must not re-integrate gyro×dt
        from the sparse latest snapshot for heading.

        ``gx_rads`` / ``gy_rads`` / ``gz_rads`` are the latest **raw** body rates
        (not bias-subtracted, not NMNI-gated). Bias and NMNI apply only inside
        the producer integrator that advances cum free-yaw. Gyro calibration
        must sample these raw rates (see ``get_imu_raw_gyro_dps``).
        """
        with self._lock:
            age = time.monotonic() - self._imu_state.timestamp if self._imu_state.timestamp else float("inf")
            return _ImuState(
                ax_mss=self._imu_state.ax_mss,
                ay_mss=self._imu_state.ay_mss,
                az_mss=self._imu_state.az_mss,
                gx_rads=self._imu_state.gx_rads,
                gy_rads=self._imu_state.gy_rads,
                gz_rads=self._imu_state.gz_rads,
                timestamp=self._imu_state.timestamp,
                device_timestamp_s=self._imu_state.device_timestamp_s,
                cum_yaw_x_rad=self._imu_state.cum_yaw_x_rad,
                cum_yaw_y_rad=self._imu_state.cum_yaw_y_rad,
                cum_yaw_z_rad=self._imu_state.cum_yaw_z_rad,
                cum_yaw_grav_rad=self._imu_state.cum_yaw_grav_rad,
                yaw_generation=self._imu_state.yaw_generation,
                producer_packets_integrated=self._imu_state.producer_packets_integrated,
                producer_integrated_time_s=self._imu_state.producer_integrated_time_s,
                last_integrated_device_ts_s=self._imu_state.last_integrated_device_ts_s,
                stationary=self._imu_state.stationary,
                zupt_active=self._imu_state.zupt_active,
                bias_gx_dps=self._imu_state.bias_gx_dps,
                bias_gy_dps=self._imu_state.bias_gy_dps,
                bias_gz_dps=self._imu_state.bias_gz_dps,
                producer_cadence_avg_s=self._imu_state.producer_cadence_avg_s,
            ), age

    def get_imu_raw_gyro_dps(self) -> tuple[tuple[float, float, float], float]:
        """Return ((gx, gy, gz) dps, age_s) of latest **raw** body gyro.

        Explicit calibration contract: never bias-subtracted or NMNI-gated.
        Same underlying sample as ``get_imu_data().g*_rads``; separate method
        so callers cannot confuse integrate-path rates with raw rates if the
        snapshot shape gains corrected fields later.
        """
        with self._lock:
            age = (
                time.monotonic() - self._imu_state.timestamp
                if self._imu_state.timestamp
                else float("inf")
            )
            return (
                (
                    math.degrees(self._imu_state.gx_rads),
                    math.degrees(self._imu_state.gy_rads),
                    math.degrees(self._imu_state.gz_rads),
                ),
                age,
            )

    def set_imu_gyro_bias_dps(self, gx_dps: float, gy_dps: float, gz_dps: float) -> None:
        """Push gyro bias into the producer integrator (applied before cum yaw)."""
        with self._lock:
            self._imu_yaw_producer.set_gyro_bias_dps(gx_dps, gy_dps, gz_dps)

    def set_imu_nmni(self, enabled: bool, threshold_dps: float = 0.3) -> None:
        """Configure per-packet NMNI on the producer integrator."""
        with self._lock:
            self._imu_yaw_producer.set_nmni(enabled, threshold_dps)

    def set_imu_watchdog_enabled(self, enabled: bool) -> None:
        """Turn the IMU stall watchdog on or off.

        ``OakImuReader`` turns it on when it is built on this reader: the
        OAK IMU is then the heading source, so a dead IMU stream is worth a
        session rebuild. Without a heading consumer the watchdog stays off.
        """
        with self._lock:
            self._imu_watchdog_enabled = bool(enabled)

    def set_motion_witness(self, still: bool) -> None:
        """Forward a wheels-stopped witness to the IMU yaw producer.

        Pushed once per control-loop tick from ``pi_app.app.main`` via
        ``pi_app.control.rpm_plausibility.wheels_stopped()``. See
        ``ImuYawProducer.set_motion_witness`` / docs/heading_tuning.md.
        """
        with self._lock:
            self._imu_yaw_producer.set_motion_witness(bool(still), time.monotonic())

    def configure_stationary_tracking(
        self,
        *,
        enabled: Optional[bool] = None,
        zupt_enabled: Optional[bool] = None,
        window_s: Optional[float] = None,
        gyro_std_dps: Optional[float] = None,
        accel_std_g: Optional[float] = None,
        max_rate_dps: Optional[float] = None,
        bias_tau_s: Optional[float] = None,
    ) -> None:
        """Configure stationary gyro-bias tracking / ZUPT on the producer.

        ``None`` leaves a knob unchanged. Both features default OFF on the
        producer; ``OakImuReader`` pushes the production values from config the
        same way it pushes bias and NMNI, so there is exactly one owner.
        """
        with self._lock:
            self._imu_yaw_producer.configure_stationary_tracking(
                enabled=enabled,
                zupt_enabled=zupt_enabled,
                window_s=window_s,
                gyro_std_dps=gyro_std_dps,
                accel_std_g=accel_std_g,
                max_rate_dps=max_rate_dps,
                bias_tau_s=bias_tau_s,
            )

    def get_imu_metrics(self) -> dict:
        """Return a thread-safe snapshot of IMU observability counters."""
        now = time.monotonic()
        with self._lock:
            m = self._imu_metrics
            last_ts = self._imu_state.timestamp
            snap = self._imu_yaw_producer.snapshot()
            # Truthful accounting: not all received packets integrate (restart
            # seeds, duplicates, gap freezes). Selection coalescing is separate.
            packets_not_integrated = max(
                0,
                int(m.packets_parsed)
                - int(m.packets_integrated)
                - int(m.packets_duplicate)
                - int(m.packets_gap_freeze)
                - int(m.packets_regressed)
                - int(m.packets_restart)
                - int(m.packets_invalid_ts)
                - int(m.packets_backlog_dropped),
            )
            return {
                "queue_msgs_received": m.queue_msgs_received,
                "queue_msgs_consumed": m.queue_msgs_consumed,
                # Always 0 — drained messages are consumed/batched, not dropped.
                # DepthAI nonblocking overwrite loss is not observable here.
                "queue_msgs_dropped": m.queue_msgs_dropped,
                "queue_msgs_overwrite_observable": False,
                "queue_drain_count": m.queue_drain_count,
                "packets_received": m.packets_received,
                "packets_parsed": m.packets_parsed,
                "packets_drained": m.packets_received,
                "packets_consumed": m.packets_consumed,
                "packets_coalesced": m.packets_coalesced,
                "packets_integrated": m.packets_integrated,
                "packets_not_integrated_residual": packets_not_integrated,
                "packets_duplicate": m.packets_duplicate,
                "packets_regressed": m.packets_regressed,
                "packets_restart": m.packets_restart,
                "packets_gap_freeze": m.packets_gap_freeze,
                "packets_invalid_ts": m.packets_invalid_ts,
                "packets_backlog_dropped": m.packets_backlog_dropped,
                "last_batch_packets": m.last_batch_packets,
                "last_drain_msgs": m.last_drain_msgs,
                "host_queue_max_size": m.host_queue_max_size,
                "host_queue_blocking": m.host_queue_blocking,
                "max_packets_per_drain": int(self._imu_max_packets_per_drain),
                # Drain-batch observability (messages drained per poll).
                # Never infer host-queue occupancy or overwrite overflow from these.
                "drain_batch_high_water_msgs": m.drain_batch_high_water_msgs,
                "drain_batch_large_events": m.drain_batch_large_events,
                "drain_batch_full_size_events": m.drain_batch_full_size_events,
                "cadence_samples": m.cadence_samples,
                "cadence_last_s": m.cadence_last_s,
                "cadence_min_s": m.cadence_min_s,
                "cadence_max_s": m.cadence_max_s,
                "cadence_avg_s": m.cadence_avg_s,
                "error_count": m.error_count,
                "first_error_ts": m.first_error_ts,
                "last_error_ts": m.last_error_ts,
                "last_error_msg": m.last_error_msg,
                "warning_emits": m.warning_emits,
                "last_sample_timestamp": last_ts,
                "last_sample_age_s": (now - last_ts) if last_ts else float("inf"),
                # Producer yaw channels (unscaled rad / deg helpers).
                "producer_cum_yaw_x_deg": math.degrees(snap.cum_yaw_x_rad),
                "producer_cum_yaw_y_deg": math.degrees(snap.cum_yaw_y_rad),
                "producer_cum_yaw_z_deg": math.degrees(snap.cum_yaw_z_rad),
                "producer_cum_yaw_grav_deg": math.degrees(snap.cum_yaw_grav_rad),
                "producer_generation": snap.generation,
                "producer_integrated_time_s": snap.integrated_time_s,
                "producer_last_status": snap.last_status,
                # Stationary detector / gyro-bias tracking / ZUPT.
                "stationary": snap.stationary,
                "zupt_active": snap.zupt_active,
                "zupt_engage_count": snap.zupt_engage_count,
                "bias_updates": snap.bias_updates,
                "bias_gx_dps": snap.bias_gx_dps,
                "bias_gy_dps": snap.bias_gy_dps,
                "bias_gz_dps": snap.bias_gz_dps,
                "window_gyro_std_dps": snap.window_gyro_std_dps,
                "window_accel_std_g": snap.window_accel_std_g,
                "last_bias_update_host_ts": snap.last_bias_update_host_ts,
                "stationary_tracking_enabled": bool(
                    self._imu_yaw_producer.stationary_tracking_enabled
                ),
                "zupt_enabled": bool(self._imu_yaw_producer.zupt_enabled),
                # Motion witness (wheels-stopped signal; see docs/heading_tuning.md).
                "witness_still": snap.witness_still,
                "witness_age_s": snap.witness_age_s,
            }

    def get_health(self) -> dict:
        """Return OAK pipeline health snapshot for observability."""
        now = time.monotonic()
        hz = max(1.0, float(getattr(self._obs_cfg, "update_rate_hz", 10.0)))
        loop_stale_s = max(0.5, 5.0 / hz)
        depth_stale_s = max(1.0, 12.0 / hz)
        det_stale_s = max(1.0, 12.0 / hz)
        rgb_stale_s = 3.0

        with self._lock:
            running = bool(self._pipeline_running)
            connected = bool(self._connected)
            reconnect_count = self._reconnect_count
            last_disconnect_ts = self._last_disconnect_ts
            loop_ts = self._last_pipeline_loop_ts
            depth_ts = self._last_depth_poll_ts
            depth_recv_ts = self._last_depth_recv_ts
            depth_recv_count = self._depth_recv_count
            depth_reject_count = self._depth_quality_reject_count
            det_ts = self._last_detection_poll_ts
            rgb_ts = self._last_rgb_poll_ts
            depth_state_ts = self._depth_state.timestamp
            rgb_state_ts = self._rgb_state.timestamp
            pipe_err = self._last_pipeline_error_msg
            depth_err = self._last_depth_error_msg
            det_err = self._last_detection_error_msg
            rgb_err = self._last_rgb_error_msg
            imu_err = self._last_imu_error_msg
            rgb_expected = bool(
                self._rgb_poll_enabled or self._rgb_always_poll or self._pose_rgb_wanted
                or self._gate_rec_rgb_wanted
            )
            chip_temp_c = self._chip_temp_c
            chip_temp_css_c = self._chip_temp_css_c
            chip_temp_mss_c = self._chip_temp_mss_c
            det_event_ts = list(self._det_event_ts)
            depth_event_ts = list(self._depth_event_ts)
            det_latency_s = self._det_latency_s
            det_fresh_ts = self._det_fresh_ts
            det_seq = self._det_last_seq
            det_seq_stuck_packets = self._det_seq_stuck_packets
            det_session_seen = self._det_session_seen
            vision_stale_s = self._vision_stale_s
            color_stall_restarts = self._color_stall_restart_count
            color_stall_fault = bool(self._color_stall_fault)
            imu_stall_restarts = self._imu_stall_restart_count
            imu_stall_fault = bool(self._imu_stall_fault)
            depth_stall_restarts = self._depth_stall_restart_count
            depth_stall_fault = bool(self._depth_stall_fault)
            depth_stall_given_up = bool(self._depth_stall_given_up)
            imu_watchdog = bool(self._imu_watchdog_enabled)
            imu_sample_ts = self._imu_state.timestamp
            supervisor_ts = self._last_supervisor_ts
            awaiting_device = bool(self._awaiting_device)
            thread = self._thread
            vision_iter_samples = list(self._vision_iter_samples)
            hand_detect_samples = list(self._hand_detect_samples)
            nn_input_queue_size = self._nn_input_queue_size
            hand_poll_enabled = bool(self._hand_poll_enabled)
            mp_loaded = self._lm_net is not None

        loop_age_s = (now - loop_ts) if loop_ts > 0.0 else float("inf")
        depth_age_s = (now - depth_ts) if depth_ts > 0.0 else float("inf")
        depth_recv_age_s = (now - depth_recv_ts) if depth_recv_ts > 0.0 else float("inf")
        det_age_s = (now - det_ts) if det_ts > 0.0 else float("inf")
        if det_fresh_ts is None:
            det_fresh_age_s = float("inf")
        else:
            det_fresh_age_s = now - det_fresh_ts
        vision_stale = det_fresh_age_s > vision_stale_s
        rgb_age_s = (now - rgb_ts) if rgb_ts > 0.0 else float("inf")
        depth_frame_age_s = (now - depth_state_ts) if depth_state_ts > 0.0 else float("inf")
        rgb_frame_age_s = (now - rgb_state_ts) if rgb_state_ts > 0.0 else float("inf")
        last_disconnect_age_s = (now - last_disconnect_ts) if last_disconnect_ts > 0.0 else None

        loop_stale = (not running) or (loop_age_s > loop_stale_s)
        # Worker hang (2026-10-08): neither the session loop nor the
        # supervisor has ticked for vision_hang_s, or the worker thread has
        # died, while nobody asked it to stop. A thread stuck inside depthai
        # (teardown deadlock) looks exactly like this: pipeline_running
        # frozen True, loop_age_s growing for days. The main loop acts on
        # this (journal reminder, and a service restart while disarmed).
        worker_ts = max(loop_ts, supervisor_ts)
        worker_age_s = (now - worker_ts) if worker_ts > 0.0 else float("inf")
        hang_s = float(getattr(self._det_cfg, "vision_hang_s", 30.0) or 0.0)
        thread_started = thread is not None
        thread_alive = bool(thread_started and thread.is_alive())
        stop_requested = self._stop_event.is_set()
        vision_hung = bool(
            hang_s > 0.0
            and thread_started
            and not stop_requested
            and (
                (not thread_alive)
                or (worker_ts > 0.0 and worker_age_s > hang_s)
            )
        )
        depth_stale = depth_recv_age_s > depth_stale_s
        det_stale = det_age_s > det_stale_s
        rgb_stale = rgb_expected and (rgb_age_s > rgb_stale_s)
        # "Critical" stale means obstacle/depth safety path is unhealthy.
        # Detection/RGB stalls are degraded but should not hard-mark pipeline stale.
        critical_stale = loop_stale or depth_stale
        det_fps = _window_rate(det_event_ts, now)
        depth_fps = _window_rate(depth_event_ts, now)
        vision_loop_hz = _window_rate(vision_iter_samples, now)
        vision_work_ms = _window_mean(vision_iter_samples, 1, now) * 1000.0
        hand_poll_ms = _window_mean(vision_iter_samples, 2, now) * 1000.0
        hand_cutoff = now - _HAND_DETECT_WINDOW_S
        hand_n = 0
        hand_found = 0
        for ts, found in hand_detect_samples:
            if ts >= hand_cutoff:
                hand_n += 1
                if found:
                    hand_found += 1
        hand_detect_rate = (hand_found / hand_n) if hand_n else 0.0

        return {
            "pipeline_running": running,
            "connected": connected,
            # True while a camera absent at startup has not been seen yet.
            "awaiting_device": awaiting_device,
            "reconnect_count": reconnect_count,
            "last_disconnect_ts": last_disconnect_ts if last_disconnect_ts > 0.0 else None,
            "last_disconnect_age_s": round(last_disconnect_age_s, 3) if last_disconnect_age_s is not None else None,
            "loop_age_s": round(loop_age_s, 3) if loop_age_s != float("inf") else None,
            "depth_age_s": round(depth_age_s, 3) if depth_age_s != float("inf") else None,
            "depth_recv_age_s": round(depth_recv_age_s, 3) if depth_recv_age_s != float("inf") else None,
            "depth_recv_count": depth_recv_count,
            "depth_quality_reject_count": depth_reject_count,
            "detections_age_s": round(det_age_s, 3) if det_age_s != float("inf") else None,
            "rgb_age_s": round(rgb_age_s, 3) if rgb_age_s != float("inf") else None,
            "depth_frame_age_s": round(depth_frame_age_s, 3) if depth_frame_age_s != float("inf") else None,
            "rgb_frame_age_s": round(rgb_frame_age_s, 3) if rgb_frame_age_s != float("inf") else None,
            "loop_stale": loop_stale,
            "depth_stale": depth_stale,
            "detections_stale": det_stale,
            "rgb_stale": rgb_stale,
            "rgb_expected": rgb_expected,
            "pipeline_dead": self._pipeline_dead,
            "critical_stale": critical_stale,
            "is_stale": loop_stale or depth_stale or det_stale or rgb_stale,
            "last_pipeline_error": pipe_err or None,
            "last_depth_error": depth_err or None,
            "last_detection_error": det_err or None,
            "last_rgb_error": rgb_err or None,
            "last_imu_error": imu_err or None,
            "chip_temp_c": round(chip_temp_c, 1) if chip_temp_c is not None else None,
            "chip_temp_css_c": round(chip_temp_css_c, 1) if chip_temp_css_c is not None else None,
            "chip_temp_mss_c": round(chip_temp_mss_c, 1) if chip_temp_mss_c is not None else None,
            "det_fps": round(det_fps, 2),
            "depth_fps": round(depth_fps, 2),
            "det_latency_s": round(det_latency_s, 3) if det_latency_s is not None else None,
            "vision_loop_hz": round(vision_loop_hz, 2),
            "vision_work_ms": round(vision_work_ms, 1),
            "hand_poll_ms": round(hand_poll_ms, 1),
            "nn_input_queue_size": nn_input_queue_size,
            "hand_poll_enabled": hand_poll_enabled,
            "mp_loaded": mp_loaded,
            "hand_detect_rate": round(hand_detect_rate, 3),
            "det_fresh_age_s": (
                round(det_fresh_age_s, 3) if det_fresh_age_s != float("inf") else None
            ),
            "det_seq": det_seq,
            "det_seq_stuck_packets": det_seq_stuck_packets,
            "det_session_seen": det_session_seen,
            "vision_stale": vision_stale,
            "color_stall_restarts": color_stall_restarts,
            "color_stall_fault": color_stall_fault,
            "imu_stall_restarts": imu_stall_restarts,
            "imu_stall_fault": imu_stall_fault,
            "depth_stall_restarts": depth_stall_restarts,
            "depth_stall_fault": depth_stall_fault,
            "depth_stall_given_up": depth_stall_given_up,
            # Age of the newest IMU sample, the same age get_imu_data()
            # hands OakImuReader; stale past its 0.5 s stale age (then the
            # heading is frozen). None / True before the first sample. Not
            # part of is_stale: that stays the vision health.
            "imu_age_s": (
                round(now - imu_sample_ts, 3) if imu_sample_ts else None
            ),
            "imu_stale": (
                (not imu_sample_ts) or (now - imu_sample_ts) > _IMU_STALE_AGE_S
            ),
            "imu_watchdog": imu_watchdog,
            "vision_worker_age_s": (
                round(worker_age_s, 3) if worker_age_s != float("inf") else None
            ),
            "vision_thread_alive": thread_alive,
            "vision_hung": vision_hung,
            **self._vio_health(now),
        }

    def _vio_health(self, now: float) -> dict:
        """Log-only VIO fields for get_health (no control authority)."""
        with self._lock:
            active = self._vio_active
            reason = self._vio_reason
            snap = self._vio_tracker.snapshot(now)
            errors = self._vio_errors
            err = self._last_vio_error_msg
            flip = self._imu_flip_yz
            disabled = self._vio_disabled_reason
        if active:
            age = snap.get("vio_age_s")
            status = "on" if (age is not None and age <= 2.0) else "stale"
        elif disabled and bool(getattr(self._det_cfg, "vio_enabled", False)):
            status = f"disabled: {disabled}"
        else:
            status = reason if reason != "on" else "off"
        out = {"vio_status": status, "imu_flip_yz": flip, "vio_errors": errors,
               "last_vio_error": err or None}
        out.update(snap)
        return out

    @property
    def pipeline_dead(self) -> bool:
        """True when the OAK-D pipeline has crashed and is attempting recovery.

        Obstacle avoidance should treat depth as unavailable when this is True.
        """
        with self._lock:
            return self._pipeline_dead

    # Substrings that mark a fatal device/communication failure (USB drop,
    # XLink teardown, device closed). When a per-poll call raises one of these
    # the whole session is unrecoverable and must be rebuilt by the supervisor.
    _FATAL_COMM_MARKERS = (
        "x_link",
        "xlink",
        "communication",
        "device",
        "closed",
        "disconnect",
        "no available",
        "not running",
        "usb",
    )

    @classmethod
    def _is_fatal_comm_error(cls, exc: BaseException) -> bool:
        """Heuristically classify an exception as a fatal device/comm failure.

        depthai surfaces USB drops as plain RuntimeError with messages like
        "Communication exception - possible device error/misconfiguration" or
        "X_LINK_ERROR". We treat any such message (or an explicitly-named
        device/comm error class) as fatal so the supervisor rebuilds the device.
        Non-fatal, frame-level glitches keep their existing swallow-and-continue
        behaviour inside the individual _poll_* methods.
        """
        name = exc.__class__.__name__.lower()
        if "xlink" in name or "communication" in name:
            return True
        msg = str(exc).lower()
        return any(marker in msg for marker in cls._FATAL_COMM_MARKERS)

    @staticmethod
    def _format_err(prefix: str, exc: Exception) -> str:
        msg = str(exc).strip()
        if len(msg) > 220:
            msg = msg[:220] + "..."
        if msg:
            return f"{prefix}: {exc.__class__.__name__}: {msg}"
        return f"{prefix}: {exc.__class__.__name__}"

    @property
    def recording_enabled(self) -> bool:
        return self._rec_cfg is not None and self._rec_cfg.enabled

    def get_recording_queues(self, timeout_s: float = 10.0) -> dict | None:
        """Wait for the pipeline to be ready, then return output queue dict.

        Returns None if pipeline never became ready or recording is disabled.
        """
        if not self.recording_enabled:
            return None
        if not self._device_ready.wait(timeout=timeout_s):
            return None
        with self._lock:
            if self._recording_queues is None:
                return None
            return dict(self._recording_queues)

    # -- Pipeline Construction & Run (depthai v3 API) -----------------------

    # Reconnect backoff schedule (seconds): quick first retries, then steady
    # 10 s polling for the device to re-enumerate. The final value repeats.
    _RECONNECT_BACKOFF_S = (2.0, 5.0, 10.0)

    # A session that ran at least this long and then ended is rebuilt as soon
    # as Linux lists the camera unbooted, at most after the first backoff
    # step. A session that dies sooner still waits the full step, so a
    # failing camera is never rebuilt in a tight loop.
    _QUICK_RECONNECT_MIN_SESSION_S = 30.0

    def _wait_until_unbooted(self, timeout_s: float) -> bool:
        """Wait until the camera can be opened again. False on stop().
        Without sysfs this is the plain backoff wait."""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while not self._stop_event.is_set():
            products = usb_camera_products()
            if products is not None and _OAK_USB_UNBOOTED in products:
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return True
            if self._stop_event.wait(timeout=remaining if products is None else min(0.05, remaining)):
                return False
        return False

    # How long the camera waits for the control loop to stop the robot.
    _START_HOLD_WAIT_S = 1.0

    def set_start_hold(self, hold) -> None:
        """main.py: the controller's CameraStartHold (None = no hold)."""
        self._start_hold = hold

    def _start_pipeline_held(self, pipeline) -> None:
        """``pipeline.start()`` with the motors at neutral.

        The call freezes every Python thread for about 0.8 s
        (pi_app/control/camera_start_hold.py). A control loop that does not
        confirm in time does not keep the camera down: no detections is the
        worse state, and the robot is on the stale floor by then.
        """
        hold = self._start_hold
        if hold is None:
            pipeline.start()
            return
        t0 = t1 = time.monotonic()
        confirmed = False
        try:
            confirmed = bool(hold.begin(self._START_HOLD_WAIT_S))
            t1 = time.monotonic()
            pipeline.start()
        finally:
            hold.end()
        logger.warning(
            "OAK start: motors at neutral%s, waited %.2f s, start took %.2f s",
            "" if confirmed else " NOT confirmed by the control loop", t1 - t0, time.monotonic() - t1,
        )

    # Camera absent at startup (_await_first_device): USB poll schedule in
    # seconds, the final value repeats; the interval of the reminder line
    # while the camera is still missing; and how long one USB enumeration
    # (detect()) may take before the wait counts as blocked.
    _BOOT_WAIT_BACKOFF_S = (1.0, 2.0, 5.0)
    _BOOT_WAIT_REMIND_S = 600.0
    _BOOT_WAIT_DETECT_TIMEOUT_S = 5.0

    def _probe_usb(self, timeout_s: float) -> Optional[bool]:
        """``detect()`` bounded by ``timeout_s`` (UsbProbe, one call in
        flight). True / False, or None when blocked or stop() came."""
        return self._usb_probe.poll(timeout_s, self._stop_event)

    def _await_first_device(self) -> bool:
        """Wait for a camera that was not on USB when the service started.

        Audit 2026-11-25 section 2 item 4, Kevin's decision 2026-11-25. The
        reader runs without the camera, so every consumer sees what it sees
        when a camera dies mid-run: depth stale (MANUAL at the stale-depth
        floor, the autonomous modes at 0), the detection stream stale
        (FOLLOW_ME and WAYPOINT_NAV refused), no IMU samples (heading
        stale). The device session opens here once the camera enumerates,
        with no service restart.

        Polls ``detect()`` (USB enumeration) only, bounded by
        ``_BOOT_WAIT_DETECT_TIMEOUT_S`` (``_probe_usb``). No ``dai.Device``
        is opened against an absent camera, so a failed open and its
        depthai teardown are never run in a loop. The supervisor heartbeat
        is stamped after each enumeration that RETURNED, so the hang
        monitor sees a live wait; an enumeration blocked inside depthai
        stops the heartbeat and, after ``vision_hang_s``, reads as a hung
        worker (journal, and a service restart while disarmed), not as a
        live wait. Journal: one line at the first miss, one every
        ``_BOOT_WAIT_REMIND_S`` while it lasts, one when the enumeration
        blocks, one when the camera is found.

        Returns True when the camera is seen, False when ``stop()`` ends the
        wait (also when stop() comes while the enumeration returns True).
        """
        t0 = time.monotonic()
        polls = 0
        missed_logged = False
        blocked_logged = False
        next_remind = t0 + float(self._BOOT_WAIT_REMIND_S)
        steady_s = float(self._BOOT_WAIT_BACKOFF_S[-1])
        with self._lock:
            self._awaiting_device = True
            self._last_supervisor_ts = time.monotonic()
        try:
            while not self._stop_event.is_set():
                found = self._probe_usb(self._BOOT_WAIT_DETECT_TIMEOUT_S)
                if self._stop_event.is_set():
                    return False
                if found is None:
                    # Blocked: no heartbeat, so the hang monitor can act.
                    if not blocked_logged:
                        blocked_logged = True
                        logger.warning(
                            "OAK-D USB enumeration has not returned after %g s; "
                            "waiting on it (heartbeat stopped, the vision hang "
                            "monitor takes over if it stays blocked)",
                            float(self._BOOT_WAIT_DETECT_TIMEOUT_S),
                        )
                    continue
                with self._lock:
                    self._last_supervisor_ts = time.monotonic()
                polls += 1
                now = time.monotonic()
                if found:
                    logger.warning(
                        "OAK-D found on USB %.0f s after start (%d polls): "
                        "opening the device session",
                        now - t0, polls,
                    )
                    return True
                if not missed_logged:
                    missed_logged = True
                    logger.warning(
                        "OAK-D not on USB at startup: polling every %g s, no "
                        "device open until it enumerates. Depth, detections and "
                        "IMU stay stale until then (MANUAL at the stale-depth "
                        "floor, FOLLOW_ME and WAYPOINT_NAV refused)",
                        steady_s,
                    )
                elif now >= next_remind:
                    next_remind = now + float(self._BOOT_WAIT_REMIND_S)
                    logger.warning(
                        "OAK-D still not on USB %.0f min after start; polling "
                        "every %g s",
                        (now - t0) / 60.0, steady_s,
                    )
                backoff_s = self._BOOT_WAIT_BACKOFF_S[
                    min(polls - 1, len(self._BOOT_WAIT_BACKOFF_S) - 1)
                ]
                if self._stop_event.wait(timeout=backoff_s):
                    return False
            return False
        finally:
            with self._lock:
                self._awaiting_device = False

    def _run_pipeline(self) -> None:
        """Supervisor loop: owns one device session at a time and re-establishes
        it after a USB disconnect / re-enumeration without a service restart.

        A "session" is build-pipeline -> open-device -> run poll loops. When the
        OAK USB device drops mid-run a queue ``get`` raises an X_LINK /
        communication error; ``_run_pipeline_once`` detects that, closes the
        device defensively, and returns. This loop then marks health as
        disconnected, backs off (interruptibly), optionally waits for the device
        to re-enumerate, and rebuilds — repeating until ``stop()`` is called.
        """
        # Heartbeat before the import too: a live thread stuck before the
        # supervisor loop (a wedged import) would otherwise be invisible.
        with self._lock:
            self._last_supervisor_ts = time.monotonic()
            wait_first = self._wait_for_device_at_start
        # Camera absent at startup: no session is attempted until it
        # enumerates. stop() during the wait ends the thread here.
        if wait_first and not self._await_first_device():
            return
        try:
            import depthai as dai
            import numpy as np
        except ImportError:
            logger.error("depthai or numpy not installed -- OAK-D reader cannot start")
            return

        attempt = 0  # consecutive failed/ended sessions since last clean run
        while not self._stop_event.is_set():
            session_connected = False
            session_t0 = time.monotonic()
            with self._lock:
                self._last_supervisor_ts = session_t0
            try:
                # Returns True if the device session actually opened (ran the
                # poll loop) before ending; False if the build/open failed.
                session_connected = bool(self._run_pipeline_once(dai, np))
            except Exception:
                logger.exception("OAK-D pipeline crashed -- will retry")
            if self._stop_event.is_set():
                break

            # The session has ended (fault or device drop). Mark disconnected so
            # consumers stop trusting depth, and count a reconnect attempt iff a
            # previously-live device went away (not a build failure on a missing
            # camera). We do NOT touch _depth_state.timestamp here: its age must
            # keep growing while the device is down so the staleness fail-safe in
            # compute_throttle_scale() stops autonomous motion.
            now = time.monotonic()
            with self._lock:
                self._last_supervisor_ts = now
                self._pipeline_dead = True
                self._pipeline_running = False
                self._connected = False
                self._last_disconnect_ts = now
                if session_connected:
                    self._reconnect_count += 1

            # A live device that just dropped restarts the fast 2s->5s->10s ramp;
            # consecutive build/open failures (device truly absent) keep climbing
            # toward the steady 10s poll for re-enumeration.
            if session_connected:
                attempt = 0
            backoff_s = self._RECONNECT_BACKOFF_S[
                min(attempt, len(self._RECONNECT_BACKOFF_S) - 1)
            ]
            attempt += 1
            quick = session_connected and (now - session_t0) >= self._QUICK_RECONNECT_MIN_SESSION_S
            logger.warning(
                "OAK-D reconnect: device session ended (connected=%s); "
                "retry %s %.1fs (reconnects=%d)",
                session_connected, "as soon as the camera is back, at most" if quick else "in",
                backoff_s, self._reconnect_count,
            )
            # Interruptible backoff sleep — stop() fires the event and we exit
            # promptly instead of finishing the full backoff window.
            if quick:
                if not self._wait_until_unbooted(backoff_s):
                    break
            elif self._stop_event.wait(timeout=backoff_s):
                break
            # Optionally wait for the device to re-enumerate before rebuilding so
            # we don't burn cycles building a pipeline against an absent device.
            # Bounded so a permanently-missing device still loops (and so a test
            # without the helper present is unaffected).
            if self._wait_for_device(timeout_s=backoff_s) is None:
                self._wait_while_usb_blocked()
        with self._lock:
            self._pipeline_dead = False
            self._connected = False

    def _wait_for_device(self, timeout_s: float) -> Optional[bool]:
        """Poll USB enumeration until a device appears, timeout, or stop.

        Each ``detect()`` is bounded by ``_BOOT_WAIT_DETECT_TIMEOUT_S``
        (``_probe_usb``, not by what is left of ``timeout_s``, so a normal
        enumeration near the deadline is not mistaken for a blocked one)
        and polled every 0.25 s within ``timeout_s``. Returns True if a
        device was seen, False if not (or stop()), None if an enumeration
        did not return within its bound. A detect() error counts as "not
        seen", so a missing or mocked-out ``detect()`` never blocks the
        supervisor.
        """
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while not self._stop_event.is_set():
            found = self._probe_usb(float(self._BOOT_WAIT_DETECT_TIMEOUT_S))
            if self._stop_event.is_set():
                return False
            if found is None:
                return None
            # A poll that returned is a live supervisor (as in the boot
            # wait); without this the backoff plus this wait (~20 s) came
            # close to vision_hang_s.
            with self._lock:
                self._last_supervisor_ts = time.monotonic()
            if found:
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            if self._stop_event.wait(timeout=min(0.25, remaining)):
                return False
        return False

    def _wait_while_usb_blocked(self) -> None:
        """The enumeration of the reconnect wait has not returned: wait on
        it with no heartbeat and no device open, as the boot wait does, so
        the hang monitor sees a stuck worker. Returns when it returns or on
        stop()."""
        logger.warning(
            "OAK-D USB enumeration has not returned (reconnect wait); waiting "
            "on it (heartbeat stopped, the vision hang monitor takes over if "
            "it stays blocked)"
        )
        while not self._stop_event.is_set():
            if self._probe_usb(float(self._BOOT_WAIT_DETECT_TIMEOUT_S)) is not None:
                return

    def _camera_fps_kw(self) -> dict:
        """kwargs for Camera.requestOutput: fps= only when camera_fps > 0."""
        fps = float(getattr(self._det_cfg, "camera_fps", 0.0) or 0.0)
        return {"fps": fps} if fps > 0.0 else {}

    def _nn_thread_counts(self) -> tuple[int, int]:
        threads = int(getattr(self._det_cfg, "nn_inference_threads", 2))
        shaves = int(getattr(self._det_cfg, "nn_shaves_per_thread", 4))
        return threads, shaves

    def _configure_nn_input_queue(self, nn_input, label: str) -> None:
        """Keep the NN input queue at nn_input_queue_size (newest-only when 1).

        depthai 3.3.0 on the robot has Node.Input.setMaxSize / getMaxSize.
        Older depthai raises AttributeError; we leave the library default.
        0 = do not call setMaxSize. Log the read-back at WARNING because
        this app installs no logging handler and INFO is dropped.
        """
        requested = int(getattr(self._det_cfg, "nn_input_queue_size", 1) or 0)
        if requested > 0:
            try:
                nn_input.setMaxSize(requested)
            except AttributeError:
                logger.warning(
                    "%s.input.setMaxSize not available on this depthai; "
                    "leaving library default",
                    label,
                )
        try:
            read_back = int(nn_input.getMaxSize())
            self._nn_input_queue_size = read_back
            logger.warning(
                "%s.input queue maxSize=%s (requested %s; 0 leaves library default)",
                label, read_back, requested,
            )
        except AttributeError:
            logger.warning(
                "%s.input.getMaxSize not available on this depthai",
                label,
            )

    def _poll_vision_queues(self, depth_q, spatial_depth_q, det_q, np) -> None:
        """Poll detections and depth in the configured order.

        The corridor already masks with the last published person boxes
        (see _poll_depth) and the safety-tier override already reads the
        last published detections (_all_dets_state), so detections-first
        does not change those consumers — it only publishes person boxes
        one corridor-computation earlier to the steering loop.
        """
        detections_first = bool(getattr(self._det_cfg, "poll_detections_first", True))
        if detections_first:
            self._poll_detections(det_q)
            self._poll_depth(depth_q, spatial_depth_q, np)
        else:
            self._poll_depth(depth_q, spatial_depth_q, np)
            self._poll_detections(det_q)
        # Gate pass BEV: after both, so it never delays the corridor or the
        # stop tier; a locked bool read when no pass is requested.
        self._maybe_run_gate_pass()

    def _color_stall_after_poll(
        self,
        now: float,
        session_start_ts: float,
        det_q_present: bool,
    ) -> bool:
        """Apply the colour-stall watchdog after one vision poll.

        Returns True when the session loop should exit so the supervisor
        rebuilds the device. A latched fault does not end the session:
        depth stays up, and follow-me keeps refusing the stale stream.
        ``stop()`` never counts as a watchdog restart.
        """
        if not det_q_present or self._stop_event.is_set():
            return False
        with self._lock:
            fresh_ts = self._det_fresh_ts
            fault = self._color_stall_fault
            depth_recv_ts = self._last_depth_recv_ts
            vision_stale_s = self._vision_stale_s
        restart_now, stalled_for_s = _color_stall_check(
            now, session_start_ts, fresh_ts, self._det_cfg,
        )
        # A packet younger than the follow-me gate means CAM_A is back.
        # The restart history stays, so a flap cannot reset the cap.
        if fault and fresh_ts is not None and (now - fresh_ts) < vision_stale_s:
            with self._lock:
                self._color_stall_fault = False
            logger.warning(
                "OAK colour stream recovered after a stall fault"
            )
            return False
        if not restart_now or fault:
            return False

        cfg = self._det_cfg
        window_s = 900.0
        max_restarts = 3
        if cfg is not None:
            window_s = float(getattr(cfg, "color_stall_window_s", 900.0))
            max_restarts = int(getattr(cfg, "color_stall_max_restarts", 3))
        if depth_recv_ts > 0.0:
            depth_age_s = now - depth_recv_ts
        else:
            depth_age_s = float("inf")

        with self._lock:
            # Shared with the IMU watchdog: either cause counts.
            in_window = self._watchdog_restarts_in_window_locked(now, window_s)
            if in_window >= max_restarts:
                self._color_stall_fault = True
                latched = True
            else:
                self._color_stall_restart_times.append(now)
                self._color_stall_restart_count += 1
                in_window += 1
                self._last_pipeline_error_msg = "color_stall"
                latched = False
        if latched:
            logger.error(
                "OAK colour stream still stalled after %d restarts in %.0f min; "
                "auto-restart disabled (restart the service to retry)",
                in_window, window_s / 60.0,
            )
            return False
        logger.warning(
            "OAK colour stream stalled: no fresh NN packet for %.1f s "
            "(depth age %.1f s); restarting the OAK session "
            "(%d in the last %.0f min)",
            stalled_for_s, depth_age_s, in_window, window_s / 60.0,
        )
        return True

    def _watchdog_restarts_in_window_locked(self, now: float, window_s: float) -> int:
        """Prune both watchdogs' restart stamps; return how many are in the window.

        Caller holds the lock. One budget for the colour and the IMU
        watchdog (OakDetectionConfig.color_stall_max_restarts per
        color_stall_window_s): a session restart costs the same depth and
        detection outage whatever caused it, and two separate budgets
        would let one watchdog's restarts add to the other's.
        """
        cutoff = now - window_s
        self._color_stall_restart_times = [
            t for t in self._color_stall_restart_times if t >= cutoff
        ]
        self._imu_stall_restart_times = [
            t for t in self._imu_stall_restart_times if t >= cutoff
        ]
        self._depth_stall_restart_times = [
            t for t in self._depth_stall_restart_times if t >= cutoff
        ]
        return (
            len(self._color_stall_restart_times)
            + len(self._imu_stall_restart_times)
            + len(self._depth_stall_restart_times)
        )

    def _depth_stall_after_poll(
        self,
        now: float,
        session_start_ts: float,
        det_q_present: bool,
    ) -> bool:
        """Apply the depth stall watchdog after one vision poll.

        Returns True when the session loop should exit so the supervisor
        rebuilds the device (the colour watchdog's exit path). Never True
        when:

        * the watchdog is off (``depth_stall_restart_s <= 0``), there is
          no detection queue, or ``stop()`` was requested;
        * detections are not fresh (``depth_stall_det_fresh_s``): then the
          whole device is stalled, which is not a depth-only stall;
        * the watchdog gave up: color_stall_max_restarts depth rebuilds in a
          row did not bring depth back. A rebuild worked only when depth
          then ran for depth_stall_worked_s without a gap: one stray frame
          is not a recovery (third and fourth Grok reviews 2026-11-26). Past that a rebuild does not help and each one costs
          ~8 s without fresh detections, so it latches
          (``depth_stall_given_up``). A depth frame clears the latch but not
          the count, so a blip gives up again at the next stall; a run of
          frames lasting depth_stall_worked_s, with no gap longer than
          depth_stall_restart_s, resets the count;
        * the shared budget is full. Then it WAITS (``depth_stall_fault``)
          and tries again once the window has room. Colour or IMU restarts
          can fill the budget before depth's first try, and a latch there
          would bring back the multi-hour outage (Grok review 2026-11-26).

        Safety: the stall itself already holds MANUAL on the stale floor and
        stops FOLLOW_ME / WAYPOINT_NAV. The rebuild adds ~8 s without fresh
        detections, and MANUAL stays on the floor until the new session's
        first NN packet (first-packet gate), so ending the session never
        lifts a limit.
        """
        if not det_q_present or self._stop_event.is_set():
            return False
        cfg = self._det_cfg
        # One snapshot. _poll_depth runs on this same thread just before
        # this call, so no frame can land between the snapshot and the
        # decision.
        with self._lock:
            session_recv_ts = self._depth_session_recv_ts
            run_start_ts = self._depth_run_start_ts
            any_recv_ts = self._last_depth_recv_ts
            fault = self._depth_stall_fault
            fault_ts = self._depth_stall_fault_ts
            given_up = self._depth_stall_given_up
            det_fresh_ts = self._det_fresh_ts
        # A frame after the fault clears it (and the give-up). The restart
        # history and the failed-rebuild count stay, so a blip resets
        # neither the cap nor the give-up count.
        if fault and any_recv_ts > fault_ts:
            with self._lock:
                self._depth_stall_fault = False
                self._depth_stall_given_up = False
            logger.warning("OAK depth stream recovered after a stall fault")
            return False
        restart_now, stalled_for_s = _depth_stall_check(
            now, session_start_ts, session_recv_ts, cfg,
        )
        if not restart_now or given_up:
            return False
        det_age_s = (now - det_fresh_ts) if det_fresh_ts is not None else float("inf")
        det_fresh_s = 1.5
        worked_s = 60.0
        window_s = 900.0
        max_restarts = 3
        if cfg is not None:
            det_fresh_s = float(getattr(cfg, "depth_stall_det_fresh_s", 1.5))
            worked_s = float(getattr(cfg, "depth_stall_worked_s", 60.0))
            window_s = float(getattr(cfg, "color_stall_window_s", 900.0))
            max_restarts = int(getattr(cfg, "color_stall_max_restarts", 3))
        if det_age_s > det_fresh_s:
            return False

        outcome = "restart"
        with self._lock:
            # Depth ran for worked_s without a gap in this session: the
            # rebuild that started it (or the boot) worked, so the count
            # starts over.
            if (
                run_start_ts is not None
                and session_recv_ts is not None
                and session_recv_ts - run_start_ts >= worked_s
            ):
                self._depth_stall_failed_rebuilds = 0
            failed = self._depth_stall_failed_rebuilds
            in_window = self._watchdog_restarts_in_window_locked(now, window_s)
            if failed >= max_restarts:
                self._depth_stall_given_up = True
                self._depth_stall_fault = True
                self._depth_stall_fault_ts = now
                outcome = "give_up"
            elif in_window >= max_restarts:
                newly_full = not self._depth_stall_fault
                if newly_full:
                    self._depth_stall_fault = True
                    self._depth_stall_fault_ts = now
                outcome = "wait_new" if newly_full else "wait"
            else:
                self._depth_stall_fault = False
                self._depth_stall_restart_times.append(now)
                self._depth_stall_restart_count += 1
                self._depth_stall_failed_rebuilds += 1
                in_window += 1
                self._last_pipeline_error_msg = "depth_stall"
        if outcome == "give_up":
            logger.error(
                "OAK depth stream still dead after %d session rebuilds that "
                "did not bring it back; depth auto-restart disabled (MANUAL "
                "stays on the stale floor; restart the service to retry)",
                failed,
            )
            return False
        if outcome == "wait_new":
            logger.error(
                "OAK depth stream still stalled with the watchdog budget "
                "full (%d session restarts in %.0f min); next depth "
                "restart when the window has room (MANUAL stays on the "
                "stale floor meanwhile)",
                in_window, window_s / 60.0,
            )
        if outcome != "restart":
            return False
        logger.warning(
            "OAK depth stream stalled: no depth frame for %.1f s "
            "(detections age %.1f s); restarting the OAK session "
            "(%d in the last %.0f min)",
            stalled_for_s, det_age_s, in_window, window_s / 60.0,
        )
        return True

    def _imu_stall_after_poll(self, now: float, session_start_ts: float) -> bool:
        """Apply the IMU stall watchdog after the IMU poll of one loop pass.

        Returns True when the session loop should exit so the supervisor
        rebuilds the device (the colour watchdog's exit path: break, then
        the session's one ``finally`` teardown). Never True when:

        * the watchdog is off (no heading consumer, or
          ``imu_stall_restart_s <= 0``) or ``stop()`` was requested;
        * the IMU has never delivered a message since this reader started.
          A camera whose IMU never worked is not helped by rebuilds, and
          each one costs seconds of depth: warn once, report it in health,
          and leave the session alone;
        * depth is not fresh (``imu_stall_depth_fresh_s``): then the whole
          device is stalled, which is not an IMU-only stall;
        * the fault is latched (the shared budget was full).

        A session that has not delivered an IMU message yet, after the IMU
        worked in an earlier session, restarts at warm-up + restart time;
        the shared budget bounds that.
        """
        if self._stop_event.is_set():
            return False
        cfg = self._det_cfg
        with self._lock:
            enabled = self._imu_watchdog_enabled
            session_msg_ts = self._imu_session_msg_ts
            any_msg_ts = self._imu_msg_ts
            fault = self._imu_stall_fault
            fault_ts = self._imu_stall_fault_ts
            depth_recv_ts = self._last_depth_recv_ts
        if not enabled:
            return False
        # Fresh data clears the latch: any IMU message after it was set.
        # The restart history stays, so a flap cannot reset the cap.
        if fault and any_msg_ts is not None and any_msg_ts > fault_ts:
            with self._lock:
                self._imu_stall_fault = False
            logger.warning("OAK IMU stream recovered after a stall fault")
            return False
        restart_now, stalled_for_s = _imu_stall_check(
            now, session_start_ts, session_msg_ts, cfg,
        )
        if not restart_now or fault:
            return False
        if any_msg_ts is None:
            if not self._imu_never_seen_logged:
                self._imu_never_seen_logged = True
                logger.warning(
                    "OAK IMU has delivered no message since start (%.1f s into "
                    "this session); the IMU watchdog does not restart the "
                    "session for an IMU that never worked",
                    stalled_for_s,
                )
            return False
        depth_age_s = (now - depth_recv_ts) if depth_recv_ts > 0.0 else float("inf")
        depth_fresh_s = 1.5
        window_s = 900.0
        max_restarts = 3
        if cfg is not None:
            depth_fresh_s = float(getattr(cfg, "imu_stall_depth_fresh_s", 1.5))
            window_s = float(getattr(cfg, "color_stall_window_s", 900.0))
            max_restarts = int(getattr(cfg, "color_stall_max_restarts", 3))
        if depth_age_s > depth_fresh_s:
            return False

        with self._lock:
            in_window = self._watchdog_restarts_in_window_locked(now, window_s)
            if in_window >= max_restarts:
                self._imu_stall_fault = True
                self._imu_stall_fault_ts = now
                latched = True
            else:
                self._imu_stall_restart_times.append(now)
                self._imu_stall_restart_count += 1
                in_window += 1
                self._last_pipeline_error_msg = "imu_stall"
                latched = False
        if latched:
            logger.error(
                "OAK IMU stream still stalled after %d session restarts in "
                "%.0f min; IMU auto-restart disabled (heading stays stale; "
                "restart the service to retry)",
                in_window, window_s / 60.0,
            )
            return False
        logger.warning(
            "OAK IMU stream stalled: no IMU message for %.1f s "
            "(depth age %.1f s); restarting the OAK session "
            "(%d in the last %.0f min)",
            stalled_for_s, depth_age_s, in_window, window_s / 60.0,
        )
        return True

    def _max_usb_speed(self) -> str:
        """USB speed cap for the device session (config, else the config default)."""
        value = getattr(self._det_cfg, "max_usb_speed", None)
        if value is None:
            value = OakDetectionConfig.max_usb_speed
        return str(value or "").strip().upper()

    def _run_pipeline_once(self, dai, np) -> bool:
        """Build + open one device session and run the poll loops.

        Returns True if the device session actually opened and ran the poll loop
        (i.e. a live device went away or stop() was requested), False if the
        build/open failed before the device was ever live. The supervisor uses
        this to decide whether an ended session counts as a reconnect.
        """
        # Phase heartbeat: the build/open below can take seconds (device boot,
        # blob load); stamp so a legitimately slow start ages from here.
        with self._lock:
            self._last_supervisor_ts = time.monotonic()

        vio_attempted = False
        try:
            # USB 2 by default: the USB 3 link jams the RTK GPS (2026-11-06,
            # OakDetectionConfig.max_usb_speed).
            pipeline = open_pipeline(dai, self._max_usb_speed())

            # Determine model type early — affects stereo and NN config.
            _det_cfg = self._det_cfg
            _use_yolo = (
                _det_cfg is not None and _det_cfg.model_type == "yolov8n"
            )

            cam_rgb = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
            mono_left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
            mono_right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)

            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DENSITY)
            stereo.setLeftRightCheck(True)
            stereo.setOutputSize(640, 400)
            # Layer hardware VPU stereo noise filters on top of DENSITY so
            # overcast sky and distant treelines do not hallucinate close
            # obstacles while preserving thin-fence fill rate (2026-12-13).
            try:
                _scfg = getattr(stereo, "initialConfig", None)
                if _scfg is not None:
                    _conf_thr = int(getattr(_det_cfg, "stereo_confidence_threshold", 150) or 0)
                    _lr_thr = int(getattr(_det_cfg, "stereo_lr_check_threshold", 5) or 0)
                    _speckle_on = bool(getattr(_det_cfg, "stereo_speckle_filter_enabled", True))
                    _speckle_rng = int(getattr(_det_cfg, "stereo_speckle_range", 50) or 50)
                    _spatial_on = bool(getattr(_det_cfg, "stereo_spatial_filter_enabled", True))
                    if _conf_thr > 0 and hasattr(_scfg, "setConfidenceThreshold"):
                        _scfg.setConfidenceThreshold(_conf_thr)
                    if _lr_thr > 0 and hasattr(_scfg, "setLeftRightCheckThreshold"):
                        _scfg.setLeftRightCheckThreshold(_lr_thr)
                    _pp = getattr(_scfg, "postProcessing", None)
                    if _pp is not None:
                        _sf = getattr(_pp, "speckleFilter", None)
                        if _sf is not None:
                            _sf.enable = _speckle_on
                            if _speckle_on and hasattr(_sf, "speckleRange"):
                                _sf.speckleRange = _speckle_rng
                        _sp = getattr(_pp, "spatialFilter", None)
                        if _sp is not None:
                            _sp.enable = _spatial_on
                    logger.info(
                        "OAK StereoDepth VPU filters: conf=%d lr_th=%d speckle=%s(%d) spatial=%s",
                        _conf_thr, _lr_thr,
                        "on" if _speckle_on else "off", _speckle_rng,
                        "on" if _spatial_on else "off",
                    )
            except Exception as exc:
                logger.warning("OAK StereoDepth VPU filter setup skipped: %s", exc)
            if _use_yolo:
                # Extended disparity halves the minimum detectable range (0.35 m vs 0.7 m)
                # which helps catch close-range obstacles and improves near-field Follow Me.
                stereo.setExtendedDisparity(True)
                # Align depth map to RGB camera so bounding-box spatial positions are correct.
                stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
            _cam_fps_kw = self._camera_fps_kw()
            mono_left_out = mono_left.requestOutput((640, 400), **_cam_fps_kw)
            mono_right_out = mono_right.requestOutput((640, 400), **_cam_fps_kw)
            mono_left_out.link(stereo.left)
            mono_right_out.link(stereo.right)

            # Device-side ROI median depth: one value in the log, nothing else.
            # Off since 2026-12-15: every USB message is a chance for the
            # XLink stream kill (OakDetectionConfig.spatial_log_stream_enabled).
            spatial_log = bool(getattr(_det_cfg, "spatial_log_stream_enabled", False))
            spatial_calc = pipeline.create(dai.node.SpatialLocationCalculator) if spatial_log else None
            if spatial_calc is not None:
                rw = self._obs_cfg.roi_width_pct
                rh = self._obs_cfg.roi_height_pct
                rv = getattr(self._obs_cfg, "roi_vertical_offset_pct", 0.0)
                cy = max(rh / 2.0, min(1.0 - rh / 2.0, 0.5 + rv))
                roi_rect = dai.Rect(
                    dai.Point2f(0.5 - rw / 2.0, cy - rh / 2.0),
                    dai.Point2f(0.5 + rw / 2.0, cy + rh / 2.0),
                )

                spatial_min_cfg = dai.SpatialLocationCalculatorConfigData()
                spatial_min_cfg.depthThresholds.lowerThreshold = 400
                spatial_min_cfg.depthThresholds.upperThreshold = 10000
                spatial_min_cfg.roi = roi_rect
                spatial_min_cfg.calculationAlgorithm = dai.SpatialLocationCalculatorAlgorithm.MIN
                spatial_calc.initialConfig.addROI(spatial_min_cfg)

                spatial_med_cfg = dai.SpatialLocationCalculatorConfigData()
                spatial_med_cfg.depthThresholds.lowerThreshold = 400
                spatial_med_cfg.depthThresholds.upperThreshold = 10000
                spatial_med_cfg.roi = roi_rect
                spatial_median_algo = getattr(
                    dai.SpatialLocationCalculatorAlgorithm,
                    "MEDIAN",
                    dai.SpatialLocationCalculatorAlgorithm.AVERAGE,
                )
                spatial_med_cfg.calculationAlgorithm = spatial_median_algo
                spatial_calc.initialConfig.addROI(spatial_med_cfg)
                stereo.depth.link(spatial_calc.inputDepth)

            if _use_yolo:
                _blob = _det_cfg.model_path
                if _blob:
                    # NNModelDescription.model is Hub-slug only; resolve to absolute path for
                    # local blobs and use setBlobPath() + manual input wiring instead.
                    _blob_abs = (Path(__file__).resolve().parents[2] / _blob).resolve()
                    if not _blob_abs.exists():
                        logger.error(
                            "YOLOv8n blob not found at %s — falling back to MobileNet-SSD. "
                            "Run scripts/convert_yolov8n.py on the Pi to generate it.",
                            _blob_abs,
                        )
                        _use_yolo = False
                        with self._lock:
                            self._person_label = PERSON_LABEL
                else:
                    logger.warning(
                        "YOLOv8n requested but model_path is empty; "
                        "falling back to MobileNet-SSD. "
                        "Run scripts/convert_yolov8n.py on the Pi to generate a local blob."
                    )
                    _use_yolo = False
                    with self._lock:
                        self._person_label = PERSON_LABEL

            # Check if hand tracking will be enabled (before NN setup).
            gesture_enabled = (
                self._gesture_cfg is not None
                and self._gesture_cfg.enabled
                and _HAND_MODELS_DIR.is_dir()
            )

            det_q = None
            tracker_enabled = False
            if _use_yolo:
                # Use plain NeuralNetwork — the ultralytics ONNX export produces
                # pixel-space (cx, cy, w, h) in output0 (values 0..input_w/h).
                # DetectionParser / SpatialDetectionNetwork expect normalised [0,1]
                # coords and silently reject every box, yielding zero detections.
                # Parse the raw NNData tensor on the host and compute spatial
                # coordinates from the stereo depth frame instead.
                yolo_nn = pipeline.create(dai.node.NeuralNetwork)
                yolo_nn.setBlobPath(str(_blob_abs))
                _nn_threads, _nn_shaves = self._nn_thread_counts()
                yolo_nn.setNumInferenceThreads(_nn_threads)
                yolo_nn.setNumShavesPerInferenceThread(_nn_shaves)
                yolo_nn.input.setBlocking(False)
                self._configure_nn_input_queue(yolo_nn.input, "yolo_nn")
                _yolo_cam_out = cam_rgb.requestOutput(
                    (_det_cfg.input_width, _det_cfg.input_height),
                    dai.ImgFrame.Type.BGR888p,
                    **self._camera_fps_kw(),
                )
                _yolo_cam_out.link(yolo_nn.input)
                det_q = yolo_nn.out.createOutputQueue(maxSize=1, blocking=False)
                # NeuralNetwork has no passthroughDepth; tap stereo.depth directly.
                depth_q = stereo.depth.createOutputQueue(maxSize=1, blocking=False)
                logger.info(
                    "OAK-D: using YOLOv8n (NeuralNetwork+host-NMS: conf=%.2f nms=%.2f, %s, input=%dx%d)",
                    _det_cfg.confidence_threshold, _det_cfg.nms_threshold, _blob_abs,
                    _det_cfg.input_width, _det_cfg.input_height,
                )
            else:
                model_desc = dai.NNModelDescription(
                    model="luxonis/mobilenet-ssd:300x300", platform="RVC2"
                )
                logger.info(
                    "OAK-D: using MobileNet-SSD (%s)",
                    "yolov8n blob unavailable"
                    if _det_cfg is not None and _det_cfg.model_type == "yolov8n"
                    else "legacy",
                )
                spatial_nn = pipeline.create(dai.node.SpatialDetectionNetwork).build(
                    cam_rgb, stereo, model_desc,
                )
                spatial_nn.setConfidenceThreshold(self._fm_cfg.detection_confidence)
                # MobileNet fallback keeps its own, unchanged settings; the
                # nn_inference_threads knob is for the YOLO path's A/B only.
                spatial_nn.setNumInferenceThreads(1)
                spatial_nn.setNumShavesPerInferenceThread(4)
                spatial_nn.input.setBlocking(False)
                self._configure_nn_input_queue(spatial_nn.input, "spatial_nn")
                spatial_nn.setBoundingBoxScaleFactor(0.5)
                spatial_nn.setDepthLowerThreshold(int(self._fm_cfg.min_distance_m * 1000))
                spatial_nn.setDepthUpperThreshold(int(self._fm_cfg.max_distance_m * 1000))

                if gesture_enabled:
                    # ObjectTracker's passthrough fan-out stalls the pipeline when
                    # PD is also consuming camera frames.  Fall back to raw
                    # detections so both person-following and hand gestures work.
                    det_q = spatial_nn.out.createOutputQueue(maxSize=1, blocking=False)
                    logger.warning(
                        "ObjectTracker skipped (hand-tracking active); using raw detections",
                    )
                else:
                    try:
                        object_tracker = pipeline.create(dai.node.ObjectTracker)
                        object_tracker.setDetectionLabelsToTrack([self._person_label])
                        object_tracker.setTrackerType(dai.TrackerType.SHORT_TERM_IMAGELESS)
                        object_tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.SMALLEST_ID)

                        spatial_nn.out.link(object_tracker.inputDetections)
                        spatial_nn.passthrough.link(object_tracker.inputTrackerFrame)
                        spatial_nn.passthrough.link(object_tracker.inputDetectionFrame)
                        det_q = object_tracker.out.createOutputQueue(maxSize=1, blocking=False)
                        tracker_enabled = True
                    except Exception:
                        logger.warning(
                            "ObjectTracker init failed; falling back to raw detections",
                            exc_info=True,
                        )
                        det_q = spatial_nn.out.createOutputQueue(maxSize=1, blocking=False)

                depth_q = spatial_nn.passthroughDepth.createOutputQueue(maxSize=1, blocking=False)

            # Spatial ROI depth is also control-critical, so prefer newest sample.
            spatial_depth_q = (
                spatial_calc.out.createOutputQueue(maxSize=1, blocking=False)
                if spatial_calc is not None else None
            )
            # USB 3 RAW8 stereo confidenceMap (0=highest confidence, 255=lowest).
            conf_q = None
            if bool(getattr(_det_cfg, "stereo_confidence_map_enabled", True)) and hasattr(stereo, "confidenceMap"):
                try:
                    conf_q = stereo.confidenceMap.createOutputQueue(maxSize=1, blocking=False)
                except Exception as exc:
                    logger.warning("OAK stereo confidenceMap queue unavailable: %s", exc)
                    conf_q = None

            # Preview feed -- when hand tracking is active the preview queue
            # comes from _build_hand_tracking_nodes (shared camera output).
            # For YOLO (NeuralNetwork), request a separate camera output at a
            # different resolution so depthai v3 does not de-duplicate the
            # requestOutput() call and return the NN-only internal output.
            if not gesture_enabled:
                if _use_yolo:
                    # Use a different resolution than the NN input so depthai v3
                    # does not de-duplicate the requestOutput() call and hand us
                    # back the same on-device-only output that feeds the NN.
                    _yolo_rgb_diag = cam_rgb.requestOutput((640, 480), **self._camera_fps_kw())
                    rgb_preview_q = _yolo_rgb_diag.createOutputQueue(maxSize=1, blocking=False)
                else:
                    rgb_preview_out = cam_rgb.requestOutput((640, 480), **self._camera_fps_kw())
                    rgb_preview_q = rgb_preview_out.createOutputQueue(maxSize=1, blocking=False)
            else:
                rgb_preview_q = None  # set below after hand pipeline build

            # Always poll RGB when YOLO is active so rgb_stale reflects camera
            # liveness regardless of whether gesture mode is also enabled.
            # When gesture_enabled=True, rgb_preview_q is reassigned to
            # hand_rgb_q below; _rgb_always_poll ensures _poll_rgb is called.
            if _use_yolo:
                with self._lock:
                    self._rgb_always_poll = True

            # IMU node (BMI270: accel + gyro at 100 Hz), in the RDF frame
            # on every depthai version (see imu_report_names).
            imu_node = pipeline.create(dai.node.IMU)
            vio_on, vio_reason = vio_decision(
                bool(getattr(_det_cfg, "vio_enabled", False)),
                getattr(dai, "__version__", ""),
                getattr(dai, "node", None),
                self._vio_disabled_reason,
            )
            # From here any build or start failure of a VIO session disables
            # VIO for the next one, including a failure to enable the RAW
            # reports, so the camera always comes back on today's path.
            vio_attempted = vio_on
            accel_report, gyro_report, flip_yz = imu_session_reports(
                getattr(dai, "__version__", ""), dai.IMUSensor, vio=vio_on
            )
            with self._lock:
                self._imu_flip_yz = flip_yz
            imu_node.enableIMUSensor(getattr(dai.IMUSensor, accel_report), 100)
            imu_node.enableIMUSensor(getattr(dai.IMUSensor, gyro_report), 100)
            imu_node.setBatchReportThreshold(max(1, int(getattr(_det_cfg, "imu_batch_reports", 1) or 1)))
            imu_node.setMaxBatchReports(10)
            # Log-only BasaltVIO on the Pi, sharing the mono outputs (at
            # camera_fps) and this IMU. Every input drops instead of blocking,
            # so a slow or stuck VIO thread cannot back up the mono cameras
            # that feed StereoDepth (the obstacle corridor and the person stop).
            vio_q = None
            if vio_on:
                try:
                    vio = pipeline.create(dai.node.BasaltVIO)
                    vio.setImuUpdateRate(100)
                    for vio_in, vio_in_size in ((vio.left, 2), (vio.right, 2), (vio.imu, 64)):
                        vio_in.setBlocking(False)
                        vio_in.setMaxSize(vio_in_size)
                    mono_left_out.link(vio.left)
                    mono_right_out.link(vio.right)
                    imu_node.out.link(vio.imu)
                    vio_q = vio.transform.createOutputQueue(maxSize=4, blocking=False)
                except Exception as exc:
                    # A node may already be in the graph; if start then fails,
                    # the except below disables VIO for the next session.
                    vio_q = None
                    vio_reason = f"disabled: build failed ({exc})"
                    with self._lock:
                        self._vio_disabled_reason = f"build failed ({exc})"
                    logger.warning("OAK VIO not built (%s); continuing without it", exc)
            # Explicit depth: default maxSize=16 overflows under full-vision stalls.
            # Nonblocking preserves device liveness if the host stalls longer.
            imu_q = imu_node.out.createOutputQueue(
                maxSize=int(self._imu_host_queue_max_size),
                blocking=bool(self._imu_host_queue_blocking),
            )
            assert int(self._imu_host_queue_max_size) >= 256, (
                "IMU host queue must buffer multiple seconds at 100 Hz "
                f"(got maxSize={self._imu_host_queue_max_size})"
            )
            assert self._imu_host_queue_blocking is False, (
                "IMU host queue must be nonblocking so a stalled host cannot wedge the device"
            )

            # -- Hand tracking pipeline (host-orchestrated) --
            hand_queues = None
            logger.warning("HAND_INIT: gesture_enabled=%s", gesture_enabled)
            if gesture_enabled:
                try:
                    hand_rgb_q = self._build_hand_tracking_nodes(
                        pipeline, dai, cam_rgb,
                    )
                    hand_queues = hand_rgb_q
                    rgb_preview_q = hand_rgb_q
                    logger.warning("Hand-tracking pipeline nodes created OK (host-side MediaPipe)")
                except Exception:
                    logger.warning(
                        "Hand-tracking pipeline init failed; gestures disabled",
                        exc_info=True,
                    )
                    hand_queues = None

            # Optional recording queues (v3: create from node outputs, no XLinkOut)
            # Disable recording when hand tracking is active to stay within ISP limits
            h265_q = None
            if self._rec_cfg is not None and self._rec_cfg.enabled and self._rec_cfg.video_enabled:
                if hand_queues is not None and not bool(
                    getattr(self._rec_cfg, "video_with_gestures", False)
                ):
                    # Was silent: every session ran without the encoder and the
                    # recorder wrote 0-byte video.h265 files (2026-12-17).
                    logger.warning(
                        "OAK recording video OFF this session: hand tracking is in the "
                        "pipeline and oak_recording.video_with_gestures is False"
                    )
                else:
                    _fps_kw = self._camera_fps_kw()
                    encoder = pipeline.create(dai.node.VideoEncoder)
                    encoder.setDefaultProfilePreset(
                        float(_fps_kw.get("fps", 30.0)),
                        dai.VideoEncoderProperties.Profile.H265_MAIN,
                    )
                    encoder.setBitrateKbps(self._rec_cfg.video_bitrate_kbps)
                    # At camera_fps like every other CAM_A output: an output
                    # with no fps would ask the sensor for its default rate.
                    cam_rgb.requestOutput(
                        (1920, 1080), dai.ImgFrame.Type.NV12, **_fps_kw,
                    ).link(encoder.input)
                    # Recording path should stay buffered to absorb disk/encoder jitter.
                    h265_q = encoder.bitstream.createOutputQueue(maxSize=30, blocking=False)

            rec_queues = {}
            if h265_q is not None:
                rec_queues["h265"] = h265_q
            with self._lock:
                self._recording_queues = rec_queues if rec_queues else None

            with self._lock:
                self._last_supervisor_ts = time.monotonic()
            self._start_pipeline_held(pipeline)
            logger.info("OAK-D pipeline started (depthai v3)")
            with self._lock:
                self._pipeline_dead = False
            if tracker_enabled:
                logger.info("OAK ObjectTracker enabled for person detections")
            if hand_queues is not None:
                logger.info("Hand-gesture tracking enabled (PD on-device, LM on host)")
            # Load the device's factory calibration for the socket the depth
            # frame is expressed in. Every OAK ships per-device intrinsics in
            # EEPROM; deriving fx from a hand-entered FOV constant is strictly
            # worse and is currently wrong (see get_intrinsics / _intrinsics_for).
            self._load_calibration(pipeline, dai, _use_yolo)
            # Once per session, at WARNING (INFO is dropped): the facts an
            # upgrade or a cable change can move without any other sign.
            try:
                usb_speed = str(pipeline.getDefaultDevice().getUsbSpeed()).split(".")[-1]
            except Exception as exc:
                usb_speed = f"unknown ({exc})"
            logger.warning(
                "OAK device: depthai %s, USB %s (cap %s), IMU reports %s + %s%s, "
                "VIO %s, DEPTHAI_AUTOCALIBRATION=%s",
                getattr(dai, "__version__", "?"), usb_speed,
                self._max_usb_speed() or "none", accel_report, gyro_report,
                " (y/z flipped to RDF)" if flip_yz else "",
                vio_reason,
                os.environ.get("DEPTHAI_AUTOCALIBRATION", "(unset)"),
            )

            self._device_ready.set()
            with self._lock:
                self._pipeline_running = True
                self._connected = True
                self._last_pipeline_loop_ts = time.monotonic()
                self._last_pipeline_error_msg = ""
                self._reset_det_sequence_locked()
                # Device clock restarts with a new session — reseed yaw clocks
                # without jumping cumulative free-yaw.
                self._imu_yaw_producer.note_pipeline_restart()
                self._imu_prev_consumed_ts = 0.0
                # The IMU watchdog counts this session's messages only.
                self._imu_session_msg_ts = None
                # So does the depth watchdog with depth frames.
                self._depth_session_recv_ts = None
                self._depth_run_start_ts = None
                self._corridor_persistence.reset()
                self._vio_tracker.new_session()
                self._vio_active = vio_q is not None
                self._vio_reason = vio_reason

        except Exception:
            logger.exception("Failed to build/start OAK-D pipeline")
            with self._lock:
                self._pipeline_running = False
                self._connected = False
                self._last_pipeline_error_msg = "pipeline_start_failed"
                if vio_attempted and not self._vio_disabled_reason:
                    # The camera must come back: the next session runs without VIO.
                    self._vio_disabled_reason = "session start failed with VIO"
                    logger.warning("OAK session start failed with VIO; the next session runs without it")
            # Device never became live — report "not connected" so the
            # supervisor backs off without counting a reconnect.
            return False

        vio_session_t0 = time.monotonic()
        try:
            next_imu_poll = time.monotonic()
            period = 1.0 / self._obs_cfg.update_rate_hz
            deadline_sleep = bool(getattr(self._det_cfg, "vision_deadline_sleep", True))
            # 2026-09-25: CAM_A can stall with the pipeline still running.
            # Warm-up is measured from here, not from pipeline.start().
            session_start_ts = time.monotonic()
            while not self._stop_event.is_set() and pipeline.isRunning():
                loop_start = time.monotonic()
                hand_s = 0.0
                with self._lock:
                    self._last_pipeline_loop_ts = loop_start
                if conf_q is not None:
                    self._poll_confidence(conf_q)
                self._poll_vision_queues(depth_q, spatial_depth_q, det_q, np)
                # No detection queue means there are never NN packets.
                if self._color_stall_after_poll(
                    time.monotonic(), session_start_ts, det_q is not None,
                ):
                    break
                # 2026-11-22 / 11-25: the depth stream can stop alone.
                if self._depth_stall_after_poll(
                    time.monotonic(), session_start_ts, det_q is not None,
                ):
                    break
                with self._lock:
                    hand_enabled = self._hand_poll_enabled
                if hand_queues is not None and hand_enabled:
                    t_hand = time.monotonic()
                    self._poll_hand(hand_queues)
                    hand_s = time.monotonic() - t_hand
                with self._lock:
                    rgb_enabled = (
                        self._rgb_poll_enabled
                        or self._rgb_always_poll
                        or self._pose_rgb_wanted
                        or getattr(self, "_gate_rec_rgb_wanted", False)
                        or getattr(self, "_gate_pass_active", False)
                    )
                if hand_queues is not None and not hand_enabled:
                    # The hand queue and the RGB preview queue are the same object
                    # when gestures are configured. _poll_hand normally refreshes
                    # RGB liveness; with it gated off, poll RGB instead so camera
                    # health and the web stream do not falsely age out.
                    rgb_enabled = True
                if rgb_enabled and rgb_preview_q is not None:
                    self._poll_rgb(rgb_preview_q)
                # IMU polling can run at a different cadence than depth polling.
                # Cap catch-up polls per outer loop to avoid runaway CPU under load.
                imu_polls = 0
                max_catchup = 4
                now = time.monotonic()
                while now >= next_imu_poll and imu_polls < max_catchup:
                    self._poll_imu(imu_q)
                    next_imu_poll += self._imu_poll_interval_s
                    imu_polls += 1
                    now = time.monotonic()
                if now - next_imu_poll > (self._imu_poll_interval_s * max_catchup):
                    next_imu_poll = now
                # 2026-11-06: the IMU stream can stop alone. Checked after
                # the IMU poll, so a loop that was itself delayed drains the
                # backlog before the age is judged.
                if self._imu_stall_after_poll(time.monotonic(), session_start_ts):
                    break
                if vio_q is not None:
                    self._poll_vio(vio_q)
                # Chip temperature: a live device call, so cap it at 1 Hz
                # (matches the slow diagnostics line in pi_app.app.main).
                if now - self._last_chip_temp_poll_t >= 1.0:
                    self._last_chip_temp_poll_t = now
                    try:
                        device = pipeline.getDefaultDevice()
                        chip_temp = device.getChipTemperature()
                        with self._lock:
                            self._chip_temp_c = float(chip_temp.average)
                            self._chip_temp_css_c = float(getattr(chip_temp, "css", None)) \
                                if getattr(chip_temp, "css", None) is not None else None
                            self._chip_temp_mss_c = float(getattr(chip_temp, "mss", None)) \
                                if getattr(chip_temp, "mss", None) is not None else None
                    except Exception:
                        # Non-fatal: temperature is a diagnostic, not required
                        # for depth/detection/IMU. Leave the last-known value.
                        pass
                elapsed = time.monotonic() - loop_start
                with self._lock:
                    _record_windowed(
                        self._vision_iter_samples,
                        (loop_start, elapsed, hand_s),
                        _VISION_RATE_WINDOW_S,
                    )
                time.sleep(vision_loop_sleep_s(period, elapsed, deadline_sleep))
        except Exception as e:
            # A fatal device/communication error (USB drop, XLink teardown) ends
            # the session; the supervisor will close, back off, and rebuild. Any
            # other escaped error is logged the same way — either way the session
            # is over. We deliberately do NOT refresh _depth_state.timestamp, so
            # its age keeps growing and the staleness fail-safe stops motion.
            if self._is_fatal_comm_error(e):
                logger.warning("OAK-D device communication lost: %s", e)
            else:
                logger.exception("OAK-D pipeline error")
            with self._lock:
                self._last_pipeline_error_msg = self._format_err("pipeline_loop", e)
        finally:
            # Defensive close — swallow any teardown error from an already-dead
            # device so the supervisor can always proceed to rebuild.
            try:
                pipeline.stop()
            except Exception:
                pass
            self._device = None
            self._note_vio_session_end(time.monotonic() - vio_session_t0)
            # Drop calibration with the session: a reconnect re-reads it, and a
            # stale handle must never outlive the device it came from.
            with self._lock:
                self._calib = None
                self._calib_socket = None
                self._intrinsics_cache = {}
            with self._lock:
                self._pipeline_running = False
                self._connected = False
                self._recording_queues = None
            self._device_ready.clear()
        # The device session opened and ran (then ended via drop or stop()).
        # Report connected=True so the supervisor counts this as a reconnect
        # cycle (unless stop() was requested, which it checks separately).
        return True

    # -- Hand-tracking pipeline helpers -----------------------------------------

    def _load_calibration(self, pipeline, dai, use_yolo: bool) -> None:
        """Cache the device CalibrationHandler for the depth frame's socket.

        Which socket the depth frame is expressed in depends on alignment:

          * ``setDepthAlign(CAM_A)`` is applied on the YOLO path, so depth is
            warped into the RGB frame and carries CAM_A intrinsics.
          * Otherwise StereoDepth outputs in the rectified right mono frame,
            which is CAM_C on the OAK-D Lite.

        Failure is non-fatal: the callers fall back to the configured HFOV.
        """
        try:
            device = pipeline.getDefaultDevice()
            socket = (
                dai.CameraBoardSocket.CAM_A if use_yolo
                else dai.CameraBoardSocket.CAM_C
            )
            calib = device.readCalibration()
            with self._lock:
                self._calib = calib
                self._calib_socket = socket
                self._intrinsics_cache = {}
                self._intrinsics_warned = False
            # WARNING level on purpose: the root logger has no handler config,
            # so it sits at WARNING and INFO is dropped. This line is the only
            # runtime proof of where the corridor's focal length came from, and
            # a silent fallback to the config constant changes safety geometry.
            # Once per device session, not a hot path.
            logger.warning(
                "OAK calibration loaded from EEPROM for %s (depth %s RGB)",
                socket, "aligned to" if use_yolo else "not aligned to",
            )
        except Exception:
            with self._lock:
                self._calib = None
                self._calib_socket = None
            logger.warning(
                "Could not read OAK factory calibration; falling back to "
                "configured camera_hfov_deg", exc_info=True,
            )

    def get_intrinsics(self, width: int, height: int) -> tuple[float, float, float, float]:
        """Public: (fx, fy, cx, cy) in pixels for a CAM_A frame of this size.

        THE single source of camera geometry for the whole stack. Anything that
        projects between world and image — the obstacle corridor, person
        position, the recorder's overlay — must come through here rather than
        re-deriving a focal length from a hand-entered field of view. Deriving
        it separately is exactly how the overlay ended up drawing 81 deg
        geometry while the corridor ran on 70 deg.
        """
        return self._intrinsics_for(width, height)

    def _intrinsics_for(self, width: int, height: int) -> tuple[float, float, float, float]:
        """Return (fx, fy, cx, cy) in pixels for a frame of this size.

        Prefers the device's factory calibration, which is per-unit and already
        accounts for the crop/scale between the sensor's native resolution and
        the requested one. Falls back to trig on ``camera_hfov_deg``.

        NOTE: the fallback is a last resort and is strictly worse — it assumes a
        centred principal point, which is wrong by ~15 px on this unit. It
        exists only so a failed EEPROM read degrades instead of crashing; the
        failure is logged loudly because it silently changes safety geometry.
        """
        key = (int(width), int(height))
        with self._lock:
            cached = self._intrinsics_cache.get(key)
            calib = self._calib
            socket = self._calib_socket
        if cached is not None:
            return cached

        if calib is not None and socket is not None:
            try:
                intr = calib.getCameraIntrinsics(
                    socket, resizeWidth=int(width), resizeHeight=int(height),
                )
                fx = float(intr[0][0])
                fy = float(intr[1][1])
                cx = float(intr[0][2])
                cy = float(intr[1][2])
                if fx > 0.0 and fy > 0.0:
                    with self._lock:
                        self._intrinsics_cache[key] = (fx, fy, cx, cy)
                    # Once per resolution per session — records the numbers the
                    # corridor is actually running on, so a field check can be
                    # tied to real intrinsics instead of assumed ones.
                    logger.warning(
                        "OAK intrinsics %dx%d: fx=%.2f cx=%.2f (implied HFOV %.2f deg, "
                        "principal point %+.1f px off centre) — config fallback was %.1f deg",
                        width, height, fx, cx,
                        math.degrees(2.0 * math.atan((width / 2.0) / fx)),
                        cx - width / 2.0,
                        float(getattr(self._obs_cfg, "camera_hfov_deg", 70.0)),
                    )
                    return fx, fy, cx, cy
            except Exception:
                with self._lock:
                    already = self._intrinsics_warned
                    self._intrinsics_warned = True
                if not already:
                    logger.warning(
                        "getCameraIntrinsics failed for %dx%d; using "
                        "camera_hfov_deg fallback", width, height, exc_info=True,
                    )

        hfov = getattr(self._obs_cfg, "camera_hfov_deg", 70.0)
        fx = (width / 2.0) / math.tan(math.radians(hfov / 2.0))
        # Square pixels assumed in the fallback: fy == fx. Principal point taken
        # as frame centre, which is measurably wrong (+14.9 px on this unit) but
        # is the only guess available without calibration.
        return fx, fx, width / 2.0, height / 2.0

    def _build_hand_tracking_nodes(self, pipeline, dai, cam_rgb):
        """Create a camera output for host-side hand tracking via MediaPipe.

        All hand detection and landmark inference runs on the Pi CPU using
        MediaPipe Hands.  The OAK-D only provides an RGB stream.

        Returns rgb_q (host output queue for camera frames).
        """
        hand_cam_out = cam_rgb.requestOutput((640, 480), **self._camera_fps_kw())
        rgb_q = hand_cam_out.createOutputQueue(maxSize=1, blocking=False)
        return rgb_q

    @staticmethod
    def _build_hand_tracker_script(
        pad_h: int,
        img_h: int,
        img_w: int,
        frame_size: int,
        crop_w: int,
        pd_score_thresh: float = 0.5,
        lm_score_thresh: float = 0.5,
    ) -> str:
        """Read the Script node template and substitute geometry tokens."""
        template = _HAND_SCRIPT_TEMPLATE.read_text()
        replacements = {
            "_PAD_H": str(pad_h),
            "_IMG_H": str(img_h),
            "_IMG_W": str(img_w),
            "_FRAME_SIZE": str(frame_size),
            "_CROP_W": str(crop_w),
            "_PD_SCORE_THRESH": str(pd_score_thresh),
            "_LM_SCORE_THRESH": str(lm_score_thresh),
        }
        for token, value in replacements.items():
            template = template.replace(token, value)
        # Strip the module docstring (triple-quoted block at top)
        template = re.sub(r'^""".*?"""', '', template, count=1, flags=re.DOTALL)
        # Strip comments (the Script node's Python 3.9 runtime is limited)
        template = re.sub(r'#.*', '', template)
        template = re.sub(r'\n\s*\n', '\n', template)
        return template

    def _ensure_mp_hands(self):
        """Lazy-load the MediaPipe Hands solution."""
        if self._lm_net is not None:
            return self._lm_net
        import mediapipe as _mp
        self._lm_net = _mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5,
            model_complexity=0,
        )
        logger.warning("Host-side MediaPipe Hands model loaded")
        return self._lm_net

    def _poll_hand(self, rgb_q) -> None:
        """Full hand tracking on host via MediaPipe Hands."""
        import cv2 as _cv2
        try:
            cam_msg = rgb_q.tryGet()
            if cam_msg is None:
                return

            while True:
                newer = rgb_q.tryGet()
                if newer is None:
                    break
                cam_msg = newer

            frame = cam_msg.getCvFrame()
            if frame is None:
                return

            # In gesture mode, hand tracking consumes the same RGB queue used for
            # diagnostics/preview. Update RGB liveness here so camera health and
            # web RGB stream do not falsely age out when _poll_rgb sees no frame.
            now = time.monotonic()
            with self._lock:
                self._rgb_state.frame = frame
                self._rgb_state.timestamp = now
                self._last_rgb_poll_ts = now
                self._last_rgb_error_msg = ""

            rgb_frame = _cv2.cvtColor(frame, _cv2.COLOR_BGR2RGB)
            hands = self._ensure_mp_hands()
            results = hands.process(rgb_frame)

            if not results.multi_hand_landmarks:
                with self._lock:
                    self._hand_state.hand_data = None
                    self._hand_state.timestamp = time.monotonic()
                    _record_windowed(
                        self._hand_detect_samples,
                        (time.monotonic(), False),
                        _HAND_DETECT_WINDOW_S,
                    )
                return

            hand_lm = results.multi_hand_landmarks[0]
            landmarks = []
            for lm in hand_lm.landmark:
                landmarks.append([lm.x, lm.y, lm.z])

            hd = HandData(norm_landmarks=landmarks, lm_score=1.0)
            with self._lock:
                self._hand_state.hand_data = hd
                self._hand_state.timestamp = time.monotonic()
                _record_windowed(
                    self._hand_detect_samples,
                    (time.monotonic(), True),
                    _HAND_DETECT_WINDOW_S,
                )

        except Exception as e:
            with self._lock:
                self._last_rgb_error_msg = self._format_err("poll_hand_rgb", e)
            if self._is_fatal_comm_error(e):
                raise
            logger.warning("Hand poll error", exc_info=True)

    # -- Depth / detection / RGB / IMU polling --------------------------------

    def get_latest_confidence_frame(self):
        """Return (copy_of_uint8_conf_map, timestamp) or (None, 0.0)."""
        with self._lock:
            cf = getattr(self._depth_state, "confidence_frame", None)
            ts = float(getattr(self._depth_state, "confidence_ts", 0.0) or 0.0)
            return (cf.copy(), ts) if cf is not None else (None, 0.0)

    def _poll_confidence(self, conf_q) -> None:
        """Non-blocking drain of stereo.confidenceMap over USB 3."""
        try:
            pkt = conf_q.tryGet()
            if pkt is None:
                return
            frame = pkt.getFrame()
            if frame is not None:
                now = time.monotonic()
                with self._lock:
                    self._depth_state.confidence_frame = frame
                    self._depth_state.confidence_ts = now
        except Exception:
            pass

    def _poll_depth(self, depth_q, spatial_depth_q, np) -> None:
        """Extract minimum distance using trapezoidal corridor masking.

        Instead of a fixed-width rectangular ROI, each depth pixel is checked
        against the robot's physical width projected at that pixel's depth.
        Pixels whose real-world X offset exceeds half the robot width are
        excluded, producing a depth-dependent (trapezoidal) check region.
        """
        try:
            in_spatial = spatial_depth_q.tryGet() if spatial_depth_q is not None else None
            while in_spatial is not None:
                newer_spatial = spatial_depth_q.tryGet()
                if newer_spatial is None:
                    break
                in_spatial = newer_spatial
            in_depth = depth_q.tryGet()
            if in_depth is None:
                return
            while True:
                newer_depth = depth_q.tryGet()
                if newer_depth is None:
                    break
                in_depth = newer_depth
            frame = in_depth.getFrame()  # uint16, millimetres
            recv_now = time.monotonic()
            run_gap_s = float(getattr(self._det_cfg, "depth_stall_restart_s", 5.0) or 0.0)
            if run_gap_s <= 0.0:
                run_gap_s = 5.0
            with self._lock:
                self._last_depth_recv_ts = recv_now
                prev_recv_ts = self._depth_session_recv_ts
                if prev_recv_ts is None or recv_now - prev_recv_ts > run_gap_s:
                    self._depth_run_start_ts = recv_now
                self._depth_session_recv_ts = recv_now
                self._depth_recv_count += 1
                self._depth_state.raw_frame = frame
                _record_event_ts(self._depth_event_ts, recv_now)
            h, w = frame.shape

            rh = self._obs_cfg.roi_height_pct
            rv = getattr(self._obs_cfg, "roi_vertical_offset_pct", 0.0)
            cy_norm = max(rh / 2.0, min(1.0 - rh / 2.0, 0.5 + rv))
            y0 = int(h * (cy_norm - rh / 2))
            y1 = int(h * (cy_norm + rh / 2))
            band = frame[y0:y1, :]

            # Mask out detected person bounding boxes so the depth corridor
            # measures obstacles AROUND/BEHIND the followed person, not the
            # person themselves. Reads last-published detections (_det_state):
            # previous-frame when depth is polled first, same-frame when
            # poll_detections_first (strictly fresher; one-frame lag was
            # always acceptable).
            # Only the person is masked, not the whole box: pixels nearer
            # than (person z - person_mask_depth_margin_m) stay, so an
            # obstacle between the robot and the person is still seen.
            with self._lock:
                person_boxes = [
                    (p.bbox, float(getattr(p, "z_m", 0.0) or 0.0))
                    for p in self._det_state.persons if p.bbox
                ]
            # Pixels with VALID depth that the person mask zeroed (blind-depth
            # floor input, 2026-12-17): the floor takes them out of the
            # corridor when it judges whether a rejected corridor is blind or
            # only filled by the person. Invalid pixels inside a box stay
            # counted as invalid. None = nothing masked.
            person_masked = None
            if person_boxes:
                # Returns a copy: the shared raw_frame is never written.
                band_unmasked = band
                band = _mask_person_boxes(
                    band, person_boxes, y0, h, w,
                    float(getattr(self._obs_cfg, "person_mask_depth_margin_m", 0.0)),
                )
                if band is not band_unmasked:
                    person_masked = (
                        (band_unmasked > int(getattr(self._obs_cfg, "min_depth_mm", 600)))
                        & (band == 0)
                    )

            robot_half_mm = getattr(self._obs_cfg, "robot_width_m", 0.0) * 500.0
            min_depth_mm = int(getattr(self._obs_cfg, "min_depth_mm", 600))
            slow_mm = float(getattr(self._obs_cfg, "slow_distance_m", 1.5)) * 1000.0
            speckle_window = int(getattr(self._obs_cfg, "corridor_speckle_window_px", 0))
            speckle_min_n = int(getattr(self._obs_cfg, "corridor_speckle_min_neighbours", 0))
            speckle_max_near = int(getattr(self._obs_cfg, "corridor_speckle_max_near_px", 0))
            min_valid_pct = float(getattr(self._obs_cfg, "min_valid_pct", 8.0))
            netting_band_mm = float(getattr(self._obs_cfg, "netting_mute_band_m", 0.0) or 0.0) * 1000.0
            # None = not measured this poll (MANUAL's netting mute then uses
            # the full corridor); inf = nothing supported beyond the band.
            beyond_band_mm = None
            p50 = None
            valid_pct = None

            if robot_half_mm > 0:
                import math
                # Query with the FULL depth-frame height, not band.shape[0].
                # `band` is a vertical CROP of the frame (frame[y0:y1, :]), so
                # asking for intrinsics at the band height would describe a
                # differently-cropped sensor readout. Only fx/cx are used here
                # and both are horizontal, so the distinction does not change
                # today's numbers — but it would silently corrupt fy/cy for any
                # future caller.
                fx, _fy, cx, _cy = self._intrinsics_for(w, frame.shape[0])
                threshold = fx * robot_half_mm

                x_offsets = np.abs(np.arange(w, dtype=np.float32) - cx)
                depths_f = band.astype(np.float32)
                in_corridor = (depths_f * x_offsets[np.newaxis, :]) <= threshold
                valid_mask = (band > min_depth_mm) & in_corridor
                speckle_src = band
                valid_raw = band[valid_mask]
                valid_depths = valid_raw
            else:
                rw = self._obs_cfg.roi_width_pct
                x0 = int(w * (0.5 - rw / 2))
                x1 = int(w * (0.5 + rw / 2))
                roi = band[:, x0:x1]
                valid_mask = roi > min_depth_mm
                speckle_src = roi
                valid_raw = roi[valid_mask]
                valid_depths = valid_raw

            # Use device-side spatial calculator for median only.
            if in_spatial is not None:
                try:
                    spatial_locations = in_spatial.getSpatialLocations()
                    if len(spatial_locations) > 1:
                        med_z_mm = float(spatial_locations[1].spatialCoordinates.z)
                        if med_z_mm > 0:
                            p50 = med_z_mm
                except Exception:
                    pass

            # Corridor distance — may be inf when person bbox fills the ROI.
            # p5_mm keeps its field name but is now the support-backed near
            # estimate (k-th smallest with a min pixel floor), not a raw 5th
            # percentile. See _corridor_near_distance_mm.
            corridor_p5_mm = float("inf")
            # The near distance BEFORE persistence (max of the last polls):
            # the person-stop hold releases on the cautious reading.
            corridor_raw_mm = float("inf")
            corridor_rejected = False
            # Density and support use the pixels BEFORE the speckle filter:
            # dropping speckle must never turn a measurable corridor into a
            # rejected (published as clear) one.
            n_valid = int(valid_raw.size)
            corridor_support_px = n_valid
            speckle_fallback = False
            corridor_valid_pct = 0.0
            corridor_near_px = 0
            if robot_half_mm > 0:
                corridor_pixel_count = int(in_corridor.sum())
            else:
                corridor_pixel_count = int(roi.size)
            # Support floor: the larger of the absolute floor and a fraction
            # of the corridor. Max-disparity noise after sunset was >= 5
            # percent of the VALID pixels (2026-09-19 19:53), which beat the
            # absolute floor; it is well under 2 percent of the corridor.
            min_support_px = _corridor_min_support_px(
                int(getattr(self._obs_cfg, "corridor_min_support_px", 400)),
                float(getattr(self._obs_cfg, "corridor_min_support_frac", 0.0)),
                corridor_pixel_count,
            )
            # Speckle filter, run only where it can matter: with fewer near
            # pixels than the support floor the reading is beyond
            # slow_distance_m either way, and a near region above
            # corridor_speckle_max_near_px can only be a real surface (keep
            # the cautious unfiltered reading; this also bounds the cost).
            speckle_px = 0
            near_raw = int((valid_raw <= slow_mm).sum()) if n_valid else 0
            if min_support_px <= near_raw <= speckle_max_near:
                kept_mask, speckle_px = _drop_unsupported_near_pixels(
                    speckle_src, valid_mask, slow_mm, speckle_window, speckle_min_n)
                if speckle_px:
                    valid_depths = speckle_src[kept_mask]
            if n_valid == 0:
                corridor_rejected = True
            else:
                if corridor_pixel_count > 0:
                    corridor_valid_pct = (n_valid / corridor_pixel_count) * 100.0
                # How many valid pixels claim to be inside the slow-down
                # range: logged so the next phantom can be sized directly.
                corridor_near_px = int((valid_depths <= slow_mm).sum())
                if corridor_valid_pct < min_valid_pct or n_valid < min_support_px:
                    corridor_rejected = True
                else:
                    near_mm = _corridor_near_distance_mm(valid_depths, min_support_px)
                    if near_mm is None and speckle_px:
                        # The filter left too few pixels to measure: keep the
                        # unfiltered reading (the pre-2026-09-26 behaviour).
                        near_mm = _corridor_near_distance_mm(valid_raw, min_support_px)
                        speckle_fallback = True
                    if near_mm is None:
                        corridor_rejected = True
                    else:
                        # Persistence BEFORE the YOLO safety-tier override so a
                        # stop-tier detection stays immediate.
                        corridor_raw_mm = float(near_mm)
                        corridor_p5_mm = self._corridor_persistence.update(near_mm)
                        # Netting mute: the reading of the open view beyond the
                        # netting band, from the same pixels as near_mm. RAW, no
                        # persistence: the mute's band-entry watch must see the
                        # nearest sample of an approaching object (a max() over
                        # polls can hide it, Grok aaae734d), and a phantom here
                        # only slows the robot.
                        if netting_band_mm > 0.0:
                            beyond_band_mm = _beyond_band_near_mm(
                                valid_raw if speckle_fallback else valid_depths,
                                netting_band_mm, min_support_px,
                            )

            if corridor_rejected:
                self._corridor_persistence.reset()
            # Masked pixels inside the corridor. A zeroed pixel has depth 0,
            # and depth 0 counts as inside the corridor (robot_half_mm path),
            # so every masked pixel is in the corridor's pixel count; in the
            # fixed-ROI path only the ROI columns count.
            corridor_masked_px = 0
            if person_masked is not None:
                if robot_half_mm > 0:
                    corridor_masked_px = int(person_masked.sum())
                else:
                    corridor_masked_px = int(person_masked[:, x0:x1].sum())
            # Blind-depth floor input: written before either publish path
            # below, so a rejected ("clear") poll is visible too.
            with self._lock:
                self._corridor_quality = (
                    time.monotonic(), bool(corridor_rejected),
                    float(corridor_valid_pct), int(corridor_support_px),
                    int(corridor_masked_px), int(corridor_pixel_count),
                )

            # Canonical YOLO person/animal stop tier — see
            # _apply_safety_tier_override. A "stop"-tier detection within
            # safety_stop_radius_m forces the effective obstacle distance to 0,
            # regardless of what the depth corridor reports.
            safety_stop_radius = float(getattr(self._obs_cfg, "safety_stop_radius_m", 0.8))
            safety_stop_bbox_width = float(getattr(self._obs_cfg, "safety_stop_bbox_width", 0.0))
            with self._lock:
                all_dets = list(self._all_dets_state.detections)
                det_fresh_ts = self._det_fresh_ts
                hold_levels = (
                    self._person_hold_release_req,
                    self._person_hold_autonomous,
                    self._person_hold_fwd_neutral,
                    self._person_hold_levels_ts,
                    self._person_hold_follow_me,
                )
            effective_min_mm, _stop_det = self._apply_safety_tier_override(
                all_dets, corridor_p5_mm, safety_stop_radius,
                safety_stop_bbox_width=safety_stop_bbox_width,
            )
            if _stop_det is not None:
                logger.info(
                    "Safety STOP: %s at %.2fm (< %.1fm radius)",
                    _stop_det.label_name, _stop_det.z_m, safety_stop_radius,
                )
            if self._person_hold_enabled:
                effective_min_mm = self._update_person_stop_hold(
                    effective_min_mm, _stop_det, all_dets, det_fresh_ts,
                    hold_levels, corridor_raw_mm, corridor_rejected,
                    corridor_valid_pct, safety_stop_radius, safety_stop_bbox_width,
                )

            if effective_min_mm == float("inf"):
                # Fresh frame, corridor genuinely empty, no safety-tier trigger.
                # Update the depth-state timestamp so get_min_distance() reports a
                # fresh age (not stale) and consumers treat this as "corridor clear".
                # Do NOT skip the timestamp update — that would make a live but
                # empty corridor indistinguishable from a sensor failure.
                now_clear = time.monotonic()
                with self._lock:
                    self._depth_quality_reject_count += 1
                    self._depth_state.min_distance_m = float("inf")
                    self._depth_state.timestamp = now_clear
                    self._last_depth_poll_ts = now_clear
                    self._last_depth_error_msg = ""
                return

            p5 = effective_min_mm if corridor_rejected else corridor_p5_mm

            self._depth_stats_counter += 1
            if self._depth_stats_counter >= self._depth_stats_decimation:
                self._depth_stats_counter = 0
                band_small = band[::4, ::4]
                if robot_half_mm > 0:
                    x_off_small = np.abs(np.arange(band_small.shape[1], dtype=np.float32) - band_small.shape[1] / 2.0)
                    fx_small = fx * (band_small.shape[1] / w)
                    thr_small = fx_small * robot_half_mm
                    d_small = band_small.astype(np.float32)
                    corr_mask = (d_small * x_off_small[np.newaxis, :]) <= thr_small
                    stat_valid = band_small[(band_small > 0) & corr_mask]
                else:
                    stat_valid = band_small[band_small > 0]
                total_pixels = band_small.size
                if stat_valid.size > 0:
                    if p50 is None:
                        p50 = float(np.median(stat_valid))
                    valid_pct = (stat_valid.size / total_pixels) * 100.0 if total_pixels > 0 else 0.0

            now = time.monotonic()
            with self._lock:
                prev_stats = self._depth_state.stats
            if p50 is None:
                p50 = prev_stats.p50_mm if prev_stats.p50_mm > 0 else p5
            if valid_pct is None:
                valid_pct = prev_stats.valid_pixel_pct
            effective_min_m = effective_min_mm / 1000.0
            stats = DepthStats(
                min_distance_m=effective_min_m,
                p5_mm=p5,
                p50_mm=p50,
                valid_pixel_pct=round(valid_pct, 1),
                corridor_valid_pct=round(corridor_valid_pct, 1),
                corridor_support_px=int(corridor_support_px),
                corridor_near_px=int(corridor_near_px),
                timestamp=now,
                corridor_speckle_px=int(speckle_px),
                corridor_speckle_fallback=bool(speckle_fallback),
                beyond_band_m=None if beyond_band_mm is None else beyond_band_mm / 1000.0,
            )
            with self._lock:
                self._depth_state.min_distance_m = effective_min_m
                self._depth_state.timestamp = now
                self._depth_state.stats = stats
                self._last_depth_poll_ts = now
                self._last_depth_error_msg = ""
        except Exception as e:
            with self._lock:
                self._last_depth_error_msg = self._format_err("poll_depth", e)
            # A fatal device/comm failure (USB drop) must end the session so the
            # supervisor rebuilds — re-raise it. Frame-level glitches stay
            # swallowed so a single bad frame never tears the pipeline down.
            if self._is_fatal_comm_error(e):
                raise
            logger.debug("Depth poll error", exc_info=True)

    def _get_label_name(self, label: int) -> str:
        """Map a detection label index to a human-readable name."""
        det_cfg = self._det_cfg
        if det_cfg is not None and det_cfg.model_type == "yolov8n":
            names = det_cfg.coco_classes
            if 0 <= label < len(names):
                return names[label]
        return str(label)

    def _get_safety_tier(self, label: int) -> str:
        """Return 'stop', 'slow', or 'log' for a detection label."""
        det_cfg = self._det_cfg
        if det_cfg is None or det_cfg.model_type != "yolov8n":
            return "log"
        if label in det_cfg.stop_class_ids:
            return "stop"
        if label in det_cfg.slow_class_ids:
            return "slow"
        return "log"

    def _update_person_stop_hold(self, effective_min_mm: float, stop_det, all_dets,
                                 det_fresh_ts, levels, corridor_raw_mm: float,
                                 corridor_rejected: bool, corridor_valid_pct: float,
                                 safety_stop_radius: float,
                                 safety_stop_bbox_width: float) -> float:
        """Run the person-stop hold for one depth poll (vision worker only).

        Returns the effective distance: 0.0 while the hold is applied, else
        ``effective_min_mm`` unchanged (the stateless stop acts as before).
        The evidence counts only on a poll whose detection packet refreshed
        the stream clock since the previous poll and is not older than
        ``vision_stale_s``: a frozen list never releases the hold.
        ``levels`` is (release, autonomous, forward_neutral, written_ts)
        from set_person_stop_hold_inputs; stale or missing levels fail
        strict. No exception leaves this method: on one it logs once at
        WARNING and returns 0.0 when the hold was active or this poll
        triggered (an operator release still ends the hold), else the
        stateless value. See pi_app/control/person_stop_hold.py.
        """
        now = time.monotonic()
        hold = self._person_hold
        was_active = hold.active
        release_ok = False   # the operator release, once the levels are judged
        try:
            release_req, autonomous, fwd_neutral, levels_ts = levels[:4]
            follow_me = len(levels) > 4 and levels[4] is True
            levels_age = None if levels_ts is None else now - levels_ts
            if levels_age is None or levels_age > self._person_hold_levels_max_age_s:
                if not self._person_hold_levels_warned:
                    logger.warning(
                        "Person stop hold: control-loop levels %s; assuming autonomous, "
                        "no operator release, stick not neutral",
                        "never written" if levels_age is None else "%.1f s old" % levels_age,
                    )
                    self._person_hold_levels_warned = True
                release_req, autonomous, fwd_neutral = False, True, False
                follow_me = False
            elif self._person_hold_levels_warned:
                logger.warning("Person stop hold: control-loop levels fresh again")
                self._person_hold_levels_warned = False
            release_ok = release_req is True
            fresh = (
                det_fresh_ts is not None
                and det_fresh_ts != self._person_hold_seen_det_ts
                and (now - det_fresh_ts) <= self._vision_stale_s
            )
            if fresh:
                self._person_hold_seen_det_ts = det_fresh_ts
            # Every stop-tier box that alone forces the stateless stop, by
            # the canonical rule (the override returns only the first).
            trigger_dets = [
                d for d in all_dets
                if getattr(d, "safety_tier", "") == "stop"
                and self._apply_safety_tier_override(
                    [d], float("inf"), safety_stop_radius,
                    safety_stop_bbox_width=safety_stop_bbox_width)[1] is not None
            ] if stop_det is not None else []
            before = hold.snapshot()
            held = hold.update(
                now=now,
                triggered=stop_det is not None,
                detections=all_dets,
                fresh_detections=fresh,
                corridor_mm=corridor_raw_mm,
                corridor_rejected=corridor_rejected,
                corridor_valid_pct=corridor_valid_pct,
                stop_det=stop_det,
                trigger_dets=trigger_dets,
                operator_release=release_req,
                autonomous=autonomous,
                forward_neutral=fwd_neutral,
                follow_me=follow_me,
            )
            snap = hold.snapshot()
        except Exception as e:  # noqa: BLE001 - the stateless stop must survive
            if not self._person_hold_error_logged:
                logger.warning("Person stop hold update failed (holding): %r", e)
                self._person_hold_error_logged = True
            try:
                if release_ok:
                    hold.force_release("operator")
                    was_active = False
                with self._lock:
                    self._person_hold_snapshot = hold.snapshot()
            except Exception:
                pass
            return 0.0 if (was_active or stop_det is not None) else effective_min_mm
        with self._lock:
            self._person_hold_snapshot = snap
        # WARNING level: the app installs no logging handler, so INFO is
        # dropped from the journal. Edges only.
        if held and not was_active:
            logger.warning(
                "Person stop HOLD engaged (%s): %s %s%s",
                snap.reason, snap.chain or "?",
                getattr(stop_det, "depth_status", "") if stop_det is not None else "",
                (" OPERATOR-ONLY (%s)" % snap.operator_only_reason) if snap.operator_only else "",
            )
        elif held and snap.operator_only and not before.operator_only:
            logger.warning(
                "Person stop HOLD operator-only (%s): ends only with the arm switch off, "
                "a FOLLOW_ME toggle, or stop then GO on the waypoint page",
                snap.operator_only_reason,
            )
        if held and snap.rechains > before.rechains:
            logger.warning(
                "Person stop HOLD re-chained (walk-up %d): operator-only cleared; "
                "releases when that person is seen beyond %.1f m",
                snap.rechains, self._person_hold._release_m,
            )
        if held and snap.split_merges > before.split_merges and before.split_merges == 0:
            logger.warning("Person stop HOLD: one person split into two boxes, kept as one object")
        if was_active and not held:
            logger.warning("Person stop HOLD released: %s", snap.reason)
        return 0.0 if held else effective_min_mm

    @staticmethod
    def _apply_safety_tier_override(detections, corridor_p5_mm: float,
                                    safety_stop_radius_m: float,
                                    safety_stop_bbox_width: float = 0.0):
        """Canonical YOLO person/animal stop tier (pure, hardware-free).

        Lowers the effective forward obstacle distance (mm) for "stop"-tier
        detections:
          * a stop-tier detection within ``safety_stop_radius_m`` forces a hard
            stop — returns (0.0, that detection);
          * a more-distant stop-tier detection nearer than the corridor reading
            pulls the effective distance down to it;
          * a stop-tier detection with no usable range and whose bbox width
            >= ``safety_stop_bbox_width`` forces the same hard stop. No usable
            range means: z_m <= 0 with a depth_status that is not "ok" (a
            missing depth_status counts as not "ok", 2026-11-10), or a NaN or
            non-numeric z_m whatever its depth_status. z_m <= 0 with an
            explicit "ok" is skipped. Default 0.0 disables the size rule so
            existing callers are unchanged. Detections with z_m <= 0 are
            ignored by the distance rule (unchanged).

        The returned distance is what poll_depth stores as ``min_distance_m``,
        so it flows through get_min_distance() ->
        ObstacleAvoidanceController.compute_throttle_scale(); 0.0 mm yields
        throttle scale 0.0 (full stop). This is the single, canonical stop tier.
        It has no memory; _update_person_stop_hold (2026-11-10) keeps the
        stop after a trigger until positive evidence or the operator.

        Returns (effective_min_mm, stop_det) where ``stop_det`` is the detection
        that forced the hard stop, else ``None``.
        """
        effective_min_mm = corridor_p5_mm
        width_thresh = float(safety_stop_bbox_width)
        # Total function (2026-11-10): a malformed detection never raises. An
        # unreadable depth counts as unknown (never "ok"), so the width
        # backstop still applies; a box that cannot be read is skipped, and
        # the other detections are still evaluated.
        try:
            det_iter = iter(detections)
        except Exception:
            return effective_min_mm, None
        while True:
            try:
                det = next(det_iter)
            except StopIteration:
                break
            except Exception:
                # A broken iterator cannot be resumed; the detections not
                # yet read are unseen, so fail safe: stop.
                return 0.0, None
            try:
                if getattr(det, "safety_tier", "") != "stop":
                    continue
                z_m = getattr(det, "z_m", 0)
                z_ok = isinstance(z_m, numbers.Real) and z_m == z_m
                if z_ok and z_m > 0:
                    if z_m < safety_stop_radius_m:
                        return 0.0, det
                    det_mm = z_m * 1000.0
                    if det_mm < effective_min_mm:
                        effective_min_mm = det_mm
                    continue
                if width_thresh <= 0.0:
                    continue
                # z_m <= 0 with a known depth_status "ok" is a real "no
                # range" reading (unchanged). An unreadable z_m or a missing
                # depth_status is unknown, so the width rule applies.
                if z_ok and getattr(det, "depth_status", None) == "ok":
                    continue
                bbox = getattr(det, "bbox", None)
                if bbox is None or len(bbox) < 4:
                    continue
                width = float(bbox[2]) - float(bbox[0])
                if width >= width_thresh:
                    return 0.0, det
            except Exception:
                continue
        return effective_min_mm, None

    @staticmethod
    def _parse_yolo_tensor(
        tensor,
        conf_thresh: float,
        nms_thresh: float,
        input_w: int,
        input_h: int,
    ) -> list:
        """Parse a YOLOv8 NNData raw tensor to detected boxes.

        The ultralytics ONNX export produces output0 shape (1, 84, N):
          rows 0-3: cx, cy, w, h in PIXEL coordinates for the NN input image
          rows 4-83: 80 COCO class scores (post-sigmoid)

        Returns list of (label_int, conf, xmin_norm, ymin_norm, xmax_norm, ymax_norm).
        """
        import cv2
        import numpy as np

        arr = np.array(tensor)
        if arr.ndim == 3:
            arr = arr[0]   # (84, N)
        arr = arr.T        # (N, 84)

        scores = arr[:, 4:]               # (N, 80)
        max_scores = scores.max(axis=1)   # (N,)
        mask = max_scores >= conf_thresh
        arr_f = arr[mask]
        if arr_f.shape[0] == 0:
            return []

        cls_ids = scores[mask].argmax(axis=1)   # (M,)
        cls_scores = scores[mask].max(axis=1)   # (M,)

        cx = arr_f[:, 0]; cy = arr_f[:, 1]
        bw = arr_f[:, 2]; bh = arr_f[:, 3]
        x1 = cx - bw / 2.0; y1 = cy - bh / 2.0
        x2 = cx + bw / 2.0; y2 = cy + bh / 2.0

        results = []
        for c in np.unique(cls_ids):
            idxs = np.where(cls_ids == c)[0]
            boxes_px = [
                [float(x1[i]), float(y1[i]),
                 float(x2[i] - x1[i]), float(y2[i] - y1[i])]
                for i in idxs
            ]
            confs = [float(cls_scores[i]) for i in idxs]
            keep = cv2.dnn.NMSBoxes(boxes_px, confs, conf_thresh, nms_thresh)
            if keep is None:
                continue
            keep = keep.flatten() if hasattr(keep, "flatten") else list(keep)
            for ki in keep:
                i = idxs[int(ki)]
                x1n = max(0.0, float(x1[i]) / input_w)
                y1n = max(0.0, float(y1[i]) / input_h)
                x2n = min(1.0, float(x2[i]) / input_w)
                y2n = min(1.0, float(y2[i]) / input_h)
                results.append((int(c), float(cls_scores[i]), x1n, y1n, x2n, y2n))
        return results

    def _sample_person_depth_from_bbox(self, bbox, depth_frame) -> PersonDepthSample:
        """Full person-range sample (torso ROI, support floor; height is diagnostic).

        Never raises: a sampler exception (H5, e.g. int(nan) from a NaN bbox)
        becomes depth_status "no_frame", z_m 0.0 so the person list is still
        published. WARNING is logged once per episode.
        """
        fx = 1.0
        cx_principal = 0.0
        if depth_frame is not None:
            dh, dw = depth_frame.shape[0], depth_frame.shape[1]
            fx, _fy, cx_principal, _cy = self._intrinsics_for(dw, dh)
        cfg = self._fm_cfg
        try:
            sample = sample_person_depth(
                bbox,
                depth_frame,
                fx,
                cx_principal,
                person_depth_sample_min_m=float(
                    getattr(cfg, "person_depth_sample_min_m", 0.30)
                ),
                person_depth_sample_max_m=float(getattr(cfg, "person_depth_sample_max_m", 9.0)),
                person_depth_min_valid_px=int(getattr(cfg, "person_depth_min_valid_px", 12)),
                person_depth_min_valid_frac=float(getattr(cfg, "person_depth_min_valid_frac", 0.02)),
                person_assumed_height_m=float(getattr(cfg, "person_assumed_height_m", 1.75)),
                person_depth_height_veto_ratio=float(
                    getattr(cfg, "person_depth_height_veto_ratio", 0.0)
                ),
                person_depth_fullheight_max_m=float(
                    getattr(cfg, "person_depth_fullheight_max_m", 3.5)
                ),
                person_depth_max_spread_m=float(
                    getattr(cfg, "person_depth_max_spread_m", 1.0)
                ),
                detect_camera_vfov_deg=float(getattr(cfg, "detect_camera_vfov_deg", 42.13)),
            )
            self._person_sample_exc_logged = False
            return sample
        except Exception as exc:
            if not self._person_sample_exc_logged:
                logger.warning(
                    "Person-depth sampler failed (%s); publishing no_frame",
                    exc,
                    exc_info=True,
                )
                self._person_sample_exc_logged = True
            return PersonDepthSample(depth_status="no_frame")

    def _compute_spatial_from_depth(
        self,
        x1_n: float,
        y1_n: float,
        x2_n: float,
        y2_n: float,
        depth_frame,
    ) -> tuple:
        """Sample the stereo depth frame at a bbox to get (x_m, z_m).

        Delegates to the torso-band sampler. z_m is 0.0 when the sample is
        not "ok" (no frame, too few valid pixels, far_veto, ambiguous, or
        height veto if that check is enabled). Existing callers that only
        want the pair keep this signature.
        """
        sample = self._sample_person_depth_from_bbox(
            (x1_n, y1_n, x2_n, y2_n), depth_frame,
        )
        return sample.x_m, sample.z_m

    def _assign_track_ids(self, persons: list) -> list:
        """Run the host-side tracklet layer over person detections.

        Returns a new list of PersonDetection with ``track_id`` populated
        (confirmed tracklets only; None otherwise). Used by the parse paths the
        OAK device doesn't track itself. Order is preserved.
        """
        if not persons:
            # Still advance the tracker so unmatched tracklets age out correctly.
            self._tracklet_tracker.update([])
            return persons
        # Depths ride along so association can reject an IoU match whose depth
        # jumped (a closer occluder inheriting the operator's id).
        track_ids = self._tracklet_tracker.update(
            [p.bbox for p in persons], depths=[p.z_m for p in persons]
        )
        return [replace(p, track_id=tid) for p, tid in zip(persons, track_ids)]

    def _reset_det_sequence_locked(self) -> None:
        """New device session: forget the last NN sequence. Caller holds the lock.

        A reconnect restarts the device sequence counter. Without this the
        new session's packets (lower sequence numbers) would never refresh
        the clock. ``_det_fresh_ts`` is kept, so the age keeps growing from
        the old session's last packet: an outage longer than
        ``vision_stale_s`` reads stale until the new session's first packet.
        ``_det_session_seen`` goes False: until that first packet the stop
        tier sees only the old session's list (first-packet gate).
        """
        self._det_last_seq = None
        self._det_seq_stuck_packets = 0
        self._det_session_seen = False

    def _note_det_packet_freshness(self, msg, publish_ts: float) -> None:
        """Update detection-stream freshness. Caller holds ``self._lock``.

        A packet refreshes ``_det_fresh_ts`` when its sequence number is
        missing or greater than the last one seen. The stored time is the
        host-synced capture time, or ``publish_ts`` when the capture time
        is missing. A sequence that did not advance (equal or lower) leaves
        the clock where it is and increments ``_det_seq_stuck_packets``.
        The count resets only when the sequence advances. A lower sequence
        inside one session does not refresh. Each new device session clears
        the last sequence (see the session start in _run_pipeline_once),
        because a reconnect restarts the device counter.
        """
        seq = _nn_msg_sequence_num(msg)
        prev = self._det_last_seq
        if seq is None or prev is None or seq > prev:
            capture = _nn_msg_capture_ts(msg)
            self._det_fresh_ts = publish_ts if capture is None else capture
            self._det_last_seq = seq
            if not self._det_session_seen:
                self._det_session_seen = True
                logger.warning(
                    "OAK: first detection packet of this device session; the "
                    "person/animal stop sees live detections again"
                )
            if seq is not None and (prev is None or seq > prev):
                self._det_seq_stuck_packets = 0
        else:
            self._det_seq_stuck_packets += 1

    def _poll_detections(self, det_q) -> None:
        """Extract person detections with spatial coordinates.

        For YOLOv8 (80 COCO classes):
          - Parses raw NNData tensor on the host (NeuralNetwork node).
          - Applies host-side NMS; computes spatial coords from depth frame.
          - Builds PersonDetection list for Follow Me from class-0 detections.
          - Builds ObjectDetection list for all classes for safety-tier awareness.

        For MobileNet-SSD (backward-compat):
          - Behaviour is identical to the original implementation.
        """
        try:
            in_det = det_q.tryGet()
            if in_det is None:
                return
            while True:
                newer = det_q.tryGet()
                if newer is None:
                    break
                in_det = newer

            det_now = time.monotonic()
            det_latency_s = _nn_msg_latency_s(in_det)
            with self._lock:
                _record_event_ts(self._det_event_ts, det_now)
                self._det_latency_s = det_latency_s

            person_label = self._person_label
            fm_conf = self._fm_cfg.detection_confidence
            persons: list[PersonDetection] = []
            all_dets: list[ObjectDetection] = []

            # --- YOLOv8 NeuralNetwork path: raw tensor output ---
            if hasattr(in_det, "getAllLayerNames"):
                det_cfg = self._det_cfg
                conf_thresh = det_cfg.confidence_threshold if det_cfg else 0.45
                nms_thresh = det_cfg.nms_threshold if det_cfg else 0.5
                input_w = det_cfg.input_width if det_cfg else 640
                input_h = det_cfg.input_height if det_cfg else 352

                try:
                    raw = in_det.getTensor("output0")
                except Exception:
                    layer_names = in_det.getAllLayerNames()
                    raw = in_det.getTensor(layer_names[0]) if layer_names else None
                if raw is None:
                    return

                parsed = self._parse_yolo_tensor(raw, conf_thresh, nms_thresh, input_w, input_h)
                with self._lock:
                    depth_frame = self._depth_state.raw_frame

                for (cls_id, conf, x1n, y1n, x2n, y2n) in parsed:
                    bbox = (x1n, y1n, x2n, y2n)
                    sample = self._sample_person_depth_from_bbox(bbox, depth_frame)
                    x_m, z_m = sample.x_m, sample.z_m
                    label_name = self._get_label_name(cls_id)
                    tier = self._get_safety_tier(cls_id)
                    all_dets.append(ObjectDetection(
                        label=cls_id, label_name=label_name, confidence=conf,
                        x_m=x_m, z_m=z_m, bbox=bbox, safety_tier=tier,
                        depth_status=sample.depth_status,
                    ))
                    if cls_id == person_label and conf >= fm_conf:
                        persons.append(PersonDetection(
                            x_m=x_m, z_m=z_m, confidence=conf, bbox=bbox,
                            depth_status=sample.depth_status,
                            depth_valid_px=sample.depth_valid_px,
                            depth_roi_px=sample.depth_roi_px,
                            z_stereo_m=sample.z_stereo_m,
                            z_height_m=sample.z_height_m,
                            z_spread_m=sample.z_spread_m,
                        ))

                persons = self._assign_track_ids(persons)
                with self._lock:
                    publish_ts = time.monotonic()
                    self._det_state.persons = persons
                    self._det_state.timestamp = publish_ts
                    self._all_dets_state.detections = all_dets
                    self._all_dets_state.timestamp = publish_ts
                    self._last_detection_poll_ts = publish_ts
                    self._note_det_packet_freshness(in_det, publish_ts)
                    self._last_detection_error_msg = ""
                return

            tracklets = getattr(in_det, "tracklets", None)
            if tracklets is not None:
                # ObjectTracker output: tracklets already filtered to person_label
                for trk in tracklets:
                    src = getattr(trk, "srcImgDetection", None)
                    if src is None:
                        continue
                    is_person = (
                        getattr(src, "label", None) == person_label
                        or getattr(src, "labelName", "") == "person"
                    )
                    if not is_person:
                        continue
                    conf = float(getattr(src, "confidence", 0.0))
                    if conf < fm_conf:
                        continue
                    st = getattr(trk, "status", None)
                    st_name = getattr(st, "name", str(st)).upper() if st is not None else ""
                    if "LOST" in st_name or "REMOVED" in st_name:
                        continue
                    spatial = getattr(trk, "spatialCoordinates", None)
                    if spatial is None:
                        spatial = getattr(src, "spatialCoordinates", None)
                    if spatial is None:
                        continue
                    track_id = None
                    if hasattr(trk, "id"):
                        try:
                            tid = int(getattr(trk, "id"))
                            track_id = tid if tid >= 0 else None
                        except Exception:
                            track_id = None
                    x_m = float(getattr(spatial, "x", 0.0)) / 1000.0
                    z_m = float(getattr(spatial, "z", 0.0)) / 1000.0
                    bbox = (
                        float(getattr(src, "xmin", 0.0)),
                        float(getattr(src, "ymin", 0.0)),
                        float(getattr(src, "xmax", 0.0)),
                        float(getattr(src, "ymax", 0.0)),
                    )
                    depth_status = "ok" if z_m > 0.0 else "no_frame"
                    persons.append(PersonDetection(
                        x_m=x_m, z_m=z_m, confidence=conf, bbox=bbox, track_id=track_id,
                        depth_status=depth_status,
                    ))
                    all_dets.append(ObjectDetection(
                        label=person_label,
                        label_name="person",
                        confidence=conf,
                        x_m=x_m,
                        z_m=z_m,
                        bbox=bbox,
                        safety_tier=self._get_safety_tier(person_label),
                        depth_status=depth_status,
                    ))
            else:
                # Raw SpatialDetectionNetwork output (all classes for YOLO, person-only for MobileNet)
                for det in getattr(in_det, "detections", []):
                    label = int(getattr(det, "label", -1))
                    label_name = getattr(det, "labelName", None) or self._get_label_name(label)
                    conf = float(getattr(det, "confidence", 0.0))
                    spatial = getattr(det, "spatialCoordinates", None)
                    if spatial is None:
                        continue
                    x_m = float(getattr(spatial, "x", 0.0)) / 1000.0
                    z_m = float(getattr(spatial, "z", 0.0)) / 1000.0
                    bbox = (
                        float(getattr(det, "xmin", 0.0)),
                        float(getattr(det, "ymin", 0.0)),
                        float(getattr(det, "xmax", 0.0)),
                        float(getattr(det, "ymax", 0.0)),
                    )
                    tier = self._get_safety_tier(label)
                    depth_status = "ok" if z_m > 0.0 else "no_frame"
                    all_dets.append(ObjectDetection(
                        label=label, label_name=label_name, confidence=conf,
                        x_m=x_m, z_m=z_m, bbox=bbox, safety_tier=tier,
                        depth_status=depth_status,
                    ))
                    # Person filter: Follow Me only cares about the person class
                    is_person = label == person_label or label_name == "person"
                    if is_person and conf >= fm_conf:
                        persons.append(PersonDetection(
                            x_m=x_m, z_m=z_m, confidence=conf, bbox=bbox,
                            depth_status=depth_status,
                        ))
                    elif tier in ("stop", "slow") and label != person_label:
                        logger.debug(
                            "Safety-tier detection: %s (label=%d conf=%.2f z=%.1fm tier=%s)",
                            label_name, label, conf, z_m, tier,
                        )
                # Raw SpatialDetectionNetwork carries no track ids — assign host-side.
                persons = self._assign_track_ids(persons)

            with self._lock:
                publish_ts = time.monotonic()
                self._det_state.persons = persons
                self._det_state.timestamp = publish_ts
                self._all_dets_state.detections = all_dets
                self._all_dets_state.timestamp = publish_ts
                self._last_detection_poll_ts = publish_ts
                self._note_det_packet_freshness(in_det, publish_ts)
                self._last_detection_error_msg = ""
        except Exception as e:
            with self._lock:
                self._last_detection_error_msg = self._format_err("poll_detections", e)
            if self._is_fatal_comm_error(e):
                raise
            logger.debug("Detection poll error", exc_info=True)

    def _poll_rgb(self, rgb_q) -> None:
        """Grab the latest RGB preview frame from the NN passthrough."""
        try:
            msg = rgb_q.tryGet()
            if msg is None:
                return
            frame = msg.getCvFrame()
            with self._lock:
                self._rgb_state.frame = frame
                self._rgb_state.timestamp = time.monotonic()
                self._last_rgb_poll_ts = self._rgb_state.timestamp
                self._last_rgb_error_msg = ""
        except Exception as e:
            with self._lock:
                self._last_rgb_error_msg = self._format_err("poll_rgb", e)
            if self._is_fatal_comm_error(e):
                raise
            logger.debug("RGB poll error", exc_info=True)

    @staticmethod
    def _extract_imu_device_ts_s(pkt) -> float:
        """Best-effort device timestamp (seconds) from a depthai IMU packet."""
        device_ts_s = 0.0
        gyro = getattr(pkt, "gyroscope", None)
        accel = getattr(pkt, "acceleroMeter", None)
        for ts_src in (gyro, accel, pkt):
            if ts_src is None:
                continue
            ts = None
            try:
                getter = getattr(ts_src, "getTimestampDevice", None)
                if callable(getter):
                    ts = getter()
                elif hasattr(ts_src, "timestampDevice"):
                    ts = getattr(ts_src, "timestampDevice")
            except Exception:
                ts = None
            if ts is None:
                try:
                    getter = getattr(ts_src, "getTimestamp", None)
                    if callable(getter):
                        ts = getter()
                    elif hasattr(ts_src, "timestamp"):
                        ts = getattr(ts_src, "timestamp")
                except Exception:
                    ts = None
            if ts is None:
                continue
            try:
                if hasattr(ts, "total_seconds"):
                    device_ts_s = float(ts.total_seconds())
                elif hasattr(ts, "timestamp"):
                    device_ts_s = float(ts.timestamp())
                elif isinstance(ts, (int, float)):
                    device_ts_s = float(ts)
            except Exception:
                device_ts_s = 0.0
            if device_ts_s > 0.0:
                break
        return device_ts_s

    def _note_drain_batch(self, m: _ImuMetrics, drain_msg_count: int) -> None:
        """Update drain-batch observability (caller holds lock).

        Records how many host-queue messages were successfully drained in this
        poll. This is **not** host-queue occupancy, remaining depth, or proof of
        nonblocking overwrite loss (DepthAI does not expose those via tryGet).
        """
        if drain_msg_count > m.drain_batch_high_water_msgs:
            m.drain_batch_high_water_msgs = int(drain_msg_count)
        max_sz = max(1, int(m.host_queue_max_size or self._imu_host_queue_max_size))
        if drain_msg_count >= max_sz:
            m.drain_batch_full_size_events += 1
        elif drain_msg_count >= int(max_sz * IMU_DRAIN_BATCH_LARGE_FRAC):
            m.drain_batch_large_events += 1

    # A VIO session that ends twice in a row within this many seconds
    # disables VIO until the next process start (the camera comes first).
    _VIO_SHORT_SESSION_S = 60.0
    _VIO_SHORT_SESSION_LIMIT = 2

    def _note_vio_session_end(self, duration_s: float) -> None:
        """Count short VIO sessions; disable VIO after repeated ones."""
        with self._lock:
            was_active = self._vio_active
            self._vio_active = False
            if not was_active or self._stop_event.is_set():
                return
            if duration_s < self._VIO_SHORT_SESSION_S:
                self._vio_short_sessions += 1
            else:
                self._vio_short_sessions = 0
            if (self._vio_short_sessions >= self._VIO_SHORT_SESSION_LIMIT
                    and not self._vio_disabled_reason):
                self._vio_disabled_reason = (
                    f"{self._vio_short_sessions} sessions in a row ended within "
                    f"{self._VIO_SHORT_SESSION_S:.0f} s"
                )
                logger.warning(
                    "OAK VIO disabled until restart: %s", self._vio_disabled_reason
                )

    def _poll_vio(self, vio_q) -> None:
        """Drain the BasaltVIO pose queue into the log-only tracker."""
        try:
            now = time.monotonic()
            while True:
                msg = vio_q.tryGet()
                if msg is None:
                    break
                p = msg.getTranslation()
                q = msg.getQuaternion()
                with self._lock:
                    self._vio_tracker.update(
                        float(p.x), float(p.y), float(p.z),
                        float(q.qx), float(q.qy), float(q.qz), float(q.qw), now,
                    )
        except Exception as e:
            with self._lock:
                self._vio_errors += 1
                self._last_vio_error_msg = self._format_err("poll_vio", e)
            if self._is_fatal_comm_error(e):
                raise
            logger.debug("VIO poll error", exc_info=True)

    def _poll_imu(self, imu_q) -> None:
        """Drain IMU queue and integrate every packet into producer free-yaw.

        Depth/YOLO/RGB/hand load may delay this poll, so many packets can arrive
        in one drain. Historically only the newest (or a small tail) was kept
        and OakImuReader under-reported chalk turns. Yaw is now integrated here
        for **all** drained packets in timestamp order; the latest sample is
        still published for body-axis diagnostics.

        All successfully tryGet'd messages are consumed/batched — never counted
        as dropped. Nonblocking DepthAI overwrite loss is not observable here.
        """
        try:
            imu_data = imu_q.tryGet()
            if imu_data is None:
                return
            drained_extra = 0
            all_packets = list(getattr(imu_data, "packets", []) or [])
            while True:
                newer = imu_q.tryGet()
                if newer is None:
                    break
                drained_extra += 1
                newer_packets = getattr(newer, "packets", None)
                if newer_packets:
                    all_packets.extend(list(newer_packets))
            # First message + extras drained this poll (all successfully retrieved).
            drain_msg_count = 1 + drained_extra
            if not all_packets:
                with self._lock:
                    m = self._imu_metrics
                    m.queue_msgs_received += drain_msg_count
                    m.queue_msgs_consumed += drain_msg_count
                    # queue_msgs_dropped stays 0: drained msgs are consumed.
                    if drain_msg_count > 0:
                        m.queue_drain_count += 1
                    m.last_drain_msgs = drain_msg_count
                    self._note_drain_batch(m, drain_msg_count)
                return

            total_packets = len(all_packets)
            now = time.monotonic()
            # IMU stall watchdog witness: a message that carried packets.
            with self._lock:
                self._imu_msg_ts = now
                self._imu_session_msg_ts = now
            # RAW requested for VIO: negate y and z to get the RDF values the
            # heading uses (imu_session_reports). One sign, one place.
            with self._lock:
                f = -1.0 if self._imu_flip_yz else 1.0
            parsed: list[ImuPacket] = []
            for pkt in all_packets:
                try:
                    accel = pkt.acceleroMeter
                    gyro = pkt.gyroscope
                    device_ts_s = self._extract_imu_device_ts_s(pkt)
                    # 0.0 from extractor means "not found" → NaN sentinel for producer.
                    dev_for_pkt = device_ts_s if device_ts_s > 0.0 else float("nan")
                    parsed.append(
                        ImuPacket(
                            device_ts_s=dev_for_pkt,
                            host_ts_s=now,
                            gx_rads=float(gyro.x),
                            gy_rads=f * float(gyro.y),
                            gz_rads=f * float(gyro.z),
                            ax_mss=float(accel.x),
                            ay_mss=f * float(accel.y),
                            az_mss=f * float(accel.z),
                        )
                    )
                except Exception:
                    # Skip malformed packet; continue draining the rest.
                    continue

            with self._lock:
                m = self._imu_metrics
                m.queue_msgs_received += drain_msg_count
                # Every successfully drained message is consumed into the batch.
                m.queue_msgs_consumed += drain_msg_count
                # Do not count drained messages as dropped. Overwrite loss from
                # a full nonblocking DepthAI queue is not observable via tryGet.
                if drain_msg_count > 0:
                    m.queue_drain_count += 1
                m.last_drain_msgs = drain_msg_count
                m.last_batch_packets = total_packets
                m.packets_received += total_packets
                m.packets_parsed += len(parsed)
                self._note_drain_batch(m, drain_msg_count)

                # Always integrate every successfully parsed packet (lossless yaw).
                # imu_packet_mode is retained for metrics compatibility only:
                # "latest"/"bounded" no longer drop samples from the yaw path, so
                # packets_coalesced is never incremented (stays 0 by structure).
                before = self._imu_yaw_producer.snapshot()
                snap = self._imu_yaw_producer.ingest(parsed, host_now_s=now)
                integrated_delta = snap.packets_integrated - before.packets_integrated
                m.packets_consumed += max(0, integrated_delta)
                m.packets_integrated = snap.packets_integrated
                m.packets_duplicate = snap.packets_duplicate
                m.packets_regressed = snap.packets_regressed
                m.packets_restart = snap.packets_restart
                m.packets_gap_freeze = snap.packets_gap_freeze
                m.packets_invalid_ts = snap.packets_invalid_ts
                m.packets_backlog_dropped = snap.packets_backlog_dropped
                m.cadence_samples = snap.cadence_samples
                m.cadence_last_s = snap.cadence_last_s
                m.cadence_min_s = snap.cadence_min_s
                m.cadence_max_s = snap.cadence_max_s
                m.cadence_avg_s = snap.cadence_avg_s

                self._imu_state.ax_mss = snap.ax_mss
                self._imu_state.ay_mss = snap.ay_mss
                self._imu_state.az_mss = snap.az_mss
                self._imu_state.gx_rads = snap.gx_rads
                self._imu_state.gy_rads = snap.gy_rads
                self._imu_state.gz_rads = snap.gz_rads
                self._imu_state.timestamp = snap.timestamp if snap.timestamp > 0.0 else now
                self._imu_state.device_timestamp_s = snap.device_timestamp_s
                self._imu_state.cum_yaw_x_rad = snap.cum_yaw_x_rad
                self._imu_state.cum_yaw_y_rad = snap.cum_yaw_y_rad
                self._imu_state.cum_yaw_z_rad = snap.cum_yaw_z_rad
                self._imu_state.cum_yaw_grav_rad = snap.cum_yaw_grav_rad
                self._imu_state.yaw_generation = snap.generation
                self._imu_state.producer_packets_integrated = snap.packets_integrated
                self._imu_state.producer_integrated_time_s = snap.integrated_time_s
                self._imu_state.last_integrated_device_ts_s = snap.last_integrated_device_ts_s
                self._imu_state.stationary = snap.stationary
                self._imu_state.zupt_active = snap.zupt_active
                self._imu_state.bias_gx_dps = snap.bias_gx_dps
                self._imu_state.bias_gy_dps = snap.bias_gy_dps
                self._imu_state.bias_gz_dps = snap.bias_gz_dps
                self._imu_state.producer_cadence_avg_s = snap.cadence_avg_s

                sample_ts = (
                    snap.device_timestamp_s
                    if snap.device_timestamp_s > 0.0
                    else self._imu_state.timestamp
                )
                self._imu_prev_consumed_ts = sample_ts
        except Exception as e:
            # A fatal device/comm failure ends the session — propagate so the
            # supervisor rebuilds. Non-fatal errors keep the existing
            # count-and-warn behaviour below.
            if self._is_fatal_comm_error(e):
                raise
            now = time.monotonic()
            warn_summary = None
            with self._lock:
                m = self._imu_metrics
                m.error_count += 1
                if m.first_error_ts == 0.0:
                    m.first_error_ts = now
                m.last_error_ts = now
                m.last_error_msg = "IMU poll error"
                self._last_imu_error_msg = "poll_imu error"
                # Emit warning on first error, then at most every 30s.
                should_warn = (m.warning_emits == 0) or (now - getattr(self, "_imu_last_warn_ts", 0.0) >= 30.0)
                if should_warn:
                    self._imu_last_warn_ts = now
                    m.warning_emits += 1
                    warn_summary = (
                        m.error_count,
                        m.queue_msgs_received,
                        m.queue_msgs_consumed,
                        m.packets_received,
                        m.packets_integrated,
                        m.packets_backlog_dropped,
                    )
            if warn_summary is not None:
                err_count, q_recv, q_cons, p_recv, p_int, p_drop = warn_summary
                logger.warning(
                    "IMU poll path errors=%d q_recv=%d q_cons=%d p_recv=%d p_integrated=%d p_backlog_drop=%d",
                    err_count, q_recv, q_cons, p_recv, p_int, p_drop,
                )
            logger.debug("IMU poll error", exc_info=True)
