"""
Activity-triggered OAK-D Lite recorder.

Records H.265 video and MCAP data (annotated RGB snapshots, colorized depth,
telemetry) whenever the robot is actively engaged: armed and moving (since
2026-12-17), obstacle avoidance slowing/stopping, or Follow Me mode active.

Threads: the main loop only moves packets into queues (update()). The
OakH265Writer thread owns the video file (open, write, close in queue
order). The OakRecMaint thread converts a closed session to MP4 and prunes
old sessions. Neither file I/O nor ffmpeg runs in the control loop.

A pre-buffer ring keeps the last N seconds of frames in memory so the recording
captures the moment *before* the trigger, not just after.
"""

from __future__ import annotations

import logging
import math
import os
import queue
import re
import shutil
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

logger = logging.getLogger(__name__)

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None  # type: ignore[assignment]
    np = None  # type: ignore[assignment]

try:
    from mcap.writer import Writer as McapWriter
except ImportError:
    McapWriter = None  # type: ignore[assignment,misc]

import sys
sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import OakRecordingConfig, ObstacleAvoidanceConfig
from pi_app.control.follow_me import PersonDetection
from pi_app.hardware.oak_depth import DepthStats


def mcap_detection_dict(d: PersonDetection) -> dict:
    """Serialize one PersonDetection for the MCAP telemetry `detections` array.

    Pure function extracted so tests can exercise the exact production
    serialization instead of a hand-maintained mirror.
    """
    return {
        "x_m": round(d.x_m, 2), "z_m": round(d.z_m, 2),
        "conf": round(d.confidence, 2), "track_id": d.track_id,
        "bbox": [round(b, 3) for b in d.bbox],
    }


# ---------------------------------------------------------------------------
# Recording state machine
# ---------------------------------------------------------------------------

class _RecState:
    IDLE = "IDLE"
    RECORDING = "RECORDING"
    LINGERING = "LINGERING"


# ---------------------------------------------------------------------------
# Telemetry snapshot fed by main loop each tick
# ---------------------------------------------------------------------------

@dataclass
class RecordingTelemetry:
    """Lightweight struct passed from main loop to recorder each tick."""
    timestamp: float  # time.time()
    mode: str  # "MANUAL" or "FOLLOW_ME"
    throttle_scale: float  # 0.0-1.0 from obstacle avoidance
    obstacle_distance_m: float | None
    motor_left: int
    motor_right: int
    is_armed: bool
    depth_stats: DepthStats | None
    person_detections: list[PersonDetection]
    follow_tracking: bool = False
    follow_target_x_m: float | None = None
    follow_target_z_m: float | None = None
    heading_deg: float | None = None
    yaw_rate_dps: float | None = None
    pursuit_mode: str | None = None
    trail_length: int | None = None
    trail_distance_m: float | None = None
    trail_rejected_jump_count: int | None = None
    trail_rejected_speed_count: int | None = None
    follow_target_world_x: float | None = None
    follow_target_world_y: float | None = None
    odom_x: float | None = None
    odom_y: float | None = None
    odom_theta_deg: float | None = None
    speed_offset: float | None = None
    steer_offset: float | None = None
    distance_error_m: float | None = None
    gps_lat: float | None = None
    gps_lon: float | None = None
    gps_alt_m: float | None = None
    gps_fix: int | None = None
    gps_sats: int | None = None
    gps_hdop: float | None = None
    gps_diff_age_s: float | None = None
    gps_station_id: int | None = None
    bms_voltage_v: float | None = None
    bms_current_a: float | None = None
    bms_soc_pct: float | None = None
    bms_cell_delta_mv: int | None = None
    bms_temp_max_c: float | None = None
    bms_temp_min_c: float | None = None
    bms_connected: bool | None = None
    bms_charging: bool | None = None
    bms_discharge_fet_on: bool | None = None
    # BMS data freshness (BmsService.get_link_health): "pending" / "up" /
    # "dark", and seconds since the last good poll. While "dark" the BMS
    # values above are the last polled ones and the charger inhibit fails open.
    bms_link_state: str | None = None
    bms_data_age_s: float | None = None
    # VESC temperatures (°C) from CAN STATUS_4 — FET = MOSFET heatsink, motor = winding.
    vesc_left_temp_c: float | None = None
    vesc_right_temp_c: float | None = None
    vesc_left_motor_temp_c: float | None = None
    vesc_right_motor_temp_c: float | None = None
    # Controller charger_inhibit state this tick (2026-06-13 motor-cutout bug —
    # this was surfaced nowhere before, so a mid-drive stop looked like a
    # follow-me/obstacle bug instead of the real charger-inhibit cause).
    charger_inhibit: bool | None = None
    imu_heading_deg: float | None = None
    vesc_left_rpm: int | None = None
    vesc_right_rpm: int | None = None
    vesc_actual_speed_mps: float | None = None
    vesc_rx_frame_count: int = 0
    vesc_rx_parse_error_count: int = 0
    vesc_rx_recv_error_count: int = 0
    vesc_rx_reopen_count: int = 0
    vesc_rx_last_frame_age_s: float | None = None
    # VESC low-voltage watchdog latch (early-warning + motor-cutoff; recoverable).
    vesc_pack_low_latched: bool = False
    # Per-motor STATUS(9) frame ages + CAN RX-thread liveness (diagnostics for
    # the /debug board — >0.5s on a motor means its RPM is not trustworthy).
    vesc_left_status_age_s: float | None = None
    vesc_right_status_age_s: float | None = None
    vesc_rx_thread_alive: bool | None = None
    # ── Follow-Me visualization fields (Items 2 + 4) ─────────────────
    follow_mode: str | None = None
    trail_points_xy: list | None = None       # [[x,y], ...] last 20
    lookahead_point_xy: list | None = None     # [x, y] or None
    robot_pose_x: float | None = None
    robot_pose_y: float | None = None
    robot_pose_theta: float | None = None
    hysteresis_count: int = 0
    hysteresis_max: int = 3
    extrapolation_active: bool = False
    extrapolation_count: int = 0
    consume_radius_m: float = 0.4
    target_confidence: float | None = None
    target_lateral_offset: float | None = None
    # ── Waypoint-nav progress ─────────────────────────────────────────
    wp_index: int | None = None
    wp_total: int | None = None
    wp_name: str | None = None
    wp_bearing_deg: float | None = None
    wp_distance_m: float | None = None
    # Signed shortest-arc error (bearing - heading), both clockwise-positive:
    # positive means "the waypoint is clockwise of me, turn right". The
    # waypoint UI reads this and nav_state at the top level of the telemetry
    # SSE, so both must be serialized there (they were missing until
    # 2026-09-19, which left the nav panel showing IDLE / 0 error).
    wp_heading_error_deg: float | None = None
    nav_state: str | None = None
    wp_completed: bool | None = None
    heading_offset_deg: float | None = None
    heading_offset_locked: bool | None = None
    heading_offset_frozen: bool | None = None
    heading_offset_refining: bool | None = None
    corrected_heading_deg: float | None = None
    heading_align_last_cog_deg: float | None = None
    heading_align_enabled: bool | None = None
    # ── Safety / liveness (consumed by phone-teleop rc_state_provider) ──
    # Latched RC ch5 emergency-stop state, mirrored from the controller so the
    # teleop session sees the real RC e-stop (it has no other view of ch5).
    emergency_active: bool = False
    # Monotonic timestamp (time.monotonic()) of when this snapshot was built.
    # Lets the rc_state_provider fail-safe when telemetry stops updating: a
    # frozen object older than the staleness bound forces teleop disarm.
    ts_mono: float = 0.0
    # Netting mute state dict from the controller (2026-10-08), for the SSE
    # badge: engaged / active / since_s / drop_reason / event.
    netting_mute: dict | None = None


# ---------------------------------------------------------------------------
# MCAP helpers
# ---------------------------------------------------------------------------

MCAP_IMAGE_TOPIC = "/oak/rgb_annotated"
MCAP_DEPTH_TOPIC = "/oak/depth_colorized"
MCAP_TELEMETRY_TOPIC = "/oak/telemetry"

# Foxglove well-known schema for compressed images
_COMPRESSED_IMAGE_SCHEMA = "foxglove.CompressedImage"
_JSON_SCHEMA = "foxglove.RawJSON"


def _make_mcap_writer(path: Path) -> tuple | None:
    """Open an MCAP file and register channels. Returns (writer, fh, channel_ids) or None."""
    if McapWriter is None:
        return None
    try:
        fh = open(path, "wb")
        writer = McapWriter(fh)
        writer.start(profile="", library="wall-e-mini-recorder")

        img_schema_id = writer.register_schema(
            name=_COMPRESSED_IMAGE_SCHEMA,
            encoding="jsonschema",
            data=b'{"type":"object","properties":{"timestamp":{"type":"object","properties":{"sec":{"type":"integer"},"nsec":{"type":"integer"}}},"frame_id":{"type":"string"},"format":{"type":"string"},"data":{"type":"string","contentEncoding":"base64"}}}',
        )
        json_schema_id = writer.register_schema(
            name=_JSON_SCHEMA,
            encoding="jsonschema",
            data=b'{"type":"object"}',
        )

        rgb_ch = writer.register_channel(
            topic=MCAP_IMAGE_TOPIC,
            message_encoding="json",
            schema_id=img_schema_id,
        )
        depth_ch = writer.register_channel(
            topic=MCAP_DEPTH_TOPIC,
            message_encoding="json",
            schema_id=img_schema_id,
        )
        telem_ch = writer.register_channel(
            topic=MCAP_TELEMETRY_TOPIC,
            message_encoding="json",
            schema_id=json_schema_id,
        )
        return writer, fh, {"rgb": rgb_ch, "depth": depth_ch, "telemetry": telem_ch}
    except Exception:
        logger.exception("Failed to create MCAP writer")
        return None


# ---------------------------------------------------------------------------
# OpenCV annotation helpers
# ---------------------------------------------------------------------------

_COLOR_TARGET = (0, 255, 0)     # green
_COLOR_OTHER = (160, 160, 160)  # gray
_COLOR_ROI = (255, 200, 0)      # cyan-ish
_COLOR_TEXT_BG = (0, 0, 0)


def _world_to_pixel(
    wx, wy, robot_x, robot_y, robot_theta,
    img_w, img_h,
    camera_height_m=ObstacleAvoidanceConfig().camera_height_m, intrinsics=None,
):
    """Project a world-coordinate ground point to image pixel coords.

    ``intrinsics`` is (fx, fy, cx, cy) from OakDepthReader.get_intrinsics() —
    the same per-unit factory calibration the obstacle corridor runs on.

    WHY IT IS A PARAMETER (fixed 2026-07-26): this function used to derive fx
    itself from a hardcoded ``hfov_deg=81.0`` that no caller ever overrode, and
    assumed the principal point sat at the frame centre. 81 deg is the colour
    sensor's DIAGONAL FOV; the measured horizontal is 70.01 deg, so every
    projection was ~18% off, and the principal point is +14.9 px off centre on
    this unit. That made the recorded overlay disagree with the corridor the
    robot was actually enforcing — which would have quietly invalidated any
    field check done by eyeballing the overlay against the physical robot.

    Returns (px, py) or None if behind camera / off-screen.
    """
    # Frame contract of pi_app/control/odometry.py (theta clockwise-positive,
    # +y clockwise of +x). Until 2026-11-10 this used (sin, -cos) as "right",
    # which is LEFT in that frame, so trail points were drawn mirrored.
    from pi_app.control.odometry import RobotPose, world_to_body
    z_cam, x_cam = world_to_body(RobotPose(robot_x, robot_y, robot_theta, 0.0), wx, wy)
    if z_cam < 0.15:
        return None
    fx, fy, cx, cy = _resolve_intrinsics(intrinsics, img_w, img_h)
    px = int(cx + fx * x_cam / z_cam)
    py = int(cy + fy * camera_height_m / z_cam)
    if 0 <= px < img_w and 0 <= py < img_h:
        return (px, py)
    return None


def _resolve_intrinsics(intrinsics, img_w, img_h):
    """(fx, fy, cx, cy), falling back to the config FOV if none were supplied.

    The fallback is strictly worse — centred principal point, square pixels —
    and exists only so annotation still renders when the device calibration is
    unavailable (replaying a log offline, for instance).
    """
    if intrinsics:
        try:
            fx, fy, cx, cy = intrinsics
            if fx > 0 and fy > 0:
                return float(fx), float(fy), float(cx), float(cy)
        except Exception:
            pass
    hfov_rad = math.radians(getattr(ObstacleAvoidanceConfig(), "camera_hfov_deg", 70.0))
    fx = (img_w / 2.0) / math.tan(hfov_rad / 2.0)
    return fx, fx, img_w / 2.0, img_h / 2.0


def _annotate_rgb(
    frame: np.ndarray,
    detections: list[PersonDetection],
    telemetry: RecordingTelemetry,
    obs_cfg: ObstacleAvoidanceConfig | None = None,
    intrinsics: tuple | None = None,
) -> np.ndarray:
    """Draw bounding boxes, trail overlay, and enhanced status text."""
    if cv2 is None or np is None:
        return frame
    img = frame.copy()
    h, w = img.shape[:2]

    if obs_cfg is None:
        obs_cfg = ObstacleAvoidanceConfig()

    rw = obs_cfg.roi_width_pct
    rh = obs_cfg.roi_height_pct
    rv = getattr(obs_cfg, "roi_vertical_offset_pct", 0.0)
    cy_norm = max(rh / 2.0, min(1.0 - rh / 2.0, 0.5 + rv))
    y0 = int(h * (cy_norm - rh / 2))
    y1 = int(h * (cy_norm + rh / 2))

    robot_w = getattr(obs_cfg, "robot_width_m", 0.0)
    cam_h = getattr(obs_cfg, "camera_height_m", 0.0)

    if robot_w > 0 and cam_h > 0:
        cx_img = int(w / 2.0)
        cy_horizon = int(h / 2.0)
        pts = np.array([
            [0, h - 1],
            [w - 1, h - 1],
            [cx_img, cy_horizon],
        ], np.int32)
        cv2.polylines(img, [pts], isClosed=True, color=_COLOR_ROI, thickness=1)
        roi_color = (0, 200, 255)
        dash_len = 12
        for y_line in (y0, y1):
            for x_start in range(0, w, dash_len * 2):
                x_end = min(x_start + dash_len, w)
                cv2.line(img, (x_start, y_line), (x_end, y_line), roi_color, 1)
        cv2.putText(img, "ROI", (4, y0 + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, roi_color, 1, cv2.LINE_AA)
    else:
        x0r = int(w * (0.5 - rw / 2))
        x1r = int(w * (0.5 + rw / 2))
        cv2.rectangle(img, (x0r, y0), (x1r, y1), _COLOR_ROI, 1)

    # Detection bounding boxes
    best_idx = -1
    if detections:
        best_score = -1.0
        for i, d in enumerate(detections):
            cx = (d.bbox[0] + d.bbox[2]) / 2.0
            center_close = 1.0 - abs(cx - 0.5) * 2.0
            depth_close = 1.0 - min(d.z_m / 5.0, 1.0)
            score = 0.6 * center_close + 0.4 * depth_close
            if score > best_score:
                best_score = score
                best_idx = i

    for i, d in enumerate(detections):
        bx0, by0 = int(d.bbox[0] * w), int(d.bbox[1] * h)
        bx1, by1 = int(d.bbox[2] * w), int(d.bbox[3] * h)
        color = _COLOR_TARGET if i == best_idx else _COLOR_OTHER
        thickness = 2 if i == best_idx else 1
        cv2.rectangle(img, (bx0, by0), (bx1, by1), color, thickness)
        label = f"{d.confidence:.0%} {d.z_m:.1f}m"
        cv2.putText(img, label, (bx0, max(by0 - 4, 10)),
                     cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1, cv2.LINE_AA)

    # ── Item 2: Trail visualization on RGB feed ──────────────────────────
    try:
        _draw_trail_overlay(img, telemetry, cam_h, intrinsics=intrinsics)
    except Exception:
        pass  # never crash the video stream for overlay bugs

    # ── Item 4: Enhanced status text ─────────────────────────────────────
    try:
        _draw_status_overlay(img, telemetry)
    except Exception:
        _draw_basic_status(img, telemetry)

    return img


def _draw_trail_overlay(img, telemetry, camera_height_m, intrinsics=None):
    """Item 2: Draw trail points, lookahead carrot, and consume radius."""
    h, w = img.shape[:2]
    trail_pts = getattr(telemetry, "trail_points_xy", None)
    robot_x = getattr(telemetry, "robot_pose_x", None)
    robot_y = getattr(telemetry, "robot_pose_y", None)
    robot_theta = getattr(telemetry, "robot_pose_theta", None)

    if not trail_pts or robot_x is None or robot_y is None or robot_theta is None:
        return
    if camera_height_m <= 0:
        camera_height_m = ObstacleAvoidanceConfig().camera_height_m

    n_pts = len(trail_pts)
    extrap_active = getattr(telemetry, "extrapolation_active", False)
    extrap_count = getattr(telemetry, "extrapolation_count", 0)
    extrap_start = max(0, n_pts - extrap_count) if extrap_active else n_pts

    # Project each trail point to image pixels
    projected = []
    for idx, pt in enumerate(trail_pts):
        pix = _world_to_pixel(
            pt[0], pt[1], robot_x, robot_y, robot_theta, w, h,
            camera_height_m=camera_height_m,
            intrinsics=intrinsics,
        )
        projected.append(pix)
        if pix is not None:
            if extrap_active and idx >= extrap_start:
                color = (255, 255, 0)   # cyan (BGR)
            elif idx >= n_pts - 3:
                color = (0, 255, 0)     # bright green
            else:
                color = (0, 180, 0)     # dim green
            cv2.circle(img, pix, 3, color, -1, cv2.LINE_AA)

    # Polyline connecting valid consecutive points
    current_seg = []
    for pix in projected:
        if pix is not None:
            current_seg.append(pix)
        else:
            if len(current_seg) >= 2:
                arr = np.array(current_seg, np.int32).reshape((-1, 1, 2))
                cv2.polylines(img, [arr], False, (0, 180, 0), 1, cv2.LINE_AA)
            current_seg = []
    if len(current_seg) >= 2:
        arr = np.array(current_seg, np.int32).reshape((-1, 1, 2))
        cv2.polylines(img, [arr], False, (0, 180, 0), 1, cv2.LINE_AA)

    # Lookahead carrot (orange circle with label)
    la_pt = getattr(telemetry, "lookahead_point_xy", None)
    if la_pt is not None:
        la_pix = _world_to_pixel(
            la_pt[0], la_pt[1], robot_x, robot_y, robot_theta, w, h,
            camera_height_m=camera_height_m,
            intrinsics=intrinsics,
        )
        if la_pix is not None:
            cv2.circle(img, la_pix, 6, (0, 140, 255), 2, cv2.LINE_AA)
            la_dist = math.hypot(la_pt[0] - robot_x, la_pt[1] - robot_y)
            cv2.putText(img, f"LA {la_dist:.1f}m",
                        (la_pix[0] + 8, la_pix[1] - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.30,
                        (0, 140, 255), 1, cv2.LINE_AA)

    # Consume radius (faint red arc at bottom of frame)
    consume_r = getattr(telemetry, "consume_radius_m", 0.4)
    if consume_r > 0:
        fx, _fy, _cx, _cy = _resolve_intrinsics(intrinsics, w, h)
        radius_px = max(3, int(fx * consume_r / 1.0))
        cx = w // 2
        cy = h - 10
        cv2.ellipse(img, (cx, cy), (radius_px, max(2, radius_px // 3)),
                    0, 180, 360, (0, 0, 160), 1, cv2.LINE_AA)


def _draw_status_overlay(img, telemetry):
    """Item 4: Enhanced status text with color-coded mode and trail info."""
    h, w = img.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    lines = []  # (text, color_bgr, scale)

    # Mode line — bigger and color-coded
    follow_mode = getattr(telemetry, "follow_mode", None) or telemetry.mode
    _mode_colors = {
        "DIRECT_PID":       (0, 220, 0),      # green
        "TRAIL_PURSUIT":    (255, 180, 0),     # blue-ish
        "LOST_BLIND_TRAIL": (0, 165, 255),     # orange
        "SEARCH_ROTATE":    (0, 255, 255),     # yellow
        "TRAIL_EXHAUSTED":  (0, 0, 255),       # red
        "FOLLOW_ME":        (0, 220, 0),
        "MANUAL":           (200, 200, 200),
        "IDLE":             (140, 140, 140),
    }
    mode_color = _mode_colors.get(follow_mode, (200, 200, 200))
    mode_display = follow_mode.replace("_", " ")
    lines.append((mode_display, mode_color, 0.40))

    # Basic info
    dist_str = (f"{telemetry.obstacle_distance_m:.2f}m"
                if telemetry.obstacle_distance_m else "?")
    arm_str = "ARM" if telemetry.is_armed else "DISARM"
    lines.append((
        f"scl={telemetry.throttle_scale:.2f} dist={dist_str}  "
        f"M L={telemetry.motor_left} R={telemetry.motor_right} {arm_str}",
        (255, 255, 255), 0.28))

    # Trail info (only when trail active)
    trail_len = getattr(telemetry, "trail_length", None)
    trail_dist = getattr(telemetry, "trail_distance_m", None)
    extrap_active = getattr(telemetry, "extrapolation_active", False)
    extrap_count = getattr(telemetry, "extrapolation_count", 0)
    if trail_len is not None and trail_len > 0:
        trail_text = f"TRAIL: {trail_len}pts"
        if trail_dist is not None:
            trail_text += f" {trail_dist:.1f}m"
        if extrap_active and extrap_count > 0:
            trail_text += f" +{extrap_count}ext"
        lines.append((trail_text, (0, 220, 0), 0.30))

    # Hysteresis (only when count > 0)
    hyst_count = getattr(telemetry, "hysteresis_count", 0)
    hyst_max = getattr(telemetry, "hysteresis_max", 3)
    if hyst_count > 0:
        hyst_text = f"HYST: {hyst_count}/{hyst_max}"
        if hyst_count >= hyst_max:
            hyst_color = (0, 0, 255)       # red
        elif hyst_count >= hyst_max - 1:
            hyst_color = (0, 100, 255)     # orange
        else:
            hyst_color = (0, 200, 255)     # yellow
        lines.append((hyst_text, hyst_color, 0.30))

    # Draw lines bottom-up
    y_pos = h - 6
    for text, color, scale in reversed(lines):
        cv2.putText(img, text, (4, y_pos), font, scale, color, 1, cv2.LINE_AA)
        y_pos -= int(16 * (scale / 0.32))


def _draw_basic_status(img, telemetry):
    """Fallback basic status (original behavior)."""
    h, w = img.shape[:2]
    dist_str = (f"{telemetry.obstacle_distance_m:.2f}m"
                if telemetry.obstacle_distance_m else "?")
    text_lines = [
        f"[{telemetry.mode}] scl={telemetry.throttle_scale:.2f} dist={dist_str}",
        f"M L={telemetry.motor_left} R={telemetry.motor_right} "
        f"{'ARMED' if telemetry.is_armed else 'DISARMED'}",
    ]
    for li, text in enumerate(text_lines):
        y_pos = h - 8 - (len(text_lines) - 1 - li) * 14
        cv2.putText(img, text, (4, y_pos),
                     cv2.FONT_HERSHEY_SIMPLEX, 0.32,
                     (255, 255, 255), 1, cv2.LINE_AA)



def _colorize_depth(depth_frame: np.ndarray) -> np.ndarray | None:
    """Apply a JET colormap to a uint16 depth frame (mm). Returns BGR."""
    if cv2 is None or np is None:
        return None
    valid_mask = depth_frame > 0
    if not valid_mask.any():
        return None
    max_mm = min(float(np.max(depth_frame[valid_mask])), 10000.0)
    norm = np.zeros_like(depth_frame, dtype=np.uint8)
    if max_mm > 0:
        norm[valid_mask] = (
            np.clip(depth_frame[valid_mask].astype(np.float32) / max_mm, 0, 1) * 255
        ).astype(np.uint8)
    return cv2.applyColorMap(norm, cv2.COLORMAP_JET)


# ---------------------------------------------------------------------------
# Main recorder class
# ---------------------------------------------------------------------------

class OakRecorder:
    """Activity-triggered recorder for OAK-D Lite streams.

    Lifecycle:
        recorder = OakRecorder(config)
        recorder.start(oak_reader)   # starts background threads
        ...
        recorder.update(telemetry)   # called each main-loop tick
        ...
        recorder.stop()              # flushes and closes files
    """

    def __init__(
        self,
        config: OakRecordingConfig,
        roi_vertical_offset_pct: float = 0.0,
        obstacle_config: ObstacleAvoidanceConfig | None = None,
        video_fps: float | None = None,
    ) -> None:
        self._cfg = config
        self._roi_v_offset = float(roi_vertical_offset_pct)
        self._obs_cfg = obstacle_config
        rec_dir = Path(config.recording_dir)
        if not rec_dir.is_absolute():
            rec_dir = Path(__file__).resolve().parents[2] / rec_dir
        self._base_dir = rec_dir
        self._state = _RecState.IDLE
        self._last_trigger_time = 0.0
        # Per-trigger last-fire times (monotonic): each kind has its own linger.
        self._last_event_trigger = -math.inf
        self._last_moving_trigger = -math.inf
        self._session_start: str | None = None
        # Clock for the state machine (tests replace it).
        self._clock = time.monotonic

        # The encoder runs at camera_fps (OakDepthReader._camera_fps_kw), or
        # at 30 when camera_fps is 0. The MP4 needs the same rate, or it
        # plays at the wrong speed (it was a fixed 30 until 2026-12-17).
        if video_fps is None:
            try:
                from config import config as _app_config
                video_fps = float(_app_config.oak_detection.camera_fps)
            except Exception:
                video_fps = 0.0
        self._video_fps = float(video_fps) if video_fps and video_fps > 0 else 30.0

        # Pre-buffer: ring of (monotonic ts, H.265 packet). Twice
        # pre_buffer_s: the flush starts at the first keyframe in the ring
        # (one every 30 frames = 2 s at 15 fps), so about pre_buffer_s is left.
        buf_size = int(math.ceil(2.0 * config.pre_buffer_s * self._video_fps))
        self._pre_buffer: deque[tuple[float, bytes | None]] = deque(maxlen=max(buf_size, 1))

        # MCAP file of the current session (main thread only).
        self._mcap_ctx = None  # (writer, fh, channel_ids)

        # H.265: the writer thread owns the file. The main loop sends
        # ("open", path) / ("data", bytes) / ("close", None) / ("stop", None)
        # in order, so every packet queued before a close lands in its file.
        self._h265_fh = None  # writer thread only
        self._h265_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._h265_queue: queue.Queue | None = None
        self._h265_pending = 0  # data items queued, not yet written
        self._h265_pending_lock = threading.Lock()
        self._video_open = False  # main thread: an "open" was sent this session
        self._writer_idle = threading.Event()
        self._writer_idle.set()

        # Maintenance thread: MP4 conversion and pruning.
        self._maint_thread: threading.Thread | None = None
        self._maint_queue: queue.Queue = queue.Queue()
        self._open_session_lock = threading.Lock()
        self._open_session_name: str | None = None
        # Sessions not yet safe to prune: from start until the writer has
        # closed the video AND its conversion has finished or failed.
        # Guarded by _open_session_lock, never held during I/O.
        self._inflight_sessions: set[str] = set()
        # Writer side: the current file failed to open or to write.
        self._write_failed = False
        self._write_failed_logged = False
        self._h265_file_bytes = 0

        # Video telemetry (main thread writes, readers take a snapshot).
        self._cam_session_t0: float | None = None
        self._cam_pkts = 0
        self._cam_bytes = 0
        self._cam_first_pkt_logged = False
        self._last_pkt_mono: float | None = None
        self._session_pkts = 0
        self._dropped_pkts = 0

        # Rate limiters for MCAP snapshots
        self._last_mcap_rgb_ts = 0.0
        self._last_mcap_depth_ts = 0.0
        self._last_mcap_telem_ts = 0.0

        # Latest telemetry (set by main loop, read by recorder)
        self._telemetry: RecordingTelemetry | None = None
        self._latest_depth_frame: np.ndarray | None = None

        self._recording_queues: dict | None = None
        # start(wait_for_queues=False): the camera was absent at startup, so
        # update() fetches the queues once the device session opens.
        self._lazy_queue_fetch = False

        # Always-on preview frame for the web viewer (rate-limited to avoid excessive CPU)
        self._latest_annotated_jpeg: bytes | None = None
        self._latest_depth_jpeg: bytes | None = None
        self._preview_lock = threading.Lock()
        self._last_rgb_preview_ts = 0.0
        self._last_depth_preview_ts = 0.0
        rgb_fps = max(0.5, float(getattr(config, "preview_rgb_fps", 6.0)))
        depth_fps = max(0.5, float(getattr(config, "preview_depth_fps", 3.0)))
        self._rgb_preview_interval = 1.0 / rgb_fps
        self._depth_preview_interval = 1.0 / depth_fps
        self._rgb_stream_clients = 0
        self._depth_stream_clients = 0

    # -- Public preview accessors (for web viewer) ---------------------------

    def get_latest_annotated_jpeg(self) -> bytes | None:
        """Return the most recent annotated RGB JPEG, or None. Thread-safe."""
        with self._preview_lock:
            return self._latest_annotated_jpeg

    def get_latest_depth_jpeg(self) -> bytes | None:
        """Return the most recent colorized depth JPEG, or None. Thread-safe."""
        with self._preview_lock:
            return self._latest_depth_jpeg

    def get_latest_telemetry(self) -> RecordingTelemetry | None:
        return self._telemetry

    def wants_rgb_preview(self) -> bool:
        """Whether caller should fetch an RGB frame this tick."""
        return self._needs_rgb_preview()

    def wants_depth_preview(self) -> bool:
        """Whether caller should fetch a depth frame this tick."""
        return self._needs_depth_preview()

    def set_stream_client_connected(self, stream: str, connected: bool) -> None:
        """Track active web-stream clients to avoid unnecessary preview work."""
        with self._preview_lock:
            if stream == "rgb":
                if connected:
                    self._rgb_stream_clients += 1
                elif self._rgb_stream_clients > 0:
                    self._rgb_stream_clients -= 1
            elif stream == "depth":
                if connected:
                    self._depth_stream_clients += 1
                elif self._depth_stream_clients > 0:
                    self._depth_stream_clients -= 1

    @property
    def recording_state(self) -> str:
        return self._state

    @property
    def recordings_dir(self) -> Path:
        return self._base_dir

    # -- Lifecycle -----------------------------------------------------------

    def start(self, oak_reader, wait_for_queues: bool = True) -> None:
        """Begin monitoring. Call after oak_reader.start().

        ``wait_for_queues`` False (the camera was absent at startup,
        2026-11-25): do not block startup up to 15 s for a device that is
        not there; update() takes the queues on the first tick after the
        device session opens.
        """
        # Kept so annotation can source the SAME per-unit intrinsics the
        # obstacle corridor runs on. Deriving geometry separately is how the
        # overlay ended up drawing 81 deg while the corridor used 70 deg.
        self._oak_reader = oak_reader
        self._stop_event.clear()
        try:
            self._base_dir.mkdir(parents=True, exist_ok=True)
        except Exception:
            logger.warning("Cannot create recording dir %s", self._base_dir)

        # Pruning and MP4 conversion of sessions an earlier run left as
        # raw .h265 (crash, power loss, stop mid-conversion) run on the
        # maintenance thread, never here or in the control loop.
        self._maint_queue.put(("recover", None))
        self._maint_thread = threading.Thread(
            target=self._maint_loop, name="OakRecMaint", daemon=True
        )
        self._maint_thread.start()

        if self._cfg.video_enabled:
            self._h265_queue = queue.Queue()
            self._h265_thread = threading.Thread(
                target=self._h265_writer_loop, name="OakH265Writer", daemon=True
            )
            self._h265_thread.start()

        if not wait_for_queues:
            self._lazy_queue_fetch = True
            return

        # Get recording queues from the reader (blocks until device ready)
        self._recording_queues = oak_reader.get_recording_queues(timeout_s=15.0)
        if self._recording_queues:
            self._on_new_camera_session()
            logger.info("OAK recorder connected to device queues")
        else:
            logger.warning("OAK recorder: no recording queues available")

    def stop(self) -> None:
        """Close the session (every queued packet is written first), then stop."""
        self._end_session()
        if self._h265_queue is not None:
            self._h265_queue.put(("stop", None))
        if self._h265_thread is not None:
            self._h265_thread.join(timeout=5.0)
            self._h265_thread = None
        self._stop_event.set()
        self._maint_queue.put(("stop", None))
        if self._maint_thread is not None:
            # A conversion still running is not waited for: the next start
            # converts what is left ("recover").
            self._maint_thread.join(timeout=1.0)
            self._maint_thread = None

    def update(self, telemetry: RecordingTelemetry, depth_frame=None, rgb_frame=None) -> None:
        """Called each main-loop tick. Drives the state machine and writes data."""
        self._telemetry = telemetry
        if depth_frame is not None:
            self._latest_depth_frame = depth_frame

        now = self._clock()
        event = self._should_record(telemetry)
        moving = self._is_moving_trigger(telemetry)
        if event:
            self._last_event_trigger = now
        if moving:
            self._last_moving_trigger = now
        triggered = event or moving

        if self._state == _RecState.IDLE:
            if triggered:
                self._begin_session()
                self._flush_pre_buffer()
                self._state = _RecState.RECORDING
                self._last_trigger_time = now

        elif self._state == _RecState.RECORDING:
            if triggered:
                self._last_trigger_time = now
            else:
                self._state = _RecState.LINGERING

        elif self._state == _RecState.LINGERING:
            if triggered:
                self._state = _RecState.RECORDING
                self._last_trigger_time = now
            elif self._linger_over(now):
                self._end_session()
                self._state = _RecState.IDLE

        # Always poll device queues for fresh frames (recording H.265 etc.)
        self._poll_device_queues()

        # Only generate preview frames when they are actually needed.
        if rgb_frame is not None and self._needs_rgb_preview():
            self._update_rgb_preview(rgb_frame, telemetry)
        if self._needs_depth_preview():
            self._poll_depth_preview()

        # Write data if recording
        if self._state in (_RecState.RECORDING, _RecState.LINGERING):
            self._write_mcap_tick(telemetry)

    def _needs_rgb_preview(self) -> bool:
        with self._preview_lock:
            has_web_client = self._rgb_stream_clients > 0
        needs_mcap_rgb = (
            self._mcap_ctx is not None
            and self._cfg.mcap_enabled
            and self._cfg.mcap_image_fps > 0
            and self._state in (_RecState.RECORDING, _RecState.LINGERING)
            and self._mcap_images_allowed()
        )
        return has_web_client or needs_mcap_rgb

    def _needs_depth_preview(self) -> bool:
        with self._preview_lock:
            has_web_client = self._depth_stream_clients > 0
        needs_mcap_depth = (
            self._mcap_ctx is not None
            and self._cfg.mcap_enabled
            and self._cfg.mcap_depth_fps > 0
            and self._state in (_RecState.RECORDING, _RecState.LINGERING)
            and self._mcap_images_allowed()
        )
        return has_web_client or needs_mcap_depth

    def _mcap_images_allowed(self) -> bool:
        if not bool(getattr(self._cfg, "mcap_images_follow_only", True)):
            return True
        t = self._telemetry
        if t is None:
            return False
        return t.mode == "FOLLOW_ME" or len(t.person_detections) > 0

    # -- Trigger logic -------------------------------------------------------

    def _should_record(self, t: RecordingTelemetry) -> bool:
        """Obstacle / Follow Me triggers (linger post_event_linger_s)."""
        if t.mode == "FOLLOW_ME":
            return True
        if not t.is_armed:
            return False
        return t.throttle_scale < float(getattr(self._cfg, "obstacle_trigger_scale", 1.0))

    def _is_moving_trigger(self, t: RecordingTelemetry) -> bool:
        """Armed and moving: a motor byte off neutral or measured speed."""
        if not bool(getattr(self._cfg, "moving_trigger_enabled", False)):
            return False
        if not t.is_armed:
            return False
        band = int(getattr(self._cfg, "moving_cmd_deadband", 2))
        try:
            if abs(int(t.motor_left) - _NEUTRAL_BYTE) > band or abs(int(t.motor_right) - _NEUTRAL_BYTE) > band:
                return True
        except (TypeError, ValueError):
            pass
        v = t.vesc_actual_speed_mps
        if v is not None:
            try:
                return abs(float(v)) > float(getattr(self._cfg, "moving_speed_threshold_mps", 0.10))
            except (TypeError, ValueError):
                return False
        return False

    def _linger_over(self, now: float) -> bool:
        """Both trigger kinds have run out their own linger."""
        event_done = now - self._last_event_trigger > float(self._cfg.post_event_linger_s)
        moving_done = now - self._last_moving_trigger > float(
            getattr(self._cfg, "moving_linger_s", 0.0)
        )
        return event_done and moving_done

    # -- Session management --------------------------------------------------

    def _begin_session(self) -> None:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        # A new session in the same second as the last one would reuse its
        # folder and truncate its video: give it a suffix.
        name = ts
        n = 2
        while (self._base_dir / name).exists():
            name = f"{ts}_{n}"
            n += 1
        ts = name
        self._session_start = ts
        self._session_pkts = 0
        session_dir = self._base_dir / ts
        try:
            session_dir.mkdir(parents=True, exist_ok=False)
        except Exception:
            logger.warning("Cannot create session dir %s", session_dir)
            return
        with self._open_session_lock:
            self._open_session_name = ts
            self._inflight_sessions.add(ts)

        # No file without an encoder queue: a 0-byte video.h265 next to every
        # session.mcap hid for months that the encoder was never built.
        # A camera session that opens mid-recording opens the file on its
        # first packet (_poll_device_queues).
        if self._cfg.video_enabled and self._h265_queue_present():
            self._open_h265_file()

        if self._cfg.mcap_enabled:
            self._mcap_ctx = _make_mcap_writer(session_dir / "session.mcap")

        logger.info("Recording session started: %s", ts)

    def _open_h265_file(self) -> None:
        """Ask the writer thread to open this session's video file."""
        if self._video_open or self._session_start is None or self._h265_queue is None:
            return
        self._h265_queue.put(("open", self._base_dir / self._session_start / "video.h265"))
        self._video_open = True

    def _enqueue_h265(self, data: bytes) -> None:
        """Hand one packet to the writer thread (never blocks).

        A writer that falls more than _H265_MAX_PENDING packets behind (disk
        stall) drops new packets instead of growing memory without bound.
        """
        if self._h265_queue is None:
            return
        with self._h265_pending_lock:
            if self._h265_pending >= self._H265_MAX_PENDING:
                self._dropped_pkts += 1
                return
            self._h265_pending += 1
        self._writer_idle.clear()
        self._h265_queue.put(("data", data))
        self._session_pkts += 1

    def _end_session(self) -> None:
        name = self._session_start
        handed_to_writer = False
        if self._video_open:
            if self._h265_queue is not None:
                # Queued behind every packet of this session: nothing is
                # lost. The writer passes the session on to conversion,
                # which ends its pruning protection.
                self._h265_queue.put(("close", name))
                handed_to_writer = True
            self._video_open = False
        with self._open_session_lock:
            self._open_session_name = None
            if not handed_to_writer and name is not None:
                self._inflight_sessions.discard(name)

        if self._mcap_ctx is not None:
            writer, fh, _ = self._mcap_ctx
            try:
                writer.finish()
                fh.close()
            except Exception:
                pass
            self._mcap_ctx = None

        if self._session_start:
            logger.info(
                "Recording session ended: %s (%d video packets)",
                self._session_start, self._session_pkts,
            )
        self._session_start = None

    def _convert_session_video(self, session_dir: Path) -> None:
        """Remux session_dir/video.h265 to video.mp4 (maintenance thread only).

        Stream copy, no re-encode: ffmpeg only rewraps the bitstream, so the
        CPU cost is small and mostly disk I/O; it runs at nice 19 and idle
        I/O class. Written to a .part file and renamed, so a stop or a power
        cut never leaves a truncated video.mp4; the .h265 is deleted only
        after a good MP4 exists.
        """
        h265_path = session_dir / "video.h265"
        mp4_path = session_dir / "video.mp4"
        part_path = session_dir / "video.mp4.part"
        try:
            if not h265_path.exists() or h265_path.stat().st_size == 0:
                return
            size_mb = h265_path.stat().st_size / (1024 * 1024)
        except OSError:
            return
        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg is None:
            return  # keep the raw .h265 (VLC plays it)
        cmd = build_mp4_remux_cmd(ffmpeg, h265_path, part_path, self._video_fps)
        try:
            proc = subprocess.run(
                _low_priority_prefix() + cmd,
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                timeout=60.0 + size_mb / 10.0, check=False,
            )
            if proc.returncode == 0 and part_path.exists() and part_path.stat().st_size > 0:
                os.replace(part_path, mp4_path)
                h265_path.unlink(missing_ok=True)
                logger.info("Recording %s: video.mp4 ready (%.0f MB)", session_dir.name, size_mb)
            else:
                part_path.unlink(missing_ok=True)
                logger.warning(
                    "Recording %s: MP4 conversion failed (rc %s): %s; video.h265 kept",
                    session_dir.name, proc.returncode,
                    (proc.stderr or b"").decode("utf-8", "replace").strip()[-200:],
                )
        except Exception:
            part_path.unlink(missing_ok=True)
            logger.warning("Recording %s: MP4 conversion error; video.h265 kept",
                           session_dir.name, exc_info=True)

    # -- Pre-buffer ----------------------------------------------------------

    def _flush_pre_buffer(self) -> None:
        """Queue the buffered H.265 packets ahead of the live ones.

        Starts at the first keyframe in the buffer when there is one: a
        file that opens mid-GOP has undecodable frames up to the next one.
        """
        if not self._video_open:
            self._pre_buffer.clear()
            return
        items = [data for _ts, data in self._pre_buffer if data is not None]
        self._pre_buffer.clear()
        start = 0
        for i, data in enumerate(items):
            if _h265_is_keyframe(data):
                start = i
                break
        for data in items[start:]:
            self._enqueue_h265(data)

    # -- Device queue polling ------------------------------------------------

    # Packets taken per tick: the encoder runs at camera_fps (15) and the
    # loop at ~30 Hz, so this only bounds a backlog after a stall.
    _H265_MAX_PACKETS_PER_TICK = 64
    # Writer backlog limit: 900 packets = 60 s at 15 fps, about 23 MB.
    _H265_MAX_PENDING = 900

    def _h265_queue_present(self) -> bool:
        return bool(self._recording_queues) and self._recording_queues.get("h265") is not None

    def _poll_device_queues(self) -> None:
        if self._recording_queues is None and self._lazy_queue_fetch:
            self._fetch_queues_now()
        elif not self._lazy_queue_fetch:
            # Every camera restart builds a new pipeline with new output
            # queues; the reader drops the old ones at session end. Follow
            # them, or the recorder polls a dead queue until wall-e restarts.
            self._refresh_queues()
        if self._recording_queues is None:
            return

        # H.265 encoded packets: take all that are ready, or the device-side
        # queue (maxSize 30, non-blocking) drops packets and breaks the stream.
        h265_q = self._recording_queues.get("h265")
        if h265_q is not None:
            try:
                for _ in range(self._H265_MAX_PACKETS_PER_TICK):
                    pkt = h265_q.tryGet()
                    if pkt is None:
                        break
                    data = bytes(pkt.getData())
                    self._count_packet(data)
                    if self._state in (_RecState.RECORDING, _RecState.LINGERING):
                        if not self._video_open and self._cfg.video_enabled:
                            self._open_h265_file()
                        self._enqueue_h265(data)
                    else:
                        # Idle (disarmed or parked): the packet only goes to
                        # the pre-buffer ring, which drops the oldest.
                        self._pre_buffer.append((time.monotonic(), data))
            except Exception:
                pass

        # (RGB and depth previews are now handled directly in update())

    def _refresh_queues(self) -> None:
        """Take the reader's current queues without waiting (once per tick)."""
        reader = getattr(self, "_oak_reader", None)
        if reader is None:
            return
        try:
            queues = reader.get_recording_queues(timeout_s=0.0)
        except Exception:
            queues = None
        queues = queues or None
        old = self._recording_queues
        if queues is None:
            if old is not None:
                logger.warning("OAK recorder: device queues gone (camera session ended)")
            self._recording_queues = None
            return
        if old is None or any(old.get(k) is not queues.get(k) for k in set(old) | set(queues)):
            self._recording_queues = queues
            self._on_new_camera_session()
            logger.warning("OAK recorder connected to device queues (%s)", ", ".join(sorted(queues)))

    def _fetch_queues_now(self) -> None:
        """Take the recording queues if the device session is open (no wait).

        Only for start(wait_for_queues=False). Stops trying after the first
        success, like the blocking fetch at start() it replaces.
        """
        reader = getattr(self, "_oak_reader", None)
        if reader is None:
            return
        try:
            queues = reader.get_recording_queues(timeout_s=0.0)
        except Exception:
            queues = None
        if not queues:
            return
        self._recording_queues = queues
        self._lazy_queue_fetch = False
        self._on_new_camera_session()
        logger.warning("OAK recorder connected to device queues (camera found after start)")

    def _live_intrinsics(self, frame) -> tuple | None:
        """(fx, fy, cx, cy) from the device for this frame's size, or None.

        Sourced from OakDepthReader so annotation and the obstacle corridor
        share one calibration. Returning None makes the overlay fall back to
        the config FOV, which is what happens when replaying offline.
        """
        reader = getattr(self, "_oak_reader", None)
        if reader is None or frame is None:
            return None
        try:
            h, w = frame.shape[:2]
            return reader.get_intrinsics(w, h)
        except Exception:
            return None

    def _update_rgb_preview(self, frame, telemetry: RecordingTelemetry) -> None:
        """Annotate an RGB frame and store JPEG for web viewer (rate-limited)."""
        if cv2 is None or frame is None or telemetry is None:
            return
        now = time.monotonic()
        if now - self._last_rgb_preview_ts < self._rgb_preview_interval:
            return
        self._last_rgb_preview_ts = now
        try:
            annotated = _annotate_rgb(
                frame,
                telemetry.person_detections,
                telemetry,
                obs_cfg=self._obs_cfg,
                intrinsics=self._live_intrinsics(frame),
            )
            annotated = cv2.resize(annotated, (320, 240), interpolation=cv2.INTER_AREA)
            _, jpeg = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 50])
            jpeg_bytes = jpeg.tobytes()
            with self._preview_lock:
                self._latest_annotated_jpeg = jpeg_bytes
        except Exception:
            logger.debug("RGB preview error", exc_info=True)

    def _poll_depth_preview(self) -> None:
        """Colorize the latest depth frame and store JPEG for web viewer (rate-limited)."""
        if cv2 is None or self._latest_depth_frame is None:
            return
        now = time.monotonic()
        if now - self._last_depth_preview_ts < self._depth_preview_interval:
            return
        self._last_depth_preview_ts = now
        try:
            colorized = _colorize_depth(self._latest_depth_frame)
            if colorized is None:
                return
            colorized = cv2.resize(colorized, (320, 240), interpolation=cv2.INTER_AREA)
            _, jpeg = cv2.imencode(".jpg", colorized, [cv2.IMWRITE_JPEG_QUALITY, 50])
            with self._preview_lock:
                self._latest_depth_jpeg = jpeg.tobytes()
        except Exception:
            pass

    # -- H.265 writer thread -------------------------------------------------

    def _h265_writer_loop(self) -> None:
        """Own the video file: open, write and close in queue order.

        Before 2026-12-17 the main loop closed the file while this thread
        was still draining, so the last queued packets of a session were
        lost (or written into the next session's file).
        """
        q = self._h265_queue
        if q is None:
            return
        while True:
            try:
                kind, arg = q.get(timeout=0.5)
            except queue.Empty:
                self._writer_idle.set()
                continue
            if kind == "data":
                with self._h265_pending_lock:
                    self._h265_pending -= 1
                if self._h265_fh is not None:
                    try:
                        self._h265_fh.write(arg)
                        self._h265_file_bytes += len(arg)
                    except Exception:
                        self._writer_failed("H.265 write failed; the rest of this session's video is dropped")
                        self._writer_close()
                        self._count_writer_drop()
                else:
                    self._count_writer_drop()
            elif kind == "open":
                self._writer_close()
                self._write_failed = False
                self._write_failed_logged = False
                self._h265_file_bytes = 0
                try:
                    self._h265_fh = open(arg, "wb")
                except Exception:
                    self._h265_fh = None
                    self._writer_failed(f"Cannot open H.265 file {arg}; this session's video is dropped")
            elif kind == "close":
                self._writer_close()
                if arg is not None:
                    # Conversion (or the "nothing to convert" path) ends the
                    # session's pruning protection on the maintenance thread.
                    self._maint_queue.put(("convert", self._base_dir / arg))
            elif kind == "stop":
                self._writer_close()
                self._writer_idle.set()
                return
            if q.empty():
                self._writer_idle.set()

    def _writer_close(self) -> None:
        """Close the open video file; remove it if it got no bytes."""
        fh = self._h265_fh
        if fh is None:
            return
        self._h265_fh = None
        try:
            fh.flush()
            fh.close()
        except Exception:
            pass
        if self._h265_file_bytes == 0:
            # A camera queue that delivered nothing: no 0-byte file.
            try:
                Path(fh.name).unlink(missing_ok=True)
                logger.info("Recording %s: no video packets; empty video.h265 removed",
                            Path(fh.name).parent.name)
            except Exception:
                pass

    def _writer_failed(self, msg: str) -> None:
        self._write_failed = True
        if not self._write_failed_logged:
            self._write_failed_logged = True
            logger.warning(msg, exc_info=True)

    def _count_writer_drop(self) -> None:
        with self._h265_pending_lock:
            self._dropped_pkts += 1

    def wait_writer_idle(self, timeout_s: float = 2.0) -> bool:
        """Wait until the writer has written everything queued (tests, tools)."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            q = self._h265_queue
            if q is None or (q.empty() and self._writer_idle.is_set()):
                return True
            time.sleep(0.005)
        return False

    # -- Video telemetry -----------------------------------------------------

    def _on_new_camera_session(self) -> None:
        """New device queues: restart the per-camera-session packet counters."""
        self._cam_session_t0 = time.monotonic()
        self._cam_pkts = 0
        self._cam_bytes = 0
        self._cam_first_pkt_logged = False

    def _count_packet(self, data: bytes) -> None:
        now = time.monotonic()
        self._cam_pkts += 1
        self._cam_bytes += len(data)
        self._last_pkt_mono = now
        if not self._cam_first_pkt_logged:
            self._cam_first_pkt_logged = True
            t0 = self._cam_session_t0
            logger.warning(
                "OAK recorder: first H.265 packet of this camera session "
                "(%d bytes, %.1f s after the queues appeared); the encoder stream is alive",
                len(data), (now - t0) if t0 is not None else -1.0,
            )

    def video_stats(self) -> dict:
        """Cheap counters for the JSON run log (no I/O, no locks held long).

        pkts / bytes: H.265 packets and bytes read since this camera session
        opened (recording or not). pkt_age_s: seconds since the last packet
        (None before the first). session: open recording session or None.
        session_pkts: packets queued for that session. dropped: packets
        not written since start (writer 60 s behind, or a failed open or
        write). write_failed: the current video file failed to open or write.
        """
        last = self._last_pkt_mono
        return {
            "state": self._state,
            "pkts": self._cam_pkts,
            "bytes": self._cam_bytes,
            "pkt_age_s": (round(time.monotonic() - last, 2) if last is not None else None),
            "session": self._session_start,
            "session_pkts": self._session_pkts,
            "dropped": self._dropped_pkts,
            "write_failed": self._write_failed,
        }

    # -- Maintenance thread (MP4 conversion, pruning) ------------------------

    _MIN_PRUNE_INTERVAL_S = 10.0

    def _maint_loop(self) -> None:
        _lower_thread_priority()
        interval = max(self._MIN_PRUNE_INTERVAL_S, float(getattr(self._cfg, "prune_interval_s", 300.0)))
        while True:
            try:
                kind, arg = self._maint_queue.get(timeout=interval)
            except queue.Empty:
                kind, arg = "prune", None
            try:
                if kind == "stop":
                    return
                if kind == "convert":
                    try:
                        self._convert_session_video(arg)
                    finally:
                        with self._open_session_lock:
                            self._inflight_sessions.discard(Path(arg).name)
                    self._cleanup_storage()
                elif kind == "recover":
                    self._recover_unconverted()
                    self._cleanup_storage()
                elif kind == "prune":
                    self._cleanup_storage()
            except Exception:
                logger.warning("Recording maintenance error (%s)", kind, exc_info=True)

    def _recover_unconverted(self) -> None:
        """Convert sessions an earlier run left with only a raw video.h265."""
        if not self._base_dir.exists():
            return
        for d in self._session_dirs():
            if self._stop_event.is_set():
                return
            with self._open_session_lock:
                if d.name == self._open_session_name or d.name in self._inflight_sessions:
                    continue
            (d / "video.mp4.part").unlink(missing_ok=True)
            if (d / "video.h265").exists() and not (d / "video.mp4").exists():
                self._convert_session_video(d)

    # -- MCAP writing --------------------------------------------------------

    def _write_mcap_tick(self, telemetry: RecordingTelemetry) -> None:
        if self._mcap_ctx is None:
            return
        writer, _fh, channels = self._mcap_ctx
        now = time.monotonic()
        images_allowed = self._mcap_images_allowed()

        # Annotated RGB snapshot at configured fps
        if images_allowed and now - self._last_mcap_rgb_ts >= 1.0 / self._cfg.mcap_image_fps:
            self._last_mcap_rgb_ts = now
            self._write_mcap_rgb(writer, channels["rgb"], telemetry)

        # Colorized depth snapshot at configured fps
        if images_allowed and now - self._last_mcap_depth_ts >= 1.0 / self._cfg.mcap_depth_fps:
            self._last_mcap_depth_ts = now
            self._write_mcap_depth(writer, channels["depth"])

        # Telemetry at configured rate to avoid per-tick serialization overhead.
        telem_hz = max(0.5, float(getattr(self._cfg, "mcap_telemetry_hz", 10.0)))
        if now - self._last_mcap_telem_ts >= 1.0 / telem_hz:
            self._last_mcap_telem_ts = now
            self._write_mcap_telemetry(writer, channels["telemetry"], telemetry)

    def _write_mcap_rgb(self, writer, channel_id: int, telemetry: RecordingTelemetry) -> None:
        """Write the latest annotated JPEG (already produced by _poll_rgb_preview) to MCAP."""
        with self._preview_lock:
            jpeg_bytes = self._latest_annotated_jpeg
        if jpeg_bytes is None:
            return
        try:
            self._write_mcap_image(writer, channel_id, jpeg_bytes, telemetry.timestamp)
        except Exception:
            logger.debug("MCAP RGB write error", exc_info=True)

    def _write_mcap_depth(self, writer, channel_id: int) -> None:
        """Write the latest colorized depth JPEG (already produced by _poll_depth_preview) to MCAP."""
        with self._preview_lock:
            jpeg_bytes = self._latest_depth_jpeg
        if jpeg_bytes is None:
            return
        try:
            self._write_mcap_image(writer, channel_id, jpeg_bytes, time.time())
        except Exception:
            logger.debug("MCAP depth write error", exc_info=True)

    def _write_mcap_image(self, writer, channel_id: int, jpeg_bytes: bytes, ts: float) -> None:
        import base64
        import json
        sec = int(ts)
        nsec = int((ts - sec) * 1e9)
        msg = json.dumps({
            "timestamp": {"sec": sec, "nsec": nsec},
            "frame_id": "oak",
            "format": "jpeg",
            "data": base64.b64encode(jpeg_bytes).decode("ascii"),
        }).encode("utf-8")
        log_ns = int(ts * 1e9)
        writer.add_message(
            channel_id=channel_id,
            log_time=log_ns,
            data=msg,
            publish_time=log_ns,
        )

    def _write_mcap_telemetry(self, writer, channel_id: int, t: RecordingTelemetry) -> None:
        import json
        obj = {
            "timestamp": t.timestamp,
            "mode": t.mode,
            "throttle_scale": round(t.throttle_scale, 3),
            "obstacle_distance_m": round(t.obstacle_distance_m, 3) if t.obstacle_distance_m else None,
            "motor_left": t.motor_left,
            "motor_right": t.motor_right,
            "is_armed": t.is_armed,
            "num_persons": len(t.person_detections),
        }
        if t.depth_stats is not None:
            obj["depth_p5_mm"] = round(t.depth_stats.p5_mm, 1)
            obj["depth_p50_mm"] = round(t.depth_stats.p50_mm, 1)
            obj["depth_valid_pct"] = t.depth_stats.valid_pixel_pct
        if t.person_detections:
            obj["detections"] = [
                mcap_detection_dict(d) for d in t.person_detections
            ]
        if t.heading_deg is not None:
            obj["heading_deg"] = round(t.heading_deg, 1)
        if t.yaw_rate_dps is not None:
            obj["yaw_rate_dps"] = round(t.yaw_rate_dps, 1)
        if t.pursuit_mode is not None:
            obj["pursuit_mode"] = t.pursuit_mode
            obj["trail_length"] = t.trail_length or 0
        if t.trail_distance_m is not None:
            obj["trail_distance_m"] = round(t.trail_distance_m, 2)
        if t.trail_rejected_jump_count is not None:
            obj["trail_rejected_jump_count"] = int(t.trail_rejected_jump_count)
        if t.trail_rejected_speed_count is not None:
            obj["trail_rejected_speed_count"] = int(t.trail_rejected_speed_count)
        if t.follow_target_world_x is not None and t.follow_target_world_y is not None:
            obj["follow_target_world"] = {
                "x": round(t.follow_target_world_x, 3),
                "y": round(t.follow_target_world_y, 3),
            }
        if t.odom_x is not None:
            obj["odom"] = {
                "x": round(t.odom_x, 3),
                "y": round(t.odom_y or 0, 3),
                "theta_deg": round(t.odom_theta_deg or 0, 1),
            }
        if t.speed_offset is not None:
            obj["speed_offset"] = round(t.speed_offset, 1)
        if t.steer_offset is not None:
            obj["steer_offset"] = round(t.steer_offset, 1)
        if t.distance_error_m is not None:
            obj["distance_error_m"] = round(t.distance_error_m, 2)
        # Fields already carried on RecordingTelemetry (main.py wires them
        # from controller telemetry every tick) but previously dropped here
        # before reaching the MCAP file (2026-09-19 logging audit).
        if t.corrected_heading_deg is not None:
            obj["corrected_heading_deg"] = round(t.corrected_heading_deg, 1)
        if t.heading_offset_deg is not None:
            obj["heading_offset_deg"] = round(t.heading_offset_deg, 1)
        if t.heading_offset_locked is not None:
            obj["heading_offset_locked"] = t.heading_offset_locked
        if t.heading_offset_frozen is not None:
            obj["heading_offset_frozen"] = t.heading_offset_frozen
        if t.gps_lat is not None and t.gps_lon is not None:
            obj["gps"] = {
                "lat": round(t.gps_lat, 8),
                "lon": round(t.gps_lon, 8),
                "fix": t.gps_fix,
                "sats": t.gps_sats,
                "hdop": round(t.gps_hdop, 2) if t.gps_hdop is not None else None,
                "diff_age_s": round(t.gps_diff_age_s, 1) if t.gps_diff_age_s is not None else None,
            }
        if t.vesc_left_rpm is not None:
            obj["vesc_left_rpm"] = t.vesc_left_rpm
        if t.vesc_right_rpm is not None:
            obj["vesc_right_rpm"] = t.vesc_right_rpm
        if t.vesc_actual_speed_mps is not None:
            obj["vesc_actual_speed_mps"] = round(t.vesc_actual_speed_mps, 3)
        if t.charger_inhibit is not None:
            obj["charger_inhibit"] = t.charger_inhibit
        if t.nav_state is not None:
            obj["nav_state"] = t.nav_state
        if t.wp_heading_error_deg is not None:
            obj["wp_heading_error_deg"] = round(t.wp_heading_error_deg, 1)
        data = json.dumps(obj).encode("utf-8")
        log_ns = int(t.timestamp * 1e9)
        writer.add_message(
            channel_id=channel_id,
            log_time=log_ns,
            data=data,
            publish_time=log_ns,
        )

    # -- Storage cleanup -----------------------------------------------------

    def _session_dirs(self) -> list[Path]:
        """Real session folders (name matches SESSION_NAME_RE), oldest first."""
        try:
            return sorted(
                (d for d in self._base_dir.iterdir()
                 if SESSION_NAME_RE.fullmatch(d.name) and d.is_dir() and not d.is_symlink()),
                key=lambda d: d.name,
            )
        except Exception:
            return []

    def _cleanup_storage(self) -> None:
        """Delete the oldest sessions until all limits hold (maintenance thread).

        Limits: total size above max_total_mb, free disk below min_free_mb,
        and (if max_age_days > 0) sessions older than that. Never deletes
        the open session or the newest session folder.
        """
        if not self._base_dir.exists():
            return
        # Only session folders count, for the size cap and for "newest":
        # anything else in logs/oak (a hand-made "keep" folder) is never
        # touched. The free-disk rule sees the whole disk anyway.
        sessions = self._session_dirs()
        if not sessions:
            return
        newest = sessions[-1].name
        sizes = {d.name: _dir_size_bytes(d) for d in sessions}
        total = sum(sizes.values())
        cap = float(self._cfg.max_total_mb) * 1024 * 1024
        floor = float(getattr(self._cfg, "min_free_mb", 0)) * 1024 * 1024
        age_days = float(getattr(self._cfg, "max_age_days", 0) or 0)
        cutoff = time.time() - age_days * 86400 if age_days > 0 else None
        free = _free_bytes(self._base_dir)

        for d in sessions:  # oldest first
            if d.name == newest:
                break
            with self._open_session_lock:
                if d.name == self._open_session_name or d.name in self._inflight_sessions:
                    continue
            too_old = False
            if cutoff is not None:
                try:
                    too_old = d.stat().st_mtime < cutoff
                except OSError:
                    pass
            over_cap = total > cap
            low_disk = free is not None and free < floor
            if not (too_old or over_cap or low_disk):
                if cutoff is None:
                    break
                continue
            shutil.rmtree(d, ignore_errors=True)
            freed = sizes.get(d.name, 0)
            total -= freed
            if free is not None:
                free += freed
            logger.warning(
                "Recording pruned %s (%.0f MB; %s)", d.name, freed / (1024 * 1024),
                "age" if too_old else ("size cap" if over_cap else "low disk"),
            )


_NEUTRAL_BYTE = 126  # pi_app.control.mapping.CENTER_OUTPUT_VALUE


def _h265_is_keyframe(data: bytes) -> bool:
    """True when the packet holds a VPS/SPS/PPS or an IRAP (IDR/CRA) NAL unit."""
    head = data[:512]
    i = head.find(b"\x00\x00\x01")
    while 0 <= i < len(head) - 3:
        nal_type = (head[i + 3] >> 1) & 0x3F
        if nal_type in (16, 17, 18, 19, 20, 21, 32, 33, 34):
            return True
        i = head.find(b"\x00\x00\x01", i + 3)
    return False


def build_mp4_remux_cmd(ffmpeg: str, h265_path: Path, out_path: Path, fps: float) -> list[str]:
    """ffmpeg arguments: raw H.265 at the encoder's frame rate into MP4.

    -framerate must equal the encoder rate (camera_fps): a raw bitstream has
    no timestamps, so a wrong value plays the video too fast or too slow.
    -tag:v hvc1 makes Safari / iPhone play HEVC in MP4; +faststart lets the
    phone start playing before the whole file has downloaded.
    """
    fps_s = f"{float(fps):g}"
    return [
        ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
        "-f", "hevc", "-framerate", fps_s, "-i", str(h265_path),
        "-c", "copy", "-tag:v", "hvc1", "-movflags", "+faststart",
        "-f", "mp4", str(out_path),
    ]


def _low_priority_prefix() -> list[str]:
    prefix = []
    if shutil.which("nice"):
        prefix += ["nice", "-n", "19"]
    if shutil.which("ionice"):
        prefix += ["ionice", "-c", "3"]
    return prefix


def _lower_thread_priority() -> None:
    """Nice 19 for the calling thread only (Linux: per-thread nice)."""
    try:
        tid = threading.get_native_id()
        if sys.platform.startswith("linux"):
            os.setpriority(os.PRIO_PROCESS, tid, 19)
    except Exception:
        pass


def _dir_size_bytes(d: Path) -> int:
    total = 0
    try:
        for f in d.rglob("*"):
            try:
                if f.is_file():
                    total += f.stat().st_size
            except OSError:
                pass
    except OSError:
        pass
    return total


def _free_bytes(path: Path) -> int | None:
    try:
        return shutil.disk_usage(path).free
    except OSError:
        return None


SESSION_NAME_RE = re.compile(r"^\d{8}_\d{6}(_\d+)?$")
