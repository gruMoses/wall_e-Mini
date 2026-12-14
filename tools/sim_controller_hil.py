#!/usr/bin/env python3
"""Hardware-in-the-loop simulator for WALL-E's production control loop.

Drives the real ``Controller.process()`` (not a stand-in for one
sub-controller) against a simulated plant and simulated hardware:

* RC frames (ch1..ch5, arm switch, stale dropout)
* VESC CAN telemetry (RPM, pack voltage, 44 V sustain cutoff)
* smart-charger plug inhibit
* RTK GPS (fix 4 vs 5, dropout, COG heading lock)
* OAK-D Lite depth + RGB and the real ``PersonStopHold``
* the real ``TeleopSession`` (100 ms heartbeats, injected stalls)
* the real ``RouteMission``, ``WaypointNavController`` and
  ``GatePassController`` (Survey -> Aim -> Commit)
* the real indoor, lock-run and bridge legs (Garage -> Barn, eight legs)

    python3 tools/sim_controller_hil.py --suite

Exit 0 only when every scenario passes. No hardware, no depthai.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import sys
import tempfile
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Optional, Sequence

import numpy as np

_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

from config import config as APP_CFG  # noqa: E402
from pi_app.app.phone_override import fresh_override_bytes  # noqa: E402
from pi_app.control.bridge_support import (  # noqa: E402
    OAK_D_LITE_DEPTH_SHAPE,
    OAK_D_LITE_INTRINSICS,
)
from pi_app.control.controller import Controller, RCInputs  # noqa: E402
from pi_app.control.gate_pass import (  # noqa: E402
    GatePassState,
    GateVerdict,
    analyze_gate_bev,
    build_bev,
    camera_pose_with_pitch_deg,
)
from pi_app.control.gps_heading_align import GpsHeadingAligner  # noqa: E402
from pi_app.control.imu_steering import ImuSteeringCompensator  # noqa: E402
from pi_app.control.local_detour import (  # noqa: E402
    ROBOT_WIDTH_M,
    DetourCell,
    make_grid,
    make_heights,
    stamp_rect,
)
from pi_app.control.mapping import CENTER_OUTPUT_VALUE  # noqa: E402
from pi_app.control.person_stop_hold import PersonStopHold  # noqa: E402
from pi_app.control.route_mission import RouteMissionState  # noqa: E402
from pi_app.control.safety import SafetyEvent  # noqa: E402
from pi_app.control.waypoint_nav import Waypoint, WaypointNavConfig, WaypointNavController  # noqa: E402
from pi_app.hardware.rtk_gps import GpsReading  # noqa: E402
from pi_app.web.teleop import FileCommandSink, TeleopSession  # noqa: E402
from tools.sim_closed_loop import (  # noqa: E402
    CAMERA_TO_REAR_M,
    CLEAR_PAST_MIN_M,
    K,
    MAST_M,
    NEUTRAL,
    WIDTH_M,
    Box,
    OakStereoRenderer,
    Scenario,
    Segment,
    WallePlant,
    _SimImu,
    _make_world,
    _rails_across,
    prism_clearance,
)

N = CENTER_OUTPUT_VALUE  # 126
LAT0 = 44.05
LON0 = -123.10
M_PER_DEG = 111320.0
DT = 0.10
WIFI_DT = 0.05
DEADBAND = 12

# Yard stop leaves the camera ~2.8 m short of the gate (stereo sweet spot).
YARD_Z = 1.5
YARD_ARRIVAL_M = 0.5
GATE_Z = 3.8
GATE_X = 0.29
GATE_GAP_M = 2.6
PASTURE_Z = 16.0


def _quiet_logs() -> None:
    logging.getLogger("pi_app").setLevel(logging.ERROR)


def _ll(x: float, z: float) -> tuple[float, float]:
    lat = LAT0 + z / M_PER_DEG
    lon = LON0 + x / (M_PER_DEG * math.cos(math.radians(LAT0)))
    return lat, lon


def _mps_to_erpm(mps: float) -> float:
    vc = APP_CFG.vesc
    poles = max(int(vc.motor_poles) // 2, 1)
    gear = max(float(vc.drive_gear_ratio), 1e-6)
    radius = float(vc.wheel_radius_m)
    scale = float(vc.wheel_ground_scale)
    denom = 2.0 * math.pi * radius * scale
    if denom <= 0.0:
        return 0.0
    return float(mps) * 60.0 * poles * gear / denom


def _near(byte: int, center: int = N, band: int = DEADBAND) -> bool:
    return abs(int(byte) - center) <= band


class SimClock:
    """One monotonic clock shared by the controller, the IMU and teleop."""

    def __init__(self) -> None:
        self.mono = 10_000.0
        self.epoch = 1_800_000_000.0

    def monotonic(self) -> float:
        return self.mono

    def time(self) -> float:
        return self.epoch

    def advance(self, dt: float) -> None:
        self.mono += float(dt)
        self.epoch += float(dt)


class _ClockPatch:
    def __init__(self, clock: SimClock) -> None:
        self.clock = clock
        self._saved: list = []

    def __enter__(self) -> SimClock:
        import pi_app.control.controller as controller_mod
        import pi_app.control.imu_steering as imu_mod
        import pi_app.web.teleop as teleop_mod

        for mod in (controller_mod, imu_mod, teleop_mod):
            self._saved.append((mod, mod.time.monotonic, mod.time.time))
            mod.time.monotonic = self.clock.monotonic
            mod.time.time = self.clock.time
        return self.clock

    def __exit__(self, *exc) -> None:
        for mod, mono, wall in self._saved:
            mod.time.monotonic = mono
            mod.time.time = wall
        self._saved.clear()


class HilMotor:
    """VESC stand-in. The 44 V cutoff is a sustain timer, not a one-sample trip."""

    def __init__(self, clock: SimClock) -> None:
        self.clock = clock
        self.left_v = 50.0
        self.right_v = 50.0
        self.latched = False
        self.low_s = 0.0
        self._last = clock.monotonic()
        self.left_rpm = 0
        self.right_rpm = 0
        self.tracks: list[tuple] = []
        self._delay_s = float(APP_CFG.vesc.voltage_shutdown_delay_s)
        self._threshold_v = float(APP_CFG.vesc.voltage_shutdown_threshold_v)

    def set_tracks(self, left_byte: int, right_byte: int) -> None:
        self.tracks.append((int(left_byte), int(right_byte)))

    def stop(self) -> None:
        self.tracks.append((N, N))

    def set_rpm(self, left_rpm: int, right_rpm: int) -> None:
        self.left_rpm = int(left_rpm)
        self.right_rpm = int(right_rpm)

    def get_drive_limit_bytes(self):
        return 0 if self.latched else None

    def get_telemetry(self):
        now = self.clock.monotonic()
        dt = max(0.0, now - self._last)
        self._last = now
        low = self.left_v < self._threshold_v and self.right_v < self._threshold_v
        if low:
            self.low_s += dt
        else:
            self.low_s = 0.0
        if self.low_s + 1e-9 >= self._delay_s:
            self.latched = True
        return SimpleNamespace(
            left_rpm=self.left_rpm,
            right_rpm=self.right_rpm,
            left_voltage_v=self.left_v,
            right_voltage_v=self.right_v,
            pack_low_latched=self.latched,
            left_status_age_s=0.02,
            right_status_age_s=0.02,
            rx_thread_alive=True,
            left_current_a=2.0,
            right_current_a=2.0,
            left_current_in_a=2.0,
            right_current_in_a=2.0,
        )


class _Relay:
    def set_armed(self, armed: bool) -> None:
        self.armed = bool(armed)


class _Shutdown:
    def schedule_shutdown(self, delay_seconds: float) -> None:
        self.scheduled = float(delay_seconds)


def _person_det(z: float, cx: float = 0.5, status: str = "ok"):
    w = min(0.6, 0.357 / max(z, 0.2))
    h = min(1.0, 2.28 / max(z, 0.2))
    return SimpleNamespace(
        safety_tier="stop",
        label_name="person",
        z_m=z if status == "ok" else 0.0,
        bbox=(cx - w / 2, 1.0 - h, cx + w / 2, 1.0),
        depth_status=status,
    )


class Hil:
    """One robot: real controller, plant, and the hardware the loop reads."""

    def __init__(self, *, phone: bool = False, aligner: bool = False) -> None:
        self.clock = SimClock()
        self._patch = _ClockPatch(self.clock)
        self._patch.__enter__()
        self.plant = WallePlant(
            slip_left=0.0,
            slip_right=0.0,
            launch_pitch_deg=0.0,
            launch_yaw_deg=0.0,
            bump_pitch_deg=0.0,
            gyro_bias_dps=0.0,
            gyro_noise_dps=0.0,
            seed=1,
        )
        self.imu_reader = _SimImu()
        self.imu = ImuSteeringCompensator(APP_CFG.imu_steering, self.imu_reader)
        self.motor = HilMotor(self.clock)
        self.nav = WaypointNavController(WaypointNavConfig())
        self.aligner = GpsHeadingAligner(APP_CFG.gps_heading_align) if aligner else None
        self.ctrl = Controller(
            motor_driver=self.motor,
            arm_relay=_Relay(),
            shutdown_scheduler=_Shutdown(),
            imu_compensator=self.imu,
            waypoint_nav=self.nav,
            gps_heading_aligner=self.aligner,
        )
        self.ctrl.set_vision_freshness_getter(
            lambda: {"stale": False, "session_seen": True, "age_s": 0.02, "seq": 1}
        )
        self.ctrl.set_detection_present(False)
        oa = APP_CFG.obstacle_avoidance
        self.person = PersonStopHold(
            release_distance_m=float(oa.person_stop_hold_release_m),
            release_polls=int(oa.person_stop_hold_release_polls),
            resolve_polls=int(oa.person_stop_hold_resolve_polls),
            stop_radius_m=float(getattr(oa, "safety_stop_radius_m", 0.8)),
        )
        self.ch = [1500, 1500, 1000, 1000, 1000]
        self._rc_frozen: Optional[float] = None
        self.gps_on = True
        self.gps_quality = 4
        self.cog_deg: Optional[float] = 0.0
        self.sog_mps: Optional[float] = 0.0
        self.phone: Optional[TeleopSession] = None
        self._phone_path: Optional[str] = None
        self._phone_tick = True
        if phone:
            fd, path = tempfile.mkstemp(prefix="wall_e_hil_bt_", suffix=".json")
            os.close(fd)
            self._phone_path = path
            self.phone = TeleopSession(
                command_sink=FileCommandSink(path),
                rc_state_provider=lambda: (self.ctrl.is_armed, self.ctrl.emergency_active),
                now_fn=self.clock.monotonic,
            )
            self.ctrl.set_operator_estop_getter(lambda: self.phone.estop_latched)
        self.world = None
        self.scene: Optional[Scenario] = None
        self.renderer: Optional[OakStereoRenderer] = None
        self._rail_boxes: list = []
        self._rail_segs: list = []
        self.collided = False
        self.depth_would_open = False
        self.saw_rails = False
        self.person_dets: list = []
        self.person_triggered = False
        self.history: list[dict] = []
        self.bridge_hole = False
        self.force_bridge_depth = False
        self._deck_cache: dict = {}
        # Yard obstacles for the live detour: world-frame boxes. None keeps
        # the plain BEV (no detour grid), as in every older scenario.
        self.yard: Optional[list[YardBox]] = None
        self.yard_min_gap_m = float("inf")

    def close(self) -> None:
        self._patch.__exit__(None, None, None)
        if self._phone_path and os.path.exists(self._phone_path):
            try:
                os.remove(self._phone_path)
            except OSError:
                pass

    def __enter__(self) -> "Hil":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # -- inputs ----------------------------------------------------------

    def arm_rc(self, ticks: int = 8) -> None:
        """ch3 low (clear a latch), then high long enough for the 0.2 s persist."""
        self.ch[2] = 1000
        for _ in range(3):
            self.tick()
        self.ch[2] = 1900
        for _ in range(ticks):
            self.tick()
            if self.ctrl.is_armed:
                return
        raise AssertionError("RC arm switch did not arm the controller")

    def settle(self, seconds: float = 0.6, dt: float = DT) -> None:
        """Sticks at centre so the gate's neutral timer is already satisfied."""
        self.ch[0] = 1500
        self.ch[1] = 1500
        n = max(1, int(round(seconds / dt)))
        for _ in range(n):
            self.tick(dt)

    def freeze_rc(self) -> None:
        self._rc_frozen = self.clock.monotonic()

    def live_rc(self) -> None:
        self._rc_frozen = None

    def set_pack_voltage(self, volts: float) -> None:
        self.motor.left_v = float(volts)
        self.motor.right_v = float(volts)

    def attach_gate(self, *, gate_z: float, gate_x: float, closed: bool, seed: int = 1) -> None:
        sc = Scenario(
            "hil_gate",
            "closed" if closed else "open",
            seed=seed,
            gap_m=GATE_GAP_M,
            gate_z=gate_z,
            gate_x=gate_x,
            slip_left=0.0,
            slip_right=0.0,
            launch_pitch_deg=0.0,
            launch_yaw_deg=0.0,
            bump_pitch_deg=0.0,
            gyro_bias_dps=0.0,
            gyro_noise_dps=0.0,
            closed_gate=closed,
        )
        self.scene = sc
        self.world = _make_world(sc)
        self.renderer = OakStereoRenderer(rail_dropout=0.93, stile_pixel_dropout=0.35, seed=seed)
        self._rail_boxes = []
        self._rail_segs = []

    def drop_rails(self) -> None:
        """Open the pipe: take the rails out of depth, RGB and the collision world."""
        for box in self._rail_boxes:
            if box in self.world.boxes:
                self.world.boxes.remove(box)
        for seg in self._rail_segs:
            if seg in self.world.segments:
                self.world.segments.remove(seg)
        self._rail_boxes = []
        self._rail_segs = []

    def _ensure_closed_rails(self) -> None:
        if self._rail_boxes or self.scene is None:
            return
        half = 0.5 * self.scene.gap_m
        left = self.scene.gate_x - half
        right = self.scene.gate_x + half
        z = self.scene.gate_z
        rails = _rails_across(left, right, z, "closed")
        segs = [
            Segment(left, z, right, z, y - 0.02, y + 0.02, 0.02, "closed")
            for y in (0.35, 0.65, 0.95, 1.25)
        ]
        self.world.boxes.extend(rails)
        self.world.segments.extend(segs)
        self._rail_boxes = rails
        self._rail_segs = segs

    # -- one control tick ------------------------------------------------

    def tick(self, dt: float = DT):
        self.clock.advance(dt)
        self._sync_imu()
        self._sync_gps()
        self._feed_vision()
        self._feed_person()
        bt = self._phone_bytes()
        rc = RCInputs(
            ch1_us=int(self.ch[0]),
            ch2_us=int(self.ch[1]),
            ch3_us=int(self.ch[2]),
            ch4_us=int(self.ch[3]),
            ch5_us=int(self.ch[4]),
            last_update_mono_s=self.clock.monotonic() if self._rc_frozen is None else self._rc_frozen,
        )
        cmd, events, telem = self.ctrl.process(
            rc, now_epoch_s=self.clock.epoch, bt_override_bytes=bt,
        )
        self._integrate(cmd, dt)
        route = telem.get("route_mission") or {}
        gate = telem.get("gate_pass") or {}
        self.history.append({
            "left": int(cmd.left_byte),
            "right": int(cmd.right_byte),
            "armed": bool(cmd.is_armed),
            "mode": telem.get("mode"),
            "events": list(events),
            "route_state": route.get("state"),
            "route_pause": route.get("pause_reason"),
            "route_abort": route.get("abort_reason"),
            "gate_state": gate.get("state"),
            "gate_exit": telem.get("gate_pass_exit_reason") or gate.get("exit_reason"),
            "slew_bypassed": telem.get("slew_bypassed"),
            "seen_closed": bool(gate.get("seen_closed")),
            "segment": route.get("segment_id"),
            "segment_type": route.get("segment_type"),
            "awaiting": bool(route.get("awaiting_operator_go")),
            "completed": list(route.get("completed_segments") or []),
            "bridge_verdict": telem.get("bridge_verdict"),
            "displacement_lock_enabled": telem.get("displacement_lock_enabled"),
            "detour_state": telem.get("detour_state"),
            "detour_reason": telem.get("detour_reason"),
            "detour_offset_m": telem.get("detour_offset_m"),
            "x": float(self.plant.x),
            "z": float(self.plant.z),
        })
        return cmd, events, telem

    def run(self, seconds: float, dt: float = DT):
        n = max(1, int(round(seconds / dt)))
        last = None
        for _ in range(n):
            last = self.tick(dt)
        return last

    def _sync_imu(self) -> None:
        heading, rate, pitch = self.plant.imu_sample()
        self.imu_reader.heading_deg = heading
        self.imu_reader.gz_dps = rate
        self.imu_reader.pitch_deg = pitch

    def _sync_gps(self) -> None:
        if not self.gps_on:
            self.ctrl.set_gps_reading(None)
            return
        lat, lon = _ll(self.plant.x, self.plant.z)
        self.ctrl.set_gps_reading(GpsReading(
            latitude=lat,
            longitude=lon,
            altitude_m=0.0,
            fix_quality=int(self.gps_quality),
            satellites_used=16,
            hdop=0.6,
            diff_age_s=0.3,
            station_id=1,
            timestamp=self.clock.monotonic(),
            cog_deg=self.cog_deg,
            sog_mps=self.sog_mps,
        ))

    def _phone_bytes(self):
        if self.phone is None or not self._phone_tick or not self._phone_path:
            return None
        self.phone.tick(self.clock.monotonic())
        try:
            data = json.loads(open(self._phone_path, encoding="utf-8").read())
        except (OSError, json.JSONDecodeError):
            return None
        pair, _age = fresh_override_bytes(data, self.clock.monotonic())
        return pair

    def _feed_person(self) -> None:
        if not (self.ctrl.needs_person_stop_hold_feed() or self.person_dets or self.person_triggered):
            return
        active = self.person.update(
            now=self.clock.monotonic(),
            triggered=bool(self.person_triggered),
            detections=list(self.person_dets),
            fresh_detections=True,
            corridor_mm=8000.0,
            corridor_rejected=False,
            corridor_valid_pct=80.0,
            stop_det=self.person_dets[0] if self.person_triggered and self.person_dets else None,
            autonomous=self.ctrl._is_autonomous_mode(),
            forward_neutral=False,
        )
        self.ctrl.set_person_stop_hold_active(bool(active))
        self.ctrl.set_detection_present(bool(self.person_dets))

    def _should_render(self) -> bool:
        return self.world is not None and self.renderer is not None and self.ctrl.gate_pass_engaged

    def _feed_vision(self) -> None:
        corridor = 8.0
        if self._should_render():
            cfg = self.ctrl.gate_pass_module_config
            pitch = float(self.plant.pitch_deg)
            if self.ctrl._gate_pass.state is not GatePassState.COMMITTING:
                pitch = float(max(-2.0, min(2.0, pitch)))
            pose = camera_pose_with_pitch_deg(pitch, cfg)
            boxes = self.world.depth_boxes(set())
            depth, rgb, _stats = self.renderer.render(self.plant, boxes, pose, self.plant.heading)
            _active, hint, committed = self.ctrl.gate_pass_reader_request()
            analysis = analyze_gate_bev(
                build_bev(depth, K, pose, cfg, rgb_frame=rgb),
                cfg,
                committed_distance_m=committed,
                track_gate_z_m=hint,
                rail_lane=self.ctrl.gate_pass_rail_lane(),
            )
            if analysis.blocked_reason == "rails_across_gap" or (
                analysis.rail_count is not None and analysis.rail_count >= int(cfg.rail_min_count)
            ):
                self.saw_rails = True
            closed = bool(self.scene is not None and (self.scene.closed_gate or self._rail_boxes))
            if closed and not self.depth_would_open:
                bare = analyze_gate_bev(build_bev(depth, K, pose, cfg, rgb_frame=None), cfg)
                if bare.status is GateVerdict.OPEN:
                    self.depth_would_open = True
            self.ctrl.set_gate_pass_analysis({
                "analysis": analysis,
                "frame_ts": self.clock.monotonic(),
                "pose_source": "sim",
                "pose_tilt_deg": pitch,
                "build_ms": 1.0,
                "analyze_ms": 1.0,
            })
            self.ctrl.set_stop_tier_detections([])
            corridor = _corridor(self.plant, boxes)
        self.ctrl.set_obstacle_data(corridor, 0.02)
        if self.yard is not None:
            corridor = min(corridor, _yard_corridor(self.plant, self.yard))
            self.ctrl.set_obstacle_data(corridor, 0.02)
            self._feed_yard_grid()
            self._feed_bridge_depth()
            return
        # Indoor and lock-run legs fail closed without a fresh overhead reading.
        self.ctrl.set_route_bev(3.0, 6.0, 2.5, stamp_mono_s=self.clock.monotonic())
        self._feed_bridge_depth()

    def _feed_yard_grid(self) -> None:
        """Ground-truth rolling map in the corridor frame (centerline x = 0).

        Rows run along the corridor from the camera, behind the lens too, as
        a rolling map keeps them. ``robot_cross_m`` is the camera's x.
        """
        cfg = self.ctrl.detour_grid_config
        cells = make_grid(cfg, DetourCell.FREE)
        heights = make_heights(cfg)
        living = []
        for box in self.yard:
            stamp_rect(
                cells, cfg,
                x_m=box.x, z_m=box.z - self.plant.z,
                width_m=box.w, depth_m=box.d, height_m=box.h,
                kind="living" if box.living else "solid",
                heights_m=heights,
            )
            if box.living:
                living.append(math.hypot(box.x - self.plant.x, box.z - self.plant.z))
        self.ctrl.set_route_bev(
            3.0, 6.0, 2.5, stamp_mono_s=self.clock.monotonic(),
            detour_cells=cells, detour_heights_m=heights,
            living_ranges_m=tuple(r for r in living if r <= 6.0),
            robot_cross_m=float(self.plant.x),
        )

    def _integrate(self, cmd, dt: float) -> None:
        self.plant.slew_l = int(cmd.left_byte)
        self.plant.slew_r = int(cmd.right_byte)
        sub = 4
        for _ in range(sub):
            self.plant.step(dt / sub)
            if self.world is not None:
                boxes, segs = self.world.collision_geom()
                clearance = prism_clearance(self.plant, boxes, segs)
                if clearance.collision:
                    self.collided = True
            if self.yard is not None:
                gap = _yard_gap(self.plant, self.yard)
                self.yard_min_gap_m = min(self.yard_min_gap_m, gap)
                if gap <= 0.0:
                    self.collided = True
        if _near(cmd.left_byte) and _near(cmd.right_byte):
            # A coasting stop must not trip watch / survey robot_moved.
            self.plant.v = 0.0
            self.plant.w = 0.0
        vl, vr = self.plant.wheel_mps()
        self.motor.set_rpm(int(round(_mps_to_erpm(vl))), int(round(_mps_to_erpm(vr))))
        speed = abs(self.plant.v)
        self.sog_mps = speed
        self.cog_deg = self.plant.heading_deg if speed >= 0.05 else self.plant.heading_deg

    def clear_past_m(self) -> float:
        if self.scene is None:
            return 0.0
        rear_x = self.plant.x - CAMERA_TO_REAR_M * math.sin(self.plant.heading)
        rear_z = self.plant.z - CAMERA_TO_REAR_M * math.cos(self.plant.heading)
        forward_x = math.sin(self.plant.heading)
        forward_z = math.cos(self.plant.heading)
        dx = rear_x - self.scene.gate_x
        dz = rear_z - self.scene.gate_z
        return dx * forward_x + dz * forward_z

    def route(self, segments: list, name: str = "hil", *, charger_lead_unplugged_confirmed: bool = False) -> None:
        ok, reason = self.ctrl.start_route_mission(
            {"version": 2, "name": name, "segments": segments},
            charger_lead_unplugged_confirmed=charger_lead_unplugged_confirmed,
        )
        if not ok:
            raise AssertionError(f"start_route_mission refused: {reason}")

    def _on_bridge(self) -> bool:
        if self.force_bridge_depth or self.ctrl._mode == "BRIDGE_CROSS":
            return True
        if self.history and self.history[-1].get("segment_type") == "BRIDGE_CROSS":
            return True
        return False

    def _feed_bridge_depth(self) -> None:
        if not self._on_bridge():
            self.ctrl.set_bridge_depth(None)
            return
        self.ctrl.set_bridge_depth(self._deck_depth(self.bridge_hole), OAK_D_LITE_INTRINSICS, dx=0.0)

    def _deck_depth(self, hole: bool) -> np.ndarray:
        key = "hole" if hole else "flat"
        cached = self._deck_cache.get(key)
        if cached is not None:
            return cached
        depth = _render_deck(hole=hole)
        self._deck_cache[key] = depth
        return depth

    def last(self) -> dict:
        if not self.history:
            raise AssertionError("no ticks")
        return self.history[-1]


@dataclass(frozen=True)
class YardBox:
    """World-frame obstacle (x right, z north), metres. Living never detours."""

    x: float
    z: float
    w: float
    d: float
    h: float
    living: bool = False


def _footprint_points(plant: WallePlant) -> list[tuple[float, float]]:
    """Chassis outline samples: lens at the front, rear bumper 1.13 m aft."""
    sh, ch = math.sin(plant.heading), math.cos(plant.heading)
    half = 0.5 * ROBOT_WIDTH_M
    pts = []
    for a in np.linspace(-CAMERA_TO_REAR_M, 0.05, 12):
        for s in np.linspace(-half, half, 5):
            pts.append((plant.x + a * sh + s * ch, plant.z + a * ch - s * sh))
    return pts


def _yard_gap(plant: WallePlant, yard: Sequence[YardBox]) -> float:
    """Smallest distance from the chassis to a yard box; <= 0 is a hit."""
    best = float("inf")
    for px, pz in _footprint_points(plant):
        for b in yard:
            dx = max(abs(px - b.x) - 0.5 * b.w, 0.0)
            dz = max(abs(pz - b.z) - 0.5 * b.d, 0.0)
            inside = abs(px - b.x) <= 0.5 * b.w and abs(pz - b.z) <= 0.5 * b.d
            best = min(best, -1.0 if inside else math.hypot(dx, dz))
    return best


def _yard_corridor(plant: WallePlant, yard: Sequence[YardBox]) -> float:
    """Depth corridor range to the nearest box straight ahead of the chassis."""
    corridor = 8.0
    sh, ch = math.sin(plant.heading), math.cos(plant.heading)
    for b in yard:
        dx = b.x - plant.x
        dz = b.z - plant.z
        ahead = dx * sh + dz * ch - 0.5 * b.d
        side = dx * ch - dz * sh
        if 0.3 < ahead < corridor and abs(side) < 0.5 * (WIDTH_M + b.w) + 0.05:
            corridor = ahead
    return corridor


def _corridor(plant: WallePlant, boxes: Sequence[Box]) -> float:
    corridor = 8.0
    for box in boxes:
        if box.material == "rail":
            continue
        x0, x1, y0, y1, z0, z1 = box.bounds()
        if y1 < 0.15 or y0 > MAST_M:
            continue
        dz = 0.5 * (z0 + z1) - plant.z
        dx = 0.5 * (x0 + x1) - plant.x
        ahead = dx * math.sin(plant.heading) + dz * math.cos(plant.heading)
        side = dx * math.cos(plant.heading) - dz * math.sin(plant.heading)
        if 0.3 < ahead < corridor and abs(side) < 0.5 * WIDTH_M + 0.05:
            corridor = ahead
    return corridor


def _bytes(row: dict) -> tuple[int, int]:
    return (int(row["left"]), int(row["right"]))


def _neutral(row: dict) -> bool:
    return _bytes(row) == (N, N)


def _drive_seg(seg_id: str, z: float, *, arrival: Optional[float] = None, speed: Optional[int] = None) -> dict:
    lat, lon = _ll(0.0, z)
    seg = {
        "id": seg_id,
        "type": "DRIVE_RTK",
        "waypoints": [{"lat": lat, "lon": lon, "name": seg_id}],
        "arrive_heading_deg": None,
        "max_speed_byte": speed,
        "arrival_radius_m": arrival,
    }
    return seg


def _gate_seg(seg_id: str = "red_gate", z: float = GATE_Z, x: float = GATE_X) -> dict:
    lat, lon = _ll(x, z)
    return {
        "id": seg_id,
        "type": "GATE_PASS",
        "gate_kind": "farm",
        "start_mode": "watch",
        "stage_lat": lat,
        "stage_lon": lon,
        "stage_heading_deg": 0.0,
        "clear_lat": None,
        "clear_lon": None,
    }


def _require(cond: bool, message: str) -> None:
    if not cond:
        raise AssertionError(message)


def _render_deck(*, hole: bool) -> np.ndarray:
    """Level deck in the OAK-D Lite depth frame. A hole is a missing plank."""
    fx, fy, cx, cy = OAK_D_LITE_INTRINSICS
    height, width = OAK_D_LITE_DEPTH_SHAPE
    cam_h = 0.489
    u = np.arange(width, dtype=np.float64)
    v = np.arange(height, dtype=np.float64)
    xn = (u - cx) / fx
    yn = ((v - cy) / fy)[:, np.newaxis]
    xn = xn[np.newaxis, :]
    looking = yn > 0.02
    t = np.full((height, width), np.inf, dtype=np.float64)
    t_deck = cam_h / yn
    x = t_deck * xn
    z = t_deck
    on = looking & (x >= -3.0) & (x <= 3.0) & (z >= 0.0) & (z <= 8.0)
    if hole:
        on = on & ~((x >= -0.70) & (x <= 0.70) & (z >= 1.95) & (z <= 2.40))
    t = np.where(on, t_deck, t)
    if hole:
        pit = looking & (x >= -0.70) & (x <= 0.70) & (z >= 1.95) & (z <= 2.40)
        t_low = (cam_h - (-0.50)) / yn
        t = np.where(pit, t_low, t)
    mm = np.zeros((height, width), dtype=np.uint16)
    ok = np.isfinite(t) & (t >= 0.35) & (t <= 6.4)
    mm[ok] = np.rint(t[ok] * 1000.0).astype(np.uint16)
    return mm


def _indoor_seg(seg_id: str, kind: str, distance_m: float, heading_deg: float = 0.0) -> dict:
    return {
        "id": seg_id,
        "type": kind,
        "distance_m": distance_m,
        "heading_deg": heading_deg,
    }


def _bridge_seg(seg_id: str = "bridge", distance_m: float = 1.5) -> dict:
    return {
        "id": seg_id,
        "type": "BRIDGE_CROSS",
        "distance_m": distance_m,
        "detour_allowed": False,
        "allow_in_place_pivot": False,
    }


def _garage_to_barn_segments() -> list:
    """Eight legs: garage, lock, yard, red gate, pasture, bridge, wire gate, barn."""
    return [
        _indoor_seg("garage", "EXIT_INDOOR", 0.8),
        {"id": "outdoor", "type": "LOCK_RUN", "displacement_lock_enabled": False},
        _drive_seg("yard", 5.0, arrival=0.8, speed=36),
        _gate_seg("red_gate", 7.4, GATE_X),
        # Past the red gate the robot sits a little right of the centreline and
        # a few degrees off +Z. The pasture point stays on that heading so the
        # leg does not pivot, and the barn plan uses the same heading.
        _drive_xy("pasture", 1.6, 22.0, arrival=1.0, speed=36),
        _bridge_seg("bridge", 1.5),
        _wire_gate_seg("wire_gate"),
        _indoor_seg("barn", "ENTER_INDOOR", 0.8, heading_deg=5.0),
    ]


def _drive_xy(seg_id: str, x: float, z: float, *, arrival: Optional[float] = None, speed: Optional[int] = None) -> dict:
    lat, lon = _ll(x, z)
    return {
        "id": seg_id,
        "type": "DRIVE_RTK",
        "waypoints": [{"lat": lat, "lon": lon, "name": seg_id}],
        "arrive_heading_deg": None,
        "max_speed_byte": speed,
        "arrival_radius_m": arrival,
    }


def _wire_gate_seg(seg_id: str) -> dict:
    seg = _gate_seg(seg_id, 20.0, GATE_X)
    seg["start_mode"] = "operator"
    seg["gate_kind"] = "wire"
    return seg


# --------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------


def wifi_lossy_pixel() -> str:
    """700 ms stall neutrals and rejects a stick; 1.5 s stays a link hold; 6 s disarms."""
    with Hil(phone=True) as hil:
        hil.arm_rc()
        phone = hil.phone
        assert phone is not None
        ok, why = phone.arm(hold_ms=600, now=hil.clock.monotonic())
        _require(ok, f"phone arm failed: {why}")
        phone.drive(left_f=1.0, right_f=1.0, seq=1, now=hil.clock.monotonic())
        for i in range(12):
            phone.heartbeat(now=hil.clock.monotonic())
            phone.drive(left_f=1.0, right_f=1.0, seq=2 + i, now=hil.clock.monotonic())
            hil.tick(WIFI_DT)
        _require(not _neutral(hil.last()), f"phone never left neutral, last {_bytes(hil.last())}")
        pre = _bytes(hil.last())

        # 700 ms with no heartbeat. The deadman is 500 ms, so this tick is neutral.
        hil.run(0.70, WIFI_DT)
        stalled = hil.last()
        _require(_neutral(stalled), f"700 ms stall left {_bytes(stalled)}, want {(N, N)}")
        _require(phone.link_hold and phone.armed, "700 ms stall should link-hold, not disarm")
        rejected = phone.drive(left_f=1.0, right_f=1.0, seq=50, now=hil.clock.monotonic())
        hil.tick(WIFI_DT)
        _require(rejected == "ignored_link_hold", f"non-neutral stick during hold returned {rejected}")
        _require(_neutral(hil.last()), "rejected stick moved the motors")
        _require(phone._intent == (0.0, 0.0), "rejected stick was stored")

        phone.heartbeat(now=hil.clock.monotonic())
        still = phone.drive(left_f=1.0, right_f=1.0, seq=51, now=hil.clock.monotonic())
        hil.tick(WIFI_DT)
        _require(still == "ignored_link_hold", "forward stick resumed without a neutral release")
        _require(_neutral(hil.last()), "motors moved before the stick returned to centre")
        resumed = phone.drive(left_f=0.0, right_f=0.0, seq=52, now=hil.clock.monotonic())
        cmd, _, _ = hil.tick(WIFI_DT)
        _require(resumed == "accepted", f"neutral resume returned {resumed}")
        _require((cmd.left_byte, cmd.right_byte) == (N, N), f"resume lurched to {(cmd.left_byte, cmd.right_byte)} from {pre}")
        _require(not phone.link_hold, "link hold did not clear on heartbeat + (0, 0)")

        phone.drive(left_f=1.0, right_f=1.0, seq=53, now=hil.clock.monotonic())
        moved = False
        for i in range(15):
            phone.heartbeat(now=hil.clock.monotonic())
            phone.drive(left_f=1.0, right_f=1.0, seq=54 + i, now=hil.clock.monotonic())
            hil.tick(WIFI_DT)
            moved = moved or not _neutral(hil.last())
        _require(moved, "phone did not drive again after a clean resume")

        # 1.5 s is still under the 5 s full disarm.
        hil.run(1.50, WIFI_DT)
        _require(phone.armed and phone.link_hold, "1.5 s stall disarmed or did not hold")
        _require(phone.tripped_reason == "link_hold", f"1.5 s reason {phone.tripped_reason}")
        _require(_neutral(hil.last()), "1.5 s stall was not neutral")
        phone.heartbeat(now=hil.clock.monotonic())
        phone.drive(left_f=0.0, right_f=0.0, seq=80, now=hil.clock.monotonic())
        hil.tick(WIFI_DT)
        phone.drive(left_f=1.0, right_f=1.0, seq=81, now=hil.clock.monotonic())
        phone.heartbeat(now=hil.clock.monotonic())
        hil.tick(WIFI_DT)

        hil.run(6.0, WIFI_DT)
        _require(not phone.armed, "6.0 s stall left the phone armed")
        _require(not phone.link_hold, "6.0 s stall stayed in link hold")
        _require(phone.tripped_reason == "deadman", f"6.0 s reason {phone.tripped_reason}")
        _require(_neutral(hil.last()), "6.0 s stall was not neutral")
        short, short_why = phone.arm(hold_ms=499, now=hil.clock.monotonic())
        _require(not short and short_why == "hold_too_short", f"short press armed: {short} {short_why}")
        long, long_why = phone.arm(hold_ms=600, now=hil.clock.monotonic())
        _require(long and long_why == "armed", f"press-and-hold ARM failed: {long_why}")
    return "700 ms neutral + zero lurch; 1.5 s link hold; 6.0 s press-and-hold ARM"


def charger_plug_pauses_route() -> str:
    with Hil() as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 30.0, arrival=1.0, speed=40)], name="charger")
        drove = False
        for _ in range(40):
            hil.tick()
            drove = drove or not _neutral(hil.last())
            if hil.last()["route_state"] == RouteMissionState.RUNNING.value and drove:
                break
        _require(drove, "route never commanded motion before the plug")
        hil.ctrl.set_charger_inhibit(True, bms_current_a=4.0, charge_fet_on=True, plug_charge=True)
        for _ in range(5):
            hil.tick()
            row = hil.last()
            _require(_neutral(row), f"charger plug left {_bytes(row)}")
            _require(row["route_state"] == RouteMissionState.PAUSED.value, f"route {row['route_state']}")
            _require(row["route_pause"] == "charger_inhibit", f"pause reason {row['route_pause']}")
    return "plug ON: (126, 126) and route paused (charger_inhibit)"


def rc_link_stale_aborts_route() -> str:
    with Hil() as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 30.0, arrival=1.0, speed=40)], name="stale")
        for _ in range(15):
            hil.tick()
        _require(hil.last()["route_state"] == RouteMissionState.RUNNING.value, "route was not running")
        hil.freeze_rc()
        # One quiet second on top of this tick's own step, so the frame is stale.
        hil.clock.advance(1.05)
        cmd, _events, _telem = hil.tick(DT)
        row = hil.last()
        _require(_neutral(row), f"stale RC left {_bytes(row)}")
        _require(not row["armed"], "stale RC left the controller armed")
        _require(SafetyEvent.RC_STALE in row["events"], "no RC_STALE event")
        _require(row["route_state"] == RouteMissionState.ABORTED.value, f"route {row['route_state']}")
        _require(row["route_abort"] in ("rc_link_lost", "disarmed"), f"abort {row['route_abort']}")
        _require((cmd.left_byte, cmd.right_byte) == (N, N), "process() did not return neutral")
    return f"stale RC: (126, 126), disarmed, route aborted ({row['route_abort']})"


def pack_low_voltage_cutoff() -> str:
    with Hil() as hil:
        hil.arm_rc()
        hil.ch[0] = 1800
        hil.ch[1] = 1800
        hil.set_pack_voltage(50.0)
        for _ in range(8):
            hil.tick()
        _require(not _neutral(hil.last()), "stick never drove before the dip")
        hil.set_pack_voltage(40.0)
        hil.run(2.0)
        _require(not hil.motor.latched, "a 2 s dip latched the 30 s cutoff")
        _require(not _neutral(hil.last()), "a 2 s dip already cut the motors")
        hil.set_pack_voltage(50.0)
        hil.run(0.5)
        hil.motor.low_s = 0.0
        hil.set_pack_voltage(40.0)
        # Sustain is voltage_shutdown_delay_s (30 s). The ramp to neutral follows.
        hil.run(float(APP_CFG.vesc.voltage_shutdown_delay_s) + 0.2)
        _require(hil.motor.latched, "30 s under 44 V did not latch")
        hil.run(float(APP_CFG.vesc.pack_low_ramp_s) + 0.3)
        for row in hil.history[-3:]:
            _require(_neutral(row), f"latched pack still driving {_bytes(row)}")
        _require(hil.ch[0] == 1800, "stick was released; the cutoff was not what stopped the robot")
    return "2 s dip ignored; 30 s under 44.0 V ramps to (126, 126)"


def person_stop_hold_route() -> str:
    with Hil() as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 40.0, arrival=1.0, speed=40)], name="person")
        for _ in range(25):
            hil.tick()
        _require(not _neutral(hil.last()), "waypoint leg never drove")
        _require(hil.last()["mode"] == "WAYPOINT_NAV", hil.last()["mode"])
        close = _person_det(0.55)
        hil.person_dets = [close]
        hil.person_triggered = True
        for _ in range(4):
            hil.tick()
        row = hil.last()
        _require(hil.person.active, "PersonStopHold did not engage")
        _require(_neutral(row), f"person hold left {_bytes(row)}")
        _require(row["route_state"] == RouteMissionState.PAUSED.value, f"route {row['route_state']}")
        _require(row["route_pause"] == "person_hold", f"pause {row['route_pause']}")

        # Walk out through seen-beyond. A lost box would latch operator-only
        # and the hold would never evidence-release.
        z = 0.6
        released = False
        for _ in range(40):
            z = min(2.6, z + 0.1)
            det = _person_det(z)
            hil.person_dets = [det]
            hil.person_triggered = z < 0.8
            hil.tick()
            if not hil.person.active:
                released = True
                break
        _require(released, f"hold did not evidence-release (operator_only={hil.person.snapshot().operator_only})")
        hil.person_dets = []
        hil.person_triggered = False
        for _ in range(4):
            hil.tick()
            row = hil.last()
            _require(not hil.person.active, "hold came back with nobody in view")
            _require(row["route_state"] == RouteMissionState.PAUSED.value, "route auto-resumed when the person left")
            _require(_neutral(row), f"auto-drove {_bytes(row)} after the person left")
        ok, why = hil.ctrl.resume_route_mission()
        _require(ok, f"RESUME refused: {why}")
        drove = False
        for _ in range(20):
            hil.tick()
            row = hil.last()
            if row["route_state"] == RouteMissionState.RUNNING.value and not _neutral(row):
                drove = True
                break
        _require(drove, "RESUME did not restart the waypoint leg")
    return "person hold pauses; no auto-resume; RESUME drives again"


def route_yard_gate_pasture() -> str:
    with Hil() as hil:
        hil.attach_gate(gate_z=GATE_Z, gate_x=GATE_X, closed=False, seed=2)
        hil._ensure_closed_rails()
        hil.arm_rc()
        hil.settle(0.7)
        hil.route([
            _drive_seg("yard", YARD_Z, arrival=YARD_ARRIVAL_M, speed=24),
            _gate_seg("red_gate", GATE_Z, GATE_X),
            _drive_seg("pasture", PASTURE_Z, arrival=1.5, speed=30),
        ], name="yard_gate_pasture")
        saw_wp = False
        saw_survey = False
        saw_aim = False
        saw_commit = False
        saw_pasture = False
        manual_while_running = False
        clear_at_complete: Optional[float] = None
        opened = False
        for _ in range(int(70.0 / DT)):
            hil.tick()
            row = hil.last()
            state = row["route_state"]
            if state == RouteMissionState.RUNNING.value and row["mode"] == "MANUAL":
                manual_while_running = True
            if state == RouteMissionState.RUNNING.value and row["mode"] == "WAYPOINT_NAV":
                if not saw_commit:
                    saw_wp = True
                elif saw_commit:
                    saw_pasture = True
            gate_state = row["gate_state"]
            if gate_state == GatePassState.SURVEY.value:
                saw_survey = True
            if gate_state == GatePassState.AIM.value:
                saw_aim = True
            if gate_state == GatePassState.COMMITTING.value:
                saw_commit = True
            if row["seen_closed"] and not opened:
                opened = True
                hil.drop_rails()
            if gate_state == GatePassState.COMPLETE.value and clear_at_complete is None:
                clear_at_complete = hil.clear_past_m()
            if saw_pasture and not _neutral(row):
                break
            if state in (RouteMissionState.ABORTED.value, RouteMissionState.PAUSED.value):
                break
        row = hil.last()
        _require(not manual_while_running, "MANUAL hop between autonomous legs")
        _require(saw_wp, "yard WAYPOINT_NAV never ran")
        _require(saw_survey, f"never surveyed (last gate {row['gate_state']} exit {row['gate_exit']})")
        _require(saw_aim, "AIM was skipped")
        _require(saw_commit, "never committed")
        _require(saw_pasture, f"pasture WAYPOINT_NAV did not start ({row['route_state']} {row['route_pause']})")
        _require(not hil.collided, "collision on the yard-gate-pasture run")
        _require(
            clear_at_complete is not None and clear_at_complete >= CLEAR_PAST_MIN_M,
            f"clear past {clear_at_complete}",
        )
    return (
        f"YARD -> SURVEY -> AIM -> COMMIT -> PASTURE, no MANUAL hop, "
        f"clear {clear_at_complete:.2f} m"
    )


def phone_estop_aborts_route() -> str:
    with Hil(phone=True) as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 30.0, arrival=1.0, speed=40)], name="estop")
        for _ in range(20):
            hil.tick()
        _require(hil.last()["mode"] == "WAYPOINT_NAV", "estop was not during the route")
        hil.phone.estop()
        cmd, _, _ = hil.tick()
        row = hil.last()
        _require((cmd.left_byte, cmd.right_byte) == (N, N), f"e-stop left {(cmd.left_byte, cmd.right_byte)}")
        _require(row["mode"] == "MANUAL", f"mode {row['mode']}")
        _require(row["route_state"] == RouteMissionState.ABORTED.value, f"route {row['route_state']}")
        _require(row["route_abort"] == "phone_estop", f"abort {row['route_abort']}")
        hil.tick()
        _require(_neutral(hil.last()), "motors moved on the tick after e-stop")
        _require(hil.last()["mode"] == "MANUAL", "autonomy restarted itself")
    return "phone E-STOP: (126, 126), MANUAL, route aborted (phone_estop)"


def gate_stick_nudge_slew() -> str:
    with Hil() as hil:
        hil.attach_gate(gate_z=2.8, gate_x=GATE_X, closed=False, seed=4)
        hil.arm_rc()
        hil.settle(0.7)
        ok, why = hil.ctrl.request_gate_pass_already_open()
        _require(ok, f"already-open refused: {why}")
        go_sent = False
        committed = False
        for _ in range(int(40.0 / DT)):
            hil.tick()
            status = hil.ctrl.get_gate_pass_status()
            if (
                not go_sent
                and status.get("state") == GatePassState.CONFIRM_OPEN.value
                and status.get("go_allowed")
            ):
                go_sent = True
                queued, qwhy = hil.ctrl.request_gate_pass_confirm_open()
                _require(queued, f"GO refused: {qwhy}")
            if hil.last()["gate_state"] == GatePassState.COMMITTING.value and hil.last()["left"] > N + 20:
                committed = True
                break
            if hil.last()["gate_state"] == GatePassState.ABORTED.value:
                break
        _require(committed, f"never reached a driving commit ({hil.last()['gate_state']} {hil.last()['gate_exit']})")
        hil.ch[0] = 1300
        hil.ch[1] = 1300
        cmd, _, telem = hil.tick()
        row = hil.last()
        _require((cmd.left_byte, cmd.right_byte) == (N, N), f"nudge tick {(cmd.left_byte, cmd.right_byte)}")
        _require(row["mode"] == "MANUAL", f"mode {row['mode']}")
        _require(row["gate_exit"] == "stick", f"exit {row['gate_exit']}")
        _require(telem.get("slew_bypassed") is False, "slew was bypassed")
        _require(hil.ctrl._slew_seen_non_neutral is True, "slew was reset instead of held for a ramp")
        cmd2, _, _ = hil.tick()
        _require(cmd2.left_byte < N, f"stick did not ramp, got {cmd2.left_byte}")
        _require(cmd2.left_byte >= N - 26, f"stick snapped to {cmd2.left_byte}")
        _require(not hil.collided, "collision before the stick handback")
    return "stick nudge: (126, 126) then a MANUAL ramp, slew kept"


def closed_pipe_rgb_veto() -> str:
    with Hil() as hil:
        hil.attach_gate(gate_z=2.8, gate_x=0.0, closed=True, seed=3)
        hil.arm_rc()
        hil.settle(0.7)
        ok, why = hil.ctrl.request_gate_pass_already_open()
        _require(ok, f"already-open refused: {why}")
        go_sent = False
        for _ in range(int(25.0 / DT)):
            hil.tick()
            row = hil.last()
            _require(_neutral(row), f"closed gate drove {_bytes(row)} in {row['gate_state']}")
            status = hil.ctrl.get_gate_pass_status()
            if (
                not go_sent
                and status.get("state") == GatePassState.CONFIRM_OPEN.value
                and status.get("go_allowed")
            ):
                go_sent = True
                hil.ctrl.request_gate_pass_confirm_open()
            if row["gate_state"] in (GatePassState.ABORTED.value, GatePassState.COMPLETE.value):
                break
        row = hil.last()
        _require(row["gate_state"] == GatePassState.ABORTED.value, f"state {row['gate_state']}")
        _require(
            row["gate_exit"] in ("rails_across_gap", "survey_not_open", "survey_inconsistent", "confirm_timeout"),
            f"exit {row['gate_exit']}",
        )
        _require(hil.depth_would_open, "depth alone never read the closed pipe as OPEN")
        _require(hil.saw_rails, "RGB rail veto did not fire")
        _require(not hil.collided, "collision on the closed gate")
        _require(row["gate_state"] != GatePassState.COMMITTING.value, "committed into a closed gate")
    return f"RGB veto abort ({row['gate_exit']}), motors stayed (126, 126)"


def open_pipe_commit() -> str:
    with Hil() as hil:
        hil.attach_gate(gate_z=2.8, gate_x=GATE_X, closed=False, seed=1)
        hil.arm_rc()
        hil.settle(0.7)
        ok, why = hil.ctrl.request_gate_pass_already_open()
        _require(ok, f"already-open refused: {why}")
        go_sent = False
        aimed = False
        surveyed = False
        for _ in range(int(55.0 / DT)):
            hil.tick()
            row = hil.last()
            if row["gate_state"] == GatePassState.SURVEY.value:
                surveyed = True
                _require(_neutral(row), f"survey drove {_bytes(row)}")
            if row["gate_state"] == GatePassState.AIM.value:
                aimed = True
            status = hil.ctrl.get_gate_pass_status()
            if (
                not go_sent
                and status.get("state") == GatePassState.CONFIRM_OPEN.value
                and status.get("go_allowed")
            ):
                go_sent = True
                queued, qwhy = hil.ctrl.request_gate_pass_confirm_open()
                _require(queued, f"GO refused: {qwhy}")
            if row["gate_state"] in (GatePassState.COMPLETE.value, GatePassState.ABORTED.value):
                break
            if hil.collided:
                break
        row = hil.last()
        past = hil.clear_past_m()
        _require(surveyed and aimed, f"path survey={surveyed} aim={aimed}")
        _require(row["gate_state"] == GatePassState.COMPLETE.value, f"{row['gate_state']} {row['gate_exit']}")
        _require(past >= CLEAR_PAST_MIN_M, f"clear past {past:.2f} m")
        _require(not hil.collided, "collision through the open gate")
    return f"Survey -> Aim -> Commit, clear {past:.2f} m, no collision"


def rtk_fix_dropout_cog() -> str:
    with Hil(aligner=True) as hil:
        hil.arm_rc()
        hil.ch[0] = 1800
        hil.ch[1] = 1800
        hil.gps_quality = 4
        locked = False
        drove = False
        for _ in range(80):
            hil.tick()
            drove = drove or (hil.last()["left"] > N + 6 and hil.last()["right"] > N + 6)
            if hil.aligner.locked and hil.aligner.lock_source == "cog":
                locked = True
                break
        _require(drove, "COG run never commanded forward on both tracks")
        _require(locked, f"COG did not lock (samples={hil.aligner.status().cog_samples})")
        hil.gps_quality = 5
        hil.run(1.0)
        _require(hil.aligner.locked, "fix quality 5 cleared a COG lock")
        _require(hil.aligner.status().cog_samples == 0, "quality 5 kept COG samples")
        hil.ch[0] = 1500
        hil.ch[1] = 1500
        hil.gps_quality = 4
        hil.settle(0.6)
        lat, lon = _ll(0.0, hil.plant.z + 12.0)
        hil.nav.set_waypoints([Waypoint(lat=lat, lon=lon, name="ahead")])
        blocked = hil.ctrl.activate_waypoint_nav()
        _require(blocked is None, f"waypoint refused after COG lock: {blocked}")
        forward = False
        for _ in range(20):
            hil.tick()
            forward = forward or not _neutral(hil.last())
            if hil.last()["mode"] != "WAYPOINT_NAV":
                break
        _require(forward, "quality 4 waypoint did not drive")
        hil.gps_quality = 5
        for _ in range(8):
            hil.tick()
        _require(_neutral(hil.last()), f"quality 5 still driving {_bytes(hil.last())}")
        hil.gps_on = False
        for _ in range(4):
            hil.tick()
            _require(_neutral(hil.last()), f"GPS dropout drove {_bytes(hil.last())}")
        _require(hil.aligner.locked, "dropout cleared the COG lock")
    return "COG lock on fix 4; quality 5 and dropout hold (126, 126); lock stays"


def _running_manual_hops(hil: Hil) -> int:
    return sum(
        1 for row in hil.history
        if row["route_state"] == RouteMissionState.RUNNING.value and row["mode"] == "MANUAL"
    )


def garage_to_barn_eight_legs() -> str:
    """All eight Garage -> Barn legs through Controller.process(). No MANUAL hop."""
    with Hil(aligner=True) as hil:
        hil.attach_gate(gate_z=7.4, gate_x=GATE_X, closed=False, seed=2)
        hil._ensure_closed_rails()
        hil.arm_rc()
        hil.settle(0.7)
        hil.route(
            _garage_to_barn_segments(),
            name="garage_to_barn",
            charger_lead_unplugged_confirmed=True,
        )
        wire_go = False
        wire_world = False
        moved = False
        lock_displacement = False
        for _ in range(int(160.0 / DT)):
            hil.tick()
            row = hil.last()
            moved = moved or (row["left"] > N + DEADBAND and row["right"] > N + DEADBAND)
            if row["displacement_lock_enabled"] is True:
                lock_displacement = True
            if row["segment"] == "red_gate" and row["seen_closed"]:
                hil.drop_rails()
            if row["segment"] == "wire_gate" and row["awaiting"] and not wire_world:
                # The working red-gate survey sat about 3.2 m short of the pipe.
                ahead = 3.2
                hdg = hil.plant.heading
                z = hil.plant.z + ahead * math.cos(hdg)
                x = hil.plant.x + ahead * math.sin(hdg)
                hil.attach_gate(gate_z=z, gate_x=x, closed=False, seed=5)
                hil._ensure_closed_rails()
                hil.saw_rails = False
                wire_world = True
            if wire_world and row["segment"] == "wire_gate" and row["seen_closed"]:
                hil.drop_rails()
            if row["segment"] == "wire_gate" and row["awaiting"] and not wire_go:
                ok, why = hil.ctrl.operator_go_route_mission()
                _require(ok, f"operator go refused: {why}")
                wire_go = True
            if row["route_state"] in (
                RouteMissionState.COMPLETE.value,
                RouteMissionState.ABORTED.value,
                RouteMissionState.PAUSED.value,
            ):
                break
        row = hil.last()
        _require(moved, "eight-leg route never put a forward byte on both tracks")
        _require(not lock_displacement, "LOCK_RUN enabled the displacement lock")
        _require(_running_manual_hops(hil) == 0, "MANUAL hop between autonomous legs")
        _require(
            row["route_state"] == RouteMissionState.COMPLETE.value,
            f"route {row['route_state']} pause={row['route_pause']} abort={row['route_abort']} "
            f"segment={row['segment']} mode={row['mode']} bridge={row['bridge_verdict']}",
        )
        _require(
            row["completed"] == [
                "garage", "outdoor", "yard", "red_gate", "pasture", "bridge", "wire_gate", "barn",
            ],
            f"completed {row['completed']}",
        )
        _require(row["mode"] == "MANUAL", f"finished in {row['mode']}")
    return "Garage -> Barn, 8 legs, forward bytes, 0 MANUAL hops"


def charger_lead_unconfirmed_refuses_exit() -> str:
    with Hil() as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.route(
            [_indoor_seg("garage", "EXIT_INDOOR", 1.0)],
            name="charger_lead",
            charger_lead_unplugged_confirmed=False,
        )
        cmd, _, _telem = hil.tick()
        row = hil.last()
        _require((cmd.left_byte, cmd.right_byte) == (N, N), f"unconfirmed lead drove {(cmd.left_byte, cmd.right_byte)}")
        _require(row["route_state"] == RouteMissionState.PAUSED.value, f"route {row['route_state']}")
        _require(
            row["route_pause"] == "start_refused:charger_lead_unplugged_not_confirmed",
            f"pause {row['route_pause']}",
        )
        _require(hil.ctrl._local_path is None, "EXIT_INDOOR started without the charger confirmation")
        for _ in range(3):
            hil.tick()
            _require(_neutral(hil.last()), f"later tick drove {_bytes(hil.last())}")
            _require(hil.last()["route_state"] == RouteMissionState.PAUSED.value, "route left PAUSED")
    return "unconfirmed charger lead: EXIT_INDOOR refused, motors (126, 126)"


def bridge_stop_hole_cuts_motors() -> str:
    with Hil(aligner=True) as hil:
        hil.arm_rc()
        hil.settle(0.6)
        hil.force_bridge_depth = True
        hil.route([_bridge_seg("deck", 4.0)], name="deck", charger_lead_unplugged_confirmed=True)
        drove = False
        for _ in range(40):
            hil.tick()
            row = hil.last()
            if row["mode"] == "BRIDGE_CROSS" and row["left"] > N + DEADBAND and row["right"] > N + DEADBAND:
                drove = True
                break
            if row["route_state"] in (RouteMissionState.PAUSED.value, RouteMissionState.ABORTED.value):
                break
        _require(drove, f"bridge never drove ({hil.last()['route_state']} {hil.last()['route_pause']} {hil.last()['bridge_verdict']})")
        hil.bridge_hole = True
        hil._deck_cache.pop("hole", None)
        cmd, _, _telem = hil.tick()
        row = hil.last()
        _require((cmd.left_byte, cmd.right_byte) == (N, N), f"STOP_HOLE left {(cmd.left_byte, cmd.right_byte)}")
        _require(row["route_state"] == RouteMissionState.PAUSED.value, f"route {row['route_state']}")
        _require(row["route_pause"] == "STOP_HOLE", f"pause {row['route_pause']} verdict {row['bridge_verdict']}")
        _require(_neutral(row), "history byte was not neutral")
    return "STOP_HOLE: motors (126, 126) and the bridge leg paused"


def waypoint_yard_detour_wheelbarrow() -> str:
    """A wheelbarrow on the line: the leg goes round it and finishes."""
    with Hil() as hil:
        hil.yard = [YardBox(x=0.0, z=7.0, w=0.70, d=1.40, h=0.80)]
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 16.0, arrival=1.0, speed=40)], name="detour")
        states: set = set()
        peak_x = 0.0
        detour_bytes = []
        for _ in range(900):
            hil.tick()
            row = hil.last()
            states.add(row["detour_state"])
            peak_x = max(peak_x, abs(row["x"]))
            if row["detour_state"] in ("DETOUR_LEFT", "DETOUR_RIGHT"):
                detour_bytes.append(0.5 * (row["left"] + row["right"]) - N)
            if row["route_state"] == RouteMissionState.COMPLETE.value:
                break
        row = hil.last()
        _require(not hil.collided, f"hit the wheelbarrow (gap {hil.yard_min_gap_m:.2f} m)")
        _require(
            states & {"DETOUR_LEFT", "DETOUR_RIGHT"},
            f"never detoured: {sorted(s for s in states if s)}",
        )
        _require("STOP_BLOCKED" not in states, "stopped instead of detouring")
        _require(hil.yard_min_gap_m >= 0.15, f"passed {hil.yard_min_gap_m:.2f} m from the box")
        _require(peak_x <= 1.6, f"left the 1.5 m corridor: {peak_x:.2f} m")
        _require(detour_bytes and max(detour_bytes) <= 40, f"detour ran above creep: {max(detour_bytes or [0])}")
        _require(
            row["route_state"] == RouteMissionState.COMPLETE.value,
            f"route {row['route_state']} pause={row['route_pause']} at z={row['z']:.1f}",
        )
        _require(abs(row["x"]) <= 0.6, f"finished {row['x']:.2f} m off the line")
    return (
        f"detoured {peak_x:.2f} m, gap {hil.yard_min_gap_m:.2f} m, "
        f"finished x={row['x']:+.2f} m"
    )


def waypoint_blocked_person_no_detour() -> str:
    """A person on the line: neutral, no weave, route pauses on the timeout."""
    with Hil() as hil:
        hil.yard = [YardBox(x=0.0, z=9.0, w=0.5, d=0.4, h=1.7, living=True)]
        hil.arm_rc()
        hil.settle(0.6)
        hil.route([_drive_seg("yard", 16.0, arrival=1.0, speed=40)], name="person_line")
        drove = False
        stopped_at = None
        states: set = set()
        for _ in range(300):
            hil.tick()
            row = hil.last()
            states.add(row["detour_state"])
            if not _neutral(row):
                drove = True
                _require(stopped_at is None, f"moved again after STOP_BLOCKED: {_bytes(row)}")
            if row["detour_state"] == "STOP_BLOCKED" and stopped_at is None:
                stopped_at = row["z"]
                _require(
                    str(row["detour_reason"]).startswith("living"),
                    f"stop reason {row['detour_reason']}",
                )
            if stopped_at is not None:
                _require(_neutral(row) or row["route_state"] != RouteMissionState.RUNNING.value,
                         f"STOP_BLOCKED left {_bytes(row)}")
            if row["route_state"] == RouteMissionState.PAUSED.value:
                break
        row = hil.last()
        _require(drove, "leg never drove before the person came into view")
        _require(stopped_at is not None, "never reported STOP_BLOCKED")
        _require(not states & {"DETOUR_LEFT", "DETOUR_RIGHT", "RETURNING"}, f"weaved: {states}")
        _require(abs(row["x"]) <= 0.05, f"drifted sideways {row['x']:.2f} m")
        gap = 9.0 - 0.2 - row["z"]
        _require(gap >= 2.5, f"stopped {gap:.2f} m from the person")
        _require(row["route_state"] == RouteMissionState.PAUSED.value, f"route {row['route_state']}")
        _require(row["route_pause"] == "waypoint_timeout:blocked", f"pause {row['route_pause']}")
        _require(_neutral(row), f"paused route left {_bytes(row)}")
    return f"STOP_BLOCKED {gap:.1f} m short, no weave, paused on blocked timeout"


SCENARIOS = {
    "wifi_lossy_pixel": wifi_lossy_pixel,
    "charger_plug_pauses_route": charger_plug_pauses_route,
    "rc_link_stale_aborts_route": rc_link_stale_aborts_route,
    "pack_low_voltage_cutoff": pack_low_voltage_cutoff,
    "person_stop_hold_route": person_stop_hold_route,
    "route_yard_gate_pasture": route_yard_gate_pasture,
    "phone_estop_aborts_route": phone_estop_aborts_route,
    "gate_stick_nudge_slew": gate_stick_nudge_slew,
    "closed_pipe_rgb_veto": closed_pipe_rgb_veto,
    "open_pipe_commit": open_pipe_commit,
    "rtk_fix_dropout_cog": rtk_fix_dropout_cog,
    "garage_to_barn_eight_legs": garage_to_barn_eight_legs,
    "charger_lead_unconfirmed_refuses_exit": charger_lead_unconfirmed_refuses_exit,
    "bridge_stop_hole_cuts_motors": bridge_stop_hole_cuts_motors,
    "waypoint_yard_detour_wheelbarrow": waypoint_yard_detour_wheelbarrow,
    "waypoint_blocked_person_no_detour": waypoint_blocked_person_no_detour,
}


def default_scenarios() -> list[str]:
    return list(SCENARIOS)


@dataclass
class HilResult:
    name: str
    passed: bool
    detail: str


def run_scenario(name: str) -> HilResult:
    fn = SCENARIOS.get(name)
    if fn is None:
        return HilResult(name, False, "unknown scenario")
    try:
        detail = fn()
    except AssertionError as exc:
        return HilResult(name, False, str(exc) or "failed")
    except Exception as exc:  # a bug in the harness is a failed scenario
        return HilResult(name, False, f"{type(exc).__name__}: {exc}")
    return HilResult(name, True, detail)


def run_suite(names: Optional[Sequence[str]] = None) -> list[HilResult]:
    _quiet_logs()
    results = []
    for name in list(names or default_scenarios()):
        result = run_scenario(name)
        results.append(result)
        _print_row(result)
    return results


def _print_row(result: HilResult) -> None:
    flag = "PASS" if result.passed else "FAIL"
    print(f"{flag:<6} {result.name:<28} {result.detail}", flush=True)


def _print_table(results: Sequence[HilResult]) -> int:
    fails = [r for r in results if not r.passed]
    print(f"\n{len(results) - len(fails)}/{len(results)} passed", flush=True)
    return 0 if not fails else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="WALL-E Controller.process() HIL simulator")
    parser.add_argument("--suite", action="store_true", help="run every HIL scenario")
    parser.add_argument("--scenario", default="", help="run one scenario by name")
    parser.add_argument("--list", action="store_true", help="print scenario names")
    args = parser.parse_args(argv)
    if args.list:
        for name in default_scenarios():
            print(name)
        return 0
    if args.scenario:
        results = run_suite([args.scenario])
        return _print_table(results)
    if args.suite or not args.scenario:
        results = run_suite()
        return _print_table(results)
    return 0


if __name__ == "__main__":
    sys.exit(main())
