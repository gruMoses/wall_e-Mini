from dataclasses import dataclass, replace as dataclass_replace
from typing import Any, Protocol, Tuple, List, Optional
import logging
import math
import time
import threading
import sys
from pathlib import Path

_logger = logging.getLogger(__name__)

# Add parent directory to path for config import
sys.path.append(str(Path(__file__).resolve().parents[2]))

from pi_app.control.mapping import (
    map_pulse_to_byte, map_pulse_to_byte_saturated, shape_stick_pair,
    CENTER_OUTPUT_VALUE, CENTER_PULSE_WIDTH_US, MAX_OUTPUT, MIN_OUTPUT,
)
from pi_app.control.safety import (
    update_safety, force_disarm, SafetyState, SafetyParams, SafetyEvent,
)
from pi_app.control.rc_signal import (
    RC_NEUTRAL_US, RcNoSignalMonitor, rc_signal_ok,
)
from pi_app.control.state import DriveCommand, AutonomyCommand
from pi_app.control.imu_steering import ImuSteeringCompensator
from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
from pi_app.control.netting_mute import NettingMute
from pi_app.control.blind_depth_floor import (
    BlindDepthFloor,
    CorridorQuality,
)
from pi_app.control.follow_me import FollowMeController, PersonDetection
from pi_app.control.camera_start_hold import CameraStartHold
from pi_app.control.gesture_control import (
    GestureStateMachine, GestureEvent, HandData,
    hand_poll_wanted as _hand_poll_wanted,
)
from pi_app.control.arms_up import ArmsUpDetector, PoseSample
from pi_app.control.waypoint_nav import Waypoint, WaypointNavController, NavState, mix_to_bytes
from pi_app.control.route_mission import (
    ACTION_HOLD_AUTONOMOUS,
    ACTION_SEND_GATE_GO,
    ACTION_START_BRIDGE_CROSS,
    ACTION_START_GATE_ALREADY_OPEN,
    ACTION_START_GATE_WATCH,
    ACTION_START_LOCAL_PATH,
    ACTION_START_LOCK_RUN,
    ACTION_START_WAYPOINT_NAV,
    ACTION_STOP_TO_MANUAL,
    RouteMission,
    RouteMissionInput,
    RouteMissionRequest,
    RouteMissionState,
)
from pi_app.control.route_schema import (
    BRIDGE_CROSS,
    ENTER_INDOOR,
    EXIT_INDOOR,
    LOCK_RUN,
    RouteSchemaError,
    load_route_v2,
    parse_route_v2,
)
from pi_app.control.local_path import (
    LegRequest,
    LocalPathController,
    LocalPathInput,
    LocalPathPlan,
    LockRunController,
    LockRunInput,
)
from pi_app.control.bridge_support import (
    OAK_D_LITE_INTRINSICS,
    BridgeSupportAnalyzer,
)
from pi_app.control.local_detour import (
    CAMERA_TO_REAR_M,
    DetourVerdict,
    LocalDetourConfig,
    LocalDetourPlanner,
)
from pi_app.control.gate_pass import (
    GatePassController, GatePassInput, GatePassOutput, GatePassRequest,
    GatePassState, StopTierDet, describe_refusal, gate_pass_config_from,
)
from pi_app.control.gps_heading_align import GpsHeadingAligner
from pi_app.control.rpm_plausibility import (
    RpmPlausibilityConfig,
    RpmPlausibilityGate,
    erpm_to_wheel_mps,
)
from pi_app.control.torque_guard import TorqueGuard
from pi_app.hardware.rtk_gps import GpsReading
from config import config

# Route-managed WAYPOINT_NAV only. Standalone WAYPOINT_NAV keeps the config
# default of 0.0 (wait forever). A route must not inherit that: a lost RTK
# fix or a blocked corridor pauses the mission instead of driving on.
ROUTE_LEG_RTK_LOST_TIMEOUT_S = 10.0
ROUTE_LEG_BLOCKED_TIMEOUT_S = 15.0
# Indoor, lock-run and bridge legs. Same strings RouteMission treats as
# autonomous, so a segment boundary never has to pass through MANUAL.
_ROUTE_LEG_MODES = (EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN, BRIDGE_CROSS)
# Every route action that begins a leg (a START or RESUME of the mission).
_ROUTE_START_ACTIONS = frozenset({
    ACTION_START_WAYPOINT_NAV,
    ACTION_START_GATE_WATCH,
    ACTION_START_GATE_ALREADY_OPEN,
    ACTION_START_LOCAL_PATH,
    ACTION_START_LOCK_RUN,
    ACTION_START_BRIDGE_CROSS,
})
# FOLLOW_ME must not take these. GATE_PASS is refused on its own path
# (a standalone pass ends). A running route is refused as well, including
# while the mode is still WAYPOINT_NAV.
_FOLLOW_ME_BLOCKED_LEG_MODES = frozenset({
    "LOCAL_PATH",
    EXIT_INDOOR,
    ENTER_INDOOR,
    LOCK_RUN,
    BRIDGE_CROSS,
})
# Straight creep on the deck. No yaw: an in-place pivot is not available.
_BRIDGE_CREEP_MPS = 0.30
_BRIDGE_ARRIVE_M = 0.05
# Live yard detour (WAYPOINT_NAV on a DRIVE_RTK leg only). The planner's grid
# reaches behind the camera to the rear bumper (one cell of rounding), so the
# chassis aft of the lens stays in the rolling map while it passes the
# obstacle. Not further: a blocker already behind the bumper failed the pass
# clearance and stopped the return to the line (sim, 2026-12-14).
DETOUR_GRID_Z_MIN_M = -(CAMERA_TO_REAR_M + 0.02)
# A grid older than this never starts or steers a detour.
DETOUR_BEV_MAX_AGE_S = 0.5
DETOUR_CREEP_MPS = 0.25
DETOUR_LOOKAHEAD_M = 1.0
DETOUR_MAX_HEADING_DEG = 35.0
# Back on the centerline: the detour ends and the leg steers to the waypoint.
DETOUR_HOME_CROSS_M = 0.10
# Segment types that never detour. They also never run WAYPOINT_NAV; this is
# the second lock.
_DETOUR_FORBIDDEN_SEGMENTS = frozenset({
    BRIDGE_CROSS, "GATE_PASS", EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN,
})


def _wrap180(deg: float) -> float:
    return (float(deg) + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class _DetourStep:
    """One tick of the detour layer. ``target_deg`` is true-frame, or None."""

    stop: bool = False
    target_deg: Optional[float] = None
    creep: bool = False


def _route_leg_timeout(configured, fallback: float) -> float:
    """A route leg timeout. Non-positive or non-finite uses ``fallback``."""
    try:
        value = float(configured)
    except (TypeError, ValueError):
        return fallback
    if not math.isfinite(value) or value <= 0.0:
        return fallback
    return value

RC_STALE_TIMEOUT_S = 1.0
# Longest tick the hard-stop turn ramp honours (two 30 Hz frames). One late
# tick (0.5 s at 250 bytes/s) must not put the full pivot on in one step
# while the person is still inside the stop (Grok review of 94efade).
HARD_STOP_SLEW_MAX_DT_S = 2.0 / 30.0
# Longest tick the normal slew honours for a step away from neutral (three
# 30 Hz frames; ticks up to about 40 ms are routine and untouched). A late
# tick must not pass a held stick in one step: the first tick after the
# camera start froze the loop for 0.79 s allowed 197 bytes at 250 bytes/s
# (stand test 2026-12-17). Steps toward neutral keep the real time step, so
# a stop is never delayed by a late tick.
SLEW_ACCEL_MAX_DT_S = 0.1


def _vision_fail_closed() -> dict:
    """Freshness dict used when the getter fails. Stale, age unknown, and
    no detection packet known for the current session."""
    return {
        "age_s": float("inf"),
        "stale": True,
        "seq": None,
        "seq_stuck_packets": 0,
        "session_seen": False,
    }


def _rc_age_and_staleness(stamp_mono_s: float, mono_now: float) -> tuple[float, bool]:
    """Return (age_s, stale) for an RC frame stamp on the monotonic clock.

    A stamp of exactly 0.0 is "no frame yet": age 0, not stale (unchanged
    contract). Otherwise a negative or non-finite age is stale, as is an
    age above RC_STALE_TIMEOUT_S.
    """
    if stamp_mono_s == 0.0:
        return 0.0, False
    try:
        age = float(mono_now) - float(stamp_mono_s)
    except (TypeError, ValueError):
        return float("nan"), True
    if not math.isfinite(age) or age < 0.0:
        return age, True
    return age, age > RC_STALE_TIMEOUT_S


@dataclass(frozen=True)
class RCInputs:
    # Each channel is a pulse width in us, or RC_NO_SIGNAL_US (0) when the
    # Arduino reports no valid pulse (pi_app/control/rc_signal.py). Every
    # threshold test goes through the rc_signal helpers: no signal is never
    # high, low or mid-band, and process() makes a dead track neutral.
    ch1_us: int
    ch2_us: int
    ch3_us: int
    ch4_us: int
    ch5_us: int
    # time.monotonic() when the reader got this frame; 0.0 = no frame yet.
    # The RC-stale watchdog in process() compares it with time.monotonic(),
    # never with the wall clock (the Pi's clock steps at boot).
    last_update_mono_s: float
    # CH6 (A0, not used yet). None: the firmware sends 5 fields.
    ch6_us: Optional[int] = None


class MotorDriver(Protocol):
    def set_tracks(self, left_byte: int, right_byte: int) -> None: ...
    def stop(self) -> None: ...
    def get_telemetry(self): ...  # Returns VescTelemetry | None


class ArmRelay(Protocol):
    def set_armed(self, armed: bool) -> None: ...


class ShutdownScheduler(Protocol):
    def schedule_shutdown(self, delay_seconds: float) -> None: ...


class NoopMotorDriver:
    def set_tracks(self, left_byte: int, right_byte: int) -> None:
        pass

    def stop(self) -> None:
        pass

    def get_telemetry(self):
        return None


class NoopArmRelay:
    def set_armed(self, armed: bool) -> None:
        pass


class ThreadedShutdownScheduler:
    def __init__(self, command: str = "sudo shutdown -h now") -> None:
        self._command = command
        self._scheduled = False

    def schedule_shutdown(self, delay_seconds: float) -> None:
        if self._scheduled:
            return
        self._scheduled = True

        def _task():
            time.sleep(delay_seconds)
            try:
                import subprocess
                subprocess.Popen(self._command.split())
            except Exception:
                pass

        t = threading.Thread(target=_task, name="SystemShutdown", daemon=False)
        t.start()


class Controller:
    NEUTRAL = CENTER_OUTPUT_VALUE

    def __init__(
        self,
        motor_driver: MotorDriver | None = None,
        arm_relay: ArmRelay | None = None,
        shutdown_scheduler: ShutdownScheduler | None = None,
        safety_params: SafetyParams | None = None,
        imu_compensator: Optional[ImuSteeringCompensator] = None,
        obstacle_avoidance: Optional[ObstacleAvoidanceController] = None,
        follow_me: Optional[FollowMeController] = None,
        waypoint_nav: Optional[WaypointNavController] = None,
        gesture_controller: Optional[GestureStateMachine] = None,
        gps_heading_aligner: Optional[GpsHeadingAligner] = None,
        startup_interlock: bool = False,
        netting_mute: Optional[NettingMute] = None,
    ) -> None:
        self._motor = motor_driver or NoopMotorDriver()
        self._relay = arm_relay or NoopArmRelay()
        self._shutdown = shutdown_scheduler or ThreadedShutdownScheduler()
        # startup_interlock: start with the re-arm latch set, so the robot
        # arms only after the arm switch has been seen OFF (main.py enables
        # it from SafetyConfig.require_switch_off_at_startup).
        self._safety_state = SafetyState(
            is_armed=False,
            rearm_requires_switch_cycle=bool(startup_interlock),
        )
        if startup_interlock:
            _logger.warning(
                "Arm interlock: the arm switch must be seen OFF before the robot can arm"
            )
        self._safety_params = safety_params or SafetyParams()
        # Journal + JSON events when a channel loses or regains its signal.
        self._rc_no_signal_monitor = RcNoSignalMonitor()
        # True while CH1 or CH2 has no signal and both tracks read neutral.
        self._rc_tracks_forced_neutral = False
        # Last raw RC pulses (ch1..ch5, us) seen by process(); read-only tap
        # for the gate drive recorder. One tuple assignment, no lock needed.
        self._last_rc_us: Optional[tuple] = None
        # Was a fresh phone override present last tick (_ramp_after_phone_override_ends).
        self._bt_override_was_present = False
        # FOLLOW_ME was on at the last check (_track_follow_me_exit).
        self._follow_me_was_on = False
        # Monotonic start of the current armed-idle stretch. None when this
        # tick is not idle. Compared against process()'s mono_now — do not
        # call time.monotonic() for it (controller tests pin that count).
        self._armed_idle_since: Optional[float] = None
        
        # IMU steering compensation
        self._imu_compensator = imu_compensator
        # Use a monotonic clock so IMU update intervals are not affected
        # by system clock adjustments.
        self._last_imu_update = time.monotonic()
        if config.imu_steering.enabled:
            rate_hz = float(getattr(config.imu_steering, "update_rate_hz", 0))
            if rate_hz <= 0:
                raise ValueError("config.imu_steering.update_rate_hz must be positive")
            oak_poll_hz = float(getattr(config.imu_steering, "oak_imu_poll_hz", rate_hz))
            if oak_poll_hz > 0:
                # Keep controller update cadence aligned to available OAK IMU ingestion cadence.
                rate_hz = min(rate_hz, oak_poll_hz)
            self._imu_update_interval = 1.0 / rate_hz
        else:
            self._imu_update_interval = 1.0
        # Track when we begin moving straight to (re)lock heading
        self._was_moving_straight = False
        self._straight_latched = False
        self._imu_frame_check_ts: float = 0.0
        self._imu_frame_marker: Optional[tuple[int, int]] = None
        # WAYPOINT_NAV ALIGN timeout: monotonic start of the current ALIGN
        # episode and the waypoint index it belongs to (None outside ALIGN).
        # Compared against process()'s mono_now, so no time.monotonic() here.
        self._wp_align_since: Optional[float] = None
        self._wp_align_index: Optional[int] = None
        self._straight_disengage_deadline = 0.0

        # Obstacle avoidance, Follow Me, Waypoint Nav, and Gesture control
        self._obstacle_avoidance = obstacle_avoidance
        self._follow_me = follow_me
        self._waypoint_nav = waypoint_nav
        self._gesture = gesture_controller
        # GPS→IMU heading alignment locks only from an explicit forward
        # manual run, then the offset is kept for the life of the process,
        # including disarm. A service restart or an IMU frame break clears it.
        self._gps_heading_aligner = gps_heading_aligner
        # "MANUAL", "FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS", or a route leg
        # (EXIT_INDOOR, ENTER_INDOOR, LOCK_RUN, BRIDGE_CROSS). Every check
        # of the autonomous set goes through _is_autonomous_mode()
        # (test_gate_pass_controller pins the original three).
        self._mode = "MANUAL"
        self._obstacle_distance_m: float | None = None
        self._obstacle_age_s: float | None = None
        # Netting mute (2026-10-08, pi_app/control/netting_mute.py): the
        # operator's explicit MANUAL-only corridor mute for mesh netting
        # loaded over the lens. Fed by set_obstacle_data(near_field_present)
        # and set_detection_present(); ticked in process() every tick.
        _oa_cfg = getattr(config, "obstacle_avoidance", None)
        self._netting_mute = netting_mute or NettingMute(
            enabled=bool(getattr(_oa_cfg, "netting_mute_enabled", True)),
            timeout_s=float(getattr(_oa_cfg, "netting_mute_timeout_s", 900.0)),
            absent_release_s=float(getattr(_oa_cfg, "netting_mute_absent_release_s", 0.5)),
            max_distance_m=float(getattr(_oa_cfg, "netting_mute_max_distance_m", 0.55)),
            min_near_share=float(getattr(_oa_cfg, "netting_mute_min_near_share", 0.85)),
            hold_near_share=float(getattr(_oa_cfg, "netting_mute_hold_near_share", 0.70)),
            full_cover_share=float(getattr(_oa_cfg, "netting_mute_full_cover_share", 0.85)),
            full_cover_hold_share=float(getattr(_oa_cfg, "netting_mute_full_cover_hold_share", 0.70)),
            band_watch_m=float(getattr(_oa_cfg, "netting_mute_band_watch_m", 0.90)),
            band_entry_jump_m=float(getattr(_oa_cfg, "netting_mute_band_entry_jump_m", 0.25)),
            band_entry_confirm_s=float(getattr(_oa_cfg, "netting_mute_band_entry_confirm_s", 0.15)),
            band_watch_memory_s=float(getattr(_oa_cfg, "netting_mute_band_watch_memory_s", 1.0)),
        )
        self._netting_partial_cap = float(getattr(_oa_cfg, "netting_mute_partial_cap", 0.60))
        # Blind-depth floor (2026-12-17, pi_app/control/blind_depth_floor.py):
        # the autonomous modes crawl (Kevin, 2026-12-17) when the corridor has
        # rejected its reading (too little valid depth, published as clear)
        # for engage_s. Ticked in every mode; applied in the autonomous modes
        # only. MANUAL unchanged.
        self._blind_depth = BlindDepthFloor(
            enabled=bool(getattr(_oa_cfg, "blind_depth_floor_enabled", False)),
            engage_s=float(getattr(_oa_cfg, "blind_depth_engage_s", 0.5)),
            drain_rate=float(getattr(_oa_cfg, "blind_depth_drain_rate", 1.0)),
            release_valid_pct=float(getattr(_oa_cfg, "blind_depth_release_valid_pct", 10.0)),
            occupied_min_valid_pct=float(getattr(_oa_cfg, "min_valid_pct", 8.0)),
            stale_s=float(getattr(_oa_cfg, "stale_timeout_s", 0.5)),
        )
        # Forward cap in bytes above neutral; never negative (a cap of 0 is
        # a stop, never a reverse).
        self._blind_depth_crawl_byte = max(0, int(getattr(_oa_cfg, "blind_depth_crawl_byte", 0)))
        self._blind_depth_log_interval_s = float(
            getattr(_oa_cfg, "blind_depth_log_min_interval_s", 2.0))
        # None = no quality source (no OAK reader, unit tests): rule inactive.
        self._corridor_quality: Optional[CorridorQuality] = None
        self._blind_depth_applied = False
        self._blind_depth_last_log: Optional[float] = None
        self._blind_depth_log_skipped = 0
        self._blind_depth_status: dict = {"enabled": self._blind_depth.enabled, "engaged": False,
                                          "applied": False}
        self._obstacle_near_share: float | None = None
        self._obstacle_beyond_band_m: float | None = None
        self._detection_present = False
        self._gps_reading: GpsReading | None = None
        self._person_detections: list[PersonDetection] = []
        # Detection-stream freshness gate. None = inactive (unit tests, no
        # OAK): follow-me behaves exactly as before. process() samples the
        # getter once per tick. 2026-09-25: a stalled CAM_A kept serving one
        # frozen person and follow-me drove on it.
        self._vision_freshness_getter = None
        self._vision_tick_sampled = False
        self._vision_fresh_cache: dict | None = None
        self._vision_getter_fail_logged = False
        self._vision_stale_episode_logged = False
        # Operator e-stop latch of the /drive phone session (2026-11-28).
        # None = no phone session (unit tests, web viewer off): no gate.
        # While it reads True, FOLLOW_ME / WAYPOINT_NAV are refused and left
        # on every tick; a getter that raises reads as latched (fail closed).
        self._operator_estop_getter = None
        self._operator_estop_fail_logged = False
        # Last refused RC FOLLOW_ME start (2026-11-28): (reason, monotonic
        # time). A refusal needs ch4 low and a new edge, and nothing told the
        # operator: at a gate Kevin held ch4 up for 3 min with the start
        # refused (nobody in view at the flip). Journal line + phone panel.
        self._follow_me_refusal: Optional[tuple] = None
        # Reason of the live-detections floor on the last obstacle tick
        # (_detections_floor_reason), for one journal line per change.
        self._det_floor_reason: Optional[str] = None
        self._hand_data: HandData | None = None
        self._pose_sample: PoseSample | None = None
        self._pose_status: dict = {}
        self._arms_up = ArmsUpDetector(getattr(config, "arms_up", None))
        # Bench-test reverse twitch. Times are compared against process()'s
        # mono_now — do not call time.monotonic() here (controller tests
        # pin the init call count). The web thread mutates the latch through
        # request_twitch_test(); process() mutates it under the same lock.
        self._twitch_lock = threading.Lock()
        self._twitch_test_latched: bool = False
        self._twitch_budget_left: int = 0
        self._twitch_expires_at: float = 0.0
        self._twitch_until: float = 0.0
        self._twitch_cooldown_until: float = 0.0
        self._twitch_count: int = 0
        self._twitch_blocked_reason: Optional[str] = None
        self._twitch_cancel_reason: Optional[str] = None
        self._twitch_cleared_reason: Optional[str] = None
        self._twitch_active: bool = False
        self._twitch_edge_pending: bool = False
        # Set by an accepted enable; the control thread resets the detector.
        self._twitch_detector_reset_pending: bool = False
        # Pulse cancelled on the way into calibration: the next calibration
        # process() tick owes one neutral write, then stops fighting the wizard.
        self._twitch_calib_neutral_pending: bool = False
        self._twitch_reverse_n: int = 22
        self._twitch_still_since: Optional[float] = None
        self._twitch_clamp_warned: bool = False

        # Charger inhibit: set True when BMS reports charging; blocks motor output.
        # Fail-open by design — cleared externally if BMS becomes unreachable.
        self._charger_inhibit: bool = False

        # Calibration mode: when True, process() outputs neutral and skips logic
        self._calibration_mode = False

        # Final-stage slew limiter state.
        self._slew_last_left = CENTER_OUTPUT_VALUE
        self._slew_last_right = CENTER_OUTPUT_VALUE
        # Previous FOLLOW_ME tick's post-slew common-mode forward byte, so the
        # velocity PID can target what actually reached the motors. None when
        # the previous process() tick was not FOLLOW_ME.
        self._last_follow_me_emitted_forward_byte: Optional[float] = None
        self._slew_last_update = time.monotonic()
        self._slew_initialized = False
        self._slew_seen_non_neutral = False

        # VESC telemetry state — polled every 50 ms in process().
        self._telem_last_poll: float = 0.0
        self._telem_last_valid: float = 0.0
        self._telem_stale_warned: bool = False
        # RPM plausibility gate: "commanded to move, eRPM says 0" for a sustained
        # window → RPM/speed nulled (open-loop) until real RPM returns. Guards the
        # velocity PID and slip detector against dead readback (2026-06-11 lunge).
        _vcfg = getattr(config, "vesc", None)
        self._rpm_gate: Optional[RpmPlausibilityGate] = None
        if bool(getattr(_vcfg, "rpm_plausibility_enabled", True)):
            self._rpm_gate = RpmPlausibilityGate(RpmPlausibilityConfig(
                enabled=True,
                min_cmd_bytes=int(getattr(_vcfg, "rpm_plausibility_min_cmd_bytes", 12)),
                min_erpm=int(getattr(_vcfg, "rpm_plausibility_min_erpm", 150)),
                window_s=float(getattr(_vcfg, "rpm_plausibility_window_s", 0.5)),
                hold_s=float(getattr(_vcfg, "rpm_plausibility_hold_s", 2.0)),
            ))
        self._rpm_gate_warned: bool = False
        self._vesc_rpm_plausible: bool = True
        self._actual_left_rpm: Optional[int] = None
        self._actual_right_rpm: Optional[int] = None
        self._actual_speed_mps: Optional[float] = None
        self._actual_left_current_a: Optional[float] = None
        self._actual_right_current_a: Optional[float] = None
        self._actual_left_temp_c: Optional[float] = None
        self._actual_right_temp_c: Optional[float] = None
        self._actual_left_motor_temp_c: Optional[float] = None
        self._actual_right_motor_temp_c: Optional[float] = None
        self._actual_left_duty: Optional[float] = None
        self._actual_right_duty: Optional[float] = None
        # Bus input voltage (V) and input current (A, negative = regen) per VESC.
        self._actual_left_bus_v: Optional[float] = None
        self._actual_right_bus_v: Optional[float] = None
        self._actual_left_bus_a: Optional[float] = None
        self._actual_right_bus_a: Optional[float] = None
        self._vesc_rx_frame_count: int = 0
        self._vesc_rx_parse_error_count: int = 0
        self._vesc_rx_recv_error_count: int = 0
        self._vesc_rx_reopen_count: int = 0
        self._vesc_rx_last_frame_age_s: Optional[float] = None
        # VESC low-voltage watchdog latch (early-warning + motor-cutoff). Mirrors
        # the charger_inhibit plumbing so the run log / SSE / dashboard can see it.
        self._vesc_pack_low_latched: bool = False
        # VescCanDriver.get_pack_guard_status() snapshot (reason, trusted
        # voltage, limp, BMS cell state) so a field stop explains itself in the
        # run log. None when the driver has no pack guard.
        self._vesc_pack_guard: Optional[dict] = None
        # This tick's pack limit applies at once (autonomous in a session).
        self._pack_limit_immediate: bool = False
        # The arm state pushed to set_drive_context(). It goes False only on a
        # DELIBERATE disarm (ch3 low on a live RC link, the ch5 e-stop, or an
        # auto-disarm), never on an RC dropout: the driver's disarm edge clears
        # a pack-low latch into limp home (_update_driver_armed).
        self._driver_armed: bool = False
        # This tick's pack-guard block for FOLLOW_ME / WAYPOINT_NAV (reason or
        # None) and the status it came from (_pack_guard_autonomy_block).
        self._pack_guard_block: Optional[str] = None
        self._pack_guard_block_status: Optional[dict] = None
        self._pack_guard_err_logged: bool = False
        self._pack_limit_bad_logged: bool = False
        # Per-motor STATUS(9) frame ages + RX-thread liveness. Already read below
        # to drive the open-loop staleness fallback; also surfaced (same
        # charger_inhibit plumbing) so the /debug board can show which motor
        # went silent and whether the CAN RX thread is alive.
        self._vesc_left_status_age_s: Optional[float] = None
        self._vesc_right_status_age_s: Optional[float] = None
        self._vesc_rx_thread_alive: Optional[bool] = None

        # Shadow-only VESC snag/bump/drag detector. NEVER cuts motors; see
        # TorqueGuard / TorqueGuardConfig. Raw snapshot is taken BEFORE the
        # RPM-plausibility gate nulls rpm/speed, so a stall is still visible.
        # Kinematics come from VescConfig (single source of truth).
        _tg_cfg = getattr(config, "torque_guard", None)
        self._torque_guard: Optional[TorqueGuard] = TorqueGuard(
            _tg_cfg, vesc=getattr(config, "vesc", None),
        )
        self._tg_raw_telem: Optional[dict] = None
        self._tg_raw_sample_ts: Optional[float] = None
        self._tg_exc_last_log: Optional[float] = None

        # Gate pass (docs/gate_pass_design.md, pi_app/control/gate_pass.py).
        # The state machine runs on the control thread only. The web thread
        # queues operator requests (_gate_pass_pending, under
        # _gate_pass_lock) and reads _gate_pass_status. Mode GATE_PASS is
        # SURVEY / AIM / COMMITTING only; the watch states stay MANUAL with
        # the command held at neutral. Idle (IDLE, nothing queued) skips the
        # update entirely.
        _gp_app_cfg = getattr(config, "gate_pass", None)
        self._gate_pass_enabled = bool(getattr(_gp_app_cfg, "enabled", False))
        # The live survey needs RGB for the rail check (fails closed without
        # it) unless the app config says otherwise in words.
        self._gate_pass_cfg = dataclass_replace(
            gate_pass_config_from(_gp_app_cfg),
            require_rgb_in_survey=bool(getattr(_gp_app_cfg, "require_rgb_in_survey", True)),
        )
        self._gate_pass = GatePassController(self._gate_pass_cfg)
        self._gate_pass_deadband = int(getattr(_gp_app_cfg, "motor_deadband_byte", 12))
        # Neutral while the camera pipeline starts (camera_start_hold.py).
        self.camera_start_hold = CameraStartHold()
        self._gate_pass_lock = threading.Lock()
        self._gate_pass_pending: Optional[GatePassRequest] = None
        # "ALREADY OPEN, NO WIRE ABOVE" (2026-12-15): the operator's word for
        # one pass. Queued with that request only, latched when the request
        # starts, dropped when the module is back in IDLE. WATCH and route
        # gates never carry it: nobody looked at that moment.
        self._gate_pass_pending_overhead = False
        self._gate_pass_overhead_clear = False
        # A start request waits (warming) until the reader has published an
        # analysis of a frame received after the request: the BEV only runs
        # while asked for, so the first tick would otherwise see no analysis.
        self._gate_pass_start_req: Optional[GatePassRequest] = None
        self._gate_pass_warming_since: Optional[float] = None
        # Latest OakDepthReader.get_gate_pass_analysis() (set by main.py).
        self._gate_pass_result: Optional[dict] = None
        # Stop-tier detections (person / stop-tier animal) for person-clear.
        self._stop_tier_dets: tuple = ()
        # PersonStopHold active (main.py, from the reader). Fail closed: a
        # failed read sets it True.
        self._person_stop_hold_active = False
        self._gate_pass_sticks_neutral_since: Optional[float] = None
        # First monotonic timestamp of a small stick deflection (between the
        # auto-disarm deadband and GATE_PASS_STICK_INSTANT_US), used to
        # debounce single-frame Arduino Nano PWM interrupt dips (2026-12-13).
        self._gate_pass_stick_deflect_since: Optional[float] = None
        # Heading target handed to the IMU hold in COMMITTING (set once).
        self._gate_pass_heading_target_set: Optional[float] = None
        self._gate_pass_heading_target_state: Optional[GatePassState] = None
        self._gate_pass_last_state = GatePassState.IDLE
        self._gate_pass_refused: Optional[str] = None
        # The refusal in words (phone card, journal). Set with _refused.
        self._gate_pass_refused_detail: Optional[str] = None
        self._gate_pass_status: dict = self._gate_pass_idle_status()

        # Replay Route supervisor (pi_app/control/route_mission.py). None
        # until start_route_mission(), so MANUAL / WAYPOINT_NAV / GATE_PASS
        # are unchanged when no route is active. The supervisor never writes
        # a motor byte: this loop queues the waypoint, gate, indoor, lock-run
        # and bridge legs and holds v=0/yaw=0 by staying in an autonomous mode.
        self._route_lock = threading.Lock()
        self._route_mission: Optional[RouteMission] = None
        self._route_request: Optional[RouteMissionRequest] = None
        self._route_pause_note: Optional[str] = None
        self._route_force_hold = False
        self._route_nav_live = False
        self._route_waypoint_handoff = False
        # Exactly True. The default on start_route_mission is False, and a
        # truthy 1 does not count. EXIT_INDOOR will not start without it.
        self._route_charger_confirmed = False
        self._route_odom_m = 0.0
        self._route_odom_mono: Optional[float] = None
        self._route_bev: Optional[dict] = None
        self._local_path: Optional[LocalPathController] = None
        self._local_out = None
        self._lock_run: Optional[LockRunController] = None
        self._lock_out = None
        self._lock_displacement_violation = False
        self._bridge_analyzer: Optional[BridgeSupportAnalyzer] = None
        # Vision thread writes BEV and bridge depth. The control thread reads
        # them. Not _route_lock: that lock is held around the mission object.
        self._sense_lock = threading.Lock()
        self._bridge_depth: Optional[dict] = None
        self._bridge_depth_ts: Optional[float] = None
        # A deck frame older than this is not a SAFE deck. The control tick
        # passes its own clock so a simulated monotonic clock stays consistent.
        self.bridge_depth_max_age_s = 0.5
        self._bridge_verdict: Optional[str] = None
        self._bridge_completed = False
        self._bridge_travelled = 0.0
        self._bridge_distance_m: Optional[float] = None
        self._bridge_heading: Optional[float] = None
        self._bridge_pivot = False
        self._bridge_detour = False
        self._bridge_contract_ok = True
        # Live yard detour. The planner never commands motors: its verdict
        # becomes a speed cap and a heading target for the same IMU hold,
        # mix_to_bytes and safety stack as every WAYPOINT_NAV tick.
        self.waypoint_detour_enabled = True
        self.detour_bev_max_age_s = DETOUR_BEV_MAX_AGE_S
        self._detour_planner = LocalDetourPlanner(
            LocalDetourConfig(z_min_m=DETOUR_GRID_Z_MIN_M)
        )
        self._detour_stop = False
        # A detour that was steering when its state was dropped (mode exit,
        # route stop, operator STOP) pins this tick's output at neutral, like
        # a STOP_BLOCKED tick. The next tick ramps from neutral. Consumed by
        # process() once per tick.
        self._detour_exit_pin = False
        # Set when a WAYPOINT_NAV leg ends (last waypoint reached) while the
        # detour is still off the centreline: the obstacle may be beside the
        # chassis. It stops this tick, ends a standalone run, and pauses a
        # route before the next leg starts. Only an operator act clears it
        # (a new waypoint start, a route START or RESUME). Never a timer.
        self._detour_stranded: Optional[str] = None
        # Armed when an operator start clears the latch. The leg it starts
        # (usually the same leg, restarted inside its arrival radius with the
        # detour's cross-track lost) may only end on a tick where the planner
        # ran on a fresh grid and said CLEAR; any other arrival strands
        # again. Dropped once one arrival has been checked.
        self._detour_arrival_guard = False
        self._detour_clear_this_tick = False
        self._reset_detour("init")
        self._route_status: dict = {
            "active": False,
            "state": RouteMissionState.IDLE.value,
            "route": None,
        }

    def _is_autonomous_mode(self) -> bool:
        """The modes in which no operator holds the sticks.

        Every autonomous-set decision in this file goes through here, so a
        new mode cannot be missed by one of them (gate pass review MUST-FIX
        6). MANUAL (RC or phone) is the only operator mode.
        """
        return (
            self._mode in ("FOLLOW_ME", "WAYPOINT_NAV", "GATE_PASS")
            or self._mode in _ROUTE_LEG_MODES
        )

    def _reset_imu_timestamp(self, now: float) -> None:
        """Reset the monotonic timestamp used to throttle IMU updates.

        This helper allows tests to control when the next IMU update is
        permitted without reaching into private attributes.
        """
        self._last_imu_update = now

    def set_obstacle_data(
        self, distance_m: float, age_s: float, near_share: float | None = None,
        beyond_band_m: float | None = None,
        corridor_quality: Optional[CorridorQuality] = None,
    ) -> None:
        """Feed latest depth reading from OakDepthReader.

        ``near_share``: the corridor's valid pixels inside slow_distance_m
        over its valid pixels in total (None when unknown). With the
        distance it decides whether the dense near field of mesh netting
        is in view (pi_app/control/netting_mute.py).
        ``beyond_band_m``: the corridor reading beyond netting_mute_band_m
        from the SAME depth poll as ``distance_m`` (None when unknown or
        from another poll): what MANUAL slows on while the mute is engaged.
        ``corridor_quality``: the latest poll's corridor quality for the
        blind-depth floor. None = no quality source (the rule is inactive);
        a failed read must pass blind_depth_floor.FAIL_CLOSED_QUALITY.
        """
        self._obstacle_distance_m = distance_m
        self._obstacle_age_s = age_s
        self._corridor_quality = corridor_quality
        self._obstacle_near_share = near_share
        self._obstacle_beyond_band_m = beyond_band_m

    def set_detection_present(self, present: bool) -> None:
        """Any person or stop/slow-tier animal in view this tick (drops the netting mute)."""
        self._detection_present = bool(present)

    def _netting_mute_inputs(self) -> tuple[float | None, float | None]:
        """(distance_m, share) for the mute: None distance when the depth is stale."""
        dist = self._obstacle_distance_m
        age = self._obstacle_age_s
        stale_s = float(getattr(getattr(config, "obstacle_avoidance", None), "stale_timeout_s", 0.5))
        if dist is None or age is None or age > stale_s:
            return None, self._obstacle_near_share
        return dist, self._obstacle_near_share

    def request_netting_mute(self, on: bool) -> tuple[bool, str]:
        """Operator request from the web thread: queued, applied by process().

        The answer is provisional (the control thread re-checks the same
        preconditions when it applies the request).
        """
        if on:
            dist, share = self._netting_mute_inputs()
            return self._netting_mute.request_on(
                self._safety_state.is_armed, self._mode == "MANUAL", dist, share
            )
        return self._netting_mute.request_off()

    @property
    def netting_mute_active(self) -> bool:
        return self._netting_mute.active

    def set_person_detections(self, detections: list[PersonDetection]) -> None:
        """Feed latest person detections from OakDepthReader."""
        self._person_detections = detections

    def set_vision_freshness_getter(self, fn) -> None:
        """Register ``OakDepthReader.get_detection_freshness`` (or a double).

        ``fn()`` returns that dict. When unset, the follow-me freshness
        gate is inactive and behaviour is unchanged. A non-callable is
        stored but ignored, same as unset.
        """
        self._vision_freshness_getter = fn

    def set_operator_estop_getter(self, fn) -> None:
        """Register the /drive session's e-stop latch (``fn() -> bool``).

        In FOLLOW_ME and WAYPOINT_NAV the controller ignores the phone's
        override bytes, so the phone E-STOP needs this gate to stop them
        (2026-11-28). A non-callable is stored but ignored, same as unset.
        """
        self._operator_estop_getter = fn

    def _operator_estop_latched(self) -> bool:
        fn = self._operator_estop_getter
        if not callable(fn):
            return False
        try:
            return bool(fn())
        except Exception:
            if not self._operator_estop_fail_logged:
                _logger.exception("operator e-stop getter failed; treating it as latched")
                self._operator_estop_fail_logged = True
            return True

    def _leave_autonomy_on_operator_estop(self, telemetry: dict, mono_now: float) -> None:
        """Drop FOLLOW_ME / WAYPOINT_NAV on this tick while the phone E-STOP is latched.

        Checked every tick before any command is computed, so a start that
        raced the latch (it passed a route's latch check just before the
        E-STOP), a ch4 edge or a gesture cannot run under it. Same stop as
        the pack-guard exit: mode MANUAL and the slew pinned at neutral
        (_hold_slew_at_neutral), so the autonomous motion stops at once and
        a held stick then ramps up from neutral at the MANUAL rates (never a
        jump). FOLLOW_ME's exit sets the ch4 latch. Nothing resumes by
        itself: the starts are refused until the latch is cleared, and the
        operator restarts the mode by hand.
        """
        if not self._is_autonomous_mode():
            return
        if not self._operator_estop_latched():
            return
        left_mode = self._mode
        self._mode = "MANUAL"
        self._hold_slew_at_neutral(mono_now)
        if left_mode == "FOLLOW_ME":
            self._safety_state.set_follow_me_active(False)
            self._mark_follow_me_ended()
            if self._follow_me is not None:
                self._follow_me.stop_recorder()
                reset = getattr(self._follow_me, "reset_tracking", None)
                if callable(reset):
                    reset()
            if self._gesture is not None:
                self._gesture.notify_external_deactivation()
            telemetry["follow_me_exit_reason"] = "phone_estop"
        elif left_mode == "GATE_PASS":
            self._gate_pass_force_abort("phone_estop", telemetry)
        else:
            self._wp_align_since = None
            self._wp_align_index = None
            telemetry["waypoint_nav_exit_reason"] = "phone_estop"
        _logger.warning("%s stopped: phone E-STOP latched; restart the mode by hand "
                        "after clearing it", left_mode)

    def set_hand_data(self, data: HandData | None) -> None:
        """Feed latest hand landmark data from OakDepthReader."""
        self._hand_data = data

    def set_pose_sample(self, sample: PoseSample | None) -> None:
        """Feed latest PoseSample from PoseWorker (None = no pose this frame)."""
        self._pose_sample = sample

    def set_pose_status(self, status: dict | None) -> None:
        """Feed PoseWorker diagnostics (pose_ms / pose_hz / mp_pose_loaded / ...)."""
        self._pose_status = dict(status) if status else {}

    def pose_wanted(self) -> bool:
        """True only while the bench-twitch latch is on.

        The main loop uses this to skip MediaPipe Pose unless the gated
        bench test is enabled. FOLLOW_ME, WAYPOINT_NAV, disarm, expiry,
        and a spent budget clear the latch, so pose stays off there.
        """
        return bool(self._twitch_test_latched)

    def request_twitch_test(self, enabled: bool) -> tuple[bool, str]:
        """Latch or clear the bench-twitch test. Called from the web thread.

        ``enabled=True`` is accepted only while the feature is permitted and
        the robot is armed, in MANUAL, not in emergency, not charger-inhibited,
        not pack-low latched, and not in calibration. Otherwise the latch is
        left unchanged and the reason is returned.

        ``enabled=True`` while the latch is already on returns
        ``(False, "already_latched")`` and does not refill the budget or
        extend the expiry.

        An accepted enable asks the control thread to reset the detector
        streak. ``ArmsUpDetector.reset()`` keeps the re-arm latch.

        ``enabled=False`` clears the latch and cancels an active pulse.
        The latch is volatile. It must not be reused for continuous back-up.
        """
        now = time.monotonic()
        cfg = getattr(config, "arms_up", None)
        with self._twitch_lock:
            if not enabled:
                self._cancel_twitch_pulse_locked(now, "api")
                self._twitch_test_latched = False
                self._twitch_budget_left = 0
                self._twitch_expires_at = 0.0
                self._twitch_edge_pending = False
                _logger.warning("ARMS-UP twitch test DISABLED (reason %s)", "api")
                return True, "ok"
            if self._twitch_test_latched:
                return False, "already_latched"
            reason = self._twitch_enable_refusal_locked(cfg)
            if reason is not None:
                return False, reason
            budget = int(getattr(cfg, "twitch_test_budget", 3))
            max_s = float(getattr(cfg, "twitch_test_max_s", 300.0))
            self._twitch_test_latched = True
            self._twitch_budget_left = budget
            self._twitch_expires_at = now + max_s
            self._twitch_detector_reset_pending = True
            _logger.warning(
                "ARMS-UP twitch test ENABLED (budget %d, expires in %.0f s)",
                budget,
                max_s,
            )
            return True, "ok"

    def get_twitch_test_state(self) -> dict:
        """Latch snapshot for the web thread and telemetry consumers."""
        now = time.monotonic()
        with self._twitch_lock:
            return self._twitch_state_locked(now)

    def _twitch_enable_refusal_locked(self, cfg: Any) -> Optional[str]:
        if cfg is None or not bool(getattr(cfg, "enabled", True)):
            return "disabled"
        if not self._safety_state.is_armed:
            return "disarmed"
        if self._safety_state.emergency_active:
            return "emergency"
        if self._mode != "MANUAL":
            return "mode"
        if self._gate_pass.state is not GatePassState.IDLE:
            # A reverse pulse during a watch would move the parked robot.
            return "gate_pass"
        if self._charger_inhibit:
            return "charger"
        if self._vesc_pack_low_latched:
            return "pack_low"
        if self._calibration_mode:
            return "calibration"
        return None

    def _twitch_state_locked(self, now: float) -> dict:
        if self._twitch_test_latched:
            expires: Optional[float] = self._twitch_expires_at - now
            if expires < 0.0:
                expires = 0.0
        else:
            expires = None
        return {
            "latched": self._twitch_test_latched,
            "budget_left": int(self._twitch_budget_left),
            "expires_in_s": expires,
            "twitch_count": int(self._twitch_count),
            "twitch_active": bool(self._twitch_active),
            "twitch_blocked_reason": self._twitch_blocked_reason,
            "twitch_cancel_reason": self._twitch_cancel_reason,
        }

    def set_gps_reading(self, reading: GpsReading | None) -> None:
        """Feed latest reading from RtkGpsReader."""
        self._gps_reading = reading

    def set_charger_inhibit(
        self,
        inhibit: bool,
        bms_current_a: Optional[float] = None,
        charge_fet_on: Optional[bool] = None,
        plug_charge: Optional[bool] = None,
    ) -> None:
        """Set or clear the charger inhibit flag.

        When True, process() will output neutral and stop the motors regardless
        of RC/BT commands.  Call with False when the BMS is unreachable (fail-open).

        ``bms_current_a`` / ``charge_fet_on`` / ``plug_charge`` (the charger plug
        is on in a running charge, ChargeManager.holds_plug_on) are optional
        context for the one-line ENGAGE/RELEASE transition log below —
        charger_inhibit was previously logged NOWHERE, which is why the
        2026-06-13 motor-cutout incident took a field-log deep-dive to
        root-cause instead of a grep.
        """
        inhibit = bool(inhibit)
        if inhibit != self._charger_inhibit:
            _logger.warning(
                "charger_inhibit %s — bms_current_a=%s charge_fet_on=%s plug_charge=%s",
                "ENGAGED (motors forced neutral)" if inhibit else "RELEASED",
                bms_current_a,
                charge_fet_on,
                plug_charge,
            )
        self._charger_inhibit = inhibit

    def _invoke_vision_getter(self, getter) -> dict:
        """Call the freshness getter. A failure is stale (fail closed)."""
        try:
            fresh = getter()
        except Exception:
            self._log_vision_getter_failure()
            return _vision_fail_closed()
        if not isinstance(fresh, dict):
            self._log_vision_getter_failure()
            return _vision_fail_closed()
        self._vision_getter_fail_logged = False
        if "stale" not in fresh:
            fresh = dict(fresh)
            fresh["stale"] = True
        # A fresh read ends the stale episode, so the next dropout logs again.
        if not bool(fresh.get("stale", True)):
            self._vision_stale_episode_logged = False
        return fresh

    def _log_vision_getter_failure(self) -> None:
        """Log a getter failure once per failure episode."""
        if self._vision_getter_fail_logged:
            return
        self._vision_getter_fail_logged = True
        _logger.warning(
            "vision freshness getter failed; treating vision as stale"
        )

    def _sample_vision_freshness(self) -> None:
        """Call the freshness getter at most once per process() tick."""
        self._vision_tick_sampled = False
        self._vision_fresh_cache = None
        getter = self._vision_freshness_getter
        if not callable(getter):
            return
        self._vision_fresh_cache = self._invoke_vision_getter(getter)
        self._vision_tick_sampled = True

    def _end_vision_tick(self) -> None:
        """Drop the per-tick cache so a later web call reads live freshness."""
        self._vision_tick_sampled = False

    def _vision_freshness_now(self) -> dict | None:
        """Current freshness, or None when the gate is inactive.

        Inside ``process()`` this is the once-per-tick cache. Outside
        (``activate_follow_me``) it calls the getter directly.
        """
        getter = self._vision_freshness_getter
        if not callable(getter):
            return None
        if self._vision_tick_sampled:
            if isinstance(self._vision_fresh_cache, dict):
                return self._vision_fresh_cache
            return _vision_fail_closed()
        return self._invoke_vision_getter(getter)

    def _vision_is_stale(self) -> bool:
        """True only when the gate is active and the stream is stale."""
        fresh = self._vision_freshness_now()
        if fresh is None:
            return False
        return bool(fresh.get("stale", True))

    def _detections_floor_reason(self) -> Optional[str]:
        """Why the obstacle scale is capped at the stale floor this tick, or None.

        The person/animal stop tier needs live detections; depth alone does
        not give the 0.8 m stop. ``compute_throttle_scale(detections_unseen=
        True)`` caps the fresh-depth scale at the mode's stale floor (MANUAL
        ``manual_stale_throttle_scale``, autonomous 0.0); a stop-tier
        distance of 0 still stops, and the netting mute does not lift it.

        * ``first_packet`` (2026-11-25, Grok): the current OAK device session
          (boot, late connect, reconnect) has not delivered its first
          detection packet. Fail closed: only ``session_seen`` exactly True
          counts as delivered; missing, None, 0 or any non-bool does not.
          All modes (FOLLOW_ME / WAYPOINT_NAV keep running if the stream is
          not stale, with the forward part capped at 0; a pure pivot
          passes, as at the 0.8 m stop).
        * ``stale`` (Kevin, 2026-11-25): MANUAL only. The detection stream
          is older than ``OakDetectionConfig.vision_stale_s`` (the limit
          that ends FOLLOW_ME), the sequence is not advancing, or the getter
          failed (fail-closed dict, stale). FOLLOW_ME and WAYPOINT_NAV leave
          on a stale stream earlier in the tick, so they are unchanged.

        No freshness getter means no detection stream is configured (no OAK
        reader: main.py registers one whenever the reader exists, a
        fail-closed one if the reader lacks the method), and nothing is
        gated, as for the FOLLOW_ME / WAYPOINT_NAV vision gates.
        """
        if not callable(self._vision_freshness_getter):
            return None
        fresh = self._vision_freshness_now()
        if not isinstance(fresh, dict):
            fresh = _vision_fail_closed()
        if fresh.get("session_seen") is not True:
            return "first_packet"
        # GATE_PASS aborts "vision_stale" earlier in the tick; this caps its
        # forward at the autonomous floor (0) too, should a tick get here.
        if self._mode in ("MANUAL", "GATE_PASS") and bool(fresh.get("stale", True)):
            return "stale"
        return None

    def _note_detections_floor(self, reason: Optional[str]) -> None:
        """One journal line when the live-detections floor engages or lifts."""
        if reason == self._det_floor_reason:
            return
        if reason is not None:
            _logger.warning(
                "obstacle scale capped at the stale floor: person detections %s "
                "(depth alone gives no person stop)",
                "not yet received this OAK session" if reason == "first_packet"
                else "stale",
            )
        elif self._det_floor_reason is not None:
            _logger.warning("person detections live again: stale floor lifted (slew ramps)")
        self._det_floor_reason = reason

    def _apply_blind_depth_floor(self, mono_now: float, telemetry: dict) -> bool:
        """Tick the blind-depth floor. Returns True when the crawl cap applies
        this tick (engaged AND an autonomous mode). MANUAL never gets True,
        whatever the corridor (Kevin, 2026-12-17)."""
        st = self._blind_depth.update(mono_now, self._corridor_quality)
        applied = bool(st.engaged and self._is_autonomous_mode())
        self._note_blind_depth(mono_now, applied, st)
        q = self._corridor_quality
        status = st.as_dict()
        status.update({
            "enabled": self._blind_depth.enabled,
            "applied": applied,
            "crawl_byte": self._blind_depth_crawl_byte,
            "capped": False,
            "corridor_rejected": None if q is None else bool(q.rejected),
            "corridor_valid_pct": None if q is None else round(float(q.valid_pct), 1),
            "person_masked_px": None if q is None else int(q.masked_px),
        })
        self._blind_depth_status = status
        telemetry["blind_depth"] = status
        return applied

    def _blind_depth_cap_common(self, common: float, telemetry: dict) -> float:
        """The crawl: the forward (common-mode) part is the SMALLER of what
        was asked and the crawl. Never a boost: a smaller or zero forward
        (stale depth, the 0.8 m stop, the detections floor) passes as is."""
        cap = float(self._blind_depth_crawl_byte)
        if common > cap:
            st = telemetry.get("blind_depth")
            if isinstance(st, dict):
                st["capped"] = True
            return cap
        return common

    def _note_blind_depth(self, mono_now: float, applied: bool, st) -> None:
        """Journal line when the blind-depth crawl starts or ends in an
        autonomous mode. At most one line per blind_depth_log_min_interval_s;
        changes in between are counted in the next line, which always gives
        the current state."""
        if applied != self._blind_depth_applied:
            self._blind_depth_log_skipped += 1
            self._blind_depth_applied = applied
        if self._blind_depth_log_skipped == 0:
            return
        last = self._blind_depth_last_log
        if last is not None and (mono_now - last) < self._blind_depth_log_interval_s:
            return
        extra = ""
        if self._blind_depth_log_skipped > 1:
            extra = " (%d changes since the last line)" % self._blind_depth_log_skipped
        q = self._corridor_quality
        vp = "?" if q is None else "%.1f" % float(q.valid_pct)
        if applied:
            _logger.warning(
                "blind depth floor ENGAGED in %s: corridor blind (valid %s %%), "
                "forward capped to a crawl (%d bytes) until depth returns%s",
                self._mode, vp, self._blind_depth_crawl_byte, extra,
            )
        else:
            _logger.warning(
                "blind depth floor released, crawl ends (%s, corridor valid %s %%); the release ramps%s",
                "depth measured again" if not st.engaged else "left the autonomous mode",
                vp, extra,
            )
        self._blind_depth_last_log = mono_now
        self._blind_depth_log_skipped = 0

    def get_blind_depth_status(self) -> dict:
        """Last blind-depth floor status (for the phone panel). Never raises."""
        try:
            return dict(self._blind_depth_status)
        except Exception:
            return {"engaged": False, "applied": False}

    def _merge_vision_telemetry(self, telemetry: dict) -> None:
        """Stamp vision age/stale when the gate is active. No-op otherwise."""
        if not callable(self._vision_freshness_getter):
            return
        fresh = self._vision_fresh_cache if isinstance(self._vision_fresh_cache, dict) else {}
        age = fresh.get("age_s", float("inf"))
        try:
            age_f = float(age)
        except (TypeError, ValueError):
            age_f = float("inf")
        telemetry["vision_age_s"] = age_f if math.isfinite(age_f) else None
        telemetry["vision_stale"] = bool(fresh.get("stale", True))

    def _leave_follow_me_if_vision_stale(self, telemetry: dict, mono_now: float) -> None:
        """Drop FOLLOW_ME on this tick when the detection stream is stale.

        Same exit as FOLLOW_ME_EXITED (MANUAL, follow-me inactive, recorder
        stopped, gesture told), plus a tracking reset so the next entry
        does not resume the frozen person. This tick's target is the
        sticks, and the slew limiter ramps to it at the MANUAL rates like
        any other follow-me exit (about 0.2 s from cruise to neutral).
        The slew is NOT bypassed: a held stick would otherwise jump the
        robot straight from the follow-me command to the stick command.
        """
        if self._mode != "FOLLOW_ME" or not self._vision_is_stale():
            return
        self._mode = "MANUAL"
        self._safety_state.set_follow_me_active(False)
        self._mark_follow_me_ended()
        if self._follow_me is not None:
            self._follow_me.stop_recorder()
            self._follow_me.reset_tracking()
        if self._gesture is not None:
            self._gesture.notify_external_deactivation()
        telemetry["follow_me_exit_reason"] = "vision_stale"
        if self._vision_stale_episode_logged:
            return
        fresh = self._vision_fresh_cache if isinstance(self._vision_fresh_cache, dict) else {}
        age = fresh.get("age_s", float("inf"))
        try:
            age_f = float(age)
        except (TypeError, ValueError):
            age_f = float("inf")
        stuck = fresh.get("seq_stuck_packets", 0)
        try:
            stuck_i = int(stuck)
        except (TypeError, ValueError):
            stuck_i = 0
        _logger.warning(
            "FOLLOW_ME stopped: vision stale (age %.1f s, seq stuck %d)",
            age_f,
            stuck_i,
        )
        self._vision_stale_episode_logged = True

    # A refusal shows on the phone for this long after the flip.
    FOLLOW_ME_REFUSAL_SHOW_S = 30.0

    def _note_follow_me_refusal(self, reason: str, mono_now: float) -> None:
        self._follow_me_refusal = (str(reason), float(mono_now))

    def get_follow_me_refusal(self, mono_now: Optional[float] = None) -> Optional[dict]:
        """The last refused RC FOLLOW_ME start, if it is recent.

        ``{"reason": "no_target" | "vision_stale" | "pack_guard", "age_s"}``,
        or None when there is none in the last FOLLOW_ME_REFUSAL_SHOW_S or
        FOLLOW_ME has started since. Read-only; safe from any thread.
        """
        r = self._follow_me_refusal
        if r is None or self._mode == "FOLLOW_ME":
            return None
        now = time.monotonic() if mono_now is None else float(mono_now)
        age = now - r[1]
        if age < 0.0 or age > self.FOLLOW_ME_REFUSAL_SHOW_S:
            return None
        return {"reason": r[0], "age_s": round(age, 1)}

    def _mark_follow_me_ended(self) -> None:
        """Every FOLLOW_ME exit sets the ch4 latch (Kevin, 2026-11-13).

        A restart by ch4 then needs ch4 held low for
        SafetyParams.latch_clear_low_persist_s and a rising edge, so one
        bounced low frame cannot stop and restart FOLLOW_ME. A start from
        the web UI or a gesture is an operator act and is not blocked. The
        ch4 low run restarts here, so the held low must come after the exit
        (Grok 55dfba46).
        """
        self._safety_state.ch4_requires_low = True
        self._safety_state.ch4_low_since_mono_s = None

    def _track_follow_me_exit(self) -> None:
        """Catch-all: set the ch4 latch on any FOLLOW_ME on -> off change.

        Called at the start of process() (catches exits made between ticks,
        e.g. the web stop or the calibration wizard) and before each return
        (exits made inside the tick). The exit sites also call
        _mark_follow_me_ended() themselves; this covers a path that does not.
        """
        on = self._mode == "FOLLOW_ME" or bool(self._safety_state.follow_me_active)
        if self._follow_me_was_on and not on:
            self._mark_follow_me_ended()
        self._follow_me_was_on = on

    def _follow_me_target_present(self) -> bool:
        """True when a Follow Me target candidate is currently visible.

        A stale detection stream is not a target: the stored list can be
        a frozen person (2026-09-25). The gate is inactive when no
        freshness getter is set.
        """
        if self._vision_is_stale():
            return False
        return bool(self._person_detections)

    def _follow_me_route_block(self) -> Optional[str]:
        """Why FOLLOW_ME must not start, or None.

        A live route (RUNNING or PAUSED) owns the robot. So does a local-path,
        lock-run or bridge leg, even if the mission object is already gone.
        GATE_PASS is handled by the caller: a standalone pass ends instead of
        becoming follow-me.
        """
        if self._route_owns_mode():
            return "route_mission"
        if self._mode in _FOLLOW_ME_BLOCKED_LEG_MODES:
            return "route_leg"
        return None

    def _refuse_follow_me_start(self, reason: str, telemetry: dict, mono_now: float) -> None:
        """Stay in the current mode. A refused ch4 edge still latches."""
        self._safety_state.set_follow_me_active(False)
        self._mark_follow_me_ended()
        telemetry["follow_me_activation_blocked"] = reason
        self._note_follow_me_refusal(reason, mono_now)
        _logger.warning("FOLLOW_ME start refused: %s", reason)

    def activate_follow_me(self) -> bool:
        """Enter FOLLOW_ME mode from web UI. Returns True if activated."""
        if (
            self._follow_me is not None
            and self._safety_state.is_armed
            and self._follow_me_target_present()
        ):
            route_block = self._follow_me_route_block()
            if route_block is not None:
                _logger.warning("FOLLOW_ME start refused: %s", route_block)
                return False
            if self._operator_estop_latched():
                _logger.warning("FOLLOW_ME start refused: phone E-STOP latched")
                return False
            if self._mode == "GATE_PASS":
                # Cancel the pass first (a watch is ended by the start instead).
                _logger.warning("FOLLOW_ME start refused: gate pass driving")
                return False
            block, _ = self._pack_guard_autonomy_block()
            if block is not None:
                _logger.warning("FOLLOW_ME start refused: pack guard %s", block)
                return False
            self._mode = "FOLLOW_ME"
            self._safety_state.set_follow_me_active(True)
            self._follow_me.start_recorder()
            return True
        return False

    def deactivate_follow_me(self) -> None:
        """Return to MANUAL mode from Follow Me."""
        if self._mode == "FOLLOW_ME":
            self._mode = "MANUAL"
            self._safety_state.set_follow_me_active(False)
            self._mark_follow_me_ended()
            if self._follow_me is not None:
                self._follow_me.stop_recorder()
            if self._gesture is not None:
                self._gesture.notify_external_deactivation()

    @property
    def motor_driver(self) -> MotorDriver:
        return self._motor

    @property
    def gesture_phase_active(self) -> bool:
        """True when the gesture machine is in phase ACTIVE (FIVE is honoured)."""
        return self._gesture is not None and self._gesture.is_active

    def hand_poll_wanted(self, is_armed: bool) -> bool:
        """Whether host-side MediaPipe Hands should run this tick.

        Armed and (mode is not FOLLOW_ME, or the gesture machine is ACTIVE).
        ``GestureConfig.hand_poll_in_follow_me=True`` restores the old
        always-when-armed behaviour.
        """
        cfg = getattr(config, "gesture", None)
        return _hand_poll_wanted(
            is_armed=bool(is_armed),
            mode=self._mode,
            phase_active=self.gesture_phase_active,
            hand_poll_in_follow_me=bool(getattr(cfg, "hand_poll_in_follow_me", False)),
        )

    @property
    def is_armed(self) -> bool:
        """Current armed state. Read by the calibration wizard so it can abort
        its direct motor commands when the operator disarms (ch3) mid-run."""
        return self._safety_state.is_armed

    @property
    def emergency_active(self) -> bool:
        """True once a latched ch5 e-stop has fired. Read by the calibration
        wizard so it aborts on emergency."""
        return self._safety_state.emergency_active

    def enter_calibration_mode(self) -> None:
        """Pause normal control; process() will output neutral commands."""
        if self._mode == "FOLLOW_ME" or self._safety_state.follow_me_active:
            self._safety_state.set_follow_me_active(False)
            self._mark_follow_me_ended()
        self._mode = "MANUAL"
        self._calibration_mode = True
        now = time.monotonic()
        with self._twitch_lock:
            pulse_live = now < self._twitch_until or self._twitch_active
            if pulse_live:
                self._twitch_calib_neutral_pending = True
            self._twitch_edge_pending = False
            if self._twitch_test_latched or pulse_live:
                self._clear_twitch_latch_locked(now, "calibration")
                # _cancel records the reason from the time window only.
                # _twitch_active is also a live pulse.
                if pulse_live:
                    self._twitch_cancel_reason = "calibration"
        self._motor.set_tracks(CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)

    def exit_calibration_mode(self) -> None:
        """Resume normal control loop."""
        self._calibration_mode = False
        with self._twitch_lock:
            self._twitch_calib_neutral_pending = False
        self._motor.set_tracks(CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)

    @property
    def in_calibration_mode(self) -> bool:
        return self._calibration_mode

    def _waypoint_heading_problem(self, mono_now: float) -> Optional[str]:
        """Why the waypoint heading cannot be trusted now, or None.

        Shared by activation and by the in-run guard. ``heading_unavailable``:
        alignment is required but there is no IMU compensator.
        ``heading_alignment_not_locked``: the GPS heading lock is required and
        absent (never locked, or dropped by _check_imu_frame_continuity).
        ``heading_stale``: the compensator's heading is older than
        ``waypoint_nav.heading_stale_s``, or its age is unknown (fail closed).
        """
        aligner = self._gps_heading_aligner
        needs_lock = aligner is not None and bool(aligner.enabled)
        imu = self._imu_compensator
        if imu is None:
            return "heading_unavailable" if needs_lock else None
        if needs_lock and not aligner.locked:
            return "heading_alignment_not_locked"
        limit = float(getattr(config.waypoint_nav, "heading_stale_s", 0.5))
        age_fn = getattr(imu, "heading_age_s", None)
        if not callable(age_fn):
            return "heading_stale"
        try:
            age = float(age_fn(mono_now))
        except Exception:
            return "heading_stale"
        if not math.isfinite(age) or age < 0.0 or age > limit:
            return "heading_stale"
        return None

    def waypoint_nav_activation_blocked(self) -> Optional[str]:
        """Return a machine-readable reason if waypoint nav must not start.

        Refused, not skipped, when the GPS state is unknown (2026-11-10): no
        reading yet (for example right after a restart) or a reading older
        than the nav's stale timeout. Then the fix quality must be trusted
        (exactly RTK fixed, quality 4, by default) and the heading reference
        valid (_waypoint_heading_problem).

        ``pack_guard``: the motor driver's pack guard is latched, RESTRICTED
        or in a post-latch session, or its status cannot be read (fail
        closed). A driver without get_pack_guard_status() is not gated.
        """
        nav = self._waypoint_nav
        if nav is None:
            return "waypoint_nav_unavailable"
        if self._operator_estop_latched():
            return "phone_estop"
        gate_busy = (
            self._mode == "GATE_PASS" or self._gate_pass.state is not GatePassState.IDLE
        )
        # A route handoff starts the next drive on the tick the gate leg
        # finishes. The gate module turns COMPLETE into IDLE on its next
        # update, and the mode is still GATE_PASS. That is not a second
        # driver: refuse only while the gate is actually driving.
        if gate_busy and not (
            self._route_waypoint_handoff and not self._gate_pass.is_driving
        ):
            return "gate_pass_active"
        block, _ = self._pack_guard_autonomy_block()
        if block is not None:
            return "pack_guard"
        gps = self._gps_reading
        if gps is None:
            return "gps_state_unknown"
        now = time.monotonic()
        stale_s = float(getattr(getattr(nav, "_cfg", None), "stale_timeout_s", 3.0))
        try:
            gps_age = now - float(gps.timestamp)
        except (TypeError, ValueError):
            return "gps_stale"
        if not math.isfinite(gps_age) or gps_age < 0.0 or gps_age > stale_s:
            return "gps_stale"
        if not nav.accepts_fix_quality(gps.fix_quality):
            return "gps_quality_not_trusted"
        # Same entry rule as FOLLOW_ME: no autonomous start on a stale
        # detection stream (the person stop would be blind).
        if self._vision_is_stale():
            return "vision_stale"
        return self._waypoint_heading_problem(now)

    def activate_waypoint_nav(self) -> Optional[str]:
        """Enter WAYPOINT_NAV mode (call from UI / CLI).

        Returns None on success, or a machine-readable block reason.
        """
        blocked = self.waypoint_nav_activation_blocked()
        if blocked is not None:
            return blocked
        if self._waypoint_nav is not None and not self._waypoint_nav.completed:
            self._wp_align_since = None
            self._wp_align_index = None
            # A new start is the operator's act (a route leg starts only from
            # START / RESUME after a stranded detour paused it). It clears the
            # latch only when the start succeeds: a refused RESUME keeps the
            # route paused on it.
            if self._detour_stranded is not None:
                self._detour_stranded = None
                self._detour_arrival_guard = True
            self._mode = "WAYPOINT_NAV"
            return None
        return "waypoint_nav_unavailable"

    def _leave_waypoint_nav_if_unsafe(self, telemetry: dict, mono_now: float) -> None:
        """Drop WAYPOINT_NAV on this tick when the run cannot continue safely.

        Checked every tick before any command is computed (the activation
        checks alone did not cover a run in progress):
        ``heading_lock_lost`` (the GPS heading lock dropped mid-run, e.g. an
        OAK reconnect made _check_imu_frame_continuity reset the offset),
        ``heading_unavailable`` / ``heading_stale`` (no fresh heading), and
        ``align_timeout`` (one ALIGN episode lasted longer than
        ``waypoint_nav.align_timeout_s``), and ``vision_stale`` (the
        detection stream is older than ``OakDetectionConfig.vision_stale_s``,
        the same freshness source and limit as the FOLLOW_ME exit; a
        repeated NN sequence number does not refresh it). The stored
        detection list is NOT cleared: a stale close person must still
        force the stop. The gate is inactive when no freshness getter is
        set, as for FOLLOW_ME.

        Same exit as the other WAYPOINT_NAV exits (completion, stop, disarm)
        and as the follow-me vision-stale exit: mode MANUAL, so this tick's
        target is the sticks and the slew limiter ramps to it at the MANUAL
        rates. The slew is NOT bypassed. The route and index are kept, like
        the other exits; a new start goes through activation again.
        """
        if self._mode != "WAYPOINT_NAV":
            self._wp_align_since = None
            self._wp_align_index = None
            return
        reason = "vision_stale" if self._vision_is_stale() else None
        if reason is None:
            reason = self._waypoint_heading_problem(mono_now)
        if reason == "heading_alignment_not_locked":
            reason = "heading_lock_lost"
        if reason is None and self._wp_align_since is not None:
            timeout_s = float(getattr(config.waypoint_nav, "align_timeout_s", 10.0))
            if timeout_s > 0.0 and (mono_now - self._wp_align_since) > timeout_s:
                reason = "align_timeout"
        if reason is None:
            return
        align_s = (
            mono_now - self._wp_align_since if self._wp_align_since is not None else None
        )
        self._mode = "MANUAL"
        self._wp_align_since = None
        self._wp_align_index = None
        telemetry["waypoint_nav_exit_reason"] = reason
        _logger.warning(
            "WAYPOINT_NAV stopped: %s%s; the sticks have control",
            reason,
            f" (ALIGN for {align_s:.1f} s)" if reason == "align_timeout" and align_s is not None else "",
        )

    def _pack_guard_autonomy_block(self) -> tuple[Optional[str], Optional[dict]]:
        """Why the pack guard forbids FOLLOW_ME / WAYPOINT_NAV now, or None.

        Returns (reason, status). The reason is ``latched``, ``restricted``,
        ``post_latch`` (from VescCanDriver.get_pack_guard_status()) or
        ``unreadable`` (the getter raised or returned no dict: fail closed).
        A driver without the method (Arduino fallback, test fakes) is not
        gated: (None, None). Called from the control thread and from the web
        thread (activate_follow_me / waypoint_nav_activation_blocked).
        """
        fn = getattr(self._motor, "get_pack_guard_status", None)
        if not callable(fn):
            return None, None
        try:
            status = fn()
        except Exception:
            if not self._pack_guard_err_logged:
                self._pack_guard_err_logged = True
                _logger.exception(
                    "motor get_pack_guard_status failed; FOLLOW_ME / WAYPOINT_NAV blocked"
                )
            return "unreadable", None
        if not isinstance(status, dict):
            if not self._pack_guard_err_logged:
                self._pack_guard_err_logged = True
                _logger.error(
                    "motor get_pack_guard_status returned %r; FOLLOW_ME / WAYPOINT_NAV blocked",
                    type(status).__name__,
                )
            return "unreadable", None
        self._pack_guard_err_logged = False
        for key in ("latched", "restricted", "post_latch"):
            if status.get(key):
                return key, status
        return None, status

    def _leave_autonomy_if_pack_guarded(self, telemetry: dict, mono_now: float) -> None:
        """Drop FOLLOW_ME / WAYPOINT_NAV on this tick while the pack guard blocks them.

        The block is this tick's ``_pack_guard_block``: RESTRICTED, a
        post-latch session, or an unreadable guard. Mode MANUAL before any
        command is computed, and the slew is pinned at neutral
        (_hold_slew_at_neutral): the autonomous motion stops AT ONCE, as the
        driver's immediate zero did before this exit existed, and a held
        stick then ramps up from neutral at the MANUAL rates inside the pack
        limit (never a jump). A slew DECEL from the autonomous speed toward
        centred sticks would coast about 0.37 s with the 0.8 m person stop
        blind, because that stop only sees forward targets (Grok 01a1ccd5).

        A LATCH does not exit: the mode stays, the pack limit ramps it to
        zero over pack_low_ramp_s with the person stop live, and nothing
        releases a latch in an autonomous mode (voltage release is MANUAL
        only; a disarm ends the session). New starts are still refused.

        Nothing resumes by itself: the starts are refused while the block
        lasts, and the operator restarts the mode by hand after it.
        ``pack_guard_mode_exit`` in the telemetry is the JSON event for the
        run log.
        """
        block = self._pack_guard_block
        if block is None or not self._is_autonomous_mode():
            return
        # A latch ramps FOLLOW_ME / WAYPOINT_NAV down through the pack limit
        # (above). GATE_PASS ends on any block, the latch included: the
        # module aborts "pack_guard" on its own input as well.
        if block == "latched" and self._mode != "GATE_PASS":
            return
        left_mode = self._mode
        self._mode = "MANUAL"
        self._hold_slew_at_neutral(mono_now)
        if left_mode == "FOLLOW_ME":
            self._safety_state.set_follow_me_active(False)
            self._mark_follow_me_ended()
            if self._follow_me is not None:
                self._follow_me.stop_recorder()
                reset = getattr(self._follow_me, "reset_tracking", None)
                if callable(reset):
                    reset()
            if self._gesture is not None:
                self._gesture.notify_external_deactivation()
            telemetry["follow_me_exit_reason"] = "pack_guard"
        elif left_mode == "GATE_PASS":
            self._gate_pass_force_abort("pack_guard", telemetry)
        else:
            self._wp_align_since = None
            self._wp_align_index = None
            telemetry["waypoint_nav_exit_reason"] = "pack_guard"
        status = self._pack_guard_block_status if isinstance(self._pack_guard_block_status, dict) else {}
        voltage = status.get("voltage_v")
        telemetry["pack_guard_mode_exit"] = {
            "mode": left_mode,
            "reason": block,
            "latch_reason": status.get("reason"),
            "voltage_v": voltage,
            "voltage_state": status.get("voltage_state"),
        }
        _logger.warning(
            "%s stopped: pack guard %s (pack %s V, %s); the sticks have control, "
            "restart the mode by hand",
            left_mode,
            block,
            f"{voltage:.1f}" if isinstance(voltage, (int, float)) else "?",
            status.get("voltage_state"),
        )

    def _track_waypoint_align(self, nav_state_value: str, wp_index: int, mono_now: float) -> None:
        """Start, keep, or clear the ALIGN episode timer from this tick's state.

        A new episode starts on entry to ALIGN and on a new waypoint index
        (an intermediate arrival goes straight to ALIGN for the next one).
        """
        if nav_state_value != NavState.ALIGN.value:
            self._wp_align_since = None
            self._wp_align_index = None
            return
        if self._wp_align_since is None or self._wp_align_index != wp_index:
            self._wp_align_since = mono_now
            self._wp_align_index = wp_index

    def deactivate_waypoint_nav(self) -> None:
        """Return to MANUAL mode from waypoint nav."""
        if self._mode == "WAYPOINT_NAV":
            self._mode = "MANUAL"
        self._detour_arrival_guard = False
        self._reset_detour("deactivated")

    # -- Replay Route (route_v2) ------------------------------------------------
    # The supervisor decides. This class carries the decision out through the
    # waypoint and gate-pass controllers. It does not write motor bytes, and
    # it does not pass through MANUAL between two autonomous legs.

    def _route_owns_mode(self) -> bool:
        mission = self._route_mission
        return mission is not None and mission.state in (
            RouteMissionState.RUNNING,
            RouteMissionState.PAUSED,
        )

    def _route_obstacle_blocked(self) -> bool:
        """Fresh corridor reading inside the 0.8 m stop, for the route timeout.

        Report only. Obstacle avoidance itself is unchanged.
        """
        dist = self._obstacle_distance_m
        age = self._obstacle_age_s
        if dist is None or age is None:
            return False
        oa = getattr(config, "obstacle_avoidance", None)
        stale_s = float(getattr(oa, "stale_timeout_s", 0.5))
        try:
            return float(age) <= stale_s and float(dist) <= 0.8
        except (TypeError, ValueError):
            return False

    def _route_world_flags(self) -> dict:
        gps = self._gps_reading
        aligner = self._gps_heading_aligner
        locked = None
        if aligner is not None and bool(getattr(aligner, "enabled", False)):
            locked = bool(getattr(aligner, "locked", False))
        quality = getattr(gps, "fix_quality", None) if gps is not None else None
        return {
            "rtk_fixed": quality == 4,
            "heading_locked": locked,
            "charger_inhibit": bool(self._charger_inhibit),
            "person_hold_active": bool(self._person_stop_hold_active),
            "pack_guard_block": self._pack_guard_block,
        }

    def _route_provisional_block(self) -> Optional[str]:
        """Why a START or RESUME from the web thread must not be queued."""
        if not self._safety_state.is_armed:
            return "not_armed"
        if self._operator_estop_latched():
            return "phone_estop"
        if self._charger_inhibit:
            return "charger_inhibit"
        if self._person_stop_hold_active:
            return "person_hold_active"
        if self._calibration_mode:
            return "calibration"
        if self._mode not in ("MANUAL", "GATE_PASS"):
            # WAYPOINT_NAV is allowed: a route leg already owns it. FOLLOW_ME
            # is the operator's other autonomy and is not a route start.
            if not (self._route_owns_mode() and self._is_autonomous_mode()):
                return "mode_change"
        return None

    def _publish_route_status(self, status: dict) -> None:
        with self._route_lock:
            self._route_status = dict(status)

    def start_route_mission(
        self,
        route_dict_or_path,
        charger_lead_unplugged_confirmed: bool = False,
    ) -> tuple[bool, str]:
        """Validate a route_v2 object or file and queue START. Web thread.

        Returns a provisional (ok, reason). The control thread re-checks
        every start gate. A schema error installs nothing.

        ``charger_lead_unplugged_confirmed`` defaults to False. Only the
        exact value True lets an EXIT_INDOOR leg start. A truthy 1 or
        "yes" is not a confirmation.
        """
        try:
            if isinstance(route_dict_or_path, (str, Path)):
                route = load_route_v2(route_dict_or_path)
            else:
                route = parse_route_v2(route_dict_or_path)
        except RouteSchemaError as exc:
            return False, str(exc)
        block = self._route_provisional_block()
        if block is not None:
            return False, block
        mission = RouteMission(route)
        status = mission.snapshot()
        status["active"] = False
        status["pending_request"] = RouteMissionRequest.START.value
        with self._route_lock:
            # Never swap the object the control thread is already ticking.
            # An overwrite let that thread apply one more action from the
            # mission it had read, after this one had taken its place.
            live = self._route_mission
            if live is not None and live.state in (
                RouteMissionState.RUNNING,
                RouteMissionState.PAUSED,
            ):
                return False, "route_already_active"
            self._route_mission = mission
            self._route_request = RouteMissionRequest.START
            self._route_pause_note = None
            self._route_charger_confirmed = charger_lead_unplugged_confirmed is True
            self._route_status = status
        return True, "queued"

    def pause_route_mission(self, reason: str = "operator_pause") -> tuple[bool, str]:
        """Queue PAUSE. Applied on the next tick. Never refused for E-STOP."""
        note = str(reason or "operator_pause")
        with self._route_lock:
            if self._route_mission is None:
                return False, "no_route"
            self._route_request = RouteMissionRequest.PAUSE
            self._route_pause_note = note
        return True, "queued"

    def resume_route_mission(self) -> tuple[bool, str]:
        """Queue RESUME. Refused here when a start gate is already closed."""
        block = self._route_provisional_block()
        if block is not None:
            return False, block
        with self._route_lock:
            if self._route_mission is None:
                return False, "no_route"
            self._route_request = RouteMissionRequest.RESUME
            self._route_pause_note = None
        return True, "queued"

    def operator_go_route_mission(self) -> tuple[bool, str]:
        """Queue OPERATOR_GO for a gate leg that is waiting. Web thread.

        The control thread still applies the mission's own gates. This does
        not write a motor byte.
        """
        with self._route_lock:
            if self._route_mission is None:
                return False, "no_route"
            self._route_request = RouteMissionRequest.OPERATOR_GO
            self._route_pause_note = None
        return True, "queued"

    def stop_route_mission(self) -> tuple[bool, str]:
        """Queue CANCEL. Always accepted when a route exists."""
        with self._route_lock:
            if self._route_mission is None:
                return False, "no_route"
            self._route_request = RouteMissionRequest.CANCEL
            self._route_pause_note = None
        return True, "queued"

    def get_route_mission_status(self) -> dict:
        """JSON-safe snapshot for the web thread. Never raises."""
        with self._route_lock:
            status = dict(self._route_status)
        status["mode"] = self._mode
        status["armed"] = bool(self._safety_state.is_armed)
        status["active"] = bool(status.get("active"))
        status.update(self._detour_status)
        return status

    def _route_queue_gate(self, req: GatePassRequest) -> None:
        """Queue a gate request from the control thread. A CANCEL sticks."""
        with self._gate_pass_lock:
            if self._gate_pass_pending is GatePassRequest.CANCEL and req is not GatePassRequest.CANCEL:
                return
            self._gate_pass_pending = req
            self._gate_pass_pending_overhead = False

    def _route_start_waypoint(self, payload: dict) -> Optional[str]:
        """Install one DRIVE_RTK leg and enter WAYPOINT_NAV. Block reason or None.

        Writes the segment waypoints, arrive heading, speed cap, arrival
        radius and the configured RTK / blocked timeouts, then uses the
        normal activation gate. A refusal restores the previous mission.
        """
        nav = self._waypoint_nav
        if nav is None:
            return "waypoint_nav_unavailable"
        raw = payload.get("waypoints") or []
        if not isinstance(raw, list) or not raw:
            return "no_waypoints"
        waypoints = [
            Waypoint(
                lat=float(wp["lat"]),
                lon=float(wp["lon"]),
                name=str(wp.get("name") or ""),
            )
            for wp in raw
        ]
        snapshot = nav.snapshot_mission()
        saved_speed = nav._cfg.cruise_speed_byte
        saved_radius = nav._cfg.arrival_radius_m
        saved_timeouts = (nav._cfg.rtk_lost_timeout_s, nav._cfg.blocked_timeout_s)
        cfg = getattr(config, "waypoint_nav", None)
        try:
            speed = payload.get("max_speed_byte")
            if speed is not None:
                nav._cfg.cruise_speed_byte = int(speed)
            radius = payload.get("arrival_radius_m")
            if radius is not None:
                nav._cfg.arrival_radius_m = float(radius)
            nav._cfg.rtk_lost_timeout_s = _route_leg_timeout(
                getattr(cfg, "rtk_lost_timeout_s", saved_timeouts[0]),
                ROUTE_LEG_RTK_LOST_TIMEOUT_S,
            )
            nav._cfg.blocked_timeout_s = _route_leg_timeout(
                getattr(cfg, "blocked_timeout_s", saved_timeouts[1]),
                ROUTE_LEG_BLOCKED_TIMEOUT_S,
            )
            arrive = payload.get("arrive_heading_deg")
            nav.set_waypoints(waypoints, arrive_heading_deg=arrive)
            self._route_waypoint_handoff = True
            blocked = self.activate_waypoint_nav()
        except Exception:
            nav.restore_mission(snapshot)
            nav._cfg.cruise_speed_byte = saved_speed
            nav._cfg.arrival_radius_m = saved_radius
            nav._cfg.rtk_lost_timeout_s, nav._cfg.blocked_timeout_s = saved_timeouts
            raise
        finally:
            self._route_waypoint_handoff = False
        if blocked is not None:
            nav.restore_mission(snapshot)
            nav._cfg.cruise_speed_byte = saved_speed
            nav._cfg.arrival_radius_m = saved_radius
            nav._cfg.rtk_lost_timeout_s, nav._cfg.blocked_timeout_s = saved_timeouts
            self._route_nav_live = False
            _logger.warning("route WAYPOINT_NAV refused: %s", blocked)
            return blocked
        self._route_nav_live = True
        return None

    def _route_hold_allowed(self) -> bool:
        """HOLD stays autonomous only while the operator still owns an armed robot."""
        if self._calibration_mode or not self._safety_state.is_armed:
            return False
        if self._operator_estop_latched():
            return False
        return True

    def _route_supervisor_failed(self, mission, telemetry: dict) -> None:
        """Pause a route after an unexpected supervisor error and hold neutral.

        Never raises. The control tick goes on and writes v=0, yaw=0.
        """
        self._route_nav_live = False
        self._route_force_hold = True
        self._route_waypoint_handoff = False
        try:
            self._hold_slew_at_neutral(time.monotonic())
        except Exception:
            _logger.exception("route supervisor failed to pin the slew")
        try:
            state = mission.state if mission is not None else None
        except Exception:
            state = None
        if state in (
            RouteMissionState.IDLE,
            RouteMissionState.RUNNING,
            RouteMissionState.PAUSED,
        ):
            try:
                mission._pause("supervisor_error")
            except Exception:
                _logger.exception("route supervisor could not pause; aborting")
                try:
                    mission._abort("supervisor_error")
                except Exception:
                    _logger.exception("route supervisor could not abort")
        status: dict = {"pause_reason": "supervisor_error", "state": "PAUSED"}
        try:
            status = dict(mission.snapshot())
        except Exception:
            _logger.exception("route supervisor status unreadable")
        try:
            status["active"] = mission.state in (
                RouteMissionState.RUNNING,
                RouteMissionState.PAUSED,
            )
        except Exception:
            status["active"] = True
        status["pending_request"] = None
        if not status.get("pause_reason") and not status.get("abort_reason"):
            status["pause_reason"] = "supervisor_error"
        try:
            status.update(self._route_world_flags())
        except Exception:
            pass
        try:
            self._publish_route_status(status)
        except Exception:
            _logger.exception("route supervisor could not publish status")
        telemetry["route_mission"] = status

    def set_route_bev(
        self,
        free_lane_m: float,
        forward_clear_m: float,
        overhead_clearance_m: float,
        stamp_mono_s: Optional[float] = None,
        *,
        detour_cells=None,
        detour_heights_m=None,
        living_ranges_m=(),
        robot_cross_m: Optional[float] = None,
    ) -> None:
        """BEV clearance for an indoor or lock-run leg. Control thread.

        The leg controllers fail closed without a fresh overhead measurement.
        This does not command the tracks.

        ``detour_cells`` (optional) is the rolling detour grid for a
        WAYPOINT_NAV leg, shaped ``detour_grid_config``: +x right of the
        nominal centerline, +z forward of the camera, rows from
        ``DETOUR_GRID_Z_MIN_M`` (behind the lens) to 6 m. ``robot_cross_m``
        is the camera's cross-track in that frame; None lets the controller
        dead-reckon it from the detour start. ``living_ranges_m`` are extra
        person/animal ranges. Without a grid no detour runs.
        """
        try:
            stamp = float(time.monotonic() if stamp_mono_s is None else stamp_mono_s)
        except (TypeError, ValueError):
            stamp = float("nan")
        sample = {
            "free_lane_m": free_lane_m,
            "forward_clear_m": forward_clear_m,
            "overhead_clearance_m": overhead_clearance_m,
            "stamp": stamp,
            "detour_cells": detour_cells,
            "detour_heights_m": detour_heights_m,
            "living_ranges_m": tuple(living_ranges_m or ()),
            "robot_cross_m": robot_cross_m,
        }
        with self._sense_lock:
            self._route_bev = sample

    @property
    def detour_grid_config(self) -> LocalDetourConfig:
        """Grid geometry a BEV producer must match for ``detour_cells``."""
        return self._detour_planner.cfg

    def set_bridge_depth(
        self,
        depth_u16,
        intrinsics=None,
        dx: float = 0.0,
        timestamp_s: Optional[float] = None,
        pose=None,
    ) -> None:
        """Latest depth frame for BridgeSupportAnalyzer. None clears it.

        ``timestamp_s`` defaults to ``time.monotonic()``. The control tick
        compares it with its own clock. A frame older than
        ``bridge_depth_max_age_s`` is not reused. The analyzer judges the
        deck. It does not command the tracks.
        """
        if timestamp_s is None:
            stamp = time.monotonic()
        else:
            try:
                stamp = float(timestamp_s)
            except (TypeError, ValueError):
                stamp = float("nan")
        with self._sense_lock:
            if depth_u16 is None:
                self._bridge_depth = None
                self._bridge_depth_ts = None
                # Drop the verdict with the frame. A later tick must not
                # keep driving on a SAFE that no longer has a sample.
                self._bridge_verdict = None
                return
            self._bridge_depth_ts = stamp
            self._bridge_depth = {
                "depth": depth_u16,
                "intrinsics": intrinsics,
                "dx": dx,
                "timestamp_s": stamp,
                "pose": pose,
            }

    def _route_segment_type(self) -> Optional[str]:
        mission = self._route_mission
        if mission is None:
            return None
        try:
            seg = mission._segment()
        except Exception:
            return None
        if seg is None:
            return None
        return str(getattr(seg, "type", "") or "") or None

    def _route_note_odometry(self, mono_now: float) -> float:
        """Integrate wheel speed into a cumulative distance. Returns the step."""
        prev = self._route_odom_mono
        self._route_odom_mono = mono_now
        speed = self._actual_speed_mps
        if prev is None or speed is None:
            return 0.0
        try:
            dt = float(mono_now) - float(prev)
            spd = float(speed)
        except (TypeError, ValueError):
            return 0.0
        if not math.isfinite(dt) or dt < 0.0 or dt > 1.0 or not math.isfinite(spd):
            return 0.0
        self._route_odom_m += spd * dt
        return spd * dt

    def _route_heading(self, mono_now: float) -> tuple[Optional[float], bool]:
        imu = self._imu_compensator
        if imu is None:
            return None, False
        fresh = False
        age_fn = getattr(imu, "heading_age_s", None)
        if callable(age_fn):
            try:
                age = float(age_fn(mono_now))
                fresh = math.isfinite(age) and 0.0 <= age <= 0.5
            except Exception:
                fresh = False
        try:
            heading = float(imu.get_heading_deg())
        except Exception:
            return None, False
        if not math.isfinite(heading):
            return None, False
        return heading, fresh

    def _route_gps_view(self, mono_now: float) -> tuple[Optional[int], bool, Optional[float], Optional[float], Optional[float]]:
        """(fix quality, fresh, epoch, cog deg, speed m/s)."""
        gps = self._gps_reading
        if gps is None:
            return None, False, None, None, None
        fresh = False
        try:
            age = float(mono_now) - float(gps.timestamp)
            fresh = math.isfinite(age) and 0.0 <= age <= 1.0
        except (TypeError, ValueError):
            fresh = False
        cog = getattr(gps, "cog_deg", None)
        sog = getattr(gps, "sog_mps", None)
        try:
            epoch = float(gps.timestamp)
        except (TypeError, ValueError):
            epoch = None
        return gps.fix_quality, fresh, epoch, cog, sog

    def _route_bev_tuple(self) -> tuple:
        with self._sense_lock:
            bev = self._route_bev if isinstance(self._route_bev, dict) else {}
            bev = dict(bev)
        return (
            bev.get("stamp"),
            bev.get("free_lane_m"),
            bev.get("forward_clear_m"),
            bev.get("overhead_clearance_m"),
        )

    def _bridge_depth_is_stale(self, ts: Optional[float], now: float) -> bool:
        """True when ``ts`` is not a fresh sample on the control tick's clock."""
        try:
            stamp = float(ts)
            current = float(now)
            limit = float(self.bridge_depth_max_age_s)
        except (TypeError, ValueError):
            return True
        if not math.isfinite(stamp) or not math.isfinite(current) or not math.isfinite(limit):
            return True
        age = current - stamp
        if age < 0.0:
            return True
        return age > limit

    def _refresh_bridge_verdict(self, now: float) -> None:
        """Run the analyzer when a bridge leg is current. Fail closed.

        ``now`` is the control tick's clock (``time.monotonic()`` in
        ``process``, or the simulated clock when that is patched). A stored
        frame older than ``bridge_depth_max_age_s`` becomes
        ``STOP_UNSUPPORTED``. It is not analyzed and its old SAFE is not kept.
        """
        on_bridge = self._mode == BRIDGE_CROSS or self._route_segment_type() == BRIDGE_CROSS
        with self._sense_lock:
            frame = self._bridge_depth
            ts = self._bridge_depth_ts
            if isinstance(frame, dict):
                frame = dict(frame)
        if not on_bridge or not isinstance(frame, dict):
            # No sample. Do not keep a previous SAFE.
            with self._sense_lock:
                self._bridge_verdict = None
            return
        depth = frame.get("depth")
        if depth is None or self._bridge_depth_is_stale(ts, now):
            with self._sense_lock:
                self._bridge_verdict = "STOP_UNSUPPORTED"
            return
        if self._bridge_analyzer is None:
            self._bridge_analyzer = BridgeSupportAnalyzer()
        intr = frame.get("intrinsics") or OAK_D_LITE_INTRINSICS
        try:
            dx = float(frame.get("dx") or 0.0)
        except (TypeError, ValueError):
            dx = 0.0
        try:
            _grid, report = self._bridge_analyzer.step(
                depth, intr, pose=frame.get("pose"), dx=dx, dy=0.0, dyaw=0.0,
            )
            verdict = getattr(report, "verdict", None)
            verdict_s = verdict.value if hasattr(verdict, "value") else str(verdict or "")
        except Exception:
            _logger.exception("bridge support analyzer failed; stopping the deck leg")
            verdict_s = "STOP_UNSUPPORTED"
        with self._sense_lock:
            self._bridge_verdict = verdict_s

    def _advance_route_legs(self, mono_now: float) -> None:
        """Tick a leg that is already running. A START ticks itself once."""
        if self._calibration_mode or self._route_force_hold:
            return
        if not self._safety_state.is_armed:
            return
        if self._local_path is not None and self._mode in (EXIT_INDOOR, ENTER_INDOOR):
            self._tick_local(mono_now, None)
        elif self._lock_run is not None and self._mode == LOCK_RUN:
            self._tick_lock(mono_now, None)

    def _tick_local(self, mono_now: float, request: Optional[LegRequest]) -> None:
        ctrl = self._local_path
        if ctrl is None:
            return
        heading, fresh = self._route_heading(mono_now)
        stamp, lane, fwd, over = self._route_bev_tuple()
        try:
            self._local_out = ctrl.tick(LocalPathInput(
                now=mono_now,
                request=request,
                charger_lead_unplugged_confirmed=self._route_charger_confirmed is True,
                person_hold_active=bool(self._person_stop_hold_active),
                odom_distance_m=self._route_odom_m,
                odom_stamp=self._route_odom_mono,
                heading_deg=heading,
                heading_fresh=fresh,
                bev_stamp=stamp,
                free_lane_m=lane,
                forward_clear_m=fwd,
                overhead_clearance_m=over,
            ))
        except Exception:
            _logger.exception("local path tick failed")
            self._local_out = None

    def _tick_lock(self, mono_now: float, request: Optional[LegRequest]) -> None:
        ctrl = self._lock_run
        if ctrl is None:
            return
        heading, fresh = self._route_heading(mono_now)
        stamp, lane, fwd, over = self._route_bev_tuple()
        fix, gps_fresh, epoch, cog, sog = self._route_gps_view(mono_now)
        aligner = self._gps_heading_aligner
        locked = bool(aligner is not None and getattr(aligner, "locked", False))
        try:
            self._lock_out = ctrl.tick(LockRunInput(
                now=mono_now,
                request=request,
                person_hold_active=bool(self._person_stop_hold_active),
                rtk_fix=fix,
                gps_fresh=gps_fresh,
                gps_epoch=epoch,
                gps_speed_mps=sog,
                gps_cog_deg=cog,
                heading_locked=locked,
                odom_distance_m=self._route_odom_m,
                odom_stamp=self._route_odom_mono,
                heading_deg=heading,
                heading_fresh=fresh,
                bev_stamp=stamp,
                free_lane_m=lane,
                forward_clear_m=fwd,
                overhead_clearance_m=over,
            ))
        except Exception:
            _logger.exception("lock run tick failed")
            self._lock_out = None

    def _clear_bridge_sense(self) -> None:
        """Drop the deck frame and its verdict.

        Called when a bridge leg starts, ends, pauses or aborts, and whenever
        the other route legs are dropped. The next tick needs a new frame.
        """
        with self._sense_lock:
            self._bridge_depth = None
            self._bridge_depth_ts = None
            self._bridge_verdict = None

    def _drop_route_legs(self) -> None:
        self._local_path = None
        self._local_out = None
        self._lock_run = None
        self._lock_out = None
        self._bridge_completed = False
        self._bridge_travelled = 0.0
        self._bridge_distance_m = None
        self._bridge_heading = None
        self._bridge_contract_ok = True
        self._clear_bridge_sense()

    def _route_start_local(self, payload: dict, mono_now: float) -> None:
        """Install one indoor leg and enter its mode. No motor bytes."""
        self._clear_bridge_sense()
        kind = str(payload.get("kind") or "")
        self._lock_run = None
        self._lock_out = None
        self._route_nav_live = False
        self._bridge_completed = False
        try:
            pts = payload.get("path_xy") or []
            waypoints = tuple((float(p[0]), float(p[1])) for p in pts)
            plan = LocalPathPlan(
                kind=kind,
                distance_m=float(payload["distance_m"]),
                heading_deg=float(payload["heading_deg"]),
                waypoints=waypoints,
            )
            self._local_path = LocalPathController(plan)
        except Exception:
            _logger.exception("route indoor leg refused at construction")
            self._local_path = None
            self._local_out = None
            return
        # The mode changes on this tick, before the command, so the boundary
        # is not a MANUAL hop. A refused start stays in the mode at v=0 and
        # the mission pauses on the abort it reports next tick.
        self._mode = kind
        self._tick_local(mono_now, LegRequest.START)

    def _route_start_lock(self, payload: dict, mono_now: float) -> None:
        """Install the lock run. Displacement lock stays off. No motor bytes."""
        self._clear_bridge_sense()
        self._local_path = None
        self._local_out = None
        self._route_nav_live = False
        self._bridge_completed = False
        # The payload forces the flag off. Anything else is a violation the
        # mission pauses on, and this leg will not enable the displacement lock.
        self._lock_displacement_violation = payload.get("displacement_lock_enabled") is not False
        self._lock_run = LockRunController()
        self._mode = LOCK_RUN
        self._tick_lock(mono_now, LegRequest.START)

    def _bridge_distance_ok(self) -> bool:
        """True only for a finite length the deck creep is allowed to finish."""
        dist = self._bridge_distance_m
        try:
            value = float(dist)
        except (TypeError, ValueError):
            return False
        return math.isfinite(value) and value > 0.0

    def _route_start_bridge(self, payload: dict, mono_now: float) -> None:
        """Enter BRIDGE_CROSS. Detour and in-place pivot stay off."""
        entered = self._mode != BRIDGE_CROSS
        self._local_path = None
        self._local_out = None
        self._lock_run = None
        self._lock_out = None
        self._route_nav_live = False
        self._bridge_completed = False
        self._bridge_travelled = 0.0
        self._bridge_heading = None
        # The frame that justified the start is not kept. The next tick needs
        # a new one, so a SAFE from the previous leg cannot creep this one.
        self._clear_bridge_sense()
        dist = payload.get("distance_m")
        try:
            self._bridge_distance_m = float(dist) if dist is not None else None
        except (TypeError, ValueError):
            self._bridge_distance_m = None
        self._bridge_contract_ok = (
            payload.get("detour_allowed") is False
            and payload.get("allow_in_place_pivot") is False
        )
        if payload.get("detour_allowed") is True:
            self._bridge_detour = True
        if payload.get("allow_in_place_pivot") is True:
            self._bridge_pivot = True
        heading, fresh = self._route_heading(mono_now)
        if fresh:
            self._bridge_heading = heading
        self._mode = BRIDGE_CROSS
        if entered:
            # The previous leg may have been an opposite-track slew. Pin
            # neutral before this tick's limiter so that pivot cannot ramp
            # onto the deck. The release still ramps (seen_non_neutral).
            self._hold_slew_at_neutral(mono_now)

    def _apply_route_action(self, action: Optional[str], payload: dict, mono_now: float) -> None:
        """Carry out one supervisor action. No motor bytes."""
        if action == ACTION_HOLD_AUTONOMOUS:
            self._route_force_hold = True
            self._route_nav_live = False
            self._reset_detour("route_hold")
            self._clear_bridge_sense()
            if self._route_hold_allowed() and self._mode == "MANUAL":
                self._mode = "GATE_PASS"
            return
        self._route_force_hold = False
        if action == ACTION_STOP_TO_MANUAL:
            # The route ended or was aborted: no leg is left to guard. The
            # latch itself stays as the report until the next start.
            self._detour_arrival_guard = False
            self._route_nav_live = False
            self._drop_route_legs()
            self._reset_detour("route_stop")
            if self._mode != "MANUAL":
                self._mode = "MANUAL"
            return
        if action in _ROUTE_START_ACTIONS and action != ACTION_START_WAYPOINT_NAV:
            # A fresh route START whose first leg is not a drive. A drive leg
            # clears the latch in activate_waypoint_nav, and only if it starts.
            self._detour_stranded = None
        if action == ACTION_START_WAYPOINT_NAV:
            self._drop_route_legs()
            self._reset_detour("segment_start")
            self._route_start_waypoint(payload or {})
            return
        if action == ACTION_START_LOCAL_PATH:
            self._route_start_local(payload or {}, mono_now)
            return
        if action == ACTION_START_LOCK_RUN:
            self._route_start_lock(payload or {}, mono_now)
            return
        if action == ACTION_START_BRIDGE_CROSS:
            self._route_start_bridge(payload or {}, mono_now)
            return
        if action == ACTION_START_GATE_WATCH:
            self._route_nav_live = False
            self._drop_route_legs()
            self._mode = "GATE_PASS"
            self._route_queue_gate(GatePassRequest.WATCH)
            return
        if action == ACTION_START_GATE_ALREADY_OPEN:
            self._route_nav_live = False
            self._drop_route_legs()
            self._mode = "GATE_PASS"
            self._route_queue_gate(GatePassRequest.ALREADY_OPEN)
            return
        if action == ACTION_SEND_GATE_GO:
            self._route_queue_gate(GatePassRequest.GO)
            return

    def _tick_and_apply_route(
        self,
        telemetry: dict,
        mono_now: float,
        rc_live: bool,
        sticks_neutral: bool,
    ) -> None:
        """One supervisor tick. No-op when no route has been started."""
        with self._route_lock:
            mission = self._route_mission
            req = self._route_request
            note = self._route_pause_note
            self._route_request = None
            self._route_pause_note = None
        if mission is None:
            return
        try:
            odom_step = self._route_note_odometry(mono_now)
            if (
                self._mode == BRIDGE_CROSS
                and self._bridge_verdict == "SAFE"
                and not self._route_force_hold
                and self._bridge_contract_ok
            ):
                self._bridge_travelled += max(0.0, odom_step)
                dist = self._bridge_distance_m
                if dist is not None and self._bridge_travelled >= float(dist) - _BRIDGE_ARRIVE_M:
                    self._bridge_completed = True
            self._refresh_bridge_verdict(mono_now)
            self._advance_route_legs(mono_now)
            nav = self._waypoint_nav
            gp_status = self._gate_pass_status if isinstance(self._gate_pass_status, dict) else {}
            try:
                gate_state = self._gate_pass.state.value
            except Exception:
                gate_state = str(gp_status.get("state") or "IDLE")
            exit_reason = getattr(self._gate_pass, "_exit_reason", None)
            if not exit_reason:
                exit_reason = gp_status.get("exit_reason")
            local_state = "IDLE"
            local_exit = None
            if self._local_out is not None:
                local_state = str(getattr(self._local_out.state, "value", self._local_out.state))
                local_exit = self._local_out.exit_reason or self._local_out.hold_reason
            lock_state = "IDLE"
            lock_exit = None
            lock_locked = False
            if self._lock_out is not None:
                lock_state = str(getattr(self._lock_out.state, "value", self._lock_out.state))
                lock_exit = self._lock_out.exit_reason or self._lock_out.hold_reason
                lock_locked = bool(getattr(self._lock_out, "state", None) and lock_state == "COMPLETE")
            aligner = self._gps_heading_aligner
            if aligner is not None and bool(getattr(aligner, "locked", False)):
                lock_locked = True
            # Read, then clear, so a pivot or detour reported by the previous
            # command pauses this tick. The leg controllers never set these
            # to True: the bridge contract forces both off.
            bridge_pivot = bool(self._bridge_pivot)
            bridge_detour = bool(self._bridge_detour) or not self._bridge_contract_ok
            self._bridge_pivot = False
            self._bridge_detour = False
            displacement_flag = False
            if self._lock_displacement_violation:
                displacement_flag = True
            elif self._lock_out is not None and self._lock_out.displacement_lock_enabled is True:
                displacement_flag = True
            with self._route_lock:
                charger_ok = self._route_charger_confirmed is True
            inp = RouteMissionInput(
                now=mono_now,
                request=req,
                armed=bool(self._safety_state.is_armed),
                rc_live=bool(rc_live),
                sticks_neutral=bool(sticks_neutral),
                phone_estop=self._operator_estop_latched(),
                charger_inhibit=bool(self._charger_inhibit),
                pack_guard_block=self._pack_guard_block is not None,
                person_hold_active=bool(self._person_stop_hold_active),
                active_mode=self._mode,
                waypoint_completed=bool(nav is not None and nav.completed),
                waypoint_timed_out_reason=getattr(nav, "timed_out_reason", None) if nav is not None else None,
                gate_pass_state=gate_state,
                gate_pass_exit_reason=exit_reason if isinstance(exit_reason, str) else None,
                gate_pass_open_and_clear=bool(gp_status.get("open_and_clear")),
                charger_lead_unplugged_confirmed=charger_ok,
                local_path_state=local_state,
                local_path_exit_reason=local_exit if isinstance(local_exit, str) else None,
                lock_run_state=lock_state,
                lock_run_exit_reason=lock_exit if isinstance(lock_exit, str) else None,
                lock_run_heading_locked=bool(lock_locked),
                displacement_lock_enabled=True if displacement_flag else False,
                bridge_verdict=self._bridge_verdict,
                bridge_completed=bool(self._bridge_completed),
                bridge_pivot=bridge_pivot,
                bridge_detour=bridge_detour,
                detour_off_centreline=self._detour_stranded is not None,
            )
            out = mission.tick(inp)
            self._apply_route_action(out.action, out.action_payload, mono_now)
            status = dict(out.status)
            status["active"] = mission.state in (
                RouteMissionState.RUNNING,
                RouteMissionState.PAUSED,
            )
            status["pending_request"] = None
            if note:
                status["pause_request_reason"] = note
            status.update(self._route_world_flags())
            self._publish_route_status(status)
            telemetry["route_mission"] = status
            if out.action not in (None, ACTION_HOLD_AUTONOMOUS):
                _logger.warning(
                    "route %s %s segment %s (%s)",
                    out.state.value,
                    out.action,
                    out.segment_id,
                    out.pause_reason or out.abort_reason or "",
                )
        except Exception:
            # A bug in the supervisor must not kill process() and leave the
            # last VESC command running. Pause, hold neutral, keep going.
            _logger.exception("route supervisor failed; holding neutral")
            self._route_supervisor_failed(mission, telemetry)

    # -- Gate pass (docs/gate_pass_design.md) ---------------------------------

    _GATE_PASS_WATCH_STATES = (
        GatePassState.WATCHING_CLOSED,
        GatePassState.WATCHING_OPEN,
        GatePassState.CONFIRM_OPEN,
    )
    # A start request waits this long at most for the first analysis.
    GATE_PASS_WARMUP_S = 1.5
    # RC stick override filtering for Gate Pass (2026-12-13 field finding:
    # the Nano RC reader can dip all PWM channels by ~25-55 us for a single
    # 20 ms frame when loop() snapshots pins during simultaneous rising edges).
    # Deflections beyond GATE_PASS_STICK_INSTANT_US (or any non-neutral phone
    # command) still abort immediately on tick 1; small deflections between
    # auto_disarm_stick_deadband_us (25 us) and GATE_PASS_STICK_INSTANT_US
    # must persist for GATE_PASS_STICK_DEBOUNCE_S before breaking neutral.
    GATE_PASS_STICK_INSTANT_US = 100
    GATE_PASS_STICK_DEBOUNCE_S = 0.10

    @staticmethod
    def _gate_pass_idle_status() -> dict:
        return {
            "state": GatePassState.IDLE.value,
            "gap_status": None,
            "clear_width_m": None,
            "center_x_m": None,
            "gate_z_m": None,
            "blocked_reason": None,
            "lane_valid_frac": None,
            "exit_reason": None,
            "seen_closed": False,
            "open_and_clear": False,
            "refused": None,
            "refused_detail": None,
            "go_block": None,
            "rail_count": None,
            "last_result": None,
            "go_allowed": False,
            "warming": False,
            "overhead_clear": False,
            "pose_source": None,
            "pose_tilt_deg": None,
            "bev_ms": None,
            "travel_m": None,
            "commit_d_m": None,
            "reposition_verdict": None,
            "reposition_reason": None,
            "reposition_lateral_m": None,
        }

    def _gate_pass_start_refusal(self) -> Optional[str]:
        """Provisional start check on the web thread. The module re-checks
        every start gate on the control tick that applies the request."""
        if not self._gate_pass_enabled:
            return "disabled"
        if not self._safety_state.is_armed:
            return "disarm"
        if self._calibration_mode:
            return "mode_change"
        if self._mode != "MANUAL":
            return "mode_change"
        if self._operator_estop_latched():
            return "phone_estop"
        if self._gate_pass.state is not GatePassState.IDLE or self._gate_pass_start_req is not None:
            return "busy"
        return None

    def _gate_pass_queue(self, req: GatePassRequest, overhead_clear: bool = False) -> tuple[bool, str]:
        with self._gate_pass_lock:
            # A queued CANCEL is never overwritten by a later request.
            if self._gate_pass_pending is GatePassRequest.CANCEL and req is not GatePassRequest.CANCEL:
                return False, "cancel_pending"
            self._gate_pass_pending = req
            self._gate_pass_pending_overhead = (
                req is GatePassRequest.ALREADY_OPEN and overhead_clear is True
            )
        return True, "queued"

    def request_gate_pass_watch(self) -> tuple[bool, str]:
        """WATCH GATE (watch-for-open, the default). Web thread; queued.

        Returns a provisional (ok, reason): the control thread applies the
        request on its next tick and the module checks every start gate.
        """
        reason = self._gate_pass_start_refusal()
        if reason is not None:
            return False, reason
        return self._gate_pass_queue(GatePassRequest.WATCH)

    def request_gate_pass_already_open(self, overhead_clear: bool = False) -> tuple[bool, str]:
        """ALREADY OPEN, step 1 of 2: CONFIRM_OPEN. Never drives by itself.

        ``overhead_clear`` exactly True: the operator looked, and no wire,
        rope or branch hangs across the opening at mast height. For this pass
        only, sky smear above ``overhead_clear_min_height_m`` does not block.
        """
        reason = self._gate_pass_start_refusal()
        if reason is not None:
            return False, reason
        return self._gate_pass_queue(GatePassRequest.ALREADY_OPEN, overhead_clear)

    def request_gate_pass_confirm_open(self) -> tuple[bool, str]:
        """GO, step 2 of 2: honoured only in CONFIRM_OPEN with the gap OPEN
        and clear (the module refuses it otherwise, and a GO on the same
        tick as any abort condition loses to the abort)."""
        if not self._gate_pass_enabled:
            return False, "disabled"
        if not self._safety_state.is_armed:
            return False, "disarm"
        if self._gate_pass.state is not GatePassState.CONFIRM_OPEN:
            return False, "not_confirm_open"
        with self._gate_pass_lock:
            open_now = bool(self._gate_pass_status.get("open_and_clear"))
            go_block = self._gate_pass_status.get("go_block")
        if not open_now:
            return False, "not_open"
        if go_block:
            # The module would refuse it on the next tick (a person or animal
            # in the clear cone, the clear dwell): say why now. The words are
            # in the status (go_block); describe_refusal() turns this code
            # into them.
            return False, "go_blocked"
        return self._gate_pass_queue(GatePassRequest.GO)

    def request_gate_pass_cancel(self) -> tuple[bool, str]:
        """STOP / CANCEL. Always accepted; applied on the next tick."""
        return self._gate_pass_queue(GatePassRequest.CANCEL)

    def get_gate_pass_status(self) -> dict:
        """JSON-safe status snapshot for the web thread and the SSE."""
        with self._gate_pass_lock:
            st = dict(self._gate_pass_status)
        st["enabled"] = self._gate_pass_enabled
        st["mode"] = self._mode
        st["armed"] = bool(self._safety_state.is_armed)
        return st

    @property
    def gate_pass_module_config(self):
        """The module GatePassConfig (config.gate_pass geometry applied)."""
        return self._gate_pass_cfg

    @property
    def gate_pass_engaged(self) -> bool:
        """True while a request, a watch or a pass needs the vision inputs."""
        return (
            self._gate_pass.state is not GatePassState.IDLE
            or self._gate_pass_start_req is not None
            or self._gate_pass_pending is not None
        )

    @property
    def route_mission_active(self) -> bool:
        """True while a route is RUNNING or PAUSED.

        main.py uses this so PersonStopHold is fed during a DRIVE_RTK leg,
        when gate_pass_engaged is false. A hold pauses the route; clearing
        the hold does not resume it.
        """
        return self._route_owns_mode()

    def needs_person_stop_hold_feed(self) -> bool:
        """Whether this tick must refresh PersonStopHold before process().

        Gate pass, a live route, or a START still queued (that tick begins
        the drive, so the hold has to be current before it).
        """
        if self.gate_pass_engaged or self.route_mission_active:
            return True
        mission = self._route_mission
        return (
            mission is not None
            and self._route_request is RouteMissionRequest.START
        )

    def gate_pass_rail_lane(self) -> Optional[tuple[float, float, float]]:
        """The frozen surveyed lane for the COMMITTING rail check
        (OakDepthReader.set_gate_pass_request rail_lane, main.py)."""
        return self._gate_pass.commit_rail_lane

    @property
    def gate_pass_overhead_clear(self) -> bool:
        """The operator's "no wire above" for the running pass (main.py)."""
        return self._gate_pass_overhead_clear and (
            self._gate_pass_start_req is GatePassRequest.ALREADY_OPEN
            or self._gate_pass.state is not GatePassState.IDLE
        )

    def gate_pass_reader_request(self) -> tuple[bool, Optional[float], Optional[float]]:
        """(active, search_hint_m, committed_distance_m) for
        OakDepthReader.set_gate_pass_request, written every tick by main.py.
        Active while a start warms up, a watch runs or the pass owns the
        motors (SURVEY, AIM, COMMITTING)."""
        gp = self._gate_pass
        active = (
            self._gate_pass_start_req is not None
            or gp.state in self._GATE_PASS_WATCH_STATES
            or gp.is_driving
        )
        if not active:
            return False, None, None
        return True, gp.gate_search_hint_m, gp.committed_remaining_m

    def set_gate_pass_analysis(self, result: Optional[dict]) -> None:
        """Latest OakDepthReader.get_gate_pass_analysis() (main.py, each tick)."""
        self._gate_pass_result = result if isinstance(result, dict) else None

    def set_stop_tier_detections(self, detections) -> None:
        """Stop-tier detections (persons and stop-tier animals) for the gate
        pass person-clear rule: objects with ``label_name``/``z_m`` (and
        ``depth_status``). A range that is not a positive finite number, or
        a depth status other than "ok", is unknown (blocks)."""
        out = []
        for d in detections or ():
            z = getattr(d, "z_m", None)
            try:
                zf = float(z)
            except (TypeError, ValueError):
                zf = float("nan")
            ok = math.isfinite(zf) and zf > 0.0 and getattr(d, "depth_status", "ok") == "ok"
            out.append(StopTierDet(label=str(getattr(d, "label_name", "?")), range_m=zf if ok else None))
        self._stop_tier_dets = tuple(out)

    def set_person_stop_hold_active(self, active: bool) -> None:
        """PersonStopHold active (main.py). The gate pass never writes it."""
        self._person_stop_hold_active = bool(active)

    def _gate_pass_publish(self, status: dict) -> None:
        with self._gate_pass_lock:
            self._gate_pass_status = status

    def _gate_pass_force_abort(self, reason: str, telemetry: Optional[dict]) -> None:
        """End a warming start, a watch or a pass from a controller-level
        exit (phone E-STOP, pack guard, RC stale, calibration). Mode MANUAL;
        the caller decides how the slew stops."""
        had_start = self._gate_pass_start_req is not None
        self._gate_pass_start_req = None
        self._gate_pass_overhead_clear = False
        self._gate_pass_warming_since = None
        ended = self._gate_pass.force_abort(reason)
        if self._mode == "GATE_PASS":
            self._mode = "MANUAL"
        self._gate_pass_heading_target_set = None
        if not (ended or had_start):
            return
        if telemetry is not None:
            telemetry["gate_pass_exit_reason"] = reason
        _logger.warning("GATE_PASS ended: %s; the sticks have control", reason)
        status = dict(self._gate_pass_status)
        status.update(state=GatePassState.ABORTED.value, exit_reason=reason,
                      last_result="ABORTED", go_allowed=False, warming=False)
        self._gate_pass_publish(status)

    def _gate_pass_sticks_neutral(
        self,
        rc: RCInputs,
        bt_override_bytes,
        mono_now: Optional[float] = None,
    ) -> bool:
        """RC sticks inside the neutral band and no phone drive command.

        A non-neutral phone command or a deliberate RC deflection beyond
        ``GATE_PASS_STICK_INSTANT_US`` breaks neutral immediately on tick 1.
        Small RC deflections between ``auto_disarm_stick_deadband_us`` and
        ``GATE_PASS_STICK_INSTANT_US`` must persist for
        ``GATE_PASS_STICK_DEBOUNCE_S`` so a single-frame Nano PWM dip does not
        abort Gate Pass.
        """
        if bt_override_bytes is not None:
            if tuple(int(b) for b in bt_override_bytes) != (CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE):
                self._gate_pass_stick_deflect_since = None
                return False
        if self._sticks_within_auto_disarm_deadband(rc):
            self._gate_pass_stick_deflect_since = None
            return True
        max_dev = max(
            abs(int(rc.ch1_us) - CENTER_PULSE_WIDTH_US),
            abs(int(rc.ch2_us) - CENTER_PULSE_WIDTH_US),
        )
        if max_dev > self.GATE_PASS_STICK_INSTANT_US or mono_now is None:
            self._gate_pass_stick_deflect_since = None
            return False
        if self._gate_pass_stick_deflect_since is None:
            self._gate_pass_stick_deflect_since = mono_now
            return True
        return (mono_now - self._gate_pass_stick_deflect_since) + 1e-9 < self.GATE_PASS_STICK_DEBOUNCE_S

    def _gate_pass_wheels(self, mono_now: float) -> tuple[Optional[float], Optional[float], float]:
        """(left_mps, right_mps, age_s) measured, wheel_ground_scale applied.

        None when either side has no plausible eRPM (stale VESC frames and
        the RPM plausibility gate null them). The age adds the per-motor
        STATUS frame ages to the time since the last poll (fail late)."""
        lr, rr = self._actual_left_rpm, self._actual_right_rpm
        if lr is None or rr is None or self._telem_last_valid <= 0.0:
            return None, None, float("inf")
        vc = getattr(config, "vesc", None)
        kw = dict(
            motor_poles=int(getattr(vc, "motor_poles", 14)),
            drive_gear_ratio=float(getattr(vc, "drive_gear_ratio", 1.0)),
            wheel_radius_m=float(getattr(vc, "wheel_radius_m", 0.085)),
            ground_speed_scale=float(getattr(vc, "wheel_ground_scale", 1.0)),
        )
        try:
            left = erpm_to_wheel_mps(float(lr), **kw)
            right = erpm_to_wheel_mps(float(rr), **kw)
        except (TypeError, ValueError):
            return None, None, float("inf")
        age = max(0.0, mono_now - self._telem_last_valid)
        status_ages = [a for a in (self._vesc_left_status_age_s, self._vesc_right_status_age_s)
                       if isinstance(a, (int, float))]
        if status_ages:
            age += max(0.0, max(float(a) for a in status_ages))
        return left, right, age

    def _gate_pass_heading(self, mono_now: float) -> tuple[Optional[float], float, bool, Optional[float]]:
        """(heading_deg raw IMU frame, age_s, valid, yaw_rate_dps)."""
        imu = self._imu_compensator
        if imu is None:
            return None, float("inf"), False, None
        try:
            st = imu.get_status()
            heading = float(st.heading_deg)
            yaw_rate = float(st.yaw_rate_dps)
            age = float(imu.heading_age_s(mono_now))
            valid = (
                not bool(getattr(st, "heading_stale", False))
                and self._imu_heading_valid_for_odometry(True)
            )
        except Exception:
            return None, float("inf"), False, None
        return heading, age, valid, yaw_rate

    def _gate_pass_commanded_mps(self) -> float:
        """Forward speed the slew limiter commanded last tick, in m/s at the
        creep scale (creep_v_cmd bytes = commit_speed_mps). The COMMITTING
        stall timer starts when this crosses stall_speed_mps."""
        cfg = self._gate_pass_cfg
        creep_l, creep_r = mix_to_bytes(
            cfg.creep_v_cmd, 0.0, deadband_byte=self._gate_pass_deadband,
            neutral=CENTER_OUTPUT_VALUE, half_range=127,
        )
        full = 0.5 * (creep_l + creep_r) - CENTER_OUTPUT_VALUE
        if full <= 0:
            return 0.0
        cur = 0.5 * (int(self._slew_last_left) + int(self._slew_last_right)) - CENTER_OUTPUT_VALUE
        return max(0.0, cfg.commit_speed_mps * cur / full)

    def _run_gate_pass(
        self,
        telemetry: dict,
        mono_now: float,
        rc: RCInputs,
        bt_override_bytes,
        rc_live: bool,
        mode_change: bool,
        sticks_neutral: Optional[bool] = None,
    ) -> Optional[GatePassOutput]:
        """One gate-pass tick, after every controller-level autonomy exit and
        before the command is computed. Sets the mode (GATE_PASS only while
        the module drives) and returns the module output, or None when idle.

        ``sticks_neutral`` is the already-debounced reading when the caller
        also fed the route supervisor this tick. Passing it avoids a second
        debounce update.
        """
        if sticks_neutral is None:
            neutral = self._gate_pass_sticks_neutral(rc, bt_override_bytes, mono_now)
        else:
            neutral = bool(sticks_neutral)
        if neutral:
            if self._gate_pass_sticks_neutral_since is None:
                self._gate_pass_sticks_neutral_since = mono_now
        else:
            self._gate_pass_sticks_neutral_since = None

        with self._gate_pass_lock:
            req = self._gate_pass_pending
            overhead = self._gate_pass_pending_overhead is True
            self._gate_pass_pending = None
            self._gate_pass_pending_overhead = False
        gp = self._gate_pass

        if req in (GatePassRequest.WATCH, GatePassRequest.ALREADY_OPEN):
            if gp.state is GatePassState.IDLE and self._gate_pass_start_req is None:
                # Start the BEV first; the request reaches the module with
                # an analysis of a frame received after it (or after the
                # warm-up, when the module refuses it as depth_stale).
                # The operator's word first, then the request it belongs to:
                # every start sets it, so none inherits it from the last pass.
                self._gate_pass_overhead_clear = overhead and req is GatePassRequest.ALREADY_OPEN
                self._gate_pass_start_req = req
                if self._gate_pass_overhead_clear:
                    _logger.warning("GATE_PASS: operator says no wire, rope or branch above (this pass only)")
                self._gate_pass_warming_since = mono_now
                self._gate_pass_refused = None
                self._gate_pass_refused_detail = None
            else:
                self._gate_pass_refused = "busy"
                self._gate_pass_refused_detail = describe_refusal("busy")
            req = None
        elif req is GatePassRequest.CANCEL and self._gate_pass_start_req is not None:
            self._gate_pass_start_req = None
            self._gate_pass_overhead_clear = False
            self._gate_pass_warming_since = None
            self._gate_pass_refused = None
            self._gate_pass_refused_detail = None
            status = dict(self._gate_pass_status)
            status.update(warming=False, exit_reason="operator_cancel", last_result="ABORTED")
            self._gate_pass_publish(status)

        if self._gate_pass_start_req is not None and req is None:
            res = self._gate_pass_result or {}
            since = self._gate_pass_warming_since or mono_now
            ts = res.get("frame_ts")
            ready = isinstance(ts, (int, float)) and float(ts) > since
            if ready or (mono_now - since) >= self.GATE_PASS_WARMUP_S:
                req = self._gate_pass_start_req
                self._gate_pass_start_req = None
                self._gate_pass_warming_since = None
            else:
                status = dict(self._gate_pass_status)
                status.update(warming=True, refused=None, refused_detail=None)
                self._gate_pass_publish(status)

        if gp.state is GatePassState.IDLE and req is None:
            # Idle: no update, no BEV. GATE_PASS cannot outlive its module.
            # A route HOLD / watch handoff is the exception: the mode stays
            # autonomous so PersonStopHold does not drop between legs.
            if self._gate_pass_start_req is None:
                self._gate_pass_overhead_clear = False
            if self._mode == "GATE_PASS" and not self._route_owns_mode():
                self._mode = "MANUAL"
            return None

        heading, heading_age, heading_valid, yaw_rate = self._gate_pass_heading(mono_now)
        left_mps, right_mps, wheel_age = self._gate_pass_wheels(mono_now)
        fresh = self._vision_freshness_now()
        vision_fresh = (
            isinstance(fresh, dict)
            and not bool(fresh.get("stale", True))
            and fresh.get("session_seen") is True
        )
        res = self._gate_pass_result or {}
        analysis = res.get("analysis")
        frame_ts = res.get("frame_ts") if analysis is not None else None
        oa_stale_s = float(getattr(getattr(config, "obstacle_avoidance", None), "stale_timeout_s", 0.5))
        depth_age = self._obstacle_age_s if self._obstacle_age_s is not None else float("inf")
        corridor = self._obstacle_distance_m if depth_age <= oa_stale_s else None
        if corridor is not None and self._blind_depth.state.engaged:
            # Blind-depth floor engaged (last tick's state): the corridor did
            # not measure, whatever a far person's range made the distance.
            # GATE_PASS demands a measured corridor on every driving tick, so
            # its own corridor_unmeasured abort ends the pass; the crawl
            # (above stall_speed_mps) must not keep it alive.
            corridor = None
        with self._twitch_lock:
            twitch_on = bool(self._twitch_test_latched or self._twitch_active)
        other_mode = (
            mode_change
            or self._mode not in ("MANUAL", "GATE_PASS")
            or bool(self._safety_state.emergency_active)
            or (gp.is_driving and self._mode != "GATE_PASS")
            or twitch_on
        )
        since = self._gate_pass_sticks_neutral_since
        inp = GatePassInput(
            now=mono_now,
            request=req,
            armed=bool(self._safety_state.is_armed),
            rc_live=bool(rc_live),
            sticks_neutral=neutral,
            sticks_neutral_s=(mono_now - since) if since is not None else 0.0,
            phone_estop=self._operator_estop_latched(),
            other_mode_requested=other_mode,
            charger_inhibit=bool(self._charger_inhibit),
            pack_guard_block=self._pack_guard_block is not None,
            depth_age_s=float(depth_age),
            frame_ts=frame_ts,
            analysis=analysis,
            # The live flag: a stale stream never reads as "no one there".
            vision_fresh=vision_fresh,
            stop_tier=self._stop_tier_dets,
            person_hold_active=bool(self._person_stop_hold_active),
            heading_deg=heading,
            heading_age_s=heading_age,
            heading_valid=heading_valid,
            yaw_rate_dps=yaw_rate,
            left_mps=left_mps,
            right_mps=right_mps,
            wheel_age_s=wheel_age,
            commanded_mps=self._gate_pass_commanded_mps(),
            corridor_distance_m=corridor,
            in_calibration=bool(self._calibration_mode),
            # Report-only planner verdict (None unless reposition_enabled).
            reposition=res.get("reposition") if analysis is not None else None,
        )
        out = gp.update(inp)

        if out.refused is not None:
            self._gate_pass_refused = out.refused
            self._gate_pass_refused_detail = (
                out.status.get("refused_detail") or describe_refusal(out.refused)
            )
            _logger.warning("GATE_PASS request refused: %s (%s)",
                            out.refused, self._gate_pass_refused_detail)
        if out.enter_gate_pass_mode and out.drive:
            self._mode = "GATE_PASS"
            self._gate_pass_heading_target_set = None
            self._gate_pass_heading_target_state = None
            self._gate_pass_refused = None
            self._gate_pass_refused_detail = None
            # The start ramps at the GATE_PASS rates from neutral (never a
            # snap_first_command step); the watch kept the output neutral.
            if (self._slew_last_left == CENTER_OUTPUT_VALUE
                    and self._slew_last_right == CENTER_OUTPUT_VALUE):
                self._hold_slew_at_neutral(mono_now)
            _logger.warning("GATE_PASS survey started: lane %.2f m, centre %+.2f m, gate %.2f m",
                            float(out.status.get("clear_width_m") or 0.0),
                            float(out.status.get("center_x_m") or 0.0),
                            float(out.status.get("gate_z_m") or 0.0))
        leaving_gate = out.exit_to_manual or (self._mode == "GATE_PASS" and not out.drive)
        # A live route keeps the autonomous mode across a watch and across
        # the tick a leg finishes. The supervisor starts the next leg, HOLDs,
        # or returns to MANUAL itself. Standalone GATE_PASS is unchanged.
        if leaving_gate and not self._route_owns_mode():
            # MANUAL now; this tick's target is the sticks. COMPLETE ramps to
            # them through the slew at the MANUAL rates. An abort stops at
            # once like the phone E-STOP / pack-guard exits: the slew is
            # pinned at neutral (never a jump to a held stick; the stick then
            # ramps up from neutral). A DECEL ramp would run the creep one
            # more tick, and the 0.8 m hard stop does not see a neutral
            # (MANUAL) target (Grok 01a1ccd5).
            if self._mode == "GATE_PASS":
                self._mode = "MANUAL"
            self._gate_pass_heading_target_set = None
            self._gate_pass_heading_target_state = None
            if out.exit_reason != "complete":
                self._hold_slew_at_neutral(mono_now)
            telemetry["gate_pass_exit_reason"] = out.exit_reason
            _logger.warning("GATE_PASS ended: %s%s; the sticks have control", out.exit_reason,
                            f" ({out.status.get('exit_detail')})" if out.status.get("exit_detail") else "")
        elif out.drive and self._mode != "GATE_PASS":
            # Unreachable (other_mode_requested aborts it); fail closed.
            gp.force_abort("mode_change")
            telemetry["gate_pass_exit_reason"] = "mode_change"
            out = None
        if (out is not None and "gate_pass_exit_reason" not in telemetry
                and gp.state in (GatePassState.ABORTED, GatePassState.COMPLETE)):
            telemetry["gate_pass_exit_reason"] = out.exit_reason  # a watch that ended

        state = gp.state
        if state is not self._gate_pass_last_state:
            telemetry["gate_pass_event"] = {
                "from": self._gate_pass_last_state.value,
                "to": state.value,
                "exit_reason": out.exit_reason if out is not None else "mode_change",
                "analysis": out.status if out is not None else None,
                "overhead_clear": self.gate_pass_overhead_clear,
            }
            if state not in (GatePassState.IDLE,):
                _logger.info("GATE_PASS state %s -> %s", self._gate_pass_last_state.value, state.value)
            self._gate_pass_last_state = state

        status = dict(out.status) if out is not None else self._gate_pass_idle_status()
        snap = gp.snapshot()
        prev = self._gate_pass_status
        last_result = prev.get("last_result")
        exit_reason = status.get("exit_reason") or prev.get("exit_reason")
        if state is GatePassState.COMPLETE:
            last_result = "COMPLETE"
        elif state is GatePassState.ABORTED:
            last_result = "ABORTED"
        elif state in self._GATE_PASS_WATCH_STATES and req in (
            GatePassRequest.WATCH, GatePassRequest.ALREADY_OPEN
        ):
            last_result, exit_reason = None, None  # a new run starts clean
        build_ms = res.get("build_ms")
        analyze_ms = res.get("analyze_ms")
        bev_ms = (
            round(float(build_ms) + float(analyze_ms), 2)
            if isinstance(build_ms, (int, float)) and isinstance(analyze_ms, (int, float))
            else None
        )
        status.update(
            state=state.value,
            exit_reason=exit_reason,
            last_result=last_result,
            refused=self._gate_pass_refused,
            refused_detail=self._gate_pass_refused_detail if self._gate_pass_refused else None,
            warming=self._gate_pass_start_req is not None,
            overhead_clear=self.gate_pass_overhead_clear,
            go_allowed=bool(
                state is GatePassState.CONFIRM_OPEN
                and status.get("open_and_clear")
                and status.get("gap_status") == "OPEN"
                and not status.get("go_block")
                and self._safety_state.is_armed
            ),
            pose_source=res.get("pose_source"),
            pose_tilt_deg=res.get("pose_tilt_deg"),
            bev_ms=bev_ms,
            travel_m=round(float(snap.get("travel_m") or 0.0), 3) if gp.is_driving else None,
            commit_d_m=round(float(snap.get("commit_d") or 0.0), 3)
            if state is GatePassState.COMMITTING else None,
        )
        self._gate_pass_publish(status)
        return out

    def _gate_pass_imu_correction(self, out: Optional[GatePassOutput], mono_now: float) -> Optional[float]:
        """IMU heading hold for GATE_PASS: COMMITTING only, while it drives
        forward (target latched once at the capture, integral cleared, never
        re-captured). SURVEY (parked), AIM (raw in-place pivot), the capture
        wait and a quality hold get no correction: target_heading_deg None."""
        imu = self._imu_compensator
        if (
            imu is None
            or out is None
            or out.state is not GatePassState.COMMITTING
            or out.target_heading_deg is None
        ):
            # Keep the IMU dt short so the next active tick is not a long-dt PID step.
            self._last_imu_update = mono_now
            if out is None or out.state is not GatePassState.COMMITTING:
                self._gate_pass_heading_target_set = None
                self._gate_pass_heading_target_state = None
            return None
        target = float(out.target_heading_deg)
        if (
            self._gate_pass_heading_target_state is not GatePassState.COMMITTING
            or self._gate_pass_heading_target_set != target
        ):
            imu.set_target_heading(target, reset_integral_jump_deg=0.0)
            self._gate_pass_heading_target_set = target
            self._gate_pass_heading_target_state = GatePassState.COMMITTING
            self._last_imu_update = mono_now - self._imu_update_interval
        return self._apply_imu_compensation(0.0, mono_now)

    @staticmethod
    def _scale_toward_neutral(byte_val: int, scale: float) -> int:
        """Interpolate a motor byte toward neutral (126) by the given scale.

        scale=1.0 -> unchanged, scale=0.0 -> neutral.
        """
        result = CENTER_OUTPUT_VALUE + (byte_val - CENTER_OUTPUT_VALUE) * scale
        return max(MIN_OUTPUT, min(MAX_OUTPUT, int(round(result))))

    def _reset_slew_state(self, now_s: float) -> None:
        self._slew_last_left = CENTER_OUTPUT_VALUE
        self._slew_last_right = CENTER_OUTPUT_VALUE
        self._slew_last_update = now_s
        self._slew_initialized = False
        self._slew_seen_non_neutral = False

    def _hold_slew_at_neutral(self, now_s: float) -> None:
        """Pin the slew at neutral during an armed stop that hands control back.

        Like ``_reset_slew_state``, but the release must ramp from neutral at
        the mode's rates, not snap. ``snap_first_command`` passes the first
        non-neutral command unramped while ``_slew_seen_non_neutral`` is
        False, so a reset during an armed stop made the release send the
        held stick in one tick (2026-11-05 09:31:19: charger inhibit
        released with the stick at full reverse, 126 -> 0).
        """
        self._reset_slew_state(now_s)
        self._slew_seen_non_neutral = True

    def _update_driver_armed(self, rc_live: bool, ch3_us: int, forced_disarm: bool) -> None:
        """Update the arm state that _push_motor_drive_context() sends.

        True while armed. It goes False only on a DELIBERATE disarm: ch3 at
        or below arm_low_threshold_us on a live (not stale) RC link, the ch5
        e-stop latch, or an auto-disarm (force_disarm). During an RC dropout
        it keeps its last value, because the driver's armed -> disarmed edge
        clears a pack-low latch into limp home, and a 1 s dropout with the
        switch still up is not the operator's act (since 2026-11-13 the
        dropout sets the re-arm latch, so the robot does not re-arm until
        the switch is cycled). Same rule as the vision-hang restart gate: the
        raw switch level on a fresh link, not ``is_armed``. Unlike that gate,
        a long silence never counts as a switch-off here (fail closed: the
        latch then waits for ch3 low on a live link).

        "ch3 low" is the arm switch HELD off (Controller.arm_switch_held_off:
        a measured low on every tick for latch_clear_low_persist_s, Kevin
        2026-11-13), not one sample: no signal is never low, and one bounced
        low sample from a loose lead must not clear the pack-low latch. The
        cost is 0.2 s before a real switch-off reaches the driver; the motors
        are already stopped by the disarm itself. ``ch3_us`` is kept for the
        callers and is not used.
        """
        if self._safety_state.is_armed:
            self._driver_armed = True
            return
        ch3_low = self.arm_switch_held_off
        if (
            forced_disarm
            or self._safety_state.emergency_active
            or (rc_live and ch3_low)
        ):
            self._driver_armed = False

    def _push_motor_drive_context(self, request_neutral: Optional[bool] = None) -> None:
        """Tell the motor driver the arm state and whether the mode is MANUAL.

        VescCanDriver.set_drive_context() clears the pack-low latch on the
        armed -> disarmed edge and gates limp home / voltage release to
        MANUAL. The arm state is the DELIBERATE one (_update_driver_armed),
        so an RC dropout cannot clear a latch. ``request_neutral`` (the
        operator's MANUAL request before the obstacle layer and the pack
        guard is zero throttle; always False in FOLLOW_ME / WAYPOINT_NAV) is
        what its releases wait for. Drivers without it (Arduino fallback,
        test fakes) are skipped.
        """
        fn = getattr(self._motor, "set_drive_context", None)
        if not callable(fn):
            return
        kwargs = {"armed": bool(self._driver_armed), "manual": (self._mode == "MANUAL")}
        if request_neutral is not None:
            kwargs["request_neutral"] = bool(request_neutral)
        try:
            fn(**kwargs)
        except TypeError:
            # A driver with the older two-argument signature.
            try:
                fn(armed=kwargs["armed"], manual=kwargs["manual"])
            except Exception:
                _logger.exception("motor set_drive_context failed")
        except Exception:
            _logger.exception("motor set_drive_context failed")

    def _pack_drive_limit_bytes(self) -> Optional[int]:
        """The pack guard's limit in bytes off centre (0 = to zero), or None.

        From VescCanDriver.get_drive_limit_bytes(). A value that is not an
        int (a bool counts as not an int) or is outside 0..127 gives 0 (fail
        closed), as does a getter that raises.

        A driver without get_drive_limit_bytes() has NO pack cutoff: the
        result is 0 only while its polled telemetry reports
        pack_low_latched, and the Arduino fallback (ArduinoModelXDriver)
        reports no telemetry at all, so for it this is always None. main.py
        also feeds the BMS cell trigger only to a driver that has
        set_bms_cell_reading(), so the Arduino fallback has no BMS cutoff
        either.
        """
        self._pack_limit_immediate = False
        # Autonomous inside a limp / post-latch / restricted session: zero at
        # once (Grok 01a1c89a). Asked from the driver, and also from the polled
        # guard status so a failed context push cannot leave the cap in force.
        if self._mode != "MANUAL":
            imm_fn = getattr(self._motor, "get_drive_limit_immediate", None)
            try:
                imm = bool(imm_fn()) if callable(imm_fn) else False
            except Exception:
                _logger.exception("motor get_drive_limit_immediate failed")
                imm = True
            g = self._vesc_pack_guard if isinstance(self._vesc_pack_guard, dict) else {}
            if imm or ((g.get("post_latch") or g.get("restricted")) and not g.get("latched")):
                self._pack_limit_immediate = True
                return 0
        fn = getattr(self._motor, "get_drive_limit_bytes", None)
        if callable(fn):
            try:
                lim = fn()
            except Exception:
                # Fail closed: an unreadable guard is "to zero".
                _logger.exception("motor get_drive_limit_bytes failed")
                return 0
            if lim is not None and (
                isinstance(lim, bool) or not isinstance(lim, int) or not 0 <= lim <= 127
            ):
                # Fail closed: a garbage limit is "to zero", never "no limit".
                if not self._pack_limit_bad_logged:
                    self._pack_limit_bad_logged = True
                    _logger.error(
                        "motor get_drive_limit_bytes returned %r; treating it as limit 0", lim
                    )
                return 0
            self._pack_limit_bad_logged = False
            if lim is not None or not self._vesc_pack_low_latched:
                return lim
        return 0 if self._vesc_pack_low_latched else None

    def _apply_pack_limit(
        self,
        left: int,
        right: int,
        limit_b: int,
        prev: tuple,
        mono_now: float,
    ) -> tuple:
        """Bound this tick's slewed output by the pack guard's limit.

        Per track the envelope is |previous output - centre| shrinking at
        full speed (128 bytes) per VescConfig.pack_low_ramp_s, never below
        ``limit_b``. The slewed value passes when inside it, so a stop (stick
        release, person stop) is never delayed; above the limit a track
        cannot reverse past the limit. The slew state takes the bounded value
        and is marked "motion seen", so a release ramps from it at the mode
        rates instead of snapping (snap_first_command).
        """
        prev_l, prev_r, prev_t = prev
        if getattr(self, "_pack_limit_immediate", False):
            # Autonomous in a limp / restricted session: neutral at once.
            self._slew_initialized = True
            self._slew_seen_non_neutral = True
            self._slew_last_update = mono_now
            self._slew_last_left = self._slew_last_right = CENTER_OUTPUT_VALUE
            return CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE
        ramp_s = float(getattr(getattr(config, "vesc", None), "pack_low_ramp_s", 1.0))
        span = float(MAX_OUTPUT - CENTER_OUTPUT_VALUE)
        dt = max(0.0, mono_now - float(prev_t))
        dec = (span / ramp_s) * dt if ramp_s > 0.0 else float("inf")
        out = []
        for prev_b, cur in ((prev_l, left), (prev_r, right)):
            d_prev = int(prev_b) - CENTER_OUTPUT_VALUE
            mag = abs(d_prev)
            env = max(float(limit_b), mag - dec) if mag > limit_b else float(limit_b)
            d = int(cur) - CENTER_OUTPUT_VALUE
            if env > limit_b and d_prev > 0:
                lo, hi = -float(limit_b), env
            elif env > limit_b and d_prev < 0:
                lo, hi = -env, float(limit_b)
            else:
                lo, hi = -float(limit_b), float(limit_b)
            d = int(round(max(lo, min(hi, float(d)))))
            # Rounding must never step past the envelope.
            if d > 0 and d > hi:
                d = int(hi)
            if d < 0 and d < lo:
                d = -int(-lo)
            out.append(CENTER_OUTPUT_VALUE + d)
        self._slew_initialized = True
        self._slew_seen_non_neutral = True
        self._slew_last_update = mono_now
        self._slew_last_left, self._slew_last_right = out[0], out[1]
        return out[0], out[1]

    def _on_armed_session_ended(self) -> None:
        """An armed session ended (disarm, RC stale, e-stop).

        The GPS heading lock is KEPT (2026-09-19, Kevin's decision): the
        offset relates the IMU's boot frame to true north, and that frame is
        continuous across a disarm — the gyro keeps integrating, ZUPT holds
        the heading while parked, and the tracked bias keeps it honest. The
        lock is verified against live course over ground whenever the robot
        drives forward at RTK fixed (GpsHeadingAligner.update_cog) and is
        dropped on an IMU frame discontinuity (see _check_imu_frame_continuity).
        Before this change every disarm forced another straight run.
        """
        if self._torque_guard is not None:
            self._torque_guard.reset()

    def _check_imu_frame_continuity(self, mono_now: float) -> None:
        """Drop the GPS heading lock if the IMU heading frame was reseeded.

        An OAK USB reconnect or a producer cum reset can lose rotation that
        happened during the outage, so a frozen offset may no longer relate
        the heading to true north. Checked once per second from the reader's
        health counters; fail-closed.
        """
        if self._gps_heading_aligner is None or self._imu_compensator is None:
            return
        if (mono_now - self._imu_frame_check_ts) < 1.0:
            return
        self._imu_frame_check_ts = mono_now
        try:
            reader = getattr(self._imu_compensator, "imu_reader", None)
            health_fn = getattr(reader, "get_health", None)
            if not callable(health_fn):
                return
            h = health_fn() or {}
            marker = (
                int(h.get("oak_reconnect_count") or 0),
                int(h.get("count_cum_reset") or 0),
            )
            if (
                self._imu_frame_marker is not None
                and marker != self._imu_frame_marker
                and self._gps_heading_aligner.locked
            ):
                self._gps_heading_aligner.reset()
                _logger.warning(
                    "GPS heading lock dropped: IMU frame discontinuity "
                    "(oak_reconnect_count=%d, count_cum_reset=%d); drive forward "
                    "at RTK fixed to relock",
                    marker[0], marker[1],
                )
            self._imu_frame_marker = marker
        except Exception:
            pass

    def _heading_align_telemetry(self, raw_heading: Optional[float]) -> dict:
        """Nested heading-alignment observability for controller telemetry."""
        aligner = self._gps_heading_aligner
        if aligner is None:
            return {
                "enabled": False,
                "locked": False,
                "frozen": False,
                "refining": False,
                "offset_deg": 0.0,
                "corrected_heading_deg": raw_heading,
                "last_cog_deg": None,
                "last_speed_mps": None,
                "history_samples": 0,
                "cog_samples": 0,
                "cog_spread_deg": None,
                "lock_source": None,
            }
        st = aligner.status()
        corrected = aligner.correct(raw_heading) if raw_heading is not None else None
        return {
            "enabled": st.enabled,
            "locked": st.locked,
            "frozen": st.frozen,
            "refining": st.refining,
            "offset_deg": st.offset_deg,
            "corrected_heading_deg": corrected,
            "last_cog_deg": st.last_cog_deg,
            "last_speed_mps": st.last_speed_mps,
            "history_samples": st.history_samples,
            "cog_samples": st.cog_samples,
            "cog_spread_deg": st.cog_spread_deg,
            "lock_source": st.lock_source,
            "cog_verify_error_deg": st.cog_verify_error_deg,
            "relock_count": st.relock_count,
        }

    @staticmethod
    def _slew_toward_target(
        previous: int,
        target: int,
        max_accel_delta: float,
        max_decel_delta: float,
    ) -> int:
        prev_mag = abs(previous - CENTER_OUTPUT_VALUE)
        tgt_mag = abs(target - CENTER_OUTPUT_VALUE)
        delta = target - previous
        if delta == 0:
            return previous

        limit = max_accel_delta if tgt_mag > prev_mag else max_decel_delta
        if limit <= 0:
            return previous
        if abs(delta) <= limit:
            return target
        stepped = previous + int(round(limit if delta > 0 else -limit))
        return max(MIN_OUTPUT, min(MAX_OUTPUT, stepped))

    @staticmethod
    def _bound_away_from_neutral(previous: int, out: int, max_away: float) -> int:
        """Bound the part of one track's step that moves away from neutral.

        From ``previous`` to ``out``: growth on the same side, or the whole
        offset when the step starts at neutral or crosses it, is cut to
        ``max_away`` bytes (rounded down). Any part toward neutral passes, so
        a step that crosses neutral still reaches it this tick.
        """
        prev_off = int(previous) - CENTER_OUTPUT_VALUE
        out_off = int(out) - CENTER_OUTPUT_VALUE
        if out_off == 0:
            return int(out)
        if prev_off * out_off > 0:
            base = abs(prev_off)  # same side: only growth counts
        else:
            base = 0              # from neutral, or across it
        if abs(out_off) - base <= max_away:
            return int(out)
        mag = base + int(math.floor(max_away))
        return CENTER_OUTPUT_VALUE + (mag if out_off > 0 else -mag)

    @staticmethod
    def _hard_stop_track(
        previous: int,
        target: int,
        max_accel_delta: float,
        max_decel_delta: float,
    ) -> int:
        """One track's output in a hard stop (see ``_hard_stop_tracks``).

        - A step toward neutral that stays on the same side (or ends at
          neutral) passes at once: the stop is never delayed.
        - A step that would cross neutral stops AT neutral this tick (also a
          step toward neutral, so at once). The far side ramps from neutral
          on the next ticks: a track never changes side in one tick.
        - A step away from neutral (from neutral too) goes through
          ``_slew_toward_target`` at the mode's rates.
        """
        prev_off = previous - CENTER_OUTPUT_VALUE
        tgt_off = target - CENTER_OUTPUT_VALUE
        if prev_off * tgt_off < 0:
            return CENTER_OUTPUT_VALUE
        if abs(tgt_off) <= abs(prev_off):
            return target
        return Controller._slew_toward_target(
            previous, target, max_accel_delta, max_decel_delta
        )

    @staticmethod
    def _hard_stop_tracks(
        prev_left: int,
        prev_right: int,
        target_left: int,
        target_right: int,
        max_accel_delta: float,
        max_decel_delta: float,
        allow_forward: bool = True,
    ) -> tuple[int, int]:
        """Final-stage output for a hard stop: the forward part stops at
        once, the turn part ramps (Kevin, 2026-11-25; status audit
        2026-11-25, section 2, item 6).

        The old bypass copied the target to the motors, so a stick held
        forward and to one side at the 0.8 m stop became a full pivot in one
        tick, and a track could jump from one side of neutral to the other.

        Each track follows ``_hard_stop_track``. A ramped track lags its
        target, which would leave some forward (or reverse) motion in the
        pair, so the net forward of the output is then held between 0 and
        the target's net forward: the excess is taken off a track on that
        side by moving it toward neutral, never past it (a step toward
        neutral, always allowed here). The target of a hard stop has no
        forward part (scale 0, or neutral), so the output is a pivot at
        most, and the pivot reaches its target at the mode's accel rate.

        ``allow_forward`` False (the e-stop): the net forward is held at 0
        whatever the target, so a forward target cannot pass.
        """
        c = CENTER_OUTPUT_VALUE
        left = Controller._hard_stop_track(prev_left, target_left, max_accel_delta, max_decel_delta)
        right = Controller._hard_stop_track(prev_right, target_right, max_accel_delta, max_decel_delta)
        target_net = (target_left - c) + (target_right - c)
        net = (left - c) + (right - c)
        hi = max(0, target_net) if allow_forward else 0
        lo = min(0, target_net)
        if net > hi:
            excess = net - hi
            cut_l = min(max(0, left - c), excess)
            cut_r = min(max(0, right - c), excess - cut_l)
            left -= cut_l
            right -= cut_r
        elif net < lo:
            excess = lo - net
            lift_l = min(max(0, c - left), excess)
            lift_r = min(max(0, c - right), excess - lift_l)
            left += lift_l
            right += lift_r
        return left, right

    def _slew_rates_for_mode(self, mode: str) -> tuple[float, float]:
        slewc = getattr(config, "slew_limiter", None)
        if slewc is None:
            return 1e9, 1e9
        if mode == "FOLLOW_ME":
            return float(slewc.follow_me_accel_bps), float(slewc.follow_me_decel_bps)
        # GATE_PASS creeps at the WAYPOINT_NAV rates (design 5.7 item 5).
        # Indoor, lock-run and bridge legs use the same creep rates.
        if mode in ("WAYPOINT_NAV", "GATE_PASS") or mode in _ROUTE_LEG_MODES:
            return float(slewc.waypoint_nav_accel_bps), float(slewc.waypoint_nav_decel_bps)
        return float(slewc.manual_accel_bps), float(slewc.manual_decel_bps)

    def _compute_waypoint_autonomy_command(
        self, telemetry: dict, mono_now: float
    ) -> tuple[AutonomyCommand, bool, bool]:
        left = right = self.NEUTRAL
        wp_pivot_active = False
        wp_in_align = False
        nav_state = NavState.IDLE
        if self._waypoint_nav is None:
            return (
                AutonomyCommand(
                    source="WAYPOINT_NAV",
                    left_byte=left,
                    right_byte=right,
                    steering_input=0.0,
                    nav_state=nav_state.value,
                ),
                wp_pivot_active,
                wp_in_align,
            )

        gps = self._gps_reading
        if gps is not None:
            gps_age = time.monotonic() - gps.timestamp
            raw_heading = None
            if self._imu_compensator is not None:
                try:
                    raw_heading = self._imu_compensator.get_heading_deg()
                except Exception:
                    raw_heading = None
            if raw_heading is not None and self._gps_heading_aligner is not None:
                corrected_heading = self._gps_heading_aligner.correct(raw_heading)
            else:
                corrected_heading = raw_heading
            route_nav = self._route_nav_live and self._route_owns_mode()
            prev_bearing = self._waypoint_nav.get_status().bearing_deg
            detour = self._waypoint_detour_step(mono_now, corrected_heading, prev_bearing)
            # A detour steers the leg to its own heading. The nav sees the
            # error to that heading, so ALIGN / DRIVE (and its recovery pivot)
            # keep working instead of pulling back to the waypoint bearing.
            nav_heading = corrected_heading
            if detour.target_deg is not None and corrected_heading is not None:
                nav_heading = corrected_heading - _wrap180(detour.target_deg - prev_bearing)
            route_blocked = self._route_obstacle_blocked() or detour.stop
            v_cmd, yaw_cmd, nav_state = self._waypoint_nav.compute(
                gps.latitude, gps.longitude, gps.fix_quality, gps_age,
                current_heading_deg=nav_heading,
                now_s=mono_now if route_nav else None,
                obstacle_blocked=route_blocked if route_nav else False,
            )
            # Keep target heading in sync so DRIVE transition is seamless.
            if self._imu_compensator is not None and not self._waypoint_nav.completed:
                nav_st = self._waypoint_nav.get_status()
                target_true = nav_st.bearing_deg
                if detour.target_deg is not None:
                    target_true = detour.target_deg
                if self._gps_heading_aligner is not None:
                    imu_target = self._gps_heading_aligner.imu_target_heading(target_true)
                else:
                    imu_target = target_true
                self._imu_compensator.set_target_heading(imu_target)
            nav = self._waypoint_nav
            if nav.completed or nav.awaiting_arrive_heading:
                if self._detour_engaged:
                    # The leg ended (or wants its in-place arrive pivot)
                    # inside arrival_radius_m while the detour is still off
                    # the centreline. Do not hand over to anything: stop.
                    self._detour_strand("arrived_off_centreline")
                elif self._detour_arrival_guard:
                    self._detour_arrival_guard = False
                    if not self._detour_clear_this_tick:
                        # Restarted after a strand: no fresh CLEAR from the
                        # planner (blocked, no grid, stale grid, no heading)
                        # means the obstacle may still be beside the chassis.
                        self._detour_strand("arrived_without_clear_after_strand")
            if self._detour_stranded is not None:
                self._detour_stop = True
                v_cmd = yaw_cmd = 0.0
            elif detour.stop:
                # STOP_BLOCKED: neutral, no ALIGN pivot. The slew is pinned
                # below, the same way as a route hold.
                v_cmd = yaw_cmd = 0.0
            elif detour.creep:
                v_cmd = min(v_cmd, self._route_mps_to_norm(DETOUR_CREEP_MPS))
            deadband = int(getattr(config.waypoint_nav, "motor_deadband_byte", 12))
            left, right = mix_to_bytes(v_cmd, yaw_cmd, deadband_byte=deadband,
                                       neutral=CENTER_OUTPUT_VALUE, half_range=127)
            if nav_state == NavState.ALIGN and not self._detour_stop:
                wp_in_align = True
                wp_pivot_active = True
        else:
            self._waypoint_detour_step(mono_now, None, None, gps_missing=True)

        nav_st = self._waypoint_nav.get_status()
        self._track_waypoint_align(nav_st.state, nav_st.waypoint_index, mono_now)
        telemetry["wp_index"] = nav_st.waypoint_index
        telemetry["wp_total"] = nav_st.waypoint_total
        telemetry["wp_name"] = nav_st.waypoint_name
        telemetry["wp_bearing_deg"] = nav_st.bearing_deg
        telemetry["wp_distance_m"] = nav_st.distance_m
        telemetry["wp_heading_error_deg"] = nav_st.heading_error_deg
        telemetry["wp_completed"] = nav_st.completed
        telemetry["nav_state"] = nav_st.state
        telemetry["wp_v_cmd"] = nav_st.v_cmd
        telemetry["wp_yaw_cmd"] = nav_st.yaw_cmd
        telemetry["waypoint_detour"] = dict(self._detour_status)
        telemetry.update(self._detour_status)
        # A live route takes the next leg itself. Dropping to MANUAL here
        # would relax PersonStopHold between two autonomous segments.
        # A stranded detour ends a standalone run the same way (stopped,
        # pinned this tick); a route pauses on it next tick instead.
        stranded = self._detour_stranded is not None
        if (nav_st.completed or stranded) and not self._route_owns_mode():
            self._mode = "MANUAL"

        return (
            AutonomyCommand(
                source="WAYPOINT_NAV",
                left_byte=left,
                right_byte=right,
                steering_input=0.0,
                nav_state=nav_st.state,
            ),
            wp_pivot_active,
            wp_in_align,
        )

    # -- Live yard detour (pi_app/control/local_detour.py) -------------------

    def _reset_detour(self, reason: str) -> None:
        """Drop every piece of detour state. Never commands the tracks.

        Dropping a detour that is under way pins the next output at neutral
        (``_detour_exit_pin``): the obstacle may be beside the chassis, so
        the stop is that tick, not a decel ramp. A held stick then ramps
        from neutral.
        """
        if getattr(self, "_detour_engaged", False):
            self._detour_exit_pin = True
        self._detour_engaged = False
        self._detour_ref_deg: Optional[float] = None
        self._detour_cross_m = 0.0
        self._detour_last_mono: Optional[float] = None
        self._detour_segment_index: Optional[int] = None
        self._detour_set_status("IDLE", reason, 0.0)

    def _detour_set_status(self, state: str, reason: str, offset_m: float, **extra) -> None:
        status = {
            "detour_state": state,
            "detour_reason": reason,
            "detour_offset_m": round(float(offset_m), 3),
        }
        status.update(extra)
        self._detour_status = status

    def _route_segment_index(self) -> Optional[int]:
        mission = self._route_mission
        if mission is None or not self._route_owns_mode():
            return None
        try:
            return int(mission.segment_index)
        except Exception:
            return None

    def _detour_lifecycle(self) -> None:
        """Reset on mode exit, disarm, route hold, or a segment change."""
        idle = self._detour_status.get("detour_state") == "IDLE" and not self._detour_engaged
        if self._mode != "WAYPOINT_NAV":
            if not idle:
                self._reset_detour("mode_exit")
            return
        if not self._safety_state.is_armed:
            self._reset_detour("disarmed")
            return
        if self._route_force_hold:
            self._reset_detour("route_hold")
            return
        seg = self._route_segment_index()
        if self._detour_segment_index is not None and seg != self._detour_segment_index:
            self._reset_detour("segment_change")

    def _detour_allowed(self) -> bool:
        """Yard / pasture WAYPOINT_NAV only. Never a bridge, gate, indoor or lock leg."""
        if self._mode != "WAYPOINT_NAV" or not self.waypoint_detour_enabled:
            return False
        if not self._route_owns_mode():
            return True
        try:
            seg = self._route_mission._segment()
        except Exception:
            return False
        if seg is None:
            return False
        if str(getattr(seg, "type", "") or "") in _DETOUR_FORBIDDEN_SEGMENTS:
            return False
        return getattr(seg, "detour_allowed", None) is not False

    def _detour_bev(self, mono_now: float) -> Optional[dict]:
        """The BEV sample with a detour grid, or None when absent or stale."""
        with self._sense_lock:
            bev = dict(self._route_bev) if isinstance(self._route_bev, dict) else None
        if bev is None or bev.get("detour_cells") is None:
            return None
        try:
            age = float(mono_now) - float(bev.get("stamp"))
            limit = float(self.detour_bev_max_age_s)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(age) and math.isfinite(limit)) or age < 0.0 or age > limit:
            return None
        return bev

    def _detour_living_ranges(self, bev: dict) -> list:
        """BEV living ranges plus person & stop-tier animal detections. Unranged = 0 m (stop)."""
        ranges = list(bev.get("living_ranges_m") or ())
        for det in self._person_detections or ():
            try:
                z = float(getattr(det, "z_m", 0.0))
                x = float(getattr(det, "x_m", 0.0))
            except (TypeError, ValueError):
                ranges.append(0.0)
                continue
            ok = getattr(det, "depth_status", "ok") == "ok" and math.isfinite(z) and z > 0.0
            ranges.append(math.hypot(x if math.isfinite(x) else 0.0, z) if ok else 0.0)
        for sdet in self._stop_tier_dets or ():
            rng = getattr(sdet, "range_m", None)
            try:
                rf = float(rng) if rng is not None else float("nan")
            except (TypeError, ValueError):
                rf = float("nan")
            ranges.append(rf if (math.isfinite(rf) and rf > 0.0) else 0.0)
        return ranges

    def _detour_note_motion(self, mono_now: float, heading_deg: Optional[float]) -> None:
        """Dead-reckon cross-track (+right) from the detour's reference line."""
        prev = self._detour_last_mono
        self._detour_last_mono = mono_now
        if prev is None or self._detour_ref_deg is None or heading_deg is None:
            return
        speed = self._actual_speed_mps
        try:
            dt = float(mono_now) - float(prev)
            spd = float(speed)
        except (TypeError, ValueError):
            return
        if not math.isfinite(dt) or dt <= 0.0 or dt > 0.5 or not math.isfinite(spd):
            return
        rel = math.radians(_wrap180(float(heading_deg) - self._detour_ref_deg))
        self._detour_cross_m += spd * dt * math.sin(rel)

    def _detour_strand(self, reason: str) -> None:
        """Latch the stop for a leg that ended off the centreline mid-detour."""
        cross = float(self._detour_cross_m)
        if self._detour_stranded is None:
            _logger.warning(
                "detour stranded: %s (cross %.2f m); stopped until the operator acts",
                reason, cross,
            )
        self._detour_stranded = str(reason)
        # The latch, not the detour state, holds the stop from here on. The
        # reset pins this tick (we stop anyway) and leaves nothing for a mode
        # exit to drop later.
        self._reset_detour(str(reason))
        self._detour_set_status(
            "STOP_BLOCKED", str(reason), cross, detour_cross_m=round(cross, 3),
        )

    def _detour_stop_step(self, reason: str, cross: float) -> _DetourStep:
        self._detour_stop = True
        self._detour_set_status("STOP_BLOCKED", reason, cross, detour_cross_m=round(cross, 3))
        return _DetourStep(stop=True)

    def _waypoint_detour_step(
        self,
        mono_now: float,
        heading_deg: Optional[float],
        bearing_deg: Optional[float],
        *,
        gps_missing: bool = False,
    ) -> _DetourStep:
        """Plan one tick. Returns a stop, a heading target with creep, or nothing.

        No grid, a stale grid, or a disallowed leg leaves the waypoint leg
        exactly as before, unless a detour is already under way: then the
        robot stops, because the obstacle may be beside the chassis.
        """
        # True only on a tick whose fresh grid the planner judged clear with
        # the robot home (read by the post-strand arrival guard).
        self._detour_clear_this_tick = False
        if self._route_force_hold:
            # Route paused or held: the hold pins neutral. A resume replans
            # from a clean state instead of re-engaging this tick.
            if self._detour_engaged or self._detour_status.get("detour_state") != "IDLE":
                self._reset_detour("route_hold")
            return _DetourStep()
        if self._detour_engaged:
            self._detour_note_motion(mono_now, heading_deg)
        cross_dr = self._detour_cross_m
        if gps_missing:
            if self._detour_engaged:
                return self._detour_stop_step("gps_missing_mid_detour", cross_dr)
            return _DetourStep()
        if not self._detour_allowed():
            if self._detour_engaged:
                return self._detour_stop_step("detour_not_allowed", cross_dr)
            self._detour_set_status("OFF", "detour_not_allowed", 0.0)
            return _DetourStep()
        bev = self._detour_bev(mono_now)
        if bev is None:
            if self._detour_engaged:
                return self._detour_stop_step("bev_stale_mid_detour", cross_dr)
            self._detour_set_status("NO_BEV", "bev_missing_or_stale", 0.0)
            return _DetourStep()
        if heading_deg is None or bearing_deg is None:
            # No heading: the nav itself will not drive forward.
            if self._detour_engaged:
                return self._detour_stop_step("heading_missing_mid_detour", cross_dr)
            return _DetourStep()
        cross = cross_dr
        supplied = bev.get("robot_cross_m")
        if supplied is not None:
            try:
                cross = float(supplied)
            except (TypeError, ValueError):
                cross = float("nan")
        elif not self._detour_engaged:
            cross = 0.0
        try:
            plan = self._detour_planner.plan(
                bev["detour_cells"],
                heights_m=bev.get("detour_heights_m"),
                detour_allowed=True,
                living_ranges_m=self._detour_living_ranges(bev),
                robot_cross_m=cross,
            )
        except Exception:
            _logger.exception("detour planner failed; stopping")
            return self._detour_stop_step("planner_error", cross_dr)
        if self._detour_segment_index is None:
            self._detour_segment_index = self._route_segment_index()
        if plan.verdict is DetourVerdict.STOP_BLOCKED:
            return self._detour_stop_step(plan.reason, cross if math.isfinite(cross) else 0.0)

        home = abs(cross) <= DETOUR_HOME_CROSS_M
        if plan.verdict is DetourVerdict.STRAIGHT_CLEAR and home:
            if self._detour_engaged:
                _logger.info("detour complete: back on the centerline (%.2f m)", cross)
            self._detour_engaged = False
            self._detour_ref_deg = None
            self._detour_cross_m = 0.0
            self._detour_last_mono = None
            self._detour_set_status("CLEAR", plan.reason, 0.0)
            self._detour_clear_this_tick = True
            return _DetourStep()

        if not self._detour_engaged:
            self._detour_engaged = True
            self._detour_ref_deg = float(bearing_deg)
            self._detour_cross_m = cross
            self._detour_last_mono = mono_now
            _logger.warning(
                "detour %s: offset %.2f m, clearance %.2f m",
                plan.verdict.value, plan.lateral_offset_m, plan.min_clearance_m,
            )
        # Pure pursuit on the planned S-curve, one lookahead ahead of the lens.
        wps = plan.waypoints_local
        x_l = 0.0
        for x, z in wps:
            x_l = x
            if z >= DETOUR_LOOKAHEAD_M:
                break
        rel = math.degrees(math.atan2(x_l - cross, DETOUR_LOOKAHEAD_M))
        rel = max(-DETOUR_MAX_HEADING_DEG, min(DETOUR_MAX_HEADING_DEG, rel))
        target = (self._detour_ref_deg + rel) % 360.0
        state = plan.verdict.value
        if plan.verdict is DetourVerdict.STRAIGHT_CLEAR:
            state = "RETURNING"
        self._detour_set_status(
            state, plan.reason, plan.lateral_offset_m,
            detour_cross_m=round(cross, 3),
            detour_heading_offset_deg=round(rel, 1),
            detour_clearance_m=round(plan.min_clearance_m, 3),
        )
        return _DetourStep(target_deg=target, creep=True)

    def _route_mps_to_norm(self, mps: float) -> float:
        """Metres per second to the mixer's -1..1 forward command."""
        try:
            per = float(getattr(config.follow_me, "speed_loop_mps_per_byte", 0.010232325))
        except Exception:
            per = 0.010232325
        full = per * 127.0
        if not math.isfinite(full) or full <= 1e-6:
            return 0.0
        try:
            norm = float(mps) / full
        except (TypeError, ValueError):
            return 0.0
        if not math.isfinite(norm):
            return 0.0
        return max(-1.0, min(1.0, norm))

    def _route_leg_motion(self, mono_now: float) -> tuple[float, Optional[float]]:
        """(v m/s, target heading) for the active route leg. Yaw is always 0.

        Indoor and lock-run speeds come from those controllers. The bridge
        creeps only while the support map says SAFE, and only when the leg
        contract (no detour, no in-place pivot) holds.
        """
        if self._mode in (EXIT_INDOOR, ENTER_INDOOR) and self._local_out is not None:
            return float(self._local_out.v_cmd), self._local_out.target_heading_deg
        if self._mode == LOCK_RUN and self._lock_out is not None:
            return float(self._lock_out.v_cmd), self._lock_out.target_heading_deg
        if self._mode == BRIDGE_CROSS:
            if not self._bridge_distance_ok():
                return 0.0, self._bridge_heading
            if not self._bridge_contract_ok or self._bridge_verdict != "SAFE":
                return 0.0, self._bridge_heading
            if self._bridge_completed:
                return 0.0, self._bridge_heading
            if self._bridge_heading is None:
                heading, fresh = self._route_heading(mono_now)
                if fresh:
                    self._bridge_heading = heading
            return _BRIDGE_CREEP_MPS, self._bridge_heading
        return 0.0, None

    def _compute_route_leg_bytes(self, telemetry: dict, mono_now: float) -> tuple[int, int]:
        """IMU target plus mix_to_bytes. Does not write the motor driver."""
        v_mps, target = self._route_leg_motion(mono_now)
        if target is not None and self._imu_compensator is not None:
            try:
                self._imu_compensator.set_target_heading(float(target))
            except Exception:
                _logger.exception("route leg could not set the IMU heading target")
        deadband = int(getattr(config.waypoint_nav, "motor_deadband_byte", 12))
        # Yaw stays 0. A bridge leg has no in-place pivot and no detour.
        left, right = mix_to_bytes(
            self._route_mps_to_norm(v_mps), 0.0,
            deadband_byte=deadband,
            neutral=CENTER_OUTPUT_VALUE, half_range=127,
        )
        if self._local_out is not None:
            telemetry["local_path"] = dict(self._local_out.status)
        if self._lock_out is not None:
            telemetry["lock_run"] = dict(self._lock_out.status)
            telemetry["displacement_lock_enabled"] = False
        telemetry["bridge_verdict"] = self._bridge_verdict
        telemetry["bridge_completed"] = bool(self._bridge_completed)
        telemetry["route_leg_v_mps"] = v_mps
        return int(left), int(right)

    @staticmethod
    def _bridge_strip_pivot(left: int, right: int) -> tuple[int, int]:
        """A deck command never puts one track in reverse and the other forward."""
        c = CENTER_OUTPUT_VALUE
        if (left - c) * (right - c) < 0:
            if left < c:
                left = c
            if right < c:
                right = c
        return left, right

    # OakImuReader integrate_status values for which the heading did not
    # follow the robot this read (no live samples, or an integration hole).
    _ODOM_BAD_IMU_STATUS = frozenset({"stale", "init", "gap_freeze", "regressed", "restart"})

    def _imu_heading_valid_for_odometry(self, read_ok: bool) -> bool:
        """Whether the heading just read may drive the follow-me trail odometry.

        Only consulted when the trail is built (``FollowMeController
        .uses_odometry``). On 2026-11-07 the OAK IMU was stale for two whole
        drives and the heading read a constant 0.000.
        """
        if not read_ok or self._imu_compensator is None:
            return False
        try:
            st = self._imu_compensator.get_status()
            if not st.is_available:
                return False
        except Exception:
            return False
        reader = getattr(self._imu_compensator, "imu_reader", None)
        health_fn = getattr(reader, "get_health", None) if reader is not None else None
        if callable(health_fn):
            try:
                health = health_fn()
            except Exception:
                return False
            if isinstance(health, dict):
                return health.get("integrate_status") not in self._ODOM_BAD_IMU_STATUS
        return True

    def _compute_follow_me_autonomy_command(self, telemetry: dict, mono_now: float) -> AutonomyCommand:
        left = right = self.NEUTRAL
        heading = 0.0
        heading_read_ok = False
        if self._imu_compensator is not None:
            try:
                heading = self._imu_compensator.get_heading_deg()
                self._last_imu_update = mono_now
                heading_read_ok = True
            except Exception:
                pass
        if self._follow_me is not None:
            self._follow_me.set_arm_state(self._safety_state.is_armed)
            if getattr(self._follow_me, "uses_odometry", False):
                self._follow_me.update_pose(
                    heading, self._slew_last_left, self._slew_last_right, mono_now,
                    heading_valid=self._imu_heading_valid_for_odometry(heading_read_ok),
                )
            else:
                self._follow_me.update_pose(
                    heading, self._slew_last_left, self._slew_last_right, mono_now
                )
            if self._gps_reading is not None:
                self._follow_me.update_gps(
                    self._gps_reading.latitude,
                    self._gps_reading.longitude,
                    self._gps_reading.fix_quality,
                    self._gps_reading.timestamp,
                )
            self._follow_me.update_telemetry(
                left_rpm=self._actual_left_rpm,
                right_rpm=self._actual_right_rpm,
                actual_speed_mps=self._actual_speed_mps,
                left_current_a=self._actual_left_current_a,
                right_current_a=self._actual_right_current_a,
                left_temp_c=self._actual_left_temp_c,
                right_temp_c=self._actual_right_temp_c,
                charger_inhibit=self._charger_inhibit,
                emitted_forward_byte=self._last_follow_me_emitted_forward_byte,
            )
            detections = self._person_detections or []
            left, right = self._follow_me.compute(detections)
            fm_status = self._follow_me.get_status(now=mono_now)
            fm_status["follow_me_num_persons"] = len(detections)
            telemetry.update(fm_status)
        steering_input = self._bytes_to_steering_input(left, right)
        return AutonomyCommand(
            source="FOLLOW_ME",
            left_byte=left,
            right_byte=right,
            steering_input=steering_input,
        )

    def _update_arms_up_twitch(self, now: float) -> None:
        """Debounce the pose sample. A rising edge stays pending until the
        injection point accepts or rejects it on this same tick.

        An accepted enable sets ``_twitch_detector_reset_pending``. Reset
        runs here, on the control thread, before this tick's sample.
        """
        with self._twitch_lock:
            reset_detector = self._twitch_detector_reset_pending
            self._twitch_detector_reset_pending = False
        if reset_detector:
            self._arms_up.reset()
        self._arms_up.update(self._pose_sample, now)
        if self._arms_up.rising_edge:
            self._twitch_edge_pending = True

    def _maintain_twitch_latch(self, now: float) -> None:
        """Clear the latch when a tick is no longer a legal bench-test tick.

        Budget exhaustion waits until the current pulse has finished.
        Clearing the latch also cancels a pulse that is still running.
        """
        with self._twitch_lock:
            self._twitch_cleared_reason = None
            if (
                not self._twitch_test_latched
                and not (now < self._twitch_until)
                and not self._twitch_active
            ):
                return
            reason = self._twitch_latch_clear_reason_locked(now)
            if reason is not None:
                self._clear_twitch_latch_locked(now, reason)

    def _twitch_latch_clear_reason_locked(self, now: float) -> Optional[str]:
        if self._safety_state.emergency_active:
            return "emergency"
        if not self._safety_state.is_armed:
            return "disarmed"
        if self._mode != "MANUAL":
            return "mode"
        if self._calibration_mode:
            return "calibration"
        if self._twitch_test_latched and now >= self._twitch_expires_at:
            return "expiry"
        if (
            self._twitch_test_latched
            and self._twitch_budget_left <= 0
            and not (now < self._twitch_until)
        ):
            return "budget"
        return None

    def _clear_twitch_latch_locked(self, now: float, reason: str) -> None:
        self._twitch_cleared_reason = reason
        if self._twitch_test_latched:
            self._twitch_test_latched = False
            self._twitch_budget_left = 0
            self._twitch_expires_at = 0.0
            _logger.warning("ARMS-UP twitch test DISABLED (reason %s)", reason)
        self._cancel_twitch_pulse_locked(now, reason)

    def _cancel_twitch_pulse_locked(self, now: float, reason: str) -> None:
        # Time, not the latched _twitch_active flag: that flag stays True
        # until the injection point, so a pulse that already reached its
        # end would be reported as cancelled by the latch clear that follows.
        pulse_live = now < self._twitch_until
        self._twitch_until = 0.0
        self._twitch_active = False
        if pulse_live:
            self._twitch_cancel_reason = reason

    def _twitch_early_exit(self, now: float, reason: str) -> bool:
        """RC-stale and calibration returns: drop the latch, the pulse, and
        the detector streak. The re-arm latch inside the detector is kept.

        Returns True when this call cleared a pulse that was still live.
        """
        with self._twitch_lock:
            self._twitch_edge_pending = False
            pulse_live = now < self._twitch_until or self._twitch_active
            if (
                self._twitch_test_latched
                or self._twitch_active
                or now < self._twitch_until
            ):
                self._clear_twitch_latch_locked(now, reason)
            else:
                self._twitch_until = 0.0
                self._twitch_active = False
        self._arms_up.reset()
        self._twitch_still_since = None
        return pulse_live

    def _sticks_within_twitch_band(self, left: int, right: int, cfg: Any) -> bool:
        band = int(getattr(cfg, "twitch_stick_neutral_band", 6) if cfg is not None else 6)
        return (
            abs(int(left) - CENTER_OUTPUT_VALUE) <= band
            and abs(int(right) - CENTER_OUTPUT_VALUE) <= band
        )

    def _twitch_still_ok(self, now: float, cfg: Any) -> bool:
        """True when neutral has been held and both track eRPMs are in cap.

        A missing eRPM fails closed. The start gate reports that as
        ``no_rpm``; time and speed failures stay ``not_still``.
        """
        left_rpm = self._actual_left_rpm
        right_rpm = self._actual_right_rpm
        if left_rpm is None or right_rpm is None:
            return False
        since = self._twitch_still_since
        min_s = float(getattr(cfg, "twitch_min_still_s", 0.5) if cfg is not None else 0.5)
        if since is None or (now - since) < min_s - 1e-9:
            return False
        limit = float(getattr(cfg, "twitch_max_still_erpm", 300.0) if cfg is not None else 300.0)
        return abs(float(left_rpm)) <= limit and abs(float(right_rpm)) <= limit

    def _clamped_twitch_params(self, cfg: Any) -> tuple[int, float]:
        raw_n = int(getattr(cfg, "twitch_reverse_byte", 22) if cfg is not None else 22)
        raw_d = float(getattr(cfg, "twitch_duration_s", 0.25) if cfg is not None else 0.25)
        n = max(0, min(30, raw_n))
        dur = max(0.0, min(0.4, raw_d))
        if (n != raw_n or dur != raw_d) and not self._twitch_clamp_warned:
            self._twitch_clamp_warned = True
            _logger.warning(
                "ARMS-UP twitch config clamped: reverse_byte %s -> %s, duration_s %s -> %s",
                raw_n, n, raw_d, dur,
            )
        return n, dur

    def _twitch_start_block_locked(
        self,
        now: float,
        left: int,
        right: int,
        bt: tuple[int, int] | None,
        cfg: Any,
    ) -> Optional[str]:
        if cfg is None or not bool(getattr(cfg, "enabled", True)):
            return "disabled"
        if not self._twitch_test_latched:
            return self._twitch_cleared_reason or "latch"
        if self._twitch_budget_left <= 0:
            return "budget"
        if self._safety_state.emergency_active:
            return "emergency"
        if not self._safety_state.is_armed:
            return "disarmed"
        if self._mode != "MANUAL":
            return "mode"
        if self._charger_inhibit:
            return "charger"
        if self._vesc_pack_low_latched:
            return "pack_low"
        if self._calibration_mode:
            return "calibration"
        if bt is not None:
            return "bt_override"
        if not self._sticks_within_twitch_band(left, right, cfg):
            return "stick"
        if self._actual_left_rpm is None or self._actual_right_rpm is None:
            return "no_rpm"
        if not self._twitch_still_ok(now, cfg):
            return "not_still"
        if now < self._twitch_cooldown_until:
            return "cooldown"
        return None

    def _twitch_continue_block_locked(
        self,
        left: int,
        right: int,
        bt: tuple[int, int] | None,
        cfg: Any,
    ) -> Optional[str]:
        # (a) latch only — a spent budget does not cancel the pulse it paid for.
        if not self._twitch_test_latched:
            return self._twitch_cleared_reason or "latch"
        if self._safety_state.emergency_active:
            return "emergency"
        if not self._safety_state.is_armed:
            return "disarmed"
        if self._mode != "MANUAL":
            return "mode"
        if self._charger_inhibit:
            return "charger"
        if self._vesc_pack_low_latched:
            return "pack_low"
        if self._calibration_mode:
            return "calibration"
        if bt is not None:
            return "bt_override"
        if not self._sticks_within_twitch_band(left, right, cfg):
            return "stick"
        return None

    def _service_twitch_injection(
        self,
        now: float,
        left: int,
        right: int,
        bt: tuple[int, int] | None,
        stick: tuple[int, int] | None = None,
    ) -> tuple[int, int]:
        """Start or continue the reverse pulse, after the per-mode command
        and the IMU correction. A blocked edge is consumed here.

        stick: the linear RC stick bytes (before expo) for the stick-neutral
        band; expo would otherwise widen that band to about +-50 us.
        Defaults to (left, right).
        """
        cfg = getattr(config, "arms_up", None)
        stick_left, stick_right = stick if stick is not None else (left, right)
        with self._twitch_lock:
            if self._twitch_edge_pending:
                self._twitch_edge_pending = False
                reason = self._twitch_start_block_locked(now, stick_left, stick_right, bt, cfg)
                if reason is None:
                    n, dur = self._clamped_twitch_params(cfg)
                    cooldown = float(
                        getattr(cfg, "twitch_cooldown_s", 3.0) if cfg is not None else 3.0
                    )
                    self._twitch_reverse_n = n
                    self._twitch_budget_left = max(0, self._twitch_budget_left - 1)
                    self._twitch_until = now + dur
                    self._twitch_cooldown_until = now + cooldown
                    self._twitch_count += 1
                    self._twitch_blocked_reason = None
                    _logger.warning(
                        "ARMS-UP twitch: reverse %s bytes for %s s",
                        n,
                        dur,
                    )
                else:
                    self._twitch_blocked_reason = reason
            pulse = now < self._twitch_until
            if pulse:
                reason = self._twitch_continue_block_locked(stick_left, stick_right, bt, cfg)
                if reason is not None:
                    self._twitch_until = 0.0
                    self._twitch_active = False
                    self._twitch_cancel_reason = reason
                    pulse = False
                    _logger.warning("ARMS-UP twitch cancelled (reason %s)", reason)
                else:
                    byte = CENTER_OUTPUT_VALUE - int(self._twitch_reverse_n)
                    byte = max(MIN_OUTPUT, min(MAX_OUTPUT, byte))
                    left = right = byte
            self._twitch_active = pulse
        return left, right

    def _note_twitch_still(self, now: float, left: int, right: int) -> None:
        """Track how long the final emitted bytes have stayed at neutral.

        Only MANUAL counts. Disarm, any other mode, and any non-neutral
        byte clear it. The RC-stale and calibration returns clear it
        themselves before they return.
        """
        if (
            not self._safety_state.is_armed
            or self._mode != "MANUAL"
            or int(left) != CENTER_OUTPUT_VALUE
            or int(right) != CENTER_OUTPUT_VALUE
        ):
            self._twitch_still_since = None
            return
        if self._twitch_still_since is None:
            self._twitch_still_since = now

    def _arms_up_telemetry(self, now: float) -> dict:
        sample = self._pose_sample
        status = self._pose_status or {}
        min_vis = None
        l_wrist_y = r_wrist_y = l_shoulder_y = r_shoulder_y = None
        if sample is not None:
            l_wrist_y = sample.l_wrist.y
            r_wrist_y = sample.r_wrist.y
            l_shoulder_y = sample.l_shoulder.y
            r_shoulder_y = sample.r_shoulder.y
            min_vis = min(
                sample.l_wrist.visibility,
                sample.r_wrist.visibility,
                sample.l_shoulder.visibility,
                sample.r_shoulder.visibility,
            )
        return {
            "raw": self._arms_up.raw,
            "active": self._arms_up.active,
            "streak_s": self._arms_up.streak_s,
            "sample_age_s": self._arms_up.last_sample_age_s,
            "l_wrist_y": l_wrist_y,
            "r_wrist_y": r_wrist_y,
            "l_shoulder_y": l_shoulder_y,
            "r_shoulder_y": r_shoulder_y,
            "min_visibility_seen": min_vis,
            "twitch_active": self._twitch_active,
            "twitch_count": self._twitch_count,
            "twitch_blocked_reason": self._twitch_blocked_reason,
            "twitch_cancel_reason": self._twitch_cancel_reason,
            "test_latched": self._twitch_test_latched,
            "test_budget_left": int(self._twitch_budget_left),
            "test_expires_in_s": (
                max(0.0, self._twitch_expires_at - now)
                if self._twitch_test_latched else None
            ),
            "still_s": (
                0.0 if self._twitch_still_since is None
                else max(0.0, now - self._twitch_still_since)
            ),
            "crop_y0": sample.crop_y0 if sample is not None else None,
            "crop_y1": sample.crop_y1 if sample is not None else None,
            "pose_ms": status.get("pose_ms"),
            "pose_hz": status.get("pose_hz"),
            "pose_enabled": status.get("pose_enabled"),
            "mp_pose_loaded": status.get("mp_pose_loaded"),
        }

    def _auto_disarm_stick_deadband_us(self) -> int:
        safety_cfg = getattr(config, "safety", None)
        return int(getattr(safety_cfg, "auto_disarm_stick_deadband_us", 60))

    def _log_rc_no_signal(self, rc: RCInputs, mono_now: float) -> List[dict]:
        """Journal lines and JSON-event dicts for this tick's no-signal changes.

        Rate-limited per channel (RcNoSignalMonitor). main.py writes the
        returned dicts to the JSON log as events.
        """
        try:
            events = self._rc_no_signal_monitor.update(
                mono_now,
                (rc.ch1_us, rc.ch2_us, rc.ch3_us, rc.ch4_us, rc.ch5_us, rc.ch6_us),
            )
        except Exception:
            _logger.exception("RC no-signal monitor failed")
            return []
        out: List[dict] = []
        for ev in events:
            # CH6 is not used yet: no journal WARNING for it (it would fire on
            # every boot without a CH6 lead); the JSON event stays, at most
            # one per 5 s.
            if ev.channel != 6:
                _logger.warning("%s", ev.journal_line())
            out.append(ev.as_log_dict())
        return out

    @staticmethod
    def _rc_with_neutral_tracks(rc: RCInputs) -> Tuple[RCInputs, bool]:
        """Both tracks neutral (1500 us) when CH1 or CH2 has no signal.

        Returns (rc, forced). Both, not only the dead one (review
        2026-11-13): with one track neutral and a held stick on the other,
        the tank mix turns the robot in place. The rest is unchanged.
        """
        if rc_signal_ok(rc.ch1_us) and rc_signal_ok(rc.ch2_us):
            return rc, False
        return dataclass_replace(rc, ch1_us=RC_NEUTRAL_US, ch2_us=RC_NEUTRAL_US), True

    def _ramp_after_track_signal_returns(self, forced: bool, mono_now: float,
                                         bt_override_bytes) -> None:
        """No snap when the track signal comes back under a held stick.

        Armed in MANUAL on the RC sticks: on the tick the tracks go from
        forced neutral back to measured widths, pin the slew at neutral so
        the held stick ramps at the mode rate. Without it,
        snap_first_command passes the stick in one tick when the slew had
        seen no motion since the arm (same rule as the 2026-11-10 armed
        release, cce9b06). Only when the slew output is at neutral: if it is
        still ramping down, it has seen motion and already ramps from there,
        and a reset would step it to neutral. The first command after a
        re-arm is not touched (Kevin's ruling).
        """
        was_forced = self._rc_tracks_forced_neutral
        self._rc_tracks_forced_neutral = forced
        if (
            was_forced
            and not forced
            and self._safety_state.is_armed
            and self._mode == "MANUAL"
            and bt_override_bytes is None
            and self._slew_last_left == CENTER_OUTPUT_VALUE
            and self._slew_last_right == CENTER_OUTPUT_VALUE
        ):
            self._hold_slew_at_neutral(mono_now)

    def _ramp_after_phone_override_ends(self, mono_now: float, bt_override_bytes) -> None:
        """No snap when the phone override goes stale under a held RC stick.

        A fresh neutral phone override takes the slew bypass, which marks
        the slew "no motion seen" (_slew_seen_non_neutral False). When the
        override then goes stale, the RC sticks take over, and
        snap_first_command would pass a held stick in one tick. That is the
        case after a phone E-STOP: it writes one last neutral, fresh for
        0.6 s, and the phone E-STOP also ends FOLLOW_ME / WAYPOINT_NAV with
        the slew pinned at neutral (Grok 9176eb9e, 2026-11-28). So on the
        tick the override ends, armed in MANUAL with the slew output at
        neutral, pin the slew at neutral: the held stick ramps at the MANUAL
        rates. If the output is still moving it has seen motion and already
        ramps from there. Same rule as _ramp_after_track_signal_returns;
        the first command after a re-arm is not touched (Kevin's ruling).
        """
        was_present = self._bt_override_was_present
        self._bt_override_was_present = bt_override_bytes is not None
        if (
            was_present
            and bt_override_bytes is None
            and self._safety_state.is_armed
            and self._mode == "MANUAL"
            and self._slew_last_left == CENTER_OUTPUT_VALUE
            and self._slew_last_right == CENTER_OUTPUT_VALUE
        ):
            self._hold_slew_at_neutral(mono_now)

    def _sticks_within_auto_disarm_deadband(self, rc: RCInputs) -> bool:
        deadband = self._auto_disarm_stick_deadband_us()
        return (
            abs(int(rc.ch1_us) - CENTER_PULSE_WIDTH_US) <= deadband
            and abs(int(rc.ch2_us) - CENTER_PULSE_WIDTH_US) <= deadband
        )

    def _maybe_auto_disarm(
        self,
        mono_now: float,
        epoch_now: float,
        rc: RCInputs,
        bt_override_bytes: tuple[int, int] | None,
    ) -> List[SafetyEvent]:
        """Latch-disarm when the armed-idle stretch has reached the limit.

        Called at the start of process(), before update_safety, so this
        tick's normal DISARMED handling still runs. A tick that is already
        commanding motion does not fire: the end-of-tick idle update (or
        an early return) clears the timer instead.
        """
        safety_cfg = getattr(config, "safety", None)
        limit_s = float(getattr(safety_cfg, "auto_disarm_idle_s", 0.0) or 0.0)
        since = self._armed_idle_since
        if limit_s <= 0.0 or since is None or not self._safety_state.is_armed:
            return []
        idle_for = mono_now - since
        if idle_for < limit_s:
            return []
        # Known at the start of the tick, before final bytes exist. FOLLOW_ME
        # and WAYPOINT_NAV never auto-disarm, even when stationary.
        if (
            self._calibration_mode
            or self._mode != "MANUAL"
            or bt_override_bytes is not None
            or not self._sticks_within_auto_disarm_deadband(rc)
        ):
            return []
        self._safety_state, events = force_disarm(self._safety_state, mono_now)
        self._armed_idle_since = None
        _logger.warning(
            "AUTO-DISARM: armed and idle for %.0f s; flip the arm switch off and on to re-arm",
            idle_for,
        )
        return events

    def _update_armed_idle(
        self,
        mono_now: float,
        rc: RCInputs,
        bt_override_bytes: tuple[int, int] | None,
        left: int,
        right: int,
    ) -> None:
        """Start, hold, or clear the armed-idle timer from this tick's final bytes."""
        outputs_neutral = (
            int(left) == CENTER_OUTPUT_VALUE and int(right) == CENTER_OUTPUT_VALUE
        )
        idle = (
            self._safety_state.is_armed
            and self._mode == "MANUAL"
            and not self._calibration_mode
            and bt_override_bytes is None
            and self._sticks_within_auto_disarm_deadband(rc)
            and outputs_neutral
        )
        if idle:
            if self._armed_idle_since is None:
                self._armed_idle_since = mono_now
        else:
            self._armed_idle_since = None

    def _stamp_auto_disarm_telemetry(self, telemetry: dict, mono_now: float) -> None:
        since = self._armed_idle_since
        if since is None:
            idle_s = 0.0
        else:
            idle_s = mono_now - since
            if idle_s < 0.0:
                idle_s = 0.0
        telemetry["armed_idle_s"] = idle_s
        telemetry["rearm_requires_switch_cycle"] = bool(
            self._safety_state.rearm_requires_switch_cycle
        )

    @property
    def arm_switch_held_off(self) -> bool:
        """The arm switch is held OFF on this tick.

        A measured ch3 at or below arm_low_threshold_us on every tick for
        SafetyParams.latch_clear_low_persist_s (0.2 s), from the last
        update_safety. No signal never counts, and one bounced low sample
        from a loose lead does not either (Kevin, 2026-11-13). main.py uses
        it for the person-stop hold release.
        """
        return bool(getattr(self._safety_state, "ch3_low_held", False))

    @property
    def arm_low_threshold_us(self) -> int:
        """ch3 level at or below which the arm switch reads OFF.

        Read by the vision-hang self-restart gate in pi_app/app/main.py:
        the raw switch level with a fresh RC link, not cmd.is_armed, which
        also goes False on a 1 s RC dropout with the switch still up.
        """
        return int(self._safety_params.arm_low_threshold_us)

    def process(
        self,
        rc: RCInputs,
        now_epoch_s: float | None = None,
        bt_override_bytes: tuple[int, int] | None = None,
    ) -> Tuple[DriveCommand, List[SafetyEvent], dict]:
        epoch_now = now_epoch_s if now_epoch_s is not None else time.time()
        mono_now = time.monotonic()
        self._sample_vision_freshness()
        was_armed = self._safety_state.is_armed
        # FOLLOW_ME ended between ticks (web stop, calibration): set the ch4
        # latch before update_safety can see a ch4 edge.
        self._track_follow_me_exit()

        # ── Poll VESC telemetry every 50 ms ──────────────────────────────────
        _vesc_cfg = getattr(config, "vesc", None)
        _telem_enabled = bool(getattr(_vesc_cfg, "vesc_telemetry_enabled", True))
        if _telem_enabled and (mono_now - self._telem_last_poll >= 0.05):
            try:
                _telem = self._motor.get_telemetry()
            except Exception:
                _telem = None
            try:
                _rx_health_fn = getattr(self._motor, "get_rx_health", None)
                _rx_health = _rx_health_fn() if callable(_rx_health_fn) else None
            except Exception:
                _rx_health = None
            self._telem_last_poll = mono_now
            if _telem is not None:
                self._telem_last_valid = mono_now
                self._actual_left_rpm = _telem.left_rpm
                self._actual_right_rpm = _telem.right_rpm
                self._actual_left_current_a = getattr(_telem, "left_current_a", None)
                self._actual_right_current_a = getattr(_telem, "right_current_a", None)
                self._actual_left_temp_c = getattr(_telem, "left_temp_c", None)
                self._actual_right_temp_c = getattr(_telem, "right_temp_c", None)
                self._actual_left_motor_temp_c = getattr(_telem, "left_motor_temp_c", None)
                self._actual_right_motor_temp_c = getattr(_telem, "right_motor_temp_c", None)
                self._actual_left_duty = getattr(_telem, "left_duty_cycle", None)
                self._actual_right_duty = getattr(_telem, "right_duty_cycle", None)
                self._actual_left_bus_v = getattr(_telem, "left_voltage_v", None)
                self._actual_right_bus_v = getattr(_telem, "right_voltage_v", None)
                self._actual_left_bus_a = getattr(_telem, "left_current_in_a", None)
                self._actual_right_bus_a = getattr(_telem, "right_current_in_a", None)
                # Convert the SIGNED mean eRPM to forward wheel speed (m/s). The
                # signed mean cancels the steering differential (left = v + yaw,
                # right = v − yaw), so a turn does not read as overspeed to the
                # velocity loop. An average of |eRPM| reads max(|v|, |yaw|).
                # Both sides report positive eRPM driving forward (bench
                # 2026-06-11, tools/vesc_rpm_bench.py).
                _lr, _rr = _telem.left_rpm, _telem.right_rpm
                _valid_rpms = [r for r in (_lr, _rr) if r is not None]
                if _valid_rpms:
                    _avg_erpm = sum(_valid_rpms) / len(_valid_rpms)
                    # Same kinematics as FollowMeConfig.speed_loop_mps_per_byte
                    # (pi_app/control/rpm_plausibility.py) — one scale for
                    # feedback and command, or the velocity loop carries a bias.
                    self._actual_speed_mps = erpm_to_wheel_mps(
                        _avg_erpm,
                        motor_poles=int(getattr(_vesc_cfg, "motor_poles", 14)),
                        drive_gear_ratio=float(getattr(_vesc_cfg, "drive_gear_ratio", 1.0)),
                        wheel_radius_m=float(getattr(_vesc_cfg, "wheel_radius_m", 0.085)),
                        ground_speed_scale=float(getattr(_vesc_cfg, "wheel_ground_scale", 1.0)),
                    )
                else:
                    self._actual_speed_mps = None
                # Raw snapshot for TorqueGuard (before stale / RPM-gate nulling).
                # Stamp mono_now so IMPACT_BUMP uses poll dt, not the 30 Hz tick.
                self._tg_raw_telem = {
                    "left_rpm": self._actual_left_rpm,
                    "right_rpm": self._actual_right_rpm,
                    "left_current_a": self._actual_left_current_a,
                    "right_current_a": self._actual_right_current_a,
                    "speed_mps": self._actual_speed_mps,
                }
                self._tg_raw_sample_ts = mono_now
                self._vesc_rx_frame_count = int(getattr(_telem, "can_rx_frame_count", self._vesc_rx_frame_count))
                self._vesc_rx_parse_error_count = int(
                    getattr(_telem, "can_rx_parse_error_count", self._vesc_rx_parse_error_count)
                )
                self._vesc_rx_recv_error_count = int(
                    getattr(_telem, "can_rx_recv_error_count", self._vesc_rx_recv_error_count)
                )
                self._vesc_rx_reopen_count = int(
                    getattr(_telem, "can_rx_reopen_count", self._vesc_rx_reopen_count)
                )
                self._vesc_rx_last_frame_age_s = getattr(
                    _telem, "can_rx_last_frame_age_s", self._vesc_rx_last_frame_age_s
                )
                self._vesc_pack_low_latched = bool(
                    getattr(_telem, "pack_low_latched", False)
                )
                _guard_fn = getattr(self._motor, "get_pack_guard_status", None)
                if callable(_guard_fn):
                    try:
                        self._vesc_pack_guard = _guard_fn()
                    except Exception:
                        self._vesc_pack_guard = None

                # ── Per-motor staleness fallback ─────────────────────────────
                # get_telemetry() returns non-None as long as EITHER motor has
                # ever reported an RPM frame — its per-motor rpm fields are
                # never reset, so a dead RX thread or one silent VESC would
                # otherwise freeze stale numbers that are indistinguishable
                # from fresh ones. left/right_status_age_s (per-motor STATUS(9)
                # frame age) is the real freshness signal; >0.5s on either
                # motor means that motor's RPM cannot be trusted, so both are
                # cleared to force follow_me/slip back to open-loop.
                _l_age = getattr(_telem, "left_status_age_s", None)
                _r_age = getattr(_telem, "right_status_age_s", None)
                _stale_ages = [a for a in (_l_age, _r_age) if a is not None]
                _rx_alive = getattr(_telem, "rx_thread_alive", None)
                # Surface these for the /debug board (read-only diagnostics).
                self._vesc_left_status_age_s = _l_age
                self._vesc_right_status_age_s = _r_age
                self._vesc_rx_thread_alive = _rx_alive
                _motor_stale = any(a > 0.5 for a in _stale_ages)
                _rx_dead = _rx_alive is False
                if _motor_stale or _rx_dead:
                    if not self._telem_stale_warned:
                        if _rx_dead:
                            _logger.warning(
                                "VESC CAN RX thread is dead — falling back to open-loop"
                            )
                        else:
                            _logger.warning(
                                "VESC telemetry stale for >500 ms "
                                "(left_age=%s right_age=%s) — falling back to open-loop",
                                _l_age, _r_age,
                            )
                        self._telem_stale_warned = True
                    self._actual_left_rpm = None
                    self._actual_right_rpm = None
                    self._actual_speed_mps = None
                    self._actual_left_current_a = None
                    self._actual_right_current_a = None
                    self._actual_left_temp_c = None
                    self._actual_right_temp_c = None
                    self._actual_left_motor_temp_c = None
                    self._actual_right_motor_temp_c = None
                    self._actual_left_duty = None
                    self._actual_right_duty = None
                    self._actual_left_bus_v = None
                    self._actual_right_bus_v = None
                    self._actual_left_bus_a = None
                    self._actual_right_bus_a = None
                    self._tg_raw_telem = None
                    self._tg_raw_sample_ts = None
                else:
                    self._telem_stale_warned = False

                # ── RPM plausibility gate ────────────────────────────────────
                # Compare the bytes we most recently EMITTED (slew output of the
                # previous tick) with the eRPM just read back. Commanded to move
                # but reading ~0 for rpm_plausibility_window_s → the readback is
                # dead or the wheel is stalled; either way the velocity PID must
                # not chase it. Null the closed-loop inputs (same open-loop
                # fallback as stale telemetry) until real RPM returns.
                if self._rpm_gate is not None:
                    _plausible = self._rpm_gate.update(
                        mono_now,
                        left_cmd_byte=int(self._slew_last_left),
                        right_cmd_byte=int(self._slew_last_right),
                        left_rpm=self._actual_left_rpm,
                        right_rpm=self._actual_right_rpm,
                    )
                    self._vesc_rpm_plausible = _plausible
                    if not _plausible:
                        if not self._rpm_gate_warned:
                            _logger.warning(
                                "VESC RPM implausible: commanded L=%d R=%d bytes but eRPM "
                                "L=%s R=%s for >%.1fs (motors=%s) — treating telemetry as "
                                "invalid, falling back to open-loop",
                                int(self._slew_last_left), int(self._slew_last_right),
                                self._actual_left_rpm, self._actual_right_rpm,
                                self._rpm_gate.window_s,
                                ",".join(self._rpm_gate.tripped_motors),
                            )
                            self._rpm_gate_warned = True
                        self._actual_left_rpm = None
                        self._actual_right_rpm = None
                        self._actual_speed_mps = None
                    elif self._rpm_gate_warned:
                        _logger.warning("VESC RPM plausible again — closed-loop re-enabled")
                        self._rpm_gate_warned = False
            elif (self._telem_last_valid > 0.0
                  and (mono_now - self._telem_last_valid) > 0.5
                  and not self._telem_stale_warned):
                _logger.warning(
                    "VESC telemetry stale for >500 ms — falling back to open-loop"
                )
                self._telem_stale_warned = True
                self._actual_left_rpm = None
                self._actual_right_rpm = None
                self._actual_speed_mps = None
                self._actual_left_current_a = None
                self._actual_right_current_a = None
                self._actual_left_temp_c = None
                self._actual_right_temp_c = None
                self._actual_left_motor_temp_c = None
                self._actual_right_motor_temp_c = None
                self._actual_left_bus_v = None
                self._actual_right_bus_v = None
                self._actual_left_bus_a = None
                self._actual_right_bus_a = None
                self._tg_raw_telem = None
                self._tg_raw_sample_ts = None
            if isinstance(_rx_health, dict):
                self._vesc_rx_frame_count = int(_rx_health.get("rx_frame_count", self._vesc_rx_frame_count))
                self._vesc_rx_parse_error_count = int(
                    _rx_health.get("rx_parse_error_count", self._vesc_rx_parse_error_count)
                )
                self._vesc_rx_recv_error_count = int(
                    _rx_health.get("rx_recv_error_count", self._vesc_rx_recv_error_count)
                )
                self._vesc_rx_reopen_count = int(_rx_health.get("rx_reopen_count", self._vesc_rx_reopen_count))
                _rx_age = _rx_health.get("rx_last_frame_age_s", self._vesc_rx_last_frame_age_s)
                self._vesc_rx_last_frame_age_s = (
                    float(_rx_age) if isinstance(_rx_age, (int, float)) else None
                )
                if "rx_thread_alive" in _rx_health:
                    self._vesc_rx_thread_alive = _rx_health.get("rx_thread_alive")

        # Keep IMU state and telemetry current even when RC staleness returns
        # early below. Producer-side yaw already integrates independently;
        # this consumes its cumulative delta without double-integrating.
        if self._imu_compensator is not None:
            self._imu_compensator.get_heading_deg()

        # RC staleness watchdog: if no RC update for >1s, force disarm.
        # Monotonic clock end to end: the reader stamps frames with
        # time.monotonic(). The wall clock steps at boot on this Pi (RTC
        # reset, then NTP), and a backward step made a dead link look fresh.
        # 0.0 means no frame yet (sticks centred, ch3 mid: cannot arm).
        rc_age, rc_is_stale = _rc_age_and_staleness(rc.last_update_mono_s, mono_now)
        if rc_is_stale:
            self._motor.stop()
            self._reset_slew_state(mono_now)
            self._relay.set_armed(False)
            # A stale link sets the re-arm latch (Kevin, 2026-11-13: "Latch
            # it"). Before, the robot re-armed by itself when the USB /
            # Arduino link came back with the arm switch still up; now it
            # needs ch3 held low for latch_clear_low_persist_s, then held
            # high. This is a gap in the serial lines, not a receiver no
            # signal (that one latches in update_safety).
            fm_was_on = self._mode == "FOLLOW_ME" or self._safety_state.follow_me_active
            self._safety_state = SafetyState(
                is_armed=False,
                last_transition_mono_s=mono_now,
                emergency_active=self._safety_state.emergency_active,
                rearm_requires_switch_cycle=True,
                # The ch4 latch is kept, and a FOLLOW_ME that this ends sets
                # it (every FOLLOW_ME exit, Kevin 2026-11-13).
                ch4_requires_low=self._safety_state.ch4_requires_low or fm_was_on,
            )
            self._mode = "MANUAL"
            self._armed_idle_since = None
            if was_armed:
                self._on_armed_session_ended()
            # An RC dropout is not a deliberate disarm: the driver keeps the
            # last deliberate arm state, so a pack-low latch survives it.
            self._update_driver_armed(rc_live=False, ch3_us=rc.ch3_us, forced_disarm=False)
            self._push_motor_drive_context()
            cmd = DriveCommand(
                left_byte=CENTER_OUTPUT_VALUE,
                right_byte=CENTER_OUTPUT_VALUE,
                is_armed=False,
                emergency_active=self._safety_state.emergency_active,
            )
            self._last_follow_me_emitted_forward_byte = None
            self._twitch_early_exit(mono_now, "rc_stale")
            rc_telem = {
                "mode": "MANUAL",
                "rc_stale": True,
                "rc_age_s": rc_age if math.isfinite(rc_age) else None,
            }
            # Ends a watch or a pass (the mode is MANUAL already, above).
            self._gate_pass_force_abort("rc_stale", rc_telem)
            # The link is gone: the route aborts (rc_link_lost / disarmed).
            self._tick_and_apply_route(rc_telem, mono_now, rc_live=False, sticks_neutral=True)
            rc_telem["gate_pass"] = self._gate_pass_status
            self._merge_vision_telemetry(rc_telem)
            self._stamp_auto_disarm_telemetry(rc_telem, mono_now)
            self._end_vision_tick()
            self._track_follow_me_exit()
            self._tick_torque_guard(
                mono_now, CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE, rc_telem, armed=False,
            )
            return cmd, [SafetyEvent.RC_STALE], rc_telem

        # No signal on a channel (safety findings 1 and 5,
        # docs/rc_arduino_gps_wiring.md): journal and JSON events on entry and
        # exit, then a dead track channel makes both tracks neutral for
        # everything below (the mixer would map the 0 us sentinel to full
        # reverse). update_safety handles ch3 / ch4 / ch5.
        self._last_rc_us = (rc.ch1_us, rc.ch2_us, rc.ch3_us, rc.ch4_us, rc.ch5_us)
        rc_no_signal_events = self._log_rc_no_signal(rc, mono_now)
        rc, tracks_forced = self._rc_with_neutral_tracks(rc)
        self._ramp_after_track_signal_returns(tracks_forced, mono_now, bt_override_bytes)
        # Keep this BEFORE update_safety: on a re-arm tick it still sees the
        # robot disarmed and does not hold, so the first command after a
        # re-arm is untouched (Kevin's ruling; a live /drive override can be
        # present across a disarm, so the ordering is what protects it).
        self._ramp_after_phone_override_ends(mono_now, bt_override_bytes)

        # Auto-disarm before update_safety so this tick's DISARMED handling
        # (motor stop, relay off, slew reset, follow-me exit) still runs.
        # 2026-09-24 overnight-armed incident.
        auto_events = self._maybe_auto_disarm(
            mono_now, epoch_now, rc, bt_override_bytes
        )
        # Update safety. This now runs on EVERY tick before the calibration
        # early-return below, so RC-stale disarm, ch3 disarm, and ch5 e-stop
        # take effect even while the calibration wizard is driving the motors.
        latched_before = self._safety_state.rearm_requires_switch_cycle
        self._safety_state, events = update_safety(
            self._safety_state,
            ch3_us=rc.ch3_us,
            ch4_us=rc.ch4_us,
            ch5_us=rc.ch5_us,
            now_epoch_s=epoch_now,
            params=self._safety_params,
            # Safety timing runs on the monotonic clock: NTP steps the wall
            # clock after boot (no RTC battery) and must not move it.
            now_mono_s=mono_now,
        )
        if latched_before and not self._safety_state.rearm_requires_switch_cycle:
            _logger.warning("Arm latch cleared: arm switch seen OFF")
        # RC arm-channel fail-safe (2026-11-05): armed, and ch3 has not been
        # held high for arm_midband_disarm_s (the CH3/CH4 hybrid-mix fault).
        midband_disarm: dict | None = None
        if SafetyEvent.ARM_MIDBAND_DISARM in events:
            _held = self._safety_state.ch3_held_high_mono_s
            _since_s = (mono_now - _held) if _held is not None else None
            midband_disarm = {
                "ch3_us": int(rc.ch3_us),
                "ch4_us": int(rc.ch4_us),
                "since_held_high_s": round(_since_s, 3) if _since_s is not None else None,
                "mode": self._mode,
            }
            _logger.warning(
                "ARM SWITCH MID-BAND DISARM: armed in %s, but ch3 has not held >= %d us "
                "for %.2f s (now %d us). Check the transmitter's CH3/CH4 mix "
                "(HotRC hybrid/jog mode must be off), then flip the arm switch "
                "off and on to re-arm",
                self._mode,
                int(self._safety_params.arm_high_threshold_us),
                _since_s if _since_s is not None else float("nan"),
                int(rc.ch3_us),
            )
        if auto_events:
            events = [*auto_events, *events]
        if was_armed and not self._safety_state.is_armed:
            self._on_armed_session_ended()
        # The RC link is live here (the stale path returned above). An
        # auto-disarm (force_disarm) is deliberate; it emits DISARMED.
        self._update_driver_armed(
            rc_live=True,
            ch3_us=rc.ch3_us,
            forced_disarm=any(e is SafetyEvent.DISARMED for e in auto_events),
        )
        self._push_motor_drive_context()

        # Initialize telemetry before any event handler can write to it.
        # (Previously this dict was created further down, so the
        # FOLLOW_ME_ENTERED-with-no-target branch raised UnboundLocalError.)
        # charger_inhibit is always present (not just on engage) so consumers
        # (run log, SSE, FM trial JSONL) can see the RELEASED state too —
        # previously it only appeared in the dict while inhibiting, so nothing
        # downstream could ever log/see the transition (2026-06-13 field bug).
        telemetry: dict = {"charger_inhibit": self._charger_inhibit}
        if midband_disarm is not None:
            telemetry["arm_midband_disarm"] = midband_disarm
        if rc_no_signal_events:
            telemetry["rc_no_signal_events"] = rc_no_signal_events
        self._merge_vision_telemetry(telemetry)

        # Calibration early-return — now AFTER update_safety so safety is
        # always enforced. The wizard issues drive commands directly, so
        # process() outputs neutral here, but we still cut the motors and
        # mirror the emergency/disarm behavior when safety demands it.
        if self._calibration_mode:
            if any(e is SafetyEvent.EMERGENCY_TRIGGERED for e in events):
                self._shutdown.schedule_shutdown(delay_seconds=5.0)
            if (not self._safety_state.is_armed) or self._safety_state.emergency_active:
                self._motor.stop()
            self._relay.set_armed(self._safety_state.is_armed)
            cmd = DriveCommand(
                left_byte=CENTER_OUTPUT_VALUE,
                right_byte=CENTER_OUTPUT_VALUE,
                is_armed=self._safety_state.is_armed,
                emergency_active=self._safety_state.emergency_active,
            )
            self._last_follow_me_emitted_forward_byte = None
            cleared_pulse = self._twitch_early_exit(mono_now, "calibration")
            with self._twitch_lock:
                write_neutral = bool(
                    self._twitch_calib_neutral_pending or cleared_pulse
                )
                if write_neutral:
                    self._twitch_calib_neutral_pending = False
            if write_neutral:
                self._motor.set_tracks(CENTER_OUTPUT_VALUE, CENTER_OUTPUT_VALUE)
            cal_telem = {
                "mode": "CALIBRATING",
                "calibration": True,
                "is_armed": self._safety_state.is_armed,
                "emergency_active": self._safety_state.emergency_active,
            }
            # The wizard owns the motors: no watch or pass survives it.
            self._gate_pass_force_abort("mode_change", cal_telem)
            # Pause the route (HOLD does not pull the mode back while calibrating).
            self._tick_and_apply_route(
                cal_telem, mono_now, rc_live=True, sticks_neutral=True,
            )
            if midband_disarm is not None:
                cal_telem["arm_midband_disarm"] = midband_disarm
            if rc_no_signal_events:
                cal_telem["rc_no_signal_events"] = rc_no_signal_events
            self._armed_idle_since = None
            self._merge_vision_telemetry(cal_telem)
            self._stamp_auto_disarm_telemetry(cal_telem, mono_now)
            self._end_vision_tick()
            self._track_follow_me_exit()
            return cmd, events, cal_telem

        # Pack guard (latched, RESTRICTED, post-latch session, or unreadable):
        # read once per tick. It refuses the FOLLOW_ME starts below and ends a
        # running FOLLOW_ME / WAYPOINT_NAV session (_leave_autonomy_if_pack_guarded).
        self._pack_guard_block, self._pack_guard_block_status = self._pack_guard_autonomy_block()

        # React to mode transitions from safety events
        gate_pass_mode_change = False
        for ev in events:
            if ev is SafetyEvent.FOLLOW_ME_ENTERED:
                route_block = self._follow_me_route_block()
                if route_block is not None:
                    # Do not leave the route leg. A ch4 edge is not a hijack.
                    self._refuse_follow_me_start(route_block, telemetry, mono_now)
                elif self._mode == "GATE_PASS":
                    # A ch4 flip during a pass ends the pass (mode_change, to
                    # MANUAL); it does not start FOLLOW_ME. A restart needs
                    # ch4 low and a new edge, as after any refusal.
                    self._safety_state.set_follow_me_active(False)
                    self._mark_follow_me_ended()
                    gate_pass_mode_change = True
                    telemetry["follow_me_activation_blocked"] = "gate_pass"
                    self._note_follow_me_refusal("gate_pass", mono_now)
                    _logger.warning("FOLLOW_ME start refused: gate pass driving (the pass ends)")
                elif self._pack_guard_block is not None:
                    self._mode = "MANUAL"
                    self._safety_state.set_follow_me_active(False)
                    # A refused start also ends FOLLOW_ME: a later start
                    # needs ch4 held low and a new edge (Kevin, 2026-11-13).
                    self._mark_follow_me_ended()
                    telemetry["follow_me_activation_blocked"] = "pack_guard"
                    self._note_follow_me_refusal("pack_guard", mono_now)
                    _logger.warning(
                        "FOLLOW_ME start refused: pack guard %s", self._pack_guard_block
                    )
                elif self._follow_me_target_present():
                    self._mode = "FOLLOW_ME"
                    if self._follow_me is not None:
                        self._follow_me.start_recorder()
                else:
                    # New engagement rule: don't enter Follow Me unless a
                    # target is already present. A stale stream is not a
                    # target even when the frozen list is non-empty.
                    self._mode = "MANUAL"
                    self._safety_state.set_follow_me_active(False)
                    self._mark_follow_me_ended()
                    if self._vision_is_stale():
                        why = "vision_stale"
                    else:
                        why = "no_target"
                    telemetry["follow_me_activation_blocked"] = why
                    self._note_follow_me_refusal(why, mono_now)
                    _logger.warning(
                        "FOLLOW_ME start refused: %s; flip FOLLOW_ME off and on "
                        "with the person in front of the robot",
                        "camera stream stale" if why == "vision_stale" else "no person in view",
                    )
            elif ev in (SafetyEvent.FOLLOW_ME_EXITED, SafetyEvent.EMERGENCY_TRIGGERED):
                if self._follow_me is not None:
                    self._follow_me.stop_recorder()
                if self._mode == "FOLLOW_ME" or ev is SafetyEvent.FOLLOW_ME_EXITED:
                    self._mark_follow_me_ended()
                self._mode = "MANUAL"
                if self._gesture is not None:
                    self._gesture.notify_external_deactivation()
        # Disarm exits waypoint nav and gate pass (the module also aborts
        # "disarm" on this tick, below).
        if not self._safety_state.is_armed and (
            self._mode in ("WAYPOINT_NAV", "GATE_PASS") or self._mode in _ROUTE_LEG_MODES
        ):
            self._mode = "MANUAL"

        # Hand-gesture Follow Me activation/deactivation
        gesture_event: GestureEvent | None = None
        gesture_status: dict | None = None
        if self._gesture is not None:
            gesture_event = self._gesture.update(self._hand_data)
            gesture_status = self._gesture.get_status()
            if gesture_event is GestureEvent.ACTIVATE:
                if not self._safety_state.is_armed:
                    gesture_event = None  # cannot activate
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_disarmed"
                elif self._follow_me_route_block() is not None:
                    gesture_event = None
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_route"
                elif (
                    self._follow_me is None
                    or not self._follow_me_target_present()
                ):
                    gesture_event = None  # cannot activate
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_no_target"
                elif self._pack_guard_block is not None:
                    gesture_event = None  # cannot activate
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_pack_guard"
                elif self._operator_estop_latched():
                    gesture_event = None  # cannot activate
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_phone_estop"
                elif self._mode == "GATE_PASS":
                    # Not a FOLLOW_ME start; it ends the pass (mode_change).
                    gesture_event = None
                    gesture_status["event"] = None
                    gesture_status["event_reason"] = "blocked_gate_pass"
                    gate_pass_mode_change = True
                else:
                    self._mode = "FOLLOW_ME"
                    self._safety_state.set_follow_me_active(True)
                    self._follow_me.start_recorder()
            elif gesture_event is GestureEvent.DEACTIVATE:
                if self._mode == "FOLLOW_ME":
                    self._mode = "MANUAL"
                    self._safety_state.set_follow_me_active(False)
                    self._mark_follow_me_ended()
                    if self._follow_me is not None:
                        self._follow_me.stop_recorder()

        # A start (RC, web or gesture) ends the refusal note, so an old
        # "start refused" does not reappear on the phone after the next exit.
        if self._mode == "FOLLOW_ME":
            self._follow_me_refusal = None

        # Emergency triggered: stop motors, disarm, schedule shutdown
        if any(e is SafetyEvent.EMERGENCY_TRIGGERED for e in events):
            self._motor.stop()
            self._relay.set_armed(False)
            self._shutdown.schedule_shutdown(delay_seconds=5.0)

        # A latched phone E-STOP leaves FOLLOW_ME / WAYPOINT_NAV first, before
        # any command is computed (2026-11-28).
        self._leave_autonomy_on_operator_estop(telemetry, mono_now)
        # Stale vision leaves FOLLOW_ME before any command is computed, so
        # this tick takes the MANUAL (stick) path.
        self._leave_follow_me_if_vision_stale(telemetry, mono_now)
        # Same for WAYPOINT_NAV on a stale detection stream, when its heading
        # reference is lost or stale, or ALIGN has run too long (2026-11-10
        # status audit, items 3 and 4).
        self._leave_waypoint_nav_if_unsafe(telemetry, mono_now)
        # And both autonomous modes while the pack guard blocks them.
        self._leave_autonomy_if_pack_guarded(telemetry, mono_now)
        # Route supervisor, then the gate pass. The route queues a gate
        # request and sets the mode before the gate module consumes it, so a
        # leg boundary never spends a tick in MANUAL. Sticks are debounced
        # once and shared.
        route_sticks_neutral = self._gate_pass_sticks_neutral(rc, bt_override_bytes, mono_now)
        self._tick_and_apply_route(
            telemetry, mono_now,
            rc_live=not tracks_forced, sticks_neutral=route_sticks_neutral,
        )
        # Gate pass: after every exit above, before the command. It sets the
        # mode (GATE_PASS only while the module drives). Idle: one early
        # return, no BEV, no allocation.
        gp_out = self._run_gate_pass(
            telemetry, mono_now, rc, bt_override_bytes,
            rc_live=not tracks_forced, mode_change=gate_pass_mode_change,
            sticks_neutral=route_sticks_neutral,
        )
        gp_watching = (
            self._mode == "MANUAL" and self._gate_pass.state in self._GATE_PASS_WATCH_STATES
        )
        telemetry["gate_pass"] = self._gate_pass_status

        # Detour state never outlives its leg: mode exit, disarm, route
        # pause/stop, or a new segment drops it before the command.
        self._detour_lifecycle()
        self._detour_stop = False

        # Command computation
        telemetry["mode"] = self._mode
        self._maintain_twitch_latch(mono_now)
        self._update_arms_up_twitch(mono_now)
        if self._gesture is not None:
            telemetry["gesture_phase"] = self._gesture.phase_name
            if gesture_event is not None:
                telemetry["gesture_event"] = gesture_event.name
            if gesture_status is None:
                gesture_status = self._gesture.get_status()
            gesture_status["hand_poll_enabled"] = self.hand_poll_wanted(
                self._safety_state.is_armed
            )
            telemetry["gesture"] = gesture_status

        wp_pivot_active = False
        wp_in_align = False
        autonomy_cmd: AutonomyCommand | None = None
        # Linear RC stick bytes (before expo); None outside RC tank drive.
        rc_stick_linear: tuple[int, int] | None = None
        if self._mode == "WAYPOINT_NAV" and self._waypoint_nav is not None:
            autonomy_cmd, wp_pivot_active, wp_in_align = self._compute_waypoint_autonomy_command(telemetry, mono_now)
            if isinstance(telemetry.get("route_mission"), dict):
                telemetry["route_mission"] = dict(telemetry["route_mission"], **self._detour_status)
            left = autonomy_cmd.left_byte
            right = autonomy_cmd.right_byte
            steering_input = autonomy_cmd.steering_input
        elif self._mode == "FOLLOW_ME" and self._follow_me is not None:
            autonomy_cmd = self._compute_follow_me_autonomy_command(telemetry, mono_now)
            left = autonomy_cmd.left_byte
            right = autonomy_cmd.right_byte
            steering_input = autonomy_cmd.steering_input
        elif self._mode in _ROUTE_LEG_MODES:
            # Indoor, lock-run and bridge. The leg controllers return a speed
            # and a heading target. Bytes are mixed here, then the IMU hold
            # and the unchanged safety stack run below. No leg writes motors.
            left, right = self._compute_route_leg_bytes(telemetry, mono_now)
            steering_input = 0.0
            autonomy_cmd = AutonomyCommand(
                source=self._mode, left_byte=left, right_byte=right,
                steering_input=0.0, nav_state=self._mode,
            )
        elif self._mode == "GATE_PASS":
            # SURVEY / AIM / COMMITTING. Phone override bytes are ignored here
            # (a non-neutral phone command ended the pass above: "stick").
            if gp_out is not None and gp_out.drive:
                left, right = mix_to_bytes(
                    gp_out.v_cmd, gp_out.yaw_cmd,
                    deadband_byte=self._gate_pass_deadband,
                    neutral=CENTER_OUTPUT_VALUE, half_range=127,
                )
            else:
                left = right = self.NEUTRAL
            steering_input = 0.0
            autonomy_cmd = AutonomyCommand(
                source="GATE_PASS", left_byte=left, right_byte=right,
                steering_input=0.0, nav_state=self._gate_pass.state.value,
            )
        elif gp_watching:
            # WATCHING_* / CONFIRM_OPEN: parked. A stick or a phone command
            # ended the watch above, so this holds only neutral sticks.
            left = right = self.NEUTRAL
            steering_input = 0.0
        elif bt_override_bytes is not None:
            left, right = bt_override_bytes
            steering_input = self._bytes_to_steering_input(left, right)
        else:
            # Tank-drive: ch1 is left throttle, ch2 is right throttle
            try:
                f_full = int(getattr(config.rc_map, 'forward_full_us', 1950))
                r_full = int(getattr(config.rc_map, 'reverse_full_us', 1050))
                expo = float(getattr(config.rc_map, 'stick_expo', 0.0))
                pivot_scale = float(getattr(config.rc_map, 'pivot_scale', 1.0))
            except Exception:
                f_full, r_full, expo, pivot_scale = 1950, 1050, 0.0, 1.0

            left_lin = map_pulse_to_byte_saturated(rc.ch1_us, f_full, r_full)
            right_lin = map_pulse_to_byte_saturated(rc.ch2_us, f_full, r_full)
            # Steering intent (heading-hold neutral test, straight latch, IMU
            # blend) and the twitch stick band read the LINEAR bytes: their
            # thresholds are tuned for linear sticks. With expo-shaped bytes
            # the hold read gentle turns as "straight" and fought them (sim,
            # 2026-09-27 review: 64-120 deg turns became 4-8 deg).
            steering_input = self._bytes_to_steering_input(left_lin, right_lin)
            rc_stick_linear = (left_lin, right_lin)
            # Expo: gentle near the centre, full scale at the edge. Turn
            # slow-down: a pivot runs at pivot_scale of the track speed,
            # straight is unchanged (2026-11-30). Both keep the turn radius
            # (mapping.shape_stick_pair).
            left, right = shape_stick_pair(left_lin, right_lin, expo, pivot_scale)

        telemetry["autonomy_source"] = autonomy_cmd.source if autonomy_cmd is not None else "MANUAL_OR_BT"

        # Apply IMU steering compensation — skip in Follow Me mode where the
        # controller intentionally changes heading to track a person.
        if self._mode == "FOLLOW_ME":
            imu_correction = None
            if self._imu_compensator is not None:
                self._imu_compensator.reset_target_heading()
        elif self._mode == "MANUAL" and bt_override_bytes is not None:
            # Web/BT teleop should follow operator wheel commands exactly.
            # Disable IMU auto-steer in this path to prevent left/right bias
            # from heading-hold corrections during straight W/S holds.
            imu_correction = None
            if self._imu_compensator is not None:
                self._imu_compensator.reset_target_heading()
        elif self._mode == "GATE_PASS":
            imu_correction = self._gate_pass_imu_correction(gp_out, mono_now)
        else:
            imu_correction = self._apply_imu_compensation(steering_input, mono_now)
        if wp_in_align:
            # ALIGN state drives a proportional pivot yaw directly (see
            # WaypointNavController._pivot_yaw_for_error); don't stack an
            # IMU correction on top. PID state still advances for the DRIVE
            # transition.
            imu_correction = None
        telemetry["steering_input"] = steering_input
        telemetry["imu_correction_raw"] = imu_correction
        telemetry["wp_in_align"] = wp_in_align

        # Expose PID debug fields from IMU compensator
        if self._imu_compensator is not None:
            try:
                status = self._imu_compensator.get_status()
                telemetry["pid_error_deg"] = status.pid_error_deg
                telemetry["pid_p"] = status.pid_p
                telemetry["pid_i"] = status.pid_i
                telemetry["pid_d"] = status.pid_d
                telemetry["pid_correction"] = status.pid_correction
            except Exception:
                pass
        
        # Straight-intent gating for dual-throttle skid steer
        tol = getattr(config.imu_steering, 'straight_equal_tolerance_us', 20)
        min_th = getattr(config.imu_steering, 'straight_min_throttle_us', 80)
        rel_pct = getattr(config.imu_steering, 'straight_relative_tolerance_pct', 0.15)
        hysteresis_s = getattr(config.imu_steering, 'straight_disengage_hysteresis_s', 0.0)

        # Derive moving_ok from the appropriate source. Heading lock uses the
        # separate manual_rc_forward_intent flag below; corrected motor output
        # and equal reverse RC commands must never qualify it.
        manual_rc_forward_intent = False
        if self._is_autonomous_mode():
            left_diff = abs(left - CENTER_OUTPUT_VALUE)
            right_diff = abs(right - CENTER_OUTPUT_VALUE)
            moving_ok = max(left_diff, right_diff) >= 4
            # Allow IMU correction to pivot the robot when waypoint nav has
            # gated forward speed to 0 for a large heading error.
            if wp_pivot_active:
                moving_ok = True
        elif bt_override_bytes is not None:
            bt_left, bt_right = bt_override_bytes
            bt_left_diff = abs(bt_left - CENTER_OUTPUT_VALUE)
            bt_right_diff = abs(bt_right - CENTER_OUTPUT_VALUE)
            moving_ok = max(bt_left_diff, bt_right_diff) >= 20
        else:
            d1 = rc.ch1_us - 1500
            d2 = rc.ch2_us - 1500
            moving_ok = max(abs(d1), abs(d2)) >= min_th
            manual_rc_forward_intent = d1 >= min_th and d2 >= min_th

        # Determine equal_ok based on input source
        if self._is_autonomous_mode():
            abs_diff = abs(left - right)
            equal_abs_ok = abs_diff <= 10
            max_abs = max(abs(left - CENTER_OUTPUT_VALUE), abs(right - CENTER_OUTPUT_VALUE), 1)
            equal_rel_ok = (abs_diff / max_abs) <= rel_pct
        elif bt_override_bytes is not None:
            bt_left, bt_right = bt_override_bytes
            abs_diff = abs(bt_left - bt_right)
            equal_abs_ok = abs_diff <= 10
            max_abs = max(abs(bt_left - CENTER_OUTPUT_VALUE), abs(bt_right - CENTER_OUTPUT_VALUE), 1)
            equal_rel_ok = (abs_diff / max_abs) <= rel_pct
        else:
            abs_diff = abs(rc.ch1_us - rc.ch2_us)
            equal_abs_ok = abs_diff <= tol
            # Relative check (difference relative to magnitude)
            max_abs = max(abs(d1), abs(d2), 1)
            equal_rel_ok = (abs_diff / max_abs) <= rel_pct
        equal_ok = equal_abs_ok or (moving_ok and equal_rel_ok)
        # Manual/BT: low steering intent should still count as straight command
        # even when raw track values are slightly mismatched.
        if self._mode == "MANUAL":
            hold_steer = float(getattr(config.imu_steering, "manual_hold_max_steering", 0.18))
            if moving_ok and abs(steering_input) <= hold_steer:
                equal_ok = True
        now_s = mono_now
        is_moving_straight = False
        if moving_ok and equal_ok:
            is_moving_straight = True
            self._straight_latched = True
            self._straight_disengage_deadline = now_s + hysteresis_s
        else:
            if self._straight_latched and now_s <= self._straight_disengage_deadline:
                is_moving_straight = True
            else:
                self._straight_latched = False
        if (
            self._imu_compensator is not None
            and is_moving_straight
            and self._mode == "MANUAL"
            and not self._was_moving_straight
        ):
            # MANUAL heading hold works in the raw IMU frame, with or without
            # a GPS heading lock. Lock the target at straight-drive entry;
            # after that the compensator re-captures it each time the
            # steering returns to neutral, so the target is always the
            # heading the operator last chose. While the robot still
            # rotates (the turn just ended), the capture waits for the
            # rotation to stop (manual_capture_max_yaw_rate_dps, 2026-11-30).
            #
            # 2026-09-27: with the GPS offset locked, this block re-applied a
            # true-frame target, captured at straight entry, on EVERY tick.
            # The straight latch survives stick pulses (0.8 s hysteresis,
            # 35 % relative tolerance, |steering| <= 0.18), so that target
            # never moved while the operator turned, and it overwrote the
            # compensator's neutral re-capture. Each time the sticks evened
            # out, the hold drove back toward the old heading at up to the
            # 35-byte cap (17:32: 52 s of right stick, 27 deg to the left).
            # A relocked offset would also have turned the robot by the
            # change. Waypoint nav sets its own true-frame target elsewhere.
            try:
                self._imu_compensator.reset_target_heading(defer_while_rotating=True)
            except Exception:
                pass
        # Only a MANUAL tick counts as "already straight". The straight latch
        # carries across a mode switch, and a waypoint target (or any other
        # mode's target) must not survive into MANUAL: the first MANUAL
        # straight tick always re-locks the current heading.
        self._was_moving_straight = is_moving_straight and self._mode == "MANUAL"

        self._check_imu_frame_continuity(mono_now)
        if (
            self._gps_heading_aligner is not None
            and self._gps_reading is not None
            and self._imu_compensator is not None
        ):
            try:
                align_imu = self._imu_compensator.get_status()
                self._gps_heading_aligner.update(
                    self._gps_reading.latitude,
                    self._gps_reading.longitude,
                    float(align_imu.heading_deg),
                    self._gps_reading.fix_quality,
                    self._gps_reading.timestamp,
                    lock_allowed=(
                        self._mode == "MANUAL"
                        and bt_override_bytes is None
                        and is_moving_straight
                        and manual_rc_forward_intent
                    ),
                    yaw_rate_dps=float(align_imu.yaw_rate_dps),
                )
                # Per-epoch course-over-ground lock: source-agnostic (RC or
                # web/BT teleop) and tolerant of a wobbly path. Forward intent
                # comes from the bytes last emitted to the motors, so a reverse
                # run (course 180 deg from heading) can never contribute.
                _rd = self._gps_reading
                _fwd = (
                    int(self._slew_last_left) > CENTER_OUTPUT_VALUE + 6
                    and int(self._slew_last_right) > CENTER_OUTPUT_VALUE + 6
                )
                self._gps_heading_aligner.update_cog(
                    float(align_imu.heading_deg),
                    getattr(_rd, "cog_deg", None),
                    getattr(_rd, "sog_mps", None),
                    _rd.fix_quality,
                    _rd.timestamp,
                    # LOCK_RUN collects Doppler COG only. The displacement lock
                    # stays a MANUAL path (and is off in the aligner config).
                    forward_intent=(
                        _fwd and self._mode in ("MANUAL", LOCK_RUN)
                    ),
                    yaw_rate_dps=float(align_imu.yaw_rate_dps),
                )
            except Exception:
                pass

        # Apply correction to motor outputs continuously with steering-scaled blending
        corr_applied = None
        if imu_correction is not None:
            # Blend factor reduces correction as steering_input magnitude increases
            zero_at = float(getattr(config.imu_steering, 'correction_zero_at_steering', 0.5))
            si = max(0.0, min(1.0, abs(steering_input)))
            if zero_at <= 0.0:
                blend = 0.0
            else:
                blend = max(0.0, 1.0 - (si / zero_at))
            telemetry["correction_blend"] = blend
            corr = imu_correction * blend

            if self._mode == "MANUAL" and bt_override_bytes is not None:
                bt_max_corr = float(getattr(config.imu_steering, "manual_bt_max_correction", 12.0))
                corr = max(-bt_max_corr, min(bt_max_corr, corr))

            # Speed-dependent gain scheduling: attenuate correction at high
            # wheel speed where each byte produces more turning force.
            speed_scale = 1.0
            gs_enabled = bool(getattr(config.imu_steering, 'gain_schedule_enabled', False))
            if gs_enabled and moving_ok:
                ref = float(getattr(config.imu_steering, 'gain_schedule_ref_speed_byte', 50.0))
                speed_byte = max(abs(left - CENTER_OUTPUT_VALUE),
                                 abs(right - CENTER_OUTPUT_VALUE))
                if ref > 0.0 and speed_byte > ref:
                    speed_scale = ref / speed_byte
                corr = corr * speed_scale
            telemetry["speed_gain_scale"] = speed_scale

            # Apply corrections only when moving to avoid idle spin corrections
            if moving_ok and abs(corr) > 0.0:
                # Apply so that positive correction increases left and decreases right
                left = self._apply_steering_correction(left, corr)
                right = self._apply_steering_correction(right, -corr)
                corr_applied = corr

        # Optional per-side straight bias to cancel residual skew; only when straight intent
        if is_moving_straight:
            try:
                biasL = int(getattr(config.imu_steering, 'straight_bias_left_byte', 0))
                biasR = int(getattr(config.imu_steering, 'straight_bias_right_byte', 0))
                if biasL or biasR:
                    left = max(MIN_OUTPUT, min(MAX_OUTPUT, left + biasL))
                    right = max(MIN_OUTPUT, min(MAX_OUTPUT, right + biasR))
            except Exception:
                pass
        telemetry["imu_correction_applied"] = corr_applied

        # Arms-up bench twitch: replace the mode's L/R with a short equal
        # reverse pulse. Injected HERE — after per-mode command + IMU, before
        # obstacle scaling, disarm, charger inhibit, pack-low, RPM-plausibility
        # (telemetry only), and the slew limiter. Reverse is never gated by
        # the forward obstacle layer (is_forward_motion requires net forward).
        # MANUAL only. A blocked rising edge is consumed on this tick.
        left, right = self._service_twitch_injection(
            mono_now, left, right, bt_override_bytes, stick=rc_stick_linear
        )

        # Obstacle avoidance throttle scaling — front camera only gates forward motion.
        # Reverse commands must not be blocked by front camera detections.
        # "Forward motion" must be true net forward (sum of byte offsets > 0), not just
        # "either track is >neutral" — otherwise a pure pivot (L<126, R>126) is treated as
        # forward motion and scaling toward neutral collapses the pivot asymmetrically into
        # a forward-biased curve (the "left-hand circles" bug).
        obstacle_scale = 1.0
        is_forward_motion = (left + right) > 2 * CENTER_OUTPUT_VALUE
        # This tick's commanded track bytes BEFORE the obstacle layer: in
        # MANUAL the operator's RC or phone command. The person-stop hold
        # releases a hold carried into MANUAL only after both stay neutral
        # (main.py; absent on early-return ticks = unknown = not neutral).
        telemetry["drive_cmd_left"] = int(left)
        telemetry["drive_cmd_right"] = int(right)
        # Netting mute ticks every tick so it drops on disarm / mode change
        # even when there is no depth reading.
        _nm_dist, _nm_share = self._netting_mute_inputs()
        netting = self._netting_mute.update(
            mono_now,
            self._safety_state.is_armed,
            self._mode == "MANUAL",
            _nm_dist,
            _nm_share,
            self._detection_present,
            beyond_band_m=self._obstacle_beyond_band_m,
        )
        telemetry["netting_mute"] = netting.as_dict()
        # What MANUAL slows on while muted: the far reading, or the range of
        # a watched object that just vanished from it (until the drop).
        _muted_dist = self._obstacle_beyond_band_m
        if _muted_dist is not None and netting.hold_distance_m is not None:
            _muted_dist = min(float(_muted_dist), float(netting.hold_distance_m))
        _muted_cap = None if netting.full_cover else self._netting_partial_cap
        _bb = self._obstacle_beyond_band_m
        # None = not measured this poll (the mute then uses the full
        # corridor); clear = nothing supported beyond the netting band.
        telemetry["netting_mute"]["beyond_band_m"] = (
            None if _bb is None or not math.isfinite(_bb) else round(float(_bb), 2)
        )
        telemetry["netting_mute"]["beyond_band_clear"] = bool(
            _bb is not None and math.isinf(_bb) and _bb > 0
        )
        if self._obstacle_avoidance is not None and self._obstacle_distance_m is not None:
            _det_floor = self._detections_floor_reason()
            self._note_detections_floor(_det_floor)
            telemetry["obstacle_detections_floor"] = _det_floor
            obstacle_scale = self._obstacle_avoidance.compute_throttle_scale(
                self._obstacle_distance_m,
                self._obstacle_age_s if self._obstacle_age_s is not None else 999.0,
                is_manual=(self._mode == "MANUAL"),
                corridor_muted=netting.active,
                detections_unseen=_det_floor is not None,
                muted_distance_m=_muted_dist,
                muted_scale_cap=_muted_cap,
            )
            # Blind-depth floor: the crawl is a cap on the forward bytes after
            # every other law (min), so nothing gets looser; MANUAL never
            # reaches it.
            _blind_crawl = self._apply_blind_depth_floor(mono_now, telemetry)
            if is_forward_motion:
                # Scale only the common-mode (forward) component; preserve the
                # differential (yaw) so pivots-during-forward don't distort.
                common = (left + right) / 2.0 - CENTER_OUTPUT_VALUE
                diff = (left - right) / 2.0
                common_scaled = common * obstacle_scale
                if _blind_crawl:
                    common_scaled = self._blind_depth_cap_common(common_scaled, telemetry)
                left = max(MIN_OUTPUT, min(MAX_OUTPUT, int(round(CENTER_OUTPUT_VALUE + common_scaled + diff))))
                right = max(MIN_OUTPUT, min(MAX_OUTPUT, int(round(CENTER_OUTPUT_VALUE + common_scaled - diff))))
            oa_status = self._obstacle_avoidance.get_status()
            telemetry.update(oa_status)
        if self._mode == BRIDGE_CROSS:
            # Heading hold may nudge one track. It must not become a pivot
            # on the deck, and a detour is not available on this leg.
            left, right = self._bridge_strip_pivot(int(left), int(right))
        telemetry["obstacle_throttle_scale"] = obstacle_scale
        telemetry["obstacle_distance_m"] = self._obstacle_distance_m
        telemetry["slew_mode"] = self._mode
        telemetry["slew_enabled"] = bool(getattr(getattr(config, "slew_limiter", None), "enabled", False))
        telemetry["slew_bypassed"] = False
        telemetry["slew_hard_stop_active"] = False
        telemetry["slew_in_left"] = int(left)
        telemetry["slew_in_right"] = int(right)
        telemetry["slew_out_left"] = int(left)
        telemetry["slew_out_right"] = int(right)
        telemetry["slew_delta_left"] = 0
        telemetry["slew_delta_right"] = 0

        # Mode is final for this tick: the driver's pack-low gate needs it
        # (limp home is MANUAL only; voltage release is MANUAL only). "Zero
        # commanded throttle", which the driver's releases wait for, is the
        # operator's MANUAL request BEFORE the obstacle layer (drive_cmd_*,
        # RC or phone): a stick held into the person stop is still throttle.
        # FOLLOW_ME / WAYPOINT_NAV never count as zero throttle, so nothing
        # releases in an autonomous mode (_leave_autonomy_if_pack_guarded
        # leaves them anyway).
        self._push_motor_drive_context(
            request_neutral=(
                self._mode == "MANUAL"
                and int(telemetry["drive_cmd_left"]) == CENTER_OUTPUT_VALUE
                and int(telemetry["drive_cmd_right"]) == CENTER_OUTPUT_VALUE
            )
        )
        pack_limit_b = self._pack_drive_limit_bytes()
        telemetry["vesc_pack_guard"] = self._vesc_pack_guard
        telemetry["vesc_pack_drive_limit_bytes"] = pack_limit_b
        telemetry["vesc_pack_restricted"] = bool(
            isinstance(self._vesc_pack_guard, dict) and self._vesc_pack_guard.get("restricted")
        )

        # Read once, then consumed, whichever branch below runs.
        detour_pin = bool(self._detour_stop or self._detour_exit_pin)
        self._detour_exit_pin = False
        telemetry["detour_pin"] = detour_pin
        telemetry["detour_stranded"] = self._detour_stranded

        # If disarmed, force neutral outputs
        if not self._safety_state.is_armed:
            left = right = CENTER_OUTPUT_VALUE
            self._motor.stop()
            self._reset_slew_state(mono_now)
            telemetry["slew_out_left"] = left
            telemetry["slew_out_right"] = right
            telemetry["slew_delta_left"] = left - telemetry["slew_in_left"]
            telemetry["slew_delta_right"] = right - telemetry["slew_in_right"]
        elif self._charger_inhibit:
            # Charger connected (debounced — see bms.is_charging()): refuse all
            # drive commands regardless of RC input. telemetry["charger_inhibit"]
            # is already True here (set unconditionally above from self._charger_inhibit).
            left = right = CENTER_OUTPUT_VALUE
            self._motor.stop()
            # Release ramps from neutral (no snap to a held stick).
            self._hold_slew_at_neutral(mono_now)
            telemetry["slew_out_left"] = left
            telemetry["slew_out_right"] = right
            telemetry["slew_delta_left"] = left - telemetry["slew_in_left"]
            telemetry["slew_delta_right"] = right - telemetry["slew_in_right"]
        else:
            # The VESC pack guard (latch, restricted state, post-latch session,
            # limp) is applied AFTER the normal slew below, by
            # _apply_pack_limit(): a ramp to the limit at the pack_low_ramp_s
            # rate from this tick's previous output, so a trip never steps to
            # neutral. It replaces the old _motor.stop() + slew reset (a step).
            # The slew state follows the limited output and stays "motion
            # seen", so a release ramps from there at the mode rates (never a
            # snap_first_command step to a held stick; commit 7057ca0). The
            # driver's set_tracks() enforces the same limit as the last gate.
            camera_hold = self.camera_start_hold.active(mono_now)
            telemetry["camera_start_hold"] = camera_hold
            if camera_hold or self._route_force_hold or detour_pin:
                # Supervisor asked for v=0/yaw=0 without a hop to MANUAL, or
                # the detour planner said STOP_BLOCKED, or a detour ended off
                # its line (also on the tick a standalone run drops to
                # MANUAL), or the camera is about to freeze this loop
                # (CameraStartHold, every mode). Pin the slew so the stop is
                # this tick, not a decel ramp. The release ramps. The camera
                # hold stays on for one neutral tick after the freeze
                # (note_sent below), so the slew is pinned after it, not
                # before it (stand test 2026-12-17).
                left = right = CENTER_OUTPUT_VALUE
                self._hold_slew_at_neutral(mono_now)
            left_in = int(left)
            right_in = int(right)
            pack_prev = (self._slew_last_left, self._slew_last_right, self._slew_last_update)
            slewc = getattr(config, "slew_limiter", None)
            mode_for_slew = self._mode
            slewc_enabled = bool(getattr(slewc, "enabled", False))
            hard_stop_threshold = float(getattr(slewc, "hard_stop_scale_threshold", 0.0))
            emergency_stop = bool(self._safety_state.emergency_active) or any(
                e is SafetyEvent.EMERGENCY_TRIGGERED for e in events
            )
            hard_stop_active = emergency_stop or (
                is_forward_motion and obstacle_scale <= hard_stop_threshold
            )
            slew_bypassed = False

            if slewc_enabled:
                bypass_on_hard_stop = bool(getattr(slewc, "bypass_on_hard_stop", True))
                # Web BT override: neutral release should be immediate so a
                # brief turn command does not keep turning from slew inertia.
                bt_neutral = (
                    bt_override_bytes is not None
                    and left_in == CENTER_OUTPUT_VALUE
                    and right_in == CENTER_OUTPUT_VALUE
                )
                if bt_neutral:
                    slew_bypassed = True
                    left = left_in
                    right = right_in
                    self._slew_initialized = True
                    self._slew_seen_non_neutral = (
                        left != CENTER_OUTPUT_VALUE or right != CENTER_OUTPUT_VALUE
                    )
                    self._slew_last_update = mono_now
                    self._slew_last_left = left
                    self._slew_last_right = right
                elif hard_stop_active and bypass_on_hard_stop:
                    # Hard stop (scale 0 on a forward command, e-stop): the
                    # forward part stops at once, the turn part ramps at the
                    # mode's rates (_hard_stop_tracks; Kevin, 2026-11-25).
                    # snap_first_command does not apply here: the turn
                    # ramps on the first command after a re-arm too.
                    # slew_bypassed: the target reached the motors in full
                    # this tick (nothing ramped). The ramp step honours at
                    # most HARD_STOP_SLEW_MAX_DT_S, so a late tick cannot
                    # put the full pivot on at once. On the e-stop no
                    # forward passes at all (allow_forward False; update_
                    # safety disarms on the e-stop, so this is the safe side
                    # of a state the armed branch does not see in service).
                    accel_bps, decel_bps = self._slew_rates_for_mode(mode_for_slew)
                    dt_s = min(
                        max(0.0, mono_now - self._slew_last_update),
                        HARD_STOP_SLEW_MAX_DT_S,
                    )
                    left, right = self._hard_stop_tracks(
                        self._slew_last_left,
                        self._slew_last_right,
                        left_in,
                        right_in,
                        max(0.0, accel_bps * dt_s),
                        max(0.0, decel_bps * dt_s),
                        allow_forward=not emergency_stop,
                    )
                    slew_bypassed = (left == left_in and right == right_in)
                    self._slew_initialized = True
                    # The stop itself is immediate. Its release must ramp
                    # from here, not snap: a False flag would let
                    # snap_first_command pass the held stick in one tick.
                    self._slew_seen_non_neutral = True
                    self._slew_last_update = mono_now
                    self._slew_last_left = left
                    self._slew_last_right = right
                else:
                    accel_bps, decel_bps = self._slew_rates_for_mode(mode_for_slew)
                    if hard_stop_active and not bypass_on_hard_stop:
                        decel_bps = float(getattr(slewc, "emergency_decel_bps", decel_bps))

                    dt_s = max(0.0, mono_now - self._slew_last_update)
                    snap_first = bool(getattr(slewc, "snap_first_command", True))
                    if mode_for_slew == "FOLLOW_ME":
                        snap_first = bool(getattr(slewc, "snap_first_follow_me", snap_first))
                    wants_motion = (
                        left_in != CENTER_OUTPUT_VALUE or right_in != CENTER_OUTPUT_VALUE
                    )
                    if snap_first and (not self._slew_seen_non_neutral) and wants_motion:
                        left = left_in
                        right = right_in
                    else:
                        max_accel_delta = max(0.0, accel_bps * dt_s)
                        max_decel_delta = max(0.0, decel_bps * dt_s)
                        left = self._slew_toward_target(
                            self._slew_last_left, left_in, max_accel_delta, max_decel_delta
                        )
                        right = self._slew_toward_target(
                            self._slew_last_right, right_in, max_accel_delta, max_decel_delta
                        )
                        if dt_s > SLEW_ACCEL_MAX_DT_S:
                            # Late tick: the part away from neutral honours
                            # at most SLEW_ACCEL_MAX_DT_S; the part toward
                            # neutral keeps the full time step.
                            away_cap = max(0.0, accel_bps * SLEW_ACCEL_MAX_DT_S)
                            left = self._bound_away_from_neutral(
                                self._slew_last_left, left, away_cap
                            )
                            right = self._bound_away_from_neutral(
                                self._slew_last_right, right, away_cap
                            )
                    self._slew_initialized = True
                    if left != CENTER_OUTPUT_VALUE or right != CENTER_OUTPUT_VALUE:
                        self._slew_seen_non_neutral = True
                    self._slew_last_update = mono_now
                    self._slew_last_left = left
                    self._slew_last_right = right
            else:
                left = left_in
                right = right_in
                self._slew_initialized = True
                self._slew_seen_non_neutral = (
                    left != CENTER_OUTPUT_VALUE or right != CENTER_OUTPUT_VALUE
                )
                self._slew_last_update = mono_now
                self._slew_last_left = left
                self._slew_last_right = right

            if pack_limit_b is not None:
                left, right = self._apply_pack_limit(left, right, pack_limit_b, pack_prev, mono_now)
            if self._mode == BRIDGE_CROSS:
                # After the limiter. A ramp from an opposite-track slew can
                # still be a pivot even when the target was stripped. The
                # bytes stored for the next tick are the ones the motors get.
                left, right = self._bridge_strip_pivot(int(left), int(right))
                self._slew_last_left = int(left)
                self._slew_last_right = int(right)
            if left > MAX_OUTPUT:
                left = MAX_OUTPUT
            if right > MAX_OUTPUT:
                right = MAX_OUTPUT
            self._motor.set_tracks(left, right)
            telemetry["slew_bypassed"] = slew_bypassed
            telemetry["slew_hard_stop_active"] = hard_stop_active
            telemetry["slew_out_left"] = left
            telemetry["slew_out_right"] = right
            telemetry["slew_delta_left"] = left - left_in
            telemetry["slew_delta_right"] = right - right_in

        self.camera_start_hold.note_sent(
            mono_now, left == CENTER_OUTPUT_VALUE and right == CENTER_OUTPUT_VALUE,
            self._actual_speed_mps,
        )
        # Reflect arm relay state
        self._relay.set_armed(self._safety_state.is_armed)

        cmd = DriveCommand(
            left_byte=left,
            right_byte=right,
            is_armed=self._safety_state.is_armed,
            emergency_active=self._safety_state.emergency_active,
        )
        telemetry["motor_left_byte"] = left
        telemetry["motor_right_byte"] = right
        # Common-mode byte that actually reached the motors this tick (after
        # obstacle scaling and the slew limiter). Next FOLLOW_ME tick's
        # velocity PID targets this so it cannot wind up against a limit.
        if self._mode == "FOLLOW_ME":
            self._last_follow_me_emitted_forward_byte = (
                (left + right) / 2.0 - CENTER_OUTPUT_VALUE
            )
        else:
            self._last_follow_me_emitted_forward_byte = None
        telemetry["straight_intent"] = is_moving_straight
        telemetry["rc_equal_tol_us"] = tol
        telemetry["rc_equal_rel_pct"] = rel_pct
        telemetry["straight_latched"] = self._straight_latched
        telemetry["vesc_left_rpm"] = self._actual_left_rpm
        telemetry["vesc_right_rpm"] = self._actual_right_rpm
        telemetry["vesc_actual_speed_mps"] = self._actual_speed_mps
        telemetry["vesc_rpm_plausible"] = self._vesc_rpm_plausible
        telemetry["vesc_rpm_gate_trips"] = (
            self._rpm_gate.trip_count if self._rpm_gate is not None else 0
        )
        telemetry["vesc_left_duty"] = self._actual_left_duty
        telemetry["vesc_right_duty"] = self._actual_right_duty
        # Bus input voltage / input current / motor current per VESC; None when
        # missing or stale. Run-log vesc block: l_bus_v, l_bus_a, l_motor_a.
        telemetry["vesc_left_bus_v"] = self._actual_left_bus_v
        telemetry["vesc_right_bus_v"] = self._actual_right_bus_v
        telemetry["vesc_left_bus_a"] = self._actual_left_bus_a
        telemetry["vesc_right_bus_a"] = self._actual_right_bus_a
        telemetry["vesc_left_motor_a"] = self._actual_left_current_a
        telemetry["vesc_right_motor_a"] = self._actual_right_current_a
        telemetry["vesc_rx_frame_count"] = self._vesc_rx_frame_count
        telemetry["vesc_rx_parse_error_count"] = self._vesc_rx_parse_error_count
        telemetry["vesc_rx_recv_error_count"] = self._vesc_rx_recv_error_count
        telemetry["vesc_rx_reopen_count"] = self._vesc_rx_reopen_count
        telemetry["vesc_rx_last_frame_age_s"] = self._vesc_rx_last_frame_age_s
        telemetry["vesc_pack_low_latched"] = self._vesc_pack_low_latched
        telemetry["vesc_left_status_age_s"] = self._vesc_left_status_age_s
        telemetry["vesc_right_status_age_s"] = self._vesc_right_status_age_s
        telemetry["vesc_rx_thread_alive"] = self._vesc_rx_thread_alive
        # MOSFET (FET) + motor winding temps from CAN STATUS_4 (°C); None when
        # VESC telemetry is missing or stale so the debug board can gap-fill.
        telemetry["vesc_left_temp_c"] = self._actual_left_temp_c
        telemetry["vesc_right_temp_c"] = self._actual_right_temp_c
        telemetry["vesc_left_motor_temp_c"] = self._actual_left_motor_temp_c
        telemetry["vesc_right_motor_temp_c"] = self._actual_right_motor_temp_c
        # Age of the current GPS fix, for troubleshooting a stale reading that
        # is still non-None (e.g. the reader stopped updating but the last
        # good reading is still sitting in self._gps_reading).
        telemetry["gps_age_s"] = (
            round(time.monotonic() - self._gps_reading.timestamp, 2)
            if self._gps_reading is not None else None
        )
        raw_heading_telem: Optional[float] = None
        if self._imu_compensator is not None:
            try:
                raw_heading_telem = float(self._imu_compensator.get_heading_deg())
            except Exception:
                raw_heading_telem = None
        heading_align = self._heading_align_telemetry(raw_heading_telem)
        telemetry["heading_align"] = heading_align
        telemetry["heading_offset_deg"] = heading_align["offset_deg"]
        telemetry["heading_offset_locked"] = heading_align["locked"]
        telemetry["heading_offset_frozen"] = heading_align["frozen"]
        telemetry["heading_offset_refining"] = heading_align["refining"]
        telemetry["corrected_heading_deg"] = heading_align["corrected_heading_deg"]
        self._note_twitch_still(mono_now, left, right)
        telemetry["arms_up"] = self._arms_up_telemetry(mono_now)
        self._update_armed_idle(mono_now, rc, bt_override_bytes, left, right)
        self._stamp_auto_disarm_telemetry(telemetry, mono_now)
        self._end_vision_tick()
        self._track_follow_me_exit()
        # AFTER motor bytes are decided and sent. Shadow-only: never writes
        # tracks, never disarms, never raises e-stop.
        self._tick_torque_guard(mono_now, left, right, telemetry, cmd.is_armed)
        return cmd, events, telemetry

    def _bytes_to_steering_input(self, left_byte: int, right_byte: int) -> float:
        """Convert left/right byte values to normalized steering input (-1.0 to 1.0)."""
        left_diff = left_byte - CENTER_OUTPUT_VALUE
        right_diff = right_byte - CENTER_OUTPUT_VALUE
        steering = (right_diff - left_diff) / 2.0 / CENTER_OUTPUT_VALUE
        return max(-1.0, min(1.0, steering))

    def _apply_imu_compensation(self, steering_input: float, now_s: float) -> Optional[float]:
        """Apply IMU steering compensation if available and timing allows."""
        if (self._imu_compensator is None or
            not config.imu_steering.enabled or
            now_s - self._last_imu_update < self._imu_update_interval):
            return None

        try:
            dt = now_s - self._last_imu_update
            # MANUAL only: the hold target is not captured while the robot
            # still rotates. WAYPOINT_NAV sets its own target every tick
            # and keeps the full PID.
            correction = self._imu_compensator.update(
                steering_input,
                dt,
                defer_capture_while_rotating=(self._mode == "MANUAL"),
            )
            self._last_imu_update = now_s
            
            if config.imu_steering.log_steering_corrections and correction is not None:
                print(f"IMU correction: {correction:.2f} (steering: {steering_input:.2f})")
            
            return correction
            
        except Exception as e:
            if config.imu_steering.fallback_on_error:
                print(f"IMU compensation failed, falling back to RC control: {e}")
            return None

    def _apply_steering_correction(self, base_byte: int, correction: float) -> int:
        """Apply steering correction to a motor byte value."""
        corrected = base_byte + int(round(correction))
        return max(MIN_OUTPUT, min(MAX_OUTPUT, corrected))


    def get_last_rc_us(self) -> Optional[tuple]:
        """Last raw RC pulses (ch1..ch5, us) or None. Read-only."""
        return self._last_rc_us

    def get_vesc_telemetry(self) -> dict:
        """Return current VESC telemetry values for external consumers (e.g. debug CLI)."""
        return {
            "left_rpm": self._actual_left_rpm,
            "right_rpm": self._actual_right_rpm,
            "actual_speed_mps": self._actual_speed_mps,
            "left_current_a": self._actual_left_current_a,
            "right_current_a": self._actual_right_current_a,
        }

    def get_torque_guard_status(self) -> dict:
        """Read-only shadow-detector snapshot for ``GET /api/torque_guard``."""
        if self._torque_guard is None:
            return {"enabled": False, "available": False, "log_only": True}
        return self._torque_guard.get_status()

    def _tick_torque_guard(
        self,
        now: float,
        left: int,
        right: int,
        telemetry: dict,
        armed: bool,
    ) -> None:
        """Feed TorqueGuard AFTER motors are commanded. Log only; never cut.

        An active motor-cut later needs field shadow validation, an independent
        safety review, and Kevin's approval. This helper has no path that
        writes ``set_tracks``, disarms, or raises e-stop.
        """
        tg = self._torque_guard
        if tg is None:
            return
        pitch = None
        if self._imu_compensator is not None:
            try:
                status = self._imu_compensator.get_status()
                p = getattr(status, "pitch_deg", None)
                if isinstance(p, (int, float)) and math.isfinite(float(p)):
                    pitch = float(p)
            except Exception:
                pitch = None
        try:
            event = tg.update(
                now,
                int(left),
                int(right),
                self._tg_raw_telem,
                pitch,
                bool(armed),
                str(telemetry.get("mode", self._mode)),
                bool(self._vesc_rpm_plausible),
                sample_ts=self._tg_raw_sample_ts,
            )
        except Exception:
            last = self._tg_exc_last_log
            if last is None or (now - last) >= 10.0:
                _logger.exception("TorqueGuard.update failed; ignoring (shadow-only)")
                self._tg_exc_last_log = now
            telemetry["torque_guard"] = {
                "enabled": False, "available": False, "log_only": True,
            }
            return
        if event is not None:
            _logger.warning(
                "TORQUE_GUARD [shadow] %s wheel=%s I=%sA rpm=%s "
                "cmd=L%d/R%d — log only, motors unchanged",
                event.get("type"),
                event.get("wheel"),
                event.get("motor_a"),
                event.get("rpm"),
                int(left),
                int(right),
            )
        try:
            telemetry["torque_guard"] = tg.get_tick_telem()
        except Exception:
            telemetry["torque_guard"] = {"log_only": True, "available": True}

    def get_imu_status(self) -> Optional[dict]:
        """Get IMU status information for monitoring."""
        if self._imu_compensator is None:
            return None
        
        try:
            status = self._imu_compensator.get_status()
            status_dict = {
                'heading_deg': status.heading_deg,
                'target_heading_deg': status.target_heading_deg,
                'yaw_rate_dps': status.yaw_rate_dps,
                'roll_deg': status.roll_deg,
                'pitch_deg': status.pitch_deg,
                'integral_error': status.integral_error,
                'pid_error_deg': status.pid_error_deg,
                'pid_p': status.pid_p,
                'pid_i': status.pid_i,
                'pid_d': status.pid_d,
                'pid_correction': status.pid_correction,
                'is_available': status.is_available,
                'is_calibrated': status.is_calibrated,
                'error_count': status.error_count,
                'saturated': status.saturated,
                # The reader's heading is frozen on old samples; the hold
                # applies no correction (ImuSteeringCompensator.update).
                'heading_stale': status.heading_stale,
            }
            # OakImuReader (and future readers) may expose get_health() with
            # sample-identity / axis / scale diagnostics for field chalk tests.
            reader = getattr(self._imu_compensator, "imu_reader", None)
            health_fn = getattr(reader, "get_health", None) if reader is not None else None
            if callable(health_fn):
                try:
                    health = health_fn()
                    if isinstance(health, dict):
                        status_dict["oak_imu"] = health
                except Exception:
                    pass
            return status_dict
        except Exception:
            return None


