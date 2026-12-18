import time
import sys
import os
import json
import signal
import subprocess
from datetime import datetime, timedelta
from pathlib import Path
import fcntl
import argparse


def _sigterm_handler(signum, frame):
    raise KeyboardInterrupt

signal.signal(signal.SIGTERM, _sigterm_handler)

# Set when the control loop ends itself for a systemd restart (OAK vision
# worker hung inside depthai). Module-level so __main__ still reaches
# os._exit when a SIGTERM lands in the cleanup and run() raises.
_self_restart_exit_code = 0

try:
    from pi_app.hardware.vesc import VescCanDriver
    from pi_app.hardware.arduino_modelx import ArduinoModelXDriver
    from pi_app.hardware.arduino_rc import ArduinoRCReader
    from pi_app.hardware.imu_reader import ImuReader
    from pi_app.hardware.oak_depth import OakDepthReader
    from pi_app.hardware.pose_worker import PoseWorker
    from pi_app.hardware.oak_recorder import OakRecorder, RecordingTelemetry
    from pi_app.hardware.rtk_gps import RtkGpsReader
    from pi_app.hardware.bms import BmsService
    from pi_app.hardware.kasa_plug import KasaLegacyPlug
    from pi_app.control.charge_manager import ChargeManager, vesc_heatsink_temp
    from pi_app.web.oak_viewer import OakWebViewer
    from pi_app.control.controller import Controller, RCInputs, RC_STALE_TIMEOUT_S
    from pi_app.control.safety import SafetyEvent
    from pi_app.control.imu_steering import ImuSteeringCompensator
    from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController
    from pi_app.control.blind_depth_floor import CorridorQuality, FAIL_CLOSED_QUALITY
    from pi_app.control.follow_me import FollowMeController
    from pi_app.control.gesture_control import GestureStateMachine
    from pi_app.control.waypoint_nav import (
        WaypointNavController, WaypointNavConfig as WpNavCfg, load_waypoints,
    )
    from pi_app.control.gps_heading_align import GpsHeadingAligner
    from pi_app.control.rpm_plausibility import wheels_stopped
    from pi_app.control.mapping import CENTER_OUTPUT_VALUE
    from pi_app.app.log_gating import (
        should_log_tick, cleanup_old_logs as _cleanup_old_logs,
        should_print_console_line, _session_header, build_log_obj,
        build_slow_obj, should_write_slow_line, animal_log_entries,
    )
    from pi_app.app.vision_hang import VisionHangMonitor, RestartBudget, NoSignalRun, restart_permitted
    from pi_app.app.imu_stall import ImuStallMonitor, imu_status_text
    from pi_app.app.phone_override import fresh_override_bytes
    from pi_app.app.oak_startup import start_oak_reader
    from pi_app.app.host_health import HostHealthSampler
    from pi_app.control.netting_mute import near_share, detection_drops_mute
    from pi_app.control.person_stop_hold import NeutralTimer, rc_link_live
    from config import config
except ModuleNotFoundError:
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from pi_app.hardware.vesc import VescCanDriver  # type: ignore
    from pi_app.hardware.arduino_modelx import ArduinoModelXDriver  # type: ignore
    from pi_app.hardware.arduino_rc import ArduinoRCReader  # type: ignore
    from pi_app.hardware.imu_reader import ImuReader  # type: ignore
    from pi_app.hardware.oak_depth import OakDepthReader  # type: ignore
    from pi_app.hardware.pose_worker import PoseWorker  # type: ignore
    from pi_app.hardware.oak_recorder import OakRecorder, RecordingTelemetry  # type: ignore
    from pi_app.hardware.rtk_gps import RtkGpsReader  # type: ignore
    from pi_app.hardware.bms import BmsService  # type: ignore
    from pi_app.hardware.kasa_plug import KasaLegacyPlug  # type: ignore
    from pi_app.control.charge_manager import ChargeManager, vesc_heatsink_temp  # type: ignore
    from pi_app.web.oak_viewer import OakWebViewer  # type: ignore
    from pi_app.control.controller import Controller, RCInputs, RC_STALE_TIMEOUT_S  # type: ignore
    from pi_app.control.safety import SafetyEvent  # type: ignore
    from pi_app.control.imu_steering import ImuSteeringCompensator  # type: ignore
    from pi_app.control.obstacle_avoidance import ObstacleAvoidanceController  # type: ignore
    from pi_app.control.blind_depth_floor import CorridorQuality, FAIL_CLOSED_QUALITY  # type: ignore
    from pi_app.control.follow_me import FollowMeController  # type: ignore
    from pi_app.control.gesture_control import GestureStateMachine  # type: ignore
    from pi_app.control.waypoint_nav import (  # type: ignore
        WaypointNavController, WaypointNavConfig as WpNavCfg, load_waypoints,
    )
    from pi_app.control.gps_heading_align import GpsHeadingAligner  # type: ignore
    from pi_app.control.rpm_plausibility import wheels_stopped  # type: ignore
    from pi_app.control.mapping import CENTER_OUTPUT_VALUE  # type: ignore
    from pi_app.app.log_gating import (  # type: ignore
        should_log_tick, cleanup_old_logs as _cleanup_old_logs,
        should_print_console_line, _session_header, build_log_obj,
        build_slow_obj, should_write_slow_line, animal_log_entries,
    )
    from pi_app.app.vision_hang import VisionHangMonitor, RestartBudget, NoSignalRun, restart_permitted  # type: ignore
    from pi_app.app.imu_stall import ImuStallMonitor, imu_status_text  # type: ignore
    from pi_app.app.phone_override import fresh_override_bytes  # type: ignore
    from pi_app.app.oak_startup import start_oak_reader  # type: ignore
    from pi_app.app.host_health import HostHealthSampler  # type: ignore
    from pi_app.control.netting_mute import near_share, detection_drops_mute  # type: ignore
    from pi_app.control.person_stop_hold import NeutralTimer, rc_link_live  # type: ignore
    from config import config  # type: ignore


_PID_CSV_COLS = (
    "t_ms,heading_deg,target_deg,error_deg,yaw_rate_dps,"
    "roll_deg,pitch_deg,p_term,i_term,d_term,"
    "correction_raw,correction_applied,integral_accum,"
    "steering_input,correction_blend,motor_l,motor_r,"
    "ch1_us,ch2_us,armed,straight_intent,loop_dt_ms,"
    "mode,fm_tracking,fm_target_z_m,fm_target_x_m,"
    "fm_dist_err_m,fm_speed_offset,fm_steer_offset,"
    "fm_num_det,fm_confidence,obstacle_dist_m,obstacle_scale"
)


def _open_log_file(logs_dir: Path, prefix: str):
    """Open a new structured JSON log file and update the latest.log symlink.
    Returns (file_handle, path) or (None, None) on failure."""
    dt = datetime.now()
    path = logs_dir / f"{prefix}_{dt.strftime('%Y%m%d_%H%M%S')}.log"
    fh = None
    try:
        fh = open(path, "a", encoding="utf-8", buffering=1)
        try:
            latest_link = logs_dir / "latest.log"
            if latest_link.exists() or latest_link.is_symlink():
                latest_link.unlink(missing_ok=True)
            os.symlink(path.name, latest_link)
        except Exception:
            pass
    except Exception:
        fh = None
        path = None
    return fh, path


def _open_pid_csv(logs_dir: Path):
    """Open a new PID CSV file and update the pid_latest.csv symlink.
    Returns (file_handle, path) or (None, None) on failure."""
    dt = datetime.now()
    path = logs_dir / f"pid_{dt.strftime('%Y%m%d_%H%M%S')}.csv"
    fh = None
    try:
        fh = open(path, "w", encoding="utf-8", buffering=1)
        fh.write(_PID_CSV_COLS + "\n")
        try:
            pid_latest = logs_dir / "pid_latest.csv"
            if pid_latest.exists() or pid_latest.is_symlink():
                pid_latest.unlink(missing_ok=True)
            os.symlink(path.name, pid_latest)
        except Exception:
            pass
    except Exception:
        fh = None
        path = None
    return fh, path


def run() -> int:
    """Run the control loop. Returns 0 on a normal stop, or a non-zero exit
    code when the loop ends itself for a systemd restart (OAK vision worker
    hung inside depthai; see pi_app/app/vision_hang.py)."""
    global _self_restart_exit_code
    restart_exit_code = 0
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument(
        "--pid-debug",
        action="store_true",
        help="Print PID controller debug values",
    )
    parser.add_argument(
        "--pid-csv",
        action="store_true",
        help="Write high-rate PID CSV (heavy disk I/O)",
    )
    parser.add_argument(
        "--disable-recording",
        action="store_true",
        help="Disable OAK recording pipeline for profiling/debug",
    )
    parser.add_argument(
        "--vesc-telemetry-debug",
        action="store_true",
        help="Print VESC RPM vs commanded speed every second",
    )
    args, _ = parser.parse_known_args()
    pid_debug = args.pid_debug or config.imu_steering.log_steering_corrections
    pid_csv_enabled = bool(args.pid_csv)
    disable_recording = bool(args.disable_recording)
    vesc_telem_debug = bool(args.vesc_telemetry_debug)

    rc_reader = ArduinoRCReader()
    port = rc_reader.start()
    print(f"Arduino RC detected on {port}")

    # IMU compensator will be initialized after OAK-D (oak_d source needs it running)
    imu_compensator = None

    # Initialize OAK-D Lite depth camera, derived controllers, and recorder
    oak_reader = None
    oak_recorder = None
    obstacle_ctrl = None
    follow_me_ctrl = None
    gesture_ctrl = None
    pose_worker = None
    oak_present_at_boot = False
    if config.obstacle_avoidance.enabled or config.follow_me.enabled:
        try:
            rec_cfg = (
                config.oak_recording
                if (config.oak_recording.enabled and not disable_recording)
                else None
            )
            gesture_cfg = config.gesture if config.gesture.enabled else None
            # Built and started with or without the camera (audit 2026-11-25,
            # section 2 item 4; Kevin 2026-11-25). Absent at boot, the reader
            # waits for it: depth, detections and IMU stay stale, so MANUAL
            # gets the stale-depth floor and FOLLOW_ME / WAYPOINT_NAV are
            # refused, as for a camera that dies mid-run. Everything below
            # comes up when the camera connects (pi_app/app/oak_startup.py).
            oak_reader, oak_present_at_boot = start_oak_reader(
                lambda: OakDepthReader(
                    config.obstacle_avoidance, config.follow_me,
                    recording_config=rec_cfg,
                    gesture_config=gesture_cfg,
                    imu_poll_hz=float(getattr(config.imu_steering, "oak_imu_poll_hz", 60.0)),
                    imu_packet_mode=str(getattr(config.imu_steering, "oak_imu_packet_mode", "latest")),
                    imu_max_packets_per_poll=int(getattr(config.imu_steering, "oak_imu_max_packets_per_poll", 4)),
                    detection_config=getattr(config, "oak_detection", None),
                ),
                OakDepthReader.detect,
            )
            if config.obstacle_avoidance.enabled:
                obstacle_ctrl = ObstacleAvoidanceController(config.obstacle_avoidance)
                print("  Obstacle avoidance enabled")
            if config.follow_me.enabled:
                follow_me_ctrl = FollowMeController(config.follow_me)
                print("  Follow Me mode available (Ch4 switch to activate)")
            if gesture_cfg is not None:
                gesture_ctrl = GestureStateMachine(
                    activation_sequence=gesture_cfg.activation_sequence,
                    stop_gesture=gesture_cfg.stop_gesture,
                    hold_frames=gesture_cfg.hold_frames,
                    sequence_timeout_s=gesture_cfg.sequence_timeout_s,
                    cooldown_s=gesture_cfg.cooldown_s,
                )
                print("  Hand-gesture Follow Me activation enabled (3-4-3 / palm stop)")
            if rec_cfg is not None:
                try:
                    oak_recorder = OakRecorder(
                        config.oak_recording,
                        roi_vertical_offset_pct=getattr(config.obstacle_avoidance, "roi_vertical_offset_pct", 0.0),
                        obstacle_config=config.obstacle_avoidance,
                        video_fps=config.oak_detection.camera_fps,
                    )
                    # Absent at boot: no 15 s wait for the device; the recorder
                    # takes its queues once the session opens.
                    oak_recorder.start(oak_reader, wait_for_queues=oak_present_at_boot)
                    print("  Activity-triggered recording enabled")
                except Exception as e:
                    print(f"  Recording init failed: {e} — continuing without recording")
                    oak_recorder = None
        except Exception as e:
            print(f"OAK-D Lite initialization failed: {e}")
            print("  Continuing without depth camera")

    if (
        oak_reader is not None
        and bool(getattr(getattr(config, "arms_up", None), "enabled", False))
    ):
        try:
            pose_worker = PoseWorker(oak_reader, config.arms_up)
            pose_worker.start()
            print("  Arms-up pose worker started (bench twitch)")
        except Exception as e:
            print(f"  Arms-up pose worker init failed: {e}")
            pose_worker = None

    # Initialize IMU and steering compensator (after OAK-D so oak_d fallback is available).
    # Priority: external I2C IMU (best quality) > OAK-D onboard IMU > none.
    imu = None
    imu_source_cfg = getattr(config, "imu_source", "auto")
    if config.imu_steering.enabled and imu_source_cfg != "none":
        imu = None
        imu_source_used = None

        # Try external I2C IMU first (unless config explicitly says oak_d only)
        if imu_source_cfg in ("auto", "external"):
            try:
                print("Probing external I2C IMU...")
                imu = ImuReader(
                    calibration_path=config.imu_calibration_path,
                    mag_axis_map=getattr(config, "imu_mag_axis_map", None),
                    heading_cw_positive=getattr(config, "imu_heading_cw_positive", True),
                    use_magnetometer=config.imu_use_magnetometer,
                )
                imu_source_used = "external"
                print("  External I2C IMU detected")
            except Exception:
                if imu_source_cfg == "external":
                    print("  External IMU not found")
                else:
                    print("  External IMU not found, will try OAK-D IMU")

        # Fall back to OAK-D onboard IMU if external is not available
        if imu is None and imu_source_cfg in ("auto", "oak_d") and oak_reader is not None:
            try:
                from pi_app.hardware.oak_imu import OakImuReader
                print("Initializing OAK-D onboard IMU...")
                time.sleep(0.5)  # let the pipeline push a few IMU frames
                imu = OakImuReader(
                    oak_reader,
                    nmni_enabled=bool(getattr(config.imu_steering, "oak_nmni_enabled", False)),
                    nmni_threshold_dps=float(getattr(config.imu_steering, "oak_nmni_threshold_dps", 0.3)),
                    yaw_rate_source=str(getattr(config.imu_steering, "oak_yaw_rate_source", "gyro_y")),
                    yaw_rate_scale=float(getattr(config.imu_steering, "oak_yaw_rate_scale", 1.0)),
                    use_gravity_projected_yaw_rate=bool(
                        getattr(config.imu_steering, "oak_use_gravity_projected_yaw_rate", False)
                    ),
                    # Stationary gyro-bias tracking / ZUPT. OakImuReader is the
                    # single owner: it pushes these into the producer through
                    # OakDepthReader.configure_stationary_tracking, the same way
                    # it pushes bias and NMNI.
                    stationary_bias_tracking_enabled=bool(
                        getattr(config.imu_steering, "oak_stationary_bias_tracking_enabled", True)
                    ),
                    zupt_enabled=bool(getattr(config.imu_steering, "oak_zupt_enabled", True)),
                    stationary_window_s=float(
                        getattr(config.imu_steering, "oak_stationary_window_s", 1.0)
                    ),
                    stationary_gyro_std_dps=float(
                        getattr(config.imu_steering, "oak_stationary_gyro_std_dps", 0.3)
                    ),
                    stationary_accel_std_g=float(
                        getattr(config.imu_steering, "oak_stationary_accel_std_g", 0.03)
                    ),
                    stationary_max_rate_dps=float(
                        getattr(config.imu_steering, "oak_stationary_max_rate_dps", 5.0)
                    ),
                    stationary_bias_tau_s=float(
                        getattr(config.imu_steering, "oak_stationary_bias_tau_s", 15.0)
                    ),
                    yaw_axis_sign_auto=bool(
                        getattr(config.imu_steering, "oak_yaw_axis_sign_auto", True)
                    ),
                )
                imu_source_used = "oak_d"
            except Exception as e:
                print(f"  OAK-D IMU initialization failed: {e}")

        if imu is not None:
            try:
                imu_compensator = ImuSteeringCompensator(config.imu_steering, imu)
                # Only claim the source when the IMU actually came up. The
                # compensator swallows init failures, so this line used to print
                # "enabled (source: oak_d)" over a dead IMU.
                if imu_compensator.get_status().is_available and (
                    imu_source_used == "oak_d" and not oak_present_at_boot
                ):
                    # The 3 s gyro calibration above saw no samples: the
                    # reader measures the bias from live samples once the
                    # robot is still, and reports the heading stale until then.
                    print(
                        "  IMU steering: OAK-D IMU waiting for the camera, heading "
                        "stale until it connects and a still-robot gyro calibration ends"
                    )
                elif imu_compensator.get_status().is_available:
                    print(f"  IMU steering compensation enabled (source: {imu_source_used})")
                else:
                    print(
                        "  IMU steering: init FAILED "
                        f"({imu_compensator.init_error or 'unknown error'})"
                    )
            except Exception as e:
                print(f"  IMU steering init failed: {e}")
                if not config.imu_steering.fallback_on_error:
                    raise
                print("   Falling back to RC-only control")
        else:
            print("  No IMU available — steering compensation disabled")

    # Initialize RTK GPS and waypoint navigation
    gps_reader = None
    waypoint_nav_ctrl = None
    if config.gps.enabled:
        try:
            # The reader retries detection itself every 30 s, so a receiver
            # that is absent now (I2C bus 1 locked at boot, receiver still
            # starting) is picked up later and its readings reach
            # controller.set_gps_reading() with no restart. The waypoint
            # controller is therefore built either way; its start gate
            # refuses a run while there is no GPS reading.
            detected_now = RtkGpsReader.detect(config.gps.i2c_bus, config.gps.i2c_addr)
            # GSV reads (if enabled) append to logs/gsv_YYYYMMDD.jsonl, the
            # same directory and 7-day pruning as the run logs.
            gps_reader = RtkGpsReader(
                config.gps,
                gsv_log_dir=Path(__file__).resolve().parents[2] / "logs",
            )
            gps_reader.start()
            if detected_now:
                print("RTK GPS detected and started")
            else:
                print("RTK GPS not detected — reader started, retrying every 30 s")
            if config.waypoint_nav.enabled:
                wp_cfg = WpNavCfg(
                    arrival_radius_m=config.waypoint_nav.arrival_radius_m,
                    cruise_speed_byte=config.waypoint_nav.cruise_speed_byte,
                    approach_speed_byte=config.waypoint_nav.approach_speed_byte,
                    slow_radius_m=config.waypoint_nav.slow_radius_m,
                    min_rtk_quality=config.waypoint_nav.min_rtk_quality,
                    stale_timeout_s=config.gps.stale_timeout_s,
                    align_threshold_deg=config.waypoint_nav.align_threshold_deg,
                    recovery_threshold_deg=config.waypoint_nav.recovery_threshold_deg,
                    pivot_yaw_cmd=config.waypoint_nav.pivot_yaw_cmd,
                    pivot_yaw_min=config.waypoint_nav.pivot_yaw_min,
                    pivot_full_error_deg=config.waypoint_nav.pivot_full_error_deg,
                    motor_deadband_byte=config.waypoint_nav.motor_deadband_byte,
                )
                wp_file = Path(__file__).resolve().parents[2] / config.waypoint_nav.waypoint_file
                wps = []
                if wp_file.exists():
                    try:
                        wps = load_waypoints(wp_file)
                        print(f"  Loaded {len(wps)} waypoints from {wp_file.name}")
                    except Exception as e:
                        print(f"  Failed to load waypoints: {e}")
                else:
                    print(f"  No waypoint file ({wp_file.name}); nav available but empty")
                waypoint_nav_ctrl = WaypointNavController(wp_cfg, wps)
                print("  Waypoint navigation available")
        except Exception as e:
            print(f"RTK GPS initialization failed: {e}")
            print("  Continuing without GPS")

    # Initialize Daly BMS Bluetooth service
    bms_service = None
    bms_cfg = getattr(config, "bms", None)
    if bms_cfg is not None and bms_cfg.enabled:
        try:
            bms_service = BmsService(bms_cfg)
            bms_service.start()
            print(f"Daly BMS service started (MAC: {bms_cfg.bms_mac_address})")
        except Exception as e:
            print(f"BMS service init failed: {e} — continuing without BMS")
            bms_service = None
    else:
        print("Daly BMS disabled (set config.bms.enabled=True and bms_mac_address to enable)")

    motor_driver = None
    if VescCanDriver.detect():
        print("VESC over CAN detected; using VESC driver")
        vesc_cfg = config.vesc
        motor_driver = VescCanDriver(
            left_id=vesc_cfg.left_can_id,
            right_id=vesc_cfg.right_can_id,
            max_rpm=vesc_cfg.max_erpm,
            vesc_cfg=vesc_cfg,
        )
        motor_driver.start()
        print(
            "  VESC CAN telemetry RX started (low-voltage motor cutoff at "
            f"{vesc_cfg.voltage_shutdown_threshold_v}V for {vesc_cfg.voltage_shutdown_delay_s:.0f}s; "
            f"plausibility floor {vesc_cfg.voltage_shutdown_floor_v}V; no OS shutdown)"
        )
    else:
        print("VESC not detected; using Arduino Model X motor driver (stub)")
        motor_driver = ArduinoModelXDriver(rc_reader=rc_reader)

    gps_heading_aligner = GpsHeadingAligner(config.gps_heading_align)
    controller = Controller(
        motor_driver=motor_driver,
        imu_compensator=imu_compensator,
        obstacle_avoidance=obstacle_ctrl,
        follow_me=follow_me_ctrl,
        waypoint_nav=waypoint_nav_ctrl,
        gesture_controller=gesture_ctrl,
        gps_heading_aligner=gps_heading_aligner,
        startup_interlock=bool(
            getattr(getattr(config, "safety", None), "require_switch_off_at_startup", True)
        ),
    )

    # Charger plug manager: the Kasa plug on the charger keeps the pack near
    # 50 % (hold), charges it full on Kevin's word, and refuses an unhealthy
    # pack. It reads the BMS, and the VESC pack voltage as an independent
    # reading for a dark BMS. docs/charger_plug.md.
    charge_manager = None
    cp_cfg = getattr(config, "charger_plug", None)
    if (cp_cfg is not None and cp_cfg.enabled and (cp_cfg.host or cp_cfg.mac)
            and bms_service is not None):
        try:
            plug = KasaLegacyPlug(cp_cfg.host, cp_cfg.port, cp_cfg.plug_timeout_s,
                                  mac=cp_cfg.mac, discovery_targets=cp_cfg.discovery_targets)
            state_path = Path(__file__).resolve().parents[2] / "logs" / cp_cfg.state_file
            charge_manager = ChargeManager(
                cp_cfg, bms_service, plug, state_path,
                vesc_voltage_fn=getattr(motor_driver, "get_voltage", None),
                vesc_temp_fn=lambda: vesc_heatsink_temp(motor_driver),
                # Off: no plug term, and a charge stops at the arm as before.
                drive_inhibit_enabled=bool(getattr(bms_cfg, "charger_inhibit_enabled", True)),
            )
            charge_manager.start()
            print(f"Charger plug manager started (plug {plug.host}, MAC {cp_cfg.mac or 'none'}, "
                  f"mode {charge_manager.get_status()['mode']})")
        except Exception as e:
            print(f"Charger plug manager init failed: {e} — continuing without it")
            charge_manager = None
    else:
        print("Charger plug manager disabled (config.charger_plug.enabled + host or mac, and the BMS)")
    if oak_reader is not None and callable(getattr(oak_reader, "set_start_hold", None)):
        # A camera restart freezes this loop for about 0.8 s: stop first.
        oak_reader.set_start_hold(controller.camera_start_hold)
    if oak_reader is not None and callable(getattr(oak_reader, "configure_gate_pass", None)):
        # The controller's module config (config.gate_pass geometry) for the
        # vision thread's BEV; nothing runs until a gate pass is requested.
        _gp_app = getattr(config, "gate_pass", None)
        oak_reader.configure_gate_pass(
            module_cfg=controller.gate_pass_module_config,
            gravity_pose_enabled=bool(getattr(_gp_app, "gravity_pose_enabled", True)),
            latency_log_s=float(getattr(_gp_app, "latency_log_s", 60.0)),
        )
    if oak_reader is not None:
        _fresh_fn = getattr(oak_reader, "get_detection_freshness", None)
        if callable(_fresh_fn):
            controller.set_vision_freshness_getter(_fresh_fn)
        else:
            # Fail closed (Kevin, 2026-11-25): a reader that cannot say how
            # fresh its detections are counts as stale. FOLLOW_ME and
            # WAYPOINT_NAV are refused and MANUAL stays at the stale floor.
            controller.set_vision_freshness_getter(
                lambda: {"age_s": float("inf"), "stale": True, "seq": None,
                         "seq_stuck_packets": 0, "session_seen": False}
            )
            print(
                "WARNING: OAK-D reader has no get_detection_freshness(); "
                "detections count as stale: FOLLOW_ME / WAYPOINT_NAV refused, "
                "MANUAL at the stale floor"
            )
    bt_server = None  # Set to None to indicate external SPP service is used

    # Start web viewer (only needs OAK-D camera; recorder is optional)
    oak_web_viewer = None
    if config.oak_web_viewer.enabled and oak_reader is not None:
        try:
            oak_web_viewer = OakWebViewer(
                config.oak_web_viewer, oak_recorder,
                controller=controller,
                oak_reader=oak_reader,
                motor_driver=motor_driver,
                imu_reader=imu,
                charge_manager=charge_manager,
            )
            oak_web_viewer.start()
            print(f"Web viewer at http://0.0.0.0:{config.oak_web_viewer.port}/")
        except Exception as e:
            print(f"Web viewer failed to start: {e}")

    # Debug trackers removed to simplify CLI view

    # Prepare structured logging directory and cleanup
    logs_dir = Path(__file__).resolve().parents[2] / "logs"
    try:
        logs_dir.mkdir(parents=True, exist_ok=True)
    except Exception:
        pass
    _cleanup_old_logs(logs_dir, days=7)

    # Open a per-run structured log file (e.g., run_20250821_132230.log)
    log_fh, log_path = _open_log_file(logs_dir, "run")
    if log_fh is not None:
        try:
            log_fh.write(json.dumps(_session_header(config, log_path)) + "\n")
        except Exception:
            pass

    # High-rate PID tuning CSV (optional; every loop tick, full precision)
    pid_csv_fh = None
    if pid_csv_enabled:
        pid_csv_fh, _ = _open_pid_csv(logs_dir)
    pid_csv_t0 = None

    # BMS FET safety tracking (Grok review item 1)
    _bms_cfg = getattr(config, "bms", None)
    _bms_fet_grace_s = float(getattr(_bms_cfg, "bms_fet_grace_period_s", 20.0)) if _bms_cfg else 20.0
    _bms_fet_safety_s = float(getattr(_bms_cfg, "bms_fet_safety_timeout_s", 2.0)) if _bms_cfg else 2.0
    _arm_time = None            # monotonic() when last ARMED event fired
    _bms_fet_false_since = None # monotonic() when discharge_fet_on first went False (post-startup)
    _bms_fet_warn_last_t = 0.0  # monotonic() of last rate-limited warning print
    _bms_safety_stopped = False # True after safety timeout fires; cleared on DISARMED
    _bms_fet_stale_warned = False  # one "armed with a dark BMS link" warning per armed session
    _bms_cell_feed_err_logged = False  # the cell-feed failure below is printed once, not 30 times a second

    try:
        last_log_ts = 0.0
        log_interval = 0.1  # 10 Hz logging (armed rate; unchanged)
        # Disarmed-state logging drops to a periodic heartbeat (see should_log_tick)
        # to avoid writing ~10Hz of "nothing happening" telemetry while idle.
        log_disarmed_heartbeat_s = float(getattr(config, "log_disarmed_heartbeat_s", 5.0))
        _prev_tick_mode = None              # previous tick's mode, for transition detection
        _prev_tick_charger_inhibit = None   # previous tick's charger_inhibit, for flip detection
        prev_loop_ts = time.monotonic()
        _vesc_debug_last_t = 0.0
        _console_last_print_t = 0.0
        _last_slow_write_t = 0.0
        _host_health_sampler = None  # created on the first slow line
        prev_imu_ts = getattr(controller, "_last_imu_update", None)
        bt_shared_path = Path("/tmp/wall_e_bt_latest.json")
        bt_cached_data = None
        bt_cached_mtime_ns = None
        bt_next_poll_t = 0.0
        bt_poll_interval_s = 0.05
        imu_status = None
        oak_imu_metrics_getter = None
        oak_health_getter = None
        oak_prev_stale = None
        # OAK vision worker hang monitor (2026-10-08 incident): a worker
        # stuck inside depthai is only curable by a process restart; the
        # monitor logs every minute and exits (disarmed only) so systemd
        # restarts the service. See pi_app/app/vision_hang.py.
        _det_cfg_for_hang = getattr(config, "oak_detection", None)
        vision_hang_mon = VisionHangMonitor(
            hang_restart_s=float(getattr(_det_cfg_for_hang, "vision_hang_restart_s", 60.0) or 0.0),
            log_interval_s=float(getattr(_det_cfg_for_hang, "vision_hang_log_interval_s", 60.0) or 60.0),
            settle_s=float(getattr(_det_cfg_for_hang, "vision_hang_restart_settle_s", 10.0) or 0.0),
        )
        vision_hang_rc_off_s = float(getattr(_det_cfg_for_hang, "vision_hang_rc_off_s", 30.0) or 0.0)
        _ch3_no_signal_run = NoSignalRun()
        vision_hang_budget = RestartBudget(
            logs_dir / "vision_hang_restarts.json",
            max_restarts=int(getattr(_det_cfg_for_hang, "vision_hang_restart_budget", 3) or 0),
            window_s=float(getattr(_det_cfg_for_hang, "vision_hang_restart_window_s", 3600.0) or 0.0),
        )
        # RC age for the restart gate is on the MONOTONIC clock: the RC
        # reader stamps each frame with time.monotonic() (last_update_mono_s),
        # so an NTP step cannot move it.
        _person_hold_neutral = NeutralTimer(
            band_byte=float(getattr(config.obstacle_avoidance, "person_stop_hold_neutral_band_byte", 6.0)),
            hold_s=float(getattr(config.obstacle_avoidance, "person_stop_hold_neutral_hold_s", 0.25)),
        )
        _person_hold_input_err_logged = False
        _gp_reader_active = False  # last gate-pass BEV request sent to the reader
        last_imu_heading_deg = None
        last_imu_yaw_rate_dps = None
        # IMU stall events for the JSON log (2026-11-06: 38.8 h of a dead
        # IMU stream with no event). See pi_app/app/imu_stall.py.
        imu_stall_mon = ImuStallMonitor(
            event_s=float(getattr(_det_cfg_for_hang, "imu_stall_event_s", 5.0) or 5.0),
        )
        if oak_reader is not None:
            try:
                maybe_getter = getattr(oak_reader, "get_imu_metrics", None)
                if callable(maybe_getter):
                    oak_imu_metrics_getter = maybe_getter
            except Exception:
                oak_imu_metrics_getter = None
            try:
                maybe_health = getattr(oak_reader, "get_health", None)
                if callable(maybe_health):
                    oak_health_getter = maybe_health
            except Exception:
                oak_health_getter = None
        while True:
            loop_now = time.monotonic()
            loop_dt_ms = int(round((loop_now - prev_loop_ts) * 1000))
            prev_loop_ts = loop_now
            s = rc_reader.get_state()
            rc = RCInputs(
                ch1_us=s.ch1_us,
                ch2_us=s.ch2_us,
                ch3_us=s.ch3_us,
                ch4_us=s.ch4_us,
                ch5_us=s.ch5_us,
                last_update_mono_s=s.last_update_mono_s,
                ch6_us=getattr(s, "ch6_us", None),
            )
            # Prefer fresh BT over RC using timestamp freshness
            # Read from shared file written by standalone SPP server
            bt_override = None
            bt_age = None
            try:
                if loop_now >= bt_next_poll_t:
                    bt_next_poll_t = loop_now + bt_poll_interval_s
                    st = bt_shared_path.stat()
                    mtime_ns = st.st_mtime_ns
                    if mtime_ns != bt_cached_mtime_ns:
                        with bt_shared_path.open("r", encoding="utf-8") as sf:
                            bt_cached_data = json.load(sf)
                        bt_cached_mtime_ns = mtime_ns
                if bt_cached_data is not None:
                    # Fresh within 600 ms on the monotonic clock; a missing,
                    # non-finite or negative age is stale (phone_override.py).
                    bt_override, bt_age = fresh_override_bytes(
                        bt_cached_data, time.monotonic()
                    )
            except Exception:
                pass  # No BT data available, use RC instead
            # Feed OAK-D Lite data to controller
            oak_depth_stats = None
            oak_persons = []
            oak_camera_health = None
            if oak_reader is not None:
                # The YOLO person/animal stop tier is applied inside the depth
                # poll (oak_depth._apply_safety_tier_override): a stop-tier
                # detection within safety_stop_radius_m forces min_distance to 0,
                # which flows through here into compute_throttle_scale().
                dist_m, dist_age = oak_reader.get_min_distance()
                oak_depth_stats = oak_reader.get_depth_stats()
                # Netting mute inputs (pi_app/control/netting_mute.py): the
                # corridor's near share decides whether mesh netting is in
                # view; persons and stop/slow-tier animals drop the mute. A
                # failed detection read counts as PRESENT (fail safe).
                # The distance, and the stats of THAT poll for the near share
                # and the beyond-band reading (one lock read,
                # get_depth_reading). Without same-poll stats: the share from
                # the latest stats as before, and no beyond-band reading, so
                # the netting mute uses the full corridor on this tick (fail
                # closed).
                _beyond = None
                _share_stats = oak_depth_stats
                _reading = getattr(oak_reader, "get_depth_reading", None)
                if callable(_reading):
                    try:
                        dist_m, dist_age, _poll_stats = _reading()
                        if _poll_stats is not None:
                            _share_stats = _poll_stats
                            _beyond = getattr(_poll_stats, "beyond_band_m", None)
                    except Exception:
                        _beyond = None
                _share = near_share(
                    getattr(_share_stats, "corridor_near_px", 0) if _share_stats else 0,
                    getattr(_share_stats, "corridor_support_px", 0) if _share_stats else 0,
                )
                # Blind-depth floor input (2026-12-17): the latest poll's
                # corridor quality, also for a rejected ("clear") reading. A
                # reader without the method gives None (rule inactive); a
                # failed read is blind (fail closed).
                _cq = None
                _cq_get = getattr(oak_reader, "get_corridor_quality", None)
                if callable(_cq_get):
                    try:
                        _q = _cq_get()
                        if _q is not None:
                            _cq = CorridorQuality(
                                rejected=bool(_q[0]), valid_pct=float(_q[1]),
                                support_px=int(_q[2]), age_s=float(_q[3]),
                                masked_px=int(_q[4]) if len(_q) > 4 else 0,
                                corridor_px=int(_q[5]) if len(_q) > 5 else 0,
                            )
                        else:
                            _cq = FAIL_CLOSED_QUALITY
                    except Exception:
                        _cq = FAIL_CLOSED_QUALITY
                controller.set_obstacle_data(
                    dist_m, dist_age, near_share=_share, beyond_band_m=_beyond,
                    corridor_quality=_cq,
                )
                try:
                    _det_present = detection_drops_mute(
                        oak_reader.get_all_detections(), oak_reader.get_person_detections()
                    )
                except Exception:
                    _det_present = True
                controller.set_detection_present(_det_present)
                if follow_me_ctrl is not None:
                    oak_persons = oak_reader.get_person_detections()
                    controller.set_person_detections(oak_persons)
                if gesture_ctrl is not None:
                    controller.set_hand_data(oak_reader.get_hand_data())
                if pose_worker is not None:
                    controller.set_pose_sample(pose_worker.get_pose_sample())
                    controller.set_pose_status(pose_worker.get_status())
                if oak_health_getter is not None:
                    try:
                        oak_camera_health = oak_health_getter()
                    except Exception:
                        oak_camera_health = None
            # Feed GPS data to controller
            gps_reading = None
            if gps_reader is not None:
                gps_reading = gps_reader.get_reading()
                controller.set_gps_reading(gps_reading)
            # Update charger inhibit from BMS (fail-open: False when BMS unreachable).
            # Also force inhibit when the discharge FET safety timeout has fired,
            # and while the charger plug is on in a running charge: the BMS term
            # releases in the taper under 2.0 A with the charger powered, and a
            # charge running at the arm goes on (audit N1, Kevin 2026-11-25).
            bms_link = None
            if bms_service is not None:
                _bms_st_for_inhibit = bms_service.get_state()
                _plug_charge = bool(charge_manager is not None and charge_manager.holds_plug_on())
                controller.set_charger_inhibit(
                    bms_service.is_charging() or _bms_safety_stopped or _plug_charge,
                    bms_current_a=_bms_st_for_inhibit.pack_current_a if _bms_st_for_inhibit else None,
                    charge_fet_on=_bms_st_for_inhibit.charge_fet_on if _bms_st_for_inhibit else None,
                    plug_charge=_plug_charge,
                )
                # Observation only: journal WARNING on the dark/restored edges
                # and the data age for the run log, the status line and the SSE.
                try:
                    bms_link = bms_service.check_link()
                except Exception:
                    bms_link = None
                # Pack-low cell trigger (VescCanDriver): the driver ignores a
                # sample older than VescConfig.bms_cell_max_age_s, so a dark
                # BLE link never stops the robot. The poll's wall-clock stamp
                # is only an identity (one count per poll), never a clock.
                _set_cell = getattr(motor_driver, "set_bms_cell_reading", None)
                if callable(_set_cell):
                    try:
                        # One locked snapshot: separate state and age reads
                        # can pair one poll's cell with the next poll's age.
                        _cell_v, _cell_pid, _cell_age = bms_service.get_cell_reading()
                        _set_cell(cell_min_v=_cell_v, poll_id=_cell_pid, age_s=_cell_age)
                    except Exception as _cell_exc:
                        # Once per process: this block runs every tick.
                        if not _bms_cell_feed_err_logged:
                            _bms_cell_feed_err_logged = True
                            print(f"\nBMS cell feed to the VESC pack guard failed: {_cell_exc}")
            # Gate pass inputs (docs/gate_pass_design.md): only while a
            # request, a watch or a pass is on. The latest BEV analysis and
            # the stop-tier detections (person-clear).
            if oak_reader is not None and controller.gate_pass_engaged:
                try:
                    controller.set_gate_pass_analysis(oak_reader.get_gate_pass_analysis())
                except Exception:
                    controller.set_gate_pass_analysis(None)
                try:
                    controller.set_stop_tier_detections([
                        d for d in oak_reader.get_all_detections()
                        if getattr(d, "safety_tier", "") == "stop"
                    ])
                except Exception:
                    # Unknown range: blocks the start and aborts a pass.
                    from types import SimpleNamespace
                    controller.set_stop_tier_detections(
                        [SimpleNamespace(label_name="unreadable", z_m=None)]
                    )
            # Person stop hold. Gate pass needs it, and so does a route:
            # DRIVE_RTK is WAYPOINT_NAV with the gate idle, so gating this
            # on gate_pass_engaged left the flag stale and the leg drove
            # on when the hold cleared. A failed read counts as a hold.
            if oak_reader is not None and controller.needs_person_stop_hold_feed():
                try:
                    _gp_hold = oak_reader.get_person_stop_hold()
                    controller.set_person_stop_hold_active(
                        not isinstance(_gp_hold, dict) or bool(_gp_hold.get("active"))
                    )
                except Exception:
                    controller.set_person_stop_hold_active(True)
            cmd, events, telem = controller.process(rc, bt_override_bytes=bt_override)
            # Gate pass: tell the vision thread whether to run the BEV (a
            # level each tick while on; one False write when it ends).
            if oak_reader is not None:
                try:
                    _gp_req = controller.gate_pass_reader_request()
                    if _gp_req[0] or _gp_reader_active:
                        oak_reader.set_gate_pass_request(
                            *_gp_req, rail_lane=controller.gate_pass_rail_lane() if _gp_req[0] else None,
                            overhead_clear=controller.gate_pass_overhead_clear,
                        )
                        _gp_reader_active = bool(_gp_req[0])
                except Exception:
                    pass
            _gp_event = telem.get("gate_pass_event")
            if isinstance(_gp_event, dict) and log_fh is not None:
                try:
                    log_fh.write(json.dumps({
                        "type": "event",
                        "event": "gate_pass",
                        **_gp_event,
                        "ts": round(time.time(), 3),
                    }) + "\n")
                    log_fh.flush()
                except Exception:
                    pass
            _nm = telem.get("netting_mute")
            if isinstance(_nm, dict) and _nm.get("event"):
                if _nm["event"] == "dropped":
                    print(f"\nNetting mute dropped: {_nm.get('drop_reason')}")
                elif _nm["event"] == "active":
                    print("\nNetting mute ACTIVE: MANUAL ignores the depth corridor while the netting stays on the lens")
                elif _nm["event"] == "refused":
                    print(f"\nNetting mute refused: {_nm.get('refusal')}")
            # Person-stop hold (pi_app/control/person_stop_hold.py). Levels
            # for the vision worker, written every tick:
            # - release: the arm switch OFF on a live RC link. Not "disarmed":
            #   a 1 s RC dropout also disarms with the switch still up. OFF is
            #   the switch HELD off for 0.2 s (controller.arm_switch_held_off,
            #   Kevin 2026-11-13): no signal is never OFF, and one bounced
            #   low sample from a loose lead must not release the hold.
            # - autonomous: the mode is not MANUAL (missing = autonomous).
            # - forward_neutral: MANUAL and both commanded tracks (RC or
            #   phone, before the obstacle layer) inside the band for
            #   person_stop_hold_neutral_hold_s; missing = not neutral.
            # If this block fails, the reader goes strict after
            # person_stop_hold_levels_max_age_s (it logs that at WARNING).
            if oak_reader is not None:
                try:
                    _hold_now = time.monotonic()
                    _rc_live = rc_link_live(rc.last_update_mono_s, _hold_now, RC_STALE_TIMEOUT_S)
                    _neutral = _person_hold_neutral.update(
                        _hold_now,
                        telem.get("mode") == "MANUAL",
                        telem.get("drive_cmd_left"),
                        telem.get("drive_cmd_right"),
                    )
                    oak_reader.set_person_stop_hold_inputs(
                        release=(
                            _rc_live
                            and not cmd.is_armed
                            and controller.arm_switch_held_off
                        ),
                        autonomous=telem.get("mode", "") != "MANUAL",
                        forward_neutral=_neutral,
                        follow_me=telem.get("mode") == "FOLLOW_ME",
                    )
                    telem["person_stop_hold"] = oak_reader.get_person_stop_hold()
                except Exception as _e:
                    if not _person_hold_input_err_logged:
                        print(f"\nPerson stop hold inputs failed (reader goes strict): {_e!r}")
                        _person_hold_input_err_logged = True
            # RC arm-channel fail-safe (2026-11-05): ch3 sat mid-band while
            # armed. The controller already wrote the journal warning; mirror
            # it into the JSON log. This tick's line also carries
            # ARM_MIDBAND_DISARM in "events".
            _mb = telem.get("arm_midband_disarm")
            if isinstance(_mb, dict) and log_fh is not None:
                try:
                    log_fh.write(json.dumps({
                        "type": "event",
                        "event": "arm_midband_disarm",
                        **_mb,
                        "ts": round(time.time(), 3),
                    }) + "\n")
                    log_fh.flush()
                except Exception:
                    pass
            # RC no signal (findings 1 and 5, docs/rc_arduino_gps_wiring.md):
            # the controller wrote the journal line; mirror each per-channel
            # entry / exit event into the JSON log (rate-limited there).
            _ns_events = telem.get("rc_no_signal_events")
            if isinstance(_ns_events, list) and _ns_events and log_fh is not None:
                try:
                    _ns_ts = round(time.time(), 3)
                    for _ns in _ns_events:
                        log_fh.write(json.dumps({"type": "event", **_ns, "ts": _ns_ts}) + "\n")
                    log_fh.flush()
                except Exception:
                    pass
            # Pack guard ended FOLLOW_ME / WAYPOINT_NAV (2026-11-11): the
            # controller wrote the journal warning; mirror it into the JSON
            # log so it is there even when the 10 Hz gate skips the tick.
            _pg = telem.get("pack_guard_mode_exit")
            if isinstance(_pg, dict) and log_fh is not None:
                try:
                    log_fh.write(json.dumps({
                        "type": "event",
                        "event": "pack_guard_mode_exit",
                        **_pg,
                        "ts": round(time.time(), 3),
                    }) + "\n")
                    log_fh.flush()
                except Exception:
                    pass
            # OAK vision worker hang (2026-10-08): the reader's health flag
            # says neither its session loop nor its supervisor has ticked for
            # vision_hang_s (or the thread died). Shout in the journal every
            # minute, mirror it into the JSON log, and while DISARMED end the
            # loop with a non-zero exit so systemd restarts the service. An
            # armed robot keeps running: MANUAL stays at the stale-depth
            # floor and the autonomous modes are already halted by the stale
            # depth, so the restart waits for the disarm.
            # The ch3 no-signal run is measured on every tick (monotonic), so
            # the gate can permit after vision_hang_rc_off_s of no signal.
            _ch3_no_signal_s = _ch3_no_signal_run.update(time.monotonic(), rc.ch3_us)
            if isinstance(oak_camera_health, dict):
                _rc_age_s = (
                    (time.monotonic() - rc.last_update_mono_s)
                    if rc.last_update_mono_s > 0.0 else None
                )
                _may_restart, _restart_gate = restart_permitted(
                    is_armed=bool(cmd.is_armed),
                    rc_age_s=_rc_age_s,
                    ch3_us=rc.ch3_us,
                    arm_low_threshold_us=controller.arm_low_threshold_us,
                    rc_fresh_s=RC_STALE_TIMEOUT_S,
                    rc_off_s=vision_hang_rc_off_s,
                    ch3_no_signal_s=_ch3_no_signal_s,
                )
                _hang_act = vision_hang_mon.update(
                    time.monotonic(),
                    bool(oak_camera_health.get("vision_hung", False)),
                    _may_restart,
                )
                if _hang_act.onset or _hang_act.log_now or _hang_act.recovered or _hang_act.restart:
                    _worker_age = oak_camera_health.get("vision_worker_age_s")
                    _age_str = (
                        f"{_worker_age:.0f} s" if isinstance(_worker_age, (int, float)) else "?"
                    )
                    if _hang_act.recovered:
                        print(
                            f"\nOAK vision worker recovered after {_hang_act.hung_for_s:.0f} s hung"
                        )
                    elif _hang_act.restart:
                        print(
                            f"\nOAK vision worker hung for {_hang_act.hung_for_s:.0f} s and the "
                            "robot is disarmed: exiting for a service restart "
                            "(systemd Restart=on-failure)"
                        )
                    else:
                        if _hang_act.restart_in_s is None:
                            _plan = f"service restart deferred ({_restart_gate})"
                        else:
                            _plan = (
                                f"service restart in {_hang_act.restart_in_s:.0f} s "
                                f"({_restart_gate})"
                            )
                        print(
                            f"\nOAK vision worker HUNG (no heartbeat for {_age_str}; "
                            f"pipeline_running={oak_camera_health.get('pipeline_running')}, "
                            f"thread_alive={oak_camera_health.get('vision_thread_alive')}): "
                            "depth and detections are stale and MANUAL is at the stale "
                            f"floor; {_plan}"
                        )
                    if log_fh is not None and (
                        _hang_act.onset or _hang_act.recovered or _hang_act.restart
                    ):
                        try:
                            log_fh.write(json.dumps({
                                "type": "event",
                                "event": (
                                    "oak_vision_hung_restart" if _hang_act.restart
                                    else "oak_vision_recovered" if _hang_act.recovered
                                    else "oak_vision_hung"
                                ),
                                "worker_age_s": _worker_age,
                                "hung_for_s": round(_hang_act.hung_for_s, 1),
                                "is_armed": bool(cmd.is_armed),
                                "ts": round(time.time(), 3),
                            }) + "\n")
                            log_fh.flush()
                        except Exception:
                            pass
                    if _hang_act.restart:
                        # From here the exit may be ours. Ignore SIGTERM first
                        # (an auto-deploy restart landing during the budget
                        # write or the print below would otherwise raise
                        # KeyboardInterrupt before the flag is set, and the
                        # process would end with exit 0 through the depthai
                        # teardown this change exists to avoid). Restored if
                        # the budget denies.
                        try:
                            signal.signal(signal.SIGTERM, signal.SIG_IGN)
                        except Exception:
                            pass
                        _allowed, _n_restarts = vision_hang_budget.allow(time.monotonic())
                        if not _allowed:
                            try:
                                signal.signal(signal.SIGTERM, _sigterm_handler)
                            except Exception:
                                pass
                            print(
                                f"\nOAK vision worker self-restart budget exhausted or "
                                f"not recordable ({_n_restarts} in the last "
                                f"{vision_hang_budget.window_s / 60.0:.0f} min this boot): "
                                "log only from here; restart the service by hand"
                            )
                            if log_fh is not None:
                                try:
                                    log_fh.write(json.dumps({
                                        "type": "event",
                                        "event": "oak_vision_hung_restart_denied",
                                        "restarts_in_window": _n_restarts,
                                        "ts": round(time.time(), 3),
                                    }) + "\n")
                                    log_fh.flush()
                                except Exception:
                                    pass
                        else:
                            _self_restart_exit_code = 3
                            restart_exit_code = 3
                            break
            # Wheels-stopped witness for the IMU stationary-bias / ZUPT gate: an
            # IMU cannot vouch for its own stillness (a slow steady turn looks
            # exactly like quiet gyro/accel noise), so push an independent
            # motion signal derived from VESC RPM / commanded drive bytes. A
            # witness failure must never break the control loop.
            imu_motion_witness_still = None
            if oak_reader is not None:
                try:
                    imu_motion_witness_still = wheels_stopped(
                        telem.get("vesc_left_rpm"),
                        telem.get("vesc_right_rpm"),
                        telem.get("vesc_rpm_plausible", True),
                        telem.get("motor_left_byte", CENTER_OUTPUT_VALUE),
                        telem.get("motor_right_byte", CENTER_OUTPUT_VALUE),
                        neutral=CENTER_OUTPUT_VALUE,
                        witness_min_erpm=config.vesc.rpm_witness_min_erpm,
                    )
                    oak_reader.set_motion_witness(imu_motion_witness_still)
                except Exception:
                    imu_motion_witness_still = None
            # Snapshot IMU status early in loop and retain last-good values for telemetry
            # so brief status fetch hiccups do not blank heading in the UI.
            imu_status = controller.get_imu_status()
            if imu_status and imu_status.get("is_available"):
                h = imu_status.get("heading_deg")
                yr = imu_status.get("yaw_rate_dps")
                if isinstance(h, (int, float)):
                    last_imu_heading_deg = float(h)
                if isinstance(yr, (int, float)):
                    last_imu_yaw_rate_dps = float(yr)

            # Gate host-side MediaPipe Hands. FIVE is only honoured in
            # gesture phase ACTIVE (the 3-4-3 start sequence); FOLLOW_ME
            # from the RC switch leaves the machine in IDLE, so Hands
            # cannot act and should not run (2026-09-20: 20-50 ms per
            # loop on the shared vision thread).
            if oak_reader is not None and gesture_ctrl is not None:
                oak_reader.set_hand_poll_enabled(
                    controller.hand_poll_wanted(cmd.is_armed)
                )
            # Pose runs only while the bench-twitch latch is on. That is
            # MANUAL and armed, and it is off in FOLLOW_ME and WAYPOINT_NAV.
            if pose_worker is not None:
                pose_worker.set_pose_enabled(controller.pose_wanted())

            # The charger plug manager never starts a charge while armed; a
            # charge running at the arm goes on (and holds the inhibit above).
            if charge_manager is not None:
                charge_manager.note_armed(cmd.is_armed)

            # P3: BMS discharge FET safety — rate-limited warning + post-grace safety timeout.
            if bms_service is not None and cmd.is_armed:
                _bms_st = bms_service.get_state()
                _fet_on = _bms_st.discharge_fet_on if _bms_st is not None else None
                if (
                    _fet_on is not None
                    and bms_link is not None
                    and bms_link.state == "dark"
                    and not _bms_fet_stale_warned
                ):
                    # Observation only: the guard below still acts on this
                    # last polled value. Once per armed session.
                    _bms_fet_stale_warned = True
                    print(
                        f"\nWARNING: armed with the BMS link dark — discharge_fet_on={_fet_on} "
                        f"is {bms_link.dark_for_s or 0.0:.0f} s old; the FET guard and the "
                        "charger inhibit cannot see the pack"
                    )
                if _fet_on is False:
                    if loop_now - _bms_fet_warn_last_t >= 5.0:
                        _bms_fet_warn_last_t = loop_now
                        print("\nWARNING: BMS discharge_fet_on=False — pack may not supply current (normal <14s after arm)")
                    if _bms_fet_false_since is None:
                        _bms_fet_false_since = loop_now
                    in_grace = (_arm_time is not None and (loop_now - _arm_time) < _bms_fet_grace_s)
                    if not in_grace and not _bms_safety_stopped:
                        if (loop_now - _bms_fet_false_since) > _bms_fet_safety_s:
                            _bms_safety_stopped = True
                            print(f"\nCRITICAL: BMS discharge FET off >{_bms_fet_safety_s:.0f}s post-grace — forcing neutral")
                else:
                    _bms_fet_false_since = None
                    if _bms_safety_stopped:
                        _bms_safety_stopped = False
                        print("\nINFO: BMS discharge FET restored — resuming")
            elif not cmd.is_armed:
                # Clear FET tracking on disarm
                _bms_fet_false_since = None
                _bms_safety_stopped = False

            # Track arm/disarm times for BMS FET grace period
            for _ev in events:
                if _ev is SafetyEvent.ARMED:
                    _arm_time = loop_now
                    _bms_fet_false_since = None
                    _bms_safety_stopped = False
                    _bms_fet_stale_warned = False
                elif _ev is SafetyEvent.DISARMED:
                    _arm_time = None
                    _bms_fet_false_since = None
                    _bms_safety_stopped = False
                    _bms_fet_stale_warned = False

            # Start a new log file on each arm event for per-session analysis
            if any(e is SafetyEvent.ARMED for e in events):
                try:
                    if log_fh is not None:
                        log_fh.flush()
                        log_fh.close()
                except Exception:
                    pass
                log_fh, log_path = _open_log_file(logs_dir, "arm")
                if log_fh is not None:
                    try:
                        log_fh.write(json.dumps(_session_header(config, log_path)) + "\n")
                    except Exception:
                        pass
                if pid_csv_enabled and pid_csv_fh is not None:
                    try:
                        pid_csv_fh.flush()
                        pid_csv_fh.close()
                    except Exception:
                        pass
                    pid_csv_fh, _ = _open_pid_csv(logs_dir)
                    pid_csv_t0 = None  # Reset elapsed-time offset for new segment

            # Feed recorder (activity-triggered)
            if oak_recorder is not None:
                try:
                    need_rgb = oak_recorder.wants_rgb_preview()
                    need_depth = oak_recorder.wants_depth_preview()
                    if oak_reader is not None:
                        oak_reader.set_rgb_poll_enabled(need_rgb)
                    bms_state = bms_service.get_state() if bms_service is not None else None
                    bms_charging = bms_service.is_charging() if bms_service is not None else None
                    rec_telem = RecordingTelemetry(
                        timestamp=time.time(),
                        netting_mute=telem.get("netting_mute"),
                        mode=telem.get("mode", "MANUAL"),
                        throttle_scale=telem.get("obstacle_throttle_scale", 1.0),
                        obstacle_distance_m=telem.get("obstacle_distance_m"),
                        motor_left=cmd.left_byte,
                        motor_right=cmd.right_byte,
                        is_armed=cmd.is_armed,
                        # Mirror the latched RC ch5 e-stop and a monotonic stamp
                        # so the phone-teleop rc_state_provider sees the real RC
                        # emergency state and can fail-safe on stale telemetry.
                        emergency_active=cmd.emergency_active,
                        ts_mono=time.monotonic(),
                        depth_stats=oak_depth_stats,
                        person_detections=oak_persons,
                        follow_tracking=telem.get("follow_me_tracking", False),
                        follow_target_x_m=telem.get("follow_me_target_x_m"),
                        follow_target_z_m=telem.get("follow_me_target_z_m"),
                        heading_deg=last_imu_heading_deg,
                        imu_heading_deg=last_imu_heading_deg,
                        yaw_rate_dps=last_imu_yaw_rate_dps,
                        pursuit_mode=telem.get("follow_me_pursuit_mode"),
                        trail_length=telem.get("trail_length"),
                        trail_distance_m=telem.get("trail_distance_m"),
                        trail_rejected_jump_count=telem.get("trail_rejected_jump_count"),
                        trail_rejected_speed_count=telem.get("trail_rejected_speed_count"),
                        follow_target_world_x=telem.get("follow_me_target_world_x"),
                        follow_target_world_y=telem.get("follow_me_target_world_y"),
                        odom_x=telem.get("odom_x"),
                        odom_y=telem.get("odom_y"),
                        odom_theta_deg=telem.get("odom_theta_deg"),
                        speed_offset=telem.get("follow_me_speed_offset"),
                        steer_offset=telem.get("follow_me_steer_offset"),
                        distance_error_m=telem.get("follow_me_distance_error_m"),
                        gps_lat=gps_reading.latitude if gps_reading else None,
                        gps_lon=gps_reading.longitude if gps_reading else None,
                        gps_alt_m=gps_reading.altitude_m if gps_reading else None,
                        gps_fix=gps_reading.fix_quality if gps_reading else None,
                        gps_sats=gps_reading.satellites_used if gps_reading else None,
                        gps_hdop=gps_reading.hdop if gps_reading else None,
                        gps_diff_age_s=gps_reading.diff_age_s if gps_reading else None,
                        gps_station_id=gps_reading.station_id if gps_reading else None,
                        bms_voltage_v=(bms_state.pack_voltage_v if bms_state is not None else None),
                        bms_current_a=(bms_state.pack_current_a if bms_state is not None else None),
                        bms_soc_pct=(bms_state.soc_pct if bms_state is not None else None),
                        bms_cell_delta_mv=(bms_state.cell_delta_mv if bms_state is not None else None),
                        bms_temp_max_c=(bms_state.temp_max_c if bms_state is not None else None),
                        bms_temp_min_c=(bms_state.temp_min_c if bms_state is not None else None),
                        bms_connected=(bms_state.connected if bms_state is not None else None),
                        bms_charging=bms_charging,
                        bms_discharge_fet_on=(bms_state.discharge_fet_on if bms_state is not None else None),
                        bms_link_state=(bms_link.state if bms_link is not None else None),
                        bms_data_age_s=(bms_link.data_age_s if bms_link is not None else None),
                        charger_inhibit=telem.get("charger_inhibit"),
                        vesc_left_rpm=telem.get("vesc_left_rpm"),
                        vesc_right_rpm=telem.get("vesc_right_rpm"),
                        vesc_actual_speed_mps=telem.get("vesc_actual_speed_mps"),
                        vesc_rx_frame_count=telem.get("vesc_rx_frame_count", 0),
                        vesc_rx_parse_error_count=telem.get("vesc_rx_parse_error_count", 0),
                        vesc_rx_recv_error_count=telem.get("vesc_rx_recv_error_count", 0),
                        vesc_rx_reopen_count=telem.get("vesc_rx_reopen_count", 0),
                        vesc_rx_last_frame_age_s=telem.get("vesc_rx_last_frame_age_s"),
                        vesc_pack_low_latched=telem.get("vesc_pack_low_latched", False),
                        vesc_left_status_age_s=telem.get("vesc_left_status_age_s"),
                        vesc_right_status_age_s=telem.get("vesc_right_status_age_s"),
                        vesc_rx_thread_alive=telem.get("vesc_rx_thread_alive"),
                        vesc_left_temp_c=telem.get("vesc_left_temp_c"),
                        vesc_right_temp_c=telem.get("vesc_right_temp_c"),
                        vesc_left_motor_temp_c=telem.get("vesc_left_motor_temp_c"),
                        vesc_right_motor_temp_c=telem.get("vesc_right_motor_temp_c"),
                        # Follow-Me visualization (Items 2 + 4)
                        follow_mode=telem.get("follow_mode"),
                        trail_points_xy=telem.get("trail_points_xy"),
                        lookahead_point_xy=telem.get("lookahead_point_xy"),
                        robot_pose_x=(telem.get("robot_pose") or {}).get("x"),
                        robot_pose_y=(telem.get("robot_pose") or {}).get("y"),
                        robot_pose_theta=(telem.get("robot_pose") or {}).get("theta"),
                        hysteresis_count=telem.get("hysteresis_count", 0),
                        hysteresis_max=telem.get("hysteresis_max", 3),
                        extrapolation_active=telem.get("extrapolation_active", False),
                        extrapolation_count=telem.get("extrapolation_count", 0),
                        consume_radius_m=telem.get("consume_radius_m", 0.4),
                        target_confidence=telem.get("target_confidence"),
                        target_lateral_offset=telem.get("target_lateral_offset"),
                        wp_index=telem.get("wp_index"),
                        wp_total=telem.get("wp_total"),
                        wp_name=telem.get("wp_name"),
                        wp_bearing_deg=telem.get("wp_bearing_deg"),
                        wp_distance_m=telem.get("wp_distance_m"),
                        wp_heading_error_deg=telem.get("wp_heading_error_deg"),
                        nav_state=telem.get("nav_state"),
                        wp_completed=telem.get("wp_completed"),
                        heading_offset_deg=telem.get("heading_offset_deg"),
                        heading_offset_locked=telem.get("heading_offset_locked"),
                        heading_offset_frozen=telem.get("heading_offset_frozen"),
                        heading_offset_refining=telem.get("heading_offset_refining"),
                        corrected_heading_deg=telem.get("corrected_heading_deg"),
                        heading_align_last_cog_deg=(
                            (telem.get("heading_align") or {}).get("last_cog_deg")
                        ),
                        heading_align_enabled=(
                            (telem.get("heading_align") or {}).get("enabled")
                        ),
                    )
                    depth_frame = oak_reader.get_latest_depth_frame() if (oak_reader and need_depth) else None
                    if oak_reader and need_rgb:
                        rgb_frame, _rgb_ts = oak_reader.get_latest_rgb_frame()
                    else:
                        rgb_frame = None
                    oak_recorder.update(rec_telem, depth_frame=depth_frame, rgb_frame=rgb_frame)
                except Exception:
                    pass

            imu_dt_ms = None
            imu_update_ts = getattr(controller, "_last_imu_update", None)
            if (
                imu_update_ts is not None
                and prev_imu_ts is not None
                and imu_update_ts != prev_imu_ts
            ):
                imu_dt_ms = int(round((imu_update_ts - prev_imu_ts) * 1000))
            prev_imu_ts = imu_update_ts
            # Suppress BT extrema debug output to keep CLI clean
            # Prepare concise IMU info (heading → target), or the stale
            # state: a dead IMU stream must not print a normal "IMU 0°→0°".
            imu_info = imu_status_text(imu_status, oak_camera_health)
            # IMU stall / watchdog restart / fault / recovery JSON events.
            for _imu_ev in imu_stall_mon.update(time.monotonic(), oak_camera_health):
                if log_fh is not None:
                    try:
                        log_fh.write(json.dumps({
                            "type": "event",
                            **_imu_ev,
                            "is_armed": bool(cmd.is_armed),
                            "ts": round(time.time(), 3),
                        }) + "\n")
                        log_fh.flush()
                    except Exception:
                        pass

            # Minimal console heartbeat with incoming RC info
            src = "BT" if bt_override is not None else "RC"
            # Show only RC/BT values, concise IMU, and IMU corrections
            corr_raw = telem.get("imu_correction_raw")
            corr_applied = telem.get("imu_correction_applied")
            corr_raw_str = f"{corr_raw:.0f}" if isinstance(corr_raw, (int, float)) else "-"
            corr_app_str = f"{corr_applied:.0f}" if isinstance(corr_applied, (int, float)) else "-"
            # Show BT values if available
            bt_display = "BT(external SPP)"
            if bt_override is not None:
                bt_display = f"BT(L={bt_override[0]:3d} R={bt_override[1]:3d})"

            # Obstacle / Follow Me info
            mode_str = telem.get("mode", "MANUAL")
            oa_scale = telem.get("obstacle_throttle_scale", 1.0)
            oa_dist = telem.get("obstacle_distance_m")
            oak_info = ""
            if oak_reader is not None:
                dist_str = f"{oa_dist:.2f}m" if oa_dist is not None else "?"
                oak_info = f"  OAK({dist_str} scl={oa_scale:.1f})"
                if isinstance(oak_camera_health, dict):
                    is_stale = bool(oak_camera_health.get("is_stale", False))
                    if oak_prev_stale is None:
                        oak_prev_stale = is_stale
                    elif oak_prev_stale != is_stale:
                        state = "STALE" if is_stale else "HEALTHY"
                        age_parts = []
                        for key in ("loop_age_s", "depth_age_s", "detections_age_s", "rgb_age_s"):
                            val = oak_camera_health.get(key)
                            if isinstance(val, (int, float)):
                                age_parts.append(f"{key}={val:.2f}")
                        print(f"\nOAK camera health transition -> {state} ({', '.join(age_parts)})")
                        if is_stale:
                            err_keys = (
                                "last_pipeline_error",
                                "last_depth_error",
                                "last_detection_error",
                                "last_rgb_error",
                                "last_imu_error",
                            )
                            errs = [oak_camera_health.get(k) for k in err_keys if oak_camera_health.get(k)]
                            if errs:
                                print(f"OAK last errors: {' | '.join(str(e) for e in errs)}")
                        # Structured mirror of the console transition line, so
                        # a health flap is visible in the JSON log even when
                        # nobody was watching the console at the time.
                        if log_fh is not None:
                            try:
                                log_fh.write(json.dumps({
                                    "type": "event",
                                    "event": "oak_health",
                                    "from": "STALE" if oak_prev_stale else "HEALTHY",
                                    "to": state,
                                    "ts": round(time.time(), 3),
                                }) + "\n")
                            except Exception:
                                pass
                        oak_prev_stale = is_stale
            mode_info = f"  [{mode_str}]" if mode_str != "MANUAL" else ""

            gps_info = ""
            if gps_reader is not None:
                if gps_reading is not None:
                    gps_info = f"  GPS(q{gps_reading.fix_quality} sat={gps_reading.satellites_used} dif={gps_reading.diff_age_s:.1f}s)"
                else:
                    gps_info = "  GPS(no fix)"

            # Heading-offset observability: always show GPS-derived IMU offset
            # so the aligner's state is visible in journalctl at a glance.
            _ho_deg = telem.get("heading_offset_deg")
            _ho_locked = telem.get("heading_offset_locked")
            _ho_frozen = telem.get("heading_offset_frozen")
            if _ho_deg is None:
                hdg_off_info = "  HDG_OFF(--)"
            else:
                state_tag = " F" if _ho_frozen else (" L" if _ho_locked else " -")
                hdg_off_info = f"  HDG_OFF({_ho_deg:+.1f}°{state_tag})"

            # BMS link dark: the charger inhibit fails open and the FET values
            # are stale. Shown only while dark, so the normal line is unchanged.
            bms_info = ""
            if bms_link is not None and bms_link.state == "dark":
                bms_info = f"  BMS(dark {(bms_link.dark_for_s or 0.0) / 60.0:.0f}m)"
            # Pack guard (VescCanDriver): shown only while it limits the drive.
            # LATCH = low-voltage claim; RESTRICTED = voltage not trusted (no
            # low-voltage claim); POST = MANUAL-only session after a disarm.
            _pg = telem.get("vesc_pack_guard")
            if isinstance(_pg, dict):
                _pg_v = _pg.get("voltage_v")
                _pg_vs = f"{_pg_v:.1f}V" if isinstance(_pg_v, (int, float)) else "?V"
                if _pg.get("latched"):
                    bms_info += f"  PACK(LATCH {_pg.get('reason')} {_pg_vs})"
                elif _pg.get("restricted"):
                    bms_info += f"  PACK(RESTRICTED {_pg.get('voltage_state')})"
                elif _pg.get("post_latch"):
                    bms_info += f"  PACK(POST-LATCH{' LIMP' if _pg.get('limp_active') else ''} {_pg_vs})"

            # In non-MANUAL modes, add nav_state + motor bytes so we can see
            # ALIGN/DRIVE transitions and whether pivot actually reaches motors.
            nav_info = ""
            if mode_str != "MANUAL":
                _ns = telem.get("nav_state")
                _ml = telem.get("motor_left_byte")
                _mr = telem.get("motor_right_byte")
                parts = []
                if _ns is not None:
                    parts.append(f"nav={_ns}")
                if _ml is not None and _mr is not None:
                    parts.append(f"mot(L={_ml} R={_mr})")
                if parts:
                    nav_info = "  " + " ".join(parts)

            line_cli = (
                f"{src} RC(ch1={s.ch1_us:4d} ch2={s.ch2_us:4d} ch3={s.ch3_us:4d} ch4={s.ch4_us:4d} ch5={s.ch5_us:4d}) "
                f"{bt_display}  "
                f"{imu_info}  corr_raw={corr_raw_str} corr_applied={corr_app_str}  "
                f"armed={'Y' if cmd.is_armed else 'N'} ev={len(events)}"
                f"{oak_info}{gps_info}{hdg_off_info}{nav_info}{mode_info}{bms_info}   "
            )
            if pid_debug:
                print(line_cli)
                pid_line = (
                    f"PID err={telem.get('pid_error_deg', 0.0):.1f} "
                    f"P={telem.get('pid_p', 0.0):.1f} "
                    f"I={telem.get('pid_i', 0.0):.1f} "
                    f"D={telem.get('pid_d', 0.0):.1f} "
                    f"yaw={(imu_status or {}).get('yaw_rate_dps', 0.0):.1f} "
                    f"int={(imu_status or {}).get('integral_error', 0.0):.1f}"
                )
                print(pid_line)
            else:
                # Under systemd, stdout is the journal: nothing overwrites the
                # \r, and flush=True makes every call its own journal entry
                # (~21 MB/h of "[blob data]" lines at loop rate for no
                # operational benefit). A real TTY still gets the familiar
                # overwritten status line at full rate.
                _is_tty = sys.stdout.isatty()
                if should_print_console_line(_is_tty, loop_now, _console_last_print_t):
                    _console_last_print_t = loop_now
                    if _is_tty:
                        print(line_cli, end="\r", flush=True)
                    else:
                        print(line_cli, flush=True)

            if vesc_telem_debug and (loop_now - _vesc_debug_last_t) >= 1.0:
                _vesc_debug_last_t = loop_now
                _vt = controller.get_vesc_telemetry()
                _l_rpm = _vt.get("left_rpm")
                _r_rpm = _vt.get("right_rpm")
                _spd = _vt.get("actual_speed_mps")
                _spd_str = f"{_spd:.3f} m/s" if _spd is not None else "n/a"
                _slip = telem.get("follow_me_slip_active", False)
                print(
                    f"\n[VESC] L={_l_rpm} RPM  R={_r_rpm} RPM  "
                    f"speed={_spd_str}  "
                    f"cmd_L={telem.get('motor_left_byte')} cmd_R={telem.get('motor_right_byte')}"
                    f"{'  SLIP!' if _slip else ''}"
                )

            # Structured JSON log for analysis (one line per tick when armed).
            # When disarmed (robot idle -- most of its uptime), drop to a
            # low-rate heartbeat + always-log-on-event to cut disk I/O.
            try:
                now_ts = time.time()
                _cur_tick_mode = telem.get("mode", "MANUAL")
                _cur_tick_charger_inhibit = telem.get("charger_inhibit", False)
                _mode_changed = (
                    _prev_tick_mode is not None and _cur_tick_mode != _prev_tick_mode
                )
                _charger_inhibit_changed = (
                    _prev_tick_charger_inhibit is not None
                    and _cur_tick_charger_inhibit != _prev_tick_charger_inhibit
                )
                _prev_tick_mode = _cur_tick_mode
                _prev_tick_charger_inhibit = _cur_tick_charger_inhibit
                if should_log_tick(
                    is_armed=cmd.is_armed,
                    now_ts=now_ts,
                    last_log_ts=last_log_ts,
                    log_interval_s=log_interval,
                    heartbeat_s=log_disarmed_heartbeat_s,
                    has_event=bool(events),
                    charger_inhibit_changed=_charger_inhibit_changed,
                    emergency_active=cmd.emergency_active,
                    mode_changed=_mode_changed,
                ):
                    last_log_ts = now_ts
                    _bms_state_for_log = bms_service.get_state() if bms_service is not None else None
                    _bms_charging_for_log = bms_service.is_charging() if bms_service is not None else None
                    _oak_animals_for_log = None
                    if oak_reader is not None:
                        try:
                            _det_cfg = getattr(config, "oak_detection", None)
                            _oak_animals_for_log = animal_log_entries(
                                oak_reader.get_all_detections(),
                                getattr(_det_cfg, "log_animal_class_ids", ()),
                            )
                        except Exception:
                            _oak_animals_for_log = None
                    # Bus peak-hold since the previous written line; the take
                    # resets the driver's window, so only this call site makes it.
                    _vesc_peaks_for_log = None
                    _take_peaks = getattr(motor_driver, "take_bus_peaks", None)
                    if callable(_take_peaks):
                        try:
                            _vesc_peaks_for_log = _take_peaks()
                        except Exception:
                            _vesc_peaks_for_log = None
                    _gps_gsv_for_log = None
                    if gps_reader is not None:
                        try:
                            _gps_gsv_for_log = gps_reader.get_gsv_summary()
                        except Exception:
                            _gps_gsv_for_log = None
                    log_obj = build_log_obj(
                        now_ts=now_ts,
                        src=src,
                        s=s,
                        bt_override=bt_override,
                        bt_age=bt_age,
                        imu_status=imu_status,
                        telem=telem,
                        oak_depth_stats=oak_depth_stats,
                        oak_persons=oak_persons,
                        gps_reading=gps_reading,
                        bms_state=_bms_state_for_log,
                        bms_charging=_bms_charging_for_log,
                        recording_state=(oak_recorder.recording_state if oak_recorder is not None else None),
                        recording_video=(oak_recorder.video_stats() if oak_recorder is not None else None),
                        cmd=cmd,
                        loop_dt_ms=loop_dt_ms,
                        imu_dt_ms=imu_dt_ms,
                        imu_motion_witness_still=imu_motion_witness_still,
                        events=events,
                        oak_camera_health=oak_camera_health,
                        oak_animals=_oak_animals_for_log,
                        vesc_bus_peaks=_vesc_peaks_for_log,
                        bms_link=bms_link,
                        gps_gsv=_gps_gsv_for_log,
                    )
                    # Gate pass status while a request, watch or pass is on.
                    _gp_status = telem.get("gate_pass")
                    if isinstance(_gp_status, dict) and (
                        _gp_status.get("state") not in (None, "IDLE") or _gp_status.get("warming")
                    ):
                        log_obj["gate_pass"] = _gp_status
                    line = json.dumps(log_obj)
                    # Do not print structured JSON to console; keep file logging only
                    if log_fh is not None:
                        try:
                            log_fh.write(line + "\n")
                        except Exception as e:
                            # Print the error once to avoid flooding
                            try:
                                if '_log_write_error_reported' not in locals() or not _log_write_error_reported:
                                    print(f"Log write error: {e}")
                                    _log_write_error_reported = True
                            except Exception:
                                pass
            except Exception:
                pass

            # Slow (1 Hz) diagnostics line: imu_pipeline / oak_camera_health /
            # OAK chip temperature. These change over seconds, not ticks --
            # imu_pipeline alone cost ~1.5 KB/line at the armed 10 Hz rate for
            # no benefit -- so they get one line per second, armed or not,
            # instead of riding the per-tick line above.
            try:
                if should_write_slow_line(loop_now, _last_slow_write_t):
                    _last_slow_write_t = loop_now
                    imu_pipeline = None
                    if oak_reader is not None:
                        imu_pipeline = {"metrics_available": False}
                        if oak_imu_metrics_getter is not None:
                            try:
                                imu_metrics = oak_imu_metrics_getter()
                                if isinstance(imu_metrics, dict):
                                    imu_pipeline["metrics_available"] = True
                                    imu_pipeline.update(imu_metrics)
                                elif hasattr(imu_metrics, "__dict__"):
                                    imu_pipeline["metrics_available"] = True
                                    imu_pipeline.update(vars(imu_metrics))
                            except Exception:
                                pass
                    _chip_temp_c = (
                        oak_camera_health.get("chip_temp_c")
                        if isinstance(oak_camera_health, dict) else None
                    )
                    _gps_health = None
                    if gps_reader is not None:
                        try:
                            _gps_health = gps_reader.get_health()
                        except Exception:
                            _gps_health = None
                    _host_health = None
                    try:
                        if _host_health_sampler is None:
                            _host_health_sampler = HostHealthSampler()
                        _host_health = _host_health_sampler.sample()
                    except Exception:
                        _host_health = None
                    slow_obj = build_slow_obj(
                        now_ts=time.time(),
                        imu_pipeline=imu_pipeline,
                        oak_camera_health=oak_camera_health,
                        chip_temp_c=_chip_temp_c,
                        gps_health=_gps_health,
                        host_health=_host_health,
                    )
                    if log_fh is not None:
                        try:
                            log_fh.write(json.dumps(slow_obj) + "\n")
                        except Exception:
                            pass
            except Exception:
                pass

            # High-rate PID CSV row (every tick, no throttling)
            try:
                if pid_csv_fh is not None:
                    if pid_csv_t0 is None:
                        pid_csv_t0 = loop_now
                    t_ms = int(round((loop_now - pid_csv_t0) * 1000))
                    _imu = imu_status or {}
                    pid_csv_fh.write(
                        f"{t_ms},"
                        f"{_imu.get('heading_deg', 0.0):.2f},"
                        f"{_imu.get('target_heading_deg', 0.0):.2f},"
                        f"{telem.get('pid_error_deg', 0.0):.3f},"
                        f"{_imu.get('yaw_rate_dps', 0.0):.2f},"
                        f"{_imu.get('roll_deg', 0.0):.2f},"
                        f"{_imu.get('pitch_deg', 0.0):.2f},"
                        f"{telem.get('pid_p', 0.0):.3f},"
                        f"{telem.get('pid_i', 0.0):.3f},"
                        f"{telem.get('pid_d', 0.0):.3f},"
                        f"{telem.get('imu_correction_raw', '')!s},"
                        f"{telem.get('imu_correction_applied', '')!s},"
                        f"{_imu.get('integral_error', 0.0):.3f},"
                        f"{telem.get('steering_input', 0.0):.4f},"
                        f"{telem.get('correction_blend', '')!s},"
                        f"{cmd.left_byte},{cmd.right_byte},"
                        f"{s.ch1_us},{s.ch2_us},"
                        f"{1 if cmd.is_armed else 0},"
                        f"{1 if telem.get('straight_intent') else 0},"
                        f"{loop_dt_ms},"
                        f"{telem.get('mode', 'MANUAL')},"
                        f"{1 if telem.get('follow_me_tracking') else 0},"
                        f"{telem.get('follow_me_target_z_m', '')!s},"
                        f"{telem.get('follow_me_target_x_m', '')!s},"
                        f"{telem.get('follow_me_distance_error_m', '')!s},"
                        f"{telem.get('follow_me_speed_offset', '')!s},"
                        f"{telem.get('follow_me_steer_offset', '')!s},"
                        f"{telem.get('follow_me_num_detections', 0)},"
                        f"{telem.get('follow_me_target_confidence', '')!s},"
                        f"{telem.get('obstacle_distance_m', '')!s},"
                        f"{telem.get('obstacle_throttle_scale', '')!s}\n"
                    )
            except Exception:
                pass

            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        try:
            if motor_driver is not None:
                motor_driver.stop()
                shutdown_fn = getattr(motor_driver, "shutdown", None)
                if callable(shutdown_fn):
                    shutdown_fn()
        except Exception:
            pass
        try:
            if oak_recorder is not None:
                oak_recorder.stop()
        except Exception:
            pass
        try:
            if pose_worker is not None:
                pose_worker.stop()
        except Exception:
            pass
        try:
            if oak_reader is not None:
                oak_reader.stop()
        except Exception:
            pass
        try:
            if gps_reader is not None:
                gps_reader.stop()
        except Exception:
            pass
        try:
            if charge_manager is not None:
                charge_manager.stop()
        except Exception:
            pass
        try:
            if bms_service is not None:
                bms_service.stop()
        except Exception:
            pass
        try:
            if bt_server is not None:  # Only stop if bt_server was created
                bt_server.stop()
        except Exception:
            pass
        rc_reader.stop()
        try:
            if pid_csv_fh is not None:
                pid_csv_fh.flush()
                pid_csv_fh.close()
        except Exception:
            pass
        try:
            if log_fh is not None:
                log_fh.flush()
                log_fh.close()
        except Exception:
            pass
        # On exit, run compact PID analyzer if debugging was enabled
        try:
            if 'pid_debug' in locals() and pid_debug:
                tools_analyzer = Path(__file__).resolve().parents[2] / "tools" / "pid_log_analyzer.py"
                if tools_analyzer.exists():
                    # Prefer the exact run log we just wrote
                    target_log = log_path if 'log_path' in locals() else (Path(__file__).resolve().parents[2] / "logs" / "latest.log")
                    if target_log and target_log.exists():
                        subprocess.run(
                            [sys.executable, str(tools_analyzer), "--log", str(target_log)],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            check=False,
                            timeout=15,
                        )
        except Exception:
            # Never let analysis interfere with shutdown
            pass
    return restart_exit_code


if __name__ == "__main__":
    # Singleton lock to prevent multiple instances
    lock_file = Path("/tmp/wall_e_mini_main.lock")
    _lock_fh = None
    try:
        _lock_fh = open(lock_file, "w")
        fcntl.flock(_lock_fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            _lock_fh.truncate(0)
            _lock_fh.write(str(os.getpid()))
            _lock_fh.flush()
        except Exception:
            pass
    except BlockingIOError:
        print("Another WALL-E Mini control app instance is already running. Exiting.")
        sys.exit(1)
    except Exception:
        # If locking fails for unexpected reasons, proceed without blocking to avoid false negatives
        _lock_fh = None

    _exit_code = 0
    try:
        _exit_code = int(run() or 0)
    except BaseException:
        # A SIGTERM/KeyboardInterrupt in the cleanup must not cancel a
        # self-restart already decided; anything else propagates as before.
        if not _self_restart_exit_code:
            raise
    finally:
        try:
            if _lock_fh is not None:
                fcntl.flock(_lock_fh, fcntl.LOCK_UN)
                _lock_fh.close()
        except Exception:
            pass
    _exit_code = _exit_code or _self_restart_exit_code
    if _exit_code:
        # Self-restart (OAK vision worker hung inside depthai). The stuck
        # thread cannot be joined, and depthai's C++ teardown at interpreter
        # exit could block on the same deadlock, so leave without it: flush
        # what we can and _exit so systemd (Restart=on-failure) starts a
        # fresh process.
        try:
            sys.stdout.flush()
            sys.stderr.flush()
        except Exception:
            pass
        os._exit(_exit_code)
