"""
IMU-based steering compensation for WALL-E Mini robot.

This module implements a PID controller that uses IMU data to:
1. Compensate for bumps and terrain variations that cause unintended turning
2. Maintain straight-line travel when no steering input is given
3. Provide smooth corrections for external disturbances
"""

import logging
import math
import time
from dataclasses import dataclass
from typing import Optional, Protocol, runtime_checkable
from threading import RLock
import sys
from pathlib import Path

# Add parent directory to path for config import
sys.path.append(str(Path(__file__).resolve().parents[2]))

from config import ImuSteeringConfig

# The app installs no logging handler, so INFO is dropped: anything that must be
# visible in journalctl is logged at WARNING.
logger = logging.getLogger(__name__)

# A dead IMU is retried this often instead of staying dead for the session.
IMU_RECOVERY_RETRY_S = 5.0

# Longest step one update() adds to the MANUAL capture wait
# (ImuSteeringConfig.manual_capture_max_wait_s). The controller's dt spans
# the whole time since the last update, e.g. a FOLLOW_ME session.
CAPTURE_WAIT_MAX_STEP_S = 0.1


@runtime_checkable
class ImuReaderLike(Protocol):
    """Any object that provides read(), calibrate_gyro(), and use_mag."""
    use_mag: bool
    def read(self) -> dict: ...
    def calibrate_gyro(self, duration_s: float = ...) -> tuple: ...


class _LockedRLock:
    """Wrapper around :class:`threading.RLock` providing ``locked()``."""

    def __init__(self) -> None:
        self._lock = RLock()

    # Context manager support
    def __enter__(self) -> "_LockedRLock":
        self._lock.acquire()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:  # type: ignore[override]
        self._lock.release()

    # Lock interface
    def acquire(self, *args, **kwargs):  # type: ignore[override]
        return self._lock.acquire(*args, **kwargs)

    def release(self) -> None:  # type: ignore[override]
        self._lock.release()

    def locked(self) -> bool:
        """Return True if the lock is held by the current thread."""
        # Some Python versions expose ``_is_owned`` instead of ``locked``
        owned = getattr(self._lock, "_is_owned", None)
        if owned is not None:
            return owned()
        return self._lock.locked()


@dataclass
class ImuSteeringState:
    """Current state of IMU steering compensation."""
    
    # IMU data
    heading_deg: float = 0.0
    yaw_rate_dps: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    
    # Control state
    target_heading_deg: float = 0.0
    last_steering_input: float = 0.0  # -1.0 to 1.0, where 0.0 is neutral
    last_update_time: float = 0.0

    # PID state
    integral_error: float = 0.0

    # Last computed PID terms for debugging/telemetry
    pid_error_deg: float = 0.0
    pid_p: float = 0.0
    pid_i: float = 0.0
    pid_d: float = 0.0
    pid_correction: float = 0.0

    # Status
    is_calibrated: bool = False
    is_available: bool = False
    error_count: int = 0
    # True when the last correction hit the max_correction clamp (anti-windup
    # gate for the integral term). Surfaced to telemetry so a saturated loop
    # is visible without cross-referencing correction_raw vs max_correction.
    saturated: bool = False
    # True while the reader reports its heading stale (see
    # _reading_is_stale). No correction is computed from it then.
    heading_stale: bool = False


def _reading_is_stale(data) -> bool:
    """True when a read() result says its heading is frozen on old data.

    OakImuReader reports ``integrate_status`` "stale" when its newest sample
    is older than its stale age (0.5 s): it then freezes the heading and
    reports a yaw rate of 0. An infinite ``sample_age_s`` means no sample
    has ever arrived. ``integrate_status`` "uncalibrated" (2026-11-25): the
    boot gyro calibration saw no sample and the bias is not measured yet
    (OakImuReader deferred calibration), so the heading drifts at the raw
    bias rate. A reader without these fields (the external I2C ImuReader)
    is never treated as stale here.
    """
    if not isinstance(data, dict):
        return False
    if data.get("integrate_status") in ("stale", "uncalibrated"):
        return True
    age = data.get("sample_age_s")
    if isinstance(age, bool) or not isinstance(age, (int, float)):
        return False
    return not math.isfinite(float(age))


class ImuSteeringCompensator:
    """
    PID-based steering compensator using IMU data.
    
    The compensator works by:
    1. Detecting when the robot is turning unintentionally (yaw rate)
    2. Maintaining a target heading when no steering input is given
    3. Applying proportional corrections based on heading error
    4. Using integral term to correct for systematic drift
    5. Using derivative term to dampen oscillations

    A `threading.RLock` protects shared state, enabling safe re-entrant
    access when multiple methods need to hold the lock simultaneously.
    """
    
    def __init__(self, config: ImuSteeringConfig, imu_reader: Optional[ImuReaderLike] = None):
        self.config = config
        self.imu_reader = imu_reader
        self.state = ImuSteeringState()
        # Reentrant lock allows nested acquisition when methods call each other
        self.lock = _LockedRLock()
        # Tracks when we entered neutral steering to manage target updates
        # (monotonic timestamp)
        self._neutral_since: Optional[float] = None

        # Track last PID computation for external inspection
        self._last_pid = {
            "error_deg": 0.0,
            "p_term": 0.0,
            "i_term": 0.0,
            "d_term": 0.0,
            "correction": 0.0,
        }
        self._yaw_rate_ema: Optional[float] = None
        # Track saturation from previous iteration to apply simple anti-windup
        self._last_saturated: bool = False
        # Last initialization / recovery failure, surfaced to startup logging so
        # "IMU steering enabled" is never printed over a dead IMU.
        self.init_error: Optional[str] = None
        self._last_recovery_attempt_s: Optional[float] = None
        # Age of the IMU sample returned by the last good read (the reader's
        # 'sample_age_s'; OakImuReader reports it). None when the reader does
        # not report one. Read by heading_age_s().
        self._last_sample_age_s: Optional[float] = None
        # Stale-heading episodes (2026-11-06: the OAK IMU stream stopped for
        # 38.8 h and the hold kept steering from the frozen heading).
        self._stale_episodes: int = 0
        # MANUAL: a target capture that waits for the rotation to stop
        # (config manual_capture_max_yaw_rate_dps). None = no capture is
        # waiting; otherwise the seconds waited so far. Control thread only.
        # While a capture waits, target_heading_deg is still the OLD target
        # (from before the turn) and must never reach the PID: every path
        # that ends the wait either captures the current heading or is
        # followed by a capture before the next PID tick.
        self._capture_pending_s: Optional[float] = None
        # Direction of the rotation the wait started on (+1 / -1). A yaw
        # rate of the other sign means that rotation has stopped.
        self._capture_wait_sign: float = 0.0

        # Initialize IMU if provided
        if self.imu_reader is not None:
            self._initialize_imu()
    
    def _initialize_imu(self) -> None:
        """Initialize and calibrate the IMU."""
        try:
            if self.imu_reader is None:
                return
                
            # Try to calibrate gyroscope
            self.imu_reader.calibrate_gyro(duration_s=min(3.0, self.config.calibration_timeout_s))
            
            # Try to calibrate magnetometer unless a calibration file already exists
            if getattr(self.imu_reader, 'use_mag', True):
                try:
                    cal_path = getattr(self.imu_reader, 'calibration_path', None)
                    from pathlib import Path as _P
                    if not cal_path or not _P(cal_path).exists():
                        self.imu_reader.calibrate_mag_hard_iron(duration_s=min(5.0, self.config.calibration_timeout_s))
                except Exception:
                    # On any unexpected issue checking the path, fall back to a short calibration
                    self.imu_reader.calibrate_mag_hard_iron(duration_s=min(5.0, self.config.calibration_timeout_s))
            
            # Read initial heading
            data = self.imu_reader.read()
            with self.lock:
                self.state.heading_deg = data['heading_deg']
                self.state.target_heading_deg = data['heading_deg']
                self.state.is_calibrated = True
                self.state.is_available = True
                self.state.last_update_time = time.monotonic()
                self._note_sample_age(data)
                self.init_error = None

        except Exception as exc:
            # WARNING with the traceback, not a bare print: a bare
            # "IMU initialization failed" told us nothing about why, and main.py
            # printed "IMU steering compensation enabled" right after it.
            self.init_error = f"{type(exc).__name__}: {exc}"
            logger.warning("IMU steering initialization failed", exc_info=True)
            with self.lock:
                self.state.is_available = False
                self.state.is_calibrated = False

    def _try_recover_imu(self) -> bool:
        """Retry a dead IMU at most every IMU_RECOVERY_RETRY_S. Returns availability.

        Before this, eleven consecutive read errors latched is_available=False
        for the rest of the session, so a transient USB drop (the OAK supervisor
        reconnects on its own) permanently disabled heading hold.
        """
        if self.state.is_available:
            return True
        if self.imu_reader is None:
            return False
        now = time.monotonic()
        last = self._last_recovery_attempt_s
        if last is not None and (now - last) < IMU_RECOVERY_RETRY_S:
            return False
        self._last_recovery_attempt_s = now
        try:
            data = self.imu_reader.read()
            with self.lock:
                self.state.heading_deg = data['heading_deg']
                self.state.target_heading_deg = data['heading_deg']
                self.state.is_available = True
                self.state.error_count = 0
                self.state.last_update_time = now
                self._yaw_rate_ema = None  # nothing from before the outage
                self._note_sample_age(data)
            self.init_error = None
            logger.warning("IMU steering recovered: reads are succeeding again")
            return True
        except Exception as exc:
            self.init_error = f"{type(exc).__name__}: {exc}"
            return False


    def update(
        self,
        steering_input: float,
        dt: float,
        defer_capture_while_rotating: bool = False,
    ) -> Optional[float]:
        """
        Update IMU state and compute steering compensation.

        Args:
            steering_input: Current steering input from RC/BT (-1.0 to 1.0, 0.0 = neutral)
            dt: Time delta in seconds since the previous update.
                Must be positive; non-positive values skip compensation.
            defer_capture_while_rotating: MANUAL passes True. A return to
                neutral while the robot still rotates faster than
                ``manual_capture_max_yaw_rate_dps`` does not capture the
                target yet: the hold gives yaw-rate damping only until the
                rotation has stopped (or ``manual_capture_max_wait_s`` has
                passed), then captures. False (WAYPOINT_NAV, every other
                caller): the capture is immediate, as it always was.

        Returns:
            Steering correction in byte units (-max_correction to +max_correction),
            or None if IMU is not available or compensation is disabled
        """
        if not self.config.enabled:
            return None

        if not self.state.is_available and not self._try_recover_imu():
            return None

        if dt <= 0.0:
            return None
            
        try:
            # Update IMU data
            if self.imu_reader is not None:
                data = self.imu_reader.read()
                with self.lock:
                    self.state.heading_deg = data['heading_deg']
                    self.state.yaw_rate_dps = data['gz_dps']  # Use gyroscope z-axis for yaw rate
                    self.state.roll_deg = data['roll_deg']
                    self.state.pitch_deg = data['pitch_deg']
                    self.state.last_update_time = time.monotonic()
                    self._note_sample_age(data)
                    # Reset error counter after a successful read
                    self.state.error_count = 0
            
            defer = bool(defer_capture_while_rotating)
            if not defer and self._capture_pending_s is not None:
                # Only MANUAL defers. A wait left over from MANUAL (mode
                # change during the coast) ends here WITH a capture: the
                # target is still the heading from before the turn, and a
                # PID tick on it would be a pull of up to max_correction
                # (Grok review db9763a5, 2026-11-30). WAYPOINT_NAV DRIVE
                # never comes here with a wait: set_target_heading, which
                # it calls first in the tick, has already ended it.
                with self.lock:
                    self._capture_target(False)

            # Determine neutral vs active steering with hysteresis
            neutral_enter = getattr(self.config, 'steering_neutral_enter', 0.10)
            neutral_exit = getattr(self.config, 'steering_neutral_exit', 0.10)
            last = self.state.last_steering_input
            # If we were neutral, remain neutral until we exceed the exit threshold.
            # If we were not neutral, only enter neutral when we are below the tighter enter threshold.
            was_neutral = abs(last) < neutral_enter
            if was_neutral:
                is_neutral = abs(steering_input) < neutral_exit
            else:
                is_neutral = abs(steering_input) < neutral_enter

            # On transition to non-neutral, reset integral and clear neutral timer
            if not is_neutral and was_neutral:
                with self.lock:
                    self.state.integral_error = 0.0
                self._neutral_since = None
            if not is_neutral:
                # The operator steers: a waiting capture is dropped. The
                # next return to neutral asks again.
                self._capture_pending_s = None
                # No hold runs while steering, so the D-term filter is not
                # fed. Clear it: the next hold starts it from the rate then,
                # not from the rate frozen before the turn (2026-12-08).
                with self.lock:
                    self._yaw_rate_ema = None

            # On entering neutral, capture timestamp and optionally dwell before locking target
            if is_neutral and not was_neutral:
                self._neutral_since = time.monotonic()
                dwell = getattr(self.config, 'neutral_dwell_s', 0.0)
                if dwell <= 0.0:
                    with self.lock:
                        self._capture_target(defer)

            self.state.last_steering_input = steering_input

            # A stale heading is frozen on old data (2026-11-06: 38.8 h). A
            # correction from it is a constant push that nothing can null,
            # up to max_correction. Return none; _note_sample_age re-captures
            # the target when fresh samples resume.
            # A waiting capture stays waiting through a stale episode (short
            # drops come every few seconds): the stale -> fresh edge
            # re-captures the target, and the wait then goes on until the
            # rotation has stopped.
            if self.state.heading_stale:
                with self.lock:
                    self._last_pid = {k: 0.0 for k in self._last_pid}
                return None

            # Compute compensation only when near neutral steering
            if is_neutral:
                # If a dwell was requested, lock heading after dwell time passes
                dwell = getattr(self.config, 'neutral_dwell_s', 0.0)
                if dwell > 0.0 and self._neutral_since is not None:
                    if (time.monotonic() - self._neutral_since) >= dwell:
                        with self.lock:
                            self._capture_target(defer)
                        self._neutral_since = None
                # A capture that waits for the rotation to stop: until then
                # no target exists, so the hold gives yaw-rate damping only.
                rate_only = False
                if self._capture_pending_s is not None:
                    # One late tick must not use up the whole wait.
                    self._capture_pending_s += min(dt, CAPTURE_WAIT_MAX_STEP_S)
                    max_wait = float(getattr(self.config, 'manual_capture_max_wait_s', 1.0))
                    with self.lock:
                        if (
                            not self._still_rotating()
                            or self._rotation_reversed()
                            or self._capture_pending_s >= max_wait
                        ):
                            self._capture_target(False)
                        else:
                            rate_only = True
                with self.lock:
                    correction = self._compute_heading_hold_correction(dt, rate_only=rate_only)
                # Honor optional config inversion for steering output
                if correction is not None and getattr(self.config, 'invert_output', False):
                    correction = -correction
                return correction
            else:
                return None
                
        except Exception as exc:
            self.state.error_count += 1
            if self.state.error_count > 10:
                self.init_error = f"{type(exc).__name__}: {exc}"
                with self.lock:
                    self.state.is_available = False
                # Let _try_recover_imu fire on the next call rather than after
                # another full retry interval.
                self._last_recovery_attempt_s = None
                logger.warning(
                    "IMU steering disabled after %d consecutive read errors; "
                    "will retry every %.0fs",
                    self.state.error_count, IMU_RECOVERY_RETRY_S,
                )
            return None
    
    def _still_rotating(self) -> bool:
        """True when the yaw rate is above the MANUAL capture limit.

        A limit of 0 (or less) switches the wait off. A yaw rate that is
        not a finite number never counts as rotating (capture at once).
        """
        limit = float(getattr(self.config, 'manual_capture_max_yaw_rate_dps', 0.0))
        if limit <= 0.0:
            return False
        try:
            rate = abs(float(self.state.yaw_rate_dps))
        except (TypeError, ValueError):
            return False
        return math.isfinite(rate) and rate > limit

    def _rotation_reversed(self) -> bool:
        """True when the yaw rate has the opposite sign to the rotation the
        wait started on: that rotation has stopped, whatever the rate is
        now. The damping then never works against a reversed rotation
        without a target (Grok review db9763a5, 2026-11-30)."""
        try:
            rate = float(self.state.yaw_rate_dps)
        except (TypeError, ValueError):
            return False
        return self._capture_wait_sign * rate < 0.0

    def _capture_target(self, defer_while_rotating: bool) -> bool:
        """Capture the hold target from the current heading, or start the
        wait for the rotation to stop. The caller holds the lock.

        Returns True when the target was captured. With
        ``defer_while_rotating`` and the robot still rotating, nothing is
        captured: ``update`` captures later (see ``_capture_pending_s``). A
        wait that already runs keeps its elapsed time. A stale heading
        (frozen, yaw rate reported as 0) says nothing about the rotation,
        so it starts the wait too; the stale -> fresh edge sets the target.
        """
        if defer_while_rotating and (self.state.heading_stale or self._still_rotating()):
            if self._capture_pending_s is None:
                self._capture_pending_s = 0.0
                rate = self.state.yaw_rate_dps
                self._capture_wait_sign = 1.0 if rate > 0 else (-1.0 if rate < 0 else 0.0)
                # Nothing of the old target's integral survives the wait.
                self.state.integral_error = 0.0
            return False
        self.state.target_heading_deg = self.state.heading_deg
        self.state.integral_error = 0.0
        self._capture_pending_s = None
        self._capture_wait_sign = 0.0
        # A new hold starts the D-term filter from the raw rate. The phone
        # and FOLLOW_ME paths capture here every tick without a hold tick,
        # so a value from before them would otherwise come back (Opus
        # review, 2026-12-08). set_target_heading (WAYPOINT_NAV, every
        # tick) does not come here and keeps its filter.
        self._yaw_rate_ema = None
        return True

    @property
    def capture_pending(self) -> bool:
        """True while a MANUAL target capture waits for the rotation to stop."""
        return self._capture_pending_s is not None

    def _compute_heading_hold_correction(self, dt: float, rate_only: bool = False) -> float:
        """Compute PID-based heading hold correction.

        ``rate_only``: the target is not captured yet (the robot still
        rotates after a turn). The heading error counts as zero and the
        integral is not touched, so only the yaw-rate damping (the D-term)
        is left. It opposes the rotation; it never drives toward a heading.
        """
        assert self.lock.locked()
        with self.lock:
            # Compute heading error (normalized to [-180, 180])
            error_deg = self.state.target_heading_deg - self.state.heading_deg
            while error_deg > 180:
                error_deg -= 360
            while error_deg < -180:
                error_deg += 360
            if rate_only:
                error_deg = 0.0

            # Integral term (with anti-windup) -- update only when not saturated
            # to prevent integral windup during output clamping.
            if not self._last_saturated and not rate_only:
                self.state.integral_error += error_deg * dt
            self.state.integral_error = max(-self.config.max_integral,
                                         min(self.config.max_integral, self.state.integral_error))

            # Apply deadband to the proportional term only.  This allows the
            # integral accumulator above to remove minor biases even when the
            # instantaneous heading error is within the deadband.
            p_error = 0.0 if abs(error_deg) < self.config.deadband_deg else error_deg

            # PID control
            # Proportional term
            p_term = self.config.kp * p_error

            # Integral term
            i_term = 0.0 if rate_only else self.config.ki * self.state.integral_error
            
            # Derivative term (yaw rate damping). dterm_ema_alpha low-passes
            # the yaw rate; alpha is the weight of the OLD value (config.py).
            d_yaw = self.state.yaw_rate_dps
            alpha_d = float(getattr(self.config, "dterm_ema_alpha", 0.0))
            if rate_only:
                # The capture wait decides on the RAW rate (_still_rotating,
                # _rotation_reversed), so its damping uses the raw rate too.
                # A filtered rate lags: at the capture it would still push
                # against a rotation that has ended, and after a reversal it
                # would push with the new rotation (Grok, 2026-12-08). The
                # hold after the capture starts the filter from the raw rate.
                self._yaw_rate_ema = None
            elif 0.0 < alpha_d < 1.0:
                if self._yaw_rate_ema is None:
                    self._yaw_rate_ema = d_yaw
                else:
                    self._yaw_rate_ema = alpha_d * self._yaw_rate_ema + (1.0 - alpha_d) * d_yaw
                d_yaw = self._yaw_rate_ema
            d_term = -self.config.kd * d_yaw
            
            # Combine terms (raw before clamp)
            raw = p_term + i_term + d_term

            # Clamp to maximum correction
            max_corr = float(self.config.max_correction)
            correction = max(-max_corr, min(max_corr, raw))

            # Update saturation flag for next iteration's anti-windup
            # Rate-only ticks have no integral to protect; the first tick
            # after the capture integrates normally.
            self._last_saturated = (not rate_only) and (
                (correction != raw) or (abs(raw) >= max_corr)
            )

            # Store last PID components for debugging/telemetry
            self._last_pid = {
                "error_deg": error_deg,
                "p_term": p_term,
                "i_term": i_term,
                "d_term": d_term,
                "correction": correction,
            }

            return correction
    
    def get_status(self) -> ImuSteeringState:
        """Get current IMU steering state."""
        with self.lock:
            return ImuSteeringState(
                heading_deg=self.state.heading_deg,
                yaw_rate_dps=self.state.yaw_rate_dps,
                roll_deg=self.state.roll_deg,
                pitch_deg=self.state.pitch_deg,
                target_heading_deg=self.state.target_heading_deg,
                last_steering_input=self.state.last_steering_input,
                last_update_time=self.state.last_update_time,
                integral_error=self.state.integral_error,
                pid_error_deg=self._last_pid.get("error_deg", 0.0),
                pid_p=self._last_pid.get("p_term", 0.0),
                pid_i=self._last_pid.get("i_term", 0.0),
                pid_d=self._last_pid.get("d_term", 0.0),
                pid_correction=self._last_pid.get("correction", 0.0),
                is_calibrated=self.state.is_calibrated,
                is_available=self.state.is_available,
                error_count=self.state.error_count,
                saturated=self._last_saturated,
                heading_stale=self.state.heading_stale,
            )
    
    def _note_sample_age(self, data) -> None:
        """Remember the sample age the reader reported with this read.

        Also tracks stale-heading episodes. Every read path calls this right
        after it stores the new heading (caller holds the lock), so the
        stale -> fresh edge is seen by whichever call reads first.

        While stale, nothing computed from the frozen heading is kept: the
        integral, the D-term filter and the anti-windup flag are cleared.
        On the first fresh read after a stale episode the hold target is
        captured once from the current heading, the same capture the hold
        does on a return to neutral. The heading may have moved while it was
        frozen (rotation the IMU never delivered), and a camera session
        rebuild bumps the yaw generation, so the old target would turn into
        a step. Never re-applied on later ticks.
        """
        age = data.get("sample_age_s") if isinstance(data, dict) else None
        if isinstance(age, bool) or not isinstance(age, (int, float)):
            self._last_sample_age_s = None
        else:
            self._last_sample_age_s = float(age)
        if isinstance(data, dict) and data.get("integrate_status") == "uncalibrated":
            # Fresh samples, unmeasured bias: heading_age_s() reads inf, so
            # the WAYPOINT_NAV heading guard refuses it (2026-11-25).
            self._last_sample_age_s = float("inf")
        stale = _reading_is_stale(data)
        was_stale = self.state.heading_stale
        if stale or was_stale:
            self.state.integral_error = 0.0
            self._yaw_rate_ema = None
            self._last_saturated = False
        # No journal line here: OakImuReader already warns at each stale
        # episode, and short drops can come every few seconds (2026-10-22).
        if stale and not was_stale:
            self._stale_episodes += 1
        elif was_stale and not stale:
            # A capture that waits (MANUAL, rotation not stopped) keeps
            # waiting; with this target it can do no harm meanwhile.
            self.state.target_heading_deg = self.state.heading_deg
        self.state.heading_stale = stale

    def heading_age_s(self, now_s: Optional[float] = None) -> float:
        """How old the heading is, in seconds, on the monotonic clock.

        Time since the last good IMU read plus the age of the sample that
        read returned (when the reader reports one). ``inf`` when the IMU
        is not available, was never read, or any part is negative or not
        finite. Read by the WAYPOINT_NAV heading guard in the controller.
        """
        now = time.monotonic() if now_s is None else float(now_s)
        with self.lock:
            available = bool(self.state.is_available)
            last = float(self.state.last_update_time)
            sample_age = self._last_sample_age_s
        if not available or last <= 0.0:
            return float("inf")
        age = now - last
        if sample_age is not None:
            age += sample_age
            if not math.isfinite(sample_age) or sample_age < 0.0:
                return float("inf")
        if not math.isfinite(age) or age < 0.0:
            return float("inf")
        return age

    def get_heading_deg(self) -> float:
        """Read IMU and return current heading without running PID.

        For use in FOLLOW_ME mode where heading is needed for dead-reckoning
        odometry but the PID should not run (robot intentionally changes heading
        to track a person).  Zeroes _last_pid so telemetry shows 0 in FM mode.

        All state fields (heading, yaw_rate, roll, pitch, timestamp, error_count)
        are updated on every call so the AHRS library receives its normal cadence
        of read() calls and heading quality does not degrade over time.
        """
        if self.imu_reader is not None and not self.state.is_available:
            self._try_recover_imu()
        if self.imu_reader is not None and self.state.is_available:
            try:
                data = self.imu_reader.read()
                with self.lock:
                    self.state.heading_deg = data['heading_deg']
                    self.state.yaw_rate_dps = data['gz_dps']
                    # Also update roll/pitch so full state stays in sync with update()
                    self.state.roll_deg = data.get('roll_deg', self.state.roll_deg)
                    self.state.pitch_deg = data.get('pitch_deg', self.state.pitch_deg)
                    self.state.last_update_time = time.monotonic()
                    self._note_sample_age(data)
                    self.state.error_count = 0
            except Exception:
                self.state.error_count += 1
        # Zero PID debug fields so FM-mode telemetry doesn't show stale corrections
        self._last_pid = {k: 0.0 for k in self._last_pid}
        return self.state.heading_deg

    def reset_target_heading(self, defer_while_rotating: bool = False) -> None:
        """Reset target heading to current heading.

        ``defer_while_rotating`` (MANUAL straight-drive entry): while the
        robot still rotates, the capture waits as in ``update``. Every
        other caller captures at once, which also ends a waiting capture.
        """
        with self.lock:
            self._capture_target(bool(defer_while_rotating))
    
    def set_target_heading(self, heading_deg: float, reset_integral_jump_deg: float = 30.0) -> None:
        """Set a specific target heading.

        Only resets the integral accumulator when the target shifts by more than
        ``reset_integral_jump_deg`` (shortest-arc). Small target updates (e.g.
        every control cycle during waypoint nav) preserve integral state so the
        PID can still wash out steady-state bias.
        """
        with self.lock:
            prev = self.state.target_heading_deg
            diff = ((heading_deg - prev + 180.0) % 360.0) - 180.0
            self.state.target_heading_deg = heading_deg
            # An explicit target wins over a capture that still waits.
            self._capture_pending_s = None
            self._capture_wait_sign = 0.0
            if abs(diff) >= reset_integral_jump_deg:
                self.state.integral_error = 0.0
