"""The heading hold's D term must not pass gyro noise to the tracks (2026-12-08).

Kevin: the RC drive is not smooth, the phone drive is. The logs of
2026-12-05 to 12-08 showed why: on straight RC driving the D term
(-kd * yaw rate) followed tick-to-tick gyro noise, because
``dterm_ema_alpha`` 0.3 filtered almost nothing (alpha is the weight of
the OLD value). The phone path has no heading hold. Now 0.9, about 0.2 s at
the 22 ms control loop and 0.34 s at 36 ms (p90).

The filter runs only in the hold after a capture. The MANUAL capture wait
after a turn keeps the raw rate (Grok review 2026-12-08: a lagging filter
would push on after the rotation stopped, and with a reversed rotation).
Each hold starts the filter from the raw rate: after a capture, after a
turn, after a stale episode. These tests pin the noise cut, the full
damping of a sustained rotation, and those edges, at both loop periods.
The closed-loop convergence with the production config is in
``test_heading_sign_closed_loop.py``.
"""

from __future__ import annotations

import unittest

from config import ImuSteeringConfig
from pi_app.control.imu_steering import ImuSteeringCompensator

# Measured control loop period, 2026-12-08: median and p90.
DTS = (0.022, 0.036)
KD = ImuSteeringConfig().kd
CAPTURE_LIMIT_DPS = ImuSteeringConfig().manual_capture_max_yaw_rate_dps


class _GyroStub:
    """IMU reader with a fixed heading, a settable yaw rate and a stale flag."""

    use_mag = False
    calibration_path = None

    def __init__(self) -> None:
        self.gz_dps = 0.0
        self.stale = False

    def calibrate_gyro(self, duration_s: float = 3.0):
        return (0.0, 0.0, 0.0)

    def calibrate_mag_hard_iron(self, duration_s: float = 5.0):
        return (0.0, 0.0, 0.0)

    def read(self) -> dict:
        data = {"heading_deg": 0.0, "gz_dps": self.gz_dps, "roll_deg": 0.0, "pitch_deg": 0.0,
                "sample_age_s": 0.01, "integrate_status": "ok"}
        if self.stale:
            data.update(gz_dps=0.0, sample_age_s=0.8, integrate_status="stale")
        return data


def _compensator(**overrides) -> tuple[ImuSteeringCompensator, _GyroStub]:
    gyro = _GyroStub()
    base = ImuSteeringConfig()
    kwargs = dict(
        kp=base.kp, ki=base.ki, kd=base.kd, deadband_deg=base.deadband_deg,
        max_correction=base.max_correction, calibration_timeout_s=0.1,
    )
    kwargs.update(overrides)
    comp = ImuSteeringCompensator(ImuSteeringConfig(**kwargs), gyro)
    comp.set_target_heading(0.0)  # heading stays 0: no P, no I, only the D term
    return comp, gyro


def _manual(comp: ImuSteeringCompensator, steering: float, dt: float):
    return comp.update(steering, dt, defer_capture_while_rotating=True)


def _noise_swing(comp: ImuSteeringCompensator, gyro: _GyroStub, amp_dps: float, dt: float) -> float:
    """Peak-to-peak correction for a yaw rate alternating +-amp each tick."""
    outs = []
    for k in range(200):
        gyro.gz_dps = amp_dps if k % 2 == 0 else -amp_dps
        corr = comp.update(0.0, dt)
        if k >= 100:
            outs.append(float(corr))
    return max(outs) - min(outs)


class TestDTermFilterHold(unittest.TestCase):
    def test_production_alpha_is_a_real_low_pass(self):
        alpha = ImuSteeringConfig().dterm_ema_alpha
        self.assertGreaterEqual(alpha, 0.85)
        self.assertLess(alpha, 1.0)

    def test_tick_to_tick_gyro_noise_barely_reaches_the_tracks(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                swing = _noise_swing(comp, gyro, 8.0, dt)
                # Unfiltered: kd * 16 = 8 bytes peak-to-peak each tick; the
                # old 0.3 passed about 4.3. The production filter: under 1.
                self.assertLess(swing, 1.0, f"D term passes gyro noise ({swing:.2f} bytes p-p)")

    def test_old_alpha_passed_the_noise(self):
        """Documents the defect: at 0.3 the same noise moved the tracks."""
        comp, gyro = _compensator(dterm_ema_alpha=0.3)
        self.assertGreater(_noise_swing(comp, gyro, 8.0, DTS[0]), 3.0)

    def test_sustained_rotation_gets_full_damping(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                gyro.gz_dps = 30.0
                corr = None
                for _ in range(int(round(1.5 / dt))):
                    corr = comp.update(0.0, dt)
                full = -KD * 30.0
                self.assertAlmostEqual(float(corr), full, delta=0.05 * abs(full))


class TestDTermFilterEdges(unittest.TestCase):
    """Grok 2026-12-08: the filter must not carry a lag across a capture."""

    def _turn(self, comp, gyro, dt, rate=40.0, seconds=1.0):
        gyro.gz_dps = rate
        for _ in range(int(round(seconds / dt))):
            self.assertIsNone(_manual(comp, 0.6, dt))  # steering: no hold

    def test_capture_wait_uses_the_raw_rate_and_capture_starts_small(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                _manual(comp, 0.0, dt)  # hold running before the turn
                self._turn(comp, gyro, dt)
                # Sticks back to neutral; the coast decays 40 -> 0 in 0.6 s.
                n_decay = int(round(0.6 / dt))
                waited, after = [], []
                for k in range(n_decay + int(round(1.5 / dt))):
                    gyro.gz_dps = max(0.0, 40.0 * (1.0 - k / n_decay))
                    corr = float(_manual(comp, 0.0, dt))
                    if comp.capture_pending:
                        waited.append((gyro.gz_dps, corr))
                    else:
                        after.append(corr)
                self.assertTrue(waited, "the turn must start a capture wait")
                for rate, corr in waited:
                    self.assertAlmostEqual(corr, -KD * rate, places=6)  # raw, no lag
                # From the capture on: never more than the damping of a
                # rotation at the capture limit, never with the rotation.
                self.assertLessEqual(max(abs(c) for c in after), KD * CAPTURE_LIMIT_DPS + 1e-6)
                self.assertTrue(all(c <= 1e-9 for c in after))
                self.assertLess(abs(after[-1]), 0.05)

    def test_reversed_rotation_is_damped_at_once(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                self._turn(comp, gyro, dt, rate=30.0)
                gyro.gz_dps = 30.0
                _manual(comp, 0.0, dt)
                self.assertTrue(comp.capture_pending)
                gyro.gz_dps = -8.0  # the rotation reverses: capture now
                outs = [float(_manual(comp, 0.0, dt)) for _ in range(10)]
                self.assertFalse(comp.capture_pending)
                # Opposes the new (counter-clockwise) rotation on every tick.
                self.assertTrue(all(c > 0.0 for c in outs), outs)
                self.assertAlmostEqual(outs[0], KD * 8.0, places=6)

    def test_hold_after_a_quick_turn_starts_from_the_current_rate(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                gyro.gz_dps = 0.0
                for _ in range(50):
                    _manual(comp, 0.0, dt)  # filter settled at 0 before the turn
                self._turn(comp, gyro, dt, rate=30.0, seconds=0.5)
                gyro.gz_dps = 6.0  # below the capture limit: capture at once
                corr = float(_manual(comp, 0.0, dt))
                self.assertFalse(comp.capture_pending)
                self.assertAlmostEqual(corr, -KD * 6.0, places=6)

    def test_phone_or_follow_me_interlude_does_not_bring_back_an_old_rate(self):
        """Opus review 2026-12-08: those paths capture every tick and never
        run a hold tick, so the filter used to keep its old value."""
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                gyro.gz_dps = 20.0
                for _ in range(int(round(1.0 / dt))):
                    _manual(comp, 0.0, dt)  # filter hot at 20 dps
                for _ in range(100):
                    comp.reset_target_heading()  # controller, phone / FOLLOW_ME tick
                gyro.gz_dps = 0.0
                self.assertAlmostEqual(float(_manual(comp, 0.0, dt)), 0.0, places=9)

    def test_imu_recovery_does_not_bring_back_an_old_rate(self):
        comp, gyro = _compensator()
        gyro.gz_dps = 20.0
        for _ in range(50):
            comp.update(0.0, DTS[0])  # filter hot at 20 dps
        comp.state.is_available = False  # the IMU died (read errors)
        comp._last_recovery_attempt_s = None
        gyro.gz_dps = 2.0
        corr = comp.update(0.0, DTS[0])  # recovers and holds on this tick
        self.assertAlmostEqual(float(corr), -KD * 2.0, places=6)

    def test_stale_episode_restarts_the_filter_from_the_raw_rate(self):
        for dt in DTS:
            with self.subTest(dt=dt):
                comp, gyro = _compensator()
                gyro.gz_dps = 20.0
                for _ in range(int(round(1.0 / dt))):
                    comp.update(0.0, dt)  # filter hot at 20 dps
                gyro.stale = True
                for _ in range(int(round(0.6 / dt))):
                    self.assertIsNone(comp.update(0.0, dt))
                gyro.stale = False
                gyro.gz_dps = 3.0
                corr = float(comp.update(0.0, dt))
                self.assertAlmostEqual(corr, -KD * 3.0, places=6)


if __name__ == "__main__":
    unittest.main()
