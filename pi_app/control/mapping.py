"""
Pure mapping functions for converting RC pulse widths to normalized outputs.

- ch1/ch2: 850–2150 µs -> 0–254 motor byte, with CENTER_OUTPUT_VALUE=126 at 1500 µs
- Deadband: ±25 µs around 1500 µs maps to center output (126)
- Inputs are clamped to [MIN_PULSE_WIDTH_US, MAX_PULSE_WIDTH_US]

No I/O, deterministic, testable.
"""

from typing import Final


MIN_PULSE_WIDTH_US: Final[int] = 850
MAX_PULSE_WIDTH_US: Final[int] = 2150
CENTER_PULSE_WIDTH_US: Final[int] = 1500
DEADBAND_US: Final[int] = 25

MIN_OUTPUT: Final[int] = 0
MAX_OUTPUT: Final[int] = 254
CENTER_OUTPUT_VALUE: Final[int] = 126


def clamp(value: int, lo: int, hi: int) -> int:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


def map_pulse_to_byte(pulse_us: int) -> int:
    """
    Map a pulse width in microseconds to a motor byte in [0..254].

    Piecewise linear around center:
    - 850 µs  -> 0   (full reverse)
    - 1500 µs -> 126 (neutral)
    - 2150 µs -> 254 (full forward)
    - Deadband: |pulse - 1500| <= 25 -> 126
    """
    if abs(pulse_us - CENTER_PULSE_WIDTH_US) <= DEADBAND_US:
        return CENTER_OUTPUT_VALUE

    clamped = clamp(pulse_us, MIN_PULSE_WIDTH_US, MAX_PULSE_WIDTH_US)

    if clamped > CENTER_PULSE_WIDTH_US:
        span = MAX_PULSE_WIDTH_US - CENTER_PULSE_WIDTH_US
        frac = (clamped - CENTER_PULSE_WIDTH_US) / span
        val = CENTER_OUTPUT_VALUE + int(round(frac * (MAX_OUTPUT - CENTER_OUTPUT_VALUE)))
    else:
        span = CENTER_PULSE_WIDTH_US - MIN_PULSE_WIDTH_US
        frac = (clamped - MIN_PULSE_WIDTH_US) / span
        val = int(round(frac * CENTER_OUTPUT_VALUE))

    return clamp(val, MIN_OUTPUT, MAX_OUTPUT)


def _deflection(byte_val: int) -> float:
    """Track byte -> deflection from neutral in [-1, 1] (forward span 128, reverse 126)."""
    b = clamp(int(byte_val), MIN_OUTPUT, MAX_OUTPUT)
    if b >= CENTER_OUTPUT_VALUE:
        return (b - CENTER_OUTPUT_VALUE) / (MAX_OUTPUT - CENTER_OUTPUT_VALUE)
    return (b - CENTER_OUTPUT_VALUE) / (CENTER_OUTPUT_VALUE - MIN_OUTPUT)


def _from_deflection(x: float) -> int:
    if x >= 0.0:
        val = CENTER_OUTPUT_VALUE + int(round(x * (MAX_OUTPUT - CENTER_OUTPUT_VALUE)))
    else:
        val = CENTER_OUTPUT_VALUE + int(round(x * (CENTER_OUTPUT_VALUE - MIN_OUTPUT)))
    return clamp(val, MIN_OUTPUT, MAX_OUTPUT)


def apply_stick_expo_pair(left: int, right: int, expo: float) -> tuple[int, int]:
    """
    Ratio-preserving stick expo for a tank-drive pair of track bytes.

    With m = the larger track deflection, both tracks are multiplied by
    k = f(m) / m = (1 - e) + e * m**2, where f(m) = (1 - e) m + e m**3 is
    RC-style expo. The larger track follows the expo curve; the L:R ratio,
    and so the turn radius, does not change; only the speed along the path
    is shaped. k <= 1, so a track difference is never larger than linear,
    and at full stick (m = 1) nothing changes. Neutral and the sign of each
    track do not change. e = 0 is linear; e is clamped to [0, 1].

    Per-track expo was tried first and rejected in review (2026-09-27):
    near full stick it amplified a small stick difference about 2x (1.5x
    the turn at 1900/1800 us, at up to 1.6 m/s).
    """
    return shape_stick_pair(left, right, expo, 1.0)


# Below 0.5 the turn would get WEAKER as the sticks move further apart
# (see shape_stick_pair), so a smaller pivot_scale is clamped to this.
MIN_PIVOT_SCALE = 0.5


def turn_share(xl: float, xr: float) -> float:
    """Share of a track pair's command that is turn, in [0, 1].

    0 = both tracks equal (straight), 0.5 = one track stopped, 1 = equal
    and opposite (pivot in place). With m = the larger deflection this is
    |xl - xr| / (2 m), because |xl + xr| / 2 + |xl - xr| / 2 = m.
    """
    m = max(abs(xl), abs(xr))
    if m <= 0.0:
        return 0.0
    return min(1.0, abs(xl - xr) / (2.0 * m))


def shape_stick_pair(
    left: int, right: int, expo: float, pivot_scale: float
) -> tuple[int, int]:
    """
    Stick expo and turn slow-down for a tank-drive pair, in one rounding.

    Both tracks are multiplied by the same factor k * s, so the L:R ratio
    (the turn radius) never changes; only the speed along the path does.

    - k = (1 - e) + e * m**2 is the expo of apply_stick_expo_pair (m = the
      larger track deflection).
    - s = 1 - (1 - p) * t slows turns: t is turn_share() and p is
      ``pivot_scale``. Straight (t = 0) is not changed, one track stopped
      (t = 0.5) gets (1 + p) / 2, a pivot in place (t = 1) gets p.

    Why (2026-11-30, Kevin: "in tight corners ... we rotate way too fast"):
    a pivot used the whole track range, 126 deg/s measured at full opposite
    sticks, and the expo gave no relief because a turn pushes the larger
    stick far out, where k is close to 1.

    The turn part of the output is d * s with d = |xl - xr| / 2. With m
    fixed its slope in d is 1 - 2 (1 - p) d / m, which stays >= 0 up to a
    pivot (d = m) only for p >= 0.5. So p is clamped to
    [MIN_PIVOT_SCALE, 1]: more stick difference never gives less turn.
    p = 1 is off. s <= 1 and k <= 1: the output is never larger than the
    linear sticks, and neutral and the sign of each track do not change.
    """
    e = min(1.0, max(0.0, float(expo)))
    p = min(1.0, max(MIN_PIVOT_SCALE, float(pivot_scale)))
    left = clamp(int(left), MIN_OUTPUT, MAX_OUTPUT)
    right = clamp(int(right), MIN_OUTPUT, MAX_OUTPUT)
    if e <= 0.0 and p >= 1.0:
        return left, right
    xl, xr = _deflection(left), _deflection(right)
    m = max(abs(xl), abs(xr))
    if m <= 0.0:
        return left, right
    k = (1.0 - e) + e * m * m
    s = 1.0 - (1.0 - p) * turn_share(xl, xr)
    return _from_deflection(xl * k * s), _from_deflection(xr * k * s)


def map_pulse_to_byte_saturated(
    pulse_us: int,
    forward_full_us: int,
    reverse_full_us: int,
) -> int:
    """
    Piecewise-linear mapping with early saturation for throttle channels.

    Rules:
    - Deadband: |pulse-1500| <= 25 -> 126
    - If pulse >= forward_full_us -> 254
    - If pulse <= reverse_full_us -> 0
    - Otherwise, map linearly:
      * [1500..forward_full_us] -> [126..254]
      * [reverse_full_us..1500] -> [0..126]
    - Inputs are clamped to [850, 2150] for safety.
    """
    if abs(pulse_us - CENTER_PULSE_WIDTH_US) <= DEADBAND_US:
        return CENTER_OUTPUT_VALUE

    clamped_us = clamp(pulse_us, MIN_PULSE_WIDTH_US, MAX_PULSE_WIDTH_US)

    if clamped_us >= forward_full_us:
        return MAX_OUTPUT
    if clamped_us <= reverse_full_us:
        return MIN_OUTPUT

    if clamped_us > CENTER_PULSE_WIDTH_US:
        span_up = max(1, forward_full_us - CENTER_PULSE_WIDTH_US)
        frac = (clamped_us - CENTER_PULSE_WIDTH_US) / span_up
        val = CENTER_OUTPUT_VALUE + int(round(frac * (MAX_OUTPUT - CENTER_OUTPUT_VALUE)))
        return clamp(val, MIN_OUTPUT, MAX_OUTPUT)
    else:
        span_dn = max(1, CENTER_PULSE_WIDTH_US - reverse_full_us)
        frac = (clamped_us - reverse_full_us) / span_dn
        val = int(round(frac * CENTER_OUTPUT_VALUE))
        return clamp(val, MIN_OUTPUT, MAX_OUTPUT)
