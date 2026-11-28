"""Calibration maths for wheel odometry parameters."""

import bisect
import math
from typing import List, Sequence


def ticks_per_metre(left_ticks: float, right_ticks: float, distance_m: float) -> float:
    """Mean absolute tick count of both tracks per metre of reference travel."""
    return (abs(left_ticks) + abs(right_ticks)) / 2.0 / abs(distance_m)


def ticks_per_revolution(ticks_per_m: float, wheel_radius_m: float) -> float:
    return ticks_per_m * 2.0 * math.pi * wheel_radius_m


def effective_separation(left_m: float, right_m: float, yaw_rad: float) -> float:
    """Track separation that makes differential travel match the measured rotation."""
    return (right_m - left_m) / yaw_rad


def unwrap_degrees(angles: Sequence[float]) -> List[float]:
    """Unwrap a yaw series in [-180, 180] degrees into a continuous series."""
    out: List[float] = []
    offset = 0.0
    for i, a in enumerate(angles):
        if i:
            step = a - angles[i - 1]
            if step > 180.0:
                offset -= 360.0
            elif step < -180.0:
                offset += 360.0
        out.append(a + offset)
    return out


def pairing_skew(encoder_times: Sequence[float], core_times: Sequence[float]) -> List[float]:
    """For each encoder sample, the age of the latest CoreTime sample received at or before it."""
    skews = []
    for t in encoder_times:
        i = bisect.bisect_right(core_times, t) - 1
        if i >= 0:
            skews.append(t - core_times[i])
    return skews
