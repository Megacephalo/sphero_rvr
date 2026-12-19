# Copyright (c) 2026 Charly Huang. MIT License.
"""Speed settings with an upper limit."""

from dataclasses import dataclass, replace
import math

STEP = 1.25
MIN_LINEAR = 0.05   # m/s
MIN_ANGULAR = 0.25  # rad/s


@dataclass(frozen=True)
class Speed:
    linear: float = 0.2       # m/s
    angular: float = 1.0      # rad/s
    max_linear: float = 0.5   # m/s
    max_angular: float = 2.0  # rad/s

    def __post_init__(self):
        for name, value, limit in (('linear', self.linear, self.max_linear),
                                   ('angular', self.angular, self.max_angular)):
            if not (math.isfinite(limit) and 0.0 < value <= limit):
                raise ValueError(f'{name} speed {value} must be above 0 and at most its '
                                 f'maximum {limit}')

    def faster(self):
        return replace(self, linear=min(self.linear * STEP, self.max_linear),
                       angular=min(self.angular * STEP, self.max_angular))

    def slower(self):
        return replace(self, linear=_lower(self.linear, MIN_LINEAR),
                       angular=_lower(self.angular, MIN_ANGULAR))


def _lower(value, minimum):
    return min(value, max(value / STEP, minimum))
