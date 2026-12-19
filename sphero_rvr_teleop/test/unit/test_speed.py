# Copyright (c) 2026 Charly Huang. MIT License.
"""Speed settings (openspec add-teleop-tui, requirement: limited speed)."""

import pytest
from rvr_teleop.speed import Speed


def test_default_speed():
    speed = Speed()
    assert (speed.linear, speed.angular) == (0.2, 1.0)


def test_faster_never_exceeds_the_maximum():
    speed = Speed()
    for _ in range(50):
        speed = speed.faster()
    assert (speed.linear, speed.angular) == (0.5, 2.0)


def test_slower_never_reaches_zero():
    speed = Speed()
    for _ in range(50):
        speed = speed.slower()
    assert speed.linear == pytest.approx(0.05)
    assert speed.angular == pytest.approx(0.25)


def test_faster_and_slower_undo_each_other():
    speed = Speed().faster().slower()
    assert speed.linear == pytest.approx(0.2)
    assert speed.angular == pytest.approx(1.0)


@pytest.mark.parametrize('settings', [
    {'linear': 0.6}, {'angular': 2.5}, {'linear': 0.0}, {'angular': -1.0},
    {'linear': float('nan')}, {'max_linear': float('inf')},
])
def test_invalid_settings_are_refused(settings):
    with pytest.raises(ValueError):
        Speed(**settings)
