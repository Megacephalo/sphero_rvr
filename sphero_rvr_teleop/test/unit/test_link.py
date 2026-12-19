# Copyright (c) 2026 Charly Huang. MIT License.
"""Link supervision (openspec add-teleop-tui)."""

import pytest
from rvr_teleop.link import Link

STAMPED = 'geometry_msgs/msg/TwistStamped'
PLAIN = 'geometry_msgs/msg/Twist'


def link_with_odometry(delay=0.02, now=10.0):
    link = Link()
    link.on_odometry(now, delay)
    return link


def test_healthy_link_has_no_problem():
    assert link_with_odometry().problem(10.1, {STAMPED}) is None


def test_no_robot():
    assert 'no robot' in link_with_odometry().problem(10.1, set())


def test_robot_that_expects_plain_twist():
    assert 'TwistStamped' in link_with_odometry().problem(10.1, {PLAIN})


def test_no_odometry_yet():
    assert 'no odometry' in Link().problem(10.0, {STAMPED})


def test_stale_odometry():
    link = link_with_odometry(now=10.0)
    assert link.problem(10.5, {STAMPED}) is None
    assert 'odometry' in link.problem(10.6, {STAMPED})


@pytest.mark.parametrize('delay', [2.0, -2.0])
def test_clocks_disagree(delay):
    assert 'clocks' in link_with_odometry(delay).problem(10.1, {STAMPED})


def test_single_spike_is_tolerated():
    link = Link()
    for i, delay in enumerate([0.02, 0.02, 0.45]):
        link.on_odometry(10.0 + i * 0.04, delay)
    assert link.problem(10.1, {STAMPED}) is None


def test_lasting_delay_is_a_problem():
    link = link_with_odometry(0.02)
    for i in range(10):
        link.on_odometry(10.0 + i * 0.04, 0.4)
    assert 'late' in link.problem(10.4, {STAMPED})


def test_delay_is_the_smallest_of_the_last_ten():
    link = Link()
    assert link.delay is None
    for i in range(12):
        link.on_odometry(10.0 + i * 0.04, 0.01 * (i + 1))
    assert link.delay == pytest.approx(0.03)


def test_old_samples_are_forgotten_after_an_interruption():
    # After a reconnect the delay must describe the new connection, not the old one.
    link = link_with_odometry(0.02, now=10.0)
    link.on_odometry(20.0, 2.0)
    assert 'clocks' in link.problem(20.1, {STAMPED})
