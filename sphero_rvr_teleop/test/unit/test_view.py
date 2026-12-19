# Copyright (c) 2026 Charly Huang. MIT License.
"""Screen text (openspec add-teleop-tui)."""

from rvr_teleop.drive import Velocity
from rvr_teleop.speed import Speed
from rvr_teleop.view import Level, Pose, State, render


def text(**changes):
    state = State(speed=Speed(), locked=True, lock_reason=None, problem=None, delay=0.012,
                  command=None, measured=None, pose=None)
    return render(state._replace(**changes))


def joined(lines):
    return '\n'.join(line for line, _ in lines)


def level_of(lines, fragment):
    return next(level for line, level in lines if fragment in line)


def test_locked_screen_says_how_to_unlock():
    lines = text()
    assert 'LOCKED' in joined(lines)
    assert 'Enter' in joined(lines)


def test_unlocked_is_highlighted():
    lines = text(locked=False, command=Velocity(0.2, 0.0))
    assert level_of(lines, 'DRIVING ENABLED') is Level.WARNING
    assert 'LOCKED' not in joined(lines)


def test_link_problem_is_shown_as_an_error():
    lines = text(problem='no robot on /cmd_vel')
    assert level_of(lines, 'no robot on /cmd_vel') is Level.ERROR


def test_healthy_link_shows_the_delay():
    assert level_of(text(), '12 ms') is Level.GOOD


def test_reason_for_the_lock_stays_visible_after_the_link_recovers():
    assert 'odometry stopped' in joined(text(lock_reason='odometry stopped'))


def test_velocities_and_pose():
    lines = joined(text(command=Velocity(0.2, -1.0), measured=Velocity(0.18, -0.95),
                        pose=Pose(1.234, -0.5, 1.5708)))
    for fragment in ('+0.20 m/s', '-1.00 rad/s', '+0.18 m/s', '-0.95 rad/s',
                     'x +1.23 m', 'y -0.50 m', '+90'):
        assert fragment in lines


def test_missing_data_is_marked_and_not_shown_as_zero():
    lines = joined(text(problem='no odometry from the robot', delay=None))
    assert '--' in lines
    assert '+0.00' not in lines


def test_speed_settings_and_keys_are_listed():
    lines = joined(text())
    for fragment in ('0.20 m/s', '1.00 rad/s', 'Space', 'Esc', 'W', '+/-'):
        assert fragment in lines


def test_key_help_names_the_stop_and_backward_keys():
    lines = joined(text())
    assert 'S or Space stop' in lines
    assert 'W/X or up/down' in lines


def test_fits_a_standard_terminal():
    lines = text(problem='x' * 40, lock_reason='y' * 40, pose=Pose(-12.34, -12.34, -3.1),
                 command=Velocity(-0.5, -2.0), measured=Velocity(-0.5, -2.0))
    assert len(lines) <= 24
    assert max(len(line) for line, _ in lines) <= 80
