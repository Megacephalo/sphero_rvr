# Copyright (c) 2026 Charly Huang. MIT License.
"""Drive state: lock, hold to drive and stop burst (openspec add-teleop-tui)."""

import pytest
from rvr_teleop.drive import Drive, Velocity
from rvr_teleop.keymap import Action, Direction
from rvr_teleop.speed import Speed

FORWARD = Direction(1, 0)
LEFT = Direction(0, 1)
ZERO = Velocity(0.0, 0.0)
HEALTHY = None
REPEAT = 0.033


def unlocked(now=0.0):
    drive = Drive(Speed())
    drive.press(Action.TOGGLE_LOCK, now, HEALTHY)
    return drive


def test_keys_do_nothing_while_locked():
    drive = Drive(Speed())
    drive.press(FORWARD, 0.0, HEALTHY)
    assert drive.locked
    assert drive.command(0.0, HEALTHY) is None


def test_key_pressed_while_locked_does_not_drive_after_unlocking():
    drive = Drive(Speed())
    drive.press(FORWARD, 0.0, HEALTHY)
    drive.press(Action.TOGGLE_LOCK, 0.1, HEALTHY)
    assert drive.command(0.1, HEALTHY) == ZERO


def test_unlock_with_a_healthy_link_publishes_zero():
    drive = unlocked()
    assert not drive.locked
    assert drive.command(0.0, HEALTHY) == ZERO


def test_unlock_is_refused_without_a_healthy_link():
    drive = Drive(Speed())
    drive.press(Action.TOGGLE_LOCK, 0.0, 'no odometry')
    assert drive.locked
    assert drive.lock_reason == 'no odometry'
    assert drive.command(0.0, 'no odometry') is None


@pytest.mark.parametrize('direction,expected', [
    (FORWARD, Velocity(0.2, 0.0)), (Direction(-1, 0), Velocity(-0.2, 0.0)),
    (LEFT, Velocity(0.0, 1.0)), (Direction(1, -1), Velocity(0.2, -1.0)),
])
def test_direction_uses_the_speed_settings(direction, expected):
    drive = unlocked()
    drive.press(direction, 1.0, HEALTHY)
    assert drive.command(1.0, HEALTHY) == expected


def test_held_key_drives_without_a_gap():
    drive = unlocked()
    presses = [1.0] + [1.5 + i * REPEAT for i in range(30)]  # initial delay, then repeats
    now, commands = 1.0, []
    while now < presses[-1]:
        while presses and presses[0] <= now:
            drive.press(FORWARD, presses.pop(0), HEALTHY)
        commands.append(drive.command(now, HEALTHY))
        now += 0.01
        if not presses:
            break
    assert len(commands) > 100
    assert set(commands) == {Velocity(0.2, 0.0)}


def test_released_key_stops_the_robot():
    drive = unlocked()
    for now in (1.0, 1.5, 1.533):
        drive.press(FORWARD, now, HEALTHY)
    assert drive.command(1.533 + 0.19, HEALTHY) == Velocity(0.2, 0.0)
    assert drive.command(1.533 + 0.21, HEALTHY) == ZERO


def test_single_tap_stops_after_the_initial_hold():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    assert drive.command(1.59, HEALTHY) == Velocity(0.2, 0.0)
    assert drive.command(1.61, HEALTHY) == ZERO


def test_changing_direction_waits_for_the_new_key_to_repeat():
    drive = unlocked()
    for now in (1.0, 1.5, 1.533):
        drive.press(FORWARD, now, HEALTHY)
    drive.press(LEFT, 1.6, HEALTHY)
    assert drive.command(1.6, HEALTHY) == Velocity(0.0, 1.0)
    assert drive.command(2.15, HEALTHY) == Velocity(0.0, 1.0)
    assert drive.command(2.25, HEALTHY) == ZERO


def test_stop_key_stops_immediately():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    drive.press(Action.STOP, 1.1, HEALTHY)
    assert drive.command(1.1, HEALTHY) == ZERO
    assert not drive.locked


def test_speed_keys_change_the_active_command():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    drive.press(Action.FASTER, 1.1, HEALTHY)
    assert drive.command(1.1, HEALTHY).linear == pytest.approx(0.25)


def test_bad_link_locks_stops_and_does_not_unlock_by_itself():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    assert drive.command(1.1, 'no odometry') == ZERO
    assert drive.locked
    assert drive.lock_reason == 'no odometry'
    drive.press(FORWARD, 1.15, HEALTHY)
    assert drive.command(1.2, HEALTHY) == ZERO  # stop burst
    assert drive.command(1.5, HEALTHY) is None
    assert drive.locked


def test_locking_by_hand_publishes_zero_for_a_moment_and_then_nothing():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    drive.press(Action.TOGGLE_LOCK, 1.1, HEALTHY)
    assert drive.command(1.1, HEALTHY) == ZERO
    assert drive.command(1.39, HEALTHY) == ZERO
    assert drive.command(1.41, HEALTHY) is None


def test_quitting_locks_and_asks_to_exit():
    drive = unlocked()
    drive.press(FORWARD, 1.0, HEALTHY)
    assert not drive.quit_requested
    drive.press(Action.QUIT, 1.1, HEALTHY)
    assert drive.quit_requested
    assert drive.locked
    assert drive.command(1.1, HEALTHY) == ZERO


def test_unlocking_clears_the_old_reason():
    drive = Drive(Speed())
    drive.press(Action.TOGGLE_LOCK, 0.0, 'no odometry')
    drive.press(Action.TOGGLE_LOCK, 1.0, HEALTHY)
    assert not drive.locked
    assert drive.lock_reason is None


@pytest.mark.parametrize('repeats', [30, 31])
def test_holding_enter_never_ends_unlocked(repeats):
    drive = Drive(Speed())
    for now in [0.0] + [0.5 + i * REPEAT for i in range(repeats)]:
        drive.press(Action.TOGGLE_LOCK, now, HEALTHY)
    assert drive.locked


def test_locking_is_never_delayed():
    drive = unlocked(now=1.0)
    drive.press(Action.TOGGLE_LOCK, 1.1, HEALTHY)
    assert drive.locked


def test_unlocking_again_works_after_a_short_pause():
    drive = unlocked(now=1.0)
    drive.press(Action.TOGGLE_LOCK, 2.0, HEALTHY)
    drive.press(Action.TOGGLE_LOCK, 2.7, HEALTHY)
    assert not drive.locked
