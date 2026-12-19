## Why

The robot is driven over Wi-Fi from a laptop. `teleop_twist_keyboard` can send timestamped
commands, but it shows nothing about the robot: it keeps publishing when the robot is gone, and
gives no hint that commands arrive late or that the clocks disagree. Since `/cmd_vel` is judged by
the sender's timestamp (`stamp-velocity-commands`), that information decides whether driving is safe.

## What Changes

- New package `sphero_rvr_teleop` with one program, `teleop`: a terminal interface for the laptop
  that publishes `geometry_msgs/msg/TwistStamped` on `/cmd_vel`.
- Driving is locked at start and works only while the robot's command subscriber and fresh wheel
  odometry are visible.
- Hold-to-drive: the robot stops shortly after the key is released.
- The screen shows link state, data delay, commanded and measured velocity, and position.

## Capabilities

### New Capabilities

- `rvr-teleop`: keyboard teleoperation of the RVR from a remote terminal.

### Modified Capabilities

<!-- None -->

## Non-goals

- Battery level: the driver does not publish it yet.
- Camera view, gamepad input, obstacle avoidance.
- Arbitration with other `/cmd_vel` publishers such as Nav2 (`twist_mux`).

## Impact

- New package in this repository. It needs only `rclpy` and message packages at run time, so the
  laptop does not need the driver. No third-party Python dependency: the screen uses `curses`.
- No change to the robot's launch files or configuration.
