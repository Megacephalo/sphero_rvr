## Why

Velocity commands reach the robot on `/cmd_vel` as `geometry_msgs/Twist`, which carries no
timestamp. Recorded commands can therefore not be lined up with odometry, IMU and camera data,
and the controller cannot tell a fresh command from one that was delayed on the Wi-Fi link: it
stamps every command with its arrival time.

## What Changes

- **BREAKING**: `/cmd_vel` changes type from `geometry_msgs/msg/Twist` to
  `geometry_msgs/msg/TwistStamped`. The topic name stays the same in every backend.
- `diff_drive_controller` runs with `use_stamped_vel: true`, so `cmd_vel_timeout` (0.5 s) counts
  from the sender's timestamp instead of the arrival time. A command that arrives too late is
  not executed.
- The launch file and the Gazebo model remap the controller's `cmd_vel` instead of
  `cmd_vel_unstamped`.
- READMEs (English and Traditional Chinese) describe the new type and how to drive with
  `teleop_twist_keyboard`.

## Capabilities

### New Capabilities

<!-- None -->

### Modified Capabilities

- `rvr-bringup`: the velocity command topic is timestamped, and its watchdog uses that timestamp.

## Non-goals

- Accepting plain `Twist` in parallel, or a converter node. Nav2 on Humble publishes only
  `Twist`, so `add-zed-vio-navigation` has to add a converter when Nav2 joins the stack.
- Changing velocity limits, `cmd_vel_timeout` or the firmware watchdog.

## Impact

- `sphero_rvr_bringup`: `config/controllers.yaml`, `launch/rvr.launch.py`, READMEs and tests.
- `sphero_rvr_description`: `model/sphero_rvr.gazebo.xacro` and its test.
- Every `/cmd_vel` publisher must send `TwistStamped`; a plain `Twist` is ignored without an error.
- The sender's clock must agree with the robot's (chrony, see `setup_chrony.sh`). A sender whose
  clock is behind loses commands; one whose clock is ahead delays the watchdog by the same amount.
