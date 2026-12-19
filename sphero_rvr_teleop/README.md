[繁體中文](README.zh-TW.md)

# sphero_rvr_teleop

A terminal program to drive the Sphero RVR from a remote computer, for example a laptop on the
robot's Wi-Fi network. It publishes `geometry_msgs/TwistStamped` on `/cmd_vel` and shows whether
the robot is reachable, how late its data arrives, and how it really moves.

## Prerequisites

- ROS 2 Humble with the same `RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID` as the robot, see
  [Middleware](../sphero_rvr_bringup/README.md#middleware-zenoh)
- Clocks in sync with the robot (`sphero_rvr_bringup/scripts/setup_chrony.sh`)
- `rvr.launch.py` running on the robot

The computer you drive from does not need the driver packages.

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-select sphero_rvr_teleop && source install/setup.bash
```

## Running

**The robot moves.** Lift it or clear the floor first.

```bash
ros2 run sphero_rvr_teleop teleop
ros2 run sphero_rvr_teleop teleop --ros-args -p linear_speed:=0.1 -p max_linear_speed:=0.3
```

| Key | Action |
|---|---|
| Enter | enable driving, or lock it again |
| W / X, up / down | forward / backward |
| A / D, left / right | turn left / right |
| Q / E, Z / C | forward left / right, back to the left / right |
| S, Space | stop |
| `+` / `-` | faster / slower |
| Esc, Ctrl+C | stop and quit |

| Parameter | Default | Meaning |
|---|---|---|
| `linear_speed` | 0.2 | m/s at start |
| `angular_speed` | 1.0 | rad/s at start |
| `max_linear_speed` | 0.5 | m/s, upper limit for `+` |
| `max_angular_speed` | 2.0 | rad/s, upper limit for `+` |

### How it keeps the robot safe

- **Locked at start.** Nothing is sent until you press Enter. Enter is refused, with the reason on
  the screen, while the link is not healthy.
- **Hold to drive.** The stop command goes out within 0.2 s after you release a held key. A terminal cannot
  report the release itself, so a single tap drives for 0.6 s. If your desktop waits
  longer than 0.6 s before it repeats a held key, the start stutters; shorten that delay in the
  keyboard settings.
- **Locks by itself** when no robot listens on `/cmd_vel`, when `/odom` is missing for more than
  0.5 s, or when its delay is above 0.3 s or negative by more than 0.3 s (the clocks disagree). It
  stays locked until you press Enter again.
- **Stops on exit.** It sends zeros for 0.3 s when it locks or quits, then nothing.
- **Connection lost.** `diff_drive_controller` stops the robot 0.5 s after the last command.

Do not run it together with another `/cmd_vel` publisher such as Nav2: the robot follows both.

## Running the tests

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_teleop
colcon test --packages-select sphero_rvr_teleop && colcon test-result --verbose
```

No hardware is needed. The last test runs the program in a pseudo terminal against the mock robot.
The tests that publish `/cmd_vel` set their own `ROS_DOMAIN_ID`, so they cannot move a real robot.
Under Zenoh they need the local router (`rmw-zenohd`).

## Structure

```
rvr_teleop/keymap.py   keys to directions and actions
rvr_teleop/speed.py    speed settings and limits
rvr_teleop/drive.py    lock, hold to drive, stop burst
rvr_teleop/link.py     is the link to the robot safe?
rvr_teleop/view.py     the screen as text
rvr_teleop/app.py      main loop
rvr_teleop/node.py     ROS: /cmd_vel, /odom, /odometry/filtered
rvr_teleop/screen.py   curses
rvr_teleop/main.py     entry point
test/                  unit, ROS and end-to-end tests
```

Design: [`add-teleop-tui`](../openspec/changes/add-teleop-tui/design.md).

## License

MIT, see [LICENSE](../LICENSE).
