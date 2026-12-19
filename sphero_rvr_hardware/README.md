[繁體中文](README.zh-TW.md)

# sphero_rvr_hardware

`ros2_control` `SystemInterface` plugin (`sphero_rvr_hardware/RvrSystemHardware`) that drives the RVR tracks through `sphero_rvr_core` and reports wheel position and velocity computed from encoder ticks, plus IMU state.

> **Status:** implemented and unit-tested; on-robot validation pending. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_hardware
```

## Running

The plugin is loaded by `controller_manager` from the `<ros2_control>` block of the robot
description (see `sphero_rvr_description`, `hardware:=real`). Hardware parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `ticks_per_revolution` | — (required) | encoder ticks per wheel revolution (1610.6 measured at `wheel_radius` 0.033) |
| `wheel_radius` | — (required) | m; only the ratio to `ticks_per_revolution` matters |
| `port` | `/dev/ttyTHS1` | serial device |
| `baud_rate` | `115200` | |
| `stream_period_ms` | `33` | requested; the firmware delivers ≈ 40.8 ms |
| `command_timeout_ms` | `250` | firmware stops the motors if commands cease |
| `max_wheel_speed` | `1.5` | m/s clamp |
| `stale_data_timeout_ms` | `200` | `read()` fails if encoder data is older, or if none arrives within this time after connecting |
| `io_thread_priority` | `0` | SCHED_FIFO priority (1–99) of the serial I/O thread; the description sets 60 for the real robot. Needs an `rtprio` limit; if refused, a warning is logged and normal scheduling is used |
| `front_reversed` | `false` | `true` when the robot's front is the RVR's own rear, for example because the camera looks that way: swaps and negates the tracks (commands and encoders) and turns the IMU axes by 180° |
| `imu_yaw_offset` | `-1.5708` | rad, rotation from RVR IMU axes (x right, y forward) to the base frame |

Each of the two joints needs `<param name="side">left|right</param>`, a `velocity` command
interface and `position`/`velocity` state interfaces. An optional `<sensor>` exports
`orientation.{x,y,z,w}`, `angular_velocity.{x,y,z}` (rad/s) and `linear_acceleration.{x,y,z}`
(m/s²). Motor faults, serial errors and stale encoder data make `read()` return `ERROR`.

**The robot moves** when the plugin is active and a controller commands velocity.

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_hardware && colcon test-result --verbose
```

## Structure

```
include/sphero_rvr_hardware/   public headers
src/                            plugin implementation
test/                           unit tests with a fake RVR client
```

## License

MIT — see [LICENSE](../LICENSE).
