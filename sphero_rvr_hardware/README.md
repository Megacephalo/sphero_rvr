[繁體中文](README.zh-TW.md)

# sphero_rvr_hardware

`ros2_control` `SystemInterface` plugin (`sphero_rvr_hardware/RvrSystemHardware`) that drives the RVR tracks through `sphero_rvr_core` and reports wheel position and velocity computed from encoder ticks, plus IMU state.

> **Status:** scaffold only. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_hardware
```

## Running

Not available yet.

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

GNU General Public License v3 — see [LICENSE](../LICENSE).
