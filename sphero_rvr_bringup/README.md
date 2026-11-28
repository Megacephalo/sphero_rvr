[繁體中文](README.zh-TW.md)

# sphero_rvr_bringup

Launch files, `ros2_control` controller and `robot_localization` EKF configuration, calibration and characterisation tools, and committed validation reports for the Sphero RVR.

> **Status:** scaffold only. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_bringup
```

## Running

Not available yet.

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_bringup && colcon test-result --verbose
```

## Structure

```
config/            controller, EKF and calibration parameters
launch/            launch files
tools/             characterisation and calibration scripts (opt-in, need the robot)
test/              launch and tool tests
doc/validation/    validation reports
```

## License

GNU General Public License v3 — see [LICENSE](../LICENSE).
