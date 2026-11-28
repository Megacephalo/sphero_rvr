[繁體中文](README.zh-TW.md)

# sphero_rvr_bringup

Launch files, `ros2_control` controller and `robot_localization` EKF configuration, calibration and characterisation tools, and committed validation reports for the Sphero RVR.

> **Status:** characterisation tool available; launch and configuration pending. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_bringup
```

## Running

### Characterisation tool (`rvr_characterise`)

Standalone tool (Python + `pyserial`, **no Sphero SDK**) that talks to the RVR over UART and
records encoder ticks, robot time (`CoreTime`), firmware odometry (`Locator`) and IMU yaw to
CSV, optionally while driving. It needs the physical robot; nothing here runs in `colcon test`.
Stop any other driver using the UART first.

```bash
ros2 run sphero_rvr_bringup rvr_characterise probe                       # check the link
ros2 run sphero_rvr_bringup rvr_characterise record --seconds 10 --csv still.csv
ros2 run sphero_rvr_bringup rvr_characterise out-and-back --speed 0.2 --drive-seconds 2.5 --seconds 6 --csv oab.csv
ros2 run sphero_rvr_bringup rvr_characterise spin --speed 0.1 --drive-seconds 6 --seconds 8 --csv spin.csv
ros2 run sphero_rvr_bringup rvr_characterise timeout-check --seconds 2 --csv timeout.csv
```

Global options: `--port` (default `/dev/ttyTHS1`), `--baud`, `--nordic`/`--st`/`--source`
(addressing bytes), `--tap FILE` (append raw TX/RX frames with timestamps). Each recording
prints a JSON summary (sample count, interval p50/p95/max, CoreTime pairing skew, error counts).
**The robot moves** in `straight`, `out-and-back`, `spin` and `timeout-check`: clear the floor.

### Launch files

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
tools/             rvr_characterise Python package (opt-in, needs the robot)
scripts/           ros2 run entry points
test/characterise/ pytest suite for the tool
test/              launch and tool tests
doc/validation/    validation reports
```

## License

MIT — see [LICENSE](../LICENSE).
