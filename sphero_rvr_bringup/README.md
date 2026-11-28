[繁體中文](README.zh-TW.md)

# sphero_rvr_bringup

Launch files, `ros2_control` controller and `robot_localization` EKF configuration, calibration and characterisation tools, and committed validation reports for the Sphero RVR.

> **Status:** launch, controller and EKF configuration and characterisation tool available; on-robot validation pending. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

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

Calibration (no robot needed; writes the shared calibration file):

```bash
ros2 run sphero_rvr_bringup rvr_characterise calibrate \
  --out-and-back oab1.csv oab2.csv oab3.csv \
  --straight run1.csv:2.00 run2.csv:2.00 \
  --spin spin1.csv:1 spin2.csv:1 spin3.csv:1 \
  --output ~/ros2_ws/src/sphero_rvr/sphero_rvr_description/config/calibration.yaml
```

`--straight` takes the tape-measured distance in metres, `--spin` the externally counted number
of turns; both need the robot **on the floor**. A spin recorded with the chassis lifted is
rejected ("not on the floor").

### Launch files

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py                      # real robot — the robot moves on /cmd_vel
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock       # no hardware
ros2 launch sphero_rvr_bringup rvr.launch.py use_ekf:=false       # wheel odometry only
```

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `real` | `real` or `mock` (Gazebo / Isaac Sim start `controller_manager` themselves) |
| `use_ekf` | `true` | run `robot_localization`; the EKF then owns `odom → base_link` |
| `prefix` | empty | frame prefix; base frame is `<prefix>base_link` |
| `port` | `/dev/ttyTHS1` | serial device |
| `params_file` | `config/controllers.yaml` | controller parameters |
| `ekf_file` | `config/ekf.yaml` | EKF parameters |
| `calibration_file` | `sphero_rvr_description/config/calibration.yaml` | shared calibration |

Topics: `/cmd_vel` (`geometry_msgs/Twist`, in), `/odom` (wheel odometry), `/odometry/filtered`
(EKF), `/imu/data`, `/joint_states`, `/tf`. `diff_drive_controller` stops the wheels 0.5 s after
the last `/cmd_vel`; the firmware stops them 250 ms after the last serial command.

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_bringup && colcon test-result --verbose
```

## Structure

```
config/            controllers.yaml, ekf.yaml
python/rvr_bringup launch helpers (calibration merging)
launch/            launch files
tools/             rvr_characterise Python package (opt-in, needs the robot)
scripts/           ros2 run entry points
test/characterise/ pytest suite for the tool
test/bringup/      configuration tests; test_rvr_mock_launch.py runs the full stack with hardware:=mock
test/              launch and tool tests
doc/validation/    validation reports
```

## License

MIT — see [LICENSE](../LICENSE).
