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
ros2 launch sphero_rvr_bringup rvr.launch.py                      # chassis + ZED 2i — the robot moves on /cmd_vel
ros2 launch sphero_rvr_bringup rvr.launch.py use_camera:=false    # chassis alone
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock use_camera:=false   # no hardware
ros2 launch sphero_rvr_bringup rvr.launch.py use_ekf:=false       # wheel odometry only
```

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `real` | `real` or `mock` (Gazebo / Isaac Sim start `controller_manager` themselves) |
| `use_ekf` | `true` | run `robot_localization`; the EKF then owns `odom → base_link` |
| `use_camera` | `true` | start the ZED 2i through `zed_wrapper` (images, depth, IMU and camera odometry under `/zed2i/zed_node`) and add the housing and the camera to the robot model |
| `zed_params_file` | `config/zed_camera.yaml` | `zed_wrapper` parameter overrides |
| `prefix` | empty | frame prefix; base frame is `<prefix>base_link` |
| `port` | `/dev/ttyTHS1` | serial device |
| `params_file` | `config/controllers.yaml` | controller parameters |
| `ekf_file` | `config/ekf.yaml` | EKF parameters |
| `calibration_file` | `sphero_rvr_description/config/calibration.yaml` | shared calibration |

Topics: `/cmd_vel` (`geometry_msgs/TwistStamped`, in), `/odom` (wheel odometry), `/odometry/filtered`
(EKF), `/imu/data`, `/joint_states`, `/tf`. `diff_drive_controller` stops the wheels 0.5 s after
the last `/cmd_vel`; the firmware stops them 250 ms after the last serial command.

The chassis and the camera share one TF tree: `odom → base_link → zed2i_camera_link → …`. The camera's
mounting position comes from `whole_model.urdf.xacro`. The camera's own odometry is a topic only,
`/zed2i/zed_node/odom`, and the EKF does not use it here. Nothing publishes `map → odom`; that is left
to SLAM.

`/cmd_vel` carries timestamps, so recorded commands line up with the sensor data:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link
```

- A plain `geometry_msgs/Twist` is ignored, without an error.
- The 0.5 s timeout counts from the command's own timestamp, so a command that arrives late is
  not executed. Keep the clocks in sync when you drive from another host (`setup_chrony.sh`): a
  sender whose clock is behind loses commands, and one whose clock is ahead makes the robot stop
  later by the same amount.

### Middleware (Zenoh)

The stack uses `rmw_zenoh_cpp` instead of FastDDS, see
[`adopt-rmw-zenoh`](../openspec/changes/adopt-rmw-zenoh/proposal.md). Each host runs one Zenoh
router as the systemd service `rmw-zenohd`. The laptop's router dials the robot's router over
TCP, so nothing depends on multicast over Wi-Fi. Both hosts must run the same `ros-humble-*`
versions; the Zenoh packages are held with `apt-mark`.

```bash
# 1. Same ROS versions on both hosts (ROS packages only; never upgrade JetPack/L4T this way)
sudo apt update && sudo apt install --only-upgrade 'ros-humble-*'      # on both hosts
scripts/setup_zenoh.sh --dump-versions > /tmp/laptop.txt                 # on the laptop
ssh orin-sphero-wifi '~/ros2_ws/src/sphero_rvr/sphero_rvr_bringup/scripts/setup_zenoh.sh --dump-versions' > /tmp/robot.txt
scripts/check_ros_versions.sh /tmp/laptop.txt /tmp/robot.txt             # must exit 0

# 2. Install rmw_zenoh, hold it, start the router
sudo scripts/setup_zenoh.sh robot                  # on the robot
sudo scripts/setup_zenoh.sh laptop 10.42.50.10     # on the laptop (robot address)
scripts/setup_zenoh.sh --print robot               # only print the systemd unit

# 3. Environment: add these lines to ~/bashrc_aliases.sh on both hosts, then `ros2 daemon stop`
scripts/setup_zenoh.sh --print-env    # export RMW_IMPLEMENTATION=rmw_zenoh_cpp / ROS_DOMAIN_ID=10
```

Without a running router, nodes start but see nothing (`systemctl status rmw-zenohd`). Every
process must use the same RMW: a FastDDS process cannot see the Zenoh stack. To roll back,
remove `RMW_IMPLEMENTATION` from `~/bashrc_aliases.sh` on both hosts and run `ros2 daemon stop`.
To upgrade Zenoh, `apt-mark unhold` the packages on both hosts, upgrade both, re-run the version
check, and hold them again.

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_bringup && colcon test-result --verbose
```

Under Zenoh, `test_rvr_mock_launch.py` needs the local router running (`rmw-zenohd`).

## Structure

```
config/            controllers.yaml, ekf.yaml
python/rvr_bringup launch helpers (calibration merging)
launch/            launch files
tools/             rvr_characterise Python package (opt-in, needs the robot)
scripts/           ros2 run entry points; setup_chrony.sh, setup_zenoh.sh, check_ros_versions.sh
test/characterise/ pytest suite for the tool
test/bringup/      configuration tests; test_rvr_mock_launch.py runs the full stack with hardware:=mock
test/              launch and tool tests
doc/validation/    validation reports
```

## License

MIT — see [LICENSE](../LICENSE).
