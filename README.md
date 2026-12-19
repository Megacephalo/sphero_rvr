[繁體中文](README.zh-TW.md)

# sphero_rvr

ROS 2 software stack for the Sphero RVR / RVR+ tracked robot: a C++ `ros2_control` driver
that commands the tracks and returns precise wheel odometry from the RVR's encoder ticks, plus
the robot model and bringup.

> **Status:** implemented and tested (225 automated tests, also passing on the Jetson Orin);
> bench-characterised on the robot. Floor validation of odometry accuracy is pending. Work is
> tracked in the OpenSpec change
> [`add-ros2-control-rvr-driver`](openspec/changes/add-ros2-control-rvr-driver/).

## Prerequisites

- Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop` or `ros-humble-ros-base`), on
  x86_64 (development laptop) or ARM64 (Jetson Orin); the packages build natively on both
- Every other dependency (`ros2_control`, `ros2_controllers`, `robot_localization`, `xacro`,
  `pyserial`, test tools, …) is declared in the `package.xml` files and installed by `rosdep`
  (see [Installation](#installation))
- For the real robot: Jetson Orin (or other Linux host) wired to the RVR UART
  (default `/dev/ttyTHS1`, 115200 baud), with your user in the `dialout` group
- For editing specs: [OpenSpec](https://github.com/Fission-AI/OpenSpec) CLI (`openspec`)

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/Megacephalo/sphero_rvr.git
cd ~/ros2_ws
rosdep install --from-paths src/sphero_rvr --ignore-src -y
colcon build --packages-up-to sphero_rvr_bringup
source install/setup.bash
```

The launch file also starts the ZED 2i, and the robot model then includes it. Both need
`zed_wrapper` from `zed-ros2-wrapper`, the ZED SDK and CUDA; without them pass `use_camera:=false`.
rosdep cannot install the wrapper, so import it before `rosdep install`:

```bash
cd ~/ros2_ws && vcs import src < src/sphero_rvr/sphero_rvr.repos   # needs python3-vcstool
```

Simulation backends (`hardware:=gazebo`, `hardware:=isaac`) are placeholders for future Gazebo /
Isaac Sim integration; their plugins are deliberately not declared as dependencies.

## Running

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py                  # real robot and ZED 2i — moves on /cmd_vel
ros2 launch sphero_rvr_bringup rvr.launch.py use_camera:=false                  # without the camera
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock use_camera:=false   # no hardware
ros2 launch sphero_rvr_description display.launch.py          # model in RViz
```

Drive from another computer with the terminal program of
[`sphero_rvr_teleop`](sphero_rvr_teleop/README.md), or with any `geometry_msgs/TwistStamped`
source on `/cmd_vel`:

```bash
ros2 run sphero_rvr_teleop teleop
# or the generic keyboard node
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link
```

A plain `Twist` is ignored. Outputs: `/odom` (wheel odometry),
`/odometry/filtered` (EKF), `/imu/data`, `/joint_states`, `/tf`. Package READMEs list every
argument and parameter. Architecture, protocol, class and sequence diagrams are in the
[technical documentation](docs/README.md) (Traditional Chinese).

## Deploying on the Jetson Orin

1. UART: the RVR is wired to `/dev/ttyTHS1` (115200 8N1). Make sure no serial console uses that
   port (`systemctl status nvgetty`) and that your user is in `dialout`
   (`sudo usermod -aG dialout $USER`, then log in again).
2. Get the code and build:
   ```bash
   cd ~/ros2_ws/src && git clone git@github.com:Megacephalo/sphero_rvr.git
   cd ~/ros2_ws && rosdep install --from-paths src/sphero_rvr --ignore-src -y
   colcon build --packages-up-to sphero_rvr_bringup && source install/setup.bash
   ```
3. Check the link without moving the robot:
   `ros2 run sphero_rvr_core rvr_hil_smoke` (should print `PASS`).
4. Launch: `ros2 launch sphero_rvr_bringup rvr.launch.py`.
5. Real-time priority (recommended): allow `rtprio 99` for your user in
   `/etc/security/limits.d/`, then log in again; the controller loop then runs as `SCHED_FIFO` 50
   and the serial I/O thread as `SCHED_FIFO` 60.
6. Time synchronisation with the development laptop (chrony; the laptop serves time to the robot
   network even without internet):
   ```bash
   sudo sphero_rvr_bringup/scripts/setup_chrony.sh server 10.42.50.0/24   # on the laptop
   sudo sphero_rvr_bringup/scripts/setup_chrony.sh client 10.42.50.1      # on the robot
   chronyc tracking                                                       # on the robot
   ```

Only one program may own the UART: stop the legacy `sphero_rvr_ros2` node (or any
`rvr_characterise` run) first.

## Migrating from `sphero_rvr_ros2`

| Legacy | Replacement |
|---|---|
| `ros2 run sphero_rvr_ros2 rvrp_node` | `ros2 launch sphero_rvr_bringup rvr.launch.py` |
| topic `sphero/odom/unfiltered` | `/odom` (wheel odometry) or `/odometry/filtered` (EKF) |
| topic `sphero/imu` | `/imu/data` |
| parameter `port ID` | launch argument `port` / hardware parameter `port` |
| parameter `cmd_vel topic` | `/cmd_vel`, now `TwistStamped` (remap at launch if needed) |
| frames `Sphero_RVR+_*` | `base_link`, `imu_link`, `left_wheel_link`, … |

## Running the tests

```bash
cd ~/ros2_ws
colcon build --packages-up-to sphero_rvr_bringup sphero_rvr_teleop
colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup \
  sphero_rvr_description sphero_rvr_teleop
colcon test-result --verbose
```

Unit tests need no hardware; `sphero_rvr_bringup` also runs the whole stack against the mock
backend. Tests that need the physical robot (`rvr_hil_smoke`, `rvr_characterise`) are opt-in
and are never run by `colcon test`.

## Project structure

```
sphero_rvr/
├── docs/                      technical documentation (Traditional Chinese): architecture, protocol, diagrams
├── sphero_rvr.repos           optional source dependencies for vcs import (zed-ros2-wrapper)
├── openspec/                  specifications and change proposals (spec-driven workflow)
├── sphero_rvr_core/           ROS-free C++ library: protocol, serial transport, RVR client
├── sphero_rvr_hardware/       ros2_control SystemInterface plugin
├── sphero_rvr_bringup/        controllers, EKF, launch files, characterisation/calibration tool, reports
├── sphero_rvr_description/    URDF/xacro model and meshes
└── sphero_rvr_teleop/         terminal program to drive the robot from another computer
```

## Development workflow

1. Changes are proposed and reviewed as OpenSpec changes under `openspec/changes/`
   (`openspec list`, `openspec show <change>`, `openspec validate --all --strict`).
2. Each task is implemented RED → GREEN → REFACTOR, one focused commit per task.
3. Completed changes are archived with `openspec archive <change>`.

## License

| Package | License |
|---|---|
| `sphero_rvr_core`, `sphero_rvr_hardware`, `sphero_rvr_bringup` | MIT — see [LICENSE](LICENSE) |
| `sphero_rvr_description` | GPLv3 — see [sphero_rvr_description/LICENSE](sphero_rvr_description/LICENSE) |

MIT follows Sphero's only open-source RVR SDK,
[sphero-sdk-microbit-makecode](https://github.com/sphero-inc/sphero-sdk-microbit-makecode);
Sphero's other RVR SDKs use a proprietary licence agreement that cannot be adopted. The model
is GPLv3 because it is derived from a GPLv3 model (see below).

This project is independent and not affiliated with or endorsed by Sphero, Inc. "Sphero" and
"RVR" are used only to describe compatibility. The proprietary Sphero SDK is not included, not
required, and no SDK source code is copied: the stack, including its tools, is standalone.

## Acknowledgements

The protocol is implemented independently, using the observable behaviour of the official
[Sphero RVR SDK](https://github.com/sphero-inc/sphero-sdk-raspberrypi-python). The robot
model is derived from [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr).
