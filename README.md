[繁體中文](README.zh-TW.md)

# sphero_rvr

ROS 2 software stack for the Sphero RVR / RVR+ tracked robot: a C++ `ros2_control` driver
that commands the tracks and returns precise wheel odometry from the RVR's encoder ticks, plus
the robot model and bringup.

> **Status:** specification awaiting review; packages are scaffolds. Implementation follows
> the OpenSpec change [`add-ros2-control-rvr-driver`](openspec/changes/add-ros2-control-rvr-driver/)
> using test-driven development.

## Prerequisites

- Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop` or `ros-humble-ros-base`)
- `ros2_control`, `ros2_controllers`, `robot_localization`, `xacro`
  ```bash
  sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
                   ros-humble-robot-localization ros-humble-xacro
  ```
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

## Running

Not available yet. Once implemented (tasks 8.x):

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=real   # real robot
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock   # no hardware
```

## Running the tests

```bash
cd ~/ros2_ws
colcon build --packages-up-to sphero_rvr_bringup
colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup sphero_rvr_description
colcon test-result --verbose
```

Unit tests need no hardware. Tests that need the physical robot are opt-in and are never run
by `colcon test`.

## Project structure

```
sphero_rvr/
├── openspec/                  specifications and change proposals (spec-driven workflow)
├── sphero_rvr_core/           ROS-free C++ library: protocol, serial transport, RVR client
├── sphero_rvr_hardware/       ros2_control SystemInterface plugin
├── sphero_rvr_bringup/        controllers, EKF, launch files, calibration tools, validation reports
└── sphero_rvr_description/    URDF/xacro model and meshes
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
"RVR" are used only to describe compatibility. The proprietary Sphero SDK is not included and
no SDK source code is copied; the optional characterisation tool uses your own local SDK
installation.

## Acknowledgements

The protocol is implemented independently, using the observable behaviour of the official
[Sphero RVR SDK](https://github.com/sphero-inc/sphero-sdk-raspberrypi-python). The robot
model is derived from [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr).
