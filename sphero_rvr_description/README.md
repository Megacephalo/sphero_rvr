[繁體中文](README.zh-TW.md)

# sphero_rvr_description

URDF/xacro model and meshes of the Sphero RVR / RVR+ tracked robot, plus the complete sensor
platform used in this project (RVR base, housing, ZED 2i camera).

> **Status:** reworked by the OpenSpec change
> [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/):
> ROS-compliant frames, a `<ros2_control>` block with a selectable hardware backend, shared
> calibration, valid inertials, and new launch files.

## Prerequisites

- ROS 2 Humble with `robot_state_publisher`, `joint_state_publisher`, `xacro`, `rviz2`
- For `whole_model.urdf.xacro` only (optional): `zed_wrapper` (from `zed-ros2-wrapper`, with
  the ZED SDK) in the same workspace, imported with
  `vcs import src < src/sphero_rvr/sphero_rvr.repos`. The model uses its `zed_camera` macro and
  mounts `zed2i_camera_link` on `base_link` at (0.08, 0, 0.142) m. The tests that need it are
  skipped when it is absent
- At run time the selected backend's plugin: `sphero_rvr_hardware` (`real`) or `ros2_control`
  mock components (`mock`). `gazebo` (`gz_ros2_control`) and `isaac` (`topic_based_ros2_control`)
  are placeholders for future simulation and are not declared as dependencies; install their
  plugin yourself if you use them

## Installation

```bash
cd ~/ros2_ws
rosdep install --from-paths src/sphero_rvr/sphero_rvr_description --ignore-src -y
colcon build --packages-select sphero_rvr_description
source install/setup.bash
```

## Running

```bash
ros2 launch sphero_rvr_description display.launch.py                  # RVR base in RViz
ros2 launch sphero_rvr_description display.launch.py model:=platform  # RVR + housing + ZED 2i
```

| `display.launch.py` argument | Default | Meaning |
|---|---|---|
| `model` | `base` | `base` (RVR only) or `platform` (`whole_model.urdf.xacro`) |
| `hardware` | `mock` | backend written into the description |
| `prefix` | empty | frame/joint name prefix |
| `rviz` | `true` | start RViz |
| `rviz_config` | `rviz/display.rviz` | RViz configuration |

### Model arguments (`sphero_rvr.urdf.xacro`)

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `real` | `real` → `sphero_rvr_hardware/RvrSystemHardware`, `mock` → `mock_components/GenericSystem`, `gazebo` → `gz_ros2_control/GazeboSimSystem`, `isaac` → `topic_based_ros2_control/TopicBasedSystem`; anything else fails |
| `prefix` | empty | prefix for every link and joint |
| `calibration_file` | `config/calibration.yaml` | `ticks_per_revolution`, `wheel_radius`, `wheel_separation`, `front_reversed` (which end of the RVR is the front; default `false`) |
| `ticks_per_revolution`, `wheel_radius` | from the calibration file | overrides |
| `port` | `/dev/ttyTHS1` | serial device (`real`) |
| `io_thread_priority` | `60` | SCHED_FIFO priority of the serial I/O thread (`real`); 0 disables |
| `controllers_file` | empty | controller parameters for `gz_ros2_control` (`gazebo`) |

Frames: `base_link`, `imu_link`, `left_wheel_link`, `right_wheel_link` (driven, joints
`left_wheel_joint`/`right_wheel_joint`), `rear_left_wheel_link`, `rear_right_wheel_link`
(mimic joints), `housing_link`. Positive wheel rotation drives the robot towards +x.

## Physical properties

Masses are xacro properties: `base_mass` (0.80 kg) and `wheel_mass` (0.05 kg) in
`sphero_rvr.urdf.xacro`, `housing_mass` (0.20 kg) in `housing.urdf.xacro`. The RVR total
follows Sphero's published weight of about 1 kg; the split between parts and the housing mass
are estimates — weigh the parts and update these values. Inertia tensors are computed from the
collision geometry. Geometry-free links (`imu_link`) are pure frames without inertia.

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_description
colcon test-result --verbose
```

- `test/test_model_structure.py`: every backend expands and passes `check_urdf`, unknown
  backends are rejected, interfaces are identical across backends, calibration propagates,
  frame names and prefix, wheel axes, mimic joints, Gazebo isolation, full platform parses.
- `test/test_model_inertials.py`: valid inertials, total mass ≈ 1 kg, wheel inertia.
- `test/test_display_launch.py`: `display.launch.py` publishes `/robot_description`.
- `ament_lint_common` (flake8, pep257, xmllint, …).

## Project structure

```
config/calibration.yaml              shared odometry calibration
launch/display.launch.py             robot_state_publisher + joint_state_publisher + RViz
meshes/                              STL meshes (base, wheels, housing)
model/
  sphero_rvr.urdf.xacro              RVR base, wheels, imu_link
  sphero_rvr.ros2_control.xacro      <ros2_control> block, backend selection
  sphero_rvr.gazebo.xacro            gz_ros2_control + IMU sensor (hardware:=gazebo only)
  housing.urdf.xacro                 sensor housing
  whole_model.urdf.xacro             RVR + housing + ZED 2i
  inertials.xacro                    solid box / wheel inertial macros
  materials.urdf                     colours
rviz/display.rviz
test/                                pytest and launch tests
```

## License and acknowledgements

This model is derived from the `sphero_rvr_description` package of
[ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr) (University of
Innsbruck), which is licensed under GPLv3. This package is therefore distributed under the
GNU General Public License v3 — see [LICENSE](LICENSE).
