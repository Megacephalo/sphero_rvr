[繁體中文](README.zh-TW.md)

# sphero_rvr_description

URDF/xacro model and meshes of the Sphero RVR / RVR+ tracked robot, plus the complete sensor
platform used in this project (RVR base, housing, ZED 2i camera).

> **Status:** being reworked by the OpenSpec change
> [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/) (task group 7):
> a `<ros2_control>` block with a selectable hardware backend, ROS-compliant frame names, valid
> inertials, and new launch files. The description below reflects the current state.

## Prerequisites

- ROS 2 Humble with `robot_state_publisher`, `joint_state_publisher`, `xacro`, `rviz2`
- For `whole_model.urdf.xacro` only: `zed2i_ros2_description` in the same workspace; `whole_robot.launch.py` additionally reads its default RViz config from
  `robot_playground`

## Installation

```bash
cd ~/ros2_ws
colcon build --packages-select sphero_rvr_description
source install/setup.bash
```

## Running

```bash
# RVR base only, with RViz
ros2 launch sphero_rvr_description sphero_rrvr_model.launch.py

# Full platform (RVR + housing + ZED 2i); RViz is off by default
ros2 launch sphero_rvr_description whole_robot.launch.py enable_rviz2:=true
```

`whole_robot.launch.py` arguments:

| Argument | Default | Meaning |
|---|---|---|
| `urdf_file` | `model/whole_model.urdf.xacro` | xacro file to expand |
| `rviz_config` | `robot_playground/params/sphero_rvr_view.rviz` | RViz configuration |
| `enable_rviz2` | `false` | start RViz |

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_description
colcon test-result --verbose
```

`test/test_model_inertials.py` checks that the RVR base and housing models parse with
`check_urdf` and that every link has a physically valid inertial (positive mass, valid tensor,
total RVR mass ≈ 1 kg, wheel inertia of a solid cylinder). Known issues, fixed in task group 7: the full
platform model does not parse yet (the ZED 2i is attached by `zed2i_camera_link` instead of its
root `zed2i_base_link`); and the current launch files fail flake8 and are
replaced in task group 7, which also adds model tests (xacro expansion, `check_urdf`, joint
axes, backend selection).

## Physical properties

Masses are xacro properties: `base_mass` (0.80 kg) and `wheel_mass` (0.05 kg) in
`sphero_rvr.urdf.xacro`, `housing_mass` (0.20 kg) in `housing.urdf.xacro`. The RVR total
follows Sphero's published weight of about 1 kg; the split between parts and the housing mass
are estimates — weigh the parts and update these values. Inertia tensors are computed from the
collision geometry.

## Project structure

```
launch/
  sphero_rrvr_model.launch.py   RVR base in RViz
  whole_robot.launch.py         full platform
  single_robot_test_view.rviz
meshes/                         STL meshes (base, wheels, housing)
model/
  sphero_rvr.urdf.xacro         RVR base, wheels, Gazebo Sim diff-drive plugin
  housing.urdf.xacro            sensor housing
  whole_model.urdf.xacro        RVR + housing + ZED 2i
  inertials.xacro               solid box / wheel inertial macros
  materials.urdf                colours
test/
  test_model_inertials.py       model and inertial tests
```

## License and acknowledgements

This model is derived from the `sphero_rvr_description` package of
[ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr) (University of
Innsbruck), which is licensed under GPLv3. This package is therefore distributed under the
GNU General Public License v3 — see [LICENSE](LICENSE).
