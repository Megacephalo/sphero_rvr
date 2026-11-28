## ADDED Requirements

### Requirement: Valid, parseable model
`sphero_rvr_description` SHALL produce, for every supported xacro argument combination, a URDF
that `check_urdf` parses without errors; in particular every `<inertial>` element SHALL contain
`<mass>` and `<inertia>`.

#### Scenario: All backends parse
- **WHEN** the model is expanded with `hardware:=real`, `mock`, `gazebo` and `isaac` and each result is passed to `check_urdf`
- **THEN** every invocation succeeds with no errors

#### Scenario: Full platform parses
- **WHEN** `whole_model.urdf.xacro` (RVR + housing + ZED 2i) is expanded and passed to `check_urdf`
- **THEN** it parses with a single root link, the ZED 2i being attached through its own root link

### Requirement: Driven wheel joints
The model SHALL declare one driven `continuous` joint per side (left and right), with the
wheel rotation axis aligned to the base frame's lateral (y) axis such that positive joint
velocity on both sides moves the robot towards base-frame +x. The remaining wheel joints SHALL
`mimic` the driven joint on the same side.

#### Scenario: Positive rotation drives forward
- **WHEN** the expanded URDF is loaded with urdfdom and both driven joints' axes are expressed in the base frame
- **THEN** each axis is parallel to base-frame y and the right-hand rotation sense yields forward (+x) motion at the contact point

#### Scenario: Rear wheels mimic front
- **WHEN** the expanded URDF is inspected
- **THEN** each non-driven wheel joint has a `<mimic>` referencing the driven joint on its side with multiplier 1

### Requirement: ros2_control block with selectable backend
The model SHALL include a `<ros2_control type="system">` block declaring the two driven joints
(velocity command; position and velocity state; `side` parameter) and an IMU `<sensor>`. The
hardware plugin SHALL be selected by the xacro argument `hardware` (default `real`):
`real` → `sphero_rvr_hardware/RvrSystemHardware`, `mock` → `mock_components/GenericSystem`,
`gazebo` → `gz_ros2_control/GazeboSimSystem`, `isaac` →
`topic_based_ros2_control/TopicBasedSystem`. Joint and interface names SHALL be identical
across backends.

#### Scenario: Backend selects plugin
- **WHEN** the model is expanded with `hardware:=mock`
- **THEN** the `<hardware><plugin>` element is `mock_components/GenericSystem`

#### Scenario: Interfaces identical across backends
- **WHEN** the joint and interface names are extracted from the `<ros2_control>` block for each backend
- **THEN** all four sets are identical

#### Scenario: Unknown backend rejected
- **WHEN** the model is expanded with `hardware:=foo`
- **THEN** xacro fails with an error naming the allowed values

### Requirement: Hardware parameters in the model
The `real` backend's `<hardware>` block SHALL pass `port`, `ticks_per_revolution`,
`wheel_radius` and the other `rvr-hardware-interface` parameters from xacro arguments, with
calibrated values kept in a single parameter file shared with the controller configuration.

#### Scenario: Calibrated values propagate
- **WHEN** the model is expanded with `ticks_per_revolution:=1234`
- **THEN** the `real` `<hardware>` block contains `<param name="ticks_per_revolution">1234</param>`

### Requirement: ROS-compliant frame names
The model SHALL use frame names that contain only `[A-Za-z0-9_]` and are prefixed by the xacro
argument `prefix` (default empty), with a base frame `<prefix>base_link` and an IMU frame
`<prefix>imu_link` fixed to the base at the RVR's IMU location.

#### Scenario: Default frame names
- **WHEN** the model is expanded with default arguments
- **THEN** it contains links `base_link` and `imu_link` and no link name contains `+`

### Requirement: Simulator plugins isolated from the base model
The base model SHALL NOT contain simulator-specific drive or joint-state plugins (such as
`gz-sim-diff-drive-system`). Simulator integration SHALL live in separate xacro files included
only for the corresponding backend, so that odometry in every backend is produced by
`diff_drive_controller`.

#### Scenario: Real backend has no Gazebo plugins
- **WHEN** the model is expanded with `hardware:=real`
- **THEN** it contains no `<gazebo>` elements

#### Scenario: Gazebo backend loads gz_ros2_control
- **WHEN** the model is expanded with `hardware:=gazebo`
- **THEN** it contains the `gz_ros2_control-system` plugin and no `gz-sim-diff-drive-system` plugin

### Requirement: Launch files rewritten and lint-clean
The legacy launch files (`sphero_rrvr_model.launch.py`, `whole_robot.launch.py`) SHALL be
replaced by newly written launch files, and the package SHALL pass `ament_lint_common`
(including flake8 and pep257) with no suppressed checks other than copyright.

#### Scenario: Lint passes
- **WHEN** `colcon test --packages-select sphero_rvr_description` runs
- **THEN** all lint tests pass

#### Scenario: Display launch works with the base model only
- **WHEN** the new display launch file is started with `rviz:=false` in a launch_testing test
- **THEN** `robot_state_publisher` publishes `/robot_description` containing `base_link`

### Requirement: Real-time I/O priority on the real robot
The `real` backend's `<hardware>` block SHALL set `io_thread_priority` from the xacro argument
`io_thread_priority` (default 60).

#### Scenario: Default priority in the description
- **WHEN** the model is expanded with `hardware:=real`
- **THEN** the `<hardware>` block contains `<param name="io_thread_priority">60</param>`
