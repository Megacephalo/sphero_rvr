## ADDED Requirements

### Requirement: Single launch entry point
`sphero_rvr_bringup` SHALL provide `rvr.launch.py` that starts `robot_state_publisher`,
`controller_manager` (`ros2_control_node`), and spawns `joint_state_broadcaster`,
`imu_sensor_broadcaster` and `diff_drive_controller`, with launch arguments `hardware`
(default `real`), `use_ekf` (default `true`), `use_camera` (default `true`), `prefix`, `port`,
`params_file`, `ekf_file`, `zed_params_file` and `calibration_file`. It SHALL also start the ZED 2i
through `zed_wrapper` when `use_camera` is true.

#### Scenario: Camera by default
- **WHEN** `rvr.launch.py` is expanded with default arguments
- **THEN** it includes the ZED 2i camera beside the chassis, and no node publishes `map` -> `odom`

#### Scenario: One TF tree
- **WHEN** `use_camera` is true
- **THEN** the camera frames are below the base frame in the robot model, and `zed_wrapper` publishes neither TF nor its own model

#### Scenario: Camera package missing
- **WHEN** `use_camera` is true and `zed_wrapper` is not installed
- **THEN** the launch fails with a message that names `use_camera:=false`

#### Scenario: Mock bringup comes up
- **WHEN** `rvr.launch.py hardware:=mock` is launched in a launch_testing test
- **THEN** within 15 s all three controllers report state `active`

### Requirement: Standard topics and frames
In every backend the stack SHALL accept velocity commands on `/cmd_vel`, publish wheel
odometry on `/odom` (`nav_msgs/Odometry`, frame `odom` → child = the model's base frame `<prefix>base_link`, launch argument `prefix`), joint states on
`/joint_states`, IMU data on `/imu/data` (frame = the model's IMU frame), and, when `use_ekf` is true,
fused odometry on `/odometry/filtered`. Exactly one node SHALL publish the `odom` → base-frame
transform: the EKF when `use_ekf` is true, otherwise `diff_drive_controller`.

#### Scenario: Command produces odometry motion in mock
- **WHEN** a constant 0.2 m/s forward `/cmd_vel` is published for 2 s with `hardware:=mock`
- **THEN** `/odom` reports x displacement of 0.4 m ± 10 % and |y| < 0.01 m

#### Scenario: Single TF publisher for odom
- **WHEN** the stack runs with `use_ekf:=true`
- **THEN** `diff_drive_controller` has `enable_odom_tf: false` and the `odom` → base-frame transform is published only by the EKF node

### Requirement: Controller configuration from calibration
`diff_drive_controller` SHALL be configured with `wheel_radius` and `wheel_separation` taken
from the same calibrated parameter file used by the URDF, and SHALL publish twist covariance
values set from the validation results.

#### Scenario: Shared calibration file
- **WHEN** `wheel_radius` is changed in the calibration file
- **THEN** both the expanded URDF and the loaded controller parameters reflect the new value

### Requirement: EKF fusion
The EKF configuration SHALL fuse wheel-odometry linear velocity (x) and yaw rate from `/odom`
and IMU yaw rate from `/imu/data`, in 2D mode, with the IMU yaw rate weighted above wheel yaw
rate to compensate for track slip during turns.

#### Scenario: EKF configuration content
- **WHEN** the EKF parameter file is loaded
- **THEN** `two_d_mode` is true, `odom0_config` enables vx and vyaw, `imu0_config` enables vyaw, and the IMU yaw-rate covariance is lower than the wheel yaw-rate covariance

### Requirement: Command watchdog
The stack SHALL stop the robot when `/cmd_vel` stops arriving, using
`diff_drive_controller`'s `cmd_vel_timeout` (default 0.5 s), in addition to the firmware
command timeout.

#### Scenario: Commands stop
- **WHEN** `/cmd_vel` messages stop for longer than `cmd_vel_timeout` with `hardware:=mock`
- **THEN** both wheel velocity commands become 0
