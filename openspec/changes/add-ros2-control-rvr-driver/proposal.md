## Why

The current ROS 2 driver (`sphero_rvr_ros2`, a Python adaptation of a third-party repo) only
republishes the RVR firmware's dead-reckoned `Locator`/`Velocity` estimate, has no behavioural
tests, and — because its sensor handler matches lowercase keys that the SDK never emits — very
likely never publishes odometry at all. We need a ROS 2-native motor driver that commands the
wheels **and** returns precise, timestamped wheel odometry derived from the RVR's encoder ticks,
so that localisation (EKF, SLAM, Nav2) has a trustworthy motion source, and so that the same
upper stack can later run unchanged against a simulator (Gazebo today, Isaac Sim later).

## What Changes

- Add `sphero_rvr_core`, a ROS-free C++17 library implementing the Sphero API v2 binary
  protocol (framing, byte-escaping, checksum, sequence matching, error codes), a serial
  transport, and an RVR client (wake/keep-awake, tank drive in SI units, command-timeout
  configuration, sensor streaming of `Encoders`, IMU, gyroscope, accelerometer, quaternion and
  `CoreTime`, motor stall/fault notifications).
- Add `sphero_rvr_hardware`, a `ros2_control` `SystemInterface` plugin exposing left/right
  wheel velocity command interfaces, wheel position/velocity state interfaces computed from
  encoder ticks, and IMU state interfaces.
- Add `sphero_rvr_bringup` with `diff_drive_controller`, `joint_state_broadcaster`,
  `imu_sensor_broadcaster` and a `robot_localization` EKF configuration plus launch files.
- Modify `sphero_rvr_description`: add a `<ros2_control>` block whose hardware backend is
  selected by a xacro argument (`real`, `mock`, `gazebo`, `isaac`), and move simulator-specific
  plugins out of the base model so simulated and real odometry come from the same controller.
- Add an opt-in calibration and validation procedure (ticks per revolution, effective track
  width) with quantitative acceptance criteria measured on the real robot.
- Move all Sphero RVR packages into one repository (`sphero_rvr/`), importing
  `sphero_rvr_description` with its history.
- **BREAKING** (follow-up change `retire-sphero-rvr-ros2`): once validation passes, the legacy
  `sphero_rvr_ros2` package and its `sphero/odom/unfiltered`, `sphero/imu` and pose topics are
  removed. Consumers switch to `/odom` (from `diff_drive_controller`), `/odometry/filtered`
  (EKF), `/imu/data` and `/joint_states`.

## Capabilities

### New Capabilities

- `rvr-serial-protocol`: encoding and decoding of Sphero API v2 packets — SOP/EOP framing,
  escaping, checksum, header flags, sequence numbers, error codes, resynchronisation after
  corrupt input.
- `rvr-serial-transport`: opening and configuring the UART, bounded-time reads and writes, and
  reporting of I/O failure or disconnection.
- `rvr-client`: request/response correlation with timeouts, wake and keep-awake, tank drive in
  SI units, control-system timeout, streaming-service configuration and decoding (including
  32-bit encoder wrap-around and `CoreTime`), motor stall/fault notifications.
- `rvr-hardware-interface`: the `ros2_control` plugin — lifecycle, exported command/state
  interfaces, tick ↔ radian and m/s ↔ rad/s conversion, safe stop behaviour, stale-data
  detection, and parameters.
- `rvr-robot-description`: URDF/xacro contract — continuous wheel joints, `<ros2_control>`
  block, selectable hardware backend, no simulator-specific drive plugin in the base model.
- `rvr-bringup`: launchable stack — controllers, broadcasters, EKF, topics and TF frames, the
  same in every backend.
- `rvr-odometry-validation`: calibration procedure and pass/fail accuracy criteria on the real
  robot.

### Modified Capabilities

<!-- None: openspec/specs/ is empty; this is the first change in the repository. -->

## Non-goals

- A complete C++ (or Rust) port of the Sphero RVR SDK. Only the commands and streams needed for
  driving and odometry are implemented, though `sphero_rvr_core` is structured so the port can
  grow from it.
- Running or tuning Isaac Sim, Gazebo worlds, SLAM or Nav2. Only the `ros2_control` backend
  switch that makes them pluggable is in scope.
- Bluetooth/BLE connectivity, LEDs, colour sensor, IR, ambient light, magnetometer.
- Driving via the RVR firmware's position controllers (drive-to-position, drive-with-heading).
- Modelling track slip in simulation.

## Impact

- **New packages**: `sphero_rvr_core`, `sphero_rvr_hardware`, `sphero_rvr_bringup`.
- **Modified package**: `sphero_rvr_description` (URDF, launch, package.xml).
- **Dependencies** (all already installed on the dev kit, ROS 2 Humble): `hardware_interface`,
  `pluginlib`, `rclcpp_lifecycle`, `controller_manager`, `diff_drive_controller`,
  `joint_state_broadcaster`, `imu_sensor_broadcaster`, `robot_localization`, `xacro`,
  `ament_cmake_gtest`, `ament_cmake_gmock`. Optional backends: `gz_ros2_control`,
  `topic_based_ros2_control`.
- **Hardware**: Jetson Orin UART `/dev/ttyTHS1` at 115200 baud; user must be in `dialout`.
- **Topics**: new `/cmd_vel` (TwistStamped or Twist per controller config), `/odom`,
  `/odometry/filtered`, `/joint_states`, `/imu/data`, `/tf`. Legacy topics are removed by the
  follow-up change.
- **Workspace layout**: packages live under `ros2_ws/src/sphero_rvr/`; the standalone
  `sphero_rvr_description` checkout must leave `src/` to avoid duplicate package names.
