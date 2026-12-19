## ADDED Requirements

### Requirement: Plugin registration
`sphero_rvr_hardware` SHALL export a `hardware_interface::SystemInterface` plugin named
`sphero_rvr_hardware/RvrSystemHardware` via pluginlib, loadable by `controller_manager` on
ROS 2 Humble.

#### Scenario: Plugin is discoverable
- **WHEN** pluginlib's class loader for `hardware_interface::SystemInterface` lists available classes
- **THEN** `sphero_rvr_hardware/RvrSystemHardware` is present and can be instantiated

### Requirement: Hardware parameters
The plugin SHALL read the following `<hardware>` parameters from the URDF: `port`
(default `/dev/ttyTHS1`), `baud_rate` (default 115200), `ticks_per_revolution` (required, no
default), `wheel_radius` (m, required), `stream_period_ms` (default 33),
`command_timeout_ms` (default 250), `max_wheel_speed` (m/s, default 1.5),
`stale_data_timeout_ms` (default 200), `front_reversed` (`true` or `false`, default `false`). Missing required or out-of-range parameters SHALL make
`on_init` return `ERROR` with a message naming the parameter.

#### Scenario: Missing ticks_per_revolution
- **WHEN** the plugin is initialised from hardware info without `ticks_per_revolution`
- **THEN** `on_init` returns `ERROR` and logs that `ticks_per_revolution` is required

#### Scenario: Defaults applied
- **WHEN** only the required parameters are provided
- **THEN** the plugin uses `/dev/ttyTHS1`, 115200 baud, 33 ms streaming, 250 ms command timeout

### Requirement: Selectable front
When `front_reversed` is `true`, the robot's front SHALL be the RVR's own rear: the plugin SHALL
swap and negate the left and right tracks in both the commands and the encoder states, and SHALL
turn the IMU axes by 180° about z.

#### Scenario: Forward command with a reversed front
- **WHEN** `front_reversed` is `true` and both joints are commanded 10 rad/s at `wheel_radius` 0.033 m
- **THEN** both RVR tracks are commanded -0.33 m/s, and the joint positions increase as the RVR counts down

#### Scenario: Turning with a reversed front
- **WHEN** `front_reversed` is `true` and the robot turns left
- **THEN** the reported yaw rate is positive, as without `front_reversed`

### Requirement: Joint and sensor interfaces
The plugin SHALL require exactly two joints in its `<ros2_control>` block, one per side, each
with a `velocity` command interface and `position` and `velocity` state interfaces, and SHALL
identify left and right joints by the `side` joint parameter (`left` or `right`). When a
`<sensor>` with the IMU state interfaces (`orientation.{x,y,z,w}`,
`angular_velocity.{x,y,z}`, `linear_acceleration.{x,y,z}`) is declared, the plugin SHALL
export and update them.

#### Scenario: Wrong joint count
- **WHEN** the hardware info declares three joints
- **THEN** `on_init` returns `ERROR`

#### Scenario: Interfaces exported
- **WHEN** the plugin is initialised with two valid joints and an IMU sensor
- **THEN** it exports 2 command interfaces and 4 + 10 state interfaces with the declared names

### Requirement: Lifecycle behaviour
`on_configure` SHALL open the transport and connect the client (wake, set command timeout,
configure streaming) and fail with `ERROR` if the robot does not respond. `on_activate` SHALL
zero the commands, latch the current encoder counts as the position origin, and start
accepting commands. `on_deactivate` SHALL send a zero-velocity command. `on_cleanup` and
`on_shutdown` SHALL disconnect the client and close the transport.

#### Scenario: Robot not responding
- **WHEN** `on_configure` is called and the fake transport never answers the wake request
- **THEN** `on_configure` returns `ERROR` within 1 s

#### Scenario: Activation latches position origin
- **WHEN** the latest encoder sample is (5000, -3000) ticks at activation
- **THEN** both joint position states read 0.0 rad immediately after `on_activate`

#### Scenario: Deactivation stops the robot
- **WHEN** `on_deactivate` is called while the last command was non-zero
- **THEN** a tank-drive command with both velocities 0 is sent

### Requirement: State conversion from encoder ticks
In `read()`, the plugin SHALL compute each joint's position as the accumulated wrap-safe tick
delta since activation times `2π / ticks_per_revolution` (rad), and each joint's velocity as
the tick delta between the two most recent encoder samples times `2π / ticks_per_revolution`,
divided by the host receive-time difference between those samples. `read()` SHALL NOT block
on serial I/O.

#### Scenario: Position from ticks
- **WHEN** `ticks_per_revolution` is 1000 and the left encoder has advanced 2500 ticks since activation
- **THEN** the left joint position state is 5π rad

#### Scenario: Velocity from consecutive samples
- **WHEN** two consecutive samples received 41 ms apart differ by 41 ticks with `ticks_per_revolution` 1000
- **THEN** the joint velocity state is 2π rad/s

#### Scenario: No new sample since last read
- **WHEN** `read()` is called twice with no new encoder sample in between
- **THEN** positions are unchanged and velocities keep their last computed value

### Requirement: Command conversion
In `write()`, the plugin SHALL convert each joint's velocity command (rad/s) to wheel surface
speed (m/s) by multiplying by `wheel_radius`, and send them with `drive_tank_si(left, right)`
at the controller-manager update rate. Non-finite commands SHALL be sent as 0.

#### Scenario: rad/s to m/s
- **WHEN** commands are left = 10 rad/s, right = -10 rad/s with `wheel_radius` 0.033 m
- **THEN** `drive_tank_si(0.33, -0.33)` is sent

### Requirement: Stale-data and fault safety
`read()` SHALL return `ERROR` (so that `controller_manager` deactivates the hardware) when no
encoder sample has been received for longer than `stale_data_timeout_ms` or the transport
reports an I/O error. Until the first sample arrives, that time SHALL be counted from the
moment the robot was connected. A motor-fault notification SHALL also cause `read()` to return
`ERROR`. A motor-stall notification SHALL be logged (throttled) but SHALL NOT stop the robot.

#### Scenario: Encoder stream stops
- **WHEN** the last encoder sample is 250 ms old with a 200 ms stale timeout
- **THEN** `read()` returns `ERROR`

#### Scenario: First encoder sample still on its way
- **WHEN** `read()` is called 20 ms after connecting and no encoder sample has arrived yet
- **THEN** `read()` returns `OK` and the joint states stay at zero

#### Scenario: Encoder stream never starts
- **WHEN** no encoder sample has arrived 210 ms after connecting with a 200 ms stale timeout
- **THEN** `read()` returns `ERROR`

#### Scenario: Motor fault
- **WHEN** a motor-fault notification with is_fault = true is received
- **THEN** the next `read()` returns `ERROR` and a zero-velocity command is sent

### Requirement: Testability without hardware
The plugin SHALL obtain its RVR client through a factory that tests can override, so that the
whole lifecycle, `read()` and `write()` are unit-tested against a fake client.

#### Scenario: Plugin tested with fake client
- **WHEN** the plugin unit tests run on a machine without a serial device
- **THEN** all lifecycle, read and write tests pass

### Requirement: I/O thread priority parameter
The plugin SHALL accept the hardware parameter `io_thread_priority` (integer 0–99, default 0)
and pass it to the RVR client. When a non-zero priority is requested but not granted, the plugin
SHALL log a warning naming the required `rtprio` limit and continue. The robot description SHALL
set `io_thread_priority` to 60 for the `real` backend, above the controller manager's loop
priority (50), so that encoder data is never starved by the control loop.

#### Scenario: Priority passed to the device
- **WHEN** the plugin is initialised with `io_thread_priority` 60
- **THEN** the device is created with I/O thread priority 60

#### Scenario: Default is normal scheduling
- **WHEN** `io_thread_priority` is not given
- **THEN** the device is created with I/O thread priority 0

#### Scenario: Out-of-range value
- **WHEN** `io_thread_priority` is 120
- **THEN** `on_init` returns `ERROR`

#### Scenario: Refused priority is not fatal
- **WHEN** priority 60 is requested and the device reports that its I/O thread is not real-time
- **THEN** `on_configure` returns `SUCCESS`
