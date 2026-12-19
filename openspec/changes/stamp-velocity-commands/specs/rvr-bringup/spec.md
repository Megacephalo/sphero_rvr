## ADDED Requirements

### Requirement: Timestamped velocity commands
In every backend the stack SHALL accept velocity commands on `/cmd_vel` as
`geometry_msgs/msg/TwistStamped`, and SHALL NOT subscribe to `/cmd_vel` with any other type.

#### Scenario: Command topic type
- **WHEN** the stack runs with `hardware:=mock`
- **THEN** `diff_drive_controller` subscribes to `/cmd_vel`, and `geometry_msgs/msg/TwistStamped` is the only type subscribed on it

#### Scenario: Timestamped command moves the robot
- **WHEN** a constant 0.2 m/s forward command with current timestamps is published on `/cmd_vel` for 2 s with `hardware:=mock`
- **THEN** `/odom` reports an x displacement of 0.4 m within the tolerance for ramp-up, and |y| < 0.01 m

#### Scenario: Gazebo uses the same topic
- **WHEN** the model is expanded with `hardware:=gazebo`
- **THEN** the `gz_ros2_control` plugin remaps `/diff_drive_controller/cmd_vel` to `/cmd_vel`

### Requirement: Watchdog uses the command timestamp
The stack SHALL measure the age of a velocity command from its header timestamp and SHALL NOT
execute a command older than `cmd_vel_timeout` (0.5 s).

#### Scenario: Late command is not executed
- **WHEN** 0.2 m/s forward commands stamped 1.0 s in the past are published on `/cmd_vel` for 1 s with `hardware:=mock`
- **THEN** both wheel velocities stay 0 and `/odom` does not move

#### Scenario: Commands stop
- **WHEN** `/cmd_vel` messages stop for longer than `cmd_vel_timeout` with `hardware:=mock`
- **THEN** both wheel velocities become 0
