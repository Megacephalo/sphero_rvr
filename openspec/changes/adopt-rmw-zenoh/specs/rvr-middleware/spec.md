## ADDED Requirements

### Requirement: Host version parity check
The bringup package SHALL provide `check_ros_versions.sh`. Given two `ros-humble-*` package
listings, it reports every package whose upstream version differs, ignoring the Debian build
suffix. It exits non-zero if any shared package differs.

#### Scenario: Identical upstream versions with different build dates
- **WHEN** both listings contain `ros-humble-rclcpp 16.0.21-1jammy.20260907.1` and `ros-humble-rclcpp 16.0.21-1jammy.20261105.2`
- **THEN** the script exits 0 and reports no mismatch

#### Scenario: Upstream version mismatch
- **WHEN** one listing has `ros-humble-rclcpp 16.0.19-1jammy.20260304.1` and the other `ros-humble-rclcpp 16.0.21-1jammy.20260907.1`
- **THEN** the script exits non-zero and prints `ros-humble-rclcpp 16.0.19 16.0.21`

#### Scenario: Package installed on one host only
- **WHEN** a package appears in only one listing
- **THEN** it is listed under a separate "only on" heading and does not by itself cause a non-zero exit

### Requirement: Hosts on the same ROS sync
The laptop and the robot SHALL have no upstream version mismatch among shared `ros-humble-*`
packages before and after this change is applied.

#### Scenario: Parity check between laptop and robot
- **WHEN** `check_ros_versions.sh` compares the laptop's listing with the robot's
- **THEN** it exits 0

### Requirement: Zenoh router per host
`setup_zenoh.sh` SHALL generate a systemd unit that runs `rmw_zenohd` with a router listening
on `tcp/0.0.0.0:7447`. For the `laptop` role, the router also connects to `tcp/<robot-ip>:7447`.

#### Scenario: Robot role
- **WHEN** `setup_zenoh.sh --print robot` runs
- **THEN** the unit runs `ros2 run rmw_zenoh_cpp rmw_zenohd`, its `ZENOH_CONFIG_OVERRIDE` sets `listen/endpoints=["tcp/0.0.0.0:7447"]` and sets no connect endpoint, and it restarts on failure

#### Scenario: Laptop role
- **WHEN** `setup_zenoh.sh --print laptop 10.42.50.10` runs
- **THEN** the unit's `ZENOH_CONFIG_OVERRIDE` also sets `connect/endpoints=["tcp/10.42.50.10:7447"]`

#### Scenario: Missing or invalid arguments
- **WHEN** the role is unknown, or `laptop` is given without a robot address
- **THEN** the script prints usage to stderr and exits non-zero without installing anything

### Requirement: Zenoh environment
Both hosts SHALL run every ROS process with `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
`ROS_DOMAIN_ID=10`. `setup_zenoh.sh --print-env` SHALL print exactly these exports.

#### Scenario: Printed environment
- **WHEN** `setup_zenoh.sh --print-env` runs
- **THEN** stdout contains `export RMW_IMPLEMENTATION=rmw_zenoh_cpp` and `export ROS_DOMAIN_ID=10`

### Requirement: Zenoh packages held
The install path of `setup_zenoh.sh` SHALL mark `ros-humble-rmw-zenoh-cpp` and
`ros-humble-zenoh-cpp-vendor` as held so routine upgrades cannot split versions across hosts.

#### Scenario: Held after install
- **WHEN** `apt-mark showhold` runs on either host after setup
- **THEN** both packages are listed

### Requirement: Stack works over Zenoh across hosts
With routers running on both hosts, the RVR stack on the robot SHALL be fully usable from the
laptop over Zenoh.

#### Scenario: Test suite under Zenoh
- **WHEN** `colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup sphero_rvr_description` runs with `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and the local router running
- **THEN** all tests pass

#### Scenario: Cross-host traffic both ways
- **WHEN** `demo_nodes_cpp talker` runs on one host and `listener` on the other, in both directions
- **THEN** the listener receives messages

#### Scenario: Robot topics at full rate on the laptop
- **WHEN** `rvr.launch.py hardware:=real` runs on the robot (robot suspended) and `ros2 topic hz /joint_states` runs on the laptop
- **THEN** the measured rate is at least 95 % of the rate measured on the robot itself

### Requirement: Rollback to FastDDS
FastDDS SHALL stay installed. Unsetting `RMW_IMPLEMENTATION` on both hosts SHALL restore the
previous middleware without reinstalling anything.

#### Scenario: Rollback
- **WHEN** `RMW_IMPLEMENTATION` is unset on both hosts and `ros2 daemon stop` runs
- **THEN** `ros2 doctor --report` reports `rmw_fastrtps_cpp` as the middleware and the cross-host talker/listener test passes
