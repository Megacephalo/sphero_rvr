## Why

The stack runs on two machines (development laptop and Jetson Orin dev kit) over Wi-Fi with
the default FastDDS RMW. DDS discovery over Wi-Fi is multicast-heavy and fragile, and every
later package (SLAM, ZED, navigation) adds traffic and tuning that would make a later switch
expensive. Switching to `rmw_zenoh_cpp` now, while no FastDDS-specific configuration exists,
costs almost nothing.

A check on 2026-11-29 also showed that the two machines are **not** on the same ROS sync:
194 `ros-humble-*` packages differ upstream (e.g. `rclcpp` 16.0.19 vs 16.0.21,
`ros2_control` 2.53.1 vs 2.54.3). Zenoh requires matching protocol versions on every host,
so version parity becomes an explicit, checkable requirement of this change.

## What Changes

- Bring both machines onto the same Humble sync and keep them there: a version-parity check
  script compares the installed `ros-humble-*` packages of two hosts.
- **BREAKING**: both machines use `RMW_IMPLEMENTATION=rmw_zenoh_cpp`. Processes still on
  FastDDS can no longer talk to the stack.
- **BREAKING**: both machines use `ROS_DOMAIN_ID=10` (laptop changes from 0).
- A Zenoh router (`rmw_zenohd`) runs as a systemd service on each host. The laptop's router
  connects to the robot's router over TCP; no multicast discovery across Wi-Fi.
- `setup_zenoh.sh` (same pattern as `setup_chrony.sh`) installs and configures this for the
  `robot` and `laptop` roles and holds the Zenoh packages at the installed version.
- Deployment docs and READMEs (English and Traditional Chinese) describe the new middleware.

## Capabilities

### New Capabilities

- `rvr-middleware`: version parity between hosts, Zenoh router topology, environment and
  rollback for the RVR stack's ROS 2 middleware.

### Modified Capabilities

<!-- None -->

## Non-goals

- Zenoh shared-memory transport (revisit when ZED image topics are measured).
- Zenoh access control / TLS (`zenoh_security_tools`).
- Bridging to DDS (`zenoh-bridge-dds`); every process moves to Zenoh together.
- Changes to node, controller or launch code: the RMW is selected at runtime.

## Impact

- Both machines: upgrade only `ros-humble-*` packages (never JetPack/L4T on the Orin), install `ros-humble-rmw-zenoh-cpp`, a new systemd
  unit `rmw-zenohd.service`, and environment changes in `~/bashrc_aliases.sh`.
- `sphero_rvr_bringup/scripts/`: new `setup_zenoh.sh` and `check_ros_versions.sh` with tests.
- `docs/08-deployment-and-operations.md` and the bringup README (both languages).
- Rollback: unset `RMW_IMPLEMENTATION` on both machines; FastDDS stays installed.
