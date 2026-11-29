## Context

- Laptop: x86_64, Humble, `10.42.50.1`, `ROS_DOMAIN_ID=0`. Robot: Jetson Orin (`orin-sphero-wifi`,
  `10.42.50.10`), Humble, `ROS_DOMAIN_ID=10`. Both on the `10.42.50.0/24` Wi-Fi network.
- Neither machine sets `RMW_IMPLEMENTATION`, so both run FastDDS. No package in the workspace
  uses FastDDS-specific APIs or XML profiles (the ZED wrapper only uses the generic `rmw_*` QoS
  types).
- `ros-humble-rmw-zenoh-cpp` 0.1.11 is available from apt on both machines.
- rmw_zenoh (Humble branch README): nodes find each other through a router `rmw_zenohd`;
  without one there is no discovery (session multicast scouting is off). Nodes check for the
  router once by default (`ZENOH_ROUTER_CHECK_ATTEMPTS` unset = 1) and continue; a router
  started later is picked up. The default router config listens on `tcp/[::]:7447` and crashes
  on IPv4-only hosts. `ZENOH_CONFIG_OVERRIDE="key=value;key=value"` patches any config key.
  Humble cannot talk to Iron or later.

## Goals / Non-Goals

**Goals:** both hosts on one Humble sync with a check that proves it; all ROS traffic on
Zenoh; robot reachable from the laptop with no multicast; one-variable rollback.

**Non-Goals:** shared memory, security, DDS bridging (see proposal).

## Decisions

### D1. Version parity first, as a script

`check_ros_versions.sh <a.txt> <b.txt>` compares two `dpkg-query -W -f='${Package} ${Version}\n'
'ros-humble-*'` listings. It ignores the Debian build suffix (`-1jammy.<date>`), since the same
upstream release is built at different dates per architecture. It prints each package whose
upstream version differs and exits non-zero if any differ. Packages installed on only one host
are reported separately and do not fail the check (the laptop has desktop tools the robot does
not need).

`setup_zenoh.sh --dump-versions` prints the local listing. The laptop compares itself with the
robot with `ssh orin-sphero-wifi setup_zenoh.sh --dump-versions`.

*Alternative*: a lockfile of pinned versions. Rejected: ROS apt only serves the latest sync, so
old pins cannot be reinstalled. Parity plus holding the Zenoh packages is what can be enforced.

### D2. One router per host, laptop connects to robot

- Robot router: listens on `tcp/0.0.0.0:7447` (replaces the IPv6 default), connects to nothing.
- Laptop router: listens on `tcp/0.0.0.0:7447` and connects to `tcp/<robot-ip>:7447`.
- Nodes keep the default session config (peer mode, connect to the local router), so nothing
  in the stack needs to know the network.

The laptop dials the robot because the robot is the fixed part of the system. When the laptop
is away the robot runs alone. Router config is set with `ZENOH_CONFIG_OVERRIDE` in the systemd
unit, not a copied JSON5 file. A copied default goes stale when the package is upgraded; an
override only states what we change.

*Alternative*: multicast scouting across hosts. Rejected: unreliable over Wi-Fi, which is the
reason for leaving DDS.

### D3. Router as a systemd service, not part of the launch file

`rmw-zenohd.service` (system unit, runs as the invoking user, `Restart=on-failure`, after
`network-online.target`) sources `/opt/ros/humble/setup.bash` and runs
`ros2 run rmw_zenoh_cpp rmw_zenohd`. The `ros2` CLI, rviz, rosbag and tests all need a router,
not only `rvr.launch.py`, so it must be up whenever the machine is.

### D4. Environment

`RMW_IMPLEMENTATION=rmw_zenoh_cpp` and `ROS_DOMAIN_ID=10` are exported in
`~/bashrc_aliases.sh` on both hosts. `setup_zenoh.sh --print-env` prints these lines; the
script does not edit shell rc files.

### D5. Hold the Zenoh packages

`setup_zenoh.sh` runs `apt-mark hold ros-humble-rmw-zenoh-cpp ros-humble-zenoh-cpp-vendor` after
installing. Zenoh routers and sessions must share a protocol version, and a routine
`apt upgrade` on one host must not break the other. Upgrading Zenoh means unholding on both
hosts, upgrading both, re-running the parity check, then holding again.

### D6. Script interface (mirrors `setup_chrony.sh`)

```
setup_zenoh.sh [--print] robot
setup_zenoh.sh [--print] laptop <robot-ip>
setup_zenoh.sh --print-env
setup_zenoh.sh --dump-versions
```

`--print` prints the systemd unit without installing anything (this is what the tests use).
The install path needs root: apt install, apt-mark hold, write the unit, enable and start it.

## Risks / Trade-offs

- [Something still runs FastDDS after the switch and is silently invisible] → `RMW_IMPLEMENTATION`
  is set in one file per host; `ros2 daemon stop` after switching; the smoke test checks
  traffic both ways.
- [Router not running, so nodes start but see nothing] → systemd unit; troubleshooting row in
  docs/08.
- [Upgrade changes `ros2_control`, `rclcpp` and other packages under the driver] → the
  full test suite runs under FastDDS after the upgrade and before Zenoh, so an upgrade
  regression is not blamed on Zenoh.
- [Throughput or latency regression] → `/joint_states` rate measured on the laptop under both
  RMWs during the bench test.
- [Crash at exit if the context is not shut down (README known issue)] → watch for it in the
  launch test and bench run; the RVR nodes run under the standard controller_manager.

## Open Questions

- None.
