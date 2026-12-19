## 1. Version parity

- [x] 1.1 Write failing tests for `check_ros_versions.sh` (same upstream / mismatch / one-sided), then implement it
- [x] 1.2 Add `--dump-versions` to `setup_zenoh.sh` (test first)
- [x] 1.3 User runs `sudo apt update && sudo apt install --only-upgrade 'ros-humble-*'` on laptop and robot (ROS packages only: a full upgrade on the Orin would also move JetPack/L4T packages). Run the install separately if `apt update` fails on an unrelated repository
- [x] 1.4 Parity check between laptop and robot exits 0; record the result (2026-11-29: 0 mismatches, laptop 555 / robot 358 packages, no ROS upgrades pending on either)
- [x] 1.5 Sync the robot's `sphero_rvr` checkout, rebuild on both hosts, full test suite passes under FastDDS

## 2. Zenoh setup script

- [x] 2.1 Tests for `--print robot`, `--print laptop <ip>`, invalid arguments, `--print-env`; then implement
- [x] 2.2 Implement the install path (apt install, apt-mark hold, write and enable `rmw-zenohd.service`)
- [x] 2.3 Register the new tests (picked up by the existing `test/bringup` pytest target; scripts run from the source tree like `setup_chrony.sh`)

## 3. Rollout (user runs the sudo steps)

- [x] 3.1 `sudo setup_zenoh.sh robot` on the robot; `sudo setup_zenoh.sh laptop 10.42.50.10` on the laptop
- [x] 3.2 Re-run the parity check (Zenoh packages now on both hosts); `apt-mark showhold` lists both Zenoh packages (2026-11-29: rmw_zenoh 0.1.11 on both; laptop router 10.42.50.1 connected to robot 10.42.50.10:7447)
- [x] 3.3 Add the `--print-env` lines to `~/bashrc_aliases.sh` on both hosts (laptop domain 0 → 10); `ros2 daemon stop`
- [x] 3.4 Full test suite passes under Zenoh on the laptop (2026-11-29: 249 tests, 0 failures, 1 skip = zed2i not in workspace; no exit crashes)
- [x] 3.5 Cross-host talker/listener in both directions
- [ ] 3.6 Bench test with the robot suspended (confirm with the user first): `/joint_states` rate on the laptop ≥ 95 % of the rate on the robot; also record the FastDDS figure
- [x] 3.7 Rollback drill: unset `RMW_IMPLEMENTATION`, confirm FastDDS works, switch back (2026-11-29: ros2 doctor reported rmw_fastrtps_cpp, robot talker reached laptop listener; alias files never changed, so the shells stay on Zenoh)

## 4. Documentation

- [ ] 4.1 Update `docs/08-deployment-and-operations.md`: topology (domain 10, routers), setup steps, troubleshooting rows (no router, mixed RMW, version mismatch)
- [x] 4.2 Update the bringup README in English and Traditional Chinese
