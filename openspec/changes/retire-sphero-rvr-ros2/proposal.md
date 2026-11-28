## Why

`sphero_rvr_ros2` is a Python adaptation of a third-party repository that is superseded by the
`ros2_control` stack introduced in `add-ros2-control-rvr-driver`. Keeping both in the workspace
invites two processes fighting over `/dev/ttyTHS1`, duplicate and conflicting odometry topics,
and maintenance of code we did not design. Once the new stack's validation report passes, the
legacy package must go.

## What Changes

- **BREAKING**: remove the `sphero_rvr_ros2` package (its git checkout under `ros2_ws/src`, its
  build/install artifacts, and any launch files or scripts in this workspace that start
  `rvrp_node`).
- **BREAKING**: legacy topics `sphero/odom/unfiltered`, `sphero/imu`, and the Sphero pose topic
  disappear. Consumers migrate to `/odom`, `/odometry/filtered`, `/imu/data` and `/joint_states`.
- Document the topic and parameter migration in the `sphero_rvr` root README (both languages).
- Archive the upstream repository (`Megacephalo/sphero_rvr_ros2`) with a pointer to `sphero_rvr`
  — performed by the repository owner, outside this workspace.

## Capabilities

### New Capabilities

- `legacy-driver-retirement`: the workspace builds and runs without the legacy driver, and no
  remaining file references it.

### Modified Capabilities

<!-- None -->

## Non-goals

- Porting any behaviour of the legacy node that is not already covered by the new stack.
- Deleting the upstream GitHub repository.

## Impact

- Removes `ros2_ws/src/sphero_rvr_ros2` on the development host and the dev kit.
- Any script, alias (e.g. `bashrc_aliases.sh`) or launch file that runs `rvrp_node` must be
  updated to `ros2 launch sphero_rvr_bringup rvr.launch.py`.
- Prerequisite: `add-ros2-control-rvr-driver` task 9.6 (validation report) is complete.
