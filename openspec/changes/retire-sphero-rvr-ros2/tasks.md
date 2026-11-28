## 1. Preconditions

- [ ] 1.1 Confirm `add-ros2-control-rvr-driver` validation report (task 9.6) is committed and passing

## 2. Removal

- [ ] 2.1 Add a reference-sweep check script (searches for `sphero_rvr_ros2`, `rvrp_node`, legacy topic names) and confirm it currently reports matches
- [ ] 2.2 Update every launch file, alias and helper script found by the sweep to use `sphero_rvr_bringup`
- [ ] 2.3 Move `ros2_ws/src/sphero_rvr_ros2` out of the workspace on host and dev kit; clean its build/install artifacts; run the new stack for one session
- [ ] 2.4 Delete the moved checkout; confirm `colcon list` no longer shows it and the sweep reports only migration notes

## 3. Documentation

- [ ] 3.1 Add the migration table to the root README in English and Traditional Chinese
