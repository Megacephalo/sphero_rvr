## 1. Stack

- [x] 1.1 Failing tests: `use_stamped_vel` in `controllers.yaml`, Gazebo remap, and the mock launch test driving with `TwistStamped` (topic type, motion, late command, stop)
- [x] 1.2 Set `use_stamped_vel: true`; remap `/diff_drive_controller/cmd_vel` in `rvr.launch.py` and `sphero_rvr.gazebo.xacro`; update the READMEs in English and Traditional Chinese
- [x] 1.3 Full test suite passes on the laptop

## 2. Robot

- [x] 2.1 Bring the branch to the robot, rebuild, and run the mock launch test there
- [x] 2.2 Drive the real robot with a timestamped command (confirm with the user first: robot suspended, or on a clear floor): done with the robot lifted, all four directions, wheels at rest within 0.6 s of the last command

## 3. After the merge into `main`

- [ ] 3.1 Update `docs/` (`README.md`, `02-ros2-integration.md`, `04-deployment-and-migration.md`), which is not on this branch, and sync the Notion mirror
