## 1. Stack

- [ ] 1.1 Failing tests: `use_stamped_vel` in `controllers.yaml`, Gazebo remap, and the mock launch test driving with `TwistStamped` (topic type, motion, late command, stop)
- [ ] 1.2 Set `use_stamped_vel: true`; remap `/diff_drive_controller/cmd_vel` in `rvr.launch.py` and `sphero_rvr.gazebo.xacro`; update the READMEs in English and Traditional Chinese
- [ ] 1.3 Full test suite passes on the laptop

## 2. Robot

- [ ] 2.1 Bring the branch to the robot, rebuild, and run the mock launch test there
- [ ] 2.2 Drive the real robot with a timestamped command (confirm with the user first: robot suspended, or on a clear floor)

## 3. After the merge into `main`

- [ ] 3.1 Update `docs/` (`README.md`, `02-ros2-integration.md`, `04-deployment-and-migration.md`), which is not on this branch, and sync the Notion mirror
