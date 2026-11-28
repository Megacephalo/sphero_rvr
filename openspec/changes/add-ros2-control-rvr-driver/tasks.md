Every implementation task below follows RED → GREEN → REFACTOR: write the listed test(s) first,
run them and confirm they fail for the right reason, implement the minimum to pass, refactor,
then commit. Tasks marked **[robot]** need the physical RVR and are run on the dev kit.

## 1. Repository layout and scaffolding

- [x] 1.1 Import `sphero_rvr_description` into `sphero_rvr/` with history (`git subtree`) and move the standalone checkout out of `ros2_ws/src`
- [x] 1.2 Scaffold `sphero_rvr_core` (ament_cmake, C++17, gtest/gmock wired, no ROS runtime deps, bilingual README)
- [x] 1.3 Scaffold `sphero_rvr_hardware` (ament_cmake, ros2_control/pluginlib dependencies, gtest wired, bilingual README; plugin export deferred to 6.9)
- [x] 1.4 Scaffold `sphero_rvr_bringup` (ament_cmake, `config/`, `launch/`, `tools/`, launch_testing wired, bilingual README)
- [x] 1.5 Add repository root README (English + Traditional Chinese) and confirm `colcon build`/`colcon test` pass for the new packages (description lint is covered by 7.8)

## 2. Hardware characterisation (step 0)

- [x] 2.1 Write the standalone Python characterisation tool (`sphero_rvr_bringup/tools/rvr_characterise/`, stdlib + `pyserial` only, no Sphero SDK): pytest first for framing/escaping/checksum against the spec vectors, command payloads, notification decoding, CSV writer, jitter statistics, and a no-SDK-import check
- [x] 2.2 **[robot]** Record a stationary 10 s session at 33 ms: sample count, interval p50/p95/max; CoreTime usability (Q3)
- [x] 2.3 **[robot]** Direction and wrap check: forward/reverse 0.5 m legs; record per-side sign (Q1)
- [x] 2.4 **[robot]** Measure ticks per metre / revolution against firmware `Locator` over 3 out-and-back runs (Q1)
- [x] 2.5 **[robot]** Verify the firmware command timeout stops tank-drive SI commands (Q2)
- [x] 2.6 **[robot]** Capture raw serial traffic (ours and the robot's) for wake, tank drive, timeout config, streaming configure/start/stop and data notifications; keep only frames the robot accepted or emitted; commit them as golden fixtures under `sphero_rvr_core/test/fixtures/`
- [x] 2.7 Record findings in `sphero_rvr_bringup/doc/characterisation.md` and update design Open Questions

## 3. Protocol (`sphero_rvr_core`, spec `rvr-serial-protocol`)

- [x] 3.1 Big-endian pack/unpack helpers for u8/u16/u32/i8/i16/i32/float32, with out-of-range errors
- [x] 3.2 Checksum computation and validation
- [x] 3.3 Escape/unescape including invalid escape sequences
- [x] 3.4 Header flags model and packet encoder (target/source optional fields, response error byte)
- [x] 3.5 Incremental frame decoder: split reads, multiple frames, garbage, bad checksum, oversize frame, extended flags
- [x] 3.6 Error-code mapping including `unknown` with raw byte
- [x] 3.7 Golden-vector tests: encode and decode every fixture from 2.6 byte-exactly

## 4. Serial transport (`sphero_rvr_core`, spec `rvr-serial-transport`)

- [x] 4.1 `Transport` interface and `FakeTransport` test double
- [x] 4.2 `PosixSerialTransport` open in raw 8N1 at configured baud, verified against a pseudo-terminal
- [x] 4.3 Missing-device and permission-denied errors (permission message mentions `dialout`)
- [x] 4.4 Bounded-time reads (timeout bounds) and full writes
- [x] 4.5 Disconnection reported as I/O error and `is_open == false`

## 5. RVR client (`sphero_rvr_core`, spec `rvr-client`)

- [x] 5.1 `Clock` interface and `FakeClock`; `Result<T, Error>` type
- [x] 5.2 `RequestTracker`: sequence allocation and wrap, `(did,cid,seq)` matching, device errors, timeouts
- [x] 5.3 Processor addressing for power (Nordic) vs drive/sensor (ST) commands
- [x] 5.4 `drive_tank_si` payload, clamping and NaN handling
- [x] 5.5 Command-timeout configuration on connect; stop on disconnect
- [x] 5.6 Streaming configuration (slot 1 Quaternion/Gyroscope/Accelerometer, slot 2 Encoders, 33 ms minimum, start/stop/clear, measured rate)
- [x] 5.7 Stream decoding: Encoders raw int32, scaled attributes, truncated notifications
- [x] 5.8 Wrap-safe encoder deltas (forward and backward wrap)
- [x] 5.9 Host monotonic receive timestamps; CoreTime never configured
- [x] 5.10 Wake on connect, keep-alive, wake on will-sleep notification
- [x] 5.11 Motor stall/fault notification enable and dispatch
- [x] 5.12 I/O thread and non-blocking snapshot
- [x] 5.14 `io_thread_priority`: SCHED_FIFO on the I/O thread, refusal tolerated, range checked
- [x] 5.13 **[robot]** Opt-in hardware-in-the-loop smoke test: connect, stream encoders 5 s, drive 0.1 m/s for 1 s, stop

## 6. Hardware plugin (`sphero_rvr_hardware`, spec `rvr-hardware-interface`)

- [x] 6.1 Client factory injection and fake client for tests
- [x] 6.2 Parameter parsing, defaults and errors for missing/out-of-range values
- [x] 6.3 Joint/sensor validation (`side` parameter, exactly two joints) and exported interfaces
- [x] 6.4 Lifecycle: configure (connect / not-responding), activate (latch origin), deactivate (stop), cleanup/shutdown
- [x] 6.5 `read()`: position and velocity from ticks using host receive time; no new sample case
- [x] 6.6 `write()`: rad/s → m/s, non-finite → 0
- [x] 6.7 Stale data, I/O error and motor fault → `ERROR`; stall logged only
- [x] 6.8 IMU state interfaces populated from stream samples (units: rad/s, m/s², unit quaternion)
- [x] 6.9 pluginlib export and load test
- [x] 6.10 `io_thread_priority` hardware parameter, warning when refused; description sets 60 for `real`
- [ ] 6.11 **[robot]** Verify on the dev kit that the controller loop and the I/O thread run as SCHED_FIFO

## 7. Robot description (`sphero_rvr_description`, spec `rvr-robot-description`)

- [x] 7.1 pytest harness: expand xacro per backend, run `check_urdf`, parse with urdfdom/`xml.etree`
- [x] 7.2 Valid `<inertial>` blocks with `<mass>` on every link (resolves Q5)
- [x] 7.3 ROS-compliant frame names with `prefix` argument, `base_link`, `imu_link`; sweep and update consumers in this workspace
- [x] 7.4 Wheel joint axes and origins fixed so positive rotation drives +x (resolves Q4); rear wheels mimic front
- [x] 7.5 `<ros2_control>` block with `hardware` backend argument and allowed-values check
- [x] 7.6 Hardware parameters from the shared calibration file
- [x] 7.7 Move Gazebo plugins into a `gazebo` backend xacro using `gz_ros2_control`; base model has no `<gazebo>` elements
- [x] 7.8 Replace the legacy launch files with newly written, lint-clean ones (display launch with `rviz` argument); description package passes `ament_lint_common`

## 8. Bringup (`sphero_rvr_bringup`, spec `rvr-bringup`)

- [x] 8.1 Shared calibration parameter file consumed by URDF and controllers
- [x] 8.2 `controllers.yaml`: `diff_drive_controller`, `joint_state_broadcaster`, `imu_sensor_broadcaster`, `cmd_vel_timeout`
- [x] 8.3 `rvr.launch.py` with `hardware`, `use_ekf`, `params_file`, `prefix`; mock launch test (controllers active within 15 s)
- [x] 8.4 Mock motion test: 0.2 m/s for 2 s → `/odom` x ≈ 0.4 m
- [x] 8.5 Watchdog test: stop publishing `/cmd_vel` → wheel commands 0
- [x] 8.6 EKF configuration (2D, vx + vyaw from wheels, vyaw from IMU, IMU weighted higher) and single odom TF publisher test

## 9. Calibration and validation (spec `rvr-odometry-validation`)

- [x] 9.1 Calibration script computing tpr, wheel radius, wheel separation with trial statistics and the ground-contact check; pytest with recorded logs
- [ ] 9.2 **[robot]** Run calibration and commit the calibration file
- [ ] 9.3 **[robot]** Straight-line accuracy: 5 × 2 m runs, mean error ≤ 0.04 m
- [ ] 9.4 **[robot]** Heading accuracy: 5 × 360° in-place turns, fused error ≤ 5°, wheel-only error recorded
- [ ] 9.5 Set odometry and IMU covariances from measured errors
- [ ] 9.6 Commit validation report `sphero_rvr_bringup/doc/validation/<date>.md`

## 10. Documentation and deployment

- [x] 10.1 Update every package README (English and Traditional Chinese) with usage, parameters, topics and test commands
- [x] 10.2 Document dev-kit deployment (sync, `dialout`, UART enablement, build, launch)
- [x] 10.3 Update the root README project structure and migration notes from `sphero_rvr_ros2`
