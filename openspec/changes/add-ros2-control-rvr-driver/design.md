## Context

- **Robot**: Sphero RVR / RVR+, a tracked skid-steer base with two drive motors (one per track),
  wheel encoders, an IMU, and two processors reachable over one UART: Nordic (target 0x01,
  power/connection) and ST (target 0x02, drive and motion sensors).
- **Host**: Jetson Orin dev kit, JetPack R36.3, Ubuntu 22.04, ROS 2 Humble, UART `/dev/ttyTHS1`
  at 115200 baud. `ros2_control`, `ros2_controllers` and `robot_localization` are installed.
- **Current state**: `sphero_rvr_ros2` (Python, adapted from a third-party repo) wraps the
  official Python SDK, drives with the firmware RC controller and republishes the firmware's
  `Locator`/`Velocity` estimate. Its stream handler compares lowercase keys (`'locator'`,
  `'velocity'`, `'gyroscope'`) against the SDK's capitalised service names, so odometry is very
  likely never published. It has no behavioural tests.
- **Reference**: the official SDK (`sphero-sdk-raspberrypi-python`, commit `e9cb1ca`) defines the
  packet format (`common/protocol`), command IDs (`common/enums`, `common/commands`) and the
  streaming slot layout (`common/sensors/sensor_streaming_control.py`). The SDK maps every
  streamed raw value linearly from `[0, uint_max]` to an attribute range; for `Encoders` the range
  is `[0, uint32_max]`, so the raw counter passes through unchanged.
- **Constraints**: unit tests run on x86 without hardware; on-robot tests are opt-in; C++17; no
  exceptions across the plugin boundary; bilingual READMEs; TDD.

## Goals / Non-Goals

**Goals:**
- Wheel odometry computed from raw encoder ticks at ≥ 30 Hz with robot-side timestamps.
- A standard `ros2_control` interface (`/cmd_vel` in; `/odom`, `/joint_states`, `/imu/data` out)
  whose upper stack is identical for real hardware, mock, Gazebo and (later) Isaac Sim.
- A ROS-free core library that can grow into a full C++ port of the Sphero SDK.
- Every requirement scenario covered by an automated test; on-robot accuracy proven by a
  committed validation report.

**Non-Goals:**
- See proposal: full SDK port, simulator setup and tuning, Nav2/SLAM, BLE, LEDs and other
  peripherals, firmware position controllers, track-slip simulation.

## Decisions

### D1. Three packages plus the description, in one repository
`sphero_rvr_core` (plain CMake library exported with ament, no ROS dependency),
`sphero_rvr_hardware` (pluginlib plugin), `sphero_rvr_bringup` (config + launch), and
`sphero_rvr_description`, all in `sphero_rvr/`.
- *Why*: the core is reusable outside ROS (future SDK port, Rust bindings, CLI tools) and can be
  tested in milliseconds; one repository keeps a cross-cutting change like this one atomic.
- *Alternatives*: a single monolithic plugin package (simpler but ties protocol code to ROS);
  keeping the description in its own repository (splits this change across two histories).

### D2. Implement the protocol in C++ instead of embedding the Python SDK
- *Why*: `ros2_control` hardware plugins are C++ and run inside the controller-manager loop;
  embedding Python (pybind11 or a subprocess bridge) would add GIL/IPC latency, deployment
  coupling, and a second failure domain. The protocol is small (framing, escaping, checksum,
  big-endian fields), and the SDK serves as an exact behavioural reference.
- *Alternative*: a Python node that integrates odometry itself. Rejected: not `ros2_control`,
  higher jitter, and does not lead towards the C++ SDK port.
- *Licensing*: the SDK is proprietary and forbids redistribution or modification, so the C++
  implementation is written independently from protocol constants and captured byte traces;
  no SDK source is copied or translated. This keeps the repository publishable under its own
  open-source license.

### D3. Layering inside `sphero_rvr_core`
```
 Transport (interface)  ← PosixSerialTransport | FakeTransport (tests)
      │ bytes
 FrameDecoder / FrameEncoder   (pure functions + incremental state machine)
      │ Packet {flags, target, source, did, cid, seq, err, payload}
 RvrClient
   ├─ RequestTracker   (seq allocation, (did,cid,seq) matching, timeouts via injected Clock)
   ├─ Commands         (wake, drive_tank_si, set_command_timeout, streaming config, notify enable)
   ├─ StreamDecoder    (slot layout → typed samples: Encoders, Imu, Gyro, Accel, Quat, CoreTime)
   └─ IoThread         (owns transport reads; publishes Snapshot; dispatches notifications)
```
- `Clock` is injected (`now()`), so timeouts, keep-alive and staleness are tested
  deterministically with a fake clock.
- Errors use `tl::expected`-style result types (a small in-house `Result<T, Error>` to avoid a new
  dependency), not exceptions.

### D4. Threading and data flow
- One I/O thread per client blocks on `Transport::read` (timeout 10 ms), feeds the decoder,
  resolves pending requests and updates a `Snapshot` (latest encoder sample, previous sample,
  IMU sample, fault/stall flags, last-sample time) under a mutex held only for a copy.
- `RvrSystemHardware::read()` copies the snapshot (non-blocking); `write()` enqueues the tank
  command, and the I/O thread's writer path sends it. Request/response calls (configure,
  wake) are only made from lifecycle callbacks, never from `read()`/`write()`.
- *Why*: the controller-manager loop must stay real-time-friendly; serial latency at 115200
  baud (~1 ms per 11 bytes) must never stall it.
- *Alternative*: a lock-free triple buffer. Deferred: the copy is tiny, and the mutex is
  uncontended in practice; it can be swapped later behind the same API.

### D5. Odometry from raw ticks, wrap-safe, robot-timestamped
- Ticks are interpreted as two's-complement int32; deltas are computed as
  `static_cast<int32_t>(static_cast<uint32_t>(new) - static_cast<uint32_t>(old))`.
- Joint position = accumulated delta × 2π / `ticks_per_revolution`; velocity = latest delta
  × 2π / tpr / Δt, where Δt comes from `CoreTime` (robot clock) when streamed, so serial jitter
  does not appear as velocity noise. Host receive time is the fallback.
- `CoreTime` is streamed in slot 3 alongside `Encoders` in slot 2 at the same period.
  Because slots arrive in separate notifications, a sample is paired with the most recent
  `CoreTime` received at or before it; the characterisation step measures whether this pairing
  is tight enough (see Open Questions).
- *Alternative*: use firmware `Locator`/`Velocity`. Rejected as the primary source because it
  is an opaque fused estimate with unknown latency; it may be exposed later for diagnostics.

### D6. Drive through tank SI commands, firmware closes the wheel-speed loop
- `drive_tank_si(left_mps, right_mps)` (0x16/0x32) is sent every `write()` (controller-manager
  rate, default 50 Hz). The firmware control-system timeout is set to 250 ms so the robot stops
  on its own if the host dies; `diff_drive_controller`'s `cmd_vel_timeout` (0.5 s) stops it if
  the command source dies.
- *Alternative*: raw motor duty cycles (`raw_motors`) with a host PID. Rejected for this change:
  the firmware loop already uses the encoders at a higher rate than we can over UART.

### D7. Backend selection in the URDF
- A `hardware` xacro argument picks the `<hardware><plugin>`:
  `real` → `sphero_rvr_hardware/RvrSystemHardware`, `mock` → `mock_components/GenericSystem`,
  `gazebo` → `gz_ros2_control/GazeboSimSystem`, `isaac` → `topic_based_ros2_control/TopicBasedSystem`.
  Joint/interface names are identical, so controllers, EKF and everything above are unchanged.
- The current `gz-sim-diff-drive-system` plugin in the base model is moved out; in the `gazebo`
  backend odometry comes from `diff_drive_controller` like on the real robot.
- The `mock` backend gives a hardware-free end-to-end launch test in CI.
- The model is driven as two joints (`left`, `right` = front wheels); rear wheels `mimic` them.

### D8. Frame names
- Link names currently embed the robot name `Sphero_RVR+` (e.g. `Sphero_RVR+_base_link`). `+` is
  outside the ROS name grammar and breaks some TF consumers. The model switches to a `prefix`
  argument (default empty) yielding `base_link`, `imu_link`, `left_wheel_link`, …

### D9. Test strategy
| Layer | Test type | Tooling |
|---|---|---|
| Protocol | unit + golden vectors captured from the real SDK | GoogleTest |
| Transport | integration against a pseudo-terminal (`openpty`) | GoogleTest |
| Client | unit with `FakeTransport` + `FakeClock` | GoogleTest/GoogleMock |
| Hardware plugin | unit with a fake client via factory injection; pluginlib load test | GoogleTest, `hardware_interface` test assets |
| Description | xacro expansion + `check_urdf` + structural assertions | pytest (`ament_cmake_pytest`) |
| Bringup | `hardware:=mock` end-to-end | `launch_testing` |
| Robot | characterisation, calibration, accuracy (opt-in) | Python tools + validation report |

Golden vectors: the characterisation tool records raw serial traffic between itself and the real
robot. Frames emitted by the robot (responses, streaming data, notifications) are independent
ground truth; host frames are validated by the robot accepting them with `success`. Selected
frames are committed as fixtures under `sphero_rvr_core/test/fixtures/`.

### D10. Standalone characterisation tool in Python
- Step 0 needs data before the C++ client exists, so the characterisation tool is a small
  Python program (`sphero_rvr_bringup/tools/rvr_characterise/`) with its **own** minimal
  implementation of the protocol (framing, escaping, checksum, wake, tank drive, command timeout,
  streaming configure/start/stop, notification decoding), depending only on `pyserial`.
- It is decoupled from the Sphero SDK: it never imports it, and a test enforces that.
- Its protocol code is unit-tested with pytest against the byte values in the specs, so the
  Python and C++ implementations are checked against the same vectors.
- It is installed but its hardware commands are never run by `colcon test`.
- A C++ equivalent built on `sphero_rvr_core` may replace it once the core is validated.
- *Alternative*: wrap the official SDK. Rejected: proprietary licence forbids publishing an
  application built on it, and it would couple the project to an unmaintained codebase.

## Risks / Trade-offs

- [Track slip makes encoder yaw unreliable] → EKF weights IMU yaw rate over wheel yaw rate;
  heading acceptance is defined on fused output only; wheel-only heading is reported, not gated.
- [Unknown encoder resolution, sign and actual stream rate] → measured first (task group 1);
  `ticks_per_revolution` is a required parameter with no default, so an uncalibrated system
  fails loudly.
- [Encoders and CoreTime arrive in different slot notifications] → pair by arrival order;
  characterisation measures pairing skew; fall back to host time if skew exceeds a threshold.
- [UART bandwidth at 115200 baud] → at 33 ms with Encoders + CoreTime + IMU + gyro + accel
  + quaternion, payload is ≈ 3 notifications × ≤ 60 bytes ≈ 5.5 kB/s, under half the ≈ 11.5 kB/s
  link budget, leaving room for 50 Hz drive commands (≈ 0.75 kB/s). Verified during
  characterisation.
- [Firmware differences between RVR and RVR+] → golden vectors and characterisation are
  recorded on this unit's firmware; firmware version is recorded in the validation report.
- [Renaming frames breaks existing consumers (`whole_model`, ZED, SLAM configs)] →
  rename is listed in tasks with a sweep of consumers in this workspace; `prefix` keeps
  multi-robot setups possible.
- [Robot falls asleep during long idle periods] → keep-awake via periodic commands and wake on
  will-sleep notification.
- [Sphero SDK licence forbids redistribution, modification, and use for competing products] →
  no SDK code in the repository and no runtime dependency on it (tools included); README states the project is unaffiliated with Sphero and uses "Sphero" and "RVR"
  only to describe compatibility. Seek clarification from Sphero before any commercial use.
- [`topic_based_ros2_control` availability on Humble] → `isaac` backend only needs to expand
  and parse in this change; runtime integration is a later change.

## Migration Plan

1. Build and validate the new stack alongside the legacy `sphero_rvr_ros2` (both cannot own the
   UART at once; run one at a time).
2. Move `sphero_rvr_description` into `sphero_rvr/` with history (`git subtree`), and move the
   standalone checkout out of `ros2_ws/src` to avoid duplicate package names.
3. After the validation report passes, apply the follow-up change `retire-sphero-rvr-ros2`,
   which removes the legacy package and documents the topic migration.
4. Rollback: the legacy package remains buildable until step 3; reverting the bringup launch
   restores the old behaviour.

## Open Questions

- Q1. Ticks per wheel revolution, counter direction per side, and wrap behaviour — measured in
  task group 1.
- Q2. Does the firmware's control-system timeout (0x16/0x22) apply to tank-drive SI commands
  as it does to RC drive? Verified on the robot in task group 1.
- Q3. Skew between `Encoders` and `CoreTime` notifications at 33 ms; decides whether robot time
  is used for velocity.
- Q4. The current front-wheel joints use `rpy="0 90 0"` (radians), which looks like an intended
  90° rotation; the wheel-axis requirement forces this to be resolved.
- Q5. Resolved with estimates: RVR ≈ 1 kg total (Sphero's published weight) split as base
  0.80 kg + 4 × 0.05 kg wheels; housing 0.20 kg. Weigh the parts to refine. Note: the motors
  use 20-pole magnetic encoders (SparkFun datasheet), a prior for Q1.
- Q6. Acceptance thresholds (2 % distance, 5° fused heading) are initial values; revisit after
  characterisation if the hardware cannot meet them or easily exceeds them.
