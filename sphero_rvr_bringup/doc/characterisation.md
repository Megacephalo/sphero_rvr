# RVR+ hardware characterisation (task group 2)

Date: 2026-11-28 · Host: Jetson Orin dev kit, `/dev/ttyTHS1` @ 115200 · Tool:
`rvr_characterise` (standalone, commit `abab0fd` and later) · Raw data kept outside the
repository (`~/ros2_ws/legacy/rvr_char_data/` on the development host).

> **Test condition:** the chassis was **deliberately suspended in the air** for these bench
> tests (tracks spinning freely). The sensors confirm it: gyroscope Z stayed at exactly 0 °/s and IMU yaw at −0.15 ° during
> in-place "spins" whose track travel corresponds to ≈ 378 °; no forward-acceleration pulse
> on 0 → 0.3 m/s starts and stops; constant ≈ 7 ° static tilt. Results that depend only on the
> encoders and the firmware are valid; anything needing ground contact is deferred.

## Link and addressing

| Item | Result |
|---|---|
| Wake with SDK-style addressing (target `0x01`/`0x02`, no source) | `success`, reply flags `0x29`, source `0x01` |
| Wake with MakeCode-style addressing (`0x11`/`0x12`, source `0x01`) | `success` |
| Request round trip | ≈ 5 ms |
| Checksum / framing errors over all sessions | 0 / 0 |

Decision: default addressing `0x01` (Nordic) / `0x02` (ST), no source byte.

## Streaming rate (Q3-related)

The delivered period is quantised to multiples of ≈ 20.4 ms with a minimum of two ticks:

| Configuration (slots) | Requested | Delivered median |
|---|---|---|
| Encoders | 33 ms | 40.8 ms |
| Encoders | 40 ms | 40.8 ms |
| Encoders | 100 ms | 101.6 ms |
| Encoders + Gyroscope | 50 ms | 61.1 ms |
| Encoders + Quaternion/Gyroscope/Accelerometer | 33 ms | 40.9 ms |
| IMU + Locator/Encoders + CoreTime | 33 ms | 61.4 ms |

Host receive-time jitter: p50 61.36 ms, p95 61.78 ms, max 62.2 ms (≈ ±0.5 ms).

Decision: driver streams **Encoders (slot 2) + Quaternion, Gyroscope, Accelerometer (slot 1)**
at a 33 ms request → **24.5 Hz** delivered. The spec's 30 Hz assumption is corrected.

## CoreTime (Q3)

On both processors `CoreTime` arrives as a single 32-bit word that is always `0`, and enabling
it lowers the delivered rate. **Robot timestamps are unavailable**; samples are timestamped
with the host monotonic receive time (jitter above).

## Encoder direction and wrap (Q1)

Out-and-back at 0.2 m/s, 2.5 s per leg (≈ 0.5 m), three runs:

- Forward: both counters strictly increase. Reverse: both decrease.
- Return error after a full out-and-back: 0.4 % of the leg (limit 2 %).
- Counters are signed int32 (e.g. `FFFFFFFC` = −4 at rest). No per-side sign flip needed.
- Stationary noise: ±4 ticks.

## Ticks per metre / per revolution (Q1)

Reference: the firmware's own odometry (`Locator`), 6 legs:

| | Value |
|---|---|
| Ticks per metre | **7767.7 ± 5.3** (0.07 %) |
| Ticks per revolution at `wheel_radius` 0.033 m | **1610.6** |
| Left/right tick ratio | 0.988 – 0.998 (left ≈ 0.6 % fewer) |

`ticks_per_revolution` and `wheel_radius` only matter as their ratio; ground-truth distance is
validated later with a tape measure (task 9.3) on the floor.

## Firmware command timeout (Q2)

One `drive_tank_si(0.2, 0.2)` after setting a 250 ms timeout, then silence: wheels start at
103 ms and stop by **400 ms** (timeout + deceleration), travelling 335 ticks (4.3 cm).
**The firmware timeout applies to tank-drive SI.**

## Deferred (need the robot on the floor)

- Effective wheel separation from in-place rotation vs gyro yaw.
- Straight-line and heading accuracy (tasks 9.3, 9.4).

## Golden fixtures

`sphero_rvr_core/test/fixtures/rvr_frames.txt`: 20 frames — every command used, its response,
streaming notifications for slots 1–3, and real escape cases in both directions.

## Bench validation of the C++ driver (chassis suspended)

- `rvr_hil_smoke`: connects in 23–32 ms; 40.0 ms median encoder interval, IMU present, 0 decode
  errors. With `--drive` (0.1 m/s, 1 s): left +731, right +753 ticks (≈ 0.095 m incl. ramp).
- `rvr.launch.py hardware:=real`: all three controllers active; `/odom` and
  `/odometry/filtered` at 25 Hz, `/imu/data` and `/joint_states` at 50 Hz; the EKF owns
  `odom → base_link`.
- `/cmd_vel` path: 0.1 m/s for 2 s → odom +0.245 m (= 2.5 s × 0.1 m/s; the controller holds the
  last command for `cmd_vel_timeout` 0.5 s), yaw +0.45°; +0.5 rad/s for 2 s → odom yaw +70.8°
  (expected 71.6°) with the left track reversing and the right advancing. Twist returns to 0.

## Real-time scheduling on the Orin

With `rtprio 99` granted through `/etc/security/limits.d`, `rvr.launch.py hardware:=real` runs the
controller loop as `SCHED_FIFO` 50 and the serial I/O thread as `SCHED_FIFO` 60 (checked with
`ps -L -o tid,cls,rtprio`); the remaining 19 threads stay `SCHED_OTHER`. `/odom` 24.6 Hz.
