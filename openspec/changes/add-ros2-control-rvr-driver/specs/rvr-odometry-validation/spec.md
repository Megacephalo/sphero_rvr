## ADDED Requirements

### Requirement: Hardware characterisation tool
The repository SHALL provide an opt-in characterisation tool, never run by `colcon test`,
that connects to the real RVR, streams `Encoders`, `Locator` and `IMU` at a configurable period,
and records to a CSV file: host receive time, raw left/right ticks, firmware odometry, IMU yaw and
any decode errors.
It SHALL also be able to record the raw serial byte stream to a file for use as golden test
vectors. The tool SHALL implement the protocol itself, depending only on the Python standard
library and `pyserial`, and SHALL NOT import or depend on the Sphero SDK.

#### Scenario: Recording session
- **WHEN** the tool runs for 10 s at a 33 ms period with the robot stationary
- **THEN** the CSV contains at least 150 samples, the median sample interval is a multiple of ≈ 20.4 ms (61 ms ± 3 ms with IMU + Locator + Encoders), and the tool reports the observed interval jitter (p50/p95/max)

#### Scenario: Independent of the Sphero SDK
- **WHEN** the tool's test suite inspects every module the tool imports
- **THEN** none of them is `sphero_sdk` or a module from it, and the tool runs on a machine where the SDK is not installed

#### Scenario: Not part of the default test suite
- **WHEN** `colcon test` runs on a machine without the robot
- **THEN** the characterisation tool is not executed

### Requirement: Calibration procedure
The repository SHALL document and script a calibration procedure producing
`ticks_per_revolution`, `wheel_radius` and effective `wheel_separation`: (1) derive ticks per
metre from at least 3 out-and-back runs against the firmware `Locator` odometry, and from it
ticks per revolution at the nominal wheel radius; (2) drive a measured straight
distance of at least 2 m to derive the effective wheel radius; (3) perform at least 3
in-place 360° rotations measured with an external reference to derive the effective wheel
separation. Results SHALL be written to the shared calibration parameter file.

#### Scenario: Calibration output
- **WHEN** the calibration script is given the measured distances and tick logs from the three procedures
- **THEN** it writes `ticks_per_revolution`, `wheel_radius` and `wheel_separation` with the number of trials and standard deviation for each

### Requirement: Ground-contact check
Procedures that need ground contact (straight-line accuracy, wheel separation, heading) SHALL
refuse to produce a result when the robot is not on the floor, detected as differential track
travel corresponding to more than 90° of rotation while the gyroscope Z rate stays below
1 °/s.

#### Scenario: Lifted robot detected
- **WHEN** a spin recording shows ±0.59 m of opposite track travel and a gyroscope Z rate of 0 °/s throughout
- **THEN** the calibration reports "robot not on the floor" and writes no wheel separation

### Requirement: Encoder direction and wrap verification
Before accuracy validation, the tool SHALL verify on the real robot that forward motion
increases both tick counters (or record the per-side sign to apply), and that reverse motion
decreases them, confirming the two's-complement interpretation.

#### Scenario: Direction check
- **WHEN** the robot is driven forward 0.5 m and then back 0.5 m via `drive_tank_si`
- **THEN** both counters increase during the forward leg, decrease during the reverse leg, and return to within 2 % of their starting values

### Requirement: Straight-line accuracy
With calibrated parameters, wheel odometry (`/odom`) SHALL report the distance of a
commanded straight run of 2 m on the reference floor surface with error ≤ 2 % of distance,
averaged over at least 5 runs, measured against tape or an external reference.

#### Scenario: 2 m straight run
- **WHEN** the robot is driven straight for a measured 2.00 m five times
- **THEN** the mean absolute distance error reported by `/odom` is ≤ 0.04 m

### Requirement: Heading accuracy with fusion
The fused heading (`/odometry/filtered`, EKF enabled) SHALL be within 5° of the externally
measured heading after one in-place 360° rotation, averaged over at least 5 trials. Wheel-only heading accuracy SHALL be measured and reported but has no pass threshold,
because track slip during skid-steer turns is expected.

#### Scenario: In-place rotation
- **WHEN** the robot rotates in place by one full turn five times
- **THEN** the mean absolute fused-heading error is ≤ 5° and the wheel-only heading error is recorded in the validation report

### Requirement: Validation report
The validation results SHALL be committed (calibration values, per-trial errors, stream
jitter, firmware version, floor surface, date) as a Markdown report in the repository, so that later
regressions can be compared against it.

#### Scenario: Report committed
- **WHEN** validation completes
- **THEN** `sphero_rvr_bringup/doc/validation/<date>.md` exists and contains every metric listed above
