## ADDED Requirements

### Requirement: Request/response correlation
The client SHALL assign each outgoing command a sequence number (0–255, wrapping) and SHALL
match a response to its pending request by `(did, cid, seq)`. A request that expects a response
SHALL complete with the response, with the device error code, or with a timeout error after
the configured timeout (default 250 ms). Unsolicited packets (notifications) SHALL be routed to
registered notification handlers and never complete a pending request.

#### Scenario: Matching response completes the request
- **WHEN** a request with sequence 7 is sent and the fake transport replies with a response for the same DID, CID and sequence 7
- **THEN** the request completes successfully with that response's payload

#### Scenario: Device error is surfaced
- **WHEN** the response for a pending request carries error code `bad_data_value`
- **THEN** the request completes with an error naming `bad_data_value`, DID and CID

#### Scenario: Timeout
- **WHEN** no response arrives within the request timeout (driven by an injected fake clock)
- **THEN** the request completes with a timeout error and its sequence slot is released

#### Scenario: Sequence wrap-around
- **WHEN** 300 requests are sent in succession
- **THEN** sequence numbers wrap from 255 to 0 and no two concurrently pending requests share a sequence number

#### Scenario: Notification does not complete a request
- **WHEN** a streaming-data notification arrives while a request is pending
- **THEN** the notification handler is invoked and the pending request remains pending

### Requirement: Processor addressing
The client SHALL address each command to the processor used by the reference SDK: the Nordic
processor (target 0x01) for power commands (wake 0x13/0x0D, sleep 0x13/0x01, battery queries,
will-sleep notifications) and the ST processor (target 0x02) for drive (DID 0x16) and IMU /
locator / encoder sensor commands (DID 0x18).

#### Scenario: Wake goes to Nordic
- **WHEN** `wake()` is called
- **THEN** the encoded packet has target 0x01, DID 0x13, CID 0x0D

#### Scenario: Tank drive goes to ST
- **WHEN** `drive_tank_si(0.1, -0.1)` is called
- **THEN** the encoded packet has target 0x02, DID 0x16, CID 0x32

### Requirement: Wake and keep-awake
The client SHALL wake the robot on connect and SHALL keep it awake while connected, by sending
a drive or wake command at least once per keep-alive period (default 1 s) and by re-sending
`wake` whenever a will-sleep notification (0x13/0x19) is received.

#### Scenario: Will-sleep notification triggers wake
- **WHEN** the fake transport delivers a will-sleep notification
- **THEN** the client sends a wake command within one keep-alive period

#### Scenario: Idle keep-alive
- **WHEN** no drive command has been sent for longer than the keep-alive period
- **THEN** the client sends a keep-alive command

### Requirement: Tank drive in SI units
The client SHALL provide `drive_tank_si(left_mps, right_mps)` encoding two big-endian float32
values (left, then right) as DID 0x16 / CID 0x32. Inputs SHALL be clamped to the configured
maximum wheel speed (default 1.5 m/s) and non-finite inputs SHALL be replaced by 0.

#### Scenario: Payload layout
- **WHEN** `drive_tank_si(0.5, -0.25)` is called
- **THEN** the payload is `3F 00 00 00 BE 80 00 00`

#### Scenario: Clamping
- **WHEN** `drive_tank_si(3.0, -3.0)` is called with a 1.5 m/s limit
- **THEN** the payload encodes `1.5` and `-1.5`

#### Scenario: NaN is neutralised
- **WHEN** `drive_tank_si(NaN, 0.2)` is called
- **THEN** the payload encodes `0.0` and `0.2`

### Requirement: Firmware command timeout
On connect the client SHALL configure the RVR control-system command timeout (DID 0x16,
CID 0x22, uint16 milliseconds, default 250 ms) so that the robot stops on its own if commands
cease, and SHALL stop the motors with `drive_tank_si(0, 0)` on disconnect.

#### Scenario: Timeout configured on connect
- **WHEN** the client connects with a 250 ms command timeout
- **THEN** a packet with DID 0x16, CID 0x22 and payload `00 FA` is sent

#### Scenario: Stop on disconnect
- **WHEN** `disconnect()` is called while connected
- **THEN** a tank-drive command with both velocities 0 is sent before the transport closes

### Requirement: Streaming-service configuration
The client SHALL configure sensor streaming using the reference SDK's slot layout: for each
token slot, a configure command (DID 0x18, CID 0x39) with payload `token` followed by one
`(service_id uint16, data_size uint8)` triple per enabled service, then a start command
(DID 0x18, CID 0x3A) with the period in milliseconds (uint16). The period SHALL be rejected if
below 33 ms. The client SHALL stop (0x3B) and clear (0x3C) streaming on disconnect.

#### Scenario: Encoders and IMU enabled
- **WHEN** streaming is configured with `Quaternion` (0x0000), `Gyroscope` (0x0004) and `Accelerometer` (0x0002) in slot 1 and `Encoders` (0x000B) in slot 2, all 32-bit, at a 33 ms period
- **THEN** configure packets with payloads `01 0000 02 0004 02 0002 02` and `02 000B 02` are sent to target 0x02, followed by a start packet with payload `00 21`

#### Scenario: Delivered rate is reported
- **WHEN** encoder samples have been received for at least 1 s
- **THEN** the client reports the measured median sample interval (the firmware quantises the period to ≈ 20.4 ms steps; 33 ms requests deliver ≈ 40.8 ms)

#### Scenario: Period below minimum
- **WHEN** streaming is requested with a 20 ms period
- **THEN** configuration fails with an invalid-argument error and nothing is sent

### Requirement: Streaming data decoding
The client SHALL decode streaming-data notifications (DID 0x18, CID 0x3D, payload `token`
followed by service data in configured order) into typed samples. For each attribute the raw
unsigned integer SHALL be mapped linearly from `[0, uint_max]` to the attribute's
`[min, max]` range, using the same service definitions and ranges as the reference SDK
(e.g. Gyroscope ±2000 °/s, Accelerometer ±16 g, Quaternion ±1, IMU pitch ±180 / roll ±90 /
yaw ±180 °). `Encoders` (0x000B) SHALL be decoded without scaling: each 32-bit field is the
raw tick counter, interpreted as a two's-complement int32.

#### Scenario: Encoder sample decoded losslessly
- **WHEN** a notification for token 2 carries encoder bytes `00 00 03 E8` (left) and `FF FF FF 9C` (right)
- **THEN** the decoded sample reports left = 1000 ticks and right = -100 ticks

#### Scenario: Scaled attribute decoded
- **WHEN** a gyroscope Z field carries the raw value 0xFFFFFFFF
- **THEN** the decoded value is +2000 °/s

#### Scenario: Truncated notification ignored
- **WHEN** a notification is shorter than the configured services require
- **THEN** no sample is emitted and a decode-error counter is incremented

### Requirement: Encoder delta and wrap-around
The client SHALL provide wheel tick deltas between consecutive encoder samples computed with
modulo-2³² arithmetic so that counter wrap-around in either direction yields the correct small
signed delta.

#### Scenario: Forward wrap
- **WHEN** consecutive left samples are 2147483600 and -2147483596 (0x7FFFFFD0 then 0x80000034)
- **THEN** the left delta is +100 ticks

#### Scenario: Backward wrap
- **WHEN** consecutive right samples are -2147483596 and 2147483600
- **THEN** the right delta is -100 ticks

### Requirement: Sample timestamps
Each streaming sample SHALL carry the host monotonic receive time, taken when its frame is
decoded. The client SHALL NOT stream `CoreTime`: on the tested RVR+ firmware it is a single
constant-zero word and enabling it lowers the delivered stream rate.

#### Scenario: Samples are host-timestamped
- **WHEN** an encoder notification is decoded at fake-clock time 12.345 s
- **THEN** the resulting sample carries receive time 12.345 s

#### Scenario: CoreTime is never configured
- **WHEN** the client configures streaming on connect
- **THEN** no configure packet contains service id 0x0009

### Requirement: Motor stall and fault notifications
The client SHALL enable motor-stall (0x16/0x25) and motor-fault (0x16/0x27) notifications on
connect and SHALL report received stall (0x16/0x26: motor index, triggered) and fault
(0x16/0x28: is_fault) notifications to registered handlers.

#### Scenario: Stall reported
- **WHEN** a stall notification for motor index 1 with triggered = true arrives
- **THEN** the registered stall handler receives `(1, true)`

### Requirement: Background I/O thread
The client SHALL perform all serial reads on a dedicated thread and SHALL make the latest
encoder, IMU and status data available to other threads through a lock-protected or lock-free
snapshot that never blocks on serial I/O.

#### Scenario: Snapshot read does not block on I/O
- **WHEN** the fake transport blocks a read for 500 ms
- **THEN** a concurrent call to read the latest snapshot returns in under 1 ms

### Requirement: Real-time priority for the I/O thread
The client SHALL accept an `io_thread_priority` setting (0 = normal scheduling, 1–99 =
`SCHED_FIFO` priority). When it is non-zero the client SHALL apply it to its I/O thread on
connect; if the operating system refuses, the client SHALL keep running with normal scheduling
and report that the thread is not real-time. Out-of-range values SHALL make `connect()` fail
with an invalid-argument error before the transport is opened.

#### Scenario: Normal scheduling by default
- **WHEN** the client connects with `io_thread_priority` 0
- **THEN** `io_thread_realtime()` is false and the connection succeeds

#### Scenario: Priority granted
- **WHEN** the process may use real-time priorities (RLIMIT_RTPRIO >= 60) and the client connects with `io_thread_priority` 60
- **THEN** `io_thread_realtime()` is true and the I/O thread runs with `SCHED_FIFO` priority 60

#### Scenario: Priority refused
- **WHEN** the operating system refuses the requested priority
- **THEN** the connection still succeeds and `io_thread_realtime()` is false

#### Scenario: Out-of-range priority
- **WHEN** the client connects with `io_thread_priority` 150
- **THEN** `connect()` fails with an invalid-argument error and the transport is not opened
