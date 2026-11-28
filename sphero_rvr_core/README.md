[繁體中文](README.zh-TW.md)

# sphero_rvr_core

ROS-free C++17 library implementing the Sphero API v2 protocol, a POSIX serial transport and an RVR client (drive, streaming, notifications). It has no ROS runtime dependency so it can grow into a full C++ port of the Sphero RVR SDK.

> **Status:** protocol, serial transport and RVR client implemented and unit-tested. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_core
```

## Running

A library, not an executable. Typical use:

```cpp
sphero_rvr_core::PosixSerialTransport transport({"/dev/ttyTHS1", 115200});
sphero_rvr_core::SteadyClock clock;
sphero_rvr_core::RvrClient rvr(transport, clock);
if (rvr.connect().ok()) {            // wake, command timeout, streaming
  rvr.drive_tank_si(0.1F, 0.1F);     // m/s per track — the robot moves
  auto snap = rvr.snapshot();        // latest encoder ticks, IMU, faults
}
```

### Hardware-in-the-loop smoke test

```bash
ros2 run sphero_rvr_core rvr_hil_smoke            # connect, stream 5 s, report — no motion
ros2 run sphero_rvr_core rvr_hil_smoke --drive    # also drives 0.1 m/s for 1 s — the robot moves
```

## Running the tests

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_core && colcon test-result --verbose
```

## Structure

```
include/sphero_rvr_core/   public headers
src/                        implementation
test/                       GoogleTest unit tests
test/fixtures/              golden serial frames captured from the official SDK
```

## License

MIT — see [LICENSE](../LICENSE).
