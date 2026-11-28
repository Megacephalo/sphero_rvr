[繁體中文](README.zh-TW.md)

# sphero_rvr_core

ROS-free C++17 library implementing the Sphero API v2 protocol, a POSIX serial transport and an RVR client (drive, streaming, notifications). It has no ROS runtime dependency so it can grow into a full C++ port of the Sphero RVR SDK.

> **Status:** scaffold only. See [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md).

## Prerequisites

ROS 2 Humble; see the [repository README](../README.md#prerequisites).

## Installation

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_core
```

## Running

Not available yet.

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

GNU General Public License v3 — see [LICENSE](../LICENSE).
