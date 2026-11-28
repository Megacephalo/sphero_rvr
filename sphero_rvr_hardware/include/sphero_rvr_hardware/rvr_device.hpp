// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <memory>
#include <string>

#include "sphero_rvr_core/clock.hpp"
#include "sphero_rvr_core/result.hpp"
#include "sphero_rvr_core/rvr_client.hpp"

namespace sphero_rvr_hardware
{

struct DeviceParams
{
  std::string port = "/dev/ttyTHS1";
  int baud_rate = 115200;
  int stream_period_ms = 33;
  int command_timeout_ms = 250;
  float max_wheel_speed = 1.5F;
  int io_thread_priority = 0;  ///< 0: normal; 1-99: SCHED_FIFO for the serial I/O thread
};

/// What the hardware plugin needs from the robot; lets tests substitute a fake.
class RvrDevice
{
public:
  virtual ~RvrDevice() = default;
  virtual sphero_rvr_core::Status connect() = 0;
  virtual void disconnect() = 0;
  virtual sphero_rvr_core::Status drive(float left_mps, float right_mps) = 0;
  virtual sphero_rvr_core::Snapshot snapshot() const = 0;
  virtual sphero_rvr_core::TimePoint now() const = 0;
  /// True if the serial I/O thread runs with real-time priority.
  virtual bool io_realtime() const = 0;
};

/// Production device: RvrClient over a POSIX serial port with the steady clock.
std::unique_ptr<RvrDevice> make_serial_device(const DeviceParams & params);

}  // namespace sphero_rvr_hardware
