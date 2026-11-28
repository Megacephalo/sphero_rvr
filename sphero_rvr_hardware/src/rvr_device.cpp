// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_hardware/rvr_device.hpp"

#include <chrono>
#include <memory>

#include "sphero_rvr_core/serial_transport.hpp"

namespace sphero_rvr_hardware
{

namespace
{
sphero_rvr_core::ClientConfig client_config(const DeviceParams & p)
{
  sphero_rvr_core::ClientConfig c;
  c.stream_period_ms = static_cast<uint16_t>(p.stream_period_ms);
  c.command_timeout_ms = static_cast<uint16_t>(p.command_timeout_ms);
  c.max_speed_mps = p.max_wheel_speed;
  c.io_thread_priority = p.io_thread_priority;
  return c;
}

class SerialDevice : public RvrDevice
{
public:
  explicit SerialDevice(const DeviceParams & p)
  : transport_(sphero_rvr_core::SerialConfig{p.port, p.baud_rate}),
    client_(transport_, clock_, client_config(p)) {}

  sphero_rvr_core::Status connect() override {return client_.connect();}
  void disconnect() override {client_.disconnect();}
  sphero_rvr_core::Status drive(float l, float r) override {return client_.drive_tank_si(l, r);}
  sphero_rvr_core::Snapshot snapshot() const override {return client_.snapshot();}
  sphero_rvr_core::TimePoint now() const override {return clock_.now();}
  bool io_realtime() const override {return client_.io_thread_realtime();}

private:
  sphero_rvr_core::SteadyClock clock_;
  sphero_rvr_core::PosixSerialTransport transport_;
  sphero_rvr_core::RvrClient client_;
};
}  // namespace

std::unique_ptr<RvrDevice> make_serial_device(const DeviceParams & params)
{
  return std::make_unique<SerialDevice>(params);
}

}  // namespace sphero_rvr_hardware
