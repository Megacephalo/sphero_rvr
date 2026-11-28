// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "sphero_rvr_core/transport.hpp"

namespace sphero_rvr_core
{

struct SerialConfig
{
  std::string device = "/dev/ttyTHS1";
  int baud_rate = 115200;
};

/// POSIX serial port in raw 8N1 mode, no flow control.
class PosixSerialTransport : public Transport
{
public:
  explicit PosixSerialTransport(SerialConfig config);
  ~PosixSerialTransport() override;

  PosixSerialTransport(const PosixSerialTransport &) = delete;
  PosixSerialTransport & operator=(const PosixSerialTransport &) = delete;

  Status open() override;
  void close() override;
  bool is_open() const override {return fd_ >= 0;}
  Status write(const std::vector<uint8_t> & data) override;
  Result<std::vector<uint8_t>> read(std::chrono::milliseconds timeout) override;

private:
  SerialConfig config_;
  int fd_ = -1;
};

}  // namespace sphero_rvr_core
