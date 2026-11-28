// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include "sphero_rvr_core/result.hpp"

namespace sphero_rvr_core
{

/// Byte transport to the robot. Implementations: PosixSerialTransport, testing::FakeTransport.
class Transport
{
public:
  virtual ~Transport() = default;

  virtual Status open() = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;

  /// Write every byte or fail.
  virtual Status write(const std::vector<uint8_t> & data) = 0;

  /// Return the bytes available within `timeout` (possibly none); an I/O error is distinct
  /// from an empty read and closes the transport.
  virtual Result<std::vector<uint8_t>> read(std::chrono::milliseconds timeout) = 0;
};

}  // namespace sphero_rvr_core
