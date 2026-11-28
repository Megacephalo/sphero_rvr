// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "sphero_rvr_core/protocol.hpp"
#include "sphero_rvr_core/result.hpp"

namespace sphero_rvr_core::streams
{

/// A streaming service. Every field is 32-bit; scaled fields map [0, 2^32-1] -> [min, max],
/// raw fields are two's-complement int32 counters.
struct Service
{
  uint16_t id;
  uint8_t field_count;
  bool raw_int32;
  double min;
  double max;

  std::size_t byte_count() const {return 4U * field_count;}
  bool operator==(const Service & o) const {return id == o.id;}
};

constexpr uint8_t kThirtyTwoBit = 0x02;

constexpr Service kQuaternion{0x0000, 4, false, -1.0, 1.0};
constexpr Service kAccelerometer{0x0002, 3, false, -16.0, 16.0};
constexpr Service kGyroscope{0x0004, 3, false, -2000.0, 2000.0};
constexpr Service kLocator{0x0006, 2, false, -16000.0, 16000.0};
constexpr Service kEncoders{0x000B, 2, true, 0.0, 0.0};

struct EncoderTicks
{
  int32_t left = 0;
  int32_t right = 0;
};

struct ImuData
{
  std::array<double, 4> quaternion{1.0, 0.0, 0.0, 0.0};  ///< w, x, y, z
  std::array<double, 3> gyro_dps{};                     ///< degrees per second
  std::array<double, 3> accel_g{};                      ///< standard gravity
};

struct StreamSample
{
  std::optional<EncoderTicks> encoders;
  std::optional<ImuData> imu;
  std::optional<std::array<double, 2>> locator_m;
};

/// Maps stream tokens to the ordered services configured in each slot.
class Layout
{
public:
  explicit Layout(std::map<uint8_t, std::vector<Service>> slots);

  /// Slot 1: Quaternion, Gyroscope, Accelerometer; slot 2: Encoders (see characterisation).
  static Layout standard();

  Result<StreamSample> decode(const protocol::Packet & notification) const;

  const std::map<uint8_t, std::vector<Service>> & slots() const {return slots_;}

private:
  std::map<uint8_t, std::vector<Service>> slots_;
};

/// Signed difference new - old of two int32 counters, correct across wrap-around.
int32_t tick_delta(int32_t old_ticks, int32_t new_ticks);

}  // namespace sphero_rvr_core::streams
