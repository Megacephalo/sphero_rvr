// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/streams.hpp"

#include <string>
#include <utility>

#include "sphero_rvr_core/bytes.hpp"

namespace sphero_rvr_core::streams
{

Layout::Layout(std::map<uint8_t, std::vector<Service>> slots)
: slots_(std::move(slots)) {}

Layout Layout::standard()
{
  return Layout({{1, {kQuaternion, kGyroscope, kAccelerometer}}, {2, {kEncoders}}});
}

Result<StreamSample> Layout::decode(const protocol::Packet & n) const
{
  if (n.payload.empty()) {
    return make_error(ErrorCode::kOutOfRange, "empty streaming notification");
  }
  const auto slot = slots_.find(n.payload[0]);
  if (slot == slots_.end()) {
    return make_error(
      ErrorCode::kInvalidArgument, "unconfigured stream token " +
      std::to_string(n.payload[0]));
  }
  std::size_t needed = 1;
  for (const Service & svc : slot->second) {needed += svc.byte_count();}
  if (n.payload.size() < needed) {
    return make_error(ErrorCode::kOutOfRange, "truncated streaming notification");
  }

  ByteReader reader(n.payload, 1);
  StreamSample sample;
  ImuData imu;
  bool has_imu = false;
  for (const Service & svc : slot->second) {
    std::array<double, 4> scaled{};
    std::array<int32_t, 4> raw{};
    for (uint8_t f = 0; f < svc.field_count; ++f) {
      const uint32_t v = reader.u32().value();  // length checked above
      raw[f] = static_cast<int32_t>(v);
      scaled[f] = svc.min + (static_cast<double>(v) / 4294967295.0) * (svc.max - svc.min);
    }
    if (svc == kEncoders) {
      sample.encoders = EncoderTicks{raw[0], raw[1]};
    } else if (svc == kQuaternion) {
      imu.quaternion = scaled;
      has_imu = true;
    } else if (svc == kGyroscope) {
      imu.gyro_dps = {scaled[0], scaled[1], scaled[2]};
      has_imu = true;
    } else if (svc == kAccelerometer) {
      imu.accel_g = {scaled[0], scaled[1], scaled[2]};
      has_imu = true;
    } else if (svc == kLocator) {
      sample.locator_m = std::array<double, 2>{scaled[0], scaled[1]};
    }
  }
  if (has_imu) {sample.imu = imu;}
  return sample;
}

int32_t tick_delta(int32_t old_ticks, int32_t new_ticks)
{
  return static_cast<int32_t>(static_cast<uint32_t>(new_ticks) - static_cast<uint32_t>(old_ticks));
}

}  // namespace sphero_rvr_core::streams
