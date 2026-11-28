// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/commands.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "sphero_rvr_core/bytes.hpp"

namespace sphero_rvr_core::commands
{

namespace
{
protocol::Packet command(uint8_t target, uint8_t did, uint8_t cid, std::vector<uint8_t> payload = {})
{
  protocol::Packet p;
  p.flags = protocol::kRequestsResponse | protocol::kIsActivity | protocol::kHasTarget;
  p.target = target;
  p.did = did;
  p.cid = cid;
  p.payload = std::move(payload);
  return p;
}

float clamp_speed(float v, float limit)
{
  if (!std::isfinite(v)) {return 0.0F;}
  return std::clamp(v, -limit, limit);
}
}  // namespace

std::vector<streams::Service> imu_slot() {return {kQuaternion, kGyroscope, kAccelerometer};}
std::vector<streams::Service> encoder_slot() {return {kEncoders};}

protocol::Packet wake() {return command(kNordic, kPowerDevice, kWake);}

protocol::Packet drive_tank_si(float left_mps, float right_mps, float max_speed_mps)
{
  ByteWriter w;
  w.f32(clamp_speed(left_mps, max_speed_mps)).f32(clamp_speed(right_mps, max_speed_mps));
  return command(kSt, kDriveDevice, kDriveTankSi, w.bytes());
}

protocol::Packet set_command_timeout(uint16_t timeout_ms)
{
  ByteWriter w;
  w.u16(timeout_ms);
  return command(kSt, kDriveDevice, kSetCommandTimeout, w.bytes());
}

protocol::Packet configure_streaming(uint8_t token, const std::vector<streams::Service> & svcs)
{
  ByteWriter w;
  w.u8(token);
  for (const auto & s : svcs) {w.u16(s.id).u8(streams::kThirtyTwoBit);}
  return command(kSt, kSensorDevice, kConfigureStreaming, w.bytes());
}

Result<protocol::Packet> start_streaming(uint16_t period_ms)
{
  if (period_ms < kMinStreamPeriodMs) {
    return make_error(
      ErrorCode::kInvalidArgument, "stream period must be >= " +
      std::to_string(kMinStreamPeriodMs) + " ms");
  }
  ByteWriter w;
  w.u16(period_ms);
  return command(kSt, kSensorDevice, kStartStreaming, w.bytes());
}

protocol::Packet stop_streaming() {return command(kSt, kSensorDevice, kStopStreaming);}
protocol::Packet clear_streaming() {return command(kSt, kSensorDevice, kClearStreaming);}

protocol::Packet enable_motor_stall_notify(bool enable)
{
  return command(kSt, kDriveDevice, kEnableMotorStallNotify, {static_cast<uint8_t>(enable)});
}

protocol::Packet enable_motor_fault_notify(bool enable)
{
  return command(kSt, kDriveDevice, kEnableMotorFaultNotify, {static_cast<uint8_t>(enable)});
}

}  // namespace sphero_rvr_core::commands
