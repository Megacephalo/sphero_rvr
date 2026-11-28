// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <cstdint>
#include <vector>

#include "sphero_rvr_core/protocol.hpp"
#include "sphero_rvr_core/result.hpp"
#include "sphero_rvr_core/streams.hpp"

/// Builders for the RVR commands used by the driver. Every command requests a response and is
/// marked as activity (resets the robot's inactivity timer).
namespace sphero_rvr_core::commands
{

constexpr uint8_t kNordic = 0x01;  ///< power / connection processor
constexpr uint8_t kSt = 0x02;      ///< drive and motion-sensor processor

constexpr uint8_t kPowerDevice = 0x13;
constexpr uint8_t kDriveDevice = 0x16;
constexpr uint8_t kSensorDevice = 0x18;

constexpr uint8_t kSleep = 0x01;
constexpr uint8_t kWake = 0x0D;
constexpr uint8_t kWillSleepNotify = 0x19;
constexpr uint8_t kDidSleepNotify = 0x1A;
constexpr uint8_t kSetCommandTimeout = 0x22;
constexpr uint8_t kEnableMotorStallNotify = 0x25;
constexpr uint8_t kMotorStallNotify = 0x26;
constexpr uint8_t kEnableMotorFaultNotify = 0x27;
constexpr uint8_t kMotorFaultNotify = 0x28;
constexpr uint8_t kDriveTankSi = 0x32;
constexpr uint8_t kConfigureStreaming = 0x39;
constexpr uint8_t kStartStreaming = 0x3A;
constexpr uint8_t kStopStreaming = 0x3B;
constexpr uint8_t kClearStreaming = 0x3C;
constexpr uint8_t kStreamingDataNotify = 0x3D;

constexpr uint16_t kMinStreamPeriodMs = 33;

using streams::kAccelerometer;
using streams::kEncoders;
using streams::kGyroscope;
using streams::kLocator;
using streams::kQuaternion;

std::vector<streams::Service> imu_slot();
std::vector<streams::Service> encoder_slot();

protocol::Packet wake();
protocol::Packet drive_tank_si(float left_mps, float right_mps, float max_speed_mps);
protocol::Packet set_command_timeout(uint16_t timeout_ms);
protocol::Packet configure_streaming(uint8_t token, const std::vector<streams::Service> & svcs);
Result<protocol::Packet> start_streaming(uint16_t period_ms);
protocol::Packet stop_streaming();
protocol::Packet clear_streaming();
protocol::Packet enable_motor_stall_notify(bool enable);
protocol::Packet enable_motor_fault_notify(bool enable);

}  // namespace sphero_rvr_core::commands
