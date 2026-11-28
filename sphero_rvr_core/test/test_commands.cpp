#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "sphero_rvr_core/commands.hpp"

namespace c = sphero_rvr_core::commands;
namespace p = sphero_rvr_core::protocol;
using sphero_rvr_core::ErrorCode;
using Bytes = std::vector<uint8_t>;

TEST(Commands, WakeGoesToNordicPowerDevice)
{
  const p::Packet pkt = c::wake();
  EXPECT_EQ(pkt.target, c::kNordic);
  EXPECT_EQ(pkt.did, 0x13);
  EXPECT_EQ(pkt.cid, 0x0D);
  EXPECT_TRUE(pkt.flags & p::kRequestsResponse);
  EXPECT_TRUE(pkt.flags & p::kIsActivity);
  EXPECT_FALSE(pkt.flags & p::kHasSource);
}

TEST(Commands, TankDriveGoesToStWithTwoBigEndianFloats)
{
  const p::Packet pkt = c::drive_tank_si(0.5F, -0.25F, 1.5F);
  EXPECT_EQ(pkt.target, c::kSt);
  EXPECT_EQ(pkt.did, 0x16);
  EXPECT_EQ(pkt.cid, 0x32);
  EXPECT_EQ(pkt.payload, (Bytes{0x3F, 0x00, 0x00, 0x00, 0xBE, 0x80, 0x00, 0x00}));
}

TEST(Commands, TankDriveClampsToMaximumSpeed)
{
  EXPECT_EQ(c::drive_tank_si(3.0F, -3.0F, 1.5F).payload,
    (Bytes{0x3F, 0xC0, 0x00, 0x00, 0xBF, 0xC0, 0x00, 0x00}));
}

TEST(Commands, TankDriveReplacesNonFiniteInputsWithZero)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_EQ(c::drive_tank_si(nan, inf, 1.5F).payload, Bytes(8, 0x00));
}

TEST(Commands, CommandTimeoutIsUint16Milliseconds)
{
  const p::Packet pkt = c::set_command_timeout(250);
  EXPECT_EQ(pkt.target, c::kSt);
  EXPECT_EQ(pkt.did, 0x16);
  EXPECT_EQ(pkt.cid, 0x22);
  EXPECT_EQ(pkt.payload, (Bytes{0x00, 0xFA}));
}

TEST(Commands, ImuAndEncoderSlotsUseMeasuredLayout)
{
  const auto imu = c::configure_streaming(1, c::imu_slot());
  EXPECT_EQ(imu.target, c::kSt);
  EXPECT_EQ(imu.did, 0x18);
  EXPECT_EQ(imu.cid, 0x39);
  EXPECT_EQ(imu.payload, (Bytes{0x01, 0x00, 0x00, 0x02, 0x00, 0x04, 0x02, 0x00, 0x02, 0x02}));
  EXPECT_EQ(c::configure_streaming(2, c::encoder_slot()).payload,
    (Bytes{0x02, 0x00, 0x0B, 0x02}));
}

TEST(Commands, StartStreamingRejectsPeriodBelowMinimum)
{
  auto ok = c::start_streaming(33);
  ASSERT_TRUE(ok.ok());
  EXPECT_EQ(ok.value().cid, 0x3A);
  EXPECT_EQ(ok.value().payload, (Bytes{0x00, 0x21}));
  auto bad = c::start_streaming(20);
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.error().code, ErrorCode::kInvalidArgument);
}

TEST(Commands, StopAndClearStreaming)
{
  EXPECT_EQ(c::stop_streaming().cid, 0x3B);
  EXPECT_EQ(c::clear_streaming().cid, 0x3C);
}

TEST(Commands, MotorNotificationsAreEnabledOnSt)
{
  const auto stall = c::enable_motor_stall_notify(true);
  EXPECT_EQ(stall.target, c::kSt);
  EXPECT_EQ(stall.did, 0x16);
  EXPECT_EQ(stall.cid, 0x25);
  EXPECT_EQ(stall.payload, (Bytes{0x01}));
  EXPECT_EQ(c::enable_motor_fault_notify(true).cid, 0x27);
}

TEST(Commands, CoreTimeIsNeverPartOfTheStreamLayout)
{
  for (const auto & svc : c::imu_slot()) {EXPECT_NE(svc.id, 0x0009);}
  for (const auto & svc : c::encoder_slot()) {EXPECT_NE(svc.id, 0x0009);}
}
