#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "sphero_rvr_core/commands.hpp"
#include "sphero_rvr_core/streams.hpp"

namespace c = sphero_rvr_core::commands;
namespace p = sphero_rvr_core::protocol;
namespace s = sphero_rvr_core::streams;
using Bytes = std::vector<uint8_t>;

namespace
{
p::Packet notification(Bytes payload)
{
  p::Packet pkt;
  pkt.flags = p::kIsActivity | p::kHasSource;
  pkt.source = 0x02;
  pkt.did = 0x18;
  pkt.cid = 0x3D;
  pkt.seq = 0xFF;
  pkt.payload = std::move(payload);
  return pkt;
}
}  // namespace

TEST(Streams, EncoderNotificationDecodesRawSignedTicks)
{
  const s::Layout layout = s::Layout::standard();
  auto sample = layout.decode(notification({0x02, 0x00, 0x00, 0x03, 0xE8, 0xFF, 0xFF, 0xFF, 0x9C}));
  ASSERT_TRUE(sample.ok());
  ASSERT_TRUE(sample.value().encoders.has_value());
  EXPECT_EQ(sample.value().encoders->left, 1000);
  EXPECT_EQ(sample.value().encoders->right, -100);
}

TEST(Streams, CapturedEncoderFrameFromTheRobotDecodes)
{
  // Golden frame streaming_data_token2 payload with slot 2 = Locator + Encoders.
  const s::Layout layout({{2, {c::kLocator, c::kEncoders}}});
  auto sample = layout.decode(notification(
      {0x02, 0x80, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFC, 0, 0, 0, 0}));
  ASSERT_TRUE(sample.ok());
  EXPECT_EQ(sample.value().encoders->left, -4);
  EXPECT_EQ(sample.value().encoders->right, 0);
}

TEST(Streams, ScaledAttributeMapsFullScaleToRange)
{
  const s::Layout layout = s::Layout::standard();
  Bytes payload{0x01};
  auto put = [&payload](uint32_t v) {
      for (int sh = 24; sh >= 0; sh -= 8) {payload.push_back(static_cast<uint8_t>(v >> sh));}
    };
  for (int i = 0; i < 4; ++i) {put(0xFFFFFFFF);}   // quaternion w,x,y,z = +1
  put(0xFFFFFFFF); put(0x00000000); put(0x7FFFFFFF);  // gyro x=+2000, y=-2000, z~0
  put(0x80000000); put(0x80000000); put(0xFFFFFFFF);  // accel ~0, ~0, +16 g
  auto sample = layout.decode(notification(payload));
  ASSERT_TRUE(sample.ok());
  ASSERT_TRUE(sample.value().imu.has_value());
  const auto & imu = *sample.value().imu;
  EXPECT_NEAR(imu.quaternion[0], 1.0, 1e-6);
  EXPECT_NEAR(imu.gyro_dps[0], 2000.0, 1e-3);
  EXPECT_NEAR(imu.gyro_dps[1], -2000.0, 1e-3);
  EXPECT_NEAR(imu.gyro_dps[2], 0.0, 1e-3);
  EXPECT_NEAR(imu.accel_g[2], 16.0, 1e-4);
}

TEST(Streams, TruncatedNotificationIsAnError)
{
  const s::Layout layout = s::Layout::standard();
  EXPECT_FALSE(layout.decode(notification({0x02, 0x00, 0x00, 0x03})).ok());
}

TEST(Streams, UnknownTokenIsAnError)
{
  EXPECT_FALSE(s::Layout::standard().decode(notification({0x07, 0, 0, 0, 0})).ok());
}

TEST(Streams, TickDeltaHandlesForwardWrap)
{
  EXPECT_EQ(s::tick_delta(2147483600, -2147483596), 100);
}

TEST(Streams, TickDeltaHandlesBackwardWrap)
{
  EXPECT_EQ(s::tick_delta(-2147483596, 2147483600), -100);
}

TEST(Streams, TickDeltaWithoutWrap)
{
  EXPECT_EQ(s::tick_delta(10, 7), -3);
}
