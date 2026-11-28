#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "sphero_rvr_core/bytes.hpp"

using sphero_rvr_core::ByteReader;
using sphero_rvr_core::ByteWriter;
using sphero_rvr_core::ErrorCode;

TEST(Bytes, WritesUnsignedIntegersBigEndian)
{
  ByteWriter w;
  w.u8(0x12).u16(0x3456).u32(0x789ABCDE);
  EXPECT_EQ(w.bytes(), (std::vector<uint8_t>{0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE}));
}

TEST(Bytes, FloatIsBigEndianIeee754)
{
  ByteWriter w;
  w.f32(-0.25F);
  EXPECT_EQ(w.bytes(), (std::vector<uint8_t>{0xBE, 0x80, 0x00, 0x00}));
  ByteReader r(w.bytes());
  auto value = r.f32();
  ASSERT_TRUE(value.ok());
  EXPECT_FLOAT_EQ(value.value(), -0.25F);
}

TEST(Bytes, SignedIntegersRoundTrip)
{
  ByteWriter w;
  w.i8(-2).i16(-300).i32(-100);
  ByteReader r(w.bytes());
  EXPECT_EQ(r.i8().value(), -2);
  EXPECT_EQ(r.i16().value(), -300);
  EXPECT_EQ(r.i32().value(), -100);
  EXPECT_EQ(r.remaining(), 0U);
}

TEST(Bytes, ReadingPastTheEndIsAnOutOfRangeError)
{
  const std::vector<uint8_t> three{0x00, 0x00, 0x03};
  ByteReader r(three);
  auto value = r.u32();
  ASSERT_FALSE(value.ok());
  EXPECT_EQ(value.error().code, ErrorCode::kOutOfRange);
  EXPECT_EQ(r.remaining(), 3U) << "a failed read must not consume bytes";
}
