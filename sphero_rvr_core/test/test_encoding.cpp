#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <vector>

#include "sphero_rvr_core/protocol.hpp"

namespace p = sphero_rvr_core::protocol;
using sphero_rvr_core::ErrorCode;
using Bytes = std::vector<uint8_t>;

namespace
{
p::Packet wake(uint8_t seq = 0x05)
{
  p::Packet pkt;
  pkt.flags = p::kRequestsResponse | p::kIsActivity | p::kHasTarget;
  pkt.target = 0x01;
  pkt.did = 0x13;
  pkt.cid = 0x0D;
  pkt.seq = seq;
  return pkt;
}
}  // namespace

TEST(Encoding, CommandWithTargetAndNoPayloadIsFramedExactly)
{
  EXPECT_EQ(p::encode(wake()), (Bytes{0x8D, 0x1A, 0x01, 0x13, 0x0D, 0x05, 0xBF, 0xD8}));
}

TEST(Encoding, ChecksumIsComplementOfLowByteOfSum)
{
  EXPECT_EQ(p::checksum(Bytes{0x1A, 0x01, 0x13, 0x0D, 0x05}), 0xBF);
}

TEST(Encoding, ReservedBytesInPayloadAreEscaped)
{
  p::Packet pkt = wake();
  pkt.payload = {0x8D, 0xD8, 0xAB};
  const Bytes frame = p::encode(pkt);
  const Bytes body(frame.begin() + 1, frame.end() - 1);
  for (uint8_t b : body) {
    EXPECT_NE(b, 0x8D);
    EXPECT_NE(b, 0xD8);
  }
  const Bytes expected{0xAB, 0x05, 0xAB, 0x50, 0xAB, 0x23};
  EXPECT_NE(std::search(body.begin(), body.end(), expected.begin(), expected.end()), body.end());
}

TEST(Encoding, EscapeRoundTripCoversEveryByteValue)
{
  Bytes all(256);
  for (int i = 0; i < 256; ++i) {all[i] = static_cast<uint8_t>(i);}
  auto back = p::unescape(p::escape(all));
  ASSERT_TRUE(back.ok());
  EXPECT_EQ(back.value(), all);
}

TEST(Encoding, InvalidEscapeSequenceIsAFramingError)
{
  auto r = p::unescape(Bytes{0xAB, 0x7F});
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, ErrorCode::kFraming);
}

TEST(Encoding, ResponseCarriesErrorByteAndOptionalSource)
{
  p::Packet pkt;
  pkt.flags = p::kIsResponse | p::kIsActivity | p::kHasSource;
  pkt.source = 0x01;
  pkt.did = 0x13;
  pkt.cid = 0x0D;
  pkt.seq = 0x00;
  pkt.error = 0x00;
  // Captured from the robot: wake response.
  EXPECT_EQ(p::encode(pkt), (Bytes{0x8D, 0x29, 0x01, 0x13, 0x0D, 0x00, 0x00, 0xB5, 0xD8}));
  EXPECT_TRUE(pkt.is_response());
}
