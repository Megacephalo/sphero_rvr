#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "sphero_rvr_core/protocol.hpp"

namespace p = sphero_rvr_core::protocol;
using Bytes = std::vector<uint8_t>;

namespace
{
p::Packet wake(uint8_t seq)
{
  p::Packet pkt;
  pkt.flags = p::kRequestsResponse | p::kIsActivity | p::kHasTarget;
  pkt.target = 0x01;
  pkt.did = 0x13;
  pkt.cid = 0x0D;
  pkt.seq = seq;
  return pkt;
}

Bytes concat(std::initializer_list<Bytes> parts)
{
  Bytes out;
  for (const auto & part : parts) {out.insert(out.end(), part.begin(), part.end());}
  return out;
}
}  // namespace

TEST(Decoding, PacketSplitAcrossReadsIsEmittedOnceAfterEop)
{
  p::FrameDecoder decoder;
  const Bytes frame = p::encode(wake(7));
  std::vector<p::Packet> out;
  for (std::size_t i = 0; i < frame.size(); ++i) {
    auto got = decoder.feed(&frame[i], 1);
    if (i + 1 < frame.size()) {EXPECT_TRUE(got.empty());}
    out.insert(out.end(), got.begin(), got.end());
  }
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0], wake(7));
}

TEST(Decoding, SeveralPacketsInOneReadAreEmittedInOrder)
{
  p::FrameDecoder decoder;
  const Bytes data = concat({p::encode(wake(1)), p::encode(wake(2)), p::encode(wake(3))});
  auto out = decoder.feed(data);
  ASSERT_EQ(out.size(), 3U);
  EXPECT_EQ(out[2].seq, 3);
}

TEST(Decoding, GarbageAndBadChecksumAreSkipped)
{
  Bytes bad = p::encode(wake(9));
  bad[3] ^= 0x01;
  p::FrameDecoder decoder;
  auto out = decoder.feed(concat({Bytes{0x00, 0x42, 0x13}, bad, p::encode(wake(10))}));
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].seq, 10);
  EXPECT_EQ(decoder.checksum_errors(), 1U);
}

TEST(Decoding, OversizedFrameIsDiscardedAndDecodingResumes)
{
  p::FrameDecoder decoder(16);
  Bytes junk(40, 0x01);
  auto out = decoder.feed(concat({Bytes{0x8D}, junk, p::encode(wake(4))}));
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(decoder.framing_errors(), 1U);
}

TEST(Decoding, ExtendedFlagsAreRejected)
{
  const Bytes body{0x88, 0x13, 0x0D, 0x01};
  Bytes framed = concat({body, Bytes{p::checksum(body)}});
  const Bytes frame = concat({Bytes{0x8D}, p::escape(framed), Bytes{0xD8}});
  p::FrameDecoder decoder;
  EXPECT_TRUE(decoder.feed(frame).empty());
  EXPECT_EQ(decoder.header_errors(), 1U);
}

TEST(Decoding, ResponseErrorCodeIsNamedAndUnknownIsPreserved)
{
  EXPECT_EQ(p::error_name(0x00), "success");
  EXPECT_EQ(p::error_name(0x07), "bad_data_value");
  EXPECT_EQ(p::error_name(0x0A), "target_unavailable");
  EXPECT_EQ(p::error_name(0x42), "unknown(0x42)");
}

TEST(Decoding, FuzzedStreamsNeverCrashAndValidFramesSurvive)
{
  std::mt19937 rng(1234);
  p::FrameDecoder decoder;
  for (int i = 0; i < 500; ++i) {
    Bytes noise(rng() % 64);
    for (auto & b : noise) {b = static_cast<uint8_t>(rng());}
    decoder.feed(noise);
  }
  auto out = decoder.feed(concat({Bytes{0xD8}, p::encode(wake(42))}));
  ASSERT_FALSE(out.empty());
  EXPECT_EQ(out.back(), wake(42));
}

TEST(GoldenFrames, EveryFrameCapturedFromTheRobotRoundTrips)
{
  std::ifstream in(std::string(SPHERO_RVR_FIXTURES) + "/rvr_frames.txt");
  ASSERT_TRUE(in.good());
  std::string line;
  int frames = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {continue;}
    std::istringstream fields(line);
    std::string direction, name, hex;
    fields >> direction >> name >> hex;
    Bytes frame;
    for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
      frame.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    }
    p::FrameDecoder decoder;
    auto out = decoder.feed(frame);
    ASSERT_EQ(out.size(), 1U) << name;
    EXPECT_EQ(p::encode(out[0]), frame) << name;
    ++frames;
  }
  EXPECT_EQ(frames, 20);
}
