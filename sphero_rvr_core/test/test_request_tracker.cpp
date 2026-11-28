#include <gtest/gtest.h>

#include <chrono>
#include <set>

#include "sphero_rvr_core/request_tracker.hpp"
#include "sphero_rvr_core/testing/fake_clock.hpp"

namespace p = sphero_rvr_core::protocol;
using sphero_rvr_core::ErrorCode;
using sphero_rvr_core::RequestTracker;
using sphero_rvr_core::testing::FakeClock;
using std::chrono::milliseconds;

namespace
{
p::Packet response(uint8_t did, uint8_t cid, uint8_t seq, uint8_t error = 0)
{
  p::Packet r;
  r.flags = p::kIsResponse;
  r.did = did;
  r.cid = cid;
  r.seq = seq;
  r.error = error;
  r.payload = {0xAA};
  return r;
}
}  // namespace

TEST(FakeClockTest, AdvancesOnlyWhenTold)
{
  FakeClock clock;
  const auto t0 = clock.now();
  clock.advance(milliseconds(250));
  EXPECT_EQ(clock.now() - t0, milliseconds(250));
}

TEST(RequestTrackerTest, MatchingResponseCompletesTheRequest)
{
  FakeClock clock;
  RequestTracker tracker;
  auto seq = tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250));
  ASSERT_TRUE(seq.ok());
  EXPECT_TRUE(tracker.complete(response(0x13, 0x0D, seq.value())));
  auto outcome = tracker.take(seq.value());
  ASSERT_TRUE(outcome.has_value());
  ASSERT_TRUE(outcome->ok());
  EXPECT_EQ(outcome->value().payload, (std::vector<uint8_t>{0xAA}));
}

TEST(RequestTrackerTest, DeviceErrorIsSurfacedWithDidAndCid)
{
  FakeClock clock;
  RequestTracker tracker;
  auto seq = tracker.begin(0x16, 0x22, clock.now() + milliseconds(250)).value();
  tracker.complete(response(0x16, 0x22, seq, 0x07));
  auto outcome = tracker.take(seq);
  ASSERT_FALSE(outcome->ok());
  EXPECT_EQ(outcome->error().code, ErrorCode::kDevice);
  EXPECT_NE(outcome->error().message.find("bad_data_value"), std::string::npos);
  EXPECT_NE(outcome->error().message.find("0x16"), std::string::npos);
  EXPECT_NE(outcome->error().message.find("0x22"), std::string::npos);
}

TEST(RequestTrackerTest, ExpiredRequestTimesOutAndReleasesItsSequence)
{
  FakeClock clock;
  RequestTracker tracker;
  auto seq = tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250)).value();
  clock.advance(milliseconds(249));
  tracker.expire(clock.now());
  EXPECT_FALSE(tracker.take(seq).has_value()) << "not yet expired";
  clock.advance(milliseconds(2));
  tracker.expire(clock.now());
  auto outcome = tracker.take(seq);
  ASSERT_TRUE(outcome.has_value());
  EXPECT_EQ(outcome->error().code, ErrorCode::kTimeout);
  EXPECT_EQ(tracker.pending(), 0U);
}

TEST(RequestTrackerTest, SequenceNumbersWrapAndNeverCollideWhilePending)
{
  FakeClock clock;
  RequestTracker tracker;
  std::set<int> in_flight;
  for (int i = 0; i < 300; ++i) {
    auto seq = tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250));
    ASSERT_TRUE(seq.ok());
    EXPECT_TRUE(in_flight.insert(seq.value()).second) << "collision at request " << i;
    if (in_flight.size() > 10) {  // complete the oldest to keep ~10 in flight
      const int oldest = *in_flight.begin();
      tracker.complete(response(0x13, 0x0D, static_cast<uint8_t>(oldest)));
      tracker.take(static_cast<uint8_t>(oldest));
      in_flight.erase(oldest);
    }
  }
}

TEST(RequestTrackerTest, ResponseForAnotherCommandDoesNotComplete)
{
  FakeClock clock;
  RequestTracker tracker;
  auto seq = tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250)).value();
  EXPECT_FALSE(tracker.complete(response(0x18, 0x3D, seq)));
  EXPECT_FALSE(tracker.take(seq).has_value());
}

TEST(RequestTrackerTest, AllSequencesInFlightIsAnError)
{
  FakeClock clock;
  RequestTracker tracker;
  for (int i = 0; i < 256; ++i) {
    ASSERT_TRUE(tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250)).ok());
  }
  auto seq = tracker.begin(0x13, 0x0D, clock.now() + milliseconds(250));
  ASSERT_FALSE(seq.ok());
  EXPECT_EQ(seq.error().code, ErrorCode::kOutOfRange);
}

TEST(RequestTrackerTest, FireAndForgetSlotFreesItselfOnResponseOrExpiry)
{
  FakeClock clock;
  RequestTracker tracker;
  auto a = tracker.begin(0x16, 0x32, clock.now() + milliseconds(250), true).value();
  auto b = tracker.begin(0x16, 0x32, clock.now() + milliseconds(250), true).value();
  EXPECT_EQ(tracker.pending(), 2U);
  EXPECT_TRUE(tracker.complete(response(0x16, 0x32, a)));
  EXPECT_EQ(tracker.pending(), 1U);
  EXPECT_FALSE(tracker.take(a).has_value());
  clock.advance(milliseconds(300));
  tracker.expire(clock.now());
  EXPECT_EQ(tracker.pending(), 0U);
  EXPECT_FALSE(tracker.take(b).has_value());
}
