#include <gtest/gtest.h>
#include <sys/resource.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "sphero_rvr_core/commands.hpp"
#include "sphero_rvr_core/rvr_client.hpp"
#include "sphero_rvr_core/testing/fake_clock.hpp"
#include "sphero_rvr_core/testing/fake_transport.hpp"

namespace c = sphero_rvr_core::commands;
namespace p = sphero_rvr_core::protocol;
using sphero_rvr_core::ClientConfig;
using sphero_rvr_core::ErrorCode;
using sphero_rvr_core::RvrClient;
using sphero_rvr_core::SteadyClock;
using sphero_rvr_core::testing::FakeClock;
using sphero_rvr_core::testing::FakeTransport;
using std::chrono::milliseconds;
using Bytes = std::vector<uint8_t>;

namespace
{
/// Emulates the robot on top of FakeTransport: answers requests, records decoded commands.
class RobotEmulator
{
public:
  explicit RobotEmulator(FakeTransport & t)
  : transport_(t)
  {
    transport_.set_on_write([this](const Bytes & data) {on_write(data);});
  }

  void set_silent(bool silent) {silent_ = silent;}

  std::vector<p::Packet> commands() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }

  int count(uint8_t did, uint8_t cid) const
  {
    int n = 0;
    for (const auto & pkt : commands()) {n += (pkt.did == did && pkt.cid == cid) ? 1 : 0;}
    return n;
  }

  void notify(uint8_t did, uint8_t cid, Bytes payload, uint8_t source = c::kSt)
  {
    p::Packet n;
    n.flags = p::kIsActivity | p::kHasSource;
    n.source = source;
    n.did = did;
    n.cid = cid;
    n.seq = 0xFF;
    n.payload = std::move(payload);
    transport_.push_rx(p::encode(n));
  }

  void encoders(int32_t left, int32_t right)
  {
    Bytes payload{0x02};
    for (int32_t v : {left, right}) {
      const auto u = static_cast<uint32_t>(v);
      for (int sh = 24; sh >= 0; sh -= 8) {payload.push_back(static_cast<uint8_t>(u >> sh));}
    }
    notify(c::kSensorDevice, c::kStreamingDataNotify, payload);
  }

private:
  void on_write(const Bytes & data)
  {
    for (const auto & req : decoder_.feed(data)) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        commands_.push_back(req);
      }
      if (silent_) {continue;}
      p::Packet resp;
      resp.flags = p::kIsResponse | p::kIsActivity | p::kHasSource;
      resp.source = req.target;
      resp.did = req.did;
      resp.cid = req.cid;
      resp.seq = req.seq;
      resp.error = 0;
      transport_.push_rx(p::encode(resp));
    }
  }

  FakeTransport & transport_;
  p::FrameDecoder decoder_;
  std::atomic<bool> silent_{false};
  mutable std::mutex mutex_;
  std::vector<p::Packet> commands_;
};

bool eventually(const std::function<bool()> & cond, milliseconds limit = milliseconds(1000))
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (cond()) {return true;}
    std::this_thread::sleep_for(milliseconds(2));
  }
  return cond();
}

class ClientTest : public ::testing::Test
{
protected:
  FakeTransport transport;
  RobotEmulator robot{transport};
  SteadyClock clock;
};
}  // namespace

TEST_F(ClientTest, ConnectWakesConfiguresAndStartsStreamingInOrder)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  std::vector<std::pair<int, int>> seen;
  for (const auto & cmd : robot.commands()) {seen.emplace_back(cmd.did, cmd.cid);}
  const std::vector<std::pair<int, int>> expected{
    {0x13, 0x0D}, {0x16, 0x22}, {0x16, 0x25}, {0x16, 0x27},
    {0x18, 0x39}, {0x18, 0x39}, {0x18, 0x3A}};
  ASSERT_GE(seen.size(), expected.size());
  EXPECT_EQ((std::vector<std::pair<int, int>>(seen.begin(), seen.begin() + 7)), expected);
  const auto cmds = robot.commands();
  EXPECT_EQ(cmds[1].payload, (Bytes{0x00, 0xFA}));      // 250 ms command timeout
  EXPECT_EQ(cmds[6].payload, (Bytes{0x00, 0x21}));      // 33 ms stream period
  EXPECT_TRUE(client.connected());
}

TEST_F(ClientTest, CoreTimeIsNeverConfigured)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  for (const auto & cmd : robot.commands()) {
    if (cmd.did == 0x18 && cmd.cid == 0x39) {
      for (std::size_t i = 1; i + 1 < cmd.payload.size(); i += 3) {
        EXPECT_NE((cmd.payload[i] << 8) | cmd.payload[i + 1], 0x0009);
      }
    }
  }
}

TEST_F(ClientTest, ConnectFailsQuicklyWhenRobotDoesNotAnswer)
{
  robot.set_silent(true);
  RvrClient client(transport, clock);
  const auto start = std::chrono::steady_clock::now();
  auto status = client.connect();
  ASSERT_FALSE(status.ok());
  EXPECT_EQ(status.error().code, ErrorCode::kTimeout);
  EXPECT_LT(std::chrono::steady_clock::now() - start, milliseconds(1000));
  EXPECT_FALSE(client.connected());
  EXPECT_FALSE(transport.is_open());
}

TEST_F(ClientTest, DriveSendsClampedTankCommand)
{
  ClientConfig cfg;
  cfg.max_speed_mps = 1.0F;
  RvrClient client(transport, clock, cfg);
  ASSERT_TRUE(client.connect().ok());
  ASSERT_TRUE(client.drive_tank_si(2.0F, -0.5F).ok());
  ASSERT_TRUE(eventually([&] {return robot.count(0x16, 0x32) == 1;}));
  const auto cmds = robot.commands();
  EXPECT_EQ(cmds.back().payload, (Bytes{0x3F, 0x80, 0x00, 0x00, 0xBF, 0x00, 0x00, 0x00}));
}

TEST_F(ClientTest, DisconnectStopsMotorsBeforeStoppingStreamsAndCloses)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  const std::size_t before = robot.commands().size();
  client.disconnect();
  const auto cmds = robot.commands();
  ASSERT_GE(cmds.size(), before + 3);
  EXPECT_EQ(cmds[before].cid, 0x32);
  EXPECT_EQ(cmds[before].payload, Bytes(8, 0x00));
  EXPECT_EQ(cmds[before + 1].cid, 0x3B);
  EXPECT_EQ(cmds[before + 2].cid, 0x3C);
  EXPECT_FALSE(transport.is_open());
  EXPECT_FALSE(client.connected());
}

TEST(ClientTimestamps, SamplesCarryHostReceiveTime)
{
  FakeTransport transport;
  RobotEmulator robot(transport);
  FakeClock clock;
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  clock.set(sphero_rvr_core::TimePoint(std::chrono::microseconds(12345000)));
  robot.encoders(1000, -100);
  ASSERT_TRUE(eventually([&] {return client.snapshot().latest.has_value();}));
  const auto snap = client.snapshot();
  EXPECT_EQ(snap.latest->ticks.left, 1000);
  EXPECT_EQ(snap.latest->ticks.right, -100);
  EXPECT_EQ(snap.latest->received.time_since_epoch(), std::chrono::microseconds(12345000));
}

TEST(ClientTimestamps, PreviousSampleAndMeasuredIntervalAreKept)
{
  FakeTransport transport;
  RobotEmulator robot(transport);
  FakeClock clock;
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  for (int i = 0; i < 10; ++i) {
    robot.encoders(i * 41, i * 41);
    ASSERT_TRUE(eventually([&] {return client.snapshot().encoder_samples == uint64_t(i + 1);}));
    clock.advance(milliseconds(41));
  }
  const auto snap = client.snapshot();
  ASSERT_TRUE(snap.previous.has_value());
  EXPECT_EQ(snap.latest->ticks.left - snap.previous->ticks.left, 41);
  EXPECT_EQ(snap.latest->received - snap.previous->received, milliseconds(41));
  ASSERT_TRUE(snap.median_interval_s.has_value());
  EXPECT_NEAR(*snap.median_interval_s, 0.041, 1e-9);
}

TEST(ClientKeepAwake, IdleClientSendsKeepAlive)
{
  FakeTransport transport;
  RobotEmulator robot(transport);
  FakeClock clock;
  ClientConfig cfg;
  cfg.keep_alive = milliseconds(1000);
  RvrClient client(transport, clock, cfg);
  ASSERT_TRUE(client.connect().ok());
  const int wakes = robot.count(0x13, 0x0D);
  clock.advance(milliseconds(1100));
  EXPECT_TRUE(eventually([&] {return robot.count(0x13, 0x0D) > wakes;}));
}

TEST_F(ClientTest, WillSleepNotificationTriggersWake)
{
  ClientConfig cfg;
  cfg.keep_alive = milliseconds(60000);
  RvrClient client(transport, clock, cfg);
  ASSERT_TRUE(client.connect().ok());
  const int wakes = robot.count(0x13, 0x0D);
  robot.notify(c::kPowerDevice, c::kWillSleepNotify, {}, c::kNordic);
  EXPECT_TRUE(eventually([&] {return robot.count(0x13, 0x0D) > wakes;}));
}

TEST_F(ClientTest, StallAndFaultNotificationsAreReported)
{
  RvrClient client(transport, clock);
  std::atomic<int> stalled_motor{-1};
  std::atomic<bool> stall_state{false};
  client.on_motor_stall([&](uint8_t motor, bool triggered) {
      stalled_motor = motor;
      stall_state = triggered;
    });
  ASSERT_TRUE(client.connect().ok());
  robot.notify(c::kDriveDevice, c::kMotorStallNotify, {0x01, 0x01});
  ASSERT_TRUE(eventually([&] {return stalled_motor == 1;}));
  EXPECT_TRUE(stall_state);
  EXPECT_TRUE(client.snapshot().stalled[1]);
  robot.notify(c::kDriveDevice, c::kMotorFaultNotify, {0x01});
  EXPECT_TRUE(eventually([&] {return client.snapshot().motor_fault;}));
}

TEST_F(ClientTest, NotificationDuringRequestDoesNotCompleteIt)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  robot.encoders(5, 5);
  auto resp = client.request(c::stop_streaming());
  ASSERT_TRUE(resp.ok());
  EXPECT_EQ(resp.value().cid, 0x3B);
  EXPECT_TRUE(resp.value().is_response());
}

TEST_F(ClientTest, TransportErrorIsReported)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  transport.inject_io_error();
  EXPECT_TRUE(eventually([&] {return client.snapshot().io_error;}));
}

namespace
{
/// Transport whose read blocks for a long time, to prove snapshot() never waits on I/O.
class SlowTransport : public FakeTransport
{
public:
  sphero_rvr_core::Result<Bytes> read(milliseconds timeout) override
  {
    if (slow_) {std::this_thread::sleep_for(milliseconds(500));}
    return FakeTransport::read(timeout);
  }
  std::atomic<bool> slow_{false};
};
}  // namespace

TEST(ClientThreading, SnapshotDoesNotBlockOnSerialIo)
{
  SlowTransport transport;
  RobotEmulator robot(transport);
  SteadyClock clock;
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  transport.slow_ = true;
  std::this_thread::sleep_for(milliseconds(50));  // I/O thread is now inside a slow read
  const auto start = std::chrono::steady_clock::now();
  (void)client.snapshot();
  EXPECT_LT(std::chrono::steady_clock::now() - start, milliseconds(1));
  transport.slow_ = false;
}

namespace
{
bool may_use_rt_priority(int priority)
{
  rlimit lim{};
  return getrlimit(RLIMIT_RTPRIO, &lim) == 0 &&
         (lim.rlim_cur == RLIM_INFINITY || lim.rlim_cur >= static_cast<rlim_t>(priority));
}
}  // namespace

TEST_F(ClientTest, NormalSchedulingByDefault)
{
  RvrClient client(transport, clock);
  ASSERT_TRUE(client.connect().ok());
  EXPECT_FALSE(client.io_thread_realtime());
}

TEST_F(ClientTest, RealTimePriorityIsAppliedWhenPermitted)
{
  if (!may_use_rt_priority(60)) {GTEST_SKIP() << "RLIMIT_RTPRIO < 60 for this user";}
  ClientConfig cfg;
  cfg.io_thread_priority = 60;
  RvrClient client(transport, clock, cfg);
  ASSERT_TRUE(client.connect().ok());
  EXPECT_TRUE(client.io_thread_realtime());
  EXPECT_EQ(client.io_thread_priority(), 60);
}

TEST_F(ClientTest, RefusedPriorityStillConnects)
{
  if (may_use_rt_priority(60)) {GTEST_SKIP() << "this user may use real-time priorities";}
  ClientConfig cfg;
  cfg.io_thread_priority = 60;
  RvrClient client(transport, clock, cfg);
  ASSERT_TRUE(client.connect().ok());
  EXPECT_FALSE(client.io_thread_realtime());
}

TEST_F(ClientTest, OutOfRangePriorityFailsBeforeOpeningTheTransport)
{
  ClientConfig cfg;
  cfg.io_thread_priority = 150;
  RvrClient client(transport, clock, cfg);
  auto status = client.connect();
  ASSERT_FALSE(status.ok());
  EXPECT_EQ(status.error().code, ErrorCode::kInvalidArgument);
  EXPECT_FALSE(transport.is_open());
  EXPECT_TRUE(robot.commands().empty());
}
