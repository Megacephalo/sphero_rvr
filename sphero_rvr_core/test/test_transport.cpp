#include <gtest/gtest.h>

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "sphero_rvr_core/serial_transport.hpp"
#include "sphero_rvr_core/testing/fake_transport.hpp"

using sphero_rvr_core::ErrorCode;
using sphero_rvr_core::PosixSerialTransport;
using sphero_rvr_core::SerialConfig;
using sphero_rvr_core::testing::FakeTransport;
using Bytes = std::vector<uint8_t>;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

namespace
{
class Pty : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char name[128] = {0};
    ASSERT_EQ(openpty(&master_, &slave_, name, nullptr, nullptr), 0);
    path_ = name;
  }
  void TearDown() override
  {
    if (master_ >= 0) {close(master_);}
    if (slave_ >= 0) {close(slave_);}
  }
  int master_ = -1;
  int slave_ = -1;
  std::string path_;
};
}  // namespace

TEST(FakeTransportTest, DeliversQueuedBytesAndRecordsWrites)
{
  FakeTransport t;
  ASSERT_TRUE(t.open().ok());
  t.push_rx({1, 2, 3});
  ASSERT_TRUE(t.write({9, 8}).ok());
  auto r = t.read(milliseconds(10));
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value(), (Bytes{1, 2, 3}));
  EXPECT_EQ(t.written(), (Bytes{9, 8}));
}

TEST_F(Pty, PortIsOpenedInRaw8N1ModeAtConfiguredBaud)
{
  PosixSerialTransport t(SerialConfig{path_, 115200});
  ASSERT_TRUE(t.open().ok());
  EXPECT_TRUE(t.is_open());
  termios tio{};
  ASSERT_EQ(tcgetattr(slave_, &tio), 0);
  EXPECT_EQ(cfgetispeed(&tio), B115200);
  EXPECT_EQ(cfgetospeed(&tio), B115200);
  EXPECT_EQ(tio.c_cflag & CSIZE, static_cast<tcflag_t>(CS8));
  EXPECT_EQ(tio.c_cflag & (PARENB | CSTOPB | CRTSCTS), 0U);
  EXPECT_EQ(tio.c_iflag & (IXON | IXOFF | ICRNL | INLCR), 0U);
  EXPECT_EQ(tio.c_lflag & (ICANON | ECHO | ISIG), 0U);
  EXPECT_EQ(tio.c_oflag & OPOST, 0U);
}

TEST(SerialTransport, MissingDeviceNamesPathAndError)
{
  PosixSerialTransport t(SerialConfig{"/dev/does-not-exist-rvr", 115200});
  auto s = t.open();
  ASSERT_FALSE(s.ok());
  EXPECT_EQ(s.error().code, ErrorCode::kNotFound);
  EXPECT_NE(s.error().message.find("/dev/does-not-exist-rvr"), std::string::npos);
  EXPECT_FALSE(t.is_open());
}

TEST(SerialTransport, PermissionDeniedMentionsDialout)
{
  if (geteuid() == 0) {GTEST_SKIP() << "root can open any file";}
  const std::string path = ::testing::TempDir() + "rvr_no_access";
  int fd = ::open(path.c_str(), O_CREAT | O_WRONLY, 0000);
  ASSERT_GE(fd, 0);
  close(fd);
  PosixSerialTransport t(SerialConfig{path, 115200});
  auto s = t.open();
  ASSERT_FALSE(s.ok());
  EXPECT_EQ(s.error().code, ErrorCode::kPermissionDenied);
  EXPECT_NE(s.error().message.find("dialout"), std::string::npos);
  unlink(path.c_str());
}

TEST_F(Pty, ReadTimesOutWithinBoundsWhenNoData)
{
  PosixSerialTransport t(SerialConfig{path_, 115200});
  ASSERT_TRUE(t.open().ok());
  const auto start = steady_clock::now();
  auto r = t.read(milliseconds(20));
  const auto elapsed = steady_clock::now() - start;
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.value().empty());
  EXPECT_GE(elapsed, milliseconds(20));
  EXPECT_LE(elapsed, milliseconds(40));
}

TEST_F(Pty, ReadReturnsAvailableBytesBeforeTimeout)
{
  PosixSerialTransport t(SerialConfig{path_, 115200});
  ASSERT_TRUE(t.open().ok());
  const Bytes data{0x8D, 1, 2, 3, 4, 5, 6, 7, 8, 0xD8};
  ASSERT_EQ(::write(master_, data.data(), data.size()), static_cast<ssize_t>(data.size()));
  const auto start = steady_clock::now();
  auto r = t.read(milliseconds(100));
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value(), data);
  EXPECT_LT(steady_clock::now() - start, milliseconds(100));
}

TEST_F(Pty, WriteSendsAllBytes)
{
  PosixSerialTransport t(SerialConfig{path_, 115200});
  ASSERT_TRUE(t.open().ok());
  const Bytes data(300, 0x55);
  ASSERT_TRUE(t.write(data).ok());
  Bytes got;
  uint8_t buf[512];
  while (got.size() < data.size()) {
    ssize_t n = ::read(master_, buf, sizeof(buf));
    ASSERT_GT(n, 0);
    got.insert(got.end(), buf, buf + n);
  }
  EXPECT_EQ(got, data);
}

TEST_F(Pty, PeerClosingIsReportedAsIoErrorAndClosesTransport)
{
  PosixSerialTransport t(SerialConfig{path_, 115200});
  ASSERT_TRUE(t.open().ok());
  close(master_);
  master_ = -1;
  close(slave_);
  slave_ = -1;
  auto r = t.read(milliseconds(50));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, ErrorCode::kIo);
  EXPECT_FALSE(t.is_open());
}
