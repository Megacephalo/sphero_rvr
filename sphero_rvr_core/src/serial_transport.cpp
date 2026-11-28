// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/serial_transport.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>
#include <utility>

namespace sphero_rvr_core
{

namespace
{
Result<speed_t> to_speed(int baud)
{
  switch (baud) {
    case 9600: return static_cast<speed_t>(B9600);
    case 19200: return static_cast<speed_t>(B19200);
    case 38400: return static_cast<speed_t>(B38400);
    case 57600: return static_cast<speed_t>(B57600);
    case 115200: return static_cast<speed_t>(B115200);
    case 230400: return static_cast<speed_t>(B230400);
    case 460800: return static_cast<speed_t>(B460800);
    case 921600: return static_cast<speed_t>(B921600);
    default:
      return make_error(ErrorCode::kInvalidArgument, "unsupported baud rate " +
               std::to_string(baud));
  }
}

std::string os_error(int err) {return std::strerror(err);}
}  // namespace

PosixSerialTransport::PosixSerialTransport(SerialConfig config)
: config_(std::move(config)) {}

PosixSerialTransport::~PosixSerialTransport() {close();}

Status PosixSerialTransport::open()
{
  if (is_open()) {return ok_status();}
  auto speed = to_speed(config_.baud_rate);
  if (!speed.ok()) {return speed.error();}

  const int fd = ::open(config_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    const int err = errno;
    const std::string what = config_.device + ": " + os_error(err);
    if (err == ENOENT) {return make_error(ErrorCode::kNotFound, what);}
    if (err == EACCES || err == EPERM) {
      return make_error(
        ErrorCode::kPermissionDenied,
        what + " (add your user to the 'dialout' group or fix the udev rule)");
    }
    return make_error(ErrorCode::kIo, what);
  }

  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    const int err = errno;
    ::close(fd);
    return make_error(ErrorCode::kIo, config_.device + ": not a serial port: " + os_error(err));
  }
  cfmakeraw(&tio);
  tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CSIZE | CRTSCTS);
  tio.c_cflag |= CS8 | CLOCAL | CREAD;
  tio.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, speed.value());
  cfsetospeed(&tio, speed.value());
  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    const int err = errno;
    ::close(fd);
    return make_error(ErrorCode::kIo, config_.device + ": tcsetattr: " + os_error(err));
  }
  tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  return ok_status();
}

void PosixSerialTransport::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

Status PosixSerialTransport::write(const std::vector<uint8_t> & data)
{
  if (!is_open()) {return make_error(ErrorCode::kNotConnected, "serial port not open");}
  std::size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + sent, data.size() - sent);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      pollfd pfd{fd_, POLLOUT, 0};
      if (::poll(&pfd, 1, 100) < 0 && errno != EINTR) {break;}
      continue;
    }
    const int err = errno;
    close();
    return make_error(ErrorCode::kIo, config_.device + ": write: " + os_error(err));
  }
  if (sent < data.size()) {
    close();
    return make_error(ErrorCode::kIo, config_.device + ": write stalled");
  }
  return ok_status();
}

Result<std::vector<uint8_t>> PosixSerialTransport::read(std::chrono::milliseconds timeout)
{
  if (!is_open()) {return make_error(ErrorCode::kNotConnected, "serial port not open");}
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
  if (ready < 0) {
    if (errno == EINTR) {return std::vector<uint8_t>{};}
    const int err = errno;
    close();
    return make_error(ErrorCode::kIo, config_.device + ": poll: " + os_error(err));
  }
  if (ready == 0) {return std::vector<uint8_t>{};}
  if (pfd.revents & (POLLERR | POLLNVAL)) {
    close();
    return make_error(ErrorCode::kIo, config_.device + ": device error");
  }
  std::vector<uint8_t> buf(512);
  const ssize_t n = ::read(fd_, buf.data(), buf.size());
  if (n > 0) {
    buf.resize(static_cast<std::size_t>(n));
    return buf;
  }
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
    return std::vector<uint8_t>{};
  }
  // n == 0 after POLLIN/POLLHUP, or a hard error: the device went away.
  const int err = n < 0 ? errno : EIO;
  close();
  return make_error(ErrorCode::kIo, config_.device + ": disconnected: " + os_error(err));
}

}  // namespace sphero_rvr_core
