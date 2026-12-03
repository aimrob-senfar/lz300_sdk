/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/common/serial/posix_serial_transport.hpp>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace amc::chassis::common {
namespace {

using Clock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;

int WaitFor(int fd, short event, Clock::time_point deadline) {
  while (true) {
    const auto left = std::chrono::ceil<Ms>(deadline - Clock::now());
    const auto wait = std::clamp(left, Ms{0}, Ms{60000});
    pollfd descriptor{fd, event, 0};
    const int result = ::poll(&descriptor, 1, static_cast<int>(wait.count()));
    if (result == 0) return 0;
    if (result < 0) {
      if (errno != EINTR) return -1;
      if (Clock::now() >= deadline) return 0;
      continue;
    }
    if (descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) {
      errno = EIO;
      return -1;
    }
    return 1;
  }
}

speed_t Baud(const std::string& baud) {
  if (baud == "9600") return B9600;
  if (baud == "19200") return B19200;
  if (baud == "38400") return B38400;
  if (baud == "57600") return B57600;
  if (baud == "115200") return B115200;
  if (baud == "230400") return B230400;
  return 0;
}

}  // namespace

PosixSerialTransport::~PosixSerialTransport() { Close(); }

bool PosixSerialTransport::Open(const std::string& endpoint) {
  Close();
  last_error_.clear();
  const auto separator = endpoint.find('@');
  const auto device = endpoint.substr(0, separator);
  const auto baud = separator == std::string::npos ? B115200 : Baud(endpoint.substr(separator + 1));
  if (device.empty() || device.find('\0') != std::string::npos || baud == 0) {
    last_error_ = "expected a serial device path, optionally followed by @baud";
    return false;
  }

  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) return Fail("open serial device");
  const auto close_on_failure = [this](const char* operation) {
    Fail(operation);
    Close();
    return false;
  };

  // flock also interoperates with the exclusive pyserial transport used by ROS.
  if (::flock(fd_, LOCK_EX | LOCK_NB) < 0 || ::ioctl(fd_, TIOCEXCL) < 0) {
    return close_on_failure("claim serial device");
  }
  exclusive_ = true;

  termios options{};
  if (::tcgetattr(fd_, &options) < 0) return close_on_failure("read serial settings");
  ::cfmakeraw(&options);
  options.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  options.c_cflag |= CLOCAL | CREAD | CS8;
  options.c_iflag &= ~(IXON | IXOFF | IXANY);
  options.c_cc[VMIN] = 1;
  options.c_cc[VTIME] = 0;
  if (::cfsetispeed(&options, baud) < 0 || ::cfsetospeed(&options, baud) < 0 ||
      ::tcsetattr(fd_, TCSANOW, &options) < 0 || ::tcflush(fd_, TCIOFLUSH) < 0) {
    return close_on_failure("configure serial device");
  }
  return true;
}

void PosixSerialTransport::Close() {
  if (fd_ < 0) return;
  if (exclusive_) ::ioctl(fd_, TIOCNXCL);
  ::close(fd_);
  fd_ = -1;
  exclusive_ = false;
}

bool PosixSerialTransport::IsOpen() const { return fd_ >= 0; }

bool PosixSerialTransport::Write(const std::vector<std::uint8_t>& bytes) {
  last_error_.clear();
  if (!IsOpen()) {
    last_error_ = "serial transport is not open";
    return false;
  }
  const auto deadline = Clock::now() + Ms{150};
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const int ready = WaitFor(fd_, POLLOUT, deadline);
    if (ready < 0) return Fail("poll serial write");
    if (ready == 0 || Clock::now() >= deadline) {
      last_error_ = "serial write timed out";
      return false;
    }
    const auto n = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (n > 0) {
      offset += static_cast<std::size_t>(n);
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return Fail("write serial device");
    }
  }
  return true;
}

ReadResult PosixSerialTransport::Read(std::uint8_t* data, std::size_t capacity, Ms timeout) {
  last_error_.clear();
  if (!IsOpen() || !data || capacity == 0) {
    last_error_ = "invalid serial read or device not open";
    return {ReadStatus::kError};
  }
  const auto deadline = Clock::now() + std::clamp(timeout, Ms{0}, Ms{60000});
  while (true) {
    const int ready = WaitFor(fd_, POLLIN, deadline);
    if (ready == 0) return {ReadStatus::kTimeout};
    if (ready < 0) {
      Fail("poll serial read");
      return {ReadStatus::kError};
    }
    const auto n = ::read(fd_, data, capacity);
    if (n > 0) return {ReadStatus::kData, static_cast<std::size_t>(n)};
    if (n == 0) {
      last_error_ = "serial device reached end of stream";
      return {ReadStatus::kError};
    }
    if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      Fail("read serial device");
      return {ReadStatus::kError};
    }
    if (Clock::now() >= deadline) return {ReadStatus::kTimeout};
  }
}

std::string PosixSerialTransport::LastError() const { return last_error_; }

bool PosixSerialTransport::Fail(const char* operation) {
  const int error = errno;
  last_error_ = std::string(operation) + ": " + std::strerror(error);
  return false;
}

}  // namespace amc::chassis::common
