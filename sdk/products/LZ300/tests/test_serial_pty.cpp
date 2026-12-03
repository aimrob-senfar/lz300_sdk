/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/lz300/lz_serial_chassis.hpp>
#include <amc_chassis_sdk/common/serial/posix_serial_transport.hpp>

#include "test_support.hpp"

#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

using namespace amc::chassis::lz300;
using namespace lz300_test;
using namespace std::chrono_literals;

namespace {

class Peer {
 public:
  Peer() : fd(::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC)) {
    CHECK(fd >= 0 && ::grantpt(fd) == 0 && ::unlockpt(fd) == 0);
    const auto* name = ::ptsname(fd);
    CHECK(name);
    device = name;
  }
  ~Peer() { Close(); }
  void Close() { if (fd >= 0) { ::close(fd); fd = -1; } }
  void Send(const Bytes& bytes) {
    CHECK(::write(fd, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()));
  }
  Bytes Receive(std::size_t size) {
    Bytes result(size);
    std::size_t offset = 0;
    while (offset < size) {
      struct pollfd wait{fd, POLLIN, 0};
      CHECK(::poll(&wait, 1, 500) == 1 && (wait.revents & POLLIN));
      const auto n = ::read(fd, result.data() + offset, size - offset);
      CHECK(n > 0);
      offset += static_cast<std::size_t>(n);
    }
    return result;
  }
  bool HasInput() const {
    struct pollfd wait{fd, POLLIN, 0};
    return ::poll(&wait, 1, 0) > 0 && (wait.revents & POLLIN);
  }

  int fd;
  std::string device;
};

}  // namespace

int main() {
  Peer peer;
  LzSerialChassis chassis;
  CHECK(!chassis.Connect(peer.device + "@115200oops"));
  CHECK(chassis.Connect(peer.device + "@115200"));
  CHECK(!peer.HasInput());
  amc::chassis::common::PosixSerialTransport competitor;
  CHECK(!competitor.Open(peer.device));
  CHECK(chassis.Poll(0ms).status == PollStatus::kTimeout);
  CHECK(chassis.RequestVersion());
  CHECK(peer.Receive(7) == Bytes{0x0a, 0x0c, 1, 0, 0x11, 1, 0x11});
  CHECK(!peer.HasInput());

  auto identity = Wire(Command::kVersion, kIdentity);
  peer.Send({'I', 'M', 'U', ' ', 0x0a, 0x0a, 0x0c});
  CHECK(chassis.Poll(100ms).updated == 0);
  Bytes rest(identity.begin() + 2, identity.end());
  Append(rest, Wire(Command::kBasicStatus, kBasicPcDisabled));
  Append(rest, Wire(Command::kRightSpeed, {1, 0, 0, 0, 2, 0, 0, 0}));
  peer.Send(rest);
  std::size_t updated = 0;
  for (int i = 0; i < 4 && updated < 3; ++i) updated += chassis.Poll(100ms).updated;
  CHECK(updated == 3);
  CHECK(chassis.GetState().identity->value.software_version() == 0x060f);
  CHECK(chassis.GetState().right_speed->value.values[1] == 2);

  chassis.Disconnect();
  CHECK(!chassis.IsConnected());
  CHECK(chassis.Connect(peer.device));  // A held master must not retain exclusive mode.
  CHECK(!chassis.GetState().identity);
  peer.Close();
  CHECK(chassis.Poll(100ms).status == PollStatus::kError);
  CHECK(!chassis.IsConnected());
}
