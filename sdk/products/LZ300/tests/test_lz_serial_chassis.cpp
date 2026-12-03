/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/lz300/lz_serial_chassis.hpp>

#include "test_support.hpp"

#include <algorithm>
#include <utility>

using namespace amc::chassis::lz300;
using namespace lz300_test;
namespace common = amc::chassis::common;
using namespace std::chrono_literals;

namespace {

class FakeSerial final : public common::ISerialTransport {
 public:
  bool Open(const std::string&) override { open = true; return true; }
  void Close() override { open = false; input.clear(); }
  bool IsOpen() const override { return open; }
  bool Write(const Bytes& bytes) override {
    if (fail_write) return false;
    written.push_back(bytes);
    return true;
  }
  common::ReadResult Read(std::uint8_t* bytes, std::size_t capacity,
                          std::chrono::milliseconds) override {
    if (fail_read) return {common::ReadStatus::kError};
    const auto size = std::min(capacity, input.size());
    if (size == 0) return {common::ReadStatus::kTimeout};
    std::copy_n(input.begin(), size, bytes);
    input.erase(input.begin(), input.begin() + size);
    return {common::ReadStatus::kData, size};
  }
  std::string LastError() const override { return "mock link failure"; }

  void Queue(Command cmd, const Bytes& payload) { Append(input, Wire(cmd, payload)); }
  bool open = false, fail_write = false, fail_read = false;
  Bytes input;
  std::vector<Bytes> written;
};

struct Fixture {
  Clock::time_point now{};
  FakeSerial* link;
  LzSerialChassis chassis;

  Fixture() : link(new FakeSerial), chassis(std::unique_ptr<FakeSerial>{link}, [this] { return now; }) {
    CHECK(chassis.Connect("fake") && chassis.IsConnected());
    CHECK(link->written.empty() && chassis.Poll().status == PollStatus::kTimeout);
  }

  void PreEnable(const Bytes& identity = kIdentity) {
    CHECK(chassis.RequestVersion());
    CHECK(!chassis.SetExtendedFeedback(true));  // Same timestamp: rate limit.
    now += 120ms;
    CHECK(chassis.SetExtendedFeedback(true));
    CHECK(!chassis.EnableMotor(true));  // No identity/status yet.
    link->Queue(Command::kVersion, identity);
    link->Queue(Command::kBasicStatus, kBasicPcDisabled);
    CHECK(chassis.Poll().updated == 2);
    now += 120ms;
  }

  void Ready(std::uint8_t run_mode = 0) {
    link->Queue(Command::kBasicStatus, kBasicPcEnabled);
    link->Queue(Command::kHardwareStatus, HealthyHardware());
    link->Queue(Command::kRightSpeed, Bytes(8));
    link->Queue(Command::kLeftSpeed, Bytes(8));
    auto steering = Bytes(49);
    steering[0] = 4;
    link->Queue(Command::kSteering, steering);
    link->Queue(Command::kMotionStatus, {run_mode, 0, 0, 0, 0, 0, 0});
    CHECK(chassis.Poll().updated == 6);
  }
};

void ControlAndTimeout() {
  Fixture f;
  f.PreEnable();
  CHECK(!f.chassis.SetMotionCommand({20, 0, 0}));
  CHECK(f.chassis.EnableMotor(true));
  CHECK(f.link->written.back() == BuildMotorPower(true));
  CHECK(!f.chassis.MotionReady());
  f.now += 120ms;
  f.Ready(5);  // Parking.
  CHECK(!f.chassis.MotionReady());
  CHECK(f.chassis.ReleaseParking());
  CHECK(f.link->written.back() == BuildParkingRelease());
  CHECK(!f.chassis.MotionReady());
  f.now += 120ms;
  f.Ready();
  CHECK(f.chassis.MotionReady());
  CHECK(!f.chassis.SetMotionCommand({0, 0, 10}));
  CHECK(f.chassis.SetMotionCommand({-20, 0, 0}));
  CHECK(f.link->written.back() == BuildMotion({-20, 0, 0}).value());

  f.now += 810ms;
  CHECK(!f.chassis.MotionReady());
  CHECK(!f.chassis.SetMotionCommand({20, 0, 0}));
  f.Ready();
  CHECK(!f.chassis.MotionReady());  // A fresh packet does not reauthorize motion.
  CHECK(f.chassis.EnableMotor(false));
  CHECK(f.link->written.back() == BuildMotorPower(false));
}

void FaultAndIdentityChange() {
  Fixture f;
  auto unknown = kIdentity;
  unknown[0] ^= 1;
  f.PreEnable(unknown);
  CHECK(!f.chassis.EnableMotor(true));
  CHECK(f.chassis.GetState().basic.has_value());
  f.link->Queue(Command::kVersion, kIdentity);
  CHECK(f.chassis.Poll().updated == 1);
  CHECK(!f.chassis.GetState().basic.has_value());
  f.link->Queue(Command::kBasicStatus, kBasicPcDisabled);
  CHECK(f.chassis.Poll().updated == 1);
  CHECK(f.chassis.EnableMotor(true));
  f.now += 120ms;
  f.Ready();
  CHECK(f.chassis.SetMotionCommand({20, 0, 0}));

  auto fault = HealthyHardware();
  fault[15] = 0;
  f.link->Queue(Command::kHardwareStatus, fault);
  f.link->Queue(Command::kHardwareStatus, HealthyHardware());
  CHECK(f.chassis.Poll().updated == 2);
  CHECK(!f.chassis.MotionReady());  // The following good frame cannot hide the offline event.
  CHECK(f.chassis.EnableMotor(false));  // Allowed immediately after a normal command.
  f.link->fail_read = true;
  CHECK(f.chassis.Poll().status == PollStatus::kError);
  CHECK(!f.chassis.IsConnected() && !f.chassis.GetState().identity);
  CHECK(f.chassis.LastError() == "mock link failure");
}

void WriteFailure() {
  Fixture f;
  f.PreEnable();
  CHECK(f.chassis.EnableMotor(true));
  f.now += 120ms;
  f.Ready();
  f.link->fail_write = true;
  CHECK(!f.chassis.SetMotionCommand({20, 0, 0}));
  CHECK(f.chassis.LastError() == "mock link failure" && !f.chassis.MotionReady());
  f.link->fail_write = false;
  CHECK(f.chassis.EnableMotor(false));
  f.chassis.Disconnect();
  CHECK(f.chassis.Connect("fake") && !f.chassis.GetState().identity);
}

}  // namespace

int main() {
  ControlAndTimeout();
  FaultAndIdentityChange();
  WriteFailure();
}
