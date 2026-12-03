/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "test_support.hpp"

#include <limits>

using namespace amc::chassis::lz300;
using namespace lz300_test;
using namespace std::chrono_literals;

namespace {

void CommandFrames() {
  CHECK(BuildVersionQuery() == Bytes{0x0a, 0x0c, 1, 0, 0x11, 1, 0x11});
  CHECK(BuildPcModeCommand() == Bytes{0x0a, 0x0c, 1, 0, 0xe0, 2, 0xe3});
  CHECK(BuildExtendedFeedback(true) == Bytes{0x0a, 0x0c, 1, 0, 0x28, 1, 0x28});
  CHECK(BuildMotorPower(false) == Bytes{0x0a, 0x0c, 1, 0, 1, 0, 0});
  CHECK(BuildMotorPower(true) == Bytes{0x0a, 0x0c, 1, 0, 1, 1, 1});
  CHECK(BuildParkingRelease() == Bytes{0x0a, 0x0c, 1, 0, 3, 0, 2});
  CHECK(BuildMotion({}) == Bytes{0x0a, 0x0c, 6, 0, 2, 0, 0, 0, 0, 0, 0, 4});
  CHECK(BuildMotion({-250, 1500, 0}) == Bytes{0x0a, 0x0c, 6, 0, 2, 6, 0xff, 0xdc, 5, 0, 0, 0x24});
  CHECK(BuildMotion({0, 0, 300}).has_value());
  CHECK(!BuildMotion({1, 0, 1}) && !BuildMotion({0, 1, 1}));
  CHECK(!BuildMotion({501, 0, 0}) && !BuildMotion({0, -2001, 0}));
  CHECK(!BuildMotion({std::numeric_limits<int>::min(), 0, 0}) && !BuildMotion({0, 0, 301}));
}

void Streams() {
  const auto id = Wire(Command::kVersion, kIdentity);
  const auto basic = Wire(Command::kBasicStatus, kBasicPcEnabled);
  for (std::size_t offset = 1; offset < id.size(); ++offset) {
    SerialFrameParser parser;
    CHECK(parser.Feed(id.data(), offset).empty());
    auto packets = parser.Feed(id.data() + offset, id.size() - offset);
    CHECK(packets.size() == 1 && packets[0].payload == kIdentity);
  }

  SerialFrameParser parser;
  Bytes burst(8192, 'x');
  Append(burst, {0x0a, 0x0a, 0x0c, 0xff, 0xff, 0x11});
  Append(burst, {0x0a, 0x0c, 0, 0, 0xff, 0xff});
  auto bad = id;
  bad.back() ^= 1;
  Append(burst, bad);
  Append(burst, BuildMotion({}).value());  // Host frame, not a 1-byte reply.
  Append(burst, id);
  Append(burst, basic);
  const auto packets = parser.Feed(burst.data(), burst.size());
  CHECK(packets.size() == 2);
  CHECK(packets[0].command == Command::kVersion && packets[1].command == Command::kBasicStatus);

  const auto stamp = Clock::time_point{};
  CHECK(parser.Feed(id.data(), 6, stamp).empty());
  CHECK(parser.Feed(id.data() + 6, id.size() - 6, stamp + 250ms).empty());
  CHECK(parser.Feed(id.data(), id.size(), stamp + 251ms).size() == 1);

  // A corrupted apparent 55-byte feedback frame must preserve a later
  // valid header encountered inside its candidate bytes.
  Bytes nested{0x0a, 0x0c, 49, 0, 0x68};
  Append(nested, basic);
  nested.resize(54);
  std::uint8_t sum = 0;
  for (std::size_t i = 2; i < nested.size(); ++i) sum ^= nested[i];
  nested.push_back(sum ^ 1);
  const auto recovered = parser.Feed(nested.data(), nested.size(), stamp + 252ms);
  CHECK(recovered.size() == 1 && recovered[0].command == Command::kBasicStatus);
}

template <typename T>
T FeedbackValue(Command cmd, const Bytes& payload) {
  const auto decoded = DecodeFeedback({cmd, payload});
  CHECK(decoded.has_value());
  return std::get<T>(*decoded);
}

void FeedbackFields() {
  const auto identity = FeedbackValue<FirmwareIdentity>(Command::kVersion, kIdentity);
  CHECK(identity.supports_extended_status() && identity.software_version() == 0x060f);
  auto mismatched = identity;
  mismatched.bytes[1] ^= 1;
  CHECK(!mismatched.supports_extended_status());
  const auto status = FeedbackValue<BasicStatus>(Command::kBasicStatus, kBasicPcEnabled);
  CHECK(status.control_mode == ControlMode::kPc && status.software_enabled);
  CHECK(!DecodeFeedback({Command::kBasicStatus, {0, 2, 2, 0, 0, 0, 0, 0}}));
  CHECK(!DecodeFeedback({Command::kBasicStatus, {1, 2, 1, 0, 0, 0, 0, 0}}));

  const auto wheels = FeedbackValue<WheelPair>(Command::kLeftSpeed, {0, 0, 0, 0x80, 0x34, 0x12, 0, 0});
  CHECK(wheels.kind == WheelPairKind::kSpeedMmPerSec && wheels.side == Side::kLeft);
  CHECK(wheels.values == std::array<std::int32_t, 2>{std::numeric_limits<std::int32_t>::min(), 0x1234});
  CHECK(FeedbackValue<WheelPair>(Command::kRightOdometer, Bytes(8)).kind == WheelPairKind::kOdometerMm);
  CHECK(FeedbackValue<WheelPair>(Command::kRightLegacySpeed, Bytes(8)).kind == WheelPairKind::kLegacySpeedRaw);
  CHECK(FeedbackValue<WheelLoad>(Command::kWheelLoad, {1, 1, 0, 2, 0, 3, 0, 4, 0}).raw ==
        std::array<std::int16_t, 4>{4, 3, 2, 1});
  const auto battery = FeedbackValue<Battery>(Command::kBattery, {75, 0, 0xe7, 0xff, 0x60, 0x09, 0, 0});
  CHECK(battery.reported_percent == 75 && battery.current_centiamp == -25 && battery.voltage_centivolt == 2400);
  Bytes steering(49);
  steering[0] = 4;
  steering[1] = 0xff; steering[2] = 0xff; steering[3] = 2;
  steering[9] = 3; steering[11] = 4; steering[25] = 122; steering[27] = 124;
  steering[45] = 28; steering[46] = 29;
  const auto servos = FeedbackValue<Steering>(Command::kSteering, steering);
  CHECK(servos.right.angle_centideg == -1 && servos.left.angle_centideg == 2);
  CHECK(servos.right.target_centideg == 3 && servos.left.target_centideg == 4);
  CHECK(servos.right.voltage_decivolt == 122 && servos.left.voltage_decivolt == 124);
  CHECK(servos.right.temperature_raw == 28 && servos.left.temperature_raw == 29);
  CHECK(FeedbackValue<BodyFeedback>(Command::kBodyFeedback, {1, 0, 2, 0, 3, 0, 0xff, 0xff, 0xff, 0xff}).odometer_mm == -1);
  CHECK(FeedbackValue<MotionStatus>(Command::kMotionStatus, {0x0a, 1, 0, 2, 0, 3, 0}).speed_mm_s == 2);
  CHECK(!DecodeFeedback({Command::kSteering, Bytes(48)}));
  CHECK(!DecodeFeedback({static_cast<Command>(0xff), {}}));

  auto hardware = HealthyHardware();
  CHECK(!FeedbackValue<HardwareStatus>(Command::kHardwareStatus, hardware).extension);
  auto extended = DecodeFeedback({Command::kHardwareStatus, hardware}, identity);
  CHECK(extended && std::get<HardwareStatus>(*extended).extension->online[3]);
  CHECK(!std::get<HardwareStatus>(*DecodeFeedback({Command::kHardwareStatus, hardware}, mismatched)).extension);
  hardware[23] = 2;
  CHECK(!DecodeFeedback({Command::kHardwareStatus, hardware}, identity));

  auto history_edition = identity;
  history_edition.bytes[6] = 0x0e;
  hardware = HealthyHardware();
  hardware[6] = 4;
  CHECK(!DecodeFeedback({Command::kHardwareStatus, hardware}, history_edition));
  hardware[2] = 2;
  hardware[17] = 0x80;
  hardware[18] = 0x40;
  auto history = DecodeFeedback({Command::kHardwareStatus, hardware}, history_edition);
  CHECK(history && std::get<HardwareStatus>(*history).extension->shutdown_overspeed_mask == 4);
  CHECK(std::get<HardwareStatus>(*DecodeFeedback({Command::kHardwareStatus, hardware}, identity))
        .extension->shutdown_overspeed_mask == 0);
}

}  // namespace

int main() {
  CommandFrames();
  Streams();
  FeedbackFields();
}
