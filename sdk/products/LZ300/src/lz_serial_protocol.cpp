/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/lz300/lz_serial_protocol.hpp>

#include <algorithm>

namespace amc::chassis::lz300 {
namespace {

constexpr std::array<std::uint8_t, 2> kHeader{0x0a, 0x0c};
constexpr auto kPartialTimeout = std::chrono::milliseconds{250};
constexpr std::array<std::uint8_t, 8> kIdentity060c{0x30, 0x10, 0x21, 0x40, 0, 0, 0x0c, 0x06};
constexpr std::array<std::uint8_t, 8> kIdentity060e{0x30, 0x10, 0x21, 0x40, 0, 0, 0x0e, 0x06};
constexpr std::array<std::uint8_t, 8> kIdentity060f{0x30, 0x10, 0x21, 0x40, 0, 0, 0x0f, 0x06};

std::uint16_t U16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

std::int16_t I16(const std::uint8_t* p) {
  const auto v = static_cast<std::int32_t>(U16(p));
  return static_cast<std::int16_t>(v <= INT16_MAX ? v : v - 65536);
}

std::int32_t I32(const std::uint8_t* p) {
  const auto v = static_cast<std::int64_t>(U16(p)) + (static_cast<std::int64_t>(U16(p + 2)) << 16);
  return static_cast<std::int32_t>(v <= INT32_MAX ? v : v - 4294967296LL);
}

void AppendI16(Bytes& bytes, int value) {
  const auto v = static_cast<std::uint16_t>(value);
  bytes.push_back(static_cast<std::uint8_t>(v));
  bytes.push_back(static_cast<std::uint8_t>(v >> 8));
}

std::uint8_t Checksum(const std::uint8_t* data, std::size_t size) {
  std::uint8_t sum = 0;
  for (std::size_t i = 0; i < size; ++i) sum ^= data[i];
  return sum;
}

Bytes Encode(Command cmd, const Bytes& payload) {
  Bytes result{kHeader[0], kHeader[1], static_cast<std::uint8_t>(payload.size()), 0,
               static_cast<std::uint8_t>(cmd)};
  result.insert(result.end(), payload.begin(), payload.end());
  result.push_back(Checksum(result.data() + 2, result.size() - 2));
  return result;
}

std::size_t FeedbackLength(Command cmd) {
  switch (cmd) {
    case Command::kMotorPower: case Command::kMotion: case Command::kParking:
    case Command::kVelocity: case Command::kExtendedFeedback: case Command::kControlMode:
      return 1;
    case Command::kVersion: case Command::kRightOdometer: case Command::kLeftOdometer:
    case Command::kRightLegacySpeed: case Command::kLeftLegacySpeed: case Command::kRightSpeed:
    case Command::kLeftSpeed: case Command::kBattery: case Command::kBasicStatus:
      return 8;
    case Command::kWheelLoad: return 9;
    case Command::kSteering: return 49;
    case Command::kBodyFeedback: return 10;
    case Command::kMotionStatus: return 7;
    case Command::kHardwareStatus: return 41;
  }
  return 0;
}

std::optional<Feedback> DecodeHardware(const std::uint8_t* p,
    const std::optional<FirmwareIdentity>& identity) {
  HardwareStatus result{};
  if ((p[40] & 0xf0) != 0) return std::nullopt;
  result.motor_enable_mask = p[40];
  for (std::size_t i = 0; i < 4; ++i) {
    if (p[i] > 2) return std::nullopt;
    result.motor_state[i] = p[i];
    result.motor_fault[i] = U16(p + 8 + 4 * i);
  }
  for (std::size_t i = 0; i < 2; ++i) {
    if (p[4 + i] > 1) return std::nullopt;
    result.servo_online[i] = p[4 + i] == 1;
    result.servo_fault[i] = U16(p + 24 + 4 * i);
  }
  if (identity && identity->supports_extended_status()) {
    MotorExtension extension{};
    if (identity->reports_shutdown_history()) {
      if ((p[6] & 0xf0) != 0) return std::nullopt;
      extension.shutdown_overspeed_mask = p[6];
    }
    for (std::size_t i = 0; i < 4; ++i) {
      extension.raw_fault[i] = p[10 + 4 * i];
      const auto online = p[11 + 4 * i];
      if (online > 1) return std::nullopt;
      extension.online[i] = online == 1;
      if ((extension.shutdown_overspeed_mask & (1U << i)) != 0 &&
          (extension.raw_fault[i] != 0x40 || result.motor_fault[i] != 0x8000 ||
           result.motor_state[i] != 2)) return std::nullopt;
    }
    result.extension = extension;
  }
  return result;
}

}  // namespace

Bytes BuildVersionQuery() { return Encode(Command::kVersion, {1}); }
Bytes BuildExtendedFeedback(bool enabled) {
  return Encode(Command::kExtendedFeedback, {static_cast<std::uint8_t>(enabled)});
}
Bytes BuildPcModeCommand() { return Encode(Command::kControlMode, {2}); }
Bytes BuildMotorPower(bool enabled) {
  return Encode(Command::kMotorPower, {static_cast<std::uint8_t>(enabled)});
}
Bytes BuildParkingRelease() { return Encode(Command::kParking, {0}); }
std::optional<Bytes> BuildMotion(const MotionCommand& cmd) {
  if (cmd.speed_mm_s < -500 || cmd.speed_mm_s > 500 ||
      cmd.steering_centideg < -2000 || cmd.steering_centideg > 2000 ||
      cmd.spin_mm_s < -300 || cmd.spin_mm_s > 300 ||
      (cmd.spin_mm_s != 0 && (cmd.speed_mm_s != 0 || cmd.steering_centideg != 0))) {
    return std::nullopt;
  }
  Bytes payload;
  AppendI16(payload, cmd.speed_mm_s);
  AppendI16(payload, cmd.steering_centideg);
  AppendI16(payload, cmd.spin_mm_s);
  return Encode(Command::kMotion, payload);
}

void SerialFrameParser::Reset() {
  pending_.clear();
  last_data_.reset();
}

std::vector<Frame> SerialFrameParser::Feed(const std::uint8_t* data, std::size_t size,
                                           Clock::time_point now) {
  if (last_data_ && now - *last_data_ >= kPartialTimeout) Reset();
  if (!data || size == 0) return {};
  last_data_ = now;
  std::vector<Frame> frames;
  for (std::size_t i = 0; i < size; ++i) {
    pending_.push_back(data[i]);
    // At most 55 bytes are pending: feedback lengths are checked before waiting.
    while (!pending_.empty()) {
      const auto start = std::search(pending_.begin(), pending_.end(), kHeader.begin(), kHeader.end());
      if (start == pending_.end()) {
        const bool keep_tail = pending_.back() == kHeader[0];
        pending_.clear();
        if (keep_tail) pending_.push_back(kHeader[0]);
        break;
      }
      pending_.erase(pending_.begin(), start);
      if (pending_.size() < 5) break;
      const auto cmd = static_cast<Command>(pending_[4]);
      const auto length = static_cast<std::size_t>(U16(pending_.data() + 2));
      if (length == 0 || length != FeedbackLength(cmd)) {
        pending_.erase(pending_.begin());
        continue;
      }
      const auto total = length + 6;
      if (pending_.size() < total) break;
      if (Checksum(pending_.data() + 2, total - 3) != pending_[total - 1]) {
        pending_.erase(pending_.begin());
        continue;
      }
      frames.push_back({cmd, Bytes(pending_.begin() + 5, pending_.begin() + 5 + length)});
      pending_.erase(pending_.begin(), pending_.begin() + total);
    }
  }
  return frames;
}

std::uint16_t FirmwareIdentity::software_version() const noexcept { return U16(bytes.data() + 6); }
bool FirmwareIdentity::supports_extended_status() const noexcept {
  return bytes == kIdentity060c || bytes == kIdentity060e || bytes == kIdentity060f;
}
bool FirmwareIdentity::reports_shutdown_history() const noexcept { return bytes == kIdentity060e; }

std::optional<Feedback> DecodeFeedback(const Frame& frame,
    const std::optional<FirmwareIdentity>& identity) {
  const auto length = FeedbackLength(frame.command);
  if (length == 0 || frame.payload.size() != length) return std::nullopt;
  const auto* p = frame.payload.data();
  switch (frame.command) {
    case Command::kVersion: {
      FirmwareIdentity version{};
      std::copy(frame.payload.begin(), frame.payload.end(), version.bytes.begin());
      return version;
    }
    case Command::kBasicStatus:
      if (p[0] != 0 || p[1] < 1 || p[1] > 4 || p[2] > 1 ||
          std::any_of(p + 3, p + 8, [](auto v) { return v != 0; })) return std::nullopt;
      return BasicStatus{static_cast<ControlMode>(p[1]), p[2] == 1};
    case Command::kRightOdometer: case Command::kLeftOdometer:
    case Command::kRightLegacySpeed: case Command::kLeftLegacySpeed:
    case Command::kRightSpeed: case Command::kLeftSpeed: {
      const auto code = static_cast<std::uint8_t>(frame.command) - 0x61;
      const auto kind = code < 2 ? WheelPairKind::kOdometerMm :
                        code < 4 ? WheelPairKind::kLegacySpeedRaw : WheelPairKind::kSpeedMmPerSec;
      return WheelPair{kind, code % 2 == 0 ? Side::kRight : Side::kLeft, {I32(p), I32(p + 4)}};
    }
    case Command::kWheelLoad:
      return WheelLoad{p[0], {I16(p + 7), I16(p + 5), I16(p + 3), I16(p + 1)}};
    case Command::kBattery:
      return Battery{U16(p), I16(p + 2), U16(p + 4)};
    case Command::kSteering:
      if (p[0] != 3 && p[0] != 4) return std::nullopt;
      return Steering{p[0], {I16(p + 1), I16(p + 9), U16(p + 25), p[45]},
                            {I16(p + 3), I16(p + 11), U16(p + 27), p[46]}};
    case Command::kBodyFeedback:
      return BodyFeedback{I16(p), I16(p + 2), I16(p + 4), I32(p + 6)};
    case Command::kMotionStatus:
      if (p[0] > 0x0b) return std::nullopt;
      return MotionStatus{p[0], I16(p + 1), I16(p + 3), I16(p + 5)};
    case Command::kHardwareStatus:
      return DecodeHardware(p, identity);
    case Command::kMotorPower: case Command::kMotion: case Command::kParking:
    case Command::kVelocity: case Command::kExtendedFeedback: case Command::kControlMode:
      return Reply{frame.command, p[0]};
  }
  return std::nullopt;
}

}  // namespace amc::chassis::lz300
