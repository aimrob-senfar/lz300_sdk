/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

namespace amc::chassis::lz300 {

using Bytes = std::vector<std::uint8_t>;
using Clock = std::chrono::steady_clock;

enum class Command : std::uint8_t {
  kMotorPower = 0x01, kMotion = 0x02, kParking = 0x03, kVelocity = 0x06,
  kVersion = 0x11, kExtendedFeedback = 0x28, kControlMode = 0xe0,
  kRightOdometer = 0x61, kLeftOdometer = 0x62, kRightLegacySpeed = 0x63,
  kLeftLegacySpeed = 0x64, kRightSpeed = 0x65, kLeftSpeed = 0x66,
  kWheelLoad = 0x67, kSteering = 0x68, kBattery = 0x69, kBodyFeedback = 0x6a,
  kMotionStatus = 0x6c, kHardwareStatus = 0x6d, kBasicStatus = 0x6f,
};

enum class ControlMode : std::uint8_t { kRemote = 1, kPc = 2, kApp = 3, kFactory = 4 };

struct Frame {
  Command command;
  Bytes payload;
};

struct MotionCommand {
  int speed_mm_s = 0;
  int steering_centideg = 0;
  int spin_mm_s = 0;
};

// These builders emit host commands only, with the documented field widths.
Bytes BuildVersionQuery();
Bytes BuildExtendedFeedback(bool enabled);
Bytes BuildPcModeCommand();
Bytes BuildMotorPower(bool enabled);
Bytes BuildParkingRelease();
std::optional<Bytes> BuildMotion(const MotionCommand& command);

class SerialFrameParser {
 public:
  // Accepts arbitrary chunks, including an empty feed to expire a partial frame.
  std::vector<Frame> Feed(const std::uint8_t* data, std::size_t size,
                          Clock::time_point now = Clock::now());
  void Reset();

 private:
  Bytes pending_;
  std::optional<Clock::time_point> last_data_;
};

struct FirmwareIdentity {
  std::array<std::uint8_t, 8> bytes{};
  std::uint16_t software_version() const noexcept;
  bool supports_extended_status() const noexcept;
  bool reports_shutdown_history() const noexcept;
};

struct BasicStatus { ControlMode control_mode; bool software_enabled; };

enum class WheelPairKind { kOdometerMm, kSpeedMmPerSec, kLegacySpeedRaw };
enum class Side { kRight, kLeft };

// Right pair order is RB, RF. Left pair order is LF, LB.
struct WheelPair {
  WheelPairKind kind;
  Side side;
  std::array<std::int32_t, 2> values;
};

// Wheel arrays with four entries use RB, RF, LF, LB.
struct WheelLoad { std::uint8_t motor_model; std::array<std::int16_t, 4> raw; };
struct Battery {
  std::uint16_t reported_percent;
  std::int16_t current_centiamp;
  std::uint16_t voltage_centivolt;
};

struct SteeringActuator {
  std::int16_t angle_centideg;
  std::int16_t target_centideg;
  std::uint16_t voltage_decivolt;
  std::uint8_t temperature_raw;
};
struct Steering { std::uint8_t servo_model; SteeringActuator right, left; };

struct BodyFeedback {
  std::int16_t speed_mm_s, steering_centideg, yaw_millirad_s;
  std::int32_t odometer_mm;
};
struct MotionStatus {
  std::uint8_t mode_code;
  std::int16_t steering_centideg, speed_mm_s, yaw_millirad_s;
};

struct MotorExtension {
  std::array<std::uint8_t, 4> raw_fault;
  std::array<bool, 4> online;
  std::uint8_t shutdown_overspeed_mask;
};
struct HardwareStatus {
  std::array<std::uint8_t, 4> motor_state;
  std::array<std::uint16_t, 4> motor_fault;
  std::array<bool, 2> servo_online;  // Right, left.
  std::array<std::uint16_t, 2> servo_fault;
  std::uint8_t motor_enable_mask;
  std::optional<MotorExtension> extension;  // Only for an exact known identity.
};
struct Reply { Command command; std::uint8_t value; };

using Feedback = std::variant<FirmwareIdentity, BasicStatus, WheelPair, WheelLoad,
                              Battery, Steering, BodyFeedback, MotionStatus,
                              HardwareStatus, Reply>;

// Invalid payload sizes and invalid known enum/status encodings return nullopt.
std::optional<Feedback> DecodeFeedback(const Frame& frame,
    const std::optional<FirmwareIdentity>& identity = std::nullopt);

}  // namespace amc::chassis::lz300
