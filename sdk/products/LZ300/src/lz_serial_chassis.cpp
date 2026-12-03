/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/lz300/lz_serial_chassis.hpp>

#include <amc_chassis_sdk/common/serial/posix_serial_transport.hpp>

#include <algorithm>
#include <type_traits>
#include <utility>

namespace amc::chassis::lz300 {
namespace {

using namespace std::chrono_literals;

template <typename T, typename Duration>
bool Fresh(const std::optional<Received<T>>& sample, Clock::time_point now, Duration max_age) {
  return sample && now >= sample->received_at && now - sample->received_at < max_age;
}

template <typename T>
bool After(const std::optional<Received<T>>& sample, Clock::time_point start) {
  return sample && sample->received_at > start;
}

bool Supported(const SerialChassisState& state) {
  return state.identity && state.identity->value.supports_extended_status();
}

bool Healthy(const HardwareStatus& hw) {
  if (!hw.extension || hw.extension->shutdown_overspeed_mask != 0) return false;
  for (std::size_t i = 0; i < 4; ++i) {
    if (!hw.extension->online[i] || hw.motor_state[i] != 1 ||
        hw.motor_fault[i] != 0 || hw.extension->raw_fault[i] != 0) return false;
  }
  return hw.servo_online[0] && hw.servo_online[1] &&
         hw.servo_fault[0] == 0 && hw.servo_fault[1] == 0;
}

bool PlausibleSpeeds(const WheelPair& wheels) {
  return std::all_of(wheels.values.begin(), wheels.values.end(),
                     [](auto value) { return value >= -10000 && value <= 10000; });
}

bool Stopped(const WheelPair& wheels) {
  return std::all_of(wheels.values.begin(), wheels.values.end(),
                     [](auto value) { return value >= -5 && value <= 5; });
}

bool Centered(const SteeringActuator& steering) {
  return steering.angle_centideg >= -300 && steering.angle_centideg <= 300 &&
         steering.target_centideg >= -300 && steering.target_centideg <= 300;
}

}  // namespace

LzSerialChassis::LzSerialChassis()
    : LzSerialChassis(std::make_unique<common::PosixSerialTransport>()) {}

LzSerialChassis::LzSerialChassis(std::unique_ptr<common::ISerialTransport> transport,
                                 TimeSource now)
    : transport_(std::move(transport)), now_(now ? std::move(now) : TimeSource{Clock::now}) {}

LzSerialChassis::~LzSerialChassis() { Disconnect(); }

bool LzSerialChassis::Connect(const std::string& endpoint) {
  Disconnect();
  if (!transport_) return Fail("serial transport is not set");
  if (!transport_->Open(endpoint)) return Fail(transport_->LastError());
  last_error_.clear();
  return true;
}

void LzSerialChassis::Disconnect() {
  if (transport_) transport_->Close();
  state_ = {};
  parser_.Reset();
  last_tx_.reset();
  ClearEnableRequest();
}

bool LzSerialChassis::IsConnected() const { return transport_ && transport_->IsOpen(); }

PollResult LzSerialChassis::Poll(std::chrono::milliseconds timeout) {
  if (!IsConnected()) {
    Fail("serial transport is not open");
    return {PollStatus::kError};
  }
  std::array<std::uint8_t, 1024> bytes{};
  const auto read = transport_->Read(bytes.data(), bytes.size(), timeout);
  const auto stamp = now_();
  if (read.status == common::ReadStatus::kError ||
      (read.status == common::ReadStatus::kData && (read.size == 0 || read.size > bytes.size()))) {
    const auto error = transport_->LastError();
    Disconnect();
    Fail(error.empty() ? "serial read failed" : error);
    return {PollStatus::kError};
  }
  last_error_.clear();
  if (read.status == common::ReadStatus::kTimeout) {
    parser_.Feed(nullptr, 0, stamp);
    return {PollStatus::kTimeout};
  }
  if (nonzero_sent_ && !MotionReady()) ClearEnableRequest();
  PollResult result{PollStatus::kData};
  for (const auto& frame : parser_.Feed(bytes.data(), read.size, stamp)) {
    const auto identity = state_.identity ? std::optional<FirmwareIdentity>{state_.identity->value}
                                          : std::nullopt;
    const auto decoded = DecodeFeedback(frame, identity);
    if (!decoded) {
      ++result.invalid_payloads;
      if (frame.command == Command::kBasicStatus) state_.basic.reset();
      if (frame.command == Command::kHardwareStatus) state_.hardware.reset();
      if (frame.command == Command::kSteering) state_.steering.reset();
      if (frame.command == Command::kMotionStatus) state_.motion.reset();
    } else {
      Apply(*decoded, stamp);
      ++result.updated;
    }
    if (nonzero_sent_ && !MotionReady()) ClearEnableRequest();
  }
  return result;
}

void LzSerialChassis::Apply(const Feedback& feedback, Clock::time_point stamp) {
  std::visit([&](const auto& value) {
    using T = std::decay_t<decltype(value)>;
    const Received<T> sample{value, stamp};
    if constexpr (std::is_same_v<T, FirmwareIdentity>) {
      if (!state_.identity || state_.identity->value.bytes != value.bytes) {
        state_ = {};
        ClearEnableRequest();
      }
      state_.identity = sample;
    } else if constexpr (std::is_same_v<T, BasicStatus>) {
      state_.basic = sample;
      if (value.control_mode != ControlMode::kPc) ClearEnableRequest();
    } else if constexpr (std::is_same_v<T, WheelPair>) {
      auto& right = value.kind == WheelPairKind::kOdometerMm ? state_.right_odometer :
                    value.kind == WheelPairKind::kSpeedMmPerSec ? state_.right_speed : state_.right_legacy_speed;
      auto& left = value.kind == WheelPairKind::kOdometerMm ? state_.left_odometer :
                   value.kind == WheelPairKind::kSpeedMmPerSec ? state_.left_speed : state_.left_legacy_speed;
      (value.side == Side::kRight ? right : left) = sample;
    } else if constexpr (std::is_same_v<T, WheelLoad>) {
      state_.wheel_load = sample;
    } else if constexpr (std::is_same_v<T, Battery>) {
      state_.battery = sample;
    } else if constexpr (std::is_same_v<T, Steering>) {
      state_.steering = sample;
    } else if constexpr (std::is_same_v<T, BodyFeedback>) {
      state_.body = sample;
    } else if constexpr (std::is_same_v<T, MotionStatus>) {
      state_.motion = sample;
    } else if constexpr (std::is_same_v<T, HardwareStatus>) {
      state_.hardware = sample;
    } else if constexpr (std::is_same_v<T, Reply>) {
      state_.last_reply = sample;
    }
  }, feedback);
}

bool LzSerialChassis::RequestVersion() { return Send(BuildVersionQuery()); }

bool LzSerialChassis::SetExtendedFeedback(bool enabled) {
  if (!enabled && enable_at_) return Fail("disable motors before turning off extended feedback");
  return Send(BuildExtendedFeedback(enabled));
}

bool LzSerialChassis::SelectPcMode() {
  const auto now = now_();
  if (enable_at_ || !Fresh(state_.basic, now, 2500ms) || state_.basic->value.software_enabled ||
      !Supported(state_) || !Fresh(state_.identity, now, 5s)) {
    return Fail("PC mode selection requires fresh disabled status and a supported firmware identity");
  }
  return Send(BuildPcModeCommand());
}

bool LzSerialChassis::EnableMotor(bool enabled) {
  if (!enabled) {
    ClearEnableRequest();
    return Send(BuildMotorPower(false), true);
  }
  const auto now = now_();
  if (enable_at_ || !Fresh(state_.basic, now, 2500ms) ||
      state_.basic->value.control_mode != ControlMode::kPc || state_.basic->value.software_enabled ||
      !Supported(state_) || !Fresh(state_.identity, now, 5s)) {
    return Fail("motor enable requires fresh disabled PC status and a supported firmware identity");
  }
  if (!Send(BuildMotorPower(true))) return false;
  enable_at_ = now_();
  motion_barrier_ = enable_at_;
  // Require new feedback rather than data cached before this enable request.
  return true;
}

bool LzSerialChassis::ActuatorsReady(Clock::time_point now) const {
  return enable_at_ && Supported(state_) &&
         Fresh(state_.basic, now, 2500ms) && After(state_.basic, *enable_at_) &&
         state_.basic->value.control_mode == ControlMode::kPc && state_.basic->value.software_enabled &&
         Fresh(state_.hardware, now, 2500ms) && After(state_.hardware, *enable_at_) &&
         Healthy(state_.hardware->value);
}

bool LzSerialChassis::MotionReady() const {
  const auto now = now_();
  if (!ActuatorsReady(now) || !motion_barrier_ ||
      !Fresh(state_.right_speed, now, 800ms) || !After(state_.right_speed, *motion_barrier_) ||
      !Fresh(state_.left_speed, now, 800ms) || !After(state_.left_speed, *motion_barrier_) ||
      !Fresh(state_.steering, now, 800ms) || !After(state_.steering, *motion_barrier_) ||
      !Fresh(state_.motion, now, 800ms) || !After(state_.motion, *motion_barrier_) ||
      !PlausibleSpeeds(state_.right_speed->value) || !PlausibleSpeeds(state_.left_speed->value)) {
    return false;
  }
  const auto mode = state_.motion->value.mode_code;
  if (mode >= 0x04 && mode <= 0x09) return false;
  if (nonzero_sent_) return true;
  return mode == 0 && Stopped(state_.right_speed->value) && Stopped(state_.left_speed->value) &&
         Centered(state_.steering->value.right) && Centered(state_.steering->value.left);
}

bool LzSerialChassis::ReleaseParking() {
  if (nonzero_sent_ || !ActuatorsReady(now_())) {
    return Fail("parking release requires a pending enable with fresh healthy actuator feedback");
  }
  if (!Send(BuildParkingRelease())) return false;
  motion_barrier_ = now_();
  return true;
}

bool LzSerialChassis::SetMotionCommand(const MotionCommand& command) {
  const auto bytes = BuildMotion(command);
  if (!bytes || command.spin_mm_s != 0) return Fail("invalid motion or spin unsupported by chassis API");
  if (command.speed_mm_s != 0 || command.steering_centideg != 0) {
    if (!MotionReady()) {
      if (nonzero_sent_) ClearEnableRequest();
      return Fail("fresh, ready PC motion feedback is required");
    }
    if (!Send(*bytes)) return false;
    nonzero_sent_ = true;
    return true;
  }
  if (!enable_at_ || !state_.basic || state_.basic->value.control_mode != ControlMode::kPc) {
    return Fail("zero motion requires a local enable request and PC control; disable is always allowed");
  }
  return Send(*bytes);
}

bool LzSerialChassis::Send(const Bytes& bytes, bool disable) {
  if (!IsConnected()) return Fail("serial transport is not open");
  const auto now = now_();
  if (!disable && last_tx_ && now - *last_tx_ < kCommandInterval) {
    return Fail("wait at least 120 ms between normal firmware commands");
  }
  const bool success = transport_->Write(bytes);
  last_tx_ = now_();
  if (!success) {
    ClearEnableRequest();
    return Fail(transport_->LastError());
  }
  last_error_.clear();
  return true;
}

bool LzSerialChassis::Fail(std::string message) {
  last_error_ = std::move(message);
  return false;
}

void LzSerialChassis::ClearEnableRequest() {
  enable_at_.reset();
  motion_barrier_.reset();
  nonzero_sent_ = false;
}

}  // namespace amc::chassis::lz300
