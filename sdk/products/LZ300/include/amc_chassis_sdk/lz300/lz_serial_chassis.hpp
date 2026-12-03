/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <functional>
#include <memory>
#include <string>

#include <amc_chassis_sdk/common/serial/iserial_transport.hpp>
#include <amc_chassis_sdk/lz300/lz_serial_protocol.hpp>

namespace amc::chassis::lz300 {

template <typename T>
struct Received {
  T value;
  Clock::time_point received_at;  // Host time, not a device measurement timestamp.
};

struct SerialChassisState {
  std::optional<Received<FirmwareIdentity>> identity;
  std::optional<Received<BasicStatus>> basic;
  std::optional<Received<WheelPair>> right_odometer, left_odometer;
  std::optional<Received<WheelPair>> right_speed, left_speed;
  std::optional<Received<WheelPair>> right_legacy_speed, left_legacy_speed;
  std::optional<Received<WheelLoad>> wheel_load;
  std::optional<Received<Battery>> battery;
  std::optional<Received<Steering>> steering;
  std::optional<Received<BodyFeedback>> body;
  std::optional<Received<MotionStatus>> motion;
  std::optional<Received<HardwareStatus>> hardware;
  std::optional<Received<Reply>> last_reply;
};

enum class PollStatus { kData, kTimeout, kError };

struct PollResult {
  PollStatus status;
  std::size_t updated = 0;
  std::size_t invalid_payloads = 0;
};

// Single-threaded, caller-driven serial SDK. Connection and polling do not
// transmit. Command methods return write success, not MCU execution success.
class LzSerialChassis {
 public:
  using TimeSource = std::function<Clock::time_point()>;
  static constexpr auto kCommandInterval = std::chrono::milliseconds{120};

  LzSerialChassis();
  explicit LzSerialChassis(std::unique_ptr<common::ISerialTransport> transport,
                           TimeSource now = Clock::now);
  ~LzSerialChassis();

  bool Connect(const std::string& endpoint);
  void Disconnect();  // Closes the port without sending commands.
  bool IsConnected() const;
  PollResult Poll(std::chrono::milliseconds timeout = std::chrono::milliseconds{20});

  const SerialChassisState& GetState() const noexcept { return state_; }
  const std::string& LastError() const noexcept { return last_error_; }

  bool RequestVersion();
  bool SetExtendedFeedback(bool enabled);
  bool SelectPcMode();
  bool EnableMotor(bool enabled);
  bool ReleaseParking();
  bool SetMotionCommand(const MotionCommand& command);
  bool MotionReady() const;

 private:
  void Apply(const Feedback& feedback, Clock::time_point stamp);
  bool Send(const Bytes& bytes, bool disable = false);
  bool Fail(std::string message);
  bool ActuatorsReady(Clock::time_point now) const;
  void ClearEnableRequest();

  std::unique_ptr<common::ISerialTransport> transport_;
  TimeSource now_;
  SerialFrameParser parser_;
  SerialChassisState state_;
  std::string last_error_;
  std::optional<Clock::time_point> last_tx_, enable_at_, motion_barrier_;
  bool nonzero_sent_ = false;
};

}  // namespace amc::chassis::lz300
