/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <amc_chassis_sdk/common/serial/iserial_transport.hpp>

namespace amc::chassis::common {

class PosixSerialTransport final : public ISerialTransport {
 public:
  PosixSerialTransport() = default;
  ~PosixSerialTransport() override;
  PosixSerialTransport(const PosixSerialTransport&) = delete;
  PosixSerialTransport& operator=(const PosixSerialTransport&) = delete;

  bool Open(const std::string& endpoint) override;
  void Close() override;
  bool IsOpen() const override;
  bool Write(const std::vector<std::uint8_t>& bytes) override;
  ReadResult Read(std::uint8_t* data, std::size_t capacity,
                  std::chrono::milliseconds timeout) override;
  std::string LastError() const override;

 private:
  bool Fail(const char* operation);
  int fd_ = -1;
  bool exclusive_ = false;
  std::string last_error_;
};

}  // namespace amc::chassis::common
