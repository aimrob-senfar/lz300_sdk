/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace amc::chassis::common {

enum class ReadStatus { kData, kTimeout, kError };

struct ReadResult {
  ReadStatus status;
  std::size_t size = 0;
};

// Single caller at a time. A read with capacity > 0 either returns data, times
// out without data, or reports an error. A successful write consumes all bytes.
class ISerialTransport {
 public:
  virtual ~ISerialTransport() = default;
  virtual bool Open(const std::string& endpoint) = 0;
  virtual void Close() = 0;
  virtual bool IsOpen() const = 0;
  virtual bool Write(const std::vector<std::uint8_t>& bytes) = 0;
  virtual ReadResult Read(std::uint8_t* data, std::size_t capacity,
                          std::chrono::milliseconds timeout) = 0;
  virtual std::string LastError() const = 0;
};

}  // namespace amc::chassis::common
