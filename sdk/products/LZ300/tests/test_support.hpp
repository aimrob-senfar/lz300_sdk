/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <amc_chassis_sdk/lz300/lz_serial_protocol.hpp>
#include <stdexcept>
#include <string>

#define CHECK(...) do { if (!(__VA_ARGS__)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " + #__VA_ARGS__); } while (false)

namespace lz300_test {

using amc::chassis::lz300::Bytes;
using amc::chassis::lz300::Command;

inline Bytes Wire(Command cmd, const Bytes& payload) {
  Bytes packet{0x0a, 0x0c, static_cast<std::uint8_t>(payload.size()), 0,
               static_cast<std::uint8_t>(cmd)};
  std::uint8_t checksum = packet[2] ^ packet[4];
  for (const auto byte : payload) {
    packet.push_back(byte);
    checksum ^= byte;
  }
  packet.push_back(checksum);
  return packet;
}

inline void Append(Bytes& dest, const Bytes& src) {
  dest.insert(dest.end(), src.begin(), src.end());
}

inline const Bytes kIdentity{0x30, 0x10, 0x21, 0x40, 0, 0, 0x0f, 0x06};
inline const Bytes kBasicPcDisabled{0, 2, 0, 0, 0, 0, 0, 0};
inline const Bytes kBasicPcEnabled{0, 2, 1, 0, 0, 0, 0, 0};

inline Bytes HealthyHardware() {
  Bytes p(41, 0);
  for (auto i : {0, 1, 2, 3, 4, 5, 11, 15, 19, 23}) p[i] = 1;
  p[40] = 15;
  return p;
}

}  // namespace lz300_test
