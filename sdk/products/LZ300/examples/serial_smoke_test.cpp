/*
 * Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <amc_chassis_sdk/lz300/lz_serial_chassis.hpp>

#include <charconv>
#include <iomanip>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
  using namespace amc::chassis::lz300;
  using namespace std::chrono_literals;
  int timeout_seconds = 5;
  const auto usage = [] {
    std::cerr << "Usage: lz300_serial_smoke_test DEVICE[@115200] [TIMEOUT_SECONDS]\n";
    return 2;
  };
  if (argc != 2 && argc != 3) return usage();
  if (argc == 3) {
    const std::string_view arg{argv[2]};
    const auto end = arg.data() + arg.size();
    const auto parsed = std::from_chars(arg.data(), end, timeout_seconds);
    if (parsed.ec != std::errc{} || parsed.ptr != end ||
        timeout_seconds < 1 || timeout_seconds > 120) return usage();
  }

  LzSerialChassis chassis;
  if (!chassis.Connect(argv[1]) || !chassis.RequestVersion()) {
    std::cerr << chassis.LastError() << '\n';
    return 1;
  }
  const auto end = Clock::now() + std::chrono::seconds{timeout_seconds};
  auto next_query = Clock::now() + 1s;
  while (Clock::now() < end) {
    if (chassis.Poll(20ms).status == PollStatus::kError) {
      std::cerr << chassis.LastError() << '\n';
      return 1;
    }
    const auto& state = chassis.GetState();
    if (state.identity && !state.identity->value.supports_extended_status()) {
      std::cerr << "Unsupported firmware identity (software 0x" << std::hex
                << state.identity->value.software_version() << ")\n";
      return 3;
    }
    if (state.identity && state.basic && state.right_speed && state.left_speed && state.battery) {
      std::cout << "LZ300 firmware 0x" << std::hex << std::setw(4) << std::setfill('0')
                << state.identity->value.software_version() << std::dec
                << ", mode " << static_cast<int>(state.basic->value.control_mode)
                << ", software enabled " << std::boolalpha << state.basic->value.software_enabled
                << ", battery " << state.battery->value.voltage_centivolt / 100.0 << " V\n";
      std::cout << "Wheel speed (RB RF LF LB, mm/s):";
      for (const auto v : state.right_speed->value.values) std::cout << ' ' << v;
      for (const auto v : state.left_speed->value.values) std::cout << ' ' << v;
      std::cout << '\n';
      return 0;
    }
    if (!state.identity && Clock::now() >= next_query) {
      if (!chassis.RequestVersion()) {
        std::cerr << chassis.LastError() << '\n';
        return 1;
      }
      next_query = Clock::now() + 1s;
    }
  }
  std::cerr << "Timed out waiting for LZ300 identity, basic status, both wheel streams and battery\n";
  return 1;
}
