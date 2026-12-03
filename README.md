# AMC LZ300 SDK

AMC LZ300 底盘的 Linux C++17 串口 SDK，提供底盘控制和反馈读取。不依赖 ROS，串口默认使用 **115200、8N1、无流控**。

## 在 Linux 构建

需要 CMake 3.10 或以上和支持 C++17 的编译器。

```bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build .
ctest --output-on-failure
```

`AMC_LZ300_SDK_BUILD_TESTS` 和 `AMC_LZ300_SDK_BUILD_EXAMPLES` 默认开启。自动测试无需连接底盘。

## 只查询版本并接收反馈

从构建目录运行以下命令。建议使用设备实际的 `/dev/serial/by-id/...` 路径，避免插拔后设备编号变化。

```bash
./sdk/products/LZ300/lz300_serial_smoke_test /dev/ttyUSB0@115200
```

工具只发送版本查询，等待固件身份、基本状态、轮速和电池反馈。串口须可读写且未被其他程序占用。

## 接入自己的程序

用 `add_subdirectory` 引入本仓库后，链接 `amc::lz300_sdk`。也可配置 `CMAKE_INSTALL_PREFIX`、执行 `cmake --build . --target install`，再用 `find_package(amc_lz300_sdk CONFIG REQUIRED)` 获取同名目标。

下面的示例最多等待 3 秒，收到版本应答后打印软件版本。

```cpp
#include <amc_chassis_sdk/lz300/lz_serial_chassis.hpp>

#include <chrono>
#include <iomanip>
#include <iostream>

int main(int argc, char** argv) {
  using namespace amc::chassis::lz300;
  using namespace std::chrono_literals;

  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " DEVICE[@115200]\n";
    return 2;
  }

  LzSerialChassis chassis;
  if (!chassis.Connect(argv[1]) || !chassis.RequestVersion()) {
    std::cerr << chassis.LastError() << '\n';
    return 1;
  }

  const auto deadline = Clock::now() + 3s;
  while (Clock::now() < deadline) {
    if (chassis.Poll().status == PollStatus::kError) {
      std::cerr << chassis.LastError() << '\n';
      return 1;
    }
    if (const auto& identity = chassis.GetState().identity) {
      std::cout << "Firmware 0x" << std::hex << std::setw(4) << std::setfill('0')
                << identity->value.software_version() << '\n';
      return 0;
    }
  }

  std::cerr << "Timed out waiting for the firmware version\n";
  return 1;
}
```

[串口协议与控制接口](sdk/products/LZ300/README.md) · [发布清单](RELEASE_MANIFEST.md) · [Apache-2.0 许可证](LICENSE)
