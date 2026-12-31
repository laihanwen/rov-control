# rov-control

8 推进器 ROV/AUV 控制系统，包含 STM32F405 下位机固件与香橙派 5 Max（Orange Pi 5 Max）中控及遥测程序。

## 项目内容

- **下位机固件（`firmware/`）**：基于 STM32F405RGTx，实现 8 推进器动力分配、双舵机控制、三轴姿态 PID、500 ms 断连保护，以及 `USART2` 24 字节相对欧拉角上行遥测。
- **中控上位机（`companion/`）**：面向香橙派 5 Max（RK3588）的 Python 全双工串口驱动与欧拉角遥测解码器。
- **协议与测试（`docs/`、`tests/`、`tools/`）**：通信协议与硬件引脚映射见 [docs/protocol.md](docs/protocol.md)，硬件参数集中配置见 [firmware/app/Inc/rov_config.h](firmware/app/Inc/rov_config.h)。

## 目录结构

| 目录 | 说明 |
| --- | --- |
| `firmware/` | STM32F405 8 推下位机固件 |
| `companion/` | 香橙派 5 Max 全双工控制与遥测程序（Python） |
| `docs/` | 通信协议与硬件引脚文档 |
| `tests/` | 宿主机 C 单元测试与 C↔Python 协议联调测试 |
| `tools/` | 环境自检与辅助脚本 |

## 构建与测试

```bash
# 固件交叉编译（CMake + Ninja + arm-none-eabi-gcc）
cmake --preset firmware-release && cmake --build --preset firmware-release

# 宿主机 C 单测与协议联调测试
cmake --preset host-tests && ctest --test-dir build/host-tests --output-on-failure
```
