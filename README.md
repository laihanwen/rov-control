# rov-control

重组后的 ROV/AUV 控制系统代码仓库，用于统一管理 STM32 下位机 8 推固件、香橙派 5 Max（Orange Pi 5 Max）中控与遥测程序、通信协议文档及测试工具。

## 目录结构

| 目录 | 说明 |
| --- | --- |
| `firmware/` | STM32F405 下位机 8 推固件（主控、推进器混控、舵机、IMU 与欧拉角遥测） |
| `companion/` | 香橙派 5 Max（RK3588）中控全双工串口驱动与遥测解码程序（Python） |
| `docs/` | 系统架构、通信协议与开发规范文档 |
| `tests/` | 协议联调、控制算法与集成测试 |
| `tools/` | 调试、烧录、日志分析等辅助脚本 |

## 构建与环境验证（方案 A）

本仓库统一使用 **CMake + Ninja + Arm GNU Toolchain (`arm-none-eabi-gcc`)** 编译 STM32F405RGTx 8 推固件，使用宿主机 MinGW `gcc` 运行 C 单元测试，使用 Python 运行上位机/协议测试。

- 工具链文件：[cmake/toolchains/arm-none-eabi-gcc.cmake](cmake/toolchains/arm-none-eabi-gcc.cmake)
- 预设文件：[CMakePresets.json](CMakePresets.json)（`firmware-debug`、`firmware-release`、`host-tests`）
- 本机 E 盘覆盖预设：`CMakeUserPresets.json`（已被 `.gitignore` 忽略，将构建目录与 `ccache` 等缓存重定向至 E 盘）
- 硬件/参数集中配置：[firmware/app/Inc/rov_config.h](firmware/app/Inc/rov_config.h)
- 通信协议与引脚映射：[docs/protocol.md](docs/protocol.md)
- 环境自检脚本：[tools/verify_env.py](tools/verify_env.py)

常用命令（在 PowerShell 中先激活 E 盘环境）：

```powershell
. E:\project_rov\.cache\env.ps1
python tools/verify_env.py

# 交叉编译 STM32 固件
cmake --preset local-firmware-debug
cmake --build --preset local-firmware-debug
cmake --preset local-firmware-release
cmake --build --preset local-firmware-release

# 运行宿主机 C 单测与 C↔Python 遥测联调
cmake --preset local-host-tests
ctest --test-dir E:\project_rov\.cache\build\rov-control\local-host-tests --output-on-failure
python -m pytest tests/test_telemetry_interop.py tests/test_companion_link.py -v
```

## 开发约定

- 默认分支：`main`
- 历史归档与参考代码保存在仓库外，避免构建产物、备份和压缩包进入版本控制
- 迁移代码时保持固件源码与配置（如 `*.ioc`、`*.uvprojx`、`*.s`、`*.ld`、`CMakeLists.txt`、`CMakePresets.json`）受 Git 管理
- 忽略本地构建输出、IDE 配置与临时诊断文件（详见 `.gitignore`）
