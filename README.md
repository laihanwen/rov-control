# rov-control

重组后的 ROV/AUV 控制系统代码仓库，用于统一管理下位机固件、上位机/树莓派控制与遥测程序、通信协议文档及测试工具。

## 目录结构

| 目录 | 说明 |
| --- | --- |
| `firmware/` | STM32 下位机固件（主控、推进器混控、传感器与姿态控制等） |
| `companion/` | 上位机 / 树莓派端控制与遥测程序（Python） |
| `docs/` | 系统架构、通信协议与开发规范文档 |
| `tests/` | 协议联调、控制算法与集成测试 |
| `tools/` | 调试、烧录、日志分析等辅助脚本 |

## 构建与环境验证（方案 A）

本仓库推荐统一使用 **CMake + Ninja + Arm GNU Toolchain (`arm-none-eabi-gcc`)** 编译 STM32F405RGTx 固件，使用宿主机 GCC 运行 C 单元测试，使用 Python 运行上位机/协议测试。

- 工具链文件：[cmake/toolchains/arm-none-eabi-gcc.cmake](cmake/toolchains/arm-none-eabi-gcc.cmake)
- 预设文件：[CMakePresets.json](CMakePresets.json)（支持 `firmware-debug`、`firmware-release`、`host-tests`）
- 本机 E 盘覆盖预设：`CMakeUserPresets.json`（已被 `.gitignore` 忽略，将构建目录与 `ccache` 等缓存重定向至 E 盘）
- 环境自检脚本：[tools/verify_env.py](tools/verify_env.py)

运行环境自检：

```powershell
. E:\project_rov\.cache\env.ps1
python tools/verify_env.py
```

## 开发约定

- 默认分支：`main`
- 历史归档与参考代码保存在仓库外，避免构建产物、备份和压缩包进入版本控制
- 迁移代码时保持固件源码与配置（如 `*.ioc`、`*.uvprojx`、`*.s`、`*.ld`、`CMakeLists.txt`、`CMakePresets.json`）受 Git 管理
- 忽略本地构建输出、IDE 配置与临时诊断文件（详见 `.gitignore`）
