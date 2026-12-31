# 香橙派 5 Max（Orange Pi 5 Max）中控与遥测程序

本目录包含运行在 **香橙派 5 Max（RK3588）** 上的全双工串口控制驱动与相对姿态遥测解码库，用于与 STM32F405 下位机 `USART2` 通信。

- [rov_link.py](rov_link.py)：全双工控制与遥测统一驱动（`ControlCommand`、`encode_command`、`RovSerialLink`），同一串口同时下发 11 字节控制帧与接收 24 字节相对欧拉角帧
- [auv_telemetry.py](auv_telemetry.py)：纯标准库增量解码器（`Decoder`、`Attitude`、`crc16`），支持任意分片、CRC 错误重同步与 NaN/Inf 过滤
- [receive_attitude.py](receive_attitude.py)：独立串口遥测监听示例（默认 `/dev/ttyUSB0`，输出 JSON 行至 stdout，超时无有效帧时在 stderr 告警）
- [requirements.txt](requirements.txt) / [requirements-dev.txt](requirements-dev.txt)：运行与测试依赖

完整协议字节定义与引脚映射见 [docs/protocol.md](../docs/protocol.md)。

## 香橙派 5 Max 串口准备

推荐优先使用 **USB 转 3.3V TTL**（免改设备树），或启用 40-pin 排针串口：

- **USB 转 TTL**：通常为 `/dev/ttyUSB0` 或 `/dev/ttyACM0`（确认模块输出为 **3.3V TTL**，切勿直接接 RS232 电平）。
- **40-pin 排针 UART**：在 `orangepi-config` 或 `/boot/orangepiEnv.txt` 中开启对应 `uart*-m*` overlay（注意避开系统调试串口 `ttyFIQ0` / `ttyS2`），启用后对应 `/dev/ttyS*` 设备。
- **串口权限**（执行后重新登录生效）：

```bash
sudo usermod -aG dialout $USER
```

## 安装与运行

需要 Python 3.9+（本机开发环境可直接使用 `E:\project_rov\.venv`）。

```bash
# 香橙派 5 Max (Linux)
cd companion
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt

# 仅监听相对欧拉角遥测
python receive_attitude.py --port /dev/ttyUSB0 --baud 9600
```

输出示例（每行一个 JSON 对象，线上协议仍为 24 字节小端二进制帧）：

```json
{"sequence": 0, "sample_ms": 1000, "pitch_deg": 12.5, "roll_deg": -3.25, "yaw_deg": 270.0}
```

## 全双工控制 + 欧拉角遥测调用示例

不要同时运行两个进程抢占同一个串口。使用 `RovSerialLink` 在单个串口对象上同时收发：

```python
import time
from companion import ControlCommand, RovSerialLink

with RovSerialLink(port="/dev/ttyUSB0", baud=9600) as link:
    while True:
        cmd = ControlCommand(surge=0.3, speed_gear=0, yaw_pid=False)
        link.send_command(cmd)          # 持续发送，避免触发下位机 500 ms Failsafe
        frames = link.poll_attitude()   # 非阻塞读取并解码欧拉角
        if frames:
            print(frames[-1])
        elif link.is_telemetry_stale(max_age_s=1.0):
            print("telemetry stale")
        time.sleep(0.05)                # 20 Hz 示例周期
```

> 波特率说明：当前默认 `9600 baud` 与下位机 `ROV_CONTROL_UART_BAUD` 一致（兼容旧遥控链路）。后续完全由香橙派 5 Max 接管控制后，可同步修改 [rov_config.h](../firmware/app/Inc/rov_config.h) 中 `ROV_CONTROL_UART_BAUD` 与上位机 `baud` 参数为 `115200`。
