# 树莓派 / 上位机相对姿态接收程序

本目录包含与 8 推固件配合使用的 Python 上位机遥测解码库与独立串口接收示例。

- [auv_telemetry.py](auv_telemetry.py)：纯标准库增量解码器（`Decoder`、`Attitude`、`crc16`），支持任意分片、CRC 错误重同步与 NaN/Inf 过滤
- [receive_attitude.py](receive_attitude.py)：独立串口接收示例（输出 JSON 行至 stdout，超过超时时间无有效帧时在 stderr 告警）
- [requirements.txt](requirements.txt) / [requirements-dev.txt](requirements-dev.txt)：运行与测试依赖

完整协议字节定义见 [docs/protocol.md](../docs/protocol.md)。

## 安装与运行

需要 Python 3.9+（本机开发环境可直接使用 `E:\project_rov\.venv`）。

```bash
# 树莓派 (Linux)
cd companion
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python receive_attitude.py --port /dev/serial0 --baud 9600
```

输出示例（每行一个 JSON 对象，线上协议仍为 24 字节小端二进制帧）：

```json
{"sequence": 0, "sample_ms": 1000, "pitch_deg": 12.5, "roll_deg": -3.25, "yaw_deg": 270.0}
```

## 与遥控发送程序共用同一个串口（全双工）

不要同时运行两个进程抢占同一个串口。在现有遥控发送程序里导入 `Decoder`，复用已打开的 `Serial(port, 9600, timeout=0)` 对象：

```python
import time
from auv_telemetry import Decoder

decoder = Decoder()
latest_attitude = None
last_rx_time = None

def poll_attitude(ser):
    global latest_attitude, last_rx_time
    data = ser.read(256)
    if data:
        frames = decoder.feed(data)
        if frames:
            latest_attitude = frames[-1]
            last_rx_time = time.monotonic()
```
