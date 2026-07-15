# 地面站对接开发手册

> **版本**: v1.0 | **日期**: 2026-07-15 | **适用**: 绳系卫星项目地面站软件

---

## 1. 概述

地面站负责与主星通过 LoRa 进行双向通信，接收遥测数据并下发控制指令。本手册定义地面站软件的接口规范、数据格式、UI 设计要求和对接方式。

### 1.1 硬件要求

| 设备 | 型号 | 接口 |
|------|------|------|
| LoRa 模块 | DX-LR03-433T30D | USB-UART (CH340), COM口, 9600-8-N-1 |
| SSTV 接收 | RTL-SDR 或 SA818S RX | 音频线路输入 (3.5mm) |
| PC | Windows/Linux | Python 3.10+, 2个USB口 |

### 1.2 通信架构

```
地面站 PC
├── COMx (LoRa 串口) ←→ DX-LR03 ← 433MHz → 主星
├── 音频输入 ← RTL-SDR ← 433MHz FM ← 主星 SA818S
└── GUI 界面 (工控风格)
```

---

## 2. UI 设计规范 (工控软件风格)

### 2.1 配色方案

```
背景:       #1a1a2e (深蓝黑)
面板:       #16213e (暗蓝)
边框:       #0f3460 (藏蓝)
主文字:     #e0e0e0 (浅灰)
数值:       #00ff88 (荧光绿 - 正常值)
警告:       #ffaa00 (琥珀色)
危险:       #ff3333 (红色)
标题栏:     #0d1117 (深黑)
高亮选中:   #1a3a5c
```

### 2.2 布局结构

```
┌─────────────────────────────────────────────────┐
│  [标题栏] 1U CubeSat 地面站 v1.0   COM:✓  LoRa:✓  │
├────────────┬────────────────────┬───────────────┤
│ 卫星状态    │                    │ 命令面板       │
│ ┌────────┐ │                    │ ┌───────────┐ │
│ │主星     │ │   遥测数据表格      │ │ 释放  ▶   │ │
│ │V: 5.02V│ │   (实时滚动)       │ │ 回收  ◀   │ │
│ │I: 125mA│ │                    │ │ 拍照  ◎   │ │
│ │正常    │ │                    │ │ SSTV  ▣   │ │
│ ├────────┤ │                    │ ├───────────┤ │
│ │左伴星   │ │                    │ │ 电源模式   │ │
│ │V: 4.95V│ │                    │ │ ○ 正常    │ │
│ │在线    │ │                    │ │ ○ 低功耗  │ │
│ ├────────┤ │                    │ │ ○ 紧急    │ │
│ │右伴星   │ │                    │ └───────────┘ │
│ │V: 4.91V│ │                    │               │
│ │在线    │ │                    │ ┌───────────┐ │
│ └────────┘ │                    │ │日志        │ │
│            │                    │ │ (状态栏)    │ │
├────────────┴────────────────────┴───────────────┤
│  [状态栏] 已连接 | 遥测: 1234包 | 丢包率: 0.1%  │
└─────────────────────────────────────────────────┘
```

### 2.3 组件要求

| 组件 | 要求 |
|------|------|
| 卫星状态面板 | 三颗星各自的电压、电流、在线状态，用不同颜色区分正常/警告/离线 |
| 遥测表格 | 实时滚动显示所有 15 个遥测字段，最新数据高亮 |
| 命令面板 | 物理按钮风格，操作前二次确认 |
| 状态栏 | COM口状态、LoRa信号质量、收发包计数、丢包率 |
| SSTV 预览 | 接收到的 SSTV 图像显示区域 (支持 Robot36 自动解码) |
| 日志区域 | 时间戳 + 事件 (命令发送/ACK/状态变化/错误) |

---

## 3. 数据接口

### 3.1 LoRa 串口通信

```python
import serial

# 打开串口
ser = serial.Serial(
    port='COM3',        # Windows: COM3, Linux: /dev/ttyUSB0
    baudrate=9600,
    bytesize=serial.EIGHTBITS,
    parity=serial.PARITY_NONE,
    stopbits=serial.STOPBITS_ONE,
    timeout=0.1
)
```

### 3.2 帧收发 (Python 参考实现)

详见 `protocol.py` — 完整的二进制协议编解码实现。

```python
from protocol import ProtoFrame, TelemetryFast, build_command, parse_telemetry

# 发送命令
frame = build_command(CMD_DEPLOY, struct.pack('>H', 150))
ser.write(frame)
```

### 3.3 遥测数据模型

```python
from dataclasses import dataclass
from datetime import datetime

@dataclass
class SatelliteStatus:
    """单颗卫星状态"""
    name: str               # "主星" / "左伴星" / "右伴星"
    online: bool            # 在线状态
    voltage: float          # 电压 (V)
    current: float          # 电流 (mA) — 仅主星
    power: float            # 功率 (mW) — 仅主星
    flags: int              # 状态标志位
    last_update: datetime   # 最后更新时间

@dataclass
class TelemetrySnapshot:
    """完整遥测快照"""
    timestamp: datetime
    seq: int
    # 电源
    bus_voltage: float      # V
    current: float          # mA
    power: float            # mW
    # 姿态
    accel_x: float          # g
    accel_y: float          # g
    accel_z: float          # g
    gyro_z: float           # °/s
    # 环境
    pressure: float         # hPa
    temperature: float      # °C
    heading: float          # °
    # 伴星
    sub_l_rssi: int         # 左伴星 RSSI
    sub_r_rssi: int         # 右伴星 RSSI
    # 舵机
    servo_pos: int          # mm
    # 状态
    flags: int
```

---

## 4. 数据存储

### 4.1 遥测日志 (CSV)

```
timestamp,seq,flags,busV,current,power,accX,accY,accZ,gyroZ,pressure,temp,heading,subL_rssi,subR_rssi,servo_pos
2026-07-15T10:00:00.000,1,0x11,5.02,125,628,0.002,0.001,1.003,-0.02,1013.42,31.25,180.5,42,38,0
```

建议文件名: `telem_YYYYMMDD.csv`，每日一个文件。

### 4.2 SSTV 图像存储

```
sstv_YYYYMMDD_HHMMSS_sub{L,R}.png
```

---

## 5. API 参考

### 5.1 Python 协议库

```python
# protocol.py — 核心函数

crc16_ccitt(data: bytes) -> int
    """CRC16-CCITT (poly=0x1021) 校验"""

build_frame(msg_type: int, seq: int, payload: bytes) -> bytes
    """构建完整 LoRa 帧 (含 SYNC + CRC16)"""

parse_frame(frame: bytes) -> tuple[int, int, bytes] | None
    """解析帧 → (type, seq, payload) 或 None (无效帧)"""

pack_telem_fast(t: TelemetryFast) -> bytes
    """打包 TELEM_FAST 结构体为 24 字节"""

unpack_telem_fast(data: bytes) -> TelemetryFast
    """解包 24 字节 → TelemetryFast"""
```

### 5.2 命令构建

```python
CMD_DEPLOY     = 0x01   # payload: uint16 BE (mm)
CMD_RETRACT    = 0x02   # payload: uint16 BE (mm), 0xFFFF=全收
CMD_CAPTURE    = 0x03   # payload: uint8 flags
CMD_POWER_MODE = 0x04   # payload: uint8 mode
CMD_PING       = 0x06   # payload: (empty)
CMD_RESET      = 0x7F   # payload: (empty)

def cmd_deploy(mm: int) -> bytes:
    """构建释放命令"""
    return build_command(CMD_DEPLOY, struct.pack('>H', mm))

def cmd_capture(left=True, right=True, sstv=True, hires=False) -> bytes:
    """构建拍照命令"""
    flags = 0
    if left:  flags |= 0x01
    if right: flags |= 0x02
    if sstv:  flags |= 0x08
    if hires: flags |= 0x10
    return build_command(CMD_CAPTURE, bytes([flags]))
```

---

## 6. SSTV 对接

### 6.1 信号参数

| 参数 | 值 |
|------|------|
| 调制 | FM 模拟 |
| 频率 | 433.000 MHz |
| 频偏 | 25 kHz |
| SSTV 模式 | Robot36 (VIS code=8) |
| 分辨率 | 320×240 |
| 时长 | ~36 秒 |
| 音频采样率 | 40000 Hz (用于 PCM 传输) |

### 6.2 解码方法

**方案 A: QSSTV (Linux 推荐)**
```bash
qsstv &  # 启动 QSSTV
# 配置: 音频输入设备选 RTL-SDR 的虚拟音频线
# 自动检测 VIS 码并解码
```

**方案 B: MMSSTV (Windows)**
- 下载 MMSSTV, 选择音频输入设备
- 设置 RX Mode → Robot36
- 解码完成后自动保存到 History 目录

**方案 C: Python 自动化 (开发中)**
```python
# 监听音频输入 → 检测 VIS 码 → 调用外部解码器
def sstv_listen():
    import sounddevice as sd
    # 持续监听 433MHz 音频流
    # 检测 1900Hz/1200Hz 前导音 → 触发解码
```

---

## 7. 运行时状态机

地面站与卫星的典型交互流程:

```
地面站                      主星                      伴星
  │                          │                         │
  │◄══ TELEM_FAST (10s) ════│                         │
  │                          │                         │
  │── CMD_CAPTURE ──────────→│                         │
  │                          │── {"cmd":"capture"} ──→│
  │                          │                         │ 拍照
  │                          │                         │ 存TF卡
  │                          │                         │ SSTV编码
  │                          │◄══ PCM音频 (TCP8001) ═══│
  │                          │                         │
  │                          │ LEDC→SA818S TX          │
  │◄══ SSTV 音频 (UHF FM) ══│                         │
  │                          │                         │
  │ 解码→显示                │◄══ ACK ════════════════│
```

---

## 8. 错误处理

| 错误码 | 含义 | 处理 |
|--------|------|------|
| LoRa 超时 | 5秒无 ACK | 重试 3 次 → 标记离线 → 告警 |
| CRC 错误 | 帧校验失败 | 丢弃该帧 → 丢包计数 + 1 |
| 伴星离线 | 心跳超时 5 秒 | UI 标记为红色 "离线" |
| 电压低 | busV < 4.3V | 弹出警告 → 自动发送 CMD_POWER=LOW |
| SSTV 解码失败 | 无有效 VIS | 等待下一次传输 |

---

## 9. 附录

### A. LoRa AT 配置参考

地面站 DX-LR03 默认出厂参数可直接使用。如需修改:
```
+++              # 进入 AT 模式
AT+MODE=0        # 透传模式
AT+CHANNEL=433   # 433MHz
AT+BW=0          # 125kHz
AT+SF=12         # SF12
AT+CR=1          # 4/6
AT+POWER=5       # 最大功率
AT+CRC=1         # CRC 开
AT+RESET         # 保存重启
```

### B. 依赖安装

```bash
pip install pyserial numpy pillow
# 可选 (GUI):
pip install PyQt6
# 或 tkinter (Python 内置)
```
