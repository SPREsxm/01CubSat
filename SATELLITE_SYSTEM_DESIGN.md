# 🛰️ 1U CubeSat 绳系卫星系统 — 功能设计文档

> **版本**: v0.1.0  
> **架构**: 一主星 + 两伴星 (绳系双目立体视觉)  
> **主控芯片**: ESP32-S3 (主星) / XIAO ESP32S3 Sense (伴星)  
> **编译平台**: Arduino IDE  

---

## 目录

1. [系统概述](#1-系统概述)
2. [硬件架构](#2-硬件架构)
3. [主星 (MainStar_Host)](#3-主星-mainstar_host)
4. [伴星 (SubStar_Cam)](#4-伴星-substar_cam)
5. [传感器系统 (CubeSat_Sensors)](#5-传感器系统-cubesat_sensors)
6. [通信协议 (protocol)](#6-通信协议-protocol)
7. [SSTV 图像传输链路](#7-sstv-图像传输链路)
8. [电源管理状态机](#8-电源管理状态机)
9. [双目测距方案 (待实现)](#9-双目测距方案-待实现)
10. [地面站接口](#10-地面站接口)
11. [引脚分配汇总](#11-引脚分配汇总)
12. [已实现 vs 待实现](#12-已实现-vs-待实现)

---

## 1. 系统概述

本项目是一个 **1U CubeSat 绳系卫星系统**，由一颗主星和两颗伴星组成。

```
                        ┌─────────────────────────┐
                        │      地面站 (PC)         │
                        │   SSTV 解码 + 遥测 UI    │
                        └─────┬──────────┬────────┘
                              │ LoRa     │ UHF (SA818S)
                              │ 433MHz   │ 433MHz FM
        ╔═════════════════════╪══════════╪═════════════════════╗
        ║                     │  主星    │                     ║
        ║  ┌──────────────────┴──────────┴──────────────────┐  ║
        ║  │        ESP32-S3 MainStar_Host (1U)             │  ║
        ║  │                                                │  ║
        ║  │  ┌──────────┐  ┌──────────┐  ┌─────────────┐  │  ║
        ║  │  │ 十轴IMU+
             电流电压传感器│ │ Servo    │  │ DX-LR03     │  │  ║
        ║  │  │ (I2C Bus) │  │ (PWM 舵机)│  │ LoRa Module │  │  ║
        ║  │  └──────────┘  └────┬─────┘  └─────────────┘  │  ║
        ║  │                     │ 滑轨                       │  ║
        ║  │  ┌──────────┐       │                           │  ║
        ║  │  │ SA818S   │  ┌────┴──────────────────────┐   │  ║
        ║  │  │ UHF 模块 │  │ WiFi AP (TCP 8000/8001)   │   │  ║
        ║  │  └──────────┘  └────────┬─────────────────┘   │  ║
        ║  └────────────────────────┼──────────────────────┘  ║
        ║                           │ WiFi STA               ║
        ║     ╔═════════════════════╪═══════════════════════╗ ║
        ║     ║    伴星 L (左)      │    伴星 R (右)       ║ ║
        ║     ║  XIAO ESP32S3      │  XIAO ESP32S3        ║ ║
        ║     ║  OV3660 Camera     │  OV3660 Camera       ║ ║
        ║     ║  TF Card Storage   │  TF Card Storage     ║ ║
        ║     ║  SSTV Encoder      │  SSTV Encoder        ║ ║
        ║     ╚════════════════════╪═══════════════════════╝ ║
        ║                          │  ← 绳系/滑轨 →          ║
        ╚═════════════════════════════════════════════════════╝
```

### 核心功能

| 序号 | 功能 | 实现位置 | 状态 |
|------|------|----------|------|
| 1 | **姿态/环境监控** — 10轴IMU (加速度×3+陀螺×3+磁力×3+气压×1) I2C 直连主星 | 主星 I2C (0x23) | ✅ |
| 2 | **LoRa 遥测下行** — 24B 压缩二进制帧, 433MHz, SF12, 10s 间隔 | 主星 DX-LR03 | ✅ |
| 3 | **LoRa 命令上行** — 地面站控制滑轨/拍照/电源模式/复位 | 主星 DX-LR03 | ✅ |
| 4 | **SSTV 图像传输** — RGB565 拍照 → Robot36 编码 → PCM 音频 → UHF FM 下传 | 伴星→WiFi→主星→SA818S | ✅ |
| 5 | **双目立体视觉** — 两伴星同步拍照, 通过视差测距 | 待实现 | 🔲 |
| 6 | **滑轨舵机控制** — PWM 舵机驱动滑轨, 释放/收回伴星 | 主星 LEDC PWM | ✅ |
| 7 | **电源管理** — 四级电源状态机, 根据电压自动降级/恢复 | 主星 INA219 + power_mgr | ✅ |
| 8 | **WiFi 星间通信** — 主星 AP + 伴星 STA, TCP 双通道 (命令+音频) | ESP32-S3 WiFi | ✅ |
| 9 | **TF 卡存储** — 伴星拍照本地备份 | 伴星 SD_MMC | ✅ |

---

## 2. 硬件架构

### 2.1 项目目录结构

```
E:\PROJECT\01CubeSat/
├── SATELLITE_SYSTEM_DESIGN.md          # 本文档 — 系统功能设计总览
├── shared/protocol_spec.md             # 通信协议规范 v1.0 (权威文档)
├── MainStar_CAM/                       # ESP32-CAM — 主星 WiFi 测试 (临时)
│   ├── MainStar_CAM_WiFi.ino           # WiFi AP + TCP + IMU
│   ├── config.h, comm_wifi.h/.cpp      # WiFi 配置 + Raw Socket TCP
│   ├── audio_out.h/.cpp                # LEDC 音频输出
│   └── imu_10dof.h/.cpp                # 10轴 IMU 驱动
├── MainStar_Host/                      # ESP32S3 — 主星上位机 (Arduino)
│   ├── MainStar_Host.ino               # 主程序
│   ├── config.h, protocol.h/.cpp       # 配置 + 协议编解码
│   ├── comm_lora.h/.cpp                # LoRa 驱动
│   ├── comm_uhf.h/.cpp                 # UHF 驱动
│   ├── comm_wifi.h/.cpp                # WiFi AP+TCP
│   ├── audio_out.h/.cpp                # LEDC 音频输出
│   ├── servo_ctrl.h/.cpp               # 舵机 PWM
│   └── power_mgr.h                     # 电源状态机
├── SubStar_Cam/                        # XIAO ESP32S3 Sense — 伴星 (Arduino)
│   ├── SubStar_Cam.ino                 # 主程序
│   ├── config.h                        # 配置
│   ├── sstv_encoder.h/.cpp             # Robot36 SSTV 编码器
│   └── 3MF/                            # 3D 打印模型
├── CubeSat_Sensors/                    # [已废弃] ESP32-CAM — 旧传感器板
│   ├── CubeSat_Sensors.ino             # MPU6050+BMP280+QMC+INA219 (不再使用)
│   └── README.md
├── GroundStation/                      # PC 地面站 (Python)
│   ├── groundstation.py                # Tkinter HMI 主程序
│   ├── protocol.py                     # Python 协议镜像实现
│   ├── README.md / API.md              # 操作手册 / API 参考
│   └── dist/CubeSat_GroundStation.exe  # 打包好的 Windows 可执行文件
├── CameraWebServer/                    # ESP32-CAM WebServer 参考 (Espressif 原版)
├── ESP32CAM_Fast/                      # 优化版 CameraWebServer (低延时 WiFi 推流实验)
├── Doc/
│   ├── SSTV-Solution/                  # SSTV 教学资料 (TODO练习 + sin256.h)
│   ├── SA818S.pdf                      # SA818S 数据手册
│   └── LoRa/                           # DX-LR03 厂家资料包
└── 模型/                               # CAD 机械结构 (SLDPRT/SLDASM/STEP/DWG)
```

### 2.2 主星 (1U CubeSat)

| 组件 | 型号 | 接口 | 用途 |
|------|------|------|------|
| 上位机 | ESP32-S3 Dev Module | — | 系统主控 |
| 10轴 IMU | YbImu (0x23) | I2C (SDA/SCL) | 加速度×3+陀螺×3+磁力×3+气压×1 |
| 电流/电压 | INA219 (0x40) | I2C (同总线) | 电源监测 |
| LoRa 模块 | DX-LR03-433T30D | UART2 (9600) | 遥测/命令 |
| UHF 模块 | SA818S | UART1 (9600) + PTT GPIO | SSTV 音频下传 |
| 滑轨舵机 | PWM 舵机 (50Hz) | LEDC GPIO13 | 伴星收放 |

### 2.2 伴星 ×2 (1U 各一)

| 组件 | 型号 | 接口 | 用途 |
|------|------|------|------|
| 上位机 | XIAO ESP32S3 Sense | — | 伴星主控 |
| 摄像头 | OV3660 | DVP 并行口 | 320×240 RGB565 拍照 |
| 存储 | TF Card | SD_MMC | JPEG 照片本地存储 |
| WiFi | ESP32-S3 板载 | WiFi STA | 连接主星 AP |

### 2.3 通信接口汇总

```
10轴IMU  ──I2C(0x23)────── 主星 ESP32-S3    (姿态/环境: 加+陀+磁+气压)
INA219   ──I2C(0x40)────── 主星 ESP32-S3    (电源: 电压+电流+功率)
地面站   ←──LoRa(433MHz)──→ 主星 ESP32-S3    (遥测/命令, SF12 244bps)
地面站   ←──UHF(433MHz)──── 主星 ESP32-S3    (SSTV 音频 FM, SA818S)
伴星×2   ←──WiFi(2.4GHz)──→ 主星 ESP32-S3    (TCP 8000 JSON, TCP 8001 PCM)
```

---

## 3. 主星 (MainStar_Host)

**目录**: `MainStar_Host/`  
**主文件**: `MainStar_Host.ino` (ESP32-S3)  
**依赖**: ArduinoJson

### 3.1 文件结构

| 文件 | 功能 | 状态 |
|------|------|------|
| `MainStar_Host.ino` | 主循环: IMU读取 → 遥测调度 → 命令处理 → WiFi管理 → 音频监控 → LED心跳 | ✅ |
| `config.h` | 引脚定义、阈值、AP配置、调试宏 | ✅ |
| `imu_10dof.h/.cpp` | 10轴IMU驱动: I2C(0x23) 寄存器读写, accel/gyro/mag/baro/euler/quat | ✅ |
| `protocol.h/.cpp` | LoRa 二进制协议: CRC16, 帧编解码, 遥测打包/解包 | ✅ |
| `comm_lora.h/.cpp` | DX-LR03 LoRa 驱动: AT命令, 模式切换, 参数配置 | ✅ |
| `comm_uhf.h/.cpp` | SA818S UHF 驱动: AT命令, PTT控制, SSTV TX | ✅ |
| `comm_wifi.h/.cpp` | WiFi AP + TCP 服务器: 伴星连接管理, 心跳检测, JSON命令路由 | ✅ |
| `audio_out.h/.cpp` | LEDC PWM 音频输出: 40kHz ISR 从环形缓冲播放 PCM | ✅ |
| `servo_ctrl.h/.cpp` | 滑轨舵机 PWM 控制: mm↔角度换算, 斜坡运动 | ✅ |
| `power_mgr.h` | 电源管理状态机: 4级状态 + 滞回 + 去抖 + 过流保护 | ✅ |

> **Phase 6-7 已完成** (2026-07-15): `servo_ctrl` 和 `power_mgr` 已接入 `MainStar_Host.ino` 主循环。

### 3.2 主循环 (loop) 逻辑

```
loop() @ ~50Hz:
  ├─ 1. 读取传感器 (共享 I2C 总线)
  │     ├─ 10轴 IMU (0x23): accel×3 + gyro×3 + mag×3 + baro (姿态/环境)
  │     └─ INA219 (0x40): 电压+电流+功率 (电源监测)
  │     └─ 填充 TelemetryFast 结构体
  ├─ 2. 读取 LoRa 地面站命令 (UART2 + 协议帧解析)
  │     └─ CMD_DEPLOY/CMD_RETRACT → 控制滑轨
  │     └─ CMD_CAPTURE → JSON命令 → WiFi → 伴星拍照
  │     └─ CMD_POWER_MODE → 电源模式切换
  │     └─ CMD_PING → ACK 回复 (RTT测量)
  │     └─ CMD_RESET → 软复位
  ├─ 3. WiFi 管理 (wifi_update: 接受连接, 处理数据, 心跳超时)
  ├─ 4. 音频播放监控 (缓冲区就绪 → UHF TX ON → 播放 → 完成 → UHF TX OFF)
  ├─ 5. 遥测发送 (10s 正常 / 30s 低功耗 / 120s 紧急)
  ├─ 6. LED 心跳 (500ms 正常 / 1000ms 低功耗 / 2000ms 紧急)
  └─ 7. IMU 看门狗 (30s 无数据 → 标记异常)
```

### 3.3 命令处理 (handle_loRa_command)

| 命令 | 编码 | Payload | 动作 |
|------|------|---------|------|
| `CMD_DEPLOY` | 0x01 | 2B: 目标位置 mm | 释放滑轨到指定位置 |
| `CMD_RETRACT` | 0x02 | 2B: 目标位置 mm | 收回滑轨到指定位置 |
| `CMD_CAPTURE` | 0x03 | 1B: flags | 触发伴星拍照, 可选 SSTV 下发 |
| `CMD_POWER_MODE` | 0x04 | 1B: mode | 切换电源模式 (0-3) |
| `CMD_SET_INTERVAL` | 0x05 | 2B: 秒 | 设置遥测间隔 |
| `CMD_PING` | 0x06 | 0B | 往返延迟测量, 回 ACK |
| `CMD_RESET` | 0x7F | 0B | 1秒后软复位 |

### 3.4 拍照命令流程

```
地面站 ──LoRa CMD_CAPTURE──→ 主星
                                │
                    ┌───────────┴───────────┐
                    │ flags & CAP_FLAG_LEFT  │  flags & CAP_FLAG_RIGHT
                    ▼                        ▼
              WiFi → 伴星 L              WiFi → 伴星 R
              {"cmd":"capture",          {"cmd":"capture",
               "res":"QVGA",              "res":"QVGA",
               "sstv":true}               "sstv":true}
                    │                        │
                    ▼                        ▼
              拍照 → SSTV编码           拍照 → SSTV编码
              PCM → TCP 8001            PCM → TCP 8001
                    │                        │
                    └───────────┬────────────┘
                                ▼
                          主星缓冲 PCM
                          缓冲就绪 → UHF TX ON
                          → LEDC PWM → SA818S
                          → 地面站 SSTV 解码
                                │
                                ▼
                          播放完成 → UHF TX OFF
                          → LoRa MSG_IMG_META (图像元数据)
```

---

## 4. 伴星 (SubStar_Cam)

**目录**: `SubStar_Cam/`  
**主文件**: `SubStar_Cam.ino` (XIAO ESP32S3 Sense)  
**编译前设置**: `SUBSTAR_ID` 0x01=左, 0x02=右

### 4.1 文件结构

| 文件 | 功能 |
|------|------|
| `SubStar_Cam.ino` | 主循环: WiFi重连 → TCP重连 → 心跳 → 命令处理 → LED心跳 |
| `config.h` | 身份ID, 摄像头参数, WiFi STA配置, 电池检测 |
| `sstv_encoder.h/.cpp` | Robot36 SSTV 编码器: RGB565→YUV→DDS 音频合成, ~36s |
| `camera_task.h` | OV3660 摄像头驱动: 初始化, 拍照, TF存储 |

### 4.2 主循环 (loop) 逻辑

```
loop():
  ├─ 1. WiFi 断线重连 (5s 间隔)
  ├─ 2. TCP 断线重连 (3s 间隔)
  ├─ 3. 心跳发送 (1Hz)
  │     └─ {"type":"hb","id":1,"rssi":-40,"voltage":4.95}
  ├─ 4. 命令读取 (TCP 8000, 一行一JSON)
  │     ├─ "capture" → 拍照 → TF存储 → (可选)SSTV编码 → TCP 8001发送
  │     ├─ "sleep"   → 断开TCP, 保持WiFi
  │     ├─ "wake"    → 重连TCP
  │     └─ "ping"    → ACK
  └─ 5. LED 心跳 (1Hz)
```

### 4.3 SSTV 编码器

**Robot36 协议** — 320×240 像素, ~36 秒:

```
时间轴 (每行 320px):
  SYNC(1200Hz,9ms) → PORCH(1500Hz,3ms)
  → Y_SCAN(1500-2300Hz,88ms,320px 亮度)
  → C_GAP(1500/2300Hz交替,4.5ms)
  → C_PORCH(1900Hz,1.5ms)
  → C_SCAN(1500-2300Hz,44ms,320px 色度,偶数行Cr/奇数行Cb)
  × 240 行

色彩转换: RGB565 → RGB888 → BT.601 YCbCr
  Y  = ( 77R + 150G +  29B) >> 8
  Cb = ((-43R -  85G + 128B) >> 8) + 128
  Cr = ((128R - 107G -  21B) >> 8) + 128

音频合成: DDS (直接数字合成)
  频率字 FTW = freq × (2³²/40000)
  相位累加器 PCW 高8位 → 256项正弦表 → 8-bit PCM
  40kHz 采样率, 512KB 块输出 → WiFi TCP 8001
```

---

## 5. 传感器系统 (CubeSat_Sensors)

**目录**: `CubeSat_Sensors/`  
**主文件**: `CubeSat_Sensors.ino` (ESP32-CAM)  
**采样率**: 10 Hz  
**输出格式**: 二进制帧封装 CSV → UART0 (115200) → 主星

### 5.1 传感器清单

| 传感器 | 型号 | I2C 地址 | 测量量 | 量程 | 用途 |
|--------|------|----------|--------|------|------|
| IMU | MPU6050 | 0x68 | 3轴加速度 + 3轴陀螺仪 | ±2g / ±250°/s | 姿态确定、振动监测 |
| 气压计 | BMP280 | 0x76 | 气压 + 温度 | 300-1100 hPa | 轨道高度估算 |
| 磁力计 | QMC5883L | 0x0D | 3轴磁场 | ±200 μT (±2 Gauss) | 航向确定 |
| 电流计 | INA219 | 0x40 | 电压 + 电流 + 功率 | 0-16V / ±3.2A | 电源健康监测 |

### 5.2 数据帧格式

```
帧结构: [STX:0xAA][LEN][TYPE:0x01][SEQ:2B][CSV数据][CRC8][ETX:0x55]

CSV 字段 (15列):
seq, accelX(g), accelY(g), accelZ(g),
gyroX(dps), gyroY(dps), gyroZ(dps),
temp_mpu(C), pressure(hPa),
magX(uT), magY(uT), magZ(uT),
busV(V), current(mA), power(mW)
```

### 5.3 坐标系

```
        +Z (天顶)
        |
        +────── +Y (右侧)
       /
      /
    +X (飞行方向)
```

---

## 6. 通信协议 (protocol)

**文件**: `MainStar_Host/protocol.h/.cpp`

### 6.1 LoRa 帧结构

```
┌──────┬──────┬──────┬──────┬───────────┬────────┐
│ SYNC │ LEN  │ TYPE │ SEQ  │ PAYLOAD   │ CRC16  │
│ 0xA5 │ 1B   │ 1B   │ 1B   │ 0-240B    │ 2B     │
└──────┴──────┴──────┴──────┴───────────┴────────┘
  CRC 计算范围: LEN + TYPE + SEQ + PAYLOAD
  CRC16-CCITT (poly 0x1021, init 0xFFFF)
```

### 6.2 下行消息 (卫星 → 地面站)

| 消息类型 | 编码 | Payload | 说明 |
|----------|------|---------|------|
| `MSG_TELEM_FAST` | 0x10 | 24B TelemetryFast | 10s 间隔全量遥测 |
| `MSG_TELEM_SLOW` | 0x11 | 12B TelemetrySlow | 60s 精简遥测 |
| `MSG_STATUS_CHANGE` | 0x20 | 4B StatusChange | 电源状态变化事件 |
| `MSG_ACK` | 0x30 | 2B AckPayload | 命令确认 |
| `MSG_IMG_META` | 0x40 | 8B ImgMeta | SSTV 图像元数据 |

### 6.3 TelemetryFast 结构 (24 字节)

```
Offset  Field             Type      说明
──────────────────────────────────────────
0       flags             uint8_t   状态标志位
1-2     busV_mV           uint16_t  总线电压 (mV)
3-4     current_mA        int16_t   电流 (mA)
5-6     power_mW          int16_t   功率 (mW)
7-8     accelX_g1000      int16_t   X加速度 (g×1000)
9-10    accelY_g1000      int16_t   Y加速度 (g×1000)
11-12   accelZ_g1000      int16_t   Z加速度 (g×1000)
13-14   gyroZ_dps10       int16_t   Z角速度 (dps×10)
15-16   pressure_hPa10    uint16_t  气压 (hPa×10)
17-18   temp_C10          int16_t   温度 (°C×10)
19-20   heading_deg10     uint16_t  磁航向 (°×10)
21      subL_rssi         uint8_t   左伴星 RSSI
22      subR_rssi         uint8_t   右伴星 RSSI
23-24   servo_pos_mm      uint16_t  滑轨位置 (mm)
```

### 6.4 状态标志位

| 标志 | 值 | 含义 |
|------|-----|------|
| `STAT_LOW_BATT` | 0x01 | 电池低压警告 |
| `STAT_CAM_ACTIVE` | 0x02 | 摄像子系统工作中 |
| `STAT_SERVO_MOVING` | 0x04 | 舵机运动中 |
| `STAT_SSTV_TX` | 0x08 | SSTV 传输中 |
| `STAT_WIFI_UP` | 0x10 | WiFi AP 已激活 |
| `STAT_EMERGENCY` | 0x20 | 紧急电源状态 |

---

## 7. SSTV 图像传输链路

### 7.1 完整数据流

```
┌──────────┐    ┌──────────────┐    ┌──────────────┐    ┌──────────────┐
│ OV3660   │───→│ XIAO 伴星    │───→│ ESP32-S3 主星│───→│ SA818S UHF   │
│ RGB565   │    │ SSTV Encoder │    │ Audio Buffer │    │ FM 433MHz    │
│ 320×240  │    │ Robot36      │    │ LEDC PWM 8bit│    │              │
└──────────┘    │ ~36s PCM     │    │ 40kHz ISR    │    └──────┬───────┘
                └──────┬───────┘    └──────┬───────┘           │
                       │ WiFi TCP 8001     │                   │
                       │ (PCM binary)      │ PTT GPIO11 LOW    │
                       └───────────────────┘                   │
                                                               ▼
                                                      ┌──────────────┐
                                                      │ 地面站 SDR   │
                                                      │ SSTV 解码    │
                                                      │ → PNG 图片   │
                                                      └──────────────┘
```

### 7.2 时序参数

| 参数 | 值 |
|------|-----|
| 图像分辨率 | 320×240 (QVGA) |
| SSTV 模式 | Robot36 |
| VIS Code | 8 |
| 音频采样率 | 40 kHz |
| 编码时长 | ~36.4 秒 |
| PCM 数据量 | ~1.46 MB (8-bit) |
| UHF 频率 | 433.000 MHz |
| UHF 带宽 | 25 kHz |
| UHF 调制 | FM 模拟 |

---

## 8. 电源管理状态机

**文件**: `MainStar_Host/power_mgr.h`

### 8.1 四级状态

```
        电压 > 4.50V               电压 4.30-4.50V
    ┌─────────────────┐      ┌─────────────────┐
    │   PWR_NORMAL    │ ───→ │   PWR_WARNING   │
    │   全功能运行     │ ←─── │   限 SSTV/遥测   │
    └─────────────────┘      └────────┬────────┘
                                      │ 电压 4.00-4.30V
                                      ▼
                              ┌─────────────────┐
                              │   PWR_CRITICAL  │
                              │   关 WiFi/摄像头  │
                              └────────┬────────┘
                                       │ 电压 < 4.00V
                                       ▼
                              ┌─────────────────┐
                              │  PWR_EMERGENCY  │
                              │  仅 LoRa 心跳    │
                              └─────────────────┘
```

### 8.2 各状态功能限制

| 功能 | NORMAL | WARNING | CRITICAL | EMERGENCY |
|------|--------|---------|----------|-----------|
| LoRa 遥测 | ✅ 10s | ✅ 30s | ✅ 120s | ✅ 120s |
| SSTV 传输 | ✅ | ✅ | ❌ | ❌ |
| WiFi AP | ✅ | ✅ | ✅ | ❌ |
| 摄像头拍照 | ✅ | ✅ | ❌ | ❌ |
| 舵机控制 | ✅ | ✅ | ✅ | ❌ |

### 8.3 过流保护

- 阈值: `CURRENT_MAX_MA` = 1500 mA
- 触发后立即降至 `PWR_CRITICAL`
- 电流恢复正常后通过滞回上升

### 8.4 去抖机制

- 需要连续 `POWER_DEBOUNCE` (3) 次确认才切换状态
- 上升滞回: +0.05V ~ +0.1V 防止抖动

---

## 9. 双目测距方案 (待实现)

### 9.1 原理

```
              目标物体
                ★
               /|\
              / | \
             /  |  \
            /   |   \
           /    |    \
          /     |     \
    左相机 ◄─── B ───► 右相机
    (伴星L)   基线距离   (伴星R)
```

- 基线距离 B = 滑轨展开距离 (可通过伺服位置 mm 读取)
- 视差 d = 左右图像中目标像素的水平位移 (像素)
- 焦距 f = OV3660 已标定
- 距离 Z = f × B / d

### 9.2 需要实现的功能

1. **同步拍照**: 主星通过 WiFi 同时向两伴星发送 capture 命令 (flag `CAP_FLAG_STEREO`)
2. **视差计算**: 地面站接收左右两张 SSTV 图像后进行立体匹配
3. **标定**: OV3660 相机标定 (内参 + 畸变)
4. **距离解算**: 根据基线 B 和视差 d 计算目标距离

---

## 10. 地面站 (GroundStation)

**目录**: `GroundStation/`  
**语言**: Python 3 + Tkinter  
**可执行文件**: `dist/CubeSat_GroundStation.exe` (PyInstaller 打包)

### 10.1 文件结构

| 文件 | 功能 |
|------|------|
| `groundstation.py` | Tkinter 工控风格 HMI: 遥测仪表盘 + 命令面板 + 串口线程 + CSV 日志 |
| `protocol.py` | Python 版协议库: CRC16, 帧编解码, TelemetryFast dataclass, LoRaInterface 类 |
| `requirements.txt` | pyserial, numpy, Pillow |
| `README.md` | 集成操作手册 (中文) |
| `API.md` | 开发者 API 参考 |
| `API对接手册.md` | 地面站对接指南 |
| `CubeSat_GroundStation.spec` | PyInstaller 打包配置 |
| `dist/CubeSat_GroundStation.exe` | Windows 可执行文件 |

### 10.2 地面站功能

**遥测仪表盘** (200ms 刷新):
- 主星电压/电流/功率实时显示 + 状态指示灯
- 左右伴星在线状态 + 电压 + WiFi RSSI
- 姿态数据: 三轴加速度, Z轴角速度
- 环境数据: 气压, 温度, 磁航向
- 舵机位置, 电源状态

**命令面板**:
- COM 端口选择 + 连接/断开
- 释放/回收滑轨 (mm 输入)
- 拍照触发 (左/右/SSTV勾选)
- PING / RESET
- CSV 日志开关

**串口线程**: 后台 daemon 线程以 ~100Hz 轮询串口, 通过 LoRaInterface 解析帧 → 线程安全的 TelemetryStore → GUI 读取

**CSV 日志**: 16 列遥测数据 + ISO 时间戳

### 10.3 工业暗色主题

```
背景 #1a1a2e | 面板 #16213e | 文字 #e0e0e0
正常 #00c853 | 警告 #ffab00 | 告警 #ff1744
强调 #00e676 | 日志 #0d1117
```

### 10.4 LoRa 上行 (地面站 → 卫星, 433MHz)

使用 `DX-LR03-433T30D` 配对模块, 相同配置:
- 频率: 433 MHz
- 扩频因子: SF12
- 带宽: 125 kHz
- 编码率: 4/6
- 数据率: 244 bps
- 协议帧格式见 [§6](#6-通信协议-protocol)

### 10.2 UHF 下行 (卫星 → 地面站, 433MHz FM)

- SA818S 模块, 433.000 MHz, 25kHz 带宽
- SSTV 音频通过 FM 模拟调制下传
- 地面站使用 SDR (如 RTL-SDR) 接收 + QSSTV/Robot36 软件解码

### 10.3 地面站软件

地面站需实现:
- LoRa 串口通信 (通过另一个 DX-LR03 USB 适配器)
- 协议帧编解码 (与 `protocol.cpp` 对称)
- SSTV 音频解码 (Robot36 → PNG)
- 双目图像拼接 + 测距
- 遥测仪表盘 (电压/电流/姿态/温度/气压实时显示)

---

## 11. 引脚分配汇总

### 11.1 主星 ESP32-S3

| GPIO | 功能 | 方向 | 连接设备 |
|------|------|------|----------|
| 43 | UART0 TX | OUT | ESP32-CAM RX |
| 44 | UART0 RX | IN | ESP32-CAM TX |
| 4 | UART1 RX (UHF) | IN | SA818S TXD |
| 5 | UART1 TX (UHF) | OUT | SA818S RXD |
| 6 | UART2 RX (LoRa) | IN | DX-LR03 TXD |
| 7 | UART2 TX (LoRa) | OUT | DX-LR03 RXD |
| 8 | LEDC PWM (Audio) | OUT | SA818S MIC_IN (经RC滤波) |
| 11 | PTT Control | OUT | SA818S PTT (LOW=TX) |
| 12 | AUX Status | IN | DX-LR03 AUX |
| 13 | LEDC PWM (Servo) | OUT | 滑轨舵机信号线 |
| 14 | LoRa M0 | OUT | DX-LR03 M0 |
| 15 | LoRa M1 | OUT | DX-LR03 M1 |
| 48 | LED | OUT | 板载 LED |

### 11.2 传感器板 ESP32-CAM

| GPIO | 功能 | 连接 |
|------|------|------|
| 14 | I2C SDA | MPU6050 + BMP280 + QMC5883L + INA219 |
| 15 | I2C SCL | 同上 |

---

## 12. 已实现 vs 待实现

### ✅ 已实现 (完整可用)

| 模块 | 文件 | 完成度 | 说明 |
|------|------|--------|------|
| 传感器采集 (4×I2C, 10Hz CSV) | `CubeSat_Sensors.ino` | 100% | MPU6050+BMP280+QMC5883L+INA219 |
| LoRa 驱动 (DX-LR03 AT命令) | `comm_lora.cpp` | 100% | 433MHz, SF12, 244bps, 透明传输 |
| UHF 驱动 (SA818S AT命令 + PTT) | `comm_uhf.cpp` | 100% | 433MHz, 25kHz BW, 滤波器关闭 (SSTV) |
| WiFi AP + TCP 双通道 | `comm_wifi.cpp` | 100% | TCP 8000(JSON命令) + 8001(PCM音频) |
| 二进制协议 (CRC16 + 帧编解码) | `protocol.cpp` | 100% | SYNC 0xA5, CRC16-CCITT |
| 音频输出 (LEDC PWM 40kHz ISR) | `audio_out.cpp` | 100% | 1.5MB PSRAM 环形缓冲, 欠载保护 |
| 舵机控制 (PWM, mm↔角度) | `servo_ctrl.cpp` | 100% | 50Hz, 500-2500μs, 斜坡运动, 使能/禁用 |
| 电源管理状态机 | `power_mgr.h` | 100% | 4级 + 滞回 + 去抖 + 过流 + 功能门控 |
| 伴星拍照 + TF存储 | `SubStar_Cam.ino` | 100% | OV3660 RGB565, TF JPEG 备份 |
| SSTV Robot36 编码器 | `sstv_encoder.cpp` | 100% | BT.601 YUV, DDS合成, ~36s 阻塞编码 |
| 主星命令路由 + 遥测调度 | `MainStar_Host.ino` | 100% | 自适应遥测间隔, 30s 传感器看门狗 |
| 传感器帧解析 | `MainStar_Host.ino` parse_sensor_byte() | 100% | 二进制帧 → CSV → TelemetryFast |
| Python 协议库 | `GroundStation/protocol.py` | 100% | CRC16, 帧编解码, LoRaInterface, 自测 |
| 地面站 HMI | `GroundStation/groundstation.py` | 100% | Tkinter 工控暗色主题, 线程安全, CSV日志 |
| 通信协议规范 | `shared/protocol_spec.md` | 100% | v1.0 权威文档 |
| 舵机接入主循环 | `MainStar_Host.ino` | 100% | `servo_init()` + `servo_move_to()` 接入 CMD_DEPLOY/CMD_RETRACT |
| 电源管理接入 | `MainStar_Host.ino` | 100% | `power_update()` 在传感器回调中调用, 遥测标记 + LED 心跳 + 遥测间隔自适应 |
| PSRAM 缓冲区迁移 | `sstv_encoder.cpp` | 100% | 512KB PCM chunk 从静态 DRAM 迁移到 `heap_caps_malloc(SPIRAM)` |

### 🔲 待实现

| 功能 | 位置 | 说明 |
|------|------|------|
| **双目同步拍照** | `MainStar_Host.ino` + `SubStar_Cam.ino` | `CAP_FLAG_STEREO` (0x04) 标志已定义但未实现同步触发逻辑 |
| **双目测距算法** | 地面站 | 立体匹配 (SGBM/BM) + 三角测距 Z=f×B/d |
| **OV3660 相机标定** | 标定流程 | 棋盘格 → 内参矩阵 + 畸变系数 |
| **SSTV 异步编码** | `sstv_encoder.cpp` | `sstv_process()` 当前是阻塞 36s 的, 需改 FreeRTOS 任务 |
| **TELEM_SLOW 发送** | `MainStar_Host.ino` | 结构体已定义但从未发送 |
| **STATUS_CHANGE 事件** | `MainStar_Host.ino` | 结构体已定义但从未生成 |
| **CMD_SET_INTERVAL 处理** | `MainStar_Host.ino` | 命令编码已定义但未在 dispatcher 中处理 |
| **伴星电压中转** | `comm_wifi.cpp` → LoRa | 伴星心跳 JSON 含电压, 但未中转进入 LoRa 遥测 |
| **SA818S PD 引脚** | `comm_uhf.cpp:113` | `uhf_sleep()` 是桩函数, PD 引脚未接 |
| **ESP32-CAM SSTV 直传** | `Doc/SSTV-Solution/esp32-cam-sstv-todo.ino` | 3 处 TODO: RGB→YUV, PCW查表, SSTV时序排序 |
| **SSTV 自动解码** | `GroundStation/groundstation.py` | 未内置 SSTV 解码器, 需外部工具 (QSSTV/MMSSTV) |
| **图像拼接** | 地面站 | 左右图像配准 + 拼接 |
| **servo_move_to 非阻塞化** | `servo_ctrl.cpp` | 当前为阻塞 delay(50ms/step), 全行程 ~1.5s 阻塞主循环 |

---

> 📐 **坐标系**: +X=飞行方向, +Y=右侧, +Z=天顶 (体坐标系)  
> 📡 **所有卫星操作通过 LoRa 进行数据交互**  
> 🔧 **编码规范**: 中文注释, `DEBUG_PRINTF` 宏, `static` 文件作用域隔离

---

*最后更新: 2026-07-15*  
*编译状态: ✅ MainStar_Host 编译通过 (Phase 6-7 已完成) | ✅ SubStar_Cam 编译通过 (LED_BUILTIN + PSRAM 修复)*
