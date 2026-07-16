# 🛰️ 1U CubeSat 绳系卫星系统

> **版本**: v0.1.0 | **编译状态**: ✅ MainStar_Host / ✅ SubStar_Cam / ✅ 全部测试草图
>
> 一主星 + 两伴星绳系双目立体视觉卫星系统 — 传感器采集、SSTV 图像传输、LoRa 遥测遥控完整链路

---

## 项目概述

本项目是一个 **1U CubeSat 绳系卫星系统**，由一颗主星（MainStar）和两颗伴星（SubStar）组成，伴星通过舵机驱动的滑轨释放/回收。系统以 10 Hz 采集 10 轴 IMU 传感器数据，通过 OV3660 摄像头拍摄 320×240 图像并编码为 SSTV Robot36 音频，经 UHF 433 MHz FM 下传至地面站。LoRa 433 MHz 链路负责双向遥测与命令，WiFi 提供星间通信。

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
    ║  │  ┌──────────┐  ┌──────────┐  ┌─────────────┐  │  ║
    ║  │  │ 10轴IMU  │  │ Servo    │  │ DX-LR03     │  │  ║
    ║  │  │ INA219   │  │ (PWM 舵机)│  │ LoRa Module │  │  ║
    ║  │  └──────────┘  └────┬─────┘  └─────────────┘  │  ║
    ║  │  ┌──────────┐       │ 滑轨                      │  ║
    ║  │  │ SA818S   │  ┌────┴──────────────────────┐   │  ║
    ║  │  │ UHF 模块 │  │ WiFi AP (TCP 8000/8001)   │   │  ║
    ║  │  └──────────┘  └────────┬─────────────────┘   │  ║
    ║  └────────────────────────┼──────────────────────┘  ║
    ║                           │ WiFi STA               ║
    ║     ╔═════════════════════╪═══════════════════════╗ ║
    ║     ║  伴星 L (左)        │    伴星 R (右)       ║ ║
    ║     ║  XIAO ESP32S3      │  XIAO ESP32S3        ║ ║
    ║     ║  OV3660 Camera     │  OV3660 Camera       ║ ║
    ║     ║  TF Card Storage   │  TF Card Storage     ║ ║
    ║     ║  SSTV Encoder      │  SSTV Encoder        ║ ║
    ║     ╚════════════════════╪═══════════════════════╝ ║
    ║                          │  ← 绳系/滑轨 →          ║
    ╚═════════════════════════════════════════════════════╝
```

---

## 目录结构

```
01CubeSat/
├── README.md                             ← 本文档
├── SATELLITE_SYSTEM_DESIGN.md            ← 系统功能设计总览（权威）
├── WIRING.md                             ← 完整接线表 + 电源预算
├── CLAUDE.md                             ← AI 辅助开发指南
│
├── MainStar_Host/                        ← 主星固件 (ESP32-S3)
│   ├── MainStar_Host.ino                 │  主程序入口
│   ├── config.h                          │  引脚/阈值/AP 配置
│   ├── protocol.h/.cpp                   │  LoRa 二进制协议编解码 (CRC16)
│   ├── comm_lora.h/.cpp                  │  DX-LR03 LoRa 驱动
│   ├── comm_uhf.h/.cpp                   │  SA818S UHF 驱动
│   ├── comm_wifi.h/.cpp                  │  WiFi AP + TCP 双通道
│   ├── audio_out.h/.cpp                  │  LEDC PWM 音频输出 (40kHz ISR)
│   ├── servo_ctrl.h/.cpp                 │  滑轨舵机 PWM 控制
│   ├── imu_10dof.h/.cpp                  │  10轴 IMU I2C 直读
│   └── power_mgr.h                       │  4级电源管理状态机
│
├── SubStar_Cam/                          ← 伴星固件 (XIAO ESP32S3 Sense)
│   ├── SubStar_Cam.ino                   │  主程序入口
│   ├── config.h                          │  身份 ID + 摄像头 + WiFi STA 配置
│   └── sstv_encoder.h/.cpp               │  Robot36 SSTV 编码器
│
├── CubeSat_Sensors/                      ← 传感器采集板 (ESP32-CAM, 已废弃)
│   └── CubeSat_Sensors.ino               │  MPU6050+BMP280+QMC5883L+INA219 @ 10Hz
│
├── GroundStation/                        ← PC 地面站 (Python/Tkinter)
│   ├── groundstation.py                  │  工控暗色主题 HMI
│   ├── protocol.py                       │  Python 协议镜像 + 自测
│   ├── sstv_decoder.py                   │  SSTV Robot36 解码器
│   ├── audio_capture.py                  │  音频采集工具
│   ├── stereo_matcher.py                 │  双目立体匹配
│   ├── stereo_ranging.py                 │  双目测距
│   ├── stereo_calib.py                   │  相机标定工具
│   ├── cubesat_view_3d.py                │  3D 姿态可视化
│   ├── requirements.txt                  │  pyserial, numpy, Pillow
│   ├── ALGORITHMS.md                     │  算法设计文档
│   ├── STEREO_RANGING_DESIGN.md          │  双目测距设计
│   ├── STEREO_VISION_API.md              │  立体视觉 API
│   └── dist/CubeSat_GroundStation.exe    │  Windows 可执行文件
│
├── shared/
│   └── protocol_spec.md                  ← 通信协议规范 v1.0（权威）
│
├── ESP32CAM_SSTV_SA818_Test/             ← 验证: ESP32-CAM → SSTV → SA818S
├── XIAO_SSTV_SA818_Test/                 ← 验证: XIAO S3 → SSTV → SA818S
├── Companion_SSTV_WiFi_Test/             ← 验证: 伴星 → SSTV → WiFi PCM
├── MainStar_SSTV_WiFi_Test/              ← 验证: 主星 AP ← WiFi PCM → SA818S
├── ESP32CAM_Fast/                        ← 实验: 低延时 WiFi 摄像头推流
│
├── Doc/                                  ← 参考资料
│   ├── SSTV-Solution/                    │  SSTV 教学资料 + TODO 练习
│   ├── IMU/                              │  YbImu 10轴 IMU 资料
│   ├── LoRa/                             │  DX-LR03 厂家资料
│   └── SA818S.pdf                        │  SA818S 数据手册
│
└── 模型/                                 ← CAD 机械结构 (SLDPRT/SLDASM/STEP/DWG)
```

---

## 硬件架构

### 四块 MCU

| 角色 | 开发板 | 主控芯片 | 关键外设 |
|------|--------|----------|----------|
| **主星上位机** | ESP32-S3-DevKitC | ESP32-S3 | LoRa、UHF、WiFi AP、舵机、LEDC 音频 |
| **传感器板** | AI-Thinker ESP32-CAM | ESP32 | MPU6050、BMP280、QMC5883L、INA219 |
| **左伴星** | XIAO ESP32S3 Sense | ESP32-S3 | OV3660 摄像头、TF 卡 |
| **右伴星** | XIAO ESP32S3 Sense | ESP32-S3 | OV3660 摄像头、TF 卡 |

### 传感器清单

| 传感器 | 型号 | I2C 地址 | 测量量 | 用途 |
|--------|------|----------|--------|------|
| IMU | MPU6050 | 0x68 | 3轴加速度 + 3轴陀螺仪 | 姿态确定、振动监测 |
| 气压计 | BMP280 | 0x76 | 气压 + 温度 | 轨道高度估算 |
| 磁力计 | QMC5883L | 0x0D | 3轴磁场 | 航向确定 |
| 电流计 | INA219 | 0x40 | 电压 + 电流 + 功率 | 电源健康监测 |

### 电源预算

| 负载 | 典型电流 | 峰值电流 |
|------|---------|---------|
| ESP32-S3 主星 (WiFi AP) | 150 mA | 400 mA |
| ESP32-CAM 传感器板 | 80 mA | 200 mA |
| XIAO ESP32S3 ×2 | 100 mA ×2 | 350 mA ×2 |
| DX-LR03 LoRa (TX) | 30 mA | 300 mA |
| SA818S UHF (TX 1W) | 50 mA | 500 mA |
| 滑轨舵机 | 10 mA | 1500 mA |
| 4×I2C 传感器 | 8 mA | 8 mA |
| **合计** | **~530 mA** | **~3.5 A** |

---

## 通信协议

系统共有 **四条通信链路**：

### 1. LoRa 433 MHz（主星 ↔ 地面站）

| 参数 | 值 |
|------|-----|
| 模块 | DX-LR03-433T30D |
| 频率 | 433.000 MHz |
| 扩频因子 | SF12 |
| 带宽 | 125 kHz |
| 编码率 | 4/6 |
| 空中速率 | ~244 bps |
| CRC | CRC16-CCITT (poly 0x1021) |

二进制帧格式：`[SYNC 0xA5][LEN][TYPE][SEQ][PAYLOAD][CRC16]`

- **下行**：TelemetryFast (24B, 10s 间隔)、TelemetrySlow (12B)、StatusChange、ACK、ImgMeta
- **上行**：CMD_DEPLOY、CMD_RETRACT、CMD_CAPTURE、CMD_POWER_MODE、CMD_PING、CMD_RESET

### 2. WiFi 2.4 GHz（主星 AP ↔ 伴星 STA）

- SSID: `CubeSat-Main`，WPA2 加密
- **TCP 8000**：JSON 命令 + 心跳（换行分隔）
- **TCP 8001**：二进制 PCM 音频（0xAA55 同步 + CRC32）

### 3. UART 115200（传感器板 → 主星）

二进制帧封装 CSV 数据：`[STX 0xAA][LEN][TYPE 0x01][SEQ 2B LE][15字段CSV][CRC8][ETX 0x55]`

包含加速度×3、陀螺仪×3、温度、气压、磁力×3、电压、电流、功率。

### 4. UHF 433 MHz FM（主星 SA818S → 地面站 SDR）

SSTV Robot36 音频模拟 FM 调制下传：

| 参数 | 值 |
|------|-----|
| 模式 | Robot36, VIS Code 8 |
| 分辨率 | 320×240 (QVGA) |
| 音频采样率 | 40 kHz |
| 编码时长 | ~36 秒 |
| 带宽 | 25 kHz |
| 发射功率 | 1W |

> 📖 完整协议规范见 [shared/protocol_spec.md](shared/protocol_spec.md)

---

## 快速开始

### 固件编译（Arduino IDE）

本项目使用 **Arduino IDE** 编译，每个目录为独立的 Arduino 草图。

| 草图 | 目标板 | 关键依赖 |
|------|--------|----------|
| `MainStar_Host/` | ESP32S3 Dev Module | ArduinoJson |
| `SubStar_Cam/` | XIAO_ESP32S3 | esp_camera |
| `CubeSat_Sensors/` | AI Thinker ESP32-CAM | Adafruit BMP280, Adafruit INA219 |
| `*_Test/` | 见各自 README | esp_camera |

**编译前注意**：
- `SubStar_Cam/` 需要设置 `SUBSTAR_ID`（0x01 = 左伴星，0x02 = 右伴星）
- 安装 ESP32 开发板包（Arduino IDE → Boards Manager → ESP32）
- 安装所需库（Arduino IDE → Library Manager）

### 地面站运行

```bash
cd GroundStation
pip install -r requirements.txt   # pyserial, numpy, Pillow
python protocol.py                # 协议自测 (CRC16 + 编解码)
python groundstation.py           # 启动 Tkinter HMI
```

或直接运行预编译的 Windows 可执行文件：`GroundStation/dist/CubeSat_GroundStation.exe`

### 验证测试

| 测试草图 | 验证内容 | 触发方式 |
|----------|----------|----------|
| `ESP32CAM_SSTV_SA818_Test/` | ESP32-CAM: 拍照 → SSTV → SA818S TX | 串口发送 `t` |
| `XIAO_SSTV_SA818_Test/` | XIAO S3: OV3660 → SSTV → SA818S TX | 串口发送 `t` |
| `Companion_SSTV_WiFi_Test/` | 伴星: 拍照 → SSTV → WiFi TCP PCM | 自动 |
| `MainStar_SSTV_WiFi_Test/` | 主星: AP ← WiFi PCM → SA818S TX | 自动 |
| `GroundStation/protocol.py` | CRC16 + 协议帧编解码 | `python protocol.py` |

---

## 核心功能

| 功能 | 状态 | 说明 |
|------|------|------|
| 10轴 IMU 传感器采集 | ✅ | 加速度+陀螺+磁力+气压, 10 Hz |
| LoRa 遥测下行 | ✅ | 24B 压缩二进制帧, 10s 间隔 |
| LoRa 命令上行 | ✅ | 7 种命令: 滑轨/拍照/电源/PING/RESET |
| SSTV 图像传输 | ✅ | RGB565 → Robot36 → UHF FM, ~36s/张 |
| WiFi 星间通信 | ✅ | AP + STA, TCP 8000 (JSON) + 8001 (PCM) |
| 滑轨舵机控制 | ✅ | 50 Hz PWM, 0-300mm 行程, 斜坡运动 |
| 四级电源管理 | ✅ | 滞回 + 去抖 + 过流保护 + 功能门控 |
| TF 卡本地存储 | ✅ | SD_MMC, JPEG 备份 |
| 地面站 HMI | ✅ | Tkinter 工控暗色主题, 实时仪表盘 |
| 双目立体视觉 | 🔲 | 同步拍照 + 视差测距 (待实现) |
| SSTV 异步编码 | 🔲 | 当前阻塞 36s，需改 FreeRTOS 任务 |

---

## 电源管理

四级电源状态机，配备滞回与 3 次去抖确认：

| 状态 | 电压阈值 | LoRa 遥测 | SSTV | WiFi | 摄像头 | 舵机 |
|------|---------|----------|------|------|--------|------|
| NORMAL | >4.50V | 10s | ✅ | ✅ | ✅ | ✅ |
| WARNING | 4.30–4.50V | 30s | ✅ | ✅ | ✅ | ✅ |
| CRITICAL | 4.00–4.30V | 120s | ❌ | ✅ | ❌ | ✅ |
| EMERGENCY | <4.00V | 120s | ❌ | ❌ | ❌ | ❌ |

过流保护阈值：1500 mA，触发后立即降至 CRITICAL。

---

## 坐标系

```
        +Z (天顶)
        |
        +────── +Y (右侧)
       /
      /
    +X (飞行方向)
```

体坐标系，右手定则。加速度计量程 ±2g，陀螺仪量程 ±250°/s，磁力计量程 ±200 μT。

---

## 编码规范

- **注释**：中文
- **标识符/函数名/协议字段**：英文
- **调试输出**：`DEBUG_PRINTF` 宏（定义在各 `config.h` 中）
- **模块隔离**：使用 `static` 文件作用域变量
- **ESP32 特性**：LEDC PWM、硬件定时器、PSRAM (`heap_caps_malloc(MALLOC_CAP_SPIRAM)`)

---

## 已知限制

- `sstv_process()` 阻塞约 36 秒（全帧 Robot36 编码），计划迁移至 FreeRTOS 任务
- `servo_move_to()` 使用 `delay(50)` 每步，全行程约 1.5s 阻塞主循环
- SA818S `uhf_sleep()` 为桩函数（PD 引脚未连接）
- SSTV 自动解码未内置于地面站，需外部工具（QSSTV/MMSSTV）

---

## 文档索引

| 文档 | 内容 |
|------|------|
| [SATELLITE_SYSTEM_DESIGN.md](SATELLITE_SYSTEM_DESIGN.md) | 系统架构、主循环逻辑、电源 FSM、已实现/待实现清单 |
| [WIRING.md](WIRING.md) | 完整接线表、电源预算、RC 滤波设计 |
| [shared/protocol_spec.md](shared/protocol_spec.md) | 通信协议规范 v1.0（权威） |
| [CLAUDE.md](CLAUDE.md) | AI 辅助开发指南 |
| [GroundStation/README.md](GroundStation/README.md) | 地面站集成对接手册 |
| [GroundStation/ALGORITHMS.md](GroundStation/ALGORITHMS.md) | 算法设计文档 |
| [GroundStation/STEREO_RANGING_DESIGN.md](GroundStation/STEREO_RANGING_DESIGN.md) | 双目测距设计方案 |

---

## 许可

本项目为教育和研究用途。硬件设计参考 [CubeSat 标准](https://www.cubesat.org/)。

---

*最后更新: 2026-07-16 | 编译状态: ✅ 全部通过*
