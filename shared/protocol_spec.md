# 绳系卫星通信协议规范 v1.0

> **适用范围**: 主星 ESP32S3 ↔ 地面站 (LoRa)、主星 ↔ 伴星 (WiFi)、主星内部 (UART)
> 最后更新: 2026-07-15

---

## 1. 系统通信拓扑

```
                    ┌──────────────────────────┐
                    │     地面站 (PC)           │
                    │  LoRa: DX-LR03-433T30D   │
                    │  SSTV: RTL-SDR/SA818S RX │
                    └──────┬──────────┬────────┘
                           │ LoRa     │ UHF 433MHz FM
              ┌────────────┘          └──────────────┐
              v                                      v
    ┌─────────────────────────────────────────────────────┐
    │              主星 (ESP32S3 + ESP32-CAM)              │
    │                                                     │
    │  ESP32-CAM ──UART115200──→ ESP32S3 ──SA818S──→ UHF │
    │  (传感器)                  (主机)    (UHF 模块)      │
    │                               │                     │
    │                          WiFi AP                    │
    └───────────────────────────────┼─────────────────────┘
                  ┌─────────────────┼─────────────────┐
                  v                                   v
    ┌─────────────────────┐           ┌─────────────────────┐
    │ 伴星 L (XIAO S3)     │           │ 伴星 R (XIAO S3)     │
    │ 拍照 + SSTV + TF卡   │           │ 拍照 + SSTV + TF卡   │
    └─────────────────────┘           └─────────────────────┘
```

---

## 2. LoRa 协议 (主星 ↔ 地面站)

### 2.1 物理层

| 参数 | 值 |
|------|-----|
| 模块 | DX-LR03-433T30D (ASR6601) |
| 频率 | 433.000 MHz |
| 带宽 | 125 kHz |
| 扩频因子 | SF12 |
| 编码率 | 4/6 |
| 数据率 | 244 bps |
| CRC | 开启 |
| 前导码 | 8 字节 |
| 模式 | MODE0 透传广播 |

### 2.2 帧格式

```
字节 0      字节 1      字节 2      字节 3      字节 4..N         字节 N+1..N+2
┌─────────┬─────────┬─────────┬─────────┬──────────────┬──────────────────┐
│ SYNC    │ LEN     │ TYPE    │ SEQ     │ PAYLOAD      │ CRC16            │
│ 0xA5    │ (1B)    │ (1B)    │ (1B)    │ (LEN bytes)  │ (CCITT poly1021) │
└─────────┴─────────┴─────────┴─────────┴──────────────┴──────────────────┘
```

- **SYNC**: 固定 `0xA5`
- **LEN**: 负载长度 (0-240)
- **TYPE**: 消息类型 (见下表)
- **SEQ**: 滚动序号 (0-255, wrap)
- **CRC16**: CCITT-16 (poly=0x1021, init=0xFFFF)，覆盖 LEN+TYPE+SEQ+PAYLOAD

---

### 2.3 下行消息 (卫星 → 地面站)

#### TELEM_FAST (TYPE=0x10, 24字节, 默认10s间隔)

| 偏移 | 字节 | 字段 | 缩放 | 说明 |
|------|------|------|------|------|
| 0 | 1 | flags | — | 状态位: bit0=低电压, bit1=摄像激活, bit2=舵机运动, bit3=SSTV发射中, bit4=WiFi在线, bit5=紧急模式 |
| 1 | 2 | busV_mV | uint16 | 总线电压 (mV) |
| 3 | 2 | current_mA | int16 | 电流 (mA) |
| 5 | 2 | power_mW | int16 | 功率 (mW) |
| 7 | 2 | accelX_g1000 | int16 | X轴加速度 (g×1000) |
| 9 | 2 | accelY_g1000 | int16 | Y轴加速度 |
| 11 | 2 | accelZ_g1000 | int16 | Z轴加速度 |
| 13 | 2 | gyroZ_dps10 | int16 | Z轴角速度 (°/s ×10) |
| 15 | 2 | pressure_hPa10 | uint16 | 气压 (hPa×10) |
| 17 | 2 | temp_C10 | int16 | 温度 (°C×10) |
| 19 | 2 | heading_deg10 | uint16 | 磁航向 (°×10) |
| 21 | 1 | subL_rssi | uint8 | 左伴星 WiFi RSSI (绝对值) |
| 22 | 1 | subR_rssi | uint8 | 右伴星 WiFi RSSI |
| 23 | 2 | servo_pos_mm | uint16 | 舵机当前位置 (mm) |

**地面站解析伪代码**:
```python
bus_voltage = busV_mV / 1000.0      # V
accel_x = accelX_g1000 / 1000.0     # g
gyro_z = gyroZ_dps10 / 10.0         # °/s
pressure = pressure_hPa10 / 10.0    # hPa
temperature = temp_C10 / 10.0       # °C
heading = heading_deg10 / 10.0      # °
```

#### TELEM_SLOW (TYPE=0x11, 12字节, 60s间隔)

| 偏移 | 字节 | 字段 | 说明 |
|------|------|------|------|
| 0 | 1 | flags | 同上 |
| 1 | 2 | busV_mV | 总线电压 |
| 3 | 2 | current_mA | 电流 |
| 5 | 2 | power_mW | 功率 |
| 7 | 2 | pressure_hPa10 | 气压 |
| 9 | 2 | temp_C10 | 温度 |
| 11 | 1 | sub_status | bit0=左在线, bit1=右在线 |
| 12 | 1 | reserved | 保留 |

#### STATUS_CHANGE (TYPE=0x20, 4字节)

| 偏移 | 字节 | 字段 | 说明 |
|------|------|------|------|
| 0 | 1 | old_state | 旧电源状态 (0=NORMAL,1=LOW,2=CRITICAL,3=EMERGENCY) |
| 1 | 1 | new_state | 新电源状态 |
| 2 | 2 | reason | 变化原因码 |

#### ACK (TYPE=0x30, 2字节)

| 偏移 | 字节 | 字段 | 说明 |
|------|------|------|------|
| 0 | 1 | ack_type | 被确认的命令类型 |
| 1 | 1 | result | 0=OK, 1=无效, 2=忙, 3=失败 |

---

### 2.4 上行命令 (地面站 → 卫星)

| TYPE | 名称 | 负载 | 说明 |
|------|------|------|------|
| 0x01 | CMD_DEPLOY | 2B: pos_mm (uint16 BE) | 释放伴星到指定位置 |
| 0x02 | CMD_RETRACT | 2B: pos_mm (0xFFFF=全收) | 回收伴星 |
| 0x03 | CMD_CAPTURE | 1B: flags | 拍照 (见下表) |
| 0x04 | CMD_POWER | 1B: mode | 0=NORMAL, 1=LOW, 2=CRITICAL |
| 0x06 | CMD_PING | 0B | 心跳检测 (返回ACK) |
| 0x7F | CMD_RESET | 0B | 软复位主星主机 |

**CMD_CAPTURE flags**:
```
bit[0]: cap_left   左伴星拍照
bit[1]: cap_right  右伴星拍照
bit[3]: sstv_tx    拍完立即SSTV下传
bit[4]: high_res   QVGA (否则QQVGA)
```

**CMD_DEPLOY/RETRACT 示例** (Python):
```python
pos_mm = 150  # 释放到150mm
payload = struct.pack('>H', pos_mm)
# 完整帧: 0xA5 0x02 0x01 seq 0x00 0x96 crc_hi crc_lo
```

---

## 3. WiFi 协议 (主星 AP ↔ 伴星 STA)

### 3.1 网络参数

| 参数 | 值 |
|------|-----|
| SSID | `CubeSat-Main` |
| 密码 | `cubesat2024` |
| 加密 | WPA2-PSK |
| IP | 主星: `192.168.4.1`, 伴星: DHCP |
| TCP CMD | 端口 `8000` (JSON, 换行分隔) |
| TCP AUD | 端口 `8001` (二进制 PCM, 帧格式) |

### 3.2 伴星 → 主星 (TCP 8000 JSON)

#### 注册消息
```json
{"type":"hello","id":1,"camera":"OV3660","rssi":-42}
```

#### 心跳消息 (1Hz)
```json
{"type":"hb","id":1,"rssi":-40,"voltage":4.95}
```
- `voltage`: 伴星电池电压 (V), 通过 XIAO A0 引脚读取

#### 命令确认
```json
{"type":"ack","id":1,"cmd":"capture","status":"ok"}
```

#### SSTV 完成通知
```json
{"type":"sstv_done","id":1,"duration_ms":36420}
```

### 3.3 主星 → 伴星 (TCP 8000 JSON)

#### 拍照命令
```json
{"cmd":"capture","res":"QVGA","qual":8,"sstv":true}
```

| 字段 | 类型 | 说明 |
|------|------|------|
| cmd | string | "capture" |
| res | string | "QQVGA" (160×120) 或 "QVGA" (320×240) |
| qual | int | JPEG 质量 4-12 |
| sstv | bool | 是否拍照后立即 SSTV 编码发送 |

#### 休眠/唤醒
```json
{"cmd":"sleep"}
{"cmd":"wake"}
```

#### 心跳请求
```json
{"cmd":"ping"}
```

### 3.4 伴星 → 主星 (TCP 8001 二进制 PCM)

SSTV 编码后的 PCM 音频数据:

```
[SYNC 0xAA55] [LEN 4B LE] [SEQ 2B LE] [SR 2B] [PCM LEN bytes] [CRC32 4B LE]
```

- **SYNC**: `0xAA 0x55` (2 bytes)
- **LEN**: PCM 数据长度, uint32 little-endian
- **SEQ**: 帧序号, uint16 LE
- **SR**: 采样率 (Hz, 固定 40000), uint16 LE
- **PCM**: 8-bit unsigned PCM 音频样本
- **CRC32**: PCM 数据的 CRC32 (标准 poly)

---

## 4. 内部 UART 协议 (ESP32-CAM → ESP32S3)

```
[STX 0xAA] [LEN 1B] [TYPE 0x01] [SEQ 2B LE] [CSV LEN bytes] [CRC8 1B] [ETX 0x55]
```

- **CSV 格式**: `seq,ax,ay,az,gx,gy,gz,temp,pressure,mx,my,mz,busV,current,power`
- **CRC8**: Dallas 1-Wire (poly=0x31)
- **频率**: 115200 baud, 10Hz

---

## 5. SA818S UHF AT 命令

| 命令 | 功能 | 示例 |
|------|------|------|
| AT+DMOSETGROUP | 设置频率/带宽/亚音 | `AT+DMOSETGROUP=0,433.0000,433.0000,0,4,0` |
| AT+SETFILTER | 音频滤波器 | `AT+SETFILTER=1,1,1` (SSTV时全关) |
| AT+DMOCONNECT | 启动收发 | `AT+DMOCONNECT` |
| AT+DMOSETVOLUME | 音量 1-8 | `AT+DMOSETVOLUME=8` |

**SSTV 发射时序**:
1. `AT+SETFILTER=1,1,1` (关闭预加重)
2. PTT = LOW (TX模式, GPIO11 输出低)
3. 等待 100ms (SA818S 起振)
4. 播放 PCM 音频 36秒 (LEDC PWM 200kHz/8bit → MIC_IN)
5. PTT = INPUT_PULLUP (RX模式)

---

## 6. 地面站对接要点

### 6.1 LoRa 串口参数
- 波特率: 9600
- 数据位: 8
- 停止位: 1
- 校验: 无
- 模块: DX-LR03 通过 USB-UART (CH340/CP2102) 连接 PC

### 6.2 遥测解析流程
1. 从串口读取字节流
2. 搜索 SYNC 字节 `0xA5`
3. 读取 LEN (帧[1]), 计算总长 = LEN + 6
4. 等待足够字节到达
5. 验证 CRC16 (覆盖帧[1..LEN+3])
6. 解析 TYPE → 按对应结构体解码
7. 更新 UI 仪表盘

### 6.3 命令发送流程
1. 构建 PAYLOAD (按对应命令格式)
2. 调用 `proto_build_frame(frame, max, TYPE, seq++, payload, len)`
3. 通过串口发送完整帧
4. 等待 ACK (TYPE=0x30, 超时5s)
5. 超时则重试 (最多3次)

### 6.4 SSTV 图像接收
- 使用 RTL-SDR 接收 433MHz FM 信号
- 或使用另一个 SA818S 模块作为接收端
- SSTV 解码软件: QSSTV (Linux) / MMSSTV (Windows) / Robot36 (Android)
- 音频输入: PC 线路输入或虚拟音频线

---

## 7. 版本历史

| 版本 | 日期 | 变更 |
|------|------|------|
| 1.0 | 2026-07-15 | 初始版本 |
