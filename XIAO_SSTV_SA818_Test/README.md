# XIAO ESP32S3 Sense SSTV + SA818 标准示例

## 硬件

- **XIAO ESP32S3 Sense** (OV3660 摄像头, PSRAM, 双核)
- **SA818 UHF 模块** (433MHz)
- USB-TTL (仅初次配置 SA818 用)

## 接线

```
XIAO ESP32S3 Sense        SA818
──────────────────────────────────
D0 (GPIO1)      ──→  PTT      (LOW=发射, HIGH=接收)
D1 (GPIO2)      ──→  MIC-IN   (DDS音频, 需RC滤波+隔直)
3.3V            ──→  PD       (拉高使能)
3.3V            ──→  VCC      (供电)
GND             ──→  GND      (共地)
```

### 音频链路

```
GPIO2 ──[1kΩ]──┬──[100nF]── GND   (可选RC低通)
                 ├──[10kΩ]── GND   (分压)
                 └──[100nF]── SA818 MIC-IN (隔直)
```

## SA818 预配置 (USB-TTL, 只做一次)

```
9600bps 8N1:
AT+DMOSETGROUP=0,433.0000,433.0000,0000,0,0004
AT+DMOSETVOLUME=8
AT+DMOSETFILTER=0,0
```

## Arduino IDE 设置

| 设置 | 值 |
|------|-----|
| 开发板 | **XIAO_ESP32S3** (Seeed Studio) |
| PSRAM | **OPI PSRAM** |
| USB CDC On Boot | **Enabled** |
| Partition Scheme | **Huge APP (3MB No OTA/1MB SPIFFS)** |
| Upload Mode | **UART0 / Hardware CDC** |

## 使用

1. 烧录, 打开串口监视器 **115200 bps**
2. 看到 `Ready. Send 't' to capture+transmit.`
3. 输 `t` 回车
4. ~38秒后发射完成

## 与 ESP32-CAM 版本的区别

| 项目 | ESP32-CAM | XIAO S3 Sense |
|------|-----------|---------------|
| MCU | ESP32 | ESP32-S3 |
| 摄像头 | OV2640 | OV3660 |
| XCLK | 20MHz | **10MHz** (OV3660 更稳) |
| PTT脚 | GPIO2 | GPIO1 (D0) |
| 音频脚 | GPIO13 | GPIO2 (D1) |
| Camera LEDC | CH1/TMR1 | CH0/TMR0 |
| PSRAM | Quad | OPI |
| 摄像头翻转 | 默认 | vflip=1 |

## 地面接收

- SDR# 调至 433.000MHz WFM
- 音频 → MMSSTV / QSSTV (Robot36 模式)
