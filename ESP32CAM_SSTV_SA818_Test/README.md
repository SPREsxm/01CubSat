# ESP32-CAM SSTV + SA818 标准示例

## 功能

ESP32-CAM 拍照 → SSTV Robot36 编码 → SA818 UHF 模块 433MHz 发射

## 硬件接线

```
ESP32-CAM              SA818
──────────────────────────────
GPIO 2      ──→  PTT      (LOW=发射, HIGH=接收)
GPIO 13     ──→  MIC-IN   (DDS音频, 需RC滤波+隔直)
3.3V        ──→  PD       (拉高使能)
3.3V        ──→  VCC      (供电)
GND         ──→  GND      (共地)
```

TX/RX 不接，SA818 频率一次配好后掉电保存，不需要反复配置。

### 音频链路

```
GPIO13 ──[1kΩ]──┬──[100nF]── GND   (可选RC低通)
                  ├──[10kΩ]── GND   (分压网络)
                  └──[100nF]── SA818 MIC-IN (隔直)
```

## SA818 预配置 (USB-TTL, 只做一次)

```
波特率 9600bps 8N1, 用串口助手发:

AT+DMOSETGROUP=0,433.0000,433.0000,0000,0,0004
AT+DMOSETVOLUME=8
AT+DMOSETFILTER=0,0
```

## 烧录 & 运行

### Arduino IDE

1. 打开 `.ino` 文件, 自动识别同目录的 `sin256.h`
2. 开发板: **AI Thinker ESP32-CAM**
3. PSRAM: **Enabled**
4. Partition Scheme: **Huge APP (3MB No OTA/1MB SPIFFS)**
5. 烧录后打开串口监视器 **115200 bps**

### 命令

```
t  → 拍照 + SSTV 发射 (约38秒)
```

### 正常启动输出

```
ESP32-CAM SSTV+SA818
PTT init...OK
Camera init...OK
Audio init...OK
Timer init...OK
Task init...OK
Ready. Send 't' to capture+transmit.
```

## 地面接收

- SDR# / GQRX 调至 433.000MHz, WFM 模式
- 音频路由至 MMSSTV / QSSTV, 选 **Robot36** 模式

## 技术要点

| 项目 | 值 |
|------|-----|
| SSTV 模式 | Robot36, VIS=8 |
| 分辨率 | 320×240 RGB565 |
| DDS 采样率 | 40kHz |
| PWM 载波 | 200kHz, 8-bit |
| 像素→频率 | 0-255 → 1500-2300Hz |
| 发射时长 | ~38 秒 |
