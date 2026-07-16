# 主星 SSTV+WiFi+SA818 测试

## 工作流

```
伴星 XIAO S3 → WiFi TCP 8001 → ESP32-S3 主星 → SA818 UHF → 地面
                                 ↑
                              本程序
```

## 硬件接线

```
ESP32-S3                SA818
────────────────────────────────
GPIO 8    ──→  MIC-IN   (RC滤波+隔直)
GPIO 11   ──→  PTT      (LOW=发射)
GPIO 4    ←──  TX       (UART 9600)
GPIO 5    ──→  RX       (UART 9600)
3.3V      ──→  PD, VCC
GND       ──→  GND
```

## Arduino IDE

| 设置 | 值 |
|------|-----|
| 开发板 | ESP32S3 Dev Module |
| PSRAM | OPI PSRAM |
| USB CDC On Boot | Enabled |
| Partition Scheme | Huge APP |

## 使用

1. 主星先上电 → 创建 WiFi AP "CubeSat-Main"
2. 伴星上电 → 自动连接该 AP
3. 伴星串口输 `t` → 编码 → WiFi 发送 PCM
4. 主星自动接收 → 缓冲 → UHF 发射
5. 地面 SDR 433MHz WFM + MMSSTV Robot36 解码

## 文件

```
MainStar_SSTV_WiFi_Test/
├── MainStar_SSTV_WiFi_Test.ino   # 主程序
└── sin256.h                       # (备用, 主星不需要 DDS)
```
