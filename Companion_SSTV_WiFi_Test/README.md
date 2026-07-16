# 伴星 SSTV+WiFi 测试

## 工作流

```
XIAO S3 Sense (伴星)           ESP32-S3 (主星)           地面
═══════════════════           ════════════════          ════
拍照 320×240 RGB565
  ↓
SSTV Robot36 编码 (~38s)
  ↓
PCM 分块 → TCP 8001 →→→→   接收缓存 → SA818 UHF →→→  SDR+MMSSTV
```

## 硬件

仅 XIAO ESP32S3 Sense 本身，不接 SA818。

## Arduino IDE

| 设置 | 值 |
|------|-----|
| 开发板 | XIAO_ESP32S3 |
| PSRAM | OPI PSRAM |
| USB CDC On Boot | Enabled |
| Partition Scheme | Huge APP |

## 文件

```
Companion_SSTV_WiFi_Test/
├── Companion_SSTV_WiFi_Test.ino   # 主程序
├── sstv_encoder.h/.cpp            # Robot36 编码器
├── config.h                       # 最小配置
└── sin256.h                       # 正弦表
```

## 使用

1. 先启动主星 (MainStar_SSTV_WiFi_Test)
2. 伴星上电后自动连接 WiFi "CubeSat-Main"
3. 串口输 `t` → 拍照 → 编码 → WiFi 发送
