//=============================================================================
//  SubStar_Cam — Pin & Configuration
//  伴星 XIAO ESP32S3 Sense (OV3660 摄像头)
//  编译前设置 SUBSTAR_ID: 0x01=左, 0x02=右
//=============================================================================
#ifndef SUBSTAR_CONFIG_H
#define SUBSTAR_CONFIG_H

#include <Arduino.h>

// ── Sub-Star Identity ──────────────────────────────────────────────────
#ifndef SUBSTAR_ID
  #define SUBSTAR_ID   0x01       // 0x01=左, 0x02=右 (编译时修改!)
#endif

#define SUBSTAR_NAME   (SUBSTAR_ID == 0x01 ? "SUB-L" : "SUB-R")
#define FIRMWARE_VER   "0.1.0"

// ── Board ────────────────────────────────────────────────────────────────
#define LED_BUILTIN     21        // XIAO ESP32S3 Sense onboard user LED (GPIO21)

// ── Serial Debug ───────────────────────────────────────────────────────
#define DEBUG_BAUD     115200

// ── Camera — XIAO ESP32S3 Sense (CAMERA_MODEL_XIAO_ESP32S3) ───────────
// 引脚在 esp_camera 库中已定义，此处仅做性能参数覆盖
#define CAM_XCLK_MHZ        10       // 10MHz (稳定优先)
#define CAM_JPEG_QUALITY    8        // JPEG 质量 (4-12, 越低文件越小)
#define CAM_FB_COUNT        1        // 单缓冲
#define CAM_DEFAULT_RES     FRAMESIZE_QVGA   // 320×240 (SSTV Robot36 标准)
#define CAM_CAPTURE_RES     FRAMESIZE_QVGA

// ── TF Card ────────────────────────────────────────────────────────────
#define TF_CS_PIN          -1        // XIAO 内置 SD_MMC 无需 CS

// ── Battery Voltage (A0 on XIAO) ─────────────────────────────────────
#define VBAT_PIN           A0
#define VBAT_DIVIDER       2.0f      // XIAO 电压分压系数
#define VBAT_SAMPLES       16        // 平均采样数

// ── WiFi STA ───────────────────────────────────────────────────────────
#define WIFI_SSID          "CubeSat-Main"
#define WIFI_PASSWORD      "cubesat2024"
#define WIFI_RETRY_MS      5000      // 连接失败重试间隔
#define WIFI_TCP_CMD_PORT  8000      // 命令 JSON 端口
#define WIFI_TCP_AUD_PORT  8001      // 音频 PCM 端口

// ── TCP ────────────────────────────────────────────────────────────────
#define TCP_RECONNECT_MS   3000
#define TCP_HEARTBEAT_MS   1000      // 心跳间隔 1Hz

// ── SSTV Robot36 ───────────────────────────────────────────────────────
#define SSTV_WIDTH          320
#define SSTV_HEIGHT         240
#define SSTV_VIS_CODE       8         // Robot36 VIS code

// ── LEDC PWM Audio (SSTV tone output on XIAO) ─────────────────────────
// 本地编码时生成 PCM → 存在内存 → WiFi 发给主星
// XIAO 不直接输出音频，不需要 LEDC PWM 引脚
// 音频数据在 RAM 中生成后通过 TCP 发送

// ── SSTV DDS 参数 (参考 Doc/SSTV-Solution) ────────────────────────────
#define DDS_SAMPLE_RATE     40000.0f  // 40kHz
#define DDS_TIMER_BASE      8000000UL
#define DDS_SAMPLE_TICKS    200
#define DDS_FTOFTW          (4294967295.0 / DDS_SAMPLE_RATE)

// ── Debug ──────────────────────────────────────────────────────────────
#define DEBUG_ENABLE        1
#if DEBUG_ENABLE
  #define D_PRINT(x)      Serial.print(x)
  #define D_PRINTLN(x)    Serial.println(x)
  #define D_PRINTF(...)   Serial.printf(__VA_ARGS__)
#else
  #define D_PRINT(x)
  #define D_PRINTLN(x)
  #define D_PRINTF(...)
#endif

#endif  // SUBSTAR_CONFIG_H
