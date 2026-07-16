//=============================================================================
//  MainStar_CAM/config.h — ESP32-CAM WiFi 测试 引脚配置 (极简版)
//
//  仅测试:
//  1. WiFi AP "CubeSat-Main" (2.4GHz Ch1)
//  2. TCP 8000: JSON 命令/心跳
//  3. TCP 8001: PCM 音频流 (中继到 LEDC PWM → SA818S 可选)
//
//  ⚠️ ESP32-CAM 引脚注意事项:
//  - GPIO0/2/12/15 是 boot strapping pins, 上电状态必须正确
//  - GPIO34/35/36/39 是 GPI-only (仅输入, 无 pull)
//  - 不接摄像头/SD/闪光灯 → 大量 GPIO 可复用
//=============================================================================
#ifndef MAIN_CONFIG_H
#define MAIN_CONFIG_H

#include <Arduino.h>

#define SYSTEM_NAME       "CubeSat-Main-CAM"
#define FIRMWARE_VERSION  "0.2.0-wifi-test"

// ── Serial Debug (CP2102 USB-UART) ────────────────────────────────────
#define SERIAL_DEBUG_BAUD   115200
#define SERIAL0_RX_PIN      3       // GPIO3 (板上 CP2102 RXD → PC TX)
#define SERIAL0_TX_PIN      1       // GPIO1 (板上 CP2102 TXD → PC RX)

// ── Onboard LED (低电平点亮) ──────────────────────────────────────────
#define LED_PIN            33

// ── I2C (10轴 IMU) ───────────────────────────────────────────────────
#define I2C_SDA_PIN        14
#define I2C_SCL_PIN        15
#define I2C_CLOCK           400000   // 400kHz

// ── SA818S 音频/PTT (可选, 仅当连接 UHF 模块时使用) ──────────────────
#define AUDIO_OUT_PIN      13       // LEDC PWM → SA818S MIC_IN (RC滤波)
#define PTT_PIN            4        // → SA818S PTT (LOW=TX, HIGH=RX)

// ── LEDC PWM Audio ────────────────────────────────────────────────────
#define AUDIO_LEDC_CH      1        // LEDC channel (0=reserved, 1=audio)
#define AUDIO_LEDC_FREQ    200000   // 200kHz PWM 基频
#define AUDIO_LEDC_RES     8        // 8-bit 分辨率
#define AUDIO_TIMER_BASE   8000000UL
#define AUDIO_SAMPLE_TICKS 200      // 8M/200 = 40kHz
#define AUDIO_F_SAMPLE     40000.0f

// ── WiFi AP ───────────────────────────────────────────────────────────
#define WIFI_AP_SSID       "CubeSat-Main"
#define WIFI_AP_PASSWORD   "cubesat2024"
#define WIFI_AP_CHANNEL    1
#define WIFI_AP_MAX_CLI    4
#define WIFI_TCP_CMD_PORT  8000      // JSON 通道
#define WIFI_TCP_AUD_PORT  8001      // PCM 音频通道

// ── Timing ────────────────────────────────────────────────────────────
#define HEARTBEAT_TIMEOUT_S  5       // 伴星心跳超时 (秒)
#define LED_FAST_MS          200     // 快速闪烁 (等待连接)
#define LED_SLOW_MS          1000    // 慢速闪烁 (已连接)
#define STAT_PRINT_MS        5000    // 状态摘要打印间隔

// ── Buffer ─────────────────────────────────────────────────────────────
#define JSON_BUF_SIZE        512     // JSON 缓冲区
#define PCM_BUF_SIZE          4096   // PCM 帧最大字节

// ── Debug Macros ───────────────────────────────────────────────────────
#define DEBUG_ENABLE      1
#if DEBUG_ENABLE
  #define DEBUG_PRINT(x)    Serial.print(x)
  #define DEBUG_PRINTLN(x)  Serial.println(x)
  #define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(...)
#endif

#endif
