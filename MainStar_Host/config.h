//=============================================================================
//  MainStar_Host — Pin & System Configuration
//  主星 ESP32S3 主机板 — 所有引脚定义、常量、阈值
//
//  v0.2.0: 传感器方案变更 — 10轴IMU (I2C) + INA219 (I2C) 替代旧的
//          ESP32-CAM传感器板 (UART CSV)。不再需要 UART0 传感器输入。
//=============================================================================
#ifndef MAIN_CONFIG_H
#define MAIN_CONFIG_H

#include <Arduino.h>

// ── Board Identity ───────────────────────────────────────────────────
#define SYSTEM_NAME       "1U-CubeSat-Main"
#define FIRMWARE_VERSION  "0.2.0"

// ── Serial / USB-CDC ──────────────────────────────────────────────────
#define SERIAL_DEBUG_BAUD   115200   // USB-CDC 调试串口

// ── UART Ports (ESP32-S3) ────────────────────────────────────────────
// UART1: SA818S UHF module
#define UHF_RX_PIN        4         // ← SA818S TXD
#define UHF_TX_PIN        5         // → SA818S RXD
#define UHF_BAUD          9600

// UART2: DX-LR03 LoRa module
#define LORA_RX_PIN       6         // ← DX-LR03 TXD
#define LORA_TX_PIN       7         // → DX-LR03 RXD
#define LORA_BAUD         9600

// ── I2C Bus: 10轴 IMU (0x23) + INA219 (0x40) ───────────────────────
#define I2C_SDA_PIN       1         // GPIO1
#define I2C_SCL_PIN       2         // GPIO2
#define I2C_CLOCK          400000

// ── GPIO Control ──────────────────────────────────────────────────────
#define LED_BUILTIN        48        // Onboard LED (ESP32-S3-DevKitC: GPIO48)
#define UHF_PTT_PIN       11        // → SA818S PTT (LOW=TX, HIGH=RX)
#define LORA_AUX_PIN      12        // ← DX-LR03 AUX (LOW=busy, HIGH=idle)
#define LORA_M0_PIN       14        // → DX-LR03 M0 (mode select)
#define LORA_M1_PIN       15        // → DX-LR03 M1 (mode select)

// ── LEDC PWM Audio (DDS → SA818S MIC_IN) ────────────────────────────
#define AUDIO_OUT_PIN      8         // → SA818S MIC_IN (经 RC 低通 + 分压)
#define AUDIO_LEDC_CH      1         // LEDC channel (0=servo, 1=audio)
#define AUDIO_LEDC_FREQ    200000    // LEDC PWM 基频 200kHz
#define AUDIO_LEDC_RES     8         // 8-bit 分辨率
#define AUDIO_TIMER_BASE   8000000UL // 硬件定时器基频 8MHz
#define AUDIO_SAMPLE_TICKS 200       // 8MHz/200 = 40kHz 采样率
#define AUDIO_F_SAMPLE     40000.0f  // 40kHz

// ── Servo PWM ────────────────────────────────────────────────────────
#define SERVO_PWM_PIN     13        // → 舵机信号线
#define SERVO_FREQ_HZ     50        // 50Hz = 20ms 周期
#define SERVO_MIN_US      500       // 最小脉冲 (0° / 全收)
#define SERVO_MAX_US      2500      // 最大脉冲 (180° / 全放)
#define SERVO_LEDC_CH     0         // LEDC channel

// ── Power Management ──────────────────────────────────────────────────
#define VOLTAGE_NORMAL    4.50f     // > 4.5V = 正常
#define VOLTAGE_WARNING   4.30f     // 4.3-4.5V = 警告
#define VOLTAGE_CRITICAL  4.00f     // < 4.3V = 严重 (降至 4.0V 为紧急)
#define CURRENT_MAX_MA    1500.0f   // 总电流超过 1.5A 触发保护
#define POWER_DEBOUNCE    3         // 连续 N 次采样确认状态变化

// ── Timing ────────────────────────────────────────────────────────────
#define TELEM_FAST_MS     10000     // 快遥测间隔 (10s)
#define TELEM_SLOW_MS     60000     // 慢遥测间隔 (60s)
#define WIFI_HEARTBEAT_MS 1000      // 伴星心跳超时
#define WIFI_TIMEOUT_S    5         // 伴星心跳丢失超时 (秒)
#define CMD_TIMEOUT_MS    5000      // 命令 ACK 等待超时

// ── WiFi AP ───────────────────────────────────────────────────────────
#define WIFI_AP_SSID      "CubeSat-Main"
#define WIFI_AP_PASSWORD  "cubesat2024"
#define WIFI_AP_CHANNEL   1
#define WIFI_AP_MAX_CLI   4         // 2 sub-stars + spare
#define WIFI_TCP_CMD_PORT 8000      // JSON 命令/心跳
#define WIFI_TCP_AUD_PORT 8001      // SSTV PCM 音频数据

// ── SA818S Defaults ───────────────────────────────────────────────────
#define UHF_DEFAULT_FREQ  433.0000f
#define UHF_BANDWIDTH     0         // 0=25kHz, 1=12.5kHz
#define UHF_SQUELCH       4

// ── LoRa Defaults (DX-LR03-433T30D) ───────────────────────────────────
#define LORA_FREQ_HZ      433000000UL
#define LORA_POWER_LEVEL  1

// ── Debug ─────────────────────────────────────────────────────────────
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

#endif  // MAIN_CONFIG_H
