//=============================================================================
//  comm_lora.h — DX-LR03-433T30D LoRa 模块驱动 (ASR6601, UART AT)
//  主星 ESP32S3 ↔ 地面站 LoRa 通信
//=============================================================================
#ifndef COMM_LORA_H
#define COMM_LORA_H

#include <Arduino.h>
#include "config.h"

// ── LoRa Modes ─────────────────────────────────────────────────────────
#define LORA_MODE_TRANSPARENT  0    // 透传广播 (M0=0, M1=0)
#define LORA_MODE_FIXED        1    // 定点传输 (M0=1, M1=0)
#define LORA_MODE_CONFIG       2    // AT 配置模式 (M0=0, M1=1)

// ── LoRa Bandwidth Options (AT+BW) ────────────────────────────────────
#define LORA_BW_125K           0
#define LORA_BW_250K           1
#define LORA_BW_500K           2
#define LORA_BW_62K            3
#define LORA_BW_41K            4
#define LORA_BW_31K            5
#define LORA_BW_20K            6
#define LORA_BW_15K            7

// ── LoRa Spreading Factor (AT+SF) ──────────────────────────────────────
#define LORA_SF6               6
#define LORA_SF7               7
#define LORA_SF8               8
#define LORA_SF9               9
#define LORA_SF10              10
#define LORA_SF11              11
#define LORA_SF12              12

// ── LoRa Coding Rate (AT+CR) ───────────────────────────────────────────
#define LORA_CR_4_5            0
#define LORA_CR_4_6            1
#define LORA_CR_4_7            2
#define LORA_CR_4_8            3

// ── LoRa TX Power (AT+POWER) ───────────────────────────────────────────
// DX-LR03: 0-27dBm, 0=min, depends on AT+LEVEL setting
#define LORA_POWER_MIN         0
#define LORA_POWER_MID         3
#define LORA_POWER_MAX         5

// ── LoRa Data Rate (AT+LEVEL) ──────────────────────────────────────────
// Level 0: 244bps (SF12, 125kHz, 4/6) ← 默认, 最远距离
// Level 1: 488bps (SF11, 125kHz, 4/6)
// Level 2: 976bps
// Level 3: 1953bps
// ... 参见手册表格

// ── API ────────────────────────────────────────────────────────────────

// Initialize LoRa: set pins, enter config mode, configure params, switch to transparent mode
bool lora_init();

// Switch operating mode (transparent / fixed / config)
bool lora_set_mode(uint8_t mode);

// Send data over LoRa (transparent mode)
// Returns bytes written (may be 0 if module busy)
size_t lora_send(const uint8_t *data, size_t len);

// Check if LoRa module has received data
// Returns number of bytes available, 0 if none
int lora_available();

// Read received data from LoRa
// Returns bytes read
size_t lora_read(uint8_t *buf, size_t max_len);

// Read one byte (blocking, with timeout)
int lora_read_byte(unsigned long timeout_ms = 500);

// Check AUX pin: LOW=module busy, HIGH=idle
bool lora_is_idle();

// Flush RX buffer
void lora_flush();

// ── AT Commands (used in config mode) ──────────────────────────────────

// Enter AT mode from any state
bool lora_enter_at_mode(unsigned long timeout_ms = 3000);

// Exit AT mode
void lora_exit_at_mode();

// Send raw AT command and wait for response
// Returns true if "OK" received within timeout
bool lora_at_command(const char *cmd, unsigned long timeout_ms = 1000);

// Configure all LoRa parameters in one call
bool lora_configure(uint16_t freq_mhz, uint8_t level, uint8_t bw,
                    uint8_t sf, uint8_t cr, uint8_t power,
                    bool crc_on, bool iq_invert);

// Reset module
bool lora_reset();

// Print current settings (AT+HELP)
void lora_print_settings();

// ── Convenience ────────────────────────────────────────────────────────

// Send a pre-built protocol frame (from protocol.cpp) over LoRa
bool lora_send_frame(const uint8_t *frame, size_t len);

// Try to read a complete protocol frame into buffer
// Returns frame length, 0 if no complete frame available
// Uses simple timeout between bytes to detect end of frame
size_t lora_read_frame(uint8_t *buf, size_t max_len, unsigned long timeout_ms = 2000);

#endif  // COMM_LORA_H
