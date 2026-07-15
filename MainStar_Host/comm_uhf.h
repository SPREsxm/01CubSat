//=============================================================================
//  comm_uhf.h — SA818S UHF 收发模块驱动 (AT 命令, FM 模拟)
//  主星 ESP32S3 → SA818S: SSTV 音频发射
//=============================================================================
#ifndef COMM_UHF_H
#define COMM_UHF_H

#include <Arduino.h>
#include "config.h"

// ── SA818S Status ───────────────────────────────────────────────────────
#define UHF_STATE_RX          0
#define UHF_STATE_TX          1
#define UHF_STATE_SLEEP       2
#define UHF_STATE_ERROR       3

// ── Filter Configuration (AT+SETFILTER) ────────────────────────────────
#define UHF_FILTER_ON         0
#define UHF_FILTER_OFF        1       // SSTV 需要关闭所有滤波

// ── Squelch Levels ─────────────────────────────────────────────────────
#define UHF_SQL_OFF           0
#define UHF_SQL_LOW           2
#define UHF_SQL_MED           4
#define UHF_SQL_HIGH          8

// ── Volume ─────────────────────────────────────────────────────────────
#define UHF_VOLUME_MIN        1
#define UHF_VOLUME_MAX        8

// ── API ────────────────────────────────────────────────────────────────

// Initialize SA818S: power, UART, basic configuration
bool uhf_init();

// Set TX/RX frequency (MHz, 4 decimal places)
// e.g., uhf_set_frequency(433.0000f, 433.0000f)
bool uhf_set_frequency(float tx_freq_mhz, float rx_freq_mhz);

// Configure channel parameters
// bw: 0=25kHz, 1=12.5kHz
// sql: squelch 0-8
bool uhf_set_group(float tx_freq, float rx_freq, uint8_t bw,
                   uint8_t sql, uint8_t tx_ctcss, uint8_t rx_ctcss);

// Configure audio filters (pre-emphasis, high-pass, low-pass)
// SSTV: all filters OFF for flat response
bool uhf_set_filter(bool pre_emph, bool high_pass, bool low_pass);

// Enter transmit mode (PTT active LOW)
void uhf_tx_on();

// Enter receive mode (PTT release)
void uhf_tx_off();

// Get current TX/RX state
uint8_t uhf_get_state();

// Power down SA818S (PD pin LOW)
void uhf_sleep();

// Wake SA818S from sleep
void uhf_wake();

// Send raw AT command and check response
bool uhf_at_command(const char *cmd, unsigned long timeout_ms = 500);

// Quick test: handshake with SA818S
bool uhf_handshake();

// Set volume (1-8)
bool uhf_set_volume(uint8_t vol);

// Read firmware version
bool uhf_read_version(char *version, size_t max_len);

// Scan frequency for signal (RSSI check)
// Returns true if signal detected
bool uhf_scan_frequency(float freq_mhz);

// Print current group settings
void uhf_print_settings();

#endif  // COMM_UHF_H
