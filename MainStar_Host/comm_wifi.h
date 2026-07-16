//=============================================================================
//  comm_wifi.h — 主星 WiFi AP + TCP 服务器
//  主星 ESP32S3 (AP) ↔ 伴星 XIAO ×2 (STA)
//  TCP 8000: JSON 命令/心跳
//  TCP 8001: SSTV PCM 音频数据流
//=============================================================================
#ifndef COMM_WIFI_H
#define COMM_WIFI_H

#include <Arduino.h>
#include <WiFi.h>
#include "config.h"

// ── Sub-Star Identity ──────────────────────────────────────────────────
#define SUBSTAR_LEFT        0x01
#define SUBSTAR_RIGHT       0x02
#define SUBSTAR_MAX         2

// ── Sub-Star Info ──────────────────────────────────────────────────────
struct SubStarInfo {
  uint8_t  id;              // 0x01=left, 0x02=right
  bool     online;          // TCP connected
  bool     identified;      // Received hello JSON
  char     camera_model[16];// "OV3660" / "OV2640"
  int8_t   rssi;            // WiFi RSSI (dBm)
  float    voltage;         // Battery voltage (V)
  uint32_t last_heartbeat;  // millis() of last heartbeat
  WiFiClient cmd_client;    // TCP port 8000 (commands)
  WiFiClient aud_client;    // TCP port 8001 (audio data)
  char     json_buf[512];   // per-sub JSON line buffer
  size_t   json_pos;        // write position
};

// ── Callback Types ─────────────────────────────────────────────────────
typedef void (*wifi_cmd_callback_t)(uint8_t sub_id, const char *json);
typedef void (*wifi_audio_callback_t)(uint8_t sub_id, const uint8_t *data, size_t len);

// ── API ────────────────────────────────────────────────────────────────

// Start WiFi AP + TCP servers
bool wifi_init();

// Accept new connections, check heartbeats, process data
// Call this in loop() regularly
void wifi_update();

// Send JSON command to a specific sub-star
bool wifi_send_cmd(uint8_t sub_id, const char *json);

// Send JSON to all connected sub-stars
void wifi_broadcast_cmd(const char *json);

// Get sub-star info struct (read-only)
const SubStarInfo* wifi_get_substar(uint8_t sub_id);

// Check if a sub-star is online
bool wifi_is_substar_online(uint8_t sub_id);

// Set callback for received commands (JSON on port 8000)
void wifi_on_cmd(wifi_cmd_callback_t cb);

// Set callback for received audio data (binary on port 8001)
void wifi_on_audio(wifi_audio_callback_t cb);

// Shut down WiFi AP (power saving)
void wifi_shutdown();

// Restart WiFi AP
void wifi_restart();

// Get WiFi AP IP
IPAddress wifi_get_ip();

// Get number of connected stations
int wifi_client_count();

#endif  // COMM_WIFI_H
