//=============================================================================
//  comm_wifi.h — ESP32-CAM WiFi AP + Raw Socket TCP Server
//
//  用 LwIP raw socket 替代 WiFiServer, 绕开 ESP32 Arduino 3.x 的 bug
//  TCP 8000: JSON 行协议  TCP 8001: 原始 PCM 流
//=============================================================================
#ifndef COMM_WIFI_H
#define COMM_WIFI_H

#include <Arduino.h>
#include <WiFi.h>
#include "config.h"

struct SubStarInfo {
  uint8_t  id;
  bool     online;
  bool     identified;
  char     camera[16];
  int8_t   rssi;
  float    voltage;
  uint32_t last_hb_ms;
  int      cmd_fd;       // TCP 8000 socket fd (-1 = not connected)
  int      aud_fd;       // TCP 8001 socket fd
  uint32_t cmd_bytes;
  uint32_t aud_bytes;
};

typedef void (*wifi_json_cb_t)(uint8_t sub_id, const char *json, size_t len);
typedef void (*wifi_audio_cb_t)(uint8_t sub_id, const uint8_t *data, size_t len);

bool     wifi_init();
void     wifi_update();
bool     wifi_send_json(uint8_t sub_id, const char *json);
void     wifi_broadcast_json(const char *json);
SubStarInfo* wifi_get_substar(uint8_t sub_id);
int      wifi_client_count();
void     wifi_on_json(wifi_json_cb_t cb);
void     wifi_on_audio(wifi_audio_cb_t cb);

#endif
