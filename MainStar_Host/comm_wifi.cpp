//=============================================================================
//  comm_wifi.cpp — 主星 WiFi AP + TCP 服务器实现
//=============================================================================
#include "comm_wifi.h"
#include <ArduinoJson.h>

static WiFiServer cmd_server(WIFI_TCP_CMD_PORT);
static WiFiServer aud_server(WIFI_TCP_AUD_PORT);
static SubStarInfo substars[SUBSTAR_MAX];
static wifi_cmd_callback_t cmd_callback = nullptr;
static wifi_audio_callback_t audio_callback = nullptr;

// ── Helpers ────────────────────────────────────────────────────────────

static SubStarInfo* find_substar(uint8_t id) {
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].id == id) return &substars[i];
  }
  return nullptr;
}

static SubStarInfo* find_empty_slot() {
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].id == 0 && !substars[i].online) return &substars[i];
  }
  return nullptr;
}

static bool parse_hello(const char *json, SubStarInfo *sub) {
  // {"type":"hello","id":1,"camera":"OV3660","rssi":-42}
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json);
  if (err) return false;

  const char *type = doc["type"];
  if (!type || strcmp(type, "hello") != 0) return false;

  sub->id = doc["id"] | 0;
  sub->identified = true;

  const char *cam = doc["camera"];
  if (cam) strncpy(sub->camera_model, cam, sizeof(sub->camera_model) - 1);

  sub->rssi = doc["rssi"] | 0;

  DEBUG_PRINTF("[WiFi] Sub-star %d identified: %s, RSSI=%d\n",
               sub->id, sub->camera_model, sub->rssi);
  return true;
}

static void handle_heartbeat(const char *json, SubStarInfo *sub) {
  // {"type":"hb","id":1,"rssi":-40,"voltage":4.95}
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json);
  if (err) return;

  sub->rssi = doc["rssi"] | sub->rssi;
  sub->voltage = doc["voltage"] | sub->voltage;
  sub->last_heartbeat = millis();
}

static void process_cmd_data(WiFiClient &client, SubStarInfo *sub) {
  static char buf[512];
  static size_t pos = 0;

  while (client.available()) {
    char c = client.read();

    if (c == '\n') {
      buf[pos] = '\0';
      if (pos > 0) {
        // Check message type
        if (strstr(buf, "\"type\":\"hello\"")) {
          parse_hello(buf, sub);
        } else if (strstr(buf, "\"type\":\"hb\"")) {
          handle_heartbeat(buf, sub);
        } else if (cmd_callback) {
          cmd_callback(sub->id, buf);
        }
      }
      pos = 0;
    } else if (c != '\r' && pos < sizeof(buf) - 1) {
      buf[pos++] = c;
    }
  }
}

static void process_aud_data(WiFiClient &client, SubStarInfo *sub) {
  // Read raw binary PCM data from port 8001
  // Frame: [SYNC:0xAA55][LEN:4B][SEQ:2B][SR:2B][PCM:LEN][CRC32:4B]
  static uint8_t buf[4096];
  static size_t pos = 0;
  static uint32_t expected_len = 0;
  static bool synced = false;

  while (client.available()) {
    uint8_t b = client.read();

    if (!synced) {
      // Scan for sync pattern 0xAA 0x55
      if (pos == 0 && b == 0xAA) {
        buf[pos++] = b;
      } else if (pos == 1) {
        if (b == 0x55) {
          buf[pos++] = b;
          synced = true;
        } else {
          pos = 0;  // Reset
        }
      }
    } else {
      buf[pos++] = b;

      // After sync(2) + len(4) + seq(2) + sr(2) = 10 byte header
      if (pos == 10) {
        expected_len = ((uint32_t)buf[2] << 0)
                     | ((uint32_t)buf[3] << 8)
                     | ((uint32_t)buf[4] << 16)
                     | ((uint32_t)buf[5] << 24);
        expected_len += 14;  // +header=10 +crc32=4
      }

      // Complete frame?
      if (pos >= 14 && pos >= expected_len) {
        // Forward to audio callback
        if (audio_callback && expected_len > 14) {
          audio_callback(sub->id, &buf[10], expected_len - 14);
        }
        synced = false;
        pos = 0;
        expected_len = 0;
      }

      // Safety: if pos overflows, reset
      if (pos >= sizeof(buf)) {
        synced = false;
        pos = 0;
        expected_len = 0;
      }
    }
  }
}

// ── Public API ─────────────────────────────────────────────────────────

bool wifi_init() {
  // Initialize sub-star slots
  substars[0].id = SUBSTAR_LEFT;
  substars[1].id = SUBSTAR_RIGHT;

  DEBUG_PRINTF("[WiFi] Starting AP: SSID=%s\n", WIFI_AP_SSID);

  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  bool ok = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, 0,
                         WIFI_AP_MAX_CLI);

  if (!ok) {
    DEBUG_PRINTLN(F("[WiFi] AP start FAILED"));
    return false;
  }

  // Start TCP servers
  cmd_server.begin();
  aud_server.begin();

  DEBUG_PRINTF("[WiFi] AP ready: %s, IP=%s\n", WIFI_AP_SSID,
               WiFi.softAPIP().toString().c_str());
  DEBUG_PRINTF("[WiFi] TCP cmd=%d aud=%d\n", WIFI_TCP_CMD_PORT, WIFI_TCP_AUD_PORT);
  return true;
}

void wifi_update() {
  unsigned long now = millis();

  // Accept new command connections
  if (cmd_server.hasClient()) {
    WiFiClient client = cmd_server.accept();
    if (client) {
      // Find which sub-star this is (by checking existing connections)
      SubStarInfo *sub = nullptr;
      for (int i = 0; i < SUBSTAR_MAX; i++) {
        if (!substars[i].cmd_client || !substars[i].cmd_client.connected()) {
          sub = &substars[i];
          break;
        }
      }
      if (sub) {
        sub->cmd_client = client;
        sub->online = true;
        sub->last_heartbeat = now;
        DEBUG_PRINTF("[WiFi] Cmd client connected → sub-star %d\n", sub->id);
      } else {
        client.stop();
      }
    }
  }

  // Accept new audio connections
  if (aud_server.hasClient()) {
    WiFiClient client = aud_server.accept();
    if (client) {
      SubStarInfo *sub = nullptr;
      for (int i = 0; i < SUBSTAR_MAX; i++) {
        if (!substars[i].aud_client || !substars[i].aud_client.connected()) {
          sub = &substars[i];
          break;
        }
      }
      if (sub) {
        sub->aud_client = client;
        DEBUG_PRINTF("[WiFi] Aud client connected → sub-star %d\n", sub->id);
      } else {
        client.stop();
      }
    }
  }

  // Process data from all connected clients
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].cmd_client && substars[i].cmd_client.connected()) {
      process_cmd_data(substars[i].cmd_client, &substars[i]);
    }

    if (substars[i].aud_client && substars[i].aud_client.connected()) {
      process_aud_data(substars[i].aud_client, &substars[i]);
    }

    // Heartbeat timeout check
    if (substars[i].online && substars[i].identified) {
      if (now - substars[i].last_heartbeat > WIFI_TIMEOUT_S * 1000) {
        DEBUG_PRINTF("[WiFi] Sub-star %d heartbeat timeout!\n", substars[i].id);
        substars[i].online = false;
        substars[i].identified = false;
        if (substars[i].cmd_client) substars[i].cmd_client.stop();
        if (substars[i].aud_client) substars[i].aud_client.stop();
      }
    }
  }
}

bool wifi_send_cmd(uint8_t sub_id, const char *json) {
  SubStarInfo *sub = find_substar(sub_id);
  if (!sub || !sub->cmd_client || !sub->cmd_client.connected()) {
    DEBUG_PRINTF("[WiFi] Cannot send to sub-star %d: offline\n", sub_id);
    return false;
  }

  sub->cmd_client.println(json);
  return true;
}

void wifi_broadcast_cmd(const char *json) {
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].cmd_client && substars[i].cmd_client.connected()) {
      substars[i].cmd_client.println(json);
    }
  }
}

const SubStarInfo* wifi_get_substar(uint8_t sub_id) {
  return find_substar(sub_id);
}

bool wifi_is_substar_online(uint8_t sub_id) {
  SubStarInfo *sub = find_substar(sub_id);
  return (sub && sub->online && sub->identified);
}

void wifi_on_cmd(wifi_cmd_callback_t cb) {
  cmd_callback = cb;
}

void wifi_on_audio(wifi_audio_callback_t cb) {
  audio_callback = cb;
}

void wifi_shutdown() {
  // Disconnect all clients
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].cmd_client) substars[i].cmd_client.stop();
    if (substars[i].aud_client) substars[i].aud_client.stop();
    substars[i].online = false;
    substars[i].identified = false;
  }
  cmd_server.stop();
  aud_server.stop();
  WiFi.softAPdisconnect(true);
  DEBUG_PRINTLN(F("[WiFi] Shutdown"));
}

void wifi_restart() {
  WiFi.softAPdisconnect(true);
  delay(500);
  wifi_init();
}

IPAddress wifi_get_ip() {
  return WiFi.softAPIP();
}

int wifi_client_count() {
  int count = 0;
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].online) count++;
  }
  return count;
}
