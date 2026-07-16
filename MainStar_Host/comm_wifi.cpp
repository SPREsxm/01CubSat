//=============================================================================
//  comm_wifi.cpp — 主星 WiFi AP + TCP 服务器 v0.2
//
//  修复:
//  - JSON 行缓冲改为 SubStarInfo 成员 (每个伴星独立 buffer)
//  - PCM 直通 (不解析 0xAA55 帧 — 伴星发原始 PCM + 0xFFFFFFFF end)
//  - 心跳处理完也调回调 (让 .ino 能追踪电压)
//=============================================================================
#include "comm_wifi.h"
#include <ArduinoJson.h>

static WiFiServer cmd_server(WIFI_TCP_CMD_PORT);
static WiFiServer aud_server(WIFI_TCP_AUD_PORT);
static SubStarInfo substars[SUBSTAR_MAX];
static wifi_cmd_callback_t cmd_callback = nullptr;
static wifi_audio_callback_t audio_callback = nullptr;

// ── 找 slot ──────────────────────────────────────────────────────────

static SubStarInfo* find_by_id(uint8_t id) {
  for (int i = 0; i < SUBSTAR_MAX; i++)
    if (substars[i].id == id) return &substars[i];
  return nullptr;
}

static SubStarInfo* find_free_cmd_slot() {
  for (int i = 0; i < SUBSTAR_MAX; i++)
    if (!substars[i].cmd_client || !substars[i].cmd_client.connected())
      return &substars[i];
  return nullptr;
}
static SubStarInfo* find_free_aud_slot() {
  for (int i = 0; i < SUBSTAR_MAX; i++)
    if (!substars[i].aud_client || !substars[i].aud_client.connected())
      return &substars[i];
  return nullptr;
}

// ── JSON 处理 ────────────────────────────────────────────────────────

static bool parse_hello(const char *json, SubStarInfo *sub) {
  JsonDocument doc;
  if (deserializeJson(doc, json)) return false;
  const char *t = doc["type"];
  if (!t || strcmp(t, "hello") != 0) return false;

  sub->id = doc["id"] | sub->id;
  sub->identified = true;
  const char *cam = doc["camera"];
  if (cam) strncpy(sub->camera_model, cam, sizeof(sub->camera_model) - 1);
  sub->rssi = doc["rssi"] | 0;
  sub->voltage = doc["voltage"] | sub->voltage;

  DEBUG_PRINTF("[WiFi] Sub-%d HELLO: %s RSSI=%d V=%.2f\n",
               sub->id, sub->camera_model, sub->rssi, sub->voltage);
  return true;
}

static void handle_heartbeat(const char *json, SubStarInfo *sub) {
  JsonDocument doc;
  if (deserializeJson(doc, json)) return;
  sub->rssi          = doc["rssi"]    | sub->rssi;
  sub->voltage       = doc["voltage"] | sub->voltage;
  sub->last_heartbeat = millis();

  // 心跳也通知上层 (用于 power_mgr 追踪伴星电压)
  if (cmd_callback) cmd_callback(sub->id, json);
}

// ── 读 TCP 行 (每颗伴星独立 buffer) ──────────────────────────────────

static void read_cmd_line(SubStarInfo *sub) {
  if (!sub->cmd_client || !sub->cmd_client.connected()) return;
  while (sub->cmd_client.available()) {
    char c = sub->cmd_client.read();
    if (c == '\n') {
      if (sub->json_pos > 0) {
        sub->json_buf[sub->json_pos] = '\0';
        if (strstr(sub->json_buf, "\"type\":\"hello\""))
          parse_hello(sub->json_buf, sub);
        else if (strstr(sub->json_buf, "\"type\":\"hb\""))
          handle_heartbeat(sub->json_buf, sub);
        else if (cmd_callback)
          cmd_callback(sub->id, sub->json_buf);
        sub->json_pos = 0;
      }
    } else if (c != '\r' && sub->json_pos < sizeof(sub->json_buf) - 1) {
      sub->json_buf[sub->json_pos++] = c;
    }
  }
}

// ── 读 PCM (直通 — 不解析帧) ────────────────────────────────────────

static void read_aud_raw(SubStarInfo *sub) {
  if (!sub->aud_client || !sub->aud_client.connected()) return;
  while (sub->aud_client.available()) {
    uint8_t buf[512];
    int n = sub->aud_client.read(buf, sizeof(buf));
    if (n > 0 && audio_callback) {
      audio_callback(sub->id, buf, (size_t)n);
    }
  }
}

// ── Public API ────────────────────────────────────────────────────────

bool wifi_init() {
  memset(substars, 0, sizeof(substars));
  substars[0].id = SUBSTAR_LEFT;
  substars[1].id = SUBSTAR_RIGHT;

  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  DEBUG_PRINTF("[WiFi] AP: %s ... ", WIFI_AP_SSID);
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, 0, WIFI_AP_MAX_CLI)) {
    DEBUG_PRINTLN("FAIL"); return false;
  }
  DEBUG_PRINTF("OK IP=%s\n", WiFi.softAPIP().toString().c_str());

  cmd_server.begin();
  aud_server.begin();
  DEBUG_PRINTF("[WiFi] TCP cmd=%d aud=%d OK\n", WIFI_TCP_CMD_PORT, WIFI_TCP_AUD_PORT);
  return true;
}

void wifi_update() {
  unsigned long now = millis();

  // ── Accept cmd ────────────────────────────────────────────────────
  if (cmd_server.hasClient()) {
    WiFiClient c = cmd_server.accept();
    SubStarInfo *s = find_free_cmd_slot();
    if (s) {
      if (s->cmd_client) s->cmd_client.stop();
      s->cmd_client = c;
      s->online = true;
      s->last_heartbeat = now;
      s->json_pos = 0;
      DEBUG_PRINTF("[WiFi] Sub-%d CMD connected\n", s->id);
    } else {
      c.stop();
    }
  }

  // ── Accept aud ────────────────────────────────────────────────────
  if (aud_server.hasClient()) {
    WiFiClient c = aud_server.accept();
    SubStarInfo *s = find_free_aud_slot();
    if (s) {
      if (s->aud_client) s->aud_client.stop();
      s->aud_client = c;
      DEBUG_PRINTF("[WiFi] Sub-%d AUD connected\n", s->id);
    } else {
      c.stop();
    }
  }

  // ── Read data ─────────────────────────────────────────────────────
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    read_cmd_line(&substars[i]);
    read_aud_raw(&substars[i]);
  }

  // ── Heartbeat timeout ─────────────────────────────────────────────
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].online && substars[i].identified) {
      if ((now - substars[i].last_heartbeat) > WIFI_TIMEOUT_S * 1000UL) {
        DEBUG_PRINTF("[WiFi] Sub-%d heartbeat timeout\n", substars[i].id);
        if (substars[i].cmd_client) substars[i].cmd_client.stop();
        if (substars[i].aud_client) substars[i].aud_client.stop();
        substars[i].online     = false;
        substars[i].identified = false;
      }
    }
  }
}

bool wifi_send_cmd(uint8_t sub_id, const char *json) {
  SubStarInfo *s = find_by_id(sub_id);
  if (!s || !s->cmd_client || !s->cmd_client.connected()) {
    DEBUG_PRINTF("[WiFi] Sub-%d offline — can't send\n", sub_id);
    return false;
  }
  s->cmd_client.println(json);
  return true;
}

void wifi_broadcast_cmd(const char *json) {
  for (int i = 0; i < SUBSTAR_MAX; i++)
    if (substars[i].cmd_client && substars[i].cmd_client.connected())
      substars[i].cmd_client.println(json);
}

const SubStarInfo* wifi_get_substar(uint8_t id) { return find_by_id(id); }
int  wifi_client_count() { int n=0; for(int i=0;i<SUBSTAR_MAX;i++) if(substars[i].online)n++; return n; }
void wifi_on_cmd(wifi_cmd_callback_t cb)  { cmd_callback  = cb; }
void wifi_on_audio(wifi_audio_callback_t cb){ audio_callback = cb; }

bool wifi_is_substar_online(uint8_t id) {
  SubStarInfo *s = find_by_id(id);
  return s && s->online && s->identified;
}

IPAddress wifi_get_ip() { return WiFi.softAPIP(); }

void wifi_shutdown() {
  for (int i = 0; i < SUBSTAR_MAX; i++) {
    if (substars[i].cmd_client) substars[i].cmd_client.stop();
    if (substars[i].aud_client) substars[i].aud_client.stop();
    substars[i].online = false;
    substars[i].identified = false;
  }
  cmd_server.stop(); aud_server.stop();
  WiFi.softAPdisconnect(true);
}

void wifi_restart() {
  WiFi.softAPdisconnect(true);
  delay(500);
  wifi_init();
}
