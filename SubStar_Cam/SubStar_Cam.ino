//=============================================================================
//  SubStar_Cam.ino — 伴星 XIAO ESP32S3 Sense
//
//  功能:
//  1. OV3660 拍照 + TF 卡存储
//  2. Robot36 SSTV 编码 (RGB565 → PCM 音频)
//  3. WiFi STA 连接主星
//  4. TCP 8000: JSON 命令接收 + 心跳发送
//  5. TCP 8001: SSTV PCM 音频数据发送
//  6. 电池电压检测 (A0)
//
//  左右区分: SUBSTAR_ID 0x01=左, 0x02=右
//=============================================================================

#include "esp_camera.h"
#include <WiFi.h>
#include <SD_MMC.h>
#include <ArduinoJson.h>
#include "config.h"
#include "sstv_encoder.h"

// ── Camera Pins (XIAO ESP32S3 Sense / CAMERA_MODEL_XIAO_ESP32S3) ──────
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   10
#define SIOD_GPIO_NUM   40
#define SIOC_GPIO_NUM   39
#define Y9_GPIO_NUM     48
#define Y8_GPIO_NUM     11
#define Y7_GPIO_NUM     12
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     16
#define Y4_GPIO_NUM     18
#define Y3_GPIO_NUM     17
#define Y2_GPIO_NUM     15
#define VSYNC_GPIO_NUM  38
#define HREF_GPIO_NUM   47
#define PCLK_GPIO_NUM   13

// ── Global State ───────────────────────────────────────────────────────
static WiFiClient tcp_cmd;
static WiFiClient tcp_aud;
static bool wifi_connected = false;
static bool tcp_cmd_ok = false;
static bool tcp_aud_ok = false;
static uint32_t last_hb_ms = 0;
static uint32_t last_reconnect_ms = 0;

static camera_fb_t *current_fb = nullptr;
static String last_photo_path = "";
static uint32_t photo_count = 0;

// ── Battery Voltage ────────────────────────────────────────────────────
static float read_battery_voltage() {
  uint32_t sum = 0;
  for (int i = 0; i < VBAT_SAMPLES; i++) {
    sum += analogReadMilliVolts(VBAT_PIN);
  }
  float v = VBAT_DIVIDER * sum / (float)VBAT_SAMPLES / 1000.0f;
  return v;
}

// ── Camera Init ────────────────────────────────────────────────────────
bool init_camera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = CAM_XCLK_MHZ * 1000000;
  config.pixel_format = PIXFORMAT_RGB565;   // For SSTV direct encoding
  config.frame_size = CAM_CAPTURE_RES;
  config.jpeg_quality = CAM_JPEG_QUALITY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = CAM_FB_COUNT;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    D_PRINTF("[CAM] Init failed: 0x%x\n", err);
    return false;
  }

  D_PRINTLN("[CAM] OV3660 ready");
  return true;
}

// ── TF Card Init ───────────────────────────────────────────────────────
bool init_sd_card() {
  if (!SD_MMC.begin()) {
    D_PRINTLN("[SD] Mount FAILED");
    return false;
  }

  uint8_t card_type = SD_MMC.cardType();
  if (card_type == CARD_NONE) {
    D_PRINTLN("[SD] No card");
    return false;
  }

  uint64_t card_size = SD_MMC.cardSize() / (1024 * 1024);
  D_PRINTF("[SD] Ready: %llu MB\n", card_size);
  return true;
}

// ── Save Photo to TF ───────────────────────────────────────────────────
String save_photo_to_tf(camera_fb_t *fb) {
  if (!fb) return "";

  // Generate filename: /SUB_L_00001.jpg or /SUB_R_00001.jpg
  char filename[32];
  snprintf(filename, sizeof(filename), "/%s_%05lu.jpg",
           SUBSTAR_NAME, ++photo_count);

  File file = SD_MMC.open(filename, FILE_WRITE);
  if (!file) {
    D_PRINTF("[SD] Cannot open %s for write\n", filename);
    return "";
  }

  // For JPEG, save fb->buf directly
  // For RGB565, we need to encode to JPEG first
  if (fb->format == PIXFORMAT_JPEG) {
    file.write(fb->buf, fb->len);
  } else {
    // RGB565 — need to create minimal JPEG header
    // Use frame2jpg utility from esp_camera
    uint8_t *jpg_buf = nullptr;
    size_t jpg_len = 0;
    bool converted = frame2jpg(fb, CAM_JPEG_QUALITY, &jpg_buf, &jpg_len);
    if (converted && jpg_buf && jpg_len > 0) {
      file.write(jpg_buf, jpg_len);
      free(jpg_buf);
    } else {
      D_PRINTLN("[SD] JPEG conversion failed");
      file.close();
      return "";
    }
  }

  file.close();
  D_PRINTF("[SD] Saved: %s (%u bytes)\n", filename,
           fb->format == PIXFORMAT_JPEG ? fb->len : 0);
  return String(filename);
}

// ── Take Photo ─────────────────────────────────────────────────────────
camera_fb_t* take_photo() {
  if (current_fb) {
    esp_camera_fb_return(current_fb);
    current_fb = nullptr;
  }

  D_PRINTLN("[CAM] Capturing...");
  current_fb = esp_camera_fb_get();

  if (!current_fb) {
    D_PRINTLN("[CAM] Capture FAILED");
    return nullptr;
  }

  D_PRINTF("[CAM] Captured: %ux%u, fmt=%d, %u bytes\n",
           current_fb->width, current_fb->height,
           (int)current_fb->format, current_fb->len);
  return current_fb;
}

// ── SSTV PCM Output Callback ───────────────────────────────────────────
void on_sstv_pcm(const uint8_t *pcm, size_t len) {
  if (!tcp_aud_ok) {
    D_PRINTLN("[SSTV] Cannot send: TCP audio not connected");
    return;
  }

  // Send binary framed PCM data
  // Frame: [SYNC 0xAA55][LEN 4B LE][SEQ 2B LE][SR 2B][PCM][CRC32 4B LE]
  // For simplicity during encoding, send raw PCM (framing adds overhead)
  // The main star's audio callback handles raw PCM

  size_t sent = tcp_aud.write(pcm, len);
  if (sent != len) {
    D_PRINTF("[SSTV] TCP send partial: %u/%u\n", sent, len);
  }
}

// ── WiFi + TCP ─────────────────────────────────────────────────────────
bool connect_wifi() {
  D_PRINTF("[WiFi] Connecting to %s...\n", WIFI_SSID);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(500);
    D_PRINT(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    D_PRINTF("\n[WiFi] Connected: IP=%s, RSSI=%d\n",
             WiFi.localIP().toString().c_str(), WiFi.RSSI());
    wifi_connected = true;
    return true;
  }

  D_PRINTLN("\n[WiFi] Connection FAILED");
  wifi_connected = false;
  return false;
}

bool connect_tcp() {
  if (!wifi_connected) return false;

  // Connect command port
  if (!tcp_cmd.connected()) {
    tcp_cmd_ok = tcp_cmd.connect(WiFi.gatewayIP(), WIFI_TCP_CMD_PORT, 3000);
    if (tcp_cmd_ok) {
      D_PRINTF("[TCP] Cmd port %d connected\n", WIFI_TCP_CMD_PORT);

      // Send hello
      JsonDocument doc;
      doc["type"] = "hello";
      doc["id"] = SUBSTAR_ID;
      doc["camera"] = "OV3660";
      doc["rssi"] = WiFi.RSSI();
      String json;
      serializeJson(doc, json);
      tcp_cmd.println(json);
    }
  } else {
    tcp_cmd_ok = true;
  }

  // Connect audio port
  if (!tcp_aud.connected()) {
    tcp_aud_ok = tcp_aud.connect(WiFi.gatewayIP(), WIFI_TCP_AUD_PORT, 3000);
    if (tcp_aud_ok) {
      D_PRINTF("[TCP] Aud port %d connected\n", WIFI_TCP_AUD_PORT);
    }
  } else {
    tcp_aud_ok = true;
  }

  return (tcp_cmd_ok && tcp_aud_ok);
}

void send_heartbeat() {
  if (!tcp_cmd_ok) return;

  JsonDocument doc;
  doc["type"] = "hb";
  doc["id"] = SUBSTAR_ID;
  doc["rssi"] = WiFi.RSSI();
  doc["voltage"] = read_battery_voltage();
  String json;
  serializeJson(doc, json);
  tcp_cmd.println(json);
}

void send_ack(const char *cmd, bool success) {
  if (!tcp_cmd_ok) return;

  JsonDocument doc;
  doc["type"] = "ack";
  doc["id"] = SUBSTAR_ID;
  doc["cmd"] = cmd;
  doc["status"] = success ? "ok" : "fail";
  String json;
  serializeJson(doc, json);
  tcp_cmd.println(json);
}

// ── Command Handler ────────────────────────────────────────────────────
void handle_command(const char *json_str) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json_str);
  if (err) {
    D_PRINTF("[CMD] JSON parse error: %s\n", err.c_str());
    return;
  }

  const char *cmd = doc["cmd"];
  if (!cmd) return;

  D_PRINTF("[CMD] Received: %s\n", cmd);

  if (strcmp(cmd, "capture") == 0) {
    bool do_sstv = doc["sstv"] | false;

    camera_fb_t *fb = take_photo();
    if (!fb) {
      send_ack("capture", false);
      return;
    }

    // Save to TF card
    last_photo_path = save_photo_to_tf(fb);

    if (do_sstv && fb->format == PIXFORMAT_RGB565) {
      // SSTV encode from framebuffer
      send_ack("capture", true);

      D_PRINTLN("[SSTV] Starting Robot36 encode...");
      sstv_set_framebuffer(fb->buf, fb->width, fb->height);
      sstv_encode_start();

      // Run encode (blocking, ~36 seconds)
      // In production, this would be a FreeRTOS task
      uint32_t encode_start = millis();
      sstv_process();
      uint32_t encode_elapsed = millis() - encode_start;

      JsonDocument meta;
      meta["type"] = "sstv_done";
      meta["id"] = SUBSTAR_ID;
      meta["duration_ms"] = encode_elapsed;
      String meta_json;
      serializeJson(meta, meta_json);
      tcp_cmd.println(meta_json);

      D_PRINTF("[SSTV] Done in %u ms\n", encode_elapsed);
    } else {
      send_ack("capture", true);
    }

    // Return framebuffer
    if (current_fb) {
      esp_camera_fb_return(current_fb);
      current_fb = nullptr;
    }

  } else if (strcmp(cmd, "sleep") == 0) {
    send_ack("sleep", true);
    D_PRINTLN("[CMD] Entering sleep mode...");
    delay(100);
    // ESP.deepSleep() or light sleep
    // For now: disconnect TCP, keep WiFi
    tcp_cmd_ok = false;
    tcp_aud_ok = false;
    tcp_cmd.stop();
    tcp_aud.stop();

  } else if (strcmp(cmd, "wake") == 0) {
    send_ack("wake", true);
    connect_tcp();

  } else if (strcmp(cmd, "ping") == 0) {
    send_ack("ping", true);

  } else {
    send_ack(cmd, false);
  }
}

// ── Setup ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(DEBUG_BAUD);
  delay(300);

  D_PRINTF("\n╔══════════════════════════════════════╗\n");
  D_PRINTF("║   1U CubeSat Sub-Star %s — XIAO   ║\n", SUBSTAR_NAME);
  D_PRINTF("║   Tethered Satellite System v%s     ║\n", FIRMWARE_VER);
  D_PRINTF("╚══════════════════════════════════════╝\n");

  D_PRINTF("[SYS] PSRAM: %u MB\n", ESP.getPsramSize() / (1024 * 1024));

  // 1. Camera
  if (init_camera()) {
    D_PRINTLN("[SYS] Camera: OK");
  } else {
    D_PRINTLN("[SYS] Camera: FAILED!");
  }

  // 2. TF Card
  if (init_sd_card()) {
    D_PRINTLN("[SYS] SD Card: OK");
  } else {
    D_PRINTLN("[SYS] SD Card: FAILED (continuing without)");
  }

  // 3. SSTV Encoder
  sstv_init();
  sstv_set_output_cb(on_sstv_pcm);
  D_PRINTLN("[SYS] SSTV Encoder: OK");

  // 4. Battery
  float vbat = read_battery_voltage();
  D_PRINTF("[SYS] Battery: %.2f V\n", vbat);

  // 5. WiFi + TCP
  if (connect_wifi() && connect_tcp()) {
    D_PRINTLN("[SYS] WiFi+TCP: OK");
  } else {
    D_PRINTLN("[SYS] WiFi+TCP: RETRY in loop()");
  }

  // 6. LED
  pinMode(LED_BUILTIN, OUTPUT);

  D_PRINTLN("[SYS] Ready.");
  D_PRINTLN("----------------------------------------");
}

// ── Loop ───────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── 1. WiFi reconnection ──
  if (!wifi_connected) {
    if (now - last_reconnect_ms > WIFI_RETRY_MS) {
      last_reconnect_ms = now;
      connect_wifi();
      if (wifi_connected) connect_tcp();
    }
    delay(100);
    return;
  }

  // ── 2. TCP reconnection ──
  if (!tcp_cmd_ok || !tcp_aud_ok) {
    if (now - last_reconnect_ms > TCP_RECONNECT_MS) {
      last_reconnect_ms = now;
      connect_tcp();
    }
  }

  // ── 3. Heartbeat ──
  if (now - last_hb_ms >= TCP_HEARTBEAT_MS) {
    last_hb_ms = now;
    send_heartbeat();
  }

  // ── 4. Read commands from TCP ──
  static char cmd_buf[512];
  static size_t cmd_pos = 0;

  if (tcp_cmd_ok && tcp_cmd.connected()) {
    while (tcp_cmd.available()) {
      char c = tcp_cmd.read();
      if (c == '\n') {
        cmd_buf[cmd_pos] = '\0';
        if (cmd_pos > 0) {
          handle_command(cmd_buf);
        }
        cmd_pos = 0;
      } else if (c != '\r' && cmd_pos < sizeof(cmd_buf) - 1) {
        cmd_buf[cmd_pos++] = c;
      }
    }
  }

  // ── 5. LED heartbeat ──
  static uint32_t last_led = 0;
  if (now - last_led > 1000) {
    last_led = now;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  delay(5);
}
