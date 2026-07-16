//=============================================================================
//  SubStar_Cam.ino — 伴星 XIAO ESP32S3 Sense
//
//  功能:
//  1. 电池电压检测 (A0, 2:1 分压, 16 次平均)
//  2. OV3660 拍照 (RGB565 QVGA 320×240)
//  3. Robot36 SSTV 编码 → PCM 音频
//  4. WiFi STA → TCP 8000 (JSON 命令/心跳) + TCP 8001 (PCM 流)
//  5. TF 卡存储 (SD_MMC, 可选)
//
//  串口命令 (115200):
//    s     → 打印状态
//    t     → 拍照 + SSTV 编码 + WiFi 发送
//    c     → 只拍照保存 TF (不 SSTV)
//    w     → 手动 WiFi 重连
//
//  编译:
//    开发板: XIAO_ESP32S3
//    PSRAM: OPI PSRAM
//    USB CDC On Boot: Enabled
//    Partition: Huge APP (3MB No OTA)
//=============================================================================

#include "esp_camera.h"
#include <WiFi.h>
#include <SD_MMC.h>
#include <ArduinoJson.h>
#include "config.h"
#include "sstv_encoder.h"

// ── Camera Pins (XIAO ESP32S3 Sense / OV3660) ────────────────────────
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

// ── 全局状态 ──────────────────────────────────────────────────────────
static WiFiClient  tcp_cmd;
static WiFiClient  tcp_aud;
static bool        wifi_ok    = false;
static bool        cmd_ok     = false;
static bool        aud_ok     = false;
static uint32_t    last_hb_ms = 0;
static uint32_t    photo_cnt  = 0;
static camera_fb_t *cur_fb    = nullptr;

// ── 电池电压 ──────────────────────────────────────────────────────────
static float read_battery() {
  uint32_t sum = 0;
  for (int i = 0; i < VBAT_SAMPLES; i++) sum += analogReadMilliVolts(VBAT_PIN);
  return VBAT_DIVIDER * (float)sum / (float)VBAT_SAMPLES / 1000.0f;
}

// ── 摄像头 ────────────────────────────────────────────────────────────
static bool init_camera() {
  camera_config_t cfg{};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0  = Y2_GPIO_NUM;  cfg.pin_d1  = Y3_GPIO_NUM;
  cfg.pin_d2  = Y4_GPIO_NUM;  cfg.pin_d3  = Y5_GPIO_NUM;
  cfg.pin_d4  = Y6_GPIO_NUM;  cfg.pin_d5  = Y7_GPIO_NUM;
  cfg.pin_d6  = Y8_GPIO_NUM;  cfg.pin_d7  = Y9_GPIO_NUM;
  cfg.pin_xclk     = XCLK_GPIO_NUM;
  cfg.pin_pclk     = PCLK_GPIO_NUM;
  cfg.pin_vsync    = VSYNC_GPIO_NUM;
  cfg.pin_href     = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn     = PWDN_GPIO_NUM;
  cfg.pin_reset    = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = CAM_XCLK_MHZ * 1000000;
  cfg.pixel_format = PIXFORMAT_RGB565;   // SSTV 直接编码
  cfg.frame_size   = CAM_CAPTURE_RES;
  cfg.jpeg_quality = CAM_JPEG_QUALITY;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.fb_count     = CAM_FB_COUNT;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) { D_PRINTF("[CAM] FAIL 0x%x\n", err); return false; }

  sensor_t *s = esp_camera_sensor_get();
  if (s) { s->set_vflip(s, 1); s->set_brightness(s, 1); }

  D_PRINTLN("[CAM] OV3660 RGB565 QVGA OK");
  return true;
}

static camera_fb_t* take_photo() {
  if (cur_fb) { esp_camera_fb_return(cur_fb); cur_fb = nullptr; }
  cur_fb = esp_camera_fb_get();
  if (!cur_fb) { D_PRINTLN("[CAM] capture FAIL"); return nullptr; }
  D_PRINTF("[CAM] %ux%u %uB\n", cur_fb->width, cur_fb->height, cur_fb->len);
  return cur_fb;
}

// ── TF 卡 ─────────────────────────────────────────────────────────────
static bool init_tf() {
  if (!SD_MMC.begin()) { D_PRINTLN("[TF] FAIL"); return false; }
  D_PRINTF("[TF] %llu MB\n", SD_MMC.cardSize() / (1024 * 1024));
  return true;
}

static String save_photo(camera_fb_t *fb) {
  if (!fb) return "";
  char name[32];
  snprintf(name, sizeof(name), "/%s_%05lu.jpg", SUBSTAR_NAME, ++photo_cnt);

  // RGB565 → JPEG via esp_camera utility
  uint8_t *jpg = nullptr; size_t jlen = 0;
  if (!frame2jpg(fb, CAM_JPEG_QUALITY, &jpg, &jlen) || !jpg) {
    D_PRINTLN("[TF] JPEG conv fail"); return "";
  }
  File f = SD_MMC.open(name, FILE_WRITE);
  if (!f) { free(jpg); return ""; }
  f.write(jpg, jlen); f.close();
  free(jpg);
  D_PRINTF("[TF] %s (%uB)\n", name, (unsigned)jlen);
  return String(name);
}

// ── SSTV PCM 回调 ─────────────────────────────────────────────────────
static void on_sstv_pcm(const uint8_t *pcm, size_t len) {
  if (!aud_ok) return;
  tcp_aud.write(pcm, len);
}

// ── WiFi ───────────────────────────────────────────────────────────────
static bool connect_wifi() {
  D_PRINTF("[WiFi] → %s ... ", WIFI_SSID);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int n = 0;
  while (WiFi.status() != WL_CONNECTED && n < 40) { delay(500); D_PRINT("."); n++; }
  if (WiFi.status() != WL_CONNECTED) { D_PRINTLN(" FAIL"); wifi_ok = false; return false; }
  wifi_ok = true;
  D_PRINTF(" OK IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  return true;
}

static bool connect_tcp() {
  if (!wifi_ok) return false;
  unsigned long now = millis();

  // TCP 8000 (cmd)
  if (!tcp_cmd.connected()) {
    cmd_ok = tcp_cmd.connect(WiFi.gatewayIP(), WIFI_TCP_CMD_PORT, 3000);
    if (cmd_ok) {
      D_PRINTF("[TCP] cmd:8000 OK\n");
      JsonDocument d;
      d["type"]   = "hello";
      d["id"]     = SUBSTAR_ID;
      d["camera"] = "OV3660";
      d["rssi"]   = WiFi.RSSI();
      d["voltage"] = read_battery();
      String j; serializeJson(d, j);
      tcp_cmd.println(j);
    } else {
      D_PRINTLN("[TCP] cmd:8000 FAIL");
    }
  }

  // TCP 8001 (aud)
  if (!tcp_aud.connected()) {
    aud_ok = tcp_aud.connect(WiFi.gatewayIP(), WIFI_TCP_AUD_PORT, 3000);
    if (aud_ok) D_PRINTF("[TCP] aud:8001 OK\n");
    else        D_PRINTLN("[TCP] aud:8001 FAIL");
  }

  return cmd_ok && aud_ok;
}

static void send_hb() {
  if (!cmd_ok) return;
  JsonDocument d;
  d["type"]    = "hb";
  d["id"]      = SUBSTAR_ID;
  d["rssi"]    = WiFi.RSSI();
  d["voltage"] = read_battery();
  String j; serializeJson(d, j);
  tcp_cmd.println(j);
}

static void send_ack(const char *cmd, bool ok) {
  if (!cmd_ok) return;
  JsonDocument d;
  d["type"]   = "ack";
  d["id"]     = SUBSTAR_ID;
  d["cmd"]    = cmd;
  d["status"] = ok ? "ok" : "fail";
  String j; serializeJson(d, j);
  tcp_cmd.println(j);
}

// ── 命令处理 ──────────────────────────────────────────────────────────
static void handle_cmd(const char *json) {
  JsonDocument d;
  if (deserializeJson(d, json)) return;
  const char *c = d["cmd"];
  if (!c) return;
  D_PRINTF("[CMD] %s\n", c);

  if (!strcmp(c, "capture")) {
    bool do_sstv = d["sstv"] | false;

    camera_fb_t *fb = take_photo();
    if (!fb) { send_ack("capture", false); return; }

    // 存 TF
    save_photo(fb);

    if (do_sstv && fb->format == PIXFORMAT_RGB565) {
      send_ack("capture", true);

      D_PRINTLN("[SSTV] Robot36 start (~36s)...");
      sstv_set_framebuffer(fb->buf, fb->width, fb->height);
      sstv_encode_start();

      uint32_t t0 = millis();
      sstv_process();  // 同步编码 (~36s)
      uint32_t dt = millis() - t0;

      // █ end marker + sstv_done
      uint8_t end[4] = {0xFF, 0xFF, 0xFF, 0xFF};
      tcp_aud.write(end, 4);
      tcp_aud.flush();

      // 通知主星 SSTV 结束 (主星立体状态机靠这个推进)
      JsonDocument meta;
      meta["type"] = "sstv_done";
      meta["id"]   = SUBSTAR_ID;
      meta["duration_ms"] = dt;
      String js; serializeJson(meta, js);
      tcp_cmd.println(js);

      D_PRINTF("[SSTV] done %lums\n", dt);
    } else {
      send_ack("capture", true);
    }

    if (cur_fb) { esp_camera_fb_return(cur_fb); cur_fb = nullptr; }
  }
  else if (!strcmp(c, "ping")) { send_ack("ping", true); }
  else if (!strcmp(c, "sleep")) { send_ack("sleep", true); cmd_ok = aud_ok = false; tcp_cmd.stop(); tcp_aud.stop(); }
  else if (!strcmp(c, "wake"))  { send_ack("wake",  true); connect_tcp(); }
  else { send_ack(c, false); }
}

// ── 串口命令 ──────────────────────────────────────────────────────────
static void do_serial_cmd(const String &s) {
  String c = s; c.trim();
  if (c == "s") {
    D_PRINTF("\n── %s ──\n", SUBSTAR_NAME);
    D_PRINTF("Battery: %.2f V\n", read_battery());
    D_PRINTF("WiFi: %s  RSSI=%d\n",
             wifi_ok ? "connected" : "disconnected",
             wifi_ok ? WiFi.RSSI() : 0);
    D_PRINTF("TCP cmd=%c aud=%c\n", cmd_ok?'Y':'N', aud_ok?'Y':'N');
    D_PRINTF("Photos: %lu  Free heap: %u KB\n", photo_cnt, ESP.getFreeHeap()/1024);
    D_PRINTLN("── End ──\n");
  }
  else if (c == "t") {
    // 手动触发 SSTV
    camera_fb_t *fb = take_photo();
    if (!fb) { D_PRINTLN("capture FAIL"); return; }
    if (fb->format != PIXFORMAT_RGB565) { D_PRINTLN("need RGB565"); esp_camera_fb_return(fb); return; }

    if (!aud_ok) {
      if (!tcp_aud.connect(WiFi.gatewayIP(), WIFI_TCP_AUD_PORT, 3000)) {
        D_PRINTLN("TCP aud FAIL"); esp_camera_fb_return(fb); return;
      }
      aud_ok = true;
    }

    D_PRINTLN("[SSTV] start (~36s)...");
    sstv_set_framebuffer(fb->buf, fb->width, fb->height);
    sstv_encode_start();
    uint32_t t0 = millis();
    sstv_process();
    uint32_t dt = millis() - t0;

    uint8_t end[4] = {0xFF,0xFF,0xFF,0xFF};
    tcp_aud.write(end, 4);
    tcp_aud.flush();

    if (cmd_ok) {
      JsonDocument meta;
      meta["type"] = "sstv_done";
      meta["id"]   = SUBSTAR_ID;
      meta["duration_ms"] = dt;
      String js; serializeJson(meta, js);
      tcp_cmd.println(js);
    }

    D_PRINTF("[SSTV] done %lums\n", dt);

    esp_camera_fb_return(fb);
  }
  else if (c == "c") {
    camera_fb_t *fb = take_photo();
    if (fb) { save_photo(fb); esp_camera_fb_return(fb); }
  }
  else if (c == "w") {
    if (tcp_cmd.connected()) tcp_cmd.stop();
    if (tcp_aud.connected()) tcp_aud.stop();
    cmd_ok = aud_ok = false;
    connect_wifi();
    connect_tcp();
  }
  else {
    D_PRINTLN("s=status  t=sstv  c=capture  w=reconnect");
  }
}

// ── Setup ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(DEBUG_BAUD);
  delay(200);

  D_PRINTF("\n╔══════════════════════════════════════╗\n");
  D_PRINTF("║  Sub-Star %s  —  XIAO ESP32S3    ║\n", SUBSTAR_NAME);
  D_PRINTF("║  Camera + SSTV + WiFi               ║\n");
  D_PRINTF("╚══════════════════════════════════════╝\n");
  D_PRINTF("[SYS] PSRAM: %d KB  Free: %d KB\n",
           ESP.getPsramSize()/1024, ESP.getFreeHeap()/1024);

  // 1. LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);  // 亮=启动中

  // 2. 电池
  D_PRINTF("[SYS] Battery: %.2f V\n", read_battery());

  // 3. 摄像头
  if (!init_camera()) { D_PRINTLN("[SYS] CAM FAIL"); }
  D_PRINTLN("[SYS] Camera OK");

  // 4. TF 卡 (可选)
  init_tf();

  // 5. SSTV 编码器
  if (!sstv_init()) { D_PRINTLN("[SYS] SSTV FAIL"); }
  sstv_set_output_cb(on_sstv_pcm);
  D_PRINTLN("[SYS] SSTV OK");

  // 6. WiFi + TCP
  connect_wifi();
  connect_tcp();

  D_PRINTLN("\n[SYS] Ready. 's'=status 't'=sstv 'c'=capture 'w'=reconnect\n");
  digitalWrite(LED_BUILTIN, LOW);  // 灭=就绪
}

// ── Loop ──────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  static unsigned long last_r  = 0;
  static unsigned long last_led = 0;
  static String serial_buf = "";

  // 1. WiFi 重连
  if (!wifi_ok && now - last_r > WIFI_RETRY_MS) {
    last_r = now; connect_wifi(); if (wifi_ok) connect_tcp();
  }

  // 2. TCP 重连
  if (wifi_ok && (!cmd_ok || !aud_ok) && now - last_r > TCP_RECONNECT_MS) {
    last_r = now; connect_tcp();
  }

  // 3. 心跳 (1Hz)
  if (cmd_ok && now - last_hb_ms >= TCP_HEARTBEAT_MS) {
    last_hb_ms = now; send_hb();
  }

  // 4. 读 TCP 命令
  if (cmd_ok && tcp_cmd.connected()) {
    static char buf[512]; static size_t pos = 0;
    while (tcp_cmd.available()) {
      char c = tcp_cmd.read();
      if (c == '\n') { buf[pos]=0; if(pos>0) handle_cmd(buf); pos=0; }
      else if (c != '\r' && pos < 511) { buf[pos++] = c; }
    }
  }

  // 5. 串口命令
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (serial_buf.length() > 0) { do_serial_cmd(serial_buf); serial_buf = ""; }
    } else { serial_buf += c; }
  }

  // 6. LED (有 WiFi 慢闪, 无 WiFi 快闪)
  if (now - last_led >= (wifi_ok ? 1000u : 200u)) {
    last_led = now;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  delay(10);
}
