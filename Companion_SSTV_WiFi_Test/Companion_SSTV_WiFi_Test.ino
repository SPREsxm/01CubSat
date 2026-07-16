//=============================================================================
// Companion_SSTV_WiFi_Test.ino — 伴星 XIAO ESP32S3 Sense
//
// 工作流: 拍照 → SSTV Robot36 编码(PCM) → WiFi TCP 8001 → 主星
//
// 接线: 无需外接 SA818, 仅 XIAO 板本身
//
// Arduino IDE 设置:
//   开发板: XIAO_ESP32S3
//   PSRAM: OPI PSRAM
//   USB CDC On Boot: Enabled
//   Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
//=============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "sstv_encoder.h"
#include "config.h"

// ── OV3660 摄像头 (XIAO S3 Sense 板载 FPC) ──
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

// ── WiFi ──
#define WIFI_SSID      "CubeSat-Main"
#define WIFI_PASSWORD  "cubesat2024"
#define TCP_PORT       8001

// ── 全局 ──
static WiFiClient tcpClient;
static camera_fb_t *g_fb = nullptr;

// ── WiFi 输出回调: 每 512KB PCM 块通过 TCP 发送 ──
void wifiSendCallback(const uint8_t *pcm, size_t len) {
  if (!tcpClient.connected()) {
    Serial.println("[ERR] TCP disconnected during send!");
    return;
  }
  size_t sent = 0;
  while (sent < len) {
    size_t n = tcpClient.write(pcm + sent, len - sent);
    if (n == 0) { Serial.println("[ERR] TCP write fail"); break; }
    sent += n;
  }
  Serial.printf("  Sent %u KB\n", sent / 1024);
}

// ── 摄像头 ──
bool initCamera() {
  camera_config_t config{};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;     // OV3660 10MHz
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;  // 320×240
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = 2;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (!psramFound()) Serial.println("[WARN] PSRAM not found!");

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) { Serial.printf("[FAIL] Camera: 0x%x\n", err); return false; }

  sensor_t *s = esp_camera_sensor_get();
  if (s) { s->set_vflip(s, 1); s->set_brightness(s, 1); s->set_saturation(s, -2); }
  return true;
}

// ── 拍照 + SSTV编码 + WiFi发送 ──
void doSSTV() {
  // 拍照
  Serial.print("Capture...");
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb || fb->format != PIXFORMAT_RGB565 || fb->width != 320 || fb->height != 240) {
    Serial.println("FAIL"); if (fb) esp_camera_fb_return(fb); return;
  }
  Serial.printf("OK %dx%d %uB\n", fb->width, fb->height, fb->len);

  // WiFi 连接主星 TCP 8001
  Serial.printf("TCP connect %s:%d...", WiFi.localIP().toString().c_str(), TCP_PORT);
  if (!tcpClient.connect(IPAddress(192,168,4,1), TCP_PORT)) {
    Serial.println("FAIL"); esp_camera_fb_return(fb); return;
  }
  Serial.println("OK");

  // 发送 4 字节 PCM 总长度占位 (SSTV 编码后再回填)
  // 先发送 0x00000000, 编码完成后会发送总长度
  uint8_t sizeHeader[4] = {0,0,0,0};
  tcpClient.write(sizeHeader, 4);

  // 初始化 SSTV 编码器
  sstv_init();
  sstv_set_output_cb(wifiSendCallback);
  sstv_set_framebuffer(fb->buf, fb->width, fb->height);

  // 开始编码 (~38s 阻塞)
  Serial.println("SSTV encoding (38s)...");
  unsigned long t0 = millis();
  sstv_encode_start();
  uint8_t state = sstv_process();

  unsigned long elapsed = millis() - t0;
  Serial.printf("SSTV done in %.1fs, state=%d\n", elapsed/1000.0, state);

  // 发送结束标记 (4字节长度=0 表示结束)
  uint8_t endMarker[4] = {0xFF,0xFF,0xFF,0xFF};
  tcpClient.write(endMarker, 4);
  tcpClient.flush();
  delay(100);
  tcpClient.stop();

  esp_camera_fb_return(fb);
  Serial.println("Done. Ready for next.\n");
}

// ── Setup ──
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Companion SSTV+WiFi ===");

  Serial.print("Camera...");
  if (!initCamera()) { Serial.println("FAIL"); while(1) delay(1000); }
  Serial.println("OK");

  Serial.print("WiFi STA...");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 30) { delay(500); Serial.print("."); retry++; }
  if (WiFi.status() != WL_CONNECTED) { Serial.println("FAIL"); while(1) delay(1000); }
  Serial.printf("OK IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());

  Serial.println("Ready. 't'=SSTV encode+send\n");
}

// ── Loop ──
void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 't' || c == 'T') doSSTV();
  }
  delay(10);
}
