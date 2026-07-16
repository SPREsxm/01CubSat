//=============================================================================
// XIAO_SSTV_SA818_Test.ino — XIAO ESP32S3 Sense 标准示例
//
// 功能: XIAO ESP32S3 Sense 拍照 → SSTV Robot36 编码 → SA818 433MHz UHF 发射
// 摄像头: 板载 OV3660 (FPC 排线连接, 3MP)
// 用法: 串口监视器(115200) 输 't' 触发, ~38秒后发射完成
//
// 接线:
//   XIAO D0 (GPIO1)  → SA818 PTT
//   XIAO D1 (GPIO2)  → SA818 MIC-IN (经RC滤波+隔直电容)
//   XIAO 3.3V        → SA818 PD, VCC
//   XIAO GND         → SA818 GND
//
// SA818 预配置 (USB-TTL, 9600bps, 只配一次, 掉电保存):
//   AT+DMOSETGROUP=0,433.0000,433.0000,0000,0,0004
//   AT+DMOSETVOLUME=8
//   AT+DMOSETFILTER=0,0
//
// Arduino IDE 设置:
//   开发板: XIAO_ESP32S3
//   PSRAM: OPI PSRAM
//   USB CDC On Boot: Enabled
//   Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
//=============================================================================
#include <Arduino.h>
#include "esp_camera.h"
#include <driver/ledc.h>
#include "sin256.h"

// ── SA818 ──
#define PTT_PIN         GPIO_NUM_1   // XIAO D0 → SA818 PTT (LOW=发射)
#define AUDIO_OUT_PIN   GPIO_NUM_2   // XIAO D1 → SA818 MIC-IN

// ── OV3660 摄像头引脚 (XIAO ESP32S3 Sense 板载 FPC) ──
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

// ── SSTV / DDS ──
#define TIMER_BASE_HZ 8000000UL
#define SAMPLE_TICKS 200
#define F_SAMPLE ((double)TIMER_BASE_HZ / (double)SAMPLE_TICKS)
#define FTOFTW (4294967295.0 / F_SAMPLE)

volatile uint32_t FTW = 0;
volatile uint32_t PCW = 0;
volatile uint32_t TFLAG = 0;
volatile uint32_t g_isr_cnt = 0;  // ISR 诊断计数器

#define FT_1100 (uint32_t)(1100 * FTOFTW)
#define FT_1200 (uint32_t)(1200 * FTOFTW)
#define FT_1300 (uint32_t)(1300 * FTOFTW)
#define FT_1500 (uint32_t)(1500 * FTOFTW)
#define FT_1900 (uint32_t)(1900 * FTOFTW)
#define FT_2300 (uint32_t)(2300 * FTOFTW)

#define TIME_PER_SAMPLE (1000.0 / F_SAMPLE)
#define IMG_WIDTH  320
#define IMG_HEIGHT 240

#define RGB565_BYTESWAP 1   // OV3660 字节序
#define RGB_SWAP_RB     0

static camera_fb_t *g_fb = nullptr;

class SSTV_config_t {
public:
  uint8_t vis_code;
  uint32_t width, height;
  float sync_time, sync_porch_time, y_scan_time, c_gap_time, c_porch_time, c_scan_time;
  float y_pixel_time, c_pixel_time;
  SSTV_config_t(uint8_t v) {
    vis_code = v;
    width = IMG_WIDTH; height = IMG_HEIGHT;
    sync_time = 9.0f; sync_porch_time = 3.0f;
    y_scan_time = 88.0f; c_gap_time = 4.5f;
    c_porch_time = 1.5f; c_scan_time = 44.0f;
    y_pixel_time = y_scan_time / (float)width;
    c_pixel_time = c_scan_time / (float)width;
  }
};
SSTV_config_t currentSSTV(8);
SSTV_config_t* currentSSTV_ptr = &currentSSTV;

volatile uint16_t rasterX = 0;
volatile uint16_t rasterY = 0;
volatile uint8_t  SSTVseq = 0;
double SSTVtime = 0, SSTVnext = 0;
uint8_t VISsr = 0, VISparity = 0, HEADERptr = 0;

static uint32_t SSTV_HEADER[] = {
  FT_2300, 100, FT_1500, 100, FT_2300, 100, FT_1500, 100,
  FT_1900, 300, FT_1200,  10, FT_1900, 300, FT_1200,  30,
  0, 0
};
static uint32_t SSTV_FOOTER[] = {
  FT_1500, 200, FT_1900, 100, FT_1500, 100, FT_1900, 100, FT_1500, 100,
  0, 0
};

volatile bool SSTV_RUNNING = false;
TaskHandle_t sampleHandlerHandle = nullptr;

// ── 前向声明 ──
void pttReceive();
void pttTransmit();

// ── ISR ──
void IRAM_ATTR audioISR() {
  PCW += FTW;
  TFLAG = 1;
  g_isr_cnt++;  // 诊断: 每 25us 递增 (40kHz)
}

// ── RGB565 helpers ──
inline uint8_t rgb565_r(uint16_t p) { return ((p >> 11) & 0x1F) << 3; }
inline uint8_t rgb565_g(uint16_t p) { return ((p >> 5)  & 0x3F) << 2; }
inline uint8_t rgb565_b(uint16_t p) { return (p & 0x1F) << 3; }

inline uint8_t getRGB(uint16_t x, uint16_t y, uint8_t channel) {
  if (!g_fb || x >= IMG_WIDTH || y >= IMG_HEIGHT) return 0;
  const uint8_t *buf = g_fb->buf;
  size_t idx = ((size_t)y * IMG_WIDTH + x) * 2;
  uint16_t p;
#if RGB565_BYTESWAP
  p = ((uint16_t)buf[idx] << 8) | (uint16_t)buf[idx + 1];
#else
  p = (uint16_t)buf[idx] | ((uint16_t)buf[idx + 1] << 8);
#endif
#if RGB_SWAP_RB
  switch (channel) { case 0: return rgb565_b(p); case 1: return rgb565_g(p); default: return rgb565_r(p); }
#else
  switch (channel) { case 0: return rgb565_r(p); case 1: return rgb565_g(p); default: return rgb565_b(p); }
#endif
}

// ── BT.601 RGB→YCbCr ──
inline uint8_t rgbToY(uint8_t r, uint8_t g, uint8_t b) {
  int y = (77 * (int)r + 150 * (int)g + 29 * (int)b) >> 8;
  return (uint8_t)constrain(y, 0, 255);
}
inline uint8_t rgbToCb(uint8_t r, uint8_t g, uint8_t b) {
  int cb = 128 + ((-43 * (int)r - 85 * (int)g + 128 * (int)b) >> 8);
  return (uint8_t)constrain(cb, 0, 255);
}
inline uint8_t rgbToCr(uint8_t r, uint8_t g, uint8_t b) {
  int cr = 128 + ((128 * (int)r - 107 * (int)g - 21 * (int)b) >> 8);
  return (uint8_t)constrain(cr, 0, 255);
}

inline uint8_t getRobot36Pixel(uint16_t x, uint16_t y, bool chroma) {
  uint8_t r = getRGB(x, y, 0), g = getRGB(x, y, 1), b = getRGB(x, y, 2);
  if (!chroma) return rgbToY(r, g, b);
  if ((y & 1) == 0) return rgbToCr(r, g, b);
  return rgbToCb(r, g, b);
}

// ── Camera (OV3660 on XIAO ESP32S3 Sense) ──
bool initCamera() {
  camera_config_t config{};

  // 注意: XIAO ESP32S3 Sense 的 OV3660 使用 LEDC_CHANNEL_0
  // (ESP32-CAM 用 LEDC_CHANNEL_1, S3 上两者都可但 Channel 0 更稳妥)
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

  // OV3660: 10MHz XCLK 更稳定 (WIRING.md 建议)
  config.xclk_freq_hz = 10000000;

  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;        // 320×240
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = psramFound() ? 2 : 1;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (!psramFound()) Serial.println("PSRAM not found!");

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) { Serial.printf("Camera fail: 0x%x\n", err); return false; }

  // OV3660 传感器参数
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);       // OV3660 在 XIAO Sense 上需要垂直翻转
    s->set_brightness(s, 1);  // OV3660 默认偏暗, +1
    s->set_saturation(s, -2); // 略微降饱和
    s->set_hmirror(s, 0);     // 不需要水平镜像
  }

  return true;
}

// ── SSTV 序列 ──
void sampleHandler(void *p) {
  while (1) {
    if (!TFLAG) { taskYIELD(); continue; }
    TFLAG = 0;

    int v = SinTableX[PCW >> 24];
    ledcWrite(AUDIO_OUT_PIN, v);

    SSTVtime += TIME_PER_SAMPLE;
    if (!SSTV_RUNNING || SSTVtime < SSTVnext) continue;

    switch (SSTVseq) {
      case 0:  // VIS_START
        SSTVtime = 0; HEADERptr = 0; VISparity = 0;
        VISsr = currentSSTV_ptr->vis_code;
        FTW = SSTV_HEADER[HEADERptr++];
        SSTVnext = (float)SSTV_HEADER[HEADERptr++];
        SSTVseq = 1; break;
      case 1:  // HEADER
        if (SSTV_HEADER[HEADERptr + 1] == 0) { SSTVseq = 2; HEADERptr = 0; }
        else { FTW = SSTV_HEADER[HEADERptr++]; SSTVnext += (float)SSTV_HEADER[HEADERptr++]; }
        break;
      case 2:  // VIS_CODE
        if (HEADERptr == 7) {
          HEADERptr = 0; FTW = (VISparity) ? FT_1100 : FT_1300;
          SSTVnext += 30.0; SSTVseq = 3;
        } else {
          if (VISsr & 0x01) { VISparity ^= 0x01; FTW = FT_1100; }
          else { FTW = FT_1300; }
          VISsr >>= 1; SSTVnext += 30.0; HEADERptr++;
        }
        break;
      case 3:  // VIS_STOP
        FTW = FT_1200; SSTVnext += 30.0; SSTVseq = 4; rasterX = 0; rasterY = 0;
        break;
      case 4:  // SYNC
        FTW = FT_1200; SSTVnext += currentSSTV_ptr->sync_time; SSTVseq = 5;
        break;
      case 5:  // SYNC_PORCH
        FTW = FT_1500; SSTVnext += currentSSTV_ptr->sync_porch_time; rasterX = 0; SSTVseq = 6;
        break;
      case 6:  // Y_SCAN
        if (rasterX == currentSSTV_ptr->width) { rasterX = 0; SSTVseq = 7; }
        else {
          uint8_t val = getRobot36Pixel(rasterX, rasterY, false);
          uint32_t f = map(val, 0, 255, 1500, 2300);
          FTW = (uint32_t)(FTOFTW * f); SSTVnext += currentSSTV_ptr->y_pixel_time; rasterX++;
        }
        break;
      case 7:  // C_GAP
        FTW = ((rasterY & 1) == 0) ? FT_1500 : FT_2300;
        SSTVnext += currentSSTV_ptr->c_gap_time; SSTVseq = 8;
        break;
      case 8:  // C_PORCH
        FTW = FT_1900; SSTVnext += currentSSTV_ptr->c_porch_time; rasterX = 0; SSTVseq = 9;
        break;
      case 9:  // C_SCAN
        if (rasterX == currentSSTV_ptr->width) {
          rasterX = 0; rasterY++;
          if (rasterY == currentSSTV_ptr->height) { SSTVseq = 10; HEADERptr = 0; }
          else { SSTVseq = 4; }
        } else {
          uint8_t val = getRobot36Pixel(rasterX, rasterY, true);
          uint32_t f = map(val, 0, 255, 1500, 2300);
          FTW = (uint32_t)(FTOFTW * f); SSTVnext += currentSSTV_ptr->c_pixel_time; rasterX++;
        }
        break;
      case 10:  // FOOTER
        if (SSTV_FOOTER[HEADERptr + 1] == 0) {
          SSTV_RUNNING = false; SSTVseq = 0; FTW = 0; PCW = 0;
          ledcWrite(AUDIO_OUT_PIN, 0);
        } else { FTW = SSTV_FOOTER[HEADERptr++]; SSTVnext += (float)SSTV_FOOTER[HEADERptr++]; }
        break;
    }
  }
}

// ── PTT ──
void pttReceive()  { pinMode(PTT_PIN, INPUT_PULLUP); }
void pttTransmit() { digitalWrite(PTT_PIN, LOW); pinMode(PTT_PIN, OUTPUT); }

// ── 高分辨率拍照 (双目测距用, OV3660 最高 2048x1536) ──
void doHiResCapture() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) { Serial.println("Sensor not available"); return; }

  // 临时切换到高分辨率
  s->set_framesize(s, FRAMESIZE_UXGA);  // UXGA = 1600x1200
  delay(100);

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Hi-res capture fail (not enough PSRAM?)");
  } else {
    Serial.printf("Hi-res: %dx%d, fmt=%d, %u bytes\n", fb->width, fb->height, (int)fb->format, fb->len);
    esp_camera_fb_return(fb);
  }

  // 切回 SSTV 分辨率
  s->set_framesize(s, FRAMESIZE_QVGA);  // 320x240
  Serial.println("Switched back to QVGA for SSTV");
}

// ── 拍照+SSTV发射 ──
void doImage() {
  if (SSTV_RUNNING) { Serial.println("SSTV busy"); return; }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb || fb->format != PIXFORMAT_RGB565 || fb->width != IMG_WIDTH || fb->height != IMG_HEIGHT) {
    Serial.println("Capture fail");
    if (fb) esp_camera_fb_return(fb);
    return;
  }

  g_fb = fb;
  Serial.printf("Captured %dx%d, starting SSTV...\n", fb->width, fb->height);

  pttTransmit();
  delay(300);

  SSTVtime = 0; SSTVnext = 0; SSTVseq = 0;
  rasterX = 0; rasterY = 0;
  VISsr = 0; VISparity = 0; HEADERptr = 0;
  FTW = 0; PCW = 0; TFLAG = 0;

  SSTV_RUNNING = true;
  vTaskResume(sampleHandlerHandle);

  while (SSTV_RUNNING) delay(100);

  vTaskSuspend(sampleHandlerHandle);
  ledcWrite(AUDIO_OUT_PIN, 0);
  delay(300);
  pttReceive();

  esp_camera_fb_return(fb);
  g_fb = nullptr;
  Serial.println("SSTV done.");
}

// ── Setup ──
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("XIAO Dual SSTV — Stereo Capture Test");
  Serial.println("Auto-start stereo capture in 3 seconds...");

  Serial.print("PTT init..."); pttReceive(); Serial.println("OK");

  Serial.print("Camera init...");
  if (!initCamera()) { Serial.println("FAIL"); while (1) delay(1000); }
  Serial.println("OK");

  Serial.print("Audio init...");
  // ── 硬件诊断: 纯GPIO方波 1kHz × 3秒 ──
  // 不依赖 LEDC/ISR/Task, 直接验证 GPIO→RC→SA818 链路
  Serial.println("\n\n=== HARDWARE AUDIO TEST ===");
  Serial.println("Sending 1kHz square wave via GPIO bit-bang for 3s...");
  Serial.println("Listen on walkie-talkie: you MUST hear a loud BEEP.");
  pinMode(AUDIO_OUT_PIN, OUTPUT);
  digitalWrite(AUDIO_OUT_PIN, LOW);

  pttTransmit();
  delay(300);

  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    digitalWrite(AUDIO_OUT_PIN, HIGH);
    delayMicroseconds(500);  // 1kHz
    digitalWrite(AUDIO_OUT_PIN, LOW);
    delayMicroseconds(500);
  }

  digitalWrite(AUDIO_OUT_PIN, LOW);
  delay(300);
  pttReceive();

  Serial.println("If you heard a BEEP: GPIO/RC/SA818 hardware OK → LEDC/ISR issue");
  Serial.println("If NO sound: check GPIO3→1kΩ→10kΩ→100nF→SA818 MIC_IN wiring");
  Serial.println("=== END TEST ===\n");

  // LEDC: 80MHz/(2×256)=156250Hz (200kHz 不可达, 除不尽)
  // 156kHz 载波仍远超音频带宽, RC 滤波后无差异
  if (!ledcAttach(AUDIO_OUT_PIN, 156250, 8)) {
    Serial.println("FAIL (ledcAttach)");
  } else {
    ledcWrite(AUDIO_OUT_PIN, 0);
    Serial.println("OK (156kHz)");
  }

  Serial.print("Timer init...");
  hw_timer_t* timer = timerBegin(TIMER_BASE_HZ);
  timerAttachInterrupt(timer, &audioISR);
  timerAlarm(timer, SAMPLE_TICKS, true, 0);
  Serial.println("OK");

  Serial.print("Task init...");
  // S3 双核, 任务放 Core 1, 优先级=1 防止死锁
  xTaskCreatePinnedToCore(sampleHandler, "SSTV", 4096, NULL, 1, &sampleHandlerHandle, 1);
  vTaskSuspend(sampleHandlerHandle);
  Serial.println("OK");

  Serial.println("Ready. Auto-start in 3s...\n");
}
// ── Dual Capture State ──
static int  g_capture_phase = 0;
static bool g_triggered = false;

// ── Loop ──
void loop() {
  if (!g_triggered) {
    delay(3000);
    g_triggered = true;
  }

  if (g_capture_phase == 0) {
    Serial.printf("[DIAG] ISR count before SSTV: %u (should be >0 = timer OK)\n", g_isr_cnt);
    delay(500);
    Serial.println("=== STEREO: Photo 1/2 (LEFT) ===");
    doImage();
    Serial.printf("[DIAG] ISR after photo1: %u\n", g_isr_cnt);
    Serial.println("Waiting 3s before photo 2...");
    g_capture_phase = 1;
    delay(3000);
  }
  else if (g_capture_phase == 1) {
    Serial.printf("[DIAG] ISR before photo2: %u\n", g_isr_cnt);
    Serial.println("=== STEREO: Photo 2/2 (RIGHT) ===");
    doImage();
    Serial.printf("[DIAG] ISR after photo2: %u\n", g_isr_cnt);
    Serial.println("=== STEREO CAPTURE COMPLETE ===");
    g_capture_phase = 2;
  }

  delay(1000);
}
