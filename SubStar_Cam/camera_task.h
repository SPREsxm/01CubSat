//=============================================================================
//  camera_task.h — OV3660 摄像头拍照 + TF 卡存储
//  XIAO ESP32S3 Sense, CAMERA_MODEL_XIAO_ESP32S3
//=============================================================================
#ifndef CAMERA_TASK_H
#define CAMERA_TASK_H

#include "config.h"
#include "esp_camera.h"

// ── Camera Init ────────────────────────────────────────────────────────
static bool camera_init() {
  camera_config_t cfg{};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0  = 15;  cfg.pin_d1  = 17;  cfg.pin_d2  = 18;  cfg.pin_d3  = 16;
  cfg.pin_d4  = 14;  cfg.pin_d5  = 12;  cfg.pin_d6  = 11;  cfg.pin_d7  = 48;
  cfg.pin_xclk     = 10;
  cfg.pin_pclk     = 13;
  cfg.pin_vsync    = 38;
  cfg.pin_href     = 47;
  cfg.pin_sccb_sda = 40;
  cfg.pin_sccb_scl = 39;
  cfg.pin_pwdn     = -1;
  cfg.pin_reset    = -1;
  cfg.xclk_freq_hz = CAM_XCLK_MHZ * 1000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = CAM_DEFAULT_RES;
  cfg.jpeg_quality = CAM_JPEG_QUALITY;
  cfg.fb_count     = CAM_FB_COUNT;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    D_PRINTF("[CAM] Init FAILED: 0x%x\n", err);
    return false;
  }

  // 关闭不需要的图像处理, 减少 CPU 占用
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_bpc(s, 0);
    s->set_wpc(s, 0);
    s->set_raw_gma(s, 0);
    s->set_lenc(s, 0);
    s->set_dcw(s, 0);
  }

  D_PRINTLN(F("[CAM] OV3660 ready (QVGA JPEG)"));
  return true;
}

// ── Capture Photo ──────────────────────────────────────────────────────
// Returns a camera_fb_t* that must be released with camera_return_fb()
// Returns nullptr on failure
static camera_fb_t* camera_capture() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    D_PRINTLN(F("[CAM] Capture FAILED"));
    return nullptr;
  }
  D_PRINTF("[CAM] Captured: %ux%u, %u bytes\n", fb->width, fb->height, fb->len);
  return fb;
}

static void camera_return_fb(camera_fb_t *fb) {
  if (fb) esp_camera_fb_return(fb);
}

// ── TF Card (SD_MMC) ───────────────────────────────────────────────────
#include <SD_MMC.h>

static bool tf_init() {
  if (!SD_MMC.begin()) {
    D_PRINTLN(F("[TF] SD_MMC mount FAILED"));
    return false;
  }
  uint32_t card_size = SD_MMC.cardSize() / (1024 * 1024);
  D_PRINTF("[TF] SD_MMC ready: %u MB\n", card_size);
  return true;
}

// Save JPEG frame buffer to TF card
static bool tf_save_jpeg(camera_fb_t *fb, uint16_t seq) {
  char path[32];
  snprintf(path, sizeof(path), "/img_%05u.jpg", seq);

  File file = SD_MMC.open(path, FILE_WRITE);
  if (!file) {
    D_PRINTF("[TF] Cannot open %s\n", path);
    return false;
  }
  file.write(fb->buf, fb->len);
  file.close();

  D_PRINTF("[TF] Saved %s (%u bytes)\n", path, fb->len);
  return true;
}

// Read JPEG file from TF card into buffer
static size_t tf_read_file(const char *path, uint8_t *buf, size_t max_len) {
  File file = SD_MMC.open(path, FILE_READ);
  if (!file) return 0;

  size_t len = file.size();
  if (len > max_len) {
    file.close();
    return 0;
  }
  file.read(buf, len);
  file.close();
  return len;
}

#endif  // CAMERA_TASK_H
