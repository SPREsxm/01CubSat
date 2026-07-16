//=============================================================================
//  sstv_encoder.h — Robot36 SSTV 编码器 (JPEG→YUV→PCM 音频)
//
//  参考: Doc/SSTV-Solution — DDS 直接数字合成 + 256 项正弦表
//  编码在 XIAO ESP32S3 内存中完成，PCM 数据通过 WiFi TCP 8001 发送到主星
//  主星负责 LEDC PWM 输出到 SA818S
//
//  Robot36 协议:
//    VIS code 8, 320×240 pixels
//    SYNC: 1200Hz / 9ms
//    SYNC PORCH: 1500Hz / 3ms
//    Y scan: 1500-2300Hz / 88ms (320 pixels)
//    C gap: 1500/2300Hz alternating / 4.5ms
//    C porch: 1900Hz / 1.5ms
//    C scan: 1500-2300Hz / 44ms (320 pixels, even=Cr odd=Cb)
//    Total: ~36 seconds
//=============================================================================
#ifndef SSTV_ENCODER_H
#define SSTV_ENCODER_H

#include <Arduino.h>
#include "config.h"

// ── SSTV State Machine ─────────────────────────────────────────────────
#define SSTV_STATE_IDLE      0
#define SSTV_STATE_ENCODING  1
#define SSTV_STATE_DONE      2
#define SSTV_STATE_ERROR     3

// ── Generated PCM buffer ───────────────────────────────────────────────
// Robot36: ~40kHz × 36.4s ≈ 1,456,000 samples → fits in 8MB PSRAM
// We use a smaller buffer with streaming to reduce latency
#define SSTV_PCM_BUFFER_SIZE   (512 * 1024)  // 512KB chunk

// ── Callback for PCM data output ───────────────────────────────────────
// Called when a buffer of PCM data is ready to send over WiFi
typedef void (*sstv_output_cb_t)(const uint8_t *pcm, size_t len);

// ── API ────────────────────────────────────────────────────────────────

// Initialize SSTV encoder
bool sstv_init();

// Set output callback (called when each PCM chunk is ready)
void sstv_set_output_cb(sstv_output_cb_t cb);

// Set JPEG image data for SSTV encoding
// Expects JPEG data in memory (from camera framebuffer or TF card)
bool sstv_set_image(const uint8_t *jpeg_data, size_t jpeg_len);

// Set RGB565 framebuffer directly for SSTV encoding (preferred over JPEG)
// Used with camera framebuffer in PIXFORMAT_RGB565 mode
bool sstv_set_framebuffer(uint8_t *fb, uint16_t w, uint16_t h);

// Start SSTV encoding process (non-blocking)
// Call sstv_process() regularly to advance
bool sstv_encode_start();

// Process SSTV encoding (call in loop or as task)
// Returns current state
uint8_t sstv_process();

// Get current encoding progress (0.0 - 1.0)
float sstv_progress();

// Abort encoding
void sstv_abort();

// Generate Robot36 SSTV PCM data synchronously (blocking!) from JPEG
// PCM stored in provided buffer, returns total samples written
// buffer must be at least ~1.5MB for full Robot36 at 40kHz
size_t sstv_encode_sync(const uint8_t *jpeg_data, size_t jpeg_len,
                        uint8_t *pcm_buffer, size_t pcm_max);

#endif  // SSTV_ENCODER_H
