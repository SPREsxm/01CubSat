//=============================================================================
//  audio_out.h — LEDC PWM DDS 音频输出到 SA818S MIC_IN
//
//  原理: 硬件定时器 (8MHz) → ISR 读取 PCM 样本 → LEDC PWM (200kHz, 8-bit)
//  PCM 数据由伴星通过 WiFi TCP 8001 传入，主星缓冲后以 40kHz 采样率播放
//
//  参考: Doc/SSTV-Solution (sin256.h, DDS phase accumulator)
//=============================================================================
#ifndef AUDIO_OUT_H
#define AUDIO_OUT_H

#include <Arduino.h>
#include "config.h"

// ── Audio Playback State ───────────────────────────────────────────────
#define AUDIO_IDLE            0
#define AUDIO_PLAYING         1
#define AUDIO_ERROR           2

// ── PCM Ring Buffer ────────────────────────────────────────────────────
// 40kHz × 36s Robot36 ≈ 1,440,000 字节 → PSRAM 足够 (ESP32-S3 有 8MB)
#define AUDIO_BUFFER_MAX      ((size_t)(1536UL * 1024UL))  // 1.5MB = 1,572,864 bytes
#define AUDIO_SAMPLE_RATE     40000                  // 40kHz 采样率

// ── API ────────────────────────────────────────────────────────────────

// Initialize LEDC PWM + hardware timer for audio output
bool audio_init();

// Start audio playback (called before SSTV TX)
// Resets buffer pointers, enables timer ISR
void audio_playback_start();

// Stop audio playback (called after SSTV TX complete)
// Disables timer ISR, sets PWM output to 0
void audio_playback_stop();

// Push PCM sample data into ring buffer (called from WiFi audio callback)
// Returns bytes actually buffered (may be less if buffer near full)
size_t audio_push_samples(const uint8_t *pcm_data, size_t len);

// Check if buffer has enough data to start playback
bool audio_buffer_ready();

// Get current playback state
uint8_t audio_get_state();

// Get buffer usage percentage (0-100)
float audio_buffer_usage();

// Get number of samples played so far
uint32_t audio_samples_played();

// Reset buffer (abort current playback)
void audio_buffer_reset();

#endif  // AUDIO_OUT_H
