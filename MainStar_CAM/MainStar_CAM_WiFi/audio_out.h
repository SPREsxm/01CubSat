//=============================================================================
//  audio_out.h — LEDC PCM 音频继电器 (极简版)
//
//  从 TCP 8001 收原始 PCM → 环形缓冲区 → 40kHz ISR → LEDC PWM → SA818S
//
//  Companion_SSTV_WiFi_Test 协议:
//    [4B: total_len=0][raw PCM bytes ...][4B: 0xFFFFFFFF end marker]
//    主星只需提取 raw PCM 推入缓冲区，忽略头尾
//
//  为防 0xFFFFFFFF 被当作 PCM 激活时产生尖峰噪声，audio_push 会在
//  上游层 (comm_wifi.cpp → on_audio) 处理 — 这里只做纯缓冲。
//=============================================================================
#ifndef AUDIO_OUT_H
#define AUDIO_OUT_H

#include <Arduino.h>
#include "config.h"

#define AUDIO_IDLE     0
#define AUDIO_PLAYING  1

// 256KB → ~6.4秒 @ 40kHz (够 SSTV pre-buffer)
#define AUDIO_BUF_SIZE (256UL * 1024UL)

bool     audio_init();
void     audio_start();
void     audio_stop();
size_t   audio_push(const uint8_t *data, size_t len);
uint8_t  audio_state();
uint32_t audio_played();
bool     audio_ready();   // ≥100ms buffer

#endif
