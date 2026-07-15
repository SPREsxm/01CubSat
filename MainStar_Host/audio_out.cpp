//=============================================================================
//  audio_out.cpp — LEDC PWM 音频输出实现
//
//  硬件定时器中断以 40kHz 频率触发，每次从环形缓冲区读一个 8-bit PCM 样本
//  写入 LEDC PWM 占空比。PCM 数据由 WiFi 回调 (comm_wifi.cpp) 推送。
//=============================================================================
#include "audio_out.h"

// ── Ring Buffer (in PSRAM) ─────────────────────────────────────────────
static uint8_t *audio_buffer = nullptr;
static volatile size_t  buf_head = 0;   // ISR 读取位置
static volatile size_t  buf_tail = 0;   // 写入位置
static volatile size_t  buf_count = 0;  // 当前缓冲样本数
static volatile uint8_t audio_state = AUDIO_IDLE;
static volatile uint32_t samples_played = 0;

static hw_timer_t *audio_timer = nullptr;

// ── Timer ISR ──────────────────────────────────────────────────────────
// 以 40kHz 触发 (每 25μs)，从缓冲区读取下一个样本输出到 LEDC PWM
void IRAM_ATTR audio_timer_isr() {
  if (audio_state != AUDIO_PLAYING) {
    ledcWrite(AUDIO_OUT_PIN, 0);  // 静音
    return;
  }

  if (buf_count > 0) {
    uint8_t sample = audio_buffer[buf_head];
    buf_head = (buf_head + 1) % AUDIO_BUFFER_MAX;
    buf_count--;

    ledcWrite(AUDIO_OUT_PIN, sample);
    samples_played++;
  } else {
    // Buffer underrun — 输出中点 (静音)
    ledcWrite(AUDIO_OUT_PIN, 128);
  }
}

// ── Public API ─────────────────────────────────────────────────────────

bool audio_init() {
  // Allocate ring buffer in PSRAM
  if (!audio_buffer) {
    audio_buffer = (uint8_t *)heap_caps_malloc(AUDIO_BUFFER_MAX,
                                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!audio_buffer) {
      // Fallback: try internal RAM (smaller)
      audio_buffer = (uint8_t *)malloc(AUDIO_BUFFER_MAX / 4);
      if (!audio_buffer) {
        DEBUG_PRINTLN(F("[AUDIO] Buffer allocation FAILED"));
        return false;
      }
      DEBUG_PRINTLN(F("[AUDIO] Using internal RAM (limited)"));
    } else {
      DEBUG_PRINTF("[AUDIO] PSRAM buffer: %.1f MB\n",
                   AUDIO_BUFFER_MAX / (1024.0f * 1024.0f));
    }
  }

  // Configure LEDC PWM for audio output
  if (!ledcAttach(AUDIO_OUT_PIN, AUDIO_LEDC_FREQ, AUDIO_LEDC_RES)) {
    DEBUG_PRINTLN(F("[AUDIO] LEDC attach FAILED"));
    return false;
  }
  ledcWrite(AUDIO_OUT_PIN, 0);  // Start silent

  // Configure hardware timer for sample pacing
  // TIMER_BASE_HZ = 8MHz, SAMPLE_TICKS = 200 → 40kHz
  audio_timer = timerBegin(AUDIO_TIMER_BASE);
  if (!audio_timer) {
    DEBUG_PRINTLN(F("[AUDIO] Timer init FAILED"));
    return false;
  }
  timerAttachInterrupt(audio_timer, &audio_timer_isr);
  timerAlarm(audio_timer, AUDIO_SAMPLE_TICKS, true, 0);
  // Timer starts PAUSED — see audio_playback_start()

  DEBUG_PRINTF("[AUDIO] Ready: LEDC PWM 200kHz/8bit, Timer 40kHz\n");
  return true;
}

void audio_playback_start() {
  buf_head = 0;
  buf_tail = 0;
  buf_count = 0;
  samples_played = 0;
  ledcWrite(AUDIO_OUT_PIN, 0);

  audio_state = AUDIO_PLAYING;
  timerStart(audio_timer);
  DEBUG_PRINTLN(F("[AUDIO] Playback started"));
}

void audio_playback_stop() {
  audio_state = AUDIO_IDLE;
  timerStop(audio_timer);
  ledcWrite(AUDIO_OUT_PIN, 0);

  DEBUG_PRINTF("[AUDIO] Playback stopped: %u samples played\n", samples_played);
}

size_t audio_push_samples(const uint8_t *pcm_data, size_t len) {
  if (!pcm_data || len == 0) return 0;
  if (!audio_buffer) return 0;

  size_t written = 0;
  for (size_t i = 0; i < len; i++) {
    // Check if buffer is full
    if (buf_count >= AUDIO_BUFFER_MAX - 1) {
      DEBUG_PRINTF("[AUDIO] Buffer full! Dropped %u bytes\n", len - i);
      break;
    }

    audio_buffer[buf_tail] = pcm_data[i];
    buf_tail = (buf_tail + 1) % AUDIO_BUFFER_MAX;
    buf_count++;
    written++;
  }

  return written;
}

bool audio_buffer_ready() {
  // At least 100ms of audio buffered before starting playback
  // 40000 samples/sec × 0.1 sec = 4000 samples
  return (buf_count >= 4000);
}

uint8_t audio_get_state() {
  return audio_state;
}

float audio_buffer_usage() {
  return (float)buf_count / (float)AUDIO_BUFFER_MAX * 100.0f;
}

uint32_t audio_samples_played() {
  return samples_played;
}

void audio_buffer_reset() {
  audio_state = AUDIO_IDLE;
  timerStop(audio_timer);
  ledcWrite(AUDIO_OUT_PIN, 0);
  buf_head = 0;
  buf_tail = 0;
  buf_count = 0;
  samples_played = 0;
}
