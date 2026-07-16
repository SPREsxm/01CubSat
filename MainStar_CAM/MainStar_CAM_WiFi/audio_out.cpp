//=============================================================================
//  audio_out.cpp — LEDC PCM 音频继电器实现
//
//  40kHz 定时器 ISR → 环形缓冲区 → ledcWrite(GPIO13) → SA818S MIC_IN
//
//  硬件接线 (可选，不加 SA818S 也行):
//    ESP32-CAM GPIO13 → 1kΩ → 10kΩ→GND → 100nF → SA818S MIC_IN
//    ESP32-CAM GPIO4  → SA818S PTT (LOW=TX, HIGH=RX via INPUT_PULLUP)
//=============================================================================
#include "audio_out.h"

static uint8_t   *buf = nullptr;
static volatile size_t  head = 0, tail = 0, cnt = 0;
static volatile uint8_t st = AUDIO_IDLE;
static volatile uint32_t total = 0;
static hw_timer_t *tim = nullptr;

void IRAM_ATTR audio_isr() {
  if (st != AUDIO_PLAYING) { ledcWrite(AUDIO_OUT_PIN, 0); return; }
  if (cnt > 0) {
    ledcWrite(AUDIO_OUT_PIN, buf[head]);
    head = (head + 1) % AUDIO_BUF_SIZE;
    cnt--; total++;
  } else {
    ledcWrite(AUDIO_OUT_PIN, 128); // 中点
  }
}

bool audio_init() {
  buf = (uint8_t*)heap_caps_malloc(AUDIO_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!buf) {
    buf = (uint8_t*)malloc(AUDIO_BUF_SIZE / 4);
    if (!buf) { DEBUG_PRINTLN("[AUDIO] malloc FAIL"); return false; }
    DEBUG_PRINTF("[AUDIO] DRAM fallback: %d KB\n", (int)(AUDIO_BUF_SIZE / 4096));
  } else {
    DEBUG_PRINTF("[AUDIO] PSRAM buffer: %d KB\n", (int)(AUDIO_BUF_SIZE / 1024));
  }

  if (!ledcAttach(AUDIO_OUT_PIN, AUDIO_LEDC_FREQ, AUDIO_LEDC_RES)) {
    DEBUG_PRINTLN("[AUDIO] ledcAttach FAIL"); return false;
  }
  ledcWrite(AUDIO_OUT_PIN, 0);

  tim = timerBegin(AUDIO_TIMER_BASE);
  if (!tim) { DEBUG_PRINTLN("[AUDIO] timerBegin FAIL"); return false; }
  timerAttachInterrupt(tim, &audio_isr);
  timerAlarm(tim, AUDIO_SAMPLE_TICKS, true, 0);
  timerStop(tim);

  DEBUG_PRINTLN("[AUDIO] OK");
  return true;
}

void audio_start() {
  head = tail = cnt = 0; total = 0;
  st = AUDIO_PLAYING;
  timerStart(tim);
  DEBUG_PRINTLN("[AUDIO] START");
}

void audio_stop() {
  st = AUDIO_IDLE;
  timerStop(tim);
  ledcWrite(AUDIO_OUT_PIN, 0);
  DEBUG_PRINTF("[AUDIO] STOP  samples=%u\n", (unsigned int)total);
}

size_t audio_push(const uint8_t *data, size_t len) {
  if (!data || !buf || st != AUDIO_PLAYING) return 0;
  size_t w = 0;
  for (size_t i = 0; i < len; i++) {
    if (cnt >= AUDIO_BUF_SIZE - 1) break;
    buf[tail] = data[i];
    tail = (tail + 1) % AUDIO_BUF_SIZE;
    cnt++; w++;
  }
  return w;
}

uint8_t  audio_state() { return st; }
uint32_t audio_played() { return total; }
bool     audio_ready()  { return cnt >= 4000; }
