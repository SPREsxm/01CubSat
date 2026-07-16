//=============================================================================
//  sstv_encoder.cpp — Robot36 SSTV 编码器实现
//
//  BT.601 YUV 转换系数 (8-bit 定点):
//    Y  = ( 77*R + 150*G +  29*B) >> 8
//    Cb = ((-43*R -  85*G + 128*B) >> 8) + 128
//    Cr = ((128*R - 107*G -  21*B) >> 8) + 128
//
//  DDS 频率字: FTW = freq * (2^32 / Fsample)
//  使用 PCW 高 8 位索引 SinTableX (256 项)
//=============================================================================
#include "sstv_encoder.h"
// JPEGDecoder not needed — we use sstv_set_framebuffer() for camera RGB565

// ── Sine Table (from Doc/SSTV-Solution/sin256.h, -4.4dB level) ────────
// Using SinTableH for full amplitude
static const uint8_t SIN_TABLE[256] = {
  127,131,134,137,140,143,146,149,152,155,158,161,164,167,170,173,
  176,179,182,185,187,190,193,195,198,201,203,206,208,210,213,215,
  217,219,222,224,226,228,230,231,233,235,236,238,240,241,242,244,
  245,246,247,248,249,250,251,251,252,253,253,254,254,254,254,254,
  255,254,254,254,254,254,253,253,252,251,251,250,249,248,247,246,
  245,244,242,241,240,238,236,235,233,231,230,228,226,224,222,219,
  217,215,213,210,208,206,203,201,198,195,193,190,187,185,182,179,
  176,173,170,167,164,161,158,155,152,149,146,143,140,137,134,131,
  127,124,121,118,115,112,109,106,103,100, 97, 94, 91, 88, 85, 82,
   79, 76, 73, 70, 68, 65, 62, 60, 57, 54, 52, 49, 47, 45, 42, 40,
   38, 36, 33, 31, 29, 27, 25, 24, 22, 20, 19, 17, 15, 14, 13, 11,
   10,  9,  8,  7,  6,  5,  4,  4,  3,  2,  2,  1,  1,  1,  1,  1,
    0,  1,  1,  1,  1,  1,  2,  2,  3,  4,  4,  5,  6,  7,  8,  9,
   10, 11, 13, 14, 15, 17, 19, 20, 22, 24, 25, 27, 29, 31, 33, 36,
   38, 40, 42, 45, 47, 49, 52, 54, 57, 60, 62, 65, 68, 70, 73, 76,
   79, 82, 85, 88, 91, 94, 97,100,103,106,109,112,115,118,121,124
};

// ── DDS Frequency Tuning Words ─────────────────────────────────────────
// FTW = freq * (2^32 / 40000)
#define FTOFTW        (4294967295.0 / 40000.0)
#define FTW_1100_HZ   ((uint32_t)(1100.0 * FTOFTW))
#define FTW_1200_HZ   ((uint32_t)(1200.0 * FTOFTW))
#define FTW_1300_HZ   ((uint32_t)(1300.0 * FTOFTW))
#define FTW_1500_HZ   ((uint32_t)(1500.0 * FTOFTW))
#define FTW_1900_HZ   ((uint32_t)(1900.0 * FTOFTW))
#define FTW_2300_HZ   ((uint32_t)(2300.0 * FTOFTW))

// ── SSTV Timing (ms) ───────────────────────────────────────────────────
#define SYNC_MS            9.0f
#define SYNC_PORCH_MS      3.0f
#define Y_SCAN_MS          88.0f
#define C_GAP_MS           4.5f
#define C_PORCH_MS         1.5f
#define C_SCAN_MS          44.0f
#define VIS_BIT_MS         30.0f
#define HEADER_TONE_MS     100.0f     // 300ms for 1900 in header
#define HEADER_BREAK_MS    10.0f
#define FOOTER_TONE_MS     100.0f

// Sample period (ms)
#define TS                  (1.0f / 40.0f)  // 0.025ms per sample

// ── Global State ───────────────────────────────────────────────────────
static uint8_t  *g_fb = nullptr;          // Camera framebuffer (RGB565)
static uint16_t  g_width = 0;
static uint16_t  g_height = 0;

static sstv_output_cb_t output_cb = nullptr;
static uint8_t  *pcm_chunk = nullptr;    // Allocated in PSRAM by sstv_init()
static size_t   pcm_pos = 0;
static uint8_t  encode_state = SSTV_STATE_IDLE;

static uint32_t pcw = 0;        // Phase accumulator
static uint32_t ftw = 0;        // Frequency tuning word
static double   sstv_time = 0;  // Elapsed time (ms)
static double   sstv_next = 0;  // Next event time (ms)
static uint16_t raster_x = 0;
static uint16_t raster_y = 0;
static uint8_t  sstv_seq = 0;
static uint8_t  vis_sr = 0;
static uint8_t  vis_parity = 0;
static uint8_t  hdr_ptr = 0;
static bool     encoding_active = false;

// ── RGB565 → RGB888 ────────────────────────────────────────────────────
static inline uint8_t rgb565_r(uint16_t p) { return ((p >> 11) & 0x1F) << 3; }
static inline uint8_t rgb565_g(uint16_t p) { return ((p >> 5)  & 0x3F) << 2; }
static inline uint8_t rgb565_b(uint16_t p) { return (p & 0x1F) << 3; }

static uint16_t get_pixel(uint16_t x, uint16_t y) {
  if (!g_fb || x >= g_width || y >= g_height) return 0;
  size_t idx = ((size_t)y * g_width + x) * 2;
  return ((uint16_t)g_fb[idx] << 8) | g_fb[idx + 1];
}

// ── BT.601 RGB → YCbCr ────────────────────────────────────────────────
static inline uint8_t rgb_to_y(uint8_t r, uint8_t g, uint8_t b) {
  int y = (77 * (int)r + 150 * (int)g + 29 * (int)b) >> 8;
  return (uint8_t)constrain(y, 0, 255);
}

static inline uint8_t rgb_to_cb(uint8_t r, uint8_t g, uint8_t b) {
  int cb = 128 + ((-43 * (int)r - 85 * (int)g + 128 * (int)b) >> 8);
  return (uint8_t)constrain(cb, 0, 255);
}

static inline uint8_t rgb_to_cr(uint8_t r, uint8_t g, uint8_t b) {
  int cr = 128 + ((128 * (int)r - 107 * (int)g - 21 * (int)b) >> 8);
  return (uint8_t)constrain(cr, 0, 255);
}

// Get Robot36 pixel value: luminance (Y) or chrominance (Cr/Cb)
static uint8_t get_robot36_pixel(uint16_t x, uint16_t y, bool chroma) {
  uint16_t p = get_pixel(x, y);
  uint8_t r = rgb565_r(p);
  uint8_t g = rgb565_g(p);
  uint8_t b = rgb565_b(p);

  if (!chroma) return rgb_to_y(r, g, b);

  // Even lines → Cr (R-Y), Odd lines → Cb (B-Y)
  if ((y & 1) == 0) return rgb_to_cr(r, g, b);
  else              return rgb_to_cb(r, g, b);
}

// ── DDS Sample Generation ──────────────────────────────────────────────
static inline uint8_t dds_sample() {
  pcw += ftw;
  return SIN_TABLE[(pcw >> 24) & 0xFF];  // Top 8 bits index
}

static inline void set_tone(uint32_t tone_ftw) {
  ftw = tone_ftw;
}

static inline void set_tone_freq(float freq_hz) {
  ftw = (uint32_t)(freq_hz * FTOFTW);
}

// ── PCM Output ─────────────────────────────────────────────────────────
static void flush_pcm_chunk() {
  if (pcm_pos > 0 && output_cb) {
    output_cb(pcm_chunk, pcm_pos);
    pcm_pos = 0;
  }
}

static inline void emit_sample() {
  uint8_t s = dds_sample();
  pcm_chunk[pcm_pos++] = s;

  if (pcm_pos >= SSTV_PCM_BUFFER_SIZE) {
    flush_pcm_chunk();
  }
}

// Emit samples for a duration (in ms)
static void emit_for_ms(double duration_ms) {
  double end_time = sstv_time + duration_ms;
  while (sstv_time < end_time) {
    emit_sample();
    sstv_time += TS;
  }
}

// ── SSTV Sequence Steps ────────────────────────────────────────────────
// Robot36 VIS code: 8 bits, LSB first, 1100Hz=0, 1300Hz=1
static void sstv_send_vis() {
  vis_sr = SSTV_VIS_CODE;  // 8 = 0b00001000
  vis_parity = 0;
  for (int i = 0; i < 7; i++) {
    if (vis_sr & 0x01) {
      vis_parity ^= 1;
      set_tone(FTW_1300_HZ);
    } else {
      set_tone(FTW_1100_HZ);
    }
    vis_sr >>= 1;
    emit_for_ms(VIS_BIT_MS);
  }
  // Parity bit
  set_tone(vis_parity ? FTW_1300_HZ : FTW_1100_HZ);
  emit_for_ms(VIS_BIT_MS);
  // Stop bit
  set_tone(FTW_1200_HZ);
  emit_for_ms(VIS_BIT_MS);
}

// Scan one line: luminance (Y) or chrominance (Cr/Cb)
static void sstv_scan_line(bool chroma, double pixel_time_us,
                           uint16_t width, uint16_t y) {
  for (uint16_t x = 0; x < width; x++) {
    uint8_t val = get_robot36_pixel(x, y, chroma);
    // Map 0-255 → 1500-2300 Hz
    float freq = 1500.0f + (val / 255.0f) * 800.0f;
    set_tone_freq(freq);
    double end = sstv_time + pixel_time_us / 1000.0;
    while (sstv_time < end) {
      emit_sample();
      sstv_time += TS;
    }
  }
}

// ── Public API ─────────────────────────────────────────────────────────

bool sstv_init() {
  // Allocate PCM chunk buffer in PSRAM (512KB in DRAM overflows XIAO's 320KB)
  if (!pcm_chunk) {
    pcm_chunk = (uint8_t *)heap_caps_malloc(SSTV_PCM_BUFFER_SIZE,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcm_chunk) {
      // Fallback: half size in internal RAM
      D_PRINTLN("[SSTV] PSRAM alloc failed, falling back to IRAM (half size)");
      pcm_chunk = (uint8_t *)malloc(SSTV_PCM_BUFFER_SIZE / 2);
    }
    if (!pcm_chunk) {
      D_PRINTLN("[SSTV] PCM buffer alloc FAILED");
      return false;
    }
  }
  D_PRINTF("[SSTV] PCM buffer: %u KB in %s\n",
           SSTV_PCM_BUFFER_SIZE / 1024,
           esp_ptr_external_ram(pcm_chunk) ? "PSRAM" : "IRAM");
  return true;
}

void sstv_set_output_cb(sstv_output_cb_t cb) {
  output_cb = cb;
}

bool sstv_set_image(const uint8_t *jpeg_data, size_t jpeg_len) {
  // Decode JPEG to RGB565 framebuffer
  // For simplicity, we use the camera's RGB565 framebuffer directly
  // set_image_from_framebuffer() is preferred
  D_PRINTLN("[SSTV] Use sstv_set_framebuffer() for camera RGB565 data");
  return false;
}

// Direct framebuffer access (RGB565, from camera)
bool sstv_set_framebuffer(uint8_t *fb, uint16_t w, uint16_t h) {
  if (!fb || w == 0 || h == 0) return false;
  g_fb = fb;
  g_width = w;
  g_height = h;
  return true;
}

bool sstv_encode_start() {
  if (!g_fb) {
    D_PRINTLN("[SSTV] No image data set!");
    return false;
  }

  // Reset state
  pcw = 0;
  ftw = 0;
  sstv_time = 0;
  sstv_next = 0;
  raster_x = 0;
  raster_y = 0;
  sstv_seq = 0;
  pcm_pos = 0;
  encoding_active = true;
  encode_state = SSTV_STATE_ENCODING;

  return true;
}

uint8_t sstv_process() {
  if (!encoding_active || encode_state != SSTV_STATE_ENCODING)
    return encode_state;

  // This is designed to run synchronously (blocking) for simplicity
  // The full Robot36 encode takes ~36 seconds of real-time audio
  // We mark it as "encoding" and the caller runs it as a task

  // ── Step 1: Leader tone ──
  set_tone(FTW_1900_HZ);
  emit_for_ms(300.0f);

  set_tone(FTW_1200_HZ);
  emit_for_ms(10.0f);

  set_tone(FTW_1900_HZ);
  emit_for_ms(300.0f);

  set_tone(FTW_1200_HZ);
  emit_for_ms(30.0f);  // VIS start bit

  // ── Step 2: VIS code ──
  sstv_send_vis();

  // ── Step 3: Robot36 frame scan (240 lines, Y+C per line) ──
  // Correct Robot36 per-line sequence:
  //   SYNC(1200Hz,9ms) → PORCH(1500Hz,3ms) → Y_SCAN(88ms,320px)
  //   → GAP(1500/2300Hz alt,4.5ms) → C_PORCH(1900Hz,1.5ms) → C_SCAN(44ms,320px)
  // Y and C are interleaved per line (NOT all Y then all C)
  double y_pixel_us = (Y_SCAN_MS * 1000.0) / g_width;
  double c_pixel_us = (C_SCAN_MS * 1000.0) / g_width;

  for (uint16_t line = 0; line < g_height; line++) {
    // ── Sync pulse ──
    set_tone(FTW_1200_HZ);
    emit_for_ms(SYNC_MS);

    // ── Sync porch ──
    set_tone(FTW_1500_HZ);
    emit_for_ms(SYNC_PORCH_MS);

    // ── Y luminance scan (88ms, 320px) ──
    sstv_scan_line(false, y_pixel_us, g_width, line);

    // ── Chroma gap (1500Hz even lines, 2300Hz odd lines) ──
    set_tone((line & 1) ? FTW_2300_HZ : FTW_1500_HZ);
    emit_for_ms(C_GAP_MS);

    // ── Chroma porch ──
    set_tone(FTW_1900_HZ);
    emit_for_ms(C_PORCH_MS);

    // ── C chrominance scan (44ms, 320px, even=Cr odd=Cb) ──
    sstv_scan_line(true, c_pixel_us, g_width, line);
  }

  // ── Step 5: Footer ──
  set_tone(FTW_1500_HZ);
  emit_for_ms(200.0f);

  set_tone(FTW_1900_HZ);
  emit_for_ms(100.0f);

  set_tone(FTW_1500_HZ);
  emit_for_ms(100.0f);

  set_tone(FTW_1900_HZ);
  emit_for_ms(100.0f);

  set_tone(FTW_1500_HZ);
  emit_for_ms(100.0f);

  // Flush remaining PCM data
  flush_pcm_chunk();

  encoding_active = false;
  encode_state = SSTV_STATE_DONE;

  D_PRINTF("[SSTV] Encoding complete: %.1f ms, ~%u bytes PCM\n",
           sstv_time, (unsigned)(sstv_time / TS));

  return encode_state;
}

float sstv_progress() {
  // Total Robot36 time ≈ 36.4 seconds = 36400 ms
  return constrain(sstv_time / 36400.0f, 0.0f, 1.0f);
}

void sstv_abort() {
  encoding_active = false;
  encode_state = SSTV_STATE_IDLE;
  pcm_pos = 0;
  flush_pcm_chunk();
  D_PRINTLN("[SSTV] Encoding aborted");
}

// ── Synchronous encode (all-in-one) ────────────────────────────────────
size_t sstv_encode_sync(const uint8_t *jpeg_data, size_t jpeg_len,
                        uint8_t *pcm_buffer, size_t pcm_max) {
  (void)jpeg_data;
  (void)jpeg_len;
  (void)pcm_buffer;
  (void)pcm_max;

  D_PRINTLN("[SSTV] sstv_encode_sync: use sstv_process() for framebuffer encoding");
  return 0;
}
