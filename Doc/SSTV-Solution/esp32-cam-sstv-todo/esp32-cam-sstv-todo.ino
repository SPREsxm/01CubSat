#include <Arduino.h>
#include "esp_camera.h"
#include <driver/ledc.h>
#include "sin256.h"

// ============================================================
// Pins for AI-Thinker ESP32-CAM + SA818S
// ============================================================
// SA818S PD: connect directly to 3V3                                              
#define PTT_PIN             2    // SA818S PTT (active LOW -> transmit)                                
#define AUDIO_OUT_PIN      13    // SSTV audio out to SA818S AF input              

// ============================================================
// Camera pins (AI-Thinker ESP32-CAM)
// ============================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ============================================================
// SSTV constants
// ============================================================
#define TIMER_BASE_HZ 8000000UL
#define SAMPLE_TICKS 200                 // 8MHz / 200 = 40000 Hz
#define F_SAMPLE ((double)TIMER_BASE_HZ / (double)SAMPLE_TICKS)
#define FTOFTW (4294967295.0 / F_SAMPLE)

volatile uint32_t FTW = 0;
volatile uint32_t PCW = 0;
volatile uint32_t TFLAG = 0;

#define FT_1100 (uint32_t)(1100 * FTOFTW)
#define FT_1200 (uint32_t)(1200 * FTOFTW)
#define FT_1300 (uint32_t)(1300 * FTOFTW)
#define FT_1500 (uint32_t)(1500 * FTOFTW)
#define FT_1900 (uint32_t)(1900 * FTOFTW)
#define FT_2300 (uint32_t)(2300 * FTOFTW)

#define TIME_PER_SAMPLE (1000.0 / F_SAMPLE)

// Robot36: 320x240
#define IMG_WIDTH  320
#define IMG_HEIGHT 240

// RGB565 decoding tweaks
#define RGB565_BYTESWAP 1   // 1 = p = (buf[idx] << 8) | buf[idx+1]
#define RGB_SWAP_RB     0   // 1 = swap red and blue channels

// ============================================================
// Camera framebuffer
// ============================================================
static camera_fb_t *g_fb = nullptr;

// ============================================================
// SSTV configuration
// ============================================================
class SSTV_config_t {
public:
  uint8_t vis_code;

  uint32_t width;
  uint32_t height;

  float sync_time;       // 9.0 ms
  float sync_porch_time; // 3.0 ms
  float y_scan_time;     // 88.0 ms
  float c_gap_time;      // 4.5 ms
  float c_porch_time;    // 1.5 ms
  float c_scan_time;     // 44.0 ms

  float y_pixel_time;
  float c_pixel_time;

  SSTV_config_t(uint8_t v) {
    vis_code = v;

    width = IMG_WIDTH;
    height = IMG_HEIGHT;

    sync_time = 9.0;
    sync_porch_time = 3.0;
    y_scan_time = 88.0;
    c_gap_time = 4.5;
    c_porch_time = 1.5;
    c_scan_time = 44.0;

    y_pixel_time = y_scan_time / (float)width;
    c_pixel_time = c_scan_time / (float)width;
  }
};

SSTV_config_t currentSSTV(8); // Robot36 VIS code
SSTV_config_t* currentSSTV_ptr = &currentSSTV;

// ============================================================
// SSTV runtime state
// ============================================================
volatile uint16_t rasterX = 0;
volatile uint16_t rasterY = 0;
volatile uint8_t SSTVseq = 0;
double SSTVtime = 0;
double SSTVnext = 0;
uint8_t VISsr = 0;
uint8_t VISparity = 0;
uint8_t HEADERptr = 0;

static uint32_t SSTV_HEADER[] = {
  FT_2300, 100,
  FT_1500, 100,
  FT_2300, 100,
  FT_1500, 100,
  FT_1900, 300,
  FT_1200, 10,
  FT_1900, 300,
  FT_1200, 30,
  0, 0
};

static uint32_t SSTV_FOOTER[] = {
  FT_1500, 200,
  FT_1900, 100,
  FT_1500, 100,
  FT_1900, 100,
  FT_1500, 100,
  0, 0
};

volatile bool SSTV_RUNNING = false;
TaskHandle_t sampleHandlerHandle = nullptr;

// ============================================================
// Audio ISR
// ============================================================
void IRAM_ATTR audioISR() {
  PCW += FTW;
  TFLAG = 1;
}

// ============================================================
// RGB565 helpers
// ============================================================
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
  switch (channel) {
    case 0: return rgb565_b(p);
    case 1: return rgb565_g(p);
    default: return rgb565_r(p);
  }
#else
  switch (channel) {
    case 0: return rgb565_r(p);
    case 1: return rgb565_g(p);
    default: return rgb565_b(p);
  }
#endif
}

inline uint8_t rgbToY(uint8_t r, uint8_t g, uint8_t b) {
  // TODO: Fill in the BT.601-style luma weights scaled by 256.
  int y = (TODO_Y_R * (int)r + TODO_Y_G * (int)g + TODO_Y_B * (int)b) >> 8;
  return (uint8_t)constrain(y, 0, 255);
}

inline uint8_t rgbToCb(uint8_t r, uint8_t g, uint8_t b) {
  // TODO: Fill in the blue-difference chroma coefficients scaled by 256.
  int cb = 128 + ((TODO_CB_R * (int)r + TODO_CB_G * (int)g + TODO_CB_B * (int)b) >> 8);
  return (uint8_t)constrain(cb, 0, 255);
}

inline uint8_t rgbToCr(uint8_t r, uint8_t g, uint8_t b) {
  // TODO: Fill in the red-difference chroma coefficients scaled by 256.
  int cr = 128 + ((TODO_CR_R * (int)r + TODO_CR_G * (int)g + TODO_CR_B * (int)b) >> 8);
  return (uint8_t)constrain(cr, 0, 255);
}

inline uint8_t getRobot36Pixel(uint16_t x, uint16_t y, bool chroma) {
  uint8_t r = getRGB(x, y, 0);
  uint8_t g = getRGB(x, y, 1);
  uint8_t b = getRGB(x, y, 2);

  if (!chroma) {
    return rgbToY(r, g, b);
  }

  // Robot36: even lines -> Cr (R-Y), odd lines -> Cb (B-Y)
  if ((y & 1) == 0) {
    return rgbToCr(r, g, b);
  } else {
    return rgbToCb(r, g, b);
  }
}

// ============================================================
// Camera init
// ============================================================
bool initCamera() {
  camera_config_t config{};
  config.ledc_channel = LEDC_CHANNEL_1;                                                            
  config.ledc_timer   = LEDC_TIMER_1;                                                              
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = psramFound() ? 2 : 1;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (!psramFound()) {
    Serial.println("PSRAM not found. RGB565 QVGA SSTV capture is very likely to fail.");
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("esp_camera_init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// ============================================================
// SSTV task
// ============================================================
void sampleHandler(void *p) {
  while (1) {
    if (!TFLAG) {
      taskYIELD();
      continue;
    }

    TFLAG = 0;
    int v = SinTableX[TODO_INDEX_FROM_PCW];
    // TODO: PCW represents one full sine-wave cycle as a 32-bit phase value. SinTableX has 256 entries, so choose the 8 bits of PCW that should be used as the table index.
    ledcWrite(AUDIO_OUT_PIN, v);

    SSTVtime += TIME_PER_SAMPLE;
    if (!SSTV_RUNNING || SSTVtime < SSTVnext) {
      continue;
    }
  
    switch (SSTVseq) {
      // TODO: paste the ordered SSTVseq case blocks here.
    }
  }
}

// ============================================================
// Capture current frame and transmit via SSTV
// ============================================================
void doImage() {
  if (SSTV_RUNNING) {
    Serial.println("SSTV is already running.");
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed.");
    return;
  }

  if (fb->format != PIXFORMAT_RGB565 || fb->width != IMG_WIDTH || fb->height != IMG_HEIGHT) {
    Serial.printf("Unexpected frame: format=%d size=%u x %u\n",
                  (int)fb->format, fb->width, fb->height);
    esp_camera_fb_return(fb);
    return;
  }

  g_fb = fb;

  Serial.println("Captured frame. Starting SSTV Robot36...");

  pttTransmit();
  delay(300);                                                                         

  SSTVtime = 0;
  SSTVnext = 0;
  SSTVseq = 0;
  rasterX = 0;
  rasterY = 0;
  VISsr = 0;
  VISparity = 0;
  HEADERptr = 0;
  FTW = 0;
  PCW = 0;
  TFLAG = 0;

  SSTV_RUNNING = true;
  vTaskResume(sampleHandlerHandle);

  while (SSTV_RUNNING) {
    delay(1);
  }

  vTaskSuspend(sampleHandlerHandle);

  ledcWrite(AUDIO_OUT_PIN, 0);
  delay(300);                                                               
  pttReceive(); // back to receive

  esp_camera_fb_return(fb);
  g_fb = nullptr;

  Serial.println("Image transmission finished.");
}

// ============================================================
// SA868 init
// ============================================================
void pttReceive() {
  // Release PTT. Do not drive HIGH directly.
  pinMode(PTT_PIN, INPUT_PULLUP);
}

void pttTransmit() {
  // PTT active LOW
  digitalWrite(PTT_PIN, LOW);
  pinMode(PTT_PIN, OUTPUT);
}

bool pttButtonPressed() {
  return digitalRead(PTT_PIN) == LOW;
}

void initSA818S() {                                                                 
  pttReceive();                      // receive, release PTT
  Serial.println("SA818S initialized.");                                              
}

// ============================================================
// Setup / Loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("ESP32-CAM SSTV sender starting...");

  initSA818S();                                                                                

  if (!initCamera()) {
    Serial.println("Camera init failed. Stopping.");
    while (true) delay(1000);
  }

  // LEDC audio output for SSTV tone generation
  pinMode(AUDIO_OUT_PIN, OUTPUT);
  if (!ledcAttach(AUDIO_OUT_PIN, 200000, 8)) {
    Serial.println("LEDC attach failed.");
    while (true) delay(1000);
  }
  ledcWrite(AUDIO_OUT_PIN, 0);

  // Timer for SSTV sample pacing
  hw_timer_t* timer = timerBegin(TIMER_BASE_HZ);
  if (!timer) {
    Serial.println("timerBegin failed.");
    while (true) delay(1000);
  }

  timerAttachInterrupt(timer, &audioISR);
  timerAlarm(timer, SAMPLE_TICKS, true, 0);

  // SSTV task
  xTaskCreatePinnedToCore(sampleHandler, "SSTV", 4096, NULL, 5, &sampleHandlerHandle, 1);
  vTaskSuspend(sampleHandlerHandle);

  Serial.println("Ready.");
  Serial.println("PTT is on GPIO2. SA818S PD is tied to 3V3.");                             
}

void loop() {
  static bool buttonArmed = true;
  static unsigned long lastPressTime = 0;

  if (!SSTV_RUNNING && buttonArmed && pttButtonPressed()) {
    unsigned long now = millis();

    if (now - lastPressTime > 500) {  // debounce
      lastPressTime = now;
      buttonArmed = false;
      Serial.println("PTT button pressed. Capturing and sending image...");
      doImage();
    }
  }

  if (!pttButtonPressed()) {
    buttonArmed = true;
  }

  delay(5);
}
