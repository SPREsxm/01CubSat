//=============================================================================
// MainStar_SSTV_WiFi_Test.ino — 主星 ESP32-S3
//
// 工作流: WiFi AP 接收伴星 PCM → LEDC 音频 → SA818 UHF 发射
//
// 接线:
//   ESP32-S3 GPIO 8  → SA818 MIC-IN (RC滤波+隔直)
//   ESP32-S3 GPIO 11 → SA818 PTT
//   ESP32-S3 GPIO 4  ← SA818 TX (UART)
//   ESP32-S3 GPIO 5  → SA818 RX (UART)
//   ESP32-S3 3.3V    → SA818 PD, VCC
//   ESP32-S3 GND     → SA818 GND
//
// Arduino IDE: ESP32S3 Dev Module, PSRAM=OPI, USB CDC=Enabled
//=============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <driver/ledc.h>

// ── SA818 ──
#define PTT_PIN         11    // PTT (LOW=发射)
#define AUDIO_OUT_PIN   8     // LEDC PWM → SA818 MIC-IN
#define UHF_RX_PIN      4     // ESP ← SA818 TX
#define UHF_TX_PIN      5     // ESP → SA818 RX

// ── WiFi AP ──
#define WIFI_SSID       "CubeSat-Main"
#define WIFI_PASSWORD   "cubesat2024"
#define TCP_PORT        8001

// ── Audio ──
#define SAMPLE_RATE     40000
#define TIMER_BASE_HZ   8000000UL
#define SAMPLE_TICKS    200          // 8MHz/200 = 40kHz
// 38s × 40kHz = ~1.52MB, PSRAM 够用
#define PCM_BUF_MAX     ((size_t)(1600UL * 1024UL))

// ── 全局 ──
static uint8_t *pcmBuf = nullptr;   // PSRAM 缓冲区
static size_t   pcmLen = 0;         // 接收到的 PCM 字节数
static volatile size_t   playIdx = 0;
static volatile bool     playing = false;

WiFiServer tcpServer(TCP_PORT);

// ── 40kHz ISR: 从 PCM 缓冲区逐字节输出到 LEDC ──
void IRAM_ATTR audioISR() {
  if (!playing || playIdx >= pcmLen) {
    ledcWrite(AUDIO_OUT_PIN, 0);
    return;
  }
  ledcWrite(AUDIO_OUT_PIN, pcmBuf[playIdx++]);
}

// ── SA818 UART ──
void uhfSendCmd(const char *cmd) {
  Serial1.print(cmd);
  Serial1.print("\r\n");
  Serial.printf("[UHF CMD] %s\n", cmd);
  delay(100);
}

void initUHF() {
  Serial1.begin(9600, SERIAL_8N1, UHF_RX_PIN, UHF_TX_PIN);
  delay(100);

  // 握手
  uhfSendCmd("AT+DMOCONNECT");
  // 配置 (掉电保存, 但确保正确)
  uhfSendCmd("AT+DMOSETGROUP=0,433.0000,433.0000,0000,0,0004");
  uhfSendCmd("AT+DMOSETVOLUME=8");
  uhfSendCmd("AT+DMOSETFILTER=0,0");
  Serial.println("[UHF] SA818 configured");

  pinMode(PTT_PIN, INPUT_PULLUP);  // RX mode
}

void uhfTxOn()  { digitalWrite(PTT_PIN, LOW);  pinMode(PTT_PIN, OUTPUT); }
void uhfTxOff() { pinMode(PTT_PIN, INPUT_PULLUP); }

// ── 接收 PCM + 播放 ──
void receiveAndPlay() {
  Serial.println("Waiting for companion...");
  WiFiClient client = tcpServer.available();
  if (!client) return;

  Serial.printf("Connected: %s\n", client.remoteIP().toString().c_str());

  // 分配 PSRAM 缓冲区
  if (!pcmBuf) {
    pcmBuf = (uint8_t*)heap_caps_malloc(PCM_BUF_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcmBuf) { Serial.println("PSRAM alloc FAIL"); client.stop(); return; }
  }

  // 接收 PCM 数据 (伴星编码 ~38s, 期间 3 次数据突发)
  pcmLen = 0;
  unsigned long lastData = millis();
  while (pcmLen < PCM_BUF_MAX) {
    while (client.available() && pcmLen < PCM_BUF_MAX) {
      pcmBuf[pcmLen++] = client.read();
      lastData = millis();  // 更新最后接收时间
    }
    // 连接关闭且缓冲区空 → 传输完毕
    if (!client.connected() && !client.available()) break;
    // 超时 60 秒无数据 → 异常退出
    if (millis() - lastData > 60000) { Serial.println("Timeout!"); break; }
    delay(1);
  }

  // 去除尾部 0xFF 结束标记 (4字节)
  if (pcmLen >= 4) {
    bool hasMarker = (pcmBuf[pcmLen-4]==0xFF && pcmBuf[pcmLen-3]==0xFF &&
                      pcmBuf[pcmLen-2]==0xFF && pcmBuf[pcmLen-1]==0xFF);
    if (hasMarker) pcmLen -= 4;
  }

  client.stop();
  Serial.printf("Received %u KB PCM in %.1fs\n", pcmLen/1024, (millis()-t0)/1000.0);

  if (pcmLen == 0) { Serial.println("No data!"); return; }

  // ── 播放 ──
  Serial.printf("Playing %u KB (~%.0fs)...\n", pcmLen/1024, (float)pcmLen/SAMPLE_RATE);

  playIdx = 0;
  playing = true;
  uhfTxOn();
  delay(300);

  unsigned long tStart = millis();
  while (playIdx < pcmLen) {
    delay(100);
    Serial.printf("  %d%%\n", (int)(playIdx * 100 / pcmLen));
  }
  unsigned long elapsed = millis() - tStart;

  playing = false;
  ledcWrite(AUDIO_OUT_PIN, 0);
  delay(100);
  uhfTxOff();

  Serial.printf("Done in %.1fs\n", elapsed/1000.0);
}

// ── Setup ──
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== MainStar SSTV+WiFi+SA818 ===");

  // WiFi AP
  Serial.print("WiFi AP...");
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("OK SSID=%s IP=%s\n", WIFI_SSID, WiFi.softAPIP().toString().c_str());

  // TCP server
  tcpServer.begin();
  Serial.printf("TCP server port %d\n", TCP_PORT);

  // SA818
  Serial.print("UHF...");
  initUHF();
  Serial.println("OK");

  // Audio LEDC
  Serial.print("Audio...");
  pinMode(AUDIO_OUT_PIN, OUTPUT);
  ledcAttach(AUDIO_OUT_PIN, 200000, 8);
  ledcWrite(AUDIO_OUT_PIN, 0);
  Serial.println("OK");

  // Timer ISR for 40kHz playback
  Serial.print("Timer...");
  hw_timer_t *timer = timerBegin(TIMER_BASE_HZ);
  timerAttachInterrupt(timer, &audioISR);
  timerAlarm(timer, SAMPLE_TICKS, true, 0);
  Serial.println("OK");

  Serial.println("Ready. Waiting for companion...\n");
}

// ── Loop ──
void loop() {
  receiveAndPlay();
  delay(100);
}
