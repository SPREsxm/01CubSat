//=============================================================================
//  MainStar_CAM_WiFi.ino — 极简 WiFi AP + TCP 测试 (先排除 audio)
//=============================================================================
#include "config.h"
#include "comm_wifi.h"
#include "imu_10dof.h"

static String  cmd_line = "";
static IMUData imu_data;

// ── JSON 回调 ──────────────────────────────────────────────
static void on_json(uint8_t sub_id, const char *json, size_t len) {
  DEBUG_PRINTF("[JSON←Sub-%d] %.*s\n", sub_id, (int)len, json);
}

// ── 串口命令 ───────────────────────────────────────────────
static void handle_cmd(const String &c) {
  String s = c; s.trim();
  if (s.length() == 0) return;

  if (s == "s") {
    DEBUG_PRINTLN(F("\n── Status ──"));
    DEBUG_PRINTF("AP: %s  IP=%s  CH=%d\n",
                 WIFI_AP_SSID, WiFi.softAPIP().toString().c_str(), WIFI_AP_CHANNEL);
    DEBUG_PRINTF("Stations: %d  Free heap: %u KB\n",
                 WiFi.softAPgetStationNum(), ESP.getFreeHeap() / 1024);
    for (int i = 0; i < 2; i++) {
      SubStarInfo *sub = wifi_get_substar((uint8_t)(i + 1));
      if (sub && sub->online) {
        DEBUG_PRINTF(" Sub-%d: %s  RSSI=%d  V=%.2f  cmd=%c aud=%c\n",
                     sub->id, sub->identified ? sub->camera : "?",
                     sub->rssi, sub->voltage,
                     sub->cmd_fd >= 0 ? 'Y' : 'N',
                     sub->aud_fd >= 0 ? 'Y' : 'N');
      } else {
        DEBUG_PRINTF(" Sub-%d: offline\n", i + 1);
      }
    }
    // 读一次 IMU
    if (imu_read_all(imu_data)) {
      DEBUG_PRINTF("IMU: accel %+.2f %+.2f %+.2f g\n",
                   imu_data.accel[0], imu_data.accel[1], imu_data.accel[2]);
      DEBUG_PRINTF("     gyro  %+.2f %+.2f %+.2f rad/s\n",
                   imu_data.gyro[0], imu_data.gyro[1], imu_data.gyro[2]);
      DEBUG_PRINTF("     mag   %+.0f %+.0f %+.0f uT\n",
                   imu_data.mag[0], imu_data.mag[1], imu_data.mag[2]);
      DEBUG_PRINTF("     euler R%.1f P%.1f Y%.1f deg\n",
                   imu_data.euler[0], imu_data.euler[1], imu_data.euler[2]);
      DEBUG_PRINTF("     baro  h=%.1fm T=%.1fC P=%.0fPa\n",
                   imu_data.baro[0], imu_data.baro[1], imu_data.baro[2]);
    } else {
      DEBUG_PRINTLN("IMU: not found");
    }
    DEBUG_PRINTLN(F("── End ──\n"));
    return;
  }

  if (s == "t") {
    wifi_broadcast_json("{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":true}");
    DEBUG_PRINTLN(F("[↑] broadcast capture+sstv"));
    return;
  }

  if (s == "p") {
    DEBUG_PRINTLN(F("[↑] broadcast ping"));
    wifi_broadcast_json("{\"cmd\":\"ping\"}");
    return;
  }

  if (s.startsWith("c") && s.length() > 2) {
    int sub = s[1] - '0';
    if (sub < 1 || sub > 2) { DEBUG_PRINTLN("c1/c2"); return; }
    int sp = s.indexOf(' '); if (sp < 0) { DEBUG_PRINTLN("need json"); return; }
    String j = s.substring(sp + 1); j.trim();
    if (wifi_send_json((uint8_t)sub, j.c_str()))
      DEBUG_PRINTF("[→Sub-%d] %s\n", sub, j.c_str());
    else
      DEBUG_PRINTF("[→Sub-%d] offline\n", sub);
    return;
  }

  if (s.startsWith("m ")) {
    String m = s.substring(2); m.trim();
    wifi_broadcast_json(m.c_str());
    DEBUG_PRINTF("[↑] %s\n", m.c_str());
    return;
  }

  DEBUG_PRINTLN("s=status  c1/c2=send  t=capture  p=ping  m=broadcast");
}

// ── Setup ─────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_DEBUG_BAUD);
  delay(300);

  Serial.println(F("\n╔══════════════════════════════════════╗"));
  Serial.println(F("║  MainStar ESP32-CAM — Wi-Fi only    ║"));
  Serial.println(F("╚══════════════════════════════════════╝"));
  Serial.printf("[SYS] %s rev%d  %u cores  %u KB PSRAM\n",
                ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getChipCores(), ESP.getPsramSize() / 1024);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(PTT_PIN, INPUT_PULLUP);

  // IMU
  Serial.print(F("[SYS] IMU... "));
  imu_init(I2C_SDA_PIN, I2C_SCL_PIN);
  char ver[16]; ver[0]=0;
  if (imu_read_version(ver, sizeof(ver))) {
    Serial.printf("v%s\n", ver);
  } else {
    Serial.println(F("not found"));
  }

  Serial.print(F("[SYS] WiFi... "));
  if (!wifi_init()) {
    Serial.println(F("FAIL"));
    while (1) delay(1000);
  }

  wifi_on_json(on_json);

  Serial.println(F("[SYS] Ready  (s=status  t=capture  c1/c2=send)\n"));
  digitalWrite(LED_PIN, HIGH);
}

// ── Loop ──────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  static unsigned long last_led = 0, last_stat = 0;
  static bool led_state = false;

  wifi_update();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmd_line.length() > 0) { handle_cmd(cmd_line); cmd_line = ""; }
    } else {
      cmd_line += c;
    }
  }

  unsigned int iv = (wifi_client_count() > 0) ? LED_SLOW_MS : LED_FAST_MS;
  if (now - last_led >= iv) {
    last_led = now; led_state = !led_state;
    digitalWrite(LED_PIN, led_state ? LOW : HIGH);
  }

  if (now - last_stat >= STAT_PRINT_MS) {
    last_stat = now;
    int n = wifi_client_count();
    if (n > 0) DEBUG_PRINTF("[STAT] %d client(s)\n", n);
  }

  delay(20);
}
