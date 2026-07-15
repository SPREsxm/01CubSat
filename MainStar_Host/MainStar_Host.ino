//=============================================================================
//  MainStar_Host.ino — 1U CubeSat 主星 ESP32S3 主机
//
//  功能:
//  1. 接收 ESP32-CAM 传感器 CSV 数据 (UART0, 115200)
//  2. LoRa 遥测下行 + 命令上行 (DX-LR03-433T30D, UART2, 9600)
//  3. SSTV 音频中继 (WiFi ← 伴星 → LEDC PWM → SA818S UHF)
//  4. WiFi AP 管理左右伴星 (TCP 8000/8001)
//  5. 滑轨舵机 PWM 控制
//  6. 电源管理状态机 (INA219 电压/电流)
//
//  硬件: ESP32S3 Dev Module
//  依赖: ArduinoJson
//=============================================================================

#include "config.h"
#include "protocol.h"
#include "comm_lora.h"
#include "comm_uhf.h"
#include "comm_wifi.h"
#include "audio_out.h"
#include <ArduinoJson.h>

// ── Phase 6-7: Servo & Power Management ────────────────────────────────
#include "servo_ctrl.h"
#include "power_mgr.h"

// ── Global State ────────────────────────────────────────────────────────
static uint8_t  telem_seq = 0;          // LoRa packet sequence
static uint32_t last_telem_ms = 0;      // Last telemetry TX time
static uint32_t last_sensor_ms = 0;     // Last sensor line received

static TelemetryFast telem = {};        // Current telemetry snapshot
static uint8_t      telem_buf[32];      // Packed telemetry buffer
static uint8_t      cmd_buf[PROTO_MAX_PAYLOAD];  // Command payload buffer

static uint8_t  power_state = POWER_NORMAL;

// ── Sensor Data Parser ─────────────────────────────────────────────────
// ESP32-CAM sends framed CSV: [STX:0xAA][LEN][TYPE:0x01][SEQ:2B][CSV][CRC8][ETX:0x55]
static char    sensor_line[256];
static size_t  sensor_pos = 0;
static bool    sensor_synced = false;
static uint8_t sensor_frame_len = 0;

static void parse_sensor_byte(uint8_t b) {
  if (!sensor_synced) {
    if (b == 0xAA) {
      sensor_synced = true;
      sensor_pos = 0;
    }
    return;
  }

  if (sensor_pos == 0) {
    // LEN byte
    sensor_frame_len = b;
    sensor_pos++;
  } else if (sensor_pos <= sensor_frame_len) {
    // Payload (TYPE + SEQ + CSV data)
    if (sensor_pos == 1) {
      // TYPE byte — verify it's 0x01 (sensor data)
      if (b != 0x01) {
        sensor_synced = false;
        return;
      }
    } else if (sensor_pos >= 4) {
      // CSV data starts at byte 4 (after TYPE + SEQ 2B)
      size_t csv_idx = sensor_pos - 4;
      if (csv_idx < sizeof(sensor_line) - 1) {
        sensor_line[csv_idx] = (char)b;
        sensor_line[csv_idx + 1] = '\0';
      }
    }
    sensor_pos++;
  } else {
    // CRC8 + ETX
    if (b == 0x55) {
      // Frame complete — parse CSV
      parse_sensor_csv();
    }
    sensor_synced = false;
    sensor_pos = 0;
  }
}

static void parse_sensor_csv() {
  // CSV format: seq,ax(g),ay(g),az(g),gx,gz,gy,temp(C),pressure(hPa),mx,my,mz(uT),busV(V),current(mA),power(mW)
  last_sensor_ms = millis();

  // Use sscanf to extract key fields
  uint32_t seq;
  float ax, ay, az, gx, gy, gz, temp_mpu, pressure, mx, my, mz, busV, current, power;

  int n = sscanf(sensor_line,
                 "%u,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                 &seq,
                 &ax, &ay, &az,
                 &gx, &gy, &gz,
                 &temp_mpu,
                 &pressure,
                 &mx, &my, &mz,
                 &busV, &current, &power);

  if (n >= 12) {
    telem.busV_mV    = (n >= 13) ? (uint16_t)(busV * 1000.0f) : 0;
    telem.current_mA = (n >= 14) ? (int16_t)current : 0;
    telem.power_mW   = (n >= 15) ? (int16_t)power : 0;

    // Update power management FSM with new readings (use raw CSV values)
    power_update((n >= 13) ? busV : 0.0f,
                 (n >= 14) ? current : 0.0f,
                 (n >= 15) ? power : 0.0f);

    // Populate telemetry status flags
    telem.flags = 0;
    uint8_t pwr = power_get_state();
    if (pwr >= PWR_WARNING)                telem.flags |= STAT_LOW_BATT;
    if (pwr >= PWR_EMERGENCY)              telem.flags |= STAT_EMERGENCY;
    if (wifi_client_count() > 0)           telem.flags |= STAT_WIFI_UP;
    if (audio_get_state() == AUDIO_PLAYING) telem.flags |= STAT_SSTV_TX;
    if (servo_is_moving())                 telem.flags |= STAT_SERVO_MOVING;

    telem.accelX_g1000   = (int16_t)(ax * 1000.0f);
    telem.accelY_g1000   = (int16_t)(ay * 1000.0f);
    telem.accelZ_g1000   = (int16_t)(az * 1000.0f);
    telem.gyroZ_dps10    = (int16_t)(gz * 10.0f);
    telem.pressure_hPa10 = (n >= 10) ? (uint16_t)(pressure * 10.0f) : 0;
    telem.temp_C10       = (n >= 9)  ? (int16_t)(temp_mpu * 10.0f) : 0;

    // Compute magnetic heading from mx, my (simplified)
    float heading_deg = 0;
    if (n >= 11 && (mx != 0 || my != 0)) {
      heading_deg = atan2f(my, mx) * 180.0f / PI;
      if (heading_deg < 0) heading_deg += 360.0f;
    }
    telem.heading_deg10 = (uint16_t)(heading_deg * 10.0f);

    // Sub-star RSSI
    const SubStarInfo *subL = wifi_get_substar(SUBSTAR_LEFT);
    const SubStarInfo *subR = wifi_get_substar(SUBSTAR_RIGHT);
    telem.subL_rssi = (subL && subL->online) ? (uint8_t)(abs(subL->rssi)) : 0;
    telem.subR_rssi = (subR && subR->online) ? (uint8_t)(abs(subR->rssi)) : 0;
    telem.servo_pos_mm = servo_get_position();
  }
}

// ── Telemetry TX ───────────────────────────────────────────────────────
static void send_telem_fast() {
  telemetry_pack(telem, telem_buf);

  uint8_t frame[PROTO_MAX_FRAME];
  size_t frame_len = proto_build_frame(frame, sizeof(frame),
                                       MSG_TELEM_FAST, telem_seq++,
                                       telem_buf, TELEM_FAST_SIZE);
  if (frame_len > 0) {
    lora_send_frame(frame, frame_len);
  }
}

// ── Command Handler ────────────────────────────────────────────────────
static void handle_loRa_command(uint8_t msg_type, const uint8_t *payload, size_t len) {
  DEBUG_PRINTF("[CMD] Received type=0x%02X len=%u\n", msg_type, len);

  switch (msg_type) {
    case CMD_DEPLOY:
      if (len >= 2) {
        uint16_t pos = ((uint16_t)payload[0] << 8) | payload[1];
        DEBUG_PRINTF("[CMD] DEPLOY → %u mm\n", pos);
        servo_move_to(pos, 10);
      }
      break;

    case CMD_RETRACT:
      if (len >= 2) {
        uint16_t pos = ((uint16_t)payload[0] << 8) | payload[1];
        DEBUG_PRINTF("[CMD] RETRACT → %u mm\n", pos);
        servo_move_to(pos, 10);
      }
      break;

    case CMD_CAPTURE:
      if (len >= 1) {
        uint8_t flags = payload[0];
        DEBUG_PRINTF("[CMD] CAPTURE flags=0x%02X\n", flags);

        if (flags & CAP_FLAG_LEFT) {
          JsonDocument doc;
          doc["cmd"] = "capture";
          doc["res"] = (flags & CAP_FLAG_HIGHRES) ? "QVGA" : "QQVGA";
          doc["qual"] = 8;
          doc["sstv"] = (flags & CAP_FLAG_SSTV_TX) ? true : false;
          String json;
          serializeJson(doc, json);
          wifi_send_cmd(SUBSTAR_LEFT, json.c_str());
        }

        if (flags & CAP_FLAG_RIGHT) {
          JsonDocument doc;
          doc["cmd"] = "capture";
          doc["res"] = (flags & CAP_FLAG_HIGHRES) ? "QVGA" : "QQVGA";
          doc["qual"] = 8;
          doc["sstv"] = (flags & CAP_FLAG_SSTV_TX) ? true : false;
          String json;
          serializeJson(doc, json);
          wifi_send_cmd(SUBSTAR_RIGHT, json.c_str());
        }
      }
      break;

    case CMD_POWER_MODE:
      if (len >= 1) {
        power_state = payload[0];
        DEBUG_PRINTF("[CMD] POWER mode=%u\n", power_state);

        if (power_state == POWER_CRITICAL) {
          wifi_broadcast_cmd("{\"cmd\":\"sleep\"}");
          wifi_shutdown();
        } else if (power_state == POWER_WAKE) {
          power_state = POWER_NORMAL;
          wifi_restart();
        }
      }
      break;

    case CMD_PING:
      {
        AckPayload ack = { .ack_type = CMD_PING, .result = 0 };
        uint8_t ack_buf[2];
        ack_buf[0] = ack.ack_type;
        ack_buf[1] = ack.result;
        uint8_t frame[PROTO_MAX_FRAME];
        size_t frame_len = proto_build_frame(frame, sizeof(frame),
                                             MSG_ACK, telem_seq++,
                                             ack_buf, sizeof(ack_buf));
        if (frame_len > 0) {
          lora_send_frame(frame, frame_len);
        }
      }
      break;

    case CMD_RESET:
      DEBUG_PRINTLN(F("[CMD] RESET — rebooting in 1s..."));
      delay(1000);
      ESP.restart();
      break;

    default:
      DEBUG_PRINTF("[CMD] Unknown type 0x%02X\n", msg_type);
      break;
  }
}

// ── WiFi Callbacks ─────────────────────────────────────────────────────
static void on_wifi_cmd(uint8_t sub_id, const char *json) {
  // Handle ACK messages from sub-stars
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json);
  if (err) return;

  const char *type = doc["type"];
  if (type && strcmp(type, "ack") == 0) {
    const char *status = doc["status"];
    DEBUG_PRINTF("[WiFi] Sub %d ACK: cmd=%s status=%s\n",
                 sub_id, doc["cmd"] | "?", status ? status : "?");
  }
}

static void on_wifi_audio(uint8_t sub_id, const uint8_t *data, size_t len) {
  if (audio_get_state() != AUDIO_PLAYING) {
    // Buffer audio data. When enough is buffered, start TX sequence.
    size_t written = audio_push_samples(data, len);

    if (audio_buffer_ready() && audio_get_state() == AUDIO_IDLE) {
      DEBUG_PRINTF("[AUDIO] Buffer ready from sub %d — starting SSTV TX\n", sub_id);

      // Start UHF TX
      uhf_tx_on();
      delay(100);  // SA818S TX settle time (per datasheet: <50ms)

      // Start audio playback
      audio_playback_start();
    }
  } else {
    // Still playing — push more data
    audio_push_samples(data, len);
  }

  // Check if playback is done (no data in buffer + ISR has finished)
  // This is handled in loop() with audio state monitoring
}

// ── Setup ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_DEBUG_BAUD);
  delay(300);

  Serial.println(F("\n╔══════════════════════════════════════════╗"));
  Serial.println(F("║   1U CubeSat Main Star — ESP32S3 Host  ║"));
  Serial.println(F("║   Tethered Satellite System v0.1       ║"));
  Serial.println(F("╚══════════════════════════════════════════╝"));

  Serial.printf("[SYS] Chip: %s, PSRAM: %u MB, Flash: %u MB\n",
                ESP.getChipModel(), ESP.getPsramSize() / (1024 * 1024),
                ESP.getFlashChipSize() / (1024 * 1024));

  // 1. Sensor UART
  Serial2.begin(SENSOR_BAUD, SERIAL_8N1, SENSOR_RX_PIN, SENSOR_TX_PIN);
  Serial.println(F("[SYS] UART0: sensor RX ready (115200)"));

  // 2. LoRa
  if (lora_init()) {
    Serial.println(F("[SYS] LoRa: DX-LR03 ready"));
  } else {
    Serial.println(F("[SYS] LoRa: INIT FAILED"));
  }

  // 3. UHF
  if (uhf_init()) {
    Serial.println(F("[SYS] UHF: SA818S ready"));
  } else {
    Serial.println(F("[SYS] UHF: INIT FAILED"));
  }

  // 4. WiFi AP
  if (wifi_init()) {
    Serial.println(F("[SYS] WiFi: AP ready"));
  } else {
    Serial.println(F("[SYS] WiFi: INIT FAILED"));
  }

  // 5. Audio output
  if (audio_init()) {
    Serial.println(F("[SYS] Audio: LEDC PWM ready"));
  } else {
    Serial.println(F("[SYS] Audio: INIT FAILED"));
  }

  // 6. Servo (slide rail)
  if (servo_init()) {
    Serial.println(F("[SYS] Servo: ready"));
  } else {
    Serial.println(F("[SYS] Servo: INIT FAILED"));
  }

  // 7. Power management
  power_init();
  Serial.println(F("[SYS] Power: monitor ready"));

  // 8. Register callbacks
  wifi_on_cmd(on_wifi_cmd);
  wifi_on_audio(on_wifi_audio);

  // 9. LED heartbeat
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.println(F("[SYS] All subsystems initialized."));
  Serial.println(F("[SYS] Waiting for sensor data & commands..."));
  Serial.println(F("----------------------------------------"));
}

// ── Loop ───────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── 1. Read sensor data from ESP32-CAM (UART0) ──
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    parse_sensor_byte(b);
  }

  // ── 2. Read LoRa commands from ground station ──
  if (lora_available()) {
    uint8_t raw_frame[PROTO_MAX_FRAME];
    size_t raw_len = lora_read(raw_frame, sizeof(raw_frame));
    if (raw_len > 0) {
      // Try to parse a protocol frame
      uint8_t msg_type, seq;
      size_t payload_len = proto_parse_frame(raw_frame, raw_len,
                                              &msg_type, &seq,
                                              cmd_buf, sizeof(cmd_buf));
      if (payload_len > 0) {
        handle_loRa_command(msg_type, cmd_buf, payload_len);
      }
    }
  }

  // ── 3. WiFi housekeeping (accept clients, process data, heartbeats) ──
  wifi_update();

  // ── 4. Audio playback monitoring ──
  static bool was_playing = false;
  if (audio_get_state() == AUDIO_PLAYING) {
    was_playing = true;
  } else if (was_playing && audio_get_state() == AUDIO_IDLE) {
    // Playback just finished → stop UHF TX
    was_playing = false;
    audio_playback_stop();
    uhf_tx_off();
    DEBUG_PRINTLN(F("[AUDIO] SSTV TX complete"));
  }

  // ── 5. Telemetry scheduling ──
  uint32_t telem_interval = TELEM_FAST_MS;
  uint8_t pwr = power_get_state();
  if (pwr >= PWR_EMERGENCY) {
    telem_interval = TELEM_FAST_MS * 12; // 120s
  } else if (pwr >= PWR_WARNING) {
    telem_interval = TELEM_FAST_MS * 3;  // 30s
  }

  if (now - last_telem_ms >= telem_interval) {
    last_telem_ms = now;
    send_telem_fast();
  }

  // ── 6. LED heartbeat ──
  static uint32_t last_led_ms = 0;
  static bool led_state = false;
  uint8_t led_pwr = power_get_state();
  uint32_t led_interval = (led_pwr >= PWR_EMERGENCY) ? 2000 :
                          (led_pwr >= PWR_WARNING)  ? 1000 : 500;

  if (now - last_led_ms >= led_interval) {
    last_led_ms = now;
    led_state = !led_state;
    digitalWrite(LED_BUILTIN, led_state);
  }

  // ── 7. Watchdog: if no sensor data for 30 seconds, flag it ──
  if (now - last_sensor_ms > 30000 && last_sensor_ms > 0) {
    telem.flags |= STAT_LOW_BATT;  // Repurpose as "sensor offline" flag
  }

  delay(2);  // Light yield — most work is ISR-driven
}
