//=============================================================================
//  MainStar_Host.ino — 1U CubeSat 主星 ESP32S3 主机  v0.2.0
//
//  功能:
//  1. 10轴 IMU + INA219 直读 (I2C) — 替代旧 ESP32-CAM 传感器板
//  2. LoRa 遥测下行 + 命令上行 (DX-LR03-433T30D, UART2, 9600)
//  3. SSTV 音频中继 (WiFi ← 伴星 → LEDC PWM → SA818S UHF)
//  4. WiFi AP 管理左右伴星 (TCP 8000/8001)
//  5. 滑轨舵机 PWM 控制
//  6. 电源管理状态机 (INA219 电压/电流)
//
//  硬件: ESP32S3 Dev Module
//  依赖: Adafruit_INA219
//=============================================================================

#include "config.h"
#include "imu_10dof.h"
#include "protocol.h"
#include "comm_lora.h"
#include "comm_uhf.h"
#include "comm_wifi.h"
#include "audio_out.h"
#include "servo_ctrl.h"
#include "power_mgr.h"
#include <Adafruit_INA219.h>

// ── INA219 (电源监测, I2C 0x40) ──────────────────────────────────────
static Adafruit_INA219 ina;
static bool ina_ok = false;

// ── 传感器数据 ───────────────────────────────────────────────────────
static IMUData       imu;
static TelemetryFast telem  = {};
static uint8_t       telem_buf[32];
static uint8_t       cmd_buf[PROTO_MAX_PAYLOAD];
static uint8_t       telem_seq = 0;
static uint32_t      last_telem_ms = 0;
static uint32_t      last_sensor_ms = 0;

// ── 读取所有传感器 → 填充 TelemetryFast ──────────────────────────────
static void read_sensors() {
  bool imu_ok = imu_read_all(imu);
  float busV = 0, curr = 0, pwr = 0;

  if (ina_ok) {
    busV = ina.getBusVoltage_V();
    curr = ina.getCurrent_mA();
    pwr  = ina.getPower_mW();
  }

  last_sensor_ms = millis();
  if (!imu_ok) return;  // IMU 是必须的

  // ── 填充遥测 ─────────────────────────────────────────────────────
  telem.busV_mV    = (uint16_t)(busV * 1000.0f);
  telem.current_mA = (int16_t)curr;
  telem.power_mW   = (int16_t)pwr;

  // 加速度 (g)
  telem.accelX_g1000 = (int16_t)(imu.accel[0] * 1000.0f);
  telem.accelY_g1000 = (int16_t)(imu.accel[1] * 1000.0f);
  telem.accelZ_g1000 = (int16_t)(imu.accel[2] * 1000.0f);

  // 陀螺仪 Z 轴 (dps × 10)
  telem.gyroZ_dps10 = (int16_t)(imu.gyro[2] * 57.29578f * 10.0f);  // rad→deg→dps×10

  // 气压 (hPa × 10) — baro[2] = Pa, /100 = hPa
  telem.pressure_hPa10 = (uint16_t)(imu.baro[2] / 10.0f);

  // 温度 (℃ × 10)
  telem.temp_C10 = (int16_t)(imu.baro[1] * 10.0f);

  // 磁航向 (简化: atan2(my, mx))
  float heading = atan2f(imu.mag[1], imu.mag[0]) * 57.29578f;
  if (heading < 0) heading += 360;
  telem.heading_deg10 = (uint16_t)(heading * 10.0f);

  // 状态标志
  telem.flags = 0;
  uint8_t pwr_state = power_get_state();
  if (pwr_state >= PWR_WARNING)                telem.flags |= STAT_LOW_BATT;
  if (pwr_state >= PWR_EMERGENCY)              telem.flags |= STAT_EMERGENCY;
  if (wifi_client_count() > 0)                 telem.flags |= STAT_WIFI_UP;
  if (audio_get_state() == AUDIO_PLAYING)      telem.flags |= STAT_SSTV_TX;
  if (servo_is_moving())                       telem.flags |= STAT_SERVO_MOVING;

  // 伴星 RSSI + 电压追踪
  const SubStarInfo *subL = wifi_get_substar(SUBSTAR_LEFT);
  const SubStarInfo *subR = wifi_get_substar(SUBSTAR_RIGHT);
  telem.subL_rssi = (subL && subL->online) ? (uint8_t)(abs(subL->rssi)) : 0;
  telem.subR_rssi = (subR && subR->online) ? (uint8_t)(abs(subR->rssi)) : 0;
  // 同步伴星电压到 power_mgr (心跳在 comm_wifi 内部更新了 sub->voltage)
  if (subL && subL->online) power_set_sub_voltage(1, subL->voltage);
  if (subR && subR->online) power_set_sub_voltage(2, subR->voltage);

  telem.servo_pos_mm = servo_get_position();

  // ── 更新电源管理状态机 ──────────────────────────────────────────
  power_update(busV, curr, pwr);
}

// ── 遥测发送 ─────────────────────────────────────────────────────────
static void send_telem_fast() {
  telemetry_pack(telem, telem_buf);
  uint8_t frame[PROTO_MAX_FRAME];
  size_t len = proto_build_frame(frame, sizeof(frame), MSG_TELEM_FAST,
                                  telem_seq++, telem_buf, TELEM_FAST_SIZE);
  if (len > 0) lora_send_frame(frame, len);
}

// ── LoRa 命令处理 ────────────────────────────────────────────────────
static void handle_lora_cmd(uint8_t msg_type, const uint8_t *payload, size_t len) {
  DEBUG_PRINTF("[CMD] type=0x%02X len=%u\n", msg_type, len);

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

        // 权限检查: 电压不够 → 拒绝拍照
        if (!power_camera_allowed()) {
          DEBUG_PRINTF("[CMD] CAPTURE denied — low voltage (bus=%.1fV sub=[%.1f,%.1f]V)\n",
                       power_get_voltage(),
                       power_get_sub_voltage(1), power_get_sub_voltage(2));
          break;
        }

        if (flags & CAP_FLAG_STEREO) {
          // ── 立体拍照: 先右后左 ─────────────────────────────────────
          if (stereo_state != STEREO_IDLE) {
            DEBUG_PRINTLN(F("[CMD] CAPTURE denied — stereo already in progress"));
            break;
          }
          DEBUG_PRINTLN(F("[STEREO] Start: Right → Left"));
          wifi_send_cmd(SUBSTAR_RIGHT,
            "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":true}");
          stereo_state = STEREO_RIGHT_WAIT;
          stereo_start_ms = millis();
        } else {
          // ── 单星拍照 (实时 SSTV 或仅存 TF) ──────────────────────────
          if (flags & CAP_FLAG_RIGHT) {
            wifi_send_cmd(SUBSTAR_RIGHT,
              (flags & CAP_FLAG_SSTV_TX)
                ? "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":true}"
                : "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":false}");
          }
          if (flags & CAP_FLAG_LEFT) {
            wifi_send_cmd(SUBSTAR_LEFT,
              (flags & CAP_FLAG_SSTV_TX)
                ? "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":true}"
                : "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":false}");
          }
        }
      }
      break;

    case CMD_POWER_MODE:
      if (len >= 1) {
        uint8_t mode = payload[0];
        DEBUG_PRINTF("[CMD] POWER mode=%u\n", mode);
        if (mode == POWER_LOW || mode == POWER_CRITICAL) {
          // 低电量 → 通知伴星停止拍照 (通信不关)
          wifi_broadcast_cmd("{\"cmd\":\"sleep\"}");
        }
        // WiFi 永远不关 — 不管什么模式通信都保留
      }
      break;

    case CMD_PING:
      {
        uint8_t ack_buf[2] = {CMD_PING, 0};
        uint8_t frame[PROTO_MAX_FRAME];
        size_t flen = proto_build_frame(frame, sizeof(frame), MSG_ACK,
                                         telem_seq++, ack_buf, sizeof(ack_buf));
        if (flen > 0) lora_send_frame(frame, flen);
      }
      break;

    case CMD_RESET:
      DEBUG_PRINTLN(F("[CMD] RESET — rebooting in 1s..."));
      delay(1000);
      ESP.restart();
      break;

    default:
      DEBUG_PRINTF("[CMD] Unknown 0x%02X\n", msg_type);
      break;
  }
}

// ── 立体拍照状态机 ────────────────────────────────────────────────────
#define STEREO_IDLE        0
#define STEREO_RIGHT_WAIT  1   // 右星 SSTV 进行中
#define STEREO_LEFT_WAIT   2   // 左星 SSTV 进行中
static uint8_t  stereo_state = STEREO_IDLE;
static uint32_t stereo_start_ms = 0;
#define STEREO_TIMEOUT_MS  90000  // 90s = 2×36s SSTV + 余量

// ── WiFi 回调 ────────────────────────────────────────────────────────
static void on_wifi_cmd(uint8_t sub_id, const char *json) {
  DEBUG_PRINTF("[JSON←Sub-%d] %s\n", sub_id, json);

  // 立体拍照流程: 检测 sstv_done
  if (strstr(json, "\"type\":\"sstv_done\"") && stereo_state != STEREO_IDLE) {
    if (stereo_state == STEREO_RIGHT_WAIT) {
      // 右星 SSTV 结束 → 触发左星
      DEBUG_PRINTLN(F("[STEREO] Right SSTV done → starting Left"));
      wifi_send_cmd(SUBSTAR_LEFT,
        "{\"cmd\":\"capture\",\"res\":\"QVGA\",\"qual\":8,\"sstv\":true}");
      stereo_state = STEREO_LEFT_WAIT;
    }
    else if (stereo_state == STEREO_LEFT_WAIT) {
      // 左星 SSTV 结束 → 流程完成
      DEBUG_PRINTLN(F("[STEREO] Left SSTV done → stereo capture complete"));
      stereo_state = STEREO_IDLE;
      // TODO: 发 MSG_IMG_META 到地面站 (图像元数据)
    }
  }
}

static void on_wifi_audio(uint8_t sub_id, const uint8_t *data, size_t len) {
  if (audio_get_state() != AUDIO_PLAYING) {
    audio_push_samples(data, len);
    if (audio_buffer_ready() && audio_get_state() == AUDIO_IDLE) {
      DEBUG_PRINTF("[AUDIO] Buffer ready from Sub-%d → SSTV TX\n", sub_id);
      uhf_tx_on();
      delay(100);
      audio_playback_start();
    }
  } else {
    audio_push_samples(data, len);
  }
}

// ── Setup ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_DEBUG_BAUD);
  delay(300);

  Serial.println(F("\n╔══════════════════════════════════════════╗"));
  Serial.println(F("║   1U CubeSat Main Star — ESP32S3 Host  ║"));
  Serial.printf ("║   FW: %-32s ║\n", FIRMWARE_VERSION);
  Serial.println(F("╚══════════════════════════════════════════╝"));

  Serial.printf("[SYS] %s  PSRAM: %u MB  Flash: %u MB\n",
                ESP.getChipModel(),
                ESP.getPsramSize() / (1024 * 1024),
                ESP.getFlashChipSize() / (1024 * 1024));

  // 1. I2C — IMU + INA219
  Serial.print(F("[SYS] I2C... "));
  imu_init(I2C_SDA_PIN, I2C_SCL_PIN);
  char ver[16];
  if (imu_read_version(ver, sizeof(ver))) {
    Serial.printf("IMU v%s, ", ver);
  } else {
    Serial.print(F("IMU not found, "));
  }
  ina_ok = ina.begin(&Wire);
  if (ina_ok) {
    ina.setBusVoltageRange(INA219_CONFIG_BVOLTAGERANGE_16V);
    ina.setGain(INA219_CONFIG_GAIN_8_320MV);
    Serial.println(F("INA219 OK"));
  } else {
    Serial.println(F("INA219 not found"));
  }

  // 2. LoRa
  if (lora_init()) Serial.println(F("[SYS] LoRa: OK"));
  else             Serial.println(F("[SYS] LoRa: FAIL"));

  // 3. UHF
  if (uhf_init())  Serial.println(F("[SYS] UHF: OK"));
  else             Serial.println(F("[SYS] UHF: FAIL"));

  // 4. WiFi AP
  if (wifi_init()) Serial.println(F("[SYS] WiFi: OK"));
  else             Serial.println(F("[SYS] WiFi: FAIL"));

  // 5. Audio
  if (audio_init()) Serial.println(F("[SYS] Audio: OK"));
  else              Serial.println(F("[SYS] Audio: FAIL"));

  // 6. Servo
  if (servo_init()) Serial.println(F("[SYS] Servo: OK"));
  else              Serial.println(F("[SYS] Servo: FAIL"));

  // 7. Power management
  power_init();
  Serial.println(F("[SYS] Power: OK"));

  // 8. Callbacks
  wifi_on_cmd(on_wifi_cmd);
  wifi_on_audio(on_wifi_audio);

  // 9. LED
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.println(F("[SYS] All subsystems initialized."));
  Serial.println(F("----------------------------------------"));
}

// ── Loop ──────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── 1. 读传感器 (10Hz = 100ms) ──
  static uint32_t last_sensor_read = 0;
  if (now - last_sensor_read >= 100) {
    last_sensor_read = now;
    read_sensors();
  }

  // ── 2. 读 LoRa 命令 ──
  if (lora_available()) {
    uint8_t raw[PROTO_MAX_FRAME];
    size_t len = lora_read(raw, sizeof(raw));
    if (len > 0) {
      uint8_t type, seq;
      size_t plen = proto_parse_frame(raw, len, &type, &seq,
                                       cmd_buf, sizeof(cmd_buf));
      if (plen > 0) handle_lora_cmd(type, cmd_buf, plen);
    }
  }

  // ── 3. WiFi 管理 ──
  wifi_update();

  // ── 4. 音频播放监控 ──
  static bool was_playing = false;
  if (audio_get_state() == AUDIO_PLAYING) {
    was_playing = true;
  } else if (was_playing) {
    was_playing = false;
    audio_playback_stop();
    uhf_tx_off();
    DEBUG_PRINTLN(F("[AUDIO] SSTV TX complete"));
  }

  // ── 5. 遥测调度 ──
  uint32_t interval = TELEM_FAST_MS;
  uint8_t pwr = power_get_state();
  if (pwr >= PWR_EMERGENCY)       interval = TELEM_FAST_MS * 12;
  else if (pwr >= PWR_WARNING)    interval = TELEM_FAST_MS * 3;

  if (now - last_telem_ms >= interval) {
    last_telem_ms = now;
    send_telem_fast();
  }

  // ── 6. LED 心跳 ──
  static uint32_t last_led = 0;
  static bool led_state = false;
  uint32_t led_iv = (pwr >= PWR_EMERGENCY) ? 2000 :
                    (pwr >= PWR_WARNING)   ? 1000 : 500;
  if (now - last_led >= led_iv) {
    last_led = now; led_state = !led_state;
    digitalWrite(LED_BUILTIN, led_state);
  }

  // ── 7. 立体拍照超时保护 ──
  if (stereo_state != STEREO_IDLE && (now - stereo_start_ms) > STEREO_TIMEOUT_MS) {
    DEBUG_PRINTLN(F("[STEREO] Timeout — resetting"));
    stereo_state = STEREO_IDLE;
  }

  // ── 8. 传感器看门狗 ──
  if (last_sensor_ms > 0 && now - last_sensor_ms > 30000) {
    telem.flags |= STAT_LOW_BATT;  // 复用标志: 传感器离线
  }

  delay(5);
}
