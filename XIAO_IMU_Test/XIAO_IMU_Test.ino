//=============================================================================
//  XIAO_IMU_Test.ino — XIAO ESP32S3 + YbImu 10-DOF 姿态实时传输测试
//
//  功能:
//    1. 读取 YbImu 10轴传感器 (I2C 0x23) — 加速度/陀螺仪/磁力计/欧拉角/气压
//    2. 打包为 TelemetryFast 二进制帧 (兼容地面站 LoRa 协议)
//    3. 通过 USB Serial 发送到地面站 → 驱动 3D 姿态视图实时旋转
//
//  硬件:
//    - XIAO ESP32S3 Sense 或 XIAO ESP32S3
//    - YbImu 10-DOF 模块 (I2C: SDA=21, SCL=22, 地址=0x23)
//
//  使用:
//    1. 编译上传到 XIAO
//    2. 打开地面站 → 选择 XIAO 的 COM 口 → 点击 "连接"
//    3. 旋转 IMU → 地面站 3D 姿态视图实时跟随
//    4. 串口监视器 (115200 baud) 可查看调试输出
//
//  帧格式 (与 LoRa 协议完全兼容):
//    SYNC(0xA5) LEN TYPE(0x10) SEQ PAYLOAD(25B) CRC16
//=============================================================================

#include <Arduino.h>
#include <Wire.h>

// ═══════════════════════════════════════════════════════════════════════════
// 配置
// ═══════════════════════════════════════════════════════════════════════════
#define IMU_ADDR        0x23      // YbImu I2C 地址
#define I2C_SDA         5         // XIAO 实际接线 SDA
#define I2C_SCL         6         // XIAO 实际接线 SCL
#define SERIAL_BAUD     115200    // USB 串口波特率
#define IMU_RATE_HZ     10        // IMU 读取频率
#define IMU_INTERVAL_MS (1000 / IMU_RATE_HZ)
#define LED_PIN         21        // XIAO 内置 LED (低电平亮)
#define MODE            0         // 0=纯净二进制帧(给地面站)  1=纯净调试文字(给串口监视器)

// ═══════════════════════════════════════════════════════════════════════════
// LoRa 协议常量 (与 MainStar_Host/protocol.h 一致)
// ═══════════════════════════════════════════════════════════════════════════
#define PROTO_SYNC          0xA5
#define PROTO_HEADER_LEN    4
#define PROTO_CRC_LEN       2

#define MSG_TELEM_FAST      0x10
#define MSG_TELEM_SLOW      0x11

// ═══════════════════════════════════════════════════════════════════════════
// TelemetryFast 结构体 (与 MainStar_Host/protocol.h 完全一致, 25字节 packed)
// ═══════════════════════════════════════════════════════════════════════════
#pragma pack(push, 1)
struct TelemetryFast {
  uint8_t  flags;           // 状态标志
  uint16_t busV_mV;         // 总线电压 mV
  int16_t  current_mA;      // 电流 mA
  int16_t  power_mW;        // 功率 mW
  int16_t  accelX_g1000;    // 加速度 X (g × 1000)
  int16_t  accelY_g1000;    // 加速度 Y (g × 1000)
  int16_t  accelZ_g1000;    // 加速度 Z (g × 1000)
  int16_t  gyroZ_dps10;     // 陀螺 Z (°/s × 10)
  uint16_t pressure_hPa10;  // 气压 (hPa × 10)
  int16_t  temp_C10;        // 温度 (°C × 10)
  uint16_t heading_deg10;   // 航向角 (° × 10)
  uint8_t  subL_rssi;       // 左伴星 RSSI
  uint8_t  subR_rssi;       // 右伴星 RSSI
  uint16_t servo_pos_mm;    // 舵机位置 mm
};
#pragma pack(pop)

// ═══════════════════════════════════════════════════════════════════════════
// CRC16-CCITT 查表 (poly 0x1021, init 0xFFFF)
// ═══════════════════════════════════════════════════════════════════════════
static const uint16_t CRC16_TABLE[256] = {
  0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
  0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
  0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
  0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
  0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
  0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
  0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
  0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
  0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,
  0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
  0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,
  0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
  0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,
  0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
  0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,
  0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
  0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
  0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
  0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
  0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
  0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
  0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
  0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
  0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
  0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
  0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
  0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
  0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
  0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
  0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
  0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
  0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
};

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    uint8_t idx = ((crc >> 8) ^ data[i]) & 0xFF;
    crc = (crc << 8) ^ CRC16_TABLE[idx];
  }
  return crc;
}

// ═══════════════════════════════════════════════════════════════════════════
// 帧组装
// ═══════════════════════════════════════════════════════════════════════════

// 将 TelemetryFast 打包为 25 字节 payload (big-endian, 与 protocol.py 一致)
void telemetry_pack(const TelemetryFast &t, uint8_t *buf) {
  buf[0]  = t.flags;
  buf[1]  = (t.busV_mV >> 8) & 0xFF;
  buf[2]  = t.busV_mV & 0xFF;
  buf[3]  = (t.current_mA >> 8) & 0xFF;
  buf[4]  = t.current_mA & 0xFF;
  buf[5]  = (t.power_mW >> 8) & 0xFF;
  buf[6]  = t.power_mW & 0xFF;
  buf[7]  = (t.accelX_g1000 >> 8) & 0xFF;
  buf[8]  = t.accelX_g1000 & 0xFF;
  buf[9]  = (t.accelY_g1000 >> 8) & 0xFF;
  buf[10] = t.accelY_g1000 & 0xFF;
  buf[11] = (t.accelZ_g1000 >> 8) & 0xFF;
  buf[12] = t.accelZ_g1000 & 0xFF;
  buf[13] = (t.gyroZ_dps10 >> 8) & 0xFF;
  buf[14] = t.gyroZ_dps10 & 0xFF;
  buf[15] = (t.pressure_hPa10 >> 8) & 0xFF;
  buf[16] = t.pressure_hPa10 & 0xFF;
  buf[17] = (t.temp_C10 >> 8) & 0xFF;
  buf[18] = t.temp_C10 & 0xFF;
  buf[19] = (t.heading_deg10 >> 8) & 0xFF;
  buf[20] = t.heading_deg10 & 0xFF;
  buf[21] = t.subL_rssi;
  buf[22] = t.subR_rssi;
  buf[23] = (t.servo_pos_mm >> 8) & 0xFF;
  buf[24] = t.servo_pos_mm & 0xFF;
}

// 构建完整 LoRa 帧: SYNC + LEN + TYPE + SEQ + payload + CRC16
// 返回帧总长度
size_t build_frame(uint8_t *frame, size_t max_len,
                   uint8_t msg_type, uint8_t seq,
                   const uint8_t *payload, size_t payload_len) {
  if (payload_len > 240) return 0;
  size_t total = PROTO_HEADER_LEN + payload_len + PROTO_CRC_LEN;
  if (total > max_len) return 0;

  frame[0] = PROTO_SYNC;
  frame[1] = (uint8_t)payload_len;
  frame[2] = msg_type;
  frame[3] = seq;
  if (payload && payload_len > 0) {
    memcpy(&frame[4], payload, payload_len);
  }

  // CRC over LEN+TYPE+SEQ+payload
  uint16_t crc = crc16_ccitt(&frame[1], payload_len + 3);
  frame[PROTO_HEADER_LEN + payload_len]     = (crc >> 8) & 0xFF;
  frame[PROTO_HEADER_LEN + payload_len + 1] = crc & 0xFF;

  return total;
}

// ═══════════════════════════════════════════════════════════════════════════
// YbImu 10-DOF I2C 驱动 (精简版)
// ═══════════════════════════════════════════════════════════════════════════

// 寄存器地址
#define REG_VERSION  0x01
#define REG_ACCEL    0x04
#define REG_GYRO     0x0A
#define REG_MAG      0x10
#define REG_QUAT     0x16
#define REG_EULER    0x26
#define REG_BARO     0x32

// I2C 写寄存器 (无数据)
static void imu_write_reg(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.endTransmission();
}

// I2C 读寄存器 → N 字节
static bool imu_read_reg(uint8_t reg, uint8_t *data, size_t len) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, len) != len) return false;
  for (size_t i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

// int16 小端解码
static inline int16_t to_i16(const uint8_t *b) {
  return (int16_t)((b[1] << 8) | b[0]);
}

// float32 IEEE754 解码
static inline float to_f32(const uint8_t *b) {
  float v; memcpy(&v, b, 4); return v;
}

// 读加速度 ±16g → g
bool imu_read_accel(float out[3]) {
  uint8_t buf[6];
  if (!imu_read_reg(REG_ACCEL, buf, 6)) return false;
  const float k = 16.0f / 32767.0f;
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

// 读陀螺仪 ±2000°/s → rad/s
bool imu_read_gyro(float out[3]) {
  uint8_t buf[6];
  if (!imu_read_reg(REG_GYRO, buf, 6)) return false;
  const float k = (2000.0f / 32767.0f) * (PI / 180.0f);
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

// 读磁力计 ±800µT
bool imu_read_mag(float out[3]) {
  uint8_t buf[6];
  if (!imu_read_reg(REG_MAG, buf, 6)) return false;
  const float k = 800.0f / 32767.0f;
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

// 读欧拉角 rad → deg
bool imu_read_euler(float out[3]) {
  uint8_t buf[12];
  if (!imu_read_reg(REG_EULER, buf, 12)) return false;
  out[0] = to_f32(&buf[0]) * 57.2957795f;   // Roll  rad→deg
  out[1] = to_f32(&buf[4]) * 57.2957795f;   // Pitch
  out[2] = to_f32(&buf[8]) * 57.2957795f;   // Yaw
  return true;
}

// 读气压: height(m), temp(C), pressure(Pa), p_diff
bool imu_read_baro(float out[4]) {
  uint8_t buf[16];
  if (!imu_read_reg(REG_BARO, buf, 16)) return false;
  out[0] = to_f32(&buf[0]);
  out[1] = to_f32(&buf[4]);
  out[2] = to_f32(&buf[8]);
  out[3] = to_f32(&buf[12]);
  return true;
}

// I2C 扫描
void imu_scan() {
  Serial.print("[IMU] I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.println(n ? "" : " none");
}

// ═══════════════════════════════════════════════════════════════════════════
// 全局状态
// ═══════════════════════════════════════════════════════════════════════════
static uint8_t   g_seq = 0;          // 帧序号
static uint32_t  g_last_ms = 0;      // 上次读取时间
static uint32_t  g_frame_count = 0;  // 已发送帧数
static bool      g_imu_ok = false;   // IMU 是否正常

// ═══════════════════════════════════════════════════════════════════════════
// Setup
// ═══════════════════════════════════════════════════════════════════════════
void setup() {
  // LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // 初始灭

  // USB Serial
  Serial.begin(SERIAL_BAUD);
  delay(500);

#if MODE == 1
  Serial.println();
  Serial.println("========================================");
  Serial.println(" XIAO IMU Test — 10-DOF Attitude Stream");
  Serial.println("========================================");
  Serial.printf(" Baud: %d  |  Rate: %d Hz\n", SERIAL_BAUD, IMU_RATE_HZ);
  Serial.printf(" Frame: SYNC+LEN+TYPE+SEQ+25B+CRC16 = 31B\n");
  Serial.println();
#endif

  // I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

#if MODE == 1
  Serial.printf("[I2C] SDA=%d SCL=%d @400kHz\n", I2C_SDA, I2C_SCL);
  imu_scan();
#endif

  // 读 IMU 版本
  uint8_t ver[3];
  if (imu_read_reg(REG_VERSION, ver, 3)) {
#if MODE == 1
    Serial.printf("[IMU] Version: %d.%d.%d\n", ver[0], ver[1], ver[2]);
#endif
    g_imu_ok = true;
  } else {
#if MODE == 1
    Serial.println("[IMU] NOT FOUND — check wiring (SDA=5, SCL=6, VCC=3V3, GND)");
#endif
    g_imu_ok = false;
  }

#if MODE == 1
  Serial.println();
  Serial.println("Ready. Streaming TelemetryFast frames...");
  Serial.println("Open Ground Station -> select this COM port -> Connect");
  Serial.println("========================================");
  Serial.println();
#endif
}

// ═══════════════════════════════════════════════════════════════════════════
// Loop — 10Hz IMU 读取 + 打包发送
// ═══════════════════════════════════════════════════════════════════════════
void loop() {
  if (millis() - g_last_ms < IMU_INTERVAL_MS) {
    return;  // 未到采样时刻
  }
  g_last_ms = millis();

  // LED 闪烁 (表示活动)
  digitalWrite(LED_PIN, (g_frame_count % 2 == 0) ? LOW : HIGH);

  // ── 读取 IMU ──────────────────────────────────────────────────────
  float accel[3]  = {0, 0, 0};
  float gyro[3]   = {0, 0, 0};
  float mag[3]    = {0, 0, 0};
  float euler[3]  = {0, 0, 0};
  float baro[4]   = {0, 0, 0, 0};

  bool ok = true;
  if (g_imu_ok) {
    if (!imu_read_accel(accel)) ok = false;
    if (!imu_read_gyro(gyro))   ok = false;
    if (!imu_read_mag(mag))     ok = false;
    if (!imu_read_euler(euler)) ok = false;
    imu_read_baro(baro);  // 气压可选, 不影响姿态
  } else {
    // IMU 未找到: 生成模拟数据用于测试通信链路
    static float t = 0;
    t += 0.1f;
    euler[0] = 30.0f * sinf(t * 0.5f);       // roll:  ±30° 正弦
    euler[1] = 20.0f * cosf(t * 0.7f);       // pitch: ±20° 余弦
    euler[2] = fmodf(t * 15.0f, 360.0f);     // yaw:   持续旋转
    accel[0] = sinf(euler[1] * PI / 180.0f);
    accel[1] = sinf(euler[0] * PI / 180.0f);
    accel[2] = 1.0f;
    gyro[2]  = 15.0f * PI / 180.0f;          // ~15°/s
    baro[1]  = 25.0f;
    baro[2]  = 101325.0f;
  }

  // ── 打包 TelemetryFast ────────────────────────────────────────────
  TelemetryFast telem;
  memset(&telem, 0, sizeof(telem));

  telem.flags           = 0;
  telem.busV_mV         = 5000;    // USB 供电 ~5V
  telem.current_mA      = 120;     // 典型值 ~120mA
  telem.power_mW        = 600;     // 5V × 120mA
  telem.accelX_g1000    = (int16_t)(accel[0] * 1000.0f);
  telem.accelY_g1000    = (int16_t)(accel[1] * 1000.0f);
  telem.accelZ_g1000    = (int16_t)(accel[2] * 1000.0f);
  telem.gyroZ_dps10     = (int16_t)(gyro[2] * 180.0f / PI * 10.0f);  // rad/s→°/s×10
  telem.pressure_hPa10  = (uint16_t)(baro[2] / 10.0f);                // Pa→hPa×10
  telem.temp_C10        = (int16_t)(baro[1] * 10.0f);
  telem.heading_deg10   = (uint16_t)(euler[2] * 10.0f);               // deg→deg×10
  telem.subL_rssi       = 0;
  telem.subR_rssi       = 0;
  telem.servo_pos_mm    = 0;

  // ── 构建帧 ────────────────────────────────────────────────────────
  uint8_t payload[25];
  telemetry_pack(telem, payload);

  uint8_t frame[64];
  size_t frame_len = build_frame(frame, sizeof(frame),
                                  MSG_TELEM_FAST, g_seq, payload, 25);

  // ── 发送 ──────────────────────────────────────────────────────────
#if MODE == 0
  if (frame_len > 0) {
    Serial.write(frame, frame_len);
  }
#endif

  g_seq++;
  g_frame_count++;

  // ── 调试输出 (每 10 帧输出一行) ───────────────────────────────────
#if MODE == 1
  if (g_frame_count % 10 == 0) {
    Serial.printf("[%5u] ", g_frame_count);
    if (g_imu_ok) {
      Serial.printf("R%+6.1f P%+6.1f Y%+6.1f  ",
                    euler[0], euler[1], euler[2]);
      Serial.printf("GZ=%+6.1f°/s  ", gyro[2] * 180.0f / PI);
    } else {
      Serial.printf("SIM: R%+5.0f P%+5.0f Y%+5.0f  ",
                    euler[0], euler[1], euler[2]);
    }
    Serial.printf("T=%.1f°C P=%.0fhPa\n", baro[1], baro[2] / 100.0f);
  }
#endif
}
