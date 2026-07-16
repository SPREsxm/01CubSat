//=============================================================================
//  imu_10dof.cpp — YbImu 10轴 IMU 驱动实现
//
//  I2C 寄存器协议:
//  - 写寄存器地址 → 读 N 字节
//  - 原始数据 int16 → float 换算
//  - 四元数/欧拉角/气压 直接用 IEEE754 float
//=============================================================================
#include "imu_10dof.h"
#include "config.h"

#define IMU_ADDR  0x23

// 寄存器
#define REG_VERSION  0x01
#define REG_ACCEL    0x04
#define REG_GYRO     0x0A
#define REG_MAG      0x10
#define REG_QUAT     0x16
#define REG_EULER    0x26
#define REG_BARO     0x32

// ── I2C 读写 ──────────────────────────────────────────────────────────

static int imu_write_reg(uint8_t reg, const uint8_t *data, size_t len) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  for (size_t i = 0; i < len; i++) Wire.write(data[i]);
  return Wire.endTransmission();
}

static int imu_read_reg(uint8_t reg, uint8_t *data, size_t len) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(IMU_ADDR, len) != len) return -2;
  for (size_t i = 0; i < len; i++) data[i] = Wire.read();
  return 0;
}

// ── 数据转换 ──────────────────────────────────────────────────────────

static inline int16_t to_i16(const uint8_t *b) {
  return (int16_t)((b[1] << 8) | b[0]);
}

static inline float to_f32(const uint8_t *b) {
  float v; memcpy(&v, b, 4); return v;
}

// ── Public API ─────────────────────────────────────────────────────────

bool imu_init(int sda, int scl) {
  Wire.begin(sda, scl);
  Wire.setClock(400000);
  return true;
}

void imu_scan() {
  Serial.print("[IMU] I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.println(n ? "" : " none");
}

bool imu_read_version(char *ver, size_t max_len) {
  uint8_t buf[3];
  if (imu_read_reg(REG_VERSION, buf, 3) != 0) return false;
  snprintf(ver, max_len, "%u.%u.%u", buf[0], buf[1], buf[2]);
  return true;
}

bool imu_read_accel(float out[3]) {
  uint8_t buf[6];
  if (imu_read_reg(REG_ACCEL, buf, 6) != 0) return false;
  const float k = 16.0f / 32767.0f;  // ±16g
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

bool imu_read_gyro(float out[3]) {
  uint8_t buf[6];
  if (imu_read_reg(REG_GYRO, buf, 6) != 0) return false;
  const float k = (2000.0f / 32767.0f) * (PI / 180.0f);  // ±2000°/s → rad/s
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

bool imu_read_mag(float out[3]) {
  uint8_t buf[6];
  if (imu_read_reg(REG_MAG, buf, 6) != 0) return false;
  const float k = 800.0f / 32767.0f;  // ±800µT
  out[0] = to_i16(&buf[0]) * k;
  out[1] = to_i16(&buf[2]) * k;
  out[2] = to_i16(&buf[4]) * k;
  return true;
}

bool imu_read_baro(float out[4]) {
  uint8_t buf[16];
  if (imu_read_reg(REG_BARO, buf, 16) != 0) return false;
  out[0] = to_f32(&buf[0]);   // height (m)
  out[1] = to_f32(&buf[4]);   // temp (°C)
  out[2] = to_f32(&buf[8]);   // pressure (Pa)
  out[3] = to_f32(&buf[12]);  // pressure diff
  return true;
}

bool imu_read_euler(float out[3]) {
  uint8_t buf[12];
  if (imu_read_reg(REG_EULER, buf, 12) != 0) return false;
  out[0] = to_f32(&buf[0]) * 57.2957795f;   // roll  rad→deg
  out[1] = to_f32(&buf[4]) * 57.2957795f;   // pitch
  out[2] = to_f32(&buf[8]) * 57.2957795f;   // yaw
  return true;
}

bool imu_read_quat(float out[4]) {
  uint8_t buf[16];
  if (imu_read_reg(REG_QUAT, buf, 16) != 0) return false;
  out[0] = to_f32(&buf[0]);   // w
  out[1] = to_f32(&buf[4]);   // x
  out[2] = to_f32(&buf[8]);   // y
  out[3] = to_f32(&buf[12]);  // z
  return true;
}

bool imu_read_all(IMUData &d) {
  memset(&d, 0, sizeof(d));
  bool ok = true;
  if (!imu_read_accel(d.accel)) ok = false;
  if (!imu_read_gyro(d.gyro))   ok = false;
  if (!imu_read_mag(d.mag))     ok = false;
  if (!imu_read_quat(d.quat))   ok = false;
  if (!imu_read_euler(d.euler)) ok = false;
  if (!imu_read_baro(d.baro))   ok = false;
  d.valid = ok;
  return ok;
}

void imu_print(const IMUData &d) {
  Serial.println("── IMU 10-DOF ──");
  Serial.printf("Accel(g):     % 7.3f  % 7.3f  % 7.3f\n", d.accel[0], d.accel[1], d.accel[2]);
  Serial.printf("Gyro(rad/s):  % 7.3f  % 7.3f  % 7.3f\n", d.gyro[0],  d.gyro[1],  d.gyro[2]);
  Serial.printf("Mag(uT):      % 7.1f  % 7.1f  % 7.1f\n", d.mag[0],   d.mag[1],   d.mag[2]);
  Serial.printf("Euler(deg):   R% 6.1f  P% 6.1f  Y% 6.1f\n", d.euler[0], d.euler[1], d.euler[2]);
  Serial.printf("Baro:  h=%.1fm  T=%.1f°C  P=%.0fPa\n", d.baro[0], d.baro[1], d.baro[2]);
  Serial.printf("Version: %s\n", d.version);
}
