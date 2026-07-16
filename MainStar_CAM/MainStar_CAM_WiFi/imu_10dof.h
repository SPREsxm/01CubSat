//=============================================================================
//  imu_10dof.h — YbImu 10轴传感器驱动 (I2C 寄存器协议)
//
//  传感器: 加速度×3 + 陀螺仪×3 + 磁力计×3 + 气压×1 = 10轴
//  I2C 地址: 0x23
//  寄存器映射: 0x04=accel  0x0A=gyro  0x10=mag  0x32=baro
//              0x16=quat  0x26=euler  0x01=version
//=============================================================================
#ifndef IMU_10DOF_H
#define IMU_10DOF_H

#include <Arduino.h>
#include <Wire.h>

// ── 数据结构 ──────────────────────────────────────────────────────────

struct IMUData {
  float accel[3];     // 加速度 g  (x, y, z)
  float gyro[3];      // 角速度 rad/s
  float mag[3];       // 磁场 uT
  float quat[4];      // 四元数 (w, x, y, z)
  float euler[3];     // 欧拉角 deg (roll, pitch, yaw)
  float baro[4];      // 气压: height(m), temp(°C), pressure(Pa), p_diff
  char  version[8];   // 固件版本
  bool  valid;        // 读取成功?
};

// ── API ───────────────────────────────────────────────────────────────

// 初始化 I2C (指定引脚)
bool imu_init(int sda = 21, int scl = 22);

// 扫描 I2C 总线, 打印设备列表
void imu_scan();

// 读固件版本
bool imu_read_version(char *ver, size_t max_len);

// 读全部数据
bool imu_read_all(IMUData &d);

// 单独读取
bool imu_read_accel(float out[3]);
bool imu_read_gyro(float out[3]);
bool imu_read_mag(float out[3]);
bool imu_read_baro(float out[4]);
bool imu_read_euler(float out[3]);
bool imu_read_quat(float out[4]);

// 打印到串口
void imu_print(const IMUData &d);

#endif
