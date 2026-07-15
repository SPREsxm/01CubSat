//=============================================================================
//  servo_ctrl.h — 滑轨舵机 PWM 控制
//  主星 ESP32S3 LEDC PWM → 滑轨舵机 (伴星释放/回收)
//  50Hz, 500-2500μs 脉冲 → 0°-180°
//=============================================================================
#ifndef SERVO_CTRL_H
#define SERVO_CTRL_H

#include <Arduino.h>
#include "config.h"

// ── 物理参数 (根据实际滑轨标定) ───────────────────────────────────────
#define SERVO_ANGLE_MIN     0
#define SERVO_ANGLE_MAX     180
#define SERVO_TRAVEL_MM     300         // 滑轨总行程 (mm)
#define SERVO_US_PER_DEG    11.11f      // (2500-500)/180
#define SERVO_RAMP_MS       10          // 平滑运动步长 (ms)
#define SERVO_POS_DEADBAND  3           // 位置到达死区 (mm)
#define SERVO_RAMP_STEP_MS  50          // 斜坡步进间隔 (ms)

// ── 公共 API 声明 (实现在 servo_ctrl.cpp) ────────────────────────────

bool     servo_init();
void     servo_set_angle(uint8_t deg);
void     servo_set_position(uint16_t target_mm);
uint16_t servo_get_position();
bool     servo_move_to(uint16_t target_mm, uint16_t speed_mm_per_s = 10);
void     servo_stop();
void     servo_disable();
void     servo_enable();
bool     servo_is_moving();

// ── 内联辅助: mm ↔ 角度 (纯数学, 无状态) ────────────────────────────

static inline uint8_t servo_mm_to_deg(uint16_t mm) {
  if (mm == 0) return 0;
  if (mm >= SERVO_TRAVEL_MM) return SERVO_ANGLE_MAX;
  return (uint8_t)((float)mm / SERVO_TRAVEL_MM * SERVO_ANGLE_MAX);
}

static inline uint16_t servo_deg_to_mm(uint8_t deg) {
  return (uint16_t)((float)deg / SERVO_ANGLE_MAX * SERVO_TRAVEL_MM);
}

#endif
