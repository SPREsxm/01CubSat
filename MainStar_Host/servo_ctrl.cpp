//=============================================================================
//  servo_ctrl.cpp — 滑轨舵机 PWM 控制实现
//=============================================================================
#include "servo_ctrl.h"

static uint16_t current_pos_mm = 0;
static uint16_t target_pos_mm = 0;
static bool     servo_enabled = true;
static bool     servo_moving = false;

// Convert mm position to pulse width (us)
// mm_range: 0 to max_travel_mm (e.g., 200mm)
static uint16_t mm_to_us(uint16_t mm, uint16_t max_travel_mm = 200) {
  if (mm > max_travel_mm) mm = max_travel_mm;
  float fraction = (float)mm / (float)max_travel_mm;
  return SERVO_MIN_US + (uint16_t)(fraction * (SERVO_MAX_US - SERVO_MIN_US));
}

// Write pulse width in microseconds to LEDC
static void servo_write_us(uint16_t us) {
  if (us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;

  // LEDC duty: (us / 20000us) * (2^bit_depth - 1)
  // For 50Hz (20ms period), 16-bit resolution
  uint32_t duty = ((uint32_t)us * 65535) / 20000;
  ledcWrite(SERVO_LEDC_CH, duty);
}

// ── Public API ─────────────────────────────────────────────────────────

bool servo_init() {
  // Configure LEDC for servo: 50Hz, 16-bit
  if (!ledcAttach(SERVO_PWM_PIN, SERVO_FREQ_HZ, 16)) {
    DEBUG_PRINTLN(F("[SERVO] LEDC attach FAILED"));
    return false;
  }

  // Start at retracted position (0mm = 500us)
  current_pos_mm = 0;
  target_pos_mm = 0;
  servo_write_us(SERVO_MIN_US);

  DEBUG_PRINTLN(F("[SERVO] Ready: 50Hz PWM, 500-2500us"));
  return true;
}

void servo_set_angle(uint8_t angle) {
  if (angle > 180) angle = 180;
  uint16_t us = SERVO_MIN_US + (uint16_t)(angle * SERVO_US_PER_DEG);
  servo_write_us(us);
}

void servo_set_position(uint16_t target_mm) {
  target_pos_mm = target_mm;
  servo_write_us(mm_to_us(target_mm));
  current_pos_mm = target_mm;
}

uint16_t servo_get_position() {
  return current_pos_mm;
}

bool servo_move_to(uint16_t target_mm, uint16_t speed_mm_per_s) {
  if (!servo_enabled) {
    DEBUG_PRINTLN(F("[SERVO] Cannot move: servo disabled"));
    return false;
  }

  if (abs((int)target_mm - (int)current_pos_mm) < SERVO_POS_DEADBAND) {
    return true;  // Already at target
  }

  target_pos_mm = target_mm;
  servo_moving = true;

  int16_t direction = (target_mm > current_pos_mm) ? 1 : -1;
  uint16_t total_distance = abs((int)target_mm - (int)current_pos_mm);
  uint16_t step_count = total_distance / speed_mm_per_s;
  if (step_count == 0) step_count = 1;

  DEBUG_PRINTF("[SERVO] Moving %u→%u mm @ %u mm/s (%u steps)\n",
               current_pos_mm, target_mm, speed_mm_per_s, step_count);

  for (uint16_t i = 0; i < step_count; i++) {
    current_pos_mm += direction * speed_mm_per_s;
    if (direction > 0 && current_pos_mm > target_mm) current_pos_mm = target_mm;
    if (direction < 0 && current_pos_mm < target_mm) current_pos_mm = target_mm;

    servo_write_us(mm_to_us(current_pos_mm));
    delay(SERVO_RAMP_STEP_MS);
  }

  // Final position
  current_pos_mm = target_mm;
  servo_write_us(mm_to_us(current_pos_mm));
  servo_moving = false;

  DEBUG_PRINTF("[SERVO] Arrived at %u mm\n", current_pos_mm);
  return true;
}

void servo_stop() {
  servo_moving = false;
  target_pos_mm = current_pos_mm;
  DEBUG_PRINTLN(F("[SERVO] STOP"));
}

void servo_disable() {
  servo_enabled = false;
  ledcDetach(SERVO_PWM_PIN);
  pinMode(SERVO_PWM_PIN, INPUT);  // High-Z
  DEBUG_PRINTLN(F("[SERVO] Disabled (power save)"));
}

void servo_enable() {
  servo_enabled = true;
  servo_init();
  servo_write_us(mm_to_us(current_pos_mm));
  DEBUG_PRINTLN(F("[SERVO] Enabled"));
}

bool servo_is_moving() {
  return servo_moving;
}
