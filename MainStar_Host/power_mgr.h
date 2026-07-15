//=============================================================================
//  power_mgr.h — 电源管理状态机
//  主星 ESP32S3: 根据 INA219 电压/电流监控系统电源状态
//  5V USB 供电模式 — 阈值简化
//=============================================================================
#ifndef POWER_MGR_H
#define POWER_MGR_H

#include <Arduino.h>
#include "config.h"

// ── 电源状态 ──────────────────────────────────────────────────────────
#define PWR_NORMAL           0       // > 4.5V — 全功能
#define PWR_WARNING          1       // 4.3-4.5V — 限 SSTV/遥测
#define PWR_CRITICAL         2       // 4.0-4.3V — 关 WiFi/摄像头
#define PWR_EMERGENCY        3       // < 4.0V — 仅 LoRa 心跳

// ── 内部状态 ──────────────────────────────────────────────────────────
static uint8_t  _pwr_state = PWR_NORMAL;
static uint8_t  _pwr_debounce_cnt = 0;
static uint8_t  _pwr_last_candidate = PWR_NORMAL;
static float    _pwr_bus_voltage = 5.0f;
static float    _pwr_current_ma = 0.0f;
static float    _pwr_power_mw = 0.0f;
static bool     _pwr_overcurrent = false;

// ── 回调类型 ──────────────────────────────────────────────────────────
typedef void (*pwr_state_cb_t)(uint8_t old_state, uint8_t new_state);
static pwr_state_cb_t _pwr_callback = nullptr;

// ── API ────────────────────────────────────────────────────────────────

// 初始化
static void power_init() {
  _pwr_state = PWR_NORMAL;
  _pwr_debounce_cnt = 0;
  DEBUG_PRINTLN(F("[PWR] Initialized (5V USB mode)"));
}

// 设置回调 (状态变化时触发)
static void power_on_change(pwr_state_cb_t cb) { _pwr_callback = cb; }

// 更新电压/电流读数 (从传感器每 100ms 调用)
static void power_update(float bus_voltage, float current_ma, float power_mw) {
  _pwr_bus_voltage = bus_voltage;
  _pwr_current_ma = current_ma;
  _pwr_power_mw = power_mw;

  // ── 判断目标状态 ──────────────────────────────────────────────────
  uint8_t candidate = PWR_NORMAL;

  if (bus_voltage < VOLTAGE_CRITICAL) {
    candidate = PWR_EMERGENCY;
  } else if (bus_voltage < VOLTAGE_WARNING - 0.1f) {  // 0.1V hysteresis
    candidate = PWR_CRITICAL;
  } else if (bus_voltage < VOLTAGE_NORMAL - 0.1f) {
    candidate = PWR_WARNING;
  }

  // ── 上浮回滞 ──────────────────────────────────────────────────────
  if (_pwr_state == PWR_WARNING && bus_voltage > VOLTAGE_NORMAL + 0.05f) {
    candidate = PWR_NORMAL;
  }
  if (_pwr_state == PWR_CRITICAL && bus_voltage > VOLTAGE_WARNING + 0.05f) {
    candidate = PWR_WARNING;
  }
  if (_pwr_state == PWR_EMERGENCY && bus_voltage > VOLTAGE_CRITICAL + 0.1f) {
    candidate = PWR_CRITICAL;
  }

  // ── 过流保护 ──────────────────────────────────────────────────────
  if (current_ma > CURRENT_MAX_MA) {
    _pwr_overcurrent = true;
    candidate = PWR_CRITICAL;  // 立即降级
  } else {
    _pwr_overcurrent = false;
  }

  // ── 去抖 ──────────────────────────────────────────────────────────
  if (candidate == _pwr_last_candidate) {
    _pwr_debounce_cnt++;
  } else {
    _pwr_last_candidate = candidate;
    _pwr_debounce_cnt = 1;
  }

  if (_pwr_debounce_cnt >= POWER_DEBOUNCE && candidate != _pwr_state) {
    uint8_t old = _pwr_state;
    _pwr_state = candidate;
    _pwr_debounce_cnt = 0;

    DEBUG_PRINTF("[PWR] State: %d → %d (V=%.2fV I=%.0fmA)\n",
                 old, _pwr_state, bus_voltage, current_ma);

    if (_pwr_callback) _pwr_callback(old, _pwr_state);
  }
}

// ── 查询 ──────────────────────────────────────────────────────────────
static uint8_t power_get_state()     { return _pwr_state; }
static float   power_get_voltage()   { return _pwr_bus_voltage; }
static float   power_get_current()   { return _pwr_current_ma; }
static float   power_get_power()     { return _pwr_power_mw; }
static bool    power_is_overcurrent(){ return _pwr_overcurrent; }

// ── 状态名称 ──────────────────────────────────────────────────────────
static const char* power_state_name(uint8_t s) {
  switch (s) {
    case PWR_NORMAL:    return "NORMAL";
    case PWR_WARNING:   return "WARNING";
    case PWR_CRITICAL:  return "CRITICAL";
    case PWR_EMERGENCY: return "EMERGENCY";
    default:            return "UNKNOWN";
  }
}

// ── 建议的动作 ────────────────────────────────────────────────────────
static bool power_sstv_allowed()    { return _pwr_state <= PWR_WARNING; }
static bool power_wifi_allowed()    { return _pwr_state <= PWR_CRITICAL; }
static bool power_servo_allowed()   { return _pwr_state <= PWR_CRITICAL; }
static bool power_camera_allowed()  { return _pwr_state <= PWR_WARNING; }

#endif
