//=============================================================================
//  power_mgr.h — 电源管理状态机 v0.2
//
//  策略:
//    主星电压 < 4.3V  →  禁止拍照 (摄像头关闭)
//    伴星电压 < 4.3V  →  禁止拍照 (两颗伴星都不拍)
//    通信 (WiFi/LoRa/UHF) 永远不关
//    遥测间隔根据电压自适应, 但永远不停止
//
//  伴星电压通过 WiFi 心跳上报 → 缓存在 _sub_voltage[2]
//=============================================================================
#ifndef POWER_MGR_H
#define POWER_MGR_H

#include <Arduino.h>
#include "config.h"

// ── 电源状态 ──────────────────────────────────────────────────────────
#define PWR_NORMAL           0       // > 4.5V — 全功能
#define PWR_WARNING          1       // 4.3-4.5V — 禁止摄像头
#define PWR_CRITICAL         2       // < 4.3V — 禁止摄像头 + 降低遥测

static uint8_t  _pwr_state = PWR_NORMAL;
static uint8_t  _pwr_debounce_cnt = 0;
static uint8_t  _pwr_last_candidate = PWR_NORMAL;
static float    _pwr_bus_voltage = 5.0f;
static float    _pwr_current_ma = 0.0f;
static float    _pwr_power_mw = 0.0f;
static bool     _pwr_overcurrent = false;

// 伴星电压缓存 (通过 WiFi 心跳更新)
static float    _sub_voltage[2] = { 5.0f, 5.0f };  // [0]=左, [1]=右

typedef void (*pwr_state_cb_t)(uint8_t old_state, uint8_t new_state);
static pwr_state_cb_t _pwr_callback = nullptr;

// ── 更新伴星电压 (心跳时调用) ────────────────────────────────────────
static void power_set_sub_voltage(uint8_t sub_id, float v) {
  if (sub_id == 1) _sub_voltage[0] = v;
  if (sub_id == 2) _sub_voltage[1] = v;
}

static float power_get_sub_voltage(uint8_t sub_id) {
  if (sub_id == 1) return _sub_voltage[0];
  if (sub_id == 2) return _sub_voltage[1];
  return 0;
}

// ── 主星 INA219 数据更新 (100ms 周期) ─────────────────────────────────
static void power_update(float bus_voltage, float current_ma, float power_mw) {
  _pwr_bus_voltage = bus_voltage;
  _pwr_current_ma = current_ma;
  _pwr_power_mw = power_mw;

  uint8_t candidate = PWR_NORMAL;

  if (bus_voltage < VOLTAGE_CRITICAL) {
    candidate = PWR_CRITICAL;
  } else if (bus_voltage < VOLTAGE_WARNING) {
    candidate = PWR_WARNING;
  } else {
    candidate = PWR_NORMAL;
  }

  // 上浮回滞
  if (_pwr_state == PWR_WARNING  && bus_voltage > VOLTAGE_WARNING + 0.1f)  candidate = PWR_NORMAL;
  if (_pwr_state == PWR_CRITICAL && bus_voltage > VOLTAGE_WARNING + 0.1f)  candidate = PWR_WARNING;

  // 过流保护
  if (current_ma > CURRENT_MAX_MA) { _pwr_overcurrent = true;  candidate = PWR_WARNING; }
  else                              { _pwr_overcurrent = false; }

  // 去抖
  if (candidate == _pwr_last_candidate) _pwr_debounce_cnt++;
  else { _pwr_last_candidate = candidate; _pwr_debounce_cnt = 1; }

  if (_pwr_debounce_cnt >= POWER_DEBOUNCE && candidate != _pwr_state) {
    uint8_t old = _pwr_state; _pwr_state = candidate; _pwr_debounce_cnt = 0;
    DEBUG_PRINTF("[PWR] %d→%d (V=%.2f I=%.0fmA)\n", old, _pwr_state, bus_voltage, current_ma);
    if (_pwr_callback) _pwr_callback(old, _pwr_state);
  }
}

// ── 权限检查 ──────────────────────────────────────────────────────────

// 摄像头: 主星 < 4.3V  或  任意伴星 < 4.3V  →  禁止拍照
static bool power_camera_allowed() {
  if (_pwr_bus_voltage < VOLTAGE_WARNING) return false;   // 主星电压低
  if (_sub_voltage[0] < VOLTAGE_WARNING)  return false;   // 左伴星电压低
  if (_sub_voltage[1] < VOLTAGE_WARNING)  return false;   // 右伴星电压低
  return true;
}

// SSTV: 主星电压正常即可 (SSTV 不消耗伴星电量)
static bool power_sstv_allowed()   { return _pwr_bus_voltage >= VOLTAGE_WARNING; }

// 舵机: 始终允许 (通信不关 → 舵机命令始终可接收)
static bool power_servo_allowed()  { return true; }

// WiFi: 永远不关
static bool power_wifi_allowed()   { return true; }

// ── 查询 ──────────────────────────────────────────────────────────────
static void     power_init()         { _pwr_state = PWR_NORMAL; _pwr_debounce_cnt = 0; }
static uint8_t  power_get_state()    { return _pwr_state; }
static float    power_get_voltage()  { return _pwr_bus_voltage; }
static float    power_get_current()  { return _pwr_current_ma; }
static float    power_get_power()    { return _pwr_power_mw; }
static bool     power_is_overcurrent(){ return _pwr_overcurrent; }
static void     power_on_change(pwr_state_cb_t cb) { _pwr_callback = cb; }

static const char* power_state_name(uint8_t s) {
  switch (s) {
    case PWR_NORMAL:   return "NORMAL";
    case PWR_WARNING:  return "WARNING";
    case PWR_CRITICAL: return "CRITICAL";
    default:           return "?";
  }
}

#endif
