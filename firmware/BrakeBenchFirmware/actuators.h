#pragma once

#include <Arduino.h>
#include <stdint.h>

enum class ActMotion : uint8_t {
  kStopped = 0,
  kDeadtimeWait,
  kExtending,
  kRetracting
};

struct ActuatorSnapshot {
  bool bld_en;
  bool bld_dir_rev;
  bool bld_brk;
  uint8_t bld_pwm_pct;

  uint8_t brake_pct;
  uint32_t brake_pulse_us;

  ActMotion act_motion;
  bool act_dir_retract;
  uint32_t act_run_remaining_ms;
  uint32_t act_cool_remaining_ms;
};

void actuators_init();
void actuators_force_safe();
void actuators_update();

// BLD-300B 飞轮驱动接口
bool actuators_set_bld_en(bool enable, const char** err);
bool actuators_set_bld_pwm(uint8_t percent, const char** err);
bool actuators_set_bld_dir(bool reverse, const char** err);
bool actuators_set_bld_brk(bool brake_on, const char** err);

// 独立机轮电刹接口 (0..100% -> 1000..2000 us @ 50 Hz)
bool actuators_set_brake_pct(uint8_t percent, const char** err);

// 电动推杆接口 (含 10% 工作制与换向死区保护)
bool actuators_act_move(bool retract, uint32_t duration_ms, const char** err);
void actuators_act_stop();

ActuatorSnapshot actuators_get_snapshot();
const char* actuators_motion_name(ActMotion motion);
