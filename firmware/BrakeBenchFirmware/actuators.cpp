#include "actuators.h"

#include "board_config.h"
#include "safety_fsm.h"

namespace {
bool g_bld_pwm_ready = false;
bool g_brake_rc_ready = false;

bool g_bld_en = false;
bool g_bld_dir_rev = false;
bool g_bld_brk = false;
uint8_t g_bld_pwm_pct = 0;

uint8_t g_brake_pct = 0;
uint32_t g_brake_pulse_us = Config::kBrakeRcMinUs;

// 推杆运动与 10% 工作制状态
ActMotion g_act_motion = ActMotion::kStopped;
bool g_act_dir_retract = false;
bool g_act_pending_retract = false;
uint32_t g_act_pending_duration_ms = 0;
uint32_t g_act_phase_start_ms = 0;
uint32_t g_act_target_duration_ms = 0;
uint32_t g_act_cool_until_ms = 0;
bool g_act_cooling = false;

constexpr uint32_t kBldMaxDuty = (1UL << Config::kBldPwmBits) - 1;
constexpr uint32_t kBrakeMaxDuty = (1UL << Config::kBrakeRcBits) - 1;

void apply_bld_pwm_hw(uint8_t percent) {
  g_bld_pwm_pct = percent;
  if (!g_bld_pwm_ready) return;
  const uint32_t duty = (static_cast<uint32_t>(percent) * kBldMaxDuty + 50) / 100;
  ledcWrite(Pins::kBldPwm, duty);
}

void apply_brake_rc_hw(uint8_t percent) {
  g_brake_pct = percent;
  g_brake_pulse_us =
      Config::kBrakeRcMinUs +
      (static_cast<uint32_t>(percent) * (Config::kBrakeRcMaxUs - Config::kBrakeRcMinUs) + 50) / 100;
  if (!g_brake_rc_ready) return;
  const uint32_t duty =
      (g_brake_pulse_us * kBrakeMaxDuty + (Config::kBrakeRcPeriodUs / 2)) / Config::kBrakeRcPeriodUs;
  ledcWrite(Pins::kBrakeRcSig, duty);
}

void stop_actuator_hw_and_book_cooling(uint32_t now_ms) {
  digitalWrite(Pins::kActEn, LOW);
  if (g_act_motion == ActMotion::kExtending || g_act_motion == ActMotion::kRetracting) {
    const uint32_t ran_ms = now_ms - g_act_phase_start_ms;
    const uint32_t cool_ms = ran_ms * Config::kActCoolRatio;
    if (cool_ms > 0) {
      g_act_cool_until_ms = now_ms + cool_ms;
      g_act_cooling = true;
    }
  }
  g_act_motion = ActMotion::kStopped;
  g_act_target_duration_ms = 0;
  g_act_pending_duration_ms = 0;
}

uint32_t get_cool_remaining_ms(uint32_t now_ms) {
  if (!g_act_cooling) return 0;
  const int32_t diff = static_cast<int32_t>(g_act_cool_until_ms - now_ms);
  if (diff <= 0) {
    g_act_cooling = false;
    return 0;
  }
  return static_cast<uint32_t>(diff);
}
}  // namespace

void actuators_init() {
  // 先全部置安全低电平
  pinMode(Pins::kBldEn, OUTPUT);
  digitalWrite(Pins::kBldEn, LOW);

  pinMode(Pins::kBldDir, OUTPUT);
  digitalWrite(Pins::kBldDir, LOW);

  pinMode(Pins::kBldBrk, OUTPUT);
  digitalWrite(Pins::kBldBrk, LOW);

  pinMode(Pins::kActEn, OUTPUT);
  digitalWrite(Pins::kActEn, LOW);

  pinMode(Pins::kActDir, OUTPUT);
  digitalWrite(Pins::kActDir, LOW);

  pinMode(Pins::kBldPwm, OUTPUT);
  digitalWrite(Pins::kBldPwm, LOW);

  pinMode(Pins::kBrakeRcSig, OUTPUT);
  digitalWrite(Pins::kBrakeRcSig, LOW);

  g_bld_pwm_ready = ledcAttach(Pins::kBldPwm, Config::kBldPwmFreqHz, Config::kBldPwmBits);
  g_brake_rc_ready = ledcAttach(Pins::kBrakeRcSig, Config::kBrakeRcFreqHz, Config::kBrakeRcBits);

  actuators_force_safe();
}

void actuators_force_safe() {
  const uint32_t now_ms = millis();

  g_bld_en = false;
  g_bld_brk = false;
  digitalWrite(Pins::kBldEn, LOW);
  digitalWrite(Pins::kBldBrk, LOW);
  apply_bld_pwm_hw(0);

  // 独立电刹回到 0%（1000 us 释放脉宽）
  apply_brake_rc_hw(0);

  // 停止推杆并结算冷却时间
  stop_actuator_hw_and_book_cooling(now_ms);
}

void actuators_update() {
  const uint32_t now_ms = millis();
  (void)get_cool_remaining_ms(now_ms);

  if (!safety_is_armed()) {
    if (g_bld_en || g_bld_pwm_pct != 0 || g_bld_brk || g_brake_pct != 0 ||
        g_act_motion != ActMotion::kStopped) {
      actuators_force_safe();
    }
    return;
  }

  if (g_act_motion == ActMotion::kDeadtimeWait) {
    if (now_ms - g_act_phase_start_ms >= Config::kActDirDeadtimeMs) {
      g_act_dir_retract = g_act_pending_retract;
      digitalWrite(Pins::kActDir, g_act_dir_retract ? HIGH : LOW);
      delayMicroseconds(20);
      digitalWrite(Pins::kActEn, HIGH);
      g_act_motion = g_act_dir_retract ? ActMotion::kRetracting : ActMotion::kExtending;
      g_act_phase_start_ms = now_ms;
      g_act_target_duration_ms = g_act_pending_duration_ms;
    }
    return;
  }

  if (g_act_motion == ActMotion::kExtending || g_act_motion == ActMotion::kRetracting) {
    if (now_ms - g_act_phase_start_ms >= g_act_target_duration_ms) {
      stop_actuator_hw_and_book_cooling(now_ms);
    }
  }
}

bool actuators_set_bld_en(bool enable, const char** err) {
  if (!safety_is_armed() && enable) {
    if (err) *err = "NOT_ARMED";
    return false;
  }
  g_bld_en = enable;
  digitalWrite(Pins::kBldEn, enable ? HIGH : LOW);
  if (!enable) {
    apply_bld_pwm_hw(0);
  }
  return true;
}

bool actuators_set_bld_pwm(uint8_t percent, const char** err) {
  if (percent > 100) {
    if (err) *err = "PWM_OUT_OF_RANGE_0_100";
    return false;
  }
  if (!safety_is_armed() && percent > 0) {
    if (err) *err = "NOT_ARMED";
    return false;
  }
  if (!g_bld_pwm_ready) {
    if (err) *err = "BLD_PWM_HW_UNAVAILABLE";
    return false;
  }
  apply_bld_pwm_hw(percent);
  return true;
}

bool actuators_set_bld_dir(bool reverse, const char** err) {
  // 禁止在 BLD 使能或非零 PWM 状态下直接换向
  if (g_bld_en || g_bld_pwm_pct > 0) {
    if (err) *err = "STOP_BLD_BEFORE_DIR_CHANGE";
    return false;
  }
  g_bld_dir_rev = reverse;
  digitalWrite(Pins::kBldDir, reverse ? HIGH : LOW);
  return true;
}

bool actuators_set_bld_brk(bool brake_on, const char** err) {
  if (!safety_is_armed() && brake_on) {
    if (err) *err = "NOT_ARMED";
    return false;
  }
  g_bld_brk = brake_on;
  digitalWrite(Pins::kBldBrk, brake_on ? HIGH : LOW);
  return true;
}

bool actuators_set_brake_pct(uint8_t percent, const char** err) {
  if (percent > 100) {
    if (err) *err = "BRAKE_OUT_OF_RANGE_0_100";
    return false;
  }
  if (!safety_is_armed() && percent > 0) {
    if (err) *err = "NOT_ARMED";
    return false;
  }
  if (!g_brake_rc_ready) {
    if (err) *err = "BRAKE_RC_HW_UNAVAILABLE";
    return false;
  }
  apply_brake_rc_hw(percent);
  return true;
}

bool actuators_act_move(bool retract, uint32_t duration_ms, const char** err) {
  if (!safety_is_armed()) {
    if (err) *err = "NOT_ARMED";
    return false;
  }
  if (duration_ms == 0 || duration_ms > Config::kActMaxSingleRunMs) {
    if (err) *err = "ACT_DURATION_OUT_OF_RANGE";
    return false;
  }

  const uint32_t now_ms = millis();
  if (g_act_motion != ActMotion::kStopped) {
    if (err) *err = "ACT_BUSY_STOP_FIRST";
    return false;
  }

  const uint32_t cool_left = get_cool_remaining_ms(now_ms);
  if (cool_left > 0) {
    if (err) *err = "ACT_COOLING_DUTY_10PCT";
    return false;
  }

  // 如果需要换向，先进入死区等待，否则直接启动
  if (retract != g_act_dir_retract) {
    digitalWrite(Pins::kActEn, LOW);
    g_act_pending_retract = retract;
    g_act_pending_duration_ms = duration_ms;
    g_act_phase_start_ms = now_ms;
    g_act_motion = ActMotion::kDeadtimeWait;
  } else {
    digitalWrite(Pins::kActDir, retract ? HIGH : LOW);
    delayMicroseconds(20);
    digitalWrite(Pins::kActEn, HIGH);
    g_act_phase_start_ms = now_ms;
    g_act_target_duration_ms = duration_ms;
    g_act_motion = retract ? ActMotion::kRetracting : ActMotion::kExtending;
  }
  return true;
}

void actuators_act_stop() {
  stop_actuator_hw_and_book_cooling(millis());
}

ActuatorSnapshot actuators_get_snapshot() {
  const uint32_t now_ms = millis();
  ActuatorSnapshot snap{};
  snap.bld_en = g_bld_en;
  snap.bld_dir_rev = g_bld_dir_rev;
  snap.bld_brk = g_bld_brk;
  snap.bld_pwm_pct = g_bld_pwm_pct;
  snap.brake_pct = g_brake_pct;
  snap.brake_pulse_us = g_brake_pulse_us;
  snap.act_motion = g_act_motion;
  snap.act_dir_retract = g_act_dir_retract;
  snap.act_cool_remaining_ms = get_cool_remaining_ms(now_ms);
  if (g_act_motion == ActMotion::kExtending || g_act_motion == ActMotion::kRetracting) {
    const uint32_t elapsed = now_ms - g_act_phase_start_ms;
    snap.act_run_remaining_ms =
        (elapsed < g_act_target_duration_ms) ? (g_act_target_duration_ms - elapsed) : 0;
  } else {
    snap.act_run_remaining_ms = 0;
  }
  return snap;
}

const char* actuators_motion_name(ActMotion motion) {
  switch (motion) {
    case ActMotion::kStopped:
      return "STOP";
    case ActMotion::kDeadtimeWait:
      return "DEADTIME";
    case ActMotion::kExtending:
      return "EXT";
    case ActMotion::kRetracting:
      return "RET";
  }
  return "UNK";
}
