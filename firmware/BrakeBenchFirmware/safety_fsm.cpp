#include "safety_fsm.h"

#include <stdio.h>
#include <string.h>

#include "actuators.h"
#include "board_config.h"

namespace {
BenchState g_state = BenchState::kInit;
uint32_t g_fault_flags = kFaultNone;
uint32_t g_last_fault_flags = kFaultNone;

bool g_wdi_level = false;
uint32_t g_last_wdi_toggle_ms = 0;

bool g_act_nsleep_level = false;
uint32_t g_session_timeout_ms = Config::kDefaultSessionTimeoutMs;
uint32_t g_last_session_ms = 0;
uint32_t g_max_loop_us = 0;

// ARM_REQ 非阻塞脉冲状态机
enum class ArmSeqPhase : uint8_t {
  kIdle = 0,
  kPulseHigh,
  kWaitVerify
};
ArmSeqPhase g_arm_phase = ArmSeqPhase::kIdle;
uint32_t g_arm_phase_start_ms = 0;

#if !USE_V2_BOARD_HW
// 裸板仿真内部状态（严格复现 P13/P15 硬件 74HC74 锁存与 TPS3431 看门狗行为）
bool g_sim_estop = false;
bool g_sim_nfault = false;
bool g_sim_bld_alm = false;
bool g_sim_armed = false;
bool g_sim_wdi_freeze = false;
uint32_t g_sim_last_wdi_edge_ms = 0;
bool g_sim_wdt_tripped = false;
#endif

void set_act_nsleep(bool high) {
  g_act_nsleep_level = high;
  digitalWrite(Pins::kActNsleep, high ? HIGH : LOW);
#if !USE_V2_BOARD_HW
  if (!high) {
    // P15 硬件行为：ACT_NSLEEP=0 立即异步清零 74HC74，撤销 ACT_ARMED
    g_sim_armed = false;
  }
#endif
}

SafetyInputs read_inputs() {
  SafetyInputs in{};
#if USE_V2_BOARD_HW
  const bool nfault_raw = (digitalRead(Pins::kActNfault) == HIGH);
  const bool estop_raw = (digitalRead(Pins::kEstopSense) == HIGH);
  const bool bld_alm_raw = (digitalRead(Pins::kBldAlm) == HIGH);
  const bool armed_raw = (digitalRead(Pins::kActArmed) == HIGH);

  in.act_nfault_triggered = Polarity::kActNfaultActiveLow ? !nfault_raw : nfault_raw;
  in.estop_triggered = Polarity::kEstopActiveLow ? !estop_raw : estop_raw;
  in.bld_alm_triggered = Polarity::kBldAlmActiveLow ? !bld_alm_raw : bld_alm_raw;
  in.hw_armed = Polarity::kActArmedActiveHigh ? armed_raw : !armed_raw;
#else
  in.act_nfault_triggered = g_sim_nfault || g_sim_wdt_tripped;
  in.estop_triggered = g_sim_estop;
  in.bld_alm_triggered = g_sim_bld_alm;
  if (in.act_nfault_triggered || in.estop_triggered || !g_act_nsleep_level) {
    // 硬件清零优先，且故障恢复后不会自动置回 true
    g_sim_armed = false;
  }
  in.hw_armed = g_sim_armed;
#endif
  return in;
}

void enter_fault_latch(uint32_t new_fault_bits) {
  g_fault_flags |= new_fault_bits;
  g_last_fault_flags = g_fault_flags;
  g_arm_phase = ArmSeqPhase::kIdle;
  digitalWrite(Pins::kArmReq, LOW);
  set_act_nsleep(false);
  actuators_force_safe();
  g_state = BenchState::kFaultLatched;
}

void update_watchdog(uint32_t now_ms) {
#if !USE_V2_BOARD_HW
  if (g_sim_wdi_freeze) {
    if (now_ms - g_sim_last_wdi_edge_ms >= 200) {
      g_sim_wdt_tripped = true;
    }
    return;
  }
#endif
  if (now_ms - g_last_wdi_toggle_ms >= Config::kWdiToggleIntervalMs) {
    g_last_wdi_toggle_ms = now_ms;
    g_wdi_level = !g_wdi_level;
    digitalWrite(Pins::kWdi, g_wdi_level ? HIGH : LOW);
#if !USE_V2_BOARD_HW
    g_sim_last_wdi_edge_ms = now_ms;
    g_sim_wdt_tripped = false;
#endif
  }
}

void update_arm_sequence(uint32_t now_ms, const SafetyInputs& in) {
  if (g_arm_phase == ArmSeqPhase::kIdle) {
    return;
  }
  if (g_arm_phase == ArmSeqPhase::kPulseHigh) {
    if (now_ms - g_arm_phase_start_ms >= Config::kArmPulseWidthMs) {
      digitalWrite(Pins::kArmReq, LOW);
      g_arm_phase = ArmSeqPhase::kWaitVerify;
      g_arm_phase_start_ms = now_ms;
    }
    return;
  }
  if (g_arm_phase == ArmSeqPhase::kWaitVerify) {
    if (in.hw_armed) {
      g_arm_phase = ArmSeqPhase::kIdle;
      g_state = BenchState::kArmed;
      return;
    }
    if (now_ms - g_arm_phase_start_ms >= Config::kArmVerifyTimeoutMs) {
      enter_fault_latch(kFaultArmVerify);
    }
  }
}
}  // namespace

void safety_init() {
  pinMode(Pins::kActNsleep, OUTPUT);
  digitalWrite(Pins::kActNsleep, LOW);

  pinMode(Pins::kArmReq, OUTPUT);
  digitalWrite(Pins::kArmReq, LOW);

  pinMode(Pins::kWdi, OUTPUT);
  digitalWrite(Pins::kWdi, LOW);

#if USE_V2_BOARD_HW
  pinMode(Pins::kActNfault, INPUT);
  pinMode(Pins::kActArmed, INPUT);
  pinMode(Pins::kEstopSense, INPUT);
  pinMode(Pins::kBldAlm, INPUT);
#else
  // 裸板模式下避免浮空引脚引入额外功耗，不依赖其电平
  pinMode(Pins::kActNfault, INPUT_PULLUP);
  pinMode(Pins::kActArmed, INPUT_PULLDOWN);
  pinMode(Pins::kEstopSense, INPUT_PULLUP);
  pinMode(Pins::kBldAlm, INPUT_PULLUP);
  g_sim_last_wdi_edge_ms = millis();
#endif

  g_last_wdi_toggle_ms = millis();
  g_last_session_ms = millis();
  g_state = BenchState::kDisarmed;
  g_fault_flags = kFaultNone;
  g_arm_phase = ArmSeqPhase::kIdle;
}

void safety_update() {
  const uint32_t now_ms = millis();

  // 1. 仅在主控制循环正常推进时喂狗
  update_watchdog(now_ms);

  // 2. 读取硬件保护输入
  const SafetyInputs in = read_inputs();
  uint32_t hw_faults = kFaultNone;
  if (in.act_nfault_triggered) {
    hw_faults |= kFaultActNfault;
  }
  if (in.estop_triggered) {
    hw_faults |= kFaultEstop;
  }
  if (in.bld_alm_triggered) {
    hw_faults |= kFaultBldAlm;
  }

  // 3. 任意硬件故障均立即锁存并撤能
  if (hw_faults != kFaultNone) {
    enter_fault_latch(hw_faults);
    return;
  }

  // 4. 推进非阻塞 ARM 上升沿校验序列
  update_arm_sequence(now_ms, in);

  // 5. ARMED 运行态持续监督硬件许可回读与上位机心跳
  if (g_state == BenchState::kArmed) {
    if (!in.hw_armed) {
      enter_fault_latch(kFaultArmLost);
      return;
    }
    if (now_ms - g_last_session_ms >= g_session_timeout_ms) {
      // 会话超时：撤能并锁存超时标志，要求明确清除或重新使能
      g_fault_flags |= kFaultSessionTimeout;
      g_last_fault_flags = g_fault_flags;
      set_act_nsleep(false);
      actuators_force_safe();
      g_state = BenchState::kDisarmed;
    }
  }
}

void safety_feed_session() {
  g_last_session_ms = millis();
}

bool safety_set_session_timeout(uint32_t timeout_ms) {
  if (timeout_ms < Config::kMinSessionTimeoutMs || timeout_ms > Config::kMaxSessionTimeoutMs) {
    return false;
  }
  g_session_timeout_ms = timeout_ms;
  return true;
}

bool safety_request_arm(const char** reject_reason) {
  if (g_state == BenchState::kFaultLatched) {
    if (reject_reason) *reject_reason = "FAULT_LATCHED_CLEAR_FIRST";
    return false;
  }
  if (g_state == BenchState::kArmed || g_arm_phase != ArmSeqPhase::kIdle) {
    if (reject_reason) *reject_reason = "ALREADY_ARMED_OR_ARMING";
    return false;
  }

  const SafetyInputs in = read_inputs();
  if (in.act_nfault_triggered || in.estop_triggered || in.bld_alm_triggered) {
    enter_fault_latch(
        (in.act_nfault_triggered ? kFaultActNfault : 0) |
        (in.estop_triggered ? kFaultEstop : 0) |
        (in.bld_alm_triggered ? kFaultBldAlm : 0));
    if (reject_reason) *reject_reason = "HW_FAULT_ACTIVE";
    return false;
  }

  // 清除旧的会话超时提示，执行规范的 ARM 序列：
  // 1) ACT_NSLEEP = 1 -> 2) ARM_REQ 0->1 上升沿 -> 3) 回读 ACT_ARMED
  g_fault_flags &= ~kFaultSessionTimeout;
  actuators_force_safe();
  safety_feed_session();

  set_act_nsleep(true);
  digitalWrite(Pins::kArmReq, LOW);
  delayMicroseconds(50);
  digitalWrite(Pins::kArmReq, HIGH);
#if !USE_V2_BOARD_HW
  // 模拟 74HC74 收到新的上升沿且 CLR#=1 时锁存输出
  if (g_act_nsleep_level && !in.act_nfault_triggered && !in.estop_triggered) {
    g_sim_armed = true;
  }
#endif
  g_arm_phase = ArmSeqPhase::kPulseHigh;
  g_arm_phase_start_ms = millis();
  return true;
}

void safety_disarm(const char* /*reason*/) {
  g_arm_phase = ArmSeqPhase::kIdle;
  digitalWrite(Pins::kArmReq, LOW);
  set_act_nsleep(false);
  actuators_force_safe();
  if (g_state != BenchState::kFaultLatched) {
    g_state = BenchState::kDisarmed;
  }
}

bool safety_clear_fault(const char** reject_reason) {
  const SafetyInputs in = read_inputs();
  if (in.act_nfault_triggered || in.estop_triggered || in.bld_alm_triggered) {
    if (reject_reason) *reject_reason = "HW_FAULT_STILL_ACTIVE";
    return false;
  }
  g_fault_flags = kFaultNone;
  g_arm_phase = ArmSeqPhase::kIdle;
  set_act_nsleep(false);
  actuators_force_safe();
  g_state = BenchState::kDisarmed;
  return true;
}

bool safety_is_armed() {
  return g_state == BenchState::kArmed;
}

SafetySnapshot safety_get_snapshot() {
  SafetySnapshot snap{};
  snap.state = g_state;
  snap.fault_flags = g_fault_flags;
  snap.last_clear_reason_flags = g_last_fault_flags;
  snap.inputs = read_inputs();
  snap.wdi_level = g_wdi_level;
  snap.act_nsleep_level = g_act_nsleep_level;
  snap.session_timeout_ms = g_session_timeout_ms;
  snap.session_age_ms = millis() - g_last_session_ms;
  snap.max_loop_us = g_max_loop_us;
  return snap;
}

const char* safety_state_name(BenchState state) {
  switch (state) {
    case BenchState::kInit:
      return "INIT";
    case BenchState::kDisarmed:
      return "DISARMED";
    case BenchState::kArmed:
      return "ARMED";
    case BenchState::kFaultLatched:
      return "FAULT_LATCHED";
  }
  return "UNKNOWN";
}

void safety_format_faults(uint32_t flags, char* buf, size_t buf_size) {
  if (buf_size == 0) return;
  if (flags == kFaultNone) {
    snprintf(buf, buf_size, "NONE");
    return;
  }
  buf[0] = '\0';
  auto append_token = [&](const char* token) {
    const size_t len = strlen(buf);
    if (len + 2 >= buf_size) return;
    if (len > 0) {
      strncat(buf, "|", buf_size - len - 1);
    }
    strncat(buf, token, buf_size - strlen(buf) - 1);
  };
  if (flags & kFaultActNfault) append_token("ACT_NFAULT");
  if (flags & kFaultEstop) append_token("ESTOP");
  if (flags & kFaultBldAlm) append_token("BLD_ALM");
  if (flags & kFaultArmLost) append_token("ARM_LOST");
  if (flags & kFaultArmVerify) append_token("ARM_VERIFY");
  if (flags & kFaultSessionTimeout) append_token("SESSION_TIMEOUT");
}

void safety_record_loop_us(uint32_t loop_us) {
  if (loop_us > g_max_loop_us) {
    g_max_loop_us = loop_us;
  }
}

#if !USE_V2_BOARD_HW
void safety_sim_set_estop(bool active) {
  g_sim_estop = active;
}

void safety_sim_set_nfault(bool active) {
  g_sim_nfault = active;
}

void safety_sim_set_bld_alm(bool active) {
  g_sim_bld_alm = active;
}

void safety_sim_set_wdi_freeze(bool freeze) {
  g_sim_wdi_freeze = freeze;
  if (!freeze) {
    g_sim_last_wdi_edge_ms = millis();
    g_sim_wdt_tripped = false;
  }
}
#endif
