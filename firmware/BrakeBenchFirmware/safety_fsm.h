#pragma once

#include <Arduino.h>
#include <stdint.h>

enum class BenchState : uint8_t {
  kInit = 0,
  kDisarmed,
  kArmed,
  kFaultLatched
};

enum FaultBits : uint32_t {
  kFaultNone = 0,
  kFaultActNfault = 1UL << 0,      // 硬件 ACT_NFAULT 拉低（欠压/看门狗/推杆过流）
  kFaultEstop = 1UL << 1,          // 急停触发
  kFaultBldAlm = 1UL << 2,         // BLD-300B 驱动器报警
  kFaultArmLost = 1UL << 3,        // ARMED 期间硬件 ACT_ARMED 意外跌落
  kFaultArmVerify = 1UL << 4,      // 发出 ARM_REQ 后未检测到 ACT_ARMED 锁存
  kFaultSessionTimeout = 1UL << 5  // 上位机心跳超时（触发安全撤能）
};

struct SafetyInputs {
  bool act_nfault_triggered;
  bool estop_triggered;
  bool bld_alm_triggered;
  bool hw_armed;
};

struct SafetySnapshot {
  BenchState state;
  uint32_t fault_flags;
  uint32_t last_clear_reason_flags;
  SafetyInputs inputs;
  bool wdi_level;
  bool act_nsleep_level;
  uint32_t session_timeout_ms;
  uint32_t session_age_ms;
  uint32_t max_loop_us;
};

void safety_init();
void safety_update();

// 通信心跳续命
void safety_feed_session();
bool safety_set_session_timeout(uint32_t timeout_ms);

// 状态控制请求（由命令层调用）
bool safety_request_arm(const char** reject_reason);
void safety_disarm(const char* reason);
bool safety_clear_fault(const char** reject_reason);

// 查询接口
bool safety_is_armed();
SafetySnapshot safety_get_snapshot();
const char* safety_state_name(BenchState state);
void safety_format_faults(uint32_t flags, char* buf, size_t buf_size);

// 主循环耗时统计（用于验证是否满足 200 ms 硬看门狗实时性）
void safety_record_loop_us(uint32_t loop_us);

#if !USE_V2_BOARD_HW
// 裸板仿真模式专用：模拟外部硬件故障注入与停狗测试
void safety_sim_set_estop(bool active);
void safety_sim_set_nfault(bool active);
void safety_sim_set_bld_alm(bool active);
void safety_sim_set_wdi_freeze(bool freeze);
#endif
