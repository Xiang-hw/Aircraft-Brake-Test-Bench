#pragma once

#include <Arduino.h>
#include <stdint.h>

enum class ForceChannel : uint8_t {
  kPush = 0,
  kContact = 1
};

enum class ForceMeasureMode : uint8_t {
  kStaticCal = 0,   // 静态配对模式：同时采集 F_PUSH 与 F_CONTACT
  kDynamicTest = 1  // 动态试验模式：采集 F_PUSH 并用标定模型输出 F_CONTACT_EST
};

struct ForceCalibration {
  int32_t push_tare;
  float push_counts_per_n;
  bool push_calibrated;

  int32_t contact_tare;
  float contact_counts_per_n;
  bool contact_calibrated;

  // 动态估算模型：F_CONTACT_EST = model_a * F_PUSH + model_b
  float model_a;
  float model_b;
  bool model_valid;
};

struct ForceChannelReading {
  int32_t raw;
  float force_n;
  bool raw_valid;
  bool calibrated;
  uint32_t age_ms;
};

struct EncoderReading {
  bool ready;
  int64_t total_count;
  int32_t last_delta;
  float rpm;
  uint32_t age_ms;
};

struct TempReading {
  bool valid;
  float temp_c;
  float baseline_c;
  bool baseline_set;
  float rise_c;
  float max_c;
  uint32_t age_ms;
  uint32_t err_count;
};

struct SensorSnapshot {
  ForceMeasureMode mode;
  EncoderReading enc;
  ForceChannelReading push;
  ForceChannelReading contact;
  float contact_est_n;
  bool contact_est_valid;
  TempReading temp;
};

void sensors_init();
void sensors_update();

// 力传感器标定与模式管理（自动持久化至 NVS）
bool sensors_tare(ForceChannel ch, const char** err);
bool sensors_set_scale(ForceChannel ch, float counts_per_n, const char** err);
bool sensors_set_dynamic_model(float a, float b, const char** err);
void sensors_set_mode(ForceMeasureMode mode);
ForceCalibration sensors_get_calibration();
const char* sensors_mode_name(ForceMeasureMode mode);

// 编码器与测温辅助清零
void sensors_reset_encoder();
void sensors_reset_temp_stats();

// 快照读取
SensorSnapshot sensors_get_snapshot();

#if !USE_V2_BOARD_HW
// 裸板仿真专用：注入模拟传感器读数，验证标定/NVS/估算模型/温升统计
void sensors_sim_set_rpm(bool enable, float rpm);
void sensors_sim_set_hx_raw(ForceChannel ch, bool enable, int32_t raw);
void sensors_sim_set_temp(bool enable, float temp_c);
#endif
