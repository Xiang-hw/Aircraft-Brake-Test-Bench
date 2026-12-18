#include "sensors.h"

#include <Preferences.h>
#include <Wire.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include <math.h>

#include "board_config.h"

namespace {
Preferences g_prefs;
constexpr const char* kPrefsNs = "brake_cal";

ForceMeasureMode g_mode = ForceMeasureMode::kStaticCal;
ForceCalibration g_cal = {
    0, 1.0f, false,
    0, 1.0f, false,
    1.0f, 0.0f, false
};

// ---------------- 编码器 (PCNT) ----------------
pcnt_unit_handle_t g_pcnt = nullptr;
bool g_enc_ready = false;
uint32_t g_enc_last_raw_bits = 0;
int64_t g_enc_total_count = 0;
int32_t g_enc_last_delta = 0;
float g_enc_rpm = 0.0f;
int64_t g_enc_last_sample_us = 0;
uint32_t g_enc_last_update_ms = 0;

// ---------------- 双路 HX711 ----------------
struct HxState {
  uint8_t pin_dt;
  uint8_t pin_sck;
  int32_t raw;
  bool ever_read;
  uint32_t last_read_ms;
};
HxState g_hx[2] = {
    {Pins::kHxPushDt, Pins::kHxPushSck, 0, false, 0},
    {Pins::kHxContactDt, Pins::kHxContactSck, 0, false, 0}
};

// ---------------- JX90614 红外测温 ----------------
bool g_jx_inited = false;
bool g_jx_ever_valid = false;
float g_jx_temp_c = 0.0f;
float g_jx_baseline_c = 0.0f;
bool g_jx_baseline_set = false;
float g_jx_max_c = -1000.0f;
uint32_t g_jx_last_valid_ms = 0;
uint32_t g_jx_last_poll_ms = 0;
uint32_t g_jx_last_init_try_ms = 0;
uint32_t g_jx_err_count = 0;

#if !USE_V2_BOARD_HW
bool g_sim_rpm_en = false;
float g_sim_rpm_val = 0.0f;
bool g_sim_hx_en[2] = {false, false};
int32_t g_sim_hx_raw[2] = {0, 0};
bool g_sim_temp_en = false;
float g_sim_temp_val = 25.0f;
#endif

// ---------------- NVS 标定存取 ----------------
void load_calibration_from_nvs() {
  if (!g_prefs.begin(kPrefsNs, true)) {
    return;
  }
  g_cal.push_tare = g_prefs.getInt("p_tare", 0);
  g_cal.push_counts_per_n = g_prefs.getFloat("p_scale", 1.0f);
  g_cal.push_calibrated = g_prefs.getBool("p_cal", false);

  g_cal.contact_tare = g_prefs.getInt("c_tare", 0);
  g_cal.contact_counts_per_n = g_prefs.getFloat("c_scale", 1.0f);
  g_cal.contact_calibrated = g_prefs.getBool("c_cal", false);

  g_cal.model_a = g_prefs.getFloat("m_a", 1.0f);
  g_cal.model_b = g_prefs.getFloat("m_b", 0.0f);
  g_cal.model_valid = g_prefs.getBool("m_ok", false);
  g_prefs.end();
}

// ---------------- PCNT 初始化与更新 ----------------
void init_encoder() {
  pcnt_unit_config_t unit_cfg{};
  unit_cfg.low_limit = -Config::kEncCounterLimit;
  unit_cfg.high_limit = Config::kEncCounterLimit;
  unit_cfg.flags.accum_count = true;
  if (pcnt_new_unit(&unit_cfg, &g_pcnt) != ESP_OK) {
    g_enc_ready = false;
    return;
  }

  pcnt_glitch_filter_config_t filter_cfg{};
  filter_cfg.max_glitch_ns = Config::kEncGlitchFilterNs;
  pcnt_unit_set_glitch_filter(g_pcnt, &filter_cfg);

  pcnt_chan_config_t cfg_a{};
  cfg_a.edge_gpio_num = Pins::kEncA;
  cfg_a.level_gpio_num = Pins::kEncB;
  pcnt_channel_handle_t ch_a = nullptr;
  if (pcnt_new_channel(g_pcnt, &cfg_a, &ch_a) != ESP_OK) {
    g_enc_ready = false;
    return;
  }
  pcnt_channel_set_edge_action(
      ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(
      ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  pcnt_chan_config_t cfg_b{};
  cfg_b.edge_gpio_num = Pins::kEncB;
  cfg_b.level_gpio_num = Pins::kEncA;
  pcnt_channel_handle_t ch_b = nullptr;
  if (pcnt_new_channel(g_pcnt, &cfg_b, &ch_b) != ESP_OK) {
    g_enc_ready = false;
    return;
  }
  pcnt_channel_set_edge_action(
      ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(
      ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  pcnt_unit_add_watch_point(g_pcnt, -Config::kEncCounterLimit);
  pcnt_unit_add_watch_point(g_pcnt, Config::kEncCounterLimit);
  pcnt_unit_enable(g_pcnt);
  pcnt_unit_clear_count(g_pcnt);
  pcnt_unit_start(g_pcnt);

  g_enc_last_sample_us = esp_timer_get_time();
  g_enc_last_update_ms = millis();
  g_enc_ready = true;
}

void update_encoder(uint32_t now_ms) {
#if !USE_V2_BOARD_HW
  if (g_sim_rpm_en) {
    g_enc_rpm = g_sim_rpm_val;
    g_enc_last_update_ms = now_ms;
    return;
  }
#endif
  if (!g_enc_ready) return;

  const int64_t now_us = esp_timer_get_time();
  const int64_t dt_us = now_us - g_enc_last_sample_us;
  if (dt_us < static_cast<int64_t>(Config::kEncSampleIntervalMs) * 1000) {
    return;
  }

  int count = 0;
  if (pcnt_unit_get_count(g_pcnt, &count) != ESP_OK) {
    return;
  }
  const uint32_t raw_bits = static_cast<uint32_t>(count);
  const uint32_t delta_bits = raw_bits - g_enc_last_raw_bits;
  int64_t delta = delta_bits;
  if (delta > INT32_MAX) {
    delta -= INT64_C(4294967296);
  }
  g_enc_last_raw_bits = raw_bits;
  g_enc_last_delta = static_cast<int32_t>(delta);
  g_enc_total_count += delta;
  g_enc_rpm = static_cast<float>(
      (60.0 * 1000000.0 * static_cast<double>(delta)) /
      (static_cast<double>(Config::kEncCountsPerTurn) * static_cast<double>(dt_us)));
  g_enc_last_sample_us = now_us;
  g_enc_last_update_ms = now_ms;
}

// ---------------- 非阻塞 HX711 读取 ----------------
void init_hx711() {
  for (int i = 0; i < 2; ++i) {
    pinMode(g_hx[i].pin_sck, OUTPUT);
    digitalWrite(g_hx[i].pin_sck, LOW);
#if USE_V2_BOARD_HW
    pinMode(g_hx[i].pin_dt, INPUT);
#else
    // 裸板悬空时上拉为 HIGH（HX711 未就绪态），避免误读浮空 0 值
    pinMode(g_hx[i].pin_dt, INPUT_PULLUP);
#endif
  }
}

// 仅在 DT == LOW 时调用，耗时约 50 us（25 个 1us 脉冲），绝不阻塞看门狗
int32_t read_hx711_24bit_channel_a_128(uint8_t pin_dt, uint8_t pin_sck) {
  uint32_t data = 0;
  for (int bit = 0; bit < 24; ++bit) {
    digitalWrite(pin_sck, HIGH);
    delayMicroseconds(1);
    data = (data << 1) | (digitalRead(pin_dt) == HIGH ? 1UL : 0UL);
    digitalWrite(pin_sck, LOW);
    delayMicroseconds(1);
  }
  // 第 25 个脉冲：选择通道 A，增益 128
  digitalWrite(pin_sck, HIGH);
  delayMicroseconds(1);
  digitalWrite(pin_sck, LOW);
  delayMicroseconds(1);

  // 24 位有符号补码扩展至 int32_t
  if (data & 0x00800000UL) {
    data |= 0xFF000000UL;
  }
  return static_cast<int32_t>(data);
}

void update_hx711(uint32_t now_ms) {
  for (int i = 0; i < 2; ++i) {
#if !USE_V2_BOARD_HW
    if (g_sim_hx_en[i]) {
      g_hx[i].raw = g_sim_hx_raw[i];
      g_hx[i].ever_read = true;
      g_hx[i].last_read_ms = now_ms;
      continue;
    }
#endif
    if (digitalRead(g_hx[i].pin_dt) == LOW) {
      g_hx[i].raw = read_hx711_24bit_channel_a_128(g_hx[i].pin_dt, g_hx[i].pin_sck);
      g_hx[i].ever_read = true;
      g_hx[i].last_read_ms = now_ms;
    }
  }
}

// ---------------- JX90614 非阻塞只读 I2C 驱动 ----------------
bool jx_write_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(Config::kJxI2cAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool jx_read_reg(uint8_t reg, uint8_t* out) {
  Wire.beginTransmission(Config::kJxI2cAddr);
  Wire.write(reg);
  // 参考 STM32 例程：发寄存器地址后发 Repeated START 读取单字节
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(Config::kJxI2cAddr, static_cast<uint8_t>(1), static_cast<uint8_t>(true)) != 1) {
    return false;
  }
  *out = static_cast<uint8_t>(Wire.read());
  return true;
}

bool jx_try_init() {
  // 严格按官方 STM32 只读例程：写 0x30<-0x00 初始化，再写 0x30<-0x08 启动状态机
  // 严禁写入改地址 / 改 PWM 寄存器
  if (!jx_write_reg(0x30, 0x00)) return false;
  delayMicroseconds(500);
  if (!jx_write_reg(0x30, 0x08)) return false;
  return true;
}

void record_valid_temp(float temp_c, uint32_t now_ms) {
  g_jx_temp_c = temp_c;
  g_jx_ever_valid = true;
  g_jx_last_valid_ms = now_ms;
  if (!g_jx_baseline_set) {
    g_jx_baseline_c = temp_c;
    g_jx_baseline_set = true;
    g_jx_max_c = temp_c;
  } else if (temp_c > g_jx_max_c) {
    g_jx_max_c = temp_c;
  }
}

void init_jx90614() {
  Wire.begin(Pins::kTempSda, Pins::kTempScl, Config::kJxI2cClockHz);
  Wire.setTimeOut(Config::kJxI2cTimeoutMs);
  g_jx_inited = jx_try_init();
  g_jx_last_init_try_ms = millis();
  g_jx_last_poll_ms = millis();
}

void update_jx90614(uint32_t now_ms) {
#if !USE_V2_BOARD_HW
  if (g_sim_temp_en) {
    record_valid_temp(g_sim_temp_val, now_ms);
    return;
  }
#endif
  if (!g_jx_inited) {
    if (now_ms - g_jx_last_init_try_ms >= Config::kJxReinitIntervalMs) {
      g_jx_last_init_try_ms = now_ms;
      g_jx_inited = jx_try_init();
      if (!g_jx_inited) {
        ++g_jx_err_count;
      }
    }
    return;
  }

  if (now_ms - g_jx_last_poll_ms < Config::kJxSampleIntervalMs) {
    return;
  }
  g_jx_last_poll_ms = now_ms;

  uint8_t b0 = 0, b1 = 0, b2 = 0;
  if (!jx_read_reg(0x10, &b0) || !jx_read_reg(0x11, &b1) || !jx_read_reg(0x12, &b2)) {
    ++g_jx_err_count;
    g_jx_inited = false;
    return;
  }

  // 参考 STM32 例程换算：有符号 32 位拼接后除以 (64 * 65536)
  const int32_t raw24_shifted =
      (static_cast<int32_t>(b0) << 24) |
      (static_cast<int32_t>(b1) << 16) |
      (static_cast<int32_t>(b2) << 8);
  const float temp_c = static_cast<float>(raw24_shifted) / (64.0f * 65536.0f);

  // 基础量程合理性检查 (-70 ~ 380 C)
  if (temp_c < -80.0f || temp_c > 400.0f) {
    ++g_jx_err_count;
    return;
  }
  record_valid_temp(temp_c, now_ms);
}

ForceChannelReading build_force_reading(int idx, uint32_t now_ms) {
  ForceChannelReading r{};
  const HxState& st = g_hx[idx];
  r.raw = st.raw;
  r.age_ms = st.ever_read ? (now_ms - st.last_read_ms) : UINT32_MAX;
  r.raw_valid = st.ever_read && (r.age_ms <= Config::kHxStaleTimeoutMs);

  const bool is_push = (idx == 0);
  const int32_t tare = is_push ? g_cal.push_tare : g_cal.contact_tare;
  const float scale = is_push ? g_cal.push_counts_per_n : g_cal.contact_counts_per_n;
  r.calibrated = is_push ? g_cal.push_calibrated : g_cal.contact_calibrated;
  if (r.raw_valid && r.calibrated && fabsf(scale) > 1e-6f) {
    r.force_n = static_cast<float>(st.raw - tare) / scale;
  } else {
    r.force_n = 0.0f;
  }
  return r;
}
}  // namespace

void sensors_init() {
  load_calibration_from_nvs();
  init_encoder();
  init_hx711();
  init_jx90614();
}

void sensors_update() {
  const uint32_t now_ms = millis();
  update_encoder(now_ms);
  update_hx711(now_ms);
  update_jx90614(now_ms);
}

bool sensors_tare(ForceChannel ch, const char** err) {
  const int idx = (ch == ForceChannel::kPush) ? 0 : 1;
  const uint32_t now_ms = millis();
  if (!g_hx[idx].ever_read || (now_ms - g_hx[idx].last_read_ms) > Config::kHxStaleTimeoutMs) {
    if (err) *err = "NO_FRESH_HX711_SAMPLE";
    return false;
  }
  if (ch == ForceChannel::kPush) {
    g_cal.push_tare = g_hx[idx].raw;
  } else {
    g_cal.contact_tare = g_hx[idx].raw;
  }
  if (g_prefs.begin(kPrefsNs, false)) {
    if (ch == ForceChannel::kPush) {
      g_prefs.putInt("p_tare", g_cal.push_tare);
    } else {
      g_prefs.putInt("c_tare", g_cal.contact_tare);
    }
    g_prefs.end();
  }
  return true;
}

bool sensors_set_scale(ForceChannel ch, float counts_per_n, const char** err) {
  if (!isfinite(counts_per_n) || fabsf(counts_per_n) < 1e-6f) {
    if (err) *err = "INVALID_SCALE_ZERO";
    return false;
  }
  if (ch == ForceChannel::kPush) {
    g_cal.push_counts_per_n = counts_per_n;
    g_cal.push_calibrated = true;
  } else {
    g_cal.contact_counts_per_n = counts_per_n;
    g_cal.contact_calibrated = true;
  }
  if (g_prefs.begin(kPrefsNs, false)) {
    if (ch == ForceChannel::kPush) {
      g_prefs.putFloat("p_scale", g_cal.push_counts_per_n);
      g_prefs.putBool("p_cal", true);
    } else {
      g_prefs.putFloat("c_scale", g_cal.contact_counts_per_n);
      g_prefs.putBool("c_cal", true);
    }
    g_prefs.end();
  }
  return true;
}

bool sensors_set_dynamic_model(float a, float b, const char** err) {
  if (!isfinite(a) || !isfinite(b)) {
    if (err) *err = "INVALID_MODEL_COEFF";
    return false;
  }
  g_cal.model_a = a;
  g_cal.model_b = b;
  g_cal.model_valid = true;
  if (g_prefs.begin(kPrefsNs, false)) {
    g_prefs.putFloat("m_a", g_cal.model_a);
    g_prefs.putFloat("m_b", g_cal.model_b);
    g_prefs.putBool("m_ok", true);
    g_prefs.end();
  }
  return true;
}

void sensors_set_mode(ForceMeasureMode mode) {
  g_mode = mode;
}

ForceCalibration sensors_get_calibration() {
  return g_cal;
}

const char* sensors_mode_name(ForceMeasureMode mode) {
  return (mode == ForceMeasureMode::kStaticCal) ? "STATIC_CAL" : "DYNAMIC_TEST";
}

void sensors_reset_encoder() {
  if (g_enc_ready && g_pcnt != nullptr) {
    pcnt_unit_clear_count(g_pcnt);
  }
  g_enc_last_raw_bits = 0;
  g_enc_total_count = 0;
  g_enc_last_delta = 0;
  g_enc_rpm = 0.0f;
}

void sensors_reset_temp_stats() {
  g_jx_baseline_set = false;
  g_jx_baseline_c = 0.0f;
  g_jx_max_c = -1000.0f;
}

SensorSnapshot sensors_get_snapshot() {
  const uint32_t now_ms = millis();
  SensorSnapshot snap{};
  snap.mode = g_mode;

  snap.enc.ready = g_enc_ready;
  snap.enc.total_count = g_enc_total_count;
  snap.enc.last_delta = g_enc_last_delta;
  snap.enc.rpm = g_enc_rpm;
  snap.enc.age_ms = now_ms - g_enc_last_update_ms;

  snap.push = build_force_reading(0, now_ms);
  snap.contact = build_force_reading(1, now_ms);

  if (g_mode == ForceMeasureMode::kDynamicTest &&
      snap.push.raw_valid && snap.push.calibrated && g_cal.model_valid) {
    snap.contact_est_n = g_cal.model_a * snap.push.force_n + g_cal.model_b;
    snap.contact_est_valid = true;
  } else {
    snap.contact_est_n = 0.0f;
    snap.contact_est_valid = false;
  }

  snap.temp.age_ms = g_jx_ever_valid ? (now_ms - g_jx_last_valid_ms) : UINT32_MAX;
  snap.temp.valid = g_jx_ever_valid && (snap.temp.age_ms <= Config::kJxStaleTimeoutMs);
  snap.temp.temp_c = g_jx_temp_c;
  snap.temp.baseline_c = g_jx_baseline_c;
  snap.temp.baseline_set = g_jx_baseline_set;
  snap.temp.rise_c = (snap.temp.valid && g_jx_baseline_set) ? (g_jx_temp_c - g_jx_baseline_c) : 0.0f;
  snap.temp.max_c = g_jx_baseline_set ? g_jx_max_c : 0.0f;
  snap.temp.err_count = g_jx_err_count;

  return snap;
}

#if !USE_V2_BOARD_HW
void sensors_sim_set_rpm(bool enable, float rpm) {
  g_sim_rpm_en = enable;
  g_sim_rpm_val = rpm;
}

void sensors_sim_set_hx_raw(ForceChannel ch, bool enable, int32_t raw) {
  const int idx = (ch == ForceChannel::kPush) ? 0 : 1;
  g_sim_hx_en[idx] = enable;
  g_sim_hx_raw[idx] = raw;
}

void sensors_sim_set_temp(bool enable, float temp_c) {
  g_sim_temp_en = enable;
  g_sim_temp_val = temp_c;
}
#endif
