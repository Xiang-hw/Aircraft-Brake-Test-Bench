#include "cli_telemetry.h"

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "actuators.h"
#include "ble_link.h"
#include "board_config.h"
#include "safety_fsm.h"
#include "sensors.h"

namespace {
constexpr size_t kCmdBufSize = 80;

struct LineReader {
  char buf[kCmdBufSize];
  size_t len = 0;
  bool invalid = false;
};

LineReader g_usb_reader;
LineReader g_ble_reader;

bool g_stream_enabled = false;
uint32_t g_stream_period_ms = Config::kDefaultStreamPeriodMs;
uint32_t g_last_stream_ms = 0;

// 统一双通道输出：同步发往 USB 串口与已连接的 BLE 无线客户端
void out_println(const char* text) {
  Serial.println(text);
  if (ble_link_is_connected()) {
    char line[256];
    const int n = snprintf(line, sizeof(line), "%s\n", text);
    if (n > 0) {
      const size_t send_len = (static_cast<size_t>(n) < sizeof(line))
                                  ? static_cast<size_t>(n)
                                  : (sizeof(line) - 1);
      ble_link_send(line, send_len);
    }
  }
}

void out_printf(const char* fmt, ...) {
  char line[256];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n <= 0) return;
  const size_t len = (static_cast<size_t>(n) < sizeof(line))
                         ? static_cast<size_t>(n)
                         : (sizeof(line) - 1);
  Serial.write(reinterpret_cast<const uint8_t*>(line), len);
  if (ble_link_is_connected()) {
    ble_link_send(line, len);
  }
}

bool parse_u32(const char* str, uint32_t* out) {
  if (!str || *str == '\0') return false;
  uint32_t val = 0;
  while (*str) {
    if (*str < '0' || *str > '9') return false;
    const uint32_t digit = static_cast<uint32_t>(*str - '0');
    if (val > (UINT32_MAX - digit) / 10) return false;
    val = val * 10 + digit;
    ++str;
  }
  *out = val;
  return true;
}

#if !USE_V2_BOARD_HW
bool parse_i32(const char* str, int32_t* out) {
  if (!str || *str == '\0') return false;
  char* end = nullptr;
  const long val = strtol(str, &end, 10);
  if (end == str || *end != '\0') return false;
  *out = static_cast<int32_t>(val);
  return true;
}
#endif

bool parse_f32(const char* str, float* out) {
  if (!str || *str == '\0') return false;
  char* end = nullptr;
  const float val = strtof(str, &end);
  if (end == str || *end != '\0' || !isfinite(val)) return false;
  *out = val;
  return true;
}

bool parse_force_channel(const char* tok, ForceChannel* ch) {
  if (strcmp(tok, "PUSH") == 0) {
    *ch = ForceChannel::kPush;
    return true;
  }
  if (strcmp(tok, "CONTACT") == 0) {
    *ch = ForceChannel::kContact;
    return true;
  }
  return false;
}

void print_help() {
  out_println("=== BrakeBenchFirmware Commands (v0.3 USB+BLE) ===");
  out_println("  HELP | STATUS | SENSORS | CAL_SHOW | PING");
  out_println("  ARM | DISARM | STOP | CLEAR_FAULT");
  out_println("  TIMEOUT <1000..60000>");
  out_println("  BLD EN <0|1> | BLD PWM <0..100> | BLD DIR <0|1> | BLD BRK <0|1>");
  out_println("  BRAKE <0..100>");
  out_println("  ACT EXT [ms] | ACT RET [ms] | ACT STOP");
  out_println("  MODE <STATIC|DYNAMIC> | TARE <PUSH|CONTACT> | CAL <PUSH|CONTACT> <val>");
  out_println("  MODEL <a> <b> | ENC_RESET | TEMP_RESET | STREAM <0|1> [ms]");
#if !USE_V2_BOARD_HW
  out_println("  SIM <ESTOP|NFAULT|BLD_ALM|WDI_STOP> <0|1> | SIM RPM/TEMP/HX");
#endif
}

void print_sensors_detail() {
  const SensorSnapshot d = sensors_get_snapshot();
  out_printf("ENC ready=%d rpm=%.2f cnt=%" PRId64 " delta=%" PRId32 " age=%lums\n",
             d.enc.ready ? 1 : 0,
             d.enc.rpm,
             d.enc.total_count,
             d.enc.last_delta,
             static_cast<unsigned long>(d.enc.age_ms));

  out_printf("FORCE mode=%s PUSH[raw=%" PRId32 " valid=%d cal=%d N=%.2f age=%lu] "
             "CONTACT[raw=%" PRId32 " valid=%d cal=%d N=%.2f age=%lu] "
             "EST[valid=%d N=%.2f]\n",
             sensors_mode_name(d.mode),
             d.push.raw,
             d.push.raw_valid ? 1 : 0,
             d.push.calibrated ? 1 : 0,
             d.push.force_n,
             static_cast<unsigned long>(d.push.raw_valid ? d.push.age_ms : 999999UL),
             d.contact.raw,
             d.contact.raw_valid ? 1 : 0,
             d.contact.calibrated ? 1 : 0,
             d.contact.force_n,
             static_cast<unsigned long>(d.contact.raw_valid ? d.contact.age_ms : 999999UL),
             d.contact_est_valid ? 1 : 0,
             d.contact_est_n);

  out_printf("TEMP valid=%d C=%.2f base=%.2f rise=%.2f max=%.2f age=%lu err=%lu\n",
             d.temp.valid ? 1 : 0,
             d.temp.temp_c,
             d.temp.baseline_c,
             d.temp.rise_c,
             d.temp.max_c,
             static_cast<unsigned long>(d.temp.valid ? d.temp.age_ms : 999999UL),
             static_cast<unsigned long>(d.temp.err_count));
}

void print_cal_detail() {
  const ForceCalibration c = sensors_get_calibration();
  out_printf("CAL PUSH[tare=%" PRId32 " scale=%.4f cal=%d] CONTACT[tare=%" PRId32
             " scale=%.4f cal=%d] MODEL[valid=%d a=%.4f b=%.4f]\n",
             c.push_tare,
             c.push_counts_per_n,
             c.push_calibrated ? 1 : 0,
             c.contact_tare,
             c.contact_counts_per_n,
             c.contact_calibrated ? 1 : 0,
             c.model_valid ? 1 : 0,
             c.model_a,
             c.model_b);
}

void print_stream_header() {
  out_println(
      "CSV_HDR,time_ms,state,faults,hw_armed,bld_en,bld_pwm,brake_pct,act_motion,"
      "rpm,enc_cnt,mode,f_push_n,f_push_ok,f_contact_n,f_contact_ok,f_contact_est_n,est_ok,"
      "temp_c,temp_rise_c,temp_max_c,temp_ok,max_loop_us");
}

void print_stream_row() {
  const SafetySnapshot s = safety_get_snapshot();
  const ActuatorSnapshot a = actuators_get_snapshot();
  const SensorSnapshot d = sensors_get_snapshot();
  char fault_str[96];
  safety_format_faults(s.fault_flags, fault_str, sizeof(fault_str));

  out_printf("CSV,%lu,%s,%s,%d,%d,%u,%u,%s,%.2f,%" PRId64 ",%s,%.2f,%d,%.2f,%d,%.2f,%d,"
             "%.2f,%.2f,%.2f,%d,%lu\n",
             static_cast<unsigned long>(millis()),
             safety_state_name(s.state),
             fault_str,
             s.inputs.hw_armed ? 1 : 0,
             a.bld_en ? 1 : 0,
             static_cast<unsigned>(a.bld_pwm_pct),
             static_cast<unsigned>(a.brake_pct),
             actuators_motion_name(a.act_motion),
             d.enc.rpm,
             d.enc.total_count,
             sensors_mode_name(d.mode),
             d.push.force_n,
             (d.push.raw_valid && d.push.calibrated) ? 1 : 0,
             d.contact.force_n,
             (d.contact.raw_valid && d.contact.calibrated) ? 1 : 0,
             d.contact_est_n,
             d.contact_est_valid ? 1 : 0,
             d.temp.temp_c,
             d.temp.rise_c,
             d.temp.max_c,
             d.temp.valid ? 1 : 0,
             static_cast<unsigned long>(s.max_loop_us));
}

void handle_line(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  for (size_t i = 0; i < len; ++i) {
    line[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
  }

  char* tok[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  int argc = 0;
  char* saveptr = nullptr;
  char* p = strtok_r(line, " \t", &saveptr);
  while (p && argc < 5) {
    tok[argc++] = p;
    p = strtok_r(nullptr, " \t", &saveptr);
  }
  if (p != nullptr) {
    out_println("ERR TOO_MANY_ARGS");
    return;
  }

  const char* err = nullptr;

  if (strcmp(tok[0], "PING") == 0 && argc == 1) {
    safety_feed_session();
    out_printf("OK PONG time_ms=%lu\n", static_cast<unsigned long>(millis()));
    return;
  }
  if (strcmp(tok[0], "HELP") == 0 && argc == 1) {
    safety_feed_session();
    print_help();
    return;
  }
  if (strcmp(tok[0], "STATUS") == 0 && argc == 1) {
    safety_feed_session();
    cli_print_status();
    return;
  }
  if (strcmp(tok[0], "SENSORS") == 0 && argc == 1) {
    safety_feed_session();
    print_sensors_detail();
    return;
  }
  if (strcmp(tok[0], "CAL_SHOW") == 0 && argc == 1) {
    safety_feed_session();
    print_cal_detail();
    return;
  }
  if (strcmp(tok[0], "ENC_RESET") == 0 && argc == 1) {
    safety_feed_session();
    sensors_reset_encoder();
    out_println("OK ENC_RESET");
    return;
  }
  if (strcmp(tok[0], "TEMP_RESET") == 0 && argc == 1) {
    safety_feed_session();
    sensors_reset_temp_stats();
    out_println("OK TEMP_RESET");
    return;
  }
  if ((strcmp(tok[0], "DISARM") == 0 || strcmp(tok[0], "STOP") == 0) && argc == 1) {
    safety_feed_session();
    safety_disarm("USER_CMD");
    out_println("OK DISARMED");
    return;
  }
  if (strcmp(tok[0], "ARM") == 0 && argc == 1) {
    safety_feed_session();
    if (safety_request_arm(&err)) {
      out_println("OK ARM_REQUESTED");
    } else {
      out_printf("ERR ARM_REJECTED %s\n", err ? err : "UNKNOWN");
    }
    return;
  }
  if (strcmp(tok[0], "CLEAR_FAULT") == 0 && argc == 1) {
    safety_feed_session();
    if (safety_clear_fault(&err)) {
      out_println("OK FAULT_CLEARED");
    } else {
      out_printf("ERR CLEAR_REJECTED %s\n", err ? err : "UNKNOWN");
    }
    return;
  }
  if (strcmp(tok[0], "TIMEOUT") == 0 && argc == 2) {
    uint32_t ms = 0;
    if (!parse_u32(tok[1], &ms) || !safety_set_session_timeout(ms)) {
      out_printf("ERR TIMEOUT_RANGE %lu..%lu\n",
                 static_cast<unsigned long>(Config::kMinSessionTimeoutMs),
                 static_cast<unsigned long>(Config::kMaxSessionTimeoutMs));
      return;
    }
    safety_feed_session();
    out_printf("OK TIMEOUT %lu\n", static_cast<unsigned long>(ms));
    return;
  }

  if (strcmp(tok[0], "MODE") == 0 && argc == 2) {
    safety_feed_session();
    if (strcmp(tok[1], "STATIC") == 0) {
      sensors_set_mode(ForceMeasureMode::kStaticCal);
      out_println("OK MODE STATIC_CAL");
    } else if (strcmp(tok[1], "DYNAMIC") == 0) {
      sensors_set_mode(ForceMeasureMode::kDynamicTest);
      out_println("OK MODE DYNAMIC_TEST");
    } else {
      out_println("ERR USE MODE <STATIC|DYNAMIC>");
    }
    return;
  }
  if (strcmp(tok[0], "TARE") == 0 && argc == 2) {
    ForceChannel ch;
    if (!parse_force_channel(tok[1], &ch)) {
      out_println("ERR USE TARE <PUSH|CONTACT>");
      return;
    }
    safety_feed_session();
    if (sensors_tare(ch, &err)) {
      out_printf("OK TARE %s\n", tok[1]);
      print_cal_detail();
    } else {
      out_printf("ERR TARE %s\n", err ? err : "FAILED");
    }
    return;
  }
  if (strcmp(tok[0], "CAL") == 0 && argc == 3) {
    ForceChannel ch;
    float scale = 0.0f;
    if (!parse_force_channel(tok[1], &ch) || !parse_f32(tok[2], &scale)) {
      out_println("ERR USE CAL <PUSH|CONTACT> <counts_per_N>");
      return;
    }
    safety_feed_session();
    if (sensors_set_scale(ch, scale, &err)) {
      out_printf("OK CAL %s %.4f\n", tok[1], scale);
      print_cal_detail();
    } else {
      out_printf("ERR CAL %s\n", err ? err : "FAILED");
    }
    return;
  }
  if (strcmp(tok[0], "MODEL") == 0 && argc == 3) {
    float a = 0.0f, b = 0.0f;
    if (!parse_f32(tok[1], &a) || !parse_f32(tok[2], &b)) {
      out_println("ERR USE MODEL <a> <b>");
      return;
    }
    safety_feed_session();
    if (sensors_set_dynamic_model(a, b, &err)) {
      out_printf("OK MODEL a=%.4f b=%.4f\n", a, b);
    } else {
      out_printf("ERR MODEL %s\n", err ? err : "FAILED");
    }
    return;
  }

  if (strcmp(tok[0], "BLD") == 0 && argc == 3) {
    uint32_t v = 0;
    if (!parse_u32(tok[2], &v)) {
      out_println("ERR BAD_ARG");
      return;
    }
    safety_feed_session();
    bool ok = false;
    if (strcmp(tok[1], "EN") == 0 && v <= 1) {
      ok = actuators_set_bld_en(v == 1, &err);
    } else if (strcmp(tok[1], "PWM") == 0 && v <= 100) {
      ok = actuators_set_bld_pwm(static_cast<uint8_t>(v), &err);
    } else if (strcmp(tok[1], "DIR") == 0 && v <= 1) {
      ok = actuators_set_bld_dir(v == 1, &err);
    } else if (strcmp(tok[1], "BRK") == 0 && v <= 1) {
      ok = actuators_set_bld_brk(v == 1, &err);
    } else {
      out_println("ERR USE BLD <EN|PWM|DIR|BRK> <val>");
      return;
    }
    if (ok) {
      out_printf("OK BLD %s %lu\n", tok[1], static_cast<unsigned long>(v));
    } else {
      out_printf("ERR BLD_%s %s\n", tok[1], err ? err : "REJECTED");
    }
    return;
  }

  if (strcmp(tok[0], "BRAKE") == 0 && argc == 2) {
    uint32_t pct = 0;
    if (!parse_u32(tok[1], &pct) || pct > 100) {
      out_println("ERR USE BRAKE <0..100>");
      return;
    }
    safety_feed_session();
    if (actuators_set_brake_pct(static_cast<uint8_t>(pct), &err)) {
      const ActuatorSnapshot a = actuators_get_snapshot();
      out_printf("OK BRAKE pct=%u pulse_us=%lu\n",
                 static_cast<unsigned>(a.brake_pct),
                 static_cast<unsigned long>(a.brake_pulse_us));
    } else {
      out_printf("ERR BRAKE %s\n", err ? err : "REJECTED");
    }
    return;
  }

  if (strcmp(tok[0], "ACT") == 0 && (argc == 2 || argc == 3)) {
    safety_feed_session();
    if (strcmp(tok[1], "STOP") == 0 && argc == 2) {
      actuators_act_stop();
      out_println("OK ACT STOP");
      return;
    }
    if (strcmp(tok[1], "EXT") == 0 || strcmp(tok[1], "RET") == 0) {
      uint32_t dur_ms = Config::kActDefaultJogMs;
      if (argc == 3 && !parse_u32(tok[2], &dur_ms)) {
        out_println("ERR BAD_DURATION");
        return;
      }
      const bool retract = (strcmp(tok[1], "RET") == 0);
      if (actuators_act_move(retract, dur_ms, &err)) {
        out_printf("OK ACT %s %lu ms\n", tok[1], static_cast<unsigned long>(dur_ms));
      } else {
        out_printf("ERR ACT %s\n", err ? err : "REJECTED");
      }
      return;
    }
    out_println("ERR USE ACT <EXT|RET> [ms] OR ACT STOP");
    return;
  }

  if (strcmp(tok[0], "STREAM") == 0 && (argc == 2 || argc == 3)) {
    uint32_t en = 0;
    if (!parse_u32(tok[1], &en) || en > 1) {
      out_println("ERR USE STREAM <0|1> [period_ms]");
      return;
    }
    if (argc == 3) {
      uint32_t period = 0;
      if (!parse_u32(tok[2], &period) || period < 50 || period > 5000) {
        out_println("ERR STREAM_PERIOD_50_5000");
        return;
      }
      g_stream_period_ms = period;
    }
    safety_feed_session();
    g_stream_enabled = (en == 1);
    g_last_stream_ms = millis();
    out_printf("OK STREAM %d period_ms=%lu\n",
               g_stream_enabled ? 1 : 0,
               static_cast<unsigned long>(g_stream_period_ms));
    if (g_stream_enabled) {
      print_stream_header();
    }
    return;
  }

#if !USE_V2_BOARD_HW
  if (strcmp(tok[0], "SIM") == 0 && (argc == 3 || argc == 4)) {
    safety_feed_session();
    if (argc == 3 && strcmp(tok[1], "RPM") == 0) {
      if (strcmp(tok[2], "OFF") == 0) {
        sensors_sim_set_rpm(false, 0.0f);
        out_println("OK SIM RPM OFF");
        return;
      }
      float rpm = 0.0f;
      if (!parse_f32(tok[2], &rpm)) {
        out_println("ERR BAD_RPM");
        return;
      }
      sensors_sim_set_rpm(true, rpm);
      out_printf("OK SIM RPM=%.2f\n", rpm);
      return;
    }
    if (argc == 3 && strcmp(tok[1], "TEMP") == 0) {
      if (strcmp(tok[2], "OFF") == 0) {
        sensors_sim_set_temp(false, 0.0f);
        out_println("OK SIM TEMP OFF");
        return;
      }
      float tc = 0.0f;
      if (!parse_f32(tok[2], &tc)) {
        out_println("ERR BAD_TEMP");
        return;
      }
      sensors_sim_set_temp(true, tc);
      out_printf("OK SIM TEMP=%.2f\n", tc);
      return;
    }
    if (argc == 4 && strcmp(tok[1], "HX") == 0) {
      ForceChannel ch;
      if (!parse_force_channel(tok[2], &ch)) {
        out_println("ERR USE SIM HX <PUSH|CONTACT> <raw|OFF>");
        return;
      }
      if (strcmp(tok[3], "OFF") == 0) {
        sensors_sim_set_hx_raw(ch, false, 0);
        out_printf("OK SIM HX %s OFF\n", tok[2]);
        return;
      }
      int32_t raw = 0;
      if (!parse_i32(tok[3], &raw)) {
        out_println("ERR BAD_RAW");
        return;
      }
      sensors_sim_set_hx_raw(ch, true, raw);
      out_printf("OK SIM HX %s raw=%" PRId32 "\n", tok[2], raw);
      return;
    }
    if (argc == 3) {
      uint32_t v = 0;
      if (!parse_u32(tok[2], &v) || v > 1) {
        out_println("ERR USE SIM <ESTOP|NFAULT|BLD_ALM|WDI_STOP> <0|1>");
        return;
      }
      if (strcmp(tok[1], "ESTOP") == 0) {
        safety_sim_set_estop(v == 1);
      } else if (strcmp(tok[1], "NFAULT") == 0) {
        safety_sim_set_nfault(v == 1);
      } else if (strcmp(tok[1], "BLD_ALM") == 0) {
        safety_sim_set_bld_alm(v == 1);
      } else if (strcmp(tok[1], "WDI_STOP") == 0) {
        safety_sim_set_wdi_freeze(v == 1);
      } else {
        out_println("ERR UNKNOWN_SIM_TARGET");
        return;
      }
      out_printf("OK SIM %s=%lu\n", tok[1], static_cast<unsigned long>(v));
      return;
    }
    out_println("ERR BAD_SIM_ARGS");
    return;
  }
#endif

  out_println("ERR UNKNOWN_CMD (type HELP)");
}

// 从指定通道消费字符；若执行了一条完整指令返回 true（确保单次 loop 最多执行 1 条指令）
bool poll_reader(LineReader& r, int (*avail_fn)(), int (*read_fn)()) {
  int budget = 64;
  while (budget-- > 0 && avail_fn() > 0) {
    const int ch = read_fn();
    if (ch < 0) break;

    if (ch == '\r' || ch == '\n') {
      bool executed = false;
      if (r.invalid) {
        out_println("ERR INVALID_LINE");
        executed = true;
      } else if (r.len > 0) {
        r.buf[r.len] = '\0';
        handle_line(r.buf);
        executed = true;
      }
      r.len = 0;
      r.invalid = false;
      if (executed) {
        return true;
      }
      continue;
    }

    if (ch < ' ' || ch > '~' || r.len >= kCmdBufSize - 1) {
      r.invalid = true;
    } else if (!r.invalid) {
      r.buf[r.len++] = static_cast<char>(ch);
    }
  }
  return false;
}

int usb_avail() { return Serial.available(); }
int usb_read() { return Serial.read(); }
}  // namespace

void cli_init() {
  Serial.setTxBufferSize(1024);
  Serial.begin(Config::kSerialBaud);
  g_usb_reader = LineReader{};
  g_ble_reader = LineReader{};
  g_stream_enabled = false;
  g_last_stream_ms = millis();
}

void cli_print_banner() {
  const auto flash_mib = static_cast<unsigned long>(ESP.getFlashChipSize() / (1024 * 1024));
  const auto psram_mib = static_cast<unsigned long>(ESP.getPsramSize() / (1024 * 1024));
  out_printf("\nBOOT BrakeBenchFirmware %s mode=%s ble=%s flash=%luMiB psram=%luMiB\n",
             FW_VERSION,
             USE_V2_BOARD_HW ? "V2_HW" : "BARE_SIM",
             ENABLE_BLE_LINK ? Config::kBleDeviceName : "OFF",
             flash_mib,
             psram_mib);
  out_println("Type HELP for command list.");
}

void cli_print_status() {
  const SafetySnapshot s = safety_get_snapshot();
  const ActuatorSnapshot a = actuators_get_snapshot();
  char fault_str[96];
  safety_format_faults(s.fault_flags, fault_str, sizeof(fault_str));

  out_printf(
      "STATUS fw=%s mode=%s ble=%d state=%s faults=%s hw_armed=%d nsleep=%d nfault=%d estop=%d "
      "bld_alm=%d sess_age=%lu/%lums max_loop=%luus\n",
      FW_VERSION,
      USE_V2_BOARD_HW ? "V2_HW" : "BARE_SIM",
      ble_link_is_connected() ? 1 : 0,
      safety_state_name(s.state),
      fault_str,
      s.inputs.hw_armed ? 1 : 0,
      s.act_nsleep_level ? 1 : 0,
      s.inputs.act_nfault_triggered ? 1 : 0,
      s.inputs.estop_triggered ? 1 : 0,
      s.inputs.bld_alm_triggered ? 1 : 0,
      static_cast<unsigned long>(s.session_age_ms),
      static_cast<unsigned long>(s.session_timeout_ms),
      static_cast<unsigned long>(s.max_loop_us));

  out_printf(
      "OUTPUT bld_en=%d bld_pwm=%u%% bld_dir=%s bld_brk=%d brake=%u%%(%luus) "
      "act=%s run_rem=%lums cool_rem=%lums\n",
      a.bld_en ? 1 : 0,
      static_cast<unsigned>(a.bld_pwm_pct),
      a.bld_dir_rev ? "REV" : "FWD",
      a.bld_brk ? 1 : 0,
      static_cast<unsigned>(a.brake_pct),
      static_cast<unsigned long>(a.brake_pulse_us),
      actuators_motion_name(a.act_motion),
      static_cast<unsigned long>(a.act_run_remaining_ms),
      static_cast<unsigned long>(a.act_cool_remaining_ms));

  print_sensors_detail();
}

void cli_update() {
  // 每次循环最多执行 1 条指令（USB 与 BLE 独立缓冲，互不干扰）
  if (!poll_reader(g_usb_reader, usb_avail, usb_read)) {
    poll_reader(g_ble_reader, ble_link_available, ble_link_read);
  }

  if (g_stream_enabled) {
    const uint32_t now_ms = millis();
    if (now_ms - g_last_stream_ms >= g_stream_period_ms) {
      g_last_stream_ms = now_ms;
      print_stream_row();
    }
  }
}
