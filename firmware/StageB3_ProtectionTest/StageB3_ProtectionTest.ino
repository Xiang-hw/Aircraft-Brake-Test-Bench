#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// 阶段 B-3：V2 底板保护链、看门狗 (U1304) 与硬件锁存 (U1402/U1403/U1404) 专项自检程序
// 安全红线：
//   1. 本程序不含任何执行器驱动逻辑，全部执行器控制脚强制锁死 OUTPUT LOW；
//   2. 保持 R309 空焊 (DNP)，不接推杆 / BLD-300B / 机轮电刹 / 传感器；
//   3. 1 ms 精度统计 ACT_NFAULT 高低电平脉宽与边沿，无需手持示波器戳密排针脚。
// ============================================================================

namespace Pins {
// 执行器输出引脚：全部强制锁定 LOW，禁止驱动
constexpr uint8_t kBldPwm = 4;        // J1.4
constexpr uint8_t kBldEn = 5;         // J1.5
constexpr uint8_t kBldDir = 6;        // J1.6
constexpr uint8_t kBldBrk = 7;        // J1.7
constexpr uint8_t kActEn = 10;        // J1.16
constexpr uint8_t kActDir = 11;       // J1.17
constexpr uint8_t kBrakeRcSig = 2;    // J2.5

// 保护链输出控制引脚
constexpr uint8_t kActNsleep = 12;    // J1.18 -> U1404 (高有效; 拉低立即异步清零 U1402)
constexpr uint8_t kArmReq = 38;       // J2.10 -> U1403 -> U1402 CLK (上升沿锁存)
constexpr uint8_t kWdi = 39;          // J2.9  -> U1304 TPS3431 WDI (下降沿喂狗)

// 保护链回读输入引脚
constexpr uint8_t kActNfault = 13;    // J1.19 <- 开漏线与 (U1301/1302/1303/1304/1401)
constexpr uint8_t kBldAlm = 14;       // J1.20 <- U507 H11L1M 隔离报警反馈
constexpr uint8_t kEstopSense = 42;   // J2.6  <- J92 SAFE_5V 分压检测 (~2.94V 闭合 / ~0V 断开)
constexpr uint8_t kActArmed = 47;     // J2.17 <- U1402 74HC74 许可锁存输出 (1=已许可)
}  // namespace Pins

constexpr uint32_t kWdiToggleIntervalMs = 50;  // 50 ms 翻转 -> 每 100 ms 一个下降沿 (< 170 ms)

bool g_wdi_enabled = false;
bool g_wdi_level = false;
bool g_nsleep_level = false;

uint32_t g_last_wdi_ms = 0;
uint32_t g_last_sample_ms = 0;
uint32_t g_last_report_ms = 0;

// ACT_NFAULT 1 ms 精度统计
int g_prev_nfault = -1;
int g_prev_armed = -1;
int g_prev_estop = -1;
uint32_t g_nfault_edge_ms = 0;
uint32_t g_last_high_dur_ms = 0;
uint32_t g_last_low_dur_ms = 0;
uint32_t g_win_high_ms = 0;
uint32_t g_win_low_ms = 0;
uint32_t g_win_fall_cnt = 0;
uint32_t g_win_rise_cnt = 0;

char g_cmd_buf[64];
size_t g_cmd_len = 0;

void print_help() {
  Serial.println(F("========== Stage B-3 保护链自检命令 (115200) =========="));
  Serial.println(F("  WDI 1    : 开启喂狗 (每 50ms 翻转 GPIO39, 每 100ms 下降沿)"));
  Serial.println(F("  WDI 0    : 停止喂狗 (GPIO39=LOW, 模拟死机验证 U1304)"));
  Serial.println(F("  ARM      : 置高 ACT_NSLEEP 并发送 ARM_REQ 上升沿, 回读 ACT_ARMED"));
  Serial.println(F("  DISARM   : 拉低 ACT_NSLEEP (立即硬件清零 ACT_ARMED)"));
  Serial.println(F("  SLEEP 1/0: 单独设置 ACT_NSLEEP (GPIO12) 高/低"));
  Serial.println(F("  STATUS   : 立即打印当前全部引脚实时状态"));
  Serial.println(F("  HELP     : 显示帮助"));
  Serial.println(F("======================================================="));
}

void print_instant_status(const char* tag) {
  const int nfault = digitalRead(Pins::kActNfault);
  const int estop = digitalRead(Pins::kEstopSense);
  const int armed = digitalRead(Pins::kActArmed);
  const int bld_alm = digitalRead(Pins::kBldAlm);
  Serial.printf("[%lu ms][%s] WDI_EN=%d NSLEEP=%d | ACT_NFAULT=%d ESTOP_SENSE=%d ACT_ARMED=%d BLD_ALM=%d\n",
                (unsigned long)millis(), tag,
                g_wdi_enabled ? 1 : 0,
                g_nsleep_level ? 1 : 0,
                nfault, estop, armed, bld_alm);
}

void handle_command(const char* line) {
  char cmd[64];
  strncpy(cmd, line, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = '\0';
  // 去掉首尾空白并转大写
  char* p = cmd;
  while (*p == ' ' || *p == '\t') p++;
  size_t len = strlen(p);
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t' || p[len - 1] == '\r' || p[len - 1] == '\n')) {
    p[--len] = '\0';
  }
  if (len == 0) return;
  for (size_t i = 0; i < len; ++i) {
    if (p[i] >= 'a' && p[i] <= 'z') p[i] = (char)(p[i] - 'a' + 'A');
  }

  if (strcmp(p, "HELP") == 0) {
    print_help();
  } else if (strcmp(p, "STATUS") == 0) {
    print_instant_status("STATUS");
  } else if (strcmp(p, "WDI 1") == 0) {
    g_wdi_enabled = true;
    g_last_wdi_ms = millis();
    // 立即先发一个下降沿唤醒/喂狗
    digitalWrite(Pins::kWdi, HIGH);
    delayMicroseconds(20);
    digitalWrite(Pins::kWdi, LOW);
    g_wdi_level = false;
    Serial.println(F("[CMD] WDI 喂狗已开启 (50 ms 翻转 / 100 ms 下降沿)"));
    print_instant_status("WDI_ON");
  } else if (strcmp(p, "WDI 0") == 0) {
    g_wdi_enabled = false;
    g_wdi_level = false;
    digitalWrite(Pins::kWdi, LOW);
    Serial.println(F("[CMD] WDI 喂狗已停止 (GPIO39=LOW, 观察 U1304 超时拉低)"));
    print_instant_status("WDI_OFF");
  } else if (strcmp(p, "SLEEP 1") == 0) {
    g_nsleep_level = true;
    digitalWrite(Pins::kActNsleep, HIGH);
    Serial.println(F("[CMD] ACT_NSLEEP = HIGH (释放 U1402 清零端, 仍需 ARM 上升沿才会锁存)"));
    print_instant_status("SLEEP_1");
  } else if (strcmp(p, "SLEEP 0") == 0 || strcmp(p, "DISARM") == 0) {
    g_nsleep_level = false;
    digitalWrite(Pins::kArmReq, LOW);
    digitalWrite(Pins::kActNsleep, LOW);
    delay(2);
    Serial.println(F("[CMD] DISARM: ACT_NSLEEP = LOW (硬件清零 U1402)"));
    print_instant_status("DISARM");
  } else if (strcmp(p, "ARM") == 0) {
    g_nsleep_level = true;
    digitalWrite(Pins::kActNsleep, HIGH);
    digitalWrite(Pins::kArmReq, LOW);
    delay(2);
    // 产生清晰上升沿 (0 -> 1 保持 10 ms -> 0)
    digitalWrite(Pins::kArmReq, HIGH);
    delay(10);
    digitalWrite(Pins::kArmReq, LOW);
    delay(2);
    const int armed = digitalRead(Pins::kActArmed);
    Serial.printf("[CMD] ARM 脉冲已发送 (NSLEEP=1, ARM_REQ 10ms 上升沿) -> 回读 ACT_ARMED=%d\n", armed);
    print_instant_status("ARM_RES");
  } else {
    Serial.printf("[ERR] 未知命令: '%s' (输入 HELP 查看)\n", p);
  }
}

void setup() {
  // 1. 最先将全部执行器引脚锁死为安全低电平
  const uint8_t safe_low_pins[] = {
      Pins::kBldPwm, Pins::kBldEn, Pins::kBldDir, Pins::kBldBrk,
      Pins::kActEn, Pins::kActDir, Pins::kBrakeRcSig,
      Pins::kActNsleep, Pins::kArmReq, Pins::kWdi
  };
  for (uint8_t pin : safe_low_pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  // 2. 配置保护链只读输入引脚（关闭内部上下拉，读真实硬件电平）
  pinMode(Pins::kActNfault, INPUT);
  pinMode(Pins::kBldAlm, INPUT);
  pinMode(Pins::kEstopSense, INPUT);
  pinMode(Pins::kActArmed, INPUT);

  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println(F("=== StageB3_ProtectionTest 启动 (全部执行器已锁死 LOW, R309 应空焊) ==="));
  Serial.println(F("默认状态: WDI 喂狗=关闭 (用于直接观测 U1304 是否周期性拉低 ACT_NFAULT)"));
  print_help();

  const uint32_t now = millis();
  g_prev_nfault = digitalRead(Pins::kActNfault);
  g_prev_armed = digitalRead(Pins::kActArmed);
  g_prev_estop = digitalRead(Pins::kEstopSense);
  g_nfault_edge_ms = now;
  g_last_sample_ms = now;
  g_last_report_ms = now;
  print_instant_status("BOOT");
}

void loop() {
  const uint32_t now = millis();

  // 1. 喂狗翻转（仅在 WDI 1 开启时）
  if (g_wdi_enabled && (now - g_last_wdi_ms >= kWdiToggleIntervalMs)) {
    g_last_wdi_ms = now;
    g_wdi_level = !g_wdi_level;
    digitalWrite(Pins::kWdi, g_wdi_level ? HIGH : LOW);
  }

  // 2. 1 ms 精度采集保护链引脚
  if (now - g_last_sample_ms >= 1) {
    const uint32_t dt = now - g_last_sample_ms;
    g_last_sample_ms = now;

    const int nfault = digitalRead(Pins::kActNfault);
    const int armed = digitalRead(Pins::kActArmed);
    const int estop = digitalRead(Pins::kEstopSense);

    if (nfault == HIGH) {
      g_win_high_ms += dt;
    } else {
      g_win_low_ms += dt;
    }

    if (nfault != g_prev_nfault) {
      const uint32_t dur = now - g_nfault_edge_ms;
      if (g_prev_nfault == HIGH && nfault == LOW) {
        g_last_high_dur_ms = dur;
        g_win_fall_cnt++;
        if (g_wdi_enabled || armed == HIGH) {
          Serial.printf("[EVENT %lu ms] ACT_NFAULT 1->0 (此前高电平 %lu ms) | ARMED=%d\n",
                        (unsigned long)now, (unsigned long)dur, armed);
        }
      } else if (g_prev_nfault == LOW && nfault == HIGH) {
        g_last_low_dur_ms = dur;
        g_win_rise_cnt++;
      }
      g_nfault_edge_ms = now;
      g_prev_nfault = nfault;
    }

    if (armed != g_prev_armed) {
      Serial.printf("[EVENT %lu ms] ACT_ARMED 变化: %d -> %d (NFAULT=%d, ESTOP=%d, NSLEEP=%d)\n",
                    (unsigned long)now, g_prev_armed, armed, nfault, estop, g_nsleep_level ? 1 : 0);
      g_prev_armed = armed;
    }

    if (estop != g_prev_estop) {
      Serial.printf("[EVENT %lu ms] ESTOP_SENSE 变化: %d -> %d (NFAULT=%d, ARMED=%d)\n",
                    (unsigned long)now, g_prev_estop, estop, nfault, armed);
      g_prev_estop = estop;
    }
  }

  // 3. 每 1000 ms 输出一次汇总遥测
  if (now - g_last_report_ms >= 1000) {
    g_last_report_ms = now;
    const int nfault = digitalRead(Pins::kActNfault);
    const int estop = digitalRead(Pins::kEstopSense);
    const int armed = digitalRead(Pins::kActArmed);
    const int bld_alm = digitalRead(Pins::kBldAlm);

    Serial.printf("[%lu ms] WDI=%d NSLEEP=%d | NFAULT=%d (1s内 H:%lums L:%lums 跌落:%lu次 上次H:%lums L:%lums) | ESTOP=%d ARMED=%d BLD_ALM=%d\n",
                  (unsigned long)now,
                  g_wdi_enabled ? 1 : 0,
                  g_nsleep_level ? 1 : 0,
                  nfault,
                  (unsigned long)g_win_high_ms,
                  (unsigned long)g_win_low_ms,
                  (unsigned long)g_win_fall_cnt,
                  (unsigned long)g_last_high_dur_ms,
                  (unsigned long)g_last_low_dur_ms,
                  estop, armed, bld_alm);

    g_win_high_ms = 0;
    g_win_low_ms = 0;
    g_win_fall_cnt = 0;
    g_win_rise_cnt = 0;
  }

  // 4. 非阻塞读取串口命令
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (g_cmd_len > 0) {
        g_cmd_buf[g_cmd_len] = '\0';
        handle_command(g_cmd_buf);
        g_cmd_len = 0;
      }
    } else if (g_cmd_len + 1 < sizeof(g_cmd_buf)) {
      g_cmd_buf[g_cmd_len++] = c;
    }
  }
}
